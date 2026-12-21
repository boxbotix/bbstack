// SPDX-License-Identifier: Apache-2.0 OR MIT
#![forbid(unsafe_code)]

//! Deterministic pure-Rust `50 Hz` (`20 ms`) `tract-onnx` RL locomotion policy runner for
//! true-joint-space (`theta_knee`) legged control (`openspec` capability `policy-runner`).
//!
//! Observation tensor layout (`[1, 9 + 3*N]`, `N = active_mask.count_ones()`, `1 <= N <= 16`)
//! uses one documented `MuJoCo MJX`-facing FLU convention:
//! - `[0..3]`: body-frame projected unit gravity converted from FRD (`R(q)^T [0, 0, +1]`) to FLU
//!   via `(+x, -y, -z)` (`[0, 0, -1]` when level)
//! - `[3..6]`: body angular rates converted from wire FRD to FLU via `(+x, -y, -z)`
//! - `[6..9]`: commanded planar/yaw twist `[vx, vy, yaw_rate]` converted from FRD to FLU via
//!   `(+x, -y, -z)`
//! - `[9..9+N]`: `q - q_default` in true joint coordinates across ascending active bits
//! - `[9+N..9+2*N]`: `dq` in true joint coordinates across ascending active bits
//! - `[9+2*N..9+3*N]`: previous clamped action across ascending active bits (zeroed on init/reset/fault)

use std::fmt;
use std::io::Cursor;
use std::path::Path;

use bbwire::{
    JOINT_GAIN_SCALE_MAX, JOINT_POS_MAX_RAD, JointTelemetry, LeggedJointTargets, MAX_JOINTS,
};
use serde::{Deserialize, Serialize};
use tract_onnx::prelude::*;

/// Exact dyadic `2^-20 = (1/1024)^2` minimum valid quaternion norm-squared threshold, matching
/// `bbcore::mixer`.
pub const QUAT_NORM_MIN_SQ: f64 = 0.000_000_953_674_316_406_25;

/// Fixed prefix length of every observation vector: `3` gravity + `3` gyro + `3` twist.
pub const BASE_OBS_LEN: usize = 9;

/// Maximum observation vector length across `MAX_JOINTS = 16` (`9 + 3 * 16 = 57`).
pub const MAX_OBS_LEN: usize = BASE_OBS_LEN + 3 * MAX_JOINTS;

#[inline]
fn clean_zero(v: f32) -> f32 {
    if v == 0.0 { 0.0 } else { v }
}

/// Commanded planar and yaw-rate locomotion twist in vehicle body FRD (`+vx` forward, `+vy` right,
/// `+yaw_rate` clockwise/down).
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct CommandedTwist {
    pub vx_m_s: f32,
    pub vy_m_s: f32,
    pub yaw_rate_rad_s: f32,
}

impl CommandedTwist {
    pub const ZERO: Self = Self {
        vx_m_s: 0.0,
        vy_m_s: 0.0,
        yaw_rate_rad_s: 0.0,
    };

    #[inline]
    #[must_use]
    pub const fn is_finite(self) -> bool {
        self.vx_m_s.is_finite() && self.vy_m_s.is_finite() && self.yaw_rate_rad_s.is_finite()
    }
}

/// Static policy configuration validated once at load time.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PolicyConfig {
    /// Bitmask of active joints across `0..MAX_JOINTS` (packed in ascending bit order).
    pub active_mask: u16,
    /// Default standing joint angles (`rad`) in true joint space.
    pub q_default_rad: [f32; MAX_JOINTS],
    /// Lower safe joint position limits (`rad`) in true joint space.
    pub q_min_rad: [f32; MAX_JOINTS],
    /// Upper safe joint position limits (`rad`) in true joint space.
    pub q_max_rad: [f32; MAX_JOINTS],
    /// Per-joint action-to-radian scaling (`>= 0.0`).
    pub action_scale: [f32; MAX_JOINTS],
    /// Symmetric action clip bound (`> 0.0`).
    pub action_clip: f32,
    /// Static per-joint PD proportional gain scale (`[0.0, 2.0]`).
    pub kp_scale: [f32; MAX_JOINTS],
    /// Static per-joint PD derivative gain scale (`[0.0, 2.0]`).
    pub kd_scale: [f32; MAX_JOINTS],
}

/// Configuration validation failures detected at policy load time.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PolicyConfigError {
    EmptyActiveMask,
    InvalidActionClip,
    NonFiniteArrayField { field: &'static str, index: usize },
    JointLimitOutOfWireRange { index: usize },
    InvalidJointLimitOrder { index: usize },
    NegativeActionScale { index: usize },
    GainScaleOutOfRange { field: &'static str, index: usize },
}

impl fmt::Display for PolicyConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyActiveMask => write!(f, "active_mask must enable at least one joint"),
            Self::InvalidActionClip => write!(f, "action_clip must be finite and > 0.0"),
            Self::NonFiniteArrayField { field, index } => {
                write!(f, "{field}[{index}] must be finite")
            }
            Self::JointLimitOutOfWireRange { index } => {
                write!(
                    f,
                    "joint[{index}] limits must lie within [-{JOINT_POS_MAX_RAD}, +{JOINT_POS_MAX_RAD}] rad"
                )
            }
            Self::InvalidJointLimitOrder { index } => {
                write!(f, "joint[{index}] must satisfy q_min <= q_default <= q_max")
            }
            Self::NegativeActionScale { index } => {
                write!(f, "action_scale[{index}] must be >= 0.0")
            }
            Self::GainScaleOutOfRange { field, index } => {
                write!(
                    f,
                    "{field}[{index}] must lie within [0.0, {JOINT_GAIN_SCALE_MAX}]"
                )
            }
        }
    }
}

impl std::error::Error for PolicyConfigError {}

impl PolicyConfig {
    /// Number of active joints enabled in `active_mask` (`1..=16` once validated).
    #[inline]
    #[must_use]
    pub const fn active_joint_count(&self) -> usize {
        self.active_mask.count_ones() as usize
    }

    /// Expected flat observation vector length (`9 + 3 * active_joint_count`).
    #[inline]
    #[must_use]
    pub const fn obs_dim(&self) -> usize {
        BASE_OBS_LEN + 3 * self.active_joint_count()
    }

    /// Returns `true` iff joint bit `index` (`0..MAX_JOINTS`) is enabled in `active_mask`.
    #[inline]
    #[must_use]
    pub const fn is_joint_active(&self, index: usize) -> bool {
        index < MAX_JOINTS && (self.active_mask & (1u16 << index)) != 0
    }

    /// Validates all fields of this configuration before any model is loaded or run.
    pub fn validate(&self) -> Result<(), PolicyConfigError> {
        if self.active_mask == 0 {
            return Err(PolicyConfigError::EmptyActiveMask);
        }
        if !self.action_clip.is_finite() || self.action_clip <= 0.0 {
            return Err(PolicyConfigError::InvalidActionClip);
        }
        for i in 0..MAX_JOINTS {
            for (field, val) in [
                ("q_default_rad", self.q_default_rad[i]),
                ("q_min_rad", self.q_min_rad[i]),
                ("q_max_rad", self.q_max_rad[i]),
                ("action_scale", self.action_scale[i]),
                ("kp_scale", self.kp_scale[i]),
                ("kd_scale", self.kd_scale[i]),
            ] {
                if !val.is_finite() {
                    return Err(PolicyConfigError::NonFiniteArrayField { field, index: i });
                }
            }
            if !self.is_joint_active(i) {
                continue;
            }
            if self.q_min_rad[i] < -JOINT_POS_MAX_RAD || self.q_max_rad[i] > JOINT_POS_MAX_RAD {
                return Err(PolicyConfigError::JointLimitOutOfWireRange { index: i });
            }
            if !(self.q_min_rad[i] <= self.q_default_rad[i]
                && self.q_default_rad[i] <= self.q_max_rad[i])
            {
                return Err(PolicyConfigError::InvalidJointLimitOrder { index: i });
            }
            if self.action_scale[i] < 0.0 {
                return Err(PolicyConfigError::NegativeActionScale { index: i });
            }
            if !(0.0..=JOINT_GAIN_SCALE_MAX).contains(&self.kp_scale[i]) {
                return Err(PolicyConfigError::GainScaleOutOfRange {
                    field: "kp_scale",
                    index: i,
                });
            }
            if !(0.0..=JOINT_GAIN_SCALE_MAX).contains(&self.kd_scale[i]) {
                return Err(PolicyConfigError::GainScaleOutOfRange {
                    field: "kd_scale",
                    index: i,
                });
            }
        }
        Ok(())
    }

    /// Parses and validates a JSON policy configuration string.
    pub fn from_json_str(json: &str) -> Result<Self, PolicyLoadError> {
        let cfg: Self = serde_json::from_str(json).map_err(PolicyLoadError::ConfigJson)?;
        cfg.validate().map_err(PolicyLoadError::ConfigInvalid)?;
        Ok(cfg)
    }

    /// Reads, parses, and validates a JSON policy configuration file from disk.
    pub fn from_json_path(path: impl AsRef<Path>) -> Result<Self, PolicyLoadError> {
        let text = std::fs::read_to_string(path).map_err(PolicyLoadError::Io)?;
        Self::from_json_str(&text)
    }
}

/// Errors encountered while loading or validating a policy configuration or ONNX model.
#[derive(Debug)]
pub enum PolicyLoadError {
    Io(std::io::Error),
    ConfigJson(serde_json::Error),
    ConfigInvalid(PolicyConfigError),
    OnnxParse(String),
    InputCountMismatch {
        expected: usize,
        actual: usize,
    },
    OutputCountMismatch {
        expected: usize,
        actual: usize,
    },
    InputDatumTypeMismatch {
        actual: String,
    },
    InputShapeMismatch {
        expected: Vec<usize>,
        actual: String,
    },
    OutputDatumTypeMismatch {
        actual: String,
    },
    OutputShapeMismatch {
        expected: Vec<usize>,
        actual: String,
    },
}

impl fmt::Display for PolicyLoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(err) => write!(f, "policy I/O error: {err}"),
            Self::ConfigJson(err) => write!(f, "policy config JSON error: {err}"),
            Self::ConfigInvalid(err) => write!(f, "invalid policy config: {err}"),
            Self::OnnxParse(msg) => write!(f, "ONNX model load/optimize failed: {msg}"),
            Self::InputCountMismatch { expected, actual } => {
                write!(
                    f,
                    "ONNX input count mismatch: expected {expected}, got {actual}"
                )
            }
            Self::OutputCountMismatch { expected, actual } => {
                write!(
                    f,
                    "ONNX output count mismatch: expected {expected}, got {actual}"
                )
            }
            Self::InputDatumTypeMismatch { actual } => {
                write!(
                    f,
                    "ONNX declared input datum type mismatch: expected f32, got {actual}"
                )
            }
            Self::InputShapeMismatch { expected, actual } => {
                write!(
                    f,
                    "ONNX declared input shape mismatch: expected {expected:?}, got {actual}"
                )
            }
            Self::OutputDatumTypeMismatch { actual } => {
                write!(
                    f,
                    "ONNX output datum type mismatch: expected f32, got {actual}"
                )
            }
            Self::OutputShapeMismatch { expected, actual } => {
                write!(
                    f,
                    "ONNX output shape mismatch: expected {expected:?}, got {actual}"
                )
            }
        }
    }
}

impl std::error::Error for PolicyLoadError {}

/// Runtime fail-closed error returned on an invalid policy tick.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PolicyError {
    NonFiniteAttitude,
    DegenerateQuaternion,
    NonFiniteBodyRates,
    NonFiniteTwist,
    MissingActiveJoints { expected: u16, actual: u16 },
    ActiveJointFault { joint_index: u8, fault_code: u8 },
    NonFiniteJointFeedback { joint_index: u8 },
    PreviousActionLengthMismatch { expected: usize, actual: usize },
    NonFinitePreviousAction,
    NonFiniteObservation,
    InferenceFailed(String),
    OutputShapeMismatch { expected: usize, actual: usize },
    NonFiniteModelOutput,
    NonFiniteScaledTarget { joint_index: u8 },
    WireQuantizationFailed,
}

impl PolicyError {
    /// Stable short machine-readable rejection tag suitable for `.mcap` / Foxglove logs.
    #[must_use]
    pub const fn tag(&self) -> &'static str {
        match self {
            Self::NonFiniteAttitude => "non_finite_attitude",
            Self::DegenerateQuaternion => "degenerate_quaternion",
            Self::NonFiniteBodyRates => "non_finite_body_rates",
            Self::NonFiniteTwist => "non_finite_twist",
            Self::MissingActiveJoints { .. } => "missing_active_joints",
            Self::ActiveJointFault { .. } => "active_joint_fault",
            Self::NonFiniteJointFeedback { .. } => "non_finite_joint_feedback",
            Self::PreviousActionLengthMismatch { .. } => "prev_action_length_mismatch",
            Self::NonFinitePreviousAction => "non_finite_prev_action",
            Self::NonFiniteObservation => "non_finite_observation",
            Self::InferenceFailed(_) => "inference_failed",
            Self::OutputShapeMismatch { .. } => "output_shape_mismatch",
            Self::NonFiniteModelOutput => "non_finite_model_output",
            Self::NonFiniteScaledTarget { .. } => "non_finite_scaled_target",
            Self::WireQuantizationFailed => "wire_quantization_failed",
        }
    }
}

impl fmt::Display for PolicyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteAttitude => write!(f, "non-finite quat_wxyz"),
            Self::DegenerateQuaternion => write!(f, "quat_wxyz norm_sq below threshold"),
            Self::NonFiniteBodyRates => write!(f, "non-finite body_rates_rad_s"),
            Self::NonFiniteTwist => write!(f, "non-finite commanded twist"),
            Self::MissingActiveJoints { expected, actual } => write!(
                f,
                "joint telemetry active_mask 0x{actual:04x} misses configured bits 0x{expected:04x}"
            ),
            Self::ActiveJointFault {
                joint_index,
                fault_code,
            } => write!(
                f,
                "active joint {joint_index} reported fault code 0x{fault_code:02x}"
            ),
            Self::NonFiniteJointFeedback { joint_index } => {
                write!(f, "non-finite joint feedback at index {joint_index}")
            }
            Self::PreviousActionLengthMismatch { expected, actual } => write!(
                f,
                "previous action length mismatch: expected {expected}, got {actual}"
            ),
            Self::NonFinitePreviousAction => write!(f, "non-finite previous action"),
            Self::NonFiniteObservation => write!(f, "non-finite observation vector"),
            Self::InferenceFailed(msg) => write!(f, "ONNX inference failed: {msg}"),
            Self::OutputShapeMismatch { expected, actual } => {
                write!(
                    f,
                    "model output length mismatch: expected {expected}, got {actual}"
                )
            }
            Self::NonFiniteModelOutput => write!(f, "non-finite model output tensor"),
            Self::NonFiniteScaledTarget { joint_index } => {
                write!(
                    f,
                    "non-finite scaled joint target at index {joint_index} before clamping"
                )
            }
            Self::WireQuantizationFailed => {
                write!(f, "LeggedJointTargets::from_physical rejected targets")
            }
        }
    }
}

impl std::error::Error for PolicyError {}

/// Converts a 3-axis body FRD vector `(+X fwd, +Y right, +Z down)` once into MJX-facing body FLU
/// `(+X fwd, +Y left, +Z up)` via `(+x, -y, -z)`.
#[inline]
#[must_use]
pub fn frd_to_flu_vec3(frd: [f32; 3]) -> [f32; 3] {
    [clean_zero(frd[0]), clean_zero(-frd[1]), clean_zero(-frd[2])]
}

/// Projects NED downward unit gravity `[0, 0, +1]` through `f64`-normalized FRD->NED `quat_wxyz`
/// into body FRD and converts once with `(+x, -y, -z)` into MJX-facing FLU (`[0, 0, -1]` level).
///
/// Rejects non-finite quaternions and near-zero norms (`norm_sq < QUAT_NORM_MIN_SQ`) instead of
/// falling back to identity.
pub fn project_gravity_flu(quat_wxyz: [f32; 4]) -> Result<[f32; 3], PolicyError> {
    if !quat_wxyz.iter().all(|v| v.is_finite()) {
        return Err(PolicyError::NonFiniteAttitude);
    }
    let w = f64::from(quat_wxyz[0]);
    let x = f64::from(quat_wxyz[1]);
    let y = f64::from(quat_wxyz[2]);
    let z = f64::from(quat_wxyz[3]);
    let n2 = w * w + x * x + y * y + z * z;
    if !n2.is_finite() || n2 < QUAT_NORM_MIN_SQ {
        return Err(PolicyError::DegenerateQuaternion);
    }
    let inv = 1.0 / n2.sqrt();
    let nw = w * inv;
    let nx = x * inv;
    let ny = y * inv;
    let nz = z * inv;

    // R(q)^T * [0, 0, +1]^T in body FRD:
    let gx_frd = (2.0 * (nx * nz - nw * ny)) as f32;
    let gy_frd = (2.0 * (ny * nz + nw * nx)) as f32;
    let gz_frd = (nw * nw - nx * nx - ny * ny + nz * nz) as f32;
    let g_flu = frd_to_flu_vec3([gx_frd, gy_frd, gz_frd]);
    if !g_flu.iter().all(|v| v.is_finite()) {
        return Err(PolicyError::NonFiniteAttitude);
    }
    Ok(g_flu)
}

/// Assembled finite-checked proprioceptive observation in MJX-facing FLU + true joint space.
#[derive(Debug, Clone, PartialEq)]
pub struct PolicyObservation {
    pub gravity_flu: [f32; 3],
    pub body_rates_flu: [f32; 3],
    pub twist_flu: [f32; 3],
    pub q_delta_rad: Vec<f32>,
    pub dq_rad_s: Vec<f32>,
    pub prev_action: Vec<f32>,
    pub flat: Vec<f32>,
}

/// Validates that `joint_telemetry` covers every configured active bit of `config.active_mask`
/// and reports zero fault codes across all active joints.
pub fn validate_joint_telemetry(
    config: &PolicyConfig,
    joint_telemetry: &JointTelemetry,
) -> Result<(), PolicyError> {
    if (joint_telemetry.active_mask & config.active_mask) != config.active_mask {
        return Err(PolicyError::MissingActiveJoints {
            expected: config.active_mask,
            actual: joint_telemetry.active_mask,
        });
    }
    for (i, &fault_code) in joint_telemetry.fault.iter().enumerate() {
        if config.is_joint_active(i) && fault_code != 0 {
            return Err(PolicyError::ActiveJointFault {
                joint_index: i as u8,
                fault_code,
            });
        }
    }
    Ok(())
}

/// Assembles and finite-checks one `[9 + 3*N]` MJX-facing FLU observation vector across ascending
/// active bits of `config.active_mask`.
pub fn assemble_observation(
    config: &PolicyConfig,
    quat_wxyz: [f32; 4],
    body_rates_frd: [f32; 3],
    twist_frd: CommandedTwist,
    joint_telemetry: &JointTelemetry,
    prev_action: &[f32],
) -> Result<PolicyObservation, PolicyError> {
    let n = config.active_joint_count();
    if prev_action.len() != n {
        return Err(PolicyError::PreviousActionLengthMismatch {
            expected: n,
            actual: prev_action.len(),
        });
    }
    if !prev_action.iter().all(|v| v.is_finite()) {
        return Err(PolicyError::NonFinitePreviousAction);
    }
    validate_joint_telemetry(config, joint_telemetry)?;

    let gravity_flu = project_gravity_flu(quat_wxyz)?;
    if !body_rates_frd.iter().all(|v| v.is_finite()) {
        return Err(PolicyError::NonFiniteBodyRates);
    }
    let body_rates_flu = frd_to_flu_vec3(body_rates_frd);

    if !twist_frd.is_finite() {
        return Err(PolicyError::NonFiniteTwist);
    }
    let twist_flu = frd_to_flu_vec3([twist_frd.vx_m_s, twist_frd.vy_m_s, twist_frd.yaw_rate_rad_s]);

    let q_meas = joint_telemetry.pos_rad();
    let dq_meas = joint_telemetry.vel_rad_s();
    let mut q_delta_rad = Vec::with_capacity(n);
    let mut dq_rad_s = Vec::with_capacity(n);
    for i in 0..MAX_JOINTS {
        if !config.is_joint_active(i) {
            continue;
        }
        let q_delta = q_meas[i] - config.q_default_rad[i];
        let dq = dq_meas[i];
        if !q_delta.is_finite() {
            return Err(PolicyError::NonFiniteJointFeedback {
                joint_index: i as u8,
            });
        }
        q_delta_rad.push(clean_zero(q_delta));
        dq_rad_s.push(clean_zero(dq));
    }

    let prev_vec: Vec<f32> = prev_action.iter().copied().map(clean_zero).collect();
    let mut flat = Vec::with_capacity(BASE_OBS_LEN + 3 * n);
    flat.extend_from_slice(&gravity_flu);
    flat.extend_from_slice(&body_rates_flu);
    flat.extend_from_slice(&twist_flu);
    flat.extend_from_slice(&q_delta_rad);
    flat.extend_from_slice(&dq_rad_s);
    flat.extend_from_slice(&prev_vec);

    if !flat.iter().all(|v| v.is_finite()) {
        return Err(PolicyError::NonFiniteObservation);
    }

    Ok(PolicyObservation {
        gravity_flu,
        body_rates_flu,
        twist_flu,
        q_delta_rad,
        dq_rad_s,
        prev_action: prev_vec,
        flat,
    })
}

/// Decoded policy action and wire-packed `LeggedJointTargets`.
#[derive(Debug, Clone, PartialEq)]
pub struct DecodedAction {
    pub raw_action: Vec<f32>,
    pub clamped_action: Vec<f32>,
    pub q_target_rad: [f32; MAX_JOINTS],
    pub targets: LeggedJointTargets,
}

/// Validates finiteness of raw outputs and scaled targets *before* clipping/limiting, clips finite
/// actions to `±action_clip`, clamps finite targets to `[q_min_rad, q_max_rad]` (leaving inactive
/// bits zeroed), and packs `LeggedJointTargets::from_physical`.
pub fn decode_and_pack_action(
    config: &PolicyConfig,
    raw_action: &[f32],
) -> Result<DecodedAction, PolicyError> {
    let n = config.active_joint_count();
    if raw_action.len() != n {
        return Err(PolicyError::OutputShapeMismatch {
            expected: n,
            actual: raw_action.len(),
        });
    }
    if !raw_action.iter().all(|v| v.is_finite()) {
        return Err(PolicyError::NonFiniteModelOutput);
    }

    let mut clamped_action = Vec::with_capacity(n);
    for &raw in raw_action {
        clamped_action.push(clean_zero(
            raw.clamp(-config.action_clip, config.action_clip),
        ));
    }

    let mut q_target_rad = [0.0f32; MAX_JOINTS];
    let vel_rad_s = [0.0f32; MAX_JOINTS];
    let trq_nm = [0.0f32; MAX_JOINTS];
    let mut kp_scale = [0.0f32; MAX_JOINTS];
    let mut kd_scale = [0.0f32; MAX_JOINTS];

    let mut k = 0usize;
    for i in 0..MAX_JOINTS {
        if !config.is_joint_active(i) {
            continue;
        }
        let scaled = config.action_scale[i] * clamped_action[k];
        let unclamped = config.q_default_rad[i] + scaled;
        if !unclamped.is_finite() {
            return Err(PolicyError::NonFiniteScaledTarget {
                joint_index: i as u8,
            });
        }
        q_target_rad[i] = clean_zero(unclamped.clamp(config.q_min_rad[i], config.q_max_rad[i]));
        kp_scale[i] = config.kp_scale[i];
        kd_scale[i] = config.kd_scale[i];
        k += 1;
    }

    let targets = LeggedJointTargets::from_physical(
        config.active_mask,
        &q_target_rad,
        &vel_rad_s,
        &trq_nm,
        &kp_scale,
        &kd_scale,
    )
    .ok_or(PolicyError::WireQuantizationFailed)?;

    Ok(DecodedAction {
        raw_action: raw_action.to_vec(),
        clamped_action,
        q_target_rad,
        targets,
    })
}

/// Complete output of one successful policy step.
#[derive(Debug, Clone, PartialEq)]
pub struct PolicyStepOutput {
    pub observation: PolicyObservation,
    pub raw_action: Vec<f32>,
    pub clamped_action: Vec<f32>,
    pub q_target_rad: [f32; MAX_JOINTS],
    pub targets: LeggedJointTargets,
}

/// Fail-closed step diagnostics retaining any assembled observation or raw model output for
/// recording before clearing policy state.
#[derive(Debug, Clone, PartialEq)]
pub struct PolicyStepFailure {
    pub error: PolicyError,
    pub observation: Option<Box<PolicyObservation>>,
    pub raw_action: Option<Vec<f32>>,
}

type RunnablePlan = std::sync::Arc<TypedRunnableModel>;

/// Deterministic pure-Rust `tract-onnx` policy runner maintaining per-tick `prev_action` history.
pub struct PolicyRunner {
    config: PolicyConfig,
    plan: RunnablePlan,
    prev_action: Vec<f32>,
}

impl fmt::Debug for PolicyRunner {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PolicyRunner")
            .field(
                "active_mask",
                &format_args!("0x{:04x}", self.config.active_mask),
            )
            .field("obs_dim", &self.config.obs_dim())
            .field("action_dim", &self.config.active_joint_count())
            .finish_non_exhaustive()
    }
}

fn validate_declared_value_info(
    vi: &tract_onnx::pb::ValueInfoProto,
    expected_shape: &[usize],
    is_input: bool,
) -> Result<(), PolicyLoadError> {
    use tract_onnx::pb::{
        tensor_proto::DataType, tensor_shape_proto::dimension::Value as DimVal,
        type_proto::Value as TypeVal,
    };

    let Some(TypeVal::TensorType(tensor_type)) = vi.r#type.as_ref().and_then(|t| t.value.as_ref())
    else {
        return Err(if is_input {
            PolicyLoadError::InputDatumTypeMismatch {
                actual: "missing_tensor_type".to_string(),
            }
        } else {
            PolicyLoadError::OutputDatumTypeMismatch {
                actual: "missing_tensor_type".to_string(),
            }
        });
    };

    if tensor_type.elem_type != i32::from(DataType::Float as u8) {
        let actual = format!("elem_type({})", tensor_type.elem_type);
        return Err(if is_input {
            PolicyLoadError::InputDatumTypeMismatch { actual }
        } else {
            PolicyLoadError::OutputDatumTypeMismatch { actual }
        });
    }

    let Some(shape) = tensor_type.shape.as_ref() else {
        return Err(if is_input {
            PolicyLoadError::InputShapeMismatch {
                expected: expected_shape.to_vec(),
                actual: "missing_shape".to_string(),
            }
        } else {
            PolicyLoadError::OutputShapeMismatch {
                expected: expected_shape.to_vec(),
                actual: "missing_shape".to_string(),
            }
        });
    };

    let mut actual_dims = Vec::with_capacity(shape.dim.len());
    let mut rendered_dims = Vec::with_capacity(shape.dim.len());
    let mut all_static = true;
    for dim in &shape.dim {
        match dim.value.as_ref() {
            Some(DimVal::DimValue(v)) => match usize::try_from(*v) {
                Ok(u) => {
                    actual_dims.push(u);
                    rendered_dims.push(u.to_string());
                }
                Err(_) => {
                    all_static = false;
                    rendered_dims.push(v.to_string());
                }
            },
            Some(DimVal::DimParam(sym)) => {
                all_static = false;
                rendered_dims.push(format!("sym({sym})"));
            }
            None => {
                all_static = false;
                rendered_dims.push("?".to_string());
            }
        }
    }

    if !all_static || actual_dims.as_slice() != expected_shape {
        let actual = format!("[{}]", rendered_dims.join(", "));
        return Err(if is_input {
            PolicyLoadError::InputShapeMismatch {
                expected: expected_shape.to_vec(),
                actual,
            }
        } else {
            PolicyLoadError::OutputShapeMismatch {
                expected: expected_shape.to_vec(),
                actual,
            }
        });
    }

    Ok(())
}

impl PolicyRunner {
    /// Loads and optimizes an `.onnx` model from disk, validating `config` and declared + inferred
    /// static `[1, obs_dim]` -> `[1, action_dim]` `f32` tensor shapes before returning.
    pub fn from_onnx_path(
        onnx_path: impl AsRef<Path>,
        config: PolicyConfig,
    ) -> Result<Self, PolicyLoadError> {
        let bytes = std::fs::read(onnx_path).map_err(PolicyLoadError::Io)?;
        Self::from_onnx_bytes(&bytes, config)
    }

    /// Loads and optimizes an `.onnx` model from memory, validating `config` and declared + inferred
    /// static `[1, obs_dim]` -> `[1, action_dim]` `f32` tensor shapes before returning.
    pub fn from_onnx_bytes(bytes: &[u8], config: PolicyConfig) -> Result<Self, PolicyLoadError> {
        config.validate().map_err(PolicyLoadError::ConfigInvalid)?;
        let obs_dim = config.obs_dim();
        let action_dim = config.active_joint_count();
        let expected_input_shape = [1usize, obs_dim];
        let expected_output_shape = [1usize, action_dim];

        // Inspect raw ONNX ValueInfo declarations BEFORE specialization/optimization so
        // symbolic dims, mismatched widths/batches, or non-f32 declared types are never
        // silently overwritten or ignored.
        let mut proto_cursor = Cursor::new(bytes);
        let proto = tract_onnx::onnx()
            .proto_model_for_read(&mut proto_cursor)
            .map_err(|e| PolicyLoadError::OnnxParse(e.to_string()))?;
        let graph = proto
            .graph
            .as_ref()
            .ok_or_else(|| PolicyLoadError::OnnxParse("ONNX model missing graph".to_string()))?;
        let init_names: std::collections::HashSet<&str> =
            graph.initializer.iter().map(|t| t.name.as_str()).collect();
        let declared_inputs: Vec<&tract_onnx::pb::ValueInfoProto> = graph
            .input
            .iter()
            .filter(|vi| !init_names.contains(vi.name.as_str()))
            .collect();
        if declared_inputs.len() != 1 {
            return Err(PolicyLoadError::InputCountMismatch {
                expected: 1,
                actual: declared_inputs.len(),
            });
        }
        if graph.output.len() != 1 {
            return Err(PolicyLoadError::OutputCountMismatch {
                expected: 1,
                actual: graph.output.len(),
            });
        }
        validate_declared_value_info(declared_inputs[0], &expected_input_shape, true)?;
        validate_declared_value_info(&graph.output[0], &expected_output_shape, false)?;

        let model = tract_onnx::onnx()
            .model_for_proto_model(&proto)
            .map_err(|e| PolicyLoadError::OnnxParse(e.to_string()))?;

        if model.inputs.len() != 1 {
            return Err(PolicyLoadError::InputCountMismatch {
                expected: 1,
                actual: model.inputs.len(),
            });
        }
        if model.outputs.len() != 1 {
            return Err(PolicyLoadError::OutputCountMismatch {
                expected: 1,
                actual: model.outputs.len(),
            });
        }

        let optimized = model
            .with_input_fact(
                0,
                InferenceFact::dt_shape(f32::datum_type(), tvec!(1usize, obs_dim)),
            )
            .map_err(|e| PolicyLoadError::OnnxParse(e.to_string()))?
            .into_optimized()
            .map_err(|e| PolicyLoadError::OnnxParse(e.to_string()))?;

        let out_fact = optimized
            .output_fact(0)
            .map_err(|e| PolicyLoadError::OnnxParse(e.to_string()))?;
        if out_fact.datum_type != f32::datum_type() {
            return Err(PolicyLoadError::OutputDatumTypeMismatch {
                actual: format!("{:?}", out_fact.datum_type),
            });
        }
        let actual_shape: Vec<usize> = out_fact
            .shape
            .as_concrete()
            .map(<[usize]>::to_vec)
            .unwrap_or_default();
        if actual_shape.as_slice() != expected_output_shape {
            return Err(PolicyLoadError::OutputShapeMismatch {
                expected: expected_output_shape.to_vec(),
                actual: format!("{actual_shape:?}"),
            });
        }

        let plan = optimized
            .into_runnable()
            .map_err(|e| PolicyLoadError::OnnxParse(e.to_string()))?;

        Ok(Self {
            config,
            plan,
            prev_action: vec![0.0; action_dim],
        })
    }

    #[inline]
    #[must_use]
    pub const fn config(&self) -> &PolicyConfig {
        &self.config
    }

    #[inline]
    #[must_use]
    pub fn prev_action(&self) -> &[f32] {
        &self.prev_action
    }

    /// Zeroes stored `prev_action` history (invoked automatically on any fail-closed tick or on
    /// external reset/reboot).
    pub fn reset(&mut self) {
        self.prev_action.fill(0.0);
    }

    /// Restores a previously captured `prev_action` slice (used when a speculative nonzero-twist
    /// inference expires during inference and must be suppressed before staging).
    pub fn restore_prev_action(&mut self, saved: &[f32]) {
        if saved.len() == self.prev_action.len() {
            self.prev_action.copy_from_slice(saved);
        } else {
            self.reset();
        }
    }

    /// Runs one deterministic policy inference step. On any validation, inference, non-finite, or
    /// packing failure, zeroes `prev_action` before returning `Err`; retains clipped `prev_action`
    /// only when the full step succeeds.
    pub fn step(
        &mut self,
        quat_wxyz: [f32; 4],
        body_rates_frd: [f32; 3],
        twist_frd: CommandedTwist,
        joint_telemetry: &JointTelemetry,
    ) -> Result<PolicyStepOutput, PolicyStepFailure> {
        let observation = match assemble_observation(
            &self.config,
            quat_wxyz,
            body_rates_frd,
            twist_frd,
            joint_telemetry,
            &self.prev_action,
        ) {
            Ok(obs) => obs,
            Err(error) => {
                self.reset();
                return Err(PolicyStepFailure {
                    error,
                    observation: None,
                    raw_action: None,
                });
            }
        };

        let obs_dim = self.config.obs_dim();
        let input_tensor = match Tensor::from_shape(&[1usize, obs_dim], &observation.flat) {
            Ok(t) => t,
            Err(err) => {
                self.reset();
                return Err(PolicyStepFailure {
                    error: PolicyError::InferenceFailed(err.to_string()),
                    observation: Some(Box::new(observation)),
                    raw_action: None,
                });
            }
        };

        let outputs = match self.plan.run(tvec!(input_tensor.into())) {
            Ok(out) => out,
            Err(err) => {
                self.reset();
                return Err(PolicyStepFailure {
                    error: PolicyError::InferenceFailed(err.to_string()),
                    observation: Some(Box::new(observation)),
                    raw_action: None,
                });
            }
        };

        let Some(first_out) = outputs.first() else {
            self.reset();
            return Err(PolicyStepFailure {
                error: PolicyError::InferenceFailed("model returned zero outputs".to_string()),
                observation: Some(Box::new(observation)),
                raw_action: None,
            });
        };

        let raw_action: Vec<f32> = match first_out.to_plain_array_view::<f32>() {
            Ok(view) => view.iter().copied().collect(),
            Err(err) => {
                self.reset();
                return Err(PolicyStepFailure {
                    error: PolicyError::InferenceFailed(err.to_string()),
                    observation: Some(Box::new(observation)),
                    raw_action: None,
                });
            }
        };

        let decoded = match decode_and_pack_action(&self.config, &raw_action) {
            Ok(dec) => dec,
            Err(error) => {
                self.reset();
                return Err(PolicyStepFailure {
                    error,
                    observation: Some(Box::new(observation)),
                    raw_action: Some(raw_action),
                });
            }
        };

        self.prev_action.copy_from_slice(&decoded.clamped_action);
        Ok(PolicyStepOutput {
            observation,
            raw_action: decoded.raw_action,
            clamped_action: decoded.clamped_action,
            q_target_rad: decoded.q_target_rad,
            targets: decoded.targets,
        })
    }
}
