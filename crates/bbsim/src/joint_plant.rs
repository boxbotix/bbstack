// SPDX-License-Identifier: Apache-2.0 OR MIT

//! `200 Hz` `JointBus` plant interface, fixed `XL430` / `moteus` wire model conventions, and
//! deterministic actuator runner fixture for [`crate::VirtualReflexNode`].
//!
//! Provenance: `XL430-W250-T` single-turn tick quantization reuses Tier-1 Apache-2.0
//! `ROBOTIS-GIT/DynamixelSDK`-derived `bbdxl` helpers; `moteus` `30 kHz` FOC PD + feedforward
//! torque semantics follow Tier-1 Apache-2.0 `mjbots/moteus` register conventions. Zero GPLv3.

use std::fmt;

use bbcore::{
    JointAxisTarget, JointBus, JointBusCommand, JointBusTelemetry, JointOutputMode,
    STANDARD_GRAVITY_M_S2,
};
use bbwire::{JOINT_POS_MAX_RAD, JOINT_TRQ_MAX_NM, JOINT_VEL_MAX_RAD_S, MAX_JOINTS};

/// Exact dyadic `2^-20 = (1/1024)^2` minimum valid quaternion norm-squared threshold, matching
/// `bbcore::mixer` and `bbpolicy`.
pub const PLANT_QUAT_NORM_MIN_SQ: f64 = 0.000_000_953_674_316_406_25;

/// Nominal `200 Hz` `JointBus` cycle period (`5_000 us` = `5` ticks at `1 kHz`).
pub const JOINT_BUS_PERIOD_US: u64 = 5_000;

/// Fixed `XL430-W250-T` fixture parameters (runner-owned; never sent on the UDP wire).
pub const XL430_FIXTURE_KP_NM_PER_RAD: f64 = 8.0;
pub const XL430_FIXTURE_KD_NM_S_PER_RAD: f64 = 0.25;
pub const XL430_FIXTURE_MAX_TORQUE_NM: f64 = 1.4;
pub const XL430_FIXTURE_MAX_SPEED_RAD_S: f64 = 6.0;
pub const XL430_FIXTURE_INERTIA_KG_M2: f64 = 0.015;
pub const XL430_FIXTURE_VISCOUS_NM_S_PER_RAD: f64 = 0.04;
pub const XL430_FIXTURE_VBUS_MV: [u16; 2] = [11_400, 0];

/// Fixed `moteus` `30 kHz` FOC fixture parameters (runner-owned; never sent on the UDP wire).
pub const MOTEUS_FIXTURE_KP_BASE_NM_PER_RAD: f64 = 40.0;
pub const MOTEUS_FIXTURE_KD_BASE_NM_S_PER_RAD: f64 = 1.5;
pub const MOTEUS_FIXTURE_MAX_TORQUE_NM: f64 = 18.0;
pub const MOTEUS_FIXTURE_FOC_HZ: u64 = 30_000;
pub const MOTEUS_FIXTURE_INERTIA_KG_M2: f64 = 0.025;
pub const MOTEUS_FIXTURE_VISCOUS_NM_S_PER_RAD: f64 = 0.06;
pub const MOTEUS_FIXTURE_VBUS_MV: [u16; 2] = [19_500, 19_500];

/// Base-body inertial state reported by a multibody [`JointPlant`] alongside [`JointBusTelemetry`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlantImuState {
    pub sample_mcu_us: u64,
    pub read_ok: bool,
    pub quat_wxyz: [f32; 4],
    pub body_rates_rad_s: [f32; 3],
    pub accel_body_m_s2: [f32; 3],
    pub temp_c: f32,
}

impl PlantImuState {
    /// Level, stationary body-FRD IMU sample (`quat = [1,0,0,0]`, `accel = [0,0,-g]`, `25 °C`).
    #[must_use]
    pub const fn level_stationary(sample_mcu_us: u64) -> Self {
        Self {
            sample_mcu_us,
            read_ok: true,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            body_rates_rad_s: [0.0; 3],
            accel_body_m_s2: [0.0, 0.0, -STANDARD_GRAVITY_M_S2],
            temp_c: 25.0,
        }
    }

    /// Returns `true` iff `read_ok` is set, every floating-point field is finite, and `quat_wxyz`
    /// norm-squared meets [`PLANT_QUAT_NORM_MIN_SQ`].
    #[must_use]
    pub fn is_valid_sample(&self) -> bool {
        self.read_ok
            && is_valid_imu_values(
                self.quat_wxyz,
                self.body_rates_rad_s,
                self.accel_body_m_s2,
                self.temp_c,
            )
    }
}

/// Validates finite IMU arrays and non-degenerate quaternion norm-squared (`>= 2^-20`).
#[must_use]
pub(crate) fn is_valid_imu_values(
    quat_wxyz: [f32; 4],
    body_rates_rad_s: [f32; 3],
    accel_body_m_s2: [f32; 3],
    temp_c: f32,
) -> bool {
    if !quat_wxyz.iter().all(|v| v.is_finite())
        || !body_rates_rad_s.iter().all(|v| v.is_finite())
        || !accel_body_m_s2.iter().all(|v| v.is_finite())
        || !temp_c.is_finite()
    {
        return false;
    }
    let norm_sq = quat_wxyz
        .iter()
        .map(|&v| {
            let x = f64::from(v);
            x * x
        })
        .sum::<f64>();
    norm_sq.is_finite() && norm_sq >= PLANT_QUAT_NORM_MIN_SQ
}

/// Typed fail-closed error returned by [`JointPlant`] and [`crate::UdpJointPlant`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum JointPlantError {
    DomainMismatch,
    NonLeggedDomain,
    NonLoopbackAddress,
    Transport(String),
    Timeout,
    InvalidFrame,
    SequenceMismatch { expected: u64, got: u64 },
    SimTimeMismatch { expected_us: u64, got_us: u64 },
    InvalidFeedback,
}

impl fmt::Display for JointPlantError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::DomainMismatch => write!(f, "supervisor config domain does not match node"),
            Self::NonLeggedDomain => write!(f, "joint plant requires Biped or Quadruped domain"),
            Self::NonLoopbackAddress => write!(f, "UDP joint plant requires loopback addresses"),
            Self::Transport(msg) => write!(f, "joint plant transport error: {msg}"),
            Self::Timeout => write!(f, "joint plant step timed out"),
            Self::InvalidFrame => write!(f, "invalid joint plant wire frame"),
            Self::SequenceMismatch { expected, got } => {
                write!(
                    f,
                    "joint plant sequence mismatch: expected {expected}, got {got}"
                )
            }
            Self::SimTimeMismatch {
                expected_us,
                got_us,
            } => write!(
                f,
                "joint plant sim_time_us mismatch: expected {expected_us}, got {got_us}"
            ),
            Self::InvalidFeedback => write!(f, "invalid or out-of-range joint plant feedback"),
        }
    }
}

impl std::error::Error for JointPlantError {}

/// Fixed actuator model tag carried on the lockstep UDP stepper wire (no tuning parameters).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActuatorModel {
    /// `ROBOTIS DYNAMIXEL XL430-W250-T` single-turn position servo (`0..=4095`, `2048 = 0 rad`),
    /// ignoring `vel_rad_s`, `tau_ff_nm`, `kp_scale`, and `kd_scale` and reporting `trq_nm = 0.0`.
    Xl430PositionServo = 0,
    /// `mjbots/moteus` `30 kHz` internal FOC PD + feedforward torque impedance controller,
    /// reporting applied `trq_nm` and dual-rail `vbus_mv`.
    MoteusFocImpedance = 1,
}

impl ActuatorModel {
    #[inline]
    #[must_use]
    pub const fn as_byte(self) -> u8 {
        self as u8
    }

    #[inline]
    #[must_use]
    pub const fn from_byte(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Xl430PositionServo),
            1 => Some(Self::MoteusFocImpedance),
            _ => None,
        }
    }
}

/// Applies the `XL430-W250-T` fixed wire command convention:
/// - Quantizes every active target's `pos_rad` via [`bbdxl::xl430_rad_to_ticks`] and
///   [`bbdxl::xl430_ticks_to_rad`].
/// - Zeroes `vel_rad_s`, `tau_ff_nm`, `kp_scale`, and `kd_scale` on all axes.
/// - Fails closed to [`JointBusCommand::torque_off`] if `mode == TorqueOff`, `active_mask == 0`,
///   or any active joint's `pos_rad` is non-finite or outside single-turn `XL430` bounds.
#[must_use]
pub fn sanitize_xl430_command(cmd: &JointBusCommand) -> JointBusCommand {
    if cmd.mode == JointOutputMode::TorqueOff || cmd.active_mask == 0 {
        return JointBusCommand::torque_off();
    }
    let mut targets = [JointAxisTarget::ZERO; MAX_JOINTS];
    for (idx, dst) in targets.iter_mut().enumerate() {
        if (cmd.active_mask & (1u16 << idx)) != 0 {
            let Ok(ticks) = bbdxl::xl430_rad_to_ticks(cmd.targets[idx].pos_rad) else {
                return JointBusCommand::torque_off();
            };
            let Ok(quantized_rad) = bbdxl::xl430_ticks_to_rad(ticks as i32) else {
                return JointBusCommand::torque_off();
            };
            *dst = JointAxisTarget {
                pos_rad: quantized_rad,
                vel_rad_s: 0.0,
                tau_ff_nm: 0.0,
                kp_scale: 0.0,
                kd_scale: 0.0,
            };
        }
    }
    JointBusCommand {
        mode: JointOutputMode::ImpedanceControl,
        active_mask: cmd.active_mask,
        targets,
    }
}

/// Single-interface multibody plant seam extending [`bbcore::JointBus`].
///
/// At each `200 Hz` bus cycle, [`crate::VirtualReflexNode`] calls [`JointBus::write_command`],
/// advances the plant via [`Self::step_plant`] to obtain base IMU state, and reads the resulting
/// joint snapshot exclusively through [`JointBus::read_telemetry`].
pub trait JointPlant: JointBus<Error = JointPlantError> + Send + fmt::Debug {
    fn step_plant(&mut self, now_us: u64, dt_us: u64) -> Result<PlantImuState, JointPlantError>;
}

/// Deterministic mock-runner actuator fixture implementing the fixed `XL430` position-servo and
/// `moteus` `30 kHz` FOC PD+torque impedance calculations for loopback UDP testing.
#[derive(Debug, Clone)]
pub struct JointActuatorFixture {
    model: ActuatorModel,
    active_mask: u16,
    sim_time_us: u64,
    pos_rad: [f64; MAX_JOINTS],
    vel_rad_s: [f64; MAX_JOINTS],
    last_trq_nm: [f32; MAX_JOINTS],
    vbus_mv: [u16; 2],
    temp_c: [i8; MAX_JOINTS],
    fault: [u8; MAX_JOINTS],
}

impl JointActuatorFixture {
    /// Creates a deterministic runner fixture initialized at rest at `initial_pos_rad`.
    #[must_use]
    pub fn new(model: ActuatorModel, active_mask: u16, initial_pos_rad: [f32; MAX_JOINTS]) -> Self {
        let mut pos_rad = [0.0f64; MAX_JOINTS];
        for (idx, dst) in pos_rad.iter_mut().enumerate() {
            if (active_mask & (1u16 << idx)) != 0 && initial_pos_rad[idx].is_finite() {
                *dst = f64::from(initial_pos_rad[idx].clamp(-JOINT_POS_MAX_RAD, JOINT_POS_MAX_RAD));
            }
        }
        let vbus_mv = match model {
            ActuatorModel::Xl430PositionServo => XL430_FIXTURE_VBUS_MV,
            ActuatorModel::MoteusFocImpedance => MOTEUS_FIXTURE_VBUS_MV,
        };
        Self {
            model,
            active_mask,
            sim_time_us: 0,
            pos_rad,
            vel_rad_s: [0.0; MAX_JOINTS],
            last_trq_nm: [0.0; MAX_JOINTS],
            vbus_mv,
            temp_c: [30; MAX_JOINTS],
            fault: [0; MAX_JOINTS],
        }
    }

    #[inline]
    #[must_use]
    pub const fn model(&self) -> ActuatorModel {
        self.model
    }

    #[inline]
    #[must_use]
    pub const fn sim_time_us(&self) -> u64 {
        self.sim_time_us
    }

    /// Returns the current joint snapshot stamped at `uptime_us`.
    #[must_use]
    pub fn telemetry(&self, uptime_us: u64) -> JointBusTelemetry {
        let mut pos_rad = [0.0f32; MAX_JOINTS];
        let mut vel_rad_s = [0.0f32; MAX_JOINTS];
        let mut trq_nm = [0.0f32; MAX_JOINTS];
        for idx in 0..MAX_JOINTS {
            if (self.active_mask & (1u16 << idx)) != 0 {
                pos_rad[idx] =
                    (self.pos_rad[idx] as f32).clamp(-JOINT_POS_MAX_RAD, JOINT_POS_MAX_RAD);
                vel_rad_s[idx] =
                    (self.vel_rad_s[idx] as f32).clamp(-JOINT_VEL_MAX_RAD_S, JOINT_VEL_MAX_RAD_S);
                trq_nm[idx] = match self.model {
                    ActuatorModel::Xl430PositionServo => 0.0,
                    ActuatorModel::MoteusFocImpedance => {
                        self.last_trq_nm[idx].clamp(-JOINT_TRQ_MAX_NM, JOINT_TRQ_MAX_NM)
                    }
                };
            }
        }
        JointBusTelemetry {
            uptime_us,
            active_mask: self.active_mask,
            pos_rad,
            vel_rad_s,
            trq_nm,
            vbus_mv: self.vbus_mv,
            temp_c: self.temp_c,
            fault: self.fault,
        }
    }

    /// Advances the deterministic joint fixture by `dt_us` microseconds under `cmd`, returning
    /// `(sim_time_us, JointBusTelemetry, PlantImuState)`.
    pub fn step(
        &mut self,
        cmd: &JointBusCommand,
        now_us: u64,
        dt_us: u64,
    ) -> (u64, JointBusTelemetry, PlantImuState) {
        self.sim_time_us = self.sim_time_us.saturating_add(dt_us);
        if dt_us == 0 {
            return (
                self.sim_time_us,
                self.telemetry(now_us),
                PlantImuState::level_stationary(now_us),
            );
        }

        match self.model {
            ActuatorModel::Xl430PositionServo => self.step_xl430(cmd, dt_us),
            ActuatorModel::MoteusFocImpedance => self.step_moteus(cmd, dt_us),
        }

        (
            self.sim_time_us,
            self.telemetry(now_us),
            PlantImuState::level_stationary(now_us),
        )
    }

    fn step_xl430(&mut self, cmd: &JointBusCommand, dt_us: u64) {
        let clean = sanitize_xl430_command(cmd);
        let substeps = dt_us.div_ceil(1_000).max(1);
        let dt_s = (dt_us as f64 * 1e-6) / (substeps as f64);
        self.last_trq_nm = [0.0; MAX_JOINTS];

        for idx in 0..MAX_JOINTS {
            let bit = 1u16 << idx;
            if (self.active_mask & bit) == 0 {
                continue;
            }
            let powered =
                clean.mode == JointOutputMode::ImpedanceControl && (clean.active_mask & bit) != 0;
            let q_des = f64::from(clean.targets[idx].pos_rad);
            let mut q = self.pos_rad[idx];
            let mut dq = self.vel_rad_s[idx];
            for _ in 0..substeps {
                let tau = if powered {
                    (XL430_FIXTURE_KP_NM_PER_RAD * (q_des - q) - XL430_FIXTURE_KD_NM_S_PER_RAD * dq)
                        .clamp(-XL430_FIXTURE_MAX_TORQUE_NM, XL430_FIXTURE_MAX_TORQUE_NM)
                } else {
                    0.0
                };
                let ddq =
                    (tau - XL430_FIXTURE_VISCOUS_NM_S_PER_RAD * dq) / XL430_FIXTURE_INERTIA_KG_M2;
                dq += ddq * dt_s;
                if powered {
                    dq = dq.clamp(
                        -XL430_FIXTURE_MAX_SPEED_RAD_S,
                        XL430_FIXTURE_MAX_SPEED_RAD_S,
                    );
                } else {
                    dq = dq.clamp(
                        -f64::from(JOINT_VEL_MAX_RAD_S),
                        f64::from(JOINT_VEL_MAX_RAD_S),
                    );
                }
                q = (q + dq * dt_s).clamp(-core::f64::consts::PI, core::f64::consts::PI);
            }
            self.pos_rad[idx] = q;
            self.vel_rad_s[idx] = dq;
        }
    }

    fn step_moteus(&mut self, cmd: &JointBusCommand, dt_us: u64) {
        // 30 kHz inner FOC rate: 150 substeps per 5_000 us bus cycle.
        let substeps = (dt_us.saturating_mul(MOTEUS_FIXTURE_FOC_HZ))
            .div_ceil(1_000_000)
            .max(1);
        let dt_s = (dt_us as f64 * 1e-6) / (substeps as f64);

        for idx in 0..MAX_JOINTS {
            let bit = 1u16 << idx;
            if (self.active_mask & bit) == 0 {
                self.last_trq_nm[idx] = 0.0;
                continue;
            }
            let t = cmd.targets[idx];
            let powered = cmd.mode == JointOutputMode::ImpedanceControl
                && (cmd.active_mask & bit) != 0
                && t.pos_rad.is_finite()
                && t.vel_rad_s.is_finite()
                && t.tau_ff_nm.is_finite()
                && t.kp_scale.is_finite()
                && t.kd_scale.is_finite();
            let q_des = f64::from(t.pos_rad);
            let dq_des = f64::from(t.vel_rad_s);
            let tau_ff = f64::from(t.tau_ff_nm);
            let kp = MOTEUS_FIXTURE_KP_BASE_NM_PER_RAD * f64::from(t.kp_scale.clamp(0.0, 2.0));
            let kd = MOTEUS_FIXTURE_KD_BASE_NM_S_PER_RAD * f64::from(t.kd_scale.clamp(0.0, 2.0));

            let mut q = self.pos_rad[idx];
            let mut dq = self.vel_rad_s[idx];
            let mut applied_tau = 0.0f64;
            for _ in 0..substeps {
                applied_tau = if powered {
                    (kp * (q_des - q) + kd * (dq_des - dq) + tau_ff)
                        .clamp(-MOTEUS_FIXTURE_MAX_TORQUE_NM, MOTEUS_FIXTURE_MAX_TORQUE_NM)
                } else {
                    0.0
                };
                let ddq = (applied_tau - MOTEUS_FIXTURE_VISCOUS_NM_S_PER_RAD * dq)
                    / MOTEUS_FIXTURE_INERTIA_KG_M2;
                dq = (dq + ddq * dt_s).clamp(
                    -f64::from(JOINT_VEL_MAX_RAD_S),
                    f64::from(JOINT_VEL_MAX_RAD_S),
                );
                q = (q + dq * dt_s)
                    .clamp(-f64::from(JOINT_POS_MAX_RAD), f64::from(JOINT_POS_MAX_RAD));
            }
            self.pos_rad[idx] = q;
            self.vel_rad_s[idx] = dq;
            self.last_trq_nm[idx] = if powered { applied_tau as f32 } else { 0.0 };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MASK_4DOF: u16 = 0b0000_0000_0010_1101;

    // spec: sitl-physics / Fixed `XL430` and `moteus` `30 kHz` actuator model conventions and runner fixture (`bbsim::joint_plant`)
    #[test]
    fn xl430_quantizes_via_bbdxl_ignores_vel_tau_gains_reports_zero_torque_and_fails_closed_on_invalid_goal()
     {
        let target_rad = 0.42f32;
        let expected_ticks = bbdxl::xl430_rad_to_ticks(target_rad).unwrap();
        let expected_q = bbdxl::xl430_ticks_to_rad(expected_ticks as i32).unwrap();

        let mut cmd_plain = JointBusCommand {
            mode: JointOutputMode::ImpedanceControl,
            active_mask: MASK_4DOF,
            targets: [JointAxisTarget::ZERO; MAX_JOINTS],
        };
        let mut cmd_noisy = cmd_plain;
        for idx in [0usize, 2, 3, 5] {
            cmd_plain.targets[idx] = JointAxisTarget {
                pos_rad: target_rad,
                vel_rad_s: 0.0,
                tau_ff_nm: 0.0,
                kp_scale: 0.0,
                kd_scale: 0.0,
            };
            cmd_noisy.targets[idx] = JointAxisTarget {
                pos_rad: target_rad,
                vel_rad_s: 12.0,
                tau_ff_nm: 25.0,
                kp_scale: 2.0,
                kd_scale: 2.0,
            };
        }

        // Wire sanitization matches bbdxl ticks and zeroes vel/tau_ff/gains identically.
        let san_plain = sanitize_xl430_command(&cmd_plain);
        let san_noisy = sanitize_xl430_command(&cmd_noisy);
        assert_eq!(san_plain, san_noisy);
        for idx in [0usize, 2, 3, 5] {
            assert_eq!(san_plain.targets[idx].pos_rad, expected_q);
            assert_eq!(san_plain.targets[idx].vel_rad_s, 0.0);
            assert_eq!(san_plain.targets[idx].tau_ff_nm, 0.0);
            assert_eq!(san_plain.targets[idx].kp_scale, 0.0);
            assert_eq!(san_plain.targets[idx].kd_scale, 0.0);
        }

        // Stepping both commands produces bit-identical joint trajectories and exact 0.0 torque.
        let mut fix_a =
            JointActuatorFixture::new(ActuatorModel::Xl430PositionServo, MASK_4DOF, [0.0; 16]);
        let mut fix_b =
            JointActuatorFixture::new(ActuatorModel::Xl430PositionServo, MASK_4DOF, [0.0; 16]);
        let mut last_a = JointBusTelemetry::empty();
        let mut last_b = JointBusTelemetry::empty();
        for step in 1..=100u64 {
            let now = step * JOINT_BUS_PERIOD_US;
            let (t_a, jt_a, _) = fix_a.step(&cmd_plain, now, JOINT_BUS_PERIOD_US);
            let (t_b, jt_b, _) = fix_b.step(&cmd_noisy, now, JOINT_BUS_PERIOD_US);
            assert_eq!(t_a, step * JOINT_BUS_PERIOD_US);
            assert_eq!(t_a, t_b);
            assert_eq!(jt_a, jt_b);
            assert_eq!(jt_a.trq_nm, [0.0; MAX_JOINTS]);
            assert_eq!(jt_a.vbus_mv, XL430_FIXTURE_VBUS_MV);
            last_a = jt_a;
            last_b = jt_b;
        }
        assert_eq!(last_a, last_b);
        for idx in [0usize, 2, 3, 5] {
            assert!(
                (last_a.pos_rad[idx] - expected_q).abs() < 0.02,
                "joint {idx} did not converge toward quantized {expected_q}: got {}",
                last_a.pos_rad[idx]
            );
        }

        // Out-of-range XL430 goal (> +pi), NaN, and empty active_mask fail closed to TorqueOff (0 W).
        let mut bad_cmd = cmd_plain;
        bad_cmd.targets[2].pos_rad = 4.0;
        assert_eq!(
            sanitize_xl430_command(&bad_cmd),
            JointBusCommand::torque_off()
        );
        bad_cmd.targets[2].pos_rad = f32::NAN;
        assert_eq!(
            sanitize_xl430_command(&bad_cmd),
            JointBusCommand::torque_off()
        );
        let mut empty_mask_cmd = cmd_plain;
        empty_mask_cmd.active_mask = 0;
        assert_eq!(
            sanitize_xl430_command(&empty_mask_cmd),
            JointBusCommand::torque_off()
        );
        // Inactive joint carrying NaN is ignored and zeroed without faulting active joints.
        let mut inactive_nan = cmd_plain;
        inactive_nan.targets[1].pos_rad = f32::NAN;
        let san_inactive = sanitize_xl430_command(&inactive_nan);
        assert_eq!(san_inactive.mode, JointOutputMode::ImpedanceControl);
        assert_eq!(san_inactive.targets[1], JointAxisTarget::ZERO);

        // IMU validator rejects each non-finite field individually and enforces quaternion norm_sq >= 2^-20.
        assert!(is_valid_imu_values(
            [-1.0, 0.0, 0.0, 0.0],
            [0.0; 3],
            [0.0, 0.0, -9.81],
            25.0
        ));
        assert!(!is_valid_imu_values(
            [0.0005, 0.0, 0.0, 0.0],
            [0.0; 3],
            [0.0, 0.0, -9.81],
            25.0
        ));
        assert!(!is_valid_imu_values(
            [f32::NAN, 0.0, 0.0, 0.0],
            [0.0; 3],
            [0.0, 0.0, -9.81],
            25.0
        ));
        assert!(!is_valid_imu_values(
            [1.0, 0.0, 0.0, 0.0],
            [0.0, f32::INFINITY, 0.0],
            [0.0, 0.0, -9.81],
            25.0
        ));
        assert!(!is_valid_imu_values(
            [1.0, 0.0, 0.0, 0.0],
            [0.0; 3],
            [0.0, 0.0, f32::NEG_INFINITY],
            25.0
        ));
        assert!(!is_valid_imu_values(
            [1.0, 0.0, 0.0, 0.0],
            [0.0; 3],
            [0.0, 0.0, -9.81],
            f32::NAN
        ));

        // TorqueOff coasts under passive viscous damping with exact 0.0 reported torque.
        let prev_vel = fix_a.telemetry(500_000).vel_rad_s[0];
        let mut fast =
            JointActuatorFixture::new(ActuatorModel::Xl430PositionServo, MASK_4DOF, [0.0; 16]);
        let (_, jt_drive, _) = fast.step(&cmd_plain, 5_000, JOINT_BUS_PERIOD_US);
        assert!(jt_drive.vel_rad_s[0] > 0.0);
        let (_, jt_off, _) = fast.step(&JointBusCommand::torque_off(), 10_000, JOINT_BUS_PERIOD_US);
        assert!(jt_off.vel_rad_s[0].abs() < jt_drive.vel_rad_s[0].abs());
        assert_eq!(jt_off.trq_nm, [0.0; MAX_JOINTS]);
        let _ = prev_vel;
    }

    // spec: sitl-physics / Fixed `XL430` and `moteus` `30 kHz` actuator model conventions and runner fixture (`bbsim::joint_plant`)
    #[test]
    fn moteus_30khz_impedance_honors_tau_ff_and_gains_reports_applied_torque_and_zeroes_on_torque_off()
     {
        let mut fix =
            JointActuatorFixture::new(ActuatorModel::MoteusFocImpedance, MASK_4DOF, [0.0; 16]);
        let mut cmd = JointBusCommand {
            mode: JointOutputMode::ImpedanceControl,
            active_mask: MASK_4DOF,
            targets: [JointAxisTarget::ZERO; MAX_JOINTS],
        };
        // Joint 0: stiff PD + clamping check (40 * 2.0 * 1.0 + 15.0 = 95 N·m -> clamped to 18.0 N·m).
        cmd.targets[0] = JointAxisTarget {
            pos_rad: 1.0,
            vel_rad_s: 0.0,
            tau_ff_nm: 15.0,
            kp_scale: 2.0,
            kd_scale: 1.0,
        };
        // Joint 2: pure feedforward torque (kp=0, kd=0, tau_ff=3.5 N·m).
        cmd.targets[2] = JointAxisTarget {
            pos_rad: 0.0,
            vel_rad_s: 0.0,
            tau_ff_nm: 3.5,
            kp_scale: 0.0,
            kd_scale: 0.0,
        };
        // Joint 3: moderate PD tracking to 0.5 rad.
        cmd.targets[3] = JointAxisTarget {
            pos_rad: 0.5,
            vel_rad_s: 0.0,
            tau_ff_nm: 0.0,
            kp_scale: 1.0,
            kd_scale: 1.0,
        };

        let (sim_t, jt1, imu1) = fix.step(&cmd, 5_000, JOINT_BUS_PERIOD_US);
        assert_eq!(sim_t, 5_000);
        assert!(imu1.is_valid_sample());
        assert_eq!(jt1.vbus_mv, MOTEUS_FIXTURE_VBUS_MV);
        assert!(
            jt1.trq_nm[0] > 0.0 && jt1.trq_nm[0] <= MOTEUS_FIXTURE_MAX_TORQUE_NM as f32 + 1e-5,
            "joint 0 torque must stay clamped within ±18 N·m: {}",
            jt1.trq_nm[0]
        );
        assert!(
            (jt1.trq_nm[2] - 3.5).abs() < 1e-4,
            "pure feedforward joint 2 must report 3.5 N·m, got {}",
            jt1.trq_nm[2]
        );
        // Independent analytical check on joint 2 velocity under 3.5 N·m across 5 ms:
        // Without viscous drag: dv = (3.5 / 0.025) * 0.005 = 0.7 rad/s; with b=0.06, slightly under 0.7.
        assert!(jt1.vel_rad_s[2] > 0.65 && jt1.vel_rad_s[2] < 0.71);
        assert_eq!(jt1.trq_nm[1], 0.0); // inactive bit stays zero

        // Converge stiff joint 3 over 60 bus ticks (300 ms) with zero numerical blow-up.
        let mut last = jt1;
        for step in 2..=60u64 {
            let (_, jt, _) = fix.step(&cmd, step * JOINT_BUS_PERIOD_US, JOINT_BUS_PERIOD_US);
            last = jt;
        }
        assert!(
            (last.pos_rad[3] - 0.5).abs() < 0.01,
            "moteus joint 3 did not settle near 0.5 rad: {}",
            last.pos_rad[3]
        );

        // TorqueOff drops applied torque to exact 0.0 across all axes.
        let (_, jt_off, _) = fix.step(&JointBusCommand::torque_off(), 305_000, JOINT_BUS_PERIOD_US);
        assert_eq!(jt_off.trq_nm, [0.0; MAX_JOINTS]);

        // Mask intersection & per-field non-finite fail-closed checks on moteus:
        // Bit 1 is inactive in fixture; bit 5 is active in fixture but omitted from cmd.active_mask;
        // bit 2 gets each individual field set to NaN -> exact 0.0 torque.
        let mut mask_fix =
            JointActuatorFixture::new(ActuatorModel::MoteusFocImpedance, MASK_4DOF, [0.0; 16]);
        let mut partial_cmd = JointBusCommand {
            mode: JointOutputMode::ImpedanceControl,
            active_mask: (1u16 << 1) | (1u16 << 2),
            targets: [JointAxisTarget::ZERO; MAX_JOINTS],
        };
        partial_cmd.targets[1].tau_ff_nm = 5.0; // outside fixture mask -> ignored
        partial_cmd.targets[5].tau_ff_nm = 5.0; // outside cmd.active_mask -> ignored
        partial_cmd.targets[2].tau_ff_nm = 3.5;
        let (_, jt_mask, _) = mask_fix.step(&partial_cmd, 5_000, JOINT_BUS_PERIOD_US);
        assert_eq!(mask_fix.pos_rad[1], 0.0);
        assert_eq!(jt_mask.trq_nm[1], 0.0);
        assert_eq!(jt_mask.trq_nm[5], 0.0);
        assert!((jt_mask.trq_nm[2] - 3.5).abs() < 1e-4);

        for field_idx in 0..5 {
            let mut bad = partial_cmd;
            match field_idx {
                0 => bad.targets[2].pos_rad = f32::NAN,
                1 => bad.targets[2].vel_rad_s = f32::NAN,
                2 => bad.targets[2].tau_ff_nm = f32::NAN,
                3 => bad.targets[2].kp_scale = f32::NAN,
                _ => bad.targets[2].kd_scale = f32::NAN,
            }
            let (_, jt_bad, _) = mask_fix.step(&bad, 10_000, JOINT_BUS_PERIOD_US);
            assert_eq!(
                jt_bad.trq_nm[2], 0.0,
                "NaN field {field_idx} must zero torque"
            );
        }
    }

    // spec: sitl-physics / Fixed `XL430` and `moteus` `30 kHz` actuator model conventions and runner fixture (`bbsim::joint_plant`)
    #[test]
    fn moteus_5ms_constant_torque_transient_matches_closed_form_30khz_oracle_and_rejects_200hz() {
        // Independent closed-form analytical ODE and N=150 geometric-series recurrence for
        // J * ddq + b * dq = tau (constant tau = 3.5 N·m, J = 0.025, b = 0.06, T = 5 ms from rest):
        //   a = b / J = 2.4 s^-1, v_inf = tau / b = 58.333333... rad/s
        //   Continuous ODE: dq(T) = v_inf * (1 - exp(-a * T)) = 0.695816745 rad/s
        //                   q(T)  = v_inf * (T - (1 - exp(-a * T)) / a) = 0.001743025 rad
        //   1-substep (200 Hz) semi-implicit Euler yields dq = 0.700000 (+4.18e-3 err) and
        //   q = 0.003500 (+1.757e-3 err, 2x too large), failing both tight bounds below.
        let tau = 3.5f64;
        let j = MOTEUS_FIXTURE_INERTIA_KG_M2;
        let b = MOTEUS_FIXTURE_VISCOUS_NM_S_PER_RAD;
        let t_s = 0.005f64;
        let a = b / j;
        let v_inf = tau / b;

        let dq_ode = v_inf * (1.0 - (-a * t_s).exp());
        let q_ode = v_inf * (t_s - (1.0 - (-a * t_s).exp()) / a);

        // Exact closed-form geometric series for N = 150 substeps (30 kHz) of semi-implicit Euler:
        //   dq_k = v_inf * (1 - r^k), where r = 1 - a * dt
        //   q_N  = dt * sum_{k=1..=N} dq_k = dt * v_inf * (N - r * (1 - r^N) / (1 - r))
        let n = 150.0f64;
        let dt = t_s / n;
        let r = 1.0 - a * dt;
        let r_n = r.powi(150);
        let dq_30khz = v_inf * (1.0 - r_n);
        let q_30khz = dt * v_inf * (n - r * (1.0 - r_n) / (1.0 - r));

        let mut fix =
            JointActuatorFixture::new(ActuatorModel::MoteusFocImpedance, 0x0004, [0.0; 16]);
        let mut cmd = JointBusCommand {
            mode: JointOutputMode::ImpedanceControl,
            active_mask: 0x0004,
            targets: [JointAxisTarget::ZERO; MAX_JOINTS],
        };
        cmd.targets[2] = JointAxisTarget {
            pos_rad: 0.0,
            vel_rad_s: 0.0,
            tau_ff_nm: tau as f32,
            kp_scale: 0.0,
            kd_scale: 0.0,
        };

        let (_, jt, _) = fix.step(&cmd, JOINT_BUS_PERIOD_US, JOINT_BUS_PERIOD_US);
        let got_dq = f64::from(jt.vel_rad_s[2]);
        let got_q = f64::from(jt.pos_rad[2]);

        // Continuous ODE bounds (rejects 200 Hz by ~80x on velocity and ~100x on position).
        assert!(
            (got_dq - dq_ode).abs() < 5e-5,
            "5 ms transient velocity must match 30 kHz ODE ({dq_ode:.8}), got {got_dq:.8}"
        );
        assert!(
            (got_q - q_ode).abs() < 2e-5,
            "5 ms transient position must match 30 kHz ODE ({q_ode:.8}), got {got_q:.8}"
        );
        // Exact closed-form N=150 geometric-series recurrence parity (within f32 precision).
        assert!(
            (got_dq - dq_30khz).abs() < 1e-6,
            "velocity mismatch vs closed-form N=150 oracle ({dq_30khz:.8}): got {got_dq:.8}"
        );
        assert!(
            (got_q - q_30khz).abs() < 1e-6,
            "position mismatch vs closed-form N=150 oracle ({q_30khz:.8}): got {got_q:.8}"
        );
    }
}
