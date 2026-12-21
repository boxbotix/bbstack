// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]` true-joint-space [`JointBus`] contract and single-table
//! [`LeggedPostureSupervisor`] (`Biped` & `Quadruped`).
//!
//! All transitions follow rows `T0..T9` of the authoritative state transition table in
//! `openspec/changes/bbdxl-jointbus-164/design.md`. `LeggedPostureSupervisor` is the sole owner of
//! the `700 ms` damped cosine `P1_CROUCH_SAFE` descent timer; `CommandMux` runs zero legged crouch
//! timer and delegates crouch completion disarm via [`step_legged_reflex`].

use bbwire::{JOINT_GAIN_SCALE_MAX, JOINT_POS_MAX_RAD, MAX_JOINTS, VehicleDomain};

use crate::mux::{AutonomousAction, CommandMux, FailsafeAction, MuxCommand, MuxOutput};

/// Single-owner non-preemptible damped cosine crouch duration (`700 ms`).
pub const LEGGED_CROUCH_DURATION_US: u64 = 700_000;

/// Bipolar stick centering deadband (`|roll|, |pitch|, |yaw| <= 0.05`) gating every fresh
/// `Quadruped` `P1_KINEMATIC_STAND` entry.
pub const LEGGED_STAND_STICK_DEADBAND: f32 = 0.05;

/// Nominal single-rail 3S LiPo low-voltage cutoff (`10_200 mV` for Gate-1 PhoneBot).
pub const PHONEBOT_3S_VBUS_CUTOFF_MV: u16 = 10_200;

/// Nominal split-rail 20V DeWalt low-voltage cutoff (`15_300 mV` for Quadruped).
pub const QUADRUPED_20V_VBUS_CUTOFF_MV: u16 = 15_300;

/// Maximum per-joint angular speed (`0.08 rad/s`, matching `STATIONARY_MAX_GYRO_RAD_S`)
/// allowed for legged network arming when a [`JointBus`] is active.
pub const LEGGED_STATIONARY_JOINT_VEL_RAD_S: f32 = 0.08;

/// Maximum telemetry age (`20 ms`, matching `STATIONARY_IMU_MAX_AGE_US`) allowed for legged
/// zero-joint-velocity stationary gating.
pub const LEGGED_STATIONARY_MAX_AGE_US: u64 = 20_000;

/// Actuator energization mode issued over a [`JointBus`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum JointOutputMode {
    /// Disable motor FETs / torque (`0 W` draw).
    #[default]
    TorqueOff,
    /// Active closed-loop joint impedance / position tracking.
    ImpedanceControl,
}

/// True-joint-space setpoint for a single smart actuator axis.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct JointAxisTarget {
    pub pos_rad: f32,
    pub vel_rad_s: f32,
    pub tau_ff_nm: f32,
    pub kp_scale: f32,
    pub kd_scale: f32,
}

impl JointAxisTarget {
    pub const ZERO: Self = Self {
        pos_rad: 0.0,
        vel_rad_s: 0.0,
        tau_ff_nm: 0.0,
        kp_scale: 0.0,
        kd_scale: 0.0,
    };
}

/// Complete 16-axis true-joint-space command issued to a [`JointBus`] each tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointBusCommand {
    pub mode: JointOutputMode,
    pub active_mask: u16,
    pub targets: [JointAxisTarget; MAX_JOINTS],
}

impl Default for JointBusCommand {
    fn default() -> Self {
        Self::torque_off()
    }
}

impl JointBusCommand {
    /// Safe zero-power (`0 W`) command disabling torque across all 16 axes.
    #[must_use]
    pub const fn torque_off() -> Self {
        Self {
            mode: JointOutputMode::TorqueOff,
            active_mask: 0,
            targets: [JointAxisTarget::ZERO; MAX_JOINTS],
        }
    }
}

/// True-joint-space 16-axis telemetry snapshot returned by a [`JointBus`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointBusTelemetry {
    pub uptime_us: u64,
    pub active_mask: u16,
    pub pos_rad: [f32; MAX_JOINTS],
    pub vel_rad_s: [f32; MAX_JOINTS],
    pub trq_nm: [f32; MAX_JOINTS],
    pub vbus_mv: [u16; 2],
    pub temp_c: [i8; MAX_JOINTS],
    pub fault: [u8; MAX_JOINTS],
}

impl Default for JointBusTelemetry {
    fn default() -> Self {
        Self::empty()
    }
}

impl JointBusTelemetry {
    /// Fail-closed empty telemetry snapshot (`active_mask = 0`, `vbus_mv = [0, 0]`).
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            uptime_us: 0,
            active_mask: 0,
            pos_rad: [0.0; MAX_JOINTS],
            vel_rad_s: [0.0; MAX_JOINTS],
            trq_nm: [0.0; MAX_JOINTS],
            vbus_mv: [0; 2],
            temp_c: [0; MAX_JOINTS],
            fault: [0; MAX_JOINTS],
        }
    }

    /// Returns `true` iff every joint bit in non-zero `joint_mask` is present in `active_mask`,
    /// the telemetry timestamp is fresh (`0 <= now_us - uptime_us <= max_age_us`, failing closed
    /// on clock rollback), `max_abs_vel_rad_s` is finite and non-negative, and every masked joint
    /// reports a finite angular speed with `|vel_rad_s| <= max_abs_vel_rad_s`.
    #[must_use]
    pub fn is_stationary(
        &self,
        joint_mask: u16,
        max_abs_vel_rad_s: f32,
        now_us: u64,
        max_age_us: u64,
    ) -> bool {
        if joint_mask == 0
            || !max_abs_vel_rad_s.is_finite()
            || max_abs_vel_rad_s < 0.0
            || (self.active_mask & joint_mask) != joint_mask
        {
            return false;
        }
        let Some(age_us) = now_us.checked_sub(self.uptime_us) else {
            return false;
        };
        if age_us > max_age_us {
            return false;
        }
        for (idx, &vel) in self.vel_rad_s.iter().enumerate() {
            if (joint_mask & (1u16 << idx)) != 0
                && (!vel.is_finite() || vel.abs() > max_abs_vel_rad_s)
            {
                return false;
            }
        }
        true
    }
}

/// Hardware-neutral `#![no_std]` true-joint-space smart-actuator bus interface.
pub trait JointBus {
    type Error;

    /// Stages or writes a true-joint-space command to the bus.
    fn write_command(&mut self, cmd: &JointBusCommand) -> Result<(), Self::Error>;

    /// Reads the latest true-joint-space telemetry snapshot from the bus.
    fn read_telemetry(&mut self) -> Result<JointBusTelemetry, Self::Error>;
}

/// Configuration validation errors for [`LeggedSupervisorConfig`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeggedConfigError {
    UnsupportedDomain,
    InvalidVbusRails,
    InvalidVbusCutoff,
    EmptyJointMask,
    InvalidPostureAngle,
    InvalidGainScale,
}

/// Validated configuration for [`LeggedPostureSupervisor`].
///
/// Fields are private so external callers can only construct a configuration through
/// [`Self::new`] or a validated default constructor (`phonebot_biped_default`,
/// `quadruped_default`, `default_for_domain`).
///
/// ```compile_fail
/// use bbcore::LeggedSupervisorConfig;
/// let _bad = LeggedSupervisorConfig {
///     active_vbus_rails: 0,
///     ..LeggedSupervisorConfig::phonebot_biped_default()
/// };
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeggedSupervisorConfig {
    domain: VehicleDomain,
    active_vbus_rails: u8,
    vbus_cutoff_mv: u16,
    joint_mask: u16,
    q_belly_rest_rad: [f32; MAX_JOINTS],
    q_stand_neutral_rad: [f32; MAX_JOINTS],
    crouch_kp_scale: f32,
    crouch_kd_scale: f32,
    stand_kp_scale: f32,
    stand_kd_scale: f32,
}

impl LeggedSupervisorConfig {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        domain: VehicleDomain,
        active_vbus_rails: u8,
        vbus_cutoff_mv: u16,
        joint_mask: u16,
        q_belly_rest_rad: [f32; MAX_JOINTS],
        q_stand_neutral_rad: [f32; MAX_JOINTS],
        crouch_kp_scale: f32,
        crouch_kd_scale: f32,
        stand_kp_scale: f32,
        stand_kd_scale: f32,
    ) -> Result<Self, LeggedConfigError> {
        if !matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped) {
            return Err(LeggedConfigError::UnsupportedDomain);
        }
        if active_vbus_rails != 1 && active_vbus_rails != 2 {
            return Err(LeggedConfigError::InvalidVbusRails);
        }
        if vbus_cutoff_mv == 0 {
            return Err(LeggedConfigError::InvalidVbusCutoff);
        }
        if joint_mask == 0 {
            return Err(LeggedConfigError::EmptyJointMask);
        }
        for &q in q_belly_rest_rad.iter().chain(q_stand_neutral_rad.iter()) {
            if !q.is_finite() || q.abs() > JOINT_POS_MAX_RAD {
                return Err(LeggedConfigError::InvalidPostureAngle);
            }
        }
        for g in [
            crouch_kp_scale,
            crouch_kd_scale,
            stand_kp_scale,
            stand_kd_scale,
        ] {
            if !g.is_finite() || !(0.0..=JOINT_GAIN_SCALE_MAX).contains(&g) {
                return Err(LeggedConfigError::InvalidGainScale);
            }
        }
        Ok(Self {
            domain,
            active_vbus_rails,
            vbus_cutoff_mv,
            joint_mask,
            q_belly_rest_rad,
            q_stand_neutral_rad,
            crouch_kp_scale,
            crouch_kd_scale,
            stand_kp_scale,
            stand_kd_scale,
        })
    }

    /// Default 13-DoF Gate-1 `PhoneBot` `Biped` supervisor configuration (`1` active 3S rail,
    /// `10_200 mV` cutoff, `IDs 1..=13` mask `0x1FFF`).
    #[must_use]
    pub const fn phonebot_biped_default() -> Self {
        Self {
            domain: VehicleDomain::Biped,
            active_vbus_rails: 1,
            vbus_cutoff_mv: PHONEBOT_3S_VBUS_CUTOFF_MV,
            joint_mask: 0x1FFF,
            q_belly_rest_rad: [0.0; MAX_JOINTS],
            q_stand_neutral_rad: [0.0; MAX_JOINTS],
            crouch_kp_scale: 0.6,
            crouch_kd_scale: 1.8,
            stand_kp_scale: 1.0,
            stand_kd_scale: 1.0,
        }
    }

    /// Default 12-DoF `Quadruped` supervisor configuration (`2` active 20V split rails,
    /// `15_300 mV` cutoff, `12`-joint mask `0x0FFF`).
    #[must_use]
    pub const fn quadruped_default() -> Self {
        Self {
            domain: VehicleDomain::Quadruped,
            active_vbus_rails: 2,
            vbus_cutoff_mv: QUADRUPED_20V_VBUS_CUTOFF_MV,
            joint_mask: 0x0FFF,
            q_belly_rest_rad: [0.0; MAX_JOINTS],
            q_stand_neutral_rad: [0.0; MAX_JOINTS],
            crouch_kp_scale: 0.6,
            crouch_kd_scale: 1.8,
            stand_kp_scale: 1.0,
            stand_kd_scale: 1.0,
        }
    }

    /// Returns the validated default supervisor configuration for legged domains (`Biped`,
    /// `Quadruped`), or `None` for rigid domains.
    #[must_use]
    pub const fn default_for_domain(domain: VehicleDomain) -> Option<Self> {
        match domain {
            VehicleDomain::Biped => Some(Self::phonebot_biped_default()),
            VehicleDomain::Quadruped => Some(Self::quadruped_default()),
            VehicleDomain::Quadcopter | VehicleDomain::Rover | VehicleDomain::SurfaceBoat => None,
        }
    }

    #[inline]
    #[must_use]
    pub const fn domain(&self) -> VehicleDomain {
        self.domain
    }

    #[inline]
    #[must_use]
    pub const fn active_vbus_rails(&self) -> u8 {
        self.active_vbus_rails
    }

    #[inline]
    #[must_use]
    pub const fn vbus_cutoff_mv(&self) -> u16 {
        self.vbus_cutoff_mv
    }

    #[inline]
    #[must_use]
    pub const fn joint_mask(&self) -> u16 {
        self.joint_mask
    }

    #[inline]
    #[must_use]
    pub const fn q_belly_rest_rad(&self) -> &[f32; MAX_JOINTS] {
        &self.q_belly_rest_rad
    }

    #[inline]
    #[must_use]
    pub const fn q_stand_neutral_rad(&self) -> &[f32; MAX_JOINTS] {
        &self.q_stand_neutral_rad
    }

    #[inline]
    #[must_use]
    pub const fn crouch_kp_scale(&self) -> f32 {
        self.crouch_kp_scale
    }

    #[inline]
    #[must_use]
    pub const fn crouch_kd_scale(&self) -> f32 {
        self.crouch_kd_scale
    }

    #[inline]
    #[must_use]
    pub const fn stand_kp_scale(&self) -> f32 {
        self.stand_kp_scale
    }

    #[inline]
    #[must_use]
    pub const fn stand_kd_scale(&self) -> f32 {
        self.stand_kd_scale
    }
}

/// Authoritative phase of [`LeggedPostureSupervisor`] (rows `T0..T9`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeggedPosturePhase {
    Disarmed,
    ArmedIdle,
    Standing,
    CompanionActive,
    Crouching {
        start_us: u64,
        lock_until_disarm: bool,
    },
    FaultLatchedTorqueOff,
}

/// Deterministic per-tick output of [`LeggedPostureSupervisor::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeggedSupervisorOutput {
    pub command: JointBusCommand,
    pub phase: LeggedPosturePhase,
    pub vbus_cutoff_latched: bool,
    pub stand_continuity: bool,
    pub request_mux_disarm: bool,
}

/// Combined per-tick output of [`step_legged_reflex`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeggedReflexStep {
    pub mux_out: MuxOutput,
    pub supervisor_out: LeggedSupervisorOutput,
    pub mux_armed_after: bool,
}

/// Single-owner-timed legged posture and failsafe crouch supervisor obeying rows `T0..T9`.
///
/// Stepping is private. Joint output is produced only by [`step_legged_reflex`] and
/// [`crate::reflex::step_inputs_with_legged`], which consume the RC arm-low latch, apply
/// the effective-idle timer and reconcile mux disarm before returning.
///
/// ```compile_fail
/// use bbcore::{CommandMux, JointBusTelemetry, LeggedPostureSupervisor, LeggedSupervisorConfig};
/// let mut mux = CommandMux::for_domain(bbwire::VehicleDomain::Biped);
/// let mut sup = LeggedPostureSupervisor::new(LeggedSupervisorConfig::quadruped_default());
/// let out = mux.step(10_000);
/// let _ = sup.step(&out, false, &JointBusTelemetry::empty(), 10_000);
/// ```
///
/// ```compile_fail
/// use bbcore::{CommandMux, JointBusTelemetry, LeggedPostureSupervisor, LeggedSupervisorConfig};
/// let mut mux = CommandMux::for_domain(bbwire::VehicleDomain::Biped);
/// let mut sup = LeggedPostureSupervisor::new(LeggedSupervisorConfig::phonebot_biped_default());
/// let out = mux.step(10_000);
/// let _ = sup.step_for_domain(mux.domain(), &out, false, &JointBusTelemetry::empty(), 10_000);
/// ```
#[derive(Debug, Clone)]
pub struct LeggedPostureSupervisor {
    config: LeggedSupervisorConfig,
    phase: LeggedPosturePhase,
    vbus_cutoff_latched: bool,
    stand_continuity: bool,
    crouch_start_pos: [f32; MAX_JOINTS],
    last_commanded_pos: [f32; MAX_JOINTS],
}

impl LeggedPostureSupervisor {
    #[must_use]
    pub const fn new(config: LeggedSupervisorConfig) -> Self {
        let rest = config.q_belly_rest_rad;
        Self {
            config,
            phase: LeggedPosturePhase::Disarmed,
            vbus_cutoff_latched: false,
            stand_continuity: false,
            crouch_start_pos: rest,
            last_commanded_pos: rest,
        }
    }

    #[inline]
    #[must_use]
    pub const fn config(&self) -> &LeggedSupervisorConfig {
        &self.config
    }

    #[inline]
    #[must_use]
    pub const fn phase(&self) -> LeggedPosturePhase {
        self.phase
    }

    #[inline]
    #[must_use]
    pub const fn vbus_cutoff_latched(&self) -> bool {
        self.vbus_cutoff_latched
    }

    #[inline]
    #[must_use]
    pub const fn stand_continuity(&self) -> bool {
        self.stand_continuity
    }

    #[inline]
    fn active_rail_fault(&self, telemetry: &JointBusTelemetry) -> bool {
        let rails = self.config.active_vbus_rails as usize;
        if rails == 0 || rails > telemetry.vbus_mv.len() {
            return true;
        }
        let mut i = 0;
        while i < rails {
            if telemetry.vbus_mv[i] <= self.config.vbus_cutoff_mv {
                return true;
            }
            i += 1;
        }
        false
    }

    fn capture_crouch_start(&mut self, telemetry: &JointBusTelemetry) {
        let mut q0 = self.config.q_belly_rest_rad;
        let mut i = 0;
        while i < MAX_JOINTS {
            let bit = 1u16 << i;
            if (self.config.joint_mask & bit) != 0 {
                let measured = telemetry.pos_rad[i];
                if (telemetry.active_mask & bit) != 0
                    && measured.is_finite()
                    && measured.abs() <= JOINT_POS_MAX_RAD
                {
                    q0[i] = measured;
                } else {
                    q0[i] = self.last_commanded_pos[i];
                }
            }
            i += 1;
        }
        self.crouch_start_pos = q0;
    }

    fn evaluate_crouch_command(&mut self, dt_us: u64) -> JointBusCommand {
        let frac = (dt_us as f64 / LEGGED_CROUCH_DURATION_US as f64).clamp(0.0, 1.0);
        let s = 0.5 * (1.0 - num_traits::Float::cos(core::f64::consts::PI * frac));
        let mut targets = [JointAxisTarget::ZERO; MAX_JOINTS];
        let mut i = 0;
        while i < MAX_JOINTS {
            if (self.config.joint_mask & (1u16 << i)) != 0 {
                let q0 = f64::from(self.crouch_start_pos[i]);
                let q1 = f64::from(self.config.q_belly_rest_rad[i]);
                let q = (q0 + s * (q1 - q0)) as f32;
                let q = if q == 0.0 { 0.0 } else { q };
                self.last_commanded_pos[i] = q;
                targets[i] = JointAxisTarget {
                    pos_rad: q,
                    vel_rad_s: 0.0,
                    tau_ff_nm: 0.0,
                    kp_scale: self.config.crouch_kp_scale,
                    kd_scale: self.config.crouch_kd_scale,
                };
            }
            i += 1;
        }
        JointBusCommand {
            mode: JointOutputMode::ImpedanceControl,
            active_mask: self.config.joint_mask,
            targets,
        }
    }

    fn evaluate_stand_command(&mut self) -> JointBusCommand {
        let mut targets = [JointAxisTarget::ZERO; MAX_JOINTS];
        let mut i = 0;
        while i < MAX_JOINTS {
            if (self.config.joint_mask & (1u16 << i)) != 0 {
                let q = self.config.q_stand_neutral_rad[i];
                self.last_commanded_pos[i] = q;
                targets[i] = JointAxisTarget {
                    pos_rad: q,
                    vel_rad_s: 0.0,
                    tau_ff_nm: 0.0,
                    kp_scale: self.config.stand_kp_scale,
                    kd_scale: self.config.stand_kd_scale,
                };
            }
            i += 1;
        }
        JointBusCommand {
            mode: JointOutputMode::ImpedanceControl,
            active_mask: self.config.joint_mask,
            targets,
        }
    }

    fn start_crouch(
        &mut self,
        telemetry: &JointBusTelemetry,
        now_us: u64,
        lock_until_disarm: bool,
    ) -> LeggedSupervisorOutput {
        self.stand_continuity = false;
        self.capture_crouch_start(telemetry);
        self.phase = LeggedPosturePhase::Crouching {
            start_us: now_us,
            lock_until_disarm,
        };
        let command = self.evaluate_crouch_command(0);
        LeggedSupervisorOutput {
            command,
            phase: self.phase,
            vbus_cutoff_latched: self.vbus_cutoff_latched,
            stand_continuity: self.stand_continuity,
            request_mux_disarm: false,
        }
    }

    #[inline]
    fn torque_off_output(&self, request_mux_disarm: bool) -> LeggedSupervisorOutput {
        LeggedSupervisorOutput {
            command: JointBusCommand::torque_off(),
            phase: self.phase,
            vbus_cutoff_latched: self.vbus_cutoff_latched,
            stand_continuity: self.stand_continuity,
            request_mux_disarm,
        }
    }

    /// Evaluates one deterministic control tick after verifying `mux_domain == Some(self.config.domain)`.
    ///
    /// On any domain mismatch (e.g. a `Quadruped` supervisor paired with a reconfigured `Biped` or
    /// rigid `CommandMux`), fails closed before generating joint outputs: clears `stand_continuity`,
    /// emits `TorqueOff (0 W)`, and requests mux disarm whenever `mux_out.armed` is true (even when
    /// `rc_arm_low` is also set by a latched burst).
    fn step_for_domain(
        &mut self,
        mux_domain: Option<VehicleDomain>,
        mux_out: &MuxOutput,
        rc_arm_low: bool,
        telemetry: &JointBusTelemetry,
        now_us: u64,
    ) -> LeggedSupervisorOutput {
        if mux_domain != Some(self.config.domain) {
            self.stand_continuity = false;
            if !mux_out.armed {
                self.phase = LeggedPosturePhase::Disarmed;
                self.vbus_cutoff_latched = self.active_rail_fault(telemetry);
                return self.torque_off_output(false);
            }
            self.phase = LeggedPosturePhase::FaultLatchedTorqueOff;
            return self.torque_off_output(true);
        }
        self.step_unchecked(mux_out, rc_arm_low, telemetry, now_us)
    }

    /// Evaluates one deterministic control tick obeying transition table rows `T0..T9`.
    fn step_unchecked(
        &mut self,
        mux_out: &MuxOutput,
        rc_arm_low: bool,
        telemetry: &JointBusTelemetry,
        now_us: u64,
    ) -> LeggedSupervisorOutput {
        let rail_fault_now = self.active_rail_fault(telemetry);

        // Row T0: physical RC arm_switch_active == false hard veto OR disarmed mux cuts torque
        // to 0 W on the exact same tick in every phase. VBUS latch clears ONLY here when all
        // active rails are healthy (> vbus_cutoff_mv).
        if rc_arm_low || !mux_out.armed {
            self.phase = LeggedPosturePhase::Disarmed;
            self.stand_continuity = false;
            self.vbus_cutoff_latched = rail_fault_now;
            return self.torque_off_output(false);
        }

        // Latch VBUS fault across unloaded voltage rebound for the remainder of the armed cycle.
        self.vbus_cutoff_latched |= rail_fault_now;

        let crouch_fault_trigger = matches!(
            mux_out.command,
            MuxCommand::McuFailsafe(FailsafeAction::CrouchSafe | FailsafeAction::Disarm)
                | MuxCommand::CompanionAutonomous(AutonomousAction::Disarm)
        );

        // Rows T3 & T4: active non-preemptible 700 ms damped cosine crouch continuation.
        if let LeggedPosturePhase::Crouching {
            start_us,
            lock_until_disarm,
        } = self.phase
        {
            self.stand_continuity = false;
            let lock = lock_until_disarm || self.vbus_cutoff_latched || crouch_fault_trigger;
            match now_us.checked_sub(start_us) {
                Some(dt_us) if dt_us < LEGGED_CROUCH_DURATION_US => {
                    self.phase = LeggedPosturePhase::Crouching {
                        start_us,
                        lock_until_disarm: lock,
                    };
                    let command = self.evaluate_crouch_command(dt_us);
                    return LeggedSupervisorOutput {
                        command,
                        phase: self.phase,
                        vbus_cutoff_latched: self.vbus_cutoff_latched,
                        stand_continuity: self.stand_continuity,
                        request_mux_disarm: false,
                    };
                }
                Some(_) | None => {
                    // Row T4 (and fail-closed clock rollback): transition to TorqueOff (0 W).
                    let fault_lock = lock || now_us < start_us;
                    if fault_lock {
                        self.phase = LeggedPosturePhase::FaultLatchedTorqueOff;
                        return self.torque_off_output(true);
                    }
                    self.phase = LeggedPosturePhase::ArmedIdle;
                    return self.torque_off_output(false);
                }
            }
        }

        // Rows T1 & T2: active-rail VBUS cutoff latch while armed.
        if self.vbus_cutoff_latched {
            self.stand_continuity = false;
            if matches!(
                self.phase,
                LeggedPosturePhase::Standing | LeggedPosturePhase::CompanionActive
            ) {
                return self.start_crouch(telemetry, now_us, true);
            }
            self.phase = LeggedPosturePhase::FaultLatchedTorqueOff;
            return self.torque_off_output(true);
        }

        // Row T5: post-fault TorqueOff hold blocks all torque until a disarm + fresh arm cycle.
        if self.phase == LeggedPosturePhase::FaultLatchedTorqueOff {
            self.stand_continuity = false;
            return self.torque_off_output(true);
        }

        if self.phase == LeggedPosturePhase::Disarmed {
            self.phase = LeggedPosturePhase::ArmedIdle;
        }

        // Rows T5 & T6: McuFailsafe(CrouchSafe) or companion Disarm.
        if crouch_fault_trigger {
            self.stand_continuity = false;
            if matches!(
                self.phase,
                LeggedPosturePhase::Standing | LeggedPosturePhase::CompanionActive
            ) {
                return self.start_crouch(telemetry, now_us, true);
            }
            self.phase = LeggedPosturePhase::FaultLatchedTorqueOff;
            return self.torque_off_output(true);
        }

        match mux_out.command {
            // Rows T7 & T8: P1 DirectCrsfOverride.
            MuxCommand::DirectCrsfOverride(rc) => {
                let sticks_centered = rc.has_finite_axes()
                    && rc.roll_norm.abs() <= LEGGED_STAND_STICK_DEADBAND
                    && rc.pitch_norm.abs() <= LEGGED_STAND_STICK_DEADBAND
                    && rc.yaw_norm.abs() <= LEGGED_STAND_STICK_DEADBAND;
                if self.config.domain == VehicleDomain::Quadruped
                    && rc.aux_posture_stand
                    && (self.stand_continuity || sticks_centered)
                {
                    // Row T7: Quadruped P1_KINEMATIC_STAND holds q_stand_neutral steady.
                    self.phase = LeggedPosturePhase::Standing;
                    self.stand_continuity = true;
                    let command = self.evaluate_stand_command();
                    LeggedSupervisorOutput {
                        command,
                        phase: self.phase,
                        vbus_cutoff_latched: self.vbus_cutoff_latched,
                        stand_continuity: self.stand_continuity,
                        request_mux_disarm: false,
                    }
                } else {
                    // Row T8: Biped lockout, !aux_posture_stand, or denied !sticks_centered entry.
                    self.stand_continuity = false;
                    if matches!(
                        self.phase,
                        LeggedPosturePhase::Standing | LeggedPosturePhase::CompanionActive
                    ) {
                        self.start_crouch(telemetry, now_us, false)
                    } else {
                        self.phase = LeggedPosturePhase::ArmedIdle;
                        self.torque_off_output(false)
                    }
                }
            }
            // Row T9: P3 CompanionAutonomous (clears stand_continuity on every tick).
            MuxCommand::CompanionAutonomous(AutonomousAction::LeggedJointTargets(wire_targets))
                if (wire_targets.active_mask & self.config.joint_mask) != 0 =>
            {
                self.stand_continuity = false;
                let eff_mask = wire_targets.active_mask & self.config.joint_mask;
                let pos = wire_targets.pos_rad();
                let vel = wire_targets.vel_rad_s();
                let trq = wire_targets.trq_nm();
                let kp = wire_targets.kp_scale_f32();
                let kd = wire_targets.kd_scale_f32();
                let mut targets = [JointAxisTarget::ZERO; MAX_JOINTS];
                let mut i = 0;
                while i < MAX_JOINTS {
                    if (eff_mask & (1u16 << i)) != 0 {
                        self.last_commanded_pos[i] = pos[i];
                        targets[i] = JointAxisTarget {
                            pos_rad: pos[i],
                            vel_rad_s: vel[i],
                            tau_ff_nm: trq[i],
                            kp_scale: kp[i],
                            kd_scale: kd[i],
                        };
                    }
                    i += 1;
                }
                self.phase = LeggedPosturePhase::CompanionActive;
                LeggedSupervisorOutput {
                    command: JointBusCommand {
                        mode: JointOutputMode::ImpedanceControl,
                        active_mask: eff_mask,
                        targets,
                    },
                    phase: self.phase,
                    vbus_cutoff_latched: self.vbus_cutoff_latched,
                    stand_continuity: self.stand_continuity,
                    request_mux_disarm: false,
                }
            }
            // Row T9 (perch / hold / zero-mask idle) and any unexpected fallback.
            _ => {
                self.stand_continuity = false;
                if matches!(
                    self.phase,
                    LeggedPosturePhase::Standing | LeggedPosturePhase::CompanionActive
                ) {
                    self.start_crouch(telemetry, now_us, false)
                } else {
                    self.phase = LeggedPosturePhase::ArmedIdle;
                    self.torque_off_output(false)
                }
            }
        }
    }
}

/// Shared post-mux legged supervisor step used by [`step_legged_reflex`],
/// [`crate::reflex::step_inputs_with_legged`], `bbsim::VirtualReflexNode`, and `firmware/bbpilot`.
///
/// Steps `mux` without prematurely resetting the legged idle timer, enforces domain match +
/// rows `T0..T9` in `supervisor`, applies `request_mux_disarm` AND effective-idle `10 s` disarm
/// BEFORE reporting `mux_out` to callers so `mux_out.armed == mux.is_armed()` always holds.
pub(crate) fn step_legged_reflex_inner(
    mux: &mut CommandMux,
    supervisor: &mut LeggedPostureSupervisor,
    telemetry: &JointBusTelemetry,
    now_us: u64,
) -> (MuxOutput, LeggedSupervisorOutput) {
    let mut mux_out = mux.step_for_legged_supervisor(now_us);
    let latched_arm_low = mux.take_legged_rc_arm_low_latched();
    let rc_arm_low = mux.is_rc_arm_switch_low(now_us) || latched_arm_low;
    let mut supervisor_out =
        supervisor.step_for_domain(mux.domain(), &mux_out, rc_arm_low, telemetry, now_us);
    if supervisor_out.request_mux_disarm && mux.is_armed() {
        mux.note_legged_crouch_disarm();
        mux_out = mux.disarmed_fault_output();
    } else if mux.is_armed()
        && mux.update_legged_effective_idle(
            matches!(
                supervisor_out.phase,
                LeggedPosturePhase::ArmedIdle | LeggedPosturePhase::Disarmed
            ),
            now_us,
        )
    {
        mux_out.armed = false;
        mux_out.has_launched = false;
        supervisor_out =
            supervisor.step_for_domain(mux.domain(), &mux_out, rc_arm_low, telemetry, now_us);
    }
    (mux_out, supervisor_out)
}

/// Steps [`CommandMux`] and [`LeggedPostureSupervisor`] in lockstep so single-owner `700 ms`
/// fault-crouch completion, domain-mismatch rejection, and effective `10 s` idle auto-disarm
/// disarm `CommandMux` cleanly BEFORE returning state.
pub fn step_legged_reflex(
    mux: &mut CommandMux,
    supervisor: &mut LeggedPostureSupervisor,
    telemetry: &JointBusTelemetry,
    now_us: u64,
) -> LeggedReflexStep {
    let (mux_out, supervisor_out) = step_legged_reflex_inner(mux, supervisor, telemetry, now_us);
    LeggedReflexStep {
        mux_out,
        supervisor_out,
        mux_armed_after: mux.is_armed(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mux::{CrsfInput, RcLinkStatsTimeout};
    use crate::param::RcPolicy;
    use bbwire::{CompanionCommand, CompanionMode, LeggedJointTargets};

    struct MockJointBus {
        last_cmd: JointBusCommand,
        telemetry: JointBusTelemetry,
    }

    impl JointBus for MockJointBus {
        type Error = ();

        fn write_command(&mut self, cmd: &JointBusCommand) -> Result<(), Self::Error> {
            self.last_cmd = *cmd;
            Ok(())
        }

        fn read_telemetry(&mut self) -> Result<JointBusTelemetry, Self::Error> {
            Ok(self.telemetry)
        }
    }

    fn rc(
        t_us: u64,
        arm: bool,
        ovr: bool,
        stand: bool,
        roll: f32,
        pitch: f32,
        yaw: f32,
    ) -> CrsfInput {
        CrsfInput {
            last_frame_us: t_us,
            last_link_stats_us: t_us,
            link_stats_timeout: RcLinkStatsTimeout::Crsf300Ms,
            link_quality: 100,
            arm_switch_active: arm,
            override_switch_active: ovr,
            aux_posture_stand: stand,
            roll_norm: roll,
            pitch_norm: pitch,
            yaw_norm: yaw,
            throttle_norm: 0.5,
        }
    }

    fn cmd(seq: u32, t_us: u64, mode: CompanionMode) -> CompanionCommand {
        CompanionCommand {
            seq,
            mcu_session_nonce: 1,
            producer_mcu_us: t_us,
            source_age_us: 0,
            mode,
        }
    }

    fn active_targets(mask: u16, pos: f32) -> CompanionMode {
        CompanionMode::LeggedJointTargets(
            LeggedJointTargets::from_physical(
                mask,
                &[pos; MAX_JOINTS],
                &[0.1; MAX_JOINTS],
                &[0.5; MAX_JOINTS],
                &[1.0; MAX_JOINTS],
                &[0.8; MAX_JOINTS],
            )
            .unwrap(),
        )
    }

    fn telem(t_us: u64, mask: u16, pos: f32, vbus_mv: [u16; 2]) -> JointBusTelemetry {
        JointBusTelemetry {
            uptime_us: t_us,
            active_mask: mask,
            pos_rad: [pos; MAX_JOINTS],
            vel_rad_s: [0.0; MAX_JOINTS],
            trq_nm: [0.0; MAX_JOINTS],
            vbus_mv,
            temp_c: [25; MAX_JOINTS],
            fault: [0; MAX_JOINTS],
        }
    }

    fn quad_cfg() -> LeggedSupervisorConfig {
        LeggedSupervisorConfig::new(
            VehicleDomain::Quadruped,
            2,
            QUADRUPED_20V_VBUS_CUTOFF_MV,
            0x0FFF,
            [-0.8; MAX_JOINTS],
            [0.5; MAX_JOINTS],
            0.5,
            1.75,
            1.2,
            1.1,
        )
        .unwrap()
    }

    fn biped_cfg() -> LeggedSupervisorConfig {
        LeggedSupervisorConfig::new(
            VehicleDomain::Biped,
            1,
            PHONEBOT_3S_VBUS_CUTOFF_MV,
            0x1FFF,
            [-0.6; MAX_JOINTS],
            [0.4; MAX_JOINTS],
            0.6,
            1.8,
            1.0,
            1.0,
        )
        .unwrap()
    }

    // spec: dxl-bus / `#![no_std]` `JointBus` trait and single-table `LeggedPostureSupervisor` (`crates/bbcore/src/legged.rs`)
    #[test]
    fn config_validation_and_joint_bus_trait_roundtrip() {
        assert_eq!(
            LeggedSupervisorConfig::new(
                VehicleDomain::Quadcopter,
                1,
                10_200,
                0x0001,
                [0.0; MAX_JOINTS],
                [0.0; MAX_JOINTS],
                1.0,
                1.0,
                1.0,
                1.0
            ),
            Err(LeggedConfigError::UnsupportedDomain)
        );
        assert_eq!(
            LeggedSupervisorConfig::new(
                VehicleDomain::Biped,
                0,
                10_200,
                0x0001,
                [0.0; MAX_JOINTS],
                [0.0; MAX_JOINTS],
                1.0,
                1.0,
                1.0,
                1.0
            ),
            Err(LeggedConfigError::InvalidVbusRails)
        );
        assert_eq!(
            LeggedSupervisorConfig::new(
                VehicleDomain::Biped,
                3,
                10_200,
                0x0001,
                [0.0; MAX_JOINTS],
                [0.0; MAX_JOINTS],
                1.0,
                1.0,
                1.0,
                1.0
            ),
            Err(LeggedConfigError::InvalidVbusRails)
        );
        assert_eq!(
            LeggedSupervisorConfig::new(
                VehicleDomain::Biped,
                1,
                0,
                0x0001,
                [0.0; MAX_JOINTS],
                [0.0; MAX_JOINTS],
                1.0,
                1.0,
                1.0,
                1.0
            ),
            Err(LeggedConfigError::InvalidVbusCutoff)
        );
        assert_eq!(
            LeggedSupervisorConfig::new(
                VehicleDomain::Biped,
                1,
                10_200,
                0,
                [0.0; MAX_JOINTS],
                [0.0; MAX_JOINTS],
                1.0,
                1.0,
                1.0,
                1.0
            ),
            Err(LeggedConfigError::EmptyJointMask)
        );
        assert_eq!(
            LeggedSupervisorConfig::new(
                VehicleDomain::Biped,
                1,
                10_200,
                1,
                [f32::NAN; MAX_JOINTS],
                [0.0; MAX_JOINTS],
                1.0,
                1.0,
                1.0,
                1.0
            ),
            Err(LeggedConfigError::InvalidPostureAngle)
        );
        assert_eq!(
            LeggedSupervisorConfig::new(
                VehicleDomain::Biped,
                1,
                10_200,
                1,
                [0.0; MAX_JOINTS],
                [0.0; MAX_JOINTS],
                2.1,
                1.0,
                1.0,
                1.0
            ),
            Err(LeggedConfigError::InvalidGainScale)
        );

        let mut bus = MockJointBus {
            last_cmd: JointBusCommand::torque_off(),
            telemetry: telem(1_000, 0x1FFF, 0.25, [11_400, 0]),
        };
        let mut sup =
            LeggedPostureSupervisor::new(LeggedSupervisorConfig::phonebot_biped_default());
        let mut mux = CommandMux::for_domain(VehicleDomain::Biped);
        let t = bus.read_telemetry().unwrap();
        let step = step_legged_reflex(&mut mux, &mut sup, &t, 1_000);
        bus.write_command(&step.supervisor_out.command).unwrap();
        assert_eq!(bus.last_cmd.mode, JointOutputMode::TorqueOff);
    }

    // spec: dxl-bus / `#![no_std]` `JointBus` trait and single-table `LeggedPostureSupervisor` (`crates/bbcore/src/legged.rs`)
    #[test]
    fn non_preemptible_700ms_cosine_crouch_and_post_failsafe_rearm_lock() {
        let mut mux = CommandMux::with_rc_policy(VehicleDomain::Quadruped, RcPolicy::Optional);
        let mut sup = LeggedPostureSupervisor::new(quad_cfg());
        let healthy = telem(10_000, 0x0FFF, 1.2, [19_500, 19_400]);

        // Arm via RC override OFF with neutral HoldPosition, then enter CompanionActive.
        mux.update_companion_command(10_000, cmd(1, 10_000, CompanionMode::HoldPosition));
        mux.update_crsf(rc(10_000, false, false, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut mux, &mut sup, &healthy, 10_000);
        mux.update_crsf(rc(20_000, true, false, false, 0.0, 0.0, 0.0));
        let armed = step_legged_reflex(&mut mux, &mut sup, &healthy, 20_000);
        assert!(armed.mux_armed_after);
        assert_eq!(armed.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);

        mux.update_companion_command(30_000, cmd(2, 30_000, active_targets(0x0FFF, 1.2)));
        mux.update_crsf(rc(30_000, true, false, false, 0.0, 0.0, 0.0));
        let walk = step_legged_reflex(&mut mux, &mut sup, &healthy, 30_000);
        assert_eq!(
            walk.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(
            walk.supervisor_out.command.mode,
            JointOutputMode::ImpedanceControl
        );

        // Companion drops out past 200 ms -> at t = 230_001 us enters CrouchSafe (row T6).
        let t0 = 230_001u64;
        mux.update_crsf(rc(t0, true, false, false, 0.0, 0.0, 0.0));
        let c0 = step_legged_reflex(&mut mux, &mut sup, &healthy, t0);
        assert_eq!(
            c0.mux_out.command,
            MuxCommand::McuFailsafe(FailsafeAction::CrouchSafe)
        );
        assert_eq!(
            c0.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                start_us: t0,
                lock_until_disarm: true
            }
        );
        // At dt = 0: q = q_start = 1.2, tau_ff = 0, kd = 1.75; joint 1 active, joint 15 masked off!
        assert!((c0.supervisor_out.command.targets[0].pos_rad - 1.2).abs() < 1e-5);
        assert!((c0.supervisor_out.command.targets[1].pos_rad - 1.2).abs() < 1e-5);
        assert_eq!(c0.supervisor_out.command.targets[15], JointAxisTarget::ZERO);
        assert_eq!(c0.supervisor_out.command.targets[0].tau_ff_nm, 0.0);
        assert_eq!(c0.supervisor_out.command.targets[0].kd_scale, 1.75);

        // Mid-crouch at 350 ms: recovered companion targets AND stand request cannot cancel or restart!
        let t_mid = t0 + 350_000;
        mux.update_companion_command(t_mid, cmd(3, t_mid, active_targets(0x0FFF, 1.0)));
        mux.update_crsf(rc(t_mid, true, true, true, 0.0, 0.0, 0.0));
        let c_mid = step_legged_reflex(&mut mux, &mut sup, &healthy, t_mid);
        assert_eq!(
            c_mid.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                start_us: t0,
                lock_until_disarm: true
            }
        );
        // Independent analytical midpoint: s(0.5) = 0.5*(1 - cos(pi/2)) = 0.5 -> 1.2 + 0.5*(-0.8 - 1.2) = 0.2
        assert!((c_mid.supervisor_out.command.targets[0].pos_rad - 0.2).abs() < 1e-5);
        assert!((c_mid.supervisor_out.command.targets[1].pos_rad - 0.2).abs() < 1e-5);
        assert_eq!(
            c_mid.supervisor_out.command.targets[15],
            JointAxisTarget::ZERO
        );
        assert_eq!(c_mid.supervisor_out.command.targets[0].tau_ff_nm, 0.0);

        // At 699_999 us: still crouching near -0.8, still armed.
        let t_near = t0 + 699_999;
        mux.update_companion_command(t_near, cmd(4, t_near, active_targets(0x0FFF, 1.0)));
        mux.update_crsf(rc(t_near, true, false, false, 0.0, 0.0, 0.0));
        let c_near = step_legged_reflex(&mut mux, &mut sup, &healthy, t_near);
        assert_eq!(
            c_near.supervisor_out.command.mode,
            JointOutputMode::ImpedanceControl
        );
        assert!(c_near.mux_armed_after);

        // At exact 700_000 us (row T4): transitions to TorqueOff (0 W), FaultLatchedTorqueOff,
        // and disarms CommandMux so returning companion cannot resume torque without fresh arm!
        let t_end = t0 + 700_000;
        mux.update_companion_command(t_end, cmd(5, t_end, active_targets(0x0FFF, 1.0)));
        mux.update_crsf(rc(t_end, true, false, false, 0.0, 0.0, 0.0));
        let c_end = step_legged_reflex(&mut mux, &mut sup, &healthy, t_end);
        assert_eq!(
            c_end.supervisor_out.command.mode,
            JointOutputMode::TorqueOff
        );
        assert_eq!(
            c_end.supervisor_out.phase,
            LeggedPosturePhase::FaultLatchedTorqueOff
        );
        assert!(c_end.supervisor_out.request_mux_disarm);
        assert!(!c_end.mux_armed_after);
        assert!(!mux.seen_clean_disarm());

        // Next tick with still-high RC arm switch and fresh active targets stays disarmed & TorqueOff!
        let t_after = t_end + 1_000;
        mux.update_companion_command(t_after, cmd(6, t_after, active_targets(0x0FFF, 1.0)));
        mux.update_crsf(rc(t_after, true, false, false, 0.0, 0.0, 0.0));
        let after = step_legged_reflex(&mut mux, &mut sup, &healthy, t_after);
        assert!(!after.mux_armed_after);
        assert_eq!(
            after.supervisor_out.command.mode,
            JointOutputMode::TorqueOff
        );
        assert_eq!(after.supervisor_out.phase, LeggedPosturePhase::Disarmed);

        // Voluntary BellyFlopPerch crouch completes into ArmedIdle (request_mux_disarm == false),
        // upgrades lock=true on mid-crouch fault without restarting, falls back to last commanded
        // position on non-finite/missing/out-of-range telemetry, masks out-of-range joint bits,
        // and fails closed into FaultLatchedTorqueOff on clock rollback (now_us < start_us).
        let mut v_mux = CommandMux::for_domain(VehicleDomain::Quadruped);
        let mut v_sup = LeggedPostureSupervisor::new(quad_cfg());
        v_mux.update_companion_command(10_000, cmd(1, 10_000, CompanionMode::HoldPosition));
        v_mux.update_crsf(rc(10_000, false, false, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut v_mux, &mut v_sup, &healthy, 10_000);
        v_mux.update_crsf(rc(20_000, true, false, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut v_mux, &mut v_sup, &healthy, 20_000);

        // Target with only unconfigured bit 15 (0x8000 & 0x0FFF == 0) stays ArmedIdle!
        v_mux.update_companion_command(25_000, cmd(2, 25_000, active_targets(0x8000, 1.0)));
        v_mux.update_crsf(rc(25_000, true, false, false, 0.0, 0.0, 0.0));
        let masked_idle = step_legged_reflex(&mut v_mux, &mut v_sup, &healthy, 25_000);
        assert_eq!(
            masked_idle.supervisor_out.phase,
            LeggedPosturePhase::ArmedIdle
        );

        // Active mask 0x8003 masks onto 0x0003 (bits 0 and 1 active, bit 15 zeroed!).
        v_mux.update_companion_command(30_000, cmd(3, 30_000, active_targets(0x8003, 0.9)));
        v_mux.update_crsf(rc(30_000, true, false, false, 0.0, 0.0, 0.0));
        let comp = step_legged_reflex(&mut v_mux, &mut v_sup, &healthy, 30_000);
        assert_eq!(comp.supervisor_out.command.active_mask, 0x0003);
        assert!((comp.supervisor_out.command.targets[1].pos_rad - 0.9).abs() < 1e-3);
        assert_eq!(
            comp.supervisor_out.command.targets[15],
            JointAxisTarget::ZERO
        );

        // Voluntary BellyFlopPerch with corrupted/missing telemetry on joints 0/1/2:
        let mut bad_telem = telem(40_000, 0x0FFB, 0.4, [19_500, 19_400]);
        bad_telem.pos_rad[0] = f32::NAN;
        bad_telem.pos_rad[1] = 10.0;
        bad_telem.pos_rad[2] = 0.4; // bit 2 cleared in active_mask 0x0FFB
        v_mux.update_companion_command(40_000, cmd(4, 40_000, CompanionMode::BellyFlopPerch));
        v_mux.update_crsf(rc(40_000, true, false, false, 0.0, 0.0, 0.0));
        let vp0 = step_legged_reflex(&mut v_mux, &mut v_sup, &bad_telem, 40_000);
        assert!((vp0.supervisor_out.command.targets[0].pos_rad - 0.9).abs() < 1e-3);
        assert!((vp0.supervisor_out.command.targets[1].pos_rad - 0.9).abs() < 1e-3);
        assert!((vp0.supervisor_out.command.targets[2].pos_rad - (-0.8)).abs() < 1e-5);
        assert!((vp0.supervisor_out.command.targets[3].pos_rad - 0.4).abs() < 1e-5);

        // Voluntary crouch finishes cleanly at 700 ms -> ArmedIdle (stays armed!).
        v_mux.update_companion_command(740_000, cmd(5, 740_000, CompanionMode::BellyFlopPerch));
        v_mux.update_crsf(rc(740_000, true, false, false, 0.0, 0.0, 0.0));
        let vp_end = step_legged_reflex(&mut v_mux, &mut v_sup, &healthy, 740_000);
        assert_eq!(vp_end.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);
        assert!(!vp_end.supervisor_out.request_mux_disarm);
        assert!(vp_end.mux_armed_after);

        // Mid-voluntary-crouch fault upgrades lock=true without restarting start_us!
        v_mux.update_companion_command(750_000, cmd(6, 750_000, active_targets(0x0FFF, 0.9)));
        v_mux.update_crsf(rc(750_000, true, false, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut v_mux, &mut v_sup, &healthy, 750_000);
        v_mux.update_companion_command(760_000, cmd(7, 760_000, CompanionMode::BellyFlopPerch));
        v_mux.update_crsf(rc(760_000, true, false, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut v_mux, &mut v_sup, &healthy, 760_000);
        v_mux.update_crsf(rc(960_001, true, false, false, 0.0, 0.0, 0.0));
        let upgraded = step_legged_reflex(&mut v_mux, &mut v_sup, &healthy, 960_001);
        assert_eq!(
            upgraded.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                start_us: 760_000,
                lock_until_disarm: true
            }
        );

        // Clock rollback during crouch (now_us < start_us) fails closed into FaultLatchedTorqueOff!
        let mux_armed_stub = MuxOutput {
            armed: true,
            has_launched: false,
            command: MuxCommand::CompanionAutonomous(AutonomousAction::BellyFlopPerch),
        };
        let mut rb_sup = LeggedPostureSupervisor::new(quad_cfg());
        let _ = rb_sup.step_for_domain(
            Some(VehicleDomain::Quadruped),
            &MuxOutput {
                armed: true,
                has_launched: false,
                command: MuxCommand::CompanionAutonomous(AutonomousAction::LeggedJointTargets(
                    LeggedJointTargets::from_physical(
                        0x0FFF,
                        &[0.5; MAX_JOINTS],
                        &[0.0; MAX_JOINTS],
                        &[0.0; MAX_JOINTS],
                        &[1.0; MAX_JOINTS],
                        &[1.0; MAX_JOINTS],
                    )
                    .unwrap(),
                )),
            },
            false,
            &healthy,
            100_000,
        );
        let _ = rb_sup.step_for_domain(
            Some(VehicleDomain::Quadruped),
            &mux_armed_stub,
            false,
            &healthy,
            200_000,
        );
        let rb_out = rb_sup.step_for_domain(
            Some(VehicleDomain::Quadruped),
            &mux_armed_stub,
            false,
            &healthy,
            199_999,
        );
        assert_eq!(rb_out.phase, LeggedPosturePhase::FaultLatchedTorqueOff);
        assert!(rb_out.request_mux_disarm);
    }

    // spec: dxl-bus / `#![no_std]` `JointBus` trait and single-table `LeggedPostureSupervisor` (`crates/bbcore/src/legged.rs`)
    #[test]
    fn same_tick_rc_arm_low_hard_veto_cuts_torque_in_every_phase() {
        let mut mux = CommandMux::for_domain(VehicleDomain::Quadruped);
        let mut sup = LeggedPostureSupervisor::new(quad_cfg());
        let healthy = telem(10_000, 0x0FFF, 0.6, [19_000, 19_000]);

        // Helper to arm into Standing (P1) and then CompanionActive, then Crouching.
        mux.update_crsf(rc(10_000, false, true, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut mux, &mut sup, &healthy, 10_000);
        mux.update_crsf(rc(20_000, true, true, true, 0.0, 0.0, 0.0));
        let standing = step_legged_reflex(&mut mux, &mut sup, &healthy, 20_000);
        assert_eq!(standing.supervisor_out.phase, LeggedPosturePhase::Standing);
        assert_eq!(
            standing.supervisor_out.command.mode,
            JointOutputMode::ImpedanceControl
        );

        // Hard veto during Standing -> TorqueOff same tick.
        mux.update_crsf(rc(21_000, false, true, true, 0.0, 0.0, 0.0));
        let veto_stand = step_legged_reflex(&mut mux, &mut sup, &healthy, 21_000);
        assert_eq!(
            veto_stand.supervisor_out.command.mode,
            JointOutputMode::TorqueOff
        );
        assert_eq!(
            veto_stand.supervisor_out.phase,
            LeggedPosturePhase::Disarmed
        );

        // Re-arm -> CompanionActive -> enter Crouching -> hard veto mid-crouch -> TorqueOff same tick!
        mux.update_crsf(rc(30_000, true, true, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut mux, &mut sup, &healthy, 30_000);
        mux.update_companion_command(40_000, cmd(1, 40_000, active_targets(0x0FFF, 0.6)));
        mux.update_crsf(rc(40_000, true, false, false, 0.0, 0.0, 0.0));
        assert_eq!(
            step_legged_reflex(&mut mux, &mut sup, &healthy, 40_000)
                .supervisor_out
                .phase,
            LeggedPosturePhase::CompanionActive
        );
        mux.update_crsf(rc(50_000, true, true, false, 0.0, 0.0, 0.0));
        assert!(matches!(
            step_legged_reflex(&mut mux, &mut sup, &healthy, 50_000)
                .supervisor_out
                .phase,
            LeggedPosturePhase::Crouching { .. }
        ));
        // Direct RC arm-low veto mid-crouch cuts torque on the exact same tick!
        mux.update_crsf(rc(100_000, false, true, false, 0.0, 0.0, 0.0));
        let veto_crouch = step_legged_reflex(&mut mux, &mut sup, &healthy, 100_000);
        assert_eq!(
            veto_crouch.supervisor_out.command.mode,
            JointOutputMode::TorqueOff
        );
        assert_eq!(
            veto_crouch.supervisor_out.phase,
            LeggedPosturePhase::Disarmed
        );
    }

    // spec: dxl-bus / `#![no_std]` `JointBus` trait and single-table `LeggedPostureSupervisor` (`crates/bbcore/src/legged.rs`)
    #[test]
    fn biped_stand_lockout_and_quadruped_centered_stick_gate_and_continuity() {
        // 1. Biped hard lockout of P1_KINEMATIC_STAND (every P1 requests crouch -> 0 W).
        let mut b_mux = CommandMux::for_domain(VehicleDomain::Biped);
        let mut b_sup = LeggedPostureSupervisor::new(biped_cfg());
        let b_telem = telem(10_000, 0x1FFF, 0.3, [11_500, 0]);
        b_mux.update_crsf(rc(10_000, false, true, true, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut b_mux, &mut b_sup, &b_telem, 10_000);
        b_mux.update_crsf(rc(20_000, true, true, true, 0.0, 0.0, 0.0));
        let b_p1 = step_legged_reflex(&mut b_mux, &mut b_sup, &b_telem, 20_000);
        assert_eq!(b_p1.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);
        assert_eq!(b_p1.supervisor_out.command.mode, JointOutputMode::TorqueOff);

        // From CompanionActive on Biped, P1 with aux_posture_stand == true crouches -> 0 W.
        b_mux.update_companion_command(30_000, cmd(1, 30_000, active_targets(0x1FFF, 0.3)));
        b_mux.update_crsf(rc(30_000, true, false, true, 0.0, 0.0, 0.0));
        assert_eq!(
            step_legged_reflex(&mut b_mux, &mut b_sup, &b_telem, 30_000)
                .supervisor_out
                .phase,
            LeggedPosturePhase::CompanionActive
        );
        b_mux.update_crsf(rc(40_000, true, true, true, 0.0, 0.0, 0.0));
        let b_crouch = step_legged_reflex(&mut b_mux, &mut b_sup, &b_telem, 40_000);
        assert!(matches!(
            b_crouch.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: false,
                ..
            }
        ));

        // 2. Quadruped: centered-stick entry -> holds q_stand_neutral steady across continuous-P1
        //    stick movement -> clears continuity on exit to companion -> deflected re-entry crouches!
        let mut q_mux = CommandMux::for_domain(VehicleDomain::Quadruped);
        let mut q_sup = LeggedPostureSupervisor::new(quad_cfg());
        let q_telem = telem(10_000, 0x0FFF, 0.5, [19_000, 19_000]);

        q_mux.update_crsf(rc(10_000, false, true, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut q_mux, &mut q_sup, &q_telem, 10_000);
        q_mux.update_crsf(rc(20_000, true, true, true, 0.0, 0.0, 0.0));
        let q_stand = step_legged_reflex(&mut q_mux, &mut q_sup, &q_telem, 20_000);
        assert_eq!(q_stand.supervisor_out.phase, LeggedPosturePhase::Standing);
        assert!(q_stand.supervisor_out.stand_continuity);
        assert!(q_sup.stand_continuity());
        assert_eq!(q_stand.supervisor_out.command.targets[0].pos_rad, 0.5);
        assert_eq!(q_stand.supervisor_out.command.targets[1].pos_rad, 0.5);
        assert_eq!(
            q_stand.supervisor_out.command.targets[15],
            JointAxisTarget::ZERO
        );

        // Stick deflection while continuously in P1 keeps holding q_stand_neutral steady.
        q_mux.update_crsf(rc(30_000, true, true, true, 0.8, -0.7, 0.4));
        let q_hold = step_legged_reflex(&mut q_mux, &mut q_sup, &q_telem, 30_000);
        assert_eq!(q_hold.supervisor_out.phase, LeggedPosturePhase::Standing);
        assert_eq!(q_hold.supervisor_out.command.targets[0].pos_rad, 0.5);

        // Exit to companion authority clears stand_continuity.
        q_mux.update_companion_command(40_000, cmd(1, 40_000, active_targets(0x0FFF, 0.7)));
        q_mux.update_crsf(rc(40_000, true, false, true, 0.8, 0.0, 0.0));
        let q_comp = step_legged_reflex(&mut q_mux, &mut q_sup, &q_telem, 40_000);
        assert_eq!(
            q_comp.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert!(!q_comp.supervisor_out.stand_continuity);
        assert!(!q_sup.stand_continuity());

        // Fresh P1 re-entry with deflected sticks denies stand entry and starts crouch!
        q_mux.update_crsf(rc(50_000, true, true, true, 0.25, 0.0, 0.0));
        let q_denied = step_legged_reflex(&mut q_mux, &mut q_sup, &q_telem, 50_000);
        assert!(matches!(
            q_denied.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: false,
                ..
            }
        ));
    }

    // spec: dxl-bus / `#![no_std]` `JointBus` trait and single-table `LeggedPostureSupervisor` (`crates/bbcore/src/legged.rs`)
    #[test]
    fn active_rail_vbus_cutoff_latch_ignores_absent_rail_and_survives_rebound() {
        // 1. Single-rail Biped (10_200 mV): second rail = 0 mV is ignored; rail 0 <= 10_200 latches.
        let mut b_mux = CommandMux::for_domain(VehicleDomain::Biped);
        let mut b_sup = LeggedPostureSupervisor::new(biped_cfg());
        let b_ok = telem(10_000, 0x1FFF, 0.2, [10_201, 0]);
        let b_sag = telem(30_000, 0x1FFF, 0.2, [10_200, 0]);
        let b_rebound = telem(40_000, 0x1FFF, 0.2, [11_800, 0]);

        b_mux.update_companion_command(10_000, cmd(1, 10_000, CompanionMode::HoldPosition));
        b_mux.update_crsf(rc(10_000, false, false, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut b_mux, &mut b_sup, &b_ok, 10_000);
        assert!(!b_sup.vbus_cutoff_latched());

        b_mux.update_crsf(rc(20_000, true, false, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut b_mux, &mut b_sup, &b_ok, 20_000);
        b_mux.update_companion_command(25_000, cmd(2, 25_000, active_targets(0x1FFF, 0.2)));
        b_mux.update_crsf(rc(25_000, true, false, false, 0.0, 0.0, 0.0));
        assert_eq!(
            step_legged_reflex(&mut b_mux, &mut b_sup, &b_ok, 25_000)
                .supervisor_out
                .phase,
            LeggedPosturePhase::CompanionActive
        );

        // Rail 0 sags to 10_200 mV -> latches VBUS and starts 700 ms crouch (lock = true).
        b_mux.update_crsf(rc(30_000, true, false, false, 0.0, 0.0, 0.0));
        let sag_step = step_legged_reflex(&mut b_mux, &mut b_sup, &b_sag, 30_000);
        assert!(sag_step.supervisor_out.vbus_cutoff_latched);
        assert!(b_sup.vbus_cutoff_latched());
        assert_eq!(
            sag_step.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                start_us: 30_000,
                lock_until_disarm: true
            }
        );

        // Unloaded rebound to 11_800 mV mid-crouch keeps latch set and finishes crouch -> TorqueOff!
        b_mux.update_companion_command(40_000, cmd(3, 40_000, active_targets(0x1FFF, 0.2)));
        b_mux.update_crsf(rc(40_000, true, false, false, 0.0, 0.0, 0.0));
        assert!(
            step_legged_reflex(&mut b_mux, &mut b_sup, &b_rebound, 40_000)
                .supervisor_out
                .vbus_cutoff_latched
        );

        let t_done = 730_000u64;
        b_mux.update_companion_command(t_done, cmd(4, t_done, active_targets(0x1FFF, 0.2)));
        b_mux.update_crsf(rc(t_done, true, false, false, 0.0, 0.0, 0.0));
        let done = step_legged_reflex(&mut b_mux, &mut b_sup, &b_rebound, t_done);
        assert_eq!(done.supervisor_out.command.mode, JointOutputMode::TorqueOff);
        assert!(!done.mux_armed_after);
        assert!(done.supervisor_out.vbus_cutoff_latched);

        // Disarmed tick with healthy rail clears latch; disarmed tick with sagged rail keeps it set.
        b_mux.update_crsf(rc(t_done + 1_000, false, false, false, 0.0, 0.0, 0.0));
        assert!(
            step_legged_reflex(&mut b_mux, &mut b_sup, &b_sag, t_done + 1_000)
                .supervisor_out
                .vbus_cutoff_latched
        );
        b_mux.update_crsf(rc(t_done + 2_000, false, false, false, 0.0, 0.0, 0.0));
        assert!(
            !step_legged_reflex(&mut b_mux, &mut b_sup, &b_rebound, t_done + 2_000)
                .supervisor_out
                .vbus_cutoff_latched
        );

        // 2. Dual-rail Quadruped (15_300 mV): rear rail (index 1) sagging triggers latch even when front is high.
        let mut q_mux = CommandMux::for_domain(VehicleDomain::Quadruped);
        let mut q_sup = LeggedPostureSupervisor::new(quad_cfg());
        let q_ok = telem(10_000, 0x0FFF, 0.5, [19_500, 15_301]);
        let q_rear_sag = telem(30_000, 0x0FFF, 0.5, [19_500, 15_300]);
        q_mux.update_crsf(rc(10_000, false, true, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut q_mux, &mut q_sup, &q_ok, 10_000);
        q_mux.update_crsf(rc(20_000, true, true, true, 0.0, 0.0, 0.0));
        assert_eq!(
            step_legged_reflex(&mut q_mux, &mut q_sup, &q_ok, 20_000)
                .supervisor_out
                .phase,
            LeggedPosturePhase::Standing
        );
        q_mux.update_crsf(rc(30_000, true, true, true, 0.0, 0.0, 0.0));
        let q_sag_step = step_legged_reflex(&mut q_mux, &mut q_sup, &q_rear_sag, 30_000);
        assert!(q_sag_step.supervisor_out.vbus_cutoff_latched);
        assert_eq!(
            q_sag_step.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                start_us: 30_000,
                lock_until_disarm: true
            }
        );
    }

    // spec: crsf-mux / MCU-side IMU stationary proxy for network arming
    #[test]
    fn joint_bus_telemetry_is_stationary_enforces_velocity_age_mask_rollback_and_nan_bounds() {
        let mask_13 = LeggedSupervisorConfig::phonebot_biped_default().joint_mask();
        assert_eq!(mask_13, 0x1FFF);
        assert_eq!(LEGGED_STATIONARY_JOINT_VEL_RAD_S, 0.08);
        assert_eq!(LEGGED_STATIONARY_MAX_AGE_US, 20_000);

        // Fail-closed on empty telemetry.
        assert!(!JointBusTelemetry::empty().is_stationary(
            mask_13,
            LEGGED_STATIONARY_JOINT_VEL_RAD_S,
            100_000,
            LEGGED_STATIONARY_MAX_AGE_US,
        ));

        // Fresh snapshot at exact +/- 0.08 rad/s across all 13 joints passes at 0 and 20_000 us age,
        // ignoring moving or NaN unmasked joints (indices 13..16).
        let mut quiet = telem(100_000, 0xFFFF, 0.0, [11_400, 0]);
        for i in 0..13 {
            quiet.vel_rad_s[i] = if i % 2 == 0 { 0.08 } else { -0.08 };
        }
        quiet.vel_rad_s[13] = 5.0;
        quiet.vel_rad_s[14] = f32::NAN;
        quiet.vel_rad_s[15] = f32::INFINITY;
        assert!(quiet.is_stationary(mask_13, 0.08, 100_000, 20_000));
        assert!(quiet.is_stationary(mask_13, 0.08, 120_000, 20_000));

        // Stale at 20_001 us age and clock rollback (99_999 < 100_000) both fail closed.
        assert!(!quiet.is_stationary(mask_13, 0.08, 120_001, 20_000));
        assert!(!quiet.is_stationary(mask_13, 0.08, 99_999, 20_000));

        // Zero joint mask, negative or non-finite velocity limit fail closed; exact 0.0 limit passes for 0.0 vel.
        assert!(!quiet.is_stationary(0, 0.08, 100_000, 20_000));
        assert!(!quiet.is_stationary(mask_13, -0.001, 100_000, 20_000));
        assert!(!quiet.is_stationary(mask_13, f32::NAN, 100_000, 20_000));
        assert!(!quiet.is_stationary(mask_13, f32::INFINITY, 100_000, 20_000));
        let exact_zero = telem(100_000, mask_13, 0.0, [11_400, 0]);
        assert!(exact_zero.is_stationary(mask_13, 0.0, 100_000, 20_000));

        // Missing any single configured bit in active_mask fails closed.
        for bit in 0..13 {
            let mut missing = quiet;
            missing.active_mask = mask_13 & !(1u16 << bit);
            assert!(!missing.is_stationary(mask_13, 0.08, 100_000, 20_000));
        }

        // Exceeding 0.08 rad/s (+/- 0.081), NaN, or +/- inf on any masked joint (including bit 0 and bit 15) fails closed.
        for bad_vel in [0.081, -0.081, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            for idx in [0usize, 6, 12, 15] {
                let mut moving = telem(100_000, 0xFFFF, 0.0, [11_400, 0]);
                moving.vel_rad_s[idx] = bad_vel;
                assert!(!moving.is_stationary(1u16 << idx, 0.08, 100_000, 20_000));
            }
        }
    }

    // spec: dxl-bus / `#![no_std]` `JointBus` trait and single-table `LeggedPostureSupervisor` (`crates/bbcore/src/legged.rs`)
    #[test]
    fn domain_mismatch_rejects_output_clears_stand_continuity_and_invalid_config_rejected() {
        assert!(LeggedSupervisorConfig::default_for_domain(VehicleDomain::Biped).is_some());
        assert!(LeggedSupervisorConfig::default_for_domain(VehicleDomain::Quadruped).is_some());
        assert!(LeggedSupervisorConfig::default_for_domain(VehicleDomain::Quadcopter).is_none());
        assert!(LeggedSupervisorConfig::default_for_domain(VehicleDomain::Rover).is_none());
        assert!(LeggedSupervisorConfig::default_for_domain(VehicleDomain::SurfaceBoat).is_none());

        // Public constructor rejects 0 and 3 rails.
        for bad_rails in [0u8, 3u8] {
            assert_eq!(
                LeggedSupervisorConfig::new(
                    VehicleDomain::Quadruped,
                    bad_rails,
                    QUADRUPED_20V_VBUS_CUTOFF_MV,
                    0x0FFF,
                    [0.0; MAX_JOINTS],
                    [0.0; MAX_JOINTS],
                    0.6,
                    1.8,
                    1.0,
                    1.0,
                ),
                Err(LeggedConfigError::InvalidVbusRails)
            );
        }

        // 1. Quadruped supervisor established in Standing (stand_continuity == true), then mux
        //    reconfigured to Biped and re-armed with centered P1 stand + healthy rails -> MUST
        //    fail closed (TorqueOff, stand_continuity == false, mux disarmed), never Standing!
        let mut mux = CommandMux::for_domain(VehicleDomain::Quadruped);
        let mut q_sup = LeggedPostureSupervisor::new(quad_cfg());
        let q_ok = telem(10_000, 0xFFFF, 0.0, [19_500, 19_500]);

        mux.update_crsf(rc(10_000, false, true, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut mux, &mut q_sup, &q_ok, 10_000);
        mux.update_crsf(rc(20_000, true, true, true, 0.0, 0.0, 0.0));
        let standing = step_legged_reflex(&mut mux, &mut q_sup, &q_ok, 20_000);
        assert_eq!(standing.supervisor_out.phase, LeggedPosturePhase::Standing);
        assert!(q_sup.stand_continuity());

        // Reconfigure mux Quadruped -> Biped and attempt P1 stand.
        mux.set_domain(VehicleDomain::Biped);
        mux.update_crsf(rc(30_000, false, true, false, 0.0, 0.0, 0.0));
        let disarmed_step = step_legged_reflex(&mut mux, &mut q_sup, &q_ok, 30_000);
        assert_eq!(
            disarmed_step.supervisor_out.command.mode,
            JointOutputMode::TorqueOff
        );
        assert!(!q_sup.stand_continuity());

        mux.update_crsf(rc(40_000, true, true, true, 0.0, 0.0, 0.0));
        let mismatched = step_legged_reflex(&mut mux, &mut q_sup, &q_ok, 40_000);
        assert_eq!(
            mismatched.supervisor_out.command.mode,
            JointOutputMode::TorqueOff
        );
        assert_eq!(
            mismatched.supervisor_out.phase,
            LeggedPosturePhase::FaultLatchedTorqueOff
        );
        assert!(mismatched.supervisor_out.request_mux_disarm);
        assert!(!mismatched.supervisor_out.stand_continuity);
        assert!(!mismatched.mux_out.armed);
        assert!(!mismatched.mux_armed_after);

        // Also test live-standing Quadruped supervisor directly handed a mismatched Biped MuxOutput:
        // must clear stand_continuity and refuse ImpedanceControl immediately.
        let mut q_sup2 = LeggedPostureSupervisor::new(quad_cfg());
        let mut q_mux2 = CommandMux::for_domain(VehicleDomain::Quadruped);
        q_mux2.update_crsf(rc(10_000, false, true, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut q_mux2, &mut q_sup2, &q_ok, 10_000);
        q_mux2.update_crsf(rc(20_000, true, true, true, 0.0, 0.0, 0.0));
        let st2 = step_legged_reflex(&mut q_mux2, &mut q_sup2, &q_ok, 20_000);
        assert!(q_sup2.stand_continuity());
        let bad_step = q_sup2.step_for_domain(
            Some(VehicleDomain::Biped),
            &st2.mux_out,
            false,
            &q_ok,
            21_000,
        );
        assert_eq!(bad_step.command.mode, JointOutputMode::TorqueOff);
        assert!(!q_sup2.stand_continuity());
        assert!(bad_step.request_mux_disarm);

        // Domain mismatch on an armed MuxOutput MUST request disarm AND emit TorqueOff even
        // when `rc_arm_low == true` (e.g. a latched arm-low burst followed by rearm).
        let rc_low_mismatch = q_sup2.step_for_domain(
            Some(VehicleDomain::Biped),
            &st2.mux_out,
            true,
            &q_ok,
            22_000,
        );
        assert_eq!(rc_low_mismatch.command.mode, JointOutputMode::TorqueOff);
        assert_eq!(
            rc_low_mismatch.phase,
            LeggedPosturePhase::FaultLatchedTorqueOff
        );
        assert!(rc_low_mismatch.request_mux_disarm);

        // 2. Cross-legged batched [low, high] and double-burst [low, high, low, high] through
        //    step_legged_reflex MUST emit TorqueOff and disarm mux (!mux_out.armed && !mux_armed_after).
        for (sup_cfg, mux_domain) in [
            (biped_cfg(), VehicleDomain::Quadruped),
            (quad_cfg(), VehicleDomain::Biped),
        ] {
            for bursts in [1usize, 2] {
                let mut m_sup = LeggedPostureSupervisor::new(sup_cfg);
                let mut m_mux = CommandMux::for_domain(mux_domain);
                for _ in 0..bursts {
                    m_mux.update_crsf(rc(10_000, false, true, false, 0.0, 0.0, 0.0));
                    m_mux.update_crsf(rc(10_000, true, true, false, 0.0, 0.0, 0.0));
                }
                let res = step_legged_reflex(&mut m_mux, &mut m_sup, &q_ok, 10_000);
                assert_eq!(res.supervisor_out.command.mode, JointOutputMode::TorqueOff);
                assert!(!res.mux_out.armed);
                assert!(!res.mux_armed_after);
                assert!(!m_mux.is_armed());
            }
        }

        // 3. Reverse direction: Biped supervisor paired with Quadruped mux (and rigid Quadcopter mux).
        for other in [VehicleDomain::Quadruped, VehicleDomain::Quadcopter] {
            let mut b_sup = LeggedPostureSupervisor::new(biped_cfg());
            let mut o_mux = CommandMux::for_domain(other);
            o_mux.update_companion_command(10_000, cmd(1, 10_000, CompanionMode::HoldPosition));
            let mut rc_low = rc(10_000, false, false, false, 0.0, 0.0, 0.0);
            rc_low.throttle_norm = 0.0;
            o_mux.update_crsf(rc_low);
            let _ = step_legged_reflex(&mut o_mux, &mut b_sup, &q_ok, 10_000);
            let before_fs = o_mux.transitions().to_mcu_failsafe;
            o_mux.update_companion_command(20_000, cmd(2, 20_000, CompanionMode::HoldPosition));
            let mut rc_hi = rc(20_000, true, false, false, 0.0, 0.0, 0.0);
            rc_hi.throttle_norm = 0.0;
            o_mux.update_crsf(rc_hi);
            let res = step_legged_reflex(&mut o_mux, &mut b_sup, &q_ok, 20_000);
            assert_eq!(res.supervisor_out.command.mode, JointOutputMode::TorqueOff);
            assert!(!res.mux_out.armed);
            assert!(!res.mux_armed_after);
            assert_eq!(o_mux.transitions().to_mcu_failsafe, before_fs + 1);
        }
    }

    // spec: crsf-mux / Legged `CommandMux` arming, `CrouchSafe` failsafe, single `10 s` idle disarm, and rigid-domain rejection
    #[test]
    fn effective_idle_timer_disarms_denied_p1_stand_and_masked_out_p3_pre_and_post_walk_while_preserving_standing()
     {
        let q_ok = |t: u64| telem(t, 0x0FFF, 0.0, [19_500, 19_500]);
        let idle_limit = crate::mux::GROUND_IDLE_DISARM_US;

        // 1. Pre-walk denied P1 stand (roll = 0.6) and masked-out P3 (active_mask = 0x8000 vs 0x0FFF):
        //    both stay in ArmedIdle through 10_000_000 us and disarm at 10_000_001 us.
        for use_denied_p1 in [true, false] {
            let mut mux = CommandMux::for_domain(VehicleDomain::Quadruped);
            let mut sup = LeggedPostureSupervisor::new(quad_cfg());
            mux.update_companion_command(1_000, cmd(1, 1_000, CompanionMode::HoldPosition));
            mux.update_crsf(rc(1_000, false, false, false, 0.0, 0.0, 0.0));
            let _ = step_legged_reflex(&mut mux, &mut sup, &q_ok(1_000), 1_000);

            // Arm centered on HoldPosition at t = 2_000 us -> ArmedIdle starts at 2_000 us.
            mux.update_companion_command(2_000, cmd(2, 2_000, CompanionMode::HoldPosition));
            mux.update_crsf(rc(2_000, true, false, false, 0.0, 0.0, 0.0));
            let armed = step_legged_reflex(&mut mux, &mut sup, &q_ok(2_000), 2_000);
            assert!(armed.mux_out.armed);
            assert_eq!(armed.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);

            let mut seq = 3u32;
            let mut t = 3_000u64;
            while t <= 2_000 + idle_limit {
                if use_denied_p1 {
                    mux.update_crsf(rc(t, true, true, true, 0.6, 0.0, 0.0));
                } else {
                    mux.update_crsf(rc(t, true, false, false, 0.0, 0.0, 0.0));
                    mux.update_companion_command(t, cmd(seq, t, active_targets(0x8000, 0.2)));
                    seq += 1;
                }
                let s = step_legged_reflex(&mut mux, &mut sup, &q_ok(t), t);
                assert!(s.mux_out.armed, "use_denied_p1={use_denied_p1} t={t}");
                assert_eq!(s.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);
                t += 50_000;
            }

            // Exact boundary: 10_000_000 us of idle -> still armed; 10_000_001 us -> disarmed!
            let t_edge = 2_000 + idle_limit;
            if use_denied_p1 {
                mux.update_crsf(rc(t_edge, true, true, true, 0.6, 0.0, 0.0));
            } else {
                mux.update_crsf(rc(t_edge, true, false, false, 0.0, 0.0, 0.0));
                mux.update_companion_command(t_edge, cmd(seq, t_edge, active_targets(0x8000, 0.2)));
                seq += 1;
            }
            let at_edge = step_legged_reflex(&mut mux, &mut sup, &q_ok(t_edge), t_edge);
            assert!(at_edge.mux_out.armed);
            assert_eq!(at_edge.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);

            let t_over = t_edge + 1;
            if use_denied_p1 {
                mux.update_crsf(rc(t_over, true, true, true, 0.6, 0.0, 0.0));
            } else {
                mux.update_crsf(rc(t_over, true, false, false, 0.0, 0.0, 0.0));
                mux.update_companion_command(t_over, cmd(seq, t_over, active_targets(0x8000, 0.2)));
            }
            let over = step_legged_reflex(&mut mux, &mut sup, &q_ok(t_over), t_over);
            assert!(!over.mux_out.armed);
            assert!(!over.mux_armed_after);
            assert_eq!(over.supervisor_out.phase, LeggedPosturePhase::Disarmed);
            assert_eq!(over.supervisor_out.command.mode, JointOutputMode::TorqueOff);

            // Centering the stick after idle disarm MUST NOT raise the robot without a fresh arm cycle.
            mux.update_crsf(rc(t_over + 1_000, true, true, true, 0.0, 0.0, 0.0));
            let after =
                step_legged_reflex(&mut mux, &mut sup, &q_ok(t_over + 1_000), t_over + 1_000);
            assert!(!after.mux_out.armed);
            assert_eq!(
                after.supervisor_out.command.mode,
                JointOutputMode::TorqueOff
            );
        }

        // 2. Post-walk denied P1 stand (roll = 0.6) and masked-out P3 (0x8000):
        //    700 ms voluntary crouch completes into ArmedIdle, then disarms at 10_000_001 us of idle.
        for use_denied_p1 in [true, false] {
            let mut mux = CommandMux::for_domain(VehicleDomain::Quadruped);
            let mut sup = LeggedPostureSupervisor::new(quad_cfg());
            mux.update_companion_command(1_000, cmd(1, 1_000, CompanionMode::HoldPosition));
            mux.update_crsf(rc(1_000, false, false, false, 0.0, 0.0, 0.0));
            let _ = step_legged_reflex(&mut mux, &mut sup, &q_ok(1_000), 1_000);
            mux.update_companion_command(2_000, cmd(2, 2_000, CompanionMode::HoldPosition));
            mux.update_crsf(rc(2_000, true, false, false, 0.0, 0.0, 0.0));
            let _ = step_legged_reflex(&mut mux, &mut sup, &q_ok(2_000), 2_000);

            // Walk actively on 0x0FFF.
            mux.update_crsf(rc(10_000, true, false, false, 0.0, 0.0, 0.0));
            mux.update_companion_command(10_000, cmd(3, 10_000, active_targets(0x0FFF, 0.3)));
            let walk = step_legged_reflex(&mut mux, &mut sup, &q_ok(10_000), 10_000);
            assert_eq!(
                walk.supervisor_out.phase,
                LeggedPosturePhase::CompanionActive
            );

            // Switch to denied P1 stand or masked-out P3 at t = 20_000 -> 700 ms voluntary crouch.
            let mut seq = 4u32;
            let mut t = 20_000u64;
            let crouch_done = 20_000 + LEGGED_CROUCH_DURATION_US;
            while t < crouch_done {
                if use_denied_p1 {
                    mux.update_crsf(rc(t, true, true, true, 0.6, 0.0, 0.0));
                } else {
                    mux.update_crsf(rc(t, true, false, false, 0.0, 0.0, 0.0));
                    mux.update_companion_command(t, cmd(seq, t, active_targets(0x8000, 0.2)));
                    seq += 1;
                }
                let s = step_legged_reflex(&mut mux, &mut sup, &q_ok(t), t);
                assert!(matches!(
                    s.supervisor_out.phase,
                    LeggedPosturePhase::Crouching {
                        lock_until_disarm: false,
                        ..
                    }
                ));
                t += 50_000;
            }

            // At crouch_done (720_000 us): enters ArmedIdle; 10 s idle timer begins here!
            if use_denied_p1 {
                mux.update_crsf(rc(crouch_done, true, true, true, 0.6, 0.0, 0.0));
            } else {
                mux.update_crsf(rc(crouch_done, true, false, false, 0.0, 0.0, 0.0));
                mux.update_companion_command(
                    crouch_done,
                    cmd(seq, crouch_done, active_targets(0x8000, 0.2)),
                );
                seq += 1;
            }
            let idle0 = step_legged_reflex(&mut mux, &mut sup, &q_ok(crouch_done), crouch_done);
            assert!(idle0.mux_out.armed);
            assert_eq!(idle0.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);

            let mut t2 = crouch_done + 50_000;
            while t2 < crouch_done + idle_limit {
                if use_denied_p1 {
                    mux.update_crsf(rc(t2, true, true, true, 0.6, 0.0, 0.0));
                } else {
                    mux.update_crsf(rc(t2, true, false, false, 0.0, 0.0, 0.0));
                    mux.update_companion_command(t2, cmd(seq, t2, active_targets(0x8000, 0.2)));
                    seq += 1;
                }
                let s = step_legged_reflex(&mut mux, &mut sup, &q_ok(t2), t2);
                assert!(s.mux_out.armed);
                t2 += 50_000;
            }

            let t_edge = crouch_done + idle_limit;
            if use_denied_p1 {
                mux.update_crsf(rc(t_edge, true, true, true, 0.6, 0.0, 0.0));
            } else {
                mux.update_crsf(rc(t_edge, true, false, false, 0.0, 0.0, 0.0));
                mux.update_companion_command(t_edge, cmd(seq, t_edge, active_targets(0x8000, 0.2)));
                seq += 1;
            }
            assert!(
                step_legged_reflex(&mut mux, &mut sup, &q_ok(t_edge), t_edge)
                    .mux_out
                    .armed
            );

            let t_over = t_edge + 1;
            if use_denied_p1 {
                mux.update_crsf(rc(t_over, true, true, true, 0.6, 0.0, 0.0));
            } else {
                mux.update_crsf(rc(t_over, true, false, false, 0.0, 0.0, 0.0));
                mux.update_companion_command(t_over, cmd(seq, t_over, active_targets(0x8000, 0.2)));
            }
            let over = step_legged_reflex(&mut mux, &mut sup, &q_ok(t_over), t_over);
            assert!(!over.mux_out.armed);
            assert!(!over.mux_armed_after);
            assert_eq!(over.supervisor_out.phase, LeggedPosturePhase::Disarmed);
        }

        // 3. Control: accepted continuous P1 Standing with subsequent stick deflection stays
        //    Standing and armed past 10 s (never falsely timed out as idle).
        let mut s_mux = CommandMux::for_domain(VehicleDomain::Quadruped);
        let mut s_sup = LeggedPostureSupervisor::new(quad_cfg());
        s_mux.update_crsf(rc(1_000, false, true, false, 0.0, 0.0, 0.0));
        let _ = step_legged_reflex(&mut s_mux, &mut s_sup, &q_ok(1_000), 1_000);
        s_mux.update_crsf(rc(2_000, true, true, true, 0.0, 0.0, 0.0));
        assert_eq!(
            step_legged_reflex(&mut s_mux, &mut s_sup, &q_ok(2_000), 2_000)
                .supervisor_out
                .phase,
            LeggedPosturePhase::Standing
        );
        let mut t = 52_000u64;
        while t <= 12_002_000 {
            s_mux.update_crsf(rc(t, true, true, true, 0.6, -0.5, 0.4));
            let s = step_legged_reflex(&mut s_mux, &mut s_sup, &q_ok(t), t);
            assert!(s.mux_out.armed);
            assert_eq!(s.supervisor_out.phase, LeggedPosturePhase::Standing);
            assert!(s.supervisor_out.stand_continuity);
            t += 50_000;
        }
    }

    // spec: dxl-bus / `#![no_std]` `JointBus` trait and single-table `LeggedPostureSupervisor` (`crates/bbcore/src/legged.rs`)
    #[test]
    fn batched_and_separate_rc_arm_low_forces_t0_across_active_standing_crouching_and_preserves_cold_start()
     {
        let healthy = telem(1_000, 0xFFFF, 0.2, [19_500, 19_500]);

        // 1. Cold-start batched [arm_low, arm_high] MUST still arm cleanly (latch only fires from
        //    an already-armed legged cycle).
        {
            let mut mux = CommandMux::for_domain(VehicleDomain::Quadruped);
            let mut sup = LeggedPostureSupervisor::new(quad_cfg());
            mux.update_crsf(rc(1_000, false, true, false, 0.0, 0.0, 0.0));
            mux.update_crsf(rc(1_000, true, true, true, 0.0, 0.0, 0.0));
            let s = step_legged_reflex(&mut mux, &mut sup, &healthy, 1_000);
            assert!(s.mux_out.armed);
            assert_eq!(s.supervisor_out.phase, LeggedPosturePhase::Standing);
        }

        // 2. From CompanionActive, Standing (Quadruped), and Crouching: batched [arm_low, arm_high]
        //    with stand=false MUST force T0 (Disarmed, TorqueOff, stand_continuity=false) on the
        //    burst tick and enter ArmedIdle (TorqueOff) — NEVER Crouching — on the next tick.
        for (domain, cfg, mask) in [
            (VehicleDomain::Biped, biped_cfg(), 0x1FFF),
            (VehicleDomain::Quadruped, quad_cfg(), 0x0FFF),
        ] {
            for start_case in [0u8, 1, 2] {
                if start_case == 1 && domain == VehicleDomain::Biped {
                    continue;
                }
                for batched in [true, false] {
                    let mut mux = CommandMux::for_domain(domain);
                    let mut sup = LeggedPostureSupervisor::new(cfg);
                    mux.update_companion_command(1_000, cmd(1, 1_000, CompanionMode::HoldPosition));
                    mux.update_crsf(rc(1_000, false, false, false, 0.0, 0.0, 0.0));
                    let _ = step_legged_reflex(&mut mux, &mut sup, &healthy, 1_000);
                    mux.update_companion_command(2_000, cmd(2, 2_000, CompanionMode::HoldPosition));
                    mux.update_crsf(rc(2_000, true, false, false, 0.0, 0.0, 0.0));
                    let _ = step_legged_reflex(&mut mux, &mut sup, &healthy, 2_000);

                    match start_case {
                        0 => {
                            // CompanionActive
                            mux.update_companion_command(
                                3_000,
                                cmd(3, 3_000, active_targets(mask, 0.3)),
                            );
                            mux.update_crsf(rc(3_000, true, false, false, 0.0, 0.0, 0.0));
                            let s = step_legged_reflex(&mut mux, &mut sup, &healthy, 3_000);
                            assert_eq!(s.supervisor_out.phase, LeggedPosturePhase::CompanionActive);
                        }
                        1 => {
                            // Standing (Quadruped)
                            mux.update_crsf(rc(3_000, true, true, true, 0.0, 0.0, 0.0));
                            let s = step_legged_reflex(&mut mux, &mut sup, &healthy, 3_000);
                            assert_eq!(s.supervisor_out.phase, LeggedPosturePhase::Standing);
                            assert!(s.supervisor_out.stand_continuity);
                        }
                        _ => {
                            // Crouching (from CompanionActive -> BellyFlopPerch)
                            mux.update_companion_command(
                                3_000,
                                cmd(3, 3_000, active_targets(mask, 0.3)),
                            );
                            mux.update_crsf(rc(3_000, true, false, false, 0.0, 0.0, 0.0));
                            let _ = step_legged_reflex(&mut mux, &mut sup, &healthy, 3_000);
                            mux.update_companion_command(
                                4_000,
                                cmd(4, 4_000, CompanionMode::BellyFlopPerch),
                            );
                            mux.update_crsf(rc(4_000, true, false, false, 0.0, 0.0, 0.0));
                            let s = step_legged_reflex(&mut mux, &mut sup, &healthy, 4_000);
                            assert!(matches!(
                                s.supervisor_out.phase,
                                LeggedPosturePhase::Crouching { .. }
                            ));
                        }
                    }

                    if batched {
                        mux.update_crsf(rc(5_000, false, true, false, 0.0, 0.0, 0.0));
                        mux.update_crsf(rc(5_000, true, true, false, 0.0, 0.0, 0.0));
                        let burst = step_legged_reflex(&mut mux, &mut sup, &healthy, 5_000);
                        assert_eq!(burst.supervisor_out.phase, LeggedPosturePhase::Disarmed);
                        assert_eq!(
                            burst.supervisor_out.command.mode,
                            JointOutputMode::TorqueOff
                        );
                        assert!(!burst.supervisor_out.stand_continuity);

                        let next = step_legged_reflex(&mut mux, &mut sup, &healthy, 6_000);
                        assert!(next.mux_out.armed);
                        assert_eq!(next.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);
                        assert_eq!(next.supervisor_out.command.mode, JointOutputMode::TorqueOff);
                    } else {
                        mux.update_crsf(rc(5_000, false, true, false, 0.0, 0.0, 0.0));
                        let low = step_legged_reflex(&mut mux, &mut sup, &healthy, 5_000);
                        assert_eq!(low.supervisor_out.phase, LeggedPosturePhase::Disarmed);
                        assert_eq!(low.supervisor_out.command.mode, JointOutputMode::TorqueOff);
                        assert!(!low.mux_out.armed);

                        mux.update_crsf(rc(6_000, true, true, false, 0.0, 0.0, 0.0));
                        let high = step_legged_reflex(&mut mux, &mut sup, &healthy, 6_000);
                        assert!(high.mux_out.armed);
                        assert_eq!(high.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);
                        assert_eq!(high.supervisor_out.command.mode, JointOutputMode::TorqueOff);
                    }
                }
            }
        }

        // 3. Quadruped Standing -> batched [arm_low, arm_high (stand=true, centered)]:
        //    burst tick MUST force T0 (TorqueOff + stand_continuity=false); next tick stands
        //    ONLY if sticks remain centered (deflected roll=0.6 is denied -> ArmedIdle!).
        for deflect_next in [false, true] {
            let mut mux = CommandMux::for_domain(VehicleDomain::Quadruped);
            let mut sup = LeggedPostureSupervisor::new(quad_cfg());
            mux.update_crsf(rc(1_000, false, true, false, 0.0, 0.0, 0.0));
            let _ = step_legged_reflex(&mut mux, &mut sup, &healthy, 1_000);
            mux.update_crsf(rc(2_000, true, true, true, 0.0, 0.0, 0.0));
            assert_eq!(
                step_legged_reflex(&mut mux, &mut sup, &healthy, 2_000)
                    .supervisor_out
                    .phase,
                LeggedPosturePhase::Standing
            );

            // Batched low-then-high with stand requested at 5 ms -> MUST emit T0 TorqueOff!
            mux.update_crsf(rc(5_000, false, true, true, 0.0, 0.0, 0.0));
            mux.update_crsf(rc(5_000, true, true, true, 0.0, 0.0, 0.0));
            let burst = step_legged_reflex(&mut mux, &mut sup, &healthy, 5_000);
            assert_eq!(burst.supervisor_out.phase, LeggedPosturePhase::Disarmed);
            assert_eq!(
                burst.supervisor_out.command.mode,
                JointOutputMode::TorqueOff
            );
            assert!(!burst.supervisor_out.stand_continuity);

            if deflect_next {
                mux.update_crsf(rc(6_000, true, true, true, 0.6, 0.0, 0.0));
                let next = step_legged_reflex(&mut mux, &mut sup, &healthy, 6_000);
                assert_eq!(next.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);
                assert_eq!(next.supervisor_out.command.mode, JointOutputMode::TorqueOff);
            } else {
                let next = step_legged_reflex(&mut mux, &mut sup, &healthy, 6_000);
                assert_eq!(next.supervisor_out.phase, LeggedPosturePhase::Standing);
                assert_eq!(
                    next.supervisor_out.command.mode,
                    JointOutputMode::ImpedanceControl
                );
            }
        }
    }
}
