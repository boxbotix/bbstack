// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]` `#![forbid(unsafe_code)]` true-joint-space `JointBus` traits and
//! single-owner-timed [`LeggedPostureSupervisor`] enforcing `P1_CROUCH_SAFE` (`700 ms` damped
//! cosine descent to `Q_BELLY_REST` -> `0 W` `TorqueOff`), immediate physical RC arm-low veto,
//! `Biped` `P1_KINEMATIC_STAND` lockout, `Quadruped` centered-stick stand entry, and latched
//! active-rail VBUS under-voltage protection.

use crate::mux::{
    AutonomousAction, CrsfInput, FailsafeAction, IDLE_THROTTLE_MAX_NORM, MuxCommand, MuxOutput,
};
use bbwire::{JOINT_GAIN_SCALE_MAX, JOINT_POS_MAX_RAD, JointTelemetry, MAX_JOINTS, VehicleDomain};
// Needed on thumbv7em-none-eabihf where std inherent float methods are absent.
#[allow(unused_imports)]
use num_traits::Float as _;

/// Non-preemptible `P1_CROUCH_SAFE` cosine ramp duration (`700_000 us` = `700 ms`).
pub const LEGGED_CROUCH_DURATION_US: u64 = 700_000;

/// Default split-rail 20V DeWalt VBUS cutoff (`15_300 mV` = `15.3 V`).
pub const DEFAULT_SPLIT_RAIL_VBUS_CUTOFF_MV: u16 = 15_300;

/// Default `P1_CROUCH_SAFE` proportional gain scale (`1.0x`).
pub const DEFAULT_CROUCH_KP_SCALE: f32 = 1.0;

/// Default `P1_CROUCH_SAFE` high damping gain scale (`2.0x`).
pub const DEFAULT_CROUCH_KD_SCALE: f32 = 2.0;

/// High-level output stage commanded across the active `JointBus` axes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointOutputMode {
    /// Motor FETs disabled (`0 W` motor draw; `moteus Mode::kStopped` / DXL `Torque Enable = 0`).
    TorqueOff,
    /// Active true-joint-space impedance / PD position-velocity-torque control.
    ImpedanceControl,
}

/// True-joint-space setpoint for one smart actuator axis (`0..MAX_JOINTS`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct JointAxisTarget {
    pub pos_rad: f32,
    pub vel_rad_s: f32,
    pub torque_ff_nm: f32,
    pub kp_scale: f32,
    pub kd_scale: f32,
}

impl JointAxisTarget {
    pub const ZERO: Self = Self {
        pos_rad: 0.0,
        vel_rad_s: 0.0,
        torque_ff_nm: 0.0,
        kp_scale: 0.0,
        kd_scale: 0.0,
    };
}

/// Complete deterministic `MAX_JOINTS`-axis command frame emitted to a [`JointBus`] driver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointBusCommand {
    pub mode: JointOutputMode,
    pub active_mask: u16,
    pub axes: [JointAxisTarget; MAX_JOINTS],
}

impl JointBusCommand {
    /// Zero-power torque-off command (`0 W` motor draw) across `active_mask`.
    #[inline]
    #[must_use]
    pub const fn torque_off(active_mask: u16) -> Self {
        Self {
            mode: JointOutputMode::TorqueOff,
            active_mask,
            axes: [JointAxisTarget::ZERO; MAX_JOINTS],
        }
    }
}

/// True-joint-space measured state for one smart actuator axis (`0..MAX_JOINTS`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct JointAxisState {
    pub pos_rad: f32,
    pub vel_rad_s: f32,
    pub torque_nm: f32,
    pub temp_c: i8,
    pub fault: u8,
}

/// Complete deterministic `MAX_JOINTS`-axis proprioceptive snapshot read from a [`JointBus`] driver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointBusTelemetry {
    pub uptime_us: u64,
    pub active_mask: u16,
    pub axes: [JointAxisState; MAX_JOINTS],
    pub vbus_mv: [u16; 2],
}

impl JointBusTelemetry {
    /// Extracts measured joint angles (`rad`) across all `MAX_JOINTS` axes.
    #[must_use]
    pub fn measured_positions_rad(&self) -> [f32; MAX_JOINTS] {
        let mut out = [0.0f32; MAX_JOINTS];
        for (dst, axis) in out.iter_mut().zip(self.axes.iter()) {
            *dst = axis.pos_rad;
        }
        out
    }

    /// Encodes this snapshot alongside active PD gain scales into a Wire v6 [`JointTelemetry`]
    /// frame, returning `None` if any physical value is non-finite or out of range.
    #[must_use]
    pub fn to_wire(
        &self,
        kp_scale: &[f32; MAX_JOINTS],
        kd_scale: &[f32; MAX_JOINTS],
    ) -> Option<JointTelemetry> {
        let mut pos = [0.0f32; MAX_JOINTS];
        let mut vel = [0.0f32; MAX_JOINTS];
        let mut trq = [0.0f32; MAX_JOINTS];
        let mut temp_c = [0i8; MAX_JOINTS];
        let mut fault = [0u8; MAX_JOINTS];
        for i in 0..MAX_JOINTS {
            pos[i] = self.axes[i].pos_rad;
            vel[i] = self.axes[i].vel_rad_s;
            trq[i] = self.axes[i].torque_nm;
            temp_c[i] = self.axes[i].temp_c;
            fault[i] = self.axes[i].fault;
        }
        JointTelemetry::from_physical(
            self.uptime_us,
            self.active_mask,
            &pos,
            &vel,
            &trq,
            kp_scale,
            kd_scale,
            self.vbus_mv,
            temp_c,
            fault,
        )
    }
}

/// Zero-allocation `#![no_std]` true-joint-space actuation bus contract implemented by Gate-1
/// `DxlUartBus` (`#164`), Gate-2/3 `MoteusCanBus`, and deterministic test mocks.
pub trait JointBus {
    type Error;

    /// Dispatches a synchronized joint command frame (either `ImpedanceControl` or `TorqueOff`).
    fn write_targets(&mut self, cmd: &JointBusCommand) -> Result<(), Self::Error>;

    /// Reads the latest measured true-joint-space proprioception and bus-rail voltages.
    fn read_telemetry(&mut self) -> Result<JointBusTelemetry, Self::Error>;

    /// Commands an immediate `0 W` torque-off stop across all bus actuators.
    fn command_stop_all(&mut self) -> Result<(), Self::Error>;
}

/// Configuration validation error returned by [`LeggedPostureConfig::new`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeggedConfigError {
    NotALeggedDomain,
    EmptyActiveMask,
    InvalidJointAngle,
    InvalidGainScale,
    InvalidVbusRailCount,
    ZeroVbusCutoff,
}

/// Validated per-vehicle configuration for [`LeggedPostureSupervisor`].
///
/// Uses direct `active_vbus_rails` (`1` or `2`) and explicit `vbus_cutoff_mv` without any hidden
/// profile registry so split-rail 20V DeWalt quadrupeds (`2` rails, `15_300 mV`) and single-rail
/// 3S `PhoneBot` bipeds (`1` rail, explicit 3S cutoff, absent second rail ignored) share one
/// explicit boundary check.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeggedPostureConfig {
    domain: VehicleDomain,
    active_mask: u16,
    q_belly_rest: [f32; MAX_JOINTS],
    q_stand_neutral: [f32; MAX_JOINTS],
    crouch_kp_scale: f32,
    crouch_kd_scale: f32,
    active_vbus_rails: u8,
    vbus_cutoff_mv: u16,
}

impl LeggedPostureConfig {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        domain: VehicleDomain,
        active_mask: u16,
        q_belly_rest: [f32; MAX_JOINTS],
        q_stand_neutral: [f32; MAX_JOINTS],
        crouch_kp_scale: f32,
        crouch_kd_scale: f32,
        active_vbus_rails: u8,
        vbus_cutoff_mv: u16,
    ) -> Result<Self, LeggedConfigError> {
        if !matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped) {
            return Err(LeggedConfigError::NotALeggedDomain);
        }
        if active_mask == 0 {
            return Err(LeggedConfigError::EmptyActiveMask);
        }
        if !q_belly_rest
            .iter()
            .all(|v| v.is_finite() && v.abs() <= JOINT_POS_MAX_RAD)
            || !q_stand_neutral
                .iter()
                .all(|v| v.is_finite() && v.abs() <= JOINT_POS_MAX_RAD)
        {
            return Err(LeggedConfigError::InvalidJointAngle);
        }
        if !crouch_kp_scale.is_finite()
            || !(0.0..=JOINT_GAIN_SCALE_MAX).contains(&crouch_kp_scale)
            || !crouch_kd_scale.is_finite()
            || !(crouch_kd_scale > 0.0 && crouch_kd_scale <= JOINT_GAIN_SCALE_MAX)
        {
            return Err(LeggedConfigError::InvalidGainScale);
        }
        if active_vbus_rails != 1 && active_vbus_rails != 2 {
            return Err(LeggedConfigError::InvalidVbusRailCount);
        }
        if vbus_cutoff_mv == 0 {
            return Err(LeggedConfigError::ZeroVbusCutoff);
        }
        Ok(Self {
            domain,
            active_mask,
            q_belly_rest,
            q_stand_neutral,
            crouch_kp_scale,
            crouch_kd_scale,
            active_vbus_rails,
            vbus_cutoff_mv,
        })
    }

    #[inline]
    #[must_use]
    pub const fn domain(&self) -> VehicleDomain {
        self.domain
    }

    #[inline]
    #[must_use]
    pub const fn active_mask(&self) -> u16 {
        self.active_mask
    }

    #[inline]
    #[must_use]
    pub const fn q_belly_rest(&self) -> &[f32; MAX_JOINTS] {
        &self.q_belly_rest
    }

    #[inline]
    #[must_use]
    pub const fn q_stand_neutral(&self) -> &[f32; MAX_JOINTS] {
        &self.q_stand_neutral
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
    pub const fn active_vbus_rails(&self) -> u8 {
        self.active_vbus_rails
    }

    #[inline]
    #[must_use]
    pub const fn vbus_cutoff_mv(&self) -> u16 {
        self.vbus_cutoff_mv
    }
}

/// Active posture supervision phase owned by [`LeggedPostureSupervisor`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PosturePhase {
    /// Motor FETs disabled (`0 W` rest / disarmed).
    TorqueOff,
    /// Non-preemptible `700 ms` damped cosine descent from captured `q_meas` to `Q_BELLY_REST`.
    Crouching,
    /// Standalone `Quadruped`-only `P1_KINEMATIC_STAND` (hard-disabled on `Biped`).
    KinematicStand,
    /// Armed companion `P3` `LeggedJointTargets` pass-through.
    PassThroughPolicy,
}

#[inline]
fn rc_sticks_centered(rc: &CrsfInput) -> bool {
    rc.has_finite_axes()
        && rc.roll_norm.abs() <= IDLE_THROTTLE_MAX_NORM
        && rc.pitch_norm.abs() <= IDLE_THROTTLE_MAX_NORM
        && rc.yaw_norm.abs() <= IDLE_THROTTLE_MAX_NORM
}

/// Pure cosine interpolation fraction `s(t) = 0.5 * (1 - cos(pi * t / T))` in `[0.0, 1.0]`.
#[inline]
#[must_use]
pub fn cosine_ramp_fraction(elapsed_us: u64, duration_us: u64) -> f32 {
    if duration_us == 0 || elapsed_us >= duration_us {
        return 1.0;
    }
    if elapsed_us == 0 {
        return 0.0;
    }
    let u = (elapsed_us as f64) / (duration_us as f64);
    (0.5 * (1.0 - (core::f64::consts::PI * u).cos())) as f32
}

/// Single-owner-timed legged posture and `P1_CROUCH_SAFE` reflex supervisor.
#[derive(Debug, Clone)]
pub struct LeggedPostureSupervisor {
    config: LeggedPostureConfig,
    phase: PosturePhase,
    in_continuous_p1_stand: bool,
    crouch_start_us: Option<u64>,
    crouch_q_start: [f32; MAX_JOINTS],
    vbus_fault_latched: bool,
}

impl LeggedPostureSupervisor {
    #[must_use]
    pub const fn new(config: LeggedPostureConfig) -> Self {
        Self {
            config,
            phase: PosturePhase::TorqueOff,
            in_continuous_p1_stand: false,
            crouch_start_us: None,
            crouch_q_start: [0.0; MAX_JOINTS],
            vbus_fault_latched: false,
        }
    }

    #[inline]
    #[must_use]
    pub const fn phase(&self) -> PosturePhase {
        self.phase
    }

    #[inline]
    #[must_use]
    pub const fn vbus_fault_latched(&self) -> bool {
        self.vbus_fault_latched
    }

    #[inline]
    #[must_use]
    pub const fn config(&self) -> &LeggedPostureConfig {
        &self.config
    }

    fn is_vbus_under_cutoff(&self, vbus_mv: [u16; 2]) -> bool {
        let count = self.config.active_vbus_rails as usize;
        for &mv in &vbus_mv[..count] {
            if mv <= self.config.vbus_cutoff_mv {
                return true;
            }
        }
        false
    }

    #[inline]
    fn maybe_clear_vbus_latch(&mut self, vbus_under: bool, armed: bool) {
        if !vbus_under && !armed && self.phase == PosturePhase::TorqueOff {
            self.vbus_fault_latched = false;
        }
    }

    fn build_crouch_command(&self, s: f32) -> JointBusCommand {
        let mut axes = [JointAxisTarget::ZERO; MAX_JOINTS];
        for (i, dst) in axes.iter_mut().enumerate() {
            if (self.config.active_mask & (1u16 << i)) != 0 {
                let q0 = self.crouch_q_start[i];
                let q1 = self.config.q_belly_rest[i];
                *dst = JointAxisTarget {
                    pos_rad: q0 + s * (q1 - q0),
                    vel_rad_s: 0.0,
                    torque_ff_nm: 0.0,
                    kp_scale: self.config.crouch_kp_scale,
                    kd_scale: self.config.crouch_kd_scale,
                };
            }
        }
        JointBusCommand {
            mode: JointOutputMode::ImpedanceControl,
            active_mask: self.config.active_mask,
            axes,
        }
    }

    fn build_stand_neutral_command(&self) -> JointBusCommand {
        let mut axes = [JointAxisTarget::ZERO; MAX_JOINTS];
        for (i, dst) in axes.iter_mut().enumerate() {
            if (self.config.active_mask & (1u16 << i)) != 0 {
                *dst = JointAxisTarget {
                    pos_rad: self.config.q_stand_neutral[i],
                    vel_rad_s: 0.0,
                    torque_ff_nm: 0.0,
                    kp_scale: 1.0,
                    kd_scale: 1.0,
                };
            }
        }
        JointBusCommand {
            mode: JointOutputMode::ImpedanceControl,
            active_mask: self.config.active_mask,
            axes,
        }
    }

    fn capture_crouch_start(&mut self, now_us: u64, q_meas: &[f32; MAX_JOINTS]) {
        for (i, dst) in self.crouch_q_start.iter_mut().enumerate() {
            let m = q_meas[i];
            *dst = if m.is_finite() {
                m.clamp(-JOINT_POS_MAX_RAD, JOINT_POS_MAX_RAD)
            } else {
                self.config.q_belly_rest[i]
            };
        }
        self.crouch_start_us = Some(now_us);
        self.phase = PosturePhase::Crouching;
    }

    /// Evaluates one deterministic control step at MCU time `now_us`.
    ///
    /// Contract:
    /// - Physical RC `arm_switch_active == false` (`rc_arm_low_veto == true`) preempts every phase
    ///   immediately to [`JointOutputMode::TorqueOff`] (`0 W`).
    /// - Once `Crouching` begins, `q_meas` and `start_us` are captured once and cannot be restarted
    ///   or cancelled by repeated crouch triggers, recovered companion targets, or stand requests;
    ///   before `700 ms` every active joint tracks `q_start + s(t) * (Q_BELLY_REST - q_start)` with
    ///   `config.crouch_kd_scale()` and zero feedforward torque, and at `>= 700 ms` torque turns off.
    /// - VBUS under-voltage (`vbus_mv[i] <= vbus_cutoff_mv` across `0..active_vbus_rails`) latches
    ///   until disarmed and at `TorqueOff` with all active rails strictly above `vbus_cutoff_mv`.
    #[must_use]
    pub fn step(
        &mut self,
        now_us: u64,
        mux_out: MuxOutput,
        rc_arm_low_veto: bool,
        vbus_mv: [u16; 2],
        q_meas: &[f32; MAX_JOINTS],
    ) -> JointBusCommand {
        let was_continuous_p1_stand = self.in_continuous_p1_stand;
        self.in_continuous_p1_stand = false;

        let vbus_under = self.is_vbus_under_cutoff(vbus_mv);
        if vbus_under {
            self.vbus_fault_latched = true;
        }

        // 1. Physical RC arm-low hard veto preempts every phase immediately (`0 W` same tick).
        if rc_arm_low_veto {
            self.phase = PosturePhase::TorqueOff;
            self.crouch_start_us = None;
            self.maybe_clear_vbus_latch(vbus_under, mux_out.armed);
            return JointBusCommand::torque_off(self.config.active_mask);
        }

        // 2. Active non-preemptible 700 ms cosine descent to Q_BELLY_REST -> 0 W TorqueOff.
        if self.phase == PosturePhase::Crouching {
            let start_us = self.crouch_start_us.unwrap_or(now_us);
            let elapsed_us = now_us.saturating_sub(start_us);
            if elapsed_us >= LEGGED_CROUCH_DURATION_US {
                self.phase = PosturePhase::TorqueOff;
                self.crouch_start_us = None;
                self.maybe_clear_vbus_latch(vbus_under, mux_out.armed);
                return JointBusCommand::torque_off(self.config.active_mask);
            }
            let s = cosine_ramp_fraction(elapsed_us, LEGGED_CROUCH_DURATION_US);
            return self.build_crouch_command(s);
        }

        // Clear a latched VBUS fault only when disarmed and at rest with healthy active rails.
        self.maybe_clear_vbus_latch(vbus_under, mux_out.armed);

        // 3. Evaluate crouch triggers (VBUS latch, McuFailsafe, Companion Disarm / BellyFlopPerch,
        //    Biped P1 lockout, P1 !aux_posture_stand, or Quadruped P1 stand denied on deflected sticks).
        let p1_crouch = match mux_out.command {
            MuxCommand::DirectCrsfOverride(rc) => {
                if self.config.domain == VehicleDomain::Biped || !rc.aux_posture_stand {
                    true
                } else if was_continuous_p1_stand {
                    false
                } else {
                    !rc_sticks_centered(&rc)
                }
            }
            _ => false,
        };
        let crouch_requested = self.vbus_fault_latched
            || matches!(
                mux_out.command,
                MuxCommand::McuFailsafe(FailsafeAction::CrouchSafe)
                    | MuxCommand::CompanionAutonomous(
                        AutonomousAction::Disarm | AutonomousAction::BellyFlopPerch
                    )
            )
            || p1_crouch;

        if crouch_requested {
            if matches!(
                self.phase,
                PosturePhase::PassThroughPolicy | PosturePhase::KinematicStand
            ) {
                self.capture_crouch_start(now_us, q_meas);
                return self.build_crouch_command(0.0);
            }
            self.phase = PosturePhase::TorqueOff;
            return JointBusCommand::torque_off(self.config.active_mask);
        }

        // 4. Disarmed state remains strictly 0 W TorqueOff.
        if !mux_out.armed {
            self.phase = PosturePhase::TorqueOff;
            return JointBusCommand::torque_off(self.config.active_mask);
        }

        // 5. Armed, healthy VBUS, no crouch request.
        match mux_out.command {
            MuxCommand::DirectCrsfOverride(_) => {
                // Reachable only for Quadruped + aux_posture_stand (centered on entry; post-entry
                // stick deflections are ignored here until Gate-3 M4.2 adds bounded posture trim).
                // shortcut: Quadruped P1_KINEMATIC_STAND holds q_stand_neutral directly without a 1.0 s stand-up ramp or stick roll/pitch/height trim, add ramp and trim in Gate-3 M4.2
                self.phase = PosturePhase::KinematicStand;
                self.in_continuous_p1_stand = true;
                self.build_stand_neutral_command()
            }
            MuxCommand::CompanionAutonomous(AutonomousAction::LeggedJointTargets(targets)) => {
                let effective_mask = targets.active_mask & self.config.active_mask;
                if effective_mask == 0 {
                    self.phase = PosturePhase::TorqueOff;
                    return JointBusCommand::torque_off(self.config.active_mask);
                }
                let pos = targets.pos_rad();
                let vel = targets.vel_rad_s();
                let trq = targets.trq_nm();
                let kp = targets.kp_scale_f32();
                let kd = targets.kd_scale_f32();
                let mut axes = [JointAxisTarget::ZERO; MAX_JOINTS];
                for (i, dst) in axes.iter_mut().enumerate() {
                    if (effective_mask & (1u16 << i)) != 0 {
                        *dst = JointAxisTarget {
                            pos_rad: pos[i],
                            vel_rad_s: vel[i],
                            torque_ff_nm: trq[i],
                            kp_scale: kp[i],
                            kd_scale: kd[i],
                        };
                    }
                }
                self.phase = PosturePhase::PassThroughPolicy;
                JointBusCommand {
                    mode: JointOutputMode::ImpedanceControl,
                    active_mask: effective_mask,
                    axes,
                }
            }
            MuxCommand::CompanionAutonomous(
                AutonomousAction::HoldPosition | AutonomousAction::Velocity(_),
            )
            | MuxCommand::CompanionTeleop { .. } => {
                // shortcut: companion velocity-to-gait locomotion runs in bbpolicy (M2.3), not MCU; keep TorqueOff when rested or hold q_stand_neutral if already energized
                if self.phase == PosturePhase::TorqueOff {
                    JointBusCommand::torque_off(self.config.active_mask)
                } else {
                    self.build_stand_neutral_command()
                }
            }
            MuxCommand::CompanionAutonomous(
                AutonomousAction::Disarm | AutonomousAction::BellyFlopPerch,
            )
            | MuxCommand::McuFailsafe(_) => {
                self.phase = PosturePhase::TorqueOff;
                JointBusCommand::torque_off(self.config.active_mask)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mux::{CommandMux, RcLinkStatsTimeout};
    use crate::param::RcPolicy;
    use bbwire::{CompanionCommand, CompanionMode, ControlAuthority, LeggedJointTargets};

    fn rc(
        t_us: u64,
        arm: bool,
        ovr: bool,
        stand: bool,
        roll: f32,
        pitch: f32,
        yaw: f32,
        throttle: f32,
    ) -> CrsfInput {
        CrsfInput {
            last_frame_us: t_us,
            last_link_stats_us: t_us,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: arm,
            override_switch_active: ovr,
            aux_posture_stand: stand,
            roll_norm: roll,
            pitch_norm: pitch,
            yaw_norm: yaw,
            throttle_norm: throttle,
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

    fn sample_targets(mask: u16, pos0: f32, pos1: f32) -> LeggedJointTargets {
        let mut pos = [0.0f32; MAX_JOINTS];
        pos[0] = pos0;
        pos[1] = pos1;
        LeggedJointTargets::from_physical(
            mask,
            &pos,
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[1.0; MAX_JOINTS],
            &[0.5; MAX_JOINTS],
        )
        .unwrap()
    }

    fn quad_config() -> LeggedPostureConfig {
        let mut rest = [0.0f32; MAX_JOINTS];
        let mut stand = [0.0f32; MAX_JOINTS];
        rest[0] = -1.2;
        rest[1] = 2.0;
        rest[2] = -0.6;
        stand[0] = 0.3;
        stand[1] = -0.8;
        stand[2] = 0.5;
        LeggedPostureConfig::new(
            VehicleDomain::Quadruped,
            0x0007, // axes 0, 1, 2 active
            rest,
            stand,
            0.85,
            1.85, // configured high kd
            2,
            DEFAULT_SPLIT_RAIL_VBUS_CUTOFF_MV,
        )
        .unwrap()
    }

    fn biped_3s_config() -> LeggedPostureConfig {
        let mut rest = [0.0f32; MAX_JOINTS];
        let mut stand = [0.0f32; MAX_JOINTS];
        rest[0] = -0.9;
        rest[1] = 1.4;
        stand[0] = 0.2;
        stand[1] = -0.4;
        LeggedPostureConfig::new(
            VehicleDomain::Biped,
            0x1FFF, // 13-DoF PhoneBot
            rest,
            stand,
            0.9,
            1.9,
            1,      // single 3S rail
            10_200, // explicit 3S cutoff
        )
        .unwrap()
    }

    /// Arms `mux` via RC (with spring-centered 0.5 throttle, override off) on neutral `HoldPosition`,
    /// then transitions into `PassThroughPolicy` with `LeggedJointTargets`.
    fn arm_into_policy(
        domain: VehicleDomain,
        cfg: LeggedPostureConfig,
        vbus: [u16; 2],
        q_meas: &[f32; MAX_JOINTS],
    ) -> (CommandMux, LeggedPostureSupervisor, u64) {
        let mut mux = CommandMux::with_rc_policy(domain, RcPolicy::Required);
        let mut sup = LeggedPostureSupervisor::new(cfg);

        // Clean disarm -> arm with spring-centered throttle = 0.5 against neutral HoldPosition.
        mux.update_companion_command(10_000, cmd(1, 10_000, CompanionMode::HoldPosition));
        mux.update_crsf(rc(10_000, false, false, false, 0.0, 0.0, 0.0, 0.5));
        let out0 = mux.step(10_000);
        assert!(!out0.armed && mux.seen_clean_disarm());
        let cmd0 = sup.step(10_000, out0, mux.rc_arm_low_veto(), vbus, q_meas);
        assert_eq!(cmd0.mode, JointOutputMode::TorqueOff);

        mux.update_companion_command(20_000, cmd(2, 20_000, CompanionMode::HoldPosition));
        mux.update_crsf(rc(20_000, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out1 = mux.step(20_000);
        assert!(out1.armed);
        let _ = sup.step(20_000, out1, mux.rc_arm_low_veto(), vbus, q_meas);

        // Now send LeggedJointTargets -> PassThroughPolicy.
        let targets = sample_targets(cfg.active_mask(), 0.8, -0.4);
        mux.update_companion_command(
            30_000,
            cmd(3, 30_000, CompanionMode::LeggedJointTargets(targets)),
        );
        mux.update_crsf(rc(30_000, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out2 = mux.step(30_000);
        assert!(out2.armed);
        let cmd2 = sup.step(30_000, out2, mux.rc_arm_low_veto(), vbus, q_meas);
        assert_eq!(sup.phase(), PosturePhase::PassThroughPolicy);
        assert_eq!(cmd2.mode, JointOutputMode::ImpedanceControl);
        assert!((cmd2.axes[0].pos_rad - 0.8).abs() <= 0.001);
        (mux, sup, 30_000)
    }

    // spec: crsf-mux / `#![no_std]` legged `CommandMux`, `JointBus` traits, and single-owner-timed `LeggedPostureSupervisor`
    #[test]
    fn config_validation_and_joint_bus_trait_wire_round_trip() {
        let zero = [0.0f32; MAX_JOINTS];
        assert_eq!(
            LeggedPostureConfig::new(
                VehicleDomain::Quadcopter,
                1,
                zero,
                zero,
                1.0,
                2.0,
                2,
                15_300
            ),
            Err(LeggedConfigError::NotALeggedDomain)
        );
        assert_eq!(
            LeggedPostureConfig::new(VehicleDomain::Quadruped, 0, zero, zero, 1.0, 2.0, 2, 15_300),
            Err(LeggedConfigError::EmptyActiveMask)
        );
        let mut bad_q = zero;
        bad_q[0] = f32::NAN;
        assert_eq!(
            LeggedPostureConfig::new(
                VehicleDomain::Quadruped,
                1,
                bad_q,
                zero,
                1.0,
                2.0,
                2,
                15_300
            ),
            Err(LeggedConfigError::InvalidJointAngle)
        );
        assert_eq!(
            LeggedPostureConfig::new(VehicleDomain::Quadruped, 1, zero, zero, 1.0, 0.0, 2, 15_300),
            Err(LeggedConfigError::InvalidGainScale)
        );
        assert_eq!(
            LeggedPostureConfig::new(VehicleDomain::Quadruped, 1, zero, zero, 1.0, 2.0, 0, 15_300),
            Err(LeggedConfigError::InvalidVbusRailCount)
        );
        assert_eq!(
            LeggedPostureConfig::new(VehicleDomain::Quadruped, 1, zero, zero, 1.0, 2.0, 3, 15_300),
            Err(LeggedConfigError::InvalidVbusRailCount)
        );
        assert_eq!(
            LeggedPostureConfig::new(VehicleDomain::Quadruped, 1, zero, zero, 1.0, 2.0, 2, 0),
            Err(LeggedConfigError::ZeroVbusCutoff)
        );
        let valid_cfg = quad_config();
        assert_eq!(valid_cfg.crouch_kp_scale(), 0.85);
        assert_eq!(valid_cfg.crouch_kd_scale(), 1.85);
        assert_eq!(valid_cfg.active_vbus_rails(), 2);
        assert_eq!(valid_cfg.vbus_cutoff_mv(), 15_300);
        assert_eq!(cosine_ramp_fraction(0, 0), 1.0);
        assert_eq!(cosine_ramp_fraction(0, 700_000), 0.0);
        assert_eq!(cosine_ramp_fraction(700_000, 700_000), 1.0);
        assert_eq!(cosine_ramp_fraction(900_000, 700_000), 1.0);
        assert!((cosine_ramp_fraction(350_000, 700_000) - 0.5).abs() <= 1e-6);

        struct MockBus {
            last_cmd: Option<JointBusCommand>,
            stopped: bool,
            telem: JointBusTelemetry,
        }
        impl JointBus for MockBus {
            type Error = ();
            fn write_targets(&mut self, cmd: &JointBusCommand) -> Result<(), ()> {
                self.last_cmd = Some(*cmd);
                Ok(())
            }
            fn read_telemetry(&mut self) -> Result<JointBusTelemetry, ()> {
                Ok(self.telem)
            }
            fn command_stop_all(&mut self) -> Result<(), ()> {
                self.stopped = true;
                Ok(())
            }
        }
        let mut axes = [JointAxisState::default(); MAX_JOINTS];
        axes[0] = JointAxisState {
            pos_rad: 1.5,
            vel_rad_s: -2.0,
            torque_nm: 3.5,
            temp_c: 41,
            fault: 0,
        };
        let mut bus = MockBus {
            last_cmd: None,
            stopped: false,
            telem: JointBusTelemetry {
                uptime_us: 99_000,
                active_mask: 0x0001,
                axes,
                vbus_mv: [19_200, 19_150],
            },
        };
        bus.write_targets(&JointBusCommand::torque_off(0x0001))
            .unwrap();
        assert_eq!(bus.last_cmd.unwrap().mode, JointOutputMode::TorqueOff);
        bus.command_stop_all().unwrap();
        assert!(bus.stopped);
        let rd = bus.read_telemetry().unwrap();
        assert_eq!(rd.measured_positions_rad()[0], 1.5);
        let wire = rd.to_wire(&[1.0; MAX_JOINTS], &[2.0; MAX_JOINTS]).unwrap();
        assert_eq!(wire.uptime_us, 99_000);
        assert_eq!(wire.vbus_mv, [19_200, 19_150]);
        assert!((wire.pos_rad()[0] - 1.5).abs() <= 0.001);
        assert_eq!(wire.kd_scale[0], 255);
    }

    // spec: crsf-mux / `#![no_std]` legged `CommandMux`, `JointBus` traits, and single-owner-timed `LeggedPostureSupervisor`
    #[test]
    fn non_preemptible_700ms_damped_cosine_crouch_ignores_350ms_recovery_and_stand_requests() {
        let cfg = quad_config();
        let vbus_ok = [19_500, 19_400];
        let mut q_meas = [0.0f32; MAX_JOINTS];
        // Unequal measured vs Q_BELLY_REST ([-1.2, 2.0, -0.6]) across all 3 active joints.
        q_meas[0] = 0.8; // delta = -2.0
        q_meas[1] = -1.0; // delta = +3.0
        q_meas[2] = 0.4; // delta = -1.0

        let (mut mux, mut sup, t_active) =
            arm_into_policy(VehicleDomain::Quadruped, cfg, vbus_ok, &q_meas);

        // Companion dies (> 200 ms silence): at t0 = t_active + 200_001, mux requests CrouchSafe.
        let t0 = t_active + 200_001;
        mux.update_crsf(rc(t0, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_t0 = mux.step(t0);
        assert_eq!(
            out_t0.command,
            MuxCommand::McuFailsafe(FailsafeAction::CrouchSafe)
        );
        let c0 = sup.step(t0, out_t0, mux.rc_arm_low_veto(), vbus_ok, &q_meas);
        assert_eq!(sup.phase(), PosturePhase::Crouching);
        assert_eq!(c0.mode, JointOutputMode::ImpedanceControl);
        // At t = 0 ms: s(0) = 0.0 -> q == q_start, high kd = 1.85, tau_ff = 0.0, inactive axis 3 zero.
        for i in 0..3 {
            assert!((c0.axes[i].pos_rad - q_meas[i]).abs() <= 1e-6);
            assert_eq!(c0.axes[i].kd_scale, 1.85);
            assert_eq!(c0.axes[i].kp_scale, 0.85);
            assert_eq!(c0.axes[i].torque_ff_nm, 0.0);
        }
        assert_eq!(c0.axes[3], JointAxisTarget::ZERO);

        // Move q_meas drastically mid-ramp to prove supervisor captured q_start ONCE at entry.
        let mut q_drifted = [0.0f32; MAX_JOINTS];
        q_drifted[0] = -0.1;
        q_drifted[1] = 0.2;
        q_drifted[2] = -0.3;

        // t = 175 ms: s(0.25) = 0.5 * (1 - cos(pi/4)) = 0.14644661 (repeated McuFailsafe trigger).
        let t175 = t0 + 175_000;
        mux.update_crsf(rc(t175, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_175 = mux.step(t175);
        let c175 = sup.step(t175, out_175, mux.rc_arm_low_veto(), vbus_ok, &q_drifted);
        let s175: f32 = 0.146_446_61;
        assert_eq!(c175.mode, JointOutputMode::ImpedanceControl);
        for i in 0..3 {
            let expected = q_meas[i] + s175 * (cfg.q_belly_rest()[i] - q_meas[i]);
            assert!((c175.axes[i].pos_rad - expected).abs() <= 1e-5);
            assert_eq!(c175.axes[i].kd_scale, 1.85);
        }

        // t = 350 ms midpoint: companion recovers sending fresh LeggedJointTargets!
        // Must NOT cancel or restart descent: exact s(0.5) = 0.5 midpoint & high kd = 1.85.
        let t350 = t0 + 350_000;
        let rec_targets = sample_targets(cfg.active_mask(), 2.5, -2.5);
        mux.update_companion_command(
            t350,
            cmd(4, t350, CompanionMode::LeggedJointTargets(rec_targets)),
        );
        mux.update_crsf(rc(t350, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_350 = mux.step(t350);
        assert_eq!(out_350.authority(), ControlAuthority::CompanionAutonomous);
        let c350 = sup.step(t350, out_350, mux.rc_arm_low_veto(), vbus_ok, &q_drifted);
        assert_eq!(sup.phase(), PosturePhase::Crouching);
        assert_eq!(c350.mode, JointOutputMode::ImpedanceControl);
        for i in 0..3 {
            let expected_mid = 0.5 * (q_meas[i] + cfg.q_belly_rest()[i]);
            assert!((c350.axes[i].pos_rad - expected_mid).abs() <= 1e-5);
            assert_eq!(c350.axes[i].kd_scale, 1.85);
            assert_eq!(c350.axes[i].torque_ff_nm, 0.0);
        }

        // t = 351 ms: P1 stand request (override=true, aux_posture_stand=true, centered sticks)
        // must ALSO NOT cancel or restart the active descent.
        let t351 = t0 + 351_000;
        mux.update_crsf(rc(t351, true, true, true, 0.0, 0.0, 0.0, 0.5));
        let out_351 = mux.step(t351);
        assert_eq!(out_351.authority(), ControlAuthority::DirectCrsfOverride);
        let c351 = sup.step(t351, out_351, mux.rc_arm_low_veto(), vbus_ok, &q_drifted);
        assert_eq!(sup.phase(), PosturePhase::Crouching);
        assert_eq!(c351.mode, JointOutputMode::ImpedanceControl);
        assert_eq!(c351.axes[0].kd_scale, 1.85);

        // t = 525 ms: s(0.75) = 0.5 * (1 - cos(3pi/4)) = 0.85355339.
        let t525 = t0 + 525_000;
        mux.update_crsf(rc(t525, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_525 = mux.step(t525);
        let c525 = sup.step(t525, out_525, mux.rc_arm_low_veto(), vbus_ok, &q_drifted);
        let s525: f32 = 0.853_553_39;
        for i in 0..3 {
            let expected = q_meas[i] + s525 * (cfg.q_belly_rest()[i] - q_meas[i]);
            assert!((c525.axes[i].pos_rad - expected).abs() <= 1e-5);
            assert_eq!(c525.axes[i].kd_scale, 1.85);
        }

        // t = 700 ms: TorqueOff (0 W) exact!
        let t700 = t0 + 700_000;
        mux.update_crsf(rc(t700, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_700 = mux.step(t700);
        let c700 = sup.step(t700, out_700, mux.rc_arm_low_veto(), vbus_ok, &q_drifted);
        assert_eq!(sup.phase(), PosturePhase::TorqueOff);
        assert_eq!(c700, JointBusCommand::torque_off(cfg.active_mask()));

        // t = 701 ms (still in McuFailsafe): stays TorqueOff (0 W).
        let t701 = t0 + 701_000;
        mux.update_crsf(rc(t701, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_701 = mux.step(t701);
        let c701 = sup.step(t701, out_701, mux.rc_arm_low_veto(), vbus_ok, &q_drifted);
        assert_eq!(c701, JointBusCommand::torque_off(cfg.active_mask()));
    }

    // spec: crsf-mux / `#![no_std]` legged `CommandMux`, `JointBus` traits, and single-owner-timed `LeggedPostureSupervisor`
    #[test]
    fn physical_rc_arm_low_preempts_mid_ramp_and_companion_disarm_requires_fresh_arming() {
        let cfg = quad_config();
        let vbus_ok = [19_500, 19_400];
        let mut q_meas = [0.0f32; MAX_JOINTS];
        q_meas[0] = 0.7;
        q_meas[1] = -0.5;
        q_meas[2] = 0.2;

        // 1. Companion Disarm starts 700 ms crouch, disarms mux, and requires fresh arming after.
        let (mut mux, mut sup, t_active) =
            arm_into_policy(VehicleDomain::Quadruped, cfg, vbus_ok, &q_meas);
        let t_disarm = t_active + 10_000;
        mux.update_companion_command(t_disarm, cmd(4, t_disarm, CompanionMode::Disarmed));
        mux.update_crsf(rc(t_disarm, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_d = mux.step(t_disarm);
        assert!(!out_d.armed && !mux.seen_clean_disarm());
        assert!(!mux.rc_arm_low_veto());
        let c_d0 = sup.step(t_disarm, out_d, mux.rc_arm_low_veto(), vbus_ok, &q_meas);
        assert_eq!(sup.phase(), PosturePhase::Crouching);
        assert_eq!(c_d0.mode, JointOutputMode::ImpedanceControl);
        assert_eq!(c_d0.axes[0].kd_scale, 1.85);

        // At 700 ms -> TorqueOff; sending fresh LeggedJointTargets while arm switch stays high
        // CANNOT resume torque without a fresh disarm-to-arm cycle!
        let t_done = t_disarm + 700_000;
        mux.update_crsf(rc(t_done, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_done = mux.step(t_done);
        let c_done = sup.step(t_done, out_done, mux.rc_arm_low_veto(), vbus_ok, &q_meas);
        assert_eq!(c_done, JointBusCommand::torque_off(cfg.active_mask()));

        let t_retry = t_done + 10_000;
        let targets = sample_targets(cfg.active_mask(), 0.5, -0.5);
        mux.update_companion_command(
            t_retry,
            cmd(5, t_retry, CompanionMode::LeggedJointTargets(targets)),
        );
        mux.update_crsf(rc(t_retry, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_retry = mux.step(t_retry);
        assert!(!out_retry.armed);
        let c_retry = sup.step(t_retry, out_retry, mux.rc_arm_low_veto(), vbus_ok, &q_meas);
        assert_eq!(c_retry, JointBusCommand::torque_off(cfg.active_mask()));

        // 2. Physical RC arm_switch_active == false mid-ramp (at 200 ms) cuts torque IMMEDIATELY.
        let (mut mux2, mut sup2, t_act2) =
            arm_into_policy(VehicleDomain::Quadruped, cfg, vbus_ok, &q_meas);
        let t_fs = t_act2 + 200_001;
        mux2.update_crsf(rc(t_fs, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_fs = mux2.step(t_fs);
        let _ = sup2.step(t_fs, out_fs, mux2.rc_arm_low_veto(), vbus_ok, &q_meas);
        assert_eq!(sup2.phase(), PosturePhase::Crouching);

        let t_kill = t_fs + 200_000;
        mux2.update_crsf(rc(t_kill, false, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_kill = mux2.step(t_kill);
        assert!(!out_kill.armed && mux2.rc_arm_low_veto());
        let c_kill = sup2.step(t_kill, out_kill, mux2.rc_arm_low_veto(), vbus_ok, &q_meas);
        assert_eq!(sup2.phase(), PosturePhase::TorqueOff);
        assert_eq!(c_kill, JointBusCommand::torque_off(cfg.active_mask()));
    }

    // spec: crsf-mux / `#![no_std]` legged `CommandMux`, `JointBus` traits, and single-owner-timed `LeggedPostureSupervisor`
    #[test]
    fn biped_p1_lockout_quadruped_denied_stand_crouch_and_post_entry_stick_ignore() {
        let vbus_quad = [19_500, 19_400];
        let vbus_3s = [11_100, 0];
        let mut q_meas = [0.0f32; MAX_JOINTS];
        q_meas[0] = 0.6;
        q_meas[1] = -0.3;

        // 1. Biped: P1 + aux_posture_stand == true with centered sticks STILL forces crouch -> 0 W.
        let b_cfg = biped_3s_config();
        let (mut b_mux, mut b_sup, t_b) =
            arm_into_policy(VehicleDomain::Biped, b_cfg, vbus_3s, &q_meas);
        let t_bp1 = t_b + 10_000;
        b_mux.update_crsf(rc(t_bp1, true, true, true, 0.0, 0.0, 0.0, 0.5));
        let b_out = b_mux.step(t_bp1);
        assert_eq!(b_out.authority(), ControlAuthority::DirectCrsfOverride);
        let b_c = b_sup.step(t_bp1, b_out, b_mux.rc_arm_low_veto(), vbus_3s, &q_meas);
        assert_eq!(b_sup.phase(), PosturePhase::Crouching);
        assert_eq!(b_c.axes[0].kd_scale, 1.9);
        let b_end = b_sup.step(
            t_bp1 + 700_000,
            b_out,
            b_mux.rc_arm_low_veto(),
            vbus_3s,
            &q_meas,
        );
        assert_eq!(b_end, JointBusCommand::torque_off(b_cfg.active_mask()));

        // 2. Quadruped entering P1 with aux_posture_stand == true and DEFLECTED sticks:
        //    stand entry denied -> triggers crouch (does NOT hold prior policy targets!).
        let q_cfg = quad_config();
        let (mut q_mux, mut q_sup, t_q) =
            arm_into_policy(VehicleDomain::Quadruped, q_cfg, vbus_quad, &q_meas);
        let t_denied = t_q + 10_000;
        q_mux.update_crsf(rc(t_denied, true, true, true, 0.25, 0.0, 0.0, 0.5));
        let out_denied = q_mux.step(t_denied);
        let c_denied = q_sup.step(
            t_denied,
            out_denied,
            q_mux.rc_arm_low_veto(),
            vbus_quad,
            &q_meas,
        );
        assert_eq!(q_sup.phase(), PosturePhase::Crouching);
        assert_eq!(c_denied.axes[0].kd_scale, 1.85);
        assert!((c_denied.axes[0].pos_rad - q_meas[0]).abs() <= 1e-6);

        // 3. Quadruped entering P1 with aux_posture_stand == true and CENTERED sticks ->
        //    KinematicStand; moving sticks AFTER entry keeps q_stand_neutral steady;
        //    toggling aux_posture_stand LOW crouches to 0 W.
        let (mut q_mux2, mut q_sup2, t_q2) =
            arm_into_policy(VehicleDomain::Quadruped, q_cfg, vbus_quad, &q_meas);
        let t_stand = t_q2 + 10_000;
        q_mux2.update_crsf(rc(t_stand, true, true, true, 0.0, 0.0, 0.0, 0.5));
        let out_stand = q_mux2.step(t_stand);
        let c_stand = q_sup2.step(
            t_stand,
            out_stand,
            q_mux2.rc_arm_low_veto(),
            vbus_quad,
            &q_meas,
        );
        assert_eq!(q_sup2.phase(), PosturePhase::KinematicStand);
        assert_eq!(c_stand.axes[0].pos_rad, q_cfg.q_stand_neutral()[0]);
        assert_eq!(c_stand.axes[1].pos_rad, q_cfg.q_stand_neutral()[1]);
        for i in 12..MAX_JOINTS {
            assert_eq!(c_stand.axes[i], JointAxisTarget::ZERO);
        }

        let t_moved = t_stand + 20_000;
        q_mux2.update_crsf(rc(t_moved, true, true, true, 0.8, -0.7, 0.9, 0.5));
        let out_moved = q_mux2.step(t_moved);
        let c_moved = q_sup2.step(
            t_moved,
            out_moved,
            q_mux2.rc_arm_low_veto(),
            vbus_quad,
            &q_meas,
        );
        assert_eq!(q_sup2.phase(), PosturePhase::KinematicStand);
        assert_eq!(c_moved.axes[0].pos_rad, q_cfg.q_stand_neutral()[0]);

        let t_low_sw = t_moved + 10_000;
        q_mux2.update_crsf(rc(t_low_sw, true, true, false, 0.0, 0.0, 0.0, 0.5));
        let out_low_sw = q_mux2.step(t_low_sw);
        let c_low_sw = q_sup2.step(
            t_low_sw,
            out_low_sw,
            q_mux2.rc_arm_low_veto(),
            vbus_quad,
            &q_meas,
        );
        assert_eq!(q_sup2.phase(), PosturePhase::Crouching);
        assert_eq!(c_low_sw.axes[0].kd_scale, 1.85);
    }

    // spec: crsf-mux / `#![no_std]` legged `CommandMux`, `JointBus` traits, and single-owner-timed `LeggedPostureSupervisor`
    #[test]
    fn active_rail_vbus_cutoff_boundaries_and_rebound_latch_for_split_and_3s_single_rail() {
        let q_cfg = quad_config();
        let mut q_meas = [0.0f32; MAX_JOINTS];
        q_meas[0] = 0.5;
        q_meas[1] = -0.5;

        // 1. Split-rail Quadruped (2 active rails @ 15_300 mV): test rail 0 and rail 1 independently.
        for low_rail in 0..2usize {
            let healthy_edge = [15_301, 15_301];
            let (mut mux, mut sup, t) =
                arm_into_policy(VehicleDomain::Quadruped, q_cfg, healthy_edge, &q_meas);
            assert!(!sup.vbus_fault_latched());
            assert_eq!(sup.phase(), PosturePhase::PassThroughPolicy);

            let mut trip_vbus = [15_301, 15_301];
            trip_vbus[low_rail] = 15_300;
            let t_trip = t + 10_000;
            let targets = sample_targets(q_cfg.active_mask(), 0.5, -0.5);
            mux.update_companion_command(
                t_trip,
                cmd(4, t_trip, CompanionMode::LeggedJointTargets(targets)),
            );
            mux.update_crsf(rc(t_trip, true, false, false, 0.0, 0.0, 0.0, 0.5));
            let out_trip = mux.step(t_trip);
            let c_trip = sup.step(t_trip, out_trip, mux.rc_arm_low_veto(), trip_vbus, &q_meas);
            assert!(sup.vbus_fault_latched());
            assert_eq!(sup.phase(), PosturePhase::Crouching);
            assert_eq!(c_trip.axes[0].kd_scale, 1.85);

            // Finish 700 ms descent with unloaded pack rebound to 16_500 mV: fault STAYS latched!
            let t_done = t_trip + 700_000;
            mux.update_companion_command(
                t_done,
                cmd(5, t_done, CompanionMode::LeggedJointTargets(targets)),
            );
            mux.update_crsf(rc(t_done, true, false, false, 0.0, 0.0, 0.0, 0.5));
            let out_done = mux.step(t_done);
            let c_done = sup.step(
                t_done,
                out_done,
                mux.rc_arm_low_veto(),
                [16_500, 16_500],
                &q_meas,
            );
            assert_eq!(c_done, JointBusCommand::torque_off(q_cfg.active_mask()));
            assert!(sup.vbus_fault_latched());

            // Next tick still armed with rebounded 16_500 mV: stays latched TorqueOff.
            let t_rebound = t_done + 10_000;
            mux.update_companion_command(
                t_rebound,
                cmd(6, t_rebound, CompanionMode::LeggedJointTargets(targets)),
            );
            mux.update_crsf(rc(t_rebound, true, false, false, 0.0, 0.0, 0.0, 0.5));
            let out_reb = mux.step(t_rebound);
            let c_reb = sup.step(
                t_rebound,
                out_reb,
                mux.rc_arm_low_veto(),
                [16_500, 16_500],
                &q_meas,
            );
            assert_eq!(c_reb, JointBusCommand::torque_off(q_cfg.active_mask()));
            assert!(sup.vbus_fault_latched());

            // Disarm while rails are STILL under cutoff keeps fault latched.
            let t_still_low = t_rebound + 10_000;
            mux.update_crsf(rc(t_still_low, false, false, false, 0.0, 0.0, 0.0, 0.5));
            let out_still_low = mux.step(t_still_low);
            let _ = sup.step(
                t_still_low,
                out_still_low,
                mux.rc_arm_low_veto(),
                trip_vbus,
                &q_meas,
            );
            assert!(sup.vbus_fault_latched());

            // Disarm with both rails > 15_300 clears latch.
            let t_clr = t_still_low + 10_000;
            mux.update_crsf(rc(t_clr, false, false, false, 0.0, 0.0, 0.0, 0.5));
            let out_clr = mux.step(t_clr);
            let _ = sup.step(
                t_clr,
                out_clr,
                mux.rc_arm_low_veto(),
                [16_500, 16_500],
                &q_meas,
            );
            assert!(!sup.vbus_fault_latched());
        }

        // 1b. Companion Disarm (rc_arm_low_veto == false) while VBUS latched finishes 700 ms
        //     crouch before clearing, and stays latched if rails remain under cutoff at 700 ms.
        let (mut cmux, mut csup, ct0) =
            arm_into_policy(VehicleDomain::Quadruped, q_cfg, [15_301, 15_301], &q_meas);
        let ct_trip = ct0 + 10_000;
        cmux.update_companion_command(ct_trip, cmd(4, ct_trip, CompanionMode::Disarmed));
        cmux.update_crsf(rc(ct_trip, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let cout_trip = cmux.step(ct_trip);
        assert!(!cout_trip.armed && !cmux.rc_arm_low_veto());
        let _ = csup.step(
            ct_trip,
            cout_trip,
            cmux.rc_arm_low_veto(),
            [15_300, 15_301],
            &q_meas,
        );
        assert!(csup.vbus_fault_latched());
        assert_eq!(csup.phase(), PosturePhase::Crouching);

        // At 700 ms completion while still under cutoff: reaches TorqueOff, latch STAYS set.
        let ct_done = ct_trip + 700_000;
        cmux.update_crsf(rc(ct_done, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let cout_done = cmux.step(ct_done);
        let c_done = csup.step(
            ct_done,
            cout_done,
            cmux.rc_arm_low_veto(),
            [15_300, 15_301],
            &q_meas,
        );
        assert_eq!(c_done, JointBusCommand::torque_off(q_cfg.active_mask()));
        assert!(csup.vbus_fault_latched());

        // Once rails rebound above 15_300 while disarmed at TorqueOff (no rc_arm_low_veto): clears.
        let ct_ok = ct_done + 10_000;
        cmux.update_crsf(rc(ct_ok, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let cout_ok = cmux.step(ct_ok);
        let _ = csup.step(
            ct_ok,
            cout_ok,
            cmux.rc_arm_low_veto(),
            [16_000, 16_000],
            &q_meas,
        );
        assert!(!csup.vbus_fault_latched());

        // 1c. Effective mask clamping (targets 0xFFFF clamped to config 0x0FFF) and HoldPosition
        //     from TorqueOff (stays TorqueOff) vs from PassThroughPolicy (holds q_stand_neutral).
        let mut hmux = CommandMux::for_domain(VehicleDomain::Quadruped);
        let mut hsup = LeggedPostureSupervisor::new(q_cfg);
        hmux.update_companion_command(10_000, cmd(1, 10_000, CompanionMode::HoldPosition));
        hmux.update_crsf(rc(10_000, false, false, false, 0.0, 0.0, 0.0, 0.5));
        let _ = hmux.step(10_000);
        hmux.update_crsf(rc(20_000, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let hout_rest = hmux.step(20_000);
        let hc_rest = hsup.step(
            20_000,
            hout_rest,
            hmux.rc_arm_low_veto(),
            [16_500, 16_500],
            &q_meas,
        );
        assert_eq!(hc_rest, JointBusCommand::torque_off(q_cfg.active_mask()));

        // Send over-wide active_mask 0xFFFF -> masked to config 0x0FFF; axes 12..16 remain ZERO.
        let wide_targets = sample_targets(0xFFFF, 0.4, -0.4);
        hmux.update_companion_command(
            30_000,
            cmd(2, 30_000, CompanionMode::LeggedJointTargets(wide_targets)),
        );
        hmux.update_crsf(rc(30_000, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let hout_wide = hmux.step(30_000);
        let hc_wide = hsup.step(
            30_000,
            hout_wide,
            hmux.rc_arm_low_veto(),
            [16_500, 16_500],
            &q_meas,
        );
        assert_eq!(hc_wide.active_mask, q_cfg.active_mask());
        assert!((hc_wide.axes[0].pos_rad - 0.4).abs() <= 0.001);
        assert!((hc_wide.axes[1].pos_rad + 0.4).abs() <= 0.001);
        for i in 12..MAX_JOINTS {
            assert_eq!(hc_wide.axes[i], JointAxisTarget::ZERO);
        }

        // Transitioning from PassThroughPolicy to HoldPosition holds q_stand_neutral.
        hmux.update_companion_command(40_000, cmd(3, 40_000, CompanionMode::HoldPosition));
        hmux.update_crsf(rc(40_000, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let hout_hold = hmux.step(40_000);
        let hc_hold = hsup.step(
            40_000,
            hout_hold,
            hmux.rc_arm_low_veto(),
            [16_500, 16_500],
            &q_meas,
        );
        assert_eq!(hc_hold.mode, JointOutputMode::ImpedanceControl);
        assert_eq!(hc_hold.axes[0].pos_rad, q_cfg.q_stand_neutral()[0]);

        // 2. Single-rail 3S Biped (active_vbus_rails = 1, cutoff = 10_200 mV):
        //    healthy 11_100 mV and 10_201 mV stay active with absent rail 1 == 0 mV;
        //    10_200 mV trips crouch -> 0 W.
        let b_cfg = biped_3s_config();
        let (mut b_mux, mut b_sup, t_b) =
            arm_into_policy(VehicleDomain::Biped, b_cfg, [11_100, 0], &q_meas);
        assert!(!b_sup.vbus_fault_latched());
        assert_eq!(b_sup.phase(), PosturePhase::PassThroughPolicy);

        let b_targets = sample_targets(b_cfg.active_mask(), 0.4, -0.4);
        let t_edge = t_b + 10_000;
        b_mux.update_companion_command(
            t_edge,
            cmd(4, t_edge, CompanionMode::LeggedJointTargets(b_targets)),
        );
        b_mux.update_crsf(rc(t_edge, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_edge = b_mux.step(t_edge);
        let _ = b_sup.step(
            t_edge,
            out_edge,
            b_mux.rc_arm_low_veto(),
            [10_201, 0],
            &q_meas,
        );
        assert!(!b_sup.vbus_fault_latched());
        assert_eq!(b_sup.phase(), PosturePhase::PassThroughPolicy);

        let t_trip = t_edge + 10_000;
        b_mux.update_companion_command(
            t_trip,
            cmd(5, t_trip, CompanionMode::LeggedJointTargets(b_targets)),
        );
        b_mux.update_crsf(rc(t_trip, true, false, false, 0.0, 0.0, 0.0, 0.5));
        let out_trip = b_mux.step(t_trip);
        let c_trip = b_sup.step(
            t_trip,
            out_trip,
            b_mux.rc_arm_low_veto(),
            [10_200, 0],
            &q_meas,
        );
        assert!(b_sup.vbus_fault_latched());
        assert_eq!(b_sup.phase(), PosturePhase::Crouching);
        assert_eq!(c_trip.axes[0].kd_scale, 1.9);
    }

    // spec: crsf-mux / `#![no_std]` legged `CommandMux`, `JointBus` traits, and single-owner-timed `LeggedPostureSupervisor`
    #[test]
    fn legged_mux_override_off_arming_rejects_joint_targets_and_accepts_belly_flop_perch() {
        for domain in [VehicleDomain::Biped, VehicleDomain::Quadruped] {
            let mut mux = CommandMux::for_domain(domain);
            let targets = sample_targets(0x000F, 0.3, -0.3);

            // Clean disarm with spring-centered 0.5 throttle while companion streams LeggedJointTargets.
            mux.update_companion_command(
                10_000,
                cmd(1, 10_000, CompanionMode::LeggedJointTargets(targets)),
            );
            mux.update_crsf(rc(10_000, false, false, false, 0.0, 0.0, 0.0, 0.5));
            assert!(mux.seen_clean_disarm());

            // Arm without override against non-neutral LeggedJointTargets -> REFUSED, latch cleared!
            mux.update_crsf(rc(20_000, true, false, false, 0.0, 0.0, 0.0, 0.5));
            let rej = mux.step(20_000);
            assert!(!rej.armed && !mux.seen_clean_disarm());

            // Deflected bipolar stick blocks clean disarm even with neutral BellyFlopPerch.
            mux.update_companion_command(30_000, cmd(2, 30_000, CompanionMode::BellyFlopPerch));
            mux.update_crsf(rc(30_000, false, false, false, 0.06, 0.0, 0.0, 0.5));
            assert!(!mux.seen_clean_disarm());

            // Centered bipolar sticks + BellyFlopPerch arms cleanly without override.
            mux.update_crsf(rc(40_000, false, false, false, 0.0, 0.0, 0.0, 0.5));
            assert!(mux.seen_clean_disarm());
            mux.update_crsf(rc(50_000, true, false, false, 0.0, 0.0, 0.0, 0.5));
            let armed = mux.step(50_000);
            assert!(armed.armed);
            assert_eq!(
                armed.command,
                MuxCommand::CompanionAutonomous(AutonomousAction::BellyFlopPerch)
            );
        }
    }

    // spec: crsf-mux / `#![no_std]` legged `CommandMux`, `JointBus` traits, and single-owner-timed `LeggedPostureSupervisor`
    #[test]
    fn quadruped_p1_reentry_after_any_companion_authority_enforces_centered_stick_gate() {
        let q_cfg = quad_config();
        let vbus_quad = [16_500, 16_500];
        let mut q_meas = [0.0f32; MAX_JOINTS];
        q_meas[0] = 0.1;
        q_meas[1] = -0.2;

        let companion_modes = [
            CompanionMode::HoldPosition,
            CompanionMode::AutonomousVelocity {
                vx_m_s: 0.4,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            CompanionMode::TeleopVelocity {
                vx_m_s: 0.3,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        ];

        for mode in companion_modes {
            let mut mux = CommandMux::for_domain(VehicleDomain::Quadruped);
            let mut sup = LeggedPostureSupervisor::new(q_cfg);

            // Clean disarm -> arm into centered P1 KinematicStand.
            mux.update_crsf(rc(10_000, false, true, false, 0.0, 0.0, 0.0, 0.5));
            let _ = sup.step(
                10_000,
                mux.step(10_000),
                mux.rc_arm_low_veto(),
                vbus_quad,
                &q_meas,
            );
            mux.update_crsf(rc(20_000, true, true, true, 0.0, 0.0, 0.0, 0.5));
            let c_stand = sup.step(
                20_000,
                mux.step(20_000),
                mux.rc_arm_low_veto(),
                vbus_quad,
                &q_meas,
            );
            assert_eq!(sup.phase(), PosturePhase::KinematicStand);
            assert_eq!(c_stand.axes[0].pos_rad, q_cfg.q_stand_neutral()[0]);

            // Positive control: continuous P1 with deflected roll stays KinematicStand.
            mux.update_crsf(rc(30_000, true, true, true, 0.7, 0.0, 0.0, 0.5));
            let c_cont = sup.step(
                30_000,
                mux.step(30_000),
                mux.rc_arm_low_veto(),
                vbus_quad,
                &q_meas,
            );
            assert_eq!(sup.phase(), PosturePhase::KinematicStand);
            assert_eq!(c_cont.axes[0].pos_rad, q_cfg.q_stand_neutral()[0]);
            assert_eq!(c_cont.axes[0].kd_scale, 1.0);

            // Exit override for one fresh companion tick: neutral hold pose is preserved,
            // while continuous-P1 stand eligibility is cleared.
            mux.update_companion_command(40_000, cmd(1, 40_000, mode));
            mux.update_crsf(rc(40_000, true, false, true, 0.0, 0.0, 0.0, 0.5));
            let out_comp = mux.step(40_000);
            assert!(out_comp.armed);
            let c_comp = sup.step(40_000, out_comp, mux.rc_arm_low_veto(), vbus_quad, &q_meas);
            assert_eq!(c_comp.mode, JointOutputMode::ImpedanceControl);
            assert_eq!(c_comp.axes[0].pos_rad, q_cfg.q_stand_neutral()[0]);

            // Re-enter P1 with stand high and roll = 0.7 -> MUST start crouch from q_meas
            // with configured crouch_kd_scale and complete the full 700 ms descent to TorqueOff.
            let t_reenter = 50_000;
            mux.update_crsf(rc(t_reenter, true, true, true, 0.7, 0.0, 0.0, 0.5));
            let c_re = sup.step(
                t_reenter,
                mux.step(t_reenter),
                mux.rc_arm_low_veto(),
                vbus_quad,
                &q_meas,
            );
            assert_eq!(sup.phase(), PosturePhase::Crouching);
            assert_eq!(c_re.axes[0].kd_scale, q_cfg.crouch_kd_scale());
            assert!((c_re.axes[0].pos_rad - q_meas[0]).abs() <= 1e-6);

            let t_mid = t_reenter + 350_000;
            mux.update_crsf(rc(t_mid, true, true, true, 0.0, 0.0, 0.0, 0.5));
            let c_mid = sup.step(
                t_mid,
                mux.step(t_mid),
                mux.rc_arm_low_veto(),
                vbus_quad,
                &q_meas,
            );
            assert_eq!(sup.phase(), PosturePhase::Crouching);
            let expected_mid = 0.5 * (q_meas[0] + q_cfg.q_belly_rest()[0]);
            assert!((c_mid.axes[0].pos_rad - expected_mid).abs() <= 1e-5);
            assert_eq!(c_mid.axes[0].kd_scale, q_cfg.crouch_kd_scale());

            let t_done = t_reenter + 700_000;
            mux.update_crsf(rc(t_done, true, true, true, 0.0, 0.0, 0.0, 0.5));
            let c_done = sup.step(
                t_done,
                mux.step(t_done),
                mux.rc_arm_low_veto(),
                vbus_quad,
                &q_meas,
            );
            assert_eq!(sup.phase(), PosturePhase::TorqueOff);
            assert_eq!(c_done, JointBusCommand::torque_off(q_cfg.active_mask()));
        }
    }

    // spec: crsf-mux / `#![no_std]` legged `CommandMux`, `JointBus` traits, and single-owner-timed `LeggedPostureSupervisor`
    #[test]
    fn rigid_domains_reject_legged_modes_on_arming_post_launch_and_domain_switch() {
        use crate::mixer::{BodyFeedback, mix_safe_envelope};
        use crate::mux::{NetworkArmReject, NetworkArmRequest};

        let targets = sample_targets(0x000F, 0.5, -0.5);
        let legged_modes = [
            CompanionMode::BellyFlopPerch,
            CompanionMode::LeggedJointTargets(targets),
        ];

        for (domain, expected_p4) in [
            (VehicleDomain::Quadcopter, FailsafeAction::LevelDescent),
            (VehicleDomain::Rover, FailsafeAction::SurfaceBrake),
            (VehicleDomain::SurfaceBoat, FailsafeAction::ZeroThrust),
        ] {
            for mode in legged_modes {
                // 1. Override-off RC arming MUST reject both BellyFlopPerch and LeggedJointTargets.
                let mut rc_mux = CommandMux::for_domain(domain);
                rc_mux.update_companion_command(10_000, cmd(1, 10_000, mode));
                rc_mux.update_crsf(rc(10_000, false, false, false, 0.0, 0.0, 0.0, 0.0));
                assert!(rc_mux.seen_clean_disarm());
                rc_mux.update_crsf(rc(20_000, true, false, false, 0.0, 0.0, 0.0, 0.0));
                let rc_arm_out = rc_mux.step(20_000);
                assert!(!rc_arm_out.armed);
                assert!(!rc_mux.seen_clean_disarm());

                // 2. Network arming (RcPolicy::Optional) after prior Disarm MUST also reject both.
                let mut net_mux = CommandMux::with_rc_policy(domain, RcPolicy::Optional);
                net_mux.update_companion_command(10_000, cmd(1, 10_000, CompanionMode::Disarmed));
                let _ = net_mux.step(10_000);
                net_mux.update_companion_command(20_000, cmd(2, 20_000, mode));
                let _ = net_mux.step(20_000);
                let net_res = net_mux.request_network_arm(
                    25_000,
                    NetworkArmRequest {
                        seq: 1,
                        timestamp_us: 25_000,
                        clock_locked: true,
                        vehicle_stationary: true,
                    },
                );
                assert_eq!(net_res, Err(NetworkArmReject::SetpointNotNeutral));
                assert!(!net_mux.is_armed());

                // 3. Post-launch rigid vehicle receiving either legged mode MUST enter domain
                //    McuFailsafe (not cut quad motors to 0 / disarm).
                let mut air_mux = CommandMux::for_domain(domain);
                air_mux
                    .update_companion_command(10_000, cmd(1, 10_000, CompanionMode::HoldPosition));
                air_mux.update_crsf(rc(10_000, false, false, false, 0.0, 0.0, 0.0, 0.0));
                let _ = air_mux.step(10_000);
                air_mux.update_crsf(rc(20_000, true, false, false, 0.0, 0.0, 0.0, 0.0));
                assert!(air_mux.step(20_000).armed);
                // Launch via 600 ms of domain-appropriate active velocity.
                let mut seq = 2u32;
                let mut t = 100_000u64;
                for _ in 0..7 {
                    let launch_mode = if domain == VehicleDomain::Quadcopter {
                        CompanionMode::AutonomousVelocity {
                            vx_m_s: 0.0,
                            vy_m_s: 0.0,
                            vz_m_s: -1.0,
                            yaw_rate_rad_s: 0.0,
                        }
                    } else {
                        CompanionMode::AutonomousVelocity {
                            vx_m_s: 1.0,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        }
                    };
                    air_mux.update_companion_command(t, cmd(seq, t, launch_mode));
                    air_mux.update_crsf(rc(t, true, false, false, 0.0, 0.0, 0.0, 0.0));
                    let _ = air_mux.step(t);
                    seq += 1;
                    t += 100_000;
                }
                assert!(air_mux.has_launched());

                // Inject legged mode while airborne/launched -> domain P4 failsafe, stays armed.
                air_mux.update_companion_command(t, cmd(seq, t, mode));
                air_mux.update_crsf(rc(t, true, false, false, 0.0, 0.0, 0.0, 0.0));
                let out = air_mux.step(t);
                assert!(out.armed && out.has_launched);
                assert_eq!(out.command, MuxCommand::McuFailsafe(expected_p4));
                if domain == VehicleDomain::Quadcopter {
                    let mixed =
                        mix_safe_envelope(domain, &out.safe_envelope(), BodyFeedback::default());
                    assert!(mixed.armed);
                    assert!(mixed.actuators[0] > 0.0);
                }
            }
        }

        // 4. Switching from Quadruped (with fresh BellyFlopPerch) to Quadcopter via set_domain
        //    clears last_companion_cmd so the stale perch cannot arm Quadcopter.
        let mut sw_mux = CommandMux::for_domain(VehicleDomain::Quadruped);
        sw_mux.update_companion_command(10_000, cmd(1, 10_000, CompanionMode::BellyFlopPerch));
        sw_mux.set_domain(VehicleDomain::Quadcopter);
        sw_mux.update_crsf(rc(20_000, false, false, false, 0.0, 0.0, 0.0, 0.0));
        sw_mux.update_crsf(rc(30_000, true, false, false, 0.0, 0.0, 0.0, 0.0));
        assert!(!sw_mux.step(30_000).armed);
    }

    // spec: crsf-mux / `#![no_std]` legged `CommandMux`, `JointBus` traits, and single-owner-timed `LeggedPostureSupervisor`
    #[test]
    fn legged_perch_and_zero_mask_targets_obey_ground_idle_disarm_and_interrupt_partial_dwell() {
        let zero_mask_targets = sample_targets(0, 0.5, -0.5);
        let active_targets = sample_targets(0x0001, 0.5, -0.5);

        for domain in [VehicleDomain::Biped, VehicleDomain::Quadruped] {
            // 1. Both BellyFlopPerch and zero-mask LeggedJointTargets must never latch
            //    has_launched and must auto-disarm past 10 s GROUND_IDLE_DISARM_US.
            for idle_mode in [
                CompanionMode::BellyFlopPerch,
                CompanionMode::LeggedJointTargets(zero_mask_targets),
            ] {
                let mut mux = CommandMux::for_domain(domain);
                mux.update_companion_command(50_000, cmd(1, 50_000, CompanionMode::HoldPosition));
                mux.update_crsf(rc(50_000, false, false, false, 0.0, 0.0, 0.0, 0.5));
                let _ = mux.step(50_000);

                // Arm at 100 ms on HoldPosition.
                mux.update_companion_command(100_000, cmd(2, 100_000, CompanionMode::HoldPosition));
                mux.update_crsf(rc(100_000, true, false, false, 0.0, 0.0, 0.0, 0.5));
                let armed = mux.step(100_000);
                assert!(armed.armed && !armed.has_launched);

                let mut seq = 3u32;
                let mut t = 200_000u64;
                while t <= 10_200_000 {
                    mux.update_companion_command(t, cmd(seq, t, idle_mode));
                    mux.update_crsf(rc(t, true, false, false, 0.0, 0.0, 0.0, 0.5));
                    let out = mux.step(t);
                    assert!(!out.has_launched, "idle legged mode launched at t={t}");
                    if t <= 10_100_000 {
                        assert!(out.armed);
                    } else {
                        assert!(!out.armed, "expected ground idle disarm at t={t}");
                    }
                    seq += 1;
                    t += 100_000;
                }
            }

            // 2. Partial dwell interruption: 300 ms of active targets interrupted by perch or
            //    zero-mask targets resets dwell; a fresh 500 ms continuous active dwell launches
            //    and stays armed past 10.2 s.
            for interrupt_mode in [
                CompanionMode::BellyFlopPerch,
                CompanionMode::LeggedJointTargets(zero_mask_targets),
            ] {
                let mut mux = CommandMux::for_domain(domain);
                mux.update_companion_command(50_000, cmd(1, 50_000, CompanionMode::HoldPosition));
                mux.update_crsf(rc(50_000, false, false, false, 0.0, 0.0, 0.0, 0.5));
                let _ = mux.step(50_000);
                mux.update_companion_command(100_000, cmd(2, 100_000, CompanionMode::HoldPosition));
                mux.update_crsf(rc(100_000, true, false, false, 0.0, 0.0, 0.0, 0.5));
                assert!(mux.step(100_000).armed);

                let mut seq = 3u32;
                // Active dwell: 200, 300, 400, 500 ms (300 ms elapsed < 500 ms).
                for t in [200_000u64, 300_000, 400_000, 500_000] {
                    mux.update_companion_command(
                        t,
                        cmd(seq, t, CompanionMode::LeggedJointTargets(active_targets)),
                    );
                    mux.update_crsf(rc(t, true, false, false, 0.0, 0.0, 0.0, 0.5));
                    let out = mux.step(t);
                    assert!(out.armed && !out.has_launched);
                    seq += 1;
                }
                // Interrupt at 600 ms.
                mux.update_companion_command(600_000, cmd(seq, 600_000, interrupt_mode));
                mux.update_crsf(rc(600_000, true, false, false, 0.0, 0.0, 0.0, 0.5));
                let out_int = mux.step(600_000);
                assert!(out_int.armed && !out_int.has_launched);
                seq += 1;

                // Resume active targets at 700..=1_100 ms (< 500 ms since 700 ms -> not launched).
                for t in [700_000u64, 800_000, 900_000, 1_000_000, 1_100_000] {
                    mux.update_companion_command(
                        t,
                        cmd(seq, t, CompanionMode::LeggedJointTargets(active_targets)),
                    );
                    mux.update_crsf(rc(t, true, false, false, 0.0, 0.0, 0.0, 0.5));
                    let out = mux.step(t);
                    assert!(out.armed && !out.has_launched);
                    seq += 1;
                }
                // At 1_200 ms (500 ms continuous active dwell since 700 ms) -> launched!
                mux.update_companion_command(
                    1_200_000,
                    cmd(
                        seq,
                        1_200_000,
                        CompanionMode::LeggedJointTargets(active_targets),
                    ),
                );
                mux.update_crsf(rc(1_200_000, true, false, false, 0.0, 0.0, 0.0, 0.5));
                let out_launch = mux.step(1_200_000);
                assert!(out_launch.armed && out_launch.has_launched);
                seq += 1;

                // Positive control: stays armed past 10.2 s once launched.
                let mut t = 1_300_000u64;
                while t <= 10_200_000 {
                    mux.update_companion_command(
                        t,
                        cmd(seq, t, CompanionMode::LeggedJointTargets(active_targets)),
                    );
                    mux.update_crsf(rc(t, true, false, false, 0.0, 0.0, 0.0, 0.5));
                    let out = mux.step(t);
                    assert!(out.armed && out.has_launched);
                    seq += 1;
                    t += 100_000;
                }
            }
        }
    }
}
