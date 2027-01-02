// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]` multi-domain outer-loop setpoint and control-allocation mixer seed.
//!
//! Maps `(VehicleDomain, &SafeEnvelope, BodyFeedback)` onto bounded domain wrench commands and
//! normalized `9`-channel actuator commands (`[f32; ACTUATOR_CHANNELS]`) across:
//! - [`VehicleDomain::Quadcopter`]: X-frame quadrotor (`Ch 1..=4` `UnipolarMotor` `[0.0, 1.0]`,
//!   `Ch 5..=9` `ZeroOutput`) with roll/pitch attitude-rate priority desaturation over collective
//!   throttle.
//! - [`VehicleDomain::Rover`]: Ackermann / skid-steer surface vehicle (`Ch 1` steering, `Ch 2`
//!   throttle `BipolarServo` `[-1.0, 1.0]`, `Ch 3..=9` `ZeroOutput`).
//! - [`VehicleDomain::SurfaceBoat`]: Differential twin-thruster USV (`Ch 1` port thruster, `Ch 2`
//!   starboard thruster `BipolarServo` `[-1.0, 1.0]`, `Ch 3..=9` `ZeroOutput`) with yaw-steering
//!   priority over surge throttle during saturation.

use crate::actuator::{ACTUATOR_CHANNELS, ActuatorConfig, ChannelProfile, DEFAULT_PERIOD_US};
use crate::mux::{
    BoatManualControl, DomainManualControl, FailsafeAction, QuadManualControl, RoverManualControl,
    SafeAutonomousDemand, SafeDemand, SafeEnvelope, VelocitySetpoint,
};
use bbwire::VehicleDomain;
// Needed on the Cortex-M target; unused wherever `std`'s inherent float methods are visible
// (tests, and host builds on Linux), so the lint cannot be satisfied by a `cfg` alone.
#[allow(unused_imports)]
use num_traits::Float as _;

// shortcut: memoryless proportional outer-loop velocity/attitude gains without I/D state, replace inner loops with M2.2 PX4 SO(3) + QUICKSILVER rate PIDs (#11) and M2.3 surface Pure Pursuit (#12)
/// Hover collective throttle normalization for [`VehicleDomain::Quadcopter`] (`1g` equilibrium at `0.5`).
pub const QUAD_HOVER_THROTTLE_NORM: f32 = 0.5;

/// Fixed open-loop sub-hover collective throttle (`0.35 < QUAD_HOVER_THROTTLE_NORM`) for airborne
/// [`FailsafeAction::LevelDescent`] on [`VehicleDomain::Quadcopter`].
pub const QUAD_DESCENT_THROTTLE_NORM: f32 = 0.35;

/// Upper bound (`0.45 < QUAD_HOVER_THROTTLE_NORM`) on tilt-boosted collective throttle during
/// [`FailsafeAction::LevelDescent`] so banked recovery stays strictly sub-hover.
pub const QUAD_DESCENT_MAX_THROTTLE_NORM: f32 = 0.45;

/// Maximum manual tilt setpoint (`rad`, `~35 deg`) mapped from full-deflection CRSF roll/pitch sticks.
pub const QUAD_MAX_TILT_RAD: f32 = 0.610_865_24;

/// Maximum manual yaw rate (`rad/s`) mapped from full-deflection CRSF yaw stick on [`VehicleDomain::Quadcopter`].
pub const QUAD_MAX_YAW_RATE_RAD_S: f32 = 2.5;

/// Outer-loop horizontal velocity proportional gain (`(rad tilt) / (m/s error)`) for [`VehicleDomain::Quadcopter`].
pub const QUAD_VEL_XY_KP: f32 = 0.22;

/// Outer-loop vertical velocity (`vz` Down) proportional gain (`throttle_norm / (m/s error)`).
pub const QUAD_VEL_Z_KP: f32 = 0.18;

/// Attitude tilt proportional gain (`(rad/s) / rad`) for [`VehicleDomain::Quadcopter`].
pub const QUAD_ATT_KP: f32 = 5.5;

/// Body angular-rate proportional torque gain (`torque_norm / (rad/s)`) for roll & pitch.
pub const QUAD_RATE_RP_KP: f32 = 0.14;

/// Body yaw-rate proportional torque gain (`torque_norm / (rad/s)`).
pub const QUAD_RATE_YAW_KP: f32 = 0.20;

/// Maximum reference planar ground speed (`m/s`) for [`VehicleDomain::Rover`].
pub const ROVER_MAX_SPEED_M_S: f32 = 6.0;

/// Maximum reference yaw rate (`rad/s`) for [`VehicleDomain::Rover`].
pub const ROVER_MAX_YAW_RATE_RAD_S: f32 = 2.0;

/// Longitudinal speed proportional gain (`throttle_norm / (m/s error)`) for [`VehicleDomain::Rover`].
pub const ROVER_SPEED_KP: f32 = 0.45;

/// Yaw-rate steering proportional gain (`steer_norm / (rad/s error)`) for [`VehicleDomain::Rover`].
pub const ROVER_YAW_RATE_KP: f32 = 0.35;

/// Course heading-error proportional gain (`(rad/s) / rad`) aligning [`VehicleDomain::Rover`] onto NED velocity commands.
pub const ROVER_COURSE_KP: f32 = 2.0;

/// Maximum reference water-relative surge speed (`m/s`) for [`VehicleDomain::SurfaceBoat`].
pub const BOAT_MAX_SURGE_M_S: f32 = 4.0;

/// Maximum reference yaw rate (`rad/s`) for [`VehicleDomain::SurfaceBoat`].
pub const BOAT_MAX_YAW_RATE_RAD_S: f32 = 1.5;

/// Surge velocity proportional gain (`surge_norm / (m/s error)`) for [`VehicleDomain::SurfaceBoat`].
pub const BOAT_SURGE_KP: f32 = 0.55;

/// Yaw-rate differential proportional gain (`yaw_norm / (rad/s error)`) for [`VehicleDomain::SurfaceBoat`].
pub const BOAT_YAW_RATE_KP: f32 = 0.45;

/// Lateral velocity-error weathervane gain (`(rad/s) / (m/s)`) opposing cross-track and beamwise drift on [`VehicleDomain::SurfaceBoat`].
pub const BOAT_LAT_TRIM_KP: f32 = 1.25;

/// Exact dyadic `2^-5 = 1/32 m/s` horizontal setpoint threshold above which [`VehicleDomain::Rover`] steers onto the commanded NED course.
const ROVER_COURSE_MIN_SPEED_M_S: f64 = 0.031_25;

/// Exact dyadic `2^-1 = 0.5 m/s` forward turn-in speed floor for active [`VehicleDomain::Rover`]
/// velocity courses (`course_speed > ROVER_COURSE_MIN_SPEED_M_S`), capped by `course_speed` so a
/// stopped Ackermann rover breaks `>= 90 deg` standstill deadlocks without exceeding requested speed.
const ROVER_TURN_CREEP_SPEED_M_S: f64 = 0.5;

/// Exact dyadic `2^-10 rad/s` explicit yaw-rate threshold below which [`VehicleDomain::SurfaceBoat`] applies lateral drift weathervaning.
const BOAT_YAW_RATE_TRIM_GATE_RAD_S: f32 = 0.000_976_562_5;

/// Exact dyadic `2^-20 = (1/1024)^2` minimum valid quaternion norm-squared threshold.
const QUAT_NORM_MIN_SQ: f64 = 0.000_000_953_674_316_406_25;

/// Serialized byte length of [`DomainGains`] (`20 × 4 = 80` bytes little-endian `IEEE-754` `f32`).
pub const DOMAIN_GAINS_BYTES: usize = 80;

/// Persistable multi-domain outer-loop and control-allocation gains (`20 × f32 = 80` bytes)
/// carried in `BBPM` `v2` [`crate::param::ParamBlock`] payloads (`bytes 48..128`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DomainGains {
    pub quad_hover_throttle_norm: f32,
    pub quad_descent_throttle_norm: f32,
    pub quad_descent_max_throttle_norm: f32,
    pub quad_max_tilt_rad: f32,
    pub quad_max_yaw_rate_rad_s: f32,
    pub quad_vel_xy_kp: f32,
    pub quad_vel_z_kp: f32,
    pub quad_att_kp: f32,
    pub quad_rate_rp_kp: f32,
    pub quad_rate_yaw_kp: f32,
    pub rover_max_speed_m_s: f32,
    pub rover_max_yaw_rate_rad_s: f32,
    pub rover_speed_kp: f32,
    pub rover_yaw_rate_kp: f32,
    pub rover_course_kp: f32,
    pub boat_max_surge_m_s: f32,
    pub boat_max_yaw_rate_rad_s: f32,
    pub boat_surge_kp: f32,
    pub boat_yaw_rate_kp: f32,
    pub boat_lat_trim_kp: f32,
}

impl Default for DomainGains {
    fn default() -> Self {
        Self::SEED_DEFAULTS
    }
}

impl DomainGains {
    /// Default multi-domain controller gains matching the compiled-in seed constants (`QUAD_*`,
    /// `ROVER_*`, `BOAT_*`).
    pub const SEED_DEFAULTS: Self = Self {
        quad_hover_throttle_norm: QUAD_HOVER_THROTTLE_NORM,
        quad_descent_throttle_norm: QUAD_DESCENT_THROTTLE_NORM,
        quad_descent_max_throttle_norm: QUAD_DESCENT_MAX_THROTTLE_NORM,
        quad_max_tilt_rad: QUAD_MAX_TILT_RAD,
        quad_max_yaw_rate_rad_s: QUAD_MAX_YAW_RATE_RAD_S,
        quad_vel_xy_kp: QUAD_VEL_XY_KP,
        quad_vel_z_kp: QUAD_VEL_Z_KP,
        quad_att_kp: QUAD_ATT_KP,
        quad_rate_rp_kp: QUAD_RATE_RP_KP,
        quad_rate_yaw_kp: QUAD_RATE_YAW_KP,
        rover_max_speed_m_s: ROVER_MAX_SPEED_M_S,
        rover_max_yaw_rate_rad_s: ROVER_MAX_YAW_RATE_RAD_S,
        rover_speed_kp: ROVER_SPEED_KP,
        rover_yaw_rate_kp: ROVER_YAW_RATE_KP,
        rover_course_kp: ROVER_COURSE_KP,
        boat_max_surge_m_s: BOAT_MAX_SURGE_M_S,
        boat_max_yaw_rate_rad_s: BOAT_MAX_YAW_RATE_RAD_S,
        boat_surge_kp: BOAT_SURGE_KP,
        boat_yaw_rate_kp: BOAT_YAW_RATE_KP,
        boat_lat_trim_kp: BOAT_LAT_TRIM_KP,
    };

    /// Returns `true` when every gain/limit scalar is finite and strictly positive, and the
    /// quadcopter failsafe descent throttle envelope stays strictly sub-hover (`0 < descent <= max_descent < hover < 1`).
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.as_array().iter().all(|v| v.is_finite() && *v > 0.0)
            && self.quad_hover_throttle_norm < 1.0
            && self.quad_descent_throttle_norm <= self.quad_descent_max_throttle_norm
            && self.quad_descent_max_throttle_norm < self.quad_hover_throttle_norm
    }

    #[must_use]
    pub(crate) const fn as_array(&self) -> [f32; 20] {
        [
            self.quad_hover_throttle_norm,
            self.quad_descent_throttle_norm,
            self.quad_descent_max_throttle_norm,
            self.quad_max_tilt_rad,
            self.quad_max_yaw_rate_rad_s,
            self.quad_vel_xy_kp,
            self.quad_vel_z_kp,
            self.quad_att_kp,
            self.quad_rate_rp_kp,
            self.quad_rate_yaw_kp,
            self.rover_max_speed_m_s,
            self.rover_max_yaw_rate_rad_s,
            self.rover_speed_kp,
            self.rover_yaw_rate_kp,
            self.rover_course_kp,
            self.boat_max_surge_m_s,
            self.boat_max_yaw_rate_rad_s,
            self.boat_surge_kp,
            self.boat_yaw_rate_kp,
            self.boat_lat_trim_kp,
        ]
    }

    /// Encodes [`DomainGains`] into `80` deterministic little-endian bytes.
    #[must_use]
    pub fn encode_le(&self) -> [u8; DOMAIN_GAINS_BYTES] {
        let mut out = [0u8; DOMAIN_GAINS_BYTES];
        for (idx, val) in self.as_array().into_iter().enumerate() {
            let base = idx * 4;
            out[base..base + 4].copy_from_slice(&val.to_le_bytes());
        }
        out
    }

    /// Decodes and validates [`DomainGains`] from `80` little-endian bytes.
    #[must_use]
    pub fn decode_le(buf: &[u8; DOMAIN_GAINS_BYTES]) -> Option<Self> {
        let f = |idx: usize| -> f32 {
            let b = idx * 4;
            f32::from_le_bytes([buf[b], buf[b + 1], buf[b + 2], buf[b + 3]])
        };
        let gains = Self {
            quad_hover_throttle_norm: f(0),
            quad_descent_throttle_norm: f(1),
            quad_descent_max_throttle_norm: f(2),
            quad_max_tilt_rad: f(3),
            quad_max_yaw_rate_rad_s: f(4),
            quad_vel_xy_kp: f(5),
            quad_vel_z_kp: f(6),
            quad_att_kp: f(7),
            quad_rate_rp_kp: f(8),
            quad_rate_yaw_kp: f(9),
            rover_max_speed_m_s: f(10),
            rover_max_yaw_rate_rad_s: f(11),
            rover_speed_kp: f(12),
            rover_yaw_rate_kp: f(13),
            rover_course_kp: f(14),
            boat_max_surge_m_s: f(15),
            boat_max_yaw_rate_rad_s: f(16),
            boat_surge_kp: f(17),
            boat_yaw_rate_kp: f(18),
            boat_lat_trim_kp: f(19),
        };
        gains.is_valid().then_some(gains)
    }
}

/// Estimated body-frame & local-NED kinematic feedback consumed by [`mix_safe_envelope`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyFeedback {
    /// Body-to-NED unit quaternion `[w, x, y, z]` (`[1, 0, 0, 0]` = level North).
    pub quat_wxyz: [f32; 4],
    /// Body-FRD angular rates `[p, q, r]` in `rad/s`.
    pub body_rates_rad_s: [f32; 3],
    /// Local-NED linear velocity `[vx_north, vy_east, vz_down]` in `m/s`.
    pub vel_ned_m_s: [f32; 3],
}

impl Default for BodyFeedback {
    fn default() -> Self {
        Self::level_at_rest()
    }
}

impl BodyFeedback {
    /// Identity level-North attitude (`[1, 0, 0, 0]`) with zero angular and linear velocity.
    #[must_use]
    pub const fn level_at_rest() -> Self {
        Self {
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            body_rates_rad_s: [0.0; 3],
            vel_ned_m_s: [0.0; 3],
        }
    }

    /// Returns `true` iff every quaternion and angular-rate component is finite and the quaternion
    /// norm squared is at least [`QUAT_NORM_MIN_SQ`].
    #[must_use]
    pub fn is_attitude_valid(&self) -> bool {
        if !self.quat_wxyz.iter().all(|v| v.is_finite())
            || !self.body_rates_rad_s.iter().all(|v| v.is_finite())
        {
            return false;
        }
        let q0 = f64::from(self.quat_wxyz[0]);
        let q1 = f64::from(self.quat_wxyz[1]);
        let q2 = f64::from(self.quat_wxyz[2]);
        let q3 = f64::from(self.quat_wxyz[3]);
        let n2 = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
        n2 >= QUAT_NORM_MIN_SQ
    }

    /// Returns `true` iff [`Self::is_attitude_valid`] holds and every linear velocity component in
    /// `vel_ned_m_s` is finite.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.is_attitude_valid() && self.vel_ned_m_s.iter().all(|v| v.is_finite())
    }
}

/// Sanitized, bounded pre-mixer wrench / effort command in the vehicle's body frame.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DomainWrench {
    /// Collective vertical thrust `[0.0, 1.0]` (`Quadcopter`) or longitudinal surge/throttle
    /// `[-1.0, 1.0]` (`Rover` / `SurfaceBoat`).
    pub throttle_or_surge_norm: f32,
    /// Roll torque command `[-1.0, 1.0]` (`Quadcopter`; `0.0` on surface domains).
    pub roll_torque_norm: f32,
    /// Pitch torque command `[-1.0, 1.0]` (`Quadcopter`; `0.0` on surface domains).
    pub pitch_torque_norm: f32,
    /// Yaw torque or steering command `[-1.0, 1.0]`.
    pub yaw_or_steer_norm: f32,
}

impl DomainWrench {
    #[must_use]
    pub const fn zeroed() -> Self {
        Self {
            throttle_or_surge_norm: 0.0,
            roll_torque_norm: 0.0,
            pitch_torque_norm: 0.0,
            yaw_or_steer_norm: 0.0,
        }
    }
}

/// Complete deterministic output of [`mix_safe_envelope`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DomainMixOutput {
    pub armed: bool,
    pub wrench: DomainWrench,
    pub actuators: [f32; ACTUATOR_CHANNELS],
}

impl DomainMixOutput {
    #[must_use]
    pub const fn disarmed() -> Self {
        Self {
            armed: false,
            wrench: DomainWrench::zeroed(),
            actuators: [0.0; ACTUATOR_CHANNELS],
        }
    }

    #[must_use]
    pub const fn armed_idle() -> Self {
        Self {
            armed: true,
            wrench: DomainWrench::zeroed(),
            actuators: [0.0; ACTUATOR_CHANNELS],
        }
    }
}

/// Returns the canonical `9`-channel [`ActuatorConfig`] profile layout and PWM period for `domain`:
/// - [`VehicleDomain::Quadcopter`]: `period_us = 2_500` (`400 Hz`), `Ch 1..=4` `UnipolarMotor`
///   (`900 us` disarmed, `1000..=2000 us`), `Ch 5..=9` `ZeroOutput`.
/// - [`VehicleDomain::Rover`]: `period_us = 20_000` (`50 Hz`), `Ch 1` (steer) & `Ch 2` (throttle)
///   `BipolarServo` (`1500 us` neutral, `1000..=2000 us`), `Ch 3..=9` `ZeroOutput`.
/// - [`VehicleDomain::SurfaceBoat`]: `period_us = 20_000` (`50 Hz`), `Ch 1` (port thruster) &
///   `Ch 2` (starboard thruster) `BipolarServo` (`1500 us` neutral, `1000..=2000 us`),
///   `Ch 3..=9` `ZeroOutput`.
#[must_use]
pub const fn domain_actuator_config(domain: VehicleDomain) -> ActuatorConfig {
    let mut profiles = [ChannelProfile::ZeroOutput; ACTUATOR_CHANNELS];
    let period_us = match domain {
        VehicleDomain::Quadcopter => {
            let m = ChannelProfile::unipolar_motor_default();
            profiles[0] = m;
            profiles[1] = m;
            profiles[2] = m;
            profiles[3] = m;
            DEFAULT_PERIOD_US
        }
        VehicleDomain::Rover | VehicleDomain::SurfaceBoat => {
            let s = ChannelProfile::bipolar_servo_default();
            profiles[0] = s;
            profiles[1] = s;
            crate::actuator::SURFACE_PERIOD_US
        }
        VehicleDomain::Biped | VehicleDomain::Quadruped => {
            return ActuatorConfig::all_zero_safe();
        }
    };
    ActuatorConfig {
        period_us,
        profiles,
    }
}

/// Extracts Euler `(roll_rad, pitch_rad, yaw_rad)` (aerospace ZYX intrinsic FRD -> NED) from a
/// non-zero quaternion `[w, x, y, z]`.
#[must_use]
pub fn quat_to_euler_rad(quat_wxyz: [f32; 4]) -> (f32, f32, f32) {
    let [qw, qx, qy, qz] = normalize_quat(quat_wxyz);
    let sinr_cosp = 2.0 * (qw * qx + qy * qz);
    let cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
    let roll = sinr_cosp.atan2(cosr_cosp);

    let sinp = (2.0 * (qw * qy - qz * qx)).clamp(-1.0, 1.0);
    let pitch = sinp.asin();

    let siny_cosp = 2.0 * (qw * qz + qx * qy);
    let cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
    let yaw = siny_cosp.atan2(cosy_cosp);
    (clean_zero(roll), clean_zero(pitch), clean_zero(yaw))
}

/// Normalizes `quat_wxyz` to unit length in the `w >= 0` hemisphere (`[1, 0, 0, 0]` fallback on
/// degenerate/non-finite input).
#[must_use]
pub fn normalize_quat(quat_wxyz: [f32; 4]) -> [f32; 4] {
    if !quat_wxyz.iter().all(|v| v.is_finite()) {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let w = f64::from(quat_wxyz[0]);
    let x = f64::from(quat_wxyz[1]);
    let y = f64::from(quat_wxyz[2]);
    let z = f64::from(quat_wxyz[3]);
    let n2 = w * w + x * x + y * y + z * z;
    if n2 < QUAT_NORM_MIN_SQ {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let inv = if w < 0.0 { -1.0 } else { 1.0 } / n2.sqrt();
    [
        clean_zero((w * inv) as f32),
        clean_zero((x * inv) as f32),
        clean_zero((y * inv) as f32),
        clean_zero((z * inv) as f32),
    ]
}

#[derive(Clone, Copy)]
enum ActiveMixerInput<M> {
    Manual(M),
    Velocity(VelocitySetpoint),
}

/// Maps a sanitized [`SafeEnvelope`] and [`BodyFeedback`] onto a [`DomainMixOutput`] across
/// [`VehicleDomain::Quadcopter`], [`VehicleDomain::Rover`], and [`VehicleDomain::SurfaceBoat`].
///
/// Safety & allocation invariants:
/// - Whenever `!safe.is_armed()`, `!safe.is_all_finite()`, or [`BodyFeedback`] is invalid
///   (`!feedback.is_valid()`, except attitude-only [`FailsafeAction::LevelDescent`] on
///   [`VehicleDomain::Quadcopter`] which validates `feedback.is_attitude_valid()` without reading
///   `vel_ned_m_s`), returns [`DomainMixOutput::disarmed()`] (`armed == false`, exact `0.0` wrench
///   and `[0.0; 9]` channels).
/// - Roll/pitch (`Quadcopter`) and yaw/steering (`SurfaceBoat`) differential demands take
///   desaturation priority over collective throttle/surge so attitude/heading authority is
///   preserved at full throttle, while [`FailsafeAction::LevelDescent`] additionally bounds mean
///   quadrotor motor collective at `<= QUAD_DESCENT_MAX_THROTTLE_NORM` (`0.45 < 0.50` hover).
#[must_use]
pub fn mix_safe_envelope(
    domain: VehicleDomain,
    safe: &SafeEnvelope,
    feedback: BodyFeedback,
) -> DomainMixOutput {
    if !safe.is_armed()
        || !safe.is_all_finite()
        || matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped)
    {
        return DomainMixOutput::disarmed();
    }

    match safe.demand() {
        SafeDemand::Disarmed | SafeDemand::McuFailsafe(FailsafeAction::Disarm) => {
            DomainMixOutput::disarmed()
        }
        SafeDemand::McuFailsafe(FailsafeAction::LevelDescent)
            if domain == VehicleDomain::Quadcopter =>
        {
            if !feedback.is_attitude_valid() {
                DomainMixOutput::disarmed()
            } else {
                mix_quadcopter_level_descent(feedback.quat_wxyz, feedback.body_rates_rad_s)
            }
        }
        demand => {
            if !feedback.is_valid() {
                return DomainMixOutput::disarmed();
            }
            match demand {
                SafeDemand::CompanionAutonomous(SafeAutonomousDemand::GroundIdle) => {
                    DomainMixOutput::armed_idle()
                }
                SafeDemand::DirectCrsf(sticks) => {
                    match DomainManualControl::from_sticks(domain, &sticks) {
                        DomainManualControl::Quadcopter(manual) => {
                            mix_quadcopter(ActiveMixerInput::Manual(manual), feedback)
                        }
                        DomainManualControl::Rover(manual) => {
                            mix_rover(ActiveMixerInput::Manual(manual), feedback)
                        }
                        DomainManualControl::SurfaceBoat(manual) => {
                            mix_surface_boat(ActiveMixerInput::Manual(manual), feedback)
                        }
                        DomainManualControl::Legged(_) => DomainMixOutput::disarmed(),
                    }
                }
                SafeDemand::CompanionTeleop(vel)
                | SafeDemand::CompanionAutonomous(SafeAutonomousDemand::Velocity(vel)) => {
                    let has_launch_demand = match domain {
                        VehicleDomain::Quadcopter => vel.is_quad_launch_demand(),
                        VehicleDomain::Rover | VehicleDomain::SurfaceBoat => {
                            vel.is_surface_launch_demand()
                        }
                        VehicleDomain::Biped | VehicleDomain::Quadruped => false,
                    };
                    if !safe.has_launched() && !has_launch_demand {
                        DomainMixOutput::armed_idle()
                    } else {
                        mix_velocity(domain, vel, feedback)
                    }
                }
                SafeDemand::CompanionAutonomous(SafeAutonomousDemand::HoldPosition) => {
                    mix_velocity(domain, VelocitySetpoint::ZERO, feedback)
                }
                SafeDemand::CompanionAutonomous(
                    SafeAutonomousDemand::LeggedJointTargets(_)
                    | SafeAutonomousDemand::BellyFlopPerch,
                ) => DomainMixOutput::disarmed(),
                SafeDemand::McuFailsafe(FailsafeAction::SurfaceBrake)
                    if domain == VehicleDomain::Rover =>
                {
                    mix_rover(ActiveMixerInput::Velocity(VelocitySetpoint::ZERO), feedback)
                }
                SafeDemand::McuFailsafe(FailsafeAction::ZeroThrust)
                    if domain == VehicleDomain::SurfaceBoat =>
                {
                    DomainMixOutput::armed_idle()
                }
                SafeDemand::Disarmed | SafeDemand::McuFailsafe(_) => DomainMixOutput::disarmed(),
            }
        }
    }
}

fn mix_velocity(
    domain: VehicleDomain,
    vel: VelocitySetpoint,
    feedback: BodyFeedback,
) -> DomainMixOutput {
    match domain {
        VehicleDomain::Quadcopter => mix_quadcopter(ActiveMixerInput::Velocity(vel), feedback),
        VehicleDomain::Rover => mix_rover(ActiveMixerInput::Velocity(vel), feedback),
        VehicleDomain::SurfaceBoat => mix_surface_boat(ActiveMixerInput::Velocity(vel), feedback),
        VehicleDomain::Biped | VehicleDomain::Quadruped => DomainMixOutput::disarmed(),
    }
}

/// Attitude-only airborne `P4` descent on [`VehicleDomain::Quadcopter`]: accepts only
/// `(quat_wxyz, body_rates_rad_s)` so `vel_ned_m_s` can never be read or cut thrust, and enforces
/// `<= QUAD_DESCENT_MAX_THROTTLE_NORM` (`0.45`) on both collective wrench and mean motor output.
fn mix_quadcopter_level_descent(
    quat_wxyz: [f32; 4],
    body_rates_rad_s: [f32; 3],
) -> DomainMixOutput {
    let (roll_rad, pitch_rad, _) = quat_to_euler_rad(quat_wxyz);
    let cos_tilt = (roll_rad.cos() * pitch_rad.cos()).max(0.5);
    let throttle_sp = (QUAD_DESCENT_THROTTLE_NORM / cos_tilt).min(QUAD_DESCENT_MAX_THROTTLE_NORM);
    let [p, q, r] = body_rates_rad_s;
    let p_sp = f64::from(QUAD_ATT_KP) * -f64::from(roll_rad);
    let q_sp = f64::from(QUAD_ATT_KP) * -f64::from(pitch_rad);
    let roll_torque = (f64::from(QUAD_RATE_RP_KP) * (p_sp - f64::from(p))).clamp(-0.5, 0.5);
    let pitch_torque = (f64::from(QUAD_RATE_RP_KP) * (q_sp - f64::from(q))).clamp(-0.5, 0.5);
    let yaw_torque = (f64::from(QUAD_RATE_YAW_KP) * -f64::from(r)).clamp(-0.35, 0.35);

    let (motors, thr_eff, scale, yaw_eff) = allocate_quad_x_bounded(
        throttle_sp,
        f64::from(QUAD_DESCENT_MAX_THROTTLE_NORM),
        roll_torque,
        pitch_torque,
        yaw_torque,
    );
    let mut actuators = [0.0; ACTUATOR_CHANNELS];
    actuators[0] = motors[0];
    actuators[1] = motors[1];
    actuators[2] = motors[2];
    actuators[3] = motors[3];

    DomainMixOutput {
        armed: true,
        wrench: DomainWrench {
            throttle_or_surge_norm: clean_zero(thr_eff as f32),
            roll_torque_norm: clean_zero((roll_torque * scale) as f32),
            pitch_torque_norm: clean_zero((pitch_torque * scale) as f32),
            yaw_or_steer_norm: clean_zero(yaw_eff as f32),
        },
        actuators,
    }
}

fn mix_quadcopter(
    input: ActiveMixerInput<QuadManualControl>,
    feedback: BodyFeedback,
) -> DomainMixOutput {
    let (roll_rad, pitch_rad, yaw_rad) = quat_to_euler_rad(feedback.quat_wxyz);

    let (throttle_sp, roll_sp_rad, pitch_sp_rad, yaw_rate_sp) = match input {
        ActiveMixerInput::Manual(manual) => (
            manual.throttle_norm,
            manual.roll_norm * QUAD_MAX_TILT_RAD,
            manual.pitch_norm * QUAD_MAX_TILT_RAD,
            manual.yaw_norm * QUAD_MAX_YAW_RATE_RAD_S,
        ),
        ActiveMixerInput::Velocity(vel) => {
            // Compute NED velocity error `(v_sp - v_est)` and heading rotation in `f64` so
            // extreme finite `±f32::MAX` inputs never overflow before subtraction/projection.
            let err_n =
                clamp_vel_err_f64(f64::from(vel.vx_m_s) - f64::from(feedback.vel_ned_m_s[0]));
            let err_e =
                clamp_vel_err_f64(f64::from(vel.vy_m_s) - f64::from(feedback.vel_ned_m_s[1]));
            let err_d =
                clamp_vel_err_f64(f64::from(vel.vz_m_s) - f64::from(feedback.vel_ned_m_s[2]));
            let (sin_y, cos_y) = f64::from(yaw_rad).sin_cos();
            let err_fwd = (cos_y * err_n + sin_y * err_e) as f32;
            let err_right = (-sin_y * err_n + cos_y * err_e) as f32;

            let pitch_cmd =
                (-QUAD_VEL_XY_KP * err_fwd).clamp(-QUAD_MAX_TILT_RAD, QUAD_MAX_TILT_RAD);
            let roll_cmd =
                (QUAD_VEL_XY_KP * err_right).clamp(-QUAD_MAX_TILT_RAD, QUAD_MAX_TILT_RAD);
            // Positive `vz_m_s` is Down in NED -> lower thrust; negative `vz_m_s` (climb) -> higher thrust.
            // Tilt compensation boosts collective throttle by `1 / cos(tilt)` (capped at `1.4x`) to hold altitude.
            let cos_tilt = (roll_rad.cos() * pitch_rad.cos()).clamp(0.7, 1.0);
            let hover_comp = QUAD_HOVER_THROTTLE_NORM / cos_tilt;
            let thr_cmd = (hover_comp - QUAD_VEL_Z_KP * (err_d as f32)).clamp(0.05, 0.95);
            let yr_cmd = vel
                .yaw_rate_rad_s
                .clamp(-QUAD_MAX_YAW_RATE_RAD_S, QUAD_MAX_YAW_RATE_RAD_S);
            (thr_cmd, roll_cmd, pitch_cmd, yr_cmd)
        }
    };

    mix_quadcopter_attitude(
        throttle_sp,
        roll_sp_rad,
        pitch_sp_rad,
        yaw_rate_sp,
        roll_rad,
        pitch_rad,
        feedback.body_rates_rad_s,
    )
}

fn mix_quadcopter_attitude(
    throttle_sp: f32,
    roll_sp_rad: f32,
    pitch_sp_rad: f32,
    yaw_rate_sp: f32,
    roll_rad: f32,
    pitch_rad: f32,
    body_rates_rad_s: [f32; 3],
) -> DomainMixOutput {
    let [p, q, r] = body_rates_rad_s;
    let p_sp = f64::from(QUAD_ATT_KP) * (f64::from(roll_sp_rad) - f64::from(roll_rad));
    let q_sp = f64::from(QUAD_ATT_KP) * (f64::from(pitch_sp_rad) - f64::from(pitch_rad));
    let roll_torque =
        clean_zero((f64::from(QUAD_RATE_RP_KP) * (p_sp - f64::from(p))).clamp(-0.5, 0.5) as f32);
    let pitch_torque =
        clean_zero((f64::from(QUAD_RATE_RP_KP) * (q_sp - f64::from(q))).clamp(-0.5, 0.5) as f32);
    let yaw_torque = clean_zero(
        (f64::from(QUAD_RATE_YAW_KP) * (f64::from(yaw_rate_sp) - f64::from(r))).clamp(-0.35, 0.35)
            as f32,
    );

    let motors = allocate_quad_x(throttle_sp, roll_torque, pitch_torque, yaw_torque);
    let mut actuators = [0.0; ACTUATOR_CHANNELS];
    actuators[0] = motors[0];
    actuators[1] = motors[1];
    actuators[2] = motors[2];
    actuators[3] = motors[3];

    DomainMixOutput {
        armed: true,
        wrench: DomainWrench {
            throttle_or_surge_norm: clean_zero(throttle_sp),
            roll_torque_norm: roll_torque,
            pitch_torque_norm: pitch_torque,
            yaw_or_steer_norm: yaw_torque,
        },
        actuators,
    }
}

/// Allocates X-frame quadrotor motor commands `[m1_fr_ccw, m2_bl_ccw, m3_fl_cw, m4_br_cw]` in
/// `[0.0, 1.0]` with strict roll/pitch priority over collective throttle and yaw (FRD body frame):
/// - `m1` (Front-Right, CCW): `throttle - roll + pitch + yaw`
/// - `m2` (Back-Left, CCW): `throttle + roll - pitch + yaw`
/// - `m3` (Front-Left, CW): `throttle + roll + pitch - yaw`
/// - `m4` (Back-Right, CW): `throttle - roll - pitch - yaw`
#[must_use]
pub fn allocate_quad_x(
    throttle_norm: f32,
    roll_torque: f32,
    pitch_torque: f32,
    yaw_torque: f32,
) -> [f32; 4] {
    if !throttle_norm.is_finite()
        || !roll_torque.is_finite()
        || !pitch_torque.is_finite()
        || !yaw_torque.is_finite()
    {
        return [0.0; 4];
    }
    allocate_quad_x_bounded(
        throttle_norm,
        1.0,
        f64::from(roll_torque),
        f64::from(pitch_torque),
        f64::from(yaw_torque),
    )
    .0
}

fn allocate_quad_x_bounded(
    throttle_norm: f32,
    max_collective: f64,
    roll_torque: f64,
    pitch_torque: f64,
    yaw_torque: f64,
) -> ([f32; 4], f64, f64, f64) {
    // 1. Roll/pitch differential mix in `f64` (`max - min <= min(2 * max_collective, 1.0)`).
    //    Clamp each scaled entry to `[-half_span, half_span]` so 1-ULP `f64` multiplication
    //    rounding can never push `-rp_min_s` above `max_collective` or invert downstream bounds.
    let half_span = max_collective.min(0.5);
    let max_span = 2.0 * half_span;
    let mut rp = [
        -roll_torque + pitch_torque, // Ch 1: Front-Right (CCW, +yaw)
        roll_torque - pitch_torque,  // Ch 2: Back-Left   (CCW, +yaw)
        roll_torque + pitch_torque,  // Ch 3: Front-Left  (CW,  -yaw)
        -roll_torque - pitch_torque, // Ch 4: Back-Right  (CW,  -yaw)
    ];
    let rp_min = rp[0].min(rp[1]).min(rp[2]).min(rp[3]);
    let rp_max = rp[0].max(rp[1]).max(rp[2]).max(rp[3]);
    let scale = max_span / (rp_max - rp_min).max(max_span);
    for v in &mut rp {
        *v = (*v * scale).clamp(-half_span, half_span);
    }

    // 2. Shift collective throttle into `[thr_lo, thr_hi]` (`0 <= thr_lo <= thr_hi <= max_collective`)
    //    so roll/pitch differential authority is maximized without exceeding `max_collective`.
    let rp_min_s = rp[0].min(rp[1]).min(rp[2]).min(rp[3]);
    let rp_max_s = rp[0].max(rp[1]).max(rp[2]).max(rp[3]);
    let thr_lo = -rp_min_s;
    let thr_hi = (1.0 - rp_max_s).min(max_collective).max(thr_lo);
    let thr_shifted = f64::from(throttle_norm).max(thr_lo).min(thr_hi);

    // 3. Project yaw onto the exact linear headroom interval `[yaw_min, yaw_max]` (`yaw_min <= 0 <= yaw_max`)
    //    that keeps all four motors in `[0.0, 1.0]` without clipping roll or pitch.
    let b0 = thr_shifted + rp[0];
    let b1 = thr_shifted + rp[1];
    let b2 = thr_shifted + rp[2];
    let b3 = thr_shifted + rp[3];
    let yaw_min = (-b0).max(-b1).max(b2 - 1.0).max(b3 - 1.0).min(0.0);
    let yaw_max = (1.0 - b0).min(1.0 - b1).min(b2).min(b3).max(0.0);
    let yaw_eff = yaw_torque.max(yaw_min).min(yaw_max);

    let motors = [
        clean_zero((b0 + yaw_eff).clamp(0.0, 1.0) as f32),
        clean_zero((b1 + yaw_eff).clamp(0.0, 1.0) as f32),
        clean_zero((b2 - yaw_eff).clamp(0.0, 1.0) as f32),
        clean_zero((b3 - yaw_eff).clamp(0.0, 1.0) as f32),
    ];
    (motors, thr_shifted, scale, yaw_eff)
}

fn mix_rover(
    input: ActiveMixerInput<RoverManualControl>,
    feedback: BodyFeedback,
) -> DomainMixOutput {
    let (_, _, yaw_rad) = quat_to_euler_rad(feedback.quat_wxyz);

    let (throttle_cmd, steer_cmd) = match input {
        ActiveMixerInput::Manual(manual) => (manual.drive_norm, manual.steer_norm),
        ActiveMixerInput::Velocity(vel) => {
            // Project NED velocity command onto body forward/lateral axes in `f64`. When an active
            // translational course (`hypot(vx, vy) > 1/32 m/s`) is commanded, steer toward the
            // requested NED course heading (`atan2(v_lat_sp, v_fwd_sp)`) with `yaw_rate_rad_s`
            // additive feed-forward and floor forward speed at `min(course_speed, 0.5 m/s)` so an
            // Ackermann rover turns out of `>= 90 deg` standstill instead of deadlocking; when
            // stopped / in `HoldPosition` / `SurfaceBrake`, brake `v_fwd_est` directly to `0.0`.
            let (sin_y, cos_y) = f64::from(yaw_rad).sin_cos();
            let vx_sp = f64::from(vel.vx_m_s);
            let vy_sp = f64::from(vel.vy_m_s);
            let v_fwd_proj = cos_y * vx_sp + sin_y * vy_sp;
            let v_lat_proj = -sin_y * vx_sp + cos_y * vy_sp;
            let v_fwd_est = cos_y * f64::from(feedback.vel_ned_m_s[0])
                + sin_y * f64::from(feedback.vel_ned_m_s[1]);

            let max_spd = f64::from(ROVER_MAX_SPEED_M_S);
            let max_yr = f64::from(ROVER_MAX_YAW_RATE_RAD_S);
            // shortcut: single Ackermann-safe forward turn-in floor applies to all velocity-mode rovers (losing stationary velocity-mode pivot on skid-steer), add a per-vehicle steering-type selector in ParamBlock reserved bytes when a skid-steer caller needs separate behavior
            let course_speed = vx_sp.hypot(vy_sp);
            let (v_fwd_sp, course_yr) = if course_speed > ROVER_COURSE_MIN_SPEED_M_S {
                let v_creep = course_speed.min(ROVER_TURN_CREEP_SPEED_M_S);
                (
                    v_fwd_proj.clamp(v_creep, max_spd),
                    f64::from(ROVER_COURSE_KP) * v_lat_proj.atan2(v_fwd_proj),
                )
            } else {
                (0.0, 0.0)
            };

            let ff = v_fwd_sp / max_spd;
            let fb = f64::from(ROVER_SPEED_KP) * clamp_vel_err_f64(v_fwd_sp - v_fwd_est);
            let thr = clean_zero((ff + fb).clamp(-1.0, 1.0) as f32);

            let yr_sp = (f64::from(vel.yaw_rate_rad_s) + course_yr).clamp(-max_yr, max_yr);
            let r_est = f64::from(feedback.body_rates_rad_s[2]);
            let steer_ff = yr_sp / max_yr;
            let steer_fb = f64::from(ROVER_YAW_RATE_KP) * (yr_sp - r_est);
            let steer = clean_zero((steer_ff + steer_fb).clamp(-1.0, 1.0) as f32);
            (thr, steer)
        }
    };

    let mut actuators = [0.0; ACTUATOR_CHANNELS];
    actuators[0] = steer_cmd;
    actuators[1] = throttle_cmd;

    DomainMixOutput {
        armed: true,
        wrench: DomainWrench {
            throttle_or_surge_norm: throttle_cmd,
            roll_torque_norm: 0.0,
            pitch_torque_norm: 0.0,
            yaw_or_steer_norm: steer_cmd,
        },
        actuators,
    }
}

fn mix_surface_boat(
    input: ActiveMixerInput<BoatManualControl>,
    feedback: BodyFeedback,
) -> DomainMixOutput {
    let (_, _, yaw_rad) = quat_to_euler_rad(feedback.quat_wxyz);

    let (surge_raw, yaw_raw) = match input {
        ActiveMixerInput::Manual(manual) => (manual.surge_norm, manual.yaw_norm),
        ActiveMixerInput::Velocity(vel) => {
            // Compute surge and lateral NED velocity errors in `f64` so matching extreme finite
            // inputs (`±f32::MAX`) subtract cleanly before projection without `Inf - Inf = NaN`.
            let (sin_y, cos_y) = f64::from(yaw_rad).sin_cos();
            let vx_sp = f64::from(vel.vx_m_s);
            let vy_sp = f64::from(vel.vy_m_s);
            let vx_est = f64::from(feedback.vel_ned_m_s[0]);
            let vy_est = f64::from(feedback.vel_ned_m_s[1]);

            let max_surge = f64::from(BOAT_MAX_SURGE_M_S);
            let v_fwd_sp = (cos_y * vx_sp + sin_y * vy_sp).clamp(-max_surge, max_surge);
            let v_fwd_est = cos_y * vx_est + sin_y * vy_est;
            let surge_f64 = v_fwd_sp / max_surge
                + f64::from(BOAT_SURGE_KP) * clamp_vel_err_f64(v_fwd_sp - v_fwd_est);
            let surge = surge_f64.clamp(-1.0, 1.0) as f32;

            // Weathervane into lateral velocity error `v_lat_err = -sin(yaw)*err_n + cos(yaw)*err_e`
            // in BOTH translational cruise and zero-setpoint `HoldPosition` / `McuFailsafe` whenever
            // no explicit `yaw_rate_rad_s` override (`|yaw_rate_rad_s| <= 2^-10`) is commanded.
            // When reversing astern (`surge_f64 < -0.0625`), steering sense flips (`-1.0`) so stern-into-current
            // braking is asymptotically stable without an unstable 180-degree saddle turn!
            let err_n = vx_sp - vx_est;
            let err_e = vy_sp - vy_est;
            let v_lat_err = clamp_vel_err_f64(-sin_y * err_n + cos_y * err_e);
            let trim_sign = if surge_f64 < -0.062_5 { -1.0 } else { 1.0 };
            let course_trim_yr = if vel.yaw_rate_rad_s.abs() <= BOAT_YAW_RATE_TRIM_GATE_RAD_S {
                trim_sign * f64::from(BOAT_LAT_TRIM_KP) * v_lat_err
            } else {
                0.0
            };
            let max_yr = f64::from(BOAT_MAX_YAW_RATE_RAD_S);
            let yr_sp = (f64::from(vel.yaw_rate_rad_s) + course_trim_yr).clamp(-max_yr, max_yr);
            let r_est = f64::from(feedback.body_rates_rad_s[2]);
            let yaw = (yr_sp / max_yr + f64::from(BOAT_YAW_RATE_KP) * (yr_sp - r_est))
                .clamp(-1.0, 1.0) as f32;
            (surge, yaw)
        }
    };

    let (port, starboard, surge_eff, yaw_eff) = allocate_differential_thrusters(surge_raw, yaw_raw);
    let mut actuators = [0.0; ACTUATOR_CHANNELS];
    actuators[0] = port;
    actuators[1] = starboard;

    DomainMixOutput {
        armed: true,
        wrench: DomainWrench {
            throttle_or_surge_norm: surge_eff,
            roll_torque_norm: 0.0,
            pitch_torque_norm: 0.0,
            yaw_or_steer_norm: yaw_eff,
        },
        actuators,
    }
}

/// Allocates twin differential USV thrusters `(port_ch1, starboard_ch2)` in `[-1.0, 1.0]` with
/// strict yaw/steering priority over collective surge:
/// - Positive `yaw_norm` (turn right / clockwise bow): `port = surge + yaw`, `starboard = surge - yaw`.
/// - When `|surge| + |yaw| > 1.0`, `yaw` is clamped to `[-1.0, 1.0]` and `surge` is shifted toward
///   `0.0` into `[-(1.0 - |yaw|), 1.0 - |yaw|]` so `port - starboard == 2 * yaw` holds!
#[must_use]
pub fn allocate_differential_thrusters(surge_norm: f32, yaw_norm: f32) -> (f32, f32, f32, f32) {
    if !surge_norm.is_finite() || !yaw_norm.is_finite() {
        return (0.0, 0.0, 0.0, 0.0);
    }
    let yaw = f64::from(yaw_norm).clamp(-1.0, 1.0);
    let max_surge = 1.0 - yaw.abs();
    let surge = f64::from(surge_norm).clamp(-max_surge, max_surge);
    let port = clean_zero((surge + yaw) as f32);
    let starboard = clean_zero((surge - yaw) as f32);
    (
        port,
        starboard,
        clean_zero(surge as f32),
        clean_zero(yaw as f32),
    )
}

#[inline]
fn clamp_vel_err_f64(err: f64) -> f64 {
    err.clamp(-20.0, 20.0)
}

#[inline]
fn clean_zero(v: f32) -> f32 {
    if v == 0.0 { 0.0 } else { v }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::actuator::{DEFAULT_CENTER_PULSE_US, DEFAULT_DISARMED_MOTOR_US};
    use crate::mux::SanitizedRcSticks;
    use bbwire::ControlAuthority;
    use core::f32::consts::{FRAC_PI_2, FRAC_PI_4};

    fn vel_sp(vx_m_s: f32, vy_m_s: f32, vz_m_s: f32, yaw_rate_rad_s: f32) -> VelocitySetpoint {
        VelocitySetpoint {
            vx_m_s,
            vy_m_s,
            vz_m_s,
            yaw_rate_rad_s,
        }
    }

    fn armed_auto(vx_m_s: f32, vy_m_s: f32, vz_m_s: f32, yaw_rate_rad_s: f32) -> SafeEnvelope {
        SafeEnvelope::companion_autonomous(SafeAutonomousDemand::Velocity(vel_sp(
            vx_m_s,
            vy_m_s,
            vz_m_s,
            yaw_rate_rad_s,
        )))
    }

    fn armed_rc(roll: f32, pitch: f32, yaw: f32, throttle: f32) -> SafeEnvelope {
        SafeEnvelope::direct_crsf(SanitizedRcSticks {
            roll_norm: roll,
            pitch_norm: pitch,
            yaw_norm: yaw,
            throttle_norm: throttle,
        })
    }

    fn euler_to_quat_zyx(roll: f32, pitch: f32, yaw: f32) -> [f32; 4] {
        let (sr, cr) = (0.5 * roll).sin_cos();
        let (sp, cp) = (0.5 * pitch).sin_cos();
        let (sy, cy) = (0.5 * yaw).sin_cos();
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
    }

    fn is_mix_finite(out: &DomainMixOutput) -> bool {
        out.wrench.throttle_or_surge_norm.is_finite()
            && out.wrench.roll_torque_norm.is_finite()
            && out.wrench.pitch_torque_norm.is_finite()
            && out.wrench.yaw_or_steer_norm.is_finite()
            && out.actuators.iter().all(|v| v.is_finite())
    }

    // spec: sitl-physics / Multi-domain SafeEnvelope outer-loop and control-allocation mixer seed
    #[test]
    fn disarmed_and_non_finite_inputs_emit_exact_zero_across_all_domains() {
        assert_eq!(BodyFeedback::default(), BodyFeedback::level_at_rest());
        assert_eq!(clean_zero(-0.0_f32).to_bits(), 0.0_f32.to_bits());

        let domains = [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ];

        for domain in domains {
            let cfg = domain_actuator_config(domain);
            for auth in [
                ControlAuthority::DirectCrsfOverride,
                ControlAuthority::CompanionTeleop,
                ControlAuthority::CompanionAutonomous,
                ControlAuthority::McuFailsafe,
            ] {
                let disarmed_env = SafeEnvelope::disarmed(auth);
                let out = mix_safe_envelope(domain, &disarmed_env, BodyFeedback::level_at_rest());
                assert_eq!(out, DomainMixOutput::disarmed());
            }

            let out = mix_safe_envelope(
                domain,
                &SafeEnvelope::disarmed(ControlAuthority::DirectCrsfOverride),
                BodyFeedback::level_at_rest(),
            );
            let pulses = cfg.map_pulses_us(out.armed, &out.actuators);
            match domain {
                VehicleDomain::Quadcopter => {
                    assert_eq!(&pulses[..4], &[DEFAULT_DISARMED_MOTOR_US; 4]);
                    assert_eq!(&pulses[4..], &[0; 5]);
                }
                VehicleDomain::Rover | VehicleDomain::SurfaceBoat => {
                    assert_eq!(&pulses[..2], &[DEFAULT_CENTER_PULSE_US; 2]);
                    assert_eq!(&pulses[2..], &[0; 7]);
                }
                VehicleDomain::Biped | VehicleDomain::Quadruped => {
                    assert_eq!(pulses, [0; 9]);
                }
            }

            for bad_env in [
                armed_auto(f32::NAN, 0.0, 0.0, 0.0),
                armed_auto(f32::INFINITY, 0.0, 0.0, 0.0),
                SafeEnvelope::companion_teleop(vel_sp(0.0, f32::NEG_INFINITY, 0.0, 0.0)),
                armed_rc(f32::NAN, 0.0, 0.0, 0.5),
            ] {
                assert_eq!(
                    mix_safe_envelope(domain, &bad_env, BodyFeedback::level_at_rest()),
                    DomainMixOutput::disarmed()
                );
            }

            let valid_env = armed_auto(2.0, 0.0, 0.0, 0.3);
            for bad_fb in [
                BodyFeedback {
                    quat_wxyz: [0.0, 0.0, 0.0, 0.0],
                    ..BodyFeedback::level_at_rest()
                },
                BodyFeedback {
                    quat_wxyz: [0.000_97, 0.0, 0.0, 0.0],
                    ..BodyFeedback::level_at_rest()
                },
                BodyFeedback {
                    quat_wxyz: [
                        -0.000_488_281_25,
                        -0.000_488_281_25,
                        -0.000_488_281_25,
                        -0.000_48,
                    ],
                    ..BodyFeedback::level_at_rest()
                },
                BodyFeedback {
                    quat_wxyz: [f32::NAN, 0.0, 0.0, 0.0],
                    ..BodyFeedback::level_at_rest()
                },
                BodyFeedback {
                    body_rates_rad_s: [0.0, f32::NEG_INFINITY, 0.0],
                    ..BodyFeedback::level_at_rest()
                },
                BodyFeedback {
                    vel_ned_m_s: [0.0, 0.0, f32::NAN],
                    ..BodyFeedback::level_at_rest()
                },
            ] {
                assert!(!bad_fb.is_valid());
                assert_eq!(
                    mix_safe_envelope(domain, &valid_env, bad_fb),
                    DomainMixOutput::disarmed()
                );
            }

            // Exact `QUAT_NORM_MIN_SQ = 2^-20` boundary (`2^-10 = 0.000_976_562_5`) on every axis is valid!
            for axis_q in [
                [-0.000_976_562_5, 0.0, 0.0, 0.0],
                [0.0, -0.000_976_562_5, 0.0, 0.0],
                [0.0, 0.0, -0.000_976_562_5, 0.0],
                [0.0, 0.0, 0.0, -0.000_976_562_5],
            ] {
                let fb = BodyFeedback {
                    quat_wxyz: axis_q,
                    ..BodyFeedback::level_at_rest()
                };
                assert!(fb.is_valid());
                assert!(mix_safe_envelope(domain, &valid_env, fb).armed);
            }
        }
    }

    // spec: sitl-physics / Multi-domain SafeEnvelope outer-loop and control-allocation mixer seed
    #[test]
    fn quaternion_normalization_and_zyx_euler_extraction_match_rotation_oracle() {
        for bad_q in [
            [f32::NAN, 1.0, 0.0, 0.0],
            [1.0, f32::INFINITY, 0.0, 0.0],
            [1.0, 0.0, f32::NEG_INFINITY, 0.0],
            [1.0, 0.0, 0.0, f32::NAN],
            [0.000_97, 0.0, 0.0, 0.0],
            [
                -0.000_488_281_25,
                -0.000_488_281_25,
                -0.000_488_281_25,
                -0.000_48,
            ],
        ] {
            assert_eq!(normalize_quat(bad_q), [1.0, 0.0, 0.0, 0.0]);
        }

        // Exact `2^-20` threshold (`2^-10 = 0.000_976_562_5`) and `w == 0.0` (must NOT flip sign when `w == 0.0`!)
        assert_eq!(
            normalize_quat([0.0, -0.000_976_562_5, 0.0, 0.0]),
            [0.0, -1.0, 0.0, 0.0]
        );
        assert_eq!(
            normalize_quat([0.0, 0.0, -0.000_976_562_5, 0.0]),
            [0.0, 0.0, -1.0, 0.0]
        );
        assert_eq!(
            normalize_quat([0.0, 0.0, 0.0, -0.000_976_562_5]),
            [0.0, 0.0, 0.0, -1.0]
        );

        // Non-unit 4-component quaternion in `w < 0` hemisphere flips to canonical `w > 0`
        let q_unnorm = [-2.0_f32, 1.0, -3.0, 4.0];
        let norm30 = 30.0_f32.sqrt();
        let q_unit = normalize_quat(q_unnorm);
        let expected_q = [2.0 / norm30, -1.0 / norm30, 3.0 / norm30, -4.0 / norm30];
        for i in 0..4 {
            assert!((q_unit[i] - expected_q[i]).abs() <= 1.0e-6);
        }

        // Full 3-axis ZYX Euler round-trip oracle + ±90 deg pitch gimbal boundaries
        for (r_in, p_in, y_in) in [
            (0.35_f32, -0.42_f32, 1.15_f32),
            (-0.65, 0.53, -2.10),
            (1.25, -0.18, 0.72),
            (-1.35, 0.28, -0.88),
        ] {
            let q = euler_to_quat_zyx(r_in, p_in, y_in);
            // Scale by -3.7 to exercise normalization + hemisphere canonicalization simultaneously
            let (r_out, p_out, y_out) =
                quat_to_euler_rad([-3.7 * q[0], -3.7 * q[1], -3.7 * q[2], -3.7 * q[3]]);
            assert!((r_out - r_in).abs() <= 1.0e-5);
            assert!((p_out - p_in).abs() <= 1.0e-5);
            assert!((y_out - y_in).abs() <= 1.0e-5);
        }

        let (_, p_pos90, _) = quat_to_euler_rad(euler_to_quat_zyx(0.0, FRAC_PI_2, 0.0));
        let (_, p_neg90, _) = quat_to_euler_rad(euler_to_quat_zyx(0.0, -FRAC_PI_2, 0.0));
        assert!((p_pos90 - FRAC_PI_2).abs() <= 5.0e-4);
        assert!((p_neg90 + FRAC_PI_2).abs() <= 5.0e-4);
    }

    // spec: sitl-physics / Multi-domain SafeEnvelope outer-loop and control-allocation mixer seed
    #[test]
    fn hold_position_commands_opposing_braking_effort_across_all_domains() {
        let moving_north = BodyFeedback {
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            body_rates_rad_s: [0.2, -0.15, 0.4],
            vel_ned_m_s: [3.0, 0.0, 1.0],
        };

        let hold_env = SafeEnvelope::companion_autonomous(SafeAutonomousDemand::HoldPosition);
        let quad = mix_safe_envelope(VehicleDomain::Quadcopter, &hold_env, moving_north);
        assert!(quad.armed);
        assert!(quad.wrench.pitch_torque_norm > 0.05);
        assert!(quad.wrench.throttle_or_surge_norm > QUAD_HOVER_THROTTLE_NORM);
        assert!(quad.wrench.roll_torque_norm < 0.0);
        assert!(quad.wrench.yaw_or_steer_norm < 0.0);
        assert!(quad.actuators[0] + quad.actuators[2] > quad.actuators[1] + quad.actuators[3]);

        let rover = mix_safe_envelope(VehicleDomain::Rover, &hold_env, moving_north);
        assert!(rover.armed);
        assert!(rover.actuators[1] < -0.5);
        assert!(rover.actuators[0] < -0.05);
        assert_eq!(&rover.actuators[2..], &[0.0; 7]);

        let boat = mix_safe_envelope(VehicleDomain::SurfaceBoat, &hold_env, moving_north);
        assert!(boat.armed);
        assert!(boat.wrench.throttle_or_surge_norm < -0.5);
        assert!(boat.wrench.yaw_or_steer_norm < -0.05);
        assert!(0.5 * (boat.actuators[0] + boat.actuators[1]) < -0.4);
        assert!(boat.actuators[0] < boat.actuators[1]);
    }

    // spec: sitl-physics / Multi-domain SafeEnvelope outer-loop and control-allocation mixer seed
    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn domain_p4_failsafe_actions_and_prelaunch_ground_idle_avoid_unbounded_hover_or_ekf_velocity()
    {
        use crate::mux::{AutonomousAction, CommandMux, MuxCommand, MuxOutput};
        use core::f32::consts::PI;

        // 1. FailsafeAction::Disarm disarms all domains, while SafeAutonomousDemand::GroundIdle
        //    keeps armed == true with exact zero wrench and [0.0; 9] actuators.
        let disarm_fs = SafeEnvelope::mcu_failsafe(FailsafeAction::Disarm);
        let ground_idle = SafeEnvelope::companion_autonomous(SafeAutonomousDemand::GroundIdle);
        for domain in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            assert_eq!(
                mix_safe_envelope(domain, &disarm_fs, BodyFeedback::level_at_rest()),
                DomainMixOutput::disarmed()
            );
            assert_eq!(
                mix_safe_envelope(domain, &ground_idle, BodyFeedback::level_at_rest()),
                DomainMixOutput::armed_idle()
            );
        }

        // 2. Pre-launch Quadcopter P2/P3 velocity commands without climb/planar launch demand
        //    (planar hypot <= 0.05 m/s and vz_m_s >= -0.05 m/s, including deadman zero and yaw-only)
        //    suppress 50% hover thrust via armed_idle(), whereas climb (vz_m_s < -0.05) activates thrust!
        for non_climb_vz in [0.0_f32, -0.05, 0.5] {
            let sp = vel_sp(0.03, 0.04, non_climb_vz, 0.3);
            for cmd in [
                MuxCommand::CompanionTeleop {
                    velocity: sp,
                    deadman_active: false,
                },
                MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(sp)),
            ] {
                let prelaunch_env = MuxOutput {
                    armed: true,
                    has_launched: false,
                    command: cmd,
                }
                .safe_envelope();
                assert!(!prelaunch_env.has_launched());
                assert_eq!(
                    mix_safe_envelope(
                        VehicleDomain::Quadcopter,
                        &prelaunch_env,
                        BodyFeedback::level_at_rest()
                    ),
                    DomainMixOutput::armed_idle()
                );
                // SurfaceBoat with yaw_rate = 0.3 still responds immediately pre-launch:
                let boat_pre = mix_safe_envelope(
                    VehicleDomain::SurfaceBoat,
                    &prelaunch_env,
                    BodyFeedback::level_at_rest(),
                );
                assert!(boat_pre.actuators[0] > 0.05);
            }
        }
        let climb_env = MuxOutput {
            armed: true,
            has_launched: false,
            command: MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(vel_sp(
                0.0, 0.0, -0.06, 0.0,
            ))),
        }
        .safe_envelope();
        let climb_out = mix_safe_envelope(
            VehicleDomain::Quadcopter,
            &climb_env,
            BodyFeedback::level_at_rest(),
        );
        assert!(climb_out.armed);
        assert!(climb_out.wrench.throttle_or_surge_norm > QUAD_HOVER_THROTTLE_NORM);

        // Pre-launch Rover & SurfaceBoat neutral/sub-threshold P2 Teleop and P3 Autonomous velocity
        // commands (armed via public `CommandMux` with RC override off) MUST emit `armed_idle()`
        // (`[0.0; 9]` actuators) even when valid `BodyFeedback` reports non-zero motion (`1 m/s`
        // forward + `0.2 rad/s` yaw rate), while retaining active velocity damping after `has_launched`!
        let moving_surface_fb = BodyFeedback {
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            body_rates_rad_s: [0.0, 0.0, 0.2],
            vel_ned_m_s: [1.0, 0.3, 0.0],
        };
        for domain in [VehicleDomain::Rover, VehicleDomain::SurfaceBoat] {
            for is_teleop in [true, false] {
                for (vx_s, vy_s, yr_s) in [(0.0_f32, 0.0_f32, 0.0_f32), (0.03, 0.04, 0.05)] {
                    let mut m = CommandMux::for_domain(domain);
                    let mode = if is_teleop {
                        bbwire::CompanionMode::TeleopVelocity {
                            vx_m_s: vx_s,
                            vy_m_s: vy_s,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: yr_s,
                        }
                    } else {
                        bbwire::CompanionMode::AutonomousVelocity {
                            vx_m_s: vx_s,
                            vy_m_s: vy_s,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: yr_s,
                        }
                    };
                    m.update_companion_command(
                        0,
                        bbwire::CompanionCommand {
                            seq: 1,
                            mcu_session_nonce: 1,
                            producer_mcu_us: 0,
                            source_age_us: 0,
                            mode: bbwire::CompanionMode::HoldPosition,
                        },
                    );
                    m.update_crsf(crate::mux::CrsfInput {
                        last_frame_us: 0,
                        last_link_stats_us: 0,
                        link_stats_timeout: crate::mux::RcLinkStatsTimeout::Standard150Ms,
                        link_quality: 99,
                        arm_switch_active: false,
                        override_switch_active: false,
                        aux_posture_stand: false,
                        roll_norm: 0.0,
                        pitch_norm: 0.0,
                        yaw_norm: 0.0,
                        throttle_norm: 0.0,
                    });
                    let _ = m.step(0);
                    m.update_crsf(crate::mux::CrsfInput {
                        last_frame_us: 500,
                        last_link_stats_us: 500,
                        link_stats_timeout: crate::mux::RcLinkStatsTimeout::Standard150Ms,
                        link_quality: 99,
                        arm_switch_active: true,
                        override_switch_active: false,
                        aux_posture_stand: false,
                        roll_norm: 0.0,
                        pitch_norm: 0.0,
                        yaw_norm: 0.0,
                        throttle_norm: 0.0,
                    });
                    assert!(m.step(500).armed);
                    m.update_companion_command(
                        1_000,
                        bbwire::CompanionCommand {
                            seq: 2,
                            mcu_session_nonce: 1,
                            producer_mcu_us: 1_000,
                            source_age_us: 0,
                            mode,
                        },
                    );
                    m.update_crsf(crate::mux::CrsfInput {
                        last_frame_us: 1_000,
                        last_link_stats_us: 1_000,
                        link_stats_timeout: crate::mux::RcLinkStatsTimeout::Standard150Ms,
                        link_quality: 99,
                        arm_switch_active: true,
                        override_switch_active: false,
                        aux_posture_stand: false,
                        roll_norm: 0.0,
                        pitch_norm: 0.0,
                        yaw_norm: 0.0,
                        throttle_norm: 0.0,
                    });
                    let out_pre = m.step(1_000);
                    assert!(out_pre.armed && !out_pre.has_launched);
                    assert_eq!(
                        mix_safe_envelope(domain, &out_pre.safe_envelope(), moving_surface_fb),
                        DomainMixOutput::armed_idle()
                    );
                }

                // Launch via 500 ms of qualifying velocity (`vx = 0.06 m/s`), then return to all-zero
                // setpoint -> post-launch P2 Teleop and P3 Autonomous retain active braking damping!
                let mut m_post = CommandMux::for_domain(domain);
                m_post.update_companion_command(
                    0,
                    bbwire::CompanionCommand {
                        seq: 1,
                        mcu_session_nonce: 1,
                        producer_mcu_us: 0,
                        source_age_us: 0,
                        mode: bbwire::CompanionMode::HoldPosition,
                    },
                );
                m_post.update_crsf(crate::mux::CrsfInput {
                    last_frame_us: 0,
                    last_link_stats_us: 0,
                    link_stats_timeout: crate::mux::RcLinkStatsTimeout::Standard150Ms,
                    link_quality: 99,
                    arm_switch_active: false,
                    override_switch_active: false,
                    aux_posture_stand: false,
                    roll_norm: 0.0,
                    pitch_norm: 0.0,
                    yaw_norm: 0.0,
                    throttle_norm: 0.0,
                });
                let _ = m_post.step(0);
                m_post.update_crsf(crate::mux::CrsfInput {
                    last_frame_us: 0,
                    last_link_stats_us: 0,
                    link_stats_timeout: crate::mux::RcLinkStatsTimeout::Standard150Ms,
                    link_quality: 99,
                    arm_switch_active: true,
                    override_switch_active: false,
                    aux_posture_stand: false,
                    roll_norm: 0.0,
                    pitch_norm: 0.0,
                    yaw_norm: 0.0,
                    throttle_norm: 0.0,
                });
                assert!(m_post.step(0).armed);
                for t in [1_000_u64, 150_000, 300_000, 450_000, 501_000] {
                    m_post.update_crsf(crate::mux::CrsfInput {
                        last_frame_us: t,
                        last_link_stats_us: t,
                        link_stats_timeout: crate::mux::RcLinkStatsTimeout::Standard150Ms,
                        link_quality: 99,
                        arm_switch_active: true,
                        override_switch_active: false,
                        aux_posture_stand: false,
                        roll_norm: 0.0,
                        pitch_norm: 0.0,
                        yaw_norm: 0.0,
                        throttle_norm: 0.0,
                    });
                    m_post.update_companion_command(
                        t,
                        bbwire::CompanionCommand {
                            seq: 2,
                            mcu_session_nonce: 1,
                            producer_mcu_us: t,
                            source_age_us: 0,
                            mode: bbwire::CompanionMode::AutonomousVelocity {
                                vx_m_s: 0.06,
                                vy_m_s: 0.0,
                                vz_m_s: 0.0,
                                yaw_rate_rad_s: 0.0,
                            },
                        },
                    );
                    let _ = m_post.step(t);
                }
                assert!(m_post.has_launched());
                let zero_mode = if is_teleop {
                    bbwire::CompanionMode::TeleopVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    }
                } else {
                    bbwire::CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    }
                };
                m_post.update_crsf(crate::mux::CrsfInput {
                    last_frame_us: 510_000,
                    last_link_stats_us: 510_000,
                    link_stats_timeout: crate::mux::RcLinkStatsTimeout::Standard150Ms,
                    link_quality: 99,
                    arm_switch_active: true,
                    override_switch_active: false,
                    aux_posture_stand: false,
                    roll_norm: 0.0,
                    pitch_norm: 0.0,
                    yaw_norm: 0.0,
                    throttle_norm: 0.0,
                });
                m_post.update_companion_command(
                    510_000,
                    bbwire::CompanionCommand {
                        seq: 3,
                        mcu_session_nonce: 1,
                        producer_mcu_us: 510_000,
                        source_age_us: 0,
                        mode: zero_mode,
                    },
                );
                let out_post = m_post.step(510_000);
                assert!(out_post.armed && out_post.has_launched);
                let post_mix =
                    mix_safe_envelope(domain, &out_post.safe_envelope(), moving_surface_fb);
                assert!(post_mix.armed);
                assert!(
                    post_mix.wrench.throttle_or_surge_norm < -0.4,
                    "domain={domain:?} is_teleop={is_teleop} failed to brake after launch: {:?}",
                    post_mix.wrench
                );
            }
        }

        // 3. Quadcopter FailsafeAction::LevelDescent:
        //    - Sub-hover 0.35 throttle when level (strictly < 0.50 hover),
        //    - Exact 2-axis tilt boost 0.35 / (cos(r)*cos(p)) when moderately banked,
        //    - Capped at 0.45 (< 0.50 hover) under steep or inverted attitudes,
        //    - Bit-identical across arbitrary finite vel_ned_m_s (zero EKF velocity dependence).
        let level_descent_env = SafeEnvelope::mcu_failsafe(FailsafeAction::LevelDescent);
        let quad_level = mix_safe_envelope(
            VehicleDomain::Quadcopter,
            &level_descent_env,
            BodyFeedback::level_at_rest(),
        );
        assert!(quad_level.armed);
        assert!(
            (quad_level.wrench.throttle_or_surge_norm - QUAD_DESCENT_THROTTLE_NORM).abs() <= 1e-6
        );
        assert!(quad_level.wrench.throttle_or_surge_norm < QUAD_HOVER_THROTTLE_NORM);
        assert_eq!(&quad_level.actuators[..4], &[QUAD_DESCENT_THROTTLE_NORM; 4]);
        assert_eq!(&quad_level.actuators[4..], &[0.0; 5]);

        // Hand-derived banked LevelDescent at roll=0.15 rad, pitch=-0.10 rad, rates=[0.10, -0.05, 0.30]:
        // - cos(0.15)*cos(-0.10) = 0.98383134 -> thr = 0.35 / 0.98383134 = 0.3557520
        // - roll_torque = 0.14 * (5.5 * -0.15 - 0.10) = -0.1295
        // - pitch_torque = 0.14 * (5.5 * 0.10 - (-0.05)) = 0.0840
        // - yaw_torque = 0.20 * (-0.30) = -0.0600
        let fb_banked = BodyFeedback {
            quat_wxyz: euler_to_quat_zyx(0.15, -0.10, 0.9),
            body_rates_rad_s: [0.10, -0.05, 0.30],
            vel_ned_m_s: [0.0, 0.0, 0.0],
        };
        let quad_banked =
            mix_safe_envelope(VehicleDomain::Quadcopter, &level_descent_env, fb_banked);
        let mean_banked_motors = 0.25 * quad_banked.actuators[..4].iter().sum::<f32>();
        assert!((mean_banked_motors - 0.355_752_0).abs() <= 1e-5);
        assert!((quad_banked.wrench.throttle_or_surge_norm - 0.355_752_0).abs() <= 1e-5);
        assert!((quad_banked.wrench.roll_torque_norm - (-0.129_5)).abs() <= 1e-5);
        assert!((quad_banked.wrench.pitch_torque_norm - 0.084).abs() <= 1e-5);
        assert!((quad_banked.wrench.yaw_or_steer_norm - (-0.06)).abs() <= 1e-5);

        // Velocity-independence oracle: extreme finite AND non-finite `vel_ned_m_s` (`NaN` / `±Inf`)
        // produce bit-identical output on attitude-only `LevelDescent` (never cutting motors on lost EKF velocity)!
        for arb_vel in [
            [35.0_f32, -28.0, 19.0],
            [-40.0, 12.0, -30.0],
            [f32::MAX, -f32::MAX, f32::MAX],
            [f32::NAN, f32::NAN, f32::NAN],
            [f32::INFINITY, f32::NEG_INFINITY, f32::NAN],
        ] {
            let fb_arb_vel = BodyFeedback {
                vel_ned_m_s: arb_vel,
                ..fb_banked
            };
            assert_eq!(
                mix_safe_envelope(VehicleDomain::Quadcopter, &level_descent_env, fb_arb_vel),
                quad_banked
            );
        }

        // Non-finite `vel_ned_m_s` fails closed (`disarmed()`) on manual `DirectCrsf`, `GroundIdle`,
        // `ZeroThrust`, `SurfaceBrake`, `HoldPosition`, and `CompanionTeleop` across all domains;
        // ONLY `Quadcopter` `FailsafeAction::LevelDescent` is exempt from reading `vel_ned_m_s`!
        let fb_nan_vel = BodyFeedback {
            vel_ned_m_s: [f32::NAN; 3],
            ..BodyFeedback::level_at_rest()
        };
        assert!(fb_nan_vel.is_attitude_valid() && !fb_nan_vel.is_valid());
        assert!(mix_safe_envelope(VehicleDomain::Quadcopter, &level_descent_env, fb_nan_vel).armed);
        for dom in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            assert_eq!(
                mix_safe_envelope(dom, &armed_rc(0.1, 0.6, 0.2, 0.60), fb_nan_vel),
                DomainMixOutput::disarmed()
            );
            assert_eq!(
                mix_safe_envelope(dom, &ground_idle, fb_nan_vel),
                DomainMixOutput::disarmed()
            );
        }
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::SurfaceBoat,
                &SafeEnvelope::mcu_failsafe(FailsafeAction::ZeroThrust),
                fb_nan_vel,
            ),
            DomainMixOutput::disarmed()
        );
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Rover,
                &SafeEnvelope::mcu_failsafe(FailsafeAction::SurfaceBrake),
                fb_nan_vel,
            ),
            DomainMixOutput::disarmed()
        );
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Quadcopter,
                &SafeEnvelope::companion_autonomous(SafeAutonomousDemand::HoldPosition),
                fb_nan_vel,
            ),
            DomainMixOutput::disarmed()
        );
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Quadcopter,
                &MuxOutput {
                    armed: true,
                    has_launched: false,
                    command: MuxCommand::CompanionTeleop {
                        velocity: VelocitySetpoint::ZERO,
                        deadman_active: true,
                    },
                }
                .safe_envelope(),
                fb_nan_vel,
            ),
            DomainMixOutput::disarmed()
        );
        for bad_att_fb in [
            BodyFeedback {
                quat_wxyz: [f32::NAN, 0.0, 0.0, 0.0],
                ..BodyFeedback::level_at_rest()
            },
            BodyFeedback {
                quat_wxyz: [0.0, 0.0, 0.0, 0.0],
                ..BodyFeedback::level_at_rest()
            },
            BodyFeedback {
                body_rates_rad_s: [0.0, f32::NAN, 0.0],
                ..BodyFeedback::level_at_rest()
            },
            BodyFeedback {
                body_rates_rad_s: [f32::NEG_INFINITY, 0.0, 0.0],
                ..BodyFeedback::level_at_rest()
            },
        ] {
            assert!(!bad_att_fb.is_attitude_valid());
            assert_eq!(
                mix_safe_envelope(VehicleDomain::Quadcopter, &level_descent_env, bad_att_fb),
                DomainMixOutput::disarmed()
            );
            assert_eq!(
                mix_safe_envelope(VehicleDomain::Quadcopter, &ground_idle, bad_att_fb),
                DomainMixOutput::disarmed()
            );
            assert_eq!(
                mix_safe_envelope(
                    VehicleDomain::Quadcopter,
                    &armed_rc(0.0, 0.0, 0.0, 0.4),
                    bad_att_fb
                ),
                DomainMixOutput::disarmed()
            );
            assert_eq!(
                mix_safe_envelope(
                    VehicleDomain::SurfaceBoat,
                    &SafeEnvelope::mcu_failsafe(FailsafeAction::ZeroThrust),
                    bad_att_fb
                ),
                DomainMixOutput::disarmed()
            );
        }

        // Mismatched (domain, FailsafeAction) pairs fail closed into disarmed():
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Quadcopter,
                &SafeEnvelope::mcu_failsafe(FailsafeAction::SurfaceBrake),
                BodyFeedback::level_at_rest()
            ),
            DomainMixOutput::disarmed()
        );
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Quadcopter,
                &SafeEnvelope::mcu_failsafe(FailsafeAction::ZeroThrust),
                BodyFeedback::level_at_rest()
            ),
            DomainMixOutput::disarmed()
        );
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Rover,
                &SafeEnvelope::mcu_failsafe(FailsafeAction::ZeroThrust),
                BodyFeedback::level_at_rest()
            ),
            DomainMixOutput::disarmed()
        );
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Rover,
                &level_descent_env,
                BodyFeedback::level_at_rest()
            ),
            DomainMixOutput::disarmed()
        );
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::SurfaceBoat,
                &level_descent_env,
                BodyFeedback::level_at_rest()
            ),
            DomainMixOutput::disarmed()
        );

        // Regression for 1-ULP `f64` rounding at saturation boundary (`[0.5, 3.5, 0.0]` rad/s at level
        // attitude previously rounded `-rp_min_s` 1 ULP above `0.45` and panicked `f64::clamp`):
        let quad_ulp_reg = mix_safe_envelope(
            VehicleDomain::Quadcopter,
            &level_descent_env,
            BodyFeedback {
                body_rates_rad_s: [0.5, 3.5, 0.0],
                ..BodyFeedback::level_at_rest()
            },
        );
        assert!(quad_ulp_reg.armed && is_mix_finite(&quad_ulp_reg));
        let mean_ulp_reg = 0.25 * quad_ulp_reg.actuators[..4].iter().sum::<f32>();
        assert!(mean_ulp_reg <= QUAD_DESCENT_MAX_THROTTLE_NORM);
        assert!(quad_ulp_reg.wrench.throttle_or_surge_norm <= QUAD_DESCENT_MAX_THROTTLE_NORM);

        // Saturated roll and combined roll+pitch+yaw during LevelDescent keep BOTH mean motor
        // collective AND wrench collective strictly `<= QUAD_DESCENT_MAX_THROTTLE_NORM` (`0.45 < 0.50` hover):
        let quad_sat_roll = mix_safe_envelope(
            VehicleDomain::Quadcopter,
            &level_descent_env,
            BodyFeedback {
                body_rates_rad_s: [-20.0, 0.0, 0.0],
                ..BodyFeedback::level_at_rest()
            },
        );
        let mean_sat_roll = 0.25 * quad_sat_roll.actuators[..4].iter().sum::<f32>();
        assert!((mean_sat_roll - QUAD_DESCENT_MAX_THROTTLE_NORM).abs() <= 1e-6);
        assert!(
            (quad_sat_roll.wrench.throttle_or_surge_norm - QUAD_DESCENT_MAX_THROTTLE_NORM).abs()
                <= 1e-6
        );
        assert!((quad_sat_roll.wrench.roll_torque_norm - 0.45).abs() <= 1e-6);
        assert!(mean_sat_roll < QUAD_HOVER_THROTTLE_NORM);

        // Sweep the saturation boundary densely across roll, pitch, yaw rates and attitudes:
        let rate_sweep = [
            -20.0_f32,
            -4.0,
            -3.571_428_5,
            -3.5,
            -3.214_285_6,
            -2.5,
            -0.5,
            -0.001,
            0.0,
            0.001,
            0.5,
            2.5,
            3.214_285_6,
            3.5,
            3.571_428_5,
            4.0,
            20.0,
        ];
        for (att_rp, r_yaw) in [
            ((0.0_f32, 0.0_f32), 0.0_f32),
            ((0.0, 0.0), 15.0),
            ((0.35, -0.25), -15.0),
            ((1.0, 0.8), 10.0),
            ((PI, 0.0), 0.0),
        ] {
            let q_att = euler_to_quat_zyx(att_rp.0, att_rp.1, 0.0);
            for &p_rate in &rate_sweep {
                for &q_rate in &rate_sweep {
                    let quad_sat = mix_safe_envelope(
                        VehicleDomain::Quadcopter,
                        &level_descent_env,
                        BodyFeedback {
                            quat_wxyz: q_att,
                            body_rates_rad_s: [p_rate, q_rate, r_yaw],
                            vel_ned_m_s: [f32::NAN; 3],
                        },
                    );
                    assert!(quad_sat.armed && is_mix_finite(&quad_sat));
                    for &m in &quad_sat.actuators[..4] {
                        assert!((0.0..=1.0).contains(&m));
                    }
                    assert_eq!(&quad_sat.actuators[4..], &[0.0; 5]);
                    let mean_motors = 0.25 * quad_sat.actuators[..4].iter().sum::<f32>();
                    assert!(
                        mean_motors <= QUAD_DESCENT_MAX_THROTTLE_NORM + 1e-6,
                        "mean motor command {mean_motors} exceeded descent cap {QUAD_DESCENT_MAX_THROTTLE_NORM} at rates=[{p_rate}, {q_rate}, {r_yaw}]"
                    );
                    assert!(mean_motors < QUAD_HOVER_THROTTLE_NORM);
                    assert!(
                        quad_sat.wrench.throttle_or_surge_norm
                            <= QUAD_DESCENT_MAX_THROTTLE_NORM + 1e-6
                    );
                    assert!((mean_motors - quad_sat.wrench.throttle_or_surge_norm).abs() <= 1e-6);
                }
            }
        }
        // Combined roll+pitch saturation (`r = 0.5, p = 0.5`, span = 2.0 -> scale = 0.45 -> each 0.225):
        let quad_sat_rp = mix_safe_envelope(
            VehicleDomain::Quadcopter,
            &level_descent_env,
            BodyFeedback {
                body_rates_rad_s: [-20.0, -20.0, 0.0],
                ..BodyFeedback::level_at_rest()
            },
        );
        assert!((quad_sat_rp.wrench.roll_torque_norm - 0.225).abs() <= 1e-6);
        assert!((quad_sat_rp.wrench.pitch_torque_norm - 0.225).abs() <= 1e-6);

        // 4. Rover SurfaceBrake brakes forward motion and rests at zero when stationary;
        //    SurfaceBoat ZeroThrust emits exact armed_idle() ([0.0; 9]) regardless of water drift.
        let rover_brake = mix_safe_envelope(
            VehicleDomain::Rover,
            &SafeEnvelope::mcu_failsafe(FailsafeAction::SurfaceBrake),
            BodyFeedback {
                vel_ned_m_s: [3.0, 0.0, 0.0],
                body_rates_rad_s: [0.0, 0.0, 0.3],
                ..BodyFeedback::level_at_rest()
            },
        );
        assert!(rover_brake.armed);
        assert!(rover_brake.actuators[1] < -0.5);
        assert!(rover_brake.actuators[0] < -0.05);

        let boat_zero = mix_safe_envelope(
            VehicleDomain::SurfaceBoat,
            &SafeEnvelope::mcu_failsafe(FailsafeAction::ZeroThrust),
            BodyFeedback {
                vel_ned_m_s: [3.5, 2.0, 0.0],
                body_rates_rad_s: [0.1, -0.1, 0.6],
                ..BodyFeedback::level_at_rest()
            },
        );
        assert_eq!(boat_zero, DomainMixOutput::armed_idle());
    }

    // spec: sitl-physics / Multi-domain SafeEnvelope outer-loop and control-allocation mixer seed
    #[test]
    fn roll_pitch_and_steering_desaturation_preserve_differential_authority_at_full_throttle() {
        // High-throttle desaturation (`throttle = 1.0` shifted down to `0.60`):
        let m = allocate_quad_x(1.0, 0.25, 0.15, 0.10);
        for &ch in &m {
            assert!((0.0..=1.0).contains(&ch));
        }
        assert!((0.25 * ((m[2] + m[1]) - (m[0] + m[3])) - 0.25).abs() <= 1.0e-6);
        assert!((0.25 * ((m[0] + m[2]) - (m[1] + m[3])) - 0.15).abs() <= 1.0e-6);

        // Low-throttle desaturation (`throttle = 0.0` shifted UP to `0.40` so `-rp_min_s` never clips at 0.0):
        let m_low = allocate_quad_x(0.0, 0.25, 0.15, -0.10);
        for &ch in &m_low {
            assert!((0.0..=1.0).contains(&ch));
        }
        assert!((0.25 * ((m_low[2] + m_low[1]) - (m_low[0] + m_low[3])) - 0.25).abs() <= 1.0e-6);
        assert!((0.25 * ((m_low[0] + m_low[2]) - (m_low[1] + m_low[3])) - 0.15).abs() <= 1.0e-6);

        // Span > 1.0 (`roll = 0.45, pitch = 0.35 -> rp_span = 1.6, scale = 0.625`, avoiding 2.0 coincidence):
        let m_ext = allocate_quad_x(1.0, 0.45, 0.35, 0.3);
        for &ch in &m_ext {
            assert!((0.0..=1.0).contains(&ch));
        }
        let ext_roll = 0.25 * ((m_ext[2] + m_ext[1]) - (m_ext[0] + m_ext[3]));
        let ext_pitch = 0.25 * ((m_ext[0] + m_ext[2]) - (m_ext[1] + m_ext[3]));
        assert!((ext_roll - 0.45 * 0.625).abs() <= 1.0e-6);
        assert!((ext_pitch - 0.35 * 0.625).abs() <= 1.0e-6);

        // Exercise every individual motor's upper and lower yaw-headroom clamp (`b0..b3`) against independent oracle:
        for (thr, r, p, y) in [
            (0.45_f32, 0.30_f32, -0.10_f32, -0.30_f32), // -b0 active on yaw_min
            (0.45, 0.30, -0.10, 0.30),                  // 1 - b1 active on yaw_max
            (0.45, -0.30, 0.10, -0.30),                 // -b1 active on yaw_min
            (0.45, -0.30, 0.10, 0.30),                  // 1 - b0 active on yaw_max
            (0.55, 0.30, 0.10, -0.30),                  // b2 - 1 active on yaw_min
            (0.45, 0.30, 0.10, 0.30),                   // b3 active on yaw_max
            (0.55, -0.30, -0.10, -0.30),                // b3 - 1 active on yaw_min
            (0.45, -0.30, -0.10, 0.30),                 // b2 active on yaw_max
        ] {
            let out = allocate_quad_x(thr, r, p, y);
            for &ch in &out {
                assert!((0.0..=1.0).contains(&ch));
            }
            let r_got = 0.25 * ((out[2] + out[1]) - (out[0] + out[3]));
            let p_got = 0.25 * ((out[0] + out[2]) - (out[1] + out[3]));
            let y_got = 0.25 * ((out[0] + out[1]) - (out[2] + out[3]));
            assert!((r_got - r).abs() <= 1.0e-6);
            assert!((p_got - p).abs() <= 1.0e-6);
            assert!(y_got.signum() == y.signum() && y_got.abs() <= y.abs() + 1.0e-6);
            // At least one motor must hit exact 0.0 or 1.0 saturation boundary when yaw is headroom-limited
            assert!(out.iter().any(|&c| c <= 1.0e-6 || (1.0 - c) <= 1.0e-6));
        }

        // SurfaceBoat differential thruster desaturation:
        let (port, stbd, surge_eff, yaw_eff) = allocate_differential_thrusters(1.0, 0.4);
        assert!((port - 1.0).abs() <= 1.0e-6);
        assert!((stbd - 0.2).abs() <= 1.0e-6);
        assert!((surge_eff - 0.6).abs() <= 1.0e-6);
        assert!((yaw_eff - 0.4).abs() <= 1.0e-6);

        let (port_rev, stbd_rev, surge_rev, yaw_rev) = allocate_differential_thrusters(-1.0, -0.35);
        assert!((port_rev - (-1.0)).abs() <= 1.0e-6);
        assert!((stbd_rev - (-0.3)).abs() <= 1.0e-6);
        assert!((surge_rev - (-0.65)).abs() <= 1.0e-6);
        assert!((yaw_rev - (-0.35)).abs() <= 1.0e-6);
    }

    // spec: sitl-physics / Multi-domain SafeEnvelope outer-loop and control-allocation mixer seed
    #[test]
    fn heading_frame_and_outer_loop_formulas_match_independent_oracle_across_all_domains() {
        // 1. +90 deg East yaw (`q_east`) heading-frame projection check:
        let q_east = [FRAC_PI_4.cos(), 0.0, 0.0, FRAC_PI_4.sin()];
        let fb_east = BodyFeedback {
            quat_wxyz: q_east,
            body_rates_rad_s: [0.0; 3],
            vel_ned_m_s: [0.0; 3],
        };
        let east_cmd = armed_auto(0.0, 2.0, 0.0, 0.0);
        let quad_east = mix_safe_envelope(VehicleDomain::Quadcopter, &east_cmd, fb_east);
        assert!(quad_east.wrench.pitch_torque_norm < -0.1);
        assert!(quad_east.wrench.roll_torque_norm.abs() <= 1.0e-5);
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Quadcopter,
                &east_cmd,
                BodyFeedback {
                    quat_wxyz: [-q_east[0], -q_east[1], -q_east[2], -q_east[3]],
                    ..fb_east
                }
            ),
            quad_east
        );

        // 2. Full 3-axis Quadcopter outer-loop + RC override hand-derived literal checks:
        //    Feedback: roll=0.28, pitch=-0.22, yaw=0.65 rad; rates=[0.31, -0.27, 0.42] rad/s;
        //    vel_ned=[1.15, -0.85, 0.45] m/s.
        let fb_3d = BodyFeedback {
            quat_wxyz: euler_to_quat_zyx(0.28, -0.22, 0.65),
            body_rates_rad_s: [0.31, -0.27, 0.42],
            vel_ned_m_s: [1.15, -0.85, 0.45],
        };
        let sp_3d = vel_sp(2.4, 0.9, -0.5, -0.75);
        let cmd_3d = SafeEnvelope::companion_autonomous(SafeAutonomousDemand::Velocity(sp_3d));
        let quad_3d = mix_safe_envelope(VehicleDomain::Quadcopter, &cmd_3d, fb_3d);
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Quadcopter,
                &SafeEnvelope::companion_teleop(sp_3d),
                fb_3d
            ),
            quad_3d
        );
        // Hand derivation for sp_3d=(2.4, 0.9, -0.5, -0.75) at fb_3d:
        // - err_ned=(1.25, 1.75, -0.95); rotated by yaw=0.65 (cos=0.7960838, sin=0.6051864):
        //   err_fwd=2.0541810, err_right=0.6366636 -> roll_sp=0.1400660, pitch_sp=-0.4519198
        // - cos(0.28)*cos(-0.22)=0.9378916 -> thr=0.5/0.9378916 - 0.18*(-0.95) = 0.7041107
        // - rt=0.14*(5.5*(0.1400660-0.28)-0.31)=-0.1511492; pt=-0.1407783; yt=0.20*(-0.75-0.42)=-0.2340
        assert!((quad_3d.wrench.throttle_or_surge_norm - 0.704_110_7).abs() <= 1.0e-5);
        assert!((quad_3d.wrench.roll_torque_norm - (-0.151_149_2)).abs() <= 1.0e-5);
        assert!((quad_3d.wrench.pitch_torque_norm - (-0.140_778_3)).abs() <= 1.0e-5);
        assert!((quad_3d.wrench.yaw_or_steer_norm - (-0.234_0)).abs() <= 1.0e-5);

        // Quadcopter DirectCrsfOverride (hand-derived at sticks=(-0.4, 0.35, -0.5, 0.62) & fb_3d):
        // - roll_sp=-0.4*0.61086524=-0.2443461 -> rt=0.14*(5.5*(-0.5243461)-0.31)=-0.4471465
        // - pitch_sp=0.35*0.61086524=0.2138028 -> pt=0.14*(5.5*(0.4338028)+0.27)=0.3718282
        // - yaw_rate_sp=-0.5*2.5=-1.25 -> yt=0.20*(-1.25-0.42)=-0.3340
        let quad_rc_frac = mix_safe_envelope(
            VehicleDomain::Quadcopter,
            &armed_rc(-0.4, 0.35, -0.5, 0.62),
            fb_3d,
        );
        assert!((quad_rc_frac.wrench.throttle_or_surge_norm - 0.62).abs() <= 1.0e-6);
        assert!((quad_rc_frac.wrench.roll_torque_norm - (-0.447_146_5)).abs() <= 1.0e-5);
        assert!((quad_rc_frac.wrench.pitch_torque_norm - 0.371_828_2).abs() <= 1.0e-5);
        assert!((quad_rc_frac.wrench.yaw_or_steer_norm - (-0.334_0)).abs() <= 1.0e-5);

        let quad_rc_clamp = mix_safe_envelope(
            VehicleDomain::Quadcopter,
            &armed_rc(-2.0, -2.0, -2.0, -0.5),
            BodyFeedback::level_at_rest(),
        );
        let quad_rc_unit = mix_safe_envelope(
            VehicleDomain::Quadcopter,
            &armed_rc(-1.0, -1.0, -1.0, 0.0),
            BodyFeedback::level_at_rest(),
        );
        assert_eq!(quad_rc_clamp, quad_rc_unit);

        // Extreme velocity error clamping (`clamp_vel_err` at ±20.0 m/s):
        let quad_vel_clamp_a = mix_safe_envelope(
            VehicleDomain::Quadcopter,
            &armed_auto(0.0, 0.0, 25.0, 0.0),
            BodyFeedback {
                vel_ned_m_s: [0.0, 0.0, -25.0],
                ..BodyFeedback::level_at_rest()
            },
        );
        assert!((quad_vel_clamp_a.wrench.throttle_or_surge_norm - 0.05).abs() <= 1.0e-6);

        // 3. Rover & SurfaceBoat DirectCrsfOverride continuous `rc_pitch_norm` (independent of `rc_throttle_norm`) & per-stick clamping:
        for domain in [VehicleDomain::Rover, VehicleDomain::SurfaceBoat] {
            // Center pitch (`0.0`) with half throttle (`0.5`) yields exact `0.0` surge/throttle (`+0.0` bits):
            let center_rc = mix_safe_envelope(
                domain,
                &armed_rc(0.0, -0.0, 0.0, 0.5),
                BodyFeedback::level_at_rest(),
            );
            assert_eq!(
                center_rc.wrench.throttle_or_surge_norm.to_bits(),
                0.0_f32.to_bits()
            );
            assert_eq!(
                center_rc.wrench.yaw_or_steer_norm.to_bits(),
                0.0_f32.to_bits()
            );

            // Adjacent tiny negative/positive pitch ticks (`±0.00122`, `±1.0e-4`) track `rc_pitch_norm` continuously without jumping to `rc_throttle_norm`:
            for pitch_in in [-0.001_22_f32, -1.0e-4, 1.0e-4, 0.001_22, -0.55, 0.65] {
                let rc_out = mix_safe_envelope(
                    domain,
                    &armed_rc(0.1, pitch_in, 0.15, 0.5),
                    BodyFeedback::level_at_rest(),
                );
                assert!((rc_out.wrench.throttle_or_surge_norm - pitch_in).abs() <= 1.0e-6);
                assert!((rc_out.wrench.yaw_or_steer_norm - 0.25).abs() <= 1.0e-6);
            }

            // Per-stick `[-1.0, 1.0]` clamping on `rc_roll_norm`, `rc_yaw_norm`, and `rc_pitch_norm`
            // with explicit hand-derived Rover forward and SurfaceBoat yaw-prioritized surge literals:
            for (r_s, p_s, y_s, exp_rover_fwd, exp_boat_surge, exp_steer) in [
                (2.0_f32, 0.3_f32, -0.5_f32, 0.3_f32, 0.3_f32, 0.5_f32),
                (-2.0, -0.3, 0.5, -0.3, -0.3, -0.5),
                (-0.5, 1.8, 2.0, 1.0, 0.5, 0.5),
                (0.5, -1.8, -2.0, -1.0, -0.5, -0.5),
                (0.6, 0.0, 0.7, 0.0, 0.0, 1.0),
                (-0.6, 0.0, -0.7, 0.0, 0.0, -1.0),
            ] {
                let clamped = mix_safe_envelope(
                    domain,
                    &armed_rc(r_s, p_s, y_s, 0.8),
                    BodyFeedback::level_at_rest(),
                );
                assert!((clamped.wrench.yaw_or_steer_norm - exp_steer).abs() <= 1.0e-6);
                let exp_fwd = if domain == VehicleDomain::Rover {
                    exp_rover_fwd
                } else {
                    exp_boat_surge
                };
                assert!((clamped.wrench.throttle_or_surge_norm - exp_fwd).abs() <= 1.0e-6);
            }
        }

        // 4. Rover & SurfaceBoat CompanionAutonomous + CompanionTeleop hand-derived literal table
        //    at `fb_3d` (yaw=0.65 rad -> v_fwd_est=0.4010879 m/s, r_est=0.42 rad/s), covering
        //    saturated, interior-throttle, interior-steer, and fully-interior cases:
        let surface_vel_table = [
            // (vel_sp, rover_thr, rover_steer, boat_surge, boat_yaw, boat_port, boat_stbd)
            (
                sp_3d, 1.0_f32, -1.0_f32, 0.0_f32, -1.0_f32, -1.0_f32, 1.0_f32,
            ),
            (
                vel_sp(1.1, -0.4, 0.0, 0.25),
                0.210_241_3,
                -1.0,
                0.286_295_7,
                0.090_166_7,
                0.376_462_4,
                0.196_129_1,
            ),
            (
                vel_sp(1.5, 1.35, 0.0, 0.15),
                1.0,
                0.121_285_7,
                0.978_5,
                -0.021_5,
                0.957_0,
                1.0,
            ),
            (
                vel_sp(1.0, 0.8, 0.0, 0.20),
                0.608_987_4,
                0.065_059_6,
                0.803_588_0,
                0.034_333_3,
                0.837_921_3,
                0.769_254_6,
            ),
        ];
        for (c, exp_r_thr, exp_r_str, exp_bs, exp_by, exp_bp, exp_bst) in surface_vel_table {
            let auto_env = SafeEnvelope::companion_autonomous(SafeAutonomousDemand::Velocity(c));
            let teleop_env = SafeEnvelope::companion_teleop(c);
            let rover_3d = mix_safe_envelope(VehicleDomain::Rover, &auto_env, fb_3d);
            assert_eq!(
                mix_safe_envelope(VehicleDomain::Rover, &teleop_env, fb_3d),
                rover_3d
            );
            assert!((rover_3d.wrench.throttle_or_surge_norm - exp_r_thr).abs() <= 1.0e-5);
            assert!((rover_3d.wrench.yaw_or_steer_norm - exp_r_str).abs() <= 1.0e-5);

            // SurfaceBoat with explicit yaw_rate (`|yaw_rate_rad_s| > 2^-10` -> `course_trim_yr == 0.0`):
            let boat_3d = mix_safe_envelope(VehicleDomain::SurfaceBoat, &auto_env, fb_3d);
            assert_eq!(
                mix_safe_envelope(VehicleDomain::SurfaceBoat, &teleop_env, fb_3d),
                boat_3d
            );
            assert!((boat_3d.wrench.throttle_or_surge_norm - exp_bs).abs() <= 1.0e-5);
            assert!((boat_3d.wrench.yaw_or_steer_norm - exp_by).abs() <= 1.0e-5);
            assert!((boat_3d.actuators[0] - exp_bp).abs() <= 1.0e-5);
            assert!((boat_3d.actuators[1] - exp_bst).abs() <= 1.0e-5);
        }

        // 5. Rover course-steering boundaries (`ROVER_COURSE_MIN_SPEED_M_S = 0.031_25`, Eastward turn, reverse pivot, speed cap):
        // - Exact `hypot(vx, vy) == 0.031_25` (`1/32 m/s`) stays in hold/brake branch (`v_fwd_sp == 0`, `course_yr == 0`):
        for (vx_r, vy_r) in [(0.0_f32, 0.031_25_f32), (0.031_25, 0.0)] {
            let r_at_min = mix_safe_envelope(
                VehicleDomain::Rover,
                &armed_auto(vx_r, vy_r, 0.0, 0.0),
                BodyFeedback::level_at_rest(),
            );
            assert_eq!(r_at_min.wrench.throttle_or_surge_norm, 0.0);
            assert_eq!(r_at_min.wrench.yaw_or_steer_norm, 0.0);
        }
        // - Above `0.031_25` on pure East (`(0.0, 0.032)` and `(0.0, 2.0)`) when facing North steers
        //   right (`+1.0`) with bounded forward turn-in creep `min(course_speed, 0.5)`:
        for (vy_east, exp_thr) in [(0.032_f32, 0.019_733_3_f32), (2.0, 0.308_333_3)] {
            let r_east = mix_safe_envelope(
                VehicleDomain::Rover,
                &armed_auto(0.0, vy_east, 0.0, 0.0),
                BodyFeedback::level_at_rest(),
            );
            assert_eq!(r_east.wrench.yaw_or_steer_norm, 1.0);
            assert!((r_east.wrench.throttle_or_surge_norm - exp_thr).abs() <= 1.0e-5);
        }
        // - Opposing rearward command (`vx = -2.0, vy = -0.5`) floors `v_fwd_sp` at `0.5 m/s`
        //   (`thr = 0.5/6 + 0.45*0.5 = 0.3083333`) while steering left (`-1.0`):
        let r_rear = mix_safe_envelope(
            VehicleDomain::Rover,
            &armed_auto(-2.0, -0.5, 0.0, 0.0),
            BodyFeedback::level_at_rest(),
        );
        assert!((r_rear.wrench.throttle_or_surge_norm - 0.308_333_3).abs() <= 1.0e-5);
        assert_eq!(r_rear.wrench.yaw_or_steer_norm, -1.0);
        // - Forward command above `ROVER_MAX_SPEED_M_S` (`vx = 10.0` when `vel_x = 7.0`) clamps `v_fwd_sp` at `6.0` (`thr = 1.0 - 0.45 = 0.55`):
        let r_overspd = mix_safe_envelope(
            VehicleDomain::Rover,
            &armed_auto(10.0, 0.0, 0.0, 0.0),
            BodyFeedback {
                vel_ned_m_s: [7.0, 0.0, 0.0],
                ..BodyFeedback::level_at_rest()
            },
        );
        assert!((r_overspd.wrench.throttle_or_surge_norm - 0.55).abs() <= 1.0e-5);

        // 6. SurfaceBoat `course_trim_yr` in zero-setpoint `HoldPosition` cross-current AND exact
        //    `2^-10` (`0.000_976_562_5`) yaw-rate gate (hand-derived literal tables):
        //    - Saturated beam drift (+1.0 m/s East while facing North): trim_yr=-1.25 -> yaw=-1.0
        //    - Interior beam drift (+0.4 m/s East while facing North): trim_yr=-0.5 ->
        //      yaw = -0.5/1.5 + 0.45*(-0.5) = -0.5583333, port=-0.5583333, stbd=+0.5583333
        for (vy_drift, exp_beam_yaw) in [(1.0_f32, -1.0_f32), (0.4, -0.558_333_3)] {
            let boat_fs_beam = mix_safe_envelope(
                VehicleDomain::SurfaceBoat,
                &SafeEnvelope::companion_autonomous(SafeAutonomousDemand::HoldPosition),
                BodyFeedback {
                    vel_ned_m_s: [0.0, vy_drift, 0.0],
                    ..BodyFeedback::level_at_rest()
                },
            );
            assert!((boat_fs_beam.wrench.yaw_or_steer_norm - exp_beam_yaw).abs() <= 1.0e-5);
            assert!((boat_fs_beam.actuators[0] - exp_beam_yaw).abs() <= 1.0e-5);
            assert!((boat_fs_beam.actuators[1] + exp_beam_yaw).abs() <= 1.0e-5);
        }

        // Exact dyadic `surge_f64 == -0.062_5` (`-0.25 / 4.0 = -1/16`) vs `-0.065` boundary on `trim_sign`:
        let b_at_thresh = mix_safe_envelope(
            VehicleDomain::SurfaceBoat,
            &armed_auto(-0.25, 0.0, 0.0, 0.0),
            BodyFeedback {
                vel_ned_m_s: [-0.25, 0.2, 0.0],
                ..BodyFeedback::level_at_rest()
            },
        );
        let b_below_thresh = mix_safe_envelope(
            VehicleDomain::SurfaceBoat,
            &armed_auto(-0.26, 0.0, 0.0, 0.0),
            BodyFeedback {
                vel_ned_m_s: [-0.26, 0.2, 0.0],
                ..BodyFeedback::level_at_rest()
            },
        );
        assert!(b_at_thresh.wrench.yaw_or_steer_norm < -0.2);
        assert!(b_below_thresh.wrench.yaw_or_steer_norm > 0.2);

        // Hand-derived SurfaceBoat trim-gate table at `fb_3d`:
        // - |yaw_rate_rad_s| <= 2^-10 enables `course_trim_yr`
        // - |yaw_rate_rad_s| == 0.001 > 2^-10 disables `course_trim_yr`
        let boat_trim_table = [
            // (vx, vy, yaw_rate, exp_surge, exp_yaw, exp_port, exp_stbd)
            (
                0.0_f32, 0.0_f32, 0.0_f32, 0.0_f32, -1.0_f32, -1.0_f32, 1.0_f32,
            ),
            (-0.02, 0.0, 0.000_976_562_5, 0.0, -1.0, -1.0, 1.0),
            (
                1.5,
                -0.8,
                -0.000_976_562_5,
                0.347_382_9,
                -0.430_189_3,
                -0.082_806_4,
                0.777_572_2,
            ),
            (
                1.5,
                -0.8,
                0.001,
                0.347_382_9,
                -0.187_883_3,
                0.159_499_6,
                0.535_266_2,
            ),
            (
                1.5,
                -0.8,
                -0.001,
                0.347_382_9,
                -0.190_116_7,
                0.157_266_2,
                0.537_499_6,
            ),
        ];
        for (vx_b, vy_b, yr_b, exp_sw, exp_yw, exp_port, exp_stbd) in boat_trim_table {
            let b_out = mix_safe_envelope(
                VehicleDomain::SurfaceBoat,
                &armed_auto(vx_b, vy_b, 0.0, yr_b),
                fb_3d,
            );
            assert!((b_out.wrench.throttle_or_surge_norm - exp_sw).abs() <= 1.0e-5);
            assert!((b_out.wrench.yaw_or_steer_norm - exp_yw).abs() <= 1.0e-5);
            assert!((b_out.actuators[0] - exp_port).abs() <= 1.0e-5);
            assert!((b_out.actuators[1] - exp_stbd).abs() <= 1.0e-5);
        }
    }

    // spec: sitl-physics / Multi-domain SafeEnvelope outer-loop and control-allocation mixer seed
    #[test]
    fn extreme_finite_f32_max_diagonal_projections_and_allocator_guards_never_panic_or_overflow() {
        // Direct non-finite guards on public `allocate_quad_x` and `allocate_differential_thrusters`:
        assert_eq!(allocate_quad_x(f32::NAN, 0.2, 0.1, 0.1), [0.0; 4]);
        assert_eq!(allocate_quad_x(0.5, f32::INFINITY, 0.1, 0.1), [0.0; 4]);
        assert_eq!(allocate_quad_x(0.5, 0.2, f32::NEG_INFINITY, 0.1), [0.0; 4]);
        assert_eq!(allocate_quad_x(0.5, 0.2, 0.1, f32::NAN), [0.0; 4]);
        assert_eq!(
            allocate_differential_thrusters(f32::NAN, 0.4),
            (0.0, 0.0, 0.0, 0.0)
        );
        assert_eq!(
            allocate_differential_thrusters(0.4, f32::INFINITY),
            (0.0, 0.0, 0.0, 0.0)
        );
        assert_eq!(
            allocate_differential_thrusters(f32::NEG_INFINITY, -0.4),
            (0.0, 0.0, 0.0, 0.0)
        );

        // Extreme finite `±f32::MAX` allocator inputs remain finite and bounded:
        let q_max = allocate_quad_x(f32::MAX, f32::MAX, -f32::MAX, f32::MAX);
        assert!(
            q_max
                .iter()
                .all(|v| v.is_finite() && (0.0..=1.0).contains(v))
        );
        let (p_m, s_m, sg_m, yw_m) = allocate_differential_thrusters(f32::MAX, -f32::MAX);
        for v in [p_m, s_m, sg_m, yw_m] {
            assert!(v.is_finite() && (-1.0..=1.0).contains(&v));
        }

        // Diagonal 45 deg (`FRAC_PI_4`) and 135 deg (`3*FRAC_PI_4`) headings with BOTH matching
        // (`sp == est == f32::MAX`, which overflowed `f32` to `Inf - Inf = NaN` pre-fix) and
        // opposing (`sp == f32::MAX, est == -f32::MAX`) finite extremes across all 3 domains:
        for yaw in [FRAC_PI_4, 3.0 * FRAC_PI_4, -FRAC_PI_4] {
            let q_diag = euler_to_quat_zyx(0.2, -0.15, yaw);
            for (cmd, vel_est, rates_est) in [
                (
                    armed_auto(f32::MAX, f32::MAX, f32::MAX, f32::MAX),
                    [f32::MAX, f32::MAX, f32::MAX],
                    [f32::MAX, -f32::MAX, f32::MAX],
                ),
                (
                    armed_auto(f32::MAX, f32::MAX, -f32::MAX, -f32::MAX),
                    [-f32::MAX, -f32::MAX, f32::MAX],
                    [-f32::MAX, f32::MAX, -f32::MAX],
                ),
                (
                    armed_rc(f32::MAX, -f32::MAX, f32::MAX, f32::MAX),
                    [f32::MAX, -f32::MAX, 0.0],
                    [f32::MAX, f32::MAX, -f32::MAX],
                ),
            ] {
                let fb = BodyFeedback {
                    quat_wxyz: q_diag,
                    body_rates_rad_s: rates_est,
                    vel_ned_m_s: vel_est,
                };
                for domain in [
                    VehicleDomain::Quadcopter,
                    VehicleDomain::Rover,
                    VehicleDomain::SurfaceBoat,
                ] {
                    let out = mix_safe_envelope(domain, &cmd, fb);
                    assert!(out.armed);
                    assert!(out.wrench.throttle_or_surge_norm.is_finite());
                    assert!(out.wrench.roll_torque_norm.is_finite());
                    assert!(out.wrench.pitch_torque_norm.is_finite());
                    assert!(out.wrench.yaw_or_steer_norm.is_finite());
                    for &ch in &out.actuators {
                        assert!(ch.is_finite() && (-1.0..=1.0).contains(&ch));
                    }
                }
            }
        }

        // Exact matching `f32::MAX` diagonal velocity on `SurfaceBoat` with zero yaw rate (`yaw = 45 deg`):
        // `(vx_sp - vx_est) == 0` and `(vy_sp - vy_est) == 0` -> `v_lat_err == 0`!
        let fb_match = BodyFeedback {
            quat_wxyz: euler_to_quat_zyx(0.0, 0.0, FRAC_PI_4),
            body_rates_rad_s: [0.0; 3],
            vel_ned_m_s: [f32::MAX, f32::MAX, 0.0],
        };
        let boat_match = mix_safe_envelope(
            VehicleDomain::SurfaceBoat,
            &armed_auto(f32::MAX, f32::MAX, 0.0, 0.0),
            fb_match,
        );
        assert!(boat_match.armed);
        assert_eq!(boat_match.wrench.yaw_or_steer_norm, 0.0);
        assert_eq!(boat_match.wrench.throttle_or_surge_norm, -1.0);
    }

    // spec: sitl-physics / Rover velocity mixer breaks >=90-degree standstill deadlock with bounded forward turn-in creep
    #[test]
    fn rover_turn_in_creep_floor_threshold_shallow_turns_opposing_yaw_and_zero_creep_invariants() {
        use crate::mux::{AutonomousAction, MuxCommand, MuxOutput};
        use core::f32::consts::PI;

        let rest = BodyFeedback::level_at_rest();

        // 1. Both sides of the `0.5 m/s` projection floor (facing North, `v_fwd_proj = vx`):
        //    - Below floor (`vx = 0.49, vy = 2.0`): lifted to `0.5` -> `thr = 0.5/6 + 0.45*0.5 = 0.3083333`
        //    - At floor (`vx = 0.50, vy = 2.0`): `0.5` -> `thr = 0.3083333`
        //    - Above floor (`vx = 0.60, vy = 2.0`): keeps projection `0.60` -> `thr = 0.6/6 + 0.45*0.6 = 0.37`
        let below = mix_safe_envelope(VehicleDomain::Rover, &armed_auto(0.49, 2.0, 0.0, 0.0), rest);
        let at = mix_safe_envelope(VehicleDomain::Rover, &armed_auto(0.50, 2.0, 0.0, 0.0), rest);
        let above = mix_safe_envelope(VehicleDomain::Rover, &armed_auto(0.60, 2.0, 0.0, 0.0), rest);
        assert!((below.wrench.throttle_or_surge_norm - 0.308_333_3).abs() <= 1.0e-5);
        assert!((at.wrench.throttle_or_surge_norm - 0.308_333_3).abs() <= 1.0e-5);
        assert!((above.wrench.throttle_or_surge_norm - 0.37).abs() <= 1.0e-5);

        // 2. Low-speed shallow forward turns where `v_fwd_proj < min(course_speed, 0.5)`:
        //    - `0.4 m/s` at `60 deg` (`vx = 0.2`, `vy = 0.4*sin(60 deg) = 0.34641016`):
        //      floor is `min(0.4, 0.5) = 0.4`, raising `v_fwd_sp` from `0.2` to `0.4` -> `thr = 0.4/6 + 0.45*0.4 = 0.2466667`
        //    - `1.0 m/s` at `70 deg` (`vx = 0.34202014`, `vy = 0.93969262`):
        //      floor is `min(1.0, 0.5) = 0.5`, raising `v_fwd_sp` from `0.342` to `0.5` -> `thr = 0.3083333`
        let slow_60 = mix_safe_envelope(
            VehicleDomain::Rover,
            &armed_auto(0.2, 0.346_410_16, 0.0, 0.0),
            rest,
        );
        assert!((slow_60.wrench.throttle_or_surge_norm - 0.246_666_7).abs() <= 1.0e-5);
        assert_eq!(slow_60.wrench.yaw_or_steer_norm, 1.0);

        let med_70 = mix_safe_envelope(
            VehicleDomain::Rover,
            &armed_auto(0.342_020_14, 0.939_692_6, 0.0, 0.0),
            rest,
        );
        assert!((med_70.wrench.throttle_or_surge_norm - 0.308_333_3).abs() <= 1.0e-5);
        assert_eq!(med_70.wrench.yaw_or_steer_norm, 1.0);

        // 3. Slow rearward cap (`course_speed < 0.5 m/s` at 180 deg never exceeds `course_speed`):
        //    - `(-0.2, 0.0)`: `v_fwd_sp = 0.2` -> `thr = 0.2/6 + 0.45*0.2 = 0.1233333`, `steer = +1.0`
        //    - `(-0.4, 0.0)`: `v_fwd_sp = 0.4` -> `thr = 0.4/6 + 0.45*0.4 = 0.2466667`, `steer = +1.0`
        let rear_02 =
            mix_safe_envelope(VehicleDomain::Rover, &armed_auto(-0.2, 0.0, 0.0, 0.0), rest);
        let rear_04 =
            mix_safe_envelope(VehicleDomain::Rover, &armed_auto(-0.4, 0.0, 0.0, 0.0), rest);
        assert!((rear_02.wrench.throttle_or_surge_norm - 0.123_333_3).abs() <= 1.0e-5);
        assert_eq!(rear_02.wrench.yaw_or_steer_norm, 1.0);
        assert!((rear_04.wrench.throttle_or_surge_norm - 0.246_666_7).abs() <= 1.0e-5);
        assert_eq!(rear_04.wrench.yaw_or_steer_norm, 1.0);

        // 4. Simultaneous opposing `yaw_rate_rad_s` still adds to `course_yr`:
        //    - Due East `(0.0, 2.0)` from North (`course_yr = 2.0 * pi/2 = +pi`) with `yaw_rate = -pi`:
        //      cancels steering (`steer ≈ 0.0`) while forward floor still drives (`thr = 0.3083333`).
        //    - Due East `(0.0, 2.0)` with `yaw_rate = -4.0` (`yr_sp = pi - 4.0 = -0.85840735`):
        //      reverses steering (`steer = -0.85840735/2 + 0.35*(-0.85840735) = -0.7296463`) while driving forward.
        let cancel_yaw =
            mix_safe_envelope(VehicleDomain::Rover, &armed_auto(0.0, 2.0, 0.0, -PI), rest);
        assert!((cancel_yaw.wrench.throttle_or_surge_norm - 0.308_333_3).abs() <= 1.0e-5);
        assert!(cancel_yaw.wrench.yaw_or_steer_norm.abs() <= 1.0e-5);

        let reverse_yaw =
            mix_safe_envelope(VehicleDomain::Rover, &armed_auto(0.0, 2.0, 0.0, -4.0), rest);
        assert!((reverse_yaw.wrench.throttle_or_surge_norm - 0.308_333_3).abs() <= 1.0e-5);
        assert!((reverse_yaw.wrench.yaw_or_steer_norm - (-0.729_646_3)).abs() <= 1.0e-5);

        // 5. Moving faster than the floor brakes toward the floor target while turning:
        //    - Moving North at `1.0 m/s`, commanded South `(-2.0, 0.0)`: `thr = 0.5/6 + 0.45*(0.5 - 1.0) = -0.1416667`
        //    - Moving North at `4.0 m/s`, commanded South `(-2.0, 0.0)`: `thr = -1.0`
        let brake_1 = mix_safe_envelope(
            VehicleDomain::Rover,
            &armed_auto(-2.0, 0.0, 0.0, 0.0),
            BodyFeedback {
                vel_ned_m_s: [1.0, 0.0, 0.0],
                ..rest
            },
        );
        assert!((brake_1.wrench.throttle_or_surge_norm - (-0.141_666_7)).abs() <= 1.0e-5);
        assert_eq!(brake_1.wrench.yaw_or_steer_norm, 1.0);

        let brake_4 = mix_safe_envelope(
            VehicleDomain::Rover,
            &armed_auto(-2.0, 0.0, 0.0, 0.0),
            BodyFeedback {
                vel_ned_m_s: [4.0, 0.0, 0.0],
                ..rest
            },
        );
        assert_eq!(brake_4.wrench.throttle_or_surge_norm, -1.0);
        assert_eq!(brake_4.wrench.yaw_or_steer_norm, 1.0);

        // 6. Zero-creep invariants at rest across non-course, pre-launch, manual, and disarmed states:
        let hold = mix_safe_envelope(
            VehicleDomain::Rover,
            &SafeEnvelope::companion_autonomous(SafeAutonomousDemand::HoldPosition),
            rest,
        );
        assert_eq!(hold.wrench.throttle_or_surge_norm, 0.0);
        assert_eq!(hold.wrench.yaw_or_steer_norm, 0.0);

        let surface_brake = mix_safe_envelope(
            VehicleDomain::Rover,
            &SafeEnvelope::mcu_failsafe(FailsafeAction::SurfaceBrake),
            rest,
        );
        assert_eq!(surface_brake.wrench.throttle_or_surge_norm, 0.0);
        assert_eq!(surface_brake.wrench.yaw_or_steer_norm, 0.0);

        let sub_thresh_rear = mix_safe_envelope(
            VehicleDomain::Rover,
            &armed_auto(-0.031_25, 0.0, 0.0, 0.0),
            rest,
        );
        assert_eq!(sub_thresh_rear.wrench.throttle_or_surge_norm, 0.0);
        assert_eq!(sub_thresh_rear.wrench.yaw_or_steer_norm, 0.0);

        let yaw_only =
            mix_safe_envelope(VehicleDomain::Rover, &armed_auto(0.0, 0.0, 0.0, 0.5), rest);
        assert_eq!(yaw_only.wrench.throttle_or_surge_norm, 0.0);
        assert!(yaw_only.wrench.yaw_or_steer_norm > 0.3);

        let prelaunch_sub = MuxOutput {
            armed: true,
            has_launched: false,
            command: MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(vel_sp(
                -0.04, 0.0, 0.0, 0.0,
            ))),
        }
        .safe_envelope();
        assert_eq!(
            mix_safe_envelope(VehicleDomain::Rover, &prelaunch_sub, rest),
            DomainMixOutput::armed_idle()
        );

        let rc_steer_only =
            mix_safe_envelope(VehicleDomain::Rover, &armed_rc(1.0, 0.0, 0.0, 0.0), rest);
        assert_eq!(rc_steer_only.wrench.throttle_or_surge_norm, 0.0);
        assert_eq!(rc_steer_only.wrench.yaw_or_steer_norm, 1.0);

        let disarmed = mix_safe_envelope(
            VehicleDomain::Rover,
            &SafeEnvelope::disarmed(ControlAuthority::CompanionAutonomous),
            rest,
        );
        assert_eq!(disarmed, DomainMixOutput::disarmed());
    }

    // spec: actuator-pwm / Pre-parameter universal zero-pulse configuration and per-domain PWM rate selection
    #[test]
    fn domain_actuator_config_selects_400hz_quad_and_50hz_surface_duties() {
        let max_duties = [60_000_u32; ACTUATOR_CHANNELS];

        let quad = domain_actuator_config(VehicleDomain::Quadcopter);
        assert_eq!(quad.period_us, 2_500);
        assert_eq!(quad.pwm_hz(), 400);
        // Independent oracle: 900 us / 2_500 us * 60_000 = 21_600 ticks on Ch 1..=4, 0 on Ch 5..=9.
        assert_eq!(
            quad.disarmed_duties(&max_duties),
            [21_600, 21_600, 21_600, 21_600, 0, 0, 0, 0, 0]
        );
        assert_eq!(
            quad.map_duties(true, &[1.0; ACTUATOR_CHANNELS], &max_duties),
            [48_000, 48_000, 48_000, 48_000, 0, 0, 0, 0, 0]
        );

        for surface_domain in [VehicleDomain::Rover, VehicleDomain::SurfaceBoat] {
            let surf = domain_actuator_config(surface_domain);
            assert_eq!(surf.period_us, 20_000);
            assert_eq!(surf.pwm_hz(), 50);
            // Independent oracle: at 50 Hz (20_000 us), 1_500 us neutral = 4_500 ticks (7.5% duty),
            // NOT 36_000 ticks (60% duty at 400 Hz which overdrives 50 Hz surface servos).
            assert_eq!(
                surf.disarmed_duties(&max_duties),
                [4_500, 4_500, 0, 0, 0, 0, 0, 0, 0]
            );
            assert_eq!(
                surf.map_duties(
                    true,
                    &[-1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
                    &max_duties,
                ),
                [3_000, 6_000, 0, 0, 0, 0, 0, 0, 0]
            );
        }
    }
}
