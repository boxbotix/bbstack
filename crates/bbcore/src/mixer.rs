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
use crate::mux::SafeEnvelope;
use bbwire::{ControlAuthority, VehicleDomain};
#[cfg(not(test))]
use num_traits::Float;

// shortcut: memoryless proportional outer-loop velocity/attitude gains without I/D state, replace inner loops with M2.2 PX4 SO(3) + QUICKSILVER rate PIDs (#11) and M2.3 surface Pure Pursuit (#12)
/// Hover collective throttle normalization for [`VehicleDomain::Quadcopter`] (`1g` equilibrium at `0.5`).
pub const QUAD_HOVER_THROTTLE_NORM: f32 = 0.5;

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

/// Maximum reference water-relative surge speed (`m/s`) for [`VehicleDomain::SurfaceBoat`].
pub const BOAT_MAX_SURGE_M_S: f32 = 4.0;

/// Maximum reference yaw rate (`rad/s`) for [`VehicleDomain::SurfaceBoat`].
pub const BOAT_MAX_YAW_RATE_RAD_S: f32 = 1.5;

/// Surge velocity proportional gain (`surge_norm / (m/s error)`) for [`VehicleDomain::SurfaceBoat`].
pub const BOAT_SURGE_KP: f32 = 0.55;

/// Yaw-rate differential proportional gain (`yaw_norm / (rad/s error)`) for [`VehicleDomain::SurfaceBoat`].
pub const BOAT_YAW_RATE_KP: f32 = 0.45;

/// Exact dyadic `2^-20 = (1/1024)^2` minimum valid quaternion norm-squared threshold.
const QUAT_NORM_MIN_SQ: f64 = 0.000_000_953_674_316_406_25;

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

    /// Returns `true` iff every quaternion, angular-rate, and velocity component is finite and the
    /// quaternion norm squared is at least [`QUAT_NORM_MIN_SQ`].
    #[must_use]
    pub fn is_valid(&self) -> bool {
        if !self.quat_wxyz.iter().all(|v| v.is_finite())
            || !self.body_rates_rad_s.iter().all(|v| v.is_finite())
            || !self.vel_ned_m_s.iter().all(|v| v.is_finite())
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
}

/// Returns the canonical `9`-channel [`ActuatorConfig`] profile layout for `domain`:
/// - [`VehicleDomain::Quadcopter`]: `Ch 1..=4` `UnipolarMotor` (`900 us` disarmed, `1000..=2000 us`),
///   `Ch 5..=9` `ZeroOutput`.
/// - [`VehicleDomain::Rover`]: `Ch 1` (steer) & `Ch 2` (throttle) `BipolarServo` (`1500 us` neutral,
///   `1000..=2000 us`), `Ch 3..=9` `ZeroOutput`.
/// - [`VehicleDomain::SurfaceBoat`]: `Ch 1` (port thruster) & `Ch 2` (starboard thruster)
///   `BipolarServo` (`1500 us` neutral, `1000..=2000 us`), `Ch 3..=9` `ZeroOutput`.
#[must_use]
pub const fn domain_actuator_config(domain: VehicleDomain) -> ActuatorConfig {
    let mut profiles = [ChannelProfile::ZeroOutput; ACTUATOR_CHANNELS];
    match domain {
        VehicleDomain::Quadcopter => {
            let m = ChannelProfile::unipolar_motor_default();
            profiles[0] = m;
            profiles[1] = m;
            profiles[2] = m;
            profiles[3] = m;
        }
        VehicleDomain::Rover | VehicleDomain::SurfaceBoat => {
            let s = ChannelProfile::bipolar_servo_default();
            profiles[0] = s;
            profiles[1] = s;
        }
    }
    ActuatorConfig {
        period_us: DEFAULT_PERIOD_US,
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

/// Maps a sanitized [`SafeEnvelope`] and [`BodyFeedback`] onto a [`DomainMixOutput`] across
/// [`VehicleDomain::Quadcopter`], [`VehicleDomain::Rover`], and [`VehicleDomain::SurfaceBoat`].
///
/// Safety & allocation invariants:
/// - Whenever `!safe.armed`, `!safe.is_all_finite()`, or `!feedback.is_valid()`, returns
///   [`DomainMixOutput::disarmed()`] (`armed == false`, exact `0.0` wrench and `[0.0; 9]` channels).
/// - Roll/pitch (`Quadcopter`) and yaw/steering (`SurfaceBoat`) differential demands take
///   desaturation priority over collective throttle/surge so attitude/heading authority is
///   preserved at full throttle.
#[must_use]
pub fn mix_safe_envelope(
    domain: VehicleDomain,
    safe: &SafeEnvelope,
    feedback: BodyFeedback,
) -> DomainMixOutput {
    if !safe.armed || !safe.is_all_finite() || !feedback.is_valid() {
        return DomainMixOutput::disarmed();
    }

    match domain {
        VehicleDomain::Quadcopter => mix_quadcopter(safe, feedback),
        VehicleDomain::Rover => mix_rover(safe, feedback),
        VehicleDomain::SurfaceBoat => mix_surface_boat(safe, feedback),
    }
}

fn mix_quadcopter(safe: &SafeEnvelope, feedback: BodyFeedback) -> DomainMixOutput {
    let (roll_rad, pitch_rad, yaw_rad) = quat_to_euler_rad(feedback.quat_wxyz);
    let [p, q, r] = feedback.body_rates_rad_s;

    let (throttle_sp, roll_sp_rad, pitch_sp_rad, yaw_rate_sp) = match safe.authority {
        ControlAuthority::DirectCrsfOverride => (
            safe.rc_throttle_norm.clamp(0.0, 1.0),
            safe.rc_roll_norm.clamp(-1.0, 1.0) * QUAD_MAX_TILT_RAD,
            safe.rc_pitch_norm.clamp(-1.0, 1.0) * QUAD_MAX_TILT_RAD,
            safe.rc_yaw_norm.clamp(-1.0, 1.0) * QUAD_MAX_YAW_RATE_RAD_S,
        ),
        ControlAuthority::CompanionTeleop
        | ControlAuthority::CompanionAutonomous
        | ControlAuthority::McuFailsafe => {
            // Rotate NED velocity error `(v_sp - v_est)` into horizontal body-heading frame
            // `(v_fwd_err, v_right_err)` so forward velocity error commands nose-down (`-pitch`)
            // and rightward velocity error commands right-wing-down (`+roll`).
            let err_n = clamp_vel_err(safe.vx_m_s - feedback.vel_ned_m_s[0]);
            let err_e = clamp_vel_err(safe.vy_m_s - feedback.vel_ned_m_s[1]);
            let err_d = clamp_vel_err(safe.vz_m_s - feedback.vel_ned_m_s[2]);
            let (sin_y, cos_y) = yaw_rad.sin_cos();
            let err_fwd = cos_y * err_n + sin_y * err_e;
            let err_right = -sin_y * err_n + cos_y * err_e;

            let pitch_cmd =
                (-QUAD_VEL_XY_KP * err_fwd).clamp(-QUAD_MAX_TILT_RAD, QUAD_MAX_TILT_RAD);
            let roll_cmd =
                (QUAD_VEL_XY_KP * err_right).clamp(-QUAD_MAX_TILT_RAD, QUAD_MAX_TILT_RAD);
            // Positive `vz_m_s` is Down in NED -> lower thrust; negative `vz_m_s` (climb) -> higher thrust.
            // Tilt compensation boosts collective throttle by `1 / cos(tilt)` (capped at `1.4x`) to hold altitude.
            let cos_tilt = (roll_rad.cos() * pitch_rad.cos()).clamp(0.7, 1.0);
            let hover_comp = QUAD_HOVER_THROTTLE_NORM / cos_tilt;
            let thr_cmd = (hover_comp - QUAD_VEL_Z_KP * err_d).clamp(0.05, 0.95);
            let yr_cmd = safe
                .yaw_rate_rad_s
                .clamp(-QUAD_MAX_YAW_RATE_RAD_S, QUAD_MAX_YAW_RATE_RAD_S);
            (thr_cmd, roll_cmd, pitch_cmd, yr_cmd)
        }
    };

    let p_sp = QUAD_ATT_KP * (roll_sp_rad - roll_rad);
    let q_sp = QUAD_ATT_KP * (pitch_sp_rad - pitch_rad);
    let roll_torque = clean_zero((QUAD_RATE_RP_KP * (p_sp - p)).clamp(-0.5, 0.5));
    let pitch_torque = clean_zero((QUAD_RATE_RP_KP * (q_sp - q)).clamp(-0.5, 0.5));
    let yaw_torque = clean_zero((QUAD_RATE_YAW_KP * (yaw_rate_sp - r)).clamp(-0.35, 0.35));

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
    // 1. Roll/pitch differential mix (`[-1.0, 1.0]` span must fit inside `[0.0, 1.0]`, i.e., `max - min <= 1.0`).
    let mut rp = [
        -roll_torque + pitch_torque, // Ch 1: Front-Right (CCW, +yaw)
        roll_torque - pitch_torque,  // Ch 2: Back-Left   (CCW, +yaw)
        roll_torque + pitch_torque,  // Ch 3: Front-Left  (CW,  -yaw)
        -roll_torque - pitch_torque, // Ch 4: Back-Right  (CW,  -yaw)
    ];
    let rp_min = rp[0].min(rp[1]).min(rp[2]).min(rp[3]);
    let rp_max = rp[0].max(rp[1]).max(rp[2]).max(rp[3]);
    let scale = 1.0 / (rp_max - rp_min).max(1.0);
    for v in &mut rp {
        *v *= scale;
    }

    // 2. Shift collective throttle into `[-rp_min_s, 1.0 - rp_max_s]` (guaranteed subset of `[0.0, 1.0]`)
    //    so roll/pitch differential authority never clips!
    let rp_min_s = rp[0].min(rp[1]).min(rp[2]).min(rp[3]);
    let rp_max_s = rp[0].max(rp[1]).max(rp[2]).max(rp[3]);
    let thr_shifted = throttle_norm.clamp(-rp_min_s, 1.0 - rp_max_s);

    // 3. Project yaw onto the exact linear headroom interval `[yaw_min, yaw_max]` (`yaw_min <= 0 <= yaw_max`)
    //    that keeps all four motors in `[0.0, 1.0]` without clipping roll or pitch.
    let b0 = thr_shifted + rp[0];
    let b1 = thr_shifted + rp[1];
    let b2 = thr_shifted + rp[2];
    let b3 = thr_shifted + rp[3];
    let yaw_min = (-b0).max(-b1).max(b2 - 1.0).max(b3 - 1.0);
    let yaw_max = (1.0 - b0).min(1.0 - b1).min(b2).min(b3);
    let yaw_eff = yaw_torque.clamp(yaw_min, yaw_max);

    [
        clean_zero((b0 + yaw_eff).clamp(0.0, 1.0)),
        clean_zero((b1 + yaw_eff).clamp(0.0, 1.0)),
        clean_zero((b2 - yaw_eff).clamp(0.0, 1.0)),
        clean_zero((b3 - yaw_eff).clamp(0.0, 1.0)),
    ]
}

fn mix_rover(safe: &SafeEnvelope, feedback: BodyFeedback) -> DomainMixOutput {
    let (_, _, yaw_rad) = quat_to_euler_rad(feedback.quat_wxyz);
    let (sin_y, cos_y) = yaw_rad.sin_cos();
    let v_fwd_est = cos_y * feedback.vel_ned_m_s[0] + sin_y * feedback.vel_ned_m_s[1];
    let r_est = feedback.body_rates_rad_s[2];

    let (throttle_cmd, steer_cmd) = match safe.authority {
        ControlAuthority::DirectCrsfOverride => {
            // Manual RC: `rc_pitch_norm` drives bidirectional forward/reverse throttle (`[-1, 1]`)
            // when `rc_pitch_norm` is deflected, or `rc_throttle_norm` drives unipolar forward
            // cruise if pitch is centered (`0.0`). `rc_roll_norm` + `rc_yaw_norm` steer.
            let fwd = if safe.rc_pitch_norm.abs() > 1.0e-4 {
                safe.rc_pitch_norm
            } else {
                safe.rc_throttle_norm
            };
            let steer = (safe.rc_roll_norm + safe.rc_yaw_norm).clamp(-1.0, 1.0);
            (clean_zero(fwd.clamp(-1.0, 1.0)), clean_zero(steer))
        }
        ControlAuthority::CompanionTeleop
        | ControlAuthority::CompanionAutonomous
        | ControlAuthority::McuFailsafe => {
            // Project NED velocity command onto body forward axis (`vx_body_sp`), plus closed-loop
            // damping against `v_fwd_est` so `HoldPosition` (`0.0 m/s`) actively brakes motion.
            let v_fwd_sp = (cos_y * safe.vx_m_s + sin_y * safe.vy_m_s)
                .clamp(-ROVER_MAX_SPEED_M_S, ROVER_MAX_SPEED_M_S);
            let ff = v_fwd_sp / ROVER_MAX_SPEED_M_S;
            let fb = ROVER_SPEED_KP * clamp_vel_err(v_fwd_sp - v_fwd_est);
            let thr = clean_zero((ff + fb).clamp(-1.0, 1.0));

            let yr_sp = safe
                .yaw_rate_rad_s
                .clamp(-ROVER_MAX_YAW_RATE_RAD_S, ROVER_MAX_YAW_RATE_RAD_S);
            let steer_ff = yr_sp / ROVER_MAX_YAW_RATE_RAD_S;
            let steer_fb = ROVER_YAW_RATE_KP * (yr_sp - r_est);
            let steer = clean_zero((steer_ff + steer_fb).clamp(-1.0, 1.0));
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

fn mix_surface_boat(safe: &SafeEnvelope, feedback: BodyFeedback) -> DomainMixOutput {
    let (_, _, yaw_rad) = quat_to_euler_rad(feedback.quat_wxyz);
    let (sin_y, cos_y) = yaw_rad.sin_cos();
    let v_fwd_est = cos_y * feedback.vel_ned_m_s[0] + sin_y * feedback.vel_ned_m_s[1];
    let r_est = feedback.body_rates_rad_s[2];

    let (surge_raw, yaw_raw) = match safe.authority {
        ControlAuthority::DirectCrsfOverride => {
            let surge = if safe.rc_pitch_norm.abs() > 1.0e-4 {
                safe.rc_pitch_norm
            } else {
                safe.rc_throttle_norm
            };
            let yaw = safe.rc_yaw_norm + safe.rc_roll_norm;
            (surge, yaw)
        }
        ControlAuthority::CompanionTeleop
        | ControlAuthority::CompanionAutonomous
        | ControlAuthority::McuFailsafe => {
            let v_fwd_sp = (cos_y * safe.vx_m_s + sin_y * safe.vy_m_s)
                .clamp(-BOAT_MAX_SURGE_M_S, BOAT_MAX_SURGE_M_S);
            let surge =
                v_fwd_sp / BOAT_MAX_SURGE_M_S + BOAT_SURGE_KP * clamp_vel_err(v_fwd_sp - v_fwd_est);

            // When holding a pure translational course (`yaw_rate_rad_s == 0` with forward/horizontal
            // command, e.g. holding North against an East cross-current), weathervane/align the bow
            // into lateral NED velocity error so twin-thruster surge cancels drift; when an explicit
            // `yaw_rate_rad_s` is commanded, track `yaw_rate_rad_s` directly without cross-track fight.
            let v_lat_sp = -sin_y * safe.vx_m_s + cos_y * safe.vy_m_s;
            let v_lat_est = -sin_y * feedback.vel_ned_m_s[0] + cos_y * feedback.vel_ned_m_s[1];
            let has_horiz_sp = (safe.vx_m_s * safe.vx_m_s + safe.vy_m_s * safe.vy_m_s) > 1.0e-4;
            let course_trim_yr = if safe.yaw_rate_rad_s.abs() <= 1.0e-4 && has_horiz_sp {
                0.35 * clamp_vel_err(v_lat_sp - v_lat_est)
            } else {
                0.0
            };
            let yr_sp = (safe.yaw_rate_rad_s + course_trim_yr)
                .clamp(-BOAT_MAX_YAW_RATE_RAD_S, BOAT_MAX_YAW_RATE_RAD_S);
            let yaw = yr_sp / BOAT_MAX_YAW_RATE_RAD_S + BOAT_YAW_RATE_KP * (yr_sp - r_est);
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
    let yaw = clean_zero(yaw_norm.clamp(-1.0, 1.0));
    let max_surge = 1.0 - yaw.abs();
    let surge = clean_zero(surge_norm.clamp(-max_surge, max_surge));
    let port = clean_zero(surge + yaw);
    let starboard = clean_zero(surge - yaw);
    (port, starboard, surge, yaw)
}

#[inline]
fn clamp_vel_err(err: f32) -> f32 {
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
    use core::f32::consts::{FRAC_PI_2, FRAC_PI_4};

    fn armed_auto(vx_m_s: f32, vy_m_s: f32, vz_m_s: f32, yaw_rate_rad_s: f32) -> SafeEnvelope {
        SafeEnvelope {
            authority: ControlAuthority::CompanionAutonomous,
            armed: true,
            rc_roll_norm: 0.0,
            rc_pitch_norm: 0.0,
            rc_yaw_norm: 0.0,
            rc_throttle_norm: 0.0,
            vx_m_s,
            vy_m_s,
            vz_m_s,
            yaw_rate_rad_s,
        }
    }

    fn armed_rc(roll: f32, pitch: f32, yaw: f32, throttle: f32) -> SafeEnvelope {
        SafeEnvelope {
            authority: ControlAuthority::DirectCrsfOverride,
            armed: true,
            rc_roll_norm: roll,
            rc_pitch_norm: pitch,
            rc_yaw_norm: yaw,
            rc_throttle_norm: throttle,
            vx_m_s: 0.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        }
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
            let mut disarmed_env = armed_rc(0.8, -0.6, 0.4, 1.0);
            disarmed_env.armed = false;
            let out = mix_safe_envelope(domain, &disarmed_env, BodyFeedback::level_at_rest());
            assert_eq!(out, DomainMixOutput::disarmed());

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
            }

            let mut nan_env = armed_auto(f32::NAN, 0.0, 0.0, 0.0);
            assert_eq!(
                mix_safe_envelope(domain, &nan_env, BodyFeedback::level_at_rest()),
                DomainMixOutput::disarmed()
            );
            nan_env.vx_m_s = f32::INFINITY;
            assert_eq!(
                mix_safe_envelope(domain, &nan_env, BodyFeedback::level_at_rest()),
                DomainMixOutput::disarmed()
            );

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
    fn hold_position_and_failsafe_command_opposing_braking_effort_across_all_domains() {
        let hold_env = SafeEnvelope::zeroed(ControlAuthority::McuFailsafe, true);
        let moving_north = BodyFeedback {
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            body_rates_rad_s: [0.2, -0.15, 0.4],
            vel_ned_m_s: [3.0, 0.0, 1.0],
        };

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

        // 2. Full 3-axis Quadcopter outer-loop + RC override oracle check:
        let (r0, p0, y0) = (0.28_f32, -0.22_f32, 0.65_f32);
        let fb_3d = BodyFeedback {
            quat_wxyz: euler_to_quat_zyx(r0, p0, y0),
            body_rates_rad_s: [0.31, -0.27, 0.42],
            vel_ned_m_s: [1.15, -0.85, 0.45],
        };
        let cmd_3d = armed_auto(2.4, 0.9, -0.5, -0.75);
        let quad_3d = mix_safe_envelope(VehicleDomain::Quadcopter, &cmd_3d, fb_3d);

        let err_n = cmd_3d.vx_m_s - fb_3d.vel_ned_m_s[0];
        let err_e = cmd_3d.vy_m_s - fb_3d.vel_ned_m_s[1];
        let err_d = cmd_3d.vz_m_s - fb_3d.vel_ned_m_s[2];
        let err_fwd = y0.cos() * err_n + y0.sin() * err_e;
        let err_right = -y0.sin() * err_n + y0.cos() * err_e;
        let roll_sp = (QUAD_VEL_XY_KP * err_right).clamp(-QUAD_MAX_TILT_RAD, QUAD_MAX_TILT_RAD);
        let pitch_sp = (-QUAD_VEL_XY_KP * err_fwd).clamp(-QUAD_MAX_TILT_RAD, QUAD_MAX_TILT_RAD);
        let thr_sp = (QUAD_HOVER_THROTTLE_NORM / (r0.cos() * p0.cos()).clamp(0.7, 1.0)
            - QUAD_VEL_Z_KP * err_d)
            .clamp(0.05, 0.95);
        let exp_rt = (QUAD_RATE_RP_KP * (QUAD_ATT_KP * (roll_sp - r0) - fb_3d.body_rates_rad_s[0]))
            .clamp(-0.5, 0.5);
        let exp_pt = (QUAD_RATE_RP_KP
            * (QUAD_ATT_KP * (pitch_sp - p0) - fb_3d.body_rates_rad_s[1]))
            .clamp(-0.5, 0.5);
        let exp_yt = (QUAD_RATE_YAW_KP * (cmd_3d.yaw_rate_rad_s - fb_3d.body_rates_rad_s[2]))
            .clamp(-0.35, 0.35);
        assert!((quad_3d.wrench.throttle_or_surge_norm - thr_sp).abs() <= 1.0e-5);
        assert!((quad_3d.wrench.roll_torque_norm - exp_rt).abs() <= 1.0e-5);
        assert!((quad_3d.wrench.pitch_torque_norm - exp_pt).abs() <= 1.0e-5);
        assert!((quad_3d.wrench.yaw_or_steer_norm - exp_yt).abs() <= 1.0e-5);

        // Quadcopter DirectCrsfOverride (both interior fractional sticks and out-of-range negative clamps):
        let quad_rc_frac = mix_safe_envelope(
            VehicleDomain::Quadcopter,
            &armed_rc(-0.4, 0.35, -0.5, 0.62),
            fb_3d,
        );
        let exp_rc_rt = (QUAD_RATE_RP_KP
            * (QUAD_ATT_KP * (-0.4 * QUAD_MAX_TILT_RAD - r0) - fb_3d.body_rates_rad_s[0]))
            .clamp(-0.5, 0.5);
        let exp_rc_pt = (QUAD_RATE_RP_KP
            * (QUAD_ATT_KP * (0.35 * QUAD_MAX_TILT_RAD - p0) - fb_3d.body_rates_rad_s[1]))
            .clamp(-0.5, 0.5);
        let exp_rc_yt = (QUAD_RATE_YAW_KP
            * (-0.5 * QUAD_MAX_YAW_RATE_RAD_S - fb_3d.body_rates_rad_s[2]))
            .clamp(-0.35, 0.35);
        assert!((quad_rc_frac.wrench.throttle_or_surge_norm - 0.62).abs() <= 1.0e-6);
        assert!((quad_rc_frac.wrench.roll_torque_norm - exp_rc_rt).abs() <= 1.0e-5);
        assert!((quad_rc_frac.wrench.pitch_torque_norm - exp_rc_pt).abs() <= 1.0e-5);
        assert!((quad_rc_frac.wrench.yaw_or_steer_norm - exp_rc_yt).abs() <= 1.0e-5);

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

        // 3. Rover & SurfaceBoat DirectCrsfOverride deadband (`1.0e-4`) and stick clamping:
        for domain in [VehicleDomain::Rover, VehicleDomain::SurfaceBoat] {
            // Pitch at exact `1.0e-4` falls back to `rc_throttle_norm` (`0.42`)
            let at_db = mix_safe_envelope(
                domain,
                &armed_rc(0.2, 1.0e-4, 0.15, 0.42),
                BodyFeedback::level_at_rest(),
            );
            assert!((at_db.wrench.throttle_or_surge_norm - 0.42).abs() <= 1.0e-6);
            assert!((at_db.wrench.yaw_or_steer_norm - 0.35).abs() <= 1.0e-6);

            // Pitch above `1.0e-4` (`2.0e-4` and `-0.55` and `-1.8`) overrides `rc_throttle_norm`
            let above_db = mix_safe_envelope(
                domain,
                &armed_rc(-0.6, 2.0e-4, -0.7, 0.42),
                BodyFeedback::level_at_rest(),
            );
            assert!((above_db.wrench.yaw_or_steer_norm - (-1.0)).abs() <= 1.0e-6);
            if domain == VehicleDomain::Rover {
                assert!((above_db.wrench.throttle_or_surge_norm - 2.0e-4).abs() <= 1.0e-7);
            } else {
                // At full -1.0 yaw on SurfaceBoat, surge is desaturated to 0.0
                assert_eq!(above_db.wrench.throttle_or_surge_norm, 0.0);
            }

            let rev_rc = mix_safe_envelope(
                domain,
                &armed_rc(0.1, -0.55, 0.15, 0.8),
                BodyFeedback::level_at_rest(),
            );
            assert!((rev_rc.wrench.throttle_or_surge_norm - (-0.55)).abs() <= 1.0e-6);
            assert!((rev_rc.wrench.yaw_or_steer_norm - 0.25).abs() <= 1.0e-6);

            let clamp_neg_rc = mix_safe_envelope(
                domain,
                &armed_rc(0.0, -1.8, 0.0, 0.8),
                BodyFeedback::level_at_rest(),
            );
            assert!((clamp_neg_rc.wrench.throttle_or_surge_norm - (-1.0)).abs() <= 1.0e-6);
        }

        // 4. Rover & SurfaceBoat CompanionAutonomous heading/feedback oracle (both saturated and interior):
        let cmd_unsat = armed_auto(1.1, -0.4, 0.0, 0.25);
        for c in [cmd_3d, cmd_unsat] {
            let rover_3d = mix_safe_envelope(VehicleDomain::Rover, &c, fb_3d);
            let v_fwd_est = y0.cos() * fb_3d.vel_ned_m_s[0] + y0.sin() * fb_3d.vel_ned_m_s[1];
            let v_fwd_sp_r = (y0.cos() * c.vx_m_s + y0.sin() * c.vy_m_s)
                .clamp(-ROVER_MAX_SPEED_M_S, ROVER_MAX_SPEED_M_S);
            let exp_r_thr = (v_fwd_sp_r / ROVER_MAX_SPEED_M_S
                + ROVER_SPEED_KP * (v_fwd_sp_r - v_fwd_est))
                .clamp(-1.0, 1.0);
            let exp_r_str = (c.yaw_rate_rad_s / ROVER_MAX_YAW_RATE_RAD_S
                + ROVER_YAW_RATE_KP * (c.yaw_rate_rad_s - fb_3d.body_rates_rad_s[2]))
                .clamp(-1.0, 1.0);
            assert!((rover_3d.wrench.throttle_or_surge_norm - exp_r_thr).abs() <= 1.0e-5);
            assert!((rover_3d.wrench.yaw_or_steer_norm - exp_r_str).abs() <= 1.0e-5);

            // SurfaceBoat with explicit yaw_rate (`|yaw_rate_rad_s| > 1e-4` -> `course_trim_yr == 0.0`):
            let boat_3d = mix_safe_envelope(VehicleDomain::SurfaceBoat, &c, fb_3d);
            let v_fwd_sp_b = (y0.cos() * c.vx_m_s + y0.sin() * c.vy_m_s)
                .clamp(-BOAT_MAX_SURGE_M_S, BOAT_MAX_SURGE_M_S);
            let exp_b_surge_raw =
                v_fwd_sp_b / BOAT_MAX_SURGE_M_S + BOAT_SURGE_KP * (v_fwd_sp_b - v_fwd_est);
            let exp_b_yaw_raw = c.yaw_rate_rad_s / BOAT_MAX_YAW_RATE_RAD_S
                + BOAT_YAW_RATE_KP * (c.yaw_rate_rad_s - fb_3d.body_rates_rad_s[2]);
            let (_, _, exp_bs, exp_by) =
                allocate_differential_thrusters(exp_b_surge_raw, exp_b_yaw_raw);
            assert!((boat_3d.wrench.throttle_or_surge_norm - exp_bs).abs() <= 1.0e-5);
            assert!((boat_3d.wrench.yaw_or_steer_norm - exp_by).abs() <= 1.0e-5);
        }
        let v_fwd_est = y0.cos() * fb_3d.vel_ned_m_s[0] + y0.sin() * fb_3d.vel_ned_m_s[1];

        // SurfaceBoat `course_trim_yr` exact boundaries (`has_horiz_sp` at `1.0e-4` and `yaw_rate_rad_s` at `1.0e-4`):
        // - `vx^2 + vy^2 == 1.0e-4` (`(0.01, 0.0)` and `(0.0, -0.01)`) -> `has_horiz_sp == false` (`course_trim_yr == 0.0`)
        for (vx_b, vy_b) in [(0.01_f32, 0.0_f32), (0.0, -0.01)] {
            let b_at = mix_safe_envelope(
                VehicleDomain::SurfaceBoat,
                &armed_auto(vx_b, vy_b, 0.0, 0.0),
                fb_3d,
            );
            let exp_y = -BOAT_YAW_RATE_KP * fb_3d.body_rates_rad_s[2];
            assert!((b_at.wrench.yaw_or_steer_norm - exp_y).abs() <= 1.0e-5);
        }

        // - `vx^2 + vy^2 > 1.0e-4` on negative single-axis inputs (`(-0.02, 0.0)` and `(0.0, -0.02)`)
        //   and at exact `yaw_rate_rad_s == 1.0e-4` -> `course_trim_yr` active!
        for (vx_b, vy_b, yr_b) in [
            (-0.02_f32, 0.0_f32, 0.0_f32),
            (0.0, -0.02, 1.0e-4),
            (1.5, -0.8, 1.0e-4),
        ] {
            let b_on = mix_safe_envelope(
                VehicleDomain::SurfaceBoat,
                &armed_auto(vx_b, vy_b, 0.0, yr_b),
                fb_3d,
            );
            let v_lat_sp = -y0.sin() * vx_b + y0.cos() * vy_b;
            let v_lat_est = -y0.sin() * fb_3d.vel_ned_m_s[0] + y0.cos() * fb_3d.vel_ned_m_s[1];
            let trim_yr = 0.35 * (v_lat_sp - v_lat_est);
            let yr_tot = (yr_b + trim_yr).clamp(-BOAT_MAX_YAW_RATE_RAD_S, BOAT_MAX_YAW_RATE_RAD_S);
            let exp_yaw_raw = yr_tot / BOAT_MAX_YAW_RATE_RAD_S
                + BOAT_YAW_RATE_KP * (yr_tot - fb_3d.body_rates_rad_s[2]);
            let v_f_sp =
                (y0.cos() * vx_b + y0.sin() * vy_b).clamp(-BOAT_MAX_SURGE_M_S, BOAT_MAX_SURGE_M_S);
            let exp_s_raw = v_f_sp / BOAT_MAX_SURGE_M_S + BOAT_SURGE_KP * (v_f_sp - v_fwd_est);
            let (_, _, _, exp_yw) = allocate_differential_thrusters(exp_s_raw, exp_yaw_raw);
            assert!((b_on.wrench.yaw_or_steer_norm - exp_yw).abs() <= 1.0e-5);
        }

        // - `yaw_rate_rad_s == 2.0e-4 > 1.0e-4` disables `course_trim_yr`:
        let b_above_yr = mix_safe_envelope(
            VehicleDomain::SurfaceBoat,
            &armed_auto(1.5, -0.8, 0.0, 2.0e-4),
            fb_3d,
        );
        let exp_yaw_no_trim = 2.0e-4 / BOAT_MAX_YAW_RATE_RAD_S
            + BOAT_YAW_RATE_KP * (2.0e-4 - fb_3d.body_rates_rad_s[2]);
        assert!((b_above_yr.wrench.yaw_or_steer_norm - exp_yaw_no_trim).abs() <= 1.0e-5);
    }
}
