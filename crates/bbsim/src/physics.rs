// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Deterministic fixed-timestep (`dt_us`) multi-domain rigid-body SITL dynamics (`Quadcopter`, `Rover`,
//! `SurfaceBoat` Fossen hydrodynamics + 2D water-current crab-angle drift) and `f64` WGS84
//! local-tangent ellipsoidal projection (`lat_deg_e7`, `lon_deg_e7`, `alt_mm`, `relative_alt_mm`,
//! `hdg_cdeg`).
//!
//! Fidelity limits: this is a lightweight rigid-body model, not a full 6-DOF dynamics
//! simulator. It has no inertia tensor or gyroscopic coupling (rates track commands through
//! first-order lags), no motor or servo lag, linear drag only, a flat `z == 0` ground/water
//! plane with no waves, a kinematic-bicycle rover (no pivot-in-place, no tyre force model), and
//! controllers read perfect truth state with no sensor noise, bias, or latency. Each `step` call
//! integrates at most [`MAX_TOTAL_STEP_US`]; the excess is counted in
//! [`SitlVehicle::dropped_time_us`].
//!
//! Provenance: 100% first-principles rigid-body kinematics, Thor I. Fossen (*Handbook of Marine
//! Craft Hydrodynamics and Motion Control*) 3-DOF surge/sway/yaw relative-velocity marine
//! equations, and NIMA TR8350.2 WGS84 reference ellipsoid constants. Zero GPLv3 sources.

use bbcore::{
    ACTUATOR_CHANNELS, BOAT_MAX_SURGE_M_S, BOAT_MAX_YAW_RATE_RAD_S, BodyFeedback, DomainMixOutput,
    ROVER_MAX_SPEED_M_S, ROVER_MAX_YAW_RATE_RAD_S, STANDARD_GRAVITY_M_S2, SafeEnvelope,
    mix_safe_envelope, normalize_quat, quat_to_euler_rad,
};
use bbwire::VehicleDomain;

/// WGS84 semi-major equatorial radius `a` (`m`, NIMA TR8350.2).
pub const WGS84_SEMI_MAJOR_M: f64 = 6_378_137.0;

/// WGS84 reciprocal flattening `1 / f` (NIMA TR8350.2).
pub const WGS84_INV_FLATTENING: f64 = 298.257_223_563;

/// WGS84 first eccentricity squared `e^2 = f * (2 - f)`.
pub const WGS84_ECC_SQ: f64 = (1.0 / WGS84_INV_FLATTENING) * (2.0 - (1.0 / WGS84_INV_FLATTENING));

/// Maximum single substep (`1_000 us = 1 ms`) for numerical stability.
pub const MAX_SUBSTEP_US: u64 = 1_000;

/// Maximum total simulated elapsed step (`100_000 us = 100 ms`) integrated per `step` call so
/// pathological `u64::MAX` timestamp jumps remain bounded and deterministic.
pub const MAX_TOTAL_STEP_US: u64 = 100_000;

/// Hard position bound (`±100 km` local-tangent box) preventing overflow under sustained extreme inputs.
const MAX_POS_M: f32 = 100_000.0;

/// Hard linear speed bound (`±80 m/s`) preventing runaway numerical integration.
const MAX_SPEED_M_S: f32 = 80.0;

/// Hard angular-rate bound (`±25 rad/s`) preventing quaternion integration blow-up.
const MAX_OMEGA_RAD_S: f32 = 25.0;

// shortcut: flat z == 0 ground/water plane and linear aero/Fossen damping without wave heave or rotor blade-flapping, extend if M2.2/M2.3 SITL tuning requires nonlinear drag or sea-state heave
// --- Quadcopter physical constants ---
/// Maximum collective specific thrust (`m/s^2`) at `throttle == 1.0` (`2g`, so `0.5` hovers at `1g`).
const QUAD_MAX_THRUST_ACCEL_M_S2: f32 = 2.0 * STANDARD_GRAVITY_M_S2;
const QUAD_DRAG_XY_1_S: f32 = 0.25;
const QUAD_DRAG_Z_1_S: f32 = 0.35;
const QUAD_ANGULAR_ACCEL_RP_RAD_S2: f32 = 45.0;
const QUAD_ANGULAR_ACCEL_YAW_RAD_S2: f32 = 18.0;
const QUAD_RATE_DAMP_1_S: f32 = 4.0;

// --- Rover planar physical constants ---
const ROVER_LON_DRAG_1_S: f32 = 2.0;
const ROVER_LON_GAIN_M_S2: f32 = ROVER_LON_DRAG_1_S * ROVER_MAX_SPEED_M_S;
const ROVER_LAT_TIRE_DAMP_1_S: f32 = 14.0;
const ROVER_YAW_TAU_1_S: f32 = 16.0;
/// Maximum path curvature (`1/m`) at full steering: max yaw rate at max speed (`3 m` minimum radius).
const ROVER_MAX_CURVATURE_1_M: f32 = ROVER_MAX_YAW_RATE_RAD_S / ROVER_MAX_SPEED_M_S;

// --- SurfaceBoat (USV) Fossen hydrodynamic constants ---
/// Peak twin-thruster surge acceleration (`m/s^2`) at `0.5 * (port + starboard) == 1.0`, chosen so
/// `surge_norm == 1.0` equilibrates linear surge drag (`BOAT_SURGE_DAMP_1_S = 2.0`) at `BOAT_MAX_SURGE_M_S` (`4.0 m/s`).
const BOAT_SURGE_THRUST_M_S2: f32 = 2.0 * BOAT_MAX_SURGE_M_S;
const BOAT_SURGE_DAMP_1_S: f32 = 2.0;
/// Lateral keel/hull sway hydrodynamic damping (`1/s`, Fossen `-Y_v / m`), coupling lateral hull motion strongly to water current.
const BOAT_SWAY_DAMP_1_S: f32 = 4.5;
const BOAT_YAW_THRUST_RAD_S2: f32 = 6.0 * BOAT_MAX_YAW_RATE_RAD_S;
const BOAT_YAW_DAMP_1_S: f32 = 6.0;

/// Local-tangent WGS84 reference frame origin (`NED = [0, 0, 0]`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wgs84Origin {
    /// Geodetic latitude in degrees (`[-89.9, 89.9]`).
    pub lat_deg: f64,
    /// Geodetic longitude in degrees (`[-180.0, 180.0]`).
    pub lon_deg: f64,
    /// Ellipsoidal / MSL reference altitude in meters.
    pub alt_msl_m: f64,
}

impl Default for Wgs84Origin {
    fn default() -> Self {
        // Default Austin / Central Texas test range origin (`30.2672° N, 97.7431° W, 150.0 m MSL`).
        Self {
            lat_deg: 30.267_2,
            lon_deg: -97.743_1,
            alt_msl_m: 150.0,
        }
    }
}

impl Wgs84Origin {
    /// Sanitizes an arbitrary origin into finite, valid geodetic bounds (`lat` in `[-89.9, 89.9]`,
    /// `lon` wrapped into `[-180.0, 180.0]`, `alt_msl_m` clamped to `[-10_000.0, 50_000.0]`).
    #[must_use]
    pub fn sanitized(self) -> Self {
        let lat_deg = if self.lat_deg.is_finite() {
            self.lat_deg.clamp(-89.9, 89.9)
        } else {
            0.0
        };
        let lon_deg = if self.lon_deg.is_finite() {
            wrap_lon_deg(self.lon_deg)
        } else {
            0.0
        };
        let alt_msl_m = if self.alt_msl_m.is_finite() {
            self.alt_msl_m.clamp(-10_000.0, 50_000.0)
        } else {
            0.0
        };
        Self {
            lat_deg,
            lon_deg,
            alt_msl_m,
        }
    }

    /// Computes `(M_phi_m, N_phi_m)` — the WGS84 meridional and prime-vertical radii of curvature
    /// at `self.lat_deg` in `f64`.
    #[must_use]
    pub fn radii_of_curvature_m(self) -> (f64, f64) {
        let clean = self.sanitized();
        let phi = clean.lat_deg.to_radians();
        let sin_phi = phi.sin();
        let denom_sq = 1.0 - WGS84_ECC_SQ * sin_phi * sin_phi;
        let denom = denom_sq.sqrt();
        let n_phi = WGS84_SEMI_MAJOR_M / denom;
        let m_phi = WGS84_SEMI_MAJOR_M * (1.0 - WGS84_ECC_SQ) / (denom_sq * denom);
        (m_phi, n_phi)
    }

    /// Projects local-NED `[north_m, east_m, down_m]` (`f32`) and yaw (`rad`, `0 = North`,
    /// `+pi/2 = East`) into integer MAVLink-ready [`Wgs84Pose`] coordinates using `f64`
    /// ellipsoidal curvature.
    #[must_use]
    pub fn project_ned(self, pos_ned_m: [f32; 3], yaw_rad: f32) -> Wgs84Pose {
        self.project_ned_f64(pos_ned_m.map(f64::from), yaw_rad)
    }

    /// Projects high-precision `f64` local-NED `[north_m, east_m, down_m]` and yaw (`rad`,
    /// `0 = North`, `+pi/2 = East`) into integer MAVLink-ready [`Wgs84Pose`] coordinates using
    /// `f64` ellipsoidal curvature.
    #[must_use]
    pub fn project_ned_f64(self, pos_ned_m: [f64; 3], yaw_rad: f32) -> Wgs84Pose {
        let clean = self.sanitized();
        let (m_phi, n_phi) = clean.radii_of_curvature_m();
        let cos_phi0 = clean.lat_deg.to_radians().cos();

        let north_m = if pos_ned_m[0].is_finite() {
            pos_ned_m[0]
        } else {
            0.0
        };
        let east_m = if pos_ned_m[1].is_finite() {
            pos_ned_m[1]
        } else {
            0.0
        };
        let down_m = if pos_ned_m[2].is_finite() {
            pos_ned_m[2]
        } else {
            0.0
        };

        let dlat_deg = (north_m / (m_phi + clean.alt_msl_m)).to_degrees();
        let dlon_deg = (east_m / ((n_phi + clean.alt_msl_m) * cos_phi0)).to_degrees();

        let lat_deg = (clean.lat_deg + dlat_deg).clamp(-90.0, 90.0);
        let lon_deg = wrap_lon_deg(clean.lon_deg + dlon_deg);
        let rel_alt_m = -down_m;
        let alt_msl_m = clean.alt_msl_m + rel_alt_m;

        Wgs84Pose {
            lat_deg_e7: round_clamped_i32(lat_deg * 1.0e7),
            lon_deg_e7: round_clamped_i32(lon_deg * 1.0e7),
            alt_mm: round_clamped_i32(alt_msl_m * 1_000.0),
            relative_alt_mm: round_clamped_i32(rel_alt_m * 1_000.0),
            hdg_cdeg: yaw_rad_to_hdg_cdeg(yaw_rad),
        }
    }

    /// Inverse local-tangent projection recovering `[north_m, east_m, down_m]` (`f64`) from a
    /// [`Wgs84Pose`].
    #[must_use]
    pub fn unproject_to_ned_f64(self, pose: Wgs84Pose) -> [f64; 3] {
        let clean = self.sanitized();
        let (m_phi, n_phi) = clean.radii_of_curvature_m();
        let cos_phi0 = clean.lat_deg.to_radians().cos();

        let lat_deg = f64::from(pose.lat_deg_e7) * 1.0e-7;
        let lon_deg = f64::from(pose.lon_deg_e7) * 1.0e-7;
        let dlat_rad = (lat_deg - clean.lat_deg).to_radians();
        let dlon_rad = wrap_lon_deg(lon_deg - clean.lon_deg).to_radians();

        let north_m = dlat_rad * (m_phi + clean.alt_msl_m);
        let east_m = dlon_rad * (n_phi + clean.alt_msl_m) * cos_phi0;
        let down_m = -f64::from(pose.relative_alt_mm) * 1.0e-3;
        [north_m, east_m, down_m]
    }
}

/// Integer geodetic pose (`1e-7 deg`, `mm`, `0.01 deg` heading) matching MAVLink `#33`
/// `GLOBAL_POSITION_INT` and `.mcap` GNSS schemas.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Wgs84Pose {
    pub lat_deg_e7: i32,
    pub lon_deg_e7: i32,
    pub alt_mm: i32,
    pub relative_alt_mm: i32,
    /// Compass heading in centidegrees (`0..36_000`, `0` = North, `9_000` = East).
    pub hdg_cdeg: u16,
}

/// Environmental & origin configuration for [`SitlVehicle`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SitlConfig {
    pub origin: Wgs84Origin,
    /// 2D horizontal water current `[v_north_m_s, v_east_m_s]` applied to
    /// [`VehicleDomain::SurfaceBoat`] hydrodynamics.
    pub current_ned_m_s: [f32; 2],
    /// 3D atmospheric wind `[v_north_m_s, v_east_m_s, v_down_m_s]` applied to
    /// [`VehicleDomain::Quadcopter`] aerodynamic drag.
    pub wind_ned_m_s: [f32; 3],
}

impl Default for SitlConfig {
    fn default() -> Self {
        Self {
            origin: Wgs84Origin::default(),
            current_ned_m_s: [0.0; 2],
            wind_ned_m_s: [0.0; 3],
        }
    }
}

/// Full 6-DOF simulated rigid-body state in local-NED and body-FRD coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehicleState {
    pub pos_ned_m: [f32; 3],
    pub vel_ned_m_s: [f32; 3],
    pub quat_wxyz: [f32; 4],
    pub body_rates_rad_s: [f32; 3],
    /// Proper specific-force accelerometer reading in body-FRD (`[0, 0, -9.80665]` at level rest).
    pub accel_body_m_s2: [f32; 3],
    /// Last applied normalized `9`-channel actuator commands.
    pub actuators: [f32; ACTUATOR_CHANNELS],
}

impl Default for VehicleState {
    fn default() -> Self {
        Self::at_origin_rest()
    }
}

impl VehicleState {
    /// Stationary, level-North (`[1, 0, 0, 0]`) initial state at local-NED origin `[0, 0, 0]`.
    #[must_use]
    pub const fn at_origin_rest() -> Self {
        Self {
            pos_ned_m: [0.0; 3],
            vel_ned_m_s: [0.0; 3],
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            body_rates_rad_s: [0.0; 3],
            accel_body_m_s2: [0.0, 0.0, -STANDARD_GRAVITY_M_S2],
            actuators: [0.0; ACTUATOR_CHANNELS],
        }
    }

    /// Returns `true` iff every pose, velocity, quaternion, rate, accel, and actuator element is finite.
    #[must_use]
    pub fn is_all_finite(&self) -> bool {
        self.pos_ned_m.iter().all(|v| v.is_finite())
            && self.vel_ned_m_s.iter().all(|v| v.is_finite())
            && self.quat_wxyz.iter().all(|v| v.is_finite())
            && self.body_rates_rad_s.iter().all(|v| v.is_finite())
            && self.accel_body_m_s2.iter().all(|v| v.is_finite())
            && self.actuators.iter().all(|v| v.is_finite())
    }

    /// Extracts body-to-NED [`BodyFeedback`] consumed by [`bbcore::mix_safe_envelope`].
    #[must_use]
    pub const fn body_feedback(&self) -> BodyFeedback {
        BodyFeedback {
            quat_wxyz: self.quat_wxyz,
            body_rates_rad_s: self.body_rates_rad_s,
            vel_ned_m_s: self.vel_ned_m_s,
        }
    }

    /// Computes true bow/nose yaw in radians (`[-pi, pi]`, `0 = North`, `+pi/2 = East`).
    #[must_use]
    pub fn yaw_rad(&self) -> f32 {
        let (_, _, yaw) = quat_to_euler_rad(self.quat_wxyz);
        yaw
    }

    /// Computes horizontal course-over-ground (`atan2(vy_east, vx_north)`) in radians when
    /// horizontal ground speed exceeds `min_speed_m_s`.
    #[must_use]
    pub fn course_over_ground_rad(&self, min_speed_m_s: f32) -> Option<f32> {
        let vx = self.vel_ned_m_s[0];
        let vy = self.vel_ned_m_s[1];
        if vx.hypot(vy) > min_speed_m_s.max(0.0) {
            Some(vy.atan2(vx))
        } else {
            None
        }
    }

    /// Computes signed crab angle `wrap_pi(course_over_ground - yaw)` in radians when horizontal
    /// ground speed exceeds `min_speed_m_s`.
    #[must_use]
    pub fn crab_angle_rad(&self, min_speed_m_s: f32) -> Option<f32> {
        self.course_over_ground_rad(min_speed_m_s)
            .map(|cog| wrap_pi(cog - self.yaw_rad()))
    }
}

/// Deterministic multi-domain 6-DOF SITL vehicle simulator coupling [`bbcore::mix_safe_envelope`]
/// with domain rigid-body / hydrodynamic equations of motion.
#[derive(Debug, Clone)]
pub struct SitlVehicle {
    domain: VehicleDomain,
    config: SitlConfig,
    state: VehicleState,
    /// High-precision `f64` local-NED position accumulator (`[north_m, east_m, down_m]`) so slow
    /// sub-millimeter `1 kHz` increments never round away at multi-kilometer offsets before
    /// updating `state.pos_ned_m` (`f32`) and [`Self::wgs84_pose`].
    pos_ned_f64: [f64; 3],
    /// Cumulative requested time beyond [`MAX_TOTAL_STEP_US`] per call that was not integrated.
    dropped_time_us: u64,
}

impl SitlVehicle {
    /// Creates a stationary, level-North vehicle of `domain` at `config.origin`.
    #[must_use]
    pub fn new(domain: VehicleDomain, config: SitlConfig) -> Self {
        Self {
            domain,
            config: sanitize_config(config),
            state: VehicleState::at_origin_rest(),
            pos_ned_f64: [0.0; 3],
            dropped_time_us: 0,
        }
    }

    /// Total requested `dt_us` discarded by the per-call [`MAX_TOTAL_STEP_US`] cap since
    /// creation (saturating), so callers can see when the simulation ran slower than wall time.
    #[must_use]
    pub const fn dropped_time_us(&self) -> u64 {
        self.dropped_time_us
    }

    #[must_use]
    pub const fn domain(&self) -> VehicleDomain {
        self.domain
    }

    #[must_use]
    pub const fn config(&self) -> &SitlConfig {
        &self.config
    }

    #[must_use]
    pub const fn state(&self) -> &VehicleState {
        &self.state
    }

    /// Returns the accumulated `f64` local-NED position `[north_m, east_m, down_m]`.
    #[must_use]
    pub const fn pos_ned_f64(&self) -> [f64; 3] {
        self.pos_ned_f64
    }

    /// Updates horizontal 2D water current `[v_north_m_s, v_east_m_s]` (sanitizing non-finite values to `0.0`).
    pub fn set_current_ned_m_s(&mut self, current_ned_m_s: [f32; 2]) {
        self.config.current_ned_m_s = [
            sanitize_env_vel(current_ned_m_s[0]),
            sanitize_env_vel(current_ned_m_s[1]),
        ];
    }

    /// Updates 3D wind `[v_north_m_s, v_east_m_s, v_down_m_s]` (sanitizing non-finite values to `0.0`).
    pub fn set_wind_ned_m_s(&mut self, wind_ned_m_s: [f32; 3]) {
        self.config.wind_ned_m_s = [
            sanitize_env_vel(wind_ned_m_s[0]),
            sanitize_env_vel(wind_ned_m_s[1]),
            sanitize_env_vel(wind_ned_m_s[2]),
        ];
    }

    /// Projects the accumulated `f64` local-NED position and [`VehicleState::yaw_rad`] into
    /// integer [`Wgs84Pose`] coordinates.
    #[must_use]
    pub fn wgs84_pose(&self) -> Wgs84Pose {
        self.config
            .origin
            .project_ned_f64(self.pos_ned_f64, self.state.yaw_rad())
    }

    /// Steps outer-loop control allocation + 6-DOF vehicle physics across `dt_us` microseconds
    /// (substepping at `<= 1_000 us` and capping pathological jumps at `100_000 us`; the excess is
    /// counted in [`Self::dropped_time_us`], not integrated).
    pub fn step(&mut self, dt_us: u64, safe: &SafeEnvelope) -> DomainMixOutput {
        const MAX_SUBSTEPS_PER_CALL: u64 = 100;
        let bounded_us = dt_us.min(MAX_TOTAL_STEP_US);
        self.dropped_time_us = self.dropped_time_us.saturating_add(dt_us - bounded_us);
        if bounded_us == 0 {
            let mix = mix_safe_envelope(self.domain, safe, self.state.body_feedback());
            self.state.actuators = mix.actuators;
            return mix;
        }

        let mut rem_us = bounded_us;
        let mut last_mix = DomainMixOutput::disarmed();
        for _ in 0..MAX_SUBSTEPS_PER_CALL {
            if rem_us == 0 {
                break;
            }
            let slice_us = rem_us.min(MAX_SUBSTEP_US);
            rem_us -= slice_us;
            last_mix = self.step_slice(slice_us, safe);
        }
        last_mix
    }

    fn step_slice(&mut self, slice_us: u64, safe: &SafeEnvelope) -> DomainMixOutput {
        let dt_s = (slice_us as f32) * 1.0e-6;
        let dt_f64 = (slice_us as f64) * 1.0e-6;
        let mix = mix_safe_envelope(self.domain, safe, self.state.body_feedback());
        self.state.actuators = mix.actuators;
        match self.domain {
            VehicleDomain::Quadcopter => self.step_quadcopter(dt_s, dt_f64, &mix),
            VehicleDomain::Rover => self.step_rover(dt_s, dt_f64, &mix),
            VehicleDomain::SurfaceBoat => self.step_surface_boat(dt_s, dt_f64, &mix),
            VehicleDomain::Biped | VehicleDomain::Quadruped => {}
        }
        mix
    }

    fn step_quadcopter(&mut self, dt_s: f32, dt_f64: f64, mix: &DomainMixOutput) {
        let m = mix.actuators;
        let avg_thr = 0.25 * (m[0] + m[1] + m[2] + m[3]);
        let roll_diff = 0.25 * ((m[2] + m[1]) - (m[0] + m[3]));
        let pitch_diff = 0.25 * ((m[0] + m[2]) - (m[1] + m[3]));
        let yaw_diff = 0.25 * ((m[0] + m[1]) - (m[2] + m[3]));

        // 1. Rotational dynamics in body-FRD (`I * omega_dot = tau - c * omega`)
        let [mut p, mut q, mut r] = self.state.body_rates_rad_s;
        if mix.armed {
            let p_dot = QUAD_ANGULAR_ACCEL_RP_RAD_S2 * roll_diff - QUAD_RATE_DAMP_1_S * p;
            let q_dot = QUAD_ANGULAR_ACCEL_RP_RAD_S2 * pitch_diff - QUAD_RATE_DAMP_1_S * q;
            let r_dot = QUAD_ANGULAR_ACCEL_YAW_RAD_S2 * yaw_diff - QUAD_RATE_DAMP_1_S * r;
            p = clamp_rate(p + p_dot * dt_s);
            q = clamp_rate(q + q_dot * dt_s);
            r = clamp_rate(r + r_dot * dt_s);
        } else {
            let decay = 1.0 - 6.0 * dt_s;
            p = clean_f32(p * decay);
            q = clean_f32(q * decay);
            r = clean_f32(r * decay);
        }
        let quat_next = integrate_quat(self.state.quat_wxyz, [p, q, r], dt_s);

        // 2. Translational dynamics in local-NED:
        //    Body thrust vector is `[0, 0, -T_specific]` along body `-Z` (upward through rotor disk).
        let thrust_spec = avg_thr * QUAD_MAX_THRUST_ACCEL_M_S2;
        let thrust_ned = rotate_body_to_ned(quat_next, [0.0, 0.0, -thrust_spec]);
        let rel_air = [
            self.state.vel_ned_m_s[0] - self.config.wind_ned_m_s[0],
            self.state.vel_ned_m_s[1] - self.config.wind_ned_m_s[1],
            self.state.vel_ned_m_s[2] - self.config.wind_ned_m_s[2],
        ];
        let acc_free = [
            thrust_ned[0] - QUAD_DRAG_XY_1_S * rel_air[0],
            thrust_ned[1] - QUAD_DRAG_XY_1_S * rel_air[1],
            STANDARD_GRAVITY_M_S2 + thrust_ned[2] - QUAD_DRAG_Z_1_S * rel_air[2],
        ];

        let v_prev = self.state.vel_ned_m_s;
        let mut vel_next = [
            clamp_speed(v_prev[0] + acc_free[0] * dt_s),
            clamp_speed(v_prev[1] + acc_free[1] * dt_s),
            clamp_speed(v_prev[2] + acc_free[2] * dt_s),
        ];
        let trial_z_f64 = clamp_pos_f64(
            self.pos_ned_f64[2] + 0.5 * (f64::from(v_prev[2]) + f64::from(vel_next[2])) * dt_f64,
        );

        // 3. Ground-contact normal & friction constraints (`z_ned <= 0.0`) applied BEFORE
        //    horizontal position integration so sub-breakaway wind never creeps `pos_ned_m` and
        //    reported `accel_body_m_s2` matches observed `(vel_next - v_prev) / dt_s`.
        let mut final_quat = quat_next;
        let mut final_rates = [p, q, r];
        let on_ground = trial_z_f64 >= 0.0 && vel_next[2] >= 0.0;
        if on_ground {
            vel_next[2] = 0.0;
            // Coulomb (`8.0 m/s^2`) + viscous ground friction arrests slide and levels disarmed airframe when below hover throttle (`0.5`):
            if avg_thr < 0.5 {
                let horiz_speed = (vel_next[0] * vel_next[0] + vel_next[1] * vel_next[1]).sqrt();
                let coulomb_dv = 8.0 * dt_s;
                if horiz_speed <= coulomb_dv {
                    vel_next[0] = 0.0;
                    vel_next[1] = 0.0;
                } else {
                    let scale = ((horiz_speed - coulomb_dv) / horiz_speed) * (1.0 - 8.0 * dt_s);
                    vel_next[0] = clean_f32(vel_next[0] * scale);
                    vel_next[1] = clean_f32(vel_next[1] * scale);
                }
                let (_, _, yaw) = quat_to_euler_rad(final_quat);
                if !mix.armed {
                    final_quat = yaw_only_quat(yaw);
                    final_rates = [0.0; 3];
                }
            }
        }

        let pos_f64 = [
            clamp_pos_f64(
                self.pos_ned_f64[0]
                    + 0.5 * (f64::from(v_prev[0]) + f64::from(vel_next[0])) * dt_f64,
            ),
            clamp_pos_f64(
                self.pos_ned_f64[1]
                    + 0.5 * (f64::from(v_prev[1]) + f64::from(vel_next[1])) * dt_f64,
            ),
            if on_ground { 0.0 } else { trial_z_f64 },
        ];

        let acc_ned = [
            clean_f32((vel_next[0] - v_prev[0]) / dt_s),
            clean_f32((vel_next[1] - v_prev[1]) / dt_s),
            clean_f32((vel_next[2] - v_prev[2]) / dt_s),
        ];

        // Proper specific force measured by a body-mounted IMU: `a_meas = R_nb^T * (a_ned - g_ned)`
        let specific_ned = [acc_ned[0], acc_ned[1], acc_ned[2] - STANDARD_GRAVITY_M_S2];
        let accel_body = rotate_ned_to_body(final_quat, specific_ned);

        self.pos_ned_f64 = pos_f64;
        self.state.pos_ned_m = pos_f64.map(|v| clean_f32(v as f32));
        self.state.vel_ned_m_s = vel_next;
        self.state.quat_wxyz = final_quat;
        self.state.body_rates_rad_s = final_rates;
        self.state.accel_body_m_s2 = accel_body;
    }

    fn step_rover(&mut self, dt_s: f32, dt_f64: f64, mix: &DomainMixOutput) {
        let yaw = self.state.yaw_rad();
        let steer_cmd = mix.actuators[0];
        let thr_cmd = mix.actuators[1];

        let (sin_y, cos_y) = yaw.sin_cos();
        let u_fwd = cos_y * self.state.vel_ned_m_s[0] + sin_y * self.state.vel_ned_m_s[1];
        let v_lat = -sin_y * self.state.vel_ned_m_s[0] + cos_y * self.state.vel_ned_m_s[1];
        let r_prev = self.state.body_rates_rad_s[2];

        // Kinematic bicycle: yaw rate tracks forward speed times commanded curvature, so a stopped
        // rover cannot yaw and reversing flips the turn direction (`0.0` when disarmed).
        let r_target = u_fwd * steer_cmd * ROVER_MAX_CURVATURE_1_M;
        let r_dot = ROVER_YAW_TAU_1_S * (r_target - r_prev);
        let r_next = clamp_rate(r_prev + r_dot * dt_s);
        let yaw_next = wrap_pi(yaw + 0.5 * (r_prev + r_next) * dt_s);
        let quat_next = yaw_only_quat(yaw_next);

        let lon_drag = if mix.armed { ROVER_LON_DRAG_1_S } else { 6.0 };
        let du_dt = ROVER_LON_GAIN_M_S2 * thr_cmd - lon_drag * u_fwd;
        let dv_dt = -ROVER_LAT_TIRE_DAMP_1_S * v_lat;
        let u_next = clamp_speed(u_fwd + du_dt * dt_s);
        let v_next = clamp_speed(v_lat + dv_dt * dt_s);

        let (sin_yn, cos_yn) = yaw_next.sin_cos();
        let vel_next = [
            clean_f32(cos_yn * u_next - sin_yn * v_next),
            clean_f32(sin_yn * u_next + cos_yn * v_next),
            0.0,
        ];
        let acc_ned = [
            (vel_next[0] - self.state.vel_ned_m_s[0]) / dt_s,
            (vel_next[1] - self.state.vel_ned_m_s[1]) / dt_s,
            0.0,
        ];
        let pos_f64 = [
            clamp_pos_f64(
                self.pos_ned_f64[0]
                    + 0.5
                        * (f64::from(self.state.vel_ned_m_s[0]) + f64::from(vel_next[0]))
                        * dt_f64,
            ),
            clamp_pos_f64(
                self.pos_ned_f64[1]
                    + 0.5
                        * (f64::from(self.state.vel_ned_m_s[1]) + f64::from(vel_next[1]))
                        * dt_f64,
            ),
            0.0,
        ];

        let specific_ned = [acc_ned[0], acc_ned[1], -STANDARD_GRAVITY_M_S2];
        let accel_body = rotate_ned_to_body(quat_next, specific_ned);

        self.pos_ned_f64 = pos_f64;
        self.state.pos_ned_m = pos_f64.map(|v| clean_f32(v as f32));
        self.state.vel_ned_m_s = vel_next;
        self.state.quat_wxyz = quat_next;
        self.state.body_rates_rad_s = [0.0, 0.0, r_next];
        self.state.accel_body_m_s2 = accel_body;
    }

    fn step_surface_boat(&mut self, dt_s: f32, dt_f64: f64, mix: &DomainMixOutput) {
        let yaw = self.state.yaw_rad();
        // Twin differential thrusters: Ch 1 = port, Ch 2 = starboard (`0.0` when disarmed)
        let port = mix.actuators[0];
        let stbd = mix.actuators[1];
        let surge_cmd = 0.5 * (port + stbd);
        let yaw_cmd = 0.5 * (port - stbd);

        // Fossen 3-DOF horizontal USV equations in water-relative velocity `nu_r = [u_r, v_r, r]^T`:
        let (sin_y, cos_y) = yaw.sin_cos();
        let rel_n = self.state.vel_ned_m_s[0] - self.config.current_ned_m_s[0];
        let rel_e = self.state.vel_ned_m_s[1] - self.config.current_ned_m_s[1];
        let u_r = cos_y * rel_n + sin_y * rel_e;
        let v_r = -sin_y * rel_n + cos_y * rel_e;
        let r_prev = self.state.body_rates_rad_s[2];

        let r_dot = BOAT_YAW_THRUST_RAD_S2 * yaw_cmd - BOAT_YAW_DAMP_1_S * r_prev;
        let r_next = clamp_rate(r_prev + r_dot * dt_s);
        let yaw_next = wrap_pi(yaw + 0.5 * (r_prev + r_next) * dt_s);
        let quat_next = yaw_only_quat(yaw_next);

        let du_r_dt = BOAT_SURGE_THRUST_M_S2 * surge_cmd + r_prev * v_r - BOAT_SURGE_DAMP_1_S * u_r;
        let dv_r_dt = -r_prev * u_r - BOAT_SWAY_DAMP_1_S * v_r;
        let u_r_next = clamp_speed(u_r + du_r_dt * dt_s);
        let v_r_next = clamp_speed(v_r + dv_r_dt * dt_s);

        let (sin_yn, cos_yn) = yaw_next.sin_cos();
        let vel_next = [
            clamp_speed(self.config.current_ned_m_s[0] + cos_yn * u_r_next - sin_yn * v_r_next),
            clamp_speed(self.config.current_ned_m_s[1] + sin_yn * u_r_next + cos_yn * v_r_next),
            0.0,
        ];
        let acc_ned = [
            (vel_next[0] - self.state.vel_ned_m_s[0]) / dt_s,
            (vel_next[1] - self.state.vel_ned_m_s[1]) / dt_s,
            0.0,
        ];
        let pos_f64 = [
            clamp_pos_f64(
                self.pos_ned_f64[0]
                    + 0.5
                        * (f64::from(self.state.vel_ned_m_s[0]) + f64::from(vel_next[0]))
                        * dt_f64,
            ),
            clamp_pos_f64(
                self.pos_ned_f64[1]
                    + 0.5
                        * (f64::from(self.state.vel_ned_m_s[1]) + f64::from(vel_next[1]))
                        * dt_f64,
            ),
            0.0,
        ];

        let specific_ned = [acc_ned[0], acc_ned[1], -STANDARD_GRAVITY_M_S2];
        let accel_body = rotate_ned_to_body(quat_next, specific_ned);

        self.pos_ned_f64 = pos_f64;
        self.state.pos_ned_m = pos_f64.map(|v| clean_f32(v as f32));
        self.state.vel_ned_m_s = vel_next;
        self.state.quat_wxyz = quat_next;
        self.state.body_rates_rad_s = [0.0, 0.0, r_next];
        self.state.accel_body_m_s2 = accel_body;
    }
}

/// Converts yaw (`rad`, `[-pi, pi]`, `0 = North`, `+pi/2 = East`) into compass centidegrees
/// `0..36_000`.
#[must_use]
pub fn yaw_rad_to_hdg_cdeg(yaw_rad: f32) -> u16 {
    if !yaw_rad.is_finite() {
        return 0;
    }
    let deg = f64::from(yaw_rad).to_degrees().rem_euclid(360.0);
    let cdeg = (deg * 100.0).round() as i64;
    (cdeg.rem_euclid(36_000)) as u16
}

#[inline]
fn wrap_lon_deg(lon_deg: f64) -> f64 {
    lon_deg - 360.0 * (lon_deg / 360.0).round_ties_even()
}

#[inline]
fn wrap_pi(angle_rad: f32) -> f32 {
    let two_pi = core::f32::consts::TAU;
    clean_f32(angle_rad - two_pi * (angle_rad / two_pi).round_ties_even())
}

#[inline]
fn round_clamped_i32(val: f64) -> i32 {
    val.round().clamp(f64::from(i32::MIN), f64::from(i32::MAX)) as i32
}

#[inline]
fn yaw_only_quat(yaw_rad: f32) -> [f32; 4] {
    let half = 0.5 * wrap_pi(yaw_rad);
    let (s, c) = half.sin_cos();
    normalize_quat([c, 0.0, 0.0, s])
}

#[inline]
fn integrate_quat(q: [f32; 4], omega: [f32; 3], dt_s: f32) -> [f32; 4] {
    let [qw, qx, qy, qz] = normalize_quat(q);
    let p = f64::from(omega[0]);
    let qr = f64::from(omega[1]);
    let r = f64::from(omega[2]);
    let omega_norm = (p * p + qr * qr + r * r).sqrt();
    if omega_norm == 0.0 {
        return [qw, qx, qy, qz];
    }
    // Exact SO(3) exponential map step in `f64` (`sin(x)/x` is exact without underflow for all non-zero `f32` rates):
    let half_theta = 0.5 * omega_norm * f64::from(dt_s);
    let (s, c) = half_theta.sin_cos();
    let k = s / omega_norm;
    let dqw = c as f32;
    let dqx = (p * k) as f32;
    let dqy = (qr * k) as f32;
    let dqz = (r * k) as f32;
    let nw = qw * dqw - qx * dqx - qy * dqy - qz * dqz;
    let nx = qw * dqx + qx * dqw + qy * dqz - qz * dqy;
    let ny = qw * dqy - qx * dqz + qy * dqw + qz * dqx;
    let nz = qw * dqz + qx * dqy - qy * dqx + qz * dqw;
    normalize_quat([nw, nx, ny, nz])
}

#[inline]
fn rotate_body_to_ned(q_wxyz: [f32; 4], v_body: [f32; 3]) -> [f32; 3] {
    let [w, x, y, z] = normalize_quat(q_wxyz);
    let tx = 2.0 * (y * v_body[2] - z * v_body[1]);
    let ty = 2.0 * (z * v_body[0] - x * v_body[2]);
    let tz = 2.0 * (x * v_body[1] - y * v_body[0]);
    [
        clean_f32(v_body[0] + w * tx + (y * tz - z * ty)),
        clean_f32(v_body[1] + w * ty + (z * tx - x * tz)),
        clean_f32(v_body[2] + w * tz + (x * ty - y * tx)),
    ]
}

#[inline]
fn rotate_ned_to_body(q_wxyz: [f32; 4], v_ned: [f32; 3]) -> [f32; 3] {
    let [w, x, y, z] = normalize_quat(q_wxyz);
    rotate_body_to_ned([w, -x, -y, -z], v_ned)
}

#[inline]
fn sanitize_env_vel(v: f32) -> f32 {
    if v.is_finite() {
        clean_f32(v.clamp(-30.0, 30.0))
    } else {
        0.0
    }
}

#[inline]
fn sanitize_config(cfg: SitlConfig) -> SitlConfig {
    SitlConfig {
        origin: cfg.origin.sanitized(),
        current_ned_m_s: [
            sanitize_env_vel(cfg.current_ned_m_s[0]),
            sanitize_env_vel(cfg.current_ned_m_s[1]),
        ],
        wind_ned_m_s: [
            sanitize_env_vel(cfg.wind_ned_m_s[0]),
            sanitize_env_vel(cfg.wind_ned_m_s[1]),
            sanitize_env_vel(cfg.wind_ned_m_s[2]),
        ],
    }
}

#[inline]
fn clamp_pos_f64(v: f64) -> f64 {
    v.clamp(-f64::from(MAX_POS_M), f64::from(MAX_POS_M))
}

#[inline]
fn clamp_speed(v: f32) -> f32 {
    clean_f32(v.clamp(-MAX_SPEED_M_S, MAX_SPEED_M_S))
}

#[inline]
fn clamp_rate(v: f32) -> f32 {
    clean_f32(v.clamp(-MAX_OMEGA_RAD_S, MAX_OMEGA_RAD_S))
}

#[inline]
fn clean_f32(v: f32) -> f32 {
    if v == 0.0 { 0.0 } else { v }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bbcore::{FailsafeAction, SafeAutonomousDemand, SanitizedRcSticks, VelocitySetpoint};
    use bbwire::ControlAuthority;
    use core::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI};

    fn armed_vel(vx_m_s: f32, vy_m_s: f32, vz_m_s: f32, yaw_rate_rad_s: f32) -> SafeEnvelope {
        SafeEnvelope::companion_autonomous(SafeAutonomousDemand::Velocity(VelocitySetpoint {
            vx_m_s,
            vy_m_s,
            vz_m_s,
            yaw_rate_rad_s,
        }))
    }

    fn armed_rc(roll: f32, pitch: f32, yaw: f32, throttle: f32) -> SafeEnvelope {
        SafeEnvelope::direct_crsf(SanitizedRcSticks {
            roll_norm: roll,
            pitch_norm: pitch,
            yaw_norm: yaw,
            throttle_norm: throttle,
        })
    }

    // spec: sitl-physics / Deterministic fixed-timestep 6-DOF multi-domain SITL dynamics and USV crab-angle drift
    #[test]
    fn disarmed_zero_motion_invariant_holds_across_all_three_domains() {
        for domain in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            let mut sim = SitlVehicle::new(domain, SitlConfig::default());
            let disarmed_cmd = SafeEnvelope::disarmed(ControlAuthority::DirectCrsfOverride);

            for _ in 0..2_000 {
                let mix = sim.step(1_000, &disarmed_cmd);
                assert!(!mix.armed);
            }
            assert_eq!(sim.state().pos_ned_m, [0.0, 0.0, 0.0]);
            assert_eq!(sim.state().vel_ned_m_s, [0.0, 0.0, 0.0]);
            assert_eq!(sim.state().quat_wxyz, [1.0, 0.0, 0.0, 0.0]);
            assert_eq!(sim.state().body_rates_rad_s, [0.0, 0.0, 0.0]);
            assert_eq!(
                sim.state().accel_body_m_s2,
                [0.0, 0.0, -STANDARD_GRAVITY_M_S2]
            );
        }
    }

    // spec: sitl-physics / Deterministic fixed-timestep 6-DOF multi-domain SITL dynamics and USV crab-angle drift
    #[test]
    fn quadcopter_climb_hover_forward_velocity_and_ground_clamp_match_physics_oracle() {
        let mut sim = SitlVehicle::new(VehicleDomain::Quadcopter, SitlConfig::default());

        // 1. Climb at `vz_m_s = -2.0` (upward in NED -> `z_ned` becomes negative) for 3.0 s (`3_000` ticks):
        let climb = armed_vel(0.0, 0.0, -2.0, 0.0);
        for _ in 0..3_000 {
            let _ = sim.step(1_000, &climb);
        }
        let alt_after_climb_m = -sim.state().pos_ned_m[2];
        assert!(
            alt_after_climb_m > 3.5,
            "quadcopter should climb > 3.5 m, got {alt_after_climb_m}"
        );

        // 2. Hold hover (`vx = vy = vz = 0`) for 3.0 s -> vertical speed settles near 0 and altitude remains stable:
        let hover = armed_vel(0.0, 0.0, 0.0, 0.0);
        for _ in 0..3_000 {
            let _ = sim.step(1_000, &hover);
        }
        assert!(sim.state().vel_ned_m_s[2].abs() < 0.05);
        let hover_alt_m = -sim.state().pos_ned_m[2];
        assert!(hover_alt_m > 3.5);
        // At steady hover, specific force along body Z equals `-g` (`±0.05 m/s^2`):
        assert!((sim.state().accel_body_m_s2[2] + STANDARD_GRAVITY_M_S2).abs() < 0.05);

        // 3. Command forward North velocity (`vx_m_s = +3.0 m/s`, `vz = 0.0`) for 5.0 s:
        //    Quad pitches nose down (`pitch < 0`), accelerates North toward `3.0 m/s`, and tilt-compensated
        //    collective thrust holds altitude without plummeting!
        let fwd = armed_vel(3.0, 0.0, 0.0, 0.0);
        for _ in 0..5_000 {
            let _ = sim.step(1_000, &fwd);
        }
        let (_, pitch_rad, _) = quat_to_euler_rad(sim.state().quat_wxyz);
        assert!(
            pitch_rad < -0.01,
            "nose must pitch down slightly against drag at +3 m/s: {pitch_rad}"
        );
        assert!(
            (sim.state().vel_ned_m_s[0] - 3.0).abs() < 0.35,
            "vx should converge near 3.0 m/s, got {}",
            sim.state().vel_ned_m_s[0]
        );
        assert!(
            (-sim.state().pos_ned_m[2] - hover_alt_m).abs() < 0.6,
            "tilt compensation should hold altitude near {hover_alt_m}, got {}",
            -sim.state().pos_ned_m[2]
        );

        // 4. Armed `McuFailsafe` (`FailsafeAction::LevelDescent`) from altitude levels roll/pitch/yaw-rate
        //    and descends smoothly at sub-hover thrust (`< 0.50`) until landing cleanly at `z == 0.0`:
        let level_descent = SafeEnvelope::mcu_failsafe(FailsafeAction::LevelDescent);
        let alt_before_descent_m = -sim.state().pos_ned_m[2];
        assert!(alt_before_descent_m > 2.0);
        for step in 0..8_000 {
            let mix = sim.step(1_000, &level_descent);
            assert!(
                sim.state().pos_ned_m[2] <= 0.0,
                "quadcopter must never tunnel below ground z=0 during LevelDescent: {}",
                sim.state().pos_ned_m[2]
            );
            if step == 500 {
                let (r_rad, p_rad, _) = quat_to_euler_rad(sim.state().quat_wxyz);
                assert!(r_rad.abs() < 0.05 && p_rad.abs() < 0.05);
                assert!(mix.actuators[0] > 0.30 && mix.actuators[0] < 0.46);
            }
        }
        assert_eq!(sim.state().pos_ned_m[2], 0.0);
        assert_eq!(sim.state().vel_ned_m_s[2], 0.0);

        // 5. Climb again, then disarm in midair -> falls under gravity and clamps cleanly onto ground `z == 0.0`:
        for _ in 0..1_500 {
            let _ = sim.step(1_000, &climb);
        }
        assert!(-sim.state().pos_ned_m[2] > 1.0);
        let disarmed = SafeEnvelope::disarmed(ControlAuthority::McuFailsafe);
        for _ in 0..5_000 {
            let _ = sim.step(1_000, &disarmed);
            assert!(
                sim.state().pos_ned_m[2] <= 0.0,
                "quadcopter must never tunnel below ground z=0: {}",
                sim.state().pos_ned_m[2]
            );
        }
        assert_eq!(sim.state().pos_ned_m[2], 0.0);
        assert_eq!(sim.state().vel_ned_m_s, [0.0; 3]);

        // 5. Disarmed quadcopter on ground in sub-breakaway horizontal wind (`[4.0, -3.0, 0.0] m/s`,
        //    aerodynamic drag `1.25 m/s^2 < 8.0 m/s^2` Coulomb friction) remains at exact rest with
        //    zero position creep and exact `[0, 0, -g]` body specific force:
        let mut windy_rest = SitlVehicle::new(
            VehicleDomain::Quadcopter,
            SitlConfig {
                origin: Wgs84Origin::default(),
                current_ned_m_s: [0.0; 2],
                wind_ned_m_s: [4.0, -3.0, 0.0],
            },
        );
        for _ in 0..1_000 {
            let _ = windy_rest.step(1_000, &disarmed);
        }
        assert_eq!(windy_rest.state().pos_ned_m, [0.0, 0.0, 0.0]);
        assert_eq!(windy_rest.state().vel_ned_m_s, [0.0, 0.0, 0.0]);
        assert_eq!(
            windy_rest.state().accel_body_m_s2,
            [0.0, 0.0, -STANDARD_GRAVITY_M_S2]
        );
    }

    // spec: sitl-physics / Deterministic fixed-timestep 6-DOF multi-domain SITL dynamics and USV crab-angle drift
    #[test]
    fn rover_planar_circular_turn_matches_kinematic_radius_oracle() {
        // Independent circular-motion oracle:
        // Steady planar speed `v` and constant yaw rate `omega` trace a circle of radius `R = v / omega`.
        // Using manual RC (`DirectCrsfOverride` with `pitch = 0.5 -> v_ss = 3.0 m/s`, `steer = 0.5`),
        // the kinematic bicycle gives `omega_ss = v * steer * (2.0 rad/s / 6.0 m/s) = 3.0 * 0.5 / 3.0
        // = 0.5 rad/s`, steady-state radius `R = 3.0 / 0.5 = 6.0 m`, and centripetal body-Y specific
        // force `a_y_body ≈ v * omega = +1.5 m/s^2`.
        let mut sim = SitlVehicle::new(VehicleDomain::Rover, SitlConfig::default());
        let rc_circle = armed_rc(0.5, 0.5, 0.0, 0.0);

        // Let speed & yaw rate settle for 4.0 s (`4_000` ticks):
        for _ in 0..4_000 {
            let _ = sim.step(1_000, &rc_circle);
            assert_eq!(sim.state().pos_ned_m[2], 0.0);
            assert_eq!(sim.state().vel_ned_m_s[2], 0.0);
        }

        let vx = sim.state().vel_ned_m_s[0];
        let vy = sim.state().vel_ned_m_s[1];
        let speed = (vx * vx + vy * vy).sqrt();
        let omega = sim.state().body_rates_rad_s[2];
        assert!((speed - 3.0).abs() < 0.08, "expected ~3.0 m/s, got {speed}");
        assert!(
            (omega - 0.5).abs() < 0.02,
            "expected ~0.5 rad/s, got {omega}"
        );

        // Sample 3 points separated by 1.0 s along the steady-state arc and compute circumcircle radius:
        let p1 = [sim.state().pos_ned_m[0], sim.state().pos_ned_m[1]];
        for _ in 0..1_000 {
            let _ = sim.step(1_000, &rc_circle);
        }
        let p2 = [sim.state().pos_ned_m[0], sim.state().pos_ned_m[1]];
        for _ in 0..1_000 {
            let _ = sim.step(1_000, &rc_circle);
        }
        let p3 = [sim.state().pos_ned_m[0], sim.state().pos_ned_m[1]];

        let radius_m = circumradius_2d(p1, p2, p3);
        let expected_r = speed / omega;
        assert!(
            (radius_m - expected_r).abs() < 0.12,
            "circumradius {radius_m} m diverged from kinematic v/omega {expected_r} m"
        );
        assert!(
            (radius_m - 6.0).abs() < 0.3,
            "expected ~6.0 m radius, got {radius_m}"
        );
        // Centripetal acceleration in body +Y (`v * omega ≈ +1.5 m/s^2`):
        assert!((sim.state().accel_body_m_s2[1] - speed * omega).abs() < 0.25);

        // North-facing rover (`yaw == 0`) commanded a North-East NED velocity (`vx = vy = 1.5`,
        // course 45 deg) steers right while pulling away and settles onto the course.
        let mut ne_rover = SitlVehicle::new(VehicleDomain::Rover, SitlConfig::default());
        let ne_vel = armed_vel(1.5, 1.5, 0.0, 0.0);
        let first_mix = ne_rover.step(1_000, &ne_vel);
        assert!(
            first_mix.actuators[0] > 0.9,
            "North-facing rover commanded North-East must steer right immediately, got {}",
            first_mix.actuators[0]
        );
        assert!(first_mix.actuators[1] > 0.0, "it must also pull away");
        for _ in 1..3_000 {
            let _ = ne_rover.step(1_000, &ne_vel);
        }
        assert!(
            ne_rover.state().vel_ned_m_s[1] > 1.0 && ne_rover.state().pos_ned_m[1] > 0.5,
            "expected Eastward progress after 3.0 s, got vel {:?} pos {:?}",
            ne_rover.state().vel_ned_m_s,
            ne_rover.state().pos_ned_m
        );
        assert!((ne_rover.state().yaw_rad() - FRAC_PI_4).abs() < 0.1);
    }

    // spec: sitl-physics / Rover yaw rate is curvature-limited by forward speed
    #[test]
    fn rover_steering_at_standstill_does_not_yaw_and_reverse_flips_turn() {
        // Full right steering with zero drive from rest: the wheels turn but nothing rolls, so a
        // kinematic bicycle has zero yaw rate. A pivoting model would reach 2.0 rad/s here.
        let mut parked = SitlVehicle::new(VehicleDomain::Rover, SitlConfig::default());
        let steer_only = armed_rc(1.0, 0.0, 0.0, 0.0);
        for _ in 0..2_000 {
            let mix = parked.step(1_000, &steer_only);
            assert_eq!(mix.actuators[0], 1.0, "steering must actually be commanded");
            assert_eq!(mix.actuators[1], 0.0);
        }
        assert_eq!(parked.state().body_rates_rad_s, [0.0; 3]);
        assert_eq!(parked.state().yaw_rad(), 0.0);
        assert_eq!(parked.state().pos_ned_m, [0.0; 3]);

        // Reversing at `drive = -0.5` (`v_ss = -3.0 m/s`) with `steer = +0.5` turns the other way:
        // `omega = -3.0 * 0.5 / 3.0 = -0.5 rad/s` by the same hand derivation as the forward turn.
        let mut reversing = SitlVehicle::new(VehicleDomain::Rover, SitlConfig::default());
        let back_right = armed_rc(0.5, -0.5, 0.0, 0.0);
        for _ in 0..4_000 {
            let _ = reversing.step(1_000, &back_right);
        }
        let omega = reversing.state().body_rates_rad_s[2];
        assert!(
            (omega + 0.5).abs() < 0.02,
            "expected ~-0.5 rad/s, got {omega}"
        );
    }

    // spec: sitl-physics / Rover velocity mixer breaks >=90-degree standstill deadlock with bounded forward turn-in creep
    #[test]
    fn rover_deadlock_recovery_from_rest_reaches_90_135_and_180_deg_courses() {
        // Independent physical oracle:
        // On a kinematic bicycle (`R_min = 3.0 m`), a stopped North-facing rover given a zero-yaw
        // NED velocity command at attainable speed (90 deg East, 135 deg SE, 180 deg South, or a
        // slow 0.3 m/s 180 deg South command) must break standstill by driving forward at no more
        // than `min(course_speed, 0.5 m/s)` while forward projection is below that floor, then
        // accelerate once aligned and settle onto the commanded NED velocity and course heading.
        let cases: [(&str, f32, f32, usize); 4] = [
            ("90 deg East", 0.0, 2.0, 10_000),
            ("135 deg South-East", -1.5, 1.5, 15_000),
            ("180 deg South", -2.0, 0.0, 20_000),
            ("180 deg slow South", -0.3, 0.0, 50_000),
        ];

        for (label, vx_sp, vy_sp, ticks) in cases {
            let mut sim = SitlVehicle::new(VehicleDomain::Rover, SitlConfig::default());
            let cmd = armed_vel(vx_sp, vy_sp, 0.0, 0.0);
            let course_speed = (vx_sp * vx_sp + vy_sp * vy_sp).sqrt();
            let turn_in_bound = course_speed.min(0.5);
            let target_yaw = vy_sp.atan2(vx_sp);

            let first_mix = sim.step(1_000, &cmd);
            assert!(
                first_mix.actuators[1] > 0.0,
                "{label}: stopped rover must apply positive forward drive to break deadlock, got {}",
                first_mix.actuators[1]
            );

            let mut max_turn_in_fwd = 0.0_f32;
            let mut max_aligned_fwd = 0.0_f32;
            for _ in 1..ticks {
                let yaw = sim.state().yaw_rad();
                let (sin_y, cos_y) = yaw.sin_cos();
                let v_fwd_proj = cos_y * vx_sp + sin_y * vy_sp;
                let u_fwd = cos_y * sim.state().vel_ned_m_s[0] + sin_y * sim.state().vel_ned_m_s[1];
                if v_fwd_proj < turn_in_bound {
                    max_turn_in_fwd = max_turn_in_fwd.max(u_fwd);
                } else {
                    max_aligned_fwd = max_aligned_fwd.max(u_fwd);
                }
                let _ = sim.step(1_000, &cmd);
                assert_eq!(sim.state().pos_ned_m[2], 0.0);
                assert_eq!(sim.state().vel_ned_m_s[2], 0.0);
            }

            assert!(
                max_turn_in_fwd <= turn_in_bound + 0.05,
                "{label}: turn-in forward speed {max_turn_in_fwd} exceeded floor {turn_in_bound}"
            );
            if course_speed > 1.0 {
                assert!(
                    max_aligned_fwd > 1.5,
                    "{label}: expected acceleration above floor once aligned, got {max_aligned_fwd}"
                );
            }
            let final_vel = sim.state().vel_ned_m_s;
            assert!(
                (final_vel[0] - vx_sp).abs() < 0.08 && (final_vel[1] - vy_sp).abs() < 0.08,
                "{label}: expected NED vel ({vx_sp}, {vy_sp}), got ({}, {})",
                final_vel[0],
                final_vel[1]
            );
            let heading_err = wrap_pi(sim.state().yaw_rad() - target_yaw).abs();
            assert!(
                heading_err < 0.05,
                "{label}: expected heading {target_yaw}, got {} (err {heading_err})",
                sim.state().yaw_rad()
            );
        }

        // HoldPosition and SurfaceBrake at rest remain stationary with zero creep:
        for env in [
            SafeEnvelope::companion_autonomous(SafeAutonomousDemand::HoldPosition),
            SafeEnvelope::mcu_failsafe(FailsafeAction::SurfaceBrake),
        ] {
            let mut stopped = SitlVehicle::new(VehicleDomain::Rover, SitlConfig::default());
            for _ in 0..2_000 {
                let mix = stopped.step(1_000, &env);
                assert_eq!(mix.actuators[1], 0.0);
            }
            assert_eq!(stopped.state().pos_ned_m, [0.0; 3]);
            assert_eq!(stopped.state().vel_ned_m_s, [0.0; 3]);
        }
    }

    // spec: sitl-physics / SITL step reports time dropped beyond the per-call cap
    #[test]
    fn step_counts_time_dropped_beyond_the_per_call_cap() {
        let rc = armed_rc(0.2, 0.4, 0.0, 0.0);
        let mut sim = SitlVehicle::new(VehicleDomain::Rover, SitlConfig::default());
        for _ in 0..50 {
            let _ = sim.step(1_000, &rc);
        }
        let _ = sim.step(MAX_TOTAL_STEP_US, &rc);
        assert_eq!(sim.dropped_time_us(), 0, "in-cap steps drop nothing");

        let mut capped = sim.clone();
        let _ = sim.step(250_000, &rc);
        let _ = capped.step(100_000, &rc);
        assert_eq!(sim.dropped_time_us(), 150_000);
        assert_eq!(
            sim.state(),
            capped.state(),
            "only the first 100 ms is integrated"
        );

        let _ = sim.step(u64::MAX, &rc);
        assert_eq!(sim.dropped_time_us(), u64::MAX, "the counter saturates");
    }

    // spec: sitl-physics / Deterministic fixed-timestep 6-DOF multi-domain SITL dynamics and USV crab-angle drift
    #[test]
    fn surface_boat_exhibits_fossen_crab_angle_under_cross_current() {
        // Independent Fossen relative-velocity oracle:
        // 1. Manual RC forward surge `0.5` (`u_r_ss = 0.5 * 4.0 = 2.0 m/s` facing North `yaw == 0`)
        //    in a `+1.5 m/s` Eastward cross-current (`current_ned_m_s = [0.0, 1.5]`):
        //    - True bow heading remains North (`yaw == 0.0 rad`).
        //    - Ground velocity settles to `v_ned = [2.0, 1.5, 0.0] m/s`.
        //    - Course-over-ground is `atan2(1.5, 2.0) = 0.6435011 rad` (`36.87 deg`), so crab angle
        //      `COG - yaw` equals `+0.6435011 rad`!
        let cfg = SitlConfig {
            origin: Wgs84Origin::default(),
            current_ned_m_s: [0.0, 1.5],
            wind_ned_m_s: [0.0; 3],
        };
        let mut boat_open = SitlVehicle::new(VehicleDomain::SurfaceBoat, cfg);
        let rc_half_ahead = armed_rc(0.0, 0.5, 0.0, 0.0);
        for _ in 0..6_000 {
            let _ = boat_open.step(1_000, &rc_half_ahead);
            assert_eq!(boat_open.state().pos_ned_m[2], 0.0);
        }

        let yaw_open = boat_open.state().yaw_rad();
        let cog_open = boat_open
            .state()
            .course_over_ground_rad(0.1)
            .expect("moving over ground");
        let crab_open = boat_open.state().crab_angle_rad(0.1).unwrap();
        let oracle_crab = 1.5_f32.atan2(2.0);
        assert!(yaw_open.abs() <= 1.0e-4);
        assert!((boat_open.state().vel_ned_m_s[0] - 2.0).abs() < 0.02);
        assert!((boat_open.state().vel_ned_m_s[1] - 1.5).abs() < 0.02);
        assert!((cog_open - oracle_crab).abs() < 0.01);
        assert!((crab_open - oracle_crab).abs() < 0.01);

        // 2. Closed-loop `CompanionAutonomous` commanding pure North ground velocity (`vx = 2.0, vy = 0.0`)
        //    in the same `+1.5 m/s` Eastward current:
        //    Boat crabs its bow Westward (`yaw < -0.2 rad`, pointing upstream into the Eastward current)
        //    so its bow heading visibly diverges from its Northward course-over-ground!
        let mut boat_closed = SitlVehicle::new(VehicleDomain::SurfaceBoat, cfg);
        let hold_north_course = armed_vel(2.0, 0.0, 0.0, 0.0);
        for _ in 0..8_000 {
            let _ = boat_closed.step(1_000, &hold_north_course);
        }
        let yaw_closed = boat_closed.state().yaw_rad();
        let crab_closed = boat_closed.state().crab_angle_rad(0.1).unwrap();
        assert!(
            yaw_closed < -0.25,
            "bow must crab Westward (< -0.25 rad) into Eastward current, got {yaw_closed}"
        );
        assert!(
            crab_closed > 0.25,
            "crab angle (COG - bow yaw) must exceed +0.25 rad, got {crab_closed}"
        );

        // 3. Disarmed drifting boat in `[0.0, 1.5] m/s` Eastward current accelerates smoothly to current speed:
        let mut boat_drift = SitlVehicle::new(VehicleDomain::SurfaceBoat, cfg);
        let disarmed = SafeEnvelope::disarmed(ControlAuthority::McuFailsafe);
        for _ in 0..5_000 {
            let _ = boat_drift.step(1_000, &disarmed);
        }
        assert!((boat_drift.state().vel_ned_m_s[1] - 1.5).abs() < 0.02);

        // 4. Armed North-facing `SurfaceBoat` in `CompanionAutonomous` (`HoldPosition`)
        //    in a `[0.0, 1.0] m/s` pure Eastward beam current weathervanes its bow Westward into the
        //    current and actively opposes drift, whereas `McuFailsafe` (`ZeroThrust`) outputs `[0.0; 9]`
        //    and coasts passively with the current:
        let beam_cfg = SitlConfig {
            origin: Wgs84Origin::default(),
            current_ned_m_s: [0.0, 1.0],
            wind_ned_m_s: [0.0; 3],
        };
        let mut boat_hold = SitlVehicle::new(VehicleDomain::SurfaceBoat, beam_cfg);
        let mut boat_zero_fs = SitlVehicle::new(VehicleDomain::SurfaceBoat, beam_cfg);
        let mut boat_passive = SitlVehicle::new(VehicleDomain::SurfaceBoat, beam_cfg);
        let armed_hold = SafeEnvelope::companion_autonomous(SafeAutonomousDemand::HoldPosition);
        let armed_zero_fs = SafeEnvelope::mcu_failsafe(FailsafeAction::ZeroThrust);
        for _ in 0..1_000 {
            let _ = boat_hold.step(1_000, &armed_hold);
            let fs_mix = boat_zero_fs.step(1_000, &armed_zero_fs);
            assert_eq!(fs_mix.actuators, [0.0; 9]);
            let _ = boat_passive.step(1_000, &disarmed);
        }
        assert_eq!(boat_zero_fs.state(), boat_passive.state());
        assert!(
            boat_hold.state().yaw_rad() < -0.5,
            "armed HoldPosition boat must weathervane bow Westward within 1.0 s, got {}",
            boat_hold.state().yaw_rad()
        );
        assert!(
            boat_hold.state().actuators[0].abs() > 0.1
                || boat_hold.state().actuators[1].abs() > 0.1,
            "armed HoldPosition boat must command non-zero opposing thrusters at 1.0 s"
        );
        assert!(
            boat_hold.state().vel_ned_m_s[1] < boat_passive.state().vel_ned_m_s[1] - 0.15,
            "armed HoldPosition 1.0 s East drift ({}) must be markedly below passive drift ({})",
            boat_hold.state().vel_ned_m_s[1],
            boat_passive.state().vel_ned_m_s[1]
        );
        for _ in 0..3_000 {
            let _ = boat_hold.step(1_000, &armed_hold);
        }
        assert!(
            boat_hold.state().vel_ned_m_s[1].abs() < 0.35,
            "steady-state armed HoldPosition East drift ({}) must remain well below 1.0 m/s current",
            boat_hold.state().vel_ned_m_s[1]
        );
    }

    // spec: sitl-physics / WGS84 local-tangent projection and VirtualReflexNode telemetry coupling
    #[test]
    fn wgs84_ellipsoidal_projection_matches_geodetic_oracle_and_round_trips_within_1_dege7() {
        let origin = Wgs84Origin {
            lat_deg: 30.267_2,
            lon_deg: -97.743_1,
            alt_msl_m: 150.0,
        };

        // Independent NIMA TR8350.2 WGS84 oracle at 30.2672 deg N:
        let phi = 30.267_2_f64.to_radians();
        let e2 = (1.0 / 298.257_223_563) * (2.0 - 1.0 / 298.257_223_563);
        let w = (1.0 - e2 * phi.sin().powi(2)).sqrt();
        let m_oracle = 6_378_137.0 * (1.0 - e2) / w.powi(3);
        let n_oracle = 6_378_137.0 / w;
        let (m_actual, n_actual) = origin.radii_of_curvature_m();
        assert!((m_actual - m_oracle).abs() <= 1.0e-6);
        assert!((n_actual - n_oracle).abs() <= 1.0e-6);

        let offsets = [
            ([0.0_f32, 0.0, 0.0], 0.0_f32, 0_u16),
            ([1_000.0, 2_500.0, -75.5], FRAC_PI_2, 9_000),
            ([-4_800.0, -3_200.0, 12.25], -FRAC_PI_2, 27_000),
            ([5_000.0, -5_000.0, -500.0], PI, 18_000),
            ([-250.5, 4_999.75, 450.0], -0.000_01, 0),
        ];

        for (ned, yaw_rad, expected_hdg_cdeg) in offsets {
            let pose = origin.project_ned(ned, yaw_rad);
            assert_eq!(pose.hdg_cdeg, expected_hdg_cdeg);
            assert!(pose.hdg_cdeg < 36_000);

            let oracle_lat_e7 = ((origin.lat_deg
                + (f64::from(ned[0]) / (m_oracle + origin.alt_msl_m)).to_degrees())
                * 1.0e7)
                .round() as i32;
            let oracle_lon_e7 = ((origin.lon_deg
                + (f64::from(ned[1]) / ((n_oracle + origin.alt_msl_m) * phi.cos())).to_degrees())
                * 1.0e7)
                .round() as i32;
            assert!((pose.lat_deg_e7 - oracle_lat_e7).abs() <= 1);
            assert!((pose.lon_deg_e7 - oracle_lon_e7).abs() <= 1);
            assert_eq!(
                pose.relative_alt_mm,
                (-f64::from(ned[2]) * 1_000.0).round() as i32
            );
            assert_eq!(
                pose.alt_mm,
                ((origin.alt_msl_m - f64::from(ned[2])) * 1_000.0).round() as i32
            );

            // Round-trip back to NED (`<= 1.2 cm` horizontal quantization of `1e-7 deg`, `<= 1 mm` vertical):
            let recovered = origin.unproject_to_ned_f64(pose);
            assert!((recovered[0] - f64::from(ned[0])).abs() <= 0.015);
            assert!((recovered[1] - f64::from(ned[1])).abs() <= 0.015);
            assert!((recovered[2] - f64::from(ned[2])).abs() <= 0.001);
        }

        // International Date Line (`±180 deg`) wrap safety:
        let idl_origin = Wgs84Origin {
            lat_deg: 0.0,
            lon_deg: 179.999,
            alt_msl_m: 0.0,
        };
        let east_of_idl = idl_origin.project_ned([0.0, 500.0, 0.0], 0.0);
        assert!(
            east_of_idl.lon_deg_e7 < 0,
            "crossing +180 deg East must wrap to negative West longitude"
        );
    }

    // spec: sitl-physics / Deterministic fixed-timestep 6-DOF multi-domain SITL dynamics and USV crab-angle drift
    #[test]
    fn extreme_nan_inf_and_pathological_dt_inputs_preserve_unit_quaternion_and_finiteness() {
        let mut rng_state = 0xD1CE_5AF3_2026_0022_u64;
        let next_u64 = |s: &mut u64| -> u64 {
            *s = s.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = *s;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        };

        let pathological_floats = [
            0.0_f32,
            -0.0,
            1.0,
            -1.0,
            f32::MIN_POSITIVE,
            f32::MAX,
            f32::MIN,
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
        ];
        let pathological_dts = [0_u64, 1, 500, 1_000, 25_000, 500_000, u64::MAX];

        for domain in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            let mut sim = SitlVehicle::new(
                domain,
                SitlConfig {
                    origin: Wgs84Origin {
                        lat_deg: f64::NAN,
                        lon_deg: f64::INFINITY,
                        alt_msl_m: f64::NEG_INFINITY,
                    },
                    current_ned_m_s: [f32::NAN, f32::INFINITY],
                    wind_ned_m_s: [f32::MAX, f32::MIN, f32::NAN],
                },
            );

            for step_idx in 0..300 {
                let r = next_u64(&mut rng_state);
                let pick = |shift: u32| -> f32 {
                    pathological_floats[((r >> shift) as usize) % pathological_floats.len()]
                };
                let dt_us = pathological_dts[(step_idx + (r as usize)) % pathological_dts.len()];
                let auth = match (r >> 40) % 4 {
                    0 => ControlAuthority::DirectCrsfOverride,
                    1 => ControlAuthority::CompanionTeleop,
                    2 => ControlAuthority::CompanionAutonomous,
                    _ => ControlAuthority::McuFailsafe,
                };
                let env = if (r & 1) == 0 {
                    SafeEnvelope::disarmed(auth)
                } else {
                    match auth {
                        ControlAuthority::DirectCrsfOverride => {
                            SafeEnvelope::direct_crsf(SanitizedRcSticks {
                                roll_norm: pick(3),
                                pitch_norm: pick(7),
                                yaw_norm: pick(11),
                                throttle_norm: pick(15),
                            })
                        }
                        ControlAuthority::CompanionTeleop => {
                            SafeEnvelope::companion_teleop(VelocitySetpoint {
                                vx_m_s: pick(19),
                                vy_m_s: pick(23),
                                vz_m_s: pick(27),
                                yaw_rate_rad_s: pick(31),
                            })
                        }
                        ControlAuthority::CompanionAutonomous => {
                            if ((r >> 44) & 1) == 0 {
                                SafeEnvelope::companion_autonomous(
                                    SafeAutonomousDemand::HoldPosition,
                                )
                            } else {
                                SafeEnvelope::companion_autonomous(SafeAutonomousDemand::Velocity(
                                    VelocitySetpoint {
                                        vx_m_s: pick(19),
                                        vy_m_s: pick(23),
                                        vz_m_s: pick(27),
                                        yaw_rate_rad_s: pick(31),
                                    },
                                ))
                            }
                        }
                        ControlAuthority::McuFailsafe => {
                            let action = [
                                FailsafeAction::Disarm,
                                FailsafeAction::LevelDescent,
                                FailsafeAction::SurfaceBrake,
                                FailsafeAction::ZeroThrust,
                            ][((r >> 44) as usize) % 4];
                            SafeEnvelope::mcu_failsafe(action)
                        }
                    }
                };

                sim.set_current_ned_m_s([pick(5), pick(9)]);
                sim.set_wind_ned_m_s([pick(13), pick(17), pick(21)]);
                let mix = sim.step(dt_us, &env);

                assert!(mix.actuators.iter().all(|v| v.is_finite()));
                assert!(sim.state().is_all_finite());
                let q = sim.state().quat_wxyz;
                let q_norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
                assert!(
                    (q_norm - 1.0).abs() <= 1.0e-5,
                    "quaternion norm drifted to {q_norm}"
                );
                let wgs = sim.wgs84_pose();
                assert!(wgs.hdg_cdeg < 36_000);
            }
        }
    }

    // spec: sitl-physics / WGS84 local-tangent projection and VirtualReflexNode telemetry coupling
    #[test]
    fn wgs84_sanitization_vehicle_state_accessors_and_substep_invariants_hold() {
        assert_eq!(
            Wgs84Origin {
                lat_deg: 95.0,
                lon_deg: 190.0,
                alt_msl_m: 60_000.0,
            }
            .sanitized(),
            Wgs84Origin {
                lat_deg: 89.9,
                lon_deg: -170.0,
                alt_msl_m: 50_000.0,
            }
        );
        assert_eq!(
            Wgs84Origin {
                lat_deg: -95.0,
                lon_deg: -190.0,
                alt_msl_m: -20_000.0,
            }
            .sanitized(),
            Wgs84Origin {
                lat_deg: -89.9,
                lon_deg: 170.0,
                alt_msl_m: -10_000.0,
            }
        );
        assert_eq!(
            Wgs84Origin {
                lat_deg: 0.0,
                lon_deg: 180.0,
                alt_msl_m: 0.0,
            }
            .sanitized()
            .lon_deg,
            180.0
        );
        assert_eq!(
            Wgs84Origin {
                lat_deg: 0.0,
                lon_deg: -180.0,
                alt_msl_m: 0.0,
            }
            .sanitized()
            .lon_deg,
            -180.0
        );
        assert_eq!(
            Wgs84Origin {
                lat_deg: f64::NAN,
                lon_deg: f64::INFINITY,
                alt_msl_m: f64::NEG_INFINITY,
            }
            .sanitized(),
            Wgs84Origin {
                lat_deg: 0.0,
                lon_deg: 0.0,
                alt_msl_m: 0.0,
            }
        );
        assert_eq!(yaw_rad_to_hdg_cdeg(f32::NAN), 0);
        assert_eq!(yaw_rad_to_hdg_cdeg(f32::INFINITY), 0);

        let rest = VehicleState::default();
        assert_eq!(rest, VehicleState::at_origin_rest());
        assert_eq!(rest.accel_body_m_s2, [0.0, 0.0, -STANDARD_GRAVITY_M_S2]);
        assert!(rest.is_all_finite());
        assert_eq!(rest.course_over_ground_rad(-2.0), None);
        assert_eq!(rest.crab_angle_rad(0.1), None);

        // Per-field NaN sensitivity for `VehicleState::is_all_finite`:
        let mut s = rest;
        s.pos_ned_m[1] = f32::NAN;
        assert!(!s.is_all_finite());
        let mut s = rest;
        s.vel_ned_m_s[2] = f32::NAN;
        assert!(!s.is_all_finite());
        let mut s = rest;
        s.quat_wxyz[3] = f32::NAN;
        assert!(!s.is_all_finite());
        let mut s = rest;
        s.body_rates_rad_s[0] = f32::NAN;
        assert!(!s.is_all_finite());
        let mut s = rest;
        s.accel_body_m_s2[1] = f32::NAN;
        assert!(!s.is_all_finite());
        let mut s = rest;
        s.actuators[8] = f32::NAN;
        assert!(!s.is_all_finite());

        // Exact `0.5 m/s` (`hypot(0.3, -0.4) == 0.5`) boundary on `course_over_ground_rad`:
        let mut moving = rest;
        moving.vel_ned_m_s = [0.3, -0.4, 0.0];
        assert_eq!(moving.course_over_ground_rad(0.5), None);
        assert_eq!(
            moving.course_over_ground_rad(0.499),
            Some((-0.4_f32).atan2(0.3))
        );

        // `wrap_pi` across `±pi`:
        assert!((wrap_pi(3.5) - (3.5 - core::f32::consts::TAU)).abs() <= 1.0e-6);
        assert!((wrap_pi(-3.5) - (-3.5 + core::f32::consts::TAU)).abs() <= 1.0e-6);

        // `SitlVehicle` accessors, `dt_us == 0`, `2_500 us` substep split, and `100_000 us` cap:
        let mut sim_zero = SitlVehicle::new(VehicleDomain::Quadcopter, SitlConfig::default());
        assert_eq!(sim_zero.domain(), VehicleDomain::Quadcopter);
        sim_zero.set_current_ned_m_s([-1.25, 2.5]);
        assert_eq!(sim_zero.config().current_ned_m_s, [-1.25, 2.5]);
        sim_zero.set_wind_ned_m_s([4.0, -3.0, 1.5]);
        assert_eq!(sim_zero.config().wind_ned_m_s, [4.0, -3.0, 1.5]);

        let rc = armed_rc(0.35, -0.25, 0.4, 0.75);
        let mix0 = sim_zero.step(0, &rc);
        assert!(mix0.armed);
        assert_eq!(sim_zero.state().actuators, mix0.actuators);
        assert_eq!(sim_zero.state().pos_ned_m, [0.0; 3]);

        let mut sim_combined = sim_zero.clone();
        let mut sim_split = sim_zero.clone();
        let _ = sim_combined.step(2_500, &rc);
        let _ = sim_split.step(1_000, &rc);
        let _ = sim_split.step(1_000, &rc);
        let _ = sim_split.step(500, &rc);
        assert_eq!(sim_combined.state(), sim_split.state());

        let mut sim_over = sim_zero.clone();
        let mut sim_cap = sim_zero;
        let _ = sim_over.step(250_000, &rc);
        let _ = sim_cap.step(MAX_TOTAL_STEP_US, &rc);
        assert_eq!(sim_over.state(), sim_cap.state());
    }

    // spec: sitl-physics / Deterministic fixed-timestep 6-DOF multi-domain SITL dynamics and USV crab-angle drift
    #[test]
    fn single_step_3d_kinematics_and_dynamics_match_independent_dcm_and_fossen_oracles() {
        let dt_us = 1_000_u64;
        let dt = 0.001_f64;
        let g = f64::from(STANDARD_GRAVITY_M_S2);

        // Finite-angle (`~1 rad`) SO(3) exponential-map parity check (`sin(theta/2)/omega_norm` & `cos(theta/2)`):
        let q_init_rot = normalize_quat([0.73, -0.39, 0.44, -0.35]);
        let q_rot_actual = integrate_quat(q_init_rot, [2.3, -1.7, 2.9], 0.35);
        let q_rot_oracle = exp_quat_f64(q_init_rot, [2.3, -1.7, 2.9], 0.35);
        assert_quat_close(q_rot_actual, q_rot_oracle, 1.0e-6);

        // --- 1. Quadcopter 3D airborne step (armed + 3D wind) ---
        let mut quad = SitlVehicle::new(VehicleDomain::Quadcopter, SitlConfig::default());
        quad.set_wind_ned_m_s([1.8, -1.2, 0.6]);
        let q0 = normalize_quat([0.82, 0.27, -0.33, 0.38]);
        let p0 = [12.5_f32, -7.25, -18.0];
        let v0 = [3.4_f32, -2.1, -1.3];
        let w0 = [0.9_f32, -0.7, 1.1];
        quad.state = VehicleState {
            pos_ned_m: p0,
            vel_ned_m_s: v0,
            quat_wxyz: q0,
            body_rates_rad_s: w0,
            accel_body_m_s2: [0.0; 3],
            actuators: [0.0; ACTUATOR_CHANNELS],
        };
        quad.pos_ned_f64 = p0.map(f64::from);
        let mut quad_disarmed = quad.clone();

        let rc_quad = armed_rc(0.35, -0.22, 0.41, 0.68);
        let mix_q = quad.step(dt_us, &rc_quad);
        let m = mix_q.actuators.map(f64::from);
        let avg_thr = 0.25 * (m[0] + m[1] + m[2] + m[3]);
        let roll_diff = 0.25 * ((m[2] + m[1]) - (m[0] + m[3]));
        let pitch_diff = 0.25 * ((m[0] + m[2]) - (m[1] + m[3]));
        let yaw_diff = 0.25 * ((m[0] + m[1]) - (m[2] + m[3]));
        let w1 = [
            f64::from(w0[0]) + (45.0 * roll_diff - 4.0 * f64::from(w0[0])) * dt,
            f64::from(w0[1]) + (45.0 * pitch_diff - 4.0 * f64::from(w0[1])) * dt,
            f64::from(w0[2]) + (18.0 * yaw_diff - 4.0 * f64::from(w0[2])) * dt,
        ];
        let q1 = exp_quat_f64(q0, w1, dt);
        let thrust_ned = dcm_body_to_ned_f64(q1, [0.0, 0.0, -avg_thr * 2.0 * g]);
        let acc_q = [
            thrust_ned[0] - 0.25 * (f64::from(v0[0]) - 1.8),
            thrust_ned[1] - 0.25 * (f64::from(v0[1]) - (-1.2)),
            g + thrust_ned[2] - 0.35 * (f64::from(v0[2]) - 0.6),
        ];
        let v1_q = [
            f64::from(v0[0]) + acc_q[0] * dt,
            f64::from(v0[1]) + acc_q[1] * dt,
            f64::from(v0[2]) + acc_q[2] * dt,
        ];
        let p1_q = [
            f64::from(p0[0]) + 0.5 * (f64::from(v0[0]) + v1_q[0]) * dt,
            f64::from(p0[1]) + 0.5 * (f64::from(v0[1]) + v1_q[1]) * dt,
            f64::from(p0[2]) + 0.5 * (f64::from(v0[2]) + v1_q[2]) * dt,
        ];
        let spec_body_q = dcm_ned_to_body_f64(q1, [acc_q[0], acc_q[1], acc_q[2] - g]);

        assert_vec3_close(quad.state().body_rates_rad_s, w1, 1.0e-5);
        assert_quat_close(quad.state().quat_wxyz, q1, 1.0e-5);
        assert_vec3_close(quad.state().vel_ned_m_s, v1_q, 1.0e-5);
        assert_vec3_close(quad.state().pos_ned_m, p1_q, 1.0e-5);
        assert_vec3_close(quad.state().accel_body_m_s2, spec_body_q, 1.0e-4);

        // --- 2. Quadcopter 3D airborne step (disarmed rate decay) ---
        let disarmed_env = SafeEnvelope::disarmed(ControlAuthority::McuFailsafe);
        let _ = quad_disarmed.step(dt_us, &disarmed_env);
        let decay = 1.0 - 6.0 * dt;
        let w1_dis = [
            f64::from(w0[0]) * decay,
            f64::from(w0[1]) * decay,
            f64::from(w0[2]) * decay,
        ];
        assert_vec3_close(quad_disarmed.state().body_rates_rad_s, w1_dis, 1.0e-6);

        // --- 3. Quadcopter ground-contact friction & armed/disarmed leveling ---
        // (a) Armed below hover (`throttle = 0.15 -> avg_thr < 0.5`): friction scales horizontal velocity, tilted quat stays tilted
        let q_gentle = normalize_quat([0.99, 0.08, -0.06, 0.09]);
        let mut quad_slide_armed =
            SitlVehicle::new(VehicleDomain::Quadcopter, SitlConfig::default());
        quad_slide_armed.state = VehicleState {
            pos_ned_m: [1.0, -2.0, 0.0],
            vel_ned_m_s: [0.6, -0.8, 0.2],
            quat_wxyz: q_gentle,
            body_rates_rad_s: [0.4, -0.3, 0.5],
            accel_body_m_s2: [0.0; 3],
            actuators: [0.0; ACTUATOR_CHANNELS],
        };
        quad_slide_armed.pos_ned_f64 = [1.0, -2.0, 0.0];
        let mut quad_slide_disarmed = quad_slide_armed.clone();
        let mix_slide = quad_slide_armed.step(dt_us, &armed_rc(0.0, 0.0, 0.0, 0.15));
        assert_eq!(quad_slide_armed.state().pos_ned_m[2], 0.0);
        assert_eq!(quad_slide_armed.state().vel_ned_m_s[2], 0.0);
        let ms = mix_slide.actuators.map(f64::from);
        let avg_s = 0.25 * (ms[0] + ms[1] + ms[2] + ms[3]);
        assert!(avg_s < 0.5, "expected avg_s < 0.5, got {avg_s}");
        let rd_s = 0.25 * ((ms[2] + ms[1]) - (ms[0] + ms[3]));
        let pd_s = 0.25 * ((ms[0] + ms[2]) - (ms[1] + ms[3]));
        let yd_s = 0.25 * ((ms[0] + ms[1]) - (ms[2] + ms[3]));
        let w_slide = [
            0.4 + (45.0 * rd_s - 4.0 * 0.4) * dt,
            -0.3 + (45.0 * pd_s - 4.0 * (-0.3)) * dt,
            0.5 + (18.0 * yd_s - 4.0 * 0.5) * dt,
        ];
        let q_slide = exp_quat_f64(q_gentle, w_slide, dt);
        let t_slide = dcm_body_to_ned_f64(q_slide, [0.0, 0.0, -avg_s * 2.0 * g]);
        let vx_pre = 0.6 + (t_slide[0] - 0.25 * 0.6) * dt;
        let vy_pre = -0.8 + (t_slide[1] - 0.25 * (-0.8)) * dt;
        let h_spd = vx_pre.hypot(vy_pre);
        let scale = ((h_spd - 8.0 * dt) / h_spd) * (1.0 - 8.0 * dt);
        let vx_slide = vx_pre * scale;
        let vy_slide = vy_pre * scale;
        assert_vec3_close(
            quad_slide_armed.state().vel_ned_m_s,
            [vx_slide, vy_slide, 0.0],
            1.0e-5,
        );
        assert_vec3_close(
            quad_slide_armed.state().pos_ned_m,
            [
                1.0 + 0.5 * (0.6 + vx_slide) * dt,
                -2.0 + 0.5 * (-0.8 + vy_slide) * dt,
                0.0,
            ],
            1.0e-6,
        );
        let acc_slide = [(vx_slide - 0.6) / dt, (vy_slide - (-0.8)) / dt, -0.2 / dt];
        let spec_slide =
            dcm_ned_to_body_f64(q_slide, [acc_slide[0], acc_slide[1], acc_slide[2] - g]);
        assert_vec3_close(quad_slide_armed.state().accel_body_m_s2, spec_slide, 1.0e-2);
        assert_quat_close(quad_slide_armed.state().quat_wxyz, q_slide, 1.0e-5);
        assert!(quad_slide_armed.state().body_rates_rad_s[0].abs() > 0.3);

        // (b) Disarmed on ground: levels roll/pitch to `yaw_only_quat(yaw)` and zeroes `body_rates`:
        let _ = quad_slide_disarmed.step(dt_us, &disarmed_env);
        let (roll_dis, pitch_dis, _) = quat_to_euler_rad(quad_slide_disarmed.state().quat_wxyz);
        assert!(roll_dis.abs() <= 1.0e-6 && pitch_dis.abs() <= 1.0e-6);
        assert_eq!(quad_slide_disarmed.state().body_rates_rad_s, [0.0; 3]);

        // (c) Armed AT exact hover (`avg_thr == 0.5`): `avg_thr < 0.5` is false, so no ground friction arrest!
        let mut quad_hover_slide =
            SitlVehicle::new(VehicleDomain::Quadcopter, SitlConfig::default());
        quad_hover_slide.state.vel_ned_m_s = [0.6, -0.8, 0.2];
        let _ = quad_hover_slide.step(dt_us, &armed_rc(0.0, 0.0, 0.0, 0.5));
        assert_vec3_close(
            quad_hover_slide.state().vel_ned_m_s,
            [0.6 * (1.0 - 0.25 * dt), -0.8 * (1.0 - 0.25 * dt), 0.0],
            1.0e-6,
        );

        // --- 4. Rover planar step (armed + disarmed coast-down) ---
        let mut rover = SitlVehicle::new(VehicleDomain::Rover, SitlConfig::default());
        let yaw_r0 = 0.65_f32;
        rover.state = VehicleState {
            pos_ned_m: [5.0, -3.5, 0.0],
            vel_ned_m_s: [2.4, -0.9, 0.0],
            quat_wxyz: yaw_only_quat(yaw_r0),
            body_rates_rad_s: [0.0, 0.0, -0.45],
            accel_body_m_s2: [0.0; 3],
            actuators: [0.0; ACTUATOR_CHANNELS],
        };
        rover.pos_ned_f64 = [5.0, -3.5, 0.0];
        let mut rover_dis = rover.clone();

        let _ = rover.step(dt_us, &armed_rc(-0.4, 0.65, 0.0, 0.0));
        let yr0 = f64::from(rover_dis.state().yaw_rad());
        let (sy0, cy0) = yr0.sin_cos();
        let u0 = cy0 * 2.4 + sy0 * (-0.9);
        let vl0 = -sy0 * 2.4 + cy0 * (-0.9);
        // Kinematic bicycle: yaw-rate target = forward speed * steer * max curvature, where max
        // curvature is 2.0 rad/s max yaw rate over 6.0 m/s max speed = 1/3 per metre.
        let r_target = u0 * -0.4 * (2.0 / 6.0);
        let r_next = -0.45 + 16.0 * (r_target - (-0.45)) * dt;
        let yr1 = yr0 + 0.5 * (-0.45 + r_next) * dt;
        let u1 = u0 + (2.0 * f64::from(ROVER_MAX_SPEED_M_S) * 0.65 - 2.0 * u0) * dt;
        let vl1 = vl0 + (-14.0 * vl0) * dt;
        let (sy1, cy1) = yr1.sin_cos();
        let vn_r = [cy1 * u1 - sy1 * vl1, sy1 * u1 + cy1 * vl1, 0.0];
        let pn_r = [
            5.0 + 0.5 * (2.4 + vn_r[0]) * dt,
            -3.5 + 0.5 * (-0.9 + vn_r[1]) * dt,
            0.0,
        ];
        let acc_r = [(vn_r[0] - 2.4) / dt, (vn_r[1] - (-0.9)) / dt, 0.0];
        let qr1 = yaw_only_quat(yr1 as f32);
        let ab_r = dcm_ned_to_body_f64(qr1, [acc_r[0], acc_r[1], -g]);
        assert_vec3_close(rover.state().body_rates_rad_s, [0.0, 0.0, r_next], 1.0e-5);
        assert_vec3_close(rover.state().vel_ned_m_s, vn_r, 1.0e-5);
        assert_vec3_close(rover.state().pos_ned_m, pn_r, 1.0e-5);
        assert_vec3_close(rover.state().accel_body_m_s2, ab_r, 1.0e-3);

        // Disarmed rover uses `lon_drag = 6.0` braking:
        let _ = rover_dis.step(dt_us, &disarmed_env);
        let u1_dis = u0 - 6.0 * u0 * dt;
        let yr1_dis = yr0 + 0.5 * (-0.45 + (-0.45 + 16.0 * 0.45 * dt)) * dt;
        let (syd, cyd) = yr1_dis.sin_cos();
        let vn_r_dis = [cyd * u1_dis - syd * vl1, syd * u1_dis + cyd * vl1, 0.0];
        assert_vec3_close(rover_dis.state().vel_ned_m_s, vn_r_dis, 1.0e-5);

        // --- 5. SurfaceBoat 3-DOF Fossen step + steady-state max yaw rate ---
        let mut boat = SitlVehicle::new(
            VehicleDomain::SurfaceBoat,
            SitlConfig {
                origin: Wgs84Origin::default(),
                current_ned_m_s: [-0.6, 1.25],
                wind_ned_m_s: [0.0; 3],
            },
        );
        boat.state = VehicleState {
            pos_ned_m: [-4.0, 6.5, 0.0],
            vel_ned_m_s: [2.3, -1.1, 0.0],
            quat_wxyz: yaw_only_quat(-0.55),
            body_rates_rad_s: [0.0, 0.0, 0.75],
            accel_body_m_s2: [0.0; 3],
            actuators: [0.0; ACTUATOR_CHANNELS],
        };
        boat.pos_ned_f64 = [-4.0, 6.5, 0.0];
        let yb0 = f64::from(boat.state().yaw_rad());
        let mix_b = boat.step(dt_us, &armed_rc(0.35, 0.6, 0.0, 0.0));
        let port = f64::from(mix_b.actuators[0]);
        let stbd = f64::from(mix_b.actuators[1]);
        let surge_cmd = 0.5 * (port + stbd);
        let yaw_cmd = 0.5 * (port - stbd);
        let (syb0, cyb0) = yb0.sin_cos();
        let rel_n = 2.3 - (-0.6);
        let rel_e = -1.1 - 1.25;
        let ur0 = cyb0 * rel_n + syb0 * rel_e;
        let vr0 = -syb0 * rel_n + cyb0 * rel_e;
        let rb_next = 0.75 + (6.0 * f64::from(BOAT_MAX_YAW_RATE_RAD_S) * yaw_cmd - 6.0 * 0.75) * dt;
        let yb1 = yb0 + 0.5 * (0.75 + rb_next) * dt;
        let ur1 =
            ur0 + (2.0 * f64::from(BOAT_MAX_SURGE_M_S) * surge_cmd + 0.75 * vr0 - 2.0 * ur0) * dt;
        let vr1 = vr0 + (-0.75 * ur0 - 4.5 * vr0) * dt;
        let (syb1, cyb1) = yb1.sin_cos();
        let vn_b = [
            -0.6 + cyb1 * ur1 - syb1 * vr1,
            1.25 + syb1 * ur1 + cyb1 * vr1,
            0.0,
        ];
        let pn_b = [
            -4.0 + 0.5 * (2.3 + vn_b[0]) * dt,
            6.5 + 0.5 * (-1.1 + vn_b[1]) * dt,
            0.0,
        ];
        let acc_b = [(vn_b[0] - 2.3) / dt, (vn_b[1] - (-1.1)) / dt, 0.0];
        let qb1 = yaw_only_quat(yb1 as f32);
        let ab_b = dcm_ned_to_body_f64(qb1, [acc_b[0], acc_b[1], -g]);
        assert_vec3_close(boat.state().body_rates_rad_s, [0.0, 0.0, rb_next], 1.0e-5);
        assert_vec3_close(boat.state().vel_ned_m_s, vn_b, 1.0e-5);
        assert_vec3_close(boat.state().pos_ned_m, pn_b, 1.0e-5);
        assert_vec3_close(boat.state().accel_body_m_s2, ab_b, 1.0e-3);

        // Steady-state pure differential spin equilibrates at `BOAT_MAX_YAW_RATE_RAD_S`:
        let mut boat_spin = SitlVehicle::new(VehicleDomain::SurfaceBoat, SitlConfig::default());
        let spin_rc = armed_rc(1.0, 0.0, 0.0, 0.0);
        for _ in 0..3_000 {
            let _ = boat_spin.step(1_000, &spin_rc);
        }
        assert!((boat_spin.state().body_rates_rad_s[2] - BOAT_MAX_YAW_RATE_RAD_S).abs() < 1.0e-3);
    }

    fn dcm_body_to_ned_f64(q_wxyz: [f32; 4], v: [f64; 3]) -> [f64; 3] {
        let [w, x, y, z] = normalize_quat(q_wxyz).map(f64::from);
        let r00 = 1.0 - 2.0 * (y * y + z * z);
        let r01 = 2.0 * (x * y - w * z);
        let r02 = 2.0 * (x * z + w * y);
        let r10 = 2.0 * (x * y + w * z);
        let r11 = 1.0 - 2.0 * (x * x + z * z);
        let r12 = 2.0 * (y * z - w * x);
        let r20 = 2.0 * (x * z - w * y);
        let r21 = 2.0 * (y * z + w * x);
        let r22 = 1.0 - 2.0 * (x * x + y * y);
        [
            r00 * v[0] + r01 * v[1] + r02 * v[2],
            r10 * v[0] + r11 * v[1] + r12 * v[2],
            r20 * v[0] + r21 * v[1] + r22 * v[2],
        ]
    }

    fn dcm_ned_to_body_f64(q_wxyz: [f32; 4], v: [f64; 3]) -> [f64; 3] {
        let [w, x, y, z] = normalize_quat(q_wxyz).map(f64::from);
        let r00 = 1.0 - 2.0 * (y * y + z * z);
        let r01 = 2.0 * (x * y - w * z);
        let r02 = 2.0 * (x * z + w * y);
        let r10 = 2.0 * (x * y + w * z);
        let r11 = 1.0 - 2.0 * (x * x + z * z);
        let r12 = 2.0 * (y * z - w * x);
        let r20 = 2.0 * (x * z - w * y);
        let r21 = 2.0 * (y * z + w * x);
        let r22 = 1.0 - 2.0 * (x * x + y * y);
        [
            r00 * v[0] + r10 * v[1] + r20 * v[2],
            r01 * v[0] + r11 * v[1] + r21 * v[2],
            r02 * v[0] + r12 * v[1] + r22 * v[2],
        ]
    }

    fn exp_quat_f64(q_wxyz: [f32; 4], omega: [f64; 3], dt: f64) -> [f32; 4] {
        let [qw, qx, qy, qz] = normalize_quat(q_wxyz).map(f64::from);
        let norm = (omega[0] * omega[0] + omega[1] * omega[1] + omega[2] * omega[2]).sqrt();
        let half = 0.5 * norm * dt;
        let (s, c) = half.sin_cos();
        let u = [omega[0] / norm, omega[1] / norm, omega[2] / norm];
        let dw = c;
        let dx = s * u[0];
        let dy = s * u[1];
        let dz = s * u[2];
        normalize_quat([
            (qw * dw - qx * dx - qy * dy - qz * dz) as f32,
            (qw * dx + qx * dw + qy * dz - qz * dy) as f32,
            (qw * dy - qx * dz + qy * dw + qz * dx) as f32,
            (qw * dz + qx * dy - qy * dx + qz * dw) as f32,
        ])
    }

    fn assert_vec3_close(actual: [f32; 3], expected: [f64; 3], tol: f64) {
        for i in 0..3 {
            let diff = (f64::from(actual[i]) - expected[i]).abs();
            assert!(
                diff <= tol,
                "axis {i} mismatch: actual={} expected={} diff={diff} > {tol}",
                actual[i],
                expected[i]
            );
        }
    }

    fn assert_quat_close(actual: [f32; 4], expected: [f32; 4], tol: f32) {
        let dot = actual[0] * expected[0]
            + actual[1] * expected[1]
            + actual[2] * expected[2]
            + actual[3] * expected[3];
        assert!(
            (dot.abs() - 1.0).abs() <= tol,
            "quat mismatch: actual={actual:?} expected={expected:?} dot={dot}"
        );
    }

    fn circumradius_2d(a: [f32; 2], b: [f32; 2], c: [f32; 2]) -> f32 {
        let ab = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
        let bc = ((c[0] - b[0]).powi(2) + (c[1] - b[1]).powi(2)).sqrt();
        let ca = ((a[0] - c[0]).powi(2) + (a[1] - c[1]).powi(2)).sqrt();
        let double_area = ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs();
        (ab * bc * ca) / (2.0 * double_area)
    }

    // spec: sitl-physics / Deterministic fixed-timestep 6-DOF multi-domain SITL dynamics and USV crab-angle drift
    // spec: sitl-physics / WGS84 local-tangent projection and VirtualReflexNode telemetry coupling
    #[test]
    fn slow_travel_at_kilometer_offsets_advances_ned_and_wgs84_without_f32_ulp_freeze() {
        assert_eq!(clamp_pos_f64(150_000.0), f64::from(MAX_POS_M));
        assert_eq!(clamp_pos_f64(-150_000.0), -f64::from(MAX_POS_M));
        let origin = Wgs84Origin::default();
        assert_eq!(
            origin.project_ned_f64([f64::NAN, f64::INFINITY, f64::NEG_INFINITY], 0.0),
            origin.project_ned_f64([0.0, 0.0, 0.0], 0.0)
        );

        // 1. Public-API Rover probe reproducing `~1.2 km` sprint followed by `10 s` (`10,000` ticks
        //    at `1_000 us`) of `0.05 m/s` North travel (`0.00005 m/tick < 0.5 ULP` of `f32` at `1.2 km`):
        let mut rover = SitlVehicle::new(VehicleDomain::Rover, SitlConfig::default());
        let sprint = armed_vel(6.0, 0.0, 0.0, 0.0);
        for _ in 0..2_000 {
            let _ = rover.step(100_000, &sprint);
        }
        let hold = SafeEnvelope::mcu_failsafe(FailsafeAction::SurfaceBrake);
        for _ in 0..50 {
            let _ = rover.step(100_000, &hold);
        }
        assert!(rover.state().vel_ned_m_s[0].abs() < 1.0e-4);
        let p_f32_start = rover.state().pos_ned_m[0];
        let p_f64_start = rover.pos_ned_f64()[0];
        let wgs_start = rover.wgs84_pose();
        assert!(
            p_f32_start > 1_190.0,
            "expected > 1.19 km offset, got {p_f32_start}"
        );

        let creep_rover = armed_vel(0.05, 0.0, 0.0, 0.0);
        for _ in 0..10_000 {
            let _ = rover.step(1_000, &creep_rover);
        }
        let d_f64_r = rover.pos_ned_f64()[0] - p_f64_start;
        let d_f32_r = rover.state().pos_ned_m[0] - p_f32_start;
        let d_lat_e7_r = rover.wgs84_pose().lat_deg_e7 - wgs_start.lat_deg_e7;
        assert!(
            (d_f64_r - 0.50).abs() < 0.02,
            "expected ~0.50 m f64 North advance at ~1.2 km, got {d_f64_r}"
        );
        assert!(
            (d_f32_r - 0.50).abs() < 0.02,
            "expected ~0.50 m f32 pos_ned_m North advance at ~1.2 km, got {d_f32_r}"
        );
        assert!(
            (42..=48).contains(&d_lat_e7_r),
            "expected ~45 degE7 (~0.50 m) WGS84 latitude advance, got {d_lat_e7_r}"
        );

        // 2. SurfaceBoat slow 2D diagonal creep (`[0.05, -0.05] m/s` for `4 s` = `4_000` ticks)
        //    at `[12_500 m, -14_200 m]` (`f32` `0.5 ULP == 0.000488 m`, 10x larger than `0.00005 m/tick`):
        let mut boat = SitlVehicle::new(VehicleDomain::SurfaceBoat, SitlConfig::default());
        boat.pos_ned_f64 = [12_500.0, -14_200.0, 0.0];
        boat.state.pos_ned_m = [12_500.0, -14_200.0, 0.0];
        boat.state.quat_wxyz = yaw_only_quat(-core::f32::consts::FRAC_PI_4);
        let b_wgs0 = boat.wgs84_pose();
        let creep_boat = armed_vel(0.05, -0.05, 0.0, 0.0);
        for _ in 0..4_000 {
            let _ = boat.step(1_000, &creep_boat);
        }
        assert!((boat.pos_ned_f64()[0] - 12_500.0 - 0.20).abs() < 0.03);
        assert!((boat.pos_ned_f64()[1] - (-14_200.0) - (-0.20)).abs() < 0.03);
        assert!((boat.state().pos_ned_m[0] - 12_500.0 - 0.20).abs() < 0.03);
        assert!((boat.state().pos_ned_m[1] - (-14_200.0) - (-0.20)).abs() < 0.03);
        let b_wgs1 = boat.wgs84_pose();
        assert!(b_wgs1.lat_deg_e7 >= b_wgs0.lat_deg_e7 + 15);
        assert!(b_wgs1.lon_deg_e7 <= b_wgs0.lon_deg_e7 - 15);

        // 3. Quadcopter slow 3D creep (`[0.05, -0.05, -0.05] m/s` for `4 s` = `4_000` ticks)
        //    at `[15_000 m, -15_000 m, -2_500 m]`:
        let mut quad = SitlVehicle::new(VehicleDomain::Quadcopter, SitlConfig::default());
        quad.pos_ned_f64 = [15_000.0, -15_000.0, -2_500.0];
        quad.state.pos_ned_m = [15_000.0, -15_000.0, -2_500.0];
        let q_wgs0 = quad.wgs84_pose();
        let creep_quad = armed_vel(0.05, -0.05, -0.05, 0.0);
        for _ in 0..4_000 {
            let _ = quad.step(1_000, &creep_quad);
        }
        assert!((quad.pos_ned_f64()[0] - 15_000.0 - 0.18).abs() < 0.04);
        assert!((quad.pos_ned_f64()[1] - (-15_000.0) - (-0.18)).abs() < 0.04);
        assert!((quad.pos_ned_f64()[2] - (-2_500.0) - (-0.18)).abs() < 0.04);
        assert!(quad.state().pos_ned_m[0] > 15_000.14);
        assert!(quad.state().pos_ned_m[1] < -15_000.14);
        assert!(quad.state().pos_ned_m[2] < -2_500.14);
        let q_wgs1 = quad.wgs84_pose();
        assert!(q_wgs1.lat_deg_e7 >= q_wgs0.lat_deg_e7 + 12);
        assert!(q_wgs1.lon_deg_e7 <= q_wgs0.lon_deg_e7 - 12);
        assert!(q_wgs1.relative_alt_mm >= q_wgs0.relative_alt_mm + 140);
    }
}
