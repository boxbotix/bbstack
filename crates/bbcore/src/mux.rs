// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::param::{BootParamState, BootParamStatus, RcPolicy, decode_vehicle_domain};
use bbwire::{CompanionCommand, CompanionMode, ControlAuthority, VehicleDomain};

#[inline]
const fn is_legged_domain(domain: VehicleDomain) -> bool {
    matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped)
}

pub const CRSF_TIMEOUT_US: u64 = 150_000;
/// Maximum age (`300 ms` = `3x` standard `10 Hz` `0x14` cadence) for `CRSF` `LINK_STATISTICS`
/// before RC link readiness expires even if `0x16` channel frames continue.
pub const CRSF_LINK_STATS_TIMEOUT_US: u64 = 300_000;
pub const COMPANION_TIMEOUT_US: u64 = 200_000;
pub const TELEOP_DEADMAN_US: u64 = 300_000;
/// Maximum positive future-timestamp skew (`2_000 us` = `2 ms`) clamped to `rx_us` on inbound
/// companion commands and network-arm requests; timestamps strictly beyond `rx_us + 2_000 us`
/// are rejected rather than clamped to receive time.
const COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US: u64 = 2_000;
pub const IDLE_THROTTLE_MAX_NORM: f32 = 0.05;

/// Sustained launch-intent dwell (`500 ms`) required to latch `has_launched = true`.
pub const LAUNCH_DWELL_US: u64 = 500_000;
/// Maximum time (`10 s`) a vehicle may remain armed on the ground (`!has_launched`) before auto-disarming.
pub const GROUND_IDLE_DISARM_US: u64 = 10_000_000;
/// Maximum airborne [`FailsafeAction::LevelDescent`] duration (`30 s`) on [`VehicleDomain::Quadcopter`].
pub const QUAD_FAILSAFE_DESCENT_TIMEOUT_US: u64 = 30_000_000;
/// Maximum [`FailsafeAction::SurfaceBrake`] duration (`2 s`) on [`VehicleDomain::Rover`].
pub const ROVER_FAILSAFE_BRAKE_TIMEOUT_US: u64 = 2_000_000;
/// Maximum [`FailsafeAction::ZeroThrust`] duration (`1 s`) on [`VehicleDomain::SurfaceBoat`].
pub const BOAT_FAILSAFE_ZERO_THRUST_TIMEOUT_US: u64 = 1_000_000;
/// Minimum manual quadrotor throttle (`0.25`) counted toward [`LAUNCH_DWELL_US`].
pub const QUAD_LAUNCH_THROTTLE_MIN_NORM: f32 = 0.25;
/// Minimum companion climb/planar speed (`m/s`) or surface yaw-rate (`rad/s`) counted toward [`LAUNCH_DWELL_US`].
pub const COMPANION_LAUNCH_MIN_M_S: f32 = 0.05;

#[inline]
pub(crate) const fn is_fresh(now_us: u64, stamp_us: u64, timeout_us: u64) -> bool {
    matches!(now_us.checked_sub(stamp_us), Some(age_us) if age_us <= timeout_us)
}

#[inline]
fn canonical_zero(v: f32) -> f32 {
    if v == 0.0 { 0.0 } else { v }
}

#[inline]
const fn seq_is_newer(seq: u32, last_seq: u32) -> bool {
    let delta = seq.wrapping_sub(last_seq);
    delta != 0 && delta <= 0x7FFF_FFFF
}

/// Explicit link-statistics freshness window paired with [`CrsfInput::last_link_stats_us`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum RcLinkStatsTimeout {
    /// `150_000 us` ([`CRSF_TIMEOUT_US`]) — used by `GHST` `0x13` link statistics.
    #[default]
    Standard150Ms,
    /// `300_000 us` ([`CRSF_LINK_STATS_TIMEOUT_US`]) — used by `10 Hz` `CRSF` `0x14` link statistics.
    Crsf300Ms,
}

impl RcLinkStatsTimeout {
    #[inline]
    #[must_use]
    pub const fn as_us(self) -> u64 {
        match self {
            Self::Standard150Ms => CRSF_TIMEOUT_US,
            Self::Crsf300Ms => CRSF_LINK_STATS_TIMEOUT_US,
        }
    }
}

/// Normalized RC link snapshot fed into [`CommandMux`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CrsfInput {
    pub last_frame_us: u64,
    pub last_link_stats_us: u64,
    pub link_stats_timeout: RcLinkStatsTimeout,
    pub link_quality: u8,
    pub arm_switch_active: bool,
    pub override_switch_active: bool,
    pub aux_posture_stand: bool,
    pub roll_norm: f32,
    pub pitch_norm: f32,
    pub yaw_norm: f32,
    pub throttle_norm: f32,
}

impl CrsfInput {
    /// Returns `true` iff all four normalized RC stick/throttle axes are finite (`!NaN && !±Inf`).
    #[inline]
    pub const fn has_finite_axes(&self) -> bool {
        self.roll_norm.is_finite()
            && self.pitch_norm.is_finite()
            && self.yaw_norm.is_finite()
            && self.throttle_norm.is_finite()
    }

    /// Newer of the real channel-frame and link-statistics receive timestamps, used solely to
    /// advance evaluation time without renewing the older timestamp.
    #[inline]
    #[must_use]
    pub const fn latest_timestamp_us(&self) -> u64 {
        if self.last_frame_us >= self.last_link_stats_us {
            self.last_frame_us
        } else {
            self.last_link_stats_us
        }
    }

    /// Returns `true` iff both `last_frame_us` (`<= CRSF_TIMEOUT_US`) and
    /// `last_link_stats_us` (`<= link_stats_timeout.as_us()`) are fresh inclusively at `now_us`.
    #[inline]
    #[must_use]
    pub const fn is_fresh_at(&self, now_us: u64) -> bool {
        is_fresh(now_us, self.last_frame_us, CRSF_TIMEOUT_US)
            && is_fresh(
                now_us,
                self.last_link_stats_us,
                self.link_stats_timeout.as_us(),
            )
    }
}

/// Returns `true` iff all floating-point setpoints carried by wire `mode` are finite (`!NaN && !±Inf`).
#[inline]
pub const fn mode_is_finite(mode: &CompanionMode) -> bool {
    match *mode {
        CompanionMode::Disarmed
        | CompanionMode::HoldPosition
        | CompanionMode::LeggedJointTargets(_)
        | CompanionMode::BellyFlopPerch => true,
        CompanionMode::TeleopVelocity {
            vx_m_s,
            vy_m_s,
            vz_m_s,
            yaw_rate_rad_s,
        }
        | CompanionMode::AutonomousVelocity {
            vx_m_s,
            vy_m_s,
            vz_m_s,
            yaw_rate_rad_s,
        } => {
            vx_m_s.is_finite()
                && vy_m_s.is_finite()
                && vz_m_s.is_finite()
                && yaw_rate_rad_s.is_finite()
        }
    }
}

/// Local-NED translational velocity (`m/s`) and body yaw-rate (`rad/s`) setpoint owned by `bbcore`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct VelocitySetpoint {
    pub vx_m_s: f32,
    pub vy_m_s: f32,
    pub vz_m_s: f32,
    pub yaw_rate_rad_s: f32,
}

impl VelocitySetpoint {
    pub const ZERO: Self = Self {
        vx_m_s: 0.0,
        vy_m_s: 0.0,
        vz_m_s: 0.0,
        yaw_rate_rad_s: 0.0,
    };

    #[inline]
    pub const fn is_all_finite(&self) -> bool {
        self.vx_m_s.is_finite()
            && self.vy_m_s.is_finite()
            && self.vz_m_s.is_finite()
            && self.yaw_rate_rad_s.is_finite()
    }

    #[inline]
    pub fn is_zero(&self) -> bool {
        self.vx_m_s == 0.0 && self.vy_m_s == 0.0 && self.vz_m_s == 0.0 && self.yaw_rate_rad_s == 0.0
    }

    /// Returns `true` when planar NED speed exceeds [`COMPANION_LAUNCH_MIN_M_S`].
    #[inline]
    pub fn has_planar_launch_speed(&self) -> bool {
        let vx = f64::from(self.vx_m_s);
        let vy = f64::from(self.vy_m_s);
        let min = f64::from(COMPANION_LAUNCH_MIN_M_S);
        vx * vx + vy * vy > min * min
    }

    /// Returns `true` when this setpoint commands climb (`vz_m_s < -0.05`) or planar motion (`> 0.05 m/s`)
    /// on [`VehicleDomain::Quadcopter`].
    #[inline]
    pub fn is_quad_launch_demand(&self) -> bool {
        self.vz_m_s < -COMPANION_LAUNCH_MIN_M_S || self.has_planar_launch_speed()
    }

    /// Returns `true` when this setpoint commands planar motion (`> 0.05 m/s`) or steering yaw-rate
    /// (`> 0.05 rad/s`) on surface domains.
    #[inline]
    pub fn is_surface_launch_demand(&self) -> bool {
        self.has_planar_launch_speed() || self.yaw_rate_rad_s.abs() > COMPANION_LAUNCH_MIN_M_S
    }

    #[inline]
    pub(crate) fn sanitized(self) -> Option<Self> {
        if self.is_all_finite() {
            Some(Self {
                vx_m_s: canonical_zero(self.vx_m_s),
                vy_m_s: canonical_zero(self.vy_m_s),
                vz_m_s: canonical_zero(self.vz_m_s),
                yaw_rate_rad_s: canonical_zero(self.yaw_rate_rad_s),
            })
        } else {
            None
        }
    }
}

/// Normalized 4-axis manual RC stick inputs (`roll`, `pitch`, `yaw` bipolar `[-1.0, 1.0]`;
/// `throttle` unipolar `[0.0, 1.0]`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SanitizedRcSticks {
    pub roll_norm: f32,
    pub pitch_norm: f32,
    pub yaw_norm: f32,
    pub throttle_norm: f32,
}

impl SanitizedRcSticks {
    #[inline]
    pub fn from_crsf(rc: &CrsfInput) -> Option<Self> {
        if !rc.has_finite_axes() {
            return None;
        }
        Some(Self {
            roll_norm: canonical_zero(rc.roll_norm.clamp(-1.0, 1.0)),
            pitch_norm: canonical_zero(rc.pitch_norm.clamp(-1.0, 1.0)),
            yaw_norm: canonical_zero(rc.yaw_norm.clamp(-1.0, 1.0)),
            throttle_norm: canonical_zero(rc.throttle_norm.clamp(0.0, 1.0)),
        })
    }

    #[inline]
    pub const fn is_all_finite(&self) -> bool {
        self.roll_norm.is_finite()
            && self.pitch_norm.is_finite()
            && self.yaw_norm.is_finite()
            && self.throttle_norm.is_finite()
    }

    #[inline]
    pub fn is_zero(&self) -> bool {
        self.roll_norm == 0.0
            && self.pitch_norm == 0.0
            && self.yaw_norm == 0.0
            && self.throttle_norm == 0.0
    }
}

/// Clamped manual RC stick demand for [`VehicleDomain::Quadcopter`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct QuadManualControl {
    pub throttle_norm: f32,
    pub roll_norm: f32,
    pub pitch_norm: f32,
    pub yaw_norm: f32,
}

/// Clamped manual RC stick demand for [`VehicleDomain::Rover`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RoverManualControl {
    pub drive_norm: f32,
    pub steer_norm: f32,
}

/// Clamped manual RC stick demand for [`VehicleDomain::SurfaceBoat`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BoatManualControl {
    pub surge_norm: f32,
    pub yaw_norm: f32,
}

/// Clamped bipolar manual RC stick demand for legged domains (`Biped` / `Quadruped`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LeggedManualControl {
    pub roll_norm: f32,
    pub pitch_norm: f32,
    pub yaw_norm: f32,
}

#[derive(Debug, Clone, Copy)]
enum RawDomainManualAxes {
    Quadcopter(RawQuadManualAxes),
    Rover(RawRoverManualAxes),
    SurfaceBoat(RawBoatManualAxes),
    Legged(RawLeggedManualAxes),
}

impl RawDomainManualAxes {
    #[inline]
    const fn select(
        domain: VehicleDomain,
        roll_norm: f32,
        pitch_norm: f32,
        yaw_norm: f32,
        throttle_norm: f32,
    ) -> Self {
        match domain {
            VehicleDomain::Quadcopter => Self::Quadcopter(RawQuadManualAxes::select(
                roll_norm,
                pitch_norm,
                yaw_norm,
                throttle_norm,
            )),
            VehicleDomain::Rover => Self::Rover(RawRoverManualAxes::select(
                roll_norm,
                pitch_norm,
                yaw_norm,
                throttle_norm,
            )),
            VehicleDomain::SurfaceBoat => Self::SurfaceBoat(RawBoatManualAxes::select(
                roll_norm,
                pitch_norm,
                yaw_norm,
                throttle_norm,
            )),
            VehicleDomain::Biped | VehicleDomain::Quadruped => {
                Self::Legged(RawLeggedManualAxes::select(roll_norm, pitch_norm, yaw_norm))
            }
        }
    }

    #[inline]
    fn is_propulsion_idle(self) -> bool {
        match self {
            Self::Quadcopter(raw) => raw.is_propulsion_idle(),
            Self::Rover(raw) => raw.is_propulsion_idle(),
            Self::SurfaceBoat(raw) => raw.is_propulsion_idle(),
            Self::Legged(raw) => raw.is_propulsion_idle(),
        }
    }

    #[inline]
    fn into_clamped(self) -> DomainManualControl {
        match self {
            Self::Quadcopter(raw) => DomainManualControl::Quadcopter(raw.into_clamped()),
            Self::Rover(raw) => DomainManualControl::Rover(raw.into_clamped()),
            Self::SurfaceBoat(raw) => DomainManualControl::SurfaceBoat(raw.into_clamped()),
            Self::Legged(raw) => DomainManualControl::Legged(raw.into_clamped()),
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct RawLeggedManualAxes {
    roll_raw: f32,
    pitch_raw: f32,
    yaw_raw: f32,
}

impl RawLeggedManualAxes {
    #[inline]
    const fn select(roll_norm: f32, pitch_norm: f32, yaw_norm: f32) -> Self {
        Self {
            roll_raw: roll_norm,
            pitch_raw: pitch_norm,
            yaw_raw: yaw_norm,
        }
    }

    #[inline]
    fn is_propulsion_idle(self) -> bool {
        self.roll_raw.abs() <= IDLE_THROTTLE_MAX_NORM
            && self.pitch_raw.abs() <= IDLE_THROTTLE_MAX_NORM
            && self.yaw_raw.abs() <= IDLE_THROTTLE_MAX_NORM
    }

    #[inline]
    fn into_clamped(self) -> LeggedManualControl {
        LeggedManualControl {
            roll_norm: canonical_zero(self.roll_raw.clamp(-1.0, 1.0)),
            pitch_norm: canonical_zero(self.pitch_raw.clamp(-1.0, 1.0)),
            yaw_norm: canonical_zero(self.yaw_raw.clamp(-1.0, 1.0)),
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct RawQuadManualAxes {
    /// Unclamped signed collective throttle (`throttle_norm`), preserved before `[0.0, 1.0]`
    /// clamping so [`Self::is_propulsion_idle`] rejects `< 0.0`.
    throttle_raw: f32,
    roll_raw: f32,
    pitch_raw: f32,
    yaw_raw: f32,
}

impl RawQuadManualAxes {
    #[inline]
    const fn select(roll_norm: f32, pitch_norm: f32, yaw_norm: f32, throttle_norm: f32) -> Self {
        Self {
            throttle_raw: throttle_norm,
            roll_raw: roll_norm,
            pitch_raw: pitch_norm,
            yaw_raw: yaw_norm,
        }
    }

    #[inline]
    fn is_propulsion_idle(self) -> bool {
        (0.0..=IDLE_THROTTLE_MAX_NORM).contains(&self.throttle_raw)
    }

    #[inline]
    fn into_clamped(self) -> QuadManualControl {
        QuadManualControl {
            throttle_norm: canonical_zero(self.throttle_raw.clamp(0.0, 1.0)),
            roll_norm: canonical_zero(self.roll_raw.clamp(-1.0, 1.0)),
            pitch_norm: canonical_zero(self.pitch_raw.clamp(-1.0, 1.0)),
            yaw_norm: canonical_zero(self.yaw_raw.clamp(-1.0, 1.0)),
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct RawRoverManualAxes {
    /// Unclamped longitudinal drive propulsion (`pitch_norm`).
    drive_raw: f32,
    steer_roll_raw: f32,
    steer_yaw_raw: f32,
}

impl RawRoverManualAxes {
    #[inline]
    const fn select(roll_norm: f32, pitch_norm: f32, yaw_norm: f32, _throttle_norm: f32) -> Self {
        Self {
            drive_raw: pitch_norm,
            steer_roll_raw: roll_norm,
            steer_yaw_raw: yaw_norm,
        }
    }

    #[inline]
    fn is_propulsion_idle(self) -> bool {
        self.drive_raw.abs() <= IDLE_THROTTLE_MAX_NORM
    }

    #[inline]
    fn into_clamped(self) -> RoverManualControl {
        let roll = self.steer_roll_raw.clamp(-1.0, 1.0);
        let yaw = self.steer_yaw_raw.clamp(-1.0, 1.0);
        RoverManualControl {
            drive_norm: canonical_zero(self.drive_raw.clamp(-1.0, 1.0)),
            steer_norm: canonical_zero((roll + yaw).clamp(-1.0, 1.0)),
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct RawBoatManualAxes {
    /// Unclamped collective surge propulsion (`pitch_norm`).
    surge_raw: f32,
    /// Unclamped differential thruster yaw components (`roll_norm` and `yaw_norm`), kept
    /// separate until after [`Self::is_propulsion_idle`] so opposite `roll`/`yaw` deflections
    /// (`+0.5` and `-0.5`) cannot cancel out to pass pre-arm idle gating.
    yaw_roll_raw: f32,
    yaw_rudder_raw: f32,
}

impl RawBoatManualAxes {
    #[inline]
    const fn select(roll_norm: f32, pitch_norm: f32, yaw_norm: f32, _throttle_norm: f32) -> Self {
        Self {
            surge_raw: pitch_norm,
            yaw_roll_raw: roll_norm,
            yaw_rudder_raw: yaw_norm,
        }
    }

    #[inline]
    fn is_propulsion_idle(self) -> bool {
        self.surge_raw.abs() + self.yaw_roll_raw.abs() + self.yaw_rudder_raw.abs()
            <= IDLE_THROTTLE_MAX_NORM
    }

    #[inline]
    fn into_clamped(self) -> BoatManualControl {
        let roll = self.yaw_roll_raw.clamp(-1.0, 1.0);
        let yaw = self.yaw_rudder_raw.clamp(-1.0, 1.0);
        BoatManualControl {
            surge_norm: canonical_zero(self.surge_raw.clamp(-1.0, 1.0)),
            yaw_norm: canonical_zero((roll + yaw).clamp(-1.0, 1.0)),
        }
    }
}

/// Single authoritative per-[`VehicleDomain`] manual RC stick-to-propulsion mapping shared between
/// [`CommandMux::update_crsf`] pre-arm idle gating and [`crate::mixer::mix_safe_envelope`]:
/// - [`VehicleDomain::Quadcopter`]: collective propulsion on `throttle_norm` (`[0.0, 1.0]`),
///   attitude/rate on `roll_norm`, `pitch_norm`, `yaw_norm` (`[-1.0, 1.0]`).
/// - [`VehicleDomain::Rover`]: continuous forward/reverse drive propulsion on `pitch_norm`
///   (`[-1.0, 1.0]`), steering on `(roll_norm + yaw_norm)` (`[-1.0, 1.0]`).
/// - [`VehicleDomain::SurfaceBoat`]: twin-thruster differential propulsion combining `pitch_norm`
///   surge (`[-1.0, 1.0]`) and `(roll_norm + yaw_norm)` differential yaw (`[-1.0, 1.0]`).
///
/// Both [`Self::is_raw_propulsion_idle`] and [`Self::from_sticks`] derive from the same
/// `RawDomainManualAxes::select` channel selection so remapping a domain's propulsion axis updates
/// pre-arm idle gating and mixer allocation together.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DomainManualControl {
    Quadcopter(QuadManualControl),
    Rover(RoverManualControl),
    SurfaceBoat(BoatManualControl),
    Legged(LeggedManualControl),
}

impl DomainManualControl {
    #[inline]
    pub fn from_sticks(domain: VehicleDomain, sticks: &SanitizedRcSticks) -> Self {
        RawDomainManualAxes::select(
            domain,
            sticks.roll_norm,
            sticks.pitch_norm,
            sticks.yaw_norm,
            sticks.throttle_norm,
        )
        .into_clamped()
    }

    /// Returns `true` iff raw [`CrsfInput`] propulsion axes selected for `domain` sit inside the
    /// neutral pre-arm idle band (`<= 0.05`), rejecting negative quadcopter throttle (`< 0.0`) and
    /// cancelling opposite `roll`/`yaw` deflections on twin-thruster [`VehicleDomain::SurfaceBoat`].
    #[inline]
    pub fn is_raw_propulsion_idle(domain: VehicleDomain, rc: &CrsfInput) -> bool {
        RawDomainManualAxes::select(
            domain,
            rc.roll_norm,
            rc.pitch_norm,
            rc.yaw_norm,
            rc.throttle_norm,
        )
        .is_propulsion_idle()
    }

    /// Returns `true` iff the clamped effective manual demand allocated by [`crate::mixer`] for
    /// `domain` commands active launch propulsion (`Quadcopter`: `throttle_norm > 0.25`;
    /// `Rover`: `|drive_norm| > 0.05`; `SurfaceBoat`: `|surge_norm| > 0.05` or
    /// `|yaw_norm| > 0.05` after combining `(roll_norm + yaw_norm)`).
    #[inline]
    pub fn has_launch_demand(self) -> bool {
        match self {
            Self::Quadcopter(manual) => manual.throttle_norm > QUAD_LAUNCH_THROTTLE_MIN_NORM,
            Self::Rover(manual) => manual.drive_norm.abs() > IDLE_THROTTLE_MAX_NORM,
            Self::SurfaceBoat(manual) => {
                manual.surge_norm.abs() > IDLE_THROTTLE_MAX_NORM
                    || manual.yaw_norm.abs() > IDLE_THROTTLE_MAX_NORM
            }
            Self::Legged(_) => false,
        }
    }
}

/// MCU-internal `P4` ([`ControlAuthority::McuFailsafe`]) action owned by `bbcore` so new failsafe
/// actions never modify `bbwire`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FailsafeAction {
    /// Immediate actuator disarm (on-ground `P4`, touchdown during `P4`, or expired `P4` timer).
    Disarm,
    /// Attitude-only level sub-hover collective descent on [`VehicleDomain::Quadcopter`].
    LevelDescent,
    /// Zero-speed active braking on [`VehicleDomain::Rover`].
    SurfaceBrake,
    /// Neutral zero-thrust coasting on [`VehicleDomain::SurfaceBoat`].
    ZeroThrust,
    /// Single-owner-timed damped cosine crouch to `TorqueOff (0 W)` on legged domains.
    CrouchSafe,
}

impl FailsafeAction {
    /// Post-launch `P4` action for `domain` before touchdown or timeout disarm.
    #[inline]
    #[must_use]
    pub const fn post_launch_for_domain(domain: VehicleDomain) -> Self {
        match domain {
            VehicleDomain::Quadcopter => Self::LevelDescent,
            VehicleDomain::Rover => Self::SurfaceBrake,
            VehicleDomain::SurfaceBoat => Self::ZeroThrust,
            VehicleDomain::Biped | VehicleDomain::Quadruped => Self::CrouchSafe,
        }
    }

    /// Bounded post-launch `P4` timeout (`us`) before automatic disarm (`0` on legged domains,
    /// where `LeggedPostureSupervisor` is the sole owner of the `700 ms` crouch timer).
    #[inline]
    #[must_use]
    pub const fn timeout_us_for_domain(domain: VehicleDomain) -> u64 {
        match domain {
            VehicleDomain::Quadcopter => QUAD_FAILSAFE_DESCENT_TIMEOUT_US,
            VehicleDomain::Rover => ROVER_FAILSAFE_BRAKE_TIMEOUT_US,
            VehicleDomain::SurfaceBoat => BOAT_FAILSAFE_ZERO_THRUST_TIMEOUT_US,
            VehicleDomain::Biped | VehicleDomain::Quadruped => 0,
        }
    }
}

/// One-shot headless companion arm request evaluated by [`CommandMux::request_network_arm`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NetworkArmRequest {
    pub seq: u32,
    pub timestamp_us: u64,
    pub clock_locked: bool,
    pub vehicle_stationary: bool,
}

/// Deterministic fail-closed rejection reason from [`CommandMux::request_network_arm`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NetworkArmReject {
    ParamsNotLoaded,
    UnsupportedDomain,
    RcPolicyRequired,
    AlreadyArmed,
    RcSwitchVeto,
    ReplayOrStaleRequest,
    CompanionUnhealthyOrUnlocked,
    MissingPriorDisarmCommand,
    SetpointNotNeutral,
    VehicleNotStationary,
}

/// MCU-internal `P3` ([`ControlAuthority::CompanionAutonomous`]) action decoded at the wire boundary.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AutonomousAction {
    Disarm,
    HoldPosition,
    Velocity(VelocitySetpoint),
    LeggedJointTargets(bbwire::LeggedJointTargets),
    BellyFlopPerch,
}

/// Armed `P3` ([`ControlAuthority::CompanionAutonomous`]) demand carried inside [`SafeEnvelope`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SafeAutonomousDemand {
    /// Armed on-ground idle (`!has_launched`): suppresses propulsion across all domains until launch demand.
    GroundIdle,
    HoldPosition,
    Velocity(VelocitySetpoint),
    LeggedJointTargets(bbwire::LeggedJointTargets),
    BellyFlopPerch,
}

/// Compile-checked authority-indexed command emitted by [`CommandMux::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MuxCommand {
    DirectCrsfOverride(CrsfInput),
    CompanionTeleop {
        velocity: VelocitySetpoint,
        deadman_active: bool,
    },
    CompanionAutonomous(AutonomousAction),
    McuFailsafe(FailsafeAction),
}

impl MuxCommand {
    #[inline]
    pub const fn authority(&self) -> ControlAuthority {
        match *self {
            Self::DirectCrsfOverride(_) => ControlAuthority::DirectCrsfOverride,
            Self::CompanionTeleop { .. } => ControlAuthority::CompanionTeleop,
            Self::CompanionAutonomous(_) => ControlAuthority::CompanionAutonomous,
            Self::McuFailsafe(_) => ControlAuthority::McuFailsafe,
        }
    }

    #[inline]
    pub const fn teleop_deadman_active(&self) -> bool {
        matches!(
            *self,
            Self::CompanionTeleop {
                deadman_active: true,
                ..
            }
        )
    }
}

/// Compile-checked authority-indexed demand inside [`SafeEnvelope`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SafeDemand {
    Disarmed,
    DirectCrsf(SanitizedRcSticks),
    CompanionTeleop(VelocitySetpoint),
    CompanionAutonomous(SafeAutonomousDemand),
    McuFailsafe(FailsafeAction),
}

/// Sanitized actuator/velocity setpoint envelope derived from [`MuxOutput`].
///
/// Private fields + authority-specific constructors keep `(authority, demand)` compile-checked so
/// disarmed envelopes carry zero stick/velocity axes and armed envelopes carry only the setpoint
/// variant belonging to their [`ControlAuthority`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SafeEnvelope {
    authority: ControlAuthority,
    has_launched: bool,
    demand: SafeDemand,
}

impl SafeEnvelope {
    #[inline]
    pub const fn disarmed(authority: ControlAuthority) -> Self {
        Self {
            authority,
            has_launched: false,
            demand: SafeDemand::Disarmed,
        }
    }

    #[inline]
    pub const fn direct_crsf(sticks: SanitizedRcSticks) -> Self {
        Self {
            authority: ControlAuthority::DirectCrsfOverride,
            has_launched: true,
            demand: SafeDemand::DirectCrsf(sticks),
        }
    }

    #[inline]
    pub const fn companion_teleop(velocity: VelocitySetpoint) -> Self {
        Self {
            authority: ControlAuthority::CompanionTeleop,
            has_launched: true,
            demand: SafeDemand::CompanionTeleop(velocity),
        }
    }

    #[inline]
    pub const fn companion_autonomous(demand: SafeAutonomousDemand) -> Self {
        let has_launched = !matches!(demand, SafeAutonomousDemand::GroundIdle);
        Self {
            authority: ControlAuthority::CompanionAutonomous,
            has_launched,
            demand: SafeDemand::CompanionAutonomous(demand),
        }
    }

    #[inline]
    pub const fn mcu_failsafe(action: FailsafeAction) -> Self {
        let has_launched = !matches!(action, FailsafeAction::Disarm);
        Self {
            authority: ControlAuthority::McuFailsafe,
            has_launched,
            demand: SafeDemand::McuFailsafe(action),
        }
    }

    #[inline]
    const fn with_launch_state(mut self, has_launched: bool) -> Self {
        self.has_launched = has_launched;
        self
    }

    #[inline]
    pub const fn authority(&self) -> ControlAuthority {
        self.authority
    }

    #[inline]
    pub const fn has_launched(&self) -> bool {
        self.has_launched
    }

    #[inline]
    pub const fn demand(&self) -> SafeDemand {
        self.demand
    }

    #[inline]
    pub const fn is_armed(&self) -> bool {
        !matches!(
            self.demand,
            SafeDemand::Disarmed | SafeDemand::McuFailsafe(FailsafeAction::Disarm)
        )
    }

    #[inline]
    pub const fn is_all_finite(&self) -> bool {
        match self.demand {
            SafeDemand::Disarmed
            | SafeDemand::CompanionAutonomous(
                SafeAutonomousDemand::GroundIdle
                | SafeAutonomousDemand::HoldPosition
                | SafeAutonomousDemand::LeggedJointTargets(_)
                | SafeAutonomousDemand::BellyFlopPerch,
            )
            | SafeDemand::McuFailsafe(_) => true,
            SafeDemand::DirectCrsf(sticks) => sticks.is_all_finite(),
            SafeDemand::CompanionTeleop(vel)
            | SafeDemand::CompanionAutonomous(SafeAutonomousDemand::Velocity(vel)) => {
                vel.is_all_finite()
            }
        }
    }

    #[inline]
    pub fn is_zero_motion(&self) -> bool {
        match self.demand {
            SafeDemand::Disarmed
            | SafeDemand::CompanionAutonomous(
                SafeAutonomousDemand::GroundIdle
                | SafeAutonomousDemand::HoldPosition
                | SafeAutonomousDemand::BellyFlopPerch,
            )
            | SafeDemand::McuFailsafe(_) => true,
            SafeDemand::CompanionAutonomous(SafeAutonomousDemand::LeggedJointTargets(t)) => {
                t.active_mask == 0
            }
            SafeDemand::DirectCrsf(sticks) => sticks.is_zero(),
            SafeDemand::CompanionTeleop(vel)
            | SafeDemand::CompanionAutonomous(SafeAutonomousDemand::Velocity(vel)) => vel.is_zero(),
        }
    }
}

/// Cumulative authority-state and deadman transition counters for [`CommandMux`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MuxTransitions {
    pub total: u32,
    pub to_direct_crsf_override: u32,
    pub to_companion_teleop: u32,
    pub to_companion_autonomous: u32,
    pub to_mcu_failsafe: u32,
    pub teleop_deadman_activations: u32,
}

/// Deterministic 1 kHz output of [`CommandMux::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MuxOutput {
    pub armed: bool,
    pub has_launched: bool,
    pub command: MuxCommand,
}

impl MuxOutput {
    #[inline]
    pub const fn authority(&self) -> ControlAuthority {
        self.command.authority()
    }

    #[inline]
    pub const fn teleop_deadman_active(&self) -> bool {
        self.command.teleop_deadman_active()
    }

    /// Projects [`MuxOutput`] onto a strictly finite [`SafeEnvelope`] enforcing [`SafeDemand::Disarmed`]
    /// whenever `!self.armed`, [`AutonomousAction::Disarm`], or [`FailsafeAction::Disarm`] is selected.
    pub fn safe_envelope(&self) -> SafeEnvelope {
        if !self.armed {
            return SafeEnvelope::disarmed(self.authority());
        }

        match self.command {
            MuxCommand::DirectCrsfOverride(rc) => match SanitizedRcSticks::from_crsf(&rc) {
                Some(sticks) => {
                    SafeEnvelope::direct_crsf(sticks).with_launch_state(self.has_launched)
                }
                None => SafeEnvelope::disarmed(ControlAuthority::McuFailsafe),
            },
            MuxCommand::CompanionTeleop { velocity, .. } => match velocity.sanitized() {
                Some(clean) => {
                    SafeEnvelope::companion_teleop(clean).with_launch_state(self.has_launched)
                }
                None => SafeEnvelope::disarmed(ControlAuthority::McuFailsafe),
            },
            MuxCommand::CompanionAutonomous(action) => match action {
                AutonomousAction::Disarm => {
                    SafeEnvelope::disarmed(ControlAuthority::CompanionAutonomous)
                }
                AutonomousAction::HoldPosition => {
                    if self.has_launched {
                        SafeEnvelope::companion_autonomous(SafeAutonomousDemand::HoldPosition)
                    } else {
                        SafeEnvelope::companion_autonomous(SafeAutonomousDemand::GroundIdle)
                    }
                }
                AutonomousAction::Velocity(velocity) => match velocity.sanitized() {
                    Some(clean) => {
                        if !self.has_launched && clean.is_zero() {
                            SafeEnvelope::companion_autonomous(SafeAutonomousDemand::GroundIdle)
                        } else {
                            SafeEnvelope::companion_autonomous(SafeAutonomousDemand::Velocity(
                                clean,
                            ))
                            .with_launch_state(self.has_launched)
                        }
                    }
                    None => SafeEnvelope::disarmed(ControlAuthority::McuFailsafe),
                },
                AutonomousAction::LeggedJointTargets(targets) => {
                    SafeEnvelope::companion_autonomous(SafeAutonomousDemand::LeggedJointTargets(
                        targets,
                    ))
                    .with_launch_state(false)
                }
                AutonomousAction::BellyFlopPerch => {
                    SafeEnvelope::companion_autonomous(SafeAutonomousDemand::BellyFlopPerch)
                        .with_launch_state(false)
                }
            },
            MuxCommand::McuFailsafe(FailsafeAction::Disarm) => {
                SafeEnvelope::disarmed(ControlAuthority::McuFailsafe)
            }
            MuxCommand::McuFailsafe(action) => {
                SafeEnvelope::mcu_failsafe(action).with_launch_state(self.has_launched)
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum CompanionIntent {
    Teleop(VelocitySetpoint),
    Autonomous(AutonomousAction),
    Invalid,
}

impl CompanionIntent {
    #[inline]
    fn from_wire(domain: VehicleDomain, mode: CompanionMode) -> Self {
        match mode {
            CompanionMode::Disarmed => Self::Autonomous(AutonomousAction::Disarm),
            CompanionMode::HoldPosition => Self::Autonomous(AutonomousAction::HoldPosition),
            CompanionMode::LeggedJointTargets(targets) => {
                if is_legged_domain(domain) {
                    Self::Autonomous(AutonomousAction::LeggedJointTargets(targets))
                } else {
                    Self::Invalid
                }
            }
            CompanionMode::BellyFlopPerch => {
                if is_legged_domain(domain) {
                    Self::Autonomous(AutonomousAction::BellyFlopPerch)
                } else {
                    Self::Invalid
                }
            }
            CompanionMode::TeleopVelocity {
                vx_m_s,
                vy_m_s,
                vz_m_s,
                yaw_rate_rad_s,
            } => {
                if is_legged_domain(domain) {
                    return Self::Invalid;
                }
                let sp = VelocitySetpoint {
                    vx_m_s,
                    vy_m_s,
                    vz_m_s,
                    yaw_rate_rad_s,
                };
                match sp.sanitized() {
                    Some(clean) => Self::Teleop(clean),
                    None => Self::Invalid,
                }
            }
            CompanionMode::AutonomousVelocity {
                vx_m_s,
                vy_m_s,
                vz_m_s,
                yaw_rate_rad_s,
            } => {
                if is_legged_domain(domain) {
                    return Self::Invalid;
                }
                let sp = VelocitySetpoint {
                    vx_m_s,
                    vy_m_s,
                    vz_m_s,
                    yaw_rate_rad_s,
                };
                match sp.sanitized() {
                    Some(clean) => Self::Autonomous(AutonomousAction::Velocity(clean)),
                    None => Self::Invalid,
                }
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct StampedCompanionCmd {
    producer_ts_us: u64,
    source_age_us: u64,
    intent: CompanionIntent,
}

impl StampedCompanionCmd {
    #[inline]
    const fn is_source_fresh(&self, now_us: u64, timeout_us: u64) -> bool {
        now_us >= self.producer_ts_us
            && (now_us - self.producer_ts_us).saturating_add(self.source_age_us) <= timeout_us
    }
}

#[derive(Debug, Clone, Copy)]
enum CandidateCmd {
    DirectCrsf(CrsfInput),
    CompanionTeleop {
        velocity: VelocitySetpoint,
        deadman_active: bool,
    },
    CompanionAutonomous(AutonomousAction),
    McuFailsafe {
        from_companion_disarm: bool,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ValidCrsfStamps {
    frame_us: u64,
    link_stats_us: u64,
    link_stats_timeout: RcLinkStatsTimeout,
}

impl ValidCrsfStamps {
    #[inline]
    const fn from_input(rc: &CrsfInput) -> Self {
        Self {
            frame_us: rc.last_frame_us,
            link_stats_us: rc.last_link_stats_us,
            link_stats_timeout: rc.link_stats_timeout,
        }
    }

    #[inline]
    const fn latest_us(self) -> u64 {
        if self.frame_us >= self.link_stats_us {
            self.frame_us
        } else {
            self.link_stats_us
        }
    }

    #[inline]
    const fn is_fresh_at(self, now_us: u64) -> bool {
        is_fresh(now_us, self.frame_us, CRSF_TIMEOUT_US)
            && is_fresh(now_us, self.link_stats_us, self.link_stats_timeout.as_us())
    }
}

/// Stateful 1 kHz 4-state safety command multiplexer (`P1 > P2 > P3 > P4`).
#[derive(Debug, Clone)]
pub struct CommandMux {
    config: Option<(VehicleDomain, RcPolicy)>,
    crsf: Option<CrsfInput>,
    last_valid_crsf: Option<ValidCrsfStamps>,
    last_companion_rx_us: Option<u64>,
    last_companion_heartbeat_us: Option<u64>,
    last_companion_cmd: Option<StampedCompanionCmd>,
    last_step_us: Option<u64>,
    seen_clean_disarm: bool,
    seen_companion_disarm: bool,
    last_arm_request_seq: Option<u32>,
    armed: bool,
    armed_since_us: Option<u64>,
    rc_launch_since_us: Option<u64>,
    companion_launch_since_us: Option<u64>,
    launch_since_us: Option<u64>,
    launch_interrupted_at_us: Option<u64>,
    pending_ground_rc_loss_p4: bool,
    pending_rc_companion_arm_check: bool,
    has_launched: bool,
    failsafe_started_us: Option<u64>,
    legged_idle_since_us: Option<u64>,
    legged_failsafe_from_companion_disarm: bool,
    legged_rc_arm_low_latched: bool,
    active_authority: ControlAuthority,
    teleop_deadman_active: bool,
    transitions: MuxTransitions,
}

impl Default for CommandMux {
    fn default() -> Self {
        Self::new()
    }
}

impl CommandMux {
    pub const fn new() -> Self {
        Self::for_domain(VehicleDomain::Quadcopter)
    }

    /// Creates a [`CommandMux`] whose pre-arm propulsion-neutral latch and failsafe actions match
    /// `domain`, using [`RcPolicy::Required`].
    pub const fn for_domain(domain: VehicleDomain) -> Self {
        Self::with_rc_policy(domain, RcPolicy::Required)
    }

    /// Creates a [`CommandMux`] for `domain` with explicit provisioning [`RcPolicy`].
    pub const fn with_rc_policy(domain: VehicleDomain, rc_policy: RcPolicy) -> Self {
        Self::with_config(Some((domain, rc_policy)))
    }

    /// Creates a [`CommandMux`] from the MCU's boot parameter load result: populated with
    /// `(domain, rc_policy)` only for [`BootParamStatus::Loaded`], and unloaded (`None`, arming
    /// inhibited and locked to disarmed `McuFailsafe`) for every parameter load failure.
    pub const fn from_boot_params(boot: &BootParamState) -> Self {
        match boot.status {
            BootParamStatus::Loaded { .. } => Self::with_config(Some((
                decode_vehicle_domain(boot.active_params.vehicle_domain),
                boot.active_params.rc_policy,
            ))),
            BootParamStatus::UnsupportedNewerVersion { .. }
            | BootParamStatus::CorruptUnrecovered
            | BootParamStatus::FlashReadFailed => Self::with_config(None),
        }
    }

    const fn with_config(config: Option<(VehicleDomain, RcPolicy)>) -> Self {
        Self {
            config,
            crsf: None,
            last_valid_crsf: None,
            last_companion_rx_us: None,
            last_companion_heartbeat_us: None,
            last_companion_cmd: None,
            last_step_us: None,
            seen_clean_disarm: false,
            seen_companion_disarm: false,
            last_arm_request_seq: None,
            armed: false,
            armed_since_us: None,
            rc_launch_since_us: None,
            companion_launch_since_us: None,
            launch_since_us: None,
            launch_interrupted_at_us: None,
            pending_ground_rc_loss_p4: false,
            pending_rc_companion_arm_check: false,
            has_launched: false,
            failsafe_started_us: None,
            legged_idle_since_us: None,
            legged_failsafe_from_companion_disarm: false,
            legged_rc_arm_low_latched: false,
            active_authority: ControlAuthority::McuFailsafe,
            teleop_deadman_active: false,
            transitions: MuxTransitions {
                total: 0,
                to_direct_crsf_override: 0,
                to_companion_teleop: 0,
                to_companion_autonomous: 0,
                to_mcu_failsafe: 0,
                teleop_deadman_activations: 0,
            },
        }
    }

    pub const fn domain(&self) -> Option<VehicleDomain> {
        match self.config {
            Some((domain, _)) => Some(domain),
            None => None,
        }
    }

    pub const fn rc_policy(&self) -> RcPolicy {
        match self.config {
            Some((_, rc_policy)) => rc_policy,
            None => RcPolicy::Required,
        }
    }

    /// Updates the configured [`VehicleDomain`], disarming and clearing pre-arm latches whenever
    /// the domain changes so no latch established under another domain's stick mapping carries over.
    /// Has no effect while boot parameters are unloaded.
    pub fn set_domain(&mut self, domain: VehicleDomain) {
        if let Some((current_domain, rc_policy)) = self.config
            && current_domain != domain
        {
            self.config = Some((domain, rc_policy));
            self.disarm_now();
            self.seen_clean_disarm = false;
            self.legged_rc_arm_low_latched = false;
            if is_legged_domain(current_domain) || is_legged_domain(domain) {
                self.last_companion_cmd = None;
            }
        }
    }

    /// Updates the provisioning [`RcPolicy`], disarming and clearing pre-arm latches whenever
    /// the policy changes. Has no effect while boot parameters are unloaded.
    pub fn set_rc_policy(&mut self, rc_policy: RcPolicy) {
        if let Some((domain, current_policy)) = self.config
            && current_policy != rc_policy
        {
            self.config = Some((domain, rc_policy));
            self.disarm_now();
            self.seen_clean_disarm = false;
        }
    }

    pub fn reset(&mut self) {
        *self = Self::with_config(self.config);
    }

    pub const fn active_authority(&self) -> ControlAuthority {
        self.active_authority
    }

    pub const fn is_armed(&self) -> bool {
        self.armed
    }

    pub const fn has_launched(&self) -> bool {
        self.has_launched
    }

    pub const fn seen_clean_disarm(&self) -> bool {
        self.seen_clean_disarm
    }

    pub const fn transitions(&self) -> MuxTransitions {
        self.transitions
    }

    /// Reports ground/surface touchdown to [`CommandMux`].
    ///
    /// When executing a post-launch `P4` failsafe action, touchdown disarms immediately; under
    /// normal controlled landing (`P1`/`P2`/`P3`), clears `has_launched` and restarts the `10 s`
    /// on-ground idle auto-disarm window.
    pub fn note_touchdown(&mut self) {
        if self.failsafe_started_us.is_some() {
            self.disarm_now();
            self.seen_clean_disarm = false;
        } else {
            self.has_launched = false;
            self.rc_launch_since_us = None;
            self.companion_launch_since_us = None;
            self.launch_since_us = None;
            self.launch_interrupted_at_us = None;
            if self.armed {
                self.armed_since_us = self.last_step_us;
            }
        }
    }

    /// Disarms a legged [`CommandMux`] after [`crate::legged::LeggedPostureSupervisor`] finishes
    /// its single-owner `700 ms` fault crouch at `TorqueOff (0 W)`, clearing `seen_clean_disarm`
    /// so a returning companion cannot resume torque without a fresh disarm-to-arm cycle.
    pub fn note_legged_crouch_disarm(&mut self) {
        if self.config.is_some_and(|(d, _)| is_legged_domain(d)) {
            let from_companion_disarm = self.legged_failsafe_from_companion_disarm;
            self.disarm_now();
            self.seen_clean_disarm = false;
            if from_companion_disarm {
                self.seen_companion_disarm = true;
            }
        }
    }

    /// Consumes and returns `true` if a healthy RC `arm_switch_active == false` snapshot was
    /// observed during an armed legged cycle since the previous supervisor step, even if a
    /// subsequent centered arm-high frame in the same burst cleanly re-armed `CommandMux`.
    pub(crate) fn take_legged_rc_arm_low_latched(&mut self) -> bool {
        core::mem::replace(&mut self.legged_rc_arm_low_latched, false)
    }

    #[inline]
    fn fresh_rc_at(&self, now_us: u64) -> Option<CrsfInput> {
        self.crsf
            .filter(|rc| rc.link_quality > 0 && rc.has_finite_axes() && rc.is_fresh_at(now_us))
    }

    /// Returns `true` when the latest fresh, finite RC snapshot explicitly holds
    /// `arm_switch_active == false`.
    #[must_use]
    pub fn is_rc_arm_switch_low(&self, now_us: u64) -> bool {
        self.fresh_rc_at(now_us)
            .is_some_and(|rc| !rc.arm_switch_active)
    }

    /// Computes the Wire v8 pre-arm blocker bitmask directly from this multiplexer's own
    /// pre-arm checks (`config`, `fresh_rc_at`, `DomainManualControl::is_raw_propulsion_idle`,
    /// `has_fresh_neutral_companion_command`, `seen_clean_disarm`, `seen_companion_disarm`) and
    /// complete MCU stationarity (`vehicle_stationary`), without mutating any multiplexer state.
    ///
    /// Returns `0` whenever already armed. Uses canonical `bbwire::ARM_BLOCKER_*` constants
    /// directly.
    #[must_use]
    pub fn arm_blockers(&self, now_us: u64, vehicle_stationary: bool) -> u16 {
        if self.armed {
            return 0;
        }

        let mut blockers: u16 = 0;
        if !vehicle_stationary {
            blockers |= bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY;
        }

        let Some((domain, rc_policy)) = self.config else {
            return blockers | bbwire::ARM_BLOCKER_PARAMS_NOT_LOADED;
        };

        let eval_now_us = self
            .last_step_us
            .unwrap_or(now_us)
            .max(now_us)
            .max(self.last_valid_crsf.map_or(0, ValidCrsfStamps::latest_us));
        let fresh_rc = self.fresh_rc_at(eval_now_us);

        match rc_policy {
            RcPolicy::Required => match fresh_rc {
                None => {
                    blockers |= bbwire::ARM_BLOCKER_RC_LINK_LOST;
                }
                Some(rc) => {
                    let idle_propulsion = DomainManualControl::is_raw_propulsion_idle(domain, &rc);
                    if !idle_propulsion {
                        blockers |= bbwire::ARM_BLOCKER_RC_PROPULSION_NOT_IDLE;
                    }
                    if !rc.arm_switch_active {
                        blockers |= bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW;
                        if idle_propulsion && !self.seen_clean_disarm {
                            blockers |= bbwire::ARM_BLOCKER_RC_CLEAN_DISARM_PENDING;
                        }
                    } else if !self.seen_clean_disarm {
                        blockers |= bbwire::ARM_BLOCKER_RC_ARM_SWITCH_HOT;
                    }
                    if !rc.override_switch_active
                        && !self.has_fresh_neutral_companion_command(eval_now_us)
                    {
                        blockers |= bbwire::ARM_BLOCKER_COMPANION_SETPOINT_NOT_NEUTRAL;
                    }
                }
            },
            RcPolicy::Optional => {
                if !self.seen_companion_disarm {
                    blockers |= bbwire::ARM_BLOCKER_MISSING_PRIOR_COMPANION_DISARM;
                }
                if let Some(rc) = fresh_rc
                    && !rc.arm_switch_active
                {
                    blockers |= bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW;
                }
                if fresh_rc.is_some_and(|rc| rc.override_switch_active)
                    || !self.has_fresh_neutral_companion_command(eval_now_us)
                {
                    blockers |= bbwire::ARM_BLOCKER_COMPANION_SETPOINT_NOT_NEUTRAL;
                }
            }
        }

        blockers
    }

    fn disarm_now(&mut self) {
        self.armed = false;
        self.armed_since_us = None;
        self.rc_launch_since_us = None;
        self.companion_launch_since_us = None;
        self.launch_since_us = None;
        self.launch_interrupted_at_us = None;
        self.pending_ground_rc_loss_p4 = false;
        self.pending_rc_companion_arm_check = false;
        self.has_launched = false;
        self.failsafe_started_us = None;
        self.legged_idle_since_us = None;
        self.legged_failsafe_from_companion_disarm = false;
        self.seen_companion_disarm = false;
    }

    fn fresh_companion_has_launch_demand(&self, now_us: u64) -> bool {
        if self.companion_launch_since_us.is_none() {
            return false;
        }
        let heartbeat_fresh = matches!(
            self.last_companion_heartbeat_us,
            Some(hb_us) if is_fresh(now_us, hb_us, COMPANION_TIMEOUT_US)
        );
        heartbeat_fresh
            && match self.last_companion_cmd {
                Some(cmd) => match cmd.intent {
                    CompanionIntent::Teleop(_) => cmd.is_source_fresh(now_us, TELEOP_DEADMAN_US),
                    CompanionIntent::Autonomous(AutonomousAction::Velocity(_)) => {
                        cmd.is_source_fresh(now_us, COMPANION_TIMEOUT_US)
                    }
                    _ => false,
                },
                None => false,
            }
    }

    fn has_fresh_rc_launch_demand(&self, now_us: u64) -> bool {
        self.rc_launch_since_us.is_some() && self.crsf.is_some_and(|rc| rc.is_fresh_at(now_us))
    }

    fn latest_launch_eval_us(&self, eval_now_us: u64) -> u64 {
        eval_now_us
            .max(self.last_valid_crsf.map_or(0, ValidCrsfStamps::latest_us))
            .max(self.last_companion_rx_us.unwrap_or(0))
    }

    fn expire_stale_launch_sources(&mut self, eval_now_us: u64) {
        let latest_us = self.latest_launch_eval_us(eval_now_us);
        if self
            .launch_interrupted_at_us
            .is_some_and(|interrupted_us| latest_us > interrupted_us)
        {
            self.launch_since_us = None;
        }

        let rc_timed_out =
            self.rc_launch_since_us.is_some() && !self.has_fresh_rc_launch_demand(latest_us);
        let comp_timed_out = self.companion_launch_since_us.is_some()
            && !self.fresh_companion_has_launch_demand(latest_us);

        if rc_timed_out {
            self.rc_launch_since_us = None;
        }
        if comp_timed_out {
            self.companion_launch_since_us = None;
        }
        if (rc_timed_out || comp_timed_out)
            && self.rc_launch_since_us.is_none()
            && self.companion_launch_since_us.is_none()
        {
            self.launch_since_us = None;
        }
    }

    fn has_effective_launch_demand(&self, now_us: u64) -> bool {
        if self
            .crsf
            .filter(|rc| {
                self.last_valid_crsf
                    .is_some_and(|prev| prev.is_fresh_at(now_us))
                    && rc.is_fresh_at(now_us)
            })
            .is_some_and(|rc| rc.override_switch_active)
        {
            return self.rc_launch_since_us.is_some();
        }
        self.fresh_companion_has_launch_demand(now_us)
    }

    fn reconcile_launch_after_input(&mut self, eval_now_us: u64) {
        let latest_us = self.latest_launch_eval_us(eval_now_us);
        if self.has_effective_launch_demand(latest_us) {
            self.launch_interrupted_at_us = None;
        } else {
            self.launch_interrupted_at_us.get_or_insert(latest_us);
        }
    }

    fn is_companion_heartbeat_fresh(&self, now_us: u64) -> bool {
        matches!(
            self.last_companion_heartbeat_us,
            Some(hb_us) if is_fresh(now_us, hb_us, COMPANION_TIMEOUT_US)
        )
    }

    fn has_fresh_neutral_companion_cmd(&self, now_us: u64) -> bool {
        match self.last_companion_cmd {
            Some(cmd) if cmd.is_source_fresh(now_us, COMPANION_TIMEOUT_US) => match cmd.intent {
                CompanionIntent::Autonomous(
                    AutonomousAction::HoldPosition | AutonomousAction::BellyFlopPerch,
                ) => true,
                CompanionIntent::Autonomous(AutonomousAction::LeggedJointTargets(t)) => {
                    t.active_mask == 0
                }
                CompanionIntent::Teleop(vel)
                | CompanionIntent::Autonomous(AutonomousAction::Velocity(vel)) => vel.is_zero(),
                CompanionIntent::Autonomous(AutonomousAction::Disarm)
                | CompanionIntent::Invalid => false,
            },
            _ => false,
        }
    }

    fn has_fresh_neutral_companion_command(&self, now_us: u64) -> bool {
        self.is_companion_heartbeat_fresh(now_us) && self.has_fresh_neutral_companion_cmd(now_us)
    }

    fn rc_has_launch_demand(domain: VehicleDomain, rc: &CrsfInput) -> bool {
        RawDomainManualAxes::select(
            domain,
            rc.roll_norm,
            rc.pitch_norm,
            rc.yaw_norm,
            rc.throttle_norm,
        )
        .into_clamped()
        .has_launch_demand()
    }

    fn velocity_has_launch_demand(domain: VehicleDomain, velocity: &VelocitySetpoint) -> bool {
        match domain {
            VehicleDomain::Quadcopter => velocity.is_quad_launch_demand(),
            VehicleDomain::Rover | VehicleDomain::SurfaceBoat => {
                velocity.is_surface_launch_demand()
            }
            VehicleDomain::Biped | VehicleDomain::Quadruped => false,
        }
    }

    /// Evaluates a one-shot headless companion arm request against all `#31` safety preconditions,
    /// using `rx_us` for both the `#88` future-timestamp skew check and freshness evaluation.
    pub fn request_network_arm(
        &mut self,
        rx_us: u64,
        req: NetworkArmRequest,
    ) -> Result<(), NetworkArmReject> {
        self.request_network_arm_at(rx_us, rx_us, req)
    }

    /// Evaluates a one-shot headless companion arm request received at `rx_us` when consumed at
    /// reflex tick `eval_us`.
    ///
    /// Keeps actual `rx_us` for the `#88` `+2_000 us` future-timestamp skew check while advancing
    /// the freshness evaluation clock to `max(last_step_us, rx_us, eval_us, last_valid_crsf)` so
    /// requests, companion heartbeats, neutral commands, and RC snapshots are judged at consumption
    /// time. Refuses any fresh RC override (`override_switch_active == true`) so network arming
    /// can never hand off immediately into P1 motion or attitude correction across Quad/Rover/Boat.
    pub fn request_network_arm_at(
        &mut self,
        rx_us: u64,
        eval_us: u64,
        req: NetworkArmRequest,
    ) -> Result<(), NetworkArmReject> {
        let Some((domain, rc_policy)) = self.config else {
            return Err(NetworkArmReject::ParamsNotLoaded);
        };
        if rc_policy != RcPolicy::Optional {
            return Err(NetworkArmReject::RcPolicyRequired);
        }

        if let Some(last_seq) = self.last_arm_request_seq
            && !seq_is_newer(req.seq, last_seq)
        {
            return Err(NetworkArmReject::ReplayOrStaleRequest);
        }
        self.last_arm_request_seq = Some(req.seq);

        if self.armed {
            return Err(NetworkArmReject::AlreadyArmed);
        }

        let eval_now_us = self
            .last_step_us
            .unwrap_or(eval_us)
            .max(rx_us)
            .max(eval_us)
            .max(self.last_valid_crsf.map_or(0, ValidCrsfStamps::latest_us));
        if req.timestamp_us > rx_us.saturating_add(COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US)
            || !is_fresh(
                eval_now_us,
                req.timestamp_us.min(rx_us),
                COMPANION_TIMEOUT_US,
            )
        {
            return Err(NetworkArmReject::ReplayOrStaleRequest);
        }

        let fresh_rc = self.fresh_rc_at(eval_now_us);
        if let Some(rc) = fresh_rc
            && !rc.arm_switch_active
        {
            return Err(NetworkArmReject::RcSwitchVeto);
        }

        if !req.clock_locked || !self.is_companion_heartbeat_fresh(eval_now_us) {
            return Err(NetworkArmReject::CompanionUnhealthyOrUnlocked);
        }

        if !self.seen_companion_disarm {
            return Err(NetworkArmReject::MissingPriorDisarmCommand);
        }

        if fresh_rc.is_some_and(|rc| rc.override_switch_active)
            || !self.has_fresh_neutral_companion_cmd(eval_now_us)
        {
            return Err(NetworkArmReject::SetpointNotNeutral);
        }

        if !req.vehicle_stationary {
            return Err(NetworkArmReject::VehicleNotStationary);
        }

        self.armed = true;
        self.armed_since_us = Some(eval_now_us);
        self.rc_launch_since_us = None;
        self.companion_launch_since_us = None;
        self.launch_since_us = None;
        self.launch_interrupted_at_us = None;
        self.pending_ground_rc_loss_p4 = false;
        self.pending_rc_companion_arm_check = false;
        self.has_launched = false;
        self.failsafe_started_us = None;
        self.legged_idle_since_us = is_legged_domain(domain).then_some(eval_now_us);
        self.legged_failsafe_from_companion_disarm = false;
        self.seen_companion_disarm = false;
        Ok(())
    }

    /// Feeds a decoded CRSF RC/link snapshot and updates the hardware pre-arm safety latch.
    pub fn update_crsf(&mut self, rc: CrsfInput) {
        let Some((domain, rc_policy)) = self.config else {
            self.disarm_now();
            self.seen_clean_disarm = false;
            return;
        };
        let legged = is_legged_domain(domain);
        let rc_latest_us = rc.latest_timestamp_us();
        let eval_now_us = self.last_step_us.unwrap_or(rc_latest_us).max(rc_latest_us);
        self.expire_stale_launch_sources(eval_now_us);
        let already_stale = !rc.is_fresh_at(eval_now_us);
        if rc.link_quality == 0 || !rc.has_finite_axes() || already_stale {
            if !legged && rc_policy == RcPolicy::Required && !self.has_launched {
                let latch_p4 = self.armed || self.pending_ground_rc_loss_p4;
                self.disarm_now();
                self.pending_ground_rc_loss_p4 = latch_p4;
            }
            self.rc_launch_since_us = None;
            self.seen_clean_disarm = false;
            self.last_valid_crsf = None;
            self.crsf = Some(rc);
            self.reconcile_launch_after_input(eval_now_us);
            return;
        }

        let connected_without_gap = matches!(
            self.last_valid_crsf,
            Some(prev)
                if is_fresh(rc.last_frame_us, prev.frame_us, CRSF_TIMEOUT_US)
                    && is_fresh(
                        rc.last_link_stats_us,
                        prev.link_stats_us,
                        prev.link_stats_timeout.as_us(),
                    )
        );
        let prev_override_idle = connected_without_gap
            && matches!(
                self.crsf,
                Some(prev)
                    if prev.arm_switch_active
                        && prev.override_switch_active
                        && !Self::rc_has_launch_demand(domain, &prev)
            );
        if !connected_without_gap {
            if !legged && rc_policy == RcPolicy::Required && !self.has_launched {
                let latch_p4 = self.armed || self.pending_ground_rc_loss_p4;
                self.disarm_now();
                self.pending_ground_rc_loss_p4 = latch_p4;
            }
            self.seen_clean_disarm = false;
        }

        let idle_propulsion = DomainManualControl::is_raw_propulsion_idle(domain, &rc);
        if !rc.arm_switch_active {
            let was_armed_legged = legged && self.armed;
            let latch_p4 = self.pending_ground_rc_loss_p4;
            self.disarm_now();
            self.pending_ground_rc_loss_p4 = latch_p4;
            self.seen_clean_disarm = idle_propulsion;
            if was_armed_legged {
                self.legged_rc_arm_low_latched = true;
            }
        } else if !self.armed {
            let can_command_at_arm =
                rc.override_switch_active || self.has_fresh_neutral_companion_command(eval_now_us);
            if self.seen_clean_disarm && idle_propulsion && can_command_at_arm {
                self.armed = true;
                self.armed_since_us = Some(eval_now_us);
                self.rc_launch_since_us = None;
                self.launch_since_us = None;
                self.launch_interrupted_at_us = None;
                self.pending_ground_rc_loss_p4 = false;
                self.pending_rc_companion_arm_check = !rc.override_switch_active;
                self.has_launched = false;
                self.failsafe_started_us = None;
                self.legged_idle_since_us = legged.then_some(eval_now_us);
                self.legged_failsafe_from_companion_disarm = false;
                self.seen_companion_disarm = false;
            } else {
                // Reject hot-switch boot/reconnect, non-neutral propulsion, missing/stale active
                // command source, or non-neutral companion setpoint; pilot must cycle
                // arm_switch_active back to false first.
                self.seen_clean_disarm = false;
            }
        }

        if self.armed && !legged {
            if rc.override_switch_active {
                if Self::rc_has_launch_demand(domain, &rc) {
                    self.rc_launch_since_us.get_or_insert(eval_now_us);
                } else {
                    self.rc_launch_since_us = None;
                    self.companion_launch_since_us =
                        self.companion_launch_since_us.map(|t| t.max(eval_now_us));
                }
            } else {
                self.rc_launch_since_us = None;
                if prev_override_idle {
                    self.companion_launch_since_us =
                        self.companion_launch_since_us.map(|t| t.max(eval_now_us));
                }
            }
        }

        self.last_valid_crsf = Some(ValidCrsfStamps::from_input(&rc));
        self.crsf = Some(rc);
        self.reconcile_launch_after_input(eval_now_us);
    }

    /// Test-only helper simulating an internal heartbeat timestamp `rx_us` on `CommandMux`.
    ///
    /// Production callers MUST refresh companion authority exclusively via
    /// [`Self::update_companion_command`] so bare transport `Ping`/`Hello` frames never hide a
    /// crashed companion command producer.
    #[cfg(test)]
    pub(crate) fn note_companion_heartbeat(&mut self, rx_us: u64) {
        let eval_now_us = self.last_step_us.unwrap_or(rx_us).max(rx_us);
        self.expire_stale_launch_sources(eval_now_us);
        self.last_companion_rx_us = Some(rx_us);
        self.last_companion_heartbeat_us = Some(rx_us);
        self.reconcile_launch_after_input(eval_now_us);
    }

    /// Converts inbound wire `CompanionCommand` into `bbcore`'s internal command representation at
    /// MCU monotonic timestamp `rx_us`, preserving the producer's `200_000 us`
    /// (`COMPANION_TIMEOUT_US`) expiry timestamp (`producer_mcu_us`, clamping only up to
    /// `COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US` = `2_000 us` past `rx_us` and dropping any
    /// timestamp beyond that tolerance without refreshing companion state) and adding relative
    /// `source_age_us` so pre-reboot and relayed stick samples expire at exact `300_000 us`
    /// (`TELEOP_DEADMAN_US`) stick age.
    pub fn update_companion_command(&mut self, rx_us: u64, cmd: CompanionCommand) {
        let Some((domain, _)) = self.config else {
            self.disarm_now();
            self.seen_clean_disarm = false;
            return;
        };
        let eval_now_us = self.last_step_us.unwrap_or(rx_us).max(rx_us);
        self.expire_stale_launch_sources(eval_now_us);
        if cmd.producer_mcu_us > rx_us.saturating_add(COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US) {
            self.reconcile_launch_after_input(eval_now_us);
            return;
        }
        let producer_ts = cmd.producer_mcu_us.min(rx_us);
        let intent = CompanionIntent::from_wire(domain, cmd.mode);
        let stored_cmd = StampedCompanionCmd {
            producer_ts_us: producer_ts,
            source_age_us: cmd.source_age_us,
            intent,
        };

        self.last_companion_rx_us = Some(rx_us);
        self.last_companion_heartbeat_us = Some(producer_ts);
        if !self.armed
            && matches!(
                intent,
                CompanionIntent::Autonomous(AutonomousAction::Disarm)
            )
        {
            self.seen_companion_disarm = true;
        }

        let new_launch_active = !is_legged_domain(domain)
            && is_fresh(rx_us, producer_ts, COMPANION_TIMEOUT_US)
            && match intent {
                CompanionIntent::Teleop(vel) => {
                    stored_cmd.is_source_fresh(rx_us, TELEOP_DEADMAN_US)
                        && Self::velocity_has_launch_demand(domain, &vel)
                }
                CompanionIntent::Autonomous(AutonomousAction::Velocity(vel)) => {
                    stored_cmd.is_source_fresh(rx_us, COMPANION_TIMEOUT_US)
                        && Self::velocity_has_launch_demand(domain, &vel)
                }
                CompanionIntent::Autonomous(
                    AutonomousAction::HoldPosition
                    | AutonomousAction::Disarm
                    | AutonomousAction::LeggedJointTargets(_)
                    | AutonomousAction::BellyFlopPerch,
                )
                | CompanionIntent::Invalid => false,
            };
        if new_launch_active {
            self.companion_launch_since_us.get_or_insert(eval_now_us);
        } else {
            self.companion_launch_since_us = None;
        }

        self.last_companion_cmd = Some(stored_cmd);
        self.reconcile_launch_after_input(eval_now_us);
    }

    /// Evaluates the 1 kHz 4-state safety multiplexer at MCU monotonic timestamp `now_us`.
    pub fn step(&mut self, now_us: u64) -> MuxOutput {
        self.step_inner(now_us, true)
    }

    /// Evaluates the 1 kHz 4-state safety multiplexer for paired [`crate::legged::LeggedPostureSupervisor`]
    /// stepping, deferring the `10 s` legged idle timer to [`Self::update_legged_effective_idle`] so
    /// denied `P1` stand attempts and masked-out `P3` joint masks still count as idle.
    pub(crate) fn step_for_legged_supervisor(&mut self, now_us: u64) -> MuxOutput {
        self.step_inner(now_us, false)
    }

    /// Applies the single `10 s` (`GROUND_IDLE_DISARM_US`) legged idle auto-disarm timer based on
    /// effective supervisor activity (`ArmedIdle` vs active `Standing`/`CompanionActive`/`Crouching`).
    /// Returns `true` if the timeout expired and disarmed the multiplexer on this tick.
    pub(crate) fn update_legged_effective_idle(
        &mut self,
        effectively_idle: bool,
        now_us: u64,
    ) -> bool {
        if !self.armed {
            return false;
        }
        if effectively_idle {
            let idle_since = *self.legged_idle_since_us.get_or_insert(now_us);
            if !is_fresh(now_us, idle_since, GROUND_IDLE_DISARM_US) {
                self.disarm_now();
                self.seen_clean_disarm = false;
                return true;
            }
            false
        } else {
            self.legged_idle_since_us = None;
            false
        }
    }

    /// Reconciles `MuxOutput` and `active_authority` after a supervisor-requested fault/mismatch
    /// disarm (`note_legged_crouch_disarm`) before reporting state to callers. Also disarms any
    /// mismatched rigid mux if still armed.
    pub(crate) fn disarmed_fault_output(&mut self) -> MuxOutput {
        if self.armed {
            self.disarm_now();
            self.seen_clean_disarm = false;
        }
        let command = MuxCommand::McuFailsafe(FailsafeAction::Disarm);
        let authority = command.authority();
        if authority != self.active_authority {
            self.active_authority = authority;
            self.transitions.total = self.transitions.total.saturating_add(1);
            self.transitions.to_mcu_failsafe = self.transitions.to_mcu_failsafe.saturating_add(1);
        }
        self.teleop_deadman_active = false;
        MuxOutput {
            armed: false,
            has_launched: false,
            command,
        }
    }

    fn step_inner(&mut self, now_us: u64, apply_legged_idle_timer: bool) -> MuxOutput {
        self.last_step_us = Some(now_us);
        let Some((domain, rc_policy)) = self.config else {
            self.disarm_now();
            self.seen_clean_disarm = false;
            self.active_authority = ControlAuthority::McuFailsafe;
            self.teleop_deadman_active = false;
            return MuxOutput {
                armed: false,
                has_launched: false,
                command: MuxCommand::McuFailsafe(FailsafeAction::Disarm),
            };
        };
        let legged = is_legged_domain(domain);
        self.expire_stale_launch_sources(now_us);
        self.launch_interrupted_at_us = None;

        let fresh_crsf = self.fresh_rc_at(now_us);
        if fresh_crsf.is_none() {
            self.rc_launch_since_us = None;
            self.seen_clean_disarm = false;
            self.last_valid_crsf = None;
        }

        let forced_ground_rc_p4 = core::mem::take(&mut self.pending_ground_rc_loss_p4);
        let check_rc_companion_arm = core::mem::take(&mut self.pending_rc_companion_arm_check);
        if check_rc_companion_arm && self.armed && !self.has_fresh_neutral_companion_command(now_us)
        {
            self.disarm_now();
            self.seen_clean_disarm = false;
        }
        let companion_allowed = !forced_ground_rc_p4
            && (!self.armed || fresh_crsf.is_some() || rc_policy == RcPolicy::Optional);

        let candidate = if let Some(rc) =
            fresh_crsf.filter(|rc| rc.override_switch_active && !forced_ground_rc_p4)
        {
            CandidateCmd::DirectCrsf(rc)
        } else if companion_allowed {
            let heartbeat_fresh = matches!(
                self.last_companion_heartbeat_us,
                Some(hb_us) if is_fresh(now_us, hb_us, COMPANION_TIMEOUT_US)
            );
            match self.last_companion_cmd {
                Some(cmd) if heartbeat_fresh => match cmd.intent {
                    CompanionIntent::Teleop(velocity) => {
                        if cmd.is_source_fresh(now_us, TELEOP_DEADMAN_US) {
                            CandidateCmd::CompanionTeleop {
                                velocity,
                                deadman_active: false,
                            }
                        } else {
                            self.companion_launch_since_us = None;
                            CandidateCmd::CompanionTeleop {
                                velocity: VelocitySetpoint::ZERO,
                                deadman_active: true,
                            }
                        }
                    }
                    CompanionIntent::Autonomous(AutonomousAction::Disarm)
                        if cmd.is_source_fresh(now_us, COMPANION_TIMEOUT_US) =>
                    {
                        if self.armed && (legged || self.has_launched) {
                            CandidateCmd::McuFailsafe {
                                from_companion_disarm: true,
                            }
                        } else {
                            CandidateCmd::CompanionAutonomous(AutonomousAction::Disarm)
                        }
                    }
                    CompanionIntent::Autonomous(action)
                        if cmd.is_source_fresh(now_us, COMPANION_TIMEOUT_US) =>
                    {
                        CandidateCmd::CompanionAutonomous(action)
                    }
                    CompanionIntent::Autonomous(_) | CompanionIntent::Invalid => {
                        self.companion_launch_since_us = None;
                        CandidateCmd::McuFailsafe {
                            from_companion_disarm: false,
                        }
                    }
                },
                _ => {
                    self.companion_launch_since_us = None;
                    CandidateCmd::McuFailsafe {
                        from_companion_disarm: false,
                    }
                }
            }
        } else {
            CandidateCmd::McuFailsafe {
                from_companion_disarm: false,
            }
        };

        let command = match candidate {
            CandidateCmd::DirectCrsf(rc) => {
                self.failsafe_started_us = None;
                if self.rc_launch_since_us.is_none() {
                    self.companion_launch_since_us =
                        self.companion_launch_since_us.map(|t| t.max(now_us));
                }
                MuxCommand::DirectCrsfOverride(rc)
            }
            CandidateCmd::CompanionTeleop {
                velocity,
                deadman_active,
            } => {
                self.failsafe_started_us = None;
                MuxCommand::CompanionTeleop {
                    velocity,
                    deadman_active,
                }
            }
            CandidateCmd::CompanionAutonomous(AutonomousAction::Disarm) => {
                self.disarm_now();
                self.seen_clean_disarm = false;
                self.seen_companion_disarm = true;
                MuxCommand::CompanionAutonomous(AutonomousAction::Disarm)
            }
            CandidateCmd::CompanionAutonomous(action) => {
                self.failsafe_started_us = None;
                MuxCommand::CompanionAutonomous(action)
            }
            CandidateCmd::McuFailsafe {
                from_companion_disarm,
            } => {
                if !self.armed {
                    MuxCommand::McuFailsafe(FailsafeAction::Disarm)
                } else if legged {
                    self.legged_failsafe_from_companion_disarm |= from_companion_disarm;
                    MuxCommand::McuFailsafe(FailsafeAction::CrouchSafe)
                } else if !self.has_launched {
                    self.disarm_now();
                    self.seen_clean_disarm = false;
                    MuxCommand::McuFailsafe(FailsafeAction::Disarm)
                } else {
                    let start_us = *self.failsafe_started_us.get_or_insert(now_us);
                    let timeout_us = FailsafeAction::timeout_us_for_domain(domain);
                    if is_fresh(now_us, start_us, timeout_us) {
                        MuxCommand::McuFailsafe(FailsafeAction::post_launch_for_domain(domain))
                    } else {
                        self.disarm_now();
                        self.seen_clean_disarm = false;
                        if from_companion_disarm {
                            self.seen_companion_disarm = true;
                        }
                        MuxCommand::McuFailsafe(FailsafeAction::Disarm)
                    }
                }
            }
        };

        if legged {
            self.has_launched = false;
            if apply_legged_idle_timer && self.armed {
                let is_idle_legged = match command {
                    MuxCommand::CompanionAutonomous(
                        AutonomousAction::BellyFlopPerch | AutonomousAction::HoldPosition,
                    ) => true,
                    MuxCommand::CompanionAutonomous(AutonomousAction::LeggedJointTargets(t)) => {
                        t.active_mask == 0
                    }
                    MuxCommand::DirectCrsfOverride(rc) => {
                        domain == VehicleDomain::Biped || !rc.aux_posture_stand
                    }
                    MuxCommand::McuFailsafe(FailsafeAction::CrouchSafe) => false,
                    _ => true,
                };
                if is_idle_legged {
                    let idle_since = *self.legged_idle_since_us.get_or_insert(now_us);
                    if !is_fresh(now_us, idle_since, GROUND_IDLE_DISARM_US) {
                        self.disarm_now();
                        self.seen_clean_disarm = false;
                    }
                } else {
                    self.legged_idle_since_us = None;
                }
            }
        } else if self.armed
            && !self.has_launched
            && let Some(armed_since_us) = self.armed_since_us
        {
            let source_launch_since_us = match command {
                MuxCommand::DirectCrsfOverride(_) => self.rc_launch_since_us,
                MuxCommand::CompanionTeleop {
                    deadman_active: false,
                    ..
                }
                | MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(_)) => {
                    self.companion_launch_since_us
                }
                _ => None,
            };
            let active_launch_since_us = match source_launch_since_us {
                Some(src_since_us) => {
                    let eff_src = src_since_us.max(armed_since_us);
                    let merged = match self.launch_since_us {
                        Some(prev_us) => prev_us.min(eff_src),
                        None => eff_src,
                    };
                    self.launch_since_us = Some(merged);
                    Some(merged)
                }
                None => {
                    self.launch_since_us = None;
                    None
                }
            };
            if let Some(since_us) = active_launch_since_us
                && now_us.saturating_sub(since_us) >= LAUNCH_DWELL_US
            {
                self.has_launched = true;
            }

            if !self.has_launched && !is_fresh(now_us, armed_since_us, GROUND_IDLE_DISARM_US) {
                self.disarm_now();
                self.seen_clean_disarm = false;
            }
        }

        let authority = command.authority();
        if authority != self.active_authority {
            self.active_authority = authority;
            self.transitions.total = self.transitions.total.saturating_add(1);
            match authority {
                ControlAuthority::DirectCrsfOverride => {
                    self.transitions.to_direct_crsf_override =
                        self.transitions.to_direct_crsf_override.saturating_add(1);
                }
                ControlAuthority::CompanionTeleop => {
                    self.transitions.to_companion_teleop =
                        self.transitions.to_companion_teleop.saturating_add(1);
                }
                ControlAuthority::CompanionAutonomous => {
                    self.transitions.to_companion_autonomous =
                        self.transitions.to_companion_autonomous.saturating_add(1);
                }
                ControlAuthority::McuFailsafe => {
                    self.transitions.to_mcu_failsafe =
                        self.transitions.to_mcu_failsafe.saturating_add(1);
                }
            }
        }

        let deadman_active = command.teleop_deadman_active();
        if deadman_active && !self.teleop_deadman_active {
            self.transitions.teleop_deadman_activations = self
                .transitions
                .teleop_deadman_activations
                .saturating_add(1);
        }
        self.teleop_deadman_active = deadman_active;

        MuxOutput {
            armed: self.armed,
            has_launched: self.has_launched,
            command,
        }
    }
}

/// Polls `primary` (a sensor sample or fallback timer future) to completion while
/// concurrently polling `next_wake()` (`RC_MUX_WAKE.wait()`) and invoking `on_wake()` immediately
/// whenever an RC continuity/override event arrives, without dropping or restarting `primary`.
pub async fn await_step_servicing_rc<P, W, WFut, F>(
    primary: P,
    mut next_wake: W,
    mut on_wake: F,
) -> P::Output
where
    P: core::future::Future,
    W: FnMut() -> WFut,
    WFut: core::future::Future<Output = ()>,
    F: FnMut(),
{
    let mut primary = core::pin::pin!(primary);
    loop {
        let mut wake_fut = core::pin::pin!(next_wake());
        let step = core::future::poll_fn(|cx| {
            if let core::task::Poll::Ready(out) = primary.as_mut().poll(cx) {
                return core::task::Poll::Ready(Some(out));
            }
            if wake_fut.as_mut().poll(cx).is_ready() {
                return core::task::Poll::Ready(None);
            }
            core::task::Poll::Pending
        })
        .await;
        match step {
            Some(out) => return out,
            None => on_wake(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rc_frame(
        last_frame_us: u64,
        link_quality: u8,
        arm_switch_active: bool,
        override_switch_active: bool,
        throttle_norm: f32,
    ) -> CrsfInput {
        CrsfInput {
            last_frame_us,
            last_link_stats_us: last_frame_us,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality,
            arm_switch_active,
            override_switch_active,
            aux_posture_stand: false,
            roll_norm: 0.25,
            pitch_norm: -0.25,
            yaw_norm: 0.1,
            throttle_norm,
        }
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn hardware_crsf_override_priority_and_150ms_microsecond_boundaries() {
        let mut mux = CommandMux::new();
        let expected_teleop = VelocitySetpoint {
            vx_m_s: 1.5,
            vy_m_s: -0.5,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.3,
        };
        let teleop_cmd = CompanionCommand {
            seq: 1,
            mcu_session_nonce: 1,
            producer_mcu_us: 1_000_000,
            source_age_us: 0,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: expected_teleop.vx_m_s,
                vy_m_s: expected_teleop.vy_m_s,
                vz_m_s: expected_teleop.vz_m_s,
                yaw_rate_rad_s: expected_teleop.yaw_rate_rad_s,
            },
        };
        let rc = rc_frame(1_000_000, 99, false, true, 0.0);
        mux.update_companion_command(1_000_000, teleop_cmd);
        mux.update_crsf(rc);

        // 149_999 us and 150_000 us remain in DirectCrsfOverride, preempting CompanionTeleop
        for &now_us in &[1_149_999u64, 1_150_000u64] {
            let out = mux.step(now_us);
            assert_eq!(out.authority(), ControlAuthority::DirectCrsfOverride);
            assert_eq!(out.command, MuxCommand::DirectCrsfOverride(rc));
        }

        // At 150_001 us, CRSF override expires and falls through to fresh CompanionTeleop
        let out_expired = mux.step(1_150_001);
        assert_eq!(out_expired.authority(), ControlAuthority::CompanionTeleop);
        assert_eq!(
            out_expired.command,
            MuxCommand::CompanionTeleop {
                velocity: expected_teleop,
                deadman_active: false,
            }
        );

        // Zero link quality never activates DirectCrsfOverride even at 0 us age
        mux.update_crsf(rc_frame(1_150_001, 0, false, true, 0.0));
        let out_zero_lq = mux.step(1_150_001);
        assert_eq!(out_zero_lq.authority(), ControlAuthority::CompanionTeleop);
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn companion_200ms_heartbeat_failsafe_and_300ms_teleop_deadman_boundaries() {
        let mut mux = CommandMux::new();
        let expected_teleop = VelocitySetpoint {
            vx_m_s: 2.2,
            vy_m_s: -0.8,
            vz_m_s: 0.1,
            yaw_rate_rad_s: -0.4,
        };
        let live_teleop = CompanionMode::TeleopVelocity {
            vx_m_s: expected_teleop.vx_m_s,
            vy_m_s: expected_teleop.vy_m_s,
            vz_m_s: expected_teleop.vz_m_s,
            yaw_rate_rad_s: expected_teleop.yaw_rate_rad_s,
        };

        // Operator TeleopVelocity stamped at t = 1_000_000; companion link stays alive via heartbeats.
        mux.update_companion_command(
            1_000_000,
            CompanionCommand {
                seq: 7,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_000_000,
                source_age_us: 0,
                mode: live_teleop,
            },
        );
        mux.note_companion_heartbeat(1_150_000);
        mux.note_companion_heartbeat(1_250_000);

        // At 299_999 us and 300_000 us command age (heartbeat age 49_999 / 50_000 us <= 200_000 us):
        // passes live commanded velocity with deadman inactive.
        for &now_us in &[1_299_999u64, 1_300_000u64] {
            let out = mux.step(now_us);
            assert_eq!(out.authority(), ControlAuthority::CompanionTeleop);
            assert_eq!(
                out.command,
                MuxCommand::CompanionTeleop {
                    velocity: expected_teleop,
                    deadman_active: false,
                }
            );
            assert!(!out.teleop_deadman_active());
        }
        assert_eq!(mux.transitions().teleop_deadman_activations, 0);

        // At 300_001 us command age (heartbeat age 50_001 us <= 200_000 us):
        // remains in CompanionTeleop with clamped zero velocity.
        let out_deadman = mux.step(1_300_001);
        assert_eq!(out_deadman.authority(), ControlAuthority::CompanionTeleop);
        assert_eq!(
            out_deadman.command,
            MuxCommand::CompanionTeleop {
                velocity: VelocitySetpoint::ZERO,
                deadman_active: true,
            }
        );
        assert!(out_deadman.teleop_deadman_active());
        assert_eq!(mux.transitions().teleop_deadman_activations, 1);

        // Companion heartbeat at 1_250_000 remains fresh at +199_999 and +200_000 us (1_449_999 / 1_450_000)
        for &now_us in &[1_449_999u64, 1_450_000u64] {
            let out = mux.step(now_us);
            assert_eq!(out.authority(), ControlAuthority::CompanionTeleop);
            assert_eq!(
                out.command,
                MuxCommand::CompanionTeleop {
                    velocity: VelocitySetpoint::ZERO,
                    deadman_active: true,
                }
            );
            assert!(out.teleop_deadman_active());
        }

        // At +200_001 us companion heartbeat age (1_450_001), transitions to McuFailsafe (Disarm while disarmed)
        let out_failsafe = mux.step(1_450_001);
        assert_eq!(out_failsafe.authority(), ControlAuthority::McuFailsafe);
        assert_eq!(
            out_failsafe.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );
        assert!(!out_failsafe.teleop_deadman_active());

        // AutonomousVelocity enforces strict 200_000 us command age even if heartbeat stays fresh
        let auto_mode = CompanionMode::AutonomousVelocity {
            vx_m_s: 3.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        mux.update_companion_command(
            2_000_000,
            CompanionCommand {
                seq: 8,
                mcu_session_nonce: 1,
                producer_mcu_us: 2_000_000,
                source_age_us: 0,
                mode: auto_mode,
            },
        );
        mux.note_companion_heartbeat(2_150_000);
        assert_eq!(
            mux.step(2_199_999).authority(),
            ControlAuthority::CompanionAutonomous
        );
        assert_eq!(
            mux.step(2_200_000).authority(),
            ControlAuthority::CompanionAutonomous
        );
        let auto_stale = mux.step(2_200_001);
        assert_eq!(auto_stale.authority(), ControlAuthority::McuFailsafe);
        assert_eq!(
            auto_stale.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );

        // Future / corrupted timestamps beyond tolerance are rejected rather than clamped fresh
        mux.update_companion_command(
            3_000_000,
            CompanionCommand {
                seq: 9,
                mcu_session_nonce: 1,
                producer_mcu_us: u64::MAX,
                source_age_us: 0,
                mode: auto_mode,
            },
        );
        assert_eq!(
            mux.step(3_000_000).authority(),
            ControlAuthority::McuFailsafe
        );
        assert_eq!(
            mux.step(3_200_001).authority(),
            ControlAuthority::McuFailsafe
        );
        mux.note_companion_heartbeat(u64::MAX);
        assert_eq!(
            mux.step(3_200_100).authority(),
            ControlAuthority::McuFailsafe
        );
    }

    // spec: crsf-mux / Bounded future-timestamp tolerance and rejection on CommandMux
    #[test]
    fn future_stamped_commands_and_arm_requests_obey_2ms_tolerance_and_ignore_policy() {
        let auto_vel = CompanionMode::AutonomousVelocity {
            vx_m_s: 1.5,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };

        // 1. Reset mux: exact +2_001 us and literal #88 pre-reset (601_059_724 vs 150_000) are
        //    rejected without refreshing companion liveness or setting seen_companion_disarm.
        let mut reset_mux =
            CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        reset_mux.update_companion_command(
            150_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 601_059_724,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        assert_eq!(
            reset_mux.step(150_000).authority(),
            ControlAuthority::McuFailsafe
        );

        reset_mux.update_companion_command(
            150_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 152_001,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        assert_eq!(
            reset_mux.step(150_000).authority(),
            ControlAuthority::McuFailsafe
        );

        // Exact +2_000 us boundary clamps to rx_us (150_000) and obeys normal 200_000 us expiry.
        reset_mux.update_companion_command(
            150_000,
            CompanionCommand {
                seq: 3,
                mcu_session_nonce: 1,
                producer_mcu_us: 152_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        assert_eq!(
            reset_mux.step(150_000).authority(),
            ControlAuthority::CompanionAutonomous
        );
        assert_eq!(
            reset_mux.step(350_000).authority(),
            ControlAuthority::CompanionAutonomous
        );
        assert_eq!(
            reset_mux.step(350_001).authority(),
            ControlAuthority::McuFailsafe
        );
        // Prior rejected Disarmed at seq 2 must NOT have set seen_companion_disarm!
        reset_mux.update_companion_command(
            400_000,
            CompanionCommand {
                seq: 4,
                mcu_session_nonce: 1,
                producer_mcu_us: 400_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        assert_eq!(
            reset_mux.request_network_arm(
                400_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 400_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            ),
            Err(NetworkArmReject::MissingPriorDisarmCommand)
        );

        // 2. Mid-session ignore policy: a previously fresh command at t = 1_000_000 receives a
        //    future-stamped command (+2_001 us) at rx_us = 1_150_000. It neither aborts immediately
        //    nor refreshes liveness: authority stays active through 1_200_000 and enters failsafe
        //    at exact 1_200_001 (200_001 us after the last accepted stamp).
        let mut mid_mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
        mid_mux.update_companion_command(
            1_000_000,
            CompanionCommand {
                seq: 10,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_000_000,
                source_age_us: 0,
                mode: auto_vel,
            },
        );
        assert_eq!(
            mid_mux.step(1_000_000).authority(),
            ControlAuthority::CompanionAutonomous
        );
        mid_mux.update_companion_command(
            1_150_000,
            CompanionCommand {
                seq: 11,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_152_001,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        assert_eq!(
            mid_mux.step(1_150_000).command,
            MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(VelocitySetpoint {
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            }))
        );
        assert_eq!(
            mid_mux.step(1_200_000).authority(),
            ControlAuthority::CompanionAutonomous
        );
        assert_eq!(
            mid_mux.step(1_200_001).authority(),
            ControlAuthority::McuFailsafe
        );

        // 3. Overflow-safe saturating_add check near u64::MAX:
        let mut max_mux = CommandMux::new();
        max_mux.update_companion_command(
            u64::MAX - 500,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: u64::MAX,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        assert_eq!(
            max_mux.step(u64::MAX - 500).authority(),
            ControlAuthority::CompanionAutonomous
        );

        // 4. request_network_arm: exact +2_001 us rejected with ReplayOrStaleRequest, exact +2_000 us accepted.
        let mut arm_mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
        arm_mux.update_companion_command(
            1_000_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_000_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        let _ = arm_mux.step(1_000_000);
        arm_mux.update_companion_command(
            1_010_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_010_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        let _ = arm_mux.step(1_010_000);
        assert_eq!(
            arm_mux.request_network_arm(
                1_010_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 1_012_001,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            ),
            Err(NetworkArmReject::ReplayOrStaleRequest)
        );
        assert!(!arm_mux.is_armed());
        assert_eq!(
            arm_mux.request_network_arm(
                1_010_000,
                NetworkArmRequest {
                    seq: 2,
                    timestamp_us: 1_012_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            ),
            Ok(())
        );
        assert!(arm_mux.is_armed());
        assert!(!arm_mux.has_launched());

        // 5. Rejected future-stamped velocity commands must NOT start launch demand!
        for step in 0..8_u64 {
            let rx_t = 1_020_000 + step * 100_000;
            // Keep valid neutral HoldPosition alive while injecting future-stamped launch velocity.
            arm_mux.update_companion_command(
                rx_t,
                CompanionCommand {
                    seq: 10 + (step as u32) * 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: rx_t,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            );
            arm_mux.update_companion_command(
                rx_t,
                CompanionCommand {
                    seq: 11 + (step as u32) * 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: rx_t + 2_001,
                    source_age_us: 0,
                    mode: auto_vel,
                },
            );
            let out = arm_mux.step(rx_t);
            assert_eq!(
                out.command,
                MuxCommand::CompanionAutonomous(AutonomousAction::HoldPosition)
            );
            assert!(!out.has_launched);
        }
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn prearm_safety_latch_blocks_hot_switch_raised_throttle_and_reconnect() {
        let mut mux = CommandMux::new();

        // 1. Power-on with arm switch already ON at zero throttle -> stays disarmed
        mux.update_crsf(rc_frame(100_000, 99, true, true, 0.0));
        assert!(!mux.step(100_000).armed);

        // 2. Disarm switch OFF, but throttle above 0.05 (0.050_1) -> still not clean disarm
        mux.update_crsf(rc_frame(120_000, 99, false, true, 0.050_1));
        assert!(!mux.step(120_000).armed);
        mux.update_crsf(rc_frame(140_000, 99, true, true, 0.0));
        assert!(!mux.step(140_000).armed);

        // 3. NaN and negative throttle never clear pre-arm latch
        mux.update_crsf(rc_frame(150_000, 99, false, true, f32::NAN));
        mux.update_crsf(rc_frame(155_000, 99, true, true, 0.0));
        assert!(!mux.step(155_000).armed);
        mux.update_crsf(rc_frame(160_000, 99, false, true, -0.01));
        mux.update_crsf(rc_frame(165_000, 99, true, true, 0.0));
        assert!(!mux.step(165_000).armed);

        // 4. Clean disarm at exact 0.05 boundary, followed by hot-throttle arm attempt (0.20):
        // must reject arm AND require re-cycling arm switch back to false before arming!
        mux.update_crsf(rc_frame(180_000, 99, false, true, 0.05));
        assert!(mux.seen_clean_disarm());
        mux.update_crsf(rc_frame(200_000, 99, true, true, 0.20));
        assert!(!mux.step(200_000).armed);
        mux.update_crsf(rc_frame(220_000, 99, true, true, 0.0));
        assert!(!mux.step(220_000).armed);

        // 5. Clean disarm at 0.05 + arm at 0.05 -> latches armed = true, stays armed as throttle rises
        mux.update_crsf(rc_frame(240_000, 99, false, true, 0.05));
        assert!(!mux.step(240_000).armed);
        mux.update_crsf(rc_frame(260_000, 99, true, true, 0.05));
        assert!(mux.step(260_000).armed);
        mux.update_crsf(rc_frame(280_000, 99, true, true, 0.85));
        assert!(mux.step(280_000).armed);

        // 6. Pre-launch Companion Disarmed mode forces output armed == false when not overriding
        mux.update_companion_command(
            290_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 290_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        mux.update_crsf(rc_frame(290_000, 99, true, false, 0.0));
        let disarmed_mode_out = mux.step(290_000);
        assert_eq!(
            disarmed_mode_out.authority(),
            ControlAuthority::CompanionAutonomous
        );
        assert!(!disarmed_mode_out.armed);

        // 7. CRSF link outage (> 150_000 us gap) + reconnect with arm_switch_active == true stays disarmed
        mux.update_crsf(rc_frame(440_001, 99, true, true, 0.0));
        assert!(!mux.step(440_001).armed);

        // Re-arm cleanly, then flip arm_switch_active == false -> disarms immediately
        mux.update_crsf(rc_frame(460_000, 99, false, true, 0.0));
        mux.update_crsf(rc_frame(480_000, 99, true, true, 0.0));
        assert!(mux.step(480_000).armed);
        mux.update_crsf(rc_frame(500_000, 99, false, true, 0.5));
        assert!(!mux.step(500_000).armed);
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn companion_disarm_clears_latches_across_heartbeat_expiry_until_idle_switch_cycle() {
        let mut mux = CommandMux::new();

        // 1. Clean RC arm at idle throttle with override OFF and active HoldPosition companion command
        mux.update_companion_command(
            0,
            CompanionCommand {
                seq: 0,
                mcu_session_nonce: 1,
                producer_mcu_us: 0,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        mux.update_crsf(rc_frame(0, 99, false, false, 0.0));
        assert!(!mux.step(0).armed);
        mux.update_crsf(rc_frame(1_000, 99, true, false, 0.0));
        assert!(mux.step(1_000).armed);
        assert!(mux.is_armed());

        // 2. Effective pre-launch companion Disarmed at 2_000 us clears both armed and seen_clean_disarm latches
        mux.update_companion_command(
            2_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 2_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        let disarmed_out = mux.step(2_000);
        assert_eq!(
            disarmed_out.authority(),
            ControlAuthority::CompanionAutonomous
        );
        assert_eq!(
            disarmed_out.command,
            MuxCommand::CompanionAutonomous(AutonomousAction::Disarm)
        );
        assert!(!disarmed_out.armed);
        assert!(!mux.is_armed());
        assert!(!mux.seen_clean_disarm());

        // 3. Pilot holds RC arm switch HIGH across continuous healthy RC frames through 202_000 us
        for &t_us in &[50_000u64, 100_000, 150_000, 200_000, 202_000] {
            mux.update_crsf(rc_frame(t_us, 99, true, false, 0.0));
            let out = mux.step(t_us);
            assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
            assert!(!out.armed, "must remain disarmed at {t_us} us");
        }

        // 4. At 202_001 us, companion heartbeat expires into McuFailsafe / Disarm:
        // output MUST stay disarmed rather than silently re-arming from the held RC switch!
        mux.update_crsf(rc_frame(202_001, 99, true, false, 0.0));
        let failsafe_out = mux.step(202_001);
        assert_eq!(failsafe_out.authority(), ControlAuthority::McuFailsafe);
        assert_eq!(
            failsafe_out.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );
        assert!(!failsafe_out.armed);

        // Even flipping override ON while still holding arm switch HIGH stays disarmed
        mux.update_crsf(rc_frame(210_000, 99, true, true, 0.0));
        let ovr_still_disarmed = mux.step(210_000);
        assert_eq!(
            ovr_still_disarmed.authority(),
            ControlAuthority::DirectCrsfOverride
        );
        assert!(!ovr_still_disarmed.armed);

        // 5. Fresh idle switch cycle (arm=false, thr<=0.05 -> arm=true, thr<=0.05) re-arms cleanly
        mux.update_crsf(rc_frame(220_000, 99, false, true, 0.0));
        assert!(!mux.step(220_000).armed);
        mux.update_crsf(rc_frame(230_000, 99, true, true, 0.0));
        let rearmed = mux.step(230_000);
        assert!(rearmed.armed);

        // 6. While P1 DirectCrsfOverride is active, an un-selected companion Disarmed command
        // must NOT clear the pilot's hardware manual override arm state.
        mux.update_companion_command(
            235_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 235_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        let p1_protected = mux.step(235_000);
        assert_eq!(
            p1_protected.authority(),
            ControlAuthority::DirectCrsfOverride
        );
        assert!(p1_protected.armed);
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn table_driven_authority_lifecycle_and_transition_counts_match_hand_derived_states() {
        #[derive(Clone, Copy)]
        enum Inp {
            Rc(u8, bool, bool, f32),
            Teleop(u64, f32),
            AutoVel(f32),
            AutoDisarm,
            Touchdown,
        }

        const fn tr(
            total: u32,
            crsf: u32,
            teleop: u32,
            auto: u32,
            fs: u32,
            dm: u32,
        ) -> MuxTransitions {
            MuxTransitions {
                total,
                to_direct_crsf_override: crsf,
                to_companion_teleop: teleop,
                to_companion_autonomous: auto,
                to_mcu_failsafe: fs,
                teleop_deadman_activations: dm,
            }
        }

        const fn cmd_rc(now_us: u64, lq: u8, arm: bool, ovr: bool, thr: f32) -> MuxCommand {
            MuxCommand::DirectCrsfOverride(CrsfInput {
                last_frame_us: now_us,
                last_link_stats_us: now_us,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: lq,
                arm_switch_active: arm,
                override_switch_active: ovr,
                aux_posture_stand: false,
                roll_norm: 0.25,
                pitch_norm: -0.25,
                yaw_norm: 0.1,
                throttle_norm: thr,
            })
        }

        const fn cmd_teleop(vx: f32, vy: f32, vz: f32, yaw: f32, deadman: bool) -> MuxCommand {
            MuxCommand::CompanionTeleop {
                velocity: VelocitySetpoint {
                    vx_m_s: vx,
                    vy_m_s: vy,
                    vz_m_s: vz,
                    yaw_rate_rad_s: yaw,
                },
                deadman_active: deadman,
            }
        }

        const fn cmd_auto_vel(vx: f32, vy: f32, vz: f32, yaw: f32) -> MuxCommand {
            MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(VelocitySetpoint {
                vx_m_s: vx,
                vy_m_s: vy,
                vz_m_s: vz,
                yaw_rate_rad_s: yaw,
            }))
        }

        const fn cmd_fs(action: FailsafeAction) -> MuxCommand {
            MuxCommand::McuFailsafe(action)
        }

        // Hand-derived expectation row:
        // (label, now_us, inputs, armed, launched, full MuxCommand payload, transitions)
        type Row<'a> = (
            &'a str,
            u64,
            &'a [Inp],
            bool,
            bool,
            MuxCommand,
            MuxTransitions,
        );

        let run_table = |rows: &[Row<'_>]| {
            let mut mux = CommandMux::new();
            let mut seq = 1u32;
            for &(label, now_us, inputs, armed, launched, exp_cmd, exp_tr) in rows {
                for &inp in inputs {
                    match inp {
                        Inp::Rc(lq, a, o, t) => mux.update_crsf(rc_frame(now_us, lq, a, o, t)),
                        Inp::Teleop(source_age_us, vx) => {
                            mux.update_companion_command(
                                now_us,
                                CompanionCommand {
                                    seq,
                                    mcu_session_nonce: 1,
                                    producer_mcu_us: now_us,
                                    source_age_us,
                                    mode: CompanionMode::TeleopVelocity {
                                        vx_m_s: vx,
                                        vy_m_s: -0.2,
                                        vz_m_s: 0.0,
                                        yaw_rate_rad_s: 0.1,
                                    },
                                },
                            );
                            seq += 1;
                        }
                        Inp::AutoVel(vx) => {
                            mux.update_companion_command(
                                now_us,
                                CompanionCommand {
                                    seq,
                                    mcu_session_nonce: 1,
                                    producer_mcu_us: now_us,
                                    source_age_us: 0,
                                    mode: CompanionMode::AutonomousVelocity {
                                        vx_m_s: vx,
                                        vy_m_s: 0.0,
                                        vz_m_s: 0.0,
                                        yaw_rate_rad_s: 0.0,
                                    },
                                },
                            );
                            seq += 1;
                        }
                        Inp::AutoDisarm => {
                            mux.update_companion_command(
                                now_us,
                                CompanionCommand {
                                    seq,
                                    mcu_session_nonce: 1,
                                    producer_mcu_us: now_us,
                                    source_age_us: 0,
                                    mode: CompanionMode::Disarmed,
                                },
                            );
                            seq += 1;
                        }
                        Inp::Touchdown => mux.note_touchdown(),
                    }
                }
                let out = mux.step(now_us);
                assert_eq!(
                    (out.armed, out.has_launched, out.command, mux.transitions()),
                    (armed, launched, exp_cmd, exp_tr),
                    "row '{label}' at {now_us} us"
                );
            }
        };

        use FailsafeAction as F;

        // Table A: Full Quadcopter (Required) authority lifecycle, deadman rising-edge counting,
        // 500 ms RC launch dwell, and airborne AutonomousDisarm -> 30 s LevelDescent -> Disarm.
        #[rustfmt::skip]
        run_table(&[
            ("boot clean disarm", 10_000, &[Inp::Rc(95, false, false, 0.0)], false, false, cmd_fs(F::Disarm), tr(0, 0, 0, 0, 0, 0)),
            ("arm idle 0.05 + neutral AutoVel -> P3", 20_000, &[Inp::AutoVel(0.0), Inp::Rc(95, true, false, 0.05)], true, false, cmd_auto_vel(0.0, 0.0, 0.0, 0.0), tr(1, 0, 0, 1, 0, 0)),
            ("fresh Teleop (100 ms) -> P2", 40_000, &[Inp::Teleop(100_000, 1.0), Inp::Rc(95, true, false, 0.0)], true, false, cmd_teleop(1.0, -0.2, 0.0, 0.1, false), tr(2, 0, 1, 1, 0, 0)),
            ("exact 300_000 us stick age holds", 180_000, &[Inp::Teleop(300_000, 1.0), Inp::Rc(95, true, false, 0.0)], true, false, cmd_teleop(1.0, -0.2, 0.0, 0.1, false), tr(2, 0, 1, 1, 0, 0)),
            ("300_001 us activates deadman", 240_000, &[Inp::Teleop(300_001, 1.0), Inp::Rc(95, true, false, 0.0)], true, false, cmd_teleop(0.0, 0.0, 0.0, 0.0, true), tr(2, 0, 1, 1, 0, 1)),
            ("continued stale does not recount", 260_000, &[Inp::Teleop(320_000, 1.0), Inp::Rc(95, true, false, 0.0)], true, false, cmd_teleop(0.0, 0.0, 0.0, 0.0, true), tr(2, 0, 1, 1, 0, 1)),
            ("RC override starts 500 ms dwell", 280_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(280_000, 95, true, true, 0.75), tr(3, 1, 1, 1, 0, 1)),
            ("RC dwell keepalive 400 ms", 400_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(400_000, 95, true, true, 0.75), tr(3, 1, 1, 1, 0, 1)),
            ("RC dwell keepalive 520 ms", 520_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(520_000, 95, true, true, 0.75), tr(3, 1, 1, 1, 0, 1)),
            ("RC dwell keepalive 640 ms", 640_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(640_000, 95, true, true, 0.75), tr(3, 1, 1, 1, 0, 1)),
            ("499_999 us dwell not launched", 779_999, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(779_999, 95, true, true, 0.75), tr(3, 1, 1, 1, 0, 1)),
            ("500_000 us dwell latches launch", 780_000, &[Inp::Rc(95, true, true, 0.75)], true, true, cmd_rc(780_000, 95, true, true, 0.75), tr(3, 1, 1, 1, 0, 1)),
            ("release override -> 2nd deadman", 820_000, &[Inp::Rc(95, true, false, 0.75), Inp::Teleop(350_000, 1.0)], true, true, cmd_teleop(0.0, 0.0, 0.0, 0.0, true), tr(4, 1, 2, 1, 0, 2)),
            ("airborne AutoDisarm -> LevelDescent", 860_000, &[Inp::Rc(95, true, false, 0.75), Inp::AutoDisarm], true, true, cmd_fs(F::LevelDescent), tr(5, 1, 2, 1, 1, 2)),
            ("exact 30 s failsafe stays LevelDescent", 30_860_000, &[Inp::AutoDisarm], true, true, cmd_fs(F::LevelDescent), tr(5, 1, 2, 1, 1, 2)),
            ("30 s + 1 us disarms into P4 Disarm", 30_860_001, &[Inp::AutoDisarm], false, false, cmd_fs(F::Disarm), tr(5, 1, 2, 1, 1, 2)),
        ]);

        // Table B: Ground 10 s auto-disarm (10_000_000 us inclusive vs 10_000_001 us disarm),
        // hot-switch rejection after auto-disarm, and pre-launch AutonomousDisarm -> P4 expiry.
        {
            let mut mux = CommandMux::new();
            mux.update_crsf(rc_frame(10_000, 95, false, false, 0.0));
            let s0 = mux.step(10_000);
            assert!(!s0.armed);
            assert_eq!(s0.command, cmd_fs(F::Disarm));
            mux.update_companion_command(
                20_000,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 20_000,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            );
            mux.update_crsf(rc_frame(20_000, 95, true, false, 0.0));
            let s1 = mux.step(20_000);
            assert!(s1.armed);
            assert_eq!(
                s1.command,
                MuxCommand::CompanionAutonomous(AutonomousAction::HoldPosition)
            );

            let mut seq = 2u32;
            for t in (120_000u64..=10_020_000).step_by(100_000) {
                mux.update_companion_command(
                    t,
                    CompanionCommand {
                        seq,
                        mcu_session_nonce: 1,
                        producer_mcu_us: t,
                        source_age_us: 0,
                        mode: CompanionMode::HoldPosition,
                    },
                );
                seq += 1;
                mux.update_crsf(rc_frame(t, 95, true, false, 0.0));
                let s = mux.step(t);
                assert!(s.armed && !s.has_launched, "must stay armed at {t} us");
                assert_eq!(
                    s.command,
                    MuxCommand::CompanionAutonomous(AutonomousAction::HoldPosition)
                );
            }
            let s_dis = mux.step(10_020_001);
            assert!(!s_dis.armed);
            assert_eq!(
                s_dis.command,
                MuxCommand::CompanionAutonomous(AutonomousAction::HoldPosition)
            );
            assert!(!mux.seen_clean_disarm());

            mux.update_crsf(rc_frame(10_040_000, 95, true, false, 0.0));
            assert!(!mux.step(10_040_000).armed);
            mux.update_crsf(rc_frame(10_060_000, 95, false, false, 0.0));
            assert!(!mux.step(10_060_000).armed);
            assert!(mux.seen_clean_disarm());

            mux.update_companion_command(
                10_080_000,
                CompanionCommand {
                    seq,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 10_080_000,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            seq += 1;
            mux.update_crsf(rc_frame(10_080_000, 95, true, false, 0.0));
            let s_rearm = mux.step(10_080_000);
            assert!(s_rearm.armed);
            assert_eq!(s_rearm.command, cmd_auto_vel(0.0, 0.0, 0.0, 0.0));
            mux.update_companion_command(
                10_090_000,
                CompanionCommand {
                    seq,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 10_090_000,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 1.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            seq += 1;
            let s_active = mux.step(10_090_000);
            assert!(s_active.armed);
            assert_eq!(s_active.command, cmd_auto_vel(1.5, 0.0, 0.0, 0.0));
            mux.update_companion_command(
                10_100_000,
                CompanionCommand {
                    seq,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 10_100_000,
                    source_age_us: 0,
                    mode: CompanionMode::Disarmed,
                },
            );
            let s_pre_dis = mux.step(10_100_000);
            assert!(!s_pre_dis.armed);
            assert_eq!(
                s_pre_dis.command,
                MuxCommand::CompanionAutonomous(AutonomousAction::Disarm)
            );
            let s_exp = mux.step(10_300_001);
            assert_eq!(s_exp.command, cmd_fs(F::Disarm));
            assert_eq!(mux.transitions(), tr(2, 0, 0, 1, 1, 0));
        }

        // Table C: Touchdown under controlled P1 clears has_launched while staying armed;
        // touchdown during airborne P4 LevelDescent disarms immediately.
        #[rustfmt::skip]
        run_table(&[
            ("clean disarm P1", 10_000, &[Inp::Rc(95, false, true, 0.0)], false, false, cmd_rc(10_000, 95, false, true, 0.0), tr(1, 1, 0, 0, 0, 0)),
            ("arm P1", 20_000, &[Inp::Rc(95, true, true, 0.0)], true, false, cmd_rc(20_000, 95, true, true, 0.0), tr(1, 1, 0, 0, 0, 0)),
            ("launch dwell 0 ms", 30_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(30_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("launch dwell 120 ms", 150_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(150_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("launch dwell 240 ms", 270_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(270_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("launch dwell 360 ms", 390_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(390_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("launch dwell 480 ms", 510_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(510_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("launch latches 500 ms", 530_000, &[Inp::Rc(95, true, true, 0.75)], true, true, cmd_rc(530_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("controlled touchdown clears launch", 560_000, &[Inp::Rc(95, true, true, 0.0), Inp::Touchdown], true, false, cmd_rc(560_000, 95, true, true, 0.0), tr(1, 1, 0, 0, 0, 0)),
            ("re-launch 0 ms", 570_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(570_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("re-launch 120 ms", 690_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(690_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("re-launch 240 ms", 810_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(810_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("re-launch 360 ms", 930_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(930_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("re-launch 480 ms", 1_050_000, &[Inp::Rc(95, true, true, 0.75)], true, false, cmd_rc(1_050_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("re-launch latches 500 ms", 1_070_000, &[Inp::Rc(95, true, true, 0.75)], true, true, cmd_rc(1_070_000, 95, true, true, 0.75), tr(1, 1, 0, 0, 0, 0)),
            ("airborne RC loss -> LevelDescent", 1_090_000, &[Inp::Rc(0, true, true, 0.75)], true, true, cmd_fs(F::LevelDescent), tr(2, 1, 0, 0, 1, 0)),
            ("touchdown in P4 disarms", 1_100_000, &[Inp::Touchdown], false, false, cmd_fs(F::Disarm), tr(2, 1, 0, 0, 1, 0)),
        ]);
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Non-finite setpoint rejection and disarmed zero-output safety invariant
    #[test]
    fn non_finite_companion_and_crsf_setpoints_fail_safe_and_disarmed_envelope_is_zero() {
        let non_finites = [f32::NAN, f32::INFINITY, f32::NEG_INFINITY];

        // 1. Every non-finite axis in TeleopVelocity or AutonomousVelocity trips McuFailsafe
        //    in CommandMux (incrementing to_mcu_failsafe) and fails mode_is_finite.
        for &bad in &non_finites {
            for axis in 0..4usize {
                let mut axes = [1.0f32, -0.5, 0.25, 0.1];
                axes[axis] = bad;
                for is_teleop in [true, false] {
                    let bad_mode = if is_teleop {
                        CompanionMode::TeleopVelocity {
                            vx_m_s: axes[0],
                            vy_m_s: axes[1],
                            vz_m_s: axes[2],
                            yaw_rate_rad_s: axes[3],
                        }
                    } else {
                        CompanionMode::AutonomousVelocity {
                            vx_m_s: axes[0],
                            vy_m_s: axes[1],
                            vz_m_s: axes[2],
                            yaw_rate_rad_s: axes[3],
                        }
                    };
                    assert!(!mode_is_finite(&bad_mode));

                    let bad_cmd = CompanionCommand {
                        seq: 2,
                        mcu_session_nonce: 1,
                        producer_mcu_us: 100_000,
                        source_age_us: 0,
                        mode: bad_mode,
                    };

                    let mut mux = CommandMux::new();
                    // Arm cleanly first with override OFF under a neutral companion setpoint, then command nominal velocity
                    mux.update_crsf(rc_frame(90_000, 99, false, false, 0.0));
                    mux.update_companion_command(
                        92_000,
                        CompanionCommand {
                            seq: 1,
                            mcu_session_nonce: 1,
                            producer_mcu_us: 92_000,
                            source_age_us: 0,
                            mode: CompanionMode::HoldPosition,
                        },
                    );
                    mux.update_crsf(rc_frame(92_000, 99, true, false, 0.0));
                    assert!(mux.step(92_000).armed);
                    mux.update_companion_command(
                        95_000,
                        CompanionCommand {
                            seq: 2,
                            mcu_session_nonce: 1,
                            producer_mcu_us: 95_000,
                            source_age_us: 0,
                            mode: CompanionMode::AutonomousVelocity {
                                vx_m_s: 2.0,
                                vy_m_s: -0.4,
                                vz_m_s: 0.1,
                                yaw_rate_rad_s: 0.2,
                            },
                        },
                    );
                    mux.update_crsf(rc_frame(95_000, 99, true, false, 0.0));
                    let nominal = mux.step(95_000);
                    assert_eq!(nominal.authority(), ControlAuthority::CompanionAutonomous);
                    let nom_env = nominal.safe_envelope();
                    assert!(nom_env.is_armed());
                    assert_eq!(
                        nom_env.demand(),
                        SafeDemand::CompanionAutonomous(SafeAutonomousDemand::Velocity(
                            VelocitySetpoint {
                                vx_m_s: 2.0,
                                vy_m_s: -0.4,
                                vz_m_s: 0.1,
                                yaw_rate_rad_s: 0.2,
                            }
                        ))
                    );

                    let before_fs = mux.transitions().to_mcu_failsafe;
                    mux.update_companion_command(100_000, bad_cmd);
                    let out = mux.step(100_000);
                    assert_eq!(out.authority(), ControlAuthority::McuFailsafe);
                    assert_eq!(out.command, MuxCommand::McuFailsafe(FailsafeAction::Disarm));
                    assert!(!out.armed);
                    assert_eq!(mux.transitions().to_mcu_failsafe, before_fs + 1);
                    let env = out.safe_envelope();
                    assert!(!env.is_armed());
                    assert!(env.is_all_finite());
                    assert!(env.is_zero_motion());

                    // Even past 300 ms teleop deadman with fresh heartbeats, non-finite command
                    // stays in McuFailsafe rather than re-entering CompanionTeleop.
                    mux.note_companion_heartbeat(250_000);
                    mux.note_companion_heartbeat(410_000);
                    let out_later = mux.step(410_000);
                    assert_eq!(out_later.authority(), ControlAuthority::McuFailsafe);
                    assert!(out_later.safe_envelope().is_zero_motion());
                }
            }
        }

        // 2. Non-finite CRSF stick/throttle axis disarms, clears seen_clean_disarm, and never
        //    activates DirectCrsfOverride.
        for &bad in &non_finites {
            for axis in 0..4usize {
                let mut mux = CommandMux::new();
                mux.update_crsf(rc_frame(10_000, 99, false, true, 0.0));
                mux.update_crsf(rc_frame(20_000, 99, true, true, 0.0));
                let armed_ovr = mux.step(20_000);
                assert!(armed_ovr.armed);
                assert_eq!(armed_ovr.authority(), ControlAuthority::DirectCrsfOverride);
                let armed_env = armed_ovr.safe_envelope();
                assert!(armed_env.is_armed());
                assert_eq!(
                    armed_env.demand(),
                    SafeDemand::DirectCrsf(SanitizedRcSticks {
                        roll_norm: 0.25,
                        pitch_norm: -0.25,
                        yaw_norm: 0.1,
                        throttle_norm: 0.0,
                    })
                );

                let mut bad_rc = rc_frame(30_000, 99, true, true, 0.5);
                match axis {
                    0 => bad_rc.roll_norm = bad,
                    1 => bad_rc.pitch_norm = bad,
                    2 => bad_rc.yaw_norm = bad,
                    _ => bad_rc.throttle_norm = bad,
                }
                assert!(!bad_rc.has_finite_axes());

                mux.update_crsf(bad_rc);
                let out_bad_rc = mux.step(30_000);
                assert!(!out_bad_rc.armed);
                assert!(!mux.seen_clean_disarm());
                assert_eq!(out_bad_rc.authority(), ControlAuthority::McuFailsafe);
                let bad_env = out_bad_rc.safe_envelope();
                assert!(!bad_env.is_armed());
                assert!(bad_env.is_all_finite());
                assert!(bad_env.is_zero_motion());
            }
        }

        // 3. Disarmed states across all authorities strictly emit zero motion in SafeEnvelope.
        let mut mux = CommandMux::new();
        // Hot-switch DirectCrsfOverride (disarmed) with stick deflection
        mux.update_crsf(rc_frame(10_000, 99, true, true, 0.8));
        let disarmed_ovr = mux.step(10_000);
        assert_eq!(
            disarmed_ovr.authority(),
            ControlAuthority::DirectCrsfOverride
        );
        assert!(!disarmed_ovr.armed);
        assert!(!disarmed_ovr.safe_envelope().is_armed());
        assert!(disarmed_ovr.safe_envelope().is_zero_motion());

        // Companion TeleopVelocity while disarmed -> zero motion
        mux.update_crsf(rc_frame(20_000, 99, false, false, 0.0));
        mux.update_companion_command(
            20_000,
            CompanionCommand {
                seq: 10,
                mcu_session_nonce: 1,
                producer_mcu_us: 20_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 3.5,
                    vy_m_s: -1.2,
                    vz_m_s: 0.4,
                    yaw_rate_rad_s: 0.8,
                },
            },
        );
        let disarmed_teleop = mux.step(20_000);
        assert_eq!(
            disarmed_teleop.authority(),
            ControlAuthority::CompanionTeleop
        );
        assert!(!disarmed_teleop.armed);
        assert!(!disarmed_teleop.safe_envelope().is_armed());
        assert!(disarmed_teleop.safe_envelope().is_zero_motion());
    }

    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn await_step_servicing_rc_preempts_during_stalled_primary_without_cancelling_primary() {
        use core::cell::{Cell, RefCell};
        use core::future::{Future, poll_fn};
        use core::pin::pin;
        use core::task::{Context, Poll, Waker};

        use bbwire::{CompanionCommand, CompanionMode, ControlAuthority};

        let clock_us = Cell::new(10_000_u64);
        let rc_wake_signalled = Cell::new(false);
        let pending_rc: Cell<Option<CrsfInput>> = Cell::new(None);
        let mut cx = Context::from_waker(Waker::noop());

        let mux = RefCell::new(CommandMux::new());
        mux.borrow_mut()
            .update_crsf(rc_frame(9_500, 99, false, false, 0.0));
        mux.borrow_mut().update_companion_command(
            10_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 2.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert_eq!(
            mux.borrow_mut().step(10_000).authority(),
            ControlAuthority::CompanionAutonomous
        );

        let override_applied_at_us: Cell<Option<u64>> = Cell::new(None);
        let primary_polls = Cell::new(0_u32);
        {
            let mut tick_fut = pin!(await_step_servicing_rc(
                poll_fn(|_| {
                    primary_polls.set(primary_polls.get() + 1);
                    if clock_us.get() >= 12_050 {
                        Poll::Ready(42_u32)
                    } else {
                        Poll::Pending
                    }
                }),
                || poll_fn(|_| {
                    if rc_wake_signalled.replace(false) {
                        Poll::Ready(())
                    } else {
                        Poll::Pending
                    }
                }),
                || {
                    let now = clock_us.get();
                    let mut m = mux.borrow_mut();
                    if let Some(rc) = pending_rc.take() {
                        m.update_crsf(rc);
                    }
                    let out = m.step(now);
                    if out.authority() == ControlAuthority::DirectCrsfOverride
                        && override_applied_at_us.get().is_none()
                    {
                        override_applied_at_us.set(Some(now));
                    }
                },
            ));

            assert_eq!(tick_fut.as_mut().poll(&mut cx), Poll::Pending);

            clock_us.set(10_762);
            pending_rc.set(Some(rc_frame(10_762, 99, true, true, 0.0)));
            rc_wake_signalled.set(true);

            assert_eq!(tick_fut.as_mut().poll(&mut cx), Poll::Pending);
            assert_eq!(override_applied_at_us.get(), Some(10_762));
            assert!(override_applied_at_us.get().unwrap() - 10_000 < 2_000);
            assert_eq!(
                mux.borrow().active_authority(),
                ControlAuthority::DirectCrsfOverride
            );
            assert!(mux.borrow().is_armed());

            clock_us.set(12_050);
            assert_eq!(tick_fut.as_mut().poll(&mut cx), Poll::Ready(42));
        }

        assert!(primary_polls.get() >= 2);
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    // spec: sitl-physics / Multi-domain SafeEnvelope outer-loop and control-allocation mixer seed
    #[test]
    fn surface_and_quad_pre_arm_propulsion_latch_blocks_forward_reverse_and_differential_thrust() {
        use crate::ACTUATOR_CHANNELS;
        use crate::mixer::{BodyFeedback, mix_safe_envelope};

        let make_rc =
            |t_us: u64, arm: bool, ovr: bool, roll: f32, pitch: f32, yaw: f32, throttle: f32| {
                CrsfInput {
                    last_frame_us: t_us,
                    last_link_stats_us: t_us,
                    link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                    link_quality: 99,
                    arm_switch_active: arm,
                    override_switch_active: ovr,
                    aux_posture_stand: false,
                    roll_norm: roll,
                    pitch_norm: pitch,
                    yaw_norm: yaw,
                    throttle_norm: throttle,
                }
            };

        // 1. Quadcopter (`CommandMux::new()` / `default()`): preserves unipolar throttle `[0.0, 0.05]`
        //    latch while permitting non-zero roll/pitch/yaw trim sticks on pre-arm and arm frames.
        let mut quad_mux = CommandMux::default();
        assert_eq!(quad_mux.domain(), Some(VehicleDomain::Quadcopter));
        quad_mux.update_crsf(make_rc(1_000, false, true, 0.6, -0.7, 0.5, -0.001));
        assert!(!quad_mux.seen_clean_disarm());
        quad_mux.update_crsf(make_rc(2_000, false, true, 0.6, -0.7, 0.5, 0.05));
        assert!(quad_mux.seen_clean_disarm());
        quad_mux.update_crsf(make_rc(3_000, true, true, 0.6, -0.7, 0.5, 0.05));
        assert!(quad_mux.is_armed());

        // `set_domain` is a no-op when setting the same domain, and clears `armed` + `seen_clean_disarm`
        // whenever switching domains so no latch carries across different propulsion mappings.
        quad_mux.set_domain(VehicleDomain::Quadcopter);
        assert!(quad_mux.is_armed());
        assert!(quad_mux.seen_clean_disarm());
        quad_mux.set_domain(VehicleDomain::Rover);
        assert_eq!(quad_mux.domain(), Some(VehicleDomain::Rover));
        assert!(!quad_mux.is_armed());
        assert!(!quad_mux.seen_clean_disarm());

        quad_mux.update_crsf(make_rc(4_000, false, true, 0.0, 0.0, 0.0, 0.5));
        assert!(quad_mux.seen_clean_disarm());
        quad_mux.set_domain(VehicleDomain::SurfaceBoat);
        assert_eq!(quad_mux.domain(), Some(VehicleDomain::SurfaceBoat));
        assert!(!quad_mux.seen_clean_disarm());

        // 2. Rover (`CommandMux::for_domain(VehicleDomain::Rover)`):
        //    Rejects forward (`> +0.05`) and reverse (`< -0.05`) pitch on BOTH clean-disarm and arm
        //    frames even when `throttle_norm == 0.0`, preventing `0 -> ±1` throttle jumps on arming.
        for bad_pitch in [1.0_f32, 0.050_01, -0.050_01, -1.0] {
            let mut rover_mux = CommandMux::for_domain(VehicleDomain::Rover);
            assert_eq!(rover_mux.domain(), Some(VehicleDomain::Rover));

            // (a) Deflected pitch on clean-disarm frame followed by neutral arm frame MUST NOT arm:
            rover_mux.update_crsf(make_rc(1_000, false, true, 0.0, bad_pitch, 0.0, 0.0));
            assert!(!rover_mux.seen_clean_disarm());
            rover_mux.update_crsf(make_rc(2_000, true, true, 0.0, 0.0, 0.0, 0.0));
            let env_a = rover_mux.step(2_000).safe_envelope();
            assert!(!env_a.is_armed());
            let mix_a = mix_safe_envelope(VehicleDomain::Rover, &env_a, BodyFeedback::default());
            assert_eq!(mix_a.actuators, [0.0; ACTUATOR_CHANNELS]);

            // (b) Neutral clean-disarm frame followed by deflected pitch on arm frame MUST NOT arm:
            rover_mux.update_crsf(make_rc(3_000, false, true, 0.0, 0.0, 0.0, 0.0));
            assert!(rover_mux.seen_clean_disarm());
            rover_mux.update_crsf(make_rc(4_000, true, true, 0.0, bad_pitch, 0.0, 0.0));
            assert!(!rover_mux.is_armed());
            assert!(!rover_mux.seen_clean_disarm());
            let env_b = rover_mux.step(4_000).safe_envelope();
            let mix_b = mix_safe_envelope(VehicleDomain::Rover, &env_b, BodyFeedback::default());
            assert_eq!(mix_b.actuators, [0.0; ACTUATOR_CHANNELS]);
        }

        // Neutral Rover pitch (`0.0`, `+0.05`, `-0.05`) arms cleanly even when spring-centered
        // `throttle_norm == 0.5` and steering sticks (`roll`/`yaw`) are non-zero:
        for ok_pitch in [0.0_f32, 0.05, -0.05] {
            let mut rover_mux = CommandMux::for_domain(VehicleDomain::Rover);
            rover_mux.update_crsf(make_rc(1_000, false, true, 0.4, ok_pitch, -0.25, 0.5));
            assert!(rover_mux.seen_clean_disarm());
            rover_mux.update_crsf(make_rc(2_000, true, true, 0.4, ok_pitch, -0.25, 0.5));
            let env = rover_mux.step(2_000).safe_envelope();
            assert!(env.is_armed());
            let mix = mix_safe_envelope(VehicleDomain::Rover, &env, BodyFeedback::default());
            assert!(mix.armed);
            assert!(
                mix.actuators[1].abs() <= IDLE_THROTTLE_MAX_NORM + 1.0e-6,
                "rover drive on arming tick must stay <= 0.05, got {}",
                mix.actuators[1]
            );
            rover_mux.reset();
            assert_eq!(rover_mux.domain(), Some(VehicleDomain::Rover));
            assert!(!rover_mux.is_armed());
            assert!(!rover_mux.seen_clean_disarm());
        }

        // 3. SurfaceBoat (`CommandMux::for_domain(VehicleDomain::SurfaceBoat)`):
        //    Rejects forward/reverse surge (`pitch`) AND port/starboard differential thrust (`roll`/`yaw`)
        //    on BOTH clean-disarm and arm frames even when `throttle_norm == 0.0`.
        let rejected_boat_axes = [
            (0.0_f32, 1.0_f32, 0.0_f32),
            (0.0, -1.0, 0.0),
            (0.0, 0.06, 0.0),
            (0.0, -0.06, 0.0),
            (1.0, 0.0, 0.0),
            (-1.0, 0.0, 0.0),
            (0.06, 0.0, 0.0),
            (-0.06, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            (0.0, 0.0, -1.0),
            (0.0, 0.0, 0.06),
            (0.0, 0.0, -0.06),
            (0.03, 0.03, 0.0),
            (0.0, 0.03, 0.03),
            (0.03, 0.0, 0.03),
            (0.5, 0.0, -0.5),
        ];
        for (roll, pitch, yaw) in rejected_boat_axes {
            let mut boat_mux = CommandMux::for_domain(VehicleDomain::SurfaceBoat);
            assert_eq!(boat_mux.domain(), Some(VehicleDomain::SurfaceBoat));

            // (a) Non-neutral sticks on clean-disarm frame:
            boat_mux.update_crsf(make_rc(1_000, false, true, roll, pitch, yaw, 0.0));
            assert!(
                !boat_mux.seen_clean_disarm(),
                "boat clean-disarm must reject ({roll}, {pitch}, {yaw})"
            );
            boat_mux.update_crsf(make_rc(2_000, true, true, 0.0, 0.0, 0.0, 0.0));
            let env_a = boat_mux.step(2_000).safe_envelope();
            assert!(!env_a.is_armed());
            let mix_a =
                mix_safe_envelope(VehicleDomain::SurfaceBoat, &env_a, BodyFeedback::default());
            assert_eq!(mix_a.actuators, [0.0; ACTUATOR_CHANNELS]);

            // (b) Neutral clean-disarm frame followed by non-neutral sticks on arm frame:
            boat_mux.update_crsf(make_rc(3_000, false, true, 0.0, 0.0, 0.0, 0.0));
            assert!(boat_mux.seen_clean_disarm());
            boat_mux.update_crsf(make_rc(4_000, true, true, roll, pitch, yaw, 0.0));
            assert!(
                !boat_mux.is_armed(),
                "boat arm frame must reject ({roll}, {pitch}, {yaw})"
            );
            assert!(!boat_mux.seen_clean_disarm());
            let env_b = boat_mux.step(4_000).safe_envelope();
            let mix_b =
                mix_safe_envelope(VehicleDomain::SurfaceBoat, &env_b, BodyFeedback::default());
            assert_eq!(mix_b.actuators, [0.0; ACTUATOR_CHANNELS]);
        }

        // Neutral / boundary (`<= 0.05` total propulsion + differential thrust) SurfaceBoat frames
        // arm cleanly with both thrusters bounded within `[-0.05, +0.05]`:
        let accepted_boat_axes = [
            (0.0_f32, 0.0_f32, 0.0_f32),
            (0.0, 0.05, 0.0),
            (0.0, -0.05, 0.0),
            (0.05, 0.0, 0.0),
            (-0.05, 0.0, 0.0),
            (0.0, 0.0, 0.05),
            (0.0, 0.0, -0.05),
            (0.02, 0.02, 0.01),
        ];
        for (roll, pitch, yaw) in accepted_boat_axes {
            let mut boat_mux = CommandMux::for_domain(VehicleDomain::SurfaceBoat);
            boat_mux.update_crsf(make_rc(1_000, false, true, roll, pitch, yaw, 0.5));
            assert!(boat_mux.seen_clean_disarm());
            boat_mux.update_crsf(make_rc(2_000, true, true, roll, pitch, yaw, 0.5));
            let env = boat_mux.step(2_000).safe_envelope();
            assert!(env.is_armed());
            let mix = mix_safe_envelope(VehicleDomain::SurfaceBoat, &env, BodyFeedback::default());
            assert!(mix.armed);
            assert!(mix.actuators[0].abs() <= IDLE_THROTTLE_MAX_NORM + 1.0e-6);
            assert!(mix.actuators[1].abs() <= IDLE_THROTTLE_MAX_NORM + 1.0e-6);
            boat_mux.reset();
            assert_eq!(boat_mux.domain(), Some(VehicleDomain::SurfaceBoat));
            assert!(!boat_mux.is_armed());
        }
    }

    // spec: crsf-mux / Non-finite setpoint rejection and disarmed zero-output safety invariant
    // spec: sitl-physics / Multi-domain SafeEnvelope outer-loop and control-allocation mixer seed
    #[test]
    fn mux_sum_types_manual_control_mapping_and_safe_envelope_guards_hold() {
        // 1. Canonical `-0.0 -> +0.0` normalization and out-of-bounds clamping on `SanitizedRcSticks`
        //    and `DomainManualControl::from_sticks` across all three domains.
        let neg_zero_rc = CrsfInput {
            last_frame_us: 1_000,
            last_link_stats_us: 1_000,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: -0.0,
            pitch_norm: -0.0,
            yaw_norm: -0.0,
            throttle_norm: -0.0,
        };
        let clean_sticks = SanitizedRcSticks::from_crsf(&neg_zero_rc).expect("finite sticks");
        assert!(clean_sticks.is_all_finite());
        assert!(clean_sticks.is_zero());
        assert_eq!(clean_sticks.roll_norm.to_bits(), 0.0_f32.to_bits());
        assert_eq!(clean_sticks.pitch_norm.to_bits(), 0.0_f32.to_bits());
        assert_eq!(clean_sticks.yaw_norm.to_bits(), 0.0_f32.to_bits());
        assert_eq!(clean_sticks.throttle_norm.to_bits(), 0.0_f32.to_bits());

        let raw_neg_zero_sticks = SanitizedRcSticks {
            roll_norm: -0.0,
            pitch_norm: -0.0,
            yaw_norm: -0.0,
            throttle_norm: -0.0,
        };
        let dm_quad =
            DomainManualControl::from_sticks(VehicleDomain::Quadcopter, &raw_neg_zero_sticks);
        match dm_quad {
            DomainManualControl::Quadcopter(q) => {
                assert_eq!(q.throttle_norm.to_bits(), 0.0_f32.to_bits());
                assert_eq!(q.roll_norm.to_bits(), 0.0_f32.to_bits());
                assert_eq!(q.pitch_norm.to_bits(), 0.0_f32.to_bits());
                assert_eq!(q.yaw_norm.to_bits(), 0.0_f32.to_bits());
            }
            other => panic!("expected Quadcopter manual control, got {other:?}"),
        }
        match DomainManualControl::from_sticks(VehicleDomain::Rover, &raw_neg_zero_sticks) {
            DomainManualControl::Rover(r) => {
                assert_eq!(r.drive_norm.to_bits(), 0.0_f32.to_bits());
                assert_eq!(r.steer_norm.to_bits(), 0.0_f32.to_bits());
            }
            other => panic!("expected Rover manual control, got {other:?}"),
        }
        match DomainManualControl::from_sticks(VehicleDomain::SurfaceBoat, &raw_neg_zero_sticks) {
            DomainManualControl::SurfaceBoat(b) => {
                assert_eq!(b.surge_norm.to_bits(), 0.0_f32.to_bits());
                assert_eq!(b.yaw_norm.to_bits(), 0.0_f32.to_bits());
            }
            other => panic!("expected SurfaceBoat manual control, got {other:?}"),
        }

        // Out-of-bounds clamping on `SanitizedRcSticks::from_crsf` and `DomainManualControl`:
        let over_rc = CrsfInput {
            last_frame_us: 1_000,
            last_link_stats_us: 1_000,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 2.5,
            pitch_norm: -2.5,
            yaw_norm: 1.75,
            throttle_norm: 1.75,
        };
        assert_eq!(
            SanitizedRcSticks::from_crsf(&over_rc),
            Some(SanitizedRcSticks {
                roll_norm: 1.0,
                pitch_norm: -1.0,
                yaw_norm: 1.0,
                throttle_norm: 1.0,
            })
        );
        let under_rc = CrsfInput {
            throttle_norm: -0.75,
            roll_norm: -2.5,
            pitch_norm: 2.5,
            yaw_norm: -1.75,
            ..over_rc
        };
        assert_eq!(
            SanitizedRcSticks::from_crsf(&under_rc),
            Some(SanitizedRcSticks {
                roll_norm: -1.0,
                pitch_norm: 1.0,
                yaw_norm: -1.0,
                throttle_norm: 0.0,
            })
        );

        let unclamped_hi = SanitizedRcSticks {
            roll_norm: 2.0,
            pitch_norm: 2.2,
            yaw_norm: -0.4,
            throttle_norm: 1.8,
        };
        assert_eq!(
            DomainManualControl::from_sticks(VehicleDomain::Quadcopter, &unclamped_hi),
            DomainManualControl::Quadcopter(QuadManualControl {
                throttle_norm: 1.0,
                roll_norm: 1.0,
                pitch_norm: 1.0,
                yaw_norm: -0.4,
            })
        );
        assert_eq!(
            DomainManualControl::from_sticks(VehicleDomain::Rover, &unclamped_hi),
            DomainManualControl::Rover(RoverManualControl {
                drive_norm: 1.0,
                steer_norm: 0.6,
            })
        );
        assert_eq!(
            DomainManualControl::from_sticks(VehicleDomain::SurfaceBoat, &unclamped_hi),
            DomainManualControl::SurfaceBoat(BoatManualControl {
                surge_norm: 1.0,
                yaw_norm: 0.6,
            })
        );

        let unclamped_lo = SanitizedRcSticks {
            roll_norm: -0.7,
            pitch_norm: -2.2,
            yaw_norm: -0.8,
            throttle_norm: -0.4,
        };
        assert_eq!(
            DomainManualControl::from_sticks(VehicleDomain::Quadcopter, &unclamped_lo),
            DomainManualControl::Quadcopter(QuadManualControl {
                throttle_norm: 0.0,
                roll_norm: -0.7,
                pitch_norm: -1.0,
                yaw_norm: -0.8,
            })
        );
        assert_eq!(
            DomainManualControl::from_sticks(VehicleDomain::Rover, &unclamped_lo),
            DomainManualControl::Rover(RoverManualControl {
                drive_norm: -1.0,
                steer_norm: -1.0,
            })
        );
        assert_eq!(
            DomainManualControl::from_sticks(VehicleDomain::SurfaceBoat, &unclamped_lo),
            DomainManualControl::SurfaceBoat(BoatManualControl {
                surge_norm: -1.0,
                yaw_norm: -1.0,
            })
        );

        // 2. Per-axis sensitivity of `is_all_finite` and `is_zero` on `SanitizedRcSticks`,
        //    `VelocitySetpoint`, and `SafeEnvelope`.
        for axis in 0..4 {
            let mut s = SanitizedRcSticks::default();
            match axis {
                0 => s.roll_norm = 0.1,
                1 => s.pitch_norm = -0.1,
                2 => s.yaw_norm = 0.1,
                _ => s.throttle_norm = 0.1,
            }
            assert!(s.is_all_finite());
            assert!(!s.is_zero());
            let env_rc = SafeEnvelope::direct_crsf(s);
            assert!(env_rc.is_armed());
            assert!(env_rc.is_all_finite());
            assert!(!env_rc.is_zero_motion());

            let mut bad_s = SanitizedRcSticks::default();
            match axis {
                0 => bad_s.roll_norm = f32::NAN,
                1 => bad_s.pitch_norm = f32::INFINITY,
                2 => bad_s.yaw_norm = f32::NEG_INFINITY,
                _ => bad_s.throttle_norm = f32::NAN,
            }
            assert!(!bad_s.is_all_finite());
            assert!(!SafeEnvelope::direct_crsf(bad_s).is_all_finite());

            let mut bad_crsf = neg_zero_rc;
            match axis {
                0 => bad_crsf.roll_norm = f32::NAN,
                1 => bad_crsf.pitch_norm = f32::INFINITY,
                2 => bad_crsf.yaw_norm = f32::NEG_INFINITY,
                _ => bad_crsf.throttle_norm = f32::NAN,
            }
            assert_eq!(SanitizedRcSticks::from_crsf(&bad_crsf), None);

            let mut v = VelocitySetpoint::ZERO;
            match axis {
                0 => v.vx_m_s = 0.2,
                1 => v.vy_m_s = -0.2,
                2 => v.vz_m_s = 0.2,
                _ => v.yaw_rate_rad_s = -0.2,
            }
            assert!(v.is_all_finite());
            assert!(!v.is_zero());
            assert!(!SafeEnvelope::companion_teleop(v).is_zero_motion());
            assert!(
                !SafeEnvelope::companion_autonomous(SafeAutonomousDemand::Velocity(v))
                    .is_zero_motion()
            );

            let mut bad_v = VelocitySetpoint::ZERO;
            match axis {
                0 => bad_v.vx_m_s = f32::NAN,
                1 => bad_v.vy_m_s = f32::INFINITY,
                2 => bad_v.vz_m_s = f32::NEG_INFINITY,
                _ => bad_v.yaw_rate_rad_s = f32::NAN,
            }
            assert!(!bad_v.is_all_finite());
            assert!(!SafeEnvelope::companion_teleop(bad_v).is_all_finite());
            assert!(
                !SafeEnvelope::companion_autonomous(SafeAutonomousDemand::Velocity(bad_v))
                    .is_all_finite()
            );

            // Direct defense-in-depth fallbacks on manually constructed `MuxOutput::safe_envelope()`:
            let manual_rc_out = MuxOutput {
                armed: true,
                has_launched: true,
                command: MuxCommand::DirectCrsfOverride(bad_crsf),
            };
            assert_eq!(
                manual_rc_out.safe_envelope(),
                SafeEnvelope::disarmed(ControlAuthority::McuFailsafe)
            );

            let manual_teleop_out = MuxOutput {
                armed: true,
                has_launched: true,
                command: MuxCommand::CompanionTeleop {
                    velocity: bad_v,
                    deadman_active: false,
                },
            };
            assert_eq!(
                manual_teleop_out.safe_envelope(),
                SafeEnvelope::disarmed(ControlAuthority::McuFailsafe)
            );

            let manual_auto_vel_out = MuxOutput {
                armed: true,
                has_launched: true,
                command: MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(bad_v)),
            };
            assert_eq!(
                manual_auto_vel_out.safe_envelope(),
                SafeEnvelope::disarmed(ControlAuthority::McuFailsafe)
            );
        }

        // 3. Defense-in-depth `MuxOutput { armed: true, command: CompanionAutonomous(Disarm) }`,
        //    pre-launch `GroundIdle`, post-launch `HoldPosition`, and `McuFailsafe` invariants.
        let manual_disarm = MuxOutput {
            armed: true,
            has_launched: true,
            command: MuxCommand::CompanionAutonomous(AutonomousAction::Disarm),
        };
        let env_disarm = manual_disarm.safe_envelope();
        assert!(!env_disarm.is_armed());
        assert_eq!(
            env_disarm.authority(),
            ControlAuthority::CompanionAutonomous
        );
        assert_eq!(env_disarm.demand(), SafeDemand::Disarmed);
        assert!(env_disarm.is_all_finite());
        assert!(env_disarm.is_zero_motion());

        for prelaunch_cmd in [
            MuxCommand::CompanionAutonomous(AutonomousAction::HoldPosition),
            MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(VelocitySetpoint::ZERO)),
        ] {
            let env_ground = MuxOutput {
                armed: true,
                has_launched: false,
                command: prelaunch_cmd,
            }
            .safe_envelope();
            assert!(env_ground.is_armed());
            assert!(!env_ground.has_launched());
            assert_eq!(
                env_ground.demand(),
                SafeDemand::CompanionAutonomous(SafeAutonomousDemand::GroundIdle)
            );
            assert!(env_ground.is_all_finite());
            assert!(env_ground.is_zero_motion());
        }

        let env_hold = MuxOutput {
            armed: true,
            has_launched: true,
            command: MuxCommand::CompanionAutonomous(AutonomousAction::HoldPosition),
        }
        .safe_envelope();
        assert!(env_hold.is_armed());
        assert!(env_hold.has_launched());
        assert_eq!(env_hold.authority(), ControlAuthority::CompanionAutonomous);
        assert_eq!(
            env_hold.demand(),
            SafeDemand::CompanionAutonomous(SafeAutonomousDemand::HoldPosition)
        );
        assert!(env_hold.is_all_finite());
        assert!(env_hold.is_zero_motion());

        let env_fs_disarm = SafeEnvelope::mcu_failsafe(FailsafeAction::Disarm);
        assert!(!env_fs_disarm.is_armed());
        assert!(!env_fs_disarm.has_launched());
        assert!(env_fs_disarm.is_all_finite());
        assert!(env_fs_disarm.is_zero_motion());
        assert_eq!(
            MuxOutput {
                armed: true,
                has_launched: true,
                command: MuxCommand::McuFailsafe(FailsafeAction::Disarm),
            }
            .safe_envelope(),
            SafeEnvelope::disarmed(ControlAuthority::McuFailsafe)
        );

        for action in [
            FailsafeAction::LevelDescent,
            FailsafeAction::SurfaceBrake,
            FailsafeAction::ZeroThrust,
        ] {
            let env_fs = SafeEnvelope::mcu_failsafe(action);
            assert!(env_fs.is_armed());
            assert!(env_fs.has_launched());
            assert_eq!(env_fs.authority(), ControlAuthority::McuFailsafe);
            assert_eq!(env_fs.demand(), SafeDemand::McuFailsafe(action));
            assert!(env_fs.is_all_finite());
            assert!(env_fs.is_zero_motion());
        }

        assert!(VelocitySetpoint::ZERO.is_zero());
        assert!(
            VelocitySetpoint {
                vx_m_s: -0.0,
                vy_m_s: -0.0,
                vz_m_s: -0.0,
                yaw_rate_rad_s: -0.0,
            }
            .is_zero()
        );
        assert!(SafeEnvelope::companion_teleop(VelocitySetpoint::ZERO).is_zero_motion());
        assert!(
            SafeEnvelope::companion_autonomous(SafeAutonomousDemand::Velocity(
                VelocitySetpoint::ZERO
            ))
            .is_zero_motion()
        );
    }

    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    // spec: sitl-physics / Multi-domain SafeEnvelope outer-loop and control-allocation mixer seed
    #[test]
    fn mux_and_mixer_share_domain_propulsion_selection_end_to_end() {
        use crate::actuator::ACTUATOR_CHANNELS;
        use crate::mixer::{BodyFeedback, mix_safe_envelope};

        let stationary_level = BodyFeedback::default();
        let run_prearm_to_mixer = |domain: VehicleDomain,
                                   roll_norm: f32,
                                   pitch_norm: f32,
                                   yaw_norm: f32,
                                   throttle_norm: f32| {
            let mut mux = CommandMux::for_domain(domain);
            mux.update_crsf(CrsfInput {
                last_frame_us: 100_000,
                last_link_stats_us: 100_000,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 100,
                arm_switch_active: false,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm,
                pitch_norm,
                yaw_norm,
                throttle_norm,
            });
            let _ = mux.step(100_000);
            mux.update_crsf(CrsfInput {
                last_frame_us: 110_000,
                last_link_stats_us: 110_000,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 100,
                arm_switch_active: true,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm,
                pitch_norm,
                yaw_norm,
                throttle_norm,
            });
            let out = mux.step(110_000);
            let safe = out.safe_envelope();
            let mix = mix_safe_envelope(domain, &safe, stationary_level);
            (out.armed, mix)
        };

        // 1. Quadcopter: negative signed throttle (`-0.001`, `-0.5`) and `> 0.05` (`0.050_001`)
        //    must stay disarmed end-to-end even though `SanitizedRcSticks` clamps `< 0.0` to `0.0`,
        //    whereas `0.0` and `0.05` arm cleanly (including with non-zero attitude sticks).
        for bad_thr in [-0.5_f32, -0.001, 0.050_001] {
            let (armed, mix) =
                run_prearm_to_mixer(VehicleDomain::Quadcopter, 0.0, 0.0, 0.0, bad_thr);
            assert!(!armed, "quad throttle {bad_thr} must not arm");
            assert!(!mix.armed);
            assert_eq!(mix.actuators, [0.0; ACTUATOR_CHANNELS]);
        }
        let (q_armed_zero, q_mix_zero) =
            run_prearm_to_mixer(VehicleDomain::Quadcopter, 0.0, 0.0, 0.0, 0.0);
        assert!(q_armed_zero && q_mix_zero.armed);
        assert_eq!(q_mix_zero.wrench.throttle_or_surge_norm, 0.0);

        let (q_armed_edge, q_mix_edge) =
            run_prearm_to_mixer(VehicleDomain::Quadcopter, 0.4, -0.3, 0.2, 0.05);
        assert!(q_armed_edge && q_mix_edge.armed);
        assert!((q_mix_edge.wrench.throttle_or_surge_norm - 0.05).abs() <= 1e-6);

        // 2. Rover: `pitch_norm` selects longitudinal drive in BOTH `CommandMux` and `mix_rover`;
        //    `±0.05` arms and commands `±0.05` on `Ch 2`, `±0.050_001` is blocked, and full
        //    `throttle_norm = 1.0` with `pitch_norm = 0.0` arms with `0.0` drive actuation.
        for ok_pitch in [0.0_f32, 0.05, -0.05] {
            let (armed, mix) = run_prearm_to_mixer(VehicleDomain::Rover, 0.0, ok_pitch, 0.0, 1.0);
            assert!(armed && mix.armed, "rover pitch {ok_pitch} must arm");
            assert!((mix.actuators[1] - ok_pitch).abs() <= 1e-6);
        }
        for bad_pitch in [0.050_001_f32, -0.050_001] {
            let (armed, mix) = run_prearm_to_mixer(VehicleDomain::Rover, 0.0, bad_pitch, 0.0, 0.0);
            assert!(!armed, "rover pitch {bad_pitch} must not arm");
            assert!(!mix.armed);
            assert_eq!(mix.actuators, [0.0; ACTUATOR_CHANNELS]);
        }

        // 3. SurfaceBoat: individual `roll` and `yaw` deflections are checked before `(roll + yaw)`
        //    summation so cancelling sticks (`+0.5` and `-0.5`, or `-0.04` and `+0.04`) are blocked,
        //    `|pitch| + |roll| + |yaw| == 0.05` arms cleanly, `0.050_001` is blocked, and
        //    `throttle_norm = 1.0` with neutral `pitch/roll/yaw` arms with `[0.0; 9]` thrusters.
        for (r, p, y) in [
            (0.5_f32, 0.0, -0.5),
            (-0.04, 0.0, 0.04),
            (0.015, 0.02, -0.015_002),
        ] {
            let (armed, mix) = run_prearm_to_mixer(VehicleDomain::SurfaceBoat, r, p, y, 0.0);
            assert!(!armed, "boat sticks ({r}, {p}, {y}) must not arm");
            assert!(!mix.armed);
            assert_eq!(mix.actuators, [0.0; ACTUATOR_CHANNELS]);
        }
        let (b_armed_zero, b_mix_zero) =
            run_prearm_to_mixer(VehicleDomain::SurfaceBoat, 0.0, 0.0, 0.0, 1.0);
        assert!(b_armed_zero && b_mix_zero.armed);
        assert_eq!(b_mix_zero.actuators, [0.0; ACTUATOR_CHANNELS]);

        let (b_armed_edge, b_mix_edge) =
            run_prearm_to_mixer(VehicleDomain::SurfaceBoat, 0.015, 0.02, -0.015, 0.8);
        assert!(b_armed_edge && b_mix_edge.armed);
        assert!(
            b_mix_edge.actuators[0]
                .abs()
                .max(b_mix_edge.actuators[1].abs())
                <= 0.05 + 1e-6
        );

        // 4. Deterministic sweep oracle across all 3 domains: any raw stick combination whose
        //    clamped manual mixer propulsion at stationary level feedback exceeds `0.05` MUST be
        //    rejected by `CommandMux` pre-arm gating, and every pre-arm-accepted stick combination
        //    MUST keep manual propulsion demand within `<= 0.05`.
        let mut rng = 0x33_03_2026_u64;
        let next_unit = |state: &mut u64| -> f32 {
            *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = *state;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^= z >> 31;
            ((z >> 40) as f32) / ((1_u32 << 24) as f32)
        };
        for step in 0..256 {
            let small = step % 2 == 0;
            let span = if small { 0.08_f32 } else { 1.2_f32 };
            let roll = (next_unit(&mut rng) * 2.0 - 1.0) * span;
            let pitch = (next_unit(&mut rng) * 2.0 - 1.0) * span;
            let yaw = (next_unit(&mut rng) * 2.0 - 1.0) * span;
            let throttle = (next_unit(&mut rng) * 1.4 - 0.2) * if small { 0.1 } else { 1.0 };

            for domain in [
                VehicleDomain::Quadcopter,
                VehicleDomain::Rover,
                VehicleDomain::SurfaceBoat,
            ] {
                let (armed, mix) = run_prearm_to_mixer(domain, roll, pitch, yaw, throttle);
                let hypothetical_env = SafeEnvelope::direct_crsf(SanitizedRcSticks {
                    roll_norm: roll.clamp(-1.0, 1.0),
                    pitch_norm: pitch.clamp(-1.0, 1.0),
                    yaw_norm: yaw.clamp(-1.0, 1.0),
                    throttle_norm: throttle.clamp(0.0, 1.0),
                });
                let hypothetical_mix =
                    mix_safe_envelope(domain, &hypothetical_env, stationary_level);
                let manual_propulsion = match domain {
                    VehicleDomain::Quadcopter => hypothetical_mix.wrench.throttle_or_surge_norm,
                    VehicleDomain::Rover => hypothetical_mix.actuators[1].abs(),
                    VehicleDomain::SurfaceBoat => hypothetical_mix.actuators[0]
                        .abs()
                        .max(hypothetical_mix.actuators[1].abs()),
                    VehicleDomain::Biped | VehicleDomain::Quadruped => 0.0,
                };
                if armed {
                    assert!(
                        manual_propulsion <= IDLE_THROTTLE_MAX_NORM + 1e-6,
                        "domain {domain:?} armed with manual propulsion {manual_propulsion} > 0.05 \
                         for sticks ({roll}, {pitch}, {yaw}, {throttle})"
                    );
                } else {
                    assert_eq!(mix.actuators, [0.0; ACTUATOR_CHANNELS]);
                }
                if manual_propulsion > IDLE_THROTTLE_MAX_NORM + 1e-6 {
                    assert!(
                        !armed,
                        "domain {domain:?} must reject pre-arm when mixer propulsion is {manual_propulsion}"
                    );
                }
            }
        }
    }

    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn rc_loss_while_armed_obeys_rc_policy_and_rc_return_retakes_p1_or_vetoes_immediately() {
        let launch_quad = |policy: RcPolicy| {
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, policy);
            assert_eq!(mux.rc_policy(), policy);
            mux.update_crsf(rc_frame(10_000, 99, false, true, 0.0));
            let _ = mux.step(10_000);
            mux.update_crsf(rc_frame(20_000, 99, true, true, 0.0));
            assert!(mux.step(20_000).armed);
            for &t_us in &[30_000_u64, 130_000, 230_000, 330_000, 430_000, 530_000] {
                mux.update_crsf(rc_frame(t_us, 99, true, true, 0.5));
                let _ = mux.step(t_us);
            }
            assert!(mux.is_armed() && mux.has_launched());
            mux
        };

        // 1. RcPolicy::Required: airborne RC loss (lq == 0, NaN axis, already_stale, or > 150 ms gap)
        //    NEVER disarms directly; drops to LevelDescent even with a healthy companion, retakes P1
        //    immediately on returning arm=true && ovr=true without a switch cycle, resumes P3 on
        //    returning arm=true && ovr=false, and disarms immediately on returning arm=false!
        let mut mux_req = launch_quad(RcPolicy::Required);
        mux_req.update_companion_command(
            540_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 540_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 1.5,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        mux_req.update_crsf(rc_frame(540_000, 99, true, false, 0.0));
        assert_eq!(
            mux_req.step(540_000).authority(),
            ControlAuthority::CompanionAutonomous
        );

        // Exact 150_000 us RC age stays in CompanionAutonomous; 150_001 us drops to LevelDescent!
        mux_req.note_companion_heartbeat(690_000);
        mux_req.update_companion_command(
            690_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 690_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        assert_eq!(
            mux_req.step(690_000).authority(),
            ControlAuthority::CompanionAutonomous
        );
        let req_lost = mux_req.step(690_001);
        assert!(req_lost.armed && req_lost.has_launched);
        assert_eq!(
            req_lost.command,
            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
        );

        // Returning RC with arm=true, ovr=true retakes DirectCrsfOverride immediately (no switch cycle)!
        mux_req.update_crsf(rc_frame(700_000, 99, true, true, 0.4));
        let req_p1 = mux_req.step(700_000);
        assert!(req_p1.armed && req_p1.has_launched);
        assert_eq!(req_p1.authority(), ControlAuthority::DirectCrsfOverride);

        // Explicit lq == 0 and NaN axis while airborne also enter LevelDescent without disarming:
        mux_req.update_crsf(rc_frame(710_000, 0, true, true, 0.4));
        let req_lq0 = mux_req.step(710_000);
        assert!(req_lq0.armed);
        assert_eq!(
            req_lq0.command,
            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
        );

        // Already-stale frame (last_frame_us older than last_step_us by > 150_000 us) stays in failsafe:
        mux_req.update_crsf(rc_frame(559_999, 99, true, true, 0.4));
        assert_eq!(
            mux_req.step(710_000).command,
            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
        );

        // Returning RC with arm=true, ovr=false resumes healthy CompanionAutonomous:
        mux_req.update_companion_command(
            720_000,
            CompanionCommand {
                seq: 3,
                mcu_session_nonce: 1,
                producer_mcu_us: 720_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        mux_req.update_crsf(rc_frame(720_000, 99, true, false, 0.0));
        let req_p3 = mux_req.step(720_000);
        assert!(req_p3.armed);
        assert_eq!(req_p3.authority(), ControlAuthority::CompanionAutonomous);

        let mut bad_rc = rc_frame(730_000, 99, true, true, 0.4);
        bad_rc.roll_norm = f32::NAN;
        mux_req.update_crsf(bad_rc);
        assert_eq!(
            mux_req.step(730_000).command,
            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
        );

        // Returning RC with arm=false immediately hard-disarms!
        mux_req.update_crsf(rc_frame(740_000, 99, false, false, 0.0));
        let req_veto = mux_req.step(740_000);
        assert!(!req_veto.armed && !req_veto.has_launched);

        // 2. RcPolicy::Optional: retains healthy CompanionTeleop / CompanionAutonomous across RC loss,
        //    drops to LevelDescent only when companion goes stale, retakes P1 on arm=true && ovr=true,
        //    and hard-disarms immediately on arm=false!
        let mut mux_opt = launch_quad(RcPolicy::Optional);
        mux_opt.update_companion_command(
            540_000,
            CompanionCommand {
                seq: 10,
                mcu_session_nonce: 1,
                producer_mcu_us: 540_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        mux_opt.update_crsf(rc_frame(540_000, 0, true, false, 0.0));
        let opt_p2 = mux_opt.step(540_000);
        assert!(opt_p2.armed && opt_p2.has_launched);
        assert_eq!(opt_opt_auth(&opt_p2), ControlAuthority::CompanionTeleop);

        // 1 second later with zero RC packets, fresh companion P3 still holds authority:
        mux_opt.update_companion_command(
            1_540_000,
            CompanionCommand {
                seq: 11,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_540_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        let opt_p3 = mux_opt.step(1_540_000);
        assert!(opt_p3.armed && opt_p3.has_launched);
        assert_eq!(opt_p3.authority(), ControlAuthority::CompanionAutonomous);

        // Companion also goes stale at +200_001 us -> LevelDescent (still armed):
        let opt_fs = mux_opt.step(1_740_001);
        assert!(opt_fs.armed);
        assert_eq!(
            opt_fs.command,
            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
        );

        // Returning RC with arm=true, ovr=true retakes P1 immediately:
        mux_opt.update_crsf(rc_frame(1_750_000, 99, true, true, 0.45));
        assert_eq!(
            mux_opt.step(1_750_000).authority(),
            ControlAuthority::DirectCrsfOverride
        );

        // set_rc_policy: no-op when unchanged; disarms and clears latch when changed:
        mux_opt.set_rc_policy(RcPolicy::Optional);
        assert!(mux_opt.is_armed());
        mux_opt.set_rc_policy(RcPolicy::Required);
        assert_eq!(mux_opt.rc_policy(), RcPolicy::Required);
        assert!(!mux_opt.is_armed() && !mux_opt.seen_clean_disarm());

        // Under RcPolicy::Optional on ground (!has_launched), fresh RC arm=false also vetoes immediately:
        let mut mux_opt2 =
            CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        mux_opt2.update_crsf(rc_frame(1_000, 99, false, true, 0.0));
        mux_opt2.update_crsf(rc_frame(2_000, 99, true, true, 0.0));
        assert!(mux_opt2.step(2_000).armed);
        // Pre-launch RC loss under RcPolicy::Optional retains armed companion!
        mux_opt2.update_companion_command(
            2_500,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 2_500,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        mux_opt2.update_crsf(rc_frame(2_500, 0, true, false, 0.0));
        assert!(mux_opt2.step(2_500).armed);
        mux_opt2.update_crsf(rc_frame(3_000, 99, false, false, 0.5));
        assert!(!mux_opt2.step(3_000).armed);

        fn opt_opt_auth(out: &MuxOutput) -> ControlAuthority {
            out.authority()
        }
    }

    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn network_arm_request_enforces_all_preconditions_one_shot_seq_and_rc_veto() {
        // 1. Rejected under default RcPolicy::Required:
        let mut mux_req = CommandMux::new();
        assert_eq!(
            mux_req.request_network_arm(
                10_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 10_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::RcPolicyRequired)
        );

        let mut mux = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        let _ = mux.step(1_000_000);

        // 2. Stale request (> 200_000 us) and duplicate seq rejected:
        assert_eq!(
            mux.request_network_arm(
                1_000_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 799_999,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::ReplayOrStaleRequest)
        );
        assert_eq!(
            mux.request_network_arm(
                1_000_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 1_000_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::ReplayOrStaleRequest)
        );

        // 3. Companion unhealthy / clock unlocked / corrupted future heartbeat rejected:
        assert_eq!(
            mux.request_network_arm(
                1_000_000,
                NetworkArmRequest {
                    seq: 2,
                    timestamp_us: 1_000_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::CompanionUnhealthyOrUnlocked)
        );
        mux.note_companion_heartbeat(799_999);
        assert_eq!(
            mux.request_network_arm(
                1_000_000,
                NetworkArmRequest {
                    seq: 3,
                    timestamp_us: 1_000_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::CompanionUnhealthyOrUnlocked)
        );
        mux.note_companion_heartbeat(u64::MAX);
        assert_eq!(
            mux.request_network_arm(
                1_000_000,
                NetworkArmRequest {
                    seq: 4,
                    timestamp_us: 1_000_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::CompanionUnhealthyOrUnlocked)
        );
        mux.note_companion_heartbeat(800_000); // exact 200_000 us boundary is fresh!
        assert_eq!(
            mux.request_network_arm(
                1_000_000,
                NetworkArmRequest {
                    seq: 5,
                    timestamp_us: 1_000_000,
                    clock_locked: false,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::CompanionUnhealthyOrUnlocked)
        );

        // 4. Missing prior CompanionMode::Disarmed command rejected:
        mux.update_companion_command(
            1_000_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_000_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        assert_eq!(
            mux.request_network_arm(
                1_000_000,
                NetworkArmRequest {
                    seq: 6,
                    timestamp_us: 1_000_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::MissingPriorDisarmCommand)
        );

        // Send CompanionMode::Disarmed -> satisfies seen_companion_disarm, but current setpoint is Disarm (not neutral active):
        mux.update_companion_command(
            1_000_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_000_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        assert_eq!(
            mux.request_network_arm(
                1_000_000,
                NetworkArmRequest {
                    seq: 7,
                    timestamp_us: 1_000_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::SetpointNotNeutral)
        );

        // 5. Non-zero velocity, non-finite velocity, or stale neutral command (> 200_000 us) rejected:
        for (idx, bad_mode) in [
            CompanionMode::AutonomousVelocity {
                vx_m_s: 0.1,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            CompanionMode::TeleopVelocity {
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: -0.1,
                yaw_rate_rad_s: 0.0,
            },
            CompanionMode::AutonomousVelocity {
                vx_m_s: f32::NAN,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        ]
        .into_iter()
        .enumerate()
        {
            mux.update_companion_command(
                1_000_000,
                CompanionCommand {
                    seq: 3,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 1_000_000,
                    source_age_us: 0,
                    mode: bad_mode,
                },
            );
            assert_eq!(
                mux.request_network_arm(
                    1_000_000,
                    NetworkArmRequest {
                        seq: 8 + (idx as u32),
                        timestamp_us: 1_000_000,
                        clock_locked: true,
                        vehicle_stationary: true,
                    }
                ),
                Err(NetworkArmReject::SetpointNotNeutral)
            );
        }
        mux.update_companion_command(
            1_000_000,
            CompanionCommand {
                seq: 4,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_000_000,
                source_age_us: 200_001,
                mode: CompanionMode::HoldPosition,
            },
        );
        assert_eq!(
            mux.request_network_arm(
                1_000_000,
                NetworkArmRequest {
                    seq: 11,
                    timestamp_us: 1_000_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::SetpointNotNeutral)
        );

        // 6. Fresh RC veto (`arm_switch_active == false`) and fresh RC override non-neutral stick rejected,
        //    while stale RC (> 150_000 us) or lq == 0 does NOT veto!
        mux.update_companion_command(
            1_000_000,
            CompanionCommand {
                seq: 5,
                mcu_session_nonce: 1,
                producer_mcu_us: 800_000,
                source_age_us: 0, // exact 200_000 us neutral cmd boundary
                mode: CompanionMode::HoldPosition,
            },
        );
        mux.update_crsf(rc_frame(850_000, 99, false, false, 0.0)); // exact 150_000 us RC age -> fresh veto!
        assert_eq!(
            mux.request_network_arm(
                1_000_000,
                NetworkArmRequest {
                    seq: 12,
                    timestamp_us: 1_000_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::RcSwitchVeto)
        );
        // Re-establish seen_companion_disarm + HoldPosition after RC arm=false cleared disarm_now():
        mux.update_companion_command(
            1_000_000,
            CompanionCommand {
                seq: 6,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_000_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        mux.update_companion_command(
            1_000_000,
            CompanionCommand {
                seq: 7,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_000_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        // Fresh RC with arm=true, ovr=true, non-idle throttle (0.06) -> SetpointNotNeutral:
        mux.update_crsf(rc_frame(990_000, 99, true, true, 0.06));
        assert_eq!(
            mux.request_network_arm(
                1_000_000,
                NetworkArmRequest {
                    seq: 13,
                    timestamp_us: 1_000_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::SetpointNotNeutral)
        );
        // Clear RC to stale (> 150_000 us at 1_150_001) and test VehicleNotStationary:
        let _ = mux.step(1_150_001);
        mux.update_companion_command(
            1_150_001,
            CompanionCommand {
                seq: 8,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_150_001,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        mux.update_companion_command(
            1_150_001,
            CompanionCommand {
                seq: 9,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_150_001,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert_eq!(
            mux.request_network_arm(
                1_150_001,
                NetworkArmRequest {
                    seq: 14,
                    timestamp_us: 1_150_001,
                    clock_locked: true,
                    vehicle_stationary: false,
                }
            ),
            Err(NetworkArmReject::VehicleNotStationary)
        );

        // 7. Exact 200_000 us request age + positive ClockSync skew clamp (`timestamp_us = u64::MAX`) succeeds!
        assert_eq!(
            mux.request_network_arm(
                1_150_001,
                NetworkArmRequest {
                    seq: 15,
                    timestamp_us: 950_001,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Ok(())
        );
        assert!(mux.is_armed() && !mux.has_launched());
        assert_eq!(
            mux.request_network_arm(
                1_150_001,
                NetworkArmRequest {
                    seq: 16,
                    timestamp_us: u64::MAX,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::AlreadyArmed)
        );

        // Disarming clears seen_companion_disarm AND preserves monotonic last_arm_request_seq (`16`),
        // so delayed duplicates of `seq = 15` (pre-16) and `seq = 16` are BOTH rejected even after disarm!
        mux.update_crsf(rc_frame(1_160_000, 99, false, false, 0.0));
        let _ = mux.step(1_320_000); // expire RC veto
        mux.update_companion_command(
            1_320_000,
            CompanionCommand {
                seq: 10,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_320_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        assert_eq!(
            mux.request_network_arm(
                1_320_000,
                NetworkArmRequest {
                    seq: 17,
                    timestamp_us: 1_320_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::MissingPriorDisarmCommand)
        );

        // Re-satisfy Disarmed + HoldPosition and prove delayed out-of-order duplicates (`seq: 15`, `seq: 16`, `seq: 17`)
        // cannot re-arm, plus exact RFC 1982 half-ring boundaries (`+0x7FFF_FFFF` vs `+0x8000_0000`) and `u32::MAX` wrap:
        mux.update_companion_command(
            1_320_000,
            CompanionCommand {
                seq: 11,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_320_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        mux.update_companion_command(
            1_320_000,
            CompanionCommand {
                seq: 12,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_320_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        for replay_seq in [15_u32, 16, 17, 17_u32.wrapping_add(0x8000_0000)] {
            assert_eq!(
                mux.request_network_arm(
                    1_320_000,
                    NetworkArmRequest {
                        seq: replay_seq,
                        timestamp_us: 1_320_000,
                        clock_locked: true,
                        vehicle_stationary: true,
                    }
                ),
                Err(NetworkArmReject::ReplayOrStaleRequest),
                "replay_seq {replay_seq} must be rejected"
            );
            assert!(!mux.is_armed());
        }
        // Exact max forward half-ring jump (`+0x7FFF_FFFF`) advances cleanly, and wraps across `u32::MAX -> 0`:
        let jump1 = 17_u32.wrapping_add(0x7FFF_FFFF);
        assert_eq!(
            mux.request_network_arm(
                1_320_000,
                NetworkArmRequest {
                    seq: jump1,
                    timestamp_us: 1_320_000,
                    clock_locked: true,
                    vehicle_stationary: false,
                }
            ),
            Err(NetworkArmReject::VehicleNotStationary)
        );
        assert_eq!(
            mux.request_network_arm(
                1_320_000,
                NetworkArmRequest {
                    seq: u32::MAX,
                    timestamp_us: 1_320_000,
                    clock_locked: true,
                    vehicle_stationary: false,
                }
            ),
            Err(NetworkArmReject::VehicleNotStationary)
        );
        assert_eq!(
            mux.request_network_arm(
                1_320_000,
                NetworkArmRequest {
                    seq: 0,
                    timestamp_us: 1_320_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Ok(())
        );
        assert_eq!(
            mux.request_network_arm(
                1_320_000,
                NetworkArmRequest {
                    seq: u32::MAX,
                    timestamp_us: 1_320_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Err(NetworkArmReject::ReplayOrStaleRequest)
        );
    }

    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn active_command_source_prearm_gate_launch_dwell_ground_auto_disarm_and_domain_p4_timeouts() {
        use crate::ACTUATOR_CHANNELS;
        use crate::mixer::{BodyFeedback, mix_safe_envelope};

        // 1. Pre-arm active-command-source gate (override == false requires fresh active companion command):
        let mut mux = CommandMux::new();
        // (a) No companion command -> rejected and clears seen_clean_disarm:
        mux.update_crsf(rc_frame(10_000, 99, false, false, 0.0));
        assert!(mux.seen_clean_disarm());
        mux.update_crsf(rc_frame(20_000, 99, true, false, 0.0));
        assert!(!mux.is_armed() && !mux.seen_clean_disarm());

        // (b) CompanionMode::Disarmed, non-finite velocity, stale Autonomous (200_001 us),
        //     expired Teleop (> 300_000 us even with fresh heartbeats!), or stale heartbeat -> rejected:
        for (hb_us, cmd_ts, mode) in [
            (100_000_u64, 100_000_u64, CompanionMode::Disarmed),
            (
                100_000,
                100_000,
                CompanionMode::AutonomousVelocity {
                    vx_m_s: f32::NAN,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            ),
            (300_001, 100_000, CompanionMode::HoldPosition),
            (100_000, 100_000, CompanionMode::HoldPosition),
            (
                400_001,
                100_000,
                CompanionMode::TeleopVelocity {
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            ),
        ] {
            let mut m = CommandMux::new();
            m.update_companion_command(
                100_000,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: cmd_ts,
                    source_age_us: 0,
                    mode,
                },
            );
            m.note_companion_heartbeat(hb_us);
            let arm_t = if hb_us == 100_000 && matches!(mode, CompanionMode::HoldPosition) {
                300_001
            } else {
                hb_us
            };
            m.update_crsf(rc_frame(arm_t - 1_000, 99, false, false, 0.0));
            let _ = m.step(arm_t - 1_000);
            m.update_crsf(rc_frame(arm_t, 99, true, false, 0.0));
            assert!(!m.is_armed() && !m.seen_clean_disarm());
        }

        // Exact 200_000 us neutral TeleopVelocity command age arms cleanly without override; once
        // armed, a live TeleopVelocity command holds through 300_000 us stick age with fresh
        // heartbeats and clamps to deadman zero velocity at 300_001 us:
        let mut mux_teleop_edge = CommandMux::new();
        mux_teleop_edge.update_companion_command(
            100_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 100_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        mux_teleop_edge.update_crsf(rc_frame(290_000, 99, false, false, 0.0));
        mux_teleop_edge.update_crsf(rc_frame(300_000, 99, true, false, 0.0));
        let armed_neutral = mux_teleop_edge.step(300_000);
        assert!(armed_neutral.armed && !armed_neutral.teleop_deadman_active());
        mux_teleop_edge.update_companion_command(
            310_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 310_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        mux_teleop_edge.update_crsf(rc_frame(450_000, 99, true, false, 0.0));
        mux_teleop_edge.note_companion_heartbeat(450_000);
        mux_teleop_edge.update_crsf(rc_frame(550_000, 99, true, false, 0.0));
        mux_teleop_edge.update_crsf(rc_frame(610_000, 99, true, false, 0.0));
        mux_teleop_edge.note_companion_heartbeat(610_000);
        let armed_teleop = mux_teleop_edge.step(610_000);
        assert!(armed_teleop.armed && !armed_teleop.teleop_deadman_active());
        let armed_deadman = mux_teleop_edge.step(610_001);
        assert!(armed_deadman.armed && armed_deadman.teleop_deadman_active());
        assert_eq!(
            armed_deadman.command,
            MuxCommand::CompanionTeleop {
                velocity: VelocitySetpoint::ZERO,
                deadman_active: true,
            }
        );

        // Exact 200_000 us command + heartbeat age WITH override == false arms cleanly!
        let mut mux_ok = CommandMux::new();
        mux_ok.update_companion_command(
            100_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 100_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        mux_ok.update_crsf(rc_frame(290_000, 99, false, false, 0.0));
        mux_ok.update_crsf(rc_frame(300_000, 99, true, false, 0.0));
        assert!(mux_ok.step(300_000).armed);

        // 2. Ground idle 10_000_000 us auto-disarm boundary (10_000_000 us stays armed, 10_000_001 us disarms):
        let mut t = 300_000_u64;
        while t < 10_300_000 {
            t = (t + 100_000).min(10_300_000);
            mux_ok.update_crsf(rc_frame(t, 99, true, false, 0.0));
            mux_ok.update_companion_command(
                t,
                CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: t,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            );
            let out = mux_ok.step(t);
            assert!(out.armed && !out.has_launched);
            assert_eq!(
                out.safe_envelope().demand(),
                SafeDemand::CompanionAutonomous(SafeAutonomousDemand::GroundIdle)
            );
        }
        mux_ok.update_crsf(rc_frame(10_300_001, 99, true, false, 0.0));
        mux_ok.update_companion_command(
            10_300_001,
            CompanionCommand {
                seq: 3,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_300_001,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        let auto_disarmed = mux_ok.step(10_300_001);
        assert!(!auto_disarmed.armed && !mux_ok.seen_clean_disarm());

        // 3. Exact 500_000 us launch dwell & threshold boundaries across Quadcopter, Rover, and SurfaceBoat:
        // (a) Quadcopter manual throttle == 0.25 does NOT count; interruption resets dwell;
        //     0.250_1 latches at exact +500_000 us from first qualifying sample!
        let mut q = CommandMux::new();
        q.update_crsf(rc_frame(0, 99, false, true, 0.0));
        let _ = q.step(0);
        q.update_crsf(rc_frame(10_000, 99, true, true, 0.0));
        let _ = q.step(10_000);
        for dt in [150_000_u64, 300_000, 450_000, 600_000] {
            q.update_crsf(rc_frame(10_000 + dt, 99, true, true, 0.25));
            assert!(!q.step(10_000 + dt).has_launched);
        }
        // Hold 0.30 starting at 620_000 for 390_000 us, drop to 0.25 at 1_020_000 (resets dwell),
        // then start 0.250_1 at 1_030_000 and verify 1_529_999 (`499_999 us`) vs 1_530_000 (`500_000 us`)!
        for t_hold in [620_000_u64, 770_000, 920_000, 1_010_000] {
            q.update_crsf(rc_frame(t_hold, 99, true, true, 0.30));
            assert!(!q.step(t_hold).has_launched);
        }
        q.update_crsf(rc_frame(1_020_000, 99, true, true, 0.25));
        assert!(!q.step(1_020_000).has_launched);
        for dt in [0_u64, 150_000, 300_000, 450_000, 499_999] {
            q.update_crsf(rc_frame(1_030_000 + dt, 99, true, true, 0.250_1));
            assert!(!q.step(1_030_000 + dt).has_launched);
        }
        q.update_crsf(rc_frame(1_530_000, 99, true, true, 0.250_1));
        assert!(q.step(1_530_000).has_launched);

        // Delayed first step after 500_000 us of idle RC MUST NOT credit pre-intent idle time:
        let mut q_delayed = CommandMux::new();
        q_delayed.update_crsf(rc_frame(0, 99, false, true, 0.0));
        q_delayed.update_crsf(rc_frame(0, 99, true, true, 0.0));
        assert!(q_delayed.step(0).armed);
        for idle_t in [150_000_u64, 300_000, 450_000] {
            q_delayed.update_crsf(rc_frame(idle_t, 99, true, true, 0.0));
        }
        q_delayed.update_crsf(rc_frame(500_000, 99, true, true, 0.30));
        assert!(!q_delayed.step(500_001).has_launched);
        for launch_t in [650_000_u64, 800_000, 950_000, 999_999] {
            q_delayed.update_crsf(rc_frame(launch_t, 99, true, true, 0.30));
            assert!(!q_delayed.step(launch_t).has_launched);
        }
        q_delayed.update_crsf(rc_frame(1_000_000, 99, true, true, 0.30));
        assert!(q_delayed.step(1_000_000).has_launched);

        // Background companion climb during idle P1 override starts dwell only after override releases,
        // and > 200_000 us heartbeat gap in note_companion_heartbeat resets companion launch dwell:
        let mut q_ovr_hold =
            CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        q_ovr_hold.update_crsf(rc_frame(0, 99, false, true, 0.0));
        q_ovr_hold.update_crsf(rc_frame(10_000, 99, true, true, 0.0));
        assert!(q_ovr_hold.step(10_000).armed);
        q_ovr_hold.update_companion_command(
            20_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 20_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.2,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        q_ovr_hold.update_crsf(rc_frame(150_000, 99, true, true, 0.0));
        assert!(!q_ovr_hold.step(150_000).has_launched);
        q_ovr_hold.update_companion_command(
            200_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 200_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.2,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        // Release P1 override at 250_000 us -> companion dwell starts at 250_000 (not 20_000)!
        q_ovr_hold.update_crsf(rc_frame(250_000, 99, true, false, 0.0));
        for c_t in [400_000_u64, 550_000, 700_000, 749_999] {
            q_ovr_hold.update_companion_command(
                c_t,
                CompanionCommand {
                    seq: 3,
                    mcu_session_nonce: 1,
                    producer_mcu_us: c_t,
                    source_age_us: 0,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -0.2,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            assert!(!q_ovr_hold.step(c_t).has_launched);
        }
        // Inject a 200_001 us heartbeat gap (`550_000 -> 750_001`) while only 200 ms into dwell ->
        // resets companion_launch_since_us without stepping into P4, so dwell restarts at 760_000!
        let mut q_hb_gap =
            CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        q_hb_gap.update_crsf(rc_frame(0, 99, false, true, 0.0));
        q_hb_gap.update_crsf(rc_frame(10_000, 99, true, true, 0.0));
        assert!(q_hb_gap.step(10_000).armed);
        q_hb_gap.update_crsf(rc_frame(20_000, 99, true, false, 0.0));
        for c_t in [20_000_u64, 170_000, 320_000] {
            q_hb_gap.update_companion_command(
                c_t,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: c_t,
                    source_age_us: 0,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -0.2,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            assert!(!q_hb_gap.step(c_t).has_launched);
        }
        // Also complete `q_ovr_hold` at `250_000 + 500_000 = 750_000`!
        q_ovr_hold.update_companion_command(
            750_000,
            CompanionCommand {
                seq: 4,
                mcu_session_nonce: 1,
                producer_mcu_us: 750_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.2,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert!(q_ovr_hold.step(750_000).has_launched);

        // Now inject a 200_001 us heartbeat gap (`320_000 -> 520_001`) in `q_hb_gap` before step(),
        // then resume climb at `530_000`: must NOT launch at `520_000`..`1_029_999`, launches at `1_030_000`!
        q_hb_gap.note_companion_heartbeat(520_001);
        for c_t in [530_000_u64, 680_000, 830_000, 980_000, 1_029_999] {
            q_hb_gap.update_companion_command(
                c_t,
                CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: c_t,
                    source_age_us: 0,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -0.2,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            assert!(!q_hb_gap.step(c_t).has_launched);
        }
        q_hb_gap.update_companion_command(
            1_030_000,
            CompanionCommand {
                seq: 3,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_030_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.2,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert!(q_hb_gap.step(1_030_000).has_launched);

        // Cover:
        // (i) CRSF reconnect with override=false AFTER >150ms CRSF silence (while companion climb
        //     is already active under RcPolicy::Optional) preserves companion_launch_since_us;
        // (ii) Direct >200ms update_companion_command gap (200_001 us <= 300_000 us teleop deadman)
        //      AND >300ms teleop deadman gap with fresh heartbeats both reset companion dwell;
        // (iii) Sub-threshold TeleopVelocity (`vz = -0.05`) held >= 500ms never launches, and
        //       deadman-stale-on-arrival TeleopVelocity (`rx_us - ts == 300_001`) never starts dwell!
        let mut q_edges = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        q_edges.update_crsf(rc_frame(0, 99, false, true, 0.0));
        q_edges.update_crsf(rc_frame(10_000, 99, true, true, 0.0));
        assert!(q_edges.step(10_000).armed);
        // Let P1 override expire at 160_001 us (`> 150_000 us`), then start companion sub-threshold
        // TeleopVelocity (`vz = -0.05`) for 600_000 us -> must NOT launch!
        for c_t in [165_000_u64, 315_000, 465_000, 615_000, 765_000] {
            q_edges.update_companion_command(
                c_t,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: c_t,
                    source_age_us: 0,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -0.05,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            assert!(!q_edges.step(c_t).has_launched);
        }
        // Feed a relayed climb packet already deadman-expired on arrival (`source_age_us == 300_001`):
        // must NOT start launch dwell at 900_000!
        q_edges.update_companion_command(
            900_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 900_000,
                source_age_us: 300_001,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.2,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        // Start fresh climb at 1_000_000: if stale-on-arrival wrongly started at 900_000, it would
        // launch at 1_400_000 instead of 1_500_000!
        q_edges.update_companion_command(
            1_000_000,
            CompanionCommand {
                seq: 3,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_000_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.2,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        // Direct 200_001 us gap in update_companion_command (`1_000_000 -> 1_200_001`, still <= 300_000 us
        // teleop deadman!) without stepping in between -> resets dwell to 1_200_001!
        q_edges.update_companion_command(
            1_200_001,
            CompanionCommand {
                seq: 4,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_200_001,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.2,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert!(!q_edges.step(1_200_001).has_launched);
        // Keep heartbeats fresh at 1_350_000 and 1_490_000, then send next Teleop command at 1_500_002
        // (`300_001 us > TELEOP_DEADMAN_US` after 1_200_001!) -> resets dwell to 1_500_002!
        q_edges.note_companion_heartbeat(1_350_000);
        q_edges.note_companion_heartbeat(1_490_000);
        q_edges.update_companion_command(
            1_500_002,
            CompanionCommand {
                seq: 5,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_500_002,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.2,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert!(!q_edges.step(1_500_002).has_launched);
        q_edges.update_companion_command(
            1_650_002,
            CompanionCommand {
                seq: 6,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_650_002,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.2,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert!(!q_edges.step(1_650_002).has_launched);
        // Reconnect CRSF at 1_750_000 (`> 150_000 us` after last CRSF at 10_000) with override=false:
        // because P1 override was NOT active prior to 1_750_000, companion dwell from 1_500_002 MUST NOT reset!
        q_edges.update_crsf(rc_frame(1_750_000, 99, true, false, 0.0));
        for c_t in [1_800_002_u64, 1_950_002, 2_000_001] {
            q_edges.update_companion_command(
                c_t,
                CompanionCommand {
                    seq: 7,
                    mcu_session_nonce: 1,
                    producer_mcu_us: c_t,
                    source_age_us: 0,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -0.2,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            assert!(!q_edges.step(c_t).has_launched);
        }
        q_edges.update_crsf(rc_frame(2_000_002, 99, true, false, 0.0));
        q_edges.update_companion_command(
            2_000_002,
            CompanionCommand {
                seq: 8,
                mcu_session_nonce: 1,
                producer_mcu_us: 2_000_002,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.2,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert!(q_edges.step(2_000_002).has_launched);

        // Controlled landing via note_touchdown() keeps armed == true, clears has_launched, and restarts 10 s window:
        q.update_crsf(rc_frame(2_000_000, 99, true, true, 0.0));
        let _ = q.step(2_000_000);
        q.note_touchdown();
        assert!(q.is_armed() && !q.has_launched());
        let mut t_land = 2_000_000_u64;
        while t_land < 12_000_000 {
            t_land = (t_land + 100_000).min(12_000_000);
            q.update_crsf(rc_frame(t_land, 99, true, true, 0.0));
            assert!(q.step(t_land).armed);
        }
        q.update_crsf(rc_frame(12_000_001, 99, true, true, 0.0));
        assert!(!q.step(12_000_001).armed);

        // (b) Airborne CompanionMode::Disarmed enters LevelDescent without resetting countdown on repeated frames,
        //     and expires to Disarm at exact +30_000_001 us (setting seen_companion_disarm = true)!
        let mut q_air = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        q_air.update_crsf(rc_frame(0, 99, false, false, 0.0));
        q_air.update_companion_command(
            0,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 0,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        q_air.update_crsf(rc_frame(5_000, 99, true, false, 0.0));
        assert!(q_air.step(5_000).armed);
        q_air.update_companion_command(
            10_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.06,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        q_air.update_crsf(rc_frame(10_000, 99, true, false, 0.0));
        let _ = q_air.step(10_000);
        for t_climb in [200_000_u64, 400_000, 509_999] {
            q_air.update_companion_command(
                t_climb,
                CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: t_climb,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -0.06,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            assert!(!q_air.step(t_climb).has_launched);
        }
        q_air.update_companion_command(
            510_000,
            CompanionCommand {
                seq: 3,
                mcu_session_nonce: 1,
                producer_mcu_us: 510_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.06,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert!(q_air.step(510_000).has_launched);

        // Airborne Disarmed at 1_000_000 us starts 30 s LevelDescent; repeated Disarmed at +10 s / +20 s / +30 s keep original deadline!
        for &t_dis in &[1_000_000_u64, 11_000_000, 21_000_000, 31_000_000] {
            q_air.update_companion_command(
                t_dis,
                CompanionCommand {
                    seq: 10,
                    mcu_session_nonce: 1,
                    producer_mcu_us: t_dis,
                    source_age_us: 0,
                    mode: CompanionMode::Disarmed,
                },
            );
            let out = q_air.step(t_dis);
            assert!(out.armed);
            assert_eq!(
                out.command,
                MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
            );
        }
        q_air.update_companion_command(
            31_000_001,
            CompanionCommand {
                seq: 11,
                mcu_session_nonce: 1,
                producer_mcu_us: 31_000_001,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        let expired = q_air.step(31_000_001);
        assert!(!expired.armed);
        assert_eq!(
            expired.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );
        // Because from_companion_disarm was true, seen_companion_disarm is latched for subsequent network arming:
        q_air.update_companion_command(
            31_010_000,
            CompanionCommand {
                seq: 12,
                mcu_session_nonce: 1,
                producer_mcu_us: 31_010_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        assert_eq!(
            q_air.request_network_arm(
                31_010_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 31_010_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                }
            ),
            Ok(())
        );

        // (c) Rover SurfaceBrake (2_000_000 us timeout) + touchdown during P4 immediate disarm,
        //     and SurfaceBoat ZeroThrust (1_000_000 us timeout):
        for (domain, expected_action, timeout_us) in [
            (
                VehicleDomain::Rover,
                FailsafeAction::SurfaceBrake,
                ROVER_FAILSAFE_BRAKE_TIMEOUT_US,
            ),
            (
                VehicleDomain::SurfaceBoat,
                FailsafeAction::ZeroThrust,
                BOAT_FAILSAFE_ZERO_THRUST_TIMEOUT_US,
            ),
        ] {
            let mut m = CommandMux::with_rc_policy(domain, RcPolicy::Optional);
            let neutral_rc = |last_frame_us: u64, arm_switch_active: bool| CrsfInput {
                last_frame_us,
                last_link_stats_us: last_frame_us,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 99,
                arm_switch_active,
                override_switch_active: false,
                aux_posture_stand: false,
                roll_norm: 0.0,
                pitch_norm: 0.0,
                yaw_norm: 0.0,
                throttle_norm: 0.0,
            };
            m.update_crsf(neutral_rc(0, false));
            m.update_companion_command(
                0,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 0,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            );
            m.update_crsf(neutral_rc(5_000, true));
            assert!(m.step(5_000).armed);
            // Verify yaw_rate == 0.05 boundary does NOT launch, while 0.06 launches at +500_000 us:
            m.update_companion_command(
                10_000,
                CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 10_000,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.03,
                        vy_m_s: 0.04,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.05,
                    },
                },
            );
            m.update_crsf(neutral_rc(10_000, true));
            assert!(m.step(10_000).armed);
            for t_idle in [200_000_u64, 400_000, 600_000] {
                m.update_companion_command(
                    t_idle,
                    CompanionCommand {
                        seq: 2,
                        mcu_session_nonce: 1,
                        producer_mcu_us: t_idle,
                        source_age_us: 0,
                        mode: CompanionMode::AutonomousVelocity {
                            vx_m_s: 0.03,
                            vy_m_s: 0.04,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: -0.05,
                        },
                    },
                );
                assert!(!m.step(t_idle).has_launched);
            }
            for t_go in [750_000_u64, 950_000, 1_150_000, 1_249_999] {
                m.update_companion_command(
                    t_go,
                    CompanionCommand {
                        seq: 3,
                        mcu_session_nonce: 1,
                        producer_mcu_us: t_go,
                        source_age_us: 0,
                        mode: CompanionMode::AutonomousVelocity {
                            vx_m_s: 0.0,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.06,
                        },
                    },
                );
                assert!(!m.step(t_go).has_launched);
            }
            m.update_companion_command(
                1_250_000,
                CompanionCommand {
                    seq: 4,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 1_250_000,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.06,
                    },
                },
            );
            assert!(m.step(1_250_000).has_launched);

            // Enter P4 at 1_450_001 us (200_001 us after 1_250_000):
            let fs_start = 1_450_001_u64;
            let out_start = m.step(fs_start);
            assert!(out_start.armed);
            assert_eq!(out_start.command, MuxCommand::McuFailsafe(expected_action));

            let out_edge = m.step(fs_start + timeout_us);
            assert!(out_edge.armed);
            assert_eq!(out_edge.command, MuxCommand::McuFailsafe(expected_action));

            if domain == VehicleDomain::Rover {
                // Also verify note_touchdown() during active P4 disarms immediately on a clone:
                let mut m_td = m.clone();
                m_td.note_touchdown();
                assert!(!m_td.is_armed() && !m_td.seen_clean_disarm());
            }

            let out_after = m.step(fs_start + timeout_us + 1);
            assert!(!out_after.armed);
            assert_eq!(
                out_after.command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );
        }

        // 4. Planar launch speed boundaries, surface manual CRSF launch dwell, immediate update_crsf
        //    pre-step ground disarm + P4 authority transition under RcPolicy::Required vs Optional,
        //    network-arm RC edge cases, and stale CompanionMode::Disarmed 200_000 vs 200_001 us expiry:
        assert!(
            !VelocitySetpoint {
                vx_m_s: 0.05,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            }
            .has_planar_launch_speed()
        );
        assert!(
            !VelocitySetpoint {
                vx_m_s: 0.0,
                vy_m_s: 0.05,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            }
            .has_planar_launch_speed()
        );
        assert!(
            VelocitySetpoint {
                vx_m_s: 0.0,
                vy_m_s: 0.050_1,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            }
            .has_planar_launch_speed()
        );
        assert!(
            VelocitySetpoint {
                vx_m_s: 0.036,
                vy_m_s: 0.036,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            }
            .has_planar_launch_speed()
        );

        // Surface manual DirectCrsfOverride launch dwell (idle pitch == 0.05 stays unlaunched; 0.06 launches at +500_000 us):
        let mut rov_rc = CommandMux::for_domain(VehicleDomain::Rover);
        rov_rc.update_crsf(CrsfInput {
            last_frame_us: 0,
            last_link_stats_us: 0,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: false,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        rov_rc.update_crsf(CrsfInput {
            last_frame_us: 10_000,
            last_link_stats_us: 10_000,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        assert!(rov_rc.step(10_000).armed);
        for t_us in [150_000_u64, 300_000, 450_000, 550_000] {
            rov_rc.update_crsf(CrsfInput {
                last_frame_us: t_us,
                last_link_stats_us: t_us,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 99,
                arm_switch_active: true,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm: 0.0,
                pitch_norm: 0.05,
                yaw_norm: 0.0,
                throttle_norm: 0.0,
            });
            assert!(!rov_rc.step(t_us).has_launched);
        }
        for t_us in [700_000_u64, 850_000, 1_000_000, 1_150_000, 1_199_999] {
            rov_rc.update_crsf(CrsfInput {
                last_frame_us: t_us,
                last_link_stats_us: t_us,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 99,
                arm_switch_active: true,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm: 0.0,
                pitch_norm: 0.06,
                yaw_norm: 0.0,
                throttle_norm: 0.0,
            });
            assert!(!rov_rc.step(t_us).has_launched);
        }
        rov_rc.update_crsf(CrsfInput {
            last_frame_us: 1_200_000,
            last_link_stats_us: 1_200_000,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.06,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        assert!(rov_rc.step(1_200_000).has_launched);
        // Also verify negative reverse drive (`pitch_norm = -0.06`) launches Rover while `-0.05` stays idle:
        let mut rov_rev = CommandMux::for_domain(VehicleDomain::Rover);
        rov_rev.update_crsf(CrsfInput {
            last_frame_us: 0,
            last_link_stats_us: 0,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: false,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        rov_rev.update_crsf(CrsfInput {
            last_frame_us: 0,
            last_link_stats_us: 0,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        assert!(rov_rev.step(0).armed);
        for t_us in [100_000_u64, 250_000, 400_000, 550_000] {
            rov_rev.update_crsf(CrsfInput {
                last_frame_us: t_us,
                last_link_stats_us: t_us,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 99,
                arm_switch_active: true,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm: 0.8,
                pitch_norm: -0.05,
                yaw_norm: 0.8,
                throttle_norm: 0.0,
            });
            assert!(!rov_rev.step(t_us).has_launched);
        }
        for t_us in [600_000_u64, 750_000, 900_000, 1_050_000, 1_099_999] {
            rov_rev.update_crsf(CrsfInput {
                last_frame_us: t_us,
                last_link_stats_us: t_us,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 99,
                arm_switch_active: true,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm: 0.0,
                pitch_norm: -0.06,
                yaw_norm: 0.0,
                throttle_norm: 0.0,
            });
            assert!(!rov_rev.step(t_us).has_launched);
        }
        rov_rev.update_crsf(CrsfInput {
            last_frame_us: 1_100_000,
            last_link_stats_us: 1_100_000,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: -0.06,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        assert!(rov_rev.step(1_100_000).has_launched);

        // SurfaceBoat manual RC launch-dwell vs conservative pre-arm check:
        // (i) Conservative raw pre-arm check STILL blocks arming on opposing `+0.5` roll + `-0.5` yaw!
        let mut boat_prearm_cancel = CommandMux::for_domain(VehicleDomain::SurfaceBoat);
        boat_prearm_cancel.update_crsf(CrsfInput {
            last_frame_us: 0,
            last_link_stats_us: 0,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: false,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        let _ = boat_prearm_cancel.step(0);
        boat_prearm_cancel.update_crsf(CrsfInput {
            last_frame_us: 1_000,
            last_link_stats_us: 1_000,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.5,
            pitch_norm: 0.0,
            yaw_norm: -0.5,
            throttle_norm: 0.0,
        });
        assert!(!boat_prearm_cancel.step(1_000).armed);

        // (ii) After a clean idle arm, opposing `+0.5` roll + `-0.5` yaw (and sub-threshold `+0.53` roll + `-0.48` yaw -> `yaw_norm == +0.05` + `pitch_norm == -0.05`)
        //      command zero / `<= 0.05` effective thruster output across 502 ticks (`1..=502 ms`), NEVER latch `has_launched`,
        //      and centered sticks afterwards auto-disarm cleanly at `10_000_001 us` (`10.000001 s`, disarmed at `10.1 s`)!
        let mut boat_cancel = CommandMux::for_domain(VehicleDomain::SurfaceBoat);
        boat_cancel.update_crsf(CrsfInput {
            last_frame_us: 0,
            last_link_stats_us: 0,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: false,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        let _ = boat_cancel.step(0);
        boat_cancel.update_crsf(CrsfInput {
            last_frame_us: 0,
            last_link_stats_us: 0,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        assert!(boat_cancel.step(0).armed);
        for tick in 1..=502_u64 {
            let t = tick * 1_000;
            boat_cancel.update_crsf(CrsfInput {
                last_frame_us: t,
                last_link_stats_us: t,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 99,
                arm_switch_active: true,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm: 0.5,
                pitch_norm: 0.0,
                yaw_norm: -0.5,
                throttle_norm: 0.0,
            });
            let out = boat_cancel.step(t);
            assert!(out.armed && !out.has_launched);
            let mix = mix_safe_envelope(
                VehicleDomain::SurfaceBoat,
                &out.safe_envelope(),
                BodyFeedback::level_at_rest(),
            );
            assert_eq!(mix.actuators[0].abs().max(mix.actuators[1].abs()), 0.0);
        }
        // Also check exact `0.05` IEEE-754 boundary on effective surge (`-0.05`) and effective yaw (`-0.05`):
        for t in [600_000_u64, 750_000, 900_000, 1_050_000, 1_200_000] {
            boat_cancel.update_crsf(CrsfInput {
                last_frame_us: t,
                last_link_stats_us: t,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 99,
                arm_switch_active: true,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm: 0.0,
                pitch_norm: -0.05,
                yaw_norm: -0.05,
                throttle_norm: 0.0,
            });
            assert!(!boat_cancel.step(t).has_launched);
        }
        // Center sticks up to 10_000_000 us -> still armed; at 10_000_001 us and 10_100_000 us (`10.1 s`) -> auto-disarmed!
        let mut t_b = 1_200_000_u64;
        while t_b < 10_000_000 {
            t_b = (t_b + 100_000).min(10_000_000);
            boat_cancel.update_crsf(CrsfInput {
                last_frame_us: t_b,
                last_link_stats_us: t_b,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 99,
                arm_switch_active: true,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm: 0.0,
                pitch_norm: 0.0,
                yaw_norm: 0.0,
                throttle_norm: 0.0,
            });
            assert!(boat_cancel.step(t_b).armed);
        }
        boat_cancel.update_crsf(CrsfInput {
            last_frame_us: 10_000_001,
            last_link_stats_us: 10_000_001,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        assert!(!boat_cancel.step(10_000_001).armed);
        boat_cancel.update_crsf(CrsfInput {
            last_frame_us: 10_100_000,
            last_link_stats_us: 10_100_000,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: false,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        assert!(!boat_cancel.step(10_100_000).armed);

        // (iii) Real boat surge demand (`pitch_norm = -0.06`, zero yaw) AND real boat differential
        //       yaw demand (`roll_norm = 0.04, yaw_norm = 0.02` -> `yaw_norm = +0.06`, zero surge)
        //       both command non-zero thruster output and latch `has_launched` at `500 ms`!
        for (r_b, p_b, y_b) in [(0.0_f32, -0.06_f32, 0.0_f32), (0.04, 0.0, 0.02)] {
            let mut boat_go = CommandMux::for_domain(VehicleDomain::SurfaceBoat);
            boat_go.update_crsf(CrsfInput {
                last_frame_us: 0,
                last_link_stats_us: 0,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 99,
                arm_switch_active: false,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm: 0.0,
                pitch_norm: 0.0,
                yaw_norm: 0.0,
                throttle_norm: 0.0,
            });
            let _ = boat_go.step(0);
            boat_go.update_crsf(CrsfInput {
                last_frame_us: 0,
                last_link_stats_us: 0,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 99,
                arm_switch_active: true,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm: 0.0,
                pitch_norm: 0.0,
                yaw_norm: 0.0,
                throttle_norm: 0.0,
            });
            assert!(boat_go.step(0).armed);
            for t_us in [1_000_u64, 150_000, 300_000, 450_000, 500_999] {
                boat_go.update_crsf(CrsfInput {
                    last_frame_us: t_us,
                    last_link_stats_us: t_us,
                    link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                    link_quality: 99,
                    arm_switch_active: true,
                    override_switch_active: true,
                    aux_posture_stand: false,
                    roll_norm: r_b,
                    pitch_norm: p_b,
                    yaw_norm: y_b,
                    throttle_norm: 0.0,
                });
                let out = boat_go.step(t_us);
                assert!(!out.has_launched);
                let mix = mix_safe_envelope(
                    VehicleDomain::SurfaceBoat,
                    &out.safe_envelope(),
                    BodyFeedback::level_at_rest(),
                );
                assert!(mix.actuators[0].abs().max(mix.actuators[1].abs()) > 0.05);
            }
            boat_go.update_crsf(CrsfInput {
                last_frame_us: 501_000,
                last_link_stats_us: 501_000,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 99,
                arm_switch_active: true,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm: r_b,
                pitch_norm: p_b,
                yaw_norm: y_b,
                throttle_norm: 0.0,
            });
            assert!(boat_go.step(501_000).has_launched);
        }

        // Required RC loss on the ground (`> 150_000 us` timeout OR `lq == 0` / `NaN` / `already_stale`)
        // while armed under fresh CompanionMode::HoldPosition MUST emit `McuFailsafe(FailsafeAction::Disarm)`
        // and increment `transitions.to_mcu_failsafe` (not `CompanionAutonomous` with `armed == false`):
        let mut g_p4_timeout =
            CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Required);
        g_p4_timeout.update_companion_command(
            10_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        g_p4_timeout.update_crsf(rc_frame(10_000, 99, false, false, 0.0));
        g_p4_timeout.update_crsf(rc_frame(20_000, 99, true, false, 0.0));
        let armed_p3 = g_p4_timeout.step(20_000);
        assert!(armed_p3.armed && !armed_p3.has_launched);
        assert_eq!(armed_p3.authority(), ControlAuthority::CompanionAutonomous);
        let fs_before = g_p4_timeout.transitions().to_mcu_failsafe;

        // Clone to test back-to-back lq == 0 frames before step() under fresh HoldPosition:
        let mut g_p4_lq0 = g_p4_timeout.clone();
        g_p4_lq0.update_companion_command(
            30_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 30_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        g_p4_lq0.update_crsf(rc_frame(30_000, 0, true, false, 0.0));
        assert!(!g_p4_lq0.is_armed());
        g_p4_lq0.update_crsf(rc_frame(31_000, 0, true, false, 0.0));
        let out_lq0 = g_p4_lq0.step(31_000);
        assert!(!out_lq0.armed);
        assert_eq!(
            out_lq0.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );
        assert_eq!(g_p4_lq0.transitions().to_mcu_failsafe, fs_before + 1);
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Quadcopter,
                &out_lq0.safe_envelope(),
                BodyFeedback::default(),
            )
            .actuators,
            [0.0; ACTUATOR_CHANNELS]
        );

        // Step timeout at 170_001 us (`> 150_000 us` RC age) with fresh HoldPosition at 170_001 us:
        g_p4_timeout.update_companion_command(
            170_001,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 170_001,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        let out_timeout = g_p4_timeout.step(170_001);
        assert!(!out_timeout.armed);
        assert_eq!(
            out_timeout.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );
        assert_eq!(g_p4_timeout.transitions().to_mcu_failsafe, fs_before + 1);

        // Immediate update_crsf (before step) ground-disarm checks under RcPolicy::Required vs Optional:
        let mut g_req = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Required);
        g_req.update_crsf(rc_frame(210_000, 99, false, true, 0.0));
        g_req.update_crsf(rc_frame(220_000, 99, true, true, 0.0));
        assert!(g_req.step(220_000).armed);

        let mut c_lq0 = g_req.clone();
        c_lq0.update_crsf(rc_frame(230_000, 0, true, true, 0.0));
        assert!(!c_lq0.is_armed());

        let mut c_nan = g_req.clone();
        let mut nan_rc = rc_frame(230_000, 99, true, true, 0.0);
        nan_rc.pitch_norm = f32::NAN;
        c_nan.update_crsf(nan_rc);
        assert!(!c_nan.is_armed());

        let mut c_stale = g_req.clone();
        c_stale.update_crsf(rc_frame(300_000, 99, true, true, 0.0));
        assert!(c_stale.step(300_000).armed);
        c_stale.update_crsf(rc_frame(149_999, 99, true, true, 0.0));
        assert!(!c_stale.is_armed());

        let mut c_gap = g_req.clone();
        c_gap.update_crsf(rc_frame(220_000 + CRSF_TIMEOUT_US + 1, 99, true, true, 0.0));
        assert!(!c_gap.is_armed());

        let mut g_opt = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        g_opt.update_crsf(rc_frame(10_000, 99, false, true, 0.0));
        g_opt.update_crsf(rc_frame(20_000, 99, true, true, 0.0));
        assert!(g_opt.step(20_000).armed);
        g_opt.update_crsf(rc_frame(20_000 + CRSF_TIMEOUT_US + 1, 99, true, true, 0.0));
        assert!(g_opt.is_armed());

        // Network-arm RC edge cases:
        // (i) lq == 0 with arm_switch_active == false does NOT veto network arm (link is disconnected)
        // (ii) fresh hot-switch arm=true with override=false and throttle=0.8 succeeds (override is off)
        // (iii) fresh hot-switch arm=true with override=true is refused even at idle throttle=0.0
        //       so network arming never hands off straight into P1 override motion/attitude torque.
        for (rc_case, expected) in [
            (rc_frame(10_000, 0, false, false, 0.0), Ok(())),
            (rc_frame(10_000, 99, true, false, 0.8), Ok(())),
            (
                rc_frame(10_000, 99, true, true, 0.0),
                Err(NetworkArmReject::SetpointNotNeutral),
            ),
        ] {
            let mut na = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            na.update_crsf(rc_case);
            assert!(!na.is_armed());
            na.update_companion_command(
                10_000,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 10_000,
                    source_age_us: 0,
                    mode: CompanionMode::Disarmed,
                },
            );
            na.update_companion_command(
                11_000,
                CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 11_000,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            );
            assert_eq!(
                na.request_network_arm(
                    11_000,
                    NetworkArmRequest {
                        seq: 1,
                        timestamp_us: 11_000,
                        clock_locked: true,
                        vehicle_stationary: true,
                    }
                ),
                expected
            );
            assert_eq!(na.is_armed(), expected.is_ok());
        }

        // Stale CompanionMode::Disarmed (200_000 vs 200_001 us) with fresh Ping heartbeat:
        let mut stale_dis =
            CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        stale_dis.update_companion_command(
            50_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 50_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        stale_dis.note_companion_heartbeat(250_000);
        assert_eq!(
            stale_dis.step(250_000).command,
            MuxCommand::CompanionAutonomous(AutonomousAction::Disarm)
        );
        stale_dis.note_companion_heartbeat(250_001);
        assert_eq!(
            stale_dis.step(250_001).command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );

        // Bidirectional uninterrupted authority handover during launch dwell (Finding 2):
        // Run every handover scenario in BOTH `rc_first == true` (`firmware/bbpilot/src/main.rs`
        // `step_mux_with_inputs`: `update_crsf` -> `update_companion_command` -> `note_companion_heartbeat` -> `step`)
        // and `rc_first == false` (`update_companion_command` -> `note_companion_heartbeat` -> `update_crsf` -> `step`).
        for rc_first in [true, false] {
            let apply_tick =
                |mux: &mut CommandMux, t: u64, rc: CrsfInput, cmd: Option<CompanionCommand>| {
                    if rc_first {
                        mux.update_crsf(rc);
                        if let Some(c) = cmd {
                            mux.update_companion_command(t, c);
                            mux.note_companion_heartbeat(t);
                        }
                    } else {
                        if let Some(c) = cmd {
                            mux.update_companion_command(t, c);
                            mux.note_companion_heartbeat(t);
                        }
                        mux.update_crsf(rc);
                    }
                    mux.step(t)
                };

            // (a) 1 kHz P1 throttle 0.60 on ticks 1..=400 -> seamless same-timestamp handover to
            //     P3 climb at 1 m/s (`vz_m_s = -1.0`) on ticks 401..=600 -> latches `has_launched`
            //     at 500 ms from tick 1 (`t = 501_000`), and Required RC loss on tick 601 enters
            //     armed `LevelDescent` instead of ground `Disarm`!
            let mut h_p1_p3 = CommandMux::new();
            h_p1_p3.update_crsf(rc_frame(0, 99, false, true, 0.0));
            let _ = h_p1_p3.step(0);
            h_p1_p3.update_crsf(rc_frame(0, 99, true, true, 0.0));
            assert!(h_p1_p3.step(0).armed);
            for tick in 1..=400_u64 {
                let t = tick * 1_000;
                let out = apply_tick(&mut h_p1_p3, t, rc_frame(t, 99, true, true, 0.60), None);
                assert!(!out.has_launched, "rc_first={rc_first} tick={tick}");
            }
            for tick in 401..=600_u64 {
                let t = tick * 1_000;
                let climb = CompanionCommand {
                    seq: tick as u32,
                    mcu_session_nonce: 1,
                    producer_mcu_us: t,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -1.0,
                        yaw_rate_rad_s: 0.0,
                    },
                };
                let out = apply_tick(
                    &mut h_p1_p3,
                    t,
                    rc_frame(t, 99, true, false, 0.0),
                    Some(climb),
                );
                if tick < 501 {
                    assert!(
                        !out.has_launched,
                        "rc_first={rc_first} latched early at tick={tick}"
                    );
                } else {
                    assert!(
                        out.has_launched,
                        "rc_first={rc_first} failed to latch at tick={tick}"
                    );
                }
            }
            let loss_climb = CompanionCommand {
                seq: 601,
                mcu_session_nonce: 1,
                producer_mcu_us: 601_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -1.0,
                    yaw_rate_rad_s: 0.0,
                },
            };
            let p1_p3_loss = apply_tick(
                &mut h_p1_p3,
                601_000,
                rc_frame(601_000, 0, true, false, 0.0),
                Some(loss_climb),
            );
            assert!(
                p1_p3_loss.armed && p1_p3_loss.has_launched,
                "rc_first={rc_first} disarmed on airborne RC loss"
            );
            assert_eq!(
                p1_p3_loss.command,
                MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
            );

            // (b) Reverse direction: P3 autonomous climb on ticks 1..=350 -> same-timestamp
            //     handover (companion switches to HoldPosition as pilot engages P1 throttle 0.60)
            //     on ticks 351..=501 -> latches at 500 ms from tick 1 (`t = 501_000`), and
            //     Required RC loss on tick 502 enters armed `LevelDescent`!
            let mut h_p3_p1 = CommandMux::new();
            h_p3_p1.update_companion_command(
                0,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 0,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            );
            h_p3_p1.update_crsf(rc_frame(0, 99, false, false, 0.0));
            let _ = h_p3_p1.step(0);
            h_p3_p1.update_crsf(rc_frame(0, 99, true, false, 0.0));
            assert!(h_p3_p1.step(0).armed);
            for tick in 1..=350_u64 {
                let t = tick * 1_000;
                let climb = CompanionCommand {
                    seq: (tick + 1) as u32,
                    mcu_session_nonce: 1,
                    producer_mcu_us: t,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -1.0,
                        yaw_rate_rad_s: 0.0,
                    },
                };
                let out = apply_tick(
                    &mut h_p3_p1,
                    t,
                    rc_frame(t, 99, true, false, 0.0),
                    Some(climb),
                );
                assert!(!out.has_launched);
            }
            for tick in 351..=501_u64 {
                let t = tick * 1_000;
                let hold = CompanionCommand {
                    seq: (tick + 1) as u32,
                    mcu_session_nonce: 1,
                    producer_mcu_us: t,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                };
                let out = apply_tick(
                    &mut h_p3_p1,
                    t,
                    rc_frame(t, 99, true, true, 0.60),
                    Some(hold),
                );
                if tick < 501 {
                    assert!(
                        !out.has_launched,
                        "rc_first={rc_first} latched early at tick={tick}"
                    );
                } else {
                    assert!(
                        out.has_launched,
                        "rc_first={rc_first} failed to latch at tick={tick}"
                    );
                }
            }
            let p3_p1_loss = apply_tick(
                &mut h_p3_p1,
                502_000,
                rc_frame(502_000, 0, true, true, 0.60),
                None,
            );
            assert!(p3_p1_loss.armed && p3_p1_loss.has_launched);
            assert_eq!(
                p3_p1_loss.command,
                MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
            );

            // (c) Handover interrupted by a positive-duration 1-tick idle / HoldPosition gap
            //     restarts dwell cleanly in both update orders:
            let mut h_gap = CommandMux::new();
            h_gap.update_crsf(rc_frame(0, 99, false, true, 0.0));
            let _ = h_gap.step(0);
            h_gap.update_crsf(rc_frame(1_000, 99, true, true, 0.0));
            assert!(h_gap.step(1_000).armed);
            for tick in [2_000_u64, 150_000, 300_000, 400_000] {
                h_gap.update_crsf(rc_frame(tick, 99, true, true, 0.60));
                assert!(!h_gap.step(tick).has_launched);
            }
            // Release P1 override at 401_000 while companion is in HoldPosition (idle) -> resets dwell!
            let gap_out = apply_tick(
                &mut h_gap,
                401_000,
                rc_frame(401_000, 99, true, false, 0.0),
                Some(CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 401_000,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                }),
            );
            assert!(!gap_out.has_launched);
            // Start autonomous climb at 402_000 -> must NOT launch at 502_000 or 901_999; launches at 902_000!
            for t in [402_000_u64, 502_000, 620_000, 740_000, 860_000, 901_999] {
                let out = apply_tick(
                    &mut h_gap,
                    t,
                    rc_frame(t, 99, true, false, 0.0),
                    Some(CompanionCommand {
                        seq: 2,
                        mcu_session_nonce: 1,
                        producer_mcu_us: t,
                        source_age_us: 0,
                        mode: CompanionMode::AutonomousVelocity {
                            vx_m_s: 0.0,
                            vy_m_s: 0.0,
                            vz_m_s: -0.5,
                            yaw_rate_rad_s: 0.0,
                        },
                    }),
                );
                assert!(!out.has_launched);
            }
            let launched_after_gap = apply_tick(
                &mut h_gap,
                902_000,
                rc_frame(902_000, 99, true, false, 0.0),
                Some(CompanionCommand {
                    seq: 3,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 902_000,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -0.5,
                        yaw_rate_rad_s: 0.0,
                    },
                }),
            );
            assert!(launched_after_gap.has_launched);
        }

        // Batched RC loss + recovery in the same pre-step drain preserves P4 Disarm event (Finding 3):
        // Starting armed on the ground under CompanionAutonomous(HoldPosition), a batched
        // `[lq == 0, healthy arm=true ovr=false]` (and `[lq == 0, healthy arm=true ovr=true]`,
        // `[lq == 0, healthy arm=false]`, or `> 150 ms` gap reconnect) before `step` MUST emit
        // `McuFailsafe(FailsafeAction::Disarm)` and increment `to_mcu_failsafe` on that step!
        for recovery_rc in [
            rc_frame(20_500, 99, true, false, 0.0),
            rc_frame(20_500, 99, true, true, 0.0),
            rc_frame(20_500, 99, false, false, 0.0),
        ] {
            let mut batch_mux = CommandMux::new();
            batch_mux.update_companion_command(
                10_000,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 10_000,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            );
            batch_mux.update_crsf(rc_frame(10_000, 99, false, false, 0.0));
            let _ = batch_mux.step(10_000);
            batch_mux.update_crsf(rc_frame(20_000, 99, true, false, 0.0));
            let armed_p3 = batch_mux.step(20_000);
            assert!(armed_p3.armed);
            assert_eq!(armed_p3.authority(), ControlAuthority::CompanionAutonomous);
            let p4_before = batch_mux.transitions().to_mcu_failsafe;

            // Drain two snapshots before calling step(): loss at 20_200, recovery at 20_500
            batch_mux.update_crsf(rc_frame(20_200, 0, true, false, 0.0));
            assert!(!batch_mux.is_armed());
            batch_mux.update_crsf(recovery_rc);
            assert!(!batch_mux.is_armed());

            let step_after_drain = batch_mux.step(21_000);
            assert!(!step_after_drain.armed);
            assert_eq!(
                step_after_drain.command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );
            assert_eq!(batch_mux.transitions().to_mcu_failsafe, p4_before + 1);
        }

        // Also cover > 150 ms CRSF gap detected inside `update_crsf(!connected_without_gap)` while
        // companion heartbeat stays fresh: next `step()` must report `McuFailsafe(Disarm)` + `to_mcu_failsafe`!
        let mut gap_drain = CommandMux::new();
        gap_drain.update_companion_command(
            10_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        gap_drain.update_crsf(rc_frame(10_000, 99, false, false, 0.0));
        let _ = gap_drain.step(10_000);
        gap_drain.update_crsf(rc_frame(20_000, 99, true, false, 0.0));
        assert!(gap_drain.step(20_000).armed);
        let p4_gap_before = gap_drain.transitions().to_mcu_failsafe;
        gap_drain.update_companion_command(
            170_001,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 170_001,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        gap_drain.update_crsf(rc_frame(170_001, 99, true, false, 0.0));
        assert!(!gap_drain.is_armed());
        let gap_out = gap_drain.step(170_001);
        assert_eq!(
            gap_out.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );
        assert_eq!(gap_drain.transitions().to_mcu_failsafe, p4_gap_before + 1);

        // Sub-step handover continuity & interruption boundaries under RcPolicy::Optional:
        // 1) P1 climbing 0..400 ms while fresh companion climb (Teleop & Autonomous) is active ->
        //    RC `lq == 0` at 401 ms or `> 150 ms` gap at 460 ms preserves `launch_since_us` so
        //    `step(500_000)` launches!
        for (use_gap, is_teleop) in [(false, false), (true, false), (false, true)] {
            let mut opt_ok =
                CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            opt_ok.update_crsf(rc_frame(0, 99, false, true, 0.0));
            let _ = opt_ok.step(0);
            opt_ok.update_crsf(rc_frame(0, 99, true, true, 0.0));
            assert!(opt_ok.step(0).armed);
            opt_ok.update_crsf(rc_frame(0, 99, true, true, 0.30));
            let _ = opt_ok.step(0);
            for t in [120_000_u64, 240_000, 300_000] {
                opt_ok.update_crsf(rc_frame(t, 99, true, true, 0.30));
                let _ = opt_ok.step(t);
            }
            let comp_mode = if is_teleop {
                CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.5,
                    yaw_rate_rad_s: 0.0,
                }
            } else {
                CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.5,
                    yaw_rate_rad_s: 0.0,
                }
            };
            if use_gap {
                opt_ok.update_companion_command(
                    450_000,
                    CompanionCommand {
                        seq: 1,
                        mcu_session_nonce: 1,
                        producer_mcu_us: 450_000,
                        source_age_us: 0,
                        mode: comp_mode,
                    },
                );
                // Reconnect RC > 150 ms after 300_000 (`460_000 - 300_000 = 160_000 > 150_000`) with ovr=false:
                opt_ok.update_crsf(rc_frame(460_000, 99, true, false, 0.0));
            } else {
                opt_ok.update_crsf(rc_frame(400_000, 99, true, true, 0.30));
                opt_ok.update_companion_command(
                    400_000,
                    CompanionCommand {
                        seq: 1,
                        mcu_session_nonce: 1,
                        producer_mcu_us: 400_000,
                        source_age_us: 0,
                        mode: comp_mode,
                    },
                );
                let _ = opt_ok.step(400_000);
                opt_ok.update_crsf(rc_frame(401_000, 0, true, true, 0.30));
            }
            opt_ok.update_companion_command(
                500_000,
                CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 500_000,
                    source_age_us: 0,
                    mode: comp_mode,
                },
            );
            assert!(opt_ok.step(500_000).has_launched);
        }

        // 2) Sub-step interruption when P1 drops (`lq == 0`, `> 150 ms` gap, or `ovr: true -> false`)
        //    while companion is idle (`HoldPosition`), heartbeat-stale, teleop-deadman-stale, or
        //    autonomous-setpoint-stale, followed in the SAME pre-step batch by resumed P1 or companion climb:
        //    `launch_since_us` MUST reset so `step(500_000)` does NOT launch!
        //    Case 0: companion idle -> RC `lq == 0` at 401_000 -> resumed P1 climb at 401_500
        //    Case 1: companion idle -> RC `> 150 ms` gap (`ovr = false`) at 460_000 -> resumed P1 climb at 460_500
        //    Case 2: teleop climb stamped at 0 (deadman-stale at 401_000, fresh heartbeat at 400_000) -> `ovr = false` at 401_000 -> resumed P1 climb at 401_500
        //    Case 3: auto climb stamped at 100_000 (setpoint-stale at 401_000, fresh heartbeat at 400_000) -> `ovr = false` at 401_000 -> resumed P1 climb at 401_500
        //    Case 4: teleop climb at 199_000 (heartbeat-stale `202_000 > 200_000` while setpoint `<= 300_000`) -> `ovr = false` at 401_000 -> resumed P1 climb at 401_500
        //    Case 5: companion HoldPosition at 350_000 -> `ovr = false` at 401_000 -> companion climb at 401_500
        for case_idx in 0..6_u8 {
            let mut sub_gap =
                CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            sub_gap.update_crsf(rc_frame(0, 99, false, true, 0.0));
            let _ = sub_gap.step(0);
            sub_gap.update_crsf(rc_frame(0, 99, true, true, 0.0));
            assert!(sub_gap.step(0).armed);
            sub_gap.update_crsf(rc_frame(0, 99, true, true, 0.30));
            if case_idx == 2 {
                sub_gap.update_companion_command(
                    0,
                    CompanionCommand {
                        seq: 1,
                        mcu_session_nonce: 1,
                        producer_mcu_us: 0,
                        source_age_us: 0,
                        mode: CompanionMode::TeleopVelocity {
                            vx_m_s: 0.0,
                            vy_m_s: 0.0,
                            vz_m_s: -0.5,
                            yaw_rate_rad_s: 0.0,
                        },
                    },
                );
            }
            let _ = sub_gap.step(0);
            for t in [100_000_u64, 199_000, 300_000] {
                sub_gap.update_crsf(rc_frame(t, 99, true, true, 0.30));
                if case_idx == 3 && t == 100_000 {
                    sub_gap.update_companion_command(
                        100_000,
                        CompanionCommand {
                            seq: 1,
                            mcu_session_nonce: 1,
                            producer_mcu_us: 100_000,
                            source_age_us: 0,
                            mode: CompanionMode::AutonomousVelocity {
                                vx_m_s: 0.0,
                                vy_m_s: 0.0,
                                vz_m_s: -0.5,
                                yaw_rate_rad_s: 0.0,
                            },
                        },
                    );
                }
                if case_idx == 4 && t == 199_000 {
                    sub_gap.update_companion_command(
                        199_000,
                        CompanionCommand {
                            seq: 1,
                            mcu_session_nonce: 1,
                            producer_mcu_us: 199_000,
                            source_age_us: 0,
                            mode: CompanionMode::TeleopVelocity {
                                vx_m_s: 0.0,
                                vy_m_s: 0.0,
                                vz_m_s: -0.5,
                                yaw_rate_rad_s: 0.0,
                            },
                        },
                    );
                }
                let _ = sub_gap.step(t);
            }
            if case_idx == 1 {
                sub_gap.update_crsf(rc_frame(460_000, 99, true, false, 0.0));
                sub_gap.update_crsf(rc_frame(460_500, 99, true, true, 0.30));
                sub_gap.update_crsf(rc_frame(500_000, 99, true, true, 0.30));
            } else {
                if case_idx == 5 {
                    sub_gap.update_companion_command(
                        350_000,
                        CompanionCommand {
                            seq: 1,
                            mcu_session_nonce: 1,
                            producer_mcu_us: 350_000,
                            source_age_us: 0,
                            mode: CompanionMode::HoldPosition,
                        },
                    );
                }
                sub_gap.update_crsf(rc_frame(400_000, 99, true, true, 0.30));
                if case_idx == 2 || case_idx == 3 {
                    sub_gap.note_companion_heartbeat(400_000);
                }
                let _ = sub_gap.step(400_000);
                if case_idx == 0 {
                    sub_gap.update_crsf(rc_frame(401_000, 0, true, true, 0.30));
                } else {
                    sub_gap.update_crsf(rc_frame(401_000, 99, true, false, 0.0));
                }
                if case_idx == 5 {
                    sub_gap.update_companion_command(
                        401_500,
                        CompanionCommand {
                            seq: 2,
                            mcu_session_nonce: 1,
                            producer_mcu_us: 401_500,
                            source_age_us: 0,
                            mode: CompanionMode::AutonomousVelocity {
                                vx_m_s: 0.0,
                                vy_m_s: 0.0,
                                vz_m_s: -0.5,
                                yaw_rate_rad_s: 0.0,
                            },
                        },
                    );
                    sub_gap.update_companion_command(
                        500_000,
                        CompanionCommand {
                            seq: 3,
                            mcu_session_nonce: 1,
                            producer_mcu_us: 500_000,
                            source_age_us: 0,
                            mode: CompanionMode::AutonomousVelocity {
                                vx_m_s: 0.0,
                                vy_m_s: 0.0,
                                vz_m_s: -0.5,
                                yaw_rate_rad_s: 0.0,
                            },
                        },
                    );
                } else {
                    sub_gap.update_crsf(rc_frame(401_500, 99, true, true, 0.30));
                    sub_gap.update_crsf(rc_frame(500_000, 99, true, true, 0.30));
                }
            }
            assert!(
                !sub_gap.step(500_000).has_launched,
                "case {case_idx} failed to reset launch_since_us across sub-step interruption"
            );
        }

        // 3) While P1 override IS fresh and climbing (0..400 ms), companion sending HoldPosition or
        //    reconnecting after a > 200 ms heartbeat gap at 401 ms MUST NOT wipe `launch_since_us`,
        //    whereas if P1 override is stale (> 150 ms) at 460 ms under RcPolicy::Optional, a
        //    companion HoldPosition or > 200 ms heartbeat gap at 460 ms MUST wipe `launch_since_us`!
        let mut p1_shield = CommandMux::new();
        p1_shield.update_crsf(rc_frame(0, 99, false, true, 0.0));
        let _ = p1_shield.step(0);
        p1_shield.update_crsf(rc_frame(0, 99, true, true, 0.0));
        assert!(p1_shield.step(0).armed);
        p1_shield.update_crsf(rc_frame(0, 99, true, true, 0.30));
        p1_shield.note_companion_heartbeat(0);
        let _ = p1_shield.step(0);
        for t in [120_000_u64, 240_000, 360_000, 400_000] {
            p1_shield.update_crsf(rc_frame(t, 99, true, true, 0.30));
            let _ = p1_shield.step(t);
        }
        // Companion heartbeat reconnects after > 200 ms gap (401_000) and sends HoldPosition (402_000) while P1 climbs:
        p1_shield.note_companion_heartbeat(401_000);
        p1_shield.update_companion_command(
            402_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 402_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        // Then companion sends climb at 450_000 and P1 hands over (`ovr = false`) at 450_000:
        p1_shield.update_companion_command(
            450_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 450_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.5,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        p1_shield.update_crsf(rc_frame(450_000, 99, true, false, 0.0));
        let _ = p1_shield.step(450_000);
        p1_shield.update_crsf(rc_frame(500_000, 99, true, false, 0.0));
        assert!(p1_shield.step(500_000).has_launched);

        // Contrast: P1 climbed at 0..300 ms under RcPolicy::Optional, then went silent (> 150 ms) at 460 ms
        // while companion was climbing (0..250 ms) and then either sent HoldPosition at 460 ms (with fresh hb)
        // or had a > 200 ms heartbeat gap at 460 ms before sending climb at 460_500 -> MUST reset!
        for use_hb_gap in [false, true] {
            let mut stale_p1 =
                CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            stale_p1.update_crsf(rc_frame(0, 99, false, true, 0.0));
            let _ = stale_p1.step(0);
            stale_p1.update_crsf(rc_frame(0, 99, true, true, 0.0));
            assert!(stale_p1.step(0).armed);
            stale_p1.update_crsf(rc_frame(0, 99, true, true, 0.30));
            let _ = stale_p1.step(0);
            for t in [120_000_u64, 240_000, 300_000] {
                stale_p1.update_crsf(rc_frame(t, 99, true, true, 0.30));
                if !use_hb_gap || t <= 240_000 {
                    stale_p1.update_companion_command(
                        t,
                        CompanionCommand {
                            seq: 1,
                            mcu_session_nonce: 1,
                            producer_mcu_us: t,
                            source_age_us: 0,
                            mode: CompanionMode::AutonomousVelocity {
                                vx_m_s: 0.0,
                                vy_m_s: 0.0,
                                vz_m_s: -0.5,
                                yaw_rate_rad_s: 0.0,
                            },
                        },
                    );
                }
                let _ = stale_p1.step(t);
            }
            // Do NOT step between 300_000 and 460_000 so `rc_launch_since_us` is still `Some(0)`
            // while `crsf.last_frame_us == 300_000` is > 150_000 us old at 460_000!
            if use_hb_gap {
                // `460_000 - 240_000 = 220_000 > 200_000` -> `note_companion_heartbeat(460_000)` sees hb gap
                // while P1 is > 150 ms stale (`460_000 - 300_000 = 160_000 > 150_000`)!
                stale_p1.note_companion_heartbeat(460_000);
            } else {
                stale_p1.note_companion_heartbeat(400_000);
                stale_p1.update_companion_command(
                    460_000,
                    CompanionCommand {
                        seq: 2,
                        mcu_session_nonce: 1,
                        producer_mcu_us: 460_000,
                        source_age_us: 0,
                        mode: CompanionMode::HoldPosition,
                    },
                );
            }
            stale_p1.update_companion_command(
                460_500,
                CompanionCommand {
                    seq: 3,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 460_500,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -0.5,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            stale_p1.update_companion_command(
                500_000,
                CompanionCommand {
                    seq: 4,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 500_000,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -0.5,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            assert!(!stale_p1.step(500_000).has_launched);
        }

        // 4) Same-timestamp arrival AFTER a genuine stale interval MUST reset dwell in both orders:
        //    (a) P1 last seen at 300_000 (stale after 450_000) with idle companion -> same-timestamp
        //        `rc(460_000, ovr=false)` + `cmd(460_000, climb)` MUST reset in both orders!
        //    (b) P3 last seen at 240_000 (stale after 440_000) with idle RC (`ovr=false` refreshed at
        //        350_000) -> same-timestamp `rc(460_000, ovr=true, thr=0.60)` + `cmd(460_000, HoldPosition)`
        //        MUST reset in both orders!
        for rc_first in [true, false] {
            let mut post_rc_stale =
                CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            post_rc_stale.update_crsf(rc_frame(0, 99, false, true, 0.0));
            let _ = post_rc_stale.step(0);
            post_rc_stale.update_crsf(rc_frame(0, 99, true, true, 0.0));
            assert!(post_rc_stale.step(0).armed);
            for t in [0_u64, 150_000, 300_000] {
                post_rc_stale.update_crsf(rc_frame(t, 99, true, true, 0.60));
                let _ = post_rc_stale.step(t);
            }
            let climb_460 = CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 460_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -1.0,
                    yaw_rate_rad_s: 0.0,
                },
            };
            if rc_first {
                post_rc_stale.update_crsf(rc_frame(460_000, 99, true, false, 0.0));
                post_rc_stale.update_companion_command(460_000, climb_460);
            } else {
                post_rc_stale.update_companion_command(460_000, climb_460);
                post_rc_stale.update_crsf(rc_frame(460_000, 99, true, false, 0.0));
            }
            let _ = post_rc_stale.step(460_000);
            post_rc_stale.update_companion_command(
                500_000,
                CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 500_000,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -1.0,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            post_rc_stale.update_crsf(rc_frame(500_000, 99, true, false, 0.0));
            assert!(!post_rc_stale.step(500_000).has_launched);

            let mut post_comp_stale =
                CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            post_comp_stale.update_companion_command(
                0,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 0,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            );
            post_comp_stale.update_crsf(rc_frame(0, 99, false, false, 0.0));
            let _ = post_comp_stale.step(0);
            post_comp_stale.update_crsf(rc_frame(0, 99, true, false, 0.0));
            assert!(post_comp_stale.step(0).armed);
            for t in [0_u64, 120_000, 240_000] {
                post_comp_stale.update_companion_command(
                    t,
                    CompanionCommand {
                        seq: 2,
                        mcu_session_nonce: 1,
                        producer_mcu_us: t,
                        source_age_us: 0,
                        mode: CompanionMode::AutonomousVelocity {
                            vx_m_s: 0.0,
                            vy_m_s: 0.0,
                            vz_m_s: -1.0,
                            yaw_rate_rad_s: 0.0,
                        },
                    },
                );
                post_comp_stale.update_crsf(rc_frame(t, 99, true, false, 0.0));
                let _ = post_comp_stale.step(t);
            }
            post_comp_stale.update_crsf(rc_frame(350_000, 99, true, false, 0.0));
            let hold_460 = CompanionCommand {
                seq: 3,
                mcu_session_nonce: 1,
                producer_mcu_us: 460_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            };
            if rc_first {
                post_comp_stale.update_crsf(rc_frame(460_000, 99, true, true, 0.60));
                post_comp_stale.update_companion_command(460_000, hold_460);
            } else {
                post_comp_stale.update_companion_command(460_000, hold_460);
                post_comp_stale.update_crsf(rc_frame(460_000, 99, true, true, 0.60));
            }
            let _ = post_comp_stale.step(460_000);
            post_comp_stale.update_crsf(rc_frame(500_000, 99, true, true, 0.60));
            assert!(!post_comp_stale.step(500_000).has_launched);
        }

        // 5) Sub-tick arrival jitter & step clearing of `launch_interrupted_at_us`:
        //    (a) Newer idle P1 override (`rc(400_800, ovr=true, thr=0.0)`) drained BEFORE an older
        //        in-tick companion climb (`cmd(400_500, climb)`) stays interrupted, so resuming P1
        //        climb at 401_500 resets dwell!
        let mut jit_ovr = CommandMux::new();
        jit_ovr.update_crsf(rc_frame(0, 99, false, true, 0.0));
        let _ = jit_ovr.step(0);
        jit_ovr.update_crsf(rc_frame(0, 99, true, true, 0.0));
        assert!(jit_ovr.step(0).armed);
        for t in [0_u64, 150_000, 300_000, 400_000] {
            jit_ovr.update_crsf(rc_frame(t, 99, true, true, 0.60));
            let _ = jit_ovr.step(t);
        }
        jit_ovr.update_crsf(rc_frame(400_800, 99, true, true, 0.0));
        jit_ovr.update_companion_command(
            400_500,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 400_500,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -1.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        jit_ovr.update_crsf(rc_frame(401_500, 99, true, true, 0.60));
        jit_ovr.update_crsf(rc_frame(500_000, 99, true, true, 0.60));
        assert!(!jit_ovr.step(500_000).has_launched);

        //    (b) Companion climb (`rx=400_800, ts=400_700`) drained BEFORE an earlier-in-tick RC
        //        override release (`rc(400_500, ovr=false)`) preserves dwell to 500_000!
        let mut jit_ok = CommandMux::new();
        jit_ok.update_crsf(rc_frame(0, 99, false, true, 0.0));
        let _ = jit_ok.step(0);
        jit_ok.update_crsf(rc_frame(0, 99, true, true, 0.0));
        assert!(jit_ok.step(0).armed);
        for t in [0_u64, 150_000, 300_000, 400_000] {
            jit_ok.update_crsf(rc_frame(t, 99, true, true, 0.60));
            let _ = jit_ok.step(t);
        }
        jit_ok.update_companion_command(
            400_800,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 400_700,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -1.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        jit_ok.update_crsf(rc_frame(400_500, 99, true, false, 0.0));
        let _ = jit_ok.step(401_000);
        jit_ok.update_companion_command(
            500_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 500_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -1.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        jit_ok.update_crsf(rc_frame(500_000, 99, true, false, 0.0));
        assert!(jit_ok.step(500_000).has_launched);

        //    (c) Idle override at 300_000 resolved by `step(300_000)` clears `launch_interrupted_at_us`
        //        so when RC later times out at `step(451_000)` (`RcPolicy::Optional`) and companion
        //        resumes climb dwell from 451_000, a heartbeat at 460_000 does NOT wipe dwell!
        let mut step_clr =
            CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        step_clr.update_crsf(rc_frame(0, 99, false, true, 0.0));
        let _ = step_clr.step(0);
        step_clr.update_crsf(rc_frame(0, 99, true, true, 0.0));
        assert!(step_clr.step(0).armed);
        step_clr.update_companion_command(
            300_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 300_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -1.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        step_clr.update_crsf(rc_frame(300_000, 99, true, true, 0.0));
        let _ = step_clr.step(300_000);
        // Refresh companion at 400_000 while idle RC at 300_000 is still fresh (`<= 450_000`):
        step_clr.update_companion_command(
            400_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 400_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -1.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        let _ = step_clr.step(400_000);
        // At 451_000, idle RC from 300_000 expires (`> 150_000`) with NO input call on tick 451_000:
        assert!(!step_clr.step(451_000).has_launched);
        step_clr.note_companion_heartbeat(460_000);
        for t in [580_000_u64, 720_000, 860_000, 951_000] {
            step_clr.update_companion_command(
                t,
                CompanionCommand {
                    seq: 3,
                    mcu_session_nonce: 1,
                    producer_mcu_us: t,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -1.0,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            let out = step_clr.step(t);
            if t < 951_000 {
                assert!(!out.has_launched);
            } else {
                assert!(out.has_launched);
            }
        }
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn delayed_teleop_preserves_producer_expiry_independently_of_stick_deadman_and_launch_dwell() {
        // 1. Launched Quadcopter (`RcPolicy::Optional`): delayed TeleopVelocity staged at 1_000_000 us
        //    and delivered at 1_200_000 us (`producer_age == 200_000 us`) holds 1.0 m/s at 1_200_000 us
        //    and enters `McuFailsafe(LevelDescent)` on the very first tick past 200 ms (`1_200_001 us`).
        let mut mux = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        mux.update_crsf(rc_frame(0, 99, false, true, 0.0));
        let _ = mux.step(0);
        mux.update_crsf(rc_frame(0, 99, true, true, 0.0));
        assert!(mux.step(0).armed);
        for t in [0_u64, 100_000, 200_000, 300_000, 400_000, 500_000] {
            mux.update_crsf(rc_frame(t, 99, true, true, 0.60));
            let _ = mux.step(t);
        }
        assert!(mux.has_launched());
        // Release RC override (`ovr = false`) and let RC go silent under `RcPolicy::Optional`.
        mux.update_crsf(rc_frame(510_000, 99, true, false, 0.0));

        mux.update_companion_command(
            1_200_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_000_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        let at_200ms = mux.step(1_200_000);
        assert_eq!(at_200ms.authority(), ControlAuthority::CompanionTeleop);
        assert!(!at_200ms.teleop_deadman_active());
        assert_eq!(
            at_200ms.command,
            MuxCommand::CompanionTeleop {
                velocity: VelocitySetpoint {
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                deadman_active: false,
            }
        );

        let past_200ms = mux.step(1_200_001);
        assert_eq!(
            past_200ms.command,
            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
        );

        // 2. Delayed live-relay refresh (`producer_mcu_us = 1_300_000`, delivered at `1_350_000`)
        //    with older stick (`source_age_us = 250_000`):
        //    - stick clamps to 0.0 at `1_350_001` (`50_001 + 250_000 == 300_001 > 300_000`),
        //    - authority stays `CompanionTeleop` through `1_500_000` (`200_000` from `1_300_000`),
        //    - failsafe engages at `1_500_001` (`200_001` from `1_300_000`, NOT `1_350_000 + 200_001`).
        mux.update_companion_command(
            1_350_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_300_000,
                source_age_us: 250_000,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        let stick_edge = mux.step(1_350_000);
        assert_eq!(stick_edge.authority(), ControlAuthority::CompanionTeleop);
        assert!(!stick_edge.teleop_deadman_active());

        let stick_deadman = mux.step(1_350_001);
        assert_eq!(stick_deadman.authority(), ControlAuthority::CompanionTeleop);
        assert!(stick_deadman.teleop_deadman_active());
        assert_eq!(
            stick_deadman.command,
            MuxCommand::CompanionTeleop {
                velocity: VelocitySetpoint::ZERO,
                deadman_active: true,
            }
        );

        let relay_edge = mux.step(1_500_000);
        assert_eq!(relay_edge.authority(), ControlAuthority::CompanionTeleop);
        assert!(relay_edge.teleop_deadman_active());

        let relay_expired = mux.step(1_500_001);
        assert_eq!(
            relay_expired.command,
            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
        );

        // 3. Saturated `source_age_us == u64::MAX` never overflows `(now_us - producer_ts) + source_age_us`.
        mux.update_companion_command(
            1_650_000,
            CompanionCommand {
                seq: 3,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_600_000,
                source_age_us: u64::MAX,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        let sat_out = mux.step(1_700_000);
        assert_eq!(sat_out.authority(), ControlAuthority::CompanionTeleop);
        assert!(sat_out.teleop_deadman_active());
        assert_eq!(
            sat_out.command,
            MuxCommand::CompanionTeleop {
                velocity: VelocitySetpoint::ZERO,
                deadman_active: true,
            }
        );

        // 4. Single retained pre-reboot `TeleopVelocity` frame (`producer_mcu_us = 10_000`,
        //    `source_age_us = 295_000`, zero subsequent packets) on a warm-reset MCU:
        //    - commands `1.0 m/s` at `10_000` (`295_000` stick age) and `15_000` (`300_000` stick age),
        //    - clamps to `0.0 m/s` (`deadman_active == true`) at `15_001` (`300_001` stick age, `5_001` relay age),
        //    - holds `CompanionTeleop` (`deadman_active == true`) through `210_000` (`200_000` relay age),
        //    - enters `McuFailsafe` at `210_001` (`200_001` relay age).
        let mut post_reset = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
        post_reset.update_companion_command(
            8_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 8_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        post_reset.update_companion_command(
            9_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 9_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        post_reset
            .request_network_arm(
                9_500,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 9_500,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            )
            .expect("post-reset headless network arm must succeed");
        post_reset.update_companion_command(
            10_000,
            CompanionCommand {
                seq: 3,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 295_000,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        for t in [10_000_u64, 15_000] {
            let out = post_reset.step(t);
            assert!(out.armed);
            assert!(!out.teleop_deadman_active());
            assert_eq!(
                out.command,
                MuxCommand::CompanionTeleop {
                    velocity: VelocitySetpoint {
                        vx_m_s: 1.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    deadman_active: false,
                }
            );
        }
        for t in [15_001_u64, 100_000, 210_000] {
            let out = post_reset.step(t);
            assert!(out.armed);
            assert!(out.teleop_deadman_active());
            assert_eq!(
                out.command,
                MuxCommand::CompanionTeleop {
                    velocity: VelocitySetpoint::ZERO,
                    deadman_active: true,
                }
            );
        }
        let post_reset_fs = post_reset.step(210_001);
        assert!(!post_reset_fs.armed);
        assert_eq!(
            post_reset_fs.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );

        // 5. Unlaunched Quadcopter: a TeleopVelocity packet already producer-expired on arrival
        //    (`900_000 - 699_999 == 200_001 > 200_000`, even though `<= 300_000` stick deadman)
        //    must NOT start launch dwell at 900_000.
        let mut unlaunched =
            CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        unlaunched.update_crsf(rc_frame(0, 99, false, true, 0.0));
        let _ = unlaunched.step(0);
        unlaunched.update_crsf(rc_frame(0, 99, true, true, 0.0));
        assert!(unlaunched.step(0).armed);
        unlaunched.update_crsf(rc_frame(10_000, 99, true, false, 0.0));
        unlaunched.update_companion_command(
            900_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 699_999,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.5,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        for (idx, t) in [1_000_000_u64, 1_150_000, 1_300_000, 1_400_000, 1_499_999]
            .into_iter()
            .enumerate()
        {
            unlaunched.update_companion_command(
                t,
                CompanionCommand {
                    seq: 2 + (idx as u32),
                    mcu_session_nonce: 1,
                    producer_mcu_us: t,
                    source_age_us: 0,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -0.5,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            assert!(
                !unlaunched.step(t).has_launched,
                "producer-expired arrival at 900_000 must not start launch dwell (t={t})"
            );
        }
        unlaunched.update_companion_command(
            1_500_000,
            CompanionCommand {
                seq: 10,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_500_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.5,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert!(unlaunched.step(1_500_000).has_launched);
    }

    // spec: crsf-mux / Parameter-load arming inhibit and fail-closed failsafe lock in CommandMux
    #[test]
    fn param_load_failure_inhibits_rc_and_network_arming_and_valid_reboot_requires_clean_cycle() {
        use crate::actuator::ActuatorConfig;
        use crate::param::{BootParamState, BootParamStatus, ParamBlock};
        use bbwire::ParamLoadStatus;

        let mut fallback = ParamBlock::default();
        fallback.vehicle_domain = 0; // factory Quadcopter default that must NEVER leak when unloaded
        fallback.rc_policy = RcPolicy::Optional; // even if fallback were Optional, unloaded must reject ParamsNotLoaded first

        let failure_cases = [
            (
                BootParamStatus::UnsupportedNewerVersion {
                    version: 9,
                    generation: 42,
                },
                ParamLoadStatus::UnsupportedNewerVersion,
            ),
            (
                BootParamStatus::CorruptUnrecovered,
                ParamLoadStatus::CorruptUnrecovered,
            ),
            (
                BootParamStatus::FlashReadFailed,
                ParamLoadStatus::FlashReadFailed,
            ),
        ];

        for (boot_status, expected_wire_status) in failure_cases {
            assert_eq!(boot_status.to_wire(), expected_wire_status);
            let boot = BootParamState {
                active_params: fallback,
                actuator_config: ActuatorConfig::all_zero_safe(),
                status: boot_status,
            };
            let mut mux = CommandMux::from_boot_params(&boot);
            assert_eq!(mux.domain(), None);
            assert_eq!(mux.rc_policy(), RcPolicy::Required);
            assert!(!mux.is_armed());
            assert!(!mux.seen_clean_disarm());

            // Setters and reset must never unlock an unloaded mux.
            mux.set_domain(VehicleDomain::Rover);
            mux.set_rc_policy(RcPolicy::Optional);
            mux.reset();
            assert_eq!(mux.domain(), None);
            assert_eq!(mux.rc_policy(), RcPolicy::Required);

            // RC disarm-to-arm cycle at idle propulsion with override ON must be refused and must not latch.
            let rc_disarm = CrsfInput {
                last_frame_us: 10_000,
                last_link_stats_us: 10_000,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 100,
                arm_switch_active: false,
                override_switch_active: true,
                aux_posture_stand: false,
                roll_norm: 0.0,
                pitch_norm: 0.0,
                yaw_norm: 0.0,
                throttle_norm: 0.0,
            };
            let rc_arm = CrsfInput {
                last_frame_us: 20_000,
                last_link_stats_us: 20_000,
                arm_switch_active: true,
                ..rc_disarm
            };
            mux.update_crsf(rc_disarm);
            assert!(!mux.seen_clean_disarm());
            mux.update_crsf(rc_arm);
            assert!(!mux.is_armed());
            assert!(!mux.seen_clean_disarm());

            // Companion Disarmed + neutral HoldPosition + network arm must return ParamsNotLoaded
            // before RcPolicy or sequence checks, without latching disarm or launch demand.
            mux.update_companion_command(
                21_000,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 21_000,
                    source_age_us: 0,
                    mode: CompanionMode::Disarmed,
                },
            );
            mux.update_companion_command(
                22_000,
                CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 22_000,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            );
            assert_eq!(
                mux.request_network_arm(
                    23_000,
                    NetworkArmRequest {
                        seq: 1,
                        timestamp_us: 23_000,
                        clock_locked: true,
                        vehicle_stationary: true,
                    },
                ),
                Err(NetworkArmReject::ParamsNotLoaded)
            );
            // Repeating the same sequence still returns ParamsNotLoaded (not ReplayOrStaleRequest).
            assert_eq!(
                mux.request_network_arm(
                    24_000,
                    NetworkArmRequest {
                        seq: 1,
                        timestamp_us: 24_000,
                        clock_locked: true,
                        vehicle_stationary: true,
                    },
                ),
                Err(NetworkArmReject::ParamsNotLoaded)
            );

            // Sustained high-throttle RC and companion velocity still yield unarmed, unlaunched
            // McuFailsafe(Disarm) with zero physical SafeEnvelope output.
            for t in [25_000_u64, 525_000, 1_025_000] {
                mux.update_crsf(CrsfInput {
                    last_frame_us: t,
                    last_link_stats_us: t,
                    link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                    link_quality: 100,
                    arm_switch_active: true,
                    override_switch_active: true,
                    aux_posture_stand: false,
                    roll_norm: 0.0,
                    pitch_norm: 0.8,
                    yaw_norm: 0.0,
                    throttle_norm: 0.8,
                });
                mux.update_companion_command(
                    t,
                    CompanionCommand {
                        seq: (t / 1_000) as u32,
                        mcu_session_nonce: 1,
                        producer_mcu_us: t,
                        source_age_us: 0,
                        mode: CompanionMode::TeleopVelocity {
                            vx_m_s: 2.0,
                            vy_m_s: 0.0,
                            vz_m_s: -1.0,
                            yaw_rate_rad_s: 0.5,
                        },
                    },
                );
                let out = mux.step(t);
                assert_eq!(
                    out,
                    MuxOutput {
                        armed: false,
                        has_launched: false,
                        command: MuxCommand::McuFailsafe(FailsafeAction::Disarm),
                    }
                );
                let env = out.safe_envelope();
                assert!(!env.is_armed());
                assert!(env.is_zero_motion());
                assert_eq!(env.authority(), ControlAuthority::McuFailsafe);
                assert_eq!(mux.active_authority(), ControlAuthority::McuFailsafe);
            }
        }

        // Valid reboot: fresh mux constructed from a Loaded Rover store refuses arm-held-high
        // until a clean disarm-to-arm cycle occurs, and permits network arming under RcPolicy::Optional.
        let mut rover_params = ParamBlock::default();
        rover_params.vehicle_domain = 1; // Rover
        rover_params.rc_policy = RcPolicy::Optional;
        let loaded_status = BootParamStatus::Loaded {
            generation: 7,
            formatted_fresh: false,
            corrupt_slots_skipped: 0,
        };
        assert_eq!(loaded_status.to_wire(), ParamLoadStatus::Loaded);
        let loaded_boot = BootParamState {
            active_params: rover_params,
            actuator_config: crate::mixer::domain_actuator_config(VehicleDomain::Rover),
            status: loaded_status,
        };
        let mut fresh_mux = CommandMux::from_boot_params(&loaded_boot);
        assert_eq!(fresh_mux.domain(), Some(VehicleDomain::Rover));
        assert_eq!(fresh_mux.rc_policy(), RcPolicy::Optional);

        // Arm held high on fresh boot must not arm.
        fresh_mux.update_crsf(CrsfInput {
            last_frame_us: 10_000,
            last_link_stats_us: 10_000,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 100,
            arm_switch_active: true,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        assert!(!fresh_mux.is_armed());
        assert!(!fresh_mux.seen_clean_disarm());

        // Clean disarm -> arm cycle at neutral rover propulsion arms cleanly.
        fresh_mux.update_crsf(CrsfInput {
            last_frame_us: 20_000,
            last_link_stats_us: 20_000,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 100,
            arm_switch_active: false,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.5,
        });
        assert!(fresh_mux.seen_clean_disarm());
        fresh_mux.update_crsf(CrsfInput {
            last_frame_us: 30_000,
            last_link_stats_us: 30_000,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 100,
            arm_switch_active: true,
            override_switch_active: true,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.5,
        });
        assert!(fresh_mux.is_armed());
        assert_eq!(
            fresh_mux.step(30_000).authority(),
            ControlAuthority::DirectCrsfOverride
        );

        // Fresh reboot network arming succeeds once companion Disarmed + neutral HoldPosition are seen.
        let mut net_mux = CommandMux::from_boot_params(&loaded_boot);
        net_mux.update_companion_command(
            10_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        net_mux.update_companion_command(
            20_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 20_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        assert_eq!(
            net_mux.request_network_arm(
                25_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 25_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            ),
            Ok(())
        );
        assert!(net_mux.is_armed());
        assert_eq!(
            net_mux.step(25_000).authority(),
            ControlAuthority::CompanionAutonomous
        );
    }

    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn independent_channel_and_link_stats_timestamps_enforce_inclusive_expiry_continuity_and_launch()
     {
        let make_rc = |frame_us: u64,
                       stats_us: u64,
                       timeout: RcLinkStatsTimeout,
                       arm: bool,
                       ovr: bool,
                       throttle: f32| CrsfInput {
            last_frame_us: frame_us,
            last_link_stats_us: stats_us,
            link_stats_timeout: timeout,
            link_quality: 100,
            arm_switch_active: arm,
            override_switch_active: ovr,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: throttle,
        };

        // 1. Inclusive 300_000 / 300_001 CRSF link-stats expiry while channel frames stay fresh:
        let mut crsf_mux = CommandMux::new();
        crsf_mux.update_crsf(make_rc(
            10_000,
            10_000,
            RcLinkStatsTimeout::Crsf300Ms,
            false,
            true,
            0.0,
        ));
        crsf_mux.update_crsf(make_rc(
            20_000,
            10_000,
            RcLinkStatsTimeout::Crsf300Ms,
            true,
            true,
            0.0,
        ));
        assert!(crsf_mux.is_armed());
        // Feed fresh channels at 170_000 and 260_000 with link_stats still at 10_000:
        crsf_mux.update_crsf(make_rc(
            170_000,
            10_000,
            RcLinkStatsTimeout::Crsf300Ms,
            true,
            true,
            0.0,
        ));
        crsf_mux.update_crsf(make_rc(
            260_000,
            10_000,
            RcLinkStatsTimeout::Crsf300Ms,
            true,
            true,
            0.0,
        ));
        // At 310_000: channel age = 50_000 <= 150_000, stats age = 300_000 <= 300_000 -> P1!
        let at_300ms = crsf_mux.step(310_000);
        assert_eq!(at_300ms.authority(), ControlAuthority::DirectCrsfOverride);
        assert!(at_300ms.armed);
        // At 310_001: channel age = 50_001 <= 150_000, stats age = 300_001 > 300_000 -> pre-launch Required P4 Disarm!
        let past_300ms = crsf_mux.step(310_001);
        assert_eq!(
            past_300ms.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );
        assert!(!past_300ms.armed);

        // 2. Inclusive 150_000 / 150_001 GHST (Standard150Ms) link-stats expiry while channels stay fresh:
        let mut ghst_mux = CommandMux::new();
        ghst_mux.update_crsf(make_rc(
            100_000,
            10_000,
            RcLinkStatsTimeout::Standard150Ms,
            false,
            true,
            0.0,
        ));
        assert_eq!(
            ghst_mux.step(160_000).authority(),
            ControlAuthority::DirectCrsfOverride
        );
        assert_eq!(
            ghst_mux.step(160_001).authority(),
            ControlAuthority::McuFailsafe
        );

        // 3. Inclusive 150_000 / 150_001 channel expiry even when CRSF link-stats is newer (`stats_us > frame_us`):
        let mut ch_exp = CommandMux::new();
        ch_exp.update_crsf(make_rc(
            100_000,
            180_000,
            RcLinkStatsTimeout::Crsf300Ms,
            false,
            true,
            0.0,
        ));
        assert_eq!(
            ch_exp.step(250_000).authority(),
            ControlAuthority::DirectCrsfOverride
        );
        assert_eq!(
            ch_exp.step(250_001).authority(),
            ControlAuthority::McuFailsafe
        );

        // 4. Stats refresh CANNOT renew stale sticks (`stats_us - frame_us > 150_000`):
        let mut stale_sticks = CommandMux::new();
        stale_sticks.update_crsf(make_rc(
            10_000,
            10_000,
            RcLinkStatsTimeout::Crsf300Ms,
            false,
            true,
            0.0,
        ));
        assert!(stale_sticks.seen_clean_disarm());
        stale_sticks.update_crsf(make_rc(
            10_000,
            160_001,
            RcLinkStatsTimeout::Crsf300Ms,
            false,
            true,
            0.0,
        ));
        assert!(
            !stale_sticks.seen_clean_disarm(),
            "stats refresh at 160_001 must not accept sticks from 10_000 (age 150_001 > 150_000)"
        );
        assert_eq!(
            stale_sticks.step(160_001).authority(),
            ControlAuthority::McuFailsafe
        );

        // 5. Stats refresh CANNOT erase a prior stats gap (`310_001 - 10_000 > 300_000`), while `310_000` is inclusive:
        let mut gap_mux = CommandMux::new();
        gap_mux.update_crsf(make_rc(
            100_000,
            10_000,
            RcLinkStatsTimeout::Crsf300Ms,
            false,
            true,
            0.0,
        ));
        gap_mux.update_crsf(make_rc(
            105_000,
            10_000,
            RcLinkStatsTimeout::Crsf300Ms,
            true,
            true,
            0.0,
        ));
        assert!(gap_mux.is_armed());
        // Inclusive boundary: frame 240_000 (gap 135_000 <= 150_000), stats 310_000 (gap 300_000 <= 300_000) stays armed:
        gap_mux.update_crsf(make_rc(
            240_000,
            310_000,
            RcLinkStatsTimeout::Crsf300Ms,
            true,
            true,
            0.0,
        ));
        assert!(gap_mux.is_armed());
        // Now exceed 300_000 on stats (310_000 -> 610_001) while keeping channel continuous via 390_000 -> 540_000 -> 610_001:
        gap_mux.update_crsf(make_rc(
            390_000,
            310_000,
            RcLinkStatsTimeout::Crsf300Ms,
            true,
            true,
            0.0,
        ));
        gap_mux.update_crsf(make_rc(
            540_000,
            310_000,
            RcLinkStatsTimeout::Crsf300Ms,
            true,
            true,
            0.0,
        ));
        gap_mux.update_crsf(make_rc(
            610_001,
            610_001,
            RcLinkStatsTimeout::Crsf300Ms,
            true,
            true,
            0.0,
        ));
        assert!(
            !gap_mux.is_armed(),
            "stats refresh at 610_001 must not erase prior 300_001 us link-stats gap"
        );
        assert_eq!(
            gap_mux.step(610_001).command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );

        // 6. Post-launch link-stats expiry obeys Required (LevelDescent) vs Optional (keeps companion):
        for policy in [RcPolicy::Required, RcPolicy::Optional] {
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, policy);
            mux.update_crsf(make_rc(
                0,
                0,
                RcLinkStatsTimeout::Crsf300Ms,
                false,
                true,
                0.0,
            ));
            mux.update_crsf(make_rc(
                10_000,
                0,
                RcLinkStatsTimeout::Crsf300Ms,
                true,
                true,
                0.0,
            ));
            for step_idx in 1..=55 {
                let t = step_idx * 10_000;
                mux.update_crsf(make_rc(
                    t,
                    t,
                    RcLinkStatsTimeout::Crsf300Ms,
                    true,
                    true,
                    0.5,
                ));
                let _ = mux.step(t);
            }
            assert!(mux.has_launched());
            // Hold last stats at 550_000; keep channels and companion fresh through 850_001:
            for t in [650_000_u64, 750_000_u64, 850_000_u64] {
                mux.update_crsf(make_rc(
                    t,
                    550_000,
                    RcLinkStatsTimeout::Crsf300Ms,
                    true,
                    true,
                    0.5,
                ));
                mux.update_companion_command(
                    t,
                    CompanionCommand {
                        seq: (t / 100_000) as u32,
                        mcu_session_nonce: 1,
                        producer_mcu_us: t,
                        source_age_us: 0,
                        mode: CompanionMode::HoldPosition,
                    },
                );
                assert_eq!(
                    mux.step(t).authority(),
                    ControlAuthority::DirectCrsfOverride
                );
            }
            let out = mux.step(850_001);
            assert!(out.armed);
            match policy {
                RcPolicy::Required => assert_eq!(
                    out.command,
                    MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
                ),
                RcPolicy::Optional => assert_eq!(
                    out.command,
                    MuxCommand::CompanionAutonomous(AutonomousAction::HoldPosition)
                ),
            }
        }

        // 7. `has_effective_launch_demand` / `has_fresh_rc_launch_demand` drop when link-stats expire:
        let mut launch_mux = CommandMux::new();
        launch_mux.update_crsf(make_rc(
            0,
            0,
            RcLinkStatsTimeout::Standard150Ms,
            false,
            true,
            0.0,
        ));
        launch_mux.update_crsf(make_rc(
            10_000,
            0,
            RcLinkStatsTimeout::Standard150Ms,
            true,
            true,
            0.0,
        ));
        launch_mux.update_crsf(make_rc(
            100_000,
            0,
            RcLinkStatsTimeout::Standard150Ms,
            true,
            true,
            0.5,
        ));
        assert!(launch_mux.has_fresh_rc_launch_demand(150_000));
        assert!(launch_mux.has_effective_launch_demand(150_000));
        assert!(!launch_mux.has_fresh_rc_launch_demand(150_001));
        assert!(!launch_mux.has_effective_launch_demand(150_001));

        // 8. `request_network_arm` ignores an RC switch veto whose link-stats expired:
        let mut net_mux = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        net_mux.update_crsf(make_rc(
            100_000,
            10_000,
            RcLinkStatsTimeout::Standard150Ms,
            false,
            false,
            0.0,
        ));
        net_mux.update_companion_command(
            100_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 100_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        net_mux.update_companion_command(
            160_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 160_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            },
        );
        // At 160_000 (stats age = 150_000 <= 150_000): RC arm_switch_active == false vetoes!
        assert_eq!(
            net_mux.request_network_arm(
                160_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 160_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            ),
            Err(NetworkArmReject::RcSwitchVeto)
        );
        // At 160_001 (stats age = 150_001 > 150_000, channel age still 60_001 <= 150_000): RC expired, arm succeeds!
        assert_eq!(
            net_mux.request_network_arm(
                160_001,
                NetworkArmRequest {
                    seq: 2,
                    timestamp_us: 160_001,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            ),
            Ok(())
        );
    }

    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn request_network_arm_advances_eval_clock_past_newer_rc_stamps_while_preserving_rx_skew_and_expiry()
     {
        let make_rc = |frame_us: u64,
                       stats_us: u64,
                       timeout: RcLinkStatsTimeout,
                       arm: bool,
                       ovr: bool,
                       throttle: f32| CrsfInput {
            last_frame_us: frame_us,
            last_link_stats_us: stats_us,
            link_stats_timeout: timeout,
            link_quality: 99,
            arm_switch_active: arm,
            override_switch_active: ovr,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: throttle,
        };
        let feed_comp = |mux: &mut CommandMux, seq: u32, t_us: u64, mode: CompanionMode| {
            mux.update_companion_command(
                t_us,
                CompanionCommand {
                    seq,
                    mcu_session_nonce: 1,
                    producer_mcu_us: t_us,
                    source_age_us: 0,
                    mode,
                },
            );
        };
        let arm_req = |seq: u32, ts_us: u64| NetworkArmRequest {
            seq,
            timestamp_us: ts_us,
            clock_locked: true,
            vehicle_stationary: true,
        };

        for timeout in [
            RcLinkStatsTimeout::Crsf300Ms,
            RcLinkStatsTimeout::Standard150Ms,
        ] {
            // 1. Exact reproduction for BOTH protocols and BOTH newer-stamp axes (newer stats refresh
            //    OR newer channel frame at 100_800 before request_network_arm at rx_us = 100_500),
            //    plus reverse delivery order (request_network_arm at 100_500 before RC refresh at 100_800):
            for (refresh_frame_us, refresh_stats_us) in [(95_000, 100_800), (100_800, 10_000)] {
                // Order A: RC refresh (100_800) arrives BEFORE request_network_arm (rx_us = 100_500).
                let mut mux_a =
                    CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
                mux_a.update_crsf(make_rc(95_000, 10_000, timeout, true, true, 0.5));
                feed_comp(&mut mux_a, 1, 96_000, CompanionMode::Disarmed);
                feed_comp(&mut mux_a, 2, 99_000, CompanionMode::HoldPosition);
                assert!(!mux_a.step(100_000).armed);

                mux_a.update_crsf(make_rc(
                    refresh_frame_us,
                    refresh_stats_us,
                    timeout,
                    true,
                    true,
                    0.5,
                ));
                assert_eq!(
                    mux_a.request_network_arm(100_500, arm_req(1, 100_500)),
                    Err(NetworkArmReject::SetpointNotNeutral)
                );
                assert!(!mux_a.step(101_000).armed);

                // Order B: request_network_arm (rx_us = 100_500) arrives BEFORE RC refresh (100_800).
                let mut mux_b =
                    CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
                mux_b.update_crsf(make_rc(95_000, 10_000, timeout, true, true, 0.5));
                feed_comp(&mut mux_b, 1, 96_000, CompanionMode::Disarmed);
                feed_comp(&mut mux_b, 2, 99_000, CompanionMode::HoldPosition);
                assert!(!mux_b.step(100_000).armed);

                assert_eq!(
                    mux_b.request_network_arm(100_500, arm_req(1, 100_500)),
                    Err(NetworkArmReject::SetpointNotNeutral)
                );
                mux_b.update_crsf(make_rc(
                    refresh_frame_us,
                    refresh_stats_us,
                    timeout,
                    true,
                    true,
                    0.5,
                ));
                assert!(!mux_b.step(101_000).armed);
            }

            // 2. Low-switch veto (arm_switch_active == false) across BOTH orders, including when
            //    companion Disarmed + HoldPosition arrive at 100_400/100_450 after a 100_800 RC refresh:
            for (refresh_frame_us, refresh_stats_us) in [(95_000, 100_800), (100_800, 10_000)] {
                let mut veto_a =
                    CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
                veto_a.update_crsf(make_rc(95_000, 10_000, timeout, false, false, 0.0));
                assert!(!veto_a.step(100_000).armed);
                veto_a.update_crsf(make_rc(
                    refresh_frame_us,
                    refresh_stats_us,
                    timeout,
                    false,
                    false,
                    0.0,
                ));
                feed_comp(&mut veto_a, 1, 100_400, CompanionMode::Disarmed);
                feed_comp(&mut veto_a, 2, 100_450, CompanionMode::HoldPosition);
                assert_eq!(
                    veto_a.request_network_arm(100_500, arm_req(1, 100_500)),
                    Err(NetworkArmReject::RcSwitchVeto)
                );
                assert!(!veto_a.step(101_000).armed);

                // Reverse order: request_network_arm at 100_500 before RC refresh at 100_800:
                let mut veto_b =
                    CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
                veto_b.update_crsf(make_rc(95_000, 10_000, timeout, false, false, 0.0));
                feed_comp(&mut veto_b, 1, 96_000, CompanionMode::Disarmed);
                feed_comp(&mut veto_b, 2, 99_000, CompanionMode::HoldPosition);
                assert!(!veto_b.step(100_000).armed);
                assert_eq!(
                    veto_b.request_network_arm(100_500, arm_req(1, 100_500)),
                    Err(NetworkArmReject::RcSwitchVeto)
                );
                veto_b.update_crsf(make_rc(
                    refresh_frame_us,
                    refresh_stats_us,
                    timeout,
                    false,
                    false,
                    0.0,
                ));
                assert!(!veto_b.step(101_000).armed);
            }

            // 3. Request skew check stays relative to actual rx_us (NOT the newer RC eval_now_us):
            //    RC is at 105_000 (arm high, override off), rx_us = 100_500:
            //    - ts = 102_501 (rx_us + 2_001, even though < 105_000) MUST fail ReplayOrStaleRequest!
            //    - ts = 102_500 (rx_us + 2_000) passes skew & arms cleanly!
            let mut skew_mux =
                CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            skew_mux.update_crsf(make_rc(105_000, 105_000, timeout, true, false, 0.0));
            feed_comp(&mut skew_mux, 1, 100_000, CompanionMode::Disarmed);
            feed_comp(&mut skew_mux, 2, 100_200, CompanionMode::HoldPosition);
            assert_eq!(
                skew_mux.request_network_arm(
                    100_500,
                    arm_req(1, 100_500 + COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US + 1),
                ),
                Err(NetworkArmReject::ReplayOrStaleRequest)
            );
            assert_eq!(
                skew_mux.request_network_arm(
                    100_500,
                    arm_req(2, 100_500 + COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US),
                ),
                Ok(())
            );

            // 4. Advancing eval_now_us to a newer RC stamp ALSO enforces companion heartbeat expiry:
            //    Companion Disarmed + HoldPosition at 100_000; RC arrives at 300_001 (idle neutral);
            //    request at rx_us = 299_500 sees eval_now_us = 300_001 (companion age 200_001 > 200_000)!
            let mut hb_mux =
                CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            feed_comp(&mut hb_mux, 1, 99_000, CompanionMode::Disarmed);
            feed_comp(&mut hb_mux, 2, 100_000, CompanionMode::HoldPosition);
            hb_mux.update_crsf(make_rc(300_001, 300_001, timeout, true, true, 0.0));
            assert_eq!(
                hb_mux.request_network_arm(299_500, arm_req(1, 299_500)),
                Err(NetworkArmReject::CompanionUnhealthyOrUnlocked)
            );

            // 5. Genuine channel expiry (150_001 us) and genuine link-stats expiry
            //    (150_001 us for Standard150Ms, 300_001 us for Crsf300Ms) clear non-neutral RC veto:
            let mut chan_exp =
                CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            chan_exp.update_crsf(make_rc(100_000, 100_000, timeout, true, true, 0.5));
            feed_comp(&mut chan_exp, 1, 240_000, CompanionMode::Disarmed);
            feed_comp(&mut chan_exp, 2, 250_000, CompanionMode::HoldPosition);
            assert_eq!(
                chan_exp.request_network_arm(250_000, arm_req(1, 250_000)),
                Err(NetworkArmReject::SetpointNotNeutral)
            );
            assert_eq!(
                chan_exp.request_network_arm(250_001, arm_req(2, 250_001)),
                Ok(())
            );

            let stats_limit = timeout.as_us();
            let mut stats_exp =
                CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            stats_exp.update_crsf(make_rc(100_000, 100_000, timeout, true, true, 0.5));
            // Refresh channels only while keeping stats pinned at 100_000:
            stats_exp.update_crsf(make_rc(
                100_000 + stats_limit - 50_000,
                100_000,
                timeout,
                true,
                true,
                0.5,
            ));
            let at_boundary = 100_000 + stats_limit;
            feed_comp(
                &mut stats_exp,
                1,
                at_boundary - 10_000,
                CompanionMode::Disarmed,
            );
            feed_comp(&mut stats_exp, 2, at_boundary, CompanionMode::HoldPosition);
            assert_eq!(
                stats_exp.request_network_arm(at_boundary, arm_req(1, at_boundary)),
                Err(NetworkArmReject::SetpointNotNeutral)
            );
            assert_eq!(
                stats_exp.request_network_arm(at_boundary + 1, arm_req(2, at_boundary + 1)),
                Ok(())
            );
        }
    }

    // spec: crsf-mux / Neutral companion setpoint gate on RC-switch arming without override
    #[test]
    fn quadcopter_rc_switch_arm_without_override_rejects_non_neutral_companion_setpoint() {
        use crate::mixer::{BodyFeedback, DomainMixOutput, DomainWrench, mix_safe_envelope};

        let mut mux = CommandMux::for_domain(VehicleDomain::Quadcopter);
        let idle_rc = |t_us: u64, arm: bool| CrsfInput {
            last_frame_us: t_us,
            last_link_stats_us: t_us,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 100,
            arm_switch_active: arm,
            override_switch_active: false,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        };

        // Companion streams live climb/forward setpoint before pilot raises RC arm switch with override OFF.
        mux.update_companion_command(
            10_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 3.0,
                    vy_m_s: 0.0,
                    vz_m_s: -2.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        mux.update_crsf(idle_rc(10_000, false));
        assert!(!mux.step(10_000).armed);
        assert!(mux.seen_clean_disarm());

        mux.update_crsf(idle_rc(20_000, true));
        let out = mux.step(20_000);
        let mix = mix_safe_envelope(
            VehicleDomain::Quadcopter,
            &out.safe_envelope(),
            BodyFeedback::level_at_rest(),
        );
        assert_eq!(
            mix,
            DomainMixOutput {
                armed: false,
                wrench: DomainWrench {
                    throttle_or_surge_norm: 0.0,
                    roll_torque_norm: 0.0,
                    pitch_torque_norm: 0.0,
                    yaw_or_steer_norm: 0.0,
                },
                actuators: [0.0; 9],
            }
        );
        assert!(!out.armed);
        assert!(!mux.seen_clean_disarm());
    }

    // spec: crsf-mux / Neutral companion setpoint gate on RC-switch arming without override
    #[test]
    fn rover_rc_switch_arm_without_override_rejects_non_neutral_companion_setpoint() {
        use crate::mixer::{BodyFeedback, DomainMixOutput, DomainWrench, mix_safe_envelope};

        let mut mux = CommandMux::for_domain(VehicleDomain::Rover);
        let idle_rc = |t_us: u64, arm: bool| CrsfInput {
            last_frame_us: t_us,
            last_link_stats_us: t_us,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 100,
            arm_switch_active: arm,
            override_switch_active: false,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        };

        mux.update_companion_command(
            10_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 3.0,
                    vy_m_s: 0.0,
                    vz_m_s: -2.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        mux.update_crsf(idle_rc(10_000, false));
        assert!(!mux.step(10_000).armed);
        assert!(mux.seen_clean_disarm());

        mux.update_crsf(idle_rc(20_000, true));
        let out = mux.step(20_000);
        let mix = mix_safe_envelope(
            VehicleDomain::Rover,
            &out.safe_envelope(),
            BodyFeedback::level_at_rest(),
        );
        assert_eq!(
            mix,
            DomainMixOutput {
                armed: false,
                wrench: DomainWrench {
                    throttle_or_surge_norm: 0.0,
                    roll_torque_norm: 0.0,
                    pitch_torque_norm: 0.0,
                    yaw_or_steer_norm: 0.0,
                },
                actuators: [0.0; 9],
            }
        );
        assert!(!out.armed);
        assert!(!mux.seen_clean_disarm());
    }

    // spec: crsf-mux / Neutral companion setpoint gate on RC-switch arming without override
    #[test]
    fn surface_boat_rc_switch_arm_without_override_rejects_non_neutral_companion_setpoint() {
        use crate::mixer::{BodyFeedback, DomainMixOutput, DomainWrench, mix_safe_envelope};

        let mut mux = CommandMux::for_domain(VehicleDomain::SurfaceBoat);
        let idle_rc = |t_us: u64, arm: bool| CrsfInput {
            last_frame_us: t_us,
            last_link_stats_us: t_us,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 100,
            arm_switch_active: arm,
            override_switch_active: false,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        };

        mux.update_companion_command(
            10_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 3.0,
                    vy_m_s: 0.0,
                    vz_m_s: -2.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        mux.update_crsf(idle_rc(10_000, false));
        assert!(!mux.step(10_000).armed);
        assert!(mux.seen_clean_disarm());

        mux.update_crsf(idle_rc(20_000, true));
        let out = mux.step(20_000);
        let mix = mix_safe_envelope(
            VehicleDomain::SurfaceBoat,
            &out.safe_envelope(),
            BodyFeedback::level_at_rest(),
        );
        assert_eq!(
            mix,
            DomainMixOutput {
                armed: false,
                wrench: DomainWrench {
                    throttle_or_surge_norm: 0.0,
                    roll_torque_norm: 0.0,
                    pitch_torque_norm: 0.0,
                    yaw_or_steer_norm: 0.0,
                },
                actuators: [0.0; 9],
            }
        );
        assert!(!out.armed);
        assert!(!mux.seen_clean_disarm());
    }

    // spec: crsf-mux / Neutral companion setpoint gate on RC-switch arming without override
    #[test]
    fn rc_switch_arm_without_override_enforces_exact_zero_200ms_freshness_switch_cycle_and_override_parity()
     {
        use crate::mixer::{BodyFeedback, DomainMixOutput, DomainWrench, mix_safe_envelope};

        let make_rc = |t_us: u64, arm: bool, ovr: bool| CrsfInput {
            last_frame_us: t_us,
            last_link_stats_us: t_us,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 100,
            arm_switch_active: arm,
            override_switch_active: ovr,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        };
        let expected_disarmed = DomainMixOutput {
            armed: false,
            wrench: DomainWrench {
                throttle_or_surge_norm: 0.0,
                roll_torque_norm: 0.0,
                pitch_torque_norm: 0.0,
                yaw_or_steer_norm: 0.0,
            },
            actuators: [0.0; 9],
        };
        let expected_armed_idle = DomainMixOutput {
            armed: true,
            wrench: DomainWrench {
                throttle_or_surge_norm: 0.0,
                roll_torque_norm: 0.0,
                pitch_torque_norm: 0.0,
                yaw_or_steer_norm: 0.0,
            },
            actuators: [0.0; 9],
        };

        // 1. Every non-zero axis (including sub-launch-threshold creep and downward vz > 0) is
        //    rejected across both AutonomousVelocity and TeleopVelocity on every domain, and
        //    later becoming neutral while arm_switch_active stays high does not auto-arm until
        //    a fresh disarm-to-arm cycle occurs.
        let non_neutral_axes = [
            (0.03_f32, 0.0_f32, 0.0_f32, 0.0_f32),
            (0.0, -0.04, 0.0, 0.0),
            (0.0, 0.0, 0.05, 0.0),
            (0.0, 0.0, -0.05, 0.0),
            (0.0, 0.0, 0.0, 0.05),
            (0.0, 0.0, 0.0, -0.05),
        ];
        for domain in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            for is_teleop in [false, true] {
                for (vx, vy, vz, yr) in non_neutral_axes {
                    let mode = if is_teleop {
                        CompanionMode::TeleopVelocity {
                            vx_m_s: vx,
                            vy_m_s: vy,
                            vz_m_s: vz,
                            yaw_rate_rad_s: yr,
                        }
                    } else {
                        CompanionMode::AutonomousVelocity {
                            vx_m_s: vx,
                            vy_m_s: vy,
                            vz_m_s: vz,
                            yaw_rate_rad_s: yr,
                        }
                    };
                    let mut mux = CommandMux::for_domain(domain);
                    mux.update_companion_command(
                        10_000,
                        CompanionCommand {
                            seq: 1,
                            mcu_session_nonce: 1,
                            producer_mcu_us: 10_000,
                            source_age_us: 0,
                            mode,
                        },
                    );
                    mux.update_crsf(make_rc(10_000, false, false));
                    assert!(mux.seen_clean_disarm());
                    mux.update_crsf(make_rc(20_000, true, false));
                    let rejected = mux.step(20_000);
                    assert!(!rejected.armed && !mux.seen_clean_disarm());
                    assert_eq!(
                        mix_safe_envelope(
                            domain,
                            &rejected.safe_envelope(),
                            BodyFeedback::level_at_rest()
                        ),
                        expected_disarmed
                    );

                    // Companion switches to neutral while arm switch remains held HIGH -> still disarmed!
                    mux.update_companion_command(
                        30_000,
                        CompanionCommand {
                            seq: 2,
                            mcu_session_nonce: 1,
                            producer_mcu_us: 30_000,
                            source_age_us: 0,
                            mode: CompanionMode::HoldPosition,
                        },
                    );
                    mux.update_crsf(make_rc(30_000, true, false));
                    let held_high = mux.step(30_000);
                    assert!(!held_high.armed && !mux.seen_clean_disarm());
                    assert_eq!(
                        mix_safe_envelope(
                            domain,
                            &held_high.safe_envelope(),
                            BodyFeedback::level_at_rest()
                        ),
                        expected_disarmed
                    );

                    // Cycling arm switch low then high while neutral arms cleanly at idle!
                    mux.update_crsf(make_rc(40_000, false, false));
                    assert!(mux.seen_clean_disarm());
                    mux.update_crsf(make_rc(50_000, true, false));
                    let armed = mux.step(50_000);
                    assert!(armed.armed && !armed.has_launched);
                    assert_eq!(
                        mix_safe_envelope(
                            domain,
                            &armed.safe_envelope(),
                            BodyFeedback::level_at_rest()
                        ),
                        expected_armed_idle
                    );
                }
            }

            // 2. Neutral setpoints (HoldPosition, TeleopVelocity(ZERO), AutonomousVelocity(ZERO)
            //    including -0.0) arm cleanly at 200_000 us source age and reject at 200_001 us
            //    source age (even with a fresh heartbeat) or 200_001 us heartbeat age.
            let neutral_modes = [
                CompanionMode::HoldPosition,
                CompanionMode::TeleopVelocity {
                    vx_m_s: -0.0,
                    vy_m_s: 0.0,
                    vz_m_s: -0.0,
                    yaw_rate_rad_s: 0.0,
                },
                CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: -0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: -0.0,
                },
            ];
            for mode in neutral_modes {
                // Exact 200_000 us inclusive source age (100_000 producer age + 100_000 source_age_us) arms:
                let mut mux_ok = CommandMux::for_domain(domain);
                mux_ok.update_companion_command(
                    200_000,
                    CompanionCommand {
                        seq: 1,
                        mcu_session_nonce: 1,
                        producer_mcu_us: 200_000,
                        source_age_us: 100_000,
                        mode,
                    },
                );
                mux_ok.update_crsf(make_rc(290_000, false, false));
                mux_ok.update_crsf(make_rc(300_000, true, false));
                let out_ok = mux_ok.step(300_000);
                assert!(out_ok.armed && !out_ok.has_launched);
                assert_eq!(
                    mix_safe_envelope(
                        domain,
                        &out_ok.safe_envelope(),
                        BodyFeedback::level_at_rest()
                    ),
                    expected_armed_idle
                );

                // Exact 200_001 us source age WITH fresh heartbeat at 300_000 us is rejected:
                let mut mux_stale_src = CommandMux::for_domain(domain);
                mux_stale_src.update_companion_command(
                    200_000,
                    CompanionCommand {
                        seq: 1,
                        mcu_session_nonce: 1,
                        producer_mcu_us: 200_000,
                        source_age_us: 100_001,
                        mode,
                    },
                );
                mux_stale_src.note_companion_heartbeat(300_000);
                mux_stale_src.update_crsf(make_rc(290_000, false, false));
                mux_stale_src.update_crsf(make_rc(300_000, true, false));
                assert!(!mux_stale_src.is_armed() && !mux_stale_src.seen_clean_disarm());

                // Exact 200_001 us heartbeat age is rejected:
                let mut mux_stale_hb = CommandMux::for_domain(domain);
                mux_stale_hb.update_companion_command(
                    100_000,
                    CompanionCommand {
                        seq: 1,
                        mcu_session_nonce: 1,
                        producer_mcu_us: 100_000,
                        source_age_us: 0,
                        mode,
                    },
                );
                mux_stale_hb.update_crsf(make_rc(290_000, false, false));
                mux_stale_hb.update_crsf(make_rc(300_001, true, false));
                assert!(!mux_stale_hb.is_armed() && !mux_stale_hb.seen_clean_disarm());
            }

            // 3. override_switch_active == true still arms cleanly with idle RC propulsion even
            //    while companion streams a non-neutral velocity.
            let mut mux_ovr = CommandMux::for_domain(domain);
            mux_ovr.update_companion_command(
                10_000,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 10_000,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 3.0,
                        vy_m_s: 0.0,
                        vz_m_s: -2.0,
                        yaw_rate_rad_s: 0.0,
                    },
                },
            );
            mux_ovr.update_crsf(make_rc(10_000, false, true));
            mux_ovr.update_crsf(make_rc(20_000, true, true));
            let ovr_out = mux_ovr.step(20_000);
            assert!(ovr_out.armed);
            assert_eq!(ovr_out.authority(), ControlAuthority::DirectCrsfOverride);
        }

        // 4. request_network_arm preserves reject-variant precedence while sharing the same
        //    heartbeat & neutral-command helpers.
        let mut net_mux = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        let req = |seq: u32, ts_us: u64| NetworkArmRequest {
            seq,
            timestamp_us: ts_us,
            clock_locked: true,
            vehicle_stationary: true,
        };
        net_mux.update_companion_command(
            100_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 100_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        // Stale heartbeat (300_001) -> CompanionUnhealthyOrUnlocked before MissingPriorDisarmCommand:
        assert_eq!(
            net_mux.request_network_arm(300_001, req(1, 300_001)),
            Err(NetworkArmReject::CompanionUnhealthyOrUnlocked)
        );
        // Fresh heartbeat (200_000) without prior Disarmed -> MissingPriorDisarmCommand before SetpointNotNeutral:
        net_mux.note_companion_heartbeat(300_001);
        assert_eq!(
            net_mux.request_network_arm(300_001, req(2, 300_001)),
            Err(NetworkArmReject::MissingPriorDisarmCommand)
        );
        // After Disarmed + neutral TeleopVelocity with 200_001 us source age -> SetpointNotNeutral:
        net_mux.update_companion_command(
            310_000,
            CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 310_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            },
        );
        net_mux.update_companion_command(
            320_000,
            CompanionCommand {
                seq: 3,
                mcu_session_nonce: 1,
                producer_mcu_us: 320_000,
                source_age_us: 200_001,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert_eq!(
            net_mux.request_network_arm(320_000, req(3, 320_000)),
            Err(NetworkArmReject::SetpointNotNeutral)
        );
    }

    // spec: crsf-mux / Legged `CommandMux` arming, `CrouchSafe` failsafe, single `10 s` idle disarm, and rigid-domain rejection
    #[test]
    fn legged_mux_arming_single_10s_idle_disarm_crouch_safe_and_rigid_rejection() {
        use crate::mixer::{BodyFeedback, DomainMixOutput, mix_safe_envelope};
        use bbwire::LeggedJointTargets;

        let make_rc = |t_us: u64, arm: bool, ovr: bool, stand: bool| CrsfInput {
            last_frame_us: t_us,
            last_link_stats_us: t_us,
            link_stats_timeout: RcLinkStatsTimeout::Crsf300Ms,
            link_quality: 100,
            arm_switch_active: arm,
            override_switch_active: ovr,
            aux_posture_stand: stand,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.5,
        };
        let make_cmd = |seq: u32, t_us: u64, mode: CompanionMode| CompanionCommand {
            seq,
            mcu_session_nonce: 1,
            producer_mcu_us: t_us,
            source_age_us: 0,
            mode,
        };
        let active_targets = LeggedJointTargets::from_physical(
            0x000F,
            &[0.4; bbwire::MAX_JOINTS],
            &[0.0; bbwire::MAX_JOINTS],
            &[0.0; bbwire::MAX_JOINTS],
            &[1.0; bbwire::MAX_JOINTS],
            &[1.0; bbwire::MAX_JOINTS],
        )
        .unwrap();
        let zero_targets = LeggedJointTargets::from_physical(
            0,
            &[0.0; bbwire::MAX_JOINTS],
            &[0.0; bbwire::MAX_JOINTS],
            &[0.0; bbwire::MAX_JOINTS],
            &[0.0; bbwire::MAX_JOINTS],
            &[0.0; bbwire::MAX_JOINTS],
        )
        .unwrap();
        let legged_modes = [
            CompanionMode::BellyFlopPerch,
            CompanionMode::LeggedJointTargets(active_targets),
        ];

        // 1. Rigid domains still reject BOTH legged modes on override-off RC arming, optional
        //    network arming, and post-launch flight/motion (entering domain P4 without disarming).
        for (domain, expected_p4) in [
            (VehicleDomain::Quadcopter, FailsafeAction::LevelDescent),
            (VehicleDomain::Rover, FailsafeAction::SurfaceBrake),
            (VehicleDomain::SurfaceBoat, FailsafeAction::ZeroThrust),
        ] {
            for mode in legged_modes {
                let mut rc_mux = CommandMux::for_domain(domain);
                rc_mux.update_companion_command(10_000, make_cmd(1, 10_000, mode));
                let mut idle_rc = make_rc(10_000, false, false, false);
                idle_rc.throttle_norm = 0.0;
                rc_mux.update_crsf(idle_rc);
                assert!(rc_mux.seen_clean_disarm());
                let mut arm_rc = make_rc(20_000, true, false, false);
                arm_rc.throttle_norm = 0.0;
                rc_mux.update_crsf(arm_rc);
                let rc_out = rc_mux.step(20_000);
                assert!(!rc_out.armed);
                assert!(!rc_mux.seen_clean_disarm());

                let mut net_mux = CommandMux::with_rc_policy(domain, RcPolicy::Optional);
                net_mux
                    .update_companion_command(10_000, make_cmd(1, 10_000, CompanionMode::Disarmed));
                let _ = net_mux.step(10_000);
                net_mux.update_companion_command(20_000, make_cmd(2, 20_000, mode));
                let _ = net_mux.step(20_000);
                assert_eq!(
                    net_mux.request_network_arm(
                        25_000,
                        NetworkArmRequest {
                            seq: 1,
                            timestamp_us: 25_000,
                            clock_locked: true,
                            vehicle_stationary: true,
                        },
                    ),
                    Err(NetworkArmReject::SetpointNotNeutral)
                );
                assert!(!net_mux.is_armed());

                let mut air_mux = CommandMux::for_domain(domain);
                air_mux.update_companion_command(
                    10_000,
                    make_cmd(1, 10_000, CompanionMode::HoldPosition),
                );
                air_mux.update_crsf(idle_rc);
                let _ = air_mux.step(10_000);
                air_mux.update_crsf(arm_rc);
                assert!(air_mux.step(20_000).armed);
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
                    air_mux.update_companion_command(t, make_cmd(seq, t, launch_mode));
                    let mut keep_rc = make_rc(t, true, false, false);
                    keep_rc.throttle_norm = 0.0;
                    air_mux.update_crsf(keep_rc);
                    let _ = air_mux.step(t);
                    seq += 1;
                    t += 100_000;
                }
                assert!(air_mux.has_launched());

                air_mux.update_companion_command(t, make_cmd(seq, t, mode));
                let mut keep_rc = make_rc(t, true, false, false);
                keep_rc.throttle_norm = 0.0;
                air_mux.update_crsf(keep_rc);
                let out = air_mux.step(t);
                assert!(out.armed && out.has_launched);
                assert_eq!(out.command, MuxCommand::McuFailsafe(expected_p4));
            }
        }

        // 2. Biped and Quadruped activate arming, reject non-zero active_mask / rigid velocity
        //    modes at pre-arm, disarm pre-walk AND post-walk BellyFlopPerch / zero-mask at 10 s,
        //    and emit CrouchSafe requiring fresh arm cycle after note_legged_crouch_disarm().
        for domain in [VehicleDomain::Biped, VehicleDomain::Quadruped] {
            assert_eq!(
                FailsafeAction::post_launch_for_domain(domain),
                FailsafeAction::CrouchSafe
            );
            assert_eq!(FailsafeAction::timeout_us_for_domain(domain), 0);

            // Reject non-zero active_mask and rigid velocity modes on override-off RC arming.
            for bad_mode in [
                CompanionMode::LeggedJointTargets(active_targets),
                CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                CompanionMode::AutonomousVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            ] {
                let mut mux = CommandMux::for_domain(domain);
                mux.update_companion_command(10_000, make_cmd(1, 10_000, bad_mode));
                mux.update_crsf(make_rc(10_000, false, false, false));
                assert!(mux.seen_clean_disarm());
                mux.update_crsf(make_rc(20_000, true, false, false));
                assert!(!mux.step(20_000).armed);
            }

            // Neutral BellyFlopPerch and zero-mask LeggedJointTargets arm via RcPolicy::Optional
            // and auto-disarm at 10_000_001 us BOTH pre-walk and post-walk!
            for idle_mode in [
                CompanionMode::BellyFlopPerch,
                CompanionMode::LeggedJointTargets(zero_targets),
            ] {
                let mut mux = CommandMux::with_rc_policy(domain, RcPolicy::Optional);
                mux.update_companion_command(10_000, make_cmd(1, 10_000, CompanionMode::Disarmed));
                let _ = mux.step(10_000);
                mux.update_companion_command(20_000, make_cmd(2, 20_000, idle_mode));
                let _ = mux.step(20_000);
                assert_eq!(
                    mux.request_network_arm(
                        20_000,
                        NetworkArmRequest {
                            seq: 1,
                            timestamp_us: 20_000,
                            clock_locked: true,
                            vehicle_stationary: true,
                        },
                    ),
                    Ok(())
                );
                // Pre-walk idle holds through 10_000_000 us and disarms at 10_000_001 us.
                mux.update_companion_command(10_020_000, make_cmd(3, 10_020_000, idle_mode));
                assert!(mux.step(10_020_000).armed);
                assert!(!mux.has_launched());
                mux.update_companion_command(10_020_001, make_cmd(4, 10_020_001, idle_mode));
                assert!(!mux.step(10_020_001).armed);

                // Re-arm -> walk actively (> 1 s) -> return to idle_mode -> ALSO disarms at 10 s!
                mux.update_companion_command(
                    11_000_000,
                    make_cmd(5, 11_000_000, CompanionMode::Disarmed),
                );
                let _ = mux.step(11_000_000);
                mux.update_companion_command(11_010_000, make_cmd(6, 11_010_000, idle_mode));
                let _ = mux.step(11_010_000);
                assert_eq!(
                    mux.request_network_arm(
                        11_010_000,
                        NetworkArmRequest {
                            seq: 2,
                            timestamp_us: 11_010_000,
                            clock_locked: true,
                            vehicle_stationary: true,
                        },
                    ),
                    Ok(())
                );
                let mut seq = 7u32;
                let mut t = 11_100_000u64;
                for _ in 0..10 {
                    mux.update_companion_command(
                        t,
                        make_cmd(seq, t, CompanionMode::LeggedJointTargets(active_targets)),
                    );
                    let walk_out = mux.step(t);
                    assert!(walk_out.armed && !walk_out.has_launched);
                    assert_eq!(
                        mix_safe_envelope(
                            domain,
                            &walk_out.safe_envelope(),
                            BodyFeedback::default()
                        ),
                        DomainMixOutput::disarmed()
                    );
                    seq += 1;
                    t += 100_000;
                }
                // Enter post-walk BellyFlopPerch / zero-mask at t = 12_100_000.
                let perch_start = t;
                mux.update_companion_command(perch_start, make_cmd(seq, perch_start, idle_mode));
                assert!(mux.step(perch_start).armed);
                seq += 1;
                mux.update_companion_command(
                    perch_start + GROUND_IDLE_DISARM_US,
                    make_cmd(seq, perch_start + GROUND_IDLE_DISARM_US, idle_mode),
                );
                assert!(mux.step(perch_start + GROUND_IDLE_DISARM_US).armed);
                seq += 1;
                mux.update_companion_command(
                    perch_start + GROUND_IDLE_DISARM_US + 1,
                    make_cmd(seq, perch_start + GROUND_IDLE_DISARM_US + 1, idle_mode),
                );
                assert!(!mux.step(perch_start + GROUND_IDLE_DISARM_US + 1).armed);
            }

            // Armed legged companion blackout emits CrouchSafe; note_legged_crouch_disarm()
            // disarms and clears seen_clean_disarm so a still-high RC arm switch cannot re-arm.
            let mut fs_mux = CommandMux::for_domain(domain);
            assert!(!fs_mux.is_rc_arm_switch_low(10_000));
            fs_mux
                .update_companion_command(10_000, make_cmd(1, 10_000, CompanionMode::HoldPosition));
            fs_mux.update_crsf(make_rc(10_000, false, false, false));
            assert!(fs_mux.is_rc_arm_switch_low(10_000));
            assert!(fs_mux.is_rc_arm_switch_low(10_000 + CRSF_TIMEOUT_US));
            assert!(!fs_mux.is_rc_arm_switch_low(10_000 + CRSF_TIMEOUT_US + 1));
            let _ = fs_mux.step(10_000);
            fs_mux.update_crsf(make_rc(20_000, true, false, false));
            assert!(!fs_mux.is_rc_arm_switch_low(20_000));
            assert!(fs_mux.step(20_000).armed);
            fs_mux.update_crsf(make_rc(220_001, true, false, false));
            let fs_out = fs_mux.step(220_001);
            assert!(fs_out.armed);
            assert_eq!(
                fs_out.command,
                MuxCommand::McuFailsafe(FailsafeAction::CrouchSafe)
            );
            fs_mux.note_legged_crouch_disarm();
            assert!(!fs_mux.is_armed() && !fs_mux.seen_clean_disarm());
            fs_mux.update_companion_command(
                230_000,
                make_cmd(2, 230_000, CompanionMode::HoldPosition),
            );
            fs_mux.update_crsf(make_rc(230_000, true, false, false));
            assert!(!fs_mux.step(230_000).armed);
        }
    }

    // spec: crsf-mux / Neutral companion setpoint gate on RC-switch arming without override
    #[test]
    fn set_domain_preserves_rigid_neutral_command_across_switch_and_clears_across_legged_round_trip()
     {
        use crate::mixer::{BodyFeedback, DomainMixOutput, mix_safe_envelope};

        let make_rc = |t_us: u64, arm: bool| CrsfInput {
            last_frame_us: t_us,
            last_link_stats_us: t_us,
            link_stats_timeout: RcLinkStatsTimeout::Crsf300Ms,
            link_quality: 100,
            arm_switch_active: arm,
            override_switch_active: false,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        };
        let make_cmd = |seq: u32, t_us: u64, mode: CompanionMode| CompanionCommand {
            seq,
            mcu_session_nonce: 1,
            producer_mcu_us: t_us,
            source_age_us: 0,
            mode,
        };

        let rigid_domains = [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ];
        let neutral_modes = [
            CompanionMode::HoldPosition,
            CompanionMode::TeleopVelocity {
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            CompanionMode::AutonomousVelocity {
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        ];

        // 1. All 6 ordered rigid-to-rigid domain switches x 3 neutral modes:
        //    pre-switch neutral command arms at <= 200_000 us after a clean low/high RC cycle
        //    and fails closed at 200_001 us.
        for from_domain in rigid_domains {
            for to_domain in rigid_domains {
                if from_domain == to_domain {
                    continue;
                }
                for mode in neutral_modes {
                    for (arm_us, should_arm) in [(210_000u64, true), (210_001u64, false)] {
                        let mut mux = CommandMux::for_domain(from_domain);
                        mux.update_companion_command(10_000, make_cmd(1, 10_000, mode));
                        let _ = mux.step(10_000);

                        mux.set_domain(to_domain);
                        assert!(!mux.is_armed() && !mux.seen_clean_disarm());

                        let low_us = arm_us - 10_000;
                        mux.update_crsf(make_rc(low_us, false));
                        let _ = mux.step(low_us);
                        assert!(mux.seen_clean_disarm());

                        mux.update_crsf(make_rc(arm_us, true));
                        let out = mux.step(arm_us);
                        assert_eq!(
                            out.armed, should_arm,
                            "{from_domain:?}->{to_domain:?} mode={mode:?} arm_us={arm_us}"
                        );
                        if should_arm {
                            assert_eq!(
                                mix_safe_envelope(
                                    to_domain,
                                    &out.safe_envelope(),
                                    BodyFeedback::default()
                                ),
                                DomainMixOutput::armed_idle()
                            );
                        } else {
                            assert!(!mux.seen_clean_disarm());
                            assert_eq!(
                                mix_safe_envelope(
                                    to_domain,
                                    &out.safe_envelope(),
                                    BodyFeedback::default()
                                ),
                                DomainMixOutput::disarmed()
                            );
                        }
                    }
                }
            }
        }

        // 2. Legged round-trip controls: transitioning through Biped or Quadruped clears the
        //    pre-switch neutral command so returning to Quadcopter requires a fresh command.
        for legged in [VehicleDomain::Biped, VehicleDomain::Quadruped] {
            let mut mux = CommandMux::for_domain(VehicleDomain::Quadcopter);
            mux.update_companion_command(10_000, make_cmd(1, 10_000, CompanionMode::HoldPosition));
            let _ = mux.step(10_000);

            mux.set_domain(legged);
            mux.set_domain(VehicleDomain::Quadcopter);

            mux.update_crsf(make_rc(20_000, false));
            let _ = mux.step(20_000);
            assert!(mux.seen_clean_disarm());
            mux.update_crsf(make_rc(30_000, true));
            let blocked = mux.step(30_000);
            assert!(!blocked.armed && !mux.seen_clean_disarm());

            // Fresh neutral command + clean low/high cycle arms normally after returning to rigid.
            mux.update_companion_command(40_000, make_cmd(2, 40_000, CompanionMode::HoldPosition));
            mux.update_crsf(make_rc(40_000, false));
            let _ = mux.step(40_000);
            mux.update_crsf(make_rc(50_000, true));
            let armed = mux.step(50_000);
            assert!(armed.armed);
        }
    }

    // spec: crsf-mux / Drift-free CommandMux arm_blockers bitmask equivalent to pre-arm gates
    #[test]
    fn command_mux_arm_blockers_matches_arm_gate_across_all_domains_policies_and_pending_disarm() {
        use crate::legged::{
            JointBusTelemetry, LEGGED_STATIONARY_JOINT_VEL_RAD_S, LEGGED_STATIONARY_MAX_AGE_US,
            LeggedSupervisorConfig,
        };
        use crate::param::{BootParamState, BootParamStatus, ParamBlock};

        let all_domains = [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
            VehicleDomain::Biped,
            VehicleDomain::Quadruped,
        ];
        let make_rc = |now_us: u64,
                       stats_us: u64,
                       timeout: RcLinkStatsTimeout,
                       arm: bool,
                       ov: bool,
                       throttle: f32,
                       pitch: f32,
                       roll: f32| CrsfInput {
            last_frame_us: now_us,
            last_link_stats_us: stats_us,
            link_stats_timeout: timeout,
            link_quality: 99,
            arm_switch_active: arm,
            override_switch_active: ov,
            aux_posture_stand: false,
            roll_norm: roll,
            pitch_norm: pitch,
            yaw_norm: 0.0,
            throttle_norm: throttle,
        };
        let make_cmd = |seq: u32, ts: u64, mode: CompanionMode| CompanionCommand {
            seq,
            mcu_session_nonce: 1,
            producer_mcu_us: ts,
            source_age_us: 0,
            mode,
        };

        // 1. Unloaded parameters: PARAMS_NOT_LOADED (+ VEHICLE_NOT_STATIONARY when moving).
        for status in [
            BootParamStatus::UnsupportedNewerVersion {
                version: 3,
                generation: 5,
            },
            BootParamStatus::CorruptUnrecovered,
            BootParamStatus::FlashReadFailed,
        ] {
            let boot = BootParamState {
                active_params: ParamBlock::default(),
                actuator_config: crate::actuator::ActuatorConfig::all_zero_safe(),
                status,
            };
            let mux = CommandMux::from_boot_params(&boot);
            assert_eq!(
                mux.arm_blockers(10_000, true),
                bbwire::ARM_BLOCKER_PARAMS_NOT_LOADED
            );
            assert_eq!(
                mux.arm_blockers(10_000, false),
                bbwire::ARM_BLOCKER_PARAMS_NOT_LOADED | bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY
            );
        }

        // 2. Disarmed RcPolicy::Required — same-sample switch-raised admission oracle, missing/stale
        //    RC tested separately without refreshing, clean-disarm pending intervals, and
        //    independent complete stationarity (including legged joints).
        for domain in all_domains {
            let legged = is_legged_domain(domain);
            let now_us = 1_000_000u64;

            // (a) Missing/stale RC tested separately without injecting a fresh RC frame.
            let fresh_boot = CommandMux::for_domain(domain);
            assert_eq!(
                fresh_boot.arm_blockers(now_us, true),
                bbwire::ARM_BLOCKER_RC_LINK_LOST
            );

            // Stale frame (150_001 us), stale GHST stats (150_001 us), stale CRSF stats (300_001 us),
            // LQ == 0, and non-finite axes all report RC_LINK_LOST (never RC_ARM_SWITCH_LOW).
            let stale_cases = [
                make_rc(
                    now_us - CRSF_TIMEOUT_US - 1,
                    now_us,
                    RcLinkStatsTimeout::Standard150Ms,
                    false,
                    true,
                    0.0,
                    0.0,
                    0.0,
                ),
                make_rc(
                    now_us,
                    now_us - CRSF_TIMEOUT_US - 1,
                    RcLinkStatsTimeout::Standard150Ms,
                    false,
                    true,
                    0.0,
                    0.0,
                    0.0,
                ),
                make_rc(
                    now_us,
                    now_us - CRSF_LINK_STATS_TIMEOUT_US - 1,
                    RcLinkStatsTimeout::Crsf300Ms,
                    false,
                    true,
                    0.0,
                    0.0,
                    0.0,
                ),
                CrsfInput {
                    link_quality: 0,
                    ..make_rc(
                        now_us,
                        now_us,
                        RcLinkStatsTimeout::Standard150Ms,
                        false,
                        true,
                        0.0,
                        0.0,
                        0.0,
                    )
                },
                CrsfInput {
                    roll_norm: f32::NAN,
                    ..make_rc(
                        now_us,
                        now_us,
                        RcLinkStatsTimeout::Standard150Ms,
                        false,
                        true,
                        0.0,
                        0.0,
                        0.0,
                    )
                },
            ];
            for rc in stale_cases {
                let mut m = CommandMux::for_domain(domain);
                m.update_crsf(rc);
                let _ = m.step(now_us);
                let b = m.arm_blockers(now_us, true);
                assert_eq!(b, bbwire::ARM_BLOCKER_RC_LINK_LOST);
                assert_eq!(b & bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW, 0);
            }

            // (b) Fresh RC grid: compare arm_blockers (stationary) minus RC_ARM_SWITCH_LOW against
            //     actual update_crsf admission on the EXACT same fresh sample with only
            //     arm_switch_active raised to true.
            let non_idle_rc = match domain {
                VehicleDomain::Quadcopter => make_rc(
                    now_us,
                    now_us,
                    RcLinkStatsTimeout::Standard150Ms,
                    false,
                    true,
                    0.20,
                    0.0,
                    0.0,
                ),
                VehicleDomain::Rover | VehicleDomain::SurfaceBoat => make_rc(
                    now_us,
                    now_us,
                    RcLinkStatsTimeout::Standard150Ms,
                    false,
                    true,
                    0.0,
                    0.20,
                    0.0,
                ),
                VehicleDomain::Biped | VehicleDomain::Quadruped => make_rc(
                    now_us,
                    now_us,
                    RcLinkStatsTimeout::Standard150Ms,
                    false,
                    true,
                    0.0,
                    0.0,
                    0.20,
                ),
            };
            let idle_rc_ov_off = make_rc(
                now_us,
                now_us,
                RcLinkStatsTimeout::Standard150Ms,
                false,
                false,
                0.0,
                0.0,
                0.0,
            );
            let idle_rc_ov_on = CrsfInput {
                override_switch_active: true,
                ..idle_rc_ov_off
            };
            let hot_rc = CrsfInput {
                arm_switch_active: true,
                ..idle_rc_ov_on
            };

            let non_neutral_mode = if legged {
                CompanionMode::LeggedJointTargets(bbwire::LeggedJointTargets {
                    active_mask: 0x0001,
                    pos_le: [0; 32],
                    vel_le: [0; 32],
                    trq_le: [0; 32],
                    kp_scale: [0; 16],
                    kd_scale: [0; 16],
                })
            } else {
                CompanionMode::TeleopVelocity {
                    vx_m_s: 0.5,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                }
            };
            let neutral_modes: [Option<CompanionMode>; 3] = [
                None,
                Some(CompanionMode::HoldPosition),
                Some(non_neutral_mode),
            ];
            let rc_variants = [idle_rc_ov_off, idle_rc_ov_on, non_idle_rc, hot_rc];

            for &rc in &rc_variants {
                for &comp_opt in &neutral_modes {
                    let mut m = CommandMux::for_domain(domain);
                    if let Some(mode) = comp_opt {
                        m.update_companion_command(now_us, make_cmd(1, now_us, mode));
                    }
                    m.update_crsf(rc);
                    let _ = m.step(now_us);
                    assert!(!m.is_armed());

                    let blockers_stat = m.arm_blockers(now_us, true);
                    let blockers_moving = m.arm_blockers(now_us, false);
                    assert_eq!(
                        blockers_moving,
                        blockers_stat | bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY
                    );

                    // Probe admission on the exact same fresh sample with only arm_switch_active raised.
                    let mut probe = m.clone();
                    let raised = CrsfInput {
                        arm_switch_active: true,
                        ..rc
                    };
                    probe.update_crsf(raised);
                    let out = probe.step(now_us);
                    let ready_bar_low =
                        (blockers_stat & !bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW) == 0;
                    assert_eq!(
                        ready_bar_low, out.armed,
                        "Required arm_blockers mismatch for {domain:?} rc={rc:?} comp={comp_opt:?} blockers={blockers_stat:#06x}"
                    );
                    if out.armed {
                        // Armed state always reports 0 regardless of vehicle_stationary.
                        assert_eq!(probe.arm_blockers(now_us, true), 0);
                        assert_eq!(probe.arm_blockers(now_us, false), 0);
                    }
                }
            }

            // (c) Clean-disarm pending interval (bit 8):
            //     Path 1: set_domain() with fresh low idle RC cached -> bit 6 | bit 8 until next clean low.
            {
                let other = if domain == VehicleDomain::Quadcopter {
                    VehicleDomain::Rover
                } else {
                    VehicleDomain::Quadcopter
                };
                let mut m = CommandMux::for_domain(other);
                m.update_crsf(idle_rc_ov_on);
                let _ = m.step(now_us);
                assert!(m.seen_clean_disarm());

                m.set_domain(domain);
                assert!(!m.seen_clean_disarm());
                let pending = m.arm_blockers(now_us, true);
                assert_eq!(
                    pending,
                    bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW
                        | bbwire::ARM_BLOCKER_RC_CLEAN_DISARM_PENDING
                );
                assert_eq!(pending & bbwire::ARM_BLOCKER_RC_ARM_SWITCH_HOT, 0);
                // Same-sample switch raise fails admission during pending interval.
                let mut probe = m.clone();
                probe.update_crsf(CrsfInput {
                    arm_switch_active: true,
                    ..idle_rc_ov_on
                });
                assert!(!probe.step(now_us).armed);
                // Next clean low RC frame clears bit 8 and restores admission.
                m.update_crsf(idle_rc_ov_on);
                let _ = m.step(now_us);
                assert_eq!(
                    m.arm_blockers(now_us, true),
                    bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW
                );
                let mut probe_after = m.clone();
                probe_after.update_crsf(CrsfInput {
                    arm_switch_active: true,
                    ..idle_rc_ov_on
                });
                assert!(probe_after.step(now_us).armed);
            }

            //     Path 2: CandidateCmd::CompanionAutonomous(AutonomousAction::Disarm) followed by
            //     HoldPosition before the next low RC frame -> bit 6 | bit 8 until next clean low.
            {
                let mut m = CommandMux::for_domain(domain);
                m.update_crsf(idle_rc_ov_off);
                let _ = m.step(now_us);
                assert!(m.seen_clean_disarm());

                m.update_companion_command(
                    now_us + 1_000,
                    make_cmd(1, now_us + 1_000, CompanionMode::Disarmed),
                );
                let _ = m.step(now_us + 1_000);
                assert!(!m.seen_clean_disarm());

                m.update_companion_command(
                    now_us + 4_000,
                    make_cmd(2, now_us + 4_000, CompanionMode::HoldPosition),
                );
                let _ = m.step(now_us + 4_000);
                let pending = m.arm_blockers(now_us + 4_000, true);
                assert_eq!(
                    pending,
                    bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW
                        | bbwire::ARM_BLOCKER_RC_CLEAN_DISARM_PENDING
                );
                let mut probe = m.clone();
                probe.update_crsf(CrsfInput {
                    arm_switch_active: true,
                    ..idle_rc_ov_off
                });
                assert!(!probe.step(now_us + 4_000).armed);

                // Next clean low RC frame clears bit 8.
                let fresh_low = make_rc(
                    now_us + 20_000,
                    now_us + 20_000,
                    RcLinkStatsTimeout::Standard150Ms,
                    false,
                    false,
                    0.0,
                    0.0,
                    0.0,
                );
                m.update_crsf(fresh_low);
                let _ = m.step(now_us + 20_000);
                assert_eq!(
                    m.arm_blockers(now_us + 20_000, true),
                    bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW
                );
            }

            //     Path 3: Optional -> Required set_rc_policy() with fresh low idle RC cached ->
            //     bit 6 | bit 8 until the next clean low RC frame.
            {
                let mut m = CommandMux::with_rc_policy(domain, RcPolicy::Optional);
                m.update_crsf(idle_rc_ov_on);
                let _ = m.step(now_us);
                assert!(m.seen_clean_disarm());

                m.set_rc_policy(RcPolicy::Required);
                assert!(!m.seen_clean_disarm());
                let pending = m.arm_blockers(now_us, true);
                assert_eq!(
                    pending,
                    bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW
                        | bbwire::ARM_BLOCKER_RC_CLEAN_DISARM_PENDING
                );
                assert_eq!(pending & bbwire::ARM_BLOCKER_RC_ARM_SWITCH_HOT, 0);
                let mut probe = m.clone();
                probe.update_crsf(CrsfInput {
                    arm_switch_active: true,
                    ..idle_rc_ov_on
                });
                assert!(!probe.step(now_us).armed);

                m.update_crsf(idle_rc_ov_on);
                let _ = m.step(now_us);
                assert_eq!(
                    m.arm_blockers(now_us, true),
                    bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW
                );
                let mut probe_after = m.clone();
                probe_after.update_crsf(CrsfInput {
                    arm_switch_active: true,
                    ..idle_rc_ov_on
                });
                assert!(probe_after.step(now_us).armed);
            }

            // (d) Independent complete stationarity for Required readiness (including missing,
            //     stale, or moving legged joints).
            if let Some(sup_cfg) = LeggedSupervisorConfig::default_for_domain(domain) {
                let mut m = CommandMux::for_domain(domain);
                m.update_crsf(idle_rc_ov_on);
                let _ = m.step(now_us);

                let mask = sup_cfg.joint_mask();
                let quiet_jt = JointBusTelemetry {
                    uptime_us: now_us,
                    active_mask: mask,
                    ..JointBusTelemetry::empty()
                };
                assert!(quiet_jt.is_stationary(
                    mask,
                    LEGGED_STATIONARY_JOINT_VEL_RAD_S,
                    now_us,
                    LEGGED_STATIONARY_MAX_AGE_US,
                ));
                assert_eq!(
                    m.arm_blockers(now_us, true) & bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY,
                    0
                );

                // Missing bit, stale > 20_000 us, and moving > 0.08 rad/s each force non-stationary.
                let bad_jts = [
                    JointBusTelemetry {
                        active_mask: mask & !1,
                        ..quiet_jt
                    },
                    JointBusTelemetry {
                        uptime_us: now_us - LEGGED_STATIONARY_MAX_AGE_US - 1,
                        ..quiet_jt
                    },
                    JointBusTelemetry {
                        vel_rad_s: {
                            let mut v = [0.0; 16];
                            v[0] = LEGGED_STATIONARY_JOINT_VEL_RAD_S + 0.01;
                            v
                        },
                        ..quiet_jt
                    },
                ];
                for jt in bad_jts {
                    let joints_stat = jt.is_stationary(
                        mask,
                        LEGGED_STATIONARY_JOINT_VEL_RAD_S,
                        now_us,
                        LEGGED_STATIONARY_MAX_AGE_US,
                    );
                    assert!(!joints_stat);
                    assert_ne!(
                        m.arm_blockers(now_us, joints_stat)
                            & bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY,
                        0
                    );
                    // Physical RC admission ignores motion (unchanged CommandMux behavior).
                    let mut rc_probe = m.clone();
                    rc_probe.update_crsf(CrsfInput {
                        arm_switch_active: true,
                        ..idle_rc_ov_on
                    });
                    assert!(rc_probe.step(now_us).armed);
                }
            }

            // 3. Disarmed RcPolicy::Optional: arm_blockers == 0 iff request_network_arm_at == Ok(()),
            //    keeping RC_ARM_SWITCH_LOW veto and complete stationarity inside the actual oracle.
            for prior_disarm in [false, true] {
                for comp_case in [0u8, 1, 2] {
                    // 0 = none, 1 = neutral HoldPosition, 2 = non-neutral
                    for rc_case in [0u8, 1, 2, 3, 4] {
                        // 0 = absent, 1 = stale low, 2 = fresh low (veto), 3 = fresh high + ov off, 4 = fresh high + ov on (veto)
                        for vehicle_stationary in [false, true] {
                            let mut m = CommandMux::with_rc_policy(domain, RcPolicy::Optional);
                            let mut seq = 1u32;
                            if prior_disarm {
                                m.update_companion_command(
                                    now_us - 10_000,
                                    make_cmd(seq, now_us - 10_000, CompanionMode::Disarmed),
                                );
                                let _ = m.step(now_us - 10_000);
                                seq += 1;
                            }
                            match comp_case {
                                1 => {
                                    m.update_companion_command(
                                        now_us,
                                        make_cmd(seq, now_us, CompanionMode::HoldPosition),
                                    );
                                }
                                2 => {
                                    m.update_companion_command(
                                        now_us,
                                        make_cmd(seq, now_us, non_neutral_mode),
                                    );
                                }
                                _ => {}
                            }
                            match rc_case {
                                1 => m.update_crsf(make_rc(
                                    now_us - CRSF_TIMEOUT_US - 1,
                                    now_us,
                                    RcLinkStatsTimeout::Standard150Ms,
                                    false,
                                    false,
                                    0.0,
                                    0.0,
                                    0.0,
                                )),
                                2 => m.update_crsf(make_rc(
                                    now_us,
                                    now_us,
                                    RcLinkStatsTimeout::Standard150Ms,
                                    false,
                                    false,
                                    0.0,
                                    0.0,
                                    0.0,
                                )),
                                3 => m.update_crsf(make_rc(
                                    now_us,
                                    now_us,
                                    RcLinkStatsTimeout::Standard150Ms,
                                    true,
                                    false,
                                    0.0,
                                    0.0,
                                    0.0,
                                )),
                                4 => m.update_crsf(make_rc(
                                    now_us,
                                    now_us,
                                    RcLinkStatsTimeout::Standard150Ms,
                                    true,
                                    true,
                                    0.0,
                                    0.0,
                                    0.0,
                                )),
                                _ => {}
                            }
                            let _ = m.step(now_us);
                            let blockers = m.arm_blockers(now_us, vehicle_stationary);

                            let mut probe = m.clone();
                            let outcome = probe.request_network_arm_at(
                                now_us,
                                now_us,
                                NetworkArmRequest {
                                    seq: 1,
                                    timestamp_us: now_us,
                                    clock_locked: true,
                                    vehicle_stationary,
                                },
                            );
                            assert_eq!(
                                blockers == 0,
                                outcome.is_ok(),
                                "Optional arm_blockers mismatch for {domain:?} prior_disarm={prior_disarm} comp={comp_case} rc={rc_case} stat={vehicle_stationary}: blockers={blockers:#06x} outcome={outcome:?}"
                            );
                            if outcome.is_ok() {
                                assert_eq!(probe.arm_blockers(now_us, false), 0);
                            }
                        }
                    }
                }
            }
        }
    }
}
