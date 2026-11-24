// SPDX-License-Identifier: Apache-2.0 OR MIT

use bbwire::{CompanionCommand, CompanionMode, ControlAuthority, VehicleDomain};

pub const CRSF_TIMEOUT_US: u64 = 150_000;
pub const COMPANION_TIMEOUT_US: u64 = 200_000;
pub const TELEOP_DEADMAN_US: u64 = 300_000;
pub const IDLE_THROTTLE_MAX_NORM: f32 = 0.05;

#[inline]
pub(crate) const fn is_fresh(now_us: u64, stamp_us: u64, timeout_us: u64) -> bool {
    matches!(now_us.checked_sub(stamp_us), Some(age_us) if age_us <= timeout_us)
}

#[inline]
fn canonical_zero(v: f32) -> f32 {
    if v == 0.0 { 0.0 } else { v }
}

/// Normalized RC link snapshot fed into [`CommandMux`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CrsfInput {
    pub last_frame_us: u64,
    pub link_quality: u8,
    pub arm_switch_active: bool,
    pub override_switch_active: bool,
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
}

/// Returns `true` iff all floating-point setpoints carried by wire `mode` are finite (`!NaN && !±Inf`).
#[inline]
pub const fn mode_is_finite(mode: &CompanionMode) -> bool {
    match *mode {
        CompanionMode::Disarmed | CompanionMode::HoldPosition => true,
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

#[derive(Debug, Clone, Copy)]
enum RawDomainManualAxes {
    Quadcopter(RawQuadManualAxes),
    Rover(RawRoverManualAxes),
    SurfaceBoat(RawBoatManualAxes),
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
        }
    }

    #[inline]
    fn is_propulsion_idle(self) -> bool {
        match self {
            Self::Quadcopter(raw) => raw.is_propulsion_idle(),
            Self::Rover(raw) => raw.is_propulsion_idle(),
            Self::SurfaceBoat(raw) => raw.is_propulsion_idle(),
        }
    }

    #[inline]
    fn into_clamped(self) -> DomainManualControl {
        match self {
            Self::Quadcopter(raw) => DomainManualControl::Quadcopter(raw.into_clamped()),
            Self::Rover(raw) => DomainManualControl::Rover(raw.into_clamped()),
            Self::SurfaceBoat(raw) => DomainManualControl::SurfaceBoat(raw.into_clamped()),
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
}

/// MCU-internal `P4` ([`ControlAuthority::McuFailsafe`]) action owned by `bbcore` so new failsafe
/// actions never modify `bbwire`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FailsafeAction {
    HoldPosition,
}

/// MCU-internal `P3` ([`ControlAuthority::CompanionAutonomous`]) action decoded at the wire boundary.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AutonomousAction {
    Disarm,
    HoldPosition,
    Velocity(VelocitySetpoint),
}

/// Armed `P3` ([`ControlAuthority::CompanionAutonomous`]) demand carried inside [`SafeEnvelope`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SafeAutonomousDemand {
    HoldPosition,
    Velocity(VelocitySetpoint),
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
    demand: SafeDemand,
}

impl SafeEnvelope {
    #[inline]
    pub const fn disarmed(authority: ControlAuthority) -> Self {
        Self {
            authority,
            demand: SafeDemand::Disarmed,
        }
    }

    #[inline]
    pub const fn direct_crsf(sticks: SanitizedRcSticks) -> Self {
        Self {
            authority: ControlAuthority::DirectCrsfOverride,
            demand: SafeDemand::DirectCrsf(sticks),
        }
    }

    #[inline]
    pub const fn companion_teleop(velocity: VelocitySetpoint) -> Self {
        Self {
            authority: ControlAuthority::CompanionTeleop,
            demand: SafeDemand::CompanionTeleop(velocity),
        }
    }

    #[inline]
    pub const fn companion_autonomous(demand: SafeAutonomousDemand) -> Self {
        Self {
            authority: ControlAuthority::CompanionAutonomous,
            demand: SafeDemand::CompanionAutonomous(demand),
        }
    }

    #[inline]
    pub const fn mcu_failsafe(action: FailsafeAction) -> Self {
        Self {
            authority: ControlAuthority::McuFailsafe,
            demand: SafeDemand::McuFailsafe(action),
        }
    }

    #[inline]
    pub const fn authority(&self) -> ControlAuthority {
        self.authority
    }

    #[inline]
    pub const fn demand(&self) -> SafeDemand {
        self.demand
    }

    #[inline]
    pub const fn is_armed(&self) -> bool {
        !matches!(self.demand, SafeDemand::Disarmed)
    }

    #[inline]
    pub const fn is_all_finite(&self) -> bool {
        match self.demand {
            SafeDemand::Disarmed
            | SafeDemand::CompanionAutonomous(SafeAutonomousDemand::HoldPosition)
            | SafeDemand::McuFailsafe(FailsafeAction::HoldPosition) => true,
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
            | SafeDemand::CompanionAutonomous(SafeAutonomousDemand::HoldPosition)
            | SafeDemand::McuFailsafe(FailsafeAction::HoldPosition) => true,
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
    /// whenever `!self.armed` or [`AutonomousAction::Disarm`] is selected.
    pub fn safe_envelope(&self) -> SafeEnvelope {
        if !self.armed {
            return SafeEnvelope::disarmed(self.authority());
        }

        match self.command {
            MuxCommand::DirectCrsfOverride(rc) => match SanitizedRcSticks::from_crsf(&rc) {
                Some(sticks) => SafeEnvelope::direct_crsf(sticks),
                None => SafeEnvelope::disarmed(ControlAuthority::McuFailsafe),
            },
            MuxCommand::CompanionTeleop { velocity, .. } => match velocity.sanitized() {
                Some(clean) => SafeEnvelope::companion_teleop(clean),
                None => SafeEnvelope::mcu_failsafe(FailsafeAction::HoldPosition),
            },
            MuxCommand::CompanionAutonomous(action) => match action {
                AutonomousAction::Disarm => {
                    SafeEnvelope::disarmed(ControlAuthority::CompanionAutonomous)
                }
                AutonomousAction::HoldPosition => {
                    SafeEnvelope::companion_autonomous(SafeAutonomousDemand::HoldPosition)
                }
                AutonomousAction::Velocity(velocity) => match velocity.sanitized() {
                    Some(clean) => {
                        SafeEnvelope::companion_autonomous(SafeAutonomousDemand::Velocity(clean))
                    }
                    None => SafeEnvelope::mcu_failsafe(FailsafeAction::HoldPosition),
                },
            },
            MuxCommand::McuFailsafe(action) => SafeEnvelope::mcu_failsafe(action),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum CompanionIntent {
    Teleop(VelocitySetpoint),
    Autonomous(AutonomousAction),
    InvalidNonFinite,
}

impl CompanionIntent {
    #[inline]
    fn from_wire(mode: CompanionMode) -> Self {
        match mode {
            CompanionMode::Disarmed => Self::Autonomous(AutonomousAction::Disarm),
            CompanionMode::HoldPosition => Self::Autonomous(AutonomousAction::HoldPosition),
            CompanionMode::TeleopVelocity {
                vx_m_s,
                vy_m_s,
                vz_m_s,
                yaw_rate_rad_s,
            } => {
                let sp = VelocitySetpoint {
                    vx_m_s,
                    vy_m_s,
                    vz_m_s,
                    yaw_rate_rad_s,
                };
                match sp.sanitized() {
                    Some(clean) => Self::Teleop(clean),
                    None => Self::InvalidNonFinite,
                }
            }
            CompanionMode::AutonomousVelocity {
                vx_m_s,
                vy_m_s,
                vz_m_s,
                yaw_rate_rad_s,
            } => {
                let sp = VelocitySetpoint {
                    vx_m_s,
                    vy_m_s,
                    vz_m_s,
                    yaw_rate_rad_s,
                };
                match sp.sanitized() {
                    Some(clean) => Self::Autonomous(AutonomousAction::Velocity(clean)),
                    None => Self::InvalidNonFinite,
                }
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct StampedCompanionCmd {
    timestamp_us: u64,
    intent: CompanionIntent,
}

/// Stateful 1 kHz 4-state safety command multiplexer (`P1 > P2 > P3 > P4`).
///
/// Enforces:
/// - `P1` [`ControlAuthority::DirectCrsfOverride`] (`<= 150_000 us`, `link_quality > 0`,
///   `override_switch_active == true`)
/// - `P2` [`ControlAuthority::CompanionTeleop`] (`last_companion_heartbeat_us <= 200_000 us`;
///   clamps `CompanionTeleop` velocity to zero once command age exceeds `300_000 us`)
/// - `P3` [`ControlAuthority::CompanionAutonomous`] (`last_companion_heartbeat_us <= 200_000 us`
///   and command age `<= 200_000 us`)
/// - `P4` [`ControlAuthority::McuFailsafe`] ([`FailsafeAction::HoldPosition`])
/// - Domain-aware pre-arm safety latch via [`DomainManualControl::is_raw_propulsion_idle`] requiring
///   at least one fresh CRSF frame with `!arm_switch_active` and neutral domain propulsion before
///   latching `armed = true` on `arm_switch_active` with neutral domain propulsion.
#[derive(Debug, Clone)]
pub struct CommandMux {
    domain: VehicleDomain,
    crsf: Option<CrsfInput>,
    last_valid_crsf_us: Option<u64>,
    last_companion_heartbeat_us: Option<u64>,
    last_companion_cmd: Option<StampedCompanionCmd>,
    last_step_us: Option<u64>,
    seen_clean_disarm: bool,
    armed: bool,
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

    /// Creates a [`CommandMux`] whose pre-arm propulsion-neutral latch matches `domain`'s manual
    /// RC mixer channels via [`DomainManualControl`].
    pub const fn for_domain(domain: VehicleDomain) -> Self {
        Self {
            domain,
            crsf: None,
            last_valid_crsf_us: None,
            last_companion_heartbeat_us: None,
            last_companion_cmd: None,
            last_step_us: None,
            seen_clean_disarm: false,
            armed: false,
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

    pub const fn domain(&self) -> VehicleDomain {
        self.domain
    }

    /// Updates the configured [`VehicleDomain`], clearing `armed` and `seen_clean_disarm` whenever
    /// the domain changes so a latch established under another domain's stick mapping cannot carry over.
    pub fn set_domain(&mut self, domain: VehicleDomain) {
        if self.domain != domain {
            self.domain = domain;
            self.armed = false;
            self.seen_clean_disarm = false;
        }
    }

    pub fn reset(&mut self) {
        *self = Self::for_domain(self.domain);
    }

    pub const fn active_authority(&self) -> ControlAuthority {
        self.active_authority
    }

    pub const fn is_armed(&self) -> bool {
        self.armed
    }

    pub const fn seen_clean_disarm(&self) -> bool {
        self.seen_clean_disarm
    }

    pub const fn transitions(&self) -> MuxTransitions {
        self.transitions
    }

    /// Feeds a decoded CRSF RC/link snapshot and updates the hardware pre-arm safety latch.
    pub fn update_crsf(&mut self, rc: CrsfInput) {
        let already_stale = matches!(
            self.last_step_us,
            Some(step_us) if !is_fresh(step_us.max(rc.last_frame_us), rc.last_frame_us, CRSF_TIMEOUT_US)
        );
        if rc.link_quality == 0 || !rc.has_finite_axes() || already_stale {
            self.armed = false;
            self.seen_clean_disarm = false;
            self.last_valid_crsf_us = None;
            self.crsf = Some(rc);
            return;
        }

        let connected_without_gap = matches!(
            self.last_valid_crsf_us,
            Some(prev_valid_us) if is_fresh(rc.last_frame_us, prev_valid_us, CRSF_TIMEOUT_US)
        );
        if !connected_without_gap {
            self.armed = false;
            self.seen_clean_disarm = false;
        }

        let idle_propulsion = DomainManualControl::is_raw_propulsion_idle(self.domain, &rc);
        if !rc.arm_switch_active {
            self.armed = false;
            self.seen_clean_disarm = idle_propulsion;
        } else if !self.armed {
            if self.seen_clean_disarm && idle_propulsion {
                self.armed = true;
            } else {
                // Reject hot-switch boot/reconnect or non-neutral propulsion arm attempts; pilot
                // must cycle arm_switch_active back to false at neutral propulsion before arming.
                self.seen_clean_disarm = false;
            }
        }

        self.last_valid_crsf_us = Some(rc.last_frame_us);
        self.crsf = Some(rc);
    }

    /// Records receipt of any valid `bbwire` frame (`Ping`, `LinkStatus`, or `CompanionCommand`)
    /// from the companion computer at MCU monotonic timestamp `rx_us`.
    pub fn note_companion_heartbeat(&mut self, rx_us: u64) {
        self.last_companion_heartbeat_us = Some(rx_us);
    }

    /// Converts inbound wire `CompanionCommand` into `bbcore`'s internal command representation at
    /// MCU monotonic timestamp `rx_us`, refreshing the companion heartbeat and clamping positive
    /// `ClockSync` residual skew (`timestamp_us > rx_us`) to `rx_us` while preserving older relayed
    /// mesh timestamps (`timestamp_us <= rx_us`).
    pub fn update_companion_command(&mut self, rx_us: u64, cmd: CompanionCommand) {
        self.last_companion_heartbeat_us = Some(rx_us);
        self.last_companion_cmd = Some(StampedCompanionCmd {
            timestamp_us: cmd.timestamp_us.min(rx_us),
            intent: CompanionIntent::from_wire(cmd.mode),
        });
    }

    /// Evaluates the 1 kHz 4-state safety multiplexer at MCU monotonic timestamp `now_us`.
    pub fn step(&mut self, now_us: u64) -> MuxOutput {
        self.last_step_us = Some(now_us);

        let fresh_crsf = match self.crsf {
            Some(rc)
                if rc.link_quality > 0
                    && rc.has_finite_axes()
                    && is_fresh(now_us, rc.last_frame_us, CRSF_TIMEOUT_US) =>
            {
                Some(rc)
            }
            _ => None,
        };
        if fresh_crsf.is_none() {
            self.armed = false;
            self.seen_clean_disarm = false;
            self.last_valid_crsf_us = None;
        }

        let command = if let Some(rc) = fresh_crsf.filter(|rc| rc.override_switch_active) {
            MuxCommand::DirectCrsfOverride(rc)
        } else {
            let heartbeat_fresh = matches!(
                self.last_companion_heartbeat_us,
                Some(hb_us) if is_fresh(now_us, hb_us, COMPANION_TIMEOUT_US)
            );
            match self.last_companion_cmd {
                Some(cmd) if heartbeat_fresh => match cmd.intent {
                    CompanionIntent::Teleop(velocity) => {
                        if is_fresh(now_us, cmd.timestamp_us, TELEOP_DEADMAN_US) {
                            MuxCommand::CompanionTeleop {
                                velocity,
                                deadman_active: false,
                            }
                        } else {
                            MuxCommand::CompanionTeleop {
                                velocity: VelocitySetpoint::ZERO,
                                deadman_active: true,
                            }
                        }
                    }
                    CompanionIntent::Autonomous(action)
                        if is_fresh(now_us, cmd.timestamp_us, COMPANION_TIMEOUT_US) =>
                    {
                        MuxCommand::CompanionAutonomous(action)
                    }
                    CompanionIntent::Autonomous(_) | CompanionIntent::InvalidNonFinite => {
                        MuxCommand::McuFailsafe(FailsafeAction::HoldPosition)
                    }
                },
                _ => MuxCommand::McuFailsafe(FailsafeAction::HoldPosition),
            }
        };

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

        if matches!(
            command,
            MuxCommand::CompanionAutonomous(AutonomousAction::Disarm)
        ) {
            self.armed = false;
            self.seen_clean_disarm = false;
        }

        MuxOutput {
            armed: self.armed,
            command,
        }
    }
}

/// Polls `primary` (`ImuSession::sample_1khz` or `1 ms` fallback timer) to completion while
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
            link_quality,
            arm_switch_active,
            override_switch_active,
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
            timestamp_us: 1_000_000,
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
                timestamp_us: 1_000_000,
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

        // At +200_001 us companion heartbeat age (1_450_001), transitions to McuFailsafe (HoldPosition)
        let out_failsafe = mux.step(1_450_001);
        assert_eq!(out_failsafe.authority(), ControlAuthority::McuFailsafe);
        assert_eq!(
            out_failsafe.command,
            MuxCommand::McuFailsafe(FailsafeAction::HoldPosition)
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
                timestamp_us: 2_000_000,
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
            MuxCommand::McuFailsafe(FailsafeAction::HoldPosition)
        );

        // Future / corrupted timestamps fail safe or clamp to rx_us rather than becoming immortal
        mux.update_companion_command(
            3_000_000,
            CompanionCommand {
                seq: 9,
                timestamp_us: u64::MAX,
                mode: auto_mode,
            },
        );
        assert_eq!(
            mux.step(3_000_000).authority(),
            ControlAuthority::CompanionAutonomous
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

        // 6. Companion Disarmed mode forces output armed == false when not overriding
        mux.update_companion_command(
            290_000,
            CompanionCommand {
                seq: 1,
                timestamp_us: 290_000,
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

        // 1. Clean RC arm at idle throttle with override OFF
        mux.update_crsf(rc_frame(0, 99, false, false, 0.0));
        assert!(!mux.step(0).armed);
        mux.update_crsf(rc_frame(1_000, 99, true, false, 0.0));
        assert!(mux.step(1_000).armed);
        assert!(mux.is_armed());

        // 2. Effective companion Disarmed at 2_000 us clears both armed and seen_clean_disarm latches
        mux.update_companion_command(
            2_000,
            CompanionCommand {
                seq: 1,
                timestamp_us: 2_000,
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

        // 4. At 202_001 us, companion heartbeat expires into McuFailsafe / HoldPosition:
        // output MUST stay disarmed rather than silently re-arming from the held RC switch!
        mux.update_crsf(rc_frame(202_001, 99, true, false, 0.0));
        let failsafe_out = mux.step(202_001);
        assert_eq!(failsafe_out.authority(), ControlAuthority::McuFailsafe);
        assert_eq!(
            failsafe_out.command,
            MuxCommand::McuFailsafe(FailsafeAction::HoldPosition)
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
                timestamp_us: 235_000,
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
    fn deterministic_history_matches_independent_reference_oracle_and_transition_counts() {
        let mut state: u64 = 0xD1B5_4A32_D192_ED03;
        let mut next_u64 = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        };

        let mut mux = CommandMux::new();

        // Independent test-owned reference model state
        let mut ref_crsf: Option<CrsfInput> = None;
        let mut ref_last_valid_crsf_us: Option<u64> = None;
        let mut ref_hb_us: Option<u64> = None;
        let mut ref_cmd: Option<CompanionCommand> = None;
        let mut ref_seen_clean_disarm = false;
        let mut ref_armed = false;
        let mut ref_auth = ControlAuthority::McuFailsafe;
        let mut ref_deadman = false;
        let mut ref_transitions = MuxTransitions::default();

        let mut now_us = 10_000u64;
        for step_idx in 0..250u32 {
            now_us += (next_u64() % 90_000) + 5_000;
            let draw = next_u64();

            // Randomly inject a CRSF packet
            if draw & 0b11 != 0 {
                let lq = if (draw >> 2) % 10 == 0 { 0 } else { 95 };
                let arm = ((draw >> 6) & 1) == 1;
                let ovr = ((draw >> 7) & 1) == 1;
                let thr = match (draw >> 8) % 4 {
                    0 => 0.0,
                    1 => 0.05,
                    2 => 0.12,
                    _ => 0.75,
                };
                let rc = rc_frame(now_us, lq, arm, ovr, thr);
                mux.update_crsf(rc);

                if lq == 0 {
                    ref_armed = false;
                    ref_seen_clean_disarm = false;
                    ref_last_valid_crsf_us = None;
                } else {
                    if !matches!(ref_last_valid_crsf_us, Some(p) if now_us - p <= 150_000) {
                        ref_armed = false;
                        ref_seen_clean_disarm = false;
                    }
                    let idle = (0.0..=0.05).contains(&thr);
                    if !arm {
                        ref_armed = false;
                        ref_seen_clean_disarm = idle;
                    } else if !ref_armed {
                        if ref_seen_clean_disarm && idle {
                            ref_armed = true;
                        } else {
                            ref_seen_clean_disarm = false;
                        }
                    }
                    ref_last_valid_crsf_us = Some(now_us);
                }
                ref_crsf = Some(rc);
            }

            // Randomly inject companion heartbeat or command
            match (draw >> 12) % 4 {
                0 => {
                    mux.note_companion_heartbeat(now_us);
                    ref_hb_us = Some(now_us);
                }
                1 => {
                    let cmd_age_back = (draw >> 16) % 360_000;
                    let cmd_ts = now_us.saturating_sub(cmd_age_back);
                    let cmd = CompanionCommand {
                        seq: step_idx,
                        timestamp_us: cmd_ts,
                        mode: CompanionMode::TeleopVelocity {
                            vx_m_s: 1.0,
                            vy_m_s: -0.2,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.1,
                        },
                    };
                    mux.update_companion_command(now_us, cmd);
                    ref_hb_us = Some(now_us);
                    ref_cmd = Some(cmd);
                }
                2 => {
                    let mode = match (draw >> 20) % 3 {
                        0 => CompanionMode::AutonomousVelocity {
                            vx_m_s: 2.0,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        },
                        1 => CompanionMode::HoldPosition,
                        _ => CompanionMode::Disarmed,
                    };
                    let cmd = CompanionCommand {
                        seq: step_idx,
                        timestamp_us: now_us,
                        mode,
                    };
                    mux.update_companion_command(now_us, cmd);
                    ref_hb_us = Some(now_us);
                    ref_cmd = Some(cmd);
                }
                _ => {}
            }

            let actual = mux.step(now_us);

            let crsf_ok =
                ref_crsf.filter(|rc| rc.link_quality > 0 && now_us - rc.last_frame_us <= 150_000);
            if crsf_ok.is_none() {
                ref_armed = false;
                ref_seen_clean_disarm = false;
                ref_last_valid_crsf_us = None;
            }
            let exp_command = if let Some(rc) = crsf_ok.filter(|rc| rc.override_switch_active) {
                MuxCommand::DirectCrsfOverride(rc)
            } else if matches!(ref_hb_us, Some(hb) if now_us - hb <= 200_000) {
                match ref_cmd {
                    Some(cmd) => match cmd.mode {
                        CompanionMode::TeleopVelocity {
                            vx_m_s,
                            vy_m_s,
                            vz_m_s,
                            yaw_rate_rad_s,
                        } => {
                            if now_us - cmd.timestamp_us <= 300_000 {
                                MuxCommand::CompanionTeleop {
                                    velocity: VelocitySetpoint {
                                        vx_m_s,
                                        vy_m_s,
                                        vz_m_s,
                                        yaw_rate_rad_s,
                                    },
                                    deadman_active: false,
                                }
                            } else {
                                MuxCommand::CompanionTeleop {
                                    velocity: VelocitySetpoint::ZERO,
                                    deadman_active: true,
                                }
                            }
                        }
                        CompanionMode::AutonomousVelocity {
                            vx_m_s,
                            vy_m_s,
                            vz_m_s,
                            yaw_rate_rad_s,
                        } if now_us - cmd.timestamp_us <= 200_000 => {
                            MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(
                                VelocitySetpoint {
                                    vx_m_s,
                                    vy_m_s,
                                    vz_m_s,
                                    yaw_rate_rad_s,
                                },
                            ))
                        }
                        CompanionMode::HoldPosition if now_us - cmd.timestamp_us <= 200_000 => {
                            MuxCommand::CompanionAutonomous(AutonomousAction::HoldPosition)
                        }
                        CompanionMode::Disarmed if now_us - cmd.timestamp_us <= 200_000 => {
                            MuxCommand::CompanionAutonomous(AutonomousAction::Disarm)
                        }
                        _ => MuxCommand::McuFailsafe(FailsafeAction::HoldPosition),
                    },
                    None => MuxCommand::McuFailsafe(FailsafeAction::HoldPosition),
                }
            } else {
                MuxCommand::McuFailsafe(FailsafeAction::HoldPosition)
            };

            let exp_auth = exp_command.authority();
            let exp_deadman = exp_command.teleop_deadman_active();
            if exp_auth != ref_auth {
                ref_auth = exp_auth;
                ref_transitions.total += 1;
                match exp_auth {
                    ControlAuthority::DirectCrsfOverride => {
                        ref_transitions.to_direct_crsf_override += 1;
                    }
                    ControlAuthority::CompanionTeleop => {
                        ref_transitions.to_companion_teleop += 1;
                    }
                    ControlAuthority::CompanionAutonomous => {
                        ref_transitions.to_companion_autonomous += 1;
                    }
                    ControlAuthority::McuFailsafe => {
                        ref_transitions.to_mcu_failsafe += 1;
                    }
                }
            }
            if exp_deadman && !ref_deadman {
                ref_transitions.teleop_deadman_activations += 1;
            }
            ref_deadman = exp_deadman;

            if matches!(
                exp_command,
                MuxCommand::CompanionAutonomous(AutonomousAction::Disarm)
            ) {
                ref_armed = false;
                ref_seen_clean_disarm = false;
            }

            let expected = MuxOutput {
                armed: ref_armed,
                command: exp_command,
            };

            assert_eq!(actual, expected, "step {step_idx} at {now_us} us");
            assert_eq!(
                mux.transitions(),
                ref_transitions,
                "transitions at step {step_idx}"
            );
        }
        assert!(mux.transitions().total >= 10);
        assert!(mux.transitions().teleop_deadman_activations >= 1);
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
                        timestamp_us: 100_000,
                        mode: bad_mode,
                    };

                    let mut mux = CommandMux::new();
                    // Arm cleanly first with override OFF and nominal companion velocity
                    mux.update_crsf(rc_frame(90_000, 99, false, false, 0.0));
                    mux.update_crsf(rc_frame(95_000, 99, true, false, 0.0));
                    mux.update_companion_command(
                        95_000,
                        CompanionCommand {
                            seq: 1,
                            timestamp_us: 95_000,
                            mode: CompanionMode::AutonomousVelocity {
                                vx_m_s: 2.0,
                                vy_m_s: -0.4,
                                vz_m_s: 0.1,
                                yaw_rate_rad_s: 0.2,
                            },
                        },
                    );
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
                    assert_eq!(
                        out.command,
                        MuxCommand::McuFailsafe(FailsafeAction::HoldPosition)
                    );
                    assert_eq!(mux.transitions().to_mcu_failsafe, before_fs + 1);
                    let env = out.safe_envelope();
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
                timestamp_us: 20_000,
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
    fn await_step_servicing_rc_preempts_under_2ms_during_missing_imu_drdy_timeout_without_cancelling_imu()
     {
        use core::cell::{Cell, RefCell};
        use core::future::{Future, poll_fn};
        use core::pin::pin;
        use core::task::{Context, Poll, Waker};

        use crate::imu::{
            BoardRotation, DrdyWaitOutcome, IMU_DMA_FRAME_LEN, ImuBus, ImuSession, ImuVariant,
            STM32H7_SPI1_KERNEL_HZ, iim42653_regs, stm32h7_spi_effective_hz,
        };
        use crate::param::ParamBlock;
        use bbwire::{CompanionCommand, CompanionMode, ControlAuthority};

        struct VirtualClockImuBus<'a> {
            clock_us: &'a Cell<u64>,
            regs: [u8; 256],
            drdy_wait_deadline_us: Option<u64>,
            reg_read_deadline_us: Option<u64>,
            initializing: bool,
        }

        impl ImuBus for VirtualClockImuBus<'_> {
            type Error = ();

            async fn set_sensor_rail(&mut self, powered: bool) -> Result<(), ()> {
                if powered {
                    self.regs[iim42653_regs::WHO_AM_I as usize] = iim42653_regs::WHO_AM_I_VALUE;
                }
                Ok(())
            }

            fn set_spi_frequency_hz(&mut self, requested_hz: u32) -> Result<u32, ()> {
                Ok(stm32h7_spi_effective_hz(
                    STM32H7_SPI1_KERNEL_HZ,
                    requested_hz,
                ))
            }

            async fn read_reg(&mut self, reg: u8) -> Result<u8, ()> {
                if !self.initializing {
                    poll_fn(|_| {
                        let now = self.clock_us.get();
                        let deadline = *self.reg_read_deadline_us.get_or_insert(now + 25);
                        if now >= deadline {
                            self.reg_read_deadline_us = None;
                            Poll::Ready(())
                        } else {
                            Poll::Pending
                        }
                    })
                    .await;
                }
                Ok(self.regs[reg as usize])
            }

            async fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), ()> {
                self.regs[reg as usize] = value;
                if reg == iim42653_regs::DEVICE_CONFIG
                    && (value & iim42653_regs::SOFT_RESET_CONFIG) != 0
                {
                    self.regs[iim42653_regs::INT_STATUS as usize] = iim42653_regs::RESET_DONE_INT;
                }
                Ok(())
            }

            async fn transfer_burst14(
                &mut self,
                _tx: &[u8; IMU_DMA_FRAME_LEN],
            ) -> Result<[u8; IMU_DMA_FRAME_LEN], ()> {
                Ok([0u8; IMU_DMA_FRAME_LEN])
            }

            async fn delay_ms(&mut self, _ms: u32) {}

            async fn wait_drdy_or_timeout(&mut self, timeout_ms: u32) -> DrdyWaitOutcome {
                let wait_us = u64::from(timeout_ms) * 1_000;
                poll_fn(|_| {
                    let now = self.clock_us.get();
                    let deadline = *self.drdy_wait_deadline_us.get_or_insert(now + wait_us);
                    if now >= deadline {
                        self.drdy_wait_deadline_us = None;
                        Poll::Ready(DrdyWaitOutcome::TimedOut)
                    } else {
                        Poll::Pending
                    }
                })
                .await
            }
        }

        let clock_us = Cell::new(0_u64);
        let rc_wake_signalled = Cell::new(false);
        let pending_rc: Cell<Option<CrsfInput>> = Cell::new(None);
        let mut cx = Context::from_waker(Waker::noop());

        let mut bus = VirtualClockImuBus {
            clock_us: &clock_us,
            regs: [0u8; 256],
            drdy_wait_deadline_us: None,
            reg_read_deadline_us: None,
            initializing: true,
        };
        let mut session = ImuSession::new();
        {
            let mut init_fut = pin!(session.probe_and_init(&mut bus, BoardRotation::Identity));
            assert_eq!(
                init_fut.as_mut().poll(&mut cx),
                Poll::Ready(Some(ImuVariant::Iim42653))
            );
        }
        // Clear `INT_STATUS` so a missing `PF2` `DRDY` edge (`2_000 us` timeout) performs both
        // `WHO_AM_I` (`+25 us`) and `INT_STATUS` (`+25 us`) SPI reads (`2_050 us` total) and returns `None`.
        bus.initializing = false;
        bus.regs[iim42653_regs::INT_STATUS as usize] = 0x00;

        let cal = ParamBlock::ark_fpv_default();
        let mux = RefCell::new(CommandMux::new());
        clock_us.set(10_000);
        mux.borrow_mut()
            .update_crsf(rc_frame(9_500, 99, false, false, 0.0));
        mux.borrow_mut().update_companion_command(
            10_000,
            CompanionCommand {
                seq: 1,
                timestamp_us: 10_000,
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
        let imu_completed_at_us: Cell<Option<u64>> = Cell::new(None);
        {
            let mut tick_fut = pin!(await_step_servicing_rc(
                session.sample_1khz(&mut bus, &cal),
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

            // t = 10_000 us: start `sample_1khz` -> blocks on `wait_drdy_or_timeout(2)` (`deadline = 12_000 us`).
            assert_eq!(tick_fut.as_mut().poll(&mut cx), Poll::Pending);

            // t = 10_762 us (`762 us` into the stalled IMU tick): RC override frame arrives and signals wake!
            clock_us.set(10_762);
            pending_rc.set(Some(rc_frame(10_762, 99, true, true, 0.0)));
            rc_wake_signalled.set(true);

            // Polling `tick_fut` services `on_wake()` IMMEDIATELY at `10_762 us` while keeping
            // `sample_1khz` pinned on its `12_000 us` `DRDY` deadline (`Poll::Pending` overall)!
            assert_eq!(tick_fut.as_mut().poll(&mut cx), Poll::Pending);
            assert_eq!(override_applied_at_us.get(), Some(10_762));
            assert!(
                override_applied_at_us.get().unwrap() - 10_000 < 2_000,
                "RC override must preempt in < 2_000 us even while IMU DRDY is stalled"
            );
            assert_eq!(
                mux.borrow().active_authority(),
                ControlAuthority::DirectCrsfOverride
            );
            assert!(mux.borrow().is_armed());

            // Advance virtual clock through `12_000 us` (`DRDY` timeout -> `WHO_AM_I` read @ `12_025 us`
            // -> `INT_STATUS` read @ `12_050 us`) and confirm `sample_1khz` was NOT cancelled!
            clock_us.set(12_000);
            assert_eq!(tick_fut.as_mut().poll(&mut cx), Poll::Pending);
            clock_us.set(12_025);
            assert_eq!(tick_fut.as_mut().poll(&mut cx), Poll::Pending);
            clock_us.set(12_050);
            let res = tick_fut.as_mut().poll(&mut cx);
            assert_eq!(res, Poll::Ready(None));
            imu_completed_at_us.set(Some(clock_us.get()));
        }

        assert_eq!(imu_completed_at_us.get(), Some(12_050));
        assert_eq!(session.health().drdy_timeouts, 1);
        assert_eq!(session.health().spi_errors, 0);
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
                    link_quality: 99,
                    arm_switch_active: arm,
                    override_switch_active: ovr,
                    roll_norm: roll,
                    pitch_norm: pitch,
                    yaw_norm: yaw,
                    throttle_norm: throttle,
                }
            };

        // 1. Quadcopter (`CommandMux::new()` / `default()`): preserves unipolar throttle `[0.0, 0.05]`
        //    latch while permitting non-zero roll/pitch/yaw trim sticks on pre-arm and arm frames.
        let mut quad_mux = CommandMux::default();
        assert_eq!(quad_mux.domain(), VehicleDomain::Quadcopter);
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
        assert_eq!(quad_mux.domain(), VehicleDomain::Rover);
        assert!(!quad_mux.is_armed());
        assert!(!quad_mux.seen_clean_disarm());

        quad_mux.update_crsf(make_rc(4_000, false, true, 0.0, 0.0, 0.0, 0.5));
        assert!(quad_mux.seen_clean_disarm());
        quad_mux.set_domain(VehicleDomain::SurfaceBoat);
        assert_eq!(quad_mux.domain(), VehicleDomain::SurfaceBoat);
        assert!(!quad_mux.seen_clean_disarm());

        // 2. Rover (`CommandMux::for_domain(VehicleDomain::Rover)`):
        //    Rejects forward (`> +0.05`) and reverse (`< -0.05`) pitch on BOTH clean-disarm and arm
        //    frames even when `throttle_norm == 0.0`, preventing `0 -> ±1` throttle jumps on arming.
        for bad_pitch in [1.0_f32, 0.050_01, -0.050_01, -1.0] {
            let mut rover_mux = CommandMux::for_domain(VehicleDomain::Rover);
            assert_eq!(rover_mux.domain(), VehicleDomain::Rover);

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
            assert_eq!(rover_mux.domain(), VehicleDomain::Rover);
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
            assert_eq!(boat_mux.domain(), VehicleDomain::SurfaceBoat);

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
            assert_eq!(boat_mux.domain(), VehicleDomain::SurfaceBoat);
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
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: true,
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
            link_quality: 99,
            arm_switch_active: true,
            override_switch_active: true,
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
                command: MuxCommand::DirectCrsfOverride(bad_crsf),
            };
            assert_eq!(
                manual_rc_out.safe_envelope(),
                SafeEnvelope::disarmed(ControlAuthority::McuFailsafe)
            );

            let manual_teleop_out = MuxOutput {
                armed: true,
                command: MuxCommand::CompanionTeleop {
                    velocity: bad_v,
                    deadman_active: false,
                },
            };
            assert_eq!(
                manual_teleop_out.safe_envelope(),
                SafeEnvelope::mcu_failsafe(FailsafeAction::HoldPosition)
            );

            let manual_auto_vel_out = MuxOutput {
                armed: true,
                command: MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(bad_v)),
            };
            assert_eq!(
                manual_auto_vel_out.safe_envelope(),
                SafeEnvelope::mcu_failsafe(FailsafeAction::HoldPosition)
            );
        }

        // 3. Defense-in-depth `MuxOutput { armed: true, command: CompanionAutonomous(Disarm) }`
        //    and `HoldPosition` / `McuFailsafe` zero-motion invariants.
        let manual_disarm = MuxOutput {
            armed: true,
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

        let env_hold = MuxOutput {
            armed: true,
            command: MuxCommand::CompanionAutonomous(AutonomousAction::HoldPosition),
        }
        .safe_envelope();
        assert!(env_hold.is_armed());
        assert_eq!(env_hold.authority(), ControlAuthority::CompanionAutonomous);
        assert_eq!(
            env_hold.demand(),
            SafeDemand::CompanionAutonomous(SafeAutonomousDemand::HoldPosition)
        );
        assert!(env_hold.is_all_finite());
        assert!(env_hold.is_zero_motion());

        let env_fs = SafeEnvelope::mcu_failsafe(FailsafeAction::HoldPosition);
        assert!(env_fs.is_armed());
        assert_eq!(env_fs.authority(), ControlAuthority::McuFailsafe);
        assert_eq!(
            env_fs.demand(),
            SafeDemand::McuFailsafe(FailsafeAction::HoldPosition)
        );
        assert!(env_fs.is_all_finite());
        assert!(env_fs.is_zero_motion());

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
                link_quality: 100,
                arm_switch_active: false,
                override_switch_active: true,
                roll_norm,
                pitch_norm,
                yaw_norm,
                throttle_norm,
            });
            let _ = mux.step(100_000);
            mux.update_crsf(CrsfInput {
                last_frame_us: 110_000,
                link_quality: 100,
                arm_switch_active: true,
                override_switch_active: true,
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
}
