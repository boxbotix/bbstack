// SPDX-License-Identifier: Apache-2.0 OR MIT

use bbwire::{CompanionCommand, CompanionMode, ControlAuthority, VehicleDomain};

pub const CRSF_TIMEOUT_US: u64 = 150_000;
pub const COMPANION_TIMEOUT_US: u64 = 200_000;
pub const TELEOP_DEADMAN_US: u64 = 300_000;
pub const IDLE_THROTTLE_MAX_NORM: f32 = 0.05;

const ZERO_TELEOP_MODE: CompanionMode = CompanionMode::TeleopVelocity {
    vx_m_s: 0.0,
    vy_m_s: 0.0,
    vz_m_s: 0.0,
    yaw_rate_rad_s: 0.0,
};

#[inline]
pub(crate) const fn is_fresh(now_us: u64, stamp_us: u64, timeout_us: u64) -> bool {
    matches!(now_us.checked_sub(stamp_us), Some(age_us) if age_us <= timeout_us)
}

#[inline]
fn is_propulsion_idle(domain: VehicleDomain, rc: &CrsfInput) -> bool {
    match domain {
        VehicleDomain::Quadcopter => (0.0..=IDLE_THROTTLE_MAX_NORM).contains(&rc.throttle_norm),
        VehicleDomain::Rover => rc.pitch_norm.abs() <= IDLE_THROTTLE_MAX_NORM,
        VehicleDomain::SurfaceBoat => {
            rc.pitch_norm.abs() + rc.roll_norm.abs() + rc.yaw_norm.abs() <= IDLE_THROTTLE_MAX_NORM
        }
    }
}

/// Normalized RC link snapshot fed into [`CommandMux`] and [`arbitrate_authority`].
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

/// Returns `true` iff all floating-point setpoints carried by `mode` are finite (`!NaN && !±Inf`).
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

#[inline]
fn sanitize_bipolar(v: f32) -> f32 {
    if v.is_finite() {
        let clamped = v.clamp(-1.0, 1.0);
        if clamped == 0.0 { 0.0 } else { clamped }
    } else {
        0.0
    }
}

#[inline]
fn sanitize_unipolar(v: f32) -> f32 {
    if v.is_finite() {
        let clamped = v.clamp(0.0, 1.0);
        if clamped == 0.0 { 0.0 } else { clamped }
    } else {
        0.0
    }
}

#[inline]
fn sanitize_finite(v: f32) -> f32 {
    if v.is_finite() {
        if v == 0.0 { 0.0 } else { v }
    } else {
        0.0
    }
}

/// Sanitized, strictly finite actuator/velocity setpoint envelope derived from [`MuxOutput`].
///
/// Guarantees:
/// - Every floating-point axis is finite (`!NaN && !±Inf`).
/// - Whenever `armed == false` or `mode == CompanionMode::Disarmed`, all stick and velocity axes
///   are identically `0.0`.
/// - Manual RC axes (`rc_*`) are populated only in [`ControlAuthority::DirectCrsfOverride`], and
///   companion velocity axes (`vx_m_s..yaw_rate_rad_s`) only in companion velocity authorities.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SafeEnvelope {
    pub authority: ControlAuthority,
    pub armed: bool,
    pub rc_roll_norm: f32,
    pub rc_pitch_norm: f32,
    pub rc_yaw_norm: f32,
    pub rc_throttle_norm: f32,
    pub vx_m_s: f32,
    pub vy_m_s: f32,
    pub vz_m_s: f32,
    pub yaw_rate_rad_s: f32,
}

impl SafeEnvelope {
    #[inline]
    pub const fn zeroed(authority: ControlAuthority, armed: bool) -> Self {
        Self {
            authority,
            armed,
            rc_roll_norm: 0.0,
            rc_pitch_norm: 0.0,
            rc_yaw_norm: 0.0,
            rc_throttle_norm: 0.0,
            vx_m_s: 0.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        }
    }

    #[inline]
    pub const fn is_all_finite(&self) -> bool {
        self.rc_roll_norm.is_finite()
            && self.rc_pitch_norm.is_finite()
            && self.rc_yaw_norm.is_finite()
            && self.rc_throttle_norm.is_finite()
            && self.vx_m_s.is_finite()
            && self.vy_m_s.is_finite()
            && self.vz_m_s.is_finite()
            && self.yaw_rate_rad_s.is_finite()
    }

    #[inline]
    pub fn is_zero_motion(&self) -> bool {
        self.rc_roll_norm == 0.0
            && self.rc_pitch_norm == 0.0
            && self.rc_yaw_norm == 0.0
            && self.rc_throttle_norm == 0.0
            && self.vx_m_s == 0.0
            && self.vy_m_s == 0.0
            && self.vz_m_s == 0.0
            && self.yaw_rate_rad_s == 0.0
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
    pub authority: ControlAuthority,
    pub mode: CompanionMode,
    /// Populated only when `authority == ControlAuthority::DirectCrsfOverride` so downstream
    /// controllers cannot mix manual CRSF sticks into companion or failsafe modes.
    pub crsf: Option<CrsfInput>,
    pub armed: bool,
    pub teleop_deadman_active: bool,
}

impl MuxOutput {
    /// Projects [`MuxOutput`] onto a strictly finite [`SafeEnvelope`] enforcing exact `0.0`
    /// outputs whenever disarmed or in [`CompanionMode::HoldPosition`] / [`ControlAuthority::McuFailsafe`].
    pub fn safe_envelope(&self) -> SafeEnvelope {
        if !self.armed || matches!(self.mode, CompanionMode::Disarmed) {
            return SafeEnvelope::zeroed(self.authority, false);
        }

        match self.authority {
            ControlAuthority::DirectCrsfOverride => match self.crsf {
                Some(rc) if rc.has_finite_axes() => SafeEnvelope {
                    authority: ControlAuthority::DirectCrsfOverride,
                    armed: true,
                    rc_roll_norm: sanitize_bipolar(rc.roll_norm),
                    rc_pitch_norm: sanitize_bipolar(rc.pitch_norm),
                    rc_yaw_norm: sanitize_bipolar(rc.yaw_norm),
                    rc_throttle_norm: sanitize_unipolar(rc.throttle_norm),
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                _ => SafeEnvelope::zeroed(ControlAuthority::McuFailsafe, false),
            },
            ControlAuthority::CompanionTeleop | ControlAuthority::CompanionAutonomous => {
                if !mode_is_finite(&self.mode) {
                    return SafeEnvelope::zeroed(ControlAuthority::McuFailsafe, true);
                }
                match self.mode {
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
                    } => SafeEnvelope {
                        authority: self.authority,
                        armed: true,
                        rc_roll_norm: 0.0,
                        rc_pitch_norm: 0.0,
                        rc_yaw_norm: 0.0,
                        rc_throttle_norm: 0.0,
                        vx_m_s: sanitize_finite(vx_m_s),
                        vy_m_s: sanitize_finite(vy_m_s),
                        vz_m_s: sanitize_finite(vz_m_s),
                        yaw_rate_rad_s: sanitize_finite(yaw_rate_rad_s),
                    },
                    CompanionMode::HoldPosition => SafeEnvelope::zeroed(self.authority, true),
                    CompanionMode::Disarmed => SafeEnvelope::zeroed(self.authority, false),
                }
            }
            ControlAuthority::McuFailsafe => {
                SafeEnvelope::zeroed(ControlAuthority::McuFailsafe, true)
            }
        }
    }
}

/// Stateless 4-state priority helper preserved for lightweight callers.
///
/// Because stateless callers provide no separate companion link heartbeat timestamp, all
/// companion commands expire into [`ControlAuthority::McuFailsafe`] after
/// [`COMPANION_TIMEOUT_US`] (`200_000 us`). Use [`CommandMux`] in the 1 kHz reflex loop for
/// decoupled `200 ms` companion heartbeat failsafe vs `300 ms` `TeleopVelocity` deadman
/// clamping, pre-arm switch/throttle latching, and transition counters.
pub fn arbitrate_authority(
    now_us: u64,
    crsf: Option<&CrsfInput>,
    companion: Option<&CompanionCommand>,
) -> (ControlAuthority, CompanionMode) {
    if let Some(rc) = crsf
        && rc.link_quality > 0
        && rc.override_switch_active
        && rc.has_finite_axes()
        && is_fresh(now_us, rc.last_frame_us, CRSF_TIMEOUT_US)
    {
        return (
            ControlAuthority::DirectCrsfOverride,
            CompanionMode::HoldPosition,
        );
    }

    if let Some(cmd) = companion
        && mode_is_finite(&cmd.mode)
        && is_fresh(now_us, cmd.timestamp_us, COMPANION_TIMEOUT_US)
    {
        return match cmd.mode {
            CompanionMode::TeleopVelocity { .. } => (ControlAuthority::CompanionTeleop, cmd.mode),
            other => (ControlAuthority::CompanionAutonomous, other),
        };
    }

    (ControlAuthority::McuFailsafe, CompanionMode::HoldPosition)
}

/// Stateful 1 kHz 4-state safety command multiplexer (`P1 > P2 > P3 > P4`).
///
/// Enforces:
/// - `P1` [`ControlAuthority::DirectCrsfOverride`] (`<= 150_000 us`, `link_quality > 0`,
///   `override_switch_active == true`)
/// - `P2` [`ControlAuthority::CompanionTeleop`] (`last_companion_heartbeat_us <= 200_000 us`;
///   clamps `TeleopVelocity` to zero velocity once command age exceeds `300_000 us`)
/// - `P3` [`ControlAuthority::CompanionAutonomous`] (`last_companion_heartbeat_us <= 200_000 us`
///   and command age `<= 200_000 us`)
/// - `P4` [`ControlAuthority::McuFailsafe`] (`CompanionMode::HoldPosition`)
/// - Domain-aware pre-arm safety latch requiring at least one fresh CRSF frame with
///   `!arm_switch_active` and neutral domain propulsion (`throttle_norm in 0.0..=0.05` on
///   [`VehicleDomain::Quadcopter`], `|pitch_norm| <= 0.05` on [`VehicleDomain::Rover`], and
///   `|pitch_norm| + |roll_norm| + |yaw_norm| <= 0.05` on [`VehicleDomain::SurfaceBoat`]) before
///   latching `armed = true` on `arm_switch_active` with neutral domain propulsion.
#[derive(Debug, Clone)]
pub struct CommandMux {
    domain: VehicleDomain,
    crsf: Option<CrsfInput>,
    last_valid_crsf_us: Option<u64>,
    last_companion_heartbeat_us: Option<u64>,
    last_companion_cmd: Option<CompanionCommand>,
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
    /// RC mixer channels.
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

        let idle_propulsion = is_propulsion_idle(self.domain, &rc);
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

    /// Records receipt of a `CompanionCommand` at MCU monotonic timestamp `rx_us`, refreshing
    /// the companion heartbeat and clamping positive `ClockSync` residual skew (`timestamp_us > rx_us`)
    /// to `rx_us` while preserving older relayed mesh timestamps (`timestamp_us <= rx_us`).
    pub fn update_companion_command(&mut self, rx_us: u64, mut cmd: CompanionCommand) {
        self.last_companion_heartbeat_us = Some(rx_us);
        cmd.timestamp_us = cmd.timestamp_us.min(rx_us);
        self.last_companion_cmd = Some(cmd);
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

        let (authority, mode, crsf_out, deadman_active) =
            if let Some(rc) = fresh_crsf.filter(|rc| rc.override_switch_active) {
                (
                    ControlAuthority::DirectCrsfOverride,
                    CompanionMode::HoldPosition,
                    Some(rc),
                    false,
                )
            } else {
                let heartbeat_fresh = matches!(
                    self.last_companion_heartbeat_us,
                    Some(hb_us) if is_fresh(now_us, hb_us, COMPANION_TIMEOUT_US)
                );
                match self.last_companion_cmd {
                    Some(cmd) if heartbeat_fresh && mode_is_finite(&cmd.mode) => match cmd.mode {
                        CompanionMode::TeleopVelocity { .. } => {
                            if is_fresh(now_us, cmd.timestamp_us, TELEOP_DEADMAN_US) {
                                (ControlAuthority::CompanionTeleop, cmd.mode, None, false)
                            } else {
                                (
                                    ControlAuthority::CompanionTeleop,
                                    ZERO_TELEOP_MODE,
                                    None,
                                    true,
                                )
                            }
                        }
                        other if is_fresh(now_us, cmd.timestamp_us, COMPANION_TIMEOUT_US) => {
                            (ControlAuthority::CompanionAutonomous, other, None, false)
                        }
                        _ => (
                            ControlAuthority::McuFailsafe,
                            CompanionMode::HoldPosition,
                            None,
                            false,
                        ),
                    },
                    _ => (
                        ControlAuthority::McuFailsafe,
                        CompanionMode::HoldPosition,
                        None,
                        false,
                    ),
                }
            };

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

        if deadman_active && !self.teleop_deadman_active {
            self.transitions.teleop_deadman_activations = self
                .transitions
                .teleop_deadman_activations
                .saturating_add(1);
        }
        self.teleop_deadman_active = deadman_active;

        if matches!(mode, CompanionMode::Disarmed) {
            self.armed = false;
            self.seen_clean_disarm = false;
        }

        MuxOutput {
            authority,
            mode,
            crsf: crsf_out,
            armed: self.armed,
            teleop_deadman_active: deadman_active,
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
        let teleop_cmd = CompanionCommand {
            seq: 1,
            timestamp_us: 1_000_000,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 1.5,
                vy_m_s: -0.5,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.3,
            },
        };
        mux.update_companion_command(1_000_000, teleop_cmd);
        mux.update_crsf(rc_frame(1_000_000, 99, false, true, 0.0));

        // 149_999 us and 150_000 us remain in DirectCrsfOverride, preempting CompanionTeleop
        for &now_us in &[1_149_999u64, 1_150_000u64] {
            let out = mux.step(now_us);
            assert_eq!(out.authority, ControlAuthority::DirectCrsfOverride);
            assert_eq!(out.mode, CompanionMode::HoldPosition);
            assert!(out.crsf.is_some());
        }

        // At 150_001 us, CRSF override expires and falls through to fresh CompanionTeleop
        let out_expired = mux.step(1_150_001);
        assert_eq!(out_expired.authority, ControlAuthority::CompanionTeleop);
        assert_eq!(out_expired.mode, teleop_cmd.mode);
        assert_eq!(out_expired.crsf, None);

        // Zero link quality never activates DirectCrsfOverride even at 0 us age
        mux.update_crsf(rc_frame(1_150_001, 0, false, true, 0.0));
        let out_zero_lq = mux.step(1_150_001);
        assert_eq!(out_zero_lq.authority, ControlAuthority::CompanionTeleop);
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn companion_200ms_heartbeat_failsafe_and_300ms_teleop_deadman_boundaries() {
        let mut mux = CommandMux::new();
        let live_teleop = CompanionMode::TeleopVelocity {
            vx_m_s: 2.2,
            vy_m_s: -0.8,
            vz_m_s: 0.1,
            yaw_rate_rad_s: -0.4,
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
            assert_eq!(out.authority, ControlAuthority::CompanionTeleop);
            assert_eq!(out.mode, live_teleop);
            assert!(!out.teleop_deadman_active);
        }
        assert_eq!(mux.transitions().teleop_deadman_activations, 0);

        // At 300_001 us command age (heartbeat age 50_001 us <= 200_000 us):
        // remains in CompanionTeleop with clamped zero velocity.
        let out_deadman = mux.step(1_300_001);
        assert_eq!(out_deadman.authority, ControlAuthority::CompanionTeleop);
        assert_eq!(out_deadman.mode, ZERO_TELEOP_MODE);
        assert!(out_deadman.teleop_deadman_active);
        assert_eq!(mux.transitions().teleop_deadman_activations, 1);

        // Companion heartbeat at 1_250_000 remains fresh at +199_999 and +200_000 us (1_449_999 / 1_450_000)
        for &now_us in &[1_449_999u64, 1_450_000u64] {
            let out = mux.step(now_us);
            assert_eq!(out.authority, ControlAuthority::CompanionTeleop);
            assert_eq!(out.mode, ZERO_TELEOP_MODE);
            assert!(out.teleop_deadman_active);
        }

        // At +200_001 us companion heartbeat age (1_450_001), transitions to McuFailsafe (HoldPosition)
        let out_failsafe = mux.step(1_450_001);
        assert_eq!(out_failsafe.authority, ControlAuthority::McuFailsafe);
        assert_eq!(out_failsafe.mode, CompanionMode::HoldPosition);
        assert!(!out_failsafe.teleop_deadman_active);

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
            mux.step(2_199_999).authority,
            ControlAuthority::CompanionAutonomous
        );
        assert_eq!(
            mux.step(2_200_000).authority,
            ControlAuthority::CompanionAutonomous
        );
        let auto_stale = mux.step(2_200_001);
        assert_eq!(auto_stale.authority, ControlAuthority::McuFailsafe);
        assert_eq!(auto_stale.mode, CompanionMode::HoldPosition);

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
            mux.step(3_000_000).authority,
            ControlAuthority::CompanionAutonomous
        );
        assert_eq!(mux.step(3_200_001).authority, ControlAuthority::McuFailsafe);
        mux.note_companion_heartbeat(u64::MAX);
        assert_eq!(mux.step(3_200_100).authority, ControlAuthority::McuFailsafe);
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
            disarmed_mode_out.authority,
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
            disarmed_out.authority,
            ControlAuthority::CompanionAutonomous
        );
        assert_eq!(disarmed_out.mode, CompanionMode::Disarmed);
        assert!(!disarmed_out.armed);
        assert!(!mux.is_armed());
        assert!(!mux.seen_clean_disarm());

        // 3. Pilot holds RC arm switch HIGH across continuous healthy RC frames through 202_000 us
        for &t_us in &[50_000u64, 100_000, 150_000, 200_000, 202_000] {
            mux.update_crsf(rc_frame(t_us, 99, true, false, 0.0));
            let out = mux.step(t_us);
            assert_eq!(out.authority, ControlAuthority::CompanionAutonomous);
            assert!(!out.armed, "must remain disarmed at {t_us} us");
        }

        // 4. At 202_001 us, companion heartbeat expires into McuFailsafe / HoldPosition:
        // output MUST stay disarmed rather than silently re-arming from the held RC switch!
        mux.update_crsf(rc_frame(202_001, 99, true, false, 0.0));
        let failsafe_out = mux.step(202_001);
        assert_eq!(failsafe_out.authority, ControlAuthority::McuFailsafe);
        assert_eq!(failsafe_out.mode, CompanionMode::HoldPosition);
        assert!(!failsafe_out.armed);

        // Even flipping override ON while still holding arm switch HIGH stays disarmed
        mux.update_crsf(rc_frame(210_000, 99, true, true, 0.0));
        let ovr_still_disarmed = mux.step(210_000);
        assert_eq!(
            ovr_still_disarmed.authority,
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
        assert_eq!(p1_protected.authority, ControlAuthority::DirectCrsfOverride);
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
            now_us += ((next_u64() % 90_000) + 5_000) as u64;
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
                    let cmd_age_back = ((draw >> 16) % 360_000) as u64;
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
                    let mode = if ((draw >> 20) & 1) == 0 {
                        CompanionMode::AutonomousVelocity {
                            vx_m_s: 2.0,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        }
                    } else {
                        CompanionMode::Disarmed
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
            let (exp_auth, exp_mode, exp_crsf, exp_deadman) =
                if let Some(rc) = crsf_ok.filter(|rc| rc.override_switch_active) {
                    (
                        ControlAuthority::DirectCrsfOverride,
                        CompanionMode::HoldPosition,
                        Some(rc),
                        false,
                    )
                } else if matches!(ref_hb_us, Some(hb) if now_us - hb <= 200_000) {
                    match ref_cmd {
                        Some(cmd) => match cmd.mode {
                            CompanionMode::TeleopVelocity { .. } => {
                                if now_us - cmd.timestamp_us <= 300_000 {
                                    (ControlAuthority::CompanionTeleop, cmd.mode, None, false)
                                } else {
                                    (
                                        ControlAuthority::CompanionTeleop,
                                        ZERO_TELEOP_MODE,
                                        None,
                                        true,
                                    )
                                }
                            }
                            other if now_us - cmd.timestamp_us <= 200_000 => {
                                (ControlAuthority::CompanionAutonomous, other, None, false)
                            }
                            _ => (
                                ControlAuthority::McuFailsafe,
                                CompanionMode::HoldPosition,
                                None,
                                false,
                            ),
                        },
                        None => (
                            ControlAuthority::McuFailsafe,
                            CompanionMode::HoldPosition,
                            None,
                            false,
                        ),
                    }
                } else {
                    (
                        ControlAuthority::McuFailsafe,
                        CompanionMode::HoldPosition,
                        None,
                        false,
                    )
                };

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

            if matches!(exp_mode, CompanionMode::Disarmed) {
                ref_armed = false;
                ref_seen_clean_disarm = false;
            }

            let expected = MuxOutput {
                authority: exp_auth,
                mode: exp_mode,
                crsf: exp_crsf,
                armed: ref_armed,
                teleop_deadman_active: exp_deadman,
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
        //    in both CommandMux (incrementing to_mcu_failsafe) and stateless arbitrate_authority.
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
                    assert_eq!(
                        arbitrate_authority(100_000, None, Some(&bad_cmd)),
                        (ControlAuthority::McuFailsafe, CompanionMode::HoldPosition)
                    );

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
                    assert_eq!(nominal.authority, ControlAuthority::CompanionAutonomous);
                    let nom_env = nominal.safe_envelope();
                    assert!(nom_env.armed);
                    assert_eq!(nom_env.vx_m_s, 2.0);
                    assert_eq!(nom_env.rc_throttle_norm, 0.0);

                    let before_fs = mux.transitions().to_mcu_failsafe;
                    mux.update_companion_command(100_000, bad_cmd);
                    let out = mux.step(100_000);
                    assert_eq!(out.authority, ControlAuthority::McuFailsafe);
                    assert_eq!(out.mode, CompanionMode::HoldPosition);
                    assert_eq!(mux.transitions().to_mcu_failsafe, before_fs + 1);
                    let env = out.safe_envelope();
                    assert!(env.is_all_finite());
                    assert!(env.is_zero_motion());

                    // Even past 300 ms teleop deadman with fresh heartbeats, non-finite command
                    // stays in McuFailsafe rather than re-entering CompanionTeleop.
                    mux.note_companion_heartbeat(250_000);
                    mux.note_companion_heartbeat(410_000);
                    let out_later = mux.step(410_000);
                    assert_eq!(out_later.authority, ControlAuthority::McuFailsafe);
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
                assert_eq!(armed_ovr.authority, ControlAuthority::DirectCrsfOverride);
                let armed_env = armed_ovr.safe_envelope();
                assert!(armed_env.armed);
                assert_eq!(armed_env.rc_roll_norm, 0.25);
                assert_eq!(armed_env.vx_m_s, 0.0);

                let mut bad_rc = rc_frame(30_000, 99, true, true, 0.5);
                match axis {
                    0 => bad_rc.roll_norm = bad,
                    1 => bad_rc.pitch_norm = bad,
                    2 => bad_rc.yaw_norm = bad,
                    _ => bad_rc.throttle_norm = bad,
                }
                assert!(!bad_rc.has_finite_axes());
                assert_eq!(
                    arbitrate_authority(30_000, Some(&bad_rc), None),
                    (ControlAuthority::McuFailsafe, CompanionMode::HoldPosition)
                );

                mux.update_crsf(bad_rc);
                let out_bad_rc = mux.step(30_000);
                assert!(!out_bad_rc.armed);
                assert!(!mux.seen_clean_disarm());
                assert_eq!(out_bad_rc.authority, ControlAuthority::McuFailsafe);
                let bad_env = out_bad_rc.safe_envelope();
                assert!(!bad_env.armed);
                assert!(bad_env.is_all_finite());
                assert!(bad_env.is_zero_motion());
            }
        }

        // 3. Disarmed states across all authorities strictly emit zero motion in SafeEnvelope.
        let mut mux = CommandMux::new();
        // Hot-switch DirectCrsfOverride (disarmed) with stick deflection
        mux.update_crsf(rc_frame(10_000, 99, true, true, 0.8));
        let disarmed_ovr = mux.step(10_000);
        assert_eq!(disarmed_ovr.authority, ControlAuthority::DirectCrsfOverride);
        assert!(!disarmed_ovr.armed);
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
        assert_eq!(disarmed_teleop.authority, ControlAuthority::CompanionTeleop);
        assert!(!disarmed_teleop.armed);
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
            mux.borrow_mut().step(10_000).authority,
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
                    if out.authority == ControlAuthority::DirectCrsfOverride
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
            assert!(!env_a.armed);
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
            assert!(env.armed);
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
            assert!(!env_a.armed);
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
            assert!(env.armed);
            let mix = mix_safe_envelope(VehicleDomain::SurfaceBoat, &env, BodyFeedback::default());
            assert!(mix.armed);
            assert!(mix.actuators[0].abs() <= IDLE_THROTTLE_MAX_NORM + 1.0e-6);
            assert!(mix.actuators[1].abs() <= IDLE_THROTTLE_MAX_NORM + 1.0e-6);
            boat_mux.reset();
            assert_eq!(boat_mux.domain(), VehicleDomain::SurfaceBoat);
            assert!(!boat_mux.is_armed());
        }
    }
}
