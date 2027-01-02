// SPDX-License-Identifier: Apache-2.0 OR MIT

//! RNS-free vehicle-side `#128` + `#168` `bblink <-> bbnav` `0600` Unix stream IPC client,
//! mutual `Ed25519` handshake, and safety-path teleop/posture arbiter for Indoor Rover and
//! 13-DoF PhoneBot Biped (`openspec/specs/bblink-ipc/spec.md`, `openspec/specs/policy-runner/spec.md`).
//!
//! `bbnav` deliberately carries zero dependency on `crates/bblink` or any Reticulum library.

use std::fmt;
use std::path::Path;
use std::time::{Duration, Instant};

use bbcore::{COMPANION_TIMEOUT_US, TELEOP_DEADMAN_US};
use bbpolicy::{CommandedTwist, PolicyConfig, PolicyRunner, QUAT_NORM_MIN_SQ};
use bbwire::{CompanionMode, ControlAuthority, ParamLoadStatus, VehicleDomain};
use ed25519_dalek::{Signature, Signer, SigningKey, Verifier, VerifyingKey};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::UnixStream;
use tokio::sync::watch;
use tokio::task::JoinHandle;
use tokio::time::MissedTickBehavior;

use crate::mavlink::{
    AttitudeObservation, EdgeIngress, EdgeStateInput, GroundContact, LinkTier,
    MAV_COMP_ID_AUTOPILOT1, MainloopLoad, MavlinkEdgeAdapter, encode_frame,
};
use crate::policy::{POLICY_PERIOD_US, PolicySupervisor, PolicyTickOutcome, StampedTwist};
use crate::trunk::{
    ARM_INTENT_MAX_COMPANION_AGE_US, CompanionTrunkHandle, LinkHealthState, TrunkCommandHandle,
    TrunkConfig, TrunkStateObservation,
};

const IPC_VERSION: u8 = 1;
const IPC_HEADER_LEN: usize = 6;
const IPC_MAX_PAYLOAD_LEN: usize = 281;
const IPC_HANDSHAKE_TIMEOUT_MS: u64 = 2_000;
const MAX_SUPERVISORY_TTL_US: u64 = 2_000_000;

const CH_UXS: u8 = 0x00;
const CH_CONTROL: u8 = 0xFF;
const FLAG_NONE: u8 = 0x00;

const CTRL_HELLO: u8 = 0x01;
const CTRL_CHALLENGE: u8 = 0x02;
const CTRL_AUTH: u8 = 0x03;
const CTRL_READY: u8 = 0x04;
const CTRL_LINK_STATE: u8 = 0x05;
const CTRL_CMD_REJECT: u8 = 0x06;

const UXS_TELEMETRY: u8 = 0x01;
const UXS_TELEOP_VELOCITY: u8 = 0x02;
const UXS_SUPERVISORY_CMD: u8 = 0x03;

const VEL_FRAME_LOCAL_NED: u8 = 1;
const VEL_FRAME_BODY_NED: u8 = 8;

const HANDSHAKE_SRV_DOMAIN: &[u8] = b"bblink-ipc-v1-srv";
const HANDSHAKE_CLI_DOMAIN: &[u8] = b"bblink-ipc-v1-cli";

const ZERO_DEST_HASH: [u8; 16] = [0u8; 16];

const ZERO_ROVER_VEL: CompanionMode = CompanionMode::TeleopVelocity {
    vx_m_s: 0.0,
    vy_m_s: 0.0,
    vz_m_s: 0.0,
    yaw_rate_rad_s: 0.0,
};

/// Returns the shared host `CLOCK_MONOTONIC` timestamp in microseconds without `unsafe`.
/// Matches `bblink::daemon::host_monotonic_us` across separate local processes on the same host.
#[must_use]
pub fn host_monotonic_us() -> u64 {
    #[cfg(unix)]
    {
        let ts = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
        let secs = u64::try_from(ts.tv_sec).unwrap_or(0);
        let nanos = u64::try_from(ts.tv_nsec).unwrap_or(0);
        secs.saturating_mul(1_000_000).saturating_add(nanos / 1_000)
    }
    #[cfg(not(unix))]
    {
        static FALLBACK_ORIGIN: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
        let origin = FALLBACK_ORIGIN.get_or_init(Instant::now);
        u64::try_from(origin.elapsed().as_micros()).unwrap_or(u64::MAX)
    }
}

/// `CmdReject` reason codes (`1..=6`, matching `openspec/specs/bblink-ipc/spec.md`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum BblinkRejectReason {
    SlotFull = 1,
    PendingStop = 2,
    InvalidFields = 3,
    ExpiredOrFuture = 4,
    VelocityUnavailableTier = 5,
    UnmappedSysid = 6,
}

/// Outbound `0x06 CmdReject` emitted from `bbnav` to vehicle `bblink`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BblinkCmdReject {
    pub sysid: u8,
    pub rejected_type: u8,
    pub rejected_cmd: u8,
    pub reason: BblinkRejectReason,
}

/// Inbound `0x02 TeleopVelocity` received from vehicle `bblink`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BblinkVelocityCmd {
    pub sysid: u8,
    pub created_mono_us: u64,
    pub deadline_mono_us: u64,
    pub frame: u8,
    pub vx_m_s: f32,
    pub vy_m_s: f32,
    pub vz_m_s: f32,
    pub yaw_rate_rad_s: f32,
}

/// Inbound `0x03 SupervisoryCmd` received from vehicle `bblink`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BblinkSupervisoryCmd {
    pub sysid: u8,
    pub created_mono_us: u64,
    pub deadline_mono_us: u64,
    pub raw_cmd: u8,
    pub param: f32,
}

/// Active legged posture state managed by [`BblinkTeleopArbiter`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeggedTeleopPosture {
    CrouchSafe,
    Disarmed,
    Stand,
    Walk,
}

/// Redacted wrapper around the client `Ed25519` signing key.
#[derive(Clone)]
pub struct BblinkClientKey(SigningKey);

impl BblinkClientKey {
    #[must_use]
    pub fn from_bytes(seed: &[u8; 32]) -> Self {
        Self(SigningKey::from_bytes(seed))
    }

    #[must_use]
    pub fn verifying_key_bytes(&self) -> [u8; 32] {
        self.0.verifying_key().to_bytes()
    }
}

impl fmt::Debug for BblinkClientKey {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("BblinkClientKey(<redacted>)")
    }
}

/// Parses a 64-hex-character `Ed25519` public key string.
pub fn parse_pubkey_hex(hex: &str) -> Result<[u8; 32], String> {
    let trimmed = hex.trim();
    if trimmed.len() != 64 {
        return Err(format!(
            "--bblink-server-pubkey must be 64 hex characters (got {})",
            trimmed.len()
        ));
    }
    let mut out = [0u8; 32];
    let bytes = trimmed.as_bytes();
    for i in 0..32 {
        let hi = hex_nibble(bytes[2 * i]).ok_or_else(|| {
            format!(
                "invalid hex character in --bblink-server-pubkey at {}",
                2 * i
            )
        })?;
        let lo = hex_nibble(bytes[2 * i + 1]).ok_or_else(|| {
            format!(
                "invalid hex character in --bblink-server-pubkey at {}",
                2 * i + 1
            )
        })?;
        out[i] = (hi << 4) | lo;
    }
    Ok(out)
}

const fn hex_nibble(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

/// Loads a `0600` 32-byte raw `Ed25519` private key seed file, rejecting any other length or
/// group/other Unix permission bits.
pub fn load_0600_client_key(path: &Path) -> Result<BblinkClientKey, String> {
    let meta = std::fs::metadata(path)
        .map_err(|e| format!("--bblink-client-key '{}' error: {e}", path.display()))?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mode = meta.permissions().mode() & 0o777;
        if (mode & 0o077) != 0 {
            return Err(format!(
                "--bblink-client-key '{}' has insecure mode {mode:#o}; expected 0600",
                path.display()
            ));
        }
    }
    let bytes = std::fs::read(path)
        .map_err(|e| format!("--bblink-client-key '{}' read error: {e}", path.display()))?;
    let seed: [u8; 32] = bytes.try_into().map_err(|v: Vec<u8>| {
        format!(
            "--bblink-client-key '{}' has {} bytes; expected 32",
            path.display(),
            v.len()
        )
    })?;
    Ok(BblinkClientKey::from_bytes(&seed))
}

#[derive(Debug, Clone, Copy)]
struct ActiveRoverVel {
    /// Absolute trunk-domain monotonic deadline computed ONCE at socket receipt from the paired
    /// `(rx_v_us, rx_trunk_us)` reading.
    deadline_trunk_us: u64,
    /// Origin timestamp in trunk monotonic microseconds (`deadline_trunk_us.saturating_sub(300ms)`).
    source_trunk_us: u64,
    mode: CompanionMode,
}

#[derive(Debug, Clone, Copy)]
struct ActiveBipedTwist {
    /// Absolute trunk-domain monotonic deadline computed ONCE at socket receipt.
    deadline_trunk_us: u64,
    source_trunk_us: u64,
    twist: CommandedTwist,
}

/// Deterministic safety-path arbiter mediating vehicle `bblink` IPC frames (`LinkState`,
/// `TeleopVelocity`, `SupervisoryCmd`) and `bbnav` (`TrunkCommandHandle`, optional
/// `PolicySupervisor`, and `MavlinkEdgeAdapter` `0xB1` telemetry).
pub struct BblinkTeleopArbiter {
    sysid: u8,
    cmd: TrunkCommandHandle,
    policy: Option<PolicySupervisor>,
    observed_boot_epoch: u64,
    link_tier: Option<LinkTier>,
    mavlink: MavlinkEdgeAdapter,
    has_command_since_boot: bool,
    teleop_deadman_clamped: bool,
    legged_posture: LeggedTeleopPosture,
    active_twist: Option<ActiveBipedTwist>,
    /// Single expiring slot for nonzero Rover velocity (never duplicated in `staged_rigid_mode`).
    active_rover_vel: Option<ActiveRoverVel>,
    /// Non-expiring rigid supervisory/zeroed clamp mode (`HoldPosition`, `Disarmed`, or explicit
    /// `ZERO_ROVER_VEL`). Never holds nonzero `TeleopVelocity`.
    staged_rigid_mode: Option<CompanionMode>,
    /// Trunk receipt timestamp of the most recent superseding stop (`Disarm`/`Hold`/`CrouchSafe`)
    /// or `LinkState::Unavailable` invalidation; older buffered motion frames cannot overwrite it.
    motion_fence_trunk_us: u64,
    /// Active arbiter-level `Disarm` hold (`R1-A`): `(boot_session_epoch, started_trunk_us)`.
    /// While held, only `CompanionMode::Disarmed` is staged and intervening commands are refused
    /// with `PendingStop` until same-boot ordinary `McuTelemetry` confirms `armed == false` at or
    /// after `started_trunk_us + ARM_INTENT_MAX_COMPANION_AGE_US` or the MCU reboots.
    disarm_hold: Option<(u64, u64)>,
    /// Qualifying same-boot `McuTelemetry` receipt timestamp `(boot_session_epoch, release_us)`
    /// that released the latest `Disarm` hold. Any non-`Disarm` command whose local UDS read
    /// (`rx_trunk_us`) or conservatively mapped RF receipt (`rf_rx_trunk_us`) is `<= release_us`
    /// was received during the hold and is refused with `PendingStop`, even after a tick or
    /// link-state update has already ended `disarm_hold`. Cleared on MCU boot change.
    disarm_release_fence_trunk_us: Option<(u64, u64)>,
    /// Pre-EKF bench builds have no valid attitude observation (`AttitudeObservation::Unavailable`);
    /// set `true` when attitude fusion is active.
    attitude_valid: bool,
    /// When `true` (`--dxl-serial` single-process `U2D2` `Biped` mode), `>= 300 ms` `Walk`
    /// velocity silence or `LinkState::Unavailable`/disconnect transitions immediately to
    /// `CrouchSafe` (`BellyFlopPerch`) so the active `U2D2` runner executes `700 ms`
    /// `P1_CROUCH_SAFE` -> `Torque Enable = 0`, while preserving `Stand` without a `Walk` stream
    /// and non-`U2D2` `#168` behavior.
    u2d2_deadman_crouch: bool,
    walk_deadline_trunk_us: Option<u64>,
}

impl BblinkTeleopArbiter {
    /// Creates a new passive arbiter (`tx_cmds == 0` until `LinkState` and current-boot `Loaded`
    /// telemetry confirm the vehicle domain and a valid command arrives).
    pub fn new(
        sysid: u8,
        cmd: TrunkCommandHandle,
        policy: Option<PolicySupervisor>,
    ) -> Result<Self, String> {
        let observed_boot_epoch = cmd.observe_state().boot_session_epoch;
        let mavlink = MavlinkEdgeAdapter::new(
            sysid,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::MeshHighRate,
            EdgeIngress::LoopbackTrusted,
        )
        .map_err(|e| format!("mavlink adapter init error: {e:?}"))?;
        Ok(Self {
            sysid,
            cmd,
            policy,
            observed_boot_epoch,
            link_tier: None,
            mavlink,
            has_command_since_boot: false,
            teleop_deadman_clamped: false,
            legged_posture: LeggedTeleopPosture::CrouchSafe,
            active_twist: None,
            active_rover_vel: None,
            staged_rigid_mode: None,
            motion_fence_trunk_us: 0,
            disarm_hold: None,
            disarm_release_fence_trunk_us: None,
            attitude_valid: false,
            u2d2_deadman_crouch: false,
            walk_deadline_trunk_us: None,
        })
    }

    /// Enables or disables `U2D2` `Biped` `>= 300 ms` `Walk` silence and `LinkState::Unavailable`
    /// crouch-on-deadman behavior (off by default to preserve non-`U2D2` `#168` parity).
    pub fn set_u2d2_deadman_crouch(&mut self, enabled: bool) {
        self.u2d2_deadman_crouch = enabled;
        if let Some(policy) = &mut self.policy {
            policy.set_enforce_zero_twist_deadline(enabled);
        }
    }

    fn u2d2_walk_deadline_us(&self) -> Option<u64> {
        self.active_twist
            .map(|at| at.deadline_trunk_us)
            .or(self.walk_deadline_trunk_us)
    }

    /// Checks whether `U2D2` `Walk` has expired (`>= 300 ms` silence or link not `MeshHighRate`)
    /// at `now_us` BEFORE replacing input or staging policy targets. Transitions immediately to
    /// `CrouchSafe` (`BellyFlopPerch`) and returns `true` when expired.
    fn expire_u2d2_walk_if_due(&mut self, obs: &TrunkStateObservation, now_us: u64) -> bool {
        if !self.u2d2_deadman_crouch || self.legged_posture != LeggedTeleopPosture::Walk {
            return false;
        }
        let link_down = self.link_tier != Some(LinkTier::MeshHighRate);
        let expired = self.u2d2_walk_deadline_us().is_some_and(|dl| now_us >= dl);
        if !(link_down || expired) {
            return false;
        }
        self.active_twist = None;
        self.walk_deadline_trunk_us = None;
        self.teleop_deadman_clamped = true;
        if let Some(policy) = &mut self.policy {
            policy.reset_runner();
        }
        self.legged_posture = LeggedTeleopPosture::CrouchSafe;
        let _ = self.cmd.set_command_mode_for_boot(
            obs.boot_session_epoch,
            now_us,
            CompanionMode::BellyFlopPerch,
        );
        true
    }

    #[must_use]
    pub const fn is_disarm_held(&self) -> bool {
        self.disarm_hold.is_some()
    }

    #[must_use]
    pub const fn legged_posture(&self) -> LeggedTeleopPosture {
        self.legged_posture
    }

    #[must_use]
    pub const fn has_active_twist(&self) -> bool {
        self.active_twist.is_some()
    }

    #[must_use]
    pub const fn has_active_rover_vel(&self) -> bool {
        self.active_rover_vel.is_some()
    }

    #[must_use]
    pub const fn link_tier(&self) -> Option<LinkTier> {
        self.link_tier
    }

    #[must_use]
    pub const fn teleop_deadman_clamped(&self) -> bool {
        self.teleop_deadman_clamped
    }

    pub fn set_attitude_valid(&mut self, valid: bool) {
        self.attitude_valid = valid;
    }

    /// Resets local arbiter state and policy history on MCU boot epoch change or IPC disconnect.
    /// Per `R1-A`, a same-boot IPC disconnect while an active `Disarm` hold is in progress leaves
    /// `CompanionMode::Disarmed` staged (still cancelling any pending `Arm`); an MCU reboot or
    /// disconnect outside a `Disarm` hold clears trunk staging immediately.
    pub fn on_disconnect_or_reboot(&mut self) {
        let obs = self.cmd.observe_state();
        let cur_boot = obs.boot_session_epoch;
        let preserve_disarm = self
            .disarm_hold
            .is_some_and(|(hold_boot, _)| hold_boot == cur_boot);
        let u2d2_active_disconnect_crouch = self.u2d2_deadman_crouch
            && !preserve_disarm
            && cur_boot == self.observed_boot_epoch
            && matches!(
                self.legged_posture,
                LeggedTeleopPosture::Stand | LeggedTeleopPosture::Walk
            );
        if let Some(policy) = &mut self.policy {
            policy.reset_runner();
        }
        self.teleop_deadman_clamped = false;
        self.active_twist = None;
        self.walk_deadline_trunk_us = None;
        self.active_rover_vel = None;
        self.motion_fence_trunk_us = 0;
        if preserve_disarm {
            self.cmd.set_walk_liveness_deadline(cur_boot, None);
            self.cmd.cancel_pending_arm();
            self.has_command_since_boot = true;
            self.legged_posture = LeggedTeleopPosture::Disarmed;
            self.staged_rigid_mode = Some(CompanionMode::Disarmed);
        } else if u2d2_active_disconnect_crouch {
            let trunk_now = self.cmd.now_companion_us();
            self.disarm_hold = None;
            self.has_command_since_boot = true;
            self.legged_posture = LeggedTeleopPosture::CrouchSafe;
            self.staged_rigid_mode = None;
            let _ = self.cmd.set_command_mode_for_boot(
                cur_boot,
                trunk_now,
                CompanionMode::BellyFlopPerch,
            );
        } else {
            self.disarm_hold = None;
            self.cmd.set_walk_liveness_deadline(cur_boot, None);
            self.cmd.clear_command_mode();
            self.has_command_since_boot = false;
            self.legged_posture = LeggedTeleopPosture::CrouchSafe;
            self.staged_rigid_mode = None;
        }
    }

    fn maybe_release_disarm_hold(&mut self, obs: &TrunkStateObservation) {
        let Some((hold_boot_epoch, started_trunk_us)) = self.disarm_hold else {
            return;
        };
        if obs.boot_session_epoch != hold_boot_epoch {
            self.disarm_hold = None;
            self.disarm_release_fence_trunk_us = None;
            return;
        }
        let min_release_us = started_trunk_us.saturating_add(ARM_INTENT_MAX_COMPANION_AGE_US);
        if let Some((telem, telem_rx_us)) = obs.telemetry
            && !telem.armed
            && telem_rx_us >= min_release_us
        {
            self.disarm_hold = None;
            self.disarm_release_fence_trunk_us = Some((hold_boot_epoch, telem_rx_us));
        }
    }

    fn is_blocked_by_disarm_hold(
        &self,
        boot_epoch: u64,
        rx_trunk_us: u64,
        rf_rx_trunk_us: u64,
    ) -> bool {
        if self.disarm_hold.is_some() {
            return true;
        }
        self.disarm_release_fence_trunk_us
            .is_some_and(|(fence_boot, release_us)| {
                fence_boot == boot_epoch
                    && (rx_trunk_us <= release_us || rf_rx_trunk_us <= release_us)
            })
    }

    fn sync_boot(&mut self) -> (TrunkStateObservation, Option<VehicleDomain>) {
        let obs = self.cmd.observe_state();
        if obs.boot_session_epoch != self.observed_boot_epoch {
            self.observed_boot_epoch = obs.boot_session_epoch;
            self.disarm_hold = None;
            self.disarm_release_fence_trunk_us = None;
            self.on_disconnect_or_reboot();
        }
        let loaded_domain = match obs.telemetry {
            Some((telem, _)) if telem.param_status == ParamLoadStatus::Loaded => telem.domain,
            _ => None,
        };
        if let Some(domain) = loaded_domain {
            self.mavlink.set_domain(domain);
        }
        (obs, loaded_domain)
    }

    /// Returns a fresh, valid attitude quaternion iff `self.attitude_valid` is true and the
    /// trunk's newest `McuTelemetry` sample arrived within `COMPANION_TIMEOUT_US` (`200 ms`) of
    /// `rx_trunk_us`. Gates BOTH Biped `LOCAL_NED` and Rover `BODY_NED` yaw rotation.
    fn fresh_valid_attitude_quat(
        &self,
        obs: &TrunkStateObservation,
        rx_trunk_us: u64,
    ) -> Option<[f32; 4]> {
        if !self.attitude_valid {
            return None;
        }
        let (telem, telem_rx_us) = obs.telemetry?;
        let age_us = rx_trunk_us.checked_sub(telem_rx_us)?;
        if age_us > COMPANION_TIMEOUT_US {
            return None;
        }
        Some(telem.quat_wxyz)
    }

    /// Processes an inbound `17 B` `0x05 LinkState` frame from vehicle `bblink`
    /// (`dest_hash != [0; 16]`, `raw_tier` in `{2=MeshHighRate, 0xFF=Unavailable}`).
    /// Returns `false` on structural violation (`dest_hash == [0; 16]` or unknown/retired tier
    /// such as `3`), signaling the caller to close the IPC stream.
    ///
    /// On `0xFF Unavailable`, immediately invalidates any active velocity/twist, replaces active
    /// Rover motion with explicit `ZERO_ROVER_VEL`, and stages zero onto the trunk so link loss
    /// and recovery never refresh stale velocity.
    pub fn handle_link_state(&mut self, dest_hash: [u8; 16], raw_tier: u8) -> bool {
        if dest_hash == ZERO_DEST_HASH {
            return false;
        }
        let new_tier = match raw_tier {
            2 => Some(LinkTier::MeshHighRate),
            0xFF => None,
            _ => return false,
        };
        self.link_tier = new_tier;
        if new_tier != Some(LinkTier::MeshHighRate) {
            let trunk_now = self.cmd.now_companion_us();
            self.motion_fence_trunk_us = self.motion_fence_trunk_us.max(trunk_now);
            let (obs, loaded_domain) = self.sync_boot();
            self.maybe_release_disarm_hold(&obs);
            let had_twist = self.active_twist.take().is_some();
            let had_rover_vel = self.active_rover_vel.take().is_some();
            if had_twist || had_rover_vel {
                self.teleop_deadman_clamped = true;
            }
            if self.disarm_hold.is_none() {
                if had_rover_vel {
                    self.staged_rigid_mode = Some(ZERO_ROVER_VEL);
                    let _ = self.cmd.set_command_mode_for_boot(
                        obs.boot_session_epoch,
                        trunk_now,
                        ZERO_ROVER_VEL,
                    );
                } else if loaded_domain
                    .is_some_and(|d| matches!(d, VehicleDomain::Biped | VehicleDomain::Quadruped))
                    && matches!(
                        self.legged_posture,
                        LeggedTeleopPosture::Stand | LeggedTeleopPosture::Walk
                    )
                {
                    if self.u2d2_deadman_crouch {
                        self.walk_deadline_trunk_us = None;
                        self.teleop_deadman_clamped = true;
                        if let Some(policy) = &mut self.policy {
                            policy.reset_runner();
                        }
                        self.legged_posture = LeggedTeleopPosture::CrouchSafe;
                        let _ = self.cmd.set_command_mode_for_boot(
                            obs.boot_session_epoch,
                            trunk_now,
                            CompanionMode::BellyFlopPerch,
                        );
                    } else {
                        // R2-A: Biped link loss clears staging without cancelling a pending Arm so any
                        // blocked Walk/Stand target frame aborts immediately.
                        self.cmd.clear_staged_command_preserving_arm();
                    }
                }
            }
        }
        true
    }

    /// Convenience wrapper pairing `rx_v_us` with `self.cmd.now_companion_us()` at call time.
    pub fn handle_teleop_velocity(
        &mut self,
        msg: BblinkVelocityCmd,
        rx_v_us: u64,
    ) -> Option<BblinkCmdReject> {
        let rx_trunk_us = self.cmd.now_companion_us();
        self.handle_teleop_velocity_at(msg, rx_v_us, rx_trunk_us)
    }

    /// Processes an inbound `0x02 TeleopVelocity` stamped at socket receipt with paired vehicle
    /// monotonic `rx_v_us` and trunk monotonic `rx_trunk_us`.
    pub fn handle_teleop_velocity_at(
        &mut self,
        msg: BblinkVelocityCmd,
        rx_v_us: u64,
        rx_trunk_us: u64,
    ) -> Option<BblinkCmdReject> {
        let rej = |reason: BblinkRejectReason| {
            Some(BblinkCmdReject {
                sysid: msg.sysid,
                rejected_type: UXS_TELEOP_VELOCITY,
                rejected_cmd: 0x00,
                reason,
            })
        };
        if msg.sysid != self.sysid {
            return rej(BblinkRejectReason::UnmappedSysid);
        }
        if (msg.frame != VEL_FRAME_LOCAL_NED && msg.frame != VEL_FRAME_BODY_NED)
            || !msg.vx_m_s.is_finite()
            || !msg.vy_m_s.is_finite()
            || !msg.vz_m_s.is_finite()
            || !msg.yaw_rate_rad_s.is_finite()
        {
            return rej(BblinkRejectReason::InvalidFields);
        }
        // Validate creation <= rx_v_us, positive bounded span (1..=300 ms), and unexpired at receipt.
        let Some(span_us) = msg.deadline_mono_us.checked_sub(msg.created_mono_us) else {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        };
        if span_us == 0 || span_us > TELEOP_DEADMAN_US || msg.created_mono_us > rx_v_us {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        }
        let Some(rem_v_us) = msg.deadline_mono_us.checked_sub(rx_v_us) else {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        };
        if rem_v_us == 0 || rem_v_us > TELEOP_DEADMAN_US {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        }
        // Convert ONCE to trunk monotonic time using paired (rx_v_us, rx_trunk_us); processing
        // delay between socket receipt and arbiter consumption never extends the deadline.
        let deadline_trunk_us = rx_trunk_us.saturating_add(rem_v_us);
        let now_trunk_us = self.cmd.now_companion_us();
        if now_trunk_us >= deadline_trunk_us {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        }
        if self.link_tier != Some(LinkTier::MeshHighRate) {
            return rej(BblinkRejectReason::VelocityUnavailableTier);
        }

        let (obs, Some(domain)) = self.sync_boot() else {
            return rej(BblinkRejectReason::InvalidFields);
        };
        if obs.health.state != LinkHealthState::Healthy {
            return rej(BblinkRejectReason::InvalidFields);
        }
        // Bind command eligibility strictly to BOTH local UDS receipt AND conservatively mapped
        // vehicle RF receipt (`created_mono_us`) occurring AFTER current boot Loaded confirmation.
        let Some(confirmed_us) = obs.boot_loaded_confirmed_us else {
            return rej(BblinkRejectReason::InvalidFields);
        };
        let ipc_wait_us = rx_v_us - msg.created_mono_us;
        let Some(rf_rx_trunk_us) = rx_trunk_us.checked_sub(ipc_wait_us) else {
            return rej(BblinkRejectReason::InvalidFields);
        };
        if rx_trunk_us <= confirmed_us || rf_rx_trunk_us <= confirmed_us {
            return rej(BblinkRejectReason::InvalidFields);
        }
        self.maybe_release_disarm_hold(&obs);
        if self.is_blocked_by_disarm_hold(obs.boot_session_epoch, rx_trunk_us, rf_rx_trunk_us) {
            return rej(BblinkRejectReason::PendingStop);
        }
        if rx_trunk_us < self.motion_fence_trunk_us || rf_rx_trunk_us < self.motion_fence_trunk_us {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        }

        let is_legged = matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped);
        if is_legged {
            if self.expire_u2d2_walk_if_due(&obs, now_trunk_us) {
                return rej(BblinkRejectReason::PendingStop);
            }
            let source_trunk_us = deadline_trunk_us
                .saturating_sub(TELEOP_DEADMAN_US)
                .min(now_trunk_us);
            if self.legged_posture != LeggedTeleopPosture::Walk {
                return rej(BblinkRejectReason::PendingStop);
            }
            let twist = if msg.frame == VEL_FRAME_BODY_NED {
                CommandedTwist {
                    vx_m_s: msg.vx_m_s,
                    vy_m_s: msg.vy_m_s,
                    yaw_rate_rad_s: msg.yaw_rate_rad_s,
                }
            } else {
                let Some(quat_wxyz) = self.fresh_valid_attitude_quat(&obs, rx_trunk_us) else {
                    return rej(BblinkRejectReason::InvalidFields);
                };
                let Some((vx_body, vy_body)) =
                    local_ned_to_body_frd_xy(quat_wxyz, msg.vx_m_s, msg.vy_m_s)
                else {
                    return rej(BblinkRejectReason::InvalidFields);
                };
                CommandedTwist {
                    vx_m_s: vx_body,
                    vy_m_s: vy_body,
                    yaw_rate_rad_s: msg.yaw_rate_rad_s,
                }
            };
            self.active_twist = Some(ActiveBipedTwist {
                deadline_trunk_us,
                source_trunk_us,
                twist,
            });
            self.walk_deadline_trunk_us = None;
            if self.u2d2_deadman_crouch {
                self.cmd
                    .set_walk_liveness_deadline(obs.boot_session_epoch, Some(deadline_trunk_us));
            }
            self.teleop_deadman_clamped = false;
            self.has_command_since_boot = true;
            return None;
        }

        // Rigid domain (Rover / Quadcopter / SurfaceBoat): Decision 3A requires checked
        // subtraction so a short lifetime during the first 300 ms of trunk uptime is refused
        // instead of saturating source_trunk_us to 0 and extending MCU mux deadman lifetime.
        let Some(source_trunk_us) = deadline_trunk_us.checked_sub(TELEOP_DEADMAN_US) else {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        };
        let source_trunk_us = source_trunk_us.min(now_trunk_us);
        let (vx_ned, vy_ned) = if msg.frame == VEL_FRAME_LOCAL_NED {
            (msg.vx_m_s, msg.vy_m_s)
        } else {
            let Some(quat_wxyz) = self.fresh_valid_attitude_quat(&obs, rx_trunk_us) else {
                return rej(BblinkRejectReason::InvalidFields);
            };
            let Some(rot) = body_frd_to_local_ned_xy(quat_wxyz, msg.vx_m_s, msg.vy_m_s) else {
                return rej(BblinkRejectReason::InvalidFields);
            };
            rot
        };
        let mode = CompanionMode::TeleopVelocity {
            vx_m_s: vx_ned,
            vy_m_s: vy_ned,
            vz_m_s: msg.vz_m_s,
            yaw_rate_rad_s: msg.yaw_rate_rad_s,
        };
        if !self.cmd.set_command_mode_for_boot_before(
            obs.boot_session_epoch,
            source_trunk_us,
            deadline_trunk_us,
            mode,
        ) {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        }
        // Store nonzero velocity ONLY in the expiring slot — never in `staged_rigid_mode`.
        self.active_rover_vel = Some(ActiveRoverVel {
            deadline_trunk_us,
            source_trunk_us,
            mode,
        });
        self.staged_rigid_mode = None;
        self.teleop_deadman_clamped = false;
        self.has_command_since_boot = true;
        None
    }

    /// Convenience wrapper pairing `rx_v_us` with `self.cmd.now_companion_us()` at call time.
    pub fn handle_supervisory_cmd(
        &mut self,
        msg: BblinkSupervisoryCmd,
        rx_v_us: u64,
    ) -> Option<BblinkCmdReject> {
        let rx_trunk_us = self.cmd.now_companion_us();
        self.handle_supervisory_cmd_at(msg, rx_v_us, rx_trunk_us)
    }

    /// Processes an inbound `0x03 SupervisoryCmd` stamped at socket receipt with paired vehicle
    /// monotonic `rx_v_us` and trunk monotonic `rx_trunk_us`.
    pub fn handle_supervisory_cmd_at(
        &mut self,
        msg: BblinkSupervisoryCmd,
        rx_v_us: u64,
        rx_trunk_us: u64,
    ) -> Option<BblinkCmdReject> {
        let rej = |reason: BblinkRejectReason| {
            Some(BblinkCmdReject {
                sysid: msg.sysid,
                rejected_type: UXS_SUPERVISORY_CMD,
                rejected_cmd: msg.raw_cmd,
                reason,
            })
        };
        if msg.sysid != self.sysid {
            return rej(BblinkRejectReason::UnmappedSysid);
        }
        if !msg.param.is_finite() {
            return rej(BblinkRejectReason::InvalidFields);
        }
        // Validate creation <= rx_v_us, positive bounded span (1..=2_000 ms), and unexpired at receipt.
        let Some(span_us) = msg.deadline_mono_us.checked_sub(msg.created_mono_us) else {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        };
        if span_us == 0 || span_us > MAX_SUPERVISORY_TTL_US || msg.created_mono_us > rx_v_us {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        }
        let Some(rem_v_us) = msg.deadline_mono_us.checked_sub(rx_v_us) else {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        };
        if rem_v_us == 0 || rem_v_us > MAX_SUPERVISORY_TTL_US {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        }
        // Convert ONCE from paired receipt timestamps; processing delay never gives back TTL.
        let deadline_trunk_us = rx_trunk_us.saturating_add(rem_v_us);
        let trunk_now = self.cmd.now_companion_us();
        if trunk_now >= deadline_trunk_us {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        }
        if self.link_tier.is_none() {
            return rej(BblinkRejectReason::VelocityUnavailableTier);
        }
        let (obs, Some(domain)) = self.sync_boot() else {
            return rej(BblinkRejectReason::InvalidFields);
        };
        if obs.health.state != LinkHealthState::Healthy {
            return rej(BblinkRejectReason::InvalidFields);
        }
        let Some(confirmed_us) = obs.boot_loaded_confirmed_us else {
            return rej(BblinkRejectReason::InvalidFields);
        };
        let ipc_wait_us = rx_v_us - msg.created_mono_us;
        let Some(rf_rx_trunk_us) = rx_trunk_us.checked_sub(ipc_wait_us) else {
            return rej(BblinkRejectReason::InvalidFields);
        };
        if rx_trunk_us <= confirmed_us || rf_rx_trunk_us <= confirmed_us {
            return rej(BblinkRejectReason::InvalidFields);
        }
        self.maybe_release_disarm_hold(&obs);

        let is_legged = matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped);

        match msg.raw_cmd {
            // 1 = Arm
            1 => {
                if msg.param != 0.0 {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                if self.is_blocked_by_disarm_hold(
                    obs.boot_session_epoch,
                    rx_trunk_us,
                    rf_rx_trunk_us,
                ) {
                    return rej(BblinkRejectReason::PendingStop);
                }
                let neutral_ok = if is_legged {
                    matches!(
                        self.legged_posture,
                        LeggedTeleopPosture::CrouchSafe | LeggedTeleopPosture::Disarmed
                    )
                } else {
                    let vel_neutral = match self.active_rover_vel {
                        None => true,
                        Some(av) if trunk_now >= av.deadline_trunk_us => true,
                        Some(av) => matches!(
                            av.mode,
                            CompanionMode::TeleopVelocity {
                                vx_m_s: 0.0,
                                vy_m_s: 0.0,
                                vz_m_s: 0.0,
                                yaw_rate_rad_s: 0.0,
                            }
                        ),
                    };
                    let staged_neutral = match self.staged_rigid_mode {
                        None | Some(CompanionMode::HoldPosition | CompanionMode::Disarmed) => true,
                        Some(CompanionMode::TeleopVelocity {
                            vx_m_s,
                            vy_m_s,
                            vz_m_s,
                            yaw_rate_rad_s,
                        }) => {
                            vx_m_s == 0.0 && vy_m_s == 0.0 && vz_m_s == 0.0 && yaw_rate_rad_s == 0.0
                        }
                        _ => false,
                    };
                    vel_neutral && staged_neutral
                };
                if !neutral_ok {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                if !self
                    .cmd
                    .request_network_arm_for_boot_before(obs.boot_session_epoch, deadline_trunk_us)
                {
                    return rej(BblinkRejectReason::ExpiredOrFuture);
                }
                None
            }
            // 2 = Disarm (R1-A arbiter hold: cancels pending/blocked Arm, clears motion, stages
            // Disarmed and refuses intervening commands until same-boot McuTelemetry confirms
            // disarmed after >= ARM_INTENT_MAX_COMPANION_AGE_US or boot changes)
            2 => {
                if msg.param != 0.0 {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                self.motion_fence_trunk_us = self.motion_fence_trunk_us.max(rx_trunk_us);
                self.active_twist = None;
                self.walk_deadline_trunk_us = None;
                self.active_rover_vel = None;
                self.teleop_deadman_clamped = false;
                self.disarm_hold = Some((obs.boot_session_epoch, trunk_now));
                if let Some(policy) = &mut self.policy {
                    policy.reset_runner();
                }
                if is_legged {
                    self.legged_posture = LeggedTeleopPosture::Disarmed;
                } else {
                    self.staged_rigid_mode = Some(CompanionMode::Disarmed);
                }
                let _ = self.cmd.set_command_mode_for_boot(
                    obs.boot_session_epoch,
                    trunk_now,
                    CompanionMode::Disarmed,
                );
                self.has_command_since_boot = true;
                None
            }
            // 3 = Hold (stop; cancels pending/blocked Arm, clears motion; on legged requests crouch)
            3 => {
                if msg.param != 0.0 {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                if self.is_blocked_by_disarm_hold(
                    obs.boot_session_epoch,
                    rx_trunk_us,
                    rf_rx_trunk_us,
                ) {
                    return rej(BblinkRejectReason::PendingStop);
                }
                self.motion_fence_trunk_us = self.motion_fence_trunk_us.max(rx_trunk_us);
                self.active_twist = None;
                self.walk_deadline_trunk_us = None;
                self.active_rover_vel = None;
                self.teleop_deadman_clamped = false;
                if is_legged {
                    if let Some(policy) = &mut self.policy {
                        policy.reset_runner();
                    }
                    self.legged_posture = LeggedTeleopPosture::CrouchSafe;
                    let _ = self.cmd.set_command_mode_for_boot(
                        obs.boot_session_epoch,
                        trunk_now,
                        CompanionMode::BellyFlopPerch,
                    );
                } else {
                    self.staged_rigid_mode = Some(CompanionMode::HoldPosition);
                    let _ = self.cmd.set_command_mode_for_boot(
                        obs.boot_session_epoch,
                        trunk_now,
                        CompanionMode::HoldPosition,
                    );
                }
                self.has_command_since_boot = true;
                None
            }
            // 4 = RTL, 5 = NudgeHeading, 6 = SetCruiseSpeed: accepted on ground wire per #128,
            // but not yet wired to autonomous mission controllers in Gate-1; return observable
            // CmdReject instead of silently substituting HoldPosition.
            4..=6 => rej(BblinkRejectReason::InvalidFields),
            // 7 = Stand (legged only; clears active twist and staging per R2-A without cancelling
            // pending Arm, runs 50 Hz policy with forced zero twist)
            7 => {
                if !is_legged || msg.param != 0.0 || self.policy.is_none() {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                if self.is_blocked_by_disarm_hold(
                    obs.boot_session_epoch,
                    rx_trunk_us,
                    rf_rx_trunk_us,
                ) {
                    return rej(BblinkRejectReason::PendingStop);
                }
                if self.expire_u2d2_walk_if_due(&obs, trunk_now) {
                    return rej(BblinkRejectReason::PendingStop);
                }
                self.motion_fence_trunk_us = self.motion_fence_trunk_us.max(rx_trunk_us);
                self.active_twist = None;
                self.walk_deadline_trunk_us = None;
                self.cmd
                    .set_walk_liveness_deadline(obs.boot_session_epoch, None);
                self.teleop_deadman_clamped = false;
                self.legged_posture = LeggedTeleopPosture::Stand;
                self.cmd.clear_staged_command_preserving_arm();
                self.has_command_since_boot = true;
                None
            }
            // 8 = Walk (legged only; clears prior twist and staging per R2-A without cancelling
            // pending Arm so re-entry requires fresh post-entry velocity)
            8 => {
                if !is_legged || msg.param != 0.0 || self.policy.is_none() {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                if self.is_blocked_by_disarm_hold(
                    obs.boot_session_epoch,
                    rx_trunk_us,
                    rf_rx_trunk_us,
                ) {
                    return rej(BblinkRejectReason::PendingStop);
                }
                if self.expire_u2d2_walk_if_due(&obs, trunk_now) {
                    return rej(BblinkRejectReason::PendingStop);
                }
                let next_walk_deadline = trunk_now.saturating_add(TELEOP_DEADMAN_US);
                let preserved_deadline = if self.u2d2_deadman_crouch
                    && self.legged_posture == LeggedTeleopPosture::Walk
                {
                    self.u2d2_walk_deadline_us()
                        .map_or(next_walk_deadline, |prev| prev.min(next_walk_deadline))
                } else {
                    next_walk_deadline
                };
                self.motion_fence_trunk_us = self.motion_fence_trunk_us.max(rx_trunk_us);
                self.active_twist = None;
                self.walk_deadline_trunk_us = Some(preserved_deadline);
                if self.u2d2_deadman_crouch {
                    self.cmd.set_walk_liveness_deadline(
                        obs.boot_session_epoch,
                        Some(preserved_deadline),
                    );
                }
                self.teleop_deadman_clamped = false;
                self.legged_posture = LeggedTeleopPosture::Walk;
                self.cmd.clear_staged_command_preserving_arm();
                self.has_command_since_boot = true;
                None
            }
            // 9 = CrouchSafe / BellyFlopPerch (legged stop; cancels Arm, pauses policy, stages crouch)
            9 => {
                if !is_legged || msg.param != 0.0 {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                if self.is_blocked_by_disarm_hold(
                    obs.boot_session_epoch,
                    rx_trunk_us,
                    rf_rx_trunk_us,
                ) {
                    return rej(BblinkRejectReason::PendingStop);
                }
                self.motion_fence_trunk_us = self.motion_fence_trunk_us.max(rx_trunk_us);
                self.active_twist = None;
                self.walk_deadline_trunk_us = None;
                self.teleop_deadman_clamped = false;
                if let Some(policy) = &mut self.policy {
                    policy.reset_runner();
                }
                self.legged_posture = LeggedTeleopPosture::CrouchSafe;
                let _ = self.cmd.set_command_mode_for_boot(
                    obs.boot_session_epoch,
                    trunk_now,
                    CompanionMode::BellyFlopPerch,
                );
                self.has_command_since_boot = true;
                None
            }
            _ => rej(BblinkRejectReason::InvalidFields),
        }
    }

    /// Executes one `50 Hz` (`20 ms`) supervision & telemetry tick, enforcing exact `>= 300 ms`
    /// zeroing (even with no next packet) and returning encoded `0xB1` MAVLink v2 telemetry frames.
    pub fn step_tick(&mut self, _now_v_us: u64) -> Vec<Vec<u8>> {
        self.step_tick_with_post_infer_hook(|| {})
    }

    /// Executes one `50 Hz` supervision & telemetry tick with a deterministic post-inference hook
    /// (used in tests to inject inference latency across the `Walk` twist deadline boundary).
    pub fn step_tick_with_post_infer_hook(
        &mut self,
        post_infer_hook: impl FnOnce(),
    ) -> Vec<Vec<u8>> {
        let (obs, loaded_domain) = self.sync_boot();
        let trunk_now = self.cmd.now_companion_us();
        self.maybe_release_disarm_hold(&obs);
        let mut reported_mode: Option<CompanionMode> = None;

        if let Some(domain) = loaded_domain
            && obs.health.state == LinkHealthState::Healthy
            && self.has_command_since_boot
        {
            let is_legged = matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped);
            if is_legged {
                match self.legged_posture {
                    LeggedTeleopPosture::CrouchSafe => {
                        reported_mode = Some(CompanionMode::BellyFlopPerch);
                        let _ = self.cmd.refresh_command_mode_for_boot(
                            obs.boot_session_epoch,
                            trunk_now,
                            CompanionMode::BellyFlopPerch,
                        );
                    }
                    LeggedTeleopPosture::Disarmed => {
                        reported_mode = Some(CompanionMode::Disarmed);
                        let _ = self.cmd.set_command_mode_for_boot(
                            obs.boot_session_epoch,
                            trunk_now,
                            CompanionMode::Disarmed,
                        );
                    }
                    LeggedTeleopPosture::Stand => {
                        if let Some(policy) = &mut self.policy
                            && let PolicyTickOutcome::Applied { output, .. } = policy
                                .step_tick_with_deadline_and_post_infer_hook(
                                    None,
                                    None,
                                    post_infer_hook,
                                )
                        {
                            reported_mode = Some(CompanionMode::LeggedJointTargets(output.targets));
                        }
                    }
                    LeggedTeleopPosture::Walk => {
                        if self.expire_u2d2_walk_if_due(&obs, trunk_now) {
                            reported_mode = Some(CompanionMode::BellyFlopPerch);
                        } else {
                            let (twist_arg, twist_dl) = match self.active_twist {
                                Some(at) if trunk_now < at.deadline_trunk_us => (
                                    Some(StampedTwist {
                                        rx_companion_us: at.source_trunk_us.min(trunk_now),
                                        twist: at.twist,
                                    }),
                                    Some(at.deadline_trunk_us),
                                ),
                                Some(_) => {
                                    // Non-U2D2 mode: age >= 300 ms clears twist & supplies zero twist.
                                    self.active_twist = None;
                                    self.teleop_deadman_clamped = true;
                                    (None, None)
                                }
                                None => (
                                    None,
                                    if self.u2d2_deadman_crouch {
                                        self.walk_deadline_trunk_us
                                    } else {
                                        None
                                    },
                                ),
                            };
                            if let Some(policy) = &mut self.policy
                                && let PolicyTickOutcome::Applied { output, .. } = policy
                                    .step_tick_with_deadline_and_post_infer_hook(
                                        twist_arg,
                                        twist_dl,
                                        post_infer_hook,
                                    )
                            {
                                reported_mode =
                                    Some(CompanionMode::LeggedJointTargets(output.targets));
                            }
                            let post_now = self.cmd.now_companion_us();
                            if self.expire_u2d2_walk_if_due(&obs, post_now) {
                                reported_mode = Some(CompanionMode::BellyFlopPerch);
                            } else if let Some(at) = self.active_twist
                                && post_now >= at.deadline_trunk_us
                            {
                                self.active_twist = None;
                                self.teleop_deadman_clamped = true;
                            }
                        }
                    }
                }
            } else if let Some(av) = self.active_rover_vel {
                if trunk_now >= av.deadline_trunk_us {
                    // Age >= 300 ms (even with no next packet): drop expiring slot & emit explicit zero.
                    self.active_rover_vel = None;
                    self.staged_rigid_mode = Some(ZERO_ROVER_VEL);
                    self.teleop_deadman_clamped = true;
                    reported_mode = Some(ZERO_ROVER_VEL);
                    let _ = self.cmd.set_command_mode_for_boot(
                        obs.boot_session_epoch,
                        trunk_now,
                        ZERO_ROVER_VEL,
                    );
                } else {
                    reported_mode = Some(av.mode);
                    let _ = self.cmd.set_command_mode_for_boot_before(
                        obs.boot_session_epoch,
                        av.source_trunk_us.min(trunk_now),
                        av.deadline_trunk_us,
                        av.mode,
                    );
                }
            } else if let Some(mode) = self.staged_rigid_mode {
                reported_mode = Some(mode);
                let _ =
                    self.cmd
                        .refresh_command_mode_for_boot(obs.boot_session_epoch, trunk_now, mode);
            }
        }

        // Synchronize actual mode & deadman clamp state into MavlinkEdgeAdapter so 0xB1
        // heartbeats reflect TeleopVelocity / Disarmed / BellyFlopPerch / LeggedJointTargets
        // and deadman transitions instead of falling back to HoldPosition.
        self.mavlink
            .sync_external_command_state(reported_mode, self.teleop_deadman_clamped);

        // Poll LinkState-paced 0xB1 MAVLink v2 telemetry frames when link tier is active.
        let Some(tier) = self.link_tier else {
            return Vec::new();
        };
        let Some((telemetry, telemetry_rx_us)) = obs.telemetry else {
            return Vec::new();
        };
        let attitude = if self.attitude_valid {
            AttitudeObservation::Valid {
                observed_us: telemetry_rx_us,
                quat_wxyz: telemetry.quat_wxyz,
            }
        } else {
            AttitudeObservation::Unavailable
        };
        let input = EdgeStateInput {
            link_tier: tier,
            telemetry,
            telemetry_rx_us,
            attitude,
            mainloop_load: MainloopLoad::UNAVAILABLE,
            ground_contact: GroundContact::Unknown,
            clock_sync_locked: obs.health.clock_locked,
            crsf_link_healthy: telemetry.active_authority == ControlAuthority::DirectCrsfOverride,
            companion_trunk_healthy: obs.health.state == LinkHealthState::Healthy,
            last_rtt_us: obs.health.last_rtt_us,
            mcu_build_id: obs.health.peer_build_id,
            param_snapshot: crate::mavlink_udp::current_boot_param_snapshot(&obs),
            local_position: None,
            global_position: None,
        };
        self.mavlink
            .poll_outbound(trunk_now, &input)
            .into_iter()
            .filter_map(|f| encode_frame(&f).ok())
            .collect()
    }
}

/// Yaw-rotates horizontal `LOCAL_NED` `(vx_n, vy_e)` into vehicle body FRD `(vx_fwd, vy_right)`
/// using aerospace ZYX quaternion `quat_wxyz` (`FRD -> NED`), failing closed on non-finite or
/// degenerate quaternions (`norm_sq < 2^-20`).
#[must_use]
pub fn local_ned_to_body_frd_xy(quat_wxyz: [f32; 4], vx_n: f32, vy_e: f32) -> Option<(f32, f32)> {
    let [w, x, y, z] = quat_wxyz.map(f64::from);
    if !w.is_finite() || !x.is_finite() || !y.is_finite() || !z.is_finite() {
        return None;
    }
    let norm_sq = w * w + x * x + y * y + z * z;
    if !norm_sq.is_finite() || norm_sq < QUAT_NORM_MIN_SQ {
        return None;
    }
    let inv = 1.0 / norm_sq.sqrt();
    let (w, x, y, z) = (w * inv, x * inv, y * inv, z * inv);
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    let (sy, cy) = yaw.sin_cos();
    let vx_b = (cy * f64::from(vx_n) + sy * f64::from(vy_e)) as f32;
    let vy_b = (-sy * f64::from(vx_n) + cy * f64::from(vy_e)) as f32;
    (vx_b.is_finite() && vy_b.is_finite()).then_some((vx_b, vy_b))
}

/// Yaw-rotates horizontal body FRD `(vx_fwd, vy_right)` into `LOCAL_NED` `(vx_n, vy_e)`.
#[must_use]
pub fn body_frd_to_local_ned_xy(quat_wxyz: [f32; 4], vx_b: f32, vy_b: f32) -> Option<(f32, f32)> {
    let [w, x, y, z] = quat_wxyz.map(f64::from);
    if !w.is_finite() || !x.is_finite() || !y.is_finite() || !z.is_finite() {
        return None;
    }
    let norm_sq = w * w + x * x + y * y + z * z;
    if !norm_sq.is_finite() || norm_sq < QUAT_NORM_MIN_SQ {
        return None;
    }
    let inv = 1.0 / norm_sq.sqrt();
    let (w, x, y, z) = (w * inv, x * inv, y * inv, z * inv);
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    let (sy, cy) = yaw.sin_cos();
    let vx_n = (cy * f64::from(vx_b) - sy * f64::from(vy_b)) as f32;
    let vy_e = (sy * f64::from(vx_b) + cy * f64::from(vy_b)) as f32;
    (vx_n.is_finite() && vy_e.is_finite()).then_some((vx_n, vy_e))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum VehicleClientPhase {
    AwaitChallenge,
    AwaitReady,
    Established,
}

fn validate_vehicle_client_header(
    phase: VehicleClientPhase,
    channel: u8,
    msg_type: u8,
    len: usize,
) -> std::io::Result<()> {
    let ok = match phase {
        VehicleClientPhase::AwaitChallenge => {
            channel == CH_CONTROL && msg_type == CTRL_CHALLENGE && len == 128
        }
        VehicleClientPhase::AwaitReady => {
            channel == CH_CONTROL && msg_type == CTRL_READY && len == 0
        }
        VehicleClientPhase::Established => matches!(
            (channel, msg_type, len),
            (CH_CONTROL, CTRL_LINK_STATE, 17)
                | (CH_UXS, UXS_TELEOP_VELOCITY, 34)
                | (CH_UXS, UXS_SUPERVISORY_CMD, 22)
        ),
    };
    if ok {
        Ok(())
    } else {
        Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            format!("invalid vehicle-client IPC header ({channel:#x}, {msg_type:#x}, len={len})"),
        ))
    }
}

async fn write_raw_frame(
    writer: &mut (impl AsyncWriteExt + Unpin),
    channel: u8,
    msg_type: u8,
    payload: &[u8],
) -> std::io::Result<()> {
    let len = u16::try_from(payload.len())
        .map_err(|_| std::io::Error::new(std::io::ErrorKind::InvalidInput, "payload too large"))?;
    let mut buf = Vec::with_capacity(IPC_HEADER_LEN + payload.len());
    buf.push(IPC_VERSION);
    buf.push(channel);
    buf.push(msg_type);
    buf.push(FLAG_NONE);
    buf.extend_from_slice(&len.to_le_bytes());
    buf.extend_from_slice(payload);
    writer.write_all(&buf).await?;
    writer.flush().await
}

async fn read_raw_frame_for_phase(
    reader: &mut (impl AsyncReadExt + Unpin),
    phase: VehicleClientPhase,
) -> std::io::Result<(u8, u8, Vec<u8>)> {
    let mut hdr = [0u8; IPC_HEADER_LEN];
    reader.read_exact(&mut hdr).await?;
    if hdr[0] != IPC_VERSION || hdr[3] != FLAG_NONE {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "invalid IPC header version/flags",
        ));
    }
    if hdr[1] != CH_UXS && hdr[1] != CH_CONTROL {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "unknown or retired IPC channel",
        ));
    }
    let len = usize::from(u16::from_le_bytes([hdr[4], hdr[5]]));
    if len > IPC_MAX_PAYLOAD_LEN {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "IPC payload exceeds 281 bytes",
        ));
    }
    // Validate channel, message type, direction, and exact width BEFORE awaiting payload bytes.
    validate_vehicle_client_header(phase, hdr[1], hdr[2], len)?;
    let mut payload = vec![0u8; len];
    if len > 0 {
        reader.read_exact(&mut payload).await?;
    }
    Ok((hdr[1], hdr[2], payload))
}

async fn run_client_handshake(
    stream: &mut UnixStream,
    client_key: &BblinkClientKey,
    expected_server_pubkey: &[u8; 32],
) -> std::io::Result<()> {
    let timeout = Duration::from_millis(IPC_HANDSHAKE_TIMEOUT_MS);
    tokio::time::timeout(timeout, async {
        let mut client_nonce = [0u8; 32];
        getrandom::fill(&mut client_nonce)
            .map_err(|e| std::io::Error::other(format!("CSPRNG failed: {e}")))?;
        let client_pub = client_key.verifying_key_bytes();
        let mut hello = Vec::with_capacity(64);
        hello.extend_from_slice(&client_pub);
        hello.extend_from_slice(&client_nonce);
        write_raw_frame(stream, CH_CONTROL, CTRL_HELLO, &hello).await?;

        let (_, _, payload) =
            read_raw_frame_for_phase(stream, VehicleClientPhase::AwaitChallenge).await?;
        let server_pub: [u8; 32] = payload[0..32].try_into().unwrap();
        let server_nonce: [u8; 32] = payload[32..64].try_into().unwrap();
        let server_sig_bytes: [u8; 64] = payload[64..128].try_into().unwrap();
        if &server_pub != expected_server_pubkey {
            return Err(std::io::Error::new(
                std::io::ErrorKind::PermissionDenied,
                "server pubkey mismatch",
            ));
        }
        let vk = VerifyingKey::from_bytes(expected_server_pubkey).map_err(|_| {
            std::io::Error::new(
                std::io::ErrorKind::PermissionDenied,
                "invalid server pubkey",
            )
        })?;
        let mut srv_msg = Vec::with_capacity(HANDSHAKE_SRV_DOMAIN.len() + 96);
        srv_msg.extend_from_slice(HANDSHAKE_SRV_DOMAIN);
        srv_msg.extend_from_slice(&client_nonce);
        srv_msg.extend_from_slice(&server_nonce);
        srv_msg.extend_from_slice(&client_pub);
        vk.verify(&srv_msg, &Signature::from_bytes(&server_sig_bytes))
            .map_err(|_| {
                std::io::Error::new(
                    std::io::ErrorKind::PermissionDenied,
                    "server challenge signature invalid",
                )
            })?;

        let mut cli_msg = Vec::with_capacity(HANDSHAKE_CLI_DOMAIN.len() + 96);
        cli_msg.extend_from_slice(HANDSHAKE_CLI_DOMAIN);
        cli_msg.extend_from_slice(&server_nonce);
        cli_msg.extend_from_slice(&client_nonce);
        cli_msg.extend_from_slice(&server_pub);
        let cli_sig = client_key.0.sign(&cli_msg).to_bytes();
        write_raw_frame(stream, CH_CONTROL, CTRL_AUTH, &cli_sig).await?;

        let _ = read_raw_frame_for_phase(stream, VehicleClientPhase::AwaitReady).await?;
        Ok(())
    })
    .await
    .map_err(|_| std::io::Error::new(std::io::ErrorKind::TimedOut, "IPC handshake timeout"))?
}

/// Running `bbnav trunk --bblink-ipc` background task handle.
pub struct TrunkBblinkTask {
    stop: watch::Sender<bool>,
    task: JoinHandle<()>,
}

impl TrunkBblinkTask {
    pub async fn stop(self) {
        let _ = self.stop.send(true);
        let _ = self.task.await;
    }
}

#[derive(Debug, Clone, Copy)]
enum VehicleClockSource {
    HostMonotonic { offset_us: u64 },
    Relative { origin: Instant, offset_us: u64 },
}

impl VehicleClockSource {
    fn now_us(self) -> u64 {
        match self {
            Self::HostMonotonic { offset_us } => host_monotonic_us().saturating_add(offset_us),
            Self::Relative { origin, offset_us } => {
                let elapsed = u64::try_from(origin.elapsed().as_micros()).unwrap_or(u64::MAX);
                offset_us.saturating_add(elapsed)
            }
        }
    }
}

async fn start_trunk_bblink_ipc_inner(
    cfg: &TrunkConfig,
    handle: &CompanionTrunkHandle,
    clock: VehicleClockSource,
) -> Result<TrunkBblinkTask, String> {
    cfg.validate()?;
    let ipc_path = cfg
        .bblink_ipc
        .as_deref()
        .ok_or_else(|| "--bblink-ipc must be configured".to_string())?;
    let key_path = cfg
        .bblink_client_key
        .as_deref()
        .ok_or_else(|| "--bblink-client-key must be configured".to_string())?;
    let server_pub_hex = cfg
        .bblink_server_pubkey
        .as_deref()
        .ok_or_else(|| "--bblink-server-pubkey must be configured".to_string())?;

    let client_key = load_0600_client_key(key_path)?;
    let server_pubkey = parse_pubkey_hex(server_pub_hex)?;
    let policy = match (&cfg.policy_onnx, &cfg.policy_config) {
        (Some(onnx_path), Some(config_path)) => {
            let pcfg = PolicyConfig::from_json_path(config_path)
                .map_err(|e| format!("policy config error: {e}"))?;
            let runner = PolicyRunner::from_onnx_path(onnx_path, pcfg)
                .map_err(|e| format!("policy onnx error: {e}"))?;
            Some(PolicySupervisor::new(runner, handle.command_handle()))
        }
        _ => None,
    };

    let mut stream = UnixStream::connect(ipc_path)
        .await
        .map_err(|e| format!("--bblink-ipc '{}' connect error: {e}", ipc_path.display()))?;
    run_client_handshake(&mut stream, &client_key, &server_pubkey)
        .await
        .map_err(|e| format!("--bblink-ipc handshake error: {e}"))?;

    let reader_cmd = handle.command_handle();
    let mut arbiter = BblinkTeleopArbiter::new(cfg.sysid, handle.command_handle(), policy)?;
    arbiter.set_u2d2_deadman_crouch(cfg.dxl_serial.is_some());
    let (stop, mut stop_rx) = watch::channel(false);
    let task = tokio::spawn(async move {
        let (mut reader, mut writer) = stream.into_split();
        // Dedicated reader task stamps paired `(rx_v_us, rx_trunk_us)` immediately upon socket
        // frame receipt so channel buffering or processing delay never extends command deadlines
        // or smuggles pre-confirmation commands past a later Loaded confirmation.
        let (in_tx, mut in_rx) = tokio::sync::mpsc::channel::<(u8, u8, Vec<u8>, u64, u64)>(128);
        let reader_task = tokio::spawn(async move {
            while let Ok((ch, ty, payload)) =
                read_raw_frame_for_phase(&mut reader, VehicleClientPhase::Established).await
            {
                // Sample trunk monotonic time BEFORE vehicle CLOCK_MONOTONIC so preemption
                // between the two reads can only tighten remaining TTL and make conservatively
                // mapped RF receipt time earlier — never extending deadlines or bypassing boot.
                let rx_trunk_us = reader_cmd.now_companion_us();
                let rx_v_us = clock.now_us();
                if in_tx
                    .send((ch, ty, payload, rx_v_us, rx_trunk_us))
                    .await
                    .is_err()
                {
                    break;
                }
            }
        });
        let mut ticker = tokio::time::interval(Duration::from_micros(POLICY_PERIOD_US));
        ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);

        loop {
            tokio::select! {
                biased;
                res = stop_rx.changed() => {
                    if res.is_err() || *stop_rx.borrow_and_update() {
                        break;
                    }
                }
                frame = in_rx.recv() => {
                    let Some((ch, ty, payload, rx_v_us, rx_trunk_us)) = frame else {
                        break;
                    };
                    let reject = match (ch, ty) {
                        (CH_CONTROL, CTRL_LINK_STATE) if payload.len() == 17 => {
                            let mut dest = [0u8; 16];
                            dest.copy_from_slice(&payload[0..16]);
                            if !arbiter.handle_link_state(dest, payload[16]) {
                                break;
                            }
                            None
                        }
                        (CH_UXS, UXS_TELEOP_VELOCITY) if payload.len() == 34 => {
                            let msg = BblinkVelocityCmd {
                                sysid: payload[0],
                                created_mono_us: u64::from_le_bytes(payload[1..9].try_into().unwrap()),
                                deadline_mono_us: u64::from_le_bytes(payload[9..17].try_into().unwrap()),
                                frame: payload[17],
                                vx_m_s: f32::from_le_bytes(payload[18..22].try_into().unwrap()),
                                vy_m_s: f32::from_le_bytes(payload[22..26].try_into().unwrap()),
                                vz_m_s: f32::from_le_bytes(payload[26..30].try_into().unwrap()),
                                yaw_rate_rad_s: f32::from_le_bytes(payload[30..34].try_into().unwrap()),
                            };
                            arbiter.handle_teleop_velocity_at(msg, rx_v_us, rx_trunk_us)
                        }
                        (CH_UXS, UXS_SUPERVISORY_CMD) if payload.len() == 22 => {
                            let msg = BblinkSupervisoryCmd {
                                sysid: payload[0],
                                created_mono_us: u64::from_le_bytes(payload[1..9].try_into().unwrap()),
                                deadline_mono_us: u64::from_le_bytes(payload[9..17].try_into().unwrap()),
                                raw_cmd: payload[17],
                                param: f32::from_le_bytes(payload[18..22].try_into().unwrap()),
                            };
                            arbiter.handle_supervisory_cmd_at(msg, rx_v_us, rx_trunk_us)
                        }
                        _ => break,
                    };
                    if let Some(rej) = reject {
                        let body = [rej.sysid, rej.rejected_type, rej.rejected_cmd, rej.reason as u8];
                        if write_raw_frame(&mut writer, CH_CONTROL, CTRL_CMD_REJECT, &body)
                            .await
                            .is_err()
                        {
                            break;
                        }
                    }
                }
                _ = ticker.tick() => {
                    let frames = arbiter.step_tick(clock.now_us());
                    for mav in frames {
                        let mut body = Vec::with_capacity(1 + mav.len());
                        body.push(arbiter.sysid);
                        body.extend_from_slice(&mav);
                        if write_raw_frame(&mut writer, CH_UXS, UXS_TELEMETRY, &body)
                            .await
                            .is_err()
                        {
                            reader_task.abort();
                            arbiter.on_disconnect_or_reboot();
                            return;
                        }
                    }
                }
            }
        }
        reader_task.abort();
        arbiter.on_disconnect_or_reboot();
    });

    Ok(TrunkBblinkTask { stop, task })
}

/// Test helper aligning vehicle IPC clock to a caller-chosen `Instant` origin plus offset.
pub async fn start_trunk_bblink_ipc_with_clock_offset(
    cfg: &TrunkConfig,
    handle: &CompanionTrunkHandle,
    vehicle_clock_origin: Instant,
    vehicle_clock_offset_us: u64,
) -> Result<TrunkBblinkTask, String> {
    start_trunk_bblink_ipc_inner(
        cfg,
        handle,
        VehicleClockSource::Relative {
            origin: vehicle_clock_origin,
            offset_us: vehicle_clock_offset_us,
        },
    )
    .await
}

/// Test helper shifting shared host `CLOCK_MONOTONIC` by a constant offset (simulating an
/// independent vehicle host clock origin paired with `bblink::MonotonicClock::with_offset_us`).
pub async fn start_trunk_bblink_ipc_with_host_offset(
    cfg: &TrunkConfig,
    handle: &CompanionTrunkHandle,
    host_offset_us: u64,
) -> Result<TrunkBblinkTask, String> {
    start_trunk_bblink_ipc_inner(
        cfg,
        handle,
        VehicleClockSource::HostMonotonic {
            offset_us: host_offset_us,
        },
    )
    .await
}

/// Production entry point for `bbnav trunk --bblink-ipc` reading shared host `CLOCK_MONOTONIC`.
pub async fn start_trunk_bblink_ipc(
    cfg: &TrunkConfig,
    handle: &CompanionTrunkHandle,
) -> Result<TrunkBblinkTask, String> {
    start_trunk_bblink_ipc_inner(
        cfg,
        handle,
        VehicleClockSource::HostMonotonic { offset_us: 0 },
    )
    .await
}

#[cfg(test)]
mod tests {
    use super::*;

    // spec: bblink-ipc / Optional 0600 Unix stream socket and 6-byte LE header
    #[test]
    fn vehicle_client_header_validator_enforces_all_phase_channel_type_length_conjunctions() {
        // AwaitChallenge requires exact (CH_CONTROL, CTRL_CHALLENGE, 128).
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::AwaitChallenge,
                CH_CONTROL,
                CTRL_CHALLENGE,
                128
            )
            .is_ok()
        );
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::AwaitChallenge,
                CH_UXS,
                CTRL_CHALLENGE,
                128
            )
            .is_err()
        );
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::AwaitChallenge,
                CH_CONTROL,
                CTRL_READY,
                128
            )
            .is_err()
        );
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::AwaitChallenge,
                CH_CONTROL,
                CTRL_CHALLENGE,
                127
            )
            .is_err()
        );

        // AwaitReady requires exact (CH_CONTROL, CTRL_READY, 0).
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::AwaitReady,
                CH_CONTROL,
                CTRL_READY,
                0
            )
            .is_ok()
        );
        assert!(
            validate_vehicle_client_header(VehicleClientPhase::AwaitReady, CH_UXS, CTRL_READY, 0)
                .is_err()
        );
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::AwaitReady,
                CH_CONTROL,
                CTRL_CHALLENGE,
                0
            )
            .is_err()
        );
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::AwaitReady,
                CH_CONTROL,
                CTRL_READY,
                1
            )
            .is_err()
        );

        // Established accepts only 17 B LinkState, 34 B TeleopVelocity, and 22 B SupervisoryCmd.
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::Established,
                CH_CONTROL,
                CTRL_LINK_STATE,
                17
            )
            .is_ok()
        );
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::Established,
                CH_UXS,
                UXS_TELEOP_VELOCITY,
                34
            )
            .is_ok()
        );
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::Established,
                CH_UXS,
                UXS_SUPERVISORY_CMD,
                22
            )
            .is_ok()
        );
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::Established,
                CH_CONTROL,
                CTRL_LINK_STATE,
                16
            )
            .is_err()
        );
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::Established,
                CH_UXS,
                UXS_TELEOP_VELOCITY,
                33
            )
            .is_err()
        );
        assert!(
            validate_vehicle_client_header(
                VehicleClientPhase::Established,
                CH_UXS,
                UXS_SUPERVISORY_CMD,
                21
            )
            .is_err()
        );
    }

    // spec: mavlink-edge / Runtime #148 AUTOPILOT_VERSION discovery via MAV_CMD_REQUEST_MESSAGE (512)
    #[tokio::test]
    async fn bblink_ipc_plumbs_peer_build_id_into_edge_state_input() {
        use crate::mavlink::{
            CommandLongMsg, MAV_CMD_REQUEST_MESSAGE, MAV_RESULT_ACCEPTED, MavlinkFrame,
            MavlinkMessage,
        };
        use crate::trunk::spawn_companion_trunk_io;
        use bbwire::{
            HelloFrame, ImuTelemetry, MAX_WIRE_FRAME_LEN, McuFrame, McuTelemetry, encode_mcu_frame,
        };

        let (comp_io, mut mcu_io) = tokio::io::duplex(8192);
        let (comp_rd, comp_wr) = tokio::io::split(comp_io);
        let handle = spawn_companion_trunk_io(comp_rd, comp_wr, TrunkConfig::default()).unwrap();
        let mut health = handle.health_receiver();
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
        assert!(arbiter.handle_link_state([0x11; 16], 2));

        let req_512 = MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                command: MAV_CMD_REQUEST_MESSAGE,
                confirmation: 0,
                param1: 148.0,
                param2: 0.0,
                param3: 0.0,
                param4: 0.0,
                param5: 0.0,
                param6: 0.0,
                param7: 0.0,
            }),
        };

        // 1. Loaded telemetry before HelloFrame -> EdgeStateInput.mcu_build_id is None -> [0; 8].
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let telem = McuTelemetry {
            uptime_us: 100_000,
            domain: Some(VehicleDomain::Rover),
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            arm_blockers: 0,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Unavailable,
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_000,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };
        let t_bytes = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_io.write_all(&t_bytes).await.unwrap();
        tokio::time::timeout(
            Duration::from_secs(1),
            health.wait_for(|h| h.mcu_domain == Some(VehicleDomain::Rover)),
        )
        .await
        .unwrap()
        .unwrap();
        let _ = arbiter.step_tick(0);
        let pre = arbiter.mavlink.handle_inbound_frame(1_000, &req_512);
        assert_eq!(pre.outbound_frames.len(), 2);
        assert!(matches!(
            pre.outbound_frames[0].message,
            MavlinkMessage::CommandAck(ack) if ack.result == MAV_RESULT_ACCEPTED
        ));
        match pre.outbound_frames[1].message {
            MavlinkMessage::AutopilotVersion(v) => {
                assert_eq!(v.flight_custom_version, [0u8; 8]);
            }
            ref other => panic!("expected #148, got {other:?}"),
        }

        // 2. HelloFrame + Loaded telemetry -> EdgeStateInput.mcu_build_id is Some(build_id).
        let build_id: u64 = 0x0102_0304_0506_0708;
        let mut hello = HelloFrame::current(42);
        hello.build_id = build_id;
        let h_bytes = encode_mcu_frame(&McuFrame::Hello(hello), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_io.write_all(&h_bytes).await.unwrap();
        let mut telem2 = telem;
        telem2.uptime_us = 120_000;
        let t2_bytes = encode_mcu_frame(&McuFrame::Telemetry(telem2), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_io.write_all(&t2_bytes).await.unwrap();
        tokio::time::timeout(
            Duration::from_secs(1),
            health.wait_for(|h| {
                h.peer_build_id == Some(build_id) && h.mcu_domain == Some(VehicleDomain::Rover)
            }),
        )
        .await
        .unwrap()
        .unwrap();
        let _ = arbiter.step_tick(20_000);
        let post = arbiter.mavlink.handle_inbound_frame(21_000, &req_512);
        assert_eq!(post.outbound_frames.len(), 2);
        match post.outbound_frames[1].message {
            MavlinkMessage::AutopilotVersion(v) => {
                assert_eq!(
                    v.flight_custom_version,
                    [0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01]
                );
            }
            ref other => panic!("expected #148, got {other:?}"),
        }

        let _ = handle.shutdown().await;
    }

    // spec: mavlink-edge / Runtime read-only 0xB1 MAVLink PARAM_* list/read service and permanent safety fence
    #[tokio::test]
    async fn bblink_ipc_plumbs_param_snapshot_into_edge_state_input() {
        use crate::mavlink::{
            MAV_COMP_ID_AUTOPILOT1, MAV_PARAM_TYPE_UINT16, MavlinkFrame, MavlinkMessage,
            ParamRequestListMsg, ParamRequestReadMsg, ParamValueMsg,
        };
        use crate::trunk::{TrunkConfig, spawn_companion_trunk_io};
        use bbwire::{
            HelloFrame, ImuTelemetry, MAX_WIRE_FRAME_LEN, McuFrame, McuTelemetry, ParamLoadStatus,
            ParamSnapshot, ParamSnapshotValues, encode_mcu_frame,
        };
        use tokio::io::AsyncWriteExt;

        let (comp_io, mut mcu_io) = tokio::io::duplex(8192);
        let (comp_rd, comp_wr) = tokio::io::split(comp_io);
        let handle = spawn_companion_trunk_io(comp_rd, comp_wr, TrunkConfig::default()).unwrap();
        let mut health = handle.health_receiver();
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
        assert!(arbiter.handle_link_state([0x11; 16], 2));

        let req_list = MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestList(ParamRequestListMsg {
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
            }),
        };
        let req_pwm = MavlinkFrame {
            sequence: 2,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
                param_index: -1,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                param_id: *b"SYS_ACT_PWM_HZ\0\0",
            }),
        };

        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let nonce = 0x55AA_1234;
        let h_bytes = encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(nonce)), &mut wire_buf)
            .unwrap()
            .to_vec();
        let telem = McuTelemetry {
            uptime_us: 100_000,
            domain: Some(VehicleDomain::Rover),
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            arm_blockers: 0,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Unavailable,
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_000,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };
        let t_bytes = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_io.write_all(&h_bytes).await.unwrap();
        mcu_io.write_all(&t_bytes).await.unwrap();
        tokio::time::timeout(
            Duration::from_secs(1),
            health.wait_for(|h| h.mcu_domain == Some(VehicleDomain::Rover)),
        )
        .await
        .unwrap()
        .unwrap();

        // 1. Pre-snapshot: bblink_ipc passes param_snapshot = None -> adapter withholds #22.
        let _ = arbiter.step_tick(0);
        assert!(
            arbiter
                .mavlink
                .handle_inbound_frame(1_000, &req_list)
                .outbound_frames
                .is_empty()
        );

        // 2. Post-snapshot: bblink_ipc plumbs obs.param_snapshot -> adapter serves all 35 values.
        let snap = ParamSnapshot {
            session_nonce: nonce,
            param_status: ParamLoadStatus::Loaded,
            generation: 1,
            values: Some(ParamSnapshotValues {
                gyro_bias_rad_s: [0.0; 3],
                accel_bias_m_s2: [0.0; 3],
                accel_scale: [1.0; 3],
                imu_rotation: 0,
                vehicle_domain: 1,
                actuator_pwm_hz: 333,
                rc_receiver_mode: 0,
                rc_policy: 0,
                trunk_baud: 0,
                gains: [
                    0.5, 0.3, 0.4, 0.5, 1.5, 0.2, 0.3, 4.0, 0.15, 0.25, 2.0, 1.5, 0.6, 0.5, 1.2,
                    1.5, 1.0, 0.7, 0.5, 0.4,
                ],
            }),
        };
        let s_bytes = encode_mcu_frame(&McuFrame::ParamSnapshot(snap), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_io.write_all(&s_bytes).await.unwrap();
        tokio::time::timeout(Duration::from_secs(1), async {
            while handle.observe_state().param_snapshot.is_none() {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("trunk must cache ParamSnapshot");

        let _ = arbiter.step_tick(20_000);
        assert_eq!(
            arbiter
                .mavlink
                .handle_inbound_frame(21_000, &req_list)
                .outbound_frames
                .len(),
            35
        );
        let pwm_out = arbiter.mavlink.handle_inbound_frame(22_000, &req_pwm);
        assert_eq!(
            pwm_out.outbound_frames[0].message,
            MavlinkMessage::ParamValue(ParamValueMsg {
                param_value: 333.0,
                param_count: 35,
                param_index: 11,
                param_id: *b"SYS_ACT_PWM_HZ\0\0",
                param_type: MAV_PARAM_TYPE_UINT16,
            })
        );

        // 3. Stale blackout (> 200 ms without MCU frames): bblink_ipc feeds param_snapshot = None
        //    via current_boot_param_snapshot -> adapter withholds #22, then recovers on fresh Hello.
        tokio::time::sleep(Duration::from_millis(230)).await;
        let _ = arbiter.step_tick(260_000);
        assert!(
            arbiter
                .mavlink
                .handle_inbound_frame(261_000, &req_list)
                .outbound_frames
                .is_empty(),
            "stale trunk must cause bblink_ipc to withhold #22"
        );
        mcu_io.write_all(&h_bytes).await.unwrap();
        let mut telem2 = telem;
        telem2.uptime_us = 360_000;
        let t2_bytes = encode_mcu_frame(&McuFrame::Telemetry(telem2), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_io.write_all(&t2_bytes).await.unwrap();
        tokio::time::timeout(
            Duration::from_secs(1),
            health.wait_for(|h| h.state != LinkHealthState::Stale && h.peer_build_id.is_some()),
        )
        .await
        .unwrap()
        .unwrap();
        let _ = arbiter.step_tick(280_000);
        assert_eq!(
            arbiter
                .mavlink
                .handle_inbound_frame(281_000, &req_list)
                .outbound_frames
                .len(),
            35
        );

        let _ = handle.shutdown().await;
    }
}
