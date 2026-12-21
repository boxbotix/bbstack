// SPDX-License-Identifier: Apache-2.0 OR MIT

//! RNS-free vehicle-side `#128` + `#168` `bblink <-> bbnav` `0600` Unix stream IPC client,
//! mutual `Ed25519` handshake, and safety-path teleop/posture arbiter for Indoor Rover and
//! 13-DoF PhoneBot Biped (`openspec/specs/bblink-ipc/spec.md`, `openspec/specs/policy-runner/spec.md`).
//!
//! `bbnav` deliberately carries zero dependency on `crates/bblink` or any Reticulum library.

use std::fmt;
use std::path::Path;
use std::time::{Duration, Instant};

use bbcore::TELEOP_DEADMAN_US;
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
use crate::policy::{POLICY_PERIOD_US, PolicySupervisor, StampedTwist};
use crate::trunk::{
    CompanionTrunkHandle, LinkHealthState, TrunkCommandHandle, TrunkConfig, TrunkStateObservation,
};

const IPC_VERSION: u8 = 1;
const IPC_HEADER_LEN: usize = 6;
const IPC_MAX_PAYLOAD_LEN: usize = 281;
const IPC_HANDSHAKE_TIMEOUT_MS: u64 = 2_000;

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
    deadline_v_us: u64,
    mode: CompanionMode,
    last_source_us: u64,
}

#[derive(Debug, Clone, Copy)]
struct ActiveBipedTwist {
    deadline_v_us: u64,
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
    legged_posture: LeggedTeleopPosture,
    active_twist: Option<ActiveBipedTwist>,
    active_rover_vel: Option<ActiveRoverVel>,
    staged_rigid_mode: Option<CompanionMode>,
    /// Pre-EKF bench builds have no valid attitude observation (`AttitudeObservation::Unavailable`);
    /// set `true` when attitude fusion is active.
    attitude_valid: bool,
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
            legged_posture: LeggedTeleopPosture::CrouchSafe,
            active_twist: None,
            active_rover_vel: None,
            staged_rigid_mode: None,
            attitude_valid: false,
        })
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
    pub const fn link_tier(&self) -> Option<LinkTier> {
        self.link_tier
    }

    pub fn set_attitude_valid(&mut self, valid: bool) {
        self.attitude_valid = valid;
    }

    /// Resets local arbiter state, clears trunk staging, and zeroes policy history (called on MCU
    /// boot epoch change or IPC disconnect).
    pub fn on_disconnect_or_reboot(&mut self) {
        self.cmd.clear_command_mode();
        if let Some(policy) = &mut self.policy {
            policy.reset_runner();
        }
        self.has_command_since_boot = false;
        self.legged_posture = LeggedTeleopPosture::CrouchSafe;
        self.active_twist = None;
        self.active_rover_vel = None;
        self.staged_rigid_mode = None;
    }

    fn sync_boot(&mut self) -> (TrunkStateObservation, Option<VehicleDomain>) {
        let obs = self.cmd.observe_state();
        if obs.boot_session_epoch != self.observed_boot_epoch {
            self.observed_boot_epoch = obs.boot_session_epoch;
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

    /// Processes an inbound `17 B` `0x05 LinkState` frame from vehicle `bblink`
    /// (`dest_hash != [0; 16]`, `raw_tier` in `{2=MeshHighRate, 0xFF=Unavailable}`).
    /// Returns `false` on structural violation (`dest_hash == [0; 16]` or unknown/retired tier
    /// such as `3`), signaling the caller to close the IPC stream.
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
            self.active_twist = None;
            self.active_rover_vel = None;
        }
        true
    }

    /// Processes an inbound `0x02 TeleopVelocity` carrying vehicle-domain absolute
    /// `deadline_mono_us`, evaluated at vehicle monotonic time `now_v_us`.
    pub fn handle_teleop_velocity(
        &mut self,
        msg: BblinkVelocityCmd,
        now_v_us: u64,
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
        let Some(rem_v_us) = msg.deadline_mono_us.checked_sub(now_v_us) else {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        };
        if rem_v_us == 0 || rem_v_us > TELEOP_DEADMAN_US {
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

        let is_legged = matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped);
        if is_legged {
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
                let Some((telem, _)) = obs.telemetry else {
                    return rej(BblinkRejectReason::InvalidFields);
                };
                let Some((vx_body, vy_body)) =
                    local_ned_to_body_frd_xy(telem.quat_wxyz, msg.vx_m_s, msg.vy_m_s)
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
                deadline_v_us: msg.deadline_mono_us,
                twist,
            });
            self.has_command_since_boot = true;
            return None;
        }

        // Rigid domain (Rover / Quadcopter / SurfaceBoat).
        let (vx_ned, vy_ned) = if msg.frame == VEL_FRAME_LOCAL_NED {
            (msg.vx_m_s, msg.vy_m_s)
        } else {
            if !self.attitude_valid {
                return rej(BblinkRejectReason::InvalidFields);
            }
            let Some((telem, _)) = obs.telemetry else {
                return rej(BblinkRejectReason::InvalidFields);
            };
            let Some(rot) = body_frd_to_local_ned_xy(telem.quat_wxyz, msg.vx_m_s, msg.vy_m_s)
            else {
                return rej(BblinkRejectReason::InvalidFields);
            };
            rot
        };
        let trunk_now = self.cmd.now_companion_us();
        let elapsed_for_mux = TELEOP_DEADMAN_US.saturating_sub(rem_v_us);
        let Some(source_us) = trunk_now.checked_sub(elapsed_for_mux) else {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        };
        let mode = CompanionMode::TeleopVelocity {
            vx_m_s: vx_ned,
            vy_m_s: vy_ned,
            vz_m_s: msg.vz_m_s,
            yaw_rate_rad_s: msg.yaw_rate_rad_s,
        };
        if !self
            .cmd
            .set_command_mode_for_boot(obs.boot_session_epoch, source_us, mode)
        {
            return rej(BblinkRejectReason::InvalidFields);
        }
        self.active_rover_vel = Some(ActiveRoverVel {
            deadline_v_us: msg.deadline_mono_us,
            mode,
            last_source_us: source_us,
        });
        self.staged_rigid_mode = Some(mode);
        self.has_command_since_boot = true;
        None
    }

    /// Processes an inbound `0x03 SupervisoryCmd` carrying vehicle-domain absolute
    /// `deadline_mono_us`, evaluated at vehicle monotonic time `now_v_us`.
    pub fn handle_supervisory_cmd(
        &mut self,
        msg: BblinkSupervisoryCmd,
        now_v_us: u64,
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
        let Some(rem_v_us) = msg.deadline_mono_us.checked_sub(now_v_us) else {
            return rej(BblinkRejectReason::ExpiredOrFuture);
        };
        if rem_v_us == 0 {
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

        let is_legged = matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped);
        let trunk_now = self.cmd.now_companion_us();

        match msg.raw_cmd {
            // 1 = Arm
            1 => {
                if msg.param != 0.0 {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                let neutral_ok = if is_legged {
                    matches!(
                        self.legged_posture,
                        LeggedTeleopPosture::CrouchSafe | LeggedTeleopPosture::Disarmed
                    )
                } else {
                    match self.staged_rigid_mode {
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
                    }
                };
                if !neutral_ok {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                let trunk_deadline = trunk_now.saturating_add(rem_v_us);
                if !self
                    .cmd
                    .request_network_arm_for_boot_before(obs.boot_session_epoch, trunk_deadline)
                {
                    return rej(BblinkRejectReason::ExpiredOrFuture);
                }
                None
            }
            // 2 = Disarm (stop; immediately pauses policy and stages CompanionMode::Disarmed)
            2 => {
                if msg.param != 0.0 {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                self.active_twist = None;
                self.active_rover_vel = None;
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
            // 3 = Hold (stop; on legged immediately pauses policy and requests BellyFlopPerch crouch)
            3 => {
                if msg.param != 0.0 {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                self.active_twist = None;
                self.active_rover_vel = None;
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
            // 4 = RTL, 5 = NudgeHeading, 6 = SetCruiseSpeed (rigid only)
            4 => {
                if is_legged || msg.param != 0.0 {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                self.active_rover_vel = None;
                self.staged_rigid_mode = Some(CompanionMode::HoldPosition);
                let _ = self.cmd.set_command_mode_for_boot(
                    obs.boot_session_epoch,
                    trunk_now,
                    CompanionMode::HoldPosition,
                );
                self.has_command_since_boot = true;
                None
            }
            5 => {
                if is_legged
                    || !(-core::f32::consts::PI..=core::f32::consts::PI).contains(&msg.param)
                {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                self.active_rover_vel = None;
                self.staged_rigid_mode = Some(CompanionMode::HoldPosition);
                let _ = self.cmd.set_command_mode_for_boot(
                    obs.boot_session_epoch,
                    trunk_now,
                    CompanionMode::HoldPosition,
                );
                self.has_command_since_boot = true;
                None
            }
            6 => {
                if is_legged || msg.param <= 0.0 {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                self.active_rover_vel = None;
                self.staged_rigid_mode = Some(CompanionMode::HoldPosition);
                let _ = self.cmd.set_command_mode_for_boot(
                    obs.boot_session_epoch,
                    trunk_now,
                    CompanionMode::HoldPosition,
                );
                self.has_command_since_boot = true;
                None
            }
            // 7 = Stand (legged only; clears active twist, runs 50 Hz policy with forced zero twist)
            7 => {
                if !is_legged || msg.param != 0.0 || self.policy.is_none() {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                self.active_twist = None;
                self.legged_posture = LeggedTeleopPosture::Stand;
                self.has_command_since_boot = true;
                None
            }
            // 8 = Walk (legged only; clears prior twist so re-entry requires fresh post-entry velocity)
            8 => {
                if !is_legged || msg.param != 0.0 || self.policy.is_none() {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                self.active_twist = None;
                self.legged_posture = LeggedTeleopPosture::Walk;
                self.has_command_since_boot = true;
                None
            }
            // 9 = CrouchSafe / BellyFlopPerch (legged stop; immediately pauses policy & stages crouch)
            9 => {
                if !is_legged || msg.param != 0.0 {
                    return rej(BblinkRejectReason::InvalidFields);
                }
                self.active_twist = None;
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

    /// Executes one `50 Hz` (`20 ms`) supervision & telemetry tick at vehicle monotonic time
    /// `now_v_us`, enforcing exact `>= 300 ms` zeroing (even with no next packet) and returning
    /// encoded `0xB1` MAVLink v2 telemetry frames for `0x01 UxsTelemetry`.
    pub fn step_tick(&mut self, now_v_us: u64) -> Vec<Vec<u8>> {
        let (obs, loaded_domain) = self.sync_boot();
        let trunk_now = self.cmd.now_companion_us();

        if let Some(domain) = loaded_domain
            && obs.health.state == LinkHealthState::Healthy
            && self.has_command_since_boot
        {
            let is_legged = matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped);
            if is_legged {
                match self.legged_posture {
                    LeggedTeleopPosture::CrouchSafe => {
                        let _ = self.cmd.set_command_mode_for_boot(
                            obs.boot_session_epoch,
                            trunk_now,
                            CompanionMode::BellyFlopPerch,
                        );
                    }
                    LeggedTeleopPosture::Disarmed => {
                        let _ = self.cmd.set_command_mode_for_boot(
                            obs.boot_session_epoch,
                            trunk_now,
                            CompanionMode::Disarmed,
                        );
                    }
                    LeggedTeleopPosture::Stand => {
                        if let Some(policy) = &mut self.policy {
                            let _ = policy.step_tick(None);
                        }
                    }
                    LeggedTeleopPosture::Walk => {
                        let twist_arg = match self.active_twist {
                            Some(at) if now_v_us < at.deadline_v_us => {
                                let rem_v = (at.deadline_v_us - now_v_us).min(TELEOP_DEADMAN_US);
                                let elapsed = TELEOP_DEADMAN_US.saturating_sub(rem_v);
                                trunk_now
                                    .checked_sub(elapsed)
                                    .map(|rx_companion_us| StampedTwist {
                                        rx_companion_us,
                                        twist: at.twist,
                                    })
                            }
                            Some(_) => {
                                // Age >= 300 ms (even with no next packet): clear and supply zero twist.
                                self.active_twist = None;
                                None
                            }
                            None => None,
                        };
                        if let Some(policy) = &mut self.policy {
                            let _ = policy.step_tick(twist_arg);
                        }
                    }
                }
            } else if let Some(av) = self.active_rover_vel {
                if now_v_us >= av.deadline_v_us {
                    // Age >= 300 ms (even with no next packet): immediately command zero velocity!
                    let zero = CompanionMode::TeleopVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    };
                    self.active_rover_vel = None;
                    self.staged_rigid_mode = Some(zero);
                    let _ = self.cmd.set_command_mode_for_boot(
                        obs.boot_session_epoch,
                        av.last_source_us.min(trunk_now),
                        zero,
                    );
                } else {
                    let rem_v = (av.deadline_v_us - now_v_us).min(TELEOP_DEADMAN_US);
                    let elapsed = TELEOP_DEADMAN_US.saturating_sub(rem_v);
                    if let Some(source_us) = trunk_now.checked_sub(elapsed) {
                        let _ = self.cmd.set_command_mode_for_boot(
                            obs.boot_session_epoch,
                            source_us,
                            av.mode,
                        );
                    } else {
                        let zero = CompanionMode::TeleopVelocity {
                            vx_m_s: 0.0,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        };
                        let _ = self.cmd.set_command_mode_for_boot(
                            obs.boot_session_epoch,
                            trunk_now,
                            zero,
                        );
                    }
                }
            } else if let Some(mode) = self.staged_rigid_mode {
                let _ = self
                    .cmd
                    .set_command_mode_for_boot(obs.boot_session_epoch, trunk_now, mode);
            }
        }

        // Poll LinkState-paced 0xB1 MAVLink v2 telemetry frames when link tier is active.
        let Some(tier) = self.link_tier else {
            return Vec::new();
        };
        let Some((telemetry, telemetry_rx_us)) = obs.telemetry else {
            return Vec::new();
        };
        let input = EdgeStateInput {
            link_tier: tier,
            telemetry,
            telemetry_rx_us,
            attitude: AttitudeObservation::Unavailable,
            mainloop_load: MainloopLoad::UNAVAILABLE,
            ground_contact: GroundContact::Unknown,
            clock_sync_locked: obs.health.clock_locked,
            crsf_link_healthy: telemetry.active_authority == ControlAuthority::DirectCrsfOverride,
            companion_trunk_healthy: obs.health.state == LinkHealthState::Healthy,
            last_rtt_us: obs.health.last_rtt_us,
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

async fn read_raw_frame(
    reader: &mut (impl AsyncReadExt + Unpin),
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

        let (ch, ty, payload) = read_raw_frame(stream).await?;
        if ch != CH_CONTROL || ty != CTRL_CHALLENGE || payload.len() != 128 {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "expected 128 B Challenge",
            ));
        }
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

        let (ch, ty, payload) = read_raw_frame(stream).await?;
        if ch != CH_CONTROL || ty != CTRL_READY || !payload.is_empty() {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "expected 0 B Ready",
            ));
        }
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

/// Validates `--bblink-ipc` config and optional `--policy-onnx`/`--policy-config`, connects and
/// mutually authenticates over the `0600` UDS socket, and spawns the `50 Hz` teleop/posture loop.
///
/// `vehicle_clock_offset_us` is `0` in production and may be set in host tests to align with a
/// test `bblink` daemon's synthetic monotonic clock offset.
pub async fn start_trunk_bblink_ipc_with_clock_offset(
    cfg: &TrunkConfig,
    handle: &CompanionTrunkHandle,
    vehicle_clock_origin: Instant,
    vehicle_clock_offset_us: u64,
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

    let mut arbiter = BblinkTeleopArbiter::new(cfg.sysid, handle.command_handle(), policy)?;
    let (stop, mut stop_rx) = watch::channel(false);
    let task = tokio::spawn(async move {
        let (mut reader, mut writer) = stream.into_split();
        // Dedicated reader task so `read_exact` is never cancelled by `tokio::select!` ticks.
        let (in_tx, mut in_rx) = tokio::sync::mpsc::channel::<(u8, u8, Vec<u8>)>(128);
        let reader_task = tokio::spawn(async move {
            while let Ok(frame) = read_raw_frame(&mut reader).await {
                if in_tx.send(frame).await.is_err() {
                    break;
                }
            }
        });
        let mut ticker = tokio::time::interval(Duration::from_micros(POLICY_PERIOD_US));
        ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);

        let now_v = || -> u64 {
            let elapsed =
                u64::try_from(vehicle_clock_origin.elapsed().as_micros()).unwrap_or(u64::MAX);
            vehicle_clock_offset_us.saturating_add(elapsed)
        };

        loop {
            tokio::select! {
                biased;
                res = stop_rx.changed() => {
                    if res.is_err() || *stop_rx.borrow_and_update() {
                        break;
                    }
                }
                frame = in_rx.recv() => {
                    let Some((ch, ty, payload)) = frame else {
                        break;
                    };
                    let t_now = now_v();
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
                            arbiter.handle_teleop_velocity(msg, t_now)
                        }
                        (CH_UXS, UXS_SUPERVISORY_CMD) if payload.len() == 22 => {
                            let msg = BblinkSupervisoryCmd {
                                sysid: payload[0],
                                created_mono_us: u64::from_le_bytes(payload[1..9].try_into().unwrap()),
                                deadline_mono_us: u64::from_le_bytes(payload[9..17].try_into().unwrap()),
                                raw_cmd: payload[17],
                                param: f32::from_le_bytes(payload[18..22].try_into().unwrap()),
                            };
                            arbiter.handle_supervisory_cmd(msg, t_now)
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
                    let frames = arbiter.step_tick(now_v());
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

/// Production entry point for `bbnav trunk --bblink-ipc`.
pub async fn start_trunk_bblink_ipc(
    cfg: &TrunkConfig,
    handle: &CompanionTrunkHandle,
) -> Result<TrunkBblinkTask, String> {
    start_trunk_bblink_ipc_with_clock_offset(cfg, handle, Instant::now(), 0).await
}
