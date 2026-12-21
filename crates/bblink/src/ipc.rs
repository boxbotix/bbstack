// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Normative `#128` + `#168` `bblink <-> bbops` and vehicle `bblink <-> bbnav` local IPC binary
//! wire codec, structural validation, two-sided `Ed25519` handshake transcripts, and `0600` key
//! loader (`openspec/specs/bblink-ipc/spec.md`).

use std::fmt;
use std::path::Path;

use bbwire::VehicleDomain;
use ed25519_dalek::{Signature, Signer, SigningKey, Verifier, VerifyingKey};

/// Normative IPC protocol version byte (`1`).
pub const IPC_VERSION: u8 = 1;
/// Fixed little-endian IPC frame header width (`6` bytes).
pub const IPC_HEADER_LEN: usize = 6;
/// Maximum IPC payload length (`16 B` peer hash + `4096 B` COP body = `4112` bytes).
pub const IPC_MAX_PAYLOAD_LEN: usize = 4112;
/// Mutual `Ed25519` handshake completion timeout (`2_000 ms`).
pub const IPC_HANDSHAKE_TIMEOUT_MS: u64 = 2_000;

/// Channel IDs in IPC header byte `1`.
pub const CH_UXS: u8 = 0x00;
pub const CH_COP_SYNC: u8 = 0x01;
pub const CH_CONTROL: u8 = 0xFF;

/// Flags in IPC header byte `3`.
pub const FLAG_NONE: u8 = 0x00;
pub const FLAG_COP_P1: u8 = 0x01;
pub const FLAG_COP_P2: u8 = 0x02;

/// Control message types (`CH_CONTROL = 0xFF`).
pub const CTRL_HELLO: u8 = 0x01;
pub const CTRL_CHALLENGE: u8 = 0x02;
pub const CTRL_AUTH: u8 = 0x03;
pub const CTRL_READY: u8 = 0x04;
pub const CTRL_LINK_STATE: u8 = 0x05;
pub const CTRL_CMD_REJECT: u8 = 0x06;

/// Channel 0 UXS message types (`CH_UXS = 0x00`).
pub const UXS_TELEMETRY: u8 = 0x01;
pub const UXS_TELEOP_VELOCITY: u8 = 0x02;
pub const UXS_SUPERVISORY_CMD: u8 = 0x03;

/// Channel 1 COP sync message type (`CH_COP_SYNC = 0x01`).
pub const COP_ENVELOPE: u8 = 0x01;

/// Velocity coordinate frames (`MAV_FRAME_LOCAL_NED = 1`, `MAV_FRAME_BODY_NED = 8`).
pub const VEL_FRAME_LOCAL_NED: u8 = 1;
pub const VEL_FRAME_BODY_NED: u8 = 8;

/// Maximum `TeleopVelocity` lifetime from creation (`300_000 us` = `300 ms`).
pub const MAX_TELEOP_TTL_US: u64 = bbcore::TELEOP_DEADMAN_US;
/// Maximum `SupervisoryCmd` lifetime from creation (`2_000_000 us` = `2 s`).
pub const MAX_SUPERVISORY_TTL_US: u64 = 2_000_000;

/// Minimum and maximum MAVLink v2 frame lengths inside `UxsTelemetry`.
pub const MIN_UXS_MAVLINK_LEN: usize = 12;
pub const MAX_UXS_MAVLINK_LEN: usize = 280;

/// Reserved COP `LinkState` destination hash (`[0; 16]`).
pub const COP_LINK_STATE_KEY: [u8; 16] = [0u8; 16];

/// Handshake domain-separation prefixes.
pub const HANDSHAKE_SRV_DOMAIN: &[u8] = b"bblink-ipc-v1-srv";
pub const HANDSHAKE_CLI_DOMAIN: &[u8] = b"bblink-ipc-v1-cli";

/// Link tier byte encoded in `0x05 LinkState`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum IpcLinkTier {
    MeshHighRate = 2,
    MeshSupervisory = 3,
    Unavailable = 0xFF,
}

impl IpcLinkTier {
    #[must_use]
    pub const fn from_byte(raw: u8) -> Option<Self> {
        match raw {
            2 => Some(Self::MeshHighRate),
            3 => Some(Self::MeshSupervisory),
            0xFF => Some(Self::Unavailable),
            _ => None,
        }
    }

    #[must_use]
    pub const fn pli_suppressed(self) -> bool {
        !matches!(self, Self::MeshHighRate)
    }

    #[must_use]
    pub const fn max_cop_payload(self) -> u16 {
        match self {
            Self::MeshHighRate => 4096,
            Self::MeshSupervisory => 382,
            Self::Unavailable => 0,
        }
    }
}

/// Reason codes carried in `0x06 CmdReject` (`1..=6`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum CmdRejectReason {
    SlotFull = 1,
    PendingStop = 2,
    InvalidFields = 3,
    ExpiredOrFuture = 4,
    VelocityUnavailableTier = 5,
    UnmappedSysid = 6,
}

impl CmdRejectReason {
    #[must_use]
    pub const fn from_byte(raw: u8) -> Option<Self> {
        match raw {
            1 => Some(Self::SlotFull),
            2 => Some(Self::PendingStop),
            3 => Some(Self::InvalidFields),
            4 => Some(Self::ExpiredOrFuture),
            5 => Some(Self::VelocityUnavailableTier),
            6 => Some(Self::UnmappedSysid),
            _ => None,
        }
    }
}

/// COP priority flag on `CH_COP_SYNC`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum CopPriority {
    P1 = FLAG_COP_P1,
    P2 = FLAG_COP_P2,
}

impl CopPriority {
    #[must_use]
    pub const fn from_flags(flags: u8) -> Option<Self> {
        match flags {
            FLAG_COP_P1 => Some(Self::P1),
            FLAG_COP_P2 => Some(Self::P2),
            _ => None,
        }
    }
}

/// Nine normative `0x03 SupervisoryCmd` tags (`#128` `1..=6` + `#168` legged posture `7..=9`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum SupervisoryCommand {
    Arm = 1,
    Disarm = 2,
    Hold = 3,
    Rtl = 4,
    NudgeHeading = 5,
    SetCruiseSpeed = 6,
    Stand = 7,
    Walk = 8,
    CrouchSafe = 9,
}

impl SupervisoryCommand {
    #[must_use]
    pub const fn from_byte(raw: u8) -> Option<Self> {
        match raw {
            1 => Some(Self::Arm),
            2 => Some(Self::Disarm),
            3 => Some(Self::Hold),
            4 => Some(Self::Rtl),
            5 => Some(Self::NudgeHeading),
            6 => Some(Self::SetCruiseSpeed),
            7 => Some(Self::Stand),
            8 => Some(Self::Walk),
            9 => Some(Self::CrouchSafe),
            _ => None,
        }
    }

    /// Returns `true` if this command is a stop (`Disarm`, `Hold`, `CrouchSafe`).
    #[must_use]
    pub const fn is_stop(self) -> bool {
        matches!(self, Self::Disarm | Self::Hold | Self::CrouchSafe)
    }

    /// Stop-priority rank for single-slot cancellation (`Disarm = 3 > CrouchSafe = 2 > Hold = 1 > non-stop = 0`).
    #[must_use]
    pub const fn stop_rank(self) -> u8 {
        match self {
            Self::Disarm => 3,
            Self::CrouchSafe => 2,
            Self::Hold => 1,
            _ => 0,
        }
    }

    /// Validates parameter range/units and rigid-vs-legged domain compatibility.
    #[must_use]
    pub fn validate_for_domain(self, param: f32, domain: VehicleDomain) -> bool {
        if !param.is_finite() {
            return false;
        }
        let is_legged = matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped);
        match self {
            Self::Arm | Self::Disarm | Self::Hold => param == 0.0,
            Self::Rtl => !is_legged && param == 0.0,
            Self::NudgeHeading => {
                !is_legged && (-core::f32::consts::PI..=core::f32::consts::PI).contains(&param)
            }
            Self::SetCruiseSpeed => !is_legged && param > 0.0,
            Self::Stand | Self::Walk | Self::CrouchSafe => is_legged && param == 0.0,
        }
    }
}

/// Wire direction role for structural IPC stream validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IpcRole {
    /// Ground `bblink` server speaking to `bbops` client.
    GroundServer,
    /// `bbops` client speaking to ground `bblink` server.
    GroundClient,
    /// Vehicle `bblink` server speaking to `bbnav` client (`bblink->bbnav` `LinkState`/cmds; `bbnav->bblink` telemetry/`CmdReject`).
    VehicleServer,
    /// `bbnav` client speaking to vehicle `bblink` server.
    VehicleClient,
}

/// Decoded IPC payload frame.
#[derive(Debug, Clone, PartialEq)]
pub enum IpcFrame {
    Hello {
        client_pubkey: [u8; 32],
        client_nonce: [u8; 32],
    },
    Challenge {
        server_pubkey: [u8; 32],
        server_nonce: [u8; 32],
        server_sig: [u8; 64],
    },
    Auth {
        client_sig: [u8; 64],
    },
    Ready,
    LinkState {
        dest_hash: [u8; 16],
        link_tier: IpcLinkTier,
        pli_suppressed: bool,
        max_cop_payload: u16,
        cop_budget_bps: u32,
    },
    CmdReject {
        sysid: u8,
        rejected_type: u8,
        rejected_cmd: u8,
        reason: CmdRejectReason,
    },
    UxsTelemetry {
        sysid: u8,
        mavlink_frame: Vec<u8>,
    },
    TeleopVelocity {
        sysid: u8,
        created_mono_us: u64,
        deadline_mono_us: u64,
        frame: u8,
        vx_m_s: f32,
        vy_m_s: f32,
        vz_m_s: f32,
        yaw_rate_rad_s: f32,
    },
    SupervisoryCmd {
        sysid: u8,
        created_mono_us: u64,
        deadline_mono_us: u64,
        raw_cmd: u8,
        param: f32,
    },
    CopEnvelope {
        priority: CopPriority,
        peer_dest_hash: [u8; 16],
        payload: Vec<u8>,
    },
}

/// Structural framing errors that MUST close the IPC stream without mutating queues.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IpcFrameError {
    UnsupportedVersion(u8),
    UnknownChannel(u8),
    UnknownMsgType {
        channel: u8,
        msg_type: u8,
    },
    InvalidFlags {
        channel: u8,
        flags: u8,
    },
    PayloadTooLarge(usize),
    InvalidPayloadLength {
        channel: u8,
        msg_type: u8,
        len: usize,
    },
    InvalidFieldValue(&'static str),
    WrongDirection {
        channel: u8,
        msg_type: u8,
    },
    Truncated,
}

impl fmt::Display for IpcFrameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for IpcFrameError {}

/// Decoded 6-byte IPC header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IpcHeader {
    pub version: u8,
    pub channel: u8,
    pub msg_type: u8,
    pub flags: u8,
    pub payload_len: u16,
}

/// Validates and parses the 6-byte little-endian IPC header before reading payload bytes.
pub fn decode_header(buf: &[u8; IPC_HEADER_LEN]) -> Result<IpcHeader, IpcFrameError> {
    let version = buf[0];
    if version != IPC_VERSION {
        return Err(IpcFrameError::UnsupportedVersion(version));
    }
    let channel = buf[1];
    let msg_type = buf[2];
    let flags = buf[3];
    let payload_len = u16::from_le_bytes([buf[4], buf[5]]);
    if usize::from(payload_len) > IPC_MAX_PAYLOAD_LEN {
        return Err(IpcFrameError::PayloadTooLarge(usize::from(payload_len)));
    }
    match channel {
        CH_UXS | CH_CONTROL => {
            if flags != FLAG_NONE {
                return Err(IpcFrameError::InvalidFlags { channel, flags });
            }
        }
        CH_COP_SYNC => {
            if CopPriority::from_flags(flags).is_none() {
                return Err(IpcFrameError::InvalidFlags { channel, flags });
            }
        }
        _ => return Err(IpcFrameError::UnknownChannel(channel)),
    }
    Ok(IpcHeader {
        version,
        channel,
        msg_type,
        flags,
        payload_len,
    })
}

/// Checks whether a `(channel, msg_type)` is permitted inbound for `receiver_role`.
#[must_use]
pub const fn is_inbound_allowed(receiver_role: IpcRole, channel: u8, msg_type: u8) -> bool {
    match receiver_role {
        IpcRole::GroundServer => matches!(
            (channel, msg_type),
            (CH_CONTROL, CTRL_HELLO | CTRL_AUTH)
                | (CH_UXS, UXS_TELEOP_VELOCITY | UXS_SUPERVISORY_CMD)
                | (CH_COP_SYNC, COP_ENVELOPE)
        ),
        IpcRole::GroundClient => matches!(
            (channel, msg_type),
            (
                CH_CONTROL,
                CTRL_CHALLENGE | CTRL_READY | CTRL_LINK_STATE | CTRL_CMD_REJECT
            ) | (CH_UXS, UXS_TELEMETRY)
                | (CH_COP_SYNC, COP_ENVELOPE)
        ),
        IpcRole::VehicleServer => matches!(
            (channel, msg_type),
            (CH_CONTROL, CTRL_HELLO | CTRL_AUTH | CTRL_CMD_REJECT) | (CH_UXS, UXS_TELEMETRY)
        ),
        IpcRole::VehicleClient => matches!(
            (channel, msg_type),
            (CH_CONTROL, CTRL_CHALLENGE | CTRL_READY | CTRL_LINK_STATE)
                | (CH_UXS, UXS_TELEOP_VELOCITY | UXS_SUPERVISORY_CMD)
        ),
    }
}

/// Encodes an [`IpcFrame`] into its exact normative 6-byte LE header + payload bytes.
pub fn encode_ipc_frame(frame: &IpcFrame) -> Result<Vec<u8>, IpcFrameError> {
    let mut payload = Vec::new();
    let (channel, msg_type, flags) = match frame {
        IpcFrame::Hello {
            client_pubkey,
            client_nonce,
        } => {
            payload.extend_from_slice(client_pubkey);
            payload.extend_from_slice(client_nonce);
            (CH_CONTROL, CTRL_HELLO, FLAG_NONE)
        }
        IpcFrame::Challenge {
            server_pubkey,
            server_nonce,
            server_sig,
        } => {
            payload.extend_from_slice(server_pubkey);
            payload.extend_from_slice(server_nonce);
            payload.extend_from_slice(server_sig);
            (CH_CONTROL, CTRL_CHALLENGE, FLAG_NONE)
        }
        IpcFrame::Auth { client_sig } => {
            payload.extend_from_slice(client_sig);
            (CH_CONTROL, CTRL_AUTH, FLAG_NONE)
        }
        IpcFrame::Ready => (CH_CONTROL, CTRL_READY, FLAG_NONE),
        IpcFrame::LinkState {
            dest_hash,
            link_tier,
            pli_suppressed,
            max_cop_payload,
            cop_budget_bps,
        } => {
            payload.extend_from_slice(dest_hash);
            payload.push(*link_tier as u8);
            payload.push(u8::from(*pli_suppressed));
            payload.extend_from_slice(&max_cop_payload.to_le_bytes());
            payload.extend_from_slice(&cop_budget_bps.to_le_bytes());
            (CH_CONTROL, CTRL_LINK_STATE, FLAG_NONE)
        }
        IpcFrame::CmdReject {
            sysid,
            rejected_type,
            rejected_cmd,
            reason,
        } => {
            if *rejected_type != UXS_TELEOP_VELOCITY && *rejected_type != UXS_SUPERVISORY_CMD {
                return Err(IpcFrameError::InvalidFieldValue("rejected_type"));
            }
            payload.push(*sysid);
            payload.push(*rejected_type);
            payload.push(*rejected_cmd);
            payload.push(*reason as u8);
            (CH_CONTROL, CTRL_CMD_REJECT, FLAG_NONE)
        }
        IpcFrame::UxsTelemetry {
            sysid,
            mavlink_frame,
        } => {
            if !(MIN_UXS_MAVLINK_LEN..=MAX_UXS_MAVLINK_LEN).contains(&mavlink_frame.len()) {
                return Err(IpcFrameError::InvalidPayloadLength {
                    channel: CH_UXS,
                    msg_type: UXS_TELEMETRY,
                    len: 1 + mavlink_frame.len(),
                });
            }
            payload.push(*sysid);
            payload.extend_from_slice(mavlink_frame);
            (CH_UXS, UXS_TELEMETRY, FLAG_NONE)
        }
        IpcFrame::TeleopVelocity {
            sysid,
            created_mono_us,
            deadline_mono_us,
            frame,
            vx_m_s,
            vy_m_s,
            vz_m_s,
            yaw_rate_rad_s,
        } => {
            payload.push(*sysid);
            payload.extend_from_slice(&created_mono_us.to_le_bytes());
            payload.extend_from_slice(&deadline_mono_us.to_le_bytes());
            payload.push(*frame);
            payload.extend_from_slice(&vx_m_s.to_le_bytes());
            payload.extend_from_slice(&vy_m_s.to_le_bytes());
            payload.extend_from_slice(&vz_m_s.to_le_bytes());
            payload.extend_from_slice(&yaw_rate_rad_s.to_le_bytes());
            (CH_UXS, UXS_TELEOP_VELOCITY, FLAG_NONE)
        }
        IpcFrame::SupervisoryCmd {
            sysid,
            created_mono_us,
            deadline_mono_us,
            raw_cmd,
            param,
        } => {
            payload.push(*sysid);
            payload.extend_from_slice(&created_mono_us.to_le_bytes());
            payload.extend_from_slice(&deadline_mono_us.to_le_bytes());
            payload.push(*raw_cmd);
            payload.extend_from_slice(&param.to_le_bytes());
            (CH_UXS, UXS_SUPERVISORY_CMD, FLAG_NONE)
        }
        IpcFrame::CopEnvelope {
            priority,
            peer_dest_hash,
            payload: body,
        } => {
            if body.is_empty() || body.len() > 4096 {
                return Err(IpcFrameError::InvalidPayloadLength {
                    channel: CH_COP_SYNC,
                    msg_type: COP_ENVELOPE,
                    len: 16 + body.len(),
                });
            }
            payload.extend_from_slice(peer_dest_hash);
            payload.extend_from_slice(body);
            (CH_COP_SYNC, COP_ENVELOPE, *priority as u8)
        }
    };

    if payload.len() > IPC_MAX_PAYLOAD_LEN {
        return Err(IpcFrameError::PayloadTooLarge(payload.len()));
    }
    let len_u16 =
        u16::try_from(payload.len()).map_err(|_| IpcFrameError::PayloadTooLarge(payload.len()))?;
    let mut out = Vec::with_capacity(IPC_HEADER_LEN + payload.len());
    out.push(IPC_VERSION);
    out.push(channel);
    out.push(msg_type);
    out.push(flags);
    out.extend_from_slice(&len_u16.to_le_bytes());
    out.extend_from_slice(&payload);
    Ok(out)
}

/// Decodes a validated [`IpcHeader`] and its exact payload slice for `receiver_role`.
pub fn decode_ipc_payload(
    receiver_role: IpcRole,
    hdr: IpcHeader,
    payload: &[u8],
) -> Result<IpcFrame, IpcFrameError> {
    if payload.len() != usize::from(hdr.payload_len) {
        return Err(IpcFrameError::Truncated);
    }
    if !is_inbound_allowed(receiver_role, hdr.channel, hdr.msg_type) {
        let known = matches!(
            (hdr.channel, hdr.msg_type),
            (
                CH_CONTROL,
                CTRL_HELLO
                    | CTRL_CHALLENGE
                    | CTRL_AUTH
                    | CTRL_READY
                    | CTRL_LINK_STATE
                    | CTRL_CMD_REJECT
            ) | (
                CH_UXS,
                UXS_TELEMETRY | UXS_TELEOP_VELOCITY | UXS_SUPERVISORY_CMD
            ) | (CH_COP_SYNC, COP_ENVELOPE)
        );
        if known {
            return Err(IpcFrameError::WrongDirection {
                channel: hdr.channel,
                msg_type: hdr.msg_type,
            });
        }
        return Err(IpcFrameError::UnknownMsgType {
            channel: hdr.channel,
            msg_type: hdr.msg_type,
        });
    }

    let len_err = || IpcFrameError::InvalidPayloadLength {
        channel: hdr.channel,
        msg_type: hdr.msg_type,
        len: payload.len(),
    };

    match (hdr.channel, hdr.msg_type) {
        (CH_CONTROL, CTRL_HELLO) => {
            if payload.len() != 64 {
                return Err(len_err());
            }
            let mut client_pubkey = [0u8; 32];
            let mut client_nonce = [0u8; 32];
            client_pubkey.copy_from_slice(&payload[0..32]);
            client_nonce.copy_from_slice(&payload[32..64]);
            Ok(IpcFrame::Hello {
                client_pubkey,
                client_nonce,
            })
        }
        (CH_CONTROL, CTRL_CHALLENGE) => {
            if payload.len() != 128 {
                return Err(len_err());
            }
            let mut server_pubkey = [0u8; 32];
            let mut server_nonce = [0u8; 32];
            let mut server_sig = [0u8; 64];
            server_pubkey.copy_from_slice(&payload[0..32]);
            server_nonce.copy_from_slice(&payload[32..64]);
            server_sig.copy_from_slice(&payload[64..128]);
            Ok(IpcFrame::Challenge {
                server_pubkey,
                server_nonce,
                server_sig,
            })
        }
        (CH_CONTROL, CTRL_AUTH) => {
            if payload.len() != 64 {
                return Err(len_err());
            }
            let mut client_sig = [0u8; 64];
            client_sig.copy_from_slice(payload);
            Ok(IpcFrame::Auth { client_sig })
        }
        (CH_CONTROL, CTRL_READY) => {
            if !payload.is_empty() {
                return Err(len_err());
            }
            Ok(IpcFrame::Ready)
        }
        (CH_CONTROL, CTRL_LINK_STATE) => {
            if payload.len() != 24 {
                return Err(len_err());
            }
            let mut dest_hash = [0u8; 16];
            dest_hash.copy_from_slice(&payload[0..16]);
            let link_tier = IpcLinkTier::from_byte(payload[16])
                .ok_or(IpcFrameError::InvalidFieldValue("link_tier"))?;
            let pli_suppressed = match payload[17] {
                0 => false,
                1 => true,
                _ => return Err(IpcFrameError::InvalidFieldValue("pli_suppressed")),
            };
            let max_cop_payload = u16::from_le_bytes([payload[18], payload[19]]);
            let cop_budget_bps =
                u32::from_le_bytes([payload[20], payload[21], payload[22], payload[23]]);
            Ok(IpcFrame::LinkState {
                dest_hash,
                link_tier,
                pli_suppressed,
                max_cop_payload,
                cop_budget_bps,
            })
        }
        (CH_CONTROL, CTRL_CMD_REJECT) => {
            if payload.len() != 4 {
                return Err(len_err());
            }
            let sysid = payload[0];
            let rejected_type = payload[1];
            if rejected_type != UXS_TELEOP_VELOCITY && rejected_type != UXS_SUPERVISORY_CMD {
                return Err(IpcFrameError::InvalidFieldValue("rejected_type"));
            }
            let rejected_cmd = payload[2];
            let reason = CmdRejectReason::from_byte(payload[3])
                .ok_or(IpcFrameError::InvalidFieldValue("reason"))?;
            Ok(IpcFrame::CmdReject {
                sysid,
                rejected_type,
                rejected_cmd,
                reason,
            })
        }
        (CH_UXS, UXS_TELEMETRY) => {
            if payload.len() < 1 + MIN_UXS_MAVLINK_LEN || payload.len() > 1 + MAX_UXS_MAVLINK_LEN {
                return Err(len_err());
            }
            let sysid = payload[0];
            if sysid == 0 || sysid == u8::MAX {
                return Err(IpcFrameError::InvalidFieldValue("sysid"));
            }
            Ok(IpcFrame::UxsTelemetry {
                sysid,
                mavlink_frame: payload[1..].to_vec(),
            })
        }
        (CH_UXS, UXS_TELEOP_VELOCITY) => {
            if payload.len() != 34 {
                return Err(len_err());
            }
            Ok(IpcFrame::TeleopVelocity {
                sysid: payload[0],
                created_mono_us: u64::from_le_bytes(payload[1..9].try_into().unwrap()),
                deadline_mono_us: u64::from_le_bytes(payload[9..17].try_into().unwrap()),
                frame: payload[17],
                vx_m_s: f32::from_le_bytes(payload[18..22].try_into().unwrap()),
                vy_m_s: f32::from_le_bytes(payload[22..26].try_into().unwrap()),
                vz_m_s: f32::from_le_bytes(payload[26..30].try_into().unwrap()),
                yaw_rate_rad_s: f32::from_le_bytes(payload[30..34].try_into().unwrap()),
            })
        }
        (CH_UXS, UXS_SUPERVISORY_CMD) => {
            if payload.len() != 22 {
                return Err(len_err());
            }
            Ok(IpcFrame::SupervisoryCmd {
                sysid: payload[0],
                created_mono_us: u64::from_le_bytes(payload[1..9].try_into().unwrap()),
                deadline_mono_us: u64::from_le_bytes(payload[9..17].try_into().unwrap()),
                raw_cmd: payload[17],
                param: f32::from_le_bytes(payload[18..22].try_into().unwrap()),
            })
        }
        (CH_COP_SYNC, COP_ENVELOPE) => {
            if payload.len() < 17 || payload.len() > 16 + 4096 {
                return Err(len_err());
            }
            let priority =
                CopPriority::from_flags(hdr.flags).ok_or(IpcFrameError::InvalidFlags {
                    channel: hdr.channel,
                    flags: hdr.flags,
                })?;
            let mut peer_dest_hash = [0u8; 16];
            peer_dest_hash.copy_from_slice(&payload[0..16]);
            Ok(IpcFrame::CopEnvelope {
                priority,
                peer_dest_hash,
                payload: payload[16..].to_vec(),
            })
        }
        _ => Err(IpcFrameError::UnknownMsgType {
            channel: hdr.channel,
            msg_type: hdr.msg_type,
        }),
    }
}

/// Decodes a complete buffer containing one IPC frame (header + payload).
pub fn decode_ipc_frame(receiver_role: IpcRole, bytes: &[u8]) -> Result<IpcFrame, IpcFrameError> {
    if bytes.len() < IPC_HEADER_LEN {
        return Err(IpcFrameError::Truncated);
    }
    let hdr_bytes: [u8; IPC_HEADER_LEN] = bytes[0..IPC_HEADER_LEN].try_into().unwrap();
    let hdr = decode_header(&hdr_bytes)?;
    let expected_total = IPC_HEADER_LEN + usize::from(hdr.payload_len);
    if bytes.len() != expected_total {
        return Err(IpcFrameError::Truncated);
    }
    decode_ipc_payload(receiver_role, hdr, &bytes[IPC_HEADER_LEN..])
}

/// Validates a MAVLink v2 frame for `0x01 UxsTelemetry`: length in `12..=280`, magic `0xFD`,
/// supported incompat flags (`0x00` or `0x01`), exact framed length, and sender `sysid` match.
#[must_use]
pub fn validate_uxs_mavlink_v2(frame: &[u8], expected_sysid: u8) -> bool {
    if expected_sysid == 0
        || expected_sysid == u8::MAX
        || !(MIN_UXS_MAVLINK_LEN..=MAX_UXS_MAVLINK_LEN).contains(&frame.len())
    {
        return false;
    }
    if frame[0] != 0xFD {
        return false;
    }
    let payload_len = usize::from(frame[1]);
    let incompat_flags = frame[2];
    let sig_len = match incompat_flags {
        0x00 => 0usize,
        0x01 => 13usize,
        _ => return false,
    };
    if 12 + payload_len + sig_len != frame.len() {
        return false;
    }
    frame[5] == expected_sysid
}

/// Computes the server handshake transcript `b"bblink-ipc-v1-srv" || c_nonce || s_nonce || c_pub`.
#[must_use]
pub fn server_handshake_transcript(
    client_nonce: &[u8; 32],
    server_nonce: &[u8; 32],
    client_pubkey: &[u8; 32],
) -> Vec<u8> {
    let mut msg = Vec::with_capacity(HANDSHAKE_SRV_DOMAIN.len() + 96);
    msg.extend_from_slice(HANDSHAKE_SRV_DOMAIN);
    msg.extend_from_slice(client_nonce);
    msg.extend_from_slice(server_nonce);
    msg.extend_from_slice(client_pubkey);
    msg
}

/// Computes the client handshake transcript `b"bblink-ipc-v1-cli" || s_nonce || c_nonce || s_pub`.
#[must_use]
pub fn client_handshake_transcript(
    server_nonce: &[u8; 32],
    client_nonce: &[u8; 32],
    server_pubkey: &[u8; 32],
) -> Vec<u8> {
    let mut msg = Vec::with_capacity(HANDSHAKE_CLI_DOMAIN.len() + 96);
    msg.extend_from_slice(HANDSHAKE_CLI_DOMAIN);
    msg.extend_from_slice(server_nonce);
    msg.extend_from_slice(client_nonce);
    msg.extend_from_slice(server_pubkey);
    msg
}

/// Signs the server handshake transcript.
#[must_use]
pub fn sign_server_challenge(
    server_key: &SigningKey,
    client_nonce: &[u8; 32],
    server_nonce: &[u8; 32],
    client_pubkey: &[u8; 32],
) -> [u8; 64] {
    let msg = server_handshake_transcript(client_nonce, server_nonce, client_pubkey);
    server_key.sign(&msg).to_bytes()
}

/// Verifies `Challenge.server_pubkey` and `server_sig` against `expected_server_pubkey`.
#[must_use]
pub fn verify_server_challenge(
    expected_server_pubkey: &[u8; 32],
    server_pubkey: &[u8; 32],
    client_nonce: &[u8; 32],
    server_nonce: &[u8; 32],
    client_pubkey: &[u8; 32],
    server_sig: &[u8; 64],
) -> bool {
    if server_pubkey != expected_server_pubkey {
        return false;
    }
    let Ok(vk) = VerifyingKey::from_bytes(expected_server_pubkey) else {
        return false;
    };
    let sig = Signature::from_bytes(server_sig);
    let msg = server_handshake_transcript(client_nonce, server_nonce, client_pubkey);
    vk.verify(&msg, &sig).is_ok()
}

/// Signs the client handshake transcript.
#[must_use]
pub fn sign_client_auth(
    client_key: &SigningKey,
    server_nonce: &[u8; 32],
    client_nonce: &[u8; 32],
    server_pubkey: &[u8; 32],
) -> [u8; 64] {
    let msg = client_handshake_transcript(server_nonce, client_nonce, server_pubkey);
    client_key.sign(&msg).to_bytes()
}

/// Verifies `Hello.client_pubkey` and `Auth.client_sig` against `expected_client_pubkey`.
#[must_use]
pub fn verify_client_auth(
    expected_client_pubkey: &[u8; 32],
    client_pubkey: &[u8; 32],
    server_nonce: &[u8; 32],
    client_nonce: &[u8; 32],
    server_pubkey: &[u8; 32],
    client_sig: &[u8; 64],
) -> bool {
    if client_pubkey != expected_client_pubkey {
        return false;
    }
    let Ok(vk) = VerifyingKey::from_bytes(expected_client_pubkey) else {
        return false;
    };
    let sig = Signature::from_bytes(client_sig);
    let msg = client_handshake_transcript(server_nonce, client_nonce, server_pubkey);
    vk.verify(&msg, &sig).is_ok()
}

/// Fills a 32-byte CSPRNG nonce.
pub fn random_nonce32() -> Result<[u8; 32], String> {
    let mut buf = [0u8; 32];
    getrandom::fill(&mut buf).map_err(|e| format!("CSPRNG failed: {e}"))?;
    Ok(buf)
}

/// Generates a fresh non-zero CSPRNG `u64` identifier/nonce.
pub fn random_nonzero_u64() -> Result<u64, String> {
    let mut buf = [0u8; 8];
    for _ in 0..16 {
        getrandom::fill(&mut buf).map_err(|e| format!("CSPRNG failed: {e}"))?;
        let v = u64::from_le_bytes(buf);
        if v != 0 {
            return Ok(v);
        }
    }
    Err("CSPRNG repeatedly returned zero".to_string())
}

/// Wrapper for an `Ed25519` signing key whose `Debug` output never reveals secret bytes.
#[derive(Clone)]
pub struct RedactedSigningKey(SigningKey);

impl RedactedSigningKey {
    #[must_use]
    pub fn from_bytes(seed: &[u8; 32]) -> Self {
        Self(SigningKey::from_bytes(seed))
    }

    #[must_use]
    pub const fn inner(&self) -> &SigningKey {
        &self.0
    }

    #[must_use]
    pub fn verifying_key_bytes(&self) -> [u8; 32] {
        self.0.verifying_key().to_bytes()
    }

    /// Loads a 32-byte raw Ed25519 private key file, rejecting any other length or Unix group/other permissions.
    pub fn load_0600_file(path: &Path) -> Result<Self, String> {
        let meta = std::fs::metadata(path)
            .map_err(|e| format!("key file '{}' metadata error: {e}", path.display()))?;
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = meta.permissions().mode() & 0o777;
            if (mode & 0o077) != 0 {
                return Err(format!(
                    "key file '{}' has insecure mode {mode:#o}; expected 0600",
                    path.display()
                ));
            }
        }
        let bytes = std::fs::read(path)
            .map_err(|e| format!("key file '{}' read error: {e}", path.display()))?;
        let seed: [u8; 32] = bytes.try_into().map_err(|v: Vec<u8>| {
            format!(
                "key file '{}' has {} bytes; expected 32",
                path.display(),
                v.len()
            )
        })?;
        Ok(Self::from_bytes(&seed))
    }
}

impl fmt::Debug for RedactedSigningKey {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("RedactedSigningKey(<redacted>)")
    }
}
