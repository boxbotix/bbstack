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
/// Maximum IPC payload length (`1 B` sysid + `280 B` MAVLink v2 `UxsTelemetry` = `281` bytes).
pub const IPC_MAX_PAYLOAD_LEN: usize = 281;
/// Mutual `Ed25519` handshake completion timeout (`2_000 ms`).
pub const IPC_HANDSHAKE_TIMEOUT_MS: u64 = 2_000;

/// Channel IDs in IPC header byte `1` (`0x00=uxs`, `0xFF=control`; retired `0x01` rejected).
pub const CH_UXS: u8 = 0x00;
pub const CH_CONTROL: u8 = 0xFF;

/// Flags in IPC header byte `3` (`0x00` required on all channels).
pub const FLAG_NONE: u8 = 0x00;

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

/// Zero destination hash (forbidden in all vehicle routes and `LinkState` frames).
pub const ZERO_DEST_HASH: [u8; 16] = [0u8; 16];

/// Handshake domain-separation prefixes.
pub const HANDSHAKE_SRV_DOMAIN: &[u8] = b"bblink-ipc-v1-srv";
pub const HANDSHAKE_CLI_DOMAIN: &[u8] = b"bblink-ipc-v1-cli";

/// Link tier byte encoded in `17 B` `0x05 LinkState` (`2=MeshHighRate`, `0xFF=Unavailable`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum IpcLinkTier {
    MeshHighRate = 2,
    Unavailable = 0xFF,
}

impl IpcLinkTier {
    #[must_use]
    pub const fn from_byte(raw: u8) -> Option<Self> {
        match raw {
            2 => Some(Self::MeshHighRate),
            0xFF => Some(Self::Unavailable),
            _ => None,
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
        ),
        IpcRole::GroundClient => matches!(
            (channel, msg_type),
            (
                CH_CONTROL,
                CTRL_CHALLENGE | CTRL_READY | CTRL_LINK_STATE | CTRL_CMD_REJECT
            ) | (CH_UXS, UXS_TELEMETRY)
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
        } => {
            if *dest_hash == ZERO_DEST_HASH {
                return Err(IpcFrameError::InvalidFieldValue("dest_hash"));
            }
            payload.extend_from_slice(dest_hash);
            payload.push(*link_tier as u8);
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
            )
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
            if payload.len() != 17 {
                return Err(len_err());
            }
            let mut dest_hash = [0u8; 16];
            dest_hash.copy_from_slice(&payload[0..16]);
            if dest_hash == ZERO_DEST_HASH {
                return Err(IpcFrameError::InvalidFieldValue("dest_hash"));
            }
            let link_tier = IpcLinkTier::from_byte(payload[16])
                .ok_or(IpcFrameError::InvalidFieldValue("link_tier"))?;
            Ok(IpcFrame::LinkState {
                dest_hash,
                link_tier,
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
        _ => Err(IpcFrameError::UnknownMsgType {
            channel: hdr.channel,
            msg_type: hdr.msg_type,
        }),
    }
}

/// Connection phase governing which IPC headers are permitted before payload bytes are read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IpcPhase {
    AwaitHello,
    AwaitChallenge,
    AwaitAuth,
    AwaitReady,
    Established,
}

/// Validates an IPC frame's `(channel, msg_type, payload_len)` against the receiving role and
/// connection phase BEFORE reading payload bytes from the socket, so malformed or premature
/// headers close the stream immediately instead of hanging waiting for a body.
pub fn validate_header_for_role_phase(
    receiver_role: IpcRole,
    phase: IpcPhase,
    hdr: IpcHeader,
) -> Result<(), IpcFrameError> {
    let len = usize::from(hdr.payload_len);
    let len_err = || IpcFrameError::InvalidPayloadLength {
        channel: hdr.channel,
        msg_type: hdr.msg_type,
        len,
    };
    let dir_err = || IpcFrameError::WrongDirection {
        channel: hdr.channel,
        msg_type: hdr.msg_type,
    };

    match phase {
        IpcPhase::AwaitHello => {
            if !matches!(
                receiver_role,
                IpcRole::GroundServer | IpcRole::VehicleServer
            ) {
                return Err(dir_err());
            }
            if hdr.channel != CH_CONTROL || hdr.msg_type != CTRL_HELLO {
                return Err(dir_err());
            }
            if len != 64 {
                return Err(len_err());
            }
            Ok(())
        }
        IpcPhase::AwaitChallenge => {
            if !matches!(
                receiver_role,
                IpcRole::GroundClient | IpcRole::VehicleClient
            ) {
                return Err(dir_err());
            }
            if hdr.channel != CH_CONTROL || hdr.msg_type != CTRL_CHALLENGE {
                return Err(dir_err());
            }
            if len != 128 {
                return Err(len_err());
            }
            Ok(())
        }
        IpcPhase::AwaitAuth => {
            if !matches!(
                receiver_role,
                IpcRole::GroundServer | IpcRole::VehicleServer
            ) {
                return Err(dir_err());
            }
            if hdr.channel != CH_CONTROL || hdr.msg_type != CTRL_AUTH {
                return Err(dir_err());
            }
            if len != 64 {
                return Err(len_err());
            }
            Ok(())
        }
        IpcPhase::AwaitReady => {
            if !matches!(
                receiver_role,
                IpcRole::GroundClient | IpcRole::VehicleClient
            ) {
                return Err(dir_err());
            }
            if hdr.channel != CH_CONTROL || hdr.msg_type != CTRL_READY {
                return Err(dir_err());
            }
            if len != 0 {
                return Err(len_err());
            }
            Ok(())
        }
        IpcPhase::Established => match (receiver_role, hdr.channel, hdr.msg_type) {
            (IpcRole::GroundServer, CH_UXS, UXS_TELEOP_VELOCITY)
            | (IpcRole::VehicleClient, CH_UXS, UXS_TELEOP_VELOCITY) => {
                if len != 34 {
                    return Err(len_err());
                }
                Ok(())
            }
            (IpcRole::GroundServer, CH_UXS, UXS_SUPERVISORY_CMD)
            | (IpcRole::VehicleClient, CH_UXS, UXS_SUPERVISORY_CMD) => {
                if len != 22 {
                    return Err(len_err());
                }
                Ok(())
            }
            (IpcRole::GroundClient, CH_CONTROL, CTRL_LINK_STATE)
            | (IpcRole::VehicleClient, CH_CONTROL, CTRL_LINK_STATE) => {
                if len != 17 {
                    return Err(len_err());
                }
                Ok(())
            }
            (IpcRole::GroundClient, CH_CONTROL, CTRL_CMD_REJECT)
            | (IpcRole::VehicleServer, CH_CONTROL, CTRL_CMD_REJECT) => {
                if len != 4 {
                    return Err(len_err());
                }
                Ok(())
            }
            (IpcRole::GroundClient, CH_UXS, UXS_TELEMETRY)
            | (IpcRole::VehicleServer, CH_UXS, UXS_TELEMETRY) => {
                if !(1 + MIN_UXS_MAVLINK_LEN..=1 + MAX_UXS_MAVLINK_LEN).contains(&len) {
                    return Err(len_err());
                }
                Ok(())
            }
            (
                _,
                CH_CONTROL,
                CTRL_HELLO | CTRL_CHALLENGE | CTRL_AUTH | CTRL_READY | CTRL_LINK_STATE
                | CTRL_CMD_REJECT,
            )
            | (_, CH_UXS, UXS_TELEMETRY | UXS_TELEOP_VELOCITY | UXS_SUPERVISORY_CMD) => {
                Err(dir_err())
            }
            _ => Err(IpcFrameError::UnknownMsgType {
                channel: hdr.channel,
                msg_type: hdr.msg_type,
            }),
        },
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

#[inline]
const fn mavlink_crc16_accumulate(b: u8, crc: u16) -> u16 {
    let mut tmp = b ^ (crc as u8);
    tmp ^= tmp << 4;
    let tmp16 = tmp as u16;
    (crc >> 8) ^ (tmp16 << 8) ^ (tmp16 << 3) ^ (tmp16 >> 4)
}

#[must_use]
fn mavlink_crc16_mcrf4xx(header_and_payload: &[u8], crc_extra: u8) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in header_and_payload {
        crc = mavlink_crc16_accumulate(b, crc);
    }
    mavlink_crc16_accumulate(crc_extra, crc)
}

const fn uxs_telemetry_mavlink_spec(msg_id: u32) -> Option<(u8, usize)> {
    match msg_id {
        0 => Some((50, 9)),    // #0 HEARTBEAT
        1 => Some((124, 43)),  // #1 SYS_STATUS
        31 => Some((246, 48)), // #31 ATTITUDE_QUATERNION
        32 => Some((185, 28)), // #32 LOCAL_POSITION_NED
        33 => Some((104, 28)), // #33 GLOBAL_POSITION_INT
        77 => Some((143, 10)), // #77 COMMAND_ACK
        253 => Some((83, 54)), // #253 STATUSTEXT
        _ => None,
    }
}

/// Validates a `0xB1` vehicle `#0 HEARTBEAT` payload (zero-extended to 9 bytes):
/// magic `0xB1`, `link_tier` in `0..=3`, `domain` in `0..=4`, `companion_mode` in `0..=5`,
/// `control_authority` in `0..=3`, `MAV_AUTOPILOT_GENERIC (0)`, `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED`,
/// and matching `MAV_TYPE`.
#[must_use]
fn validate_0xb1_heartbeat_payload(payload: &[u8]) -> bool {
    let mut full = [0u8; 9];
    full[..payload.len()].copy_from_slice(payload);
    let custom_mode = u32::from_le_bytes([full[0], full[1], full[2], full[3]]);
    let mav_type = full[4];
    let autopilot = full[5];
    let base_mode = full[6];
    let [magic, tier_and_flags, domain_and_mode, auth_raw] = custom_mode.to_be_bytes();
    if magic != 0xB1 {
        return false;
    }
    let tier_raw = tier_and_flags >> 4;
    let domain_raw = domain_and_mode >> 4;
    let mode_raw = domain_and_mode & 0x0F;
    if tier_raw > 3 || domain_raw > 4 || mode_raw > 5 || auth_raw > 3 {
        return false;
    }
    if autopilot != 0 || (base_mode & 0x01) == 0 {
        return false;
    }
    let expected_mav_type = match domain_raw {
        0 => 2,     // MAV_TYPE_QUADROTOR
        1 => 10,    // MAV_TYPE_GROUND_ROVER
        2 => 11,    // MAV_TYPE_SURFACE_BOAT
        3 | 4 => 0, // MAV_TYPE_GENERIC (Biped / Quadruped)
        _ => return false,
    };
    mav_type == expected_mav_type
}

/// Validates a MAVLink v2 frame for `0x01 UxsTelemetry`:
/// - Length in `12..=280`, magic `0xFD`, incompat flags `0x00` or `0x01`, exact framed length
/// - Sender `sysid` matches `expected_sysid` (`1..=254`) and `compid != 0`
/// - Message ID is inside the closed `0xB1` outbound telemetry subset (`#0, #1, #31, #32, #33, #77, #253`)
///   with `payload_len <= max_payload_len`
/// - ITU-T X.25 `CRC-16/MCRF4XX` + `CRC_EXTRA` matches the frame trailer
/// - `#0 HEARTBEAT` conforms to the `0xB1` custom-mode and `MAV_TYPE`/`MAV_AUTOPILOT` contract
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
    if frame[5] != expected_sysid || frame[6] == 0 {
        return false;
    }
    if frame[8] != 0 || frame[9] != 0 {
        return false;
    }
    let msg_id = u32::from(frame[7]);
    let Some((crc_extra, max_payload_len)) = uxs_telemetry_mavlink_spec(msg_id) else {
        return false;
    };
    if payload_len == 0 || payload_len > max_payload_len {
        return false;
    }
    let crc_offset = 10 + payload_len;
    let got_crc = u16::from_le_bytes([frame[crc_offset], frame[crc_offset + 1]]);
    let expected_crc = mavlink_crc16_mcrf4xx(&frame[1..crc_offset], crc_extra);
    if got_crc != expected_crc {
        return false;
    }
    let payload = &frame[10..crc_offset];
    match msg_id {
        0 => validate_0xb1_heartbeat_payload(payload),
        1 => {
            let mut full = [0u8; 43];
            full[..payload.len()].copy_from_slice(payload);
            u16::from_le_bytes([full[12], full[13]]) <= 1000
        }
        253 => {
            let mut full = [0u8; 54];
            full[..payload.len()].copy_from_slice(payload);
            let text_slice = &full[1..51];
            let end = text_slice.iter().position(|&b| b == 0).unwrap_or(50);
            core::str::from_utf8(&text_slice[..end]).is_ok()
        }
        _ => true,
    }
}

/// Parses a fixed-width lowercase/uppercase hex string (`2 * N` hex digits) into `[u8; N]`.
pub fn parse_hex_bytes<const N: usize>(hex: &str, label: &str) -> Result<[u8; N], String> {
    let trimmed = hex.trim();
    if trimmed.len() != 2 * N {
        return Err(format!(
            "{label} must be {} hex characters (got {})",
            2 * N,
            trimmed.len()
        ));
    }
    let mut out = [0u8; N];
    let bytes = trimmed.as_bytes();
    for i in 0..N {
        let hi = hex_nibble(bytes[2 * i])
            .ok_or_else(|| format!("invalid hex character in {label} at {}", 2 * i))?;
        let lo = hex_nibble(bytes[2 * i + 1])
            .ok_or_else(|| format!("invalid hex character in {label} at {}", 2 * i + 1))?;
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
