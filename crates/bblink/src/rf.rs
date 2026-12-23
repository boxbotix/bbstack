// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Authenticated plain IP/UDP C2+telemetry envelope, 3-way responder-nonce session handshake,
//! and four-timestamp `LinkPing`/`LinkPong` causal `ClockSync` lifetime bound (`#168`).
//!
//! Outer UDP datagram layout (`60 B` header + `<= 383 B` unfragmented inner + `64 B` Ed25519 sig):
//! - `[0]`: `version = 1`
//! - `[1]`: `traffic_class` (`0x00 = UxsC2`, `0xFF = LinkCtrl`; retired `0x01` rejected before decode)
//! - `[2..18]`: `sender_dest_hash[16]`
//! - `[18..34]`: `target_dest_hash[16]`
//! - `[34..42]`: `session_id: u64` (LE; fresh nonzero responder nonce for active session)
//! - `[42..50]`: `seq: u64` (LE; strictly advancing per `(sender, session_id)`)
//! - `[50..58]`: `tx_mono_us: u64` (LE; sender monotonic clock at transmission)
//! - `[58..60]`: `inner_len: u16` (LE; strictly `<= 383`)
//! - `[60..60+inner_len]`: `inner_payload`
//! - `[60+inner_len..124+inner_len]`: `ed25519_sig[64]` over `b"bblink-rf-v1" || datagram[0..60+inner_len]`

use bbwire::{CLOCK_DRIFT_GUARD_US, ClockSync, MAX_CLOCK_SKEW_PPM, skew_bound_us};
use ed25519_dalek::{Signature, Signer, SigningKey, Verifier, VerifyingKey};

use crate::ipc::{
    CmdRejectReason, MAX_UXS_MAVLINK_LEN, MIN_UXS_MAVLINK_LEN, UXS_SUPERVISORY_CMD,
    UXS_TELEOP_VELOCITY, VEL_FRAME_BODY_NED, VEL_FRAME_LOCAL_NED, random_nonzero_u64,
    validate_uxs_mavlink_v2,
};

/// Maximum unfragmented inner RF frame size (`383` bytes, envelope bytes excluded).
pub const RF_MAX_INNER_LEN: usize = 383;
/// Authenticated RF envelope version (`1`).
pub const RF_VERSION: u8 = 1;
/// Outer RF header width (`60` bytes).
pub const RF_HEADER_LEN: usize = 60;
/// Trailing `Ed25519` signature width (`64` bytes).
pub const RF_SIG_LEN: usize = 64;
/// Total outer envelope bytes around `inner_payload` (`124` bytes).
pub const RF_OUTER_OVERHEAD: usize = RF_HEADER_LEN + RF_SIG_LEN;
/// Maximum complete UDP datagram payload size (`124 + 383 = 507` bytes).
pub const RF_MAX_DATAGRAM_LEN: usize = RF_OUTER_OVERHEAD + RF_MAX_INNER_LEN;

/// Domain-separation prefix signed by `Ed25519`.
pub const RF_SIG_DOMAIN: &[u8] = b"bblink-rf-v1";

/// Inner `UxsC2` RF op byte for `UxsTelemetry` (`0x04`, distinct from `0x02` velocity & `0x03` supervisory).
pub const RF_UXS_OP_TELEMETRY: u8 = 0x04;
/// Inner `UxsC2` RF op byte for vehicle-originated `CmdReject` relay (`0x05`, 5 B total).
pub const RF_UXS_OP_CMD_REJECT: u8 = 0x05;

/// Inner `LinkCtrl` (`traffic_class = 0xFF`) message types.
pub const RF_CTRL_SESSION_HELLO: u8 = 0x01;
pub const RF_CTRL_SESSION_ACK: u8 = 0x02;
pub const RF_CTRL_LINK_PING: u8 = 0x03;
pub const RF_CTRL_LINK_PONG: u8 = 0x04;
pub const RF_CTRL_SESSION_CONFIRM: u8 = 0x05;

/// RF peer `ClockSync` parameters (`max_rtt = 100 ms`, `max_slew = 1 ms`, `max_sync_age = 2 s`).
pub const RF_MAX_RTT_US: u64 = 100_000;
pub const RF_MAX_SLEW_US: u64 = 1_000;
pub const RF_MAX_SYNC_AGE_US: u64 = 2_000_000;

/// Outer traffic class byte (`0x00 = UxsC2`, `0xFF = LinkCtrl`; retired `0x01` rejected).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum TrafficClass {
    UxsC2 = 0x00,
    LinkCtrl = 0xFF,
}

impl TrafficClass {
    #[must_use]
    pub const fn from_byte(raw: u8) -> Option<Self> {
        match raw {
            0x00 => Some(Self::UxsC2),
            0xFF => Some(Self::LinkCtrl),
            _ => None,
        }
    }
}

/// Authenticated outer RF envelope header + inner payload.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RfEnvelope {
    pub traffic_class: TrafficClass,
    pub sender_dest_hash: [u8; 16],
    pub target_dest_hash: [u8; 16],
    pub session_id: u64,
    pub seq: u64,
    pub tx_mono_us: u64,
    pub inner_payload: Vec<u8>,
}

/// Outer RF envelope parse/verification errors.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RfEnvelopeError {
    Truncated,
    UnsupportedVersion(u8),
    UnknownTrafficClass(u8),
    InnerTooLarge(usize),
    LengthMismatch,
    UnknownSender,
    BadSignature,
    InvalidInner(&'static str),
}

/// Signs and encodes an [`RfEnvelope`] into its complete UDP datagram bytes (`<= 507 B`).
pub fn encode_rf_envelope(
    signing_key: &SigningKey,
    env: &RfEnvelope,
) -> Result<Vec<u8>, RfEnvelopeError> {
    if env.inner_payload.len() > RF_MAX_INNER_LEN {
        return Err(RfEnvelopeError::InnerTooLarge(env.inner_payload.len()));
    }
    let inner_len = u16::try_from(env.inner_payload.len())
        .map_err(|_| RfEnvelopeError::InnerTooLarge(env.inner_payload.len()))?;
    let mut out = Vec::with_capacity(RF_OUTER_OVERHEAD + env.inner_payload.len());
    out.push(RF_VERSION);
    out.push(env.traffic_class as u8);
    out.extend_from_slice(&env.sender_dest_hash);
    out.extend_from_slice(&env.target_dest_hash);
    out.extend_from_slice(&env.session_id.to_le_bytes());
    out.extend_from_slice(&env.seq.to_le_bytes());
    out.extend_from_slice(&env.tx_mono_us.to_le_bytes());
    out.extend_from_slice(&inner_len.to_le_bytes());
    out.extend_from_slice(&env.inner_payload);

    let mut sig_input = Vec::with_capacity(RF_SIG_DOMAIN.len() + out.len());
    sig_input.extend_from_slice(RF_SIG_DOMAIN);
    sig_input.extend_from_slice(&out);
    let sig = signing_key.sign(&sig_input);
    out.extend_from_slice(&sig.to_bytes());
    Ok(out)
}

/// Verifies `Ed25519` authentication over route, traffic class, session, sequence, timing, and
/// inner payload BEFORE decoding any inner payload bytes.
pub fn decode_rf_envelope<F>(
    datagram: &[u8],
    lookup_sender_pubkey: F,
) -> Result<RfEnvelope, RfEnvelopeError>
where
    F: FnOnce(&[u8; 16]) -> Option<[u8; 32]>,
{
    if datagram.len() < RF_OUTER_OVERHEAD || datagram.len() > RF_MAX_DATAGRAM_LEN {
        return Err(RfEnvelopeError::Truncated);
    }
    let version = datagram[0];
    if version != RF_VERSION {
        return Err(RfEnvelopeError::UnsupportedVersion(version));
    }
    let traffic_class = TrafficClass::from_byte(datagram[1])
        .ok_or(RfEnvelopeError::UnknownTrafficClass(datagram[1]))?;
    let mut sender_dest_hash = [0u8; 16];
    sender_dest_hash.copy_from_slice(&datagram[2..18]);
    let mut target_dest_hash = [0u8; 16];
    target_dest_hash.copy_from_slice(&datagram[18..34]);
    let session_id = u64::from_le_bytes(datagram[34..42].try_into().unwrap());
    let seq = u64::from_le_bytes(datagram[42..50].try_into().unwrap());
    let tx_mono_us = u64::from_le_bytes(datagram[50..58].try_into().unwrap());
    let inner_len = usize::from(u16::from_le_bytes([datagram[58], datagram[59]]));
    if inner_len > RF_MAX_INNER_LEN {
        return Err(RfEnvelopeError::InnerTooLarge(inner_len));
    }
    if datagram.len() != RF_HEADER_LEN + inner_len + RF_SIG_LEN {
        return Err(RfEnvelopeError::LengthMismatch);
    }
    let pubkey_bytes =
        lookup_sender_pubkey(&sender_dest_hash).ok_or(RfEnvelopeError::UnknownSender)?;
    let vk = VerifyingKey::from_bytes(&pubkey_bytes).map_err(|_| RfEnvelopeError::BadSignature)?;
    let sig_offset = RF_HEADER_LEN + inner_len;
    let sig_bytes: [u8; 64] = datagram[sig_offset..sig_offset + RF_SIG_LEN]
        .try_into()
        .unwrap();
    let sig = Signature::from_bytes(&sig_bytes);

    let mut sig_input = Vec::with_capacity(RF_SIG_DOMAIN.len() + sig_offset);
    sig_input.extend_from_slice(RF_SIG_DOMAIN);
    sig_input.extend_from_slice(&datagram[0..sig_offset]);
    vk.verify(&sig_input, &sig)
        .map_err(|_| RfEnvelopeError::BadSignature)?;

    Ok(RfEnvelope {
        traffic_class,
        sender_dest_hash,
        target_dest_hash,
        session_id,
        seq,
        tx_mono_us,
        inner_payload: datagram[RF_HEADER_LEN..sig_offset].to_vec(),
    })
}

/// Decoded `traffic_class = 0xFF` (`LinkCtrl`) inner payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkCtrlMsg {
    SessionHello {
        init_nonce: u64,
    },
    SessionAck {
        init_nonce: u64,
        resp_nonce: u64,
    },
    SessionConfirm {
        init_nonce: u64,
        resp_nonce: u64,
    },
    LinkPing {
        ping_seq: u32,
        t1_v: u64,
    },
    LinkPong {
        ping_seq: u32,
        t1_v: u64,
        t2_g: u64,
        t3_g: u64,
    },
}

impl LinkCtrlMsg {
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        match *self {
            Self::SessionHello { init_nonce } => {
                let mut out = Vec::with_capacity(9);
                out.push(RF_CTRL_SESSION_HELLO);
                out.extend_from_slice(&init_nonce.to_le_bytes());
                out
            }
            Self::SessionAck {
                init_nonce,
                resp_nonce,
            } => {
                let mut out = Vec::with_capacity(17);
                out.push(RF_CTRL_SESSION_ACK);
                out.extend_from_slice(&init_nonce.to_le_bytes());
                out.extend_from_slice(&resp_nonce.to_le_bytes());
                out
            }
            Self::SessionConfirm {
                init_nonce,
                resp_nonce,
            } => {
                let mut out = Vec::with_capacity(17);
                out.push(RF_CTRL_SESSION_CONFIRM);
                out.extend_from_slice(&init_nonce.to_le_bytes());
                out.extend_from_slice(&resp_nonce.to_le_bytes());
                out
            }
            Self::LinkPing { ping_seq, t1_v } => {
                let mut out = Vec::with_capacity(13);
                out.push(RF_CTRL_LINK_PING);
                out.extend_from_slice(&ping_seq.to_le_bytes());
                out.extend_from_slice(&t1_v.to_le_bytes());
                out
            }
            Self::LinkPong {
                ping_seq,
                t1_v,
                t2_g,
                t3_g,
            } => {
                let mut out = Vec::with_capacity(29);
                out.push(RF_CTRL_LINK_PONG);
                out.extend_from_slice(&ping_seq.to_le_bytes());
                out.extend_from_slice(&t1_v.to_le_bytes());
                out.extend_from_slice(&t2_g.to_le_bytes());
                out.extend_from_slice(&t3_g.to_le_bytes());
                out
            }
        }
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, RfEnvelopeError> {
        let Some(&kind) = bytes.first() else {
            return Err(RfEnvelopeError::InvalidInner("empty link_ctrl"));
        };
        match kind {
            RF_CTRL_SESSION_HELLO if bytes.len() == 9 => {
                let init_nonce = u64::from_le_bytes(bytes[1..9].try_into().unwrap());
                if init_nonce == 0 {
                    return Err(RfEnvelopeError::InvalidInner("zero init_nonce"));
                }
                Ok(Self::SessionHello { init_nonce })
            }
            RF_CTRL_SESSION_ACK if bytes.len() == 17 => {
                let init_nonce = u64::from_le_bytes(bytes[1..9].try_into().unwrap());
                let resp_nonce = u64::from_le_bytes(bytes[9..17].try_into().unwrap());
                if init_nonce == 0 || resp_nonce == 0 {
                    return Err(RfEnvelopeError::InvalidInner("zero ack nonce"));
                }
                Ok(Self::SessionAck {
                    init_nonce,
                    resp_nonce,
                })
            }
            RF_CTRL_SESSION_CONFIRM if bytes.len() == 17 => {
                let init_nonce = u64::from_le_bytes(bytes[1..9].try_into().unwrap());
                let resp_nonce = u64::from_le_bytes(bytes[9..17].try_into().unwrap());
                if init_nonce == 0 || resp_nonce == 0 {
                    return Err(RfEnvelopeError::InvalidInner("zero confirm nonce"));
                }
                Ok(Self::SessionConfirm {
                    init_nonce,
                    resp_nonce,
                })
            }
            RF_CTRL_LINK_PING if bytes.len() == 13 => Ok(Self::LinkPing {
                ping_seq: u32::from_le_bytes(bytes[1..5].try_into().unwrap()),
                t1_v: u64::from_le_bytes(bytes[5..13].try_into().unwrap()),
            }),
            RF_CTRL_LINK_PONG if bytes.len() == 29 => Ok(Self::LinkPong {
                ping_seq: u32::from_le_bytes(bytes[1..5].try_into().unwrap()),
                t1_v: u64::from_le_bytes(bytes[5..13].try_into().unwrap()),
                t2_g: u64::from_le_bytes(bytes[13..21].try_into().unwrap()),
                t3_g: u64::from_le_bytes(bytes[21..29].try_into().unwrap()),
            }),
            _ => Err(RfEnvelopeError::InvalidInner("unknown or bad link_ctrl")),
        }
    }
}

/// Decoded `traffic_class = 0x00` (`UxsC2`) inner payload.
#[derive(Debug, Clone, PartialEq)]
pub enum UxsRfMsg {
    TeleopVelocity {
        remaining_ttl_ms: u16,
        frame: u8,
        vx_m_s: f32,
        vy_m_s: f32,
        vz_m_s: f32,
        yaw_rate_rad_s: f32,
    },
    SupervisoryCmd {
        remaining_ttl_ms: u16,
        raw_cmd: u8,
        param: f32,
    },
    UxsTelemetry {
        sysid: u8,
        mavlink_frame: Vec<u8>,
    },
    CmdReject {
        sysid: u8,
        rejected_type: u8,
        rejected_cmd: u8,
        reason: CmdRejectReason,
    },
}

impl UxsRfMsg {
    pub fn encode_cmd_reject(
        sysid: u8,
        rejected_type: u8,
        rejected_cmd: u8,
        reason: CmdRejectReason,
    ) -> Result<Vec<u8>, RfEnvelopeError> {
        if rejected_type != UXS_TELEOP_VELOCITY && rejected_type != UXS_SUPERVISORY_CMD {
            return Err(RfEnvelopeError::InvalidInner("invalid cmd_reject type"));
        }
        Ok(vec![
            RF_UXS_OP_CMD_REJECT,
            sysid,
            rejected_type,
            rejected_cmd,
            reason as u8,
        ])
    }

    pub fn encode_telemetry(sysid: u8, mavlink_frame: &[u8]) -> Result<Vec<u8>, RfEnvelopeError> {
        if !validate_uxs_mavlink_v2(mavlink_frame, sysid) {
            return Err(RfEnvelopeError::InvalidInner("invalid uxs telemetry"));
        }
        let mut out = Vec::with_capacity(2 + mavlink_frame.len());
        out.push(RF_UXS_OP_TELEMETRY);
        out.push(sysid);
        out.extend_from_slice(mavlink_frame);
        Ok(out)
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, RfEnvelopeError> {
        let Some(&op) = bytes.first() else {
            return Err(RfEnvelopeError::InvalidInner("empty uxs_c2"));
        };
        match op {
            UXS_TELEOP_VELOCITY if bytes.len() == 20 => {
                let remaining_ttl_ms = u16::from_le_bytes([bytes[1], bytes[2]]);
                let frame = bytes[3];
                let vx_m_s = f32::from_le_bytes(bytes[4..8].try_into().unwrap());
                let vy_m_s = f32::from_le_bytes(bytes[8..12].try_into().unwrap());
                let vz_m_s = f32::from_le_bytes(bytes[12..16].try_into().unwrap());
                let yaw_rate_rad_s = f32::from_le_bytes(bytes[16..20].try_into().unwrap());
                if remaining_ttl_ms == 0
                    || remaining_ttl_ms > 300
                    || (frame != VEL_FRAME_LOCAL_NED && frame != VEL_FRAME_BODY_NED)
                    || !vx_m_s.is_finite()
                    || !vy_m_s.is_finite()
                    || !vz_m_s.is_finite()
                    || !yaw_rate_rad_s.is_finite()
                {
                    return Err(RfEnvelopeError::InvalidInner("invalid rf velocity"));
                }
                Ok(Self::TeleopVelocity {
                    remaining_ttl_ms,
                    frame,
                    vx_m_s,
                    vy_m_s,
                    vz_m_s,
                    yaw_rate_rad_s,
                })
            }
            UXS_SUPERVISORY_CMD if bytes.len() == 8 => {
                let remaining_ttl_ms = u16::from_le_bytes([bytes[1], bytes[2]]);
                let raw_cmd = bytes[3];
                let param = f32::from_le_bytes(bytes[4..8].try_into().unwrap());
                if remaining_ttl_ms == 0 || remaining_ttl_ms > 2_000 || !param.is_finite() {
                    return Err(RfEnvelopeError::InvalidInner("invalid rf supervisory"));
                }
                Ok(Self::SupervisoryCmd {
                    remaining_ttl_ms,
                    raw_cmd,
                    param,
                })
            }
            RF_UXS_OP_TELEMETRY
                if bytes.len() >= 2 + MIN_UXS_MAVLINK_LEN
                    && bytes.len() <= 2 + MAX_UXS_MAVLINK_LEN =>
            {
                let sysid = bytes[1];
                let mavlink_frame = &bytes[2..];
                if !validate_uxs_mavlink_v2(mavlink_frame, sysid) {
                    return Err(RfEnvelopeError::InvalidInner("invalid rf telemetry frame"));
                }
                Ok(Self::UxsTelemetry {
                    sysid,
                    mavlink_frame: mavlink_frame.to_vec(),
                })
            }
            RF_UXS_OP_CMD_REJECT if bytes.len() == 5 => {
                let sysid = bytes[1];
                let rejected_type = bytes[2];
                let rejected_cmd = bytes[3];
                if rejected_type != UXS_TELEOP_VELOCITY && rejected_type != UXS_SUPERVISORY_CMD {
                    return Err(RfEnvelopeError::InvalidInner("invalid rf cmd_reject type"));
                }
                let reason = CmdRejectReason::from_byte(bytes[4]).ok_or(
                    RfEnvelopeError::InvalidInner("invalid rf cmd_reject reason"),
                )?;
                Ok(Self::CmdReject {
                    sysid,
                    rejected_type,
                    rejected_cmd,
                    reason,
                })
            }
            _ => Err(RfEnvelopeError::InvalidInner("unknown or bad uxs_c2")),
        }
    }
}

/// Causal four-timestamp ground-minus-vehicle clock bound wrapping `bbwire::ClockSync`.
///
/// Tracks the latest accepted `(t1_v, t4_v, sample_max = t2_g - t1_v)` so ground time at vehicle
/// receipt `rx_v` is bounded from `t1_v` through `rx_v` using the causal upper sample plus
/// `CLOCK_DRIFT_GUARD_US` and worst-case `MAX_CLOCK_SKEW_PPM` skew, and positive remaining ground
/// time converts down to a conservative vehicle duration at maximum relative clock rate.
#[derive(Debug, Clone)]
pub struct PeerClockBound {
    sync: ClockSync,
    max_sync_age_us: u64,
    accepted_t1_v: Option<u64>,
    inflight: [Option<(u32, u64)>; 8],
    next_ping_seq: u32,
}

impl Default for PeerClockBound {
    fn default() -> Self {
        Self::new(RF_MAX_RTT_US, RF_MAX_SLEW_US, RF_MAX_SYNC_AGE_US)
    }
}

impl PeerClockBound {
    #[must_use]
    pub const fn new(max_rtt_us: u64, max_slew_us: u64, max_sync_age_us: u64) -> Self {
        Self {
            sync: ClockSync::new(max_rtt_us, max_slew_us),
            max_sync_age_us,
            accepted_t1_v: None,
            inflight: [None; 8],
            next_ping_seq: 1,
        }
    }

    pub fn reset(&mut self) {
        self.sync.clear_lock();
        self.accepted_t1_v = None;
        self.inflight = [None; 8];
    }

    /// Registers an outbound `LinkPing` at `t1_v` and returns `(ping_seq, t1_v)`.
    pub fn record_ping(&mut self, t1_v: u64) -> (u32, u64) {
        let seq = self.next_ping_seq;
        self.next_ping_seq = self.next_ping_seq.wrapping_add(1);
        if self.next_ping_seq == 0 {
            self.next_ping_seq = 1;
        }
        let slot = (seq as usize) % self.inflight.len();
        self.inflight[slot] = Some((seq, t1_v));
        (seq, t1_v)
    }

    /// Processes a matching authenticated `LinkPong` received at `t4_v`; returns `true` if
    /// accepted into `ClockSync` (updating `accepted_t1_v`).
    pub fn observe_pong(
        &mut self,
        ping_seq: u32,
        t1_v: u64,
        t2_g: u64,
        t3_g: u64,
        t4_v: u64,
    ) -> bool {
        let mut matched = false;
        for entry in &mut self.inflight {
            if *entry == Some((ping_seq, t1_v)) {
                *entry = None;
                matched = true;
                break;
            }
        }
        if !matched {
            return false;
        }
        if self.sync.observe(t1_v, t2_g, t3_g, t4_v).is_ok() {
            self.accepted_t1_v = Some(t1_v);
            true
        } else {
            false
        }
    }

    /// Directly ingests a validated `(t1_v, t2_g, t3_g, t4_v)` sample (test helper / direct sync).
    pub fn observe_sample(&mut self, t1_v: u64, t2_g: u64, t3_g: u64, t4_v: u64) -> bool {
        if self.sync.observe(t1_v, t2_g, t3_g, t4_v).is_ok() {
            self.accepted_t1_v = Some(t1_v);
            true
        } else {
            false
        }
    }

    #[must_use]
    pub fn is_locked_at(&self, now_v: u64) -> bool {
        let Some(t1_v) = self.accepted_t1_v else {
            return false;
        };
        let Some(t4_v) = self.sync.last_accepted_t4_us() else {
            return false;
        };
        self.sync.is_locked()
            && now_v >= t1_v
            && now_v
                .checked_sub(t4_v)
                .is_some_and(|age| age <= self.max_sync_age_us)
    }

    #[must_use]
    pub const fn last_rtt_us(&self) -> Option<u64> {
        self.sync.last_rtt_us()
    }

    /// Computes the conservative absolute vehicle monotonic deadline (`deadline_v_us`) for an
    /// authenticated ground command signed at `tx_g` with `remaining_ttl_ms` received at `rx_v`.
    ///
    /// Exact formula per approved Decision 2A:
    /// 1. Require locked fresh sync (`rx_v >= t1_v`, `rx_v - t4_v <= max_sync_age_us`) and
    ///    `1 <= remaining_ttl_ms <= max_ttl_ms`.
    /// 2. `g_upper_at_rx = rx_v + sample_max + CLOCK_DRIFT_GUARD_US + skew_bound_us(rx_v - t1_v)`
    ///    where `sample_max = t2_g - t1_v` is the causal upper ground-minus-vehicle sample bound
    ///    originating at `t1_v`.
    /// 3. `t_deadline_g = tx_g + remaining_ttl_ms * 1000`; reject if `g_upper_at_rx >= t_deadline_g`.
    /// 4. Convert positive `rem_g_us = t_deadline_g - g_upper_at_rx` to a lower bound on vehicle
    ///    duration at max relative clock rate (`1 + MAX_CLOCK_SKEW_PPM / 1_000_000`), rounding down:
    ///    `rem_v_us = floor(rem_g_us * 1_000_000 / (1_000_000 + MAX_CLOCK_SKEW_PPM))`.
    /// 5. Reject if `rem_v_us == 0`; return `Some(rx_v + rem_v_us)`.
    #[must_use]
    pub fn bound_command_deadline_v(
        &self,
        tx_g: u64,
        remaining_ttl_ms: u16,
        max_ttl_ms: u16,
        rx_v: u64,
    ) -> Option<u64> {
        if remaining_ttl_ms == 0 || remaining_ttl_ms > max_ttl_ms {
            return None;
        }
        if !self.is_locked_at(rx_v) {
            return None;
        }
        let t1_v = self.accepted_t1_v?;
        let (_, sample_max) = self.sync.sample_offset_bounds_us()?;
        let span_from_t1 = rx_v.checked_sub(t1_v)?;
        let skew_from_t1 = skew_bound_us(span_from_t1);

        let g_upper_at_rx = i128::from(rx_v)
            + i128::from(sample_max)
            + i128::from(CLOCK_DRIFT_GUARD_US)
            + i128::from(skew_from_t1);
        let t_deadline_g = i128::from(tx_g) + i128::from(remaining_ttl_ms) * 1_000;
        if g_upper_at_rx >= t_deadline_g {
            return None;
        }
        let rem_g_us = u128::try_from(t_deadline_g - g_upper_at_rx).ok()?;
        let denom = 1_000_000u128 + u128::from(MAX_CLOCK_SKEW_PPM);
        let rem_v_us = (rem_g_us.checked_mul(1_000_000)?) / denom;
        if rem_v_us == 0 {
            return None;
        }
        let rem_v_u64 = u64::try_from(rem_v_us).ok()?;
        rx_v.checked_add(rem_v_u64)
    }
}

/// Authenticated 3-way responder-nonce RF peer session state machine.
///
/// - Initiator sends `SessionHello { init_nonce }`.
/// - Responder allocates fresh nonzero `resp_nonce`, stores `pending_responder = Some((init_nonce, resp_nonce))`
///   WITHOUT disturbing `active_session_id`, and replies `SessionAck { init_nonce, resp_nonce }`.
/// - Initiator checks `Ack.init_nonce == pending_init_nonce`, commits `active_session_id = resp_nonce`
///   ONCE (clearing `pending_init_nonce`), and sends `SessionConfirm { init_nonce, resp_nonce }`.
/// - Responder checks `Confirm == pending_responder`, commits `active_session_id = resp_nonce` ONCE
///   (clearing `pending_responder`). Duplicate `Confirm` sees `pending_responder == None` and never
///   resets `last_rx_seq`, `tx_seq`, or `clock`.
#[derive(Debug, Clone)]
pub struct RfPeerSession {
    local_dest_hash: [u8; 16],
    peer_dest_hash: [u8; 16],
    active_session_id: Option<u64>,
    tx_seq: u64,
    last_rx_seq: u64,
    pending_init_nonce: Option<u64>,
    pending_init_sent_us: Option<u64>,
    pending_responder: Option<(u64, u64)>,
    pub clock: PeerClockBound,
}

/// Outcome of handling an authenticated `LinkCtrlMsg` on [`RfPeerSession`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LinkCtrlOutcome {
    /// Optional immediate reply envelope to send back to peer.
    pub reply: Option<RfEnvelope>,
    /// `true` iff a brand-new `session_id` was committed (caller MUST invalidate peer COP reassembly).
    pub session_committed: bool,
    /// `true` iff a valid `LinkPong` updated `ClockSync`.
    pub clock_updated: bool,
}

impl RfPeerSession {
    #[must_use]
    pub fn new(local_dest_hash: [u8; 16], peer_dest_hash: [u8; 16]) -> Self {
        Self {
            local_dest_hash,
            peer_dest_hash,
            active_session_id: None,
            tx_seq: 0,
            last_rx_seq: 0,
            pending_init_nonce: None,
            pending_init_sent_us: None,
            pending_responder: None,
            clock: PeerClockBound::default(),
        }
    }

    /// Resets an unresponsive or failed session so the initiator can negotiate a brand-new
    /// 3-way session without ever reopening stale sequence or clock state.
    pub fn reset_for_rehandshake(&mut self) {
        self.active_session_id = None;
        self.tx_seq = 0;
        self.last_rx_seq = 0;
        self.pending_init_nonce = None;
        self.pending_init_sent_us = None;
        self.clock.reset();
    }

    /// Initiates a fresh 3-way handshake only if no session is active and either no handshake is
    /// pending or the previous `SessionHello` has waited at least `retry_interval_us` (allowing
    /// full round-trips across high-latency RF links without invalidating in-flight `Ack`s).
    pub fn maybe_start_handshake(
        &mut self,
        now_us: u64,
        retry_interval_us: u64,
    ) -> Result<Option<RfEnvelope>, String> {
        if self.active_session_id.is_some() {
            return Ok(None);
        }
        if self.pending_init_nonce.is_some()
            && self
                .pending_init_sent_us
                .is_some_and(|sent| now_us.saturating_sub(sent) < retry_interval_us)
        {
            return Ok(None);
        }
        self.start_handshake(now_us).map(Some)
    }

    #[must_use]
    pub const fn active_session_id(&self) -> Option<u64> {
        self.active_session_id
    }

    #[must_use]
    pub const fn last_rx_seq(&self) -> u64 {
        self.last_rx_seq
    }

    #[must_use]
    pub const fn tx_seq(&self) -> u64 {
        self.tx_seq
    }

    /// Initiates a fresh 3-way handshake by generating a nonzero `init_nonce` and building `SessionHello`.
    pub fn start_handshake(&mut self, tx_mono_us: u64) -> Result<RfEnvelope, String> {
        let init_nonce = random_nonzero_u64()?;
        Ok(self.start_handshake_with_nonce(init_nonce, tx_mono_us))
    }

    /// Deterministic handshake initiation with caller-supplied nonzero `init_nonce`.
    #[must_use]
    pub fn start_handshake_with_nonce(&mut self, init_nonce: u64, tx_mono_us: u64) -> RfEnvelope {
        assert!(init_nonce != 0, "init_nonce must be nonzero");
        self.pending_init_nonce = Some(init_nonce);
        self.pending_init_sent_us = Some(tx_mono_us);
        RfEnvelope {
            traffic_class: TrafficClass::LinkCtrl,
            sender_dest_hash: self.local_dest_hash,
            target_dest_hash: self.peer_dest_hash,
            session_id: 0,
            seq: 0,
            tx_mono_us,
            inner_payload: LinkCtrlMsg::SessionHello { init_nonce }.encode(),
        }
    }

    /// Builds an outbound authenticated data/ping envelope on the active session with strictly
    /// advancing `seq`, or returns `None` if no session is active yet.
    pub fn build_active_envelope(
        &mut self,
        traffic_class: TrafficClass,
        tx_mono_us: u64,
        inner_payload: Vec<u8>,
    ) -> Option<RfEnvelope> {
        let session_id = self.active_session_id?;
        self.tx_seq = self.tx_seq.checked_add(1)?;
        Some(RfEnvelope {
            traffic_class,
            sender_dest_hash: self.local_dest_hash,
            target_dest_hash: self.peer_dest_hash,
            session_id,
            seq: self.tx_seq,
            tx_mono_us,
            inner_payload,
        })
    }

    /// Builds an outbound `LinkPing` envelope on the active session and records `(ping_seq, t1_v)`.
    pub fn build_link_ping(&mut self, t1_v: u64) -> Option<RfEnvelope> {
        let session_id = self.active_session_id?;
        self.tx_seq = self.tx_seq.checked_add(1)?;
        let (ping_seq, _) = self.clock.record_ping(t1_v);
        Some(RfEnvelope {
            traffic_class: TrafficClass::LinkCtrl,
            sender_dest_hash: self.local_dest_hash,
            target_dest_hash: self.peer_dest_hash,
            session_id,
            seq: self.tx_seq,
            tx_mono_us: t1_v,
            inner_payload: LinkCtrlMsg::LinkPing { ping_seq, t1_v }.encode(),
        })
    }

    /// Validates route, active `session_id`, and strictly advancing `seq` for an inbound data
    /// (`UxsC2` or `CopSync`) envelope; advances `last_rx_seq` iff accepted.
    pub fn accept_data_envelope(&mut self, env: &RfEnvelope) -> bool {
        if env.sender_dest_hash != self.peer_dest_hash
            || env.target_dest_hash != self.local_dest_hash
        {
            return false;
        }
        let Some(active) = self.active_session_id else {
            return false;
        };
        if env.session_id != active || env.seq <= self.last_rx_seq {
            return false;
        }
        self.last_rx_seq = env.seq;
        true
    }

    /// Handles an authenticated `TrafficClass::LinkCtrl` envelope from this peer at `rx_now_us`.
    pub fn handle_link_ctrl(
        &mut self,
        env: &RfEnvelope,
        rx_now_us: u64,
        resp_nonce_override: Option<u64>,
    ) -> Result<LinkCtrlOutcome, String> {
        if env.traffic_class != TrafficClass::LinkCtrl
            || env.sender_dest_hash != self.peer_dest_hash
            || env.target_dest_hash != self.local_dest_hash
        {
            return Ok(LinkCtrlOutcome {
                reply: None,
                session_committed: false,
                clock_updated: false,
            });
        }
        let Ok(msg) = LinkCtrlMsg::decode(&env.inner_payload) else {
            return Ok(LinkCtrlOutcome {
                reply: None,
                session_committed: false,
                clock_updated: false,
            });
        };

        match msg {
            LinkCtrlMsg::SessionHello { init_nonce } => {
                // Replayed Hello never replaces active_session_id by itself; stage pending exchange.
                let resp_nonce = match resp_nonce_override {
                    Some(n) if n != 0 => n,
                    _ => random_nonzero_u64()?,
                };
                self.pending_responder = Some((init_nonce, resp_nonce));
                let reply = RfEnvelope {
                    traffic_class: TrafficClass::LinkCtrl,
                    sender_dest_hash: self.local_dest_hash,
                    target_dest_hash: self.peer_dest_hash,
                    session_id: resp_nonce,
                    seq: 0,
                    tx_mono_us: rx_now_us,
                    inner_payload: LinkCtrlMsg::SessionAck {
                        init_nonce,
                        resp_nonce,
                    }
                    .encode(),
                };
                Ok(LinkCtrlOutcome {
                    reply: Some(reply),
                    session_committed: false,
                    clock_updated: false,
                })
            }
            LinkCtrlMsg::SessionAck {
                init_nonce,
                resp_nonce,
            } => {
                if env.session_id != resp_nonce || self.pending_init_nonce != Some(init_nonce) {
                    return Ok(LinkCtrlOutcome {
                        reply: None,
                        session_committed: false,
                        clock_updated: false,
                    });
                }
                // Commit pending initiator exchange exactly once.
                self.pending_init_nonce = None;
                self.pending_init_sent_us = None;
                self.commit_session(resp_nonce);
                let reply = RfEnvelope {
                    traffic_class: TrafficClass::LinkCtrl,
                    sender_dest_hash: self.local_dest_hash,
                    target_dest_hash: self.peer_dest_hash,
                    session_id: resp_nonce,
                    seq: 0,
                    tx_mono_us: rx_now_us,
                    inner_payload: LinkCtrlMsg::SessionConfirm {
                        init_nonce,
                        resp_nonce,
                    }
                    .encode(),
                };
                Ok(LinkCtrlOutcome {
                    reply: Some(reply),
                    session_committed: true,
                    clock_updated: false,
                })
            }
            LinkCtrlMsg::SessionConfirm {
                init_nonce,
                resp_nonce,
            } => {
                // Commit only the current pending exchange once; duplicate Confirm never resets state.
                if env.session_id != resp_nonce
                    || self.pending_responder != Some((init_nonce, resp_nonce))
                {
                    return Ok(LinkCtrlOutcome {
                        reply: None,
                        session_committed: false,
                        clock_updated: false,
                    });
                }
                self.pending_responder = None;
                self.commit_session(resp_nonce);
                Ok(LinkCtrlOutcome {
                    reply: None,
                    session_committed: true,
                    clock_updated: false,
                })
            }
            LinkCtrlMsg::LinkPing { ping_seq, t1_v } => {
                if !self.accept_data_envelope(env) {
                    return Ok(LinkCtrlOutcome {
                        reply: None,
                        session_committed: false,
                        clock_updated: false,
                    });
                }
                let t2_g = rx_now_us;
                let t3_g = rx_now_us;
                let reply = self.build_active_envelope(
                    TrafficClass::LinkCtrl,
                    t3_g,
                    LinkCtrlMsg::LinkPong {
                        ping_seq,
                        t1_v,
                        t2_g,
                        t3_g,
                    }
                    .encode(),
                );
                Ok(LinkCtrlOutcome {
                    reply,
                    session_committed: false,
                    clock_updated: false,
                })
            }
            LinkCtrlMsg::LinkPong {
                ping_seq,
                t1_v,
                t2_g,
                t3_g,
            } => {
                if !self.accept_data_envelope(env) {
                    return Ok(LinkCtrlOutcome {
                        reply: None,
                        session_committed: false,
                        clock_updated: false,
                    });
                }
                let updated = self
                    .clock
                    .observe_pong(ping_seq, t1_v, t2_g, t3_g, rx_now_us);
                Ok(LinkCtrlOutcome {
                    reply: None,
                    session_committed: false,
                    clock_updated: updated,
                })
            }
        }
    }

    fn commit_session(&mut self, session_id: u64) {
        self.active_session_id = Some(session_id);
        self.tx_seq = 0;
        self.last_rx_seq = 0;
        self.clock.reset();
    }
}
