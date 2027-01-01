// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::{CompanionFrame, McuFrame, WIRE_PROTOCOL_VERSION, WIRE_SCHEMA_HASH, WireDirection};
use crc::{CRC_32_ISCSI, Crc};
use serde::Serialize;
use serde::de::DeserializeOwned;

const WIRE_CRC32: Crc<u32> = Crc::<u32>::new(&CRC_32_ISCSI);

/// Fixed pre-deserialize raw header length (`[version: u8, direction: u8, schema_hash_le: [u8; 4]]`).
pub const WIRE_HEADER_LEN: usize = 6;

/// Trailing Castagnoli `CRC-32C` length in bytes.
pub const WIRE_CRC_LEN: usize = 4;

/// Maximum `postcard`-serialized frame payload length accepted by the encoder so that
/// `WIRE_HEADER_LEN + MAX_RAW_PAYLOAD_LEN + WIRE_CRC_LEN == 254` (`<= 255` COBS bytes + `0x00` = `256`).
pub const MAX_RAW_PAYLOAD_LEN: usize = 244;

/// Maximum unstuffed byte length (`6` header + `244` payload + `4` CRC-32C = `254`).
pub const MAX_UNSTUFFED_LEN: usize = WIRE_HEADER_LEN + MAX_RAW_PAYLOAD_LEN + WIRE_CRC_LEN;

/// Maximum non-zero COBS-encoded frame body length before the trailing `0x00` delimiter.
pub const MAX_COBS_BODY_LEN: usize = 255;

/// Maximum wire buffer capacity in bytes, including COBS overhead and trailing `0x00` delimiter.
pub const MAX_WIRE_FRAME_LEN: usize = MAX_COBS_BODY_LEN + 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EncodeError {
    /// Serialized `postcard` payload exceeded [`MAX_RAW_PAYLOAD_LEN`] (`244` bytes).
    PayloadTooLarge,
    /// Caller-supplied output slice is too small for the COBS frame + `0x00` delimiter.
    OutputBufferTooSmall,
    /// `postcard` serialization error.
    SerializeFailure,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodeError {
    /// Encountered an empty `0x00`-delimited frame (zero payload bytes before delimiter).
    EmptyFrame,
    /// Non-zero COBS body exceeded decoder capacity (`> 255` bytes) before a `0x00` delimiter arrived.
    FrameOverflow,
    /// Invalid COBS framing or interior `0x00` marker.
    CobsFailure,
    /// Castagnoli `CRC-32C` integrity check or `postcard` payload deserialization failed.
    IntegrityOrDeserializeFailure,
    /// Frame passed `CRC-32C`, but its raw header carried `version != WIRE_PROTOCOL_VERSION`.
    UnsupportedVersion(u8),
    /// Frame passed `CRC-32C` and version check, but its 32-bit `schema_hash` differed from [`WIRE_SCHEMA_HASH`].
    SchemaMismatch { expected: u32, got: u32 },
    /// Frame passed `CRC-32C`, version, and schema checks, but carried the opposite link direction.
    WrongDirection { expected: WireDirection, got: u8 },
}

impl DecodeError {
    /// Returns `true` when a `CRC-32C`-valid frame was rejected by the pre-deserialize header
    /// (`UnsupportedVersion`, `SchemaMismatch`, or `WrongDirection`) rather than framing/CRC noise.
    #[inline]
    #[must_use]
    pub const fn is_protocol_mismatch(&self) -> bool {
        matches!(
            self,
            Self::UnsupportedVersion(_) | Self::SchemaMismatch { .. } | Self::WrongDirection { .. }
        )
    }
}

/// Low-level framing helper that prepends `[version, direction_byte, schema_hash_le]` to
/// `raw_payload`, appends the 4-byte LE Castagnoli `CRC-32C`, COBS-encodes the unstuffed frame,
/// and terminates with `0x00` into `out`.
pub fn encode_raw_payload_with_header<'a>(
    version: u8,
    direction_byte: u8,
    schema_hash: u32,
    raw_payload: &[u8],
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    if raw_payload.len() > MAX_RAW_PAYLOAD_LEN {
        return Err(EncodeError::PayloadTooLarge);
    }

    let mut unstuffed = [0u8; MAX_UNSTUFFED_LEN];
    unstuffed[0] = version;
    unstuffed[1] = direction_byte;
    unstuffed[2..6].copy_from_slice(&schema_hash.to_le_bytes());

    let payload_end = WIRE_HEADER_LEN + raw_payload.len();
    unstuffed[WIRE_HEADER_LEN..payload_end].copy_from_slice(raw_payload);

    let crc = WIRE_CRC32.checksum(&unstuffed[..payload_end]);
    let total_unstuffed = payload_end + WIRE_CRC_LEN;
    unstuffed[payload_end..total_unstuffed].copy_from_slice(&crc.to_le_bytes());

    let mut cobs_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let encoded_len = cobs::encode(&unstuffed[..total_unstuffed], &mut cobs_buf);
    if out.len() <= encoded_len {
        return Err(EncodeError::OutputBufferTooSmall);
    }

    out[..encoded_len].copy_from_slice(&cobs_buf[..encoded_len]);
    out[encoded_len] = 0x00;
    Ok(&out[..encoded_len + 1])
}

fn encode_typed_frame<'a, T: Serialize>(
    direction: WireDirection,
    frame: &T,
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    let mut payload_buf = [0u8; MAX_RAW_PAYLOAD_LEN];
    let payload_used = postcard::to_slice(frame, &mut payload_buf).map_err(|err| match err {
        postcard::Error::SerializeBufferFull => EncodeError::PayloadTooLarge,
        _ => EncodeError::SerializeFailure,
    })?;
    encode_raw_payload_with_header(
        WIRE_PROTOCOL_VERSION,
        direction.as_byte(),
        WIRE_SCHEMA_HASH,
        payload_used,
        out,
    )
}

fn decode_verified_payload(
    cobs_frame: &[u8],
    expected_direction: WireDirection,
    payload_out: &mut [u8; MAX_RAW_PAYLOAD_LEN],
) -> Result<usize, DecodeError> {
    let trimmed = match cobs_frame.strip_suffix(&[0x00]) {
        Some(prefix) => prefix,
        None => cobs_frame,
    };

    if trimmed.is_empty() {
        return Err(DecodeError::EmptyFrame);
    }
    if trimmed.contains(&0x00) {
        return Err(DecodeError::CobsFailure);
    }
    if trimmed.len() > MAX_COBS_BODY_LEN {
        return Err(DecodeError::FrameOverflow);
    }

    let mut decoded_buf = [0u8; MAX_COBS_BODY_LEN];
    let decoded_len =
        cobs::decode(trimmed, &mut decoded_buf).map_err(|_| DecodeError::CobsFailure)?;

    if decoded_len < WIRE_HEADER_LEN + WIRE_CRC_LEN {
        return Err(DecodeError::IntegrityOrDeserializeFailure);
    }

    let crc_offset = decoded_len - WIRE_CRC_LEN;
    let header_and_payload = &decoded_buf[..crc_offset];
    let expected_crc = WIRE_CRC32.checksum(header_and_payload);
    let got_crc = u32::from_le_bytes([
        decoded_buf[crc_offset],
        decoded_buf[crc_offset + 1],
        decoded_buf[crc_offset + 2],
        decoded_buf[crc_offset + 3],
    ]);
    if got_crc != expected_crc {
        return Err(DecodeError::IntegrityOrDeserializeFailure);
    }

    let version = header_and_payload[0];
    if version != WIRE_PROTOCOL_VERSION {
        return Err(DecodeError::UnsupportedVersion(version));
    }

    let got_schema_hash = u32::from_le_bytes([
        header_and_payload[2],
        header_and_payload[3],
        header_and_payload[4],
        header_and_payload[5],
    ]);
    if got_schema_hash != WIRE_SCHEMA_HASH {
        return Err(DecodeError::SchemaMismatch {
            expected: WIRE_SCHEMA_HASH,
            got: got_schema_hash,
        });
    }

    let direction_raw = header_and_payload[1];
    if direction_raw != expected_direction.as_byte() {
        return Err(DecodeError::WrongDirection {
            expected: expected_direction,
            got: direction_raw,
        });
    }

    let payload = &header_and_payload[WIRE_HEADER_LEN..];
    payload_out[..payload.len()].copy_from_slice(payload);
    Ok(payload.len())
}

fn decode_typed_frame<T: DeserializeOwned>(
    cobs_frame: &[u8],
    expected_direction: WireDirection,
) -> Result<T, DecodeError> {
    let mut payload_buf = [0u8; MAX_RAW_PAYLOAD_LEN];
    let payload_len = decode_verified_payload(cobs_frame, expected_direction, &mut payload_buf)?;
    let (frame, remainder): (T, &[u8]) = postcard::take_from_bytes(&payload_buf[..payload_len])
        .map_err(|_| DecodeError::IntegrityOrDeserializeFailure)?;
    if !remainder.is_empty() {
        return Err(DecodeError::IntegrityOrDeserializeFailure);
    }
    Ok(frame)
}

/// Encodes a companion-to-MCU [`CompanionFrame`] with the 6-byte pre-deserialize header,
/// trailing Castagnoli `CRC-32C`, COBS stuffing, and trailing `0x00` delimiter into `out`.
pub fn encode_companion_frame<'a>(
    frame: &CompanionFrame,
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    encode_typed_frame(WireDirection::CompanionToMcu, frame, out)
}

/// Decodes a single COBS-encoded companion-to-MCU [`CompanionFrame`], validating `CRC-32C`,
/// `WIRE_PROTOCOL_VERSION`, `WIRE_SCHEMA_HASH`, and `WireDirection::CompanionToMcu` **before**
/// `postcard` deserialization.
pub fn decode_companion_frame(cobs_frame: &[u8]) -> Result<CompanionFrame, DecodeError> {
    decode_typed_frame(cobs_frame, WireDirection::CompanionToMcu)
}

/// Encodes an MCU-to-companion [`McuFrame`] with the 6-byte pre-deserialize header,
/// trailing Castagnoli `CRC-32C`, COBS stuffing, and trailing `0x00` delimiter into `out`.
///
/// Rejects [`McuFrame::Telemetry`] frames violating `param_status == Loaded` iff `domain.is_some()`
/// or carrying reserved `arm_blockers` bits (`9..=15`), and rejects invalid or status-mismatched
/// [`McuFrame::ParamSnapshot`] frames.
pub fn encode_mcu_frame<'a>(frame: &McuFrame, out: &'a mut [u8]) -> Result<&'a [u8], EncodeError> {
    match frame {
        McuFrame::Telemetry(telem)
            if !telem.has_consistent_domain_status() || !telem.has_valid_arm_blockers() =>
        {
            return Err(EncodeError::SerializeFailure);
        }
        McuFrame::ParamSnapshot(snap) if !snap.is_valid() => {
            return Err(EncodeError::SerializeFailure);
        }
        _ => {}
    }
    encode_typed_frame(WireDirection::McuToCompanion, frame, out)
}

/// Decodes a single COBS-encoded MCU-to-companion [`McuFrame`], validating `CRC-32C`,
/// `WIRE_PROTOCOL_VERSION`, `WIRE_SCHEMA_HASH`, and `WireDirection::McuToCompanion` **before**
/// `postcard` deserialization, and enforcing Wire v8 invariants on [`McuFrame::Telemetry`] and
/// [`McuFrame::ParamSnapshot`].
pub fn decode_mcu_frame(cobs_frame: &[u8]) -> Result<McuFrame, DecodeError> {
    let frame: McuFrame = decode_typed_frame(cobs_frame, WireDirection::McuToCompanion)?;
    match &frame {
        McuFrame::Telemetry(telem)
            if !telem.has_consistent_domain_status() || !telem.has_valid_arm_blockers() =>
        {
            return Err(DecodeError::IntegrityOrDeserializeFailure);
        }
        McuFrame::ParamSnapshot(snap) if !snap.is_valid() => {
            return Err(DecodeError::IntegrityOrDeserializeFailure);
        }
        _ => {}
    }
    Ok(frame)
}

#[derive(Debug)]
struct RawCobsAccumulator<const MAX_COBS: usize> {
    buf: [u8; MAX_COBS],
    len: usize,
    overflowed: bool,
}

impl<const MAX_COBS: usize> RawCobsAccumulator<MAX_COBS> {
    const fn new() -> Self {
        Self {
            buf: [0u8; MAX_COBS],
            len: 0,
            overflowed: false,
        }
    }

    fn reset(&mut self) {
        self.len = 0;
        self.overflowed = false;
    }

    fn push_byte(&mut self, byte: u8) -> Option<Result<&[u8], DecodeError>> {
        if byte == 0x00 {
            if self.overflowed {
                self.len = 0;
                self.overflowed = false;
                return Some(Err(DecodeError::FrameOverflow));
            }
            if self.len == 0 {
                return Some(Err(DecodeError::EmptyFrame));
            }

            let n = self.len;
            self.len = 0;
            return Some(Ok(&self.buf[..n]));
        }

        if self.overflowed {
            return None;
        }

        if self.len >= MAX_COBS {
            self.overflowed = true;
            return None;
        }

        self.buf[self.len] = byte;
        self.len += 1;
        None
    }
}

/// Self-healing, zero-allocation streaming COBS + `CRC-32C` decoder for companion-to-MCU
/// [`CompanionFrame`] packets (used on MCU RX).
#[derive(Debug)]
pub struct CompanionFrameDecoder<const MAX_COBS: usize = MAX_COBS_BODY_LEN> {
    inner: RawCobsAccumulator<MAX_COBS>,
}

impl<const MAX_COBS: usize> Default for CompanionFrameDecoder<MAX_COBS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_COBS: usize> CompanionFrameDecoder<MAX_COBS> {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            inner: RawCobsAccumulator::new(),
        }
    }

    pub fn reset(&mut self) {
        self.inner.reset();
    }

    pub fn push_byte(&mut self, byte: u8) -> Option<Result<CompanionFrame, DecodeError>> {
        self.inner
            .push_byte(byte)
            .map(|res| res.and_then(decode_companion_frame))
    }
}

/// Self-healing, zero-allocation streaming COBS + `CRC-32C` decoder for MCU-to-companion
/// [`McuFrame`] packets (used on companion RX).
#[derive(Debug)]
pub struct McuFrameDecoder<const MAX_COBS: usize = MAX_COBS_BODY_LEN> {
    inner: RawCobsAccumulator<MAX_COBS>,
}

impl<const MAX_COBS: usize> Default for McuFrameDecoder<MAX_COBS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_COBS: usize> McuFrameDecoder<MAX_COBS> {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            inner: RawCobsAccumulator::new(),
        }
    }

    pub fn reset(&mut self) {
        self.inner.reset();
    }

    pub fn push_byte(&mut self, byte: u8) -> Option<Result<McuFrame, DecodeError>> {
        self.inner
            .push_byte(byte)
            .map(|res| res.and_then(decode_mcu_frame))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // spec: wire-link / COBS-delimited CRC32 wire framing
    #[test]
    fn frame_length_constants_oversized_serialize_and_short_crc_valid_header_boundaries() {
        assert_eq!(WIRE_HEADER_LEN, 6);
        assert_eq!(WIRE_CRC_LEN, 4);
        assert_eq!(MAX_RAW_PAYLOAD_LEN, 244);
        assert_eq!(MAX_UNSTUFFED_LEN, 254);
        assert_eq!(MAX_COBS_BODY_LEN, 255);
        assert_eq!(MAX_WIRE_FRAME_LEN, 256);

        // Oversized typed payload (> 244 bytes) maps postcard::Error::SerializeBufferFull to PayloadTooLarge
        let mut out = [0u8; MAX_WIRE_FRAME_LEN];
        let oversized_slice: &[u8] = &[0xAB; MAX_RAW_PAYLOAD_LEN];
        assert_eq!(
            encode_typed_frame(WireDirection::CompanionToMcu, &oversized_slice, &mut out),
            Err(EncodeError::PayloadTooLarge)
        );

        // Exact 10-byte unstuffed frame (6-byte header + 0-byte payload + 4-byte CRC-32C) reaches
        // pre-deserialize header checks rather than failing the minimum-length guard prematurely.
        let empty_ver_skew = encode_raw_payload_with_header(
            WIRE_PROTOCOL_VERSION + 1,
            WireDirection::CompanionToMcu.as_byte(),
            WIRE_SCHEMA_HASH,
            &[],
            &mut out,
        )
        .unwrap();
        assert_eq!(
            decode_companion_frame(empty_ver_skew),
            Err(DecodeError::UnsupportedVersion(WIRE_PROTOCOL_VERSION + 1))
        );

        // 9-byte unstuffed frame (5 truncated header bytes + valid 4-byte CRC-32C over those 5 bytes)
        // MUST be rejected by `decoded_len < WIRE_HEADER_LEN + WIRE_CRC_LEN` before indexing byte 5.
        let hash_le = WIRE_SCHEMA_HASH.to_le_bytes();
        let mut nine_byte_unstuffed = [0u8; 9];
        nine_byte_unstuffed[0] = WIRE_PROTOCOL_VERSION;
        nine_byte_unstuffed[1] = WireDirection::CompanionToMcu.as_byte();
        nine_byte_unstuffed[2] = hash_le[0];
        nine_byte_unstuffed[3] = hash_le[1];
        nine_byte_unstuffed[4] = hash_le[2];
        let crc9 = WIRE_CRC32.checksum(&nine_byte_unstuffed[..5]);
        nine_byte_unstuffed[5..9].copy_from_slice(&crc9.to_le_bytes());

        let mut cobs9 = [0u8; 16];
        let n = cobs::encode(&nine_byte_unstuffed, &mut cobs9);
        cobs9[n] = 0x00;
        assert_eq!(
            decode_companion_frame(&cobs9[..=n]),
            Err(DecodeError::IntegrityOrDeserializeFailure)
        );
    }
}
