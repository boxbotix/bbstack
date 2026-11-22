// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::{WIRE_PROTOCOL_VERSION, WireEnvelope};
use crc::{CRC_32_ISCSI, Crc};

const WIRE_CRC32: Crc<u32> = Crc::<u32>::new(&CRC_32_ISCSI);

/// Default wire buffer capacity (in bytes) sufficient for all fixed `bbwire` frames
/// including `postcard` payload, 4-byte CRC-32C trailer, COBS overhead, and `0x00` sentinel.
pub const MAX_WIRE_FRAME_LEN: usize = 256;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EncodeError {
    /// Serialized `postcard` + CRC32 payload exceeded internal scratch capacity.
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
    /// Non-zero burst exceeded the decoder's `MAX_RAW` buffer before a `0x00` delimiter arrived.
    FrameOverflow,
    /// Invalid COBS framing or premature `0x00` marker.
    CobsFailure,
    /// `postcard` deserialization or Castagnoli CRC-32C integrity check failed.
    IntegrityOrDeserializeFailure,
    /// Frame passed CRC-32C integrity check, but carried an unsupported protocol version.
    UnsupportedVersion(u8),
}

/// Encodes `envelope` with `postcard` + Castagnoli CRC-32C (`CRC_32_ISCSI`), wraps it in COBS,
/// and appends the trailing `0x00` frame delimiter into `out`.
///
/// Returns the exact slice `&out[..total_len]` ready to transmit over UART.
pub fn encode_frame<'a>(
    envelope: &WireEnvelope,
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    let mut raw_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let raw_used =
        postcard::to_slice_crc32(envelope, &mut raw_buf, WIRE_CRC32.digest()).map_err(|err| {
            match err {
                postcard::Error::SerializeBufferFull => EncodeError::PayloadTooLarge,
                _ => EncodeError::SerializeFailure,
            }
        })?;

    let max_cobs_len = cobs::max_encoding_length(raw_used.len());
    if out.len() < max_cobs_len.saturating_add(1) {
        return Err(EncodeError::OutputBufferTooSmall);
    }

    let encoded_len = cobs::encode(raw_used, out);
    out[encoded_len] = 0x00;
    Ok(&out[..encoded_len + 1])
}

/// Decodes a single COBS-encoded frame (with or without its trailing `0x00` delimiter)
/// and verifies both Castagnoli CRC-32C integrity and `WIRE_PROTOCOL_VERSION`.
pub fn decode_frame(cobs_frame: &[u8]) -> Result<WireEnvelope, DecodeError> {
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
    if trimmed.len() > MAX_WIRE_FRAME_LEN {
        return Err(DecodeError::FrameOverflow);
    }

    let mut decoded_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let decoded_len =
        cobs::decode(trimmed, &mut decoded_buf).map_err(|_| DecodeError::CobsFailure)?;

    let (envelope, remainder): (WireEnvelope, &[u8]) =
        postcard::take_from_bytes_crc32(&decoded_buf[..decoded_len], WIRE_CRC32.digest())
            .map_err(|_| DecodeError::IntegrityOrDeserializeFailure)?;
    if !remainder.is_empty() {
        return Err(DecodeError::IntegrityOrDeserializeFailure);
    }

    if envelope.version != WIRE_PROTOCOL_VERSION {
        return Err(DecodeError::UnsupportedVersion(envelope.version));
    }

    Ok(envelope)
}

/// Self-healing, zero-allocation streaming COBS + CRC-32C frame decoder.
///
/// Feed arbitrary UART RX chunks byte-by-byte via [`FrameDecoder::push_byte`].
/// If an oversized burst overflows `MAX_RAW` before a `0x00` delimiter arrives,
/// the decoder enters a sticky overflow state, discards remaining bytes until the
/// terminating `0x00`, emits `Err(DecodeError::FrameOverflow)` once on that delimiter,
/// and cleanly decodes the immediately following valid frame.
#[derive(Debug)]
pub struct FrameDecoder<const MAX_RAW: usize = MAX_WIRE_FRAME_LEN> {
    buf: [u8; MAX_RAW],
    len: usize,
    overflowed: bool,
}

impl<const MAX_RAW: usize> Default for FrameDecoder<MAX_RAW> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_RAW: usize> FrameDecoder<MAX_RAW> {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; MAX_RAW],
            len: 0,
            overflowed: false,
        }
    }

    pub fn reset(&mut self) {
        self.len = 0;
        self.overflowed = false;
    }

    /// Pushes a single wire byte into the decoder.
    ///
    /// Returns:
    /// - `None` while accumulating non-delimiter bytes.
    /// - `Some(Ok(envelope))` when a `0x00` delimiter completes a valid frame.
    /// - `Some(Err(err))` when a `0x00` delimiter terminates an empty, overflowed,
    ///   corrupted, or unsupported-version frame; the decoder is immediately ready
    ///   for the next frame without caller intervention.
    pub fn push_byte(&mut self, byte: u8) -> Option<Result<WireEnvelope, DecodeError>> {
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
            return Some(decode_frame(&self.buf[..n]));
        }

        if self.overflowed {
            return None;
        }

        if self.len >= MAX_RAW {
            self.len = 0;
            self.overflowed = true;
            return None;
        }

        self.buf[self.len] = byte;
        self.len += 1;
        None
    }
}
