// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::{
    CRSF_CHANNEL_MAX_RAW, CRSF_MAX_FRAME_LEN_FIELD, CRSF_MAX_PACKET_LEN, CRSF_MIN_FRAME_LEN_FIELD,
    CRSF_NUM_CHANNELS, PACKET_TYPE_BATTERY_SENSOR, PACKET_TYPE_FLIGHT_MODE, PACKET_TYPE_GPS,
    PACKET_TYPE_LINK_STATISTICS, PACKET_TYPE_RC_CHANNELS_PACKED, crsf_crc8, is_valid_sync_addr,
    telemetry::{BatterySensor, FlightMode, GpsTelemetry, MAX_FLIGHT_MODE_STR_LEN},
};

pub const RC_CHANNELS_PAYLOAD_LEN: usize = 22;
pub const LINK_STATISTICS_PAYLOAD_LEN: usize = 10;
pub const BATTERY_SENSOR_PAYLOAD_LEN: usize = 8;
pub const GPS_PAYLOAD_LEN: usize = 15;

/// CRSF `0x14` (`LINK_STATISTICS`) payload fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkStatistics {
    /// Uplink RSSI antenna 1 (`-dBm`, e.g. `48` represents `-48 dBm`).
    pub uplink_rssi_ant1: u8,
    /// Uplink RSSI antenna 2 (`-dBm`).
    pub uplink_rssi_ant2: u8,
    /// Uplink packet success rate / Link Quality (`0..=100` %).
    pub uplink_link_quality: u8,
    /// Uplink SNR (`dB`, signed two's complement).
    pub uplink_snr_db: i8,
    /// Active diversity antenna index (`0` or `1`).
    pub active_antenna: u8,
    /// Receiver RF packet-rate profile index.
    pub rf_mode: u8,
    /// Transmitter RF power enum index.
    pub uplink_tx_power: u8,
    /// Downlink telemetry RSSI (`-dBm`).
    pub downlink_rssi: u8,
    /// Downlink telemetry Link Quality (`0..=100` %).
    pub downlink_link_quality: u8,
    /// Downlink telemetry SNR (`dB`, signed two's complement).
    pub downlink_snr_db: i8,
}

/// Validated CRSF frame decoded from the wire.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrsfPacket {
    /// `0x16` `RC_CHANNELS_PACKED`: 16x 11-bit raw channel ticks (`0..=2047`).
    RcChannels([u16; CRSF_NUM_CHANNELS]),
    /// `0x14` `LINK_STATISTICS`: receiver RSSI, LQ, and SNR metrics.
    LinkStatistics(LinkStatistics),
    /// `0x08` `BATTERY_SENSOR`: battery voltage, current, drawn mAh, and remaining %.
    BatterySensor(BatterySensor),
    /// `0x02` `GPS`: position, groundspeed, heading, altitude, and satellite count.
    Gps(GpsTelemetry),
    /// `0x21` `FLIGHT_MODE`: NUL-terminated ASCII flight mode label.
    FlightMode(FlightMode),
}

/// Typed CRSF framing, checksum, or payload validation error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrsfError {
    /// Slice contained fewer bytes than a minimal or declared CRSF frame.
    IncompleteFrame,
    /// First byte is not a recognized CRSF sync / device address (`0xC8`, `0xEA`, `0xEC`, `0xEE`).
    InvalidSyncByte(u8),
    /// `frame_length` byte fell outside `2..=62`.
    InvalidFrameLength(u8),
    /// Single-frame slice carried trailing bytes beyond `frame_length + 2`.
    TrailingBytes,
    /// DVB-S2 CRC-8 (`0xD5`) trailer did not match `[type, payload..]`.
    CrcMismatch { expected: u8, computed: u8 },
    /// Payload length or contents violated the schema for a known packet type.
    InvalidPayload,
    /// Frame passed CRC-8 integrity, but carried an unhandled CRSF packet type.
    UnsupportedPacketType(u8),
}

/// Unpacks 22 little-endian packed bytes into 16x 11-bit channel ticks (`0..=2047`).
pub fn unpack_rc_channels(payload: &[u8; RC_CHANNELS_PAYLOAD_LEN]) -> [u16; CRSF_NUM_CHANNELS] {
    let mut channels = [0u16; CRSF_NUM_CHANNELS];
    let mut bit_buf: u32 = 0;
    let mut bits_in_buf: u32 = 0;
    let mut byte_idx = 0usize;

    for ch in &mut channels {
        while bits_in_buf < 11 {
            bit_buf |= u32::from(payload[byte_idx]) << bits_in_buf;
            bits_in_buf += 8;
            byte_idx += 1;
        }
        *ch = (bit_buf & u32::from(CRSF_CHANNEL_MAX_RAW)) as u16;
        bit_buf >>= 11;
        bits_in_buf -= 11;
    }

    channels
}

/// Decodes a single complete CRSF wire packet, requiring exact slice consumption.
pub fn decode_packet(raw: &[u8]) -> Result<CrsfPacket, CrsfError> {
    if raw.len() < 4 {
        return Err(CrsfError::IncompleteFrame);
    }
    if !is_valid_sync_addr(raw[0]) {
        return Err(CrsfError::InvalidSyncByte(raw[0]));
    }
    let frame_len = raw[1];
    if !(CRSF_MIN_FRAME_LEN_FIELD..=CRSF_MAX_FRAME_LEN_FIELD).contains(&frame_len) {
        return Err(CrsfError::InvalidFrameLength(frame_len));
    }
    let total_len = usize::from(frame_len) + 2;
    if raw.len() < total_len {
        return Err(CrsfError::IncompleteFrame);
    }
    if raw.len() > total_len {
        return Err(CrsfError::TrailingBytes);
    }

    let expected = raw[total_len - 1];
    let computed = crsf_crc8(&raw[2..total_len - 1]);
    if computed != expected {
        return Err(CrsfError::CrcMismatch { expected, computed });
    }

    decode_verified_body(raw[2], &raw[3..total_len - 1])
}

fn decode_verified_body(packet_type: u8, payload: &[u8]) -> Result<CrsfPacket, CrsfError> {
    match packet_type {
        PACKET_TYPE_RC_CHANNELS_PACKED => {
            let arr: &[u8; RC_CHANNELS_PAYLOAD_LEN] =
                payload.try_into().map_err(|_| CrsfError::InvalidPayload)?;
            Ok(CrsfPacket::RcChannels(unpack_rc_channels(arr)))
        }
        PACKET_TYPE_LINK_STATISTICS => {
            let arr: &[u8; LINK_STATISTICS_PAYLOAD_LEN] =
                payload.try_into().map_err(|_| CrsfError::InvalidPayload)?;
            Ok(CrsfPacket::LinkStatistics(LinkStatistics {
                uplink_rssi_ant1: arr[0],
                uplink_rssi_ant2: arr[1],
                uplink_link_quality: arr[2],
                uplink_snr_db: arr[3] as i8,
                active_antenna: arr[4],
                rf_mode: arr[5],
                uplink_tx_power: arr[6],
                downlink_rssi: arr[7],
                downlink_link_quality: arr[8],
                downlink_snr_db: arr[9] as i8,
            }))
        }
        PACKET_TYPE_BATTERY_SENSOR => {
            let arr: &[u8; BATTERY_SENSOR_PAYLOAD_LEN] =
                payload.try_into().map_err(|_| CrsfError::InvalidPayload)?;
            let voltage_dv = u16::from_be_bytes([arr[0], arr[1]]);
            let current_da = u16::from_be_bytes([arr[2], arr[3]]);
            let capacity_mah =
                (u32::from(arr[4]) << 16) | (u32::from(arr[5]) << 8) | u32::from(arr[6]);
            let remaining_pct = arr[7];
            if remaining_pct > 100 {
                return Err(CrsfError::InvalidPayload);
            }
            Ok(CrsfPacket::BatterySensor(BatterySensor {
                voltage_dv,
                current_da,
                capacity_mah,
                remaining_pct,
            }))
        }
        PACKET_TYPE_GPS => {
            let arr: &[u8; GPS_PAYLOAD_LEN] =
                payload.try_into().map_err(|_| CrsfError::InvalidPayload)?;
            let latitude_deg_e7 = i32::from_be_bytes([arr[0], arr[1], arr[2], arr[3]]);
            let longitude_deg_e7 = i32::from_be_bytes([arr[4], arr[5], arr[6], arr[7]]);
            let groundspeed_d_kmh = u16::from_be_bytes([arr[8], arr[9]]);
            let heading_cdeg = u16::from_be_bytes([arr[10], arr[11]]);
            let alt_biased = u16::from_be_bytes([arr[12], arr[13]]);
            let satellites = arr[14];
            if heading_cdeg > 36_000 {
                return Err(CrsfError::InvalidPayload);
            }
            Ok(CrsfPacket::Gps(GpsTelemetry {
                latitude_deg_e7,
                longitude_deg_e7,
                groundspeed_d_kmh,
                heading_cdeg,
                altitude_m: i32::from(alt_biased) - 1_000,
                satellites,
            }))
        }
        PACKET_TYPE_FLIGHT_MODE => {
            if payload.is_empty()
                || payload.len() > MAX_FLIGHT_MODE_STR_LEN + 1
                || payload.last() != Some(&0x00)
            {
                return Err(CrsfError::InvalidPayload);
            }
            let text_bytes = &payload[..payload.len() - 1];
            if text_bytes.contains(&0x00) || !text_bytes.is_ascii() {
                return Err(CrsfError::InvalidPayload);
            }
            let text = core::str::from_utf8(text_bytes).map_err(|_| CrsfError::InvalidPayload)?;
            let fm = FlightMode::from_ascii(text).map_err(|_| CrsfError::InvalidPayload)?;
            Ok(CrsfPacket::FlightMode(fm))
        }
        other => Err(CrsfError::UnsupportedPacketType(other)),
    }
}

/// Zero-allocation 64-byte streaming CRSF byte parser with single-byte sliding resynchronization.
///
/// Whenever a candidate sync byte fails length validation, DVB-S2 CRC-8 (`0xD5`), or
/// known-type payload framing, [`CrsfParser`] advances by exactly 1 byte and scans forward
/// to the next sync candidate inside its 64-byte window so valid frames immediately
/// following a false `0xC8` byte are never dropped.
///
/// Because every maximal CRSF frame (`frame_length <= 62`, `total_len <= 64`) is either
/// decoded or slid by at least 1 byte once `len == 64`, `self.len` strictly satisfies
/// `self.len < CRSF_MAX_PACKET_LEN` (`<= 63`) before and after every [`CrsfParser::push_byte`].
#[derive(Debug)]
pub struct CrsfParser {
    buf: [u8; CRSF_MAX_PACKET_LEN],
    len: usize,
}

impl Default for CrsfParser {
    fn default() -> Self {
        Self::new()
    }
}

impl CrsfParser {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; CRSF_MAX_PACKET_LEN],
            len: 0,
        }
    }

    pub fn reset(&mut self) {
        self.len = 0;
    }

    pub const fn buffered_len(&self) -> usize {
        self.len
    }

    /// Pushes one raw UART byte into the 64-byte sliding window and polls once.
    ///
    /// When [`CrsfParser::push_byte`] returns `Some(Err(_))` after rejecting a long false-sync
    /// candidate, callers may optionally loop `while let Some(res) = parser.poll()` to drain
    /// any complete shorter frame already buffered inside the window without waiting for the
    /// next UART byte.
    pub fn push_byte(&mut self, byte: u8) -> Option<Result<CrsfPacket, CrsfError>> {
        if self.len == 0 && !is_valid_sync_addr(byte) {
            return None;
        }
        debug_assert!(self.len < CRSF_MAX_PACKET_LEN);
        self.buf[self.len] = byte;
        self.len += 1;
        self.poll()
    }

    /// Attempts to decode or advance the earliest candidate frame in the sliding window.
    pub fn poll(&mut self) -> Option<Result<CrsfPacket, CrsfError>> {
        self.strip_leading_non_sync();
        if self.len < 2 {
            return None;
        }

        let frame_len = self.buf[1];
        if !(CRSF_MIN_FRAME_LEN_FIELD..=CRSF_MAX_FRAME_LEN_FIELD).contains(&frame_len) {
            self.consume_front(1);
            self.strip_leading_non_sync();
            return Some(Err(CrsfError::InvalidFrameLength(frame_len)));
        }

        let total_len = usize::from(frame_len) + 2;
        if self.len < total_len {
            return None;
        }

        let expected = self.buf[total_len - 1];
        let computed = crsf_crc8(&self.buf[2..total_len - 1]);
        if computed != expected {
            self.consume_front(1);
            self.strip_leading_non_sync();
            return Some(Err(CrsfError::CrcMismatch { expected, computed }));
        }

        match decode_verified_body(self.buf[2], &self.buf[3..total_len - 1]) {
            Ok(packet) => {
                self.consume_front(total_len);
                self.strip_leading_non_sync();
                Some(Ok(packet))
            }
            Err(CrsfError::UnsupportedPacketType(ty)) => {
                // Valid CRC-8 on an unhandled packet type: consume the whole frame so its
                // interior payload bytes are never mistaken for sync markers.
                self.consume_front(total_len);
                self.strip_leading_non_sync();
                Some(Err(CrsfError::UnsupportedPacketType(ty)))
            }
            Err(err) => {
                // Known packet type with mismatched payload length/schema (e.g. 1-in-256 CRC
                // collision on a false sync byte): slide 1 byte to preserve any real frame inside.
                self.consume_front(1);
                self.strip_leading_non_sync();
                Some(Err(err))
            }
        }
    }

    fn strip_leading_non_sync(&mut self) {
        let mut idx = 0usize;
        while idx < self.len && !is_valid_sync_addr(self.buf[idx]) {
            idx += 1;
        }
        if idx > 0 {
            self.consume_front(idx);
        }
    }

    fn consume_front(&mut self, count: usize) {
        if count >= self.len {
            self.len = 0;
            return;
        }
        self.buf.copy_within(count..self.len, 0);
        self.len -= count;
    }
}
