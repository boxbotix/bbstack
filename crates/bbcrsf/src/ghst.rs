// SPDX-License-Identifier: Apache-2.0 OR MIT
//
// Provenance: Clean-room Rust port derived from Tier-1 permissive PX4-Autopilot (BSD-3-Clause).
// Upstream Repository: PX4/PX4-Autopilot
// Upstream Paths:
//   - src/lib/rc/ghst.hpp
//   - src/lib/rc/ghst.cpp
//   - src/drivers/rc/ghst_rc/ghst_telemetry.hpp
//   - src/drivers/rc/ghst_rc/ghst_telemetry.cpp
//   - test_data/ghst_rc_channels.txt
// Upstream Commits:
//   - ba31054992b00a5e59b73d1a1ce22b5b02efe312 (GHST framing, channel bitpacking, hardware captures)
//   - 94c66088acf485d02743244ba65a30f823516937 (PX4/PX4-Autopilot#29151: GHST_DL_GPS_SECONDARY
//     groundspeed cm/s and ground course 0.1 deg 0..=3600 unit correction in ghst_telemetry.cpp)
//
// Copyright (c) 2021 PX4 Development Team. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name PX4 nor the names of its contributors may be used to
//    endorse or promote products derived from this software without specific
//    prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

use crate::{
    CRSF_CHANNEL_MAX_RAW, EncodeError, LinkState, SlidingFrameWindow, crsf_crc8, is_fresh_age,
};

pub const GHST_BAUDRATE: u32 = 420_000;

/// Ghost uplink destination address (`RX -> Flight Controller`, `130`).
pub const GHST_ADDR_FC: u8 = 0x82;
/// Ghost downlink telemetry destination address (`Flight Controller -> RX`, `137`).
pub const GHST_ADDR_RX: u8 = 0x89;

pub const GHST_MIN_FRAME_LEN_FIELD: u8 = 2;
pub const GHST_MAX_FRAME_LEN_FIELD: u8 = 16;
pub const GHST_MAX_PACKET_LEN: usize = 18;

pub const GHST_STANDARD_FRAME_LEN_FIELD: u8 = 12;
pub const GHST_STANDARD_PAYLOAD_LEN: usize = 10;
pub const GHST_STANDARD_PACKET_LEN: usize = 14;

pub const GHST_NUM_CHANNELS: usize = 16;
pub const GHST_PRIMARY_CHANNELS: usize = 4;
pub const GHST_AUX_BANK_CHANNELS: usize = 4;
pub const GHST_PRIMARY_MAX_RAW_12BIT: u16 = 0x0FFF;
pub const GHST_TICKS_MID: u16 = 992;

/// Maximum inter-frame gap (`150 ms`) before [`GhstLinkTracker`] invalidates cached
/// multiplexed auxiliary channels and link readiness, aliased directly from [`bbcore::CRSF_TIMEOUT_US`].
pub const GHST_TIMEOUT_US: u64 = bbcore::CRSF_TIMEOUT_US;

pub const GHST_UL_RC_CHANS_HS4_FIRST: u8 = 0x10;
pub const GHST_UL_RC_CHANS_HS4_5TO8: u8 = 0x10;
pub const GHST_UL_RC_CHANS_HS4_9TO12: u8 = 0x11;
pub const GHST_UL_RC_CHANS_HS4_13TO16: u8 = 0x12;
pub const GHST_UL_RC_CHANS_HS4_RSSI: u8 = 0x13;
pub const GHST_UL_RC_CHANS_HS4_LAST: u8 = 0x1F;

pub const GHST_DL_PACK_STAT: u8 = 0x23;
pub const GHST_DL_GPS_PRIMARY: u8 = 0x25;
pub const GHST_DL_GPS_SECONDARY: u8 = 0x26;

pub const GHST_MAX_LINK_QUALITY: u8 = 100;
pub const GHST_MAX_HEADING_DDEG: u16 = 3_600;
pub const GHST_GPS_FLAG_FIX: u8 = 0x01;
pub const GHST_GPS_FLAG_FIX_HOME: u8 = 0x02;

/// Returns `true` if `byte` is a recognized single-wire Ghost frame address (`0x82` or `0x89`).
pub const fn is_valid_ghst_addr(byte: u8) -> bool {
    matches!(byte, GHST_ADDR_FC | GHST_ADDR_RX)
}

/// Multiplexed 4-channel auxiliary bank carried by Ghost `0x10..=0x12` uplink packets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GhstAuxBank {
    /// `0x10`: Channels 5–8 (`channels[4..8]`).
    Ch5To8,
    /// `0x11`: Channels 9–12 (`channels[8..12]`).
    Ch9To12,
    /// `0x12`: Channels 13–16 (`channels[12..16]`).
    Ch13To16,
}

impl GhstAuxBank {
    /// Zero-based starting index into a 16-channel RC array (`4`, `8`, or `12`).
    pub const fn start_channel_index(self) -> usize {
        match self {
            Self::Ch5To8 => 4,
            Self::Ch9To12 => 8,
            Self::Ch13To16 => 12,
        }
    }

    /// Wire packet type byte (`0x10`, `0x11`, or `0x12`).
    pub const fn packet_type(self) -> u8 {
        match self {
            Self::Ch5To8 => GHST_UL_RC_CHANS_HS4_5TO8,
            Self::Ch9To12 => GHST_UL_RC_CHANS_HS4_9TO12,
            Self::Ch13To16 => GHST_UL_RC_CHANS_HS4_13TO16,
        }
    }
}

/// Ghost `0x13` (`GHST_UL_RC_CHANS_HS4_RSSI`) uplink link-quality and RF status metrics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GhstLinkStatistics {
    /// Uplink packet success rate / Link Quality (`0..=100` %).
    pub link_quality: u8,
    /// Uplink negated RSSI (`-dBm`, e.g. `16` represents `-16 dBm`).
    pub rssi_neg_dbm: u8,
    /// Active Ghost RF profile enum (e.g. `5` = Race/Normal).
    pub rf_mode: u8,
    /// Transmitter RF output power in `dBm` (signed two's complement).
    pub tx_power_dbm: i8,
}

impl GhstLinkStatistics {
    /// Returns `true` iff `link_quality` lies within the valid Ghost percentage range (`0..=100`).
    #[inline]
    pub const fn is_valid_percentage(&self) -> bool {
        self.link_quality <= GHST_MAX_LINK_QUALITY
    }

    /// Returns `true` iff `link_quality` indicates an active, valid RF link (`1..=100`).
    #[inline]
    pub const fn is_healthy(&self) -> bool {
        self.link_quality > 0 && self.link_quality <= GHST_MAX_LINK_QUALITY
    }
}

/// Ghost `0x23` (`GHST_DL_PACK_STAT`) 10-byte little-endian battery telemetry payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GhstBatteryPack {
    /// Pack voltage in `10 mV` (`0.01 V`) units (`1680` = `16.80 V`, little-endian `u16`).
    pub voltage_10mv: u16,
    /// Pack current in `10 mA` (`0.01 A`) units (`1250` = `12.50 A`, little-endian `u16`).
    pub current_10ma: u16,
    /// Consumed capacity in `10 mAh` units (`245` = `2450 mAh`, little-endian `u16`).
    pub consumed_10mah: u16,
    /// Trailing 4 bytes (`rx_voltage` + 3 spare bytes in Ghost `PACK_STAT`, normally `[0; 4]`).
    pub reserved: [u8; 4],
}

/// Ghost `0x25` (`GHST_DL_GPS_PRIMARY`) 10-byte little-endian GNSS position payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GhstGpsPrimary {
    /// Geodetic latitude (`deg * 1e7`, little-endian `i32`).
    pub latitude_deg_e7: i32,
    /// Geodetic longitude (`deg * 1e7`, little-endian `i32`).
    pub longitude_deg_e7: i32,
    /// Ellipsoidal / MSL altitude in whole meters (little-endian `i16`).
    pub altitude_m: i16,
}

/// Ghost `0x26` (`GHST_DL_GPS_SECONDARY`) 10-byte little-endian GNSS velocity/course/home payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GhstGpsSecondary {
    /// Groundspeed in `cm/s` (`0.01 m/s`, little-endian `u16`).
    pub groundspeed_cm_s: u16,
    /// Ground course / heading in `0.1 deg` units (`0..=3_600`, little-endian `u16`).
    pub heading_ddeg: u16,
    /// Visible / used GNSS satellites.
    pub satellites: u8,
    /// Distance to home in `10 m` units (little-endian `u16`).
    pub home_dist_10m: u16,
    /// Direction to home in `0.1 deg` units (`0..=3_600`, little-endian `u16`).
    pub home_heading_ddeg: u16,
    /// Bitflags (`GHST_GPS_FLAG_FIX = 0x01`, `GHST_GPS_FLAG_FIX_HOME = 0x02`).
    pub flags: u8,
}

/// Validated Ghost (`GHST`) packet decoded from the single-wire half-duplex bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GhstPacket {
    /// `0x82` + `0x10..=0x12`: 4 primary sticks (`Ch 1–4`) + one 4-channel auxiliary bank (`172..=1811` ticks).
    RcChannels {
        bank: GhstAuxBank,
        primary: [u16; GHST_PRIMARY_CHANNELS],
        aux: [u16; GHST_AUX_BANK_CHANNELS],
    },
    /// `0x82` + `0x13`: 4 primary sticks (`Ch 1–4`) + receiver LQ / RSSI / RF mode / TX power.
    LinkStatistics {
        primary: [u16; GHST_PRIMARY_CHANNELS],
        stats: GhstLinkStatistics,
    },
    /// `0x82` + `0x14..=0x1F`: 4 primary sticks (`Ch 1–4`) + 4 raw vendor payload bytes.
    RcPrimaryOnly {
        packet_type: u8,
        primary: [u16; GHST_PRIMARY_CHANNELS],
        raw_aux: [u8; 4],
    },
    /// `0x89` + `0x23`: Flight-controller battery pack telemetry frame.
    BatteryPack(GhstBatteryPack),
    /// `0x89` + `0x25`: Flight-controller primary GNSS coordinates frame.
    GpsPrimary(GhstGpsPrimary),
    /// `0x89` + `0x26`: Flight-controller secondary GNSS velocity/heading/home frame.
    GpsSecondary(GhstGpsSecondary),
}

/// Typed Ghost (`GHST`) framing, checksum, or payload validation error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GhstError {
    /// Slice contained fewer bytes than a minimal (`4`) or declared (`frame_length + 2`) Ghost frame.
    IncompleteFrame,
    /// First byte is not a recognized Ghost device address (`0x82` or `0x89`).
    InvalidSyncByte(u8),
    /// `frame_length` byte fell outside `2..=16`.
    InvalidFrameLength(u8),
    /// Single-frame slice carried trailing bytes beyond `frame_length + 2`.
    TrailingBytes,
    /// DVB-S2 CRC-8 (`0xD5`) trailer did not match `[type, payload..]`.
    CrcMismatch { expected: u8, computed: u8 },
    /// Payload length or field range violated the schema for a known Ghost packet type.
    InvalidPayload,
    /// Frame passed CRC-8 integrity, but carried an unhandled packet type for its address.
    UnsupportedPacketType(u8),
}

/// Unpacks 6 little-endian bytes into 4x raw 12-bit Ghost primary stick values (`0..=4095`, center `0x7C0` = `1984`).
pub const fn unpack_primary_channels_12bit(raw: &[u8; 6]) -> [u16; GHST_PRIMARY_CHANNELS] {
    let ch1 = ((raw[1] as u16 & 0x0F) << 8) | (raw[0] as u16);
    let ch2 = ((raw[2] as u16) << 4) | ((raw[1] as u16) >> 4);
    let ch3 = ((raw[4] as u16 & 0x0F) << 8) | (raw[3] as u16);
    let ch4 = ((raw[5] as u16) << 4) | ((raw[4] as u16) >> 4);
    [ch1, ch2, ch3, ch4]
}

/// Unpacks 6 little-endian bytes into 4x 11-bit CRSF-equivalent primary stick ticks (`raw12 >> 1`, `0..=2047`, center `992`).
pub const fn unpack_primary_channels(raw: &[u8; 6]) -> [u16; GHST_PRIMARY_CHANNELS] {
    let raw12 = unpack_primary_channels_12bit(raw);
    [raw12[0] >> 1, raw12[1] >> 1, raw12[2] >> 1, raw12[3] >> 1]
}

/// Packs 4x raw 12-bit Ghost primary stick values (`0..=4095`) into 6 little-endian bytes.
pub fn pack_primary_channels_12bit(
    raw12: &[u16; GHST_PRIMARY_CHANNELS],
) -> Result<[u8; 6], EncodeError> {
    for (idx, &value) in raw12.iter().enumerate() {
        if value > GHST_PRIMARY_MAX_RAW_12BIT {
            return Err(EncodeError::ChannelOutOfRange {
                channel: idx,
                value,
            });
        }
    }
    Ok([
        (raw12[0] & 0xFF) as u8,
        (((raw12[0] >> 8) & 0x0F) as u8) | (((raw12[1] & 0x0F) as u8) << 4),
        (raw12[1] >> 4) as u8,
        (raw12[2] & 0xFF) as u8,
        (((raw12[2] >> 8) & 0x0F) as u8) | (((raw12[3] & 0x0F) as u8) << 4),
        (raw12[3] >> 4) as u8,
    ])
}

/// Packs 4x 11-bit CRSF-domain primary stick ticks (`0..=2047`, shifted `<< 1` to 12-bit) into 6 little-endian bytes.
pub fn pack_primary_channels(ticks: &[u16; GHST_PRIMARY_CHANNELS]) -> Result<[u8; 6], EncodeError> {
    for (idx, &value) in ticks.iter().enumerate() {
        if value > CRSF_CHANNEL_MAX_RAW {
            return Err(EncodeError::ChannelOutOfRange {
                channel: idx,
                value,
            });
        }
    }
    pack_primary_channels_12bit(&[ticks[0] << 1, ticks[1] << 1, ticks[2] << 1, ticks[3] << 1])
}

/// Decodes a single complete Ghost (`GHST`) wire packet, requiring exact slice consumption.
pub fn decode_ghst_packet(raw: &[u8]) -> Result<GhstPacket, GhstError> {
    if raw.len() < 4 {
        return Err(GhstError::IncompleteFrame);
    }
    let addr = raw[0];
    if !is_valid_ghst_addr(addr) {
        return Err(GhstError::InvalidSyncByte(addr));
    }
    let frame_len = raw[1];
    if !(GHST_MIN_FRAME_LEN_FIELD..=GHST_MAX_FRAME_LEN_FIELD).contains(&frame_len) {
        return Err(GhstError::InvalidFrameLength(frame_len));
    }
    let total_len = usize::from(frame_len) + 2;
    if raw.len() < total_len {
        return Err(GhstError::IncompleteFrame);
    }
    if raw.len() > total_len {
        return Err(GhstError::TrailingBytes);
    }

    let expected = raw[total_len - 1];
    let computed = crsf_crc8(&raw[2..total_len - 1]);
    if computed != expected {
        return Err(GhstError::CrcMismatch { expected, computed });
    }

    decode_verified_ghst_body(addr, raw[2], &raw[3..total_len - 1])
}

fn payload_prefix<const N: usize>(payload: &[u8]) -> Result<&[u8; N], GhstError> {
    payload
        .get(..N)
        .and_then(|prefix| prefix.try_into().ok())
        .ok_or(GhstError::InvalidPayload)
}

fn unpack_primary_prefix(arr: &[u8; GHST_STANDARD_PAYLOAD_LEN]) -> [u16; GHST_PRIMARY_CHANNELS] {
    unpack_primary_channels(&[arr[0], arr[1], arr[2], arr[3], arr[4], arr[5]])
}

fn decode_verified_ghst_body(
    addr: u8,
    packet_type: u8,
    payload: &[u8],
) -> Result<GhstPacket, GhstError> {
    match addr {
        GHST_ADDR_FC => match packet_type {
            GHST_UL_RC_CHANS_HS4_5TO8
            | GHST_UL_RC_CHANS_HS4_9TO12
            | GHST_UL_RC_CHANS_HS4_13TO16 => {
                let arr = payload_prefix::<GHST_STANDARD_PAYLOAD_LEN>(payload)?;
                let bank = match packet_type {
                    GHST_UL_RC_CHANS_HS4_5TO8 => GhstAuxBank::Ch5To8,
                    GHST_UL_RC_CHANS_HS4_9TO12 => GhstAuxBank::Ch9To12,
                    _ => GhstAuxBank::Ch13To16,
                };
                let primary = unpack_primary_prefix(arr);
                let aux = [
                    u16::from(arr[6]) << 3,
                    u16::from(arr[7]) << 3,
                    u16::from(arr[8]) << 3,
                    u16::from(arr[9]) << 3,
                ];
                Ok(GhstPacket::RcChannels { bank, primary, aux })
            }
            GHST_UL_RC_CHANS_HS4_RSSI => {
                let arr = payload_prefix::<GHST_STANDARD_PAYLOAD_LEN>(payload)?;
                let link_quality = arr[6];
                if link_quality > GHST_MAX_LINK_QUALITY {
                    return Err(GhstError::InvalidPayload);
                }
                let primary = unpack_primary_prefix(arr);
                let stats = GhstLinkStatistics {
                    link_quality,
                    rssi_neg_dbm: arr[7],
                    rf_mode: arr[8],
                    tx_power_dbm: arr[9] as i8,
                };
                Ok(GhstPacket::LinkStatistics { primary, stats })
            }
            0x14..=GHST_UL_RC_CHANS_HS4_LAST => {
                let arr = payload_prefix::<GHST_STANDARD_PAYLOAD_LEN>(payload)?;
                let primary = unpack_primary_prefix(arr);
                Ok(GhstPacket::RcPrimaryOnly {
                    packet_type,
                    primary,
                    raw_aux: [arr[6], arr[7], arr[8], arr[9]],
                })
            }
            // shortcut: Ghost Raw-12-bit uplink frames (0x30..=0x3F with 0x800 stick center) return UnsupportedPacketType, add 0x800->992 stick rescaling if a bench radio requires Raw-12-bit mode
            other => Err(GhstError::UnsupportedPacketType(other)),
        },
        GHST_ADDR_RX => match packet_type {
            GHST_DL_PACK_STAT => {
                let arr = payload_prefix::<GHST_STANDARD_PAYLOAD_LEN>(payload)?;
                Ok(GhstPacket::BatteryPack(GhstBatteryPack {
                    voltage_10mv: u16::from_le_bytes([arr[0], arr[1]]),
                    current_10ma: u16::from_le_bytes([arr[2], arr[3]]),
                    consumed_10mah: u16::from_le_bytes([arr[4], arr[5]]),
                    reserved: [arr[6], arr[7], arr[8], arr[9]],
                }))
            }
            GHST_DL_GPS_PRIMARY => {
                let arr = payload_prefix::<GHST_STANDARD_PAYLOAD_LEN>(payload)?;
                Ok(GhstPacket::GpsPrimary(GhstGpsPrimary {
                    latitude_deg_e7: i32::from_le_bytes([arr[0], arr[1], arr[2], arr[3]]),
                    longitude_deg_e7: i32::from_le_bytes([arr[4], arr[5], arr[6], arr[7]]),
                    altitude_m: i16::from_le_bytes([arr[8], arr[9]]),
                }))
            }
            GHST_DL_GPS_SECONDARY => {
                let arr = payload_prefix::<GHST_STANDARD_PAYLOAD_LEN>(payload)?;
                let groundspeed_cm_s = u16::from_le_bytes([arr[0], arr[1]]);
                let heading_ddeg = u16::from_le_bytes([arr[2], arr[3]]);
                let satellites = arr[4];
                let home_dist_10m = u16::from_le_bytes([arr[5], arr[6]]);
                let home_heading_ddeg = u16::from_le_bytes([arr[7], arr[8]]);
                let flags = arr[9];
                if heading_ddeg > GHST_MAX_HEADING_DDEG || home_heading_ddeg > GHST_MAX_HEADING_DDEG
                {
                    return Err(GhstError::InvalidPayload);
                }
                Ok(GhstPacket::GpsSecondary(GhstGpsSecondary {
                    groundspeed_cm_s,
                    heading_ddeg,
                    satellites,
                    home_dist_10m,
                    home_heading_ddeg,
                    flags,
                }))
            }
            other => Err(GhstError::UnsupportedPacketType(other)),
        },
        other => Err(GhstError::InvalidSyncByte(other)),
    }
}

fn finalize_ghst_frame<'a>(
    addr: u8,
    packet_type: u8,
    payload: &[u8; GHST_STANDARD_PAYLOAD_LEN],
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    if out.len() < GHST_STANDARD_PACKET_LEN {
        return Err(EncodeError::OutputBufferTooSmall);
    }
    out[0] = addr;
    out[1] = GHST_STANDARD_FRAME_LEN_FIELD;
    out[2] = packet_type;
    out[3..3 + GHST_STANDARD_PAYLOAD_LEN].copy_from_slice(payload);
    out[GHST_STANDARD_PACKET_LEN - 1] = crsf_crc8(&out[2..GHST_STANDARD_PACKET_LEN - 1]);
    Ok(&out[..GHST_STANDARD_PACKET_LEN])
}

/// Encodes a Ghost `0x82` + `0x10..=0x12` RC uplink frame (14 bytes total) into `out`.
pub fn encode_ghst_rc_channels<'a>(
    bank: GhstAuxBank,
    primary: &[u16; GHST_PRIMARY_CHANNELS],
    aux: &[u16; GHST_AUX_BANK_CHANNELS],
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    let packed_primary = pack_primary_channels(primary)?;
    let base_idx = bank.start_channel_index();
    for (idx, &value) in aux.iter().enumerate() {
        if value > CRSF_CHANNEL_MAX_RAW {
            return Err(EncodeError::ChannelOutOfRange {
                channel: base_idx + idx,
                value,
            });
        }
    }
    let payload: [u8; GHST_STANDARD_PAYLOAD_LEN] = [
        packed_primary[0],
        packed_primary[1],
        packed_primary[2],
        packed_primary[3],
        packed_primary[4],
        packed_primary[5],
        (aux[0] >> 3) as u8,
        (aux[1] >> 3) as u8,
        (aux[2] >> 3) as u8,
        (aux[3] >> 3) as u8,
    ];
    finalize_ghst_frame(GHST_ADDR_FC, bank.packet_type(), &payload, out)
}

/// Encodes a Ghost `0x82` + `0x13` (`GHST_UL_RC_CHANS_HS4_RSSI`) uplink frame (14 bytes total) into `out`.
pub fn encode_ghst_link_statistics<'a>(
    primary: &[u16; GHST_PRIMARY_CHANNELS],
    stats: &GhstLinkStatistics,
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    if !stats.is_valid_percentage() {
        return Err(EncodeError::ValueOutOfRange);
    }
    let packed_primary = pack_primary_channels(primary)?;
    let payload: [u8; GHST_STANDARD_PAYLOAD_LEN] = [
        packed_primary[0],
        packed_primary[1],
        packed_primary[2],
        packed_primary[3],
        packed_primary[4],
        packed_primary[5],
        stats.link_quality,
        stats.rssi_neg_dbm,
        stats.rf_mode,
        stats.tx_power_dbm as u8,
    ];
    finalize_ghst_frame(GHST_ADDR_FC, GHST_UL_RC_CHANS_HS4_RSSI, &payload, out)
}

/// Encodes a Ghost `0x89` + `0x23` (`GHST_DL_PACK_STAT`) telemetry frame (14 bytes total) into `out`.
pub fn encode_ghst_battery_pack<'a>(
    pack: &GhstBatteryPack,
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    let v = pack.voltage_10mv.to_le_bytes();
    let c = pack.current_10ma.to_le_bytes();
    let m = pack.consumed_10mah.to_le_bytes();
    let payload: [u8; GHST_STANDARD_PAYLOAD_LEN] = [
        v[0],
        v[1],
        c[0],
        c[1],
        m[0],
        m[1],
        pack.reserved[0],
        pack.reserved[1],
        pack.reserved[2],
        pack.reserved[3],
    ];
    finalize_ghst_frame(GHST_ADDR_RX, GHST_DL_PACK_STAT, &payload, out)
}

/// Encodes a Ghost `0x89` + `0x25` (`GHST_DL_GPS_PRIMARY`) telemetry frame (14 bytes total) into `out`.
pub fn encode_ghst_gps_primary<'a>(
    gps: &GhstGpsPrimary,
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    let lat = gps.latitude_deg_e7.to_le_bytes();
    let lon = gps.longitude_deg_e7.to_le_bytes();
    let alt = gps.altitude_m.to_le_bytes();
    let payload: [u8; GHST_STANDARD_PAYLOAD_LEN] = [
        lat[0], lat[1], lat[2], lat[3], lon[0], lon[1], lon[2], lon[3], alt[0], alt[1],
    ];
    finalize_ghst_frame(GHST_ADDR_RX, GHST_DL_GPS_PRIMARY, &payload, out)
}

/// Encodes a Ghost `0x89` + `0x26` (`GHST_DL_GPS_SECONDARY`) telemetry frame (14 bytes total) into `out`.
pub fn encode_ghst_gps_secondary<'a>(
    gps: &GhstGpsSecondary,
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    if gps.heading_ddeg > GHST_MAX_HEADING_DDEG || gps.home_heading_ddeg > GHST_MAX_HEADING_DDEG {
        return Err(EncodeError::ValueOutOfRange);
    }
    let spd = gps.groundspeed_cm_s.to_le_bytes();
    let hdg = gps.heading_ddeg.to_le_bytes();
    let dst = gps.home_dist_10m.to_le_bytes();
    let home_hdg = gps.home_heading_ddeg.to_le_bytes();
    let payload: [u8; GHST_STANDARD_PAYLOAD_LEN] = [
        spd[0],
        spd[1],
        hdg[0],
        hdg[1],
        gps.satellites,
        dst[0],
        dst[1],
        home_hdg[0],
        home_hdg[1],
        gps.flags,
    ];
    finalize_ghst_frame(GHST_ADDR_RX, GHST_DL_GPS_SECONDARY, &payload, out)
}

/// Zero-allocation 18-byte streaming Ghost (`GHST`) byte parser with single-byte sliding resynchronization.
///
/// Recognizes both `0x82` (`GHST_ADDR_FC` uplink) and `0x89` (`GHST_ADDR_RX` downlink telemetry)
/// so half-duplex TX echoes on single-wire half-duplex UART are consumed cleanly as validated
/// frames without interior false syncs, while corrupted candidates advance by 1 byte so adjacent
/// `0x82` RC packets are never dropped.
///
/// Because every maximal Ghost frame (`frame_length <= 16`, `total_len <= 18`) is either consumed
/// or advanced by at least 1 byte once `len == 18`, `self.len < GHST_MAX_PACKET_LEN` (`<= 17`)
/// holds strictly before and after every [`GhstParser::push_byte`].
#[derive(Debug)]
pub struct GhstParser {
    window: SlidingFrameWindow<GHST_MAX_PACKET_LEN>,
}

impl Default for GhstParser {
    fn default() -> Self {
        Self::new()
    }
}

impl GhstParser {
    pub const fn new() -> Self {
        Self {
            window: SlidingFrameWindow::new(),
        }
    }

    pub fn reset(&mut self) {
        self.window.reset();
    }

    pub const fn buffered_len(&self) -> usize {
        self.window.buffered_len()
    }

    /// Pushes one raw UART byte into the 18-byte sliding window and polls once.
    ///
    /// When [`GhstParser::push_byte`] returns `Some(Err(_))` after rejecting a long false-sync
    /// candidate, callers may loop `while let Some(res) = parser.poll()` to drain any complete
    /// shorter frame already buffered inside the window.
    pub fn push_byte(&mut self, byte: u8) -> Option<Result<GhstPacket, GhstError>> {
        self.window.push_byte(
            byte,
            GHST_MIN_FRAME_LEN_FIELD,
            GHST_MAX_FRAME_LEN_FIELD,
            is_valid_ghst_addr,
            GhstError::InvalidFrameLength,
            |expected, computed| GhstError::CrcMismatch { expected, computed },
            |err| matches!(err, GhstError::UnsupportedPacketType(_)),
            decode_verified_ghst_body,
        )
    }

    /// Attempts to decode or advance the earliest candidate frame in the sliding window.
    pub fn poll(&mut self) -> Option<Result<GhstPacket, GhstError>> {
        self.window.poll(
            GHST_MIN_FRAME_LEN_FIELD,
            GHST_MAX_FRAME_LEN_FIELD,
            is_valid_ghst_addr,
            GhstError::InvalidFrameLength,
            |expected, computed| GhstError::CrcMismatch { expected, computed },
            |err| matches!(err, GhstError::UnsupportedPacketType(_)),
            decode_verified_ghst_body,
        )
    }
}

/// Complete, pre-arm-safe Ghost raw RC + link snapshot ready to convert via
/// [`crate::RcMuxSnapshot::from_ghst`] and project with [`crate::RcMuxSnapshot::to_crsf_input`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GhstMuxSnapshot {
    /// Actual MCU receive timestamp of the packet that emitted this snapshot.
    pub last_rx_us: u64,
    /// Real MCU receive timestamp of the required `0x10` (`Ch 5–8`) channel frame (or disconnect time).
    pub last_frame_us: u64,
    /// Real MCU receive timestamp of the required `0x13` (`GhstLinkStatistics`) frame (or disconnect time).
    pub last_link_stats_us: u64,
    /// Real MCU receive timestamp of the optional `0x11` (`Ch 9–12`) bank while fresh (`None` if unseen or expired).
    pub last_ch9_to_12_us: Option<u64>,
    /// Real MCU receive timestamp of the optional `0x12` (`Ch 13–16`) bank while fresh (`None` if unseen or expired).
    pub last_ch13_to_16_us: Option<u64>,
    pub channels: [u16; GHST_NUM_CHANNELS],
    pub stats: GhstLinkStatistics,
}

/// Stateful Ghost multiplexed channel and link-readiness assembler protecting `CommandMux` pre-arm latching.
///
/// Built on the shared 3-state [`LinkState`] machine:
/// 1. Ignores `0x89` half-duplex telemetry echoes and rejects out-of-range `link_quality > 100`
///    **before** updating `last_uplink_us` or evaluating rollback/silence timers.
/// 2. Resets state across any overall inter-uplink gap exceeding [`GHST_TIMEOUT_US`] (`150_000 us`)
///    or backward-clock timestamp (`now_us < last_uplink_us`), emitting one neutral `link_quality == 0`
///    disconnect snapshot on rollback whenever a disconnect is owed.
/// 3. Tracks `GhstLinkStatistics` (`0x13`) and `Ch 5–8` (`0x10`) ages independently against
///    [`GHST_TIMEOUT_US`], keeping optional `Ch 9–12` and `Ch 13–16` aux ages local.
/// 4. Accepts auxiliary channel banks (`0x10..=0x12`) only once healthy `0x13` (`1..=100`) is
///    established in the current connection window, and reports exact real `last_frame_us`
///    (`Ch 5–8` time) and `last_link_stats_us` (`0x13` time) on emitted snapshots.
/// 5. Clears readiness on `link_quality == 0`, emitting one disconnect snapshot when owed.
#[derive(Debug, Clone)]
pub struct GhstLinkTracker {
    channels: [u16; GHST_NUM_CHANNELS],
    last_uplink_us: Option<u64>,
    state: LinkState<GhstLinkStatistics>,
    last_link_stats: Option<GhstLinkStatistics>,
    last_ch9_to_12_us: Option<u64>,
    last_ch13_to_16_us: Option<u64>,
}

impl Default for GhstLinkTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl GhstLinkTracker {
    pub const fn new() -> Self {
        Self {
            channels: [GHST_TICKS_MID; GHST_NUM_CHANNELS],
            last_uplink_us: None,
            state: LinkState::new(),
            last_link_stats: None,
            last_ch9_to_12_us: None,
            last_ch13_to_16_us: None,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    pub const fn is_ready(&self) -> bool {
        self.state.is_ready()
    }

    pub const fn last_uplink_us(&self) -> Option<u64> {
        self.last_uplink_us
    }

    pub const fn last_link_stats_us(&self) -> Option<u64> {
        self.state.stats_us()
    }

    pub const fn last_ch5_to_8_us(&self) -> Option<u64> {
        self.state.channels_us()
    }

    pub const fn link_statistics(&self) -> Option<GhstLinkStatistics> {
        self.last_link_stats
    }

    /// Builds a `link_quality == 0` disconnect snapshot carrying raw channel ticks (`[GHST_TICKS_MID; 16]`
    /// on backward-clock rollback: bipolar roll/pitch/yaw = `0.0`, switches `Ch 5`/`Ch 6` = `false`,
    /// unipolar raw midpoint throttle = `0.5`, which never commands motion because `link_quality == 0`
    /// causes `CommandMux` to treat the snapshot as an immediate RC link loss).
    const fn disconnect_snapshot(
        now_us: u64,
        channels: [u16; GHST_NUM_CHANNELS],
    ) -> GhstMuxSnapshot {
        GhstMuxSnapshot {
            last_rx_us: now_us,
            last_frame_us: now_us,
            last_link_stats_us: now_us,
            last_ch9_to_12_us: None,
            last_ch13_to_16_us: None,
            channels,
            stats: GhstLinkStatistics {
                link_quality: 0,
                rssi_neg_dbm: u8::MAX,
                rf_mode: 0,
                tx_power_dbm: 0,
            },
        }
    }

    fn clear_aux_channels(&mut self) {
        self.channels[GHST_PRIMARY_CHANNELS..].fill(GHST_TICKS_MID);
        self.last_ch9_to_12_us = None;
        self.last_ch13_to_16_us = None;
    }

    /// Applies one decoded [`GhstPacket`] received at MCU monotonic timestamp `now_us`.
    pub fn push_packet(&mut self, now_us: u64, packet: &GhstPacket) -> Option<GhstMuxSnapshot> {
        if matches!(
            packet,
            GhstPacket::BatteryPack(_) | GhstPacket::GpsPrimary(_) | GhstPacket::GpsSecondary(_)
        ) {
            return None;
        }
        if let GhstPacket::LinkStatistics { stats, .. } = packet
            && !stats.is_valid_percentage()
        {
            return None;
        }

        if let Some(prev_us) = self.last_uplink_us {
            if now_us < prev_us {
                let emit_disconnect = self.state.disconnect_owed();
                self.reset();
                self.last_uplink_us = Some(now_us);
                return emit_disconnect.then_some(Self::disconnect_snapshot(now_us, self.channels));
            }
            if now_us - prev_us > GHST_TIMEOUT_US {
                let disconnect_owed = self.state.disconnect_owed();
                self.reset();
                self.state = LinkState::WaitingForLinkStats { disconnect_owed };
            }
        }

        if self
            .state
            .expire_if_stale(now_us, GHST_TIMEOUT_US, GHST_TIMEOUT_US)
        {
            self.last_link_stats = None;
            self.clear_aux_channels();
        } else {
            if matches!(
                self.last_ch9_to_12_us,
                Some(t) if !is_fresh_age(now_us, t, GHST_TIMEOUT_US)
            ) {
                self.last_ch9_to_12_us = None;
                self.channels[8..12].fill(GHST_TICKS_MID);
            }
            if matches!(
                self.last_ch13_to_16_us,
                Some(t) if !is_fresh_age(now_us, t, GHST_TIMEOUT_US)
            ) {
                self.last_ch13_to_16_us = None;
                self.channels[12..16].fill(GHST_TICKS_MID);
            }
        }

        self.last_uplink_us = Some(now_us);

        match packet {
            GhstPacket::RcChannels { bank, primary, aux } => {
                self.channels[..GHST_PRIMARY_CHANNELS].copy_from_slice(primary);
                if self.state.has_healthy_link() {
                    let start = bank.start_channel_index();
                    self.channels[start..start + GHST_AUX_BANK_CHANNELS].copy_from_slice(aux);
                    match bank {
                        GhstAuxBank::Ch5To8 => self.state.on_channels(now_us),
                        GhstAuxBank::Ch9To12 => self.last_ch9_to_12_us = Some(now_us),
                        GhstAuxBank::Ch13To16 => self.last_ch13_to_16_us = Some(now_us),
                    }
                }
            }
            GhstPacket::LinkStatistics { primary, stats } => {
                self.channels[..GHST_PRIMARY_CHANNELS].copy_from_slice(primary);
                if stats.link_quality == 0 {
                    let emit_disconnect = self.state.disconnect_owed();
                    self.clear_aux_channels();
                    self.last_link_stats = Some(*stats);
                    self.state.clear_on_disconnect_emitted();
                    return emit_disconnect.then_some(GhstMuxSnapshot {
                        last_rx_us: now_us,
                        last_frame_us: now_us,
                        last_link_stats_us: now_us,
                        last_ch9_to_12_us: None,
                        last_ch13_to_16_us: None,
                        channels: self.channels,
                        stats: *stats,
                    });
                }
                self.last_link_stats = Some(*stats);
                self.state.on_healthy_stats(*stats, now_us);
            }
            GhstPacket::RcPrimaryOnly { primary, .. } => {
                self.channels[..GHST_PRIMARY_CHANNELS].copy_from_slice(primary);
            }
            GhstPacket::BatteryPack(_)
            | GhstPacket::GpsPrimary(_)
            | GhstPacket::GpsSecondary(_) => unreachable!(),
        }

        match self.state {
            LinkState::Ready {
                stats,
                stats_us,
                channels_us,
            } => Some(GhstMuxSnapshot {
                last_rx_us: now_us,
                last_frame_us: channels_us,
                last_link_stats_us: stats_us,
                last_ch9_to_12_us: self.last_ch9_to_12_us,
                last_ch13_to_16_us: self.last_ch13_to_16_us,
                channels: self.channels,
                stats,
            }),
            LinkState::WaitingForLinkStats { .. }
            | LinkState::LinkHealthyAwaitingChannels { .. } => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{CRSF_TICKS_MAX, CRSF_TICKS_MID, CRSF_TICKS_MIN};
    use bbcore::{CommandMux, CrsfInput};
    use bbwire::ControlAuthority;

    // Hardware UART captures from Tier-1 BSD-3 PX4/PX4-Autopilot `test_data/ghst_rc_channels.txt`
    // (`ba31054992b00a5e59b73d1a1ce22b5b02efe312`):
    const PX4_CAPTURE_CH9_TO_12: [u8; 14] = [
        0x82, 0x0C, 0x11, 0xD8, 0x27, 0x7E, 0x5C, 0x87, 0x74, 0x7D, 0x7C, 0x7C, 0x7C, 0xCD,
    ];
    const PX4_CAPTURE_RSSI_LQ0: [u8; 14] = [
        0x82, 0x0C, 0x13, 0xD8, 0x27, 0x7E, 0x5C, 0x87, 0x74, 0x00, 0x0A, 0x05, 0x00, 0x2C,
    ];
    const PX4_CAPTURE_CH5_TO_8: [u8; 14] = [
        0x82, 0x0C, 0x10, 0xD8, 0x27, 0x7E, 0x5C, 0x87, 0x74, 0x7C, 0x7C, 0x1B, 0x1B, 0xEA,
    ];
    const PX4_CAPTURE_RSSI_LQ18: [u8; 14] = [
        0x82, 0x0C, 0x13, 0xD8, 0x27, 0x7E, 0x5E, 0x87, 0x74, 0x12, 0x0C, 0x05, 0x00, 0x55,
    ];
    const PX4_CAPTURE_RSSI_LQ100: [u8; 14] = [
        0x82, 0x0C, 0x13, 0xD8, 0x07, 0x7E, 0x5C, 0x87, 0x74, 0x64, 0x10, 0x05, 0x00, 0xEE,
    ];

    fn snap_to_crsf(snap: &GhstMuxSnapshot) -> CrsfInput {
        crate::RcMuxSnapshot::from_ghst(snap).to_crsf_input(&crate::RcChannelMap::AETR_DEFAULT)
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
    #[test]
    fn px4_hardware_captures_extension_bytes_and_primary_packing_parity() {
        assert_eq!(GhstAuxBank::Ch5To8.start_channel_index(), 4);
        assert_eq!(GhstAuxBank::Ch9To12.start_channel_index(), 8);
        assert_eq!(GhstAuxBank::Ch13To16.start_channel_index(), 12);
        assert_eq!(GhstAuxBank::Ch5To8.packet_type(), 0x10);
        assert_eq!(GhstAuxBank::Ch9To12.packet_type(), 0x11);
        assert_eq!(GhstAuxBank::Ch13To16.packet_type(), 0x12);

        // Exact 12-bit raw values on PX4_CAPTURE_CH9_TO_12: [0x07D8, 0x07E2, 0x075C, 0x0748]
        let raw6: [u8; 6] = [0xD8, 0x27, 0x7E, 0x5C, 0x87, 0x74];
        let raw12 = unpack_primary_channels_12bit(&raw6);
        assert_eq!(raw12, [2008, 2018, 1884, 1864]);
        assert_eq!(pack_primary_channels_12bit(&raw12).unwrap(), raw6);
        assert_eq!(unpack_primary_channels(&raw6), [1004, 1009, 942, 932]);

        // Verify all 5 PX4 hardware captures via decode_ghst_packet and split-chunk GhstParser
        let expected = [
            GhstPacket::RcChannels {
                bank: GhstAuxBank::Ch9To12,
                primary: [1004, 1009, 942, 932],
                aux: [1000, 992, 992, 992],
            },
            GhstPacket::LinkStatistics {
                primary: [1004, 1009, 942, 932],
                stats: GhstLinkStatistics {
                    link_quality: 0,
                    rssi_neg_dbm: 10,
                    rf_mode: 5,
                    tx_power_dbm: 0,
                },
            },
            GhstPacket::RcChannels {
                bank: GhstAuxBank::Ch5To8,
                primary: [1004, 1009, 942, 932],
                aux: [992, 992, 216, 216],
            },
            GhstPacket::LinkStatistics {
                primary: [1004, 1009, 943, 932],
                stats: GhstLinkStatistics {
                    link_quality: 18,
                    rssi_neg_dbm: 12,
                    rf_mode: 5,
                    tx_power_dbm: 0,
                },
            },
            GhstPacket::LinkStatistics {
                primary: [1004, 1008, 942, 932],
                stats: GhstLinkStatistics {
                    link_quality: 100,
                    rssi_neg_dbm: 16,
                    rf_mode: 5,
                    tx_power_dbm: 0,
                },
            },
        ];
        let captures = [
            PX4_CAPTURE_CH9_TO_12,
            PX4_CAPTURE_RSSI_LQ0,
            PX4_CAPTURE_CH5_TO_8,
            PX4_CAPTURE_RSSI_LQ18,
            PX4_CAPTURE_RSSI_LQ100,
        ];

        let mut concat = [0u8; 70];
        for (idx, frame) in captures.iter().enumerate() {
            assert_eq!(decode_ghst_packet(frame), Ok(expected[idx]));
            concat[idx * 14..(idx + 1) * 14].copy_from_slice(frame);
        }

        // Feed multi-chunk (3, 5, 7-byte irregular reads) through GhstParser::default()
        let mut parser = GhstParser::default();
        assert_eq!(parser.buffered_len(), 0);
        let mut stream_out = [None; 5];
        let mut out_idx = 0usize;
        let chunk_sizes = [3usize, 5, 7, 4, 9, 2, 11, 6, 8, 15];
        let mut offset = 0usize;
        for &chunk_len in &chunk_sizes {
            for &b in &concat[offset..offset + chunk_len] {
                if let Some(res) = parser.push_byte(b) {
                    stream_out[out_idx] = Some(res.expect("valid capture"));
                    out_idx += 1;
                }
            }
            offset += chunk_len;
        }
        assert_eq!(offset, concat.len());
        assert_eq!(out_idx, 5);
        assert_eq!(parser.buffered_len(), 0);
        for idx in 0..5 {
            assert_eq!(stream_out[idx], Some(expected[idx]));
        }

        // Verify Ch13-16 (0x12), RcPrimaryOnly (0x14 & 0x1F), and maximal 18-byte extended frame (`frame_len = 16`)
        let mut buf = [0u8; GHST_MAX_PACKET_LEN];
        let ch13_wire = encode_ghst_rc_channels(
            GhstAuxBank::Ch13To16,
            &[CRSF_TICKS_MIN, CRSF_TICKS_MID, CRSF_TICKS_MAX, 1500],
            &[200, 992, 1600, 2040],
            &mut buf,
        )
        .unwrap();
        assert_eq!(
            decode_ghst_packet(ch13_wire),
            Ok(GhstPacket::RcChannels {
                bank: GhstAuxBank::Ch13To16,
                primary: [CRSF_TICKS_MIN, CRSF_TICKS_MID, CRSF_TICKS_MAX, 1500],
                aux: [200, 992, 1600, 2040],
            })
        );

        let mut ext18 = [0u8; GHST_MAX_PACKET_LEN];
        ext18[..13].copy_from_slice(&PX4_CAPTURE_CH5_TO_8[..13]);
        ext18[1] = GHST_MAX_FRAME_LEN_FIELD; // 16 -> 14 payload bytes (4 extension bytes) + type + crc = 18
        ext18[13..17].copy_from_slice(&[0xDE, 0xAD, 0xBE, 0xEF]);
        ext18[17] = crsf_crc8(&ext18[2..17]);
        assert_eq!(decode_ghst_packet(&ext18), Ok(expected[2]));

        for ptype in [0x14u8, GHST_UL_RC_CHANS_HS4_LAST] {
            let mut pri_only = PX4_CAPTURE_CH5_TO_8;
            pri_only[2] = ptype;
            pri_only[9..13].copy_from_slice(&[0xAA, 0xBB, 0xCC, 0xDD]);
            pri_only[13] = crsf_crc8(&pri_only[2..13]);
            assert_eq!(
                decode_ghst_packet(&pri_only),
                Ok(GhstPacket::RcPrimaryOnly {
                    packet_type: ptype,
                    primary: [1004, 1009, 942, 932],
                    raw_aux: [0xAA, 0xBB, 0xCC, 0xDD],
                })
            );
        }

        // Range validation on primary / aux channel encoders and output buffer size
        assert_eq!(
            pack_primary_channels_12bit(&[0, 0, 0x1000, 0]),
            Err(EncodeError::ChannelOutOfRange {
                channel: 2,
                value: 0x1000
            })
        );
        assert_eq!(
            pack_primary_channels(&[0, 2048, 0, 0]),
            Err(EncodeError::ChannelOutOfRange {
                channel: 1,
                value: 2048
            })
        );
        assert_eq!(
            encode_ghst_rc_channels(
                GhstAuxBank::Ch9To12,
                &[992; 4],
                &[992, 992, 992, 2048],
                &mut buf
            ),
            Err(EncodeError::ChannelOutOfRange {
                channel: 11,
                value: 2048
            })
        );
        let mut short_out = [0u8; GHST_STANDARD_PACKET_LEN - 1];
        assert_eq!(
            encode_ghst_link_statistics(
                &[992; 4],
                &GhstLinkStatistics {
                    link_quality: 99,
                    rssi_neg_dbm: 40,
                    rf_mode: 5,
                    tx_power_dbm: -10,
                },
                &mut short_out
            ),
            Err(EncodeError::OutputBufferTooSmall)
        );

        // Link-quality percentage boundary validation (`0` and `100` valid; `101` and `255` rejected)
        for valid_lq in [0u8, GHST_MAX_LINK_QUALITY] {
            let stats = GhstLinkStatistics {
                link_quality: valid_lq,
                rssi_neg_dbm: 40,
                rf_mode: 5,
                tx_power_dbm: 20,
            };
            let encoded = encode_ghst_link_statistics(&[992; 4], &stats, &mut buf).unwrap();
            assert_eq!(
                decode_ghst_packet(encoded),
                Ok(GhstPacket::LinkStatistics {
                    primary: [992; 4],
                    stats,
                })
            );
        }
        for invalid_lq in [101u8, u8::MAX] {
            assert_eq!(
                encode_ghst_link_statistics(
                    &[992; 4],
                    &GhstLinkStatistics {
                        link_quality: invalid_lq,
                        rssi_neg_dbm: 40,
                        rf_mode: 5,
                        tx_power_dbm: 20,
                    },
                    &mut buf
                ),
                Err(EncodeError::ValueOutOfRange)
            );

            let mut bad_lq_wire = PX4_CAPTURE_RSSI_LQ0;
            bad_lq_wire[9] = invalid_lq;
            bad_lq_wire[13] = crsf_crc8(&bad_lq_wire[2..13]);
            assert_eq!(
                decode_ghst_packet(&bad_lq_wire),
                Err(GhstError::InvalidPayload)
            );
            let mut lq_parser = GhstParser::new();
            let mut stream_res = None;
            for &b in &bad_lq_wire {
                if let Some(res) = lq_parser.push_byte(b) {
                    stream_res = Some(res);
                }
            }
            assert_eq!(stream_res, Some(Err(GhstError::InvalidPayload)));
        }
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
    #[test]
    fn downlink_telemetry_little_endian_wire_layout_and_bounds() {
        let mut buf = [0u8; GHST_STANDARD_PACKET_LEN];

        // 1. 0x23 GHST_DL_PACK_STAT (16.80 V = 1680 = 0x0690, 12.50 A = 1250 = 0x04E2, 2450 mAh = 245 = 0x00F5)
        let pack = GhstBatteryPack {
            voltage_10mv: 1_680,
            current_10ma: 1_250,
            consumed_10mah: 245,
            reserved: [0x11, 0x22, 0x33, 0x44],
        };
        let encoded_pack = encode_ghst_battery_pack(&pack, &mut buf).unwrap();
        assert_eq!(
            &encoded_pack[..13],
            &[
                0x89, 0x0C, 0x23, 0x90, 0x06, 0xE2, 0x04, 0xF5, 0x00, 0x11, 0x22, 0x33, 0x44
            ]
        );
        assert_eq!(encoded_pack[13], crsf_crc8(&encoded_pack[2..13]));
        assert_eq!(
            decode_ghst_packet(encoded_pack),
            Ok(GhstPacket::BatteryPack(pack))
        );

        // 2. 0x25 GHST_DL_GPS_PRIMARY (negative lon and negative below-sea-level alt in LE two's complement)
        let gps1 = GhstGpsPrimary {
            latitude_deg_e7: 377_749_000,
            longitude_deg_e7: -1_224_194_000,
            altitude_m: -42,
        };
        let encoded_gps1 = encode_ghst_gps_primary(&gps1, &mut buf).unwrap();
        assert_eq!(&encoded_gps1[..3], &[0x89, 0x0C, 0x25]);
        assert_eq!(&encoded_gps1[3..7], &377_749_000i32.to_le_bytes());
        assert_eq!(&encoded_gps1[7..11], &(-1_224_194_000i32).to_le_bytes());
        assert_eq!(&encoded_gps1[11..13], &(-42i16).to_le_bytes());
        assert_eq!(
            decode_ghst_packet(encoded_gps1),
            Ok(GhstPacket::GpsPrimary(gps1))
        );

        // 3. 0x26 GHST_DL_GPS_SECONDARY (exact 3600 boundary allowed; 3601 rejected on both encode & decode)
        let gps2 = GhstGpsSecondary {
            groundspeed_cm_s: 1_525,
            heading_ddeg: GHST_MAX_HEADING_DDEG,
            satellites: 16,
            home_dist_10m: 340,
            home_heading_ddeg: GHST_MAX_HEADING_DDEG,
            flags: GHST_GPS_FLAG_FIX | GHST_GPS_FLAG_FIX_HOME,
        };
        let encoded_gps2 = encode_ghst_gps_secondary(&gps2, &mut buf).unwrap();
        assert_eq!(&encoded_gps2[..3], &[0x89, 0x0C, 0x26]);
        assert_eq!(&encoded_gps2[3..5], &1_525u16.to_le_bytes());
        assert_eq!(&encoded_gps2[5..7], &3_600u16.to_le_bytes());
        assert_eq!(encoded_gps2[7], 16);
        assert_eq!(&encoded_gps2[8..10], &340u16.to_le_bytes());
        assert_eq!(&encoded_gps2[10..12], &3_600u16.to_le_bytes());
        assert_eq!(encoded_gps2[12], 0x03);
        assert_eq!(
            decode_ghst_packet(encoded_gps2),
            Ok(GhstPacket::GpsSecondary(gps2))
        );
        let good_gps2_wire = buf;

        assert_eq!(
            encode_ghst_gps_secondary(
                &GhstGpsSecondary {
                    heading_ddeg: GHST_MAX_HEADING_DDEG + 1,
                    ..gps2
                },
                &mut buf
            ),
            Err(EncodeError::ValueOutOfRange)
        );
        assert_eq!(
            encode_ghst_gps_secondary(
                &GhstGpsSecondary {
                    home_heading_ddeg: GHST_MAX_HEADING_DDEG + 1,
                    ..gps2
                },
                &mut buf
            ),
            Err(EncodeError::ValueOutOfRange)
        );

        let mut bad_hdg_wire = good_gps2_wire;
        bad_hdg_wire[5..7].copy_from_slice(&3_601u16.to_le_bytes());
        bad_hdg_wire[13] = crsf_crc8(&bad_hdg_wire[2..13]);
        assert_eq!(
            decode_ghst_packet(&bad_hdg_wire),
            Err(GhstError::InvalidPayload)
        );

        let mut bad_home_hdg_wire = good_gps2_wire;
        bad_home_hdg_wire[10..12].copy_from_slice(&3_601u16.to_le_bytes());
        bad_home_hdg_wire[13] = crsf_crc8(&bad_home_hdg_wire[2..13]);
        assert_eq!(
            decode_ghst_packet(&bad_home_hdg_wire),
            Err(GhstError::InvalidPayload)
        );
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
    #[test]
    fn bad_crc_half_duplex_echo_and_false_sync_sliding_resync() {
        // Every single-bit flip in type/payload/CRC must be rejected
        for idx in 2..PX4_CAPTURE_CH5_TO_8.len() {
            for bit in 0..8u8 {
                let mut corrupted = PX4_CAPTURE_CH5_TO_8;
                corrupted[idx] ^= 1u8 << bit;
                assert!(decode_ghst_packet(&corrupted).is_err());
            }
        }

        // Exact framing error coverage on decode_ghst_packet
        assert_eq!(
            decode_ghst_packet(&[0x82, 0x0C, 0x10]),
            Err(GhstError::IncompleteFrame)
        );
        assert_eq!(
            decode_ghst_packet(&PX4_CAPTURE_CH5_TO_8[..13]),
            Err(GhstError::IncompleteFrame)
        );
        let mut trailing = [0u8; 15];
        trailing[..14].copy_from_slice(&PX4_CAPTURE_CH5_TO_8);
        trailing[14] = 0x82;
        assert_eq!(decode_ghst_packet(&trailing), Err(GhstError::TrailingBytes));
        assert_eq!(
            decode_ghst_packet(&[0xC8, 0x02, 0x10, 0x00]),
            Err(GhstError::InvalidSyncByte(0xC8))
        );
        assert_eq!(
            decode_ghst_packet(&[0x82, 0x01, 0x10, 0x00]),
            Err(GhstError::InvalidFrameLength(1))
        );
        assert_eq!(
            decode_ghst_packet(&[0x82, 0x11, 0x10, 0x00]),
            Err(GhstError::InvalidFrameLength(17))
        );
        // Minimum valid length (`frame_len = 2`, `total_len = 4`) on known type fails InvalidPayload
        let min_short = [0x82, 0x02, 0x10, crsf_crc8(&[0x10])];
        assert_eq!(
            decode_ghst_packet(&min_short),
            Err(GhstError::InvalidPayload)
        );
        // Truncated 9-byte payload (`frame_len = 11`, `total_len = 13`) fails InvalidPayload
        let mut short13 = [0u8; 13];
        short13[0] = 0x82;
        short13[1] = 11;
        short13[2] = 0x10;
        short13[12] = crsf_crc8(&short13[2..12]);
        assert_eq!(decode_ghst_packet(&short13), Err(GhstError::InvalidPayload));

        // Raw-12-bit 0x30 on 0x82 and cross-address types (0x23 on 0x82, 0x10 on 0x89) return UnsupportedPacketType
        let mut raw12_frame = PX4_CAPTURE_CH5_TO_8;
        raw12_frame[2] = 0x30;
        raw12_frame[13] = crsf_crc8(&raw12_frame[2..13]);
        assert_eq!(
            decode_ghst_packet(&raw12_frame),
            Err(GhstError::UnsupportedPacketType(0x30))
        );

        let mut cross_ul = PX4_CAPTURE_CH5_TO_8;
        cross_ul[2] = GHST_DL_PACK_STAT;
        cross_ul[13] = crsf_crc8(&cross_ul[2..13]);
        assert_eq!(
            decode_ghst_packet(&cross_ul),
            Err(GhstError::UnsupportedPacketType(GHST_DL_PACK_STAT))
        );

        let mut cross_dl = PX4_CAPTURE_CH5_TO_8;
        cross_dl[0] = GHST_ADDR_RX;
        assert_eq!(
            decode_ghst_packet(&cross_dl),
            Err(GhstError::UnsupportedPacketType(GHST_UL_RC_CHANS_HS4_5TO8))
        );

        // Single-wire half-duplex stream containing:
        //  1. Leading noise `[0x00, 0xFF, 0x55]`
        //  2. False sync `[0x82]` (`0x89` becomes invalid frame_len `137`) immediately before echoed `0x89` BatteryPack containing interior `0x82`/`0x89` bytes!
        //  3. CRC-valid short `min_short` (`InvalidPayload`) immediately before `PX4_CAPTURE_CH5_TO_8`
        //  4. Unhandled `0x30` Raw-12-bit frame (`UnsupportedPacketType` — consumed whole despite interior `0x82` payload byte!)
        //  5. False 18-byte sync `[0x82, 0x10]` wrapping `PX4_CAPTURE_RSSI_LQ100` inside it
        let mut echoed_bat = [0u8; GHST_STANDARD_PACKET_LEN];
        encode_ghst_battery_pack(
            &GhstBatteryPack {
                voltage_10mv: 0x8289, // interior sync-like bytes inside echoed telemetry!
                current_10ma: 0x0C82,
                consumed_10mah: 100,
                reserved: [0x82, 0x0C, 0x10, 0x89],
            },
            &mut echoed_bat,
        )
        .unwrap();

        let mut raw12_with_interior_sync = raw12_frame;
        raw12_with_interior_sync[9..13].copy_from_slice(&[0x82, 0x0C, 0x10, 0x89]);
        raw12_with_interior_sync[13] = crsf_crc8(&raw12_with_interior_sync[2..13]);

        let mut stream = [0u8; 128];
        let mut n = 0usize;
        stream[n..n + 3].copy_from_slice(&[0x00, 0xFF, 0x55]);
        n += 3;
        stream[n] = 0x82;
        n += 1;
        stream[n..n + 14].copy_from_slice(&echoed_bat);
        n += 14;
        stream[n..n + 4].copy_from_slice(&min_short);
        n += 4;
        stream[n..n + 14].copy_from_slice(&PX4_CAPTURE_CH5_TO_8);
        n += 14;
        stream[n..n + 14].copy_from_slice(&raw12_with_interior_sync);
        n += 14;
        stream[n..n + 2].copy_from_slice(&[0x82, 0x10]); // false 18-byte candidate
        n += 2;
        stream[n..n + 14].copy_from_slice(&PX4_CAPTURE_RSSI_LQ100);
        n += 14;
        stream[n..n + 2].copy_from_slice(&[0x55, 0x55]);
        n += 2;

        let mut parser = GhstParser::new();
        let mut ok_pkts = [None; 4];
        let mut ok_count = 0usize;
        let mut saw_invalid_len = false;
        let mut saw_invalid_payload = false;
        let mut saw_unsupported = false;
        let mut saw_crc_mismatch = false;

        for &b in &stream[..n] {
            let mut next = parser.push_byte(b);
            assert!(parser.buffered_len() < GHST_MAX_PACKET_LEN);
            while let Some(res) = next {
                match res {
                    Ok(pkt) => {
                        ok_pkts[ok_count] = Some(pkt);
                        ok_count += 1;
                    }
                    Err(GhstError::InvalidFrameLength(0x89)) => saw_invalid_len = true,
                    Err(GhstError::InvalidPayload) => saw_invalid_payload = true,
                    Err(GhstError::UnsupportedPacketType(0x30)) => saw_unsupported = true,
                    Err(GhstError::CrcMismatch { .. }) => saw_crc_mismatch = true,
                    Err(_) => {}
                }
                next = parser.poll();
            }
        }

        assert!(saw_invalid_len);
        assert!(saw_invalid_payload);
        assert!(saw_unsupported);
        assert!(saw_crc_mismatch);
        assert_eq!(ok_count, 3);
        assert!(matches!(ok_pkts[0], Some(GhstPacket::BatteryPack(_))));
        assert!(matches!(
            ok_pkts[1],
            Some(GhstPacket::RcChannels {
                bank: GhstAuxBank::Ch5To8,
                ..
            })
        ));
        assert!(matches!(
            ok_pkts[2],
            Some(GhstPacket::LinkStatistics {
                stats: GhstLinkStatistics {
                    link_quality: 100,
                    ..
                },
                ..
            })
        ));

        // Verify parser.reset() clears buffered partial bytes
        assert_eq!(parser.push_byte(GHST_ADDR_FC), None);
        assert_eq!(parser.buffered_len(), 1);
        parser.reset();
        assert_eq!(parser.buffered_len(), 0);
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
    #[test]
    fn ghst_link_tracker_protects_command_mux_prearm_latch_across_boot_gaps_echoes_and_fades() {
        let idle_primary = [
            CRSF_TICKS_MID,
            CRSF_TICKS_MID,
            CRSF_TICKS_MIN,
            CRSF_TICKS_MID,
        ];
        let stats_ok = GhstLinkStatistics {
            link_quality: 98,
            rssi_neg_dbm: 32,
            rf_mode: 5,
            tx_power_dbm: 20,
        };
        let stats_fade = GhstLinkStatistics {
            link_quality: 0,
            rssi_neg_dbm: 110,
            rf_mode: 5,
            tx_power_dbm: 20,
        };
        let pkt_ch9_12 = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch9To12,
            primary: idle_primary,
            aux: [1400, 1408, 1416, 1424],
        };
        let pkt_ch13_16 = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch13To16,
            primary: idle_primary,
            aux: [1600, 1608, 1616, 1624],
        };
        let pkt_arm_high = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch5To8,
            primary: idle_primary,
            aux: [1808, 1808, 992, 992], // Ch 5 Arm HIGH, Ch 6 Override HIGH
        };
        let pkt_arm_low = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch5To8,
            primary: idle_primary,
            aux: [200, 1808, 992, 992], // Ch 5 Arm LOW, Ch 6 Override HIGH
        };
        let pkt_ls_ok = GhstPacket::LinkStatistics {
            primary: idle_primary,
            stats: stats_ok,
        };
        let pkt_ls_fade = GhstPacket::LinkStatistics {
            primary: idle_primary,
            stats: stats_fade,
        };
        let pkt_echo = GhstPacket::BatteryPack(GhstBatteryPack {
            voltage_10mv: 1680,
            current_10ma: 500,
            consumed_10mah: 40,
            reserved: [0; 4],
        });

        let mut tracker = GhstLinkTracker::default();
        let mut mux = CommandMux::new();
        assert!(!tracker.is_ready());
        assert_eq!(tracker.last_uplink_us(), None);
        assert_eq!(tracker.last_link_stats_us(), None);
        assert_eq!(tracker.last_ch5_to_8_us(), None);
        assert_eq!(tracker.link_statistics(), None);

        // 1. Cold-start pre-health failsafe protection:
        //    Receiver emits pre-lock failsafe `0x10` (`Ch 5 = 200` LOW, idle throttle) + `0x11` + `0x12`
        //    BEFORE first healthy `0x13` (`lq = 98`), while pilot's physical arm switch is held HIGH.
        //    Tracker MUST ignore pre-health `Ch 5–16` frames so `0x13` does NOT publish failsafe `Ch 5 = low`
        //    and live `0x10` (`Ch 5 = high`) cannot bypass CommandMux's pre-arm latch!
        assert_eq!(tracker.push_packet(6_000, &pkt_arm_low), None);
        assert_eq!(tracker.push_packet(10_000, &pkt_ch9_12), None);
        assert_eq!(tracker.push_packet(14_000, &pkt_ch13_16), None);
        assert_eq!(tracker.last_ch5_to_8_us(), None);
        assert_eq!(tracker.push_packet(18_000, &pkt_ls_ok), None);
        assert!(!tracker.is_ready());
        assert_eq!(tracker.last_uplink_us(), Some(18_000));
        assert_eq!(tracker.last_link_stats_us(), Some(18_000));
        assert_eq!(tracker.last_ch5_to_8_us(), None);
        assert_eq!(tracker.link_statistics(), Some(stats_ok));

        let boot_snap = tracker
            .push_packet(22_000, &pkt_arm_high)
            .expect("ready once post-health 0x10 arrives after healthy 0x13");
        assert!(tracker.is_ready());
        assert_eq!(boot_snap.last_frame_us, 22_000);
        assert_eq!(boot_snap.last_link_stats_us, 18_000);
        assert_eq!(boot_snap.last_ch9_to_12_us, None);
        assert_eq!(boot_snap.last_ch13_to_16_us, None);
        assert_eq!(boot_snap.channels[8..16], [GHST_TICKS_MID; 8]);
        let boot_input = snap_to_crsf(&boot_snap);
        assert!(boot_input.arm_switch_active);
        assert!(boot_input.override_switch_active);

        mux.update_crsf(boot_input);
        let out_boot = mux.step(22_000);
        assert!(
            !out_boot.armed && !mux.seen_clean_disarm(),
            "pre-health failsafe Ch5=low followed by live Ch5=high must NOT arm CommandMux"
        );
        assert_eq!(out_boot.authority(), ControlAuthority::DirectCrsfOverride);

        // Post-health 0x11 and 0x12 populate Ch 9–16, and RcPrimaryOnly updates sticks while ready
        let ch9_snap = tracker.push_packet(24_000, &pkt_ch9_12).unwrap();
        assert_eq!(ch9_snap.last_ch9_to_12_us, Some(24_000));
        assert_eq!(ch9_snap.last_ch13_to_16_us, None);
        assert_eq!(ch9_snap.channels[8], 1400);
        let ch13_snap = tracker.push_packet(25_000, &pkt_ch13_16).unwrap();
        assert_eq!(ch13_snap.last_ch9_to_12_us, Some(24_000));
        assert_eq!(ch13_snap.last_ch13_to_16_us, Some(25_000));
        assert_eq!(ch13_snap.channels[12], 1600);

        let tilted_primary = [CRSF_TICKS_MAX, CRSF_TICKS_MIN, CRSF_TICKS_MIN, 1200];
        let pri_snap = tracker
            .push_packet(
                26_000,
                &GhstPacket::RcPrimaryOnly {
                    packet_type: 0x14,
                    primary: tilted_primary,
                    raw_aux: [0; 4],
                },
            )
            .unwrap();
        let pri_input = snap_to_crsf(&pri_snap);
        assert!((pri_input.roll_norm - 1.0).abs() <= 1e-5);
        assert!((pri_input.pitch_norm - (-1.0)).abs() <= 1e-5);
        assert!((pri_input.throttle_norm - 0.0).abs() <= 1e-5);
        assert!(pri_input.yaw_norm > 0.2);

        // 2. Pilot cycles live post-health Ch 5 LOW at idle throttle -> clean disarm observed -> Ch 5 HIGH -> arms!
        let disarm_snap = tracker.push_packet(30_000, &pkt_arm_low).unwrap();
        let disarm_input = snap_to_crsf(&disarm_snap);
        assert!(!disarm_input.arm_switch_active);
        mux.update_crsf(disarm_input);
        assert!(mux.seen_clean_disarm());
        assert!(!mux.is_armed());

        let ls_refresh = tracker.push_packet(32_000, &pkt_ls_ok).unwrap();
        mux.update_crsf(snap_to_crsf(&ls_refresh));
        let arm_snap = tracker.push_packet(34_000, &pkt_arm_high).unwrap();
        assert_eq!(arm_snap.last_frame_us, 34_000);
        assert_eq!(arm_snap.last_link_stats_us, 32_000);
        mux.update_crsf(snap_to_crsf(&arm_snap));
        let out_armed = mux.step(34_000);
        assert!(out_armed.armed);

        // 3. Exact 150_000 us boundary preserves readiness when both 0x13 and 0x10 stay <= 150_000 us;
        //    echoed 0x89 telemetry MUST NOT refresh last_uplink_us, last_link_stats_us, or last_ch5_to_8_us!
        let boundary_ls = tracker
            .push_packet(32_000 + GHST_TIMEOUT_US, &pkt_ls_ok)
            .expect("exact 150_000 us 0x13 age remains valid");
        assert_eq!(boundary_ls.last_frame_us, 34_000);
        assert_eq!(boundary_ls.last_link_stats_us, 182_000);
        assert_eq!(boundary_ls.last_ch9_to_12_us, None);
        assert_eq!(boundary_ls.last_ch13_to_16_us, None);
        assert_eq!(boundary_ls.channels[8..16], [GHST_TICKS_MID; 8]);
        mux.update_crsf(snap_to_crsf(&boundary_ls));
        assert!(mux.step(182_000).armed);

        let boundary_ch5 = tracker
            .push_packet(34_000 + GHST_TIMEOUT_US, &pkt_arm_high)
            .expect("exact 150_000 us 0x10 age remains valid");
        assert_eq!(boundary_ch5.last_frame_us, 184_000);
        assert_eq!(boundary_ch5.last_link_stats_us, 182_000);
        mux.update_crsf(snap_to_crsf(&boundary_ch5));
        assert!(mux.step(184_000).armed);

        // Echoed 0x89 telemetry at 250_000 us must return None AND leave all uplink timestamps untouched!
        assert_eq!(tracker.push_packet(250_000, &pkt_echo), None);
        assert_eq!(
            tracker.push_packet(
                250_500,
                &GhstPacket::GpsPrimary(GhstGpsPrimary {
                    latitude_deg_e7: 0,
                    longitude_deg_e7: 0,
                    altitude_m: 0,
                })
            ),
            None
        );
        assert_eq!(
            tracker.push_packet(
                251_000,
                &GhstPacket::GpsSecondary(GhstGpsSecondary {
                    groundspeed_cm_s: 0,
                    heading_ddeg: 0,
                    satellites: 0,
                    home_dist_10m: 0,
                    home_heading_ddeg: 0,
                    flags: 0,
                })
            ),
            None
        );
        assert_eq!(tracker.last_uplink_us(), Some(184_000));
        assert_eq!(tracker.last_link_stats_us(), Some(182_000));
        assert_eq!(tracker.last_ch5_to_8_us(), Some(184_000));

        // 4. Post-timeout (> 150_000 us) pre-health failsafe protection:
        //    Gap of 150_001 us (`184_000 + 150_001 = 334_001`) resets tracker; if receiver emits failsafe
        //    `0x10` (`Ch 5 = 200` LOW) + `0x11` BEFORE `0x13` (`lq = 98`), followed by live `0x10` (`Ch 5 = high`),
        //    CommandMux MUST stay disarmed (even without calling `mux.step` during the gap)!
        assert_eq!(tracker.push_packet(334_001, &pkt_arm_low), None);
        assert_eq!(tracker.push_packet(336_000, &pkt_ch9_12), None);
        assert!(!tracker.is_ready());
        assert_eq!(tracker.link_statistics(), None);
        assert_eq!(tracker.last_ch5_to_8_us(), None);
        assert_eq!(tracker.push_packet(338_000, &pkt_ls_ok), None);
        let reconnect_snap = tracker.push_packet(342_000, &pkt_arm_high).unwrap();
        assert_eq!(reconnect_snap.last_frame_us, 342_000);
        assert_eq!(reconnect_snap.last_link_stats_us, 338_000);
        assert_eq!(reconnect_snap.last_ch9_to_12_us, None);
        assert_eq!(reconnect_snap.last_ch13_to_16_us, None);
        assert_eq!(reconnect_snap.channels[8..16], [GHST_TICKS_MID; 8]);
        mux.update_crsf(snap_to_crsf(&reconnect_snap));
        assert!(
            !mux.step(342_000).armed && !mux.seen_clean_disarm(),
            "post-timeout pre-health failsafe Ch5=low must NOT re-arm CommandMux"
        );

        // Re-arm cleanly so we can test 0x13 `lq == 0` immediate fade disarm + failsafe aux rejection
        let s1 = tracker.push_packet(346_000, &pkt_arm_low).unwrap();
        mux.update_crsf(snap_to_crsf(&s1));
        let s2 = tracker.push_packet(350_000, &pkt_arm_high).unwrap();
        mux.update_crsf(snap_to_crsf(&s2));
        assert!(mux.step(350_000).armed);

        // 5. `0x13` with `lq == 0` emits ONE disconnect snapshot (disarming CommandMux immediately),
        //    clears aux state, ignores failsafe `pkt_arm_low` while `lq == 0`, and blocks hot-arm on RF recovery!
        let fade_snap = tracker
            .push_packet(354_000, &pkt_ls_fade)
            .expect("one-shot lq=0 disconnect snapshot");
        assert_eq!(fade_snap.stats.link_quality, 0);
        assert_eq!(fade_snap.channels[4..], [GHST_TICKS_MID; 12]);
        assert_eq!(fade_snap.last_ch9_to_12_us, None);
        assert_eq!(fade_snap.last_ch13_to_16_us, None);
        assert!(!tracker.is_ready());
        assert_eq!(tracker.last_link_stats_us(), None);
        assert_eq!(tracker.last_ch5_to_8_us(), None);
        mux.update_crsf(snap_to_crsf(&fade_snap));
        assert!(!mux.step(354_000).armed);

        // Second `lq == 0` frame and failsafe `0x10` (`Ch 5 = low`) during `lq == 0` must emit `None`
        assert_eq!(tracker.push_packet(358_000, &pkt_ls_fade), None);
        assert_eq!(tracker.push_packet(362_000, &pkt_arm_low), None);
        // RF recovers (`0x13` `lq = 98`) BEFORE fresh `0x10` (`Ch 5 = high`): must STILL wait for post-recovery `0x10`!
        assert_eq!(tracker.push_packet(366_000, &pkt_ls_ok), None);
        let post_fade_snap = tracker.push_packet(370_000, &pkt_arm_high).unwrap();
        assert_eq!(post_fade_snap.last_frame_us, 370_000);
        assert_eq!(post_fade_snap.last_link_stats_us, 366_000);
        assert_eq!(post_fade_snap.last_ch9_to_12_us, None);
        assert_eq!(post_fade_snap.last_ch13_to_16_us, None);
        assert_eq!(post_fade_snap.channels[8..16], [GHST_TICKS_MID; 8]);
        mux.update_crsf(snap_to_crsf(&post_fade_snap));
        assert!(
            !mux.step(370_000).armed && !mux.seen_clean_disarm(),
            "failsafe Ch5=low during lq==0 must not arm mux on recovery"
        );

        // 6. Armed backward-clock rollback into the active composite freshness interval:
        //    Re-arm `mux` and `unstepped_rollback_mux` cleanly (`last_link_stats_us = 378_000`,
        //    `last_ch5_to_8_us = 382_000`, cached `last_frame_us = 378_000`), then roll back to
        //    `380_000` (`380_000 < 382_000`, still inside `[378_000, 528_000]`!).
        //    Tracker MUST emit a one-shot `link_quality == 0` disconnect snapshot so `CommandMux`
        //    disarms immediately and requires a new clean switch cycle before re-arming!
        let mut unstepped_rollback_mux = CommandMux::new();
        let rb_low = tracker.push_packet(374_000, &pkt_arm_low).unwrap();
        mux.update_crsf(snap_to_crsf(&rb_low));
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&rb_low));
        let rb_ls = tracker.push_packet(378_000, &pkt_ls_ok).unwrap();
        mux.update_crsf(snap_to_crsf(&rb_ls));
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&rb_ls));
        let rb_high = tracker.push_packet(382_000, &pkt_arm_high).unwrap();
        assert_eq!(rb_high.last_frame_us, 382_000);
        assert_eq!(rb_high.last_link_stats_us, 378_000);
        mux.update_crsf(snap_to_crsf(&rb_high));
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&rb_high));
        assert!(mux.step(382_000).armed);
        assert!(unstepped_rollback_mux.step(382_000).armed);

        let rollback_snap = tracker
            .push_packet(380_000, &pkt_ls_ok)
            .expect("one-shot disconnect snapshot on backward clock while armed");
        assert_eq!(rollback_snap.last_frame_us, 380_000);
        assert_eq!(rollback_snap.last_link_stats_us, 380_000);
        assert_eq!(rollback_snap.stats.link_quality, 0);
        // Rollback resets all 16 raw channels to `GHST_TICKS_MID` (`992`) and clears aux bank
        // timestamps; projecting `link_quality == 0` fails closed with zeroed sticks and inactive switches:
        assert_eq!(rollback_snap.channels, [GHST_TICKS_MID; GHST_NUM_CHANNELS]);
        assert_eq!(rollback_snap.last_ch9_to_12_us, None);
        assert_eq!(rollback_snap.last_ch13_to_16_us, None);
        let rollback_input = snap_to_crsf(&rollback_snap);
        assert_eq!(rollback_input.link_quality, 0);
        assert!(!rollback_input.arm_switch_active);
        assert!(!rollback_input.override_switch_active);
        assert!((rollback_input.roll_norm - 0.0).abs() <= 1e-5);
        assert!((rollback_input.pitch_norm - 0.0).abs() <= 1e-5);
        assert!((rollback_input.yaw_norm - 0.0).abs() <= 1e-5);
        assert!((rollback_input.throttle_norm - 0.0).abs() <= 1e-5);
        assert!(!tracker.is_ready());
        assert_eq!(tracker.link_statistics(), None);
        assert_eq!(tracker.last_link_stats_us(), None);
        assert_eq!(tracker.last_ch5_to_8_us(), None);

        mux.update_crsf(snap_to_crsf(&rollback_snap));
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&rollback_snap));
        let out_rollback = mux.step(380_000);
        assert!(
            !out_rollback.armed && !mux.seen_clean_disarm(),
            "backward-clock reset must immediately disarm CommandMux"
        );
        assert_eq!(out_rollback.authority(), ControlAuthority::McuFailsafe);
        assert!(out_rollback.safe_envelope().is_zero_motion());
        assert!(!unstepped_rollback_mux.is_armed());

        // Second rollback while already disconnected returns `None`
        assert_eq!(tracker.push_packet(379_000, &pkt_ls_ok), None);

        // Post-rollback recovery: pre-health failsafe `Ch 5 = low` (`379_500`) + `0x13` (`380_000`) +
        // live `Ch 5 = high` (`380_500`) MUST NOT re-arm either mux; clean low->high cycle IS required!
        assert_eq!(tracker.push_packet(379_500, &pkt_arm_low), None);
        assert_eq!(tracker.push_packet(380_000, &pkt_ls_ok), None);
        let post_rb_hot = tracker.push_packet(380_500, &pkt_arm_high).unwrap();
        mux.update_crsf(snap_to_crsf(&post_rb_hot));
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&post_rb_hot));
        assert!(!mux.step(380_500).armed && !mux.seen_clean_disarm());
        assert!(
            !unstepped_rollback_mux.step(380_500).armed
                && !unstepped_rollback_mux.seen_clean_disarm()
        );

        let post_rb_low = tracker.push_packet(381_000, &pkt_arm_low).unwrap();
        mux.update_crsf(snap_to_crsf(&post_rb_low));
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&post_rb_low));
        let post_rb_arm = tracker.push_packet(381_500, &pkt_arm_high).unwrap();
        mux.update_crsf(snap_to_crsf(&post_rb_arm));
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&post_rb_arm));
        assert!(mux.step(381_500).armed);
        assert!(unstepped_rollback_mux.step(381_500).armed);

        // Timeout (`550_000 > 381_500 + 150_000`) followed by rollback (`385_000 < 550_000`, back inside
        // `[380_000, 530_000]`) ALSO emits the disconnect snapshot so an unstepped mux disarms!
        assert_eq!(tracker.push_packet(550_000, &pkt_ch9_12), None);
        let timeout_then_rb = tracker
            .push_packet(385_000, &pkt_ch9_12)
            .expect("disconnect snapshot when rolling back after un-notified timeout");
        assert_eq!(timeout_then_rb.stats.link_quality, 0);
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&timeout_then_rb));
        assert!(!unstepped_rollback_mux.step(385_000).armed);

        // Variant: an INVALID typed `link_quality = 101` sample is rejected BEFORE touching
        // `last_uplink_us`, readiness, or rollback state (matching `CrsfLinkTracker`).
        assert_eq!(tracker.push_packet(389_000, &pkt_ls_ok), None);
        let re_low = tracker.push_packet(390_000, &pkt_arm_low).unwrap();
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&re_low));
        let re_arm = tracker.push_packet(391_000, &pkt_arm_high).unwrap();
        assert_eq!(re_arm.last_frame_us, 391_000);
        assert_eq!(re_arm.last_link_stats_us, 389_000);
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&re_arm));
        assert!(unstepped_rollback_mux.step(391_000).armed);

        let pkt_ls_bad = GhstPacket::LinkStatistics {
            primary: idle_primary,
            stats: GhstLinkStatistics {
                link_quality: 101,
                ..stats_ok
            },
        };
        assert_eq!(tracker.push_packet(560_000, &pkt_ls_bad), None);
        assert_eq!(tracker.last_uplink_us(), Some(391_000));
        assert_eq!(tracker.last_link_stats_us(), Some(389_000));
        assert_eq!(tracker.last_ch5_to_8_us(), Some(391_000));
        assert_eq!(tracker.link_statistics(), Some(stats_ok));

        // Now a real valid packet after a `> 150_000 us` gap resets readiness while keeping
        // `disconnect_owed == true`, and a subsequent rollback disarms the unstepped mux:
        assert_eq!(tracker.push_packet(560_000, &pkt_ch9_12), None);
        assert_eq!(tracker.last_uplink_us(), Some(560_000));
        assert_eq!(tracker.last_link_stats_us(), None);
        assert_eq!(tracker.last_ch5_to_8_us(), None);
        assert_eq!(tracker.link_statistics(), None);

        let bad_timeout_rb = tracker
            .push_packet(392_000, &pkt_ls_ok)
            .expect("disconnect snapshot on rollback after timeout sample");
        assert_eq!(bad_timeout_rb.last_frame_us, 392_000);
        assert_eq!(bad_timeout_rb.last_link_stats_us, 392_000);
        assert_eq!(bad_timeout_rb.stats.link_quality, 0);
        assert_eq!(tracker.last_link_stats_us(), None);
        assert_eq!(tracker.last_ch5_to_8_us(), None);
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&bad_timeout_rb));
        assert!(
            !unstepped_rollback_mux.step(392_000).armed
                && !unstepped_rollback_mux.seen_clean_disarm()
        );
        // Second rollback emits no duplicate disconnect, and hot `Ch 5 = high` recovery stays disarmed
        assert_eq!(tracker.push_packet(391_500, &pkt_ls_ok), None);
        assert_eq!(tracker.push_packet(392_000, &pkt_ls_ok), None);
        let bad_rb_hot = tracker.push_packet(392_500, &pkt_arm_high).unwrap();
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&bad_rb_hot));
        assert!(
            !unstepped_rollback_mux.step(392_500).armed
                && !unstepped_rollback_mux.seen_clean_disarm()
        );
        let bad_rb_low = tracker.push_packet(393_000, &pkt_arm_low).unwrap();
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&bad_rb_low));
        let bad_rb_rearm = tracker.push_packet(393_500, &pkt_arm_high).unwrap();
        unstepped_rollback_mux.update_crsf(snap_to_crsf(&bad_rb_rearm));
        assert!(unstepped_rollback_mux.step(393_500).armed);

        tracker.reset();
        assert_eq!(tracker.last_uplink_us(), None);
        assert_eq!(tracker.last_link_stats_us(), None);
        assert_eq!(tracker.last_ch5_to_8_us(), None);
        assert_eq!(tracker.link_statistics(), None);
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
    #[test]
    fn ghst_link_tracker_enforces_link_quality_percentage_bounds_0_100_101_255() {
        let idle_primary = [
            CRSF_TICKS_MID,
            CRSF_TICKS_MID,
            CRSF_TICKS_MIN,
            CRSF_TICKS_MID,
        ];
        let pkt_arm_low = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch5To8,
            primary: idle_primary,
            aux: [200, 1808, 992, 992],
        };
        let pkt_arm_high = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch5To8,
            primary: idle_primary,
            aux: [1808, 1808, 992, 992],
        };
        let make_ls = |link_quality: u8| GhstPacket::LinkStatistics {
            primary: idle_primary,
            stats: GhstLinkStatistics {
                link_quality,
                rssi_neg_dbm: 35,
                rf_mode: 5,
                tx_power_dbm: 20,
            },
        };

        let mut tracker = GhstLinkTracker::new();
        let mut mux = CommandMux::new();

        // 1. Cold start: `0`, `101`, and `255` MUST NOT establish health or open the pre-arm gate!
        for bad_or_zero_lq in [0u8, 101u8, u8::MAX] {
            assert_eq!(tracker.push_packet(10_000, &make_ls(bad_or_zero_lq)), None);
            assert!(!tracker.is_ready());
            assert_eq!(tracker.last_link_stats_us(), None);
            assert_eq!(tracker.push_packet(12_000, &pkt_arm_low), None);
            assert_eq!(tracker.push_packet(14_000, &pkt_arm_high), None);
            assert!(!tracker.is_ready());
            assert_eq!(tracker.last_ch5_to_8_us(), None);
        }

        // 2. Boundary `100` (`GHST_MAX_LINK_QUALITY`) establishes health and allows clean arming!
        assert_eq!(tracker.push_packet(20_000, &make_ls(100)), None);
        assert_eq!(tracker.last_link_stats_us(), Some(20_000));
        let s_low = tracker.push_packet(24_000, &pkt_arm_low).unwrap();
        assert_eq!(s_low.stats.link_quality, 100);
        mux.update_crsf(snap_to_crsf(&s_low));
        let s_high = tracker.push_packet(28_000, &pkt_arm_high).unwrap();
        mux.update_crsf(snap_to_crsf(&s_high));
        assert!(mux.step(28_000).armed);

        // 3. Invalid typed inputs (`101` and `255`) while ready MUST NOT update `last_uplink_us`
        //    or extend `last_link_stats_us` (`20_000`), and cannot bridge a `> 150_000 us` silence gap!
        assert_eq!(tracker.push_packet(90_000, &make_ls(101)), None);
        assert_eq!(tracker.last_uplink_us(), Some(28_000));
        assert_eq!(tracker.last_link_stats_us(), Some(20_000));
        assert_eq!(tracker.link_statistics().unwrap().link_quality, 100);

        let keep_ch5 = tracker.push_packet(100_000, &pkt_arm_high).unwrap();
        assert_eq!(keep_ch5.last_frame_us, 100_000);
        assert_eq!(keep_ch5.last_link_stats_us, 20_000);
        mux.update_crsf(snap_to_crsf(&keep_ch5));
        assert!(mux.step(100_000).armed);

        assert_eq!(tracker.push_packet(160_000, &make_ls(u8::MAX)), None);
        assert_eq!(tracker.last_uplink_us(), Some(100_000));
        assert_eq!(tracker.last_link_stats_us(), Some(20_000));
        let exact_100 = tracker
            .push_packet(20_000 + GHST_TIMEOUT_US, &pkt_arm_high)
            .expect("valid 100% sample at 20_000 still valid at exact 170_000");
        assert_eq!(exact_100.last_frame_us, 170_000);
        assert_eq!(exact_100.last_link_stats_us, 20_000);
        mux.update_crsf(snap_to_crsf(&exact_100));
        assert!(mux.step(170_000).armed);

        // At `170_001` (`20_000 + 150_001`), health expires because `101` and `255` did NOT extend it!
        assert_eq!(tracker.push_packet(170_001, &pkt_arm_high), None);
        assert!(!tracker.is_ready());
        assert_eq!(tracker.link_statistics(), None);
        assert!(!mux.step(170_001).armed);

        // Explicit gap-bridging check: `[healthy 0x13 @ 500_000, malformed 0x13 (lq=101) @ 600_000, 0x10 @ 700_000]`
        // MUST NOT bridge the `200_000 us > 150_000 us` silence gap!
        let mut gap_tracker = GhstLinkTracker::new();
        assert_eq!(gap_tracker.push_packet(500_000, &make_ls(95)), None);
        assert_eq!(gap_tracker.last_uplink_us(), Some(500_000));
        assert_eq!(gap_tracker.push_packet(600_000, &make_ls(101)), None);
        assert_eq!(
            gap_tracker.last_uplink_us(),
            Some(500_000),
            "malformed GHST lq>100 must be rejected before updating last_uplink_us"
        );
        assert_eq!(
            gap_tracker.push_packet(700_000, &pkt_arm_low),
            None,
            "200 ms silence gap must expire 0x13 despite intervening lq=101 frame"
        );
        assert_eq!(gap_tracker.last_link_stats_us(), None);

        // 4. Re-establish with `100`, then verify boundary `0` emits immediate disconnect
        assert_eq!(tracker.push_packet(174_000, &make_ls(100)), None);
        let r_low = tracker.push_packet(178_000, &pkt_arm_low).unwrap();
        mux.update_crsf(snap_to_crsf(&r_low));
        let r_high = tracker.push_packet(182_000, &pkt_arm_high).unwrap();
        mux.update_crsf(snap_to_crsf(&r_high));
        assert!(mux.step(182_000).armed);

        let zero_snap = tracker
            .push_packet(186_000, &make_ls(0))
            .expect("lq=0 emits disconnect");
        assert_eq!(zero_snap.stats.link_quality, 0);
        mux.update_crsf(snap_to_crsf(&zero_snap));
        assert!(!mux.step(186_000).armed);
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
    #[test]
    fn ghst_link_tracker_expires_missing_ch5_or_link_stats_independently_under_continuous_uplinks()
    {
        let idle_primary = [
            CRSF_TICKS_MID,
            CRSF_TICKS_MID,
            CRSF_TICKS_MIN,
            CRSF_TICKS_MID,
        ];
        let stats_ok = GhstLinkStatistics {
            link_quality: 98,
            rssi_neg_dbm: 30,
            rf_mode: 5,
            tx_power_dbm: 20,
        };
        let pkt_ch9_12 = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch9To12,
            primary: idle_primary,
            aux: [1400, 1408, 1416, 1424],
        };
        let pkt_arm_low = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch5To8,
            primary: idle_primary,
            aux: [200, 1808, 992, 992],
        };
        let pkt_arm_high = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch5To8,
            primary: idle_primary,
            aux: [1808, 1808, 992, 992],
        };
        let pkt_ls_ok = GhstPacket::LinkStatistics {
            primary: idle_primary,
            stats: stats_ok,
        };

        let mut tracker = GhstLinkTracker::new();
        let mut stepped_mux = CommandMux::new();
        let mut unstepped_mux = CommandMux::new();

        // Establish healthy link and arm both muxes cleanly (`last_link_stats_us = 12_000`, `last_ch5_to_8_us = 20_000`)
        assert_eq!(tracker.push_packet(12_000, &pkt_ls_ok), None);
        let s_low = tracker.push_packet(16_000, &pkt_arm_low).unwrap();
        stepped_mux.update_crsf(snap_to_crsf(&s_low));
        unstepped_mux.update_crsf(snap_to_crsf(&s_low));
        let s_high = tracker.push_packet(20_000, &pkt_arm_high).unwrap();
        stepped_mux.update_crsf(snap_to_crsf(&s_high));
        unstepped_mux.update_crsf(snap_to_crsf(&s_high));
        assert!(stepped_mux.step(20_000).armed);
        assert!(unstepped_mux.step(20_000).armed);

        // Case A: `Ch 5–8` (`0x10`) stops at `20_000` while `Ch 9–12` (`0x11`) and `LinkStatistics` (`0x13`)
        //         continue arriving every 4 ms!
        let mut now_us = 24_000u64;
        let mut toggle = true;
        let mut expected_ls_us = 12_000u64;
        while now_us < 20_000 + GHST_TIMEOUT_US {
            let pkt = if toggle {
                expected_ls_us = now_us;
                &pkt_ls_ok
            } else {
                &pkt_ch9_12
            };
            toggle = !toggle;
            let snap = tracker
                .push_packet(now_us, pkt)
                .expect("still valid while Ch 5-8 age <= 150_000 us");
            // Emitted snapshot carries exact real `Ch 5-8` (`20_000`) and `0x13` timestamps!
            assert_eq!(snap.last_frame_us, 20_000);
            assert_eq!(snap.last_link_stats_us, expected_ls_us);
            stepped_mux.update_crsf(snap_to_crsf(&snap));
            unstepped_mux.update_crsf(snap_to_crsf(&snap));
            assert!(stepped_mux.step(now_us).armed);
            now_us += 4_000;
        }
        let exact_a = tracker
            .push_packet(20_000 + GHST_TIMEOUT_US, &pkt_ls_ok)
            .expect("exact 150_000 us Ch 5-8 age remains valid");
        assert_eq!(exact_a.last_frame_us, 20_000);
        assert_eq!(exact_a.last_link_stats_us, 170_000);
        stepped_mux.update_crsf(snap_to_crsf(&exact_a));
        unstepped_mux.update_crsf(snap_to_crsf(&exact_a));
        assert!(stepped_mux.step(170_000).armed);

        // Exact 150_000 us boundary (`170_000`) was armed; at `170_001` (`150_001 us` without `0x10`) AND
        // for 2 full seconds of continuous 4 ms `0x11` / `0x13` frames, readiness MUST expire and mux MUST disarm!
        assert_eq!(tracker.push_packet(170_001, &pkt_ch9_12), None);
        assert!(!tracker.is_ready());
        assert_eq!(tracker.last_ch5_to_8_us(), None);
        let expired_out = stepped_mux.step(170_001);
        assert!(!expired_out.armed);
        assert_eq!(expired_out.authority(), ControlAuthority::McuFailsafe);

        let mut t = 174_000u64;
        while t <= 2_170_000 {
            let pkt = if (t / 4_000).is_multiple_of(2) {
                &pkt_ls_ok
            } else {
                &pkt_ch9_12
            };
            assert_eq!(tracker.push_packet(t, pkt), None);
            assert!(!tracker.is_ready());
            assert!(!stepped_mux.step(t).armed);
            t += 4_000;
        }

        // Recovery after missing `0x10`: `0x13` (`2_174_000`) + `0x10` (`2_178_000`, `Ch 5 = high`)
        // MUST NOT re-arm either `stepped_mux` OR `unstepped_mux` until a live `Ch 5` low -> high cycle!
        assert_eq!(tracker.push_packet(2_174_000, &pkt_ls_ok), None);
        let rec_a = tracker.push_packet(2_178_000, &pkt_arm_high).unwrap();
        assert_eq!(rec_a.last_frame_us, 2_178_000);
        assert_eq!(rec_a.last_link_stats_us, 2_174_000);
        stepped_mux.update_crsf(snap_to_crsf(&rec_a));
        unstepped_mux.update_crsf(snap_to_crsf(&rec_a));
        assert!(!stepped_mux.step(2_178_000).armed);
        assert!(!unstepped_mux.step(2_178_000).armed);

        // Re-arm both muxes cleanly (`last_link_stats_us = 2_186_000`, `last_ch5_to_8_us = 2_190_000`)
        let r_low = tracker.push_packet(2_182_000, &pkt_arm_low).unwrap();
        stepped_mux.update_crsf(snap_to_crsf(&r_low));
        unstepped_mux.update_crsf(snap_to_crsf(&r_low));
        let r_ls = tracker.push_packet(2_186_000, &pkt_ls_ok).unwrap();
        stepped_mux.update_crsf(snap_to_crsf(&r_ls));
        unstepped_mux.update_crsf(snap_to_crsf(&r_ls));
        let r_high = tracker.push_packet(2_190_000, &pkt_arm_high).unwrap();
        stepped_mux.update_crsf(snap_to_crsf(&r_high));
        unstepped_mux.update_crsf(snap_to_crsf(&r_high));
        assert!(stepped_mux.step(2_190_000).armed);
        assert!(unstepped_mux.step(2_190_000).armed);

        // Case B: `LinkStatistics` (`0x13`) stops at `2_186_000` while `Ch 5–8` (`0x10`) and `Ch 9–12` (`0x11`)
        //         continue arriving every 4 ms!
        let mut now_b = 2_194_000u64;
        let mut expected_ch5_us = 2_190_000u64;
        while now_b < 2_186_000 + GHST_TIMEOUT_US {
            let pkt = if ((now_b - 2_194_000) / 4_000).is_multiple_of(2) {
                expected_ch5_us = now_b;
                &pkt_arm_high
            } else {
                &pkt_ch9_12
            };
            let snap = tracker
                .push_packet(now_b, pkt)
                .expect("still valid while 0x13 age <= 150_000 us");
            // Emitted snapshot carries exact real `Ch 5-8` and `0x13` (`2_186_000`) timestamps!
            assert_eq!(snap.last_frame_us, expected_ch5_us);
            assert_eq!(snap.last_link_stats_us, 2_186_000);
            stepped_mux.update_crsf(snap_to_crsf(&snap));
            unstepped_mux.update_crsf(snap_to_crsf(&snap));
            assert!(stepped_mux.step(now_b).armed);
            now_b += 4_000;
        }
        let exact_b = tracker
            .push_packet(2_186_000 + GHST_TIMEOUT_US, &pkt_arm_high)
            .expect("exact 150_000 us 0x13 age remains valid");
        assert_eq!(exact_b.last_frame_us, 2_336_000);
        assert_eq!(exact_b.last_link_stats_us, 2_186_000);
        stepped_mux.update_crsf(snap_to_crsf(&exact_b));
        unstepped_mux.update_crsf(snap_to_crsf(&exact_b));
        assert!(stepped_mux.step(2_336_000).armed);

        // At `2_186_000 + 150_001 = 2_336_001` AND across 2 seconds of continuous 4 ms `0x10` / `0x11`
        // frames (including `pkt_arm_low` while `0x13` is missing!), readiness MUST stay false and mux disarmed!
        assert_eq!(tracker.push_packet(2_336_001, &pkt_arm_high), None);
        assert!(!tracker.is_ready());
        assert_eq!(tracker.link_statistics(), None);
        assert_eq!(tracker.last_link_stats_us(), None);
        assert_eq!(tracker.last_ch5_to_8_us(), None);
        let expired_b = stepped_mux.step(2_336_001);
        assert!(!expired_b.armed);
        assert_eq!(expired_b.authority(), ControlAuthority::McuFailsafe);

        let mut tb = 2_340_000u64;
        while tb <= 4_340_000 {
            let pkt = match (tb / 4_000) % 3 {
                0 => &pkt_arm_high,
                1 => &pkt_arm_low, // failsafe/unverified Ch5=low while 0x13 is absent MUST be ignored!
                _ => &pkt_ch9_12,
            };
            assert_eq!(tracker.push_packet(tb, pkt), None);
            assert!(!tracker.is_ready());
            assert!(!stepped_mux.step(tb).armed);
            tb += 4_000;
        }

        // Recovery after missing `0x13`: `0x13` (`4_344_000`) + `0x10` (`4_348_000`, `Ch 5 = high`)
        // MUST NOT re-arm either `stepped_mux` OR `unstepped_mux`!
        assert_eq!(tracker.push_packet(4_344_000, &pkt_ls_ok), None);
        let rec_b = tracker.push_packet(4_348_000, &pkt_arm_high).unwrap();
        assert_eq!(rec_b.last_frame_us, 4_348_000);
        assert_eq!(rec_b.last_link_stats_us, 4_344_000);
        stepped_mux.update_crsf(snap_to_crsf(&rec_b));
        unstepped_mux.update_crsf(snap_to_crsf(&rec_b));
        assert!(!stepped_mux.step(4_348_000).armed && !stepped_mux.seen_clean_disarm());
        assert!(!unstepped_mux.step(4_348_000).armed && !unstepped_mux.seen_clean_disarm());
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
    #[test]
    fn deterministic_prng_ghst_roundtrip_and_adversarial_stream_never_panics() {
        let mut state: u64 = 0xD1B5_4A32_D192_ED03;
        let mut next_u64 = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        };

        let mut parser = GhstParser::new();
        for round in 0..160usize {
            let primary = [
                (next_u64() as u16) & CRSF_CHANNEL_MAX_RAW,
                (next_u64() as u16) & CRSF_CHANNEL_MAX_RAW,
                (next_u64() as u16) & CRSF_CHANNEL_MAX_RAW,
                (next_u64() as u16) & CRSF_CHANNEL_MAX_RAW,
            ];
            let aux = [
                ((next_u64() as u8) as u16) << 3,
                ((next_u64() as u8) as u16) << 3,
                ((next_u64() as u8) as u16) << 3,
                ((next_u64() as u8) as u16) << 3,
            ];
            let bank = match round % 3 {
                0 => GhstAuxBank::Ch5To8,
                1 => GhstAuxBank::Ch9To12,
                _ => GhstAuxBank::Ch13To16,
            };

            let noise_len = round % 7;
            for _ in 0..noise_len {
                let mut next = parser.push_byte(next_u64() as u8);
                assert!(parser.buffered_len() < GHST_MAX_PACKET_LEN);
                while next.is_some() {
                    next = parser.poll();
                    assert!(parser.buffered_len() < GHST_MAX_PACKET_LEN);
                }
            }

            let mut wire = [0u8; GHST_STANDARD_PACKET_LEN];
            encode_ghst_rc_channels(bank, &primary, &aux, &mut wire).unwrap();

            let expected = GhstPacket::RcChannels { bank, primary, aux };
            let mut recovered = None;
            for &b in &wire {
                let mut next = parser.push_byte(b);
                assert!(parser.buffered_len() < GHST_MAX_PACKET_LEN);
                while let Some(res) = next {
                    if let Ok(pkt) = res {
                        recovered = Some(pkt);
                    }
                    next = parser.poll();
                }
            }
            if recovered != Some(expected) {
                for _ in 0..GHST_MAX_PACKET_LEN {
                    let mut next = parser.push_byte(0x01);
                    while let Some(res) = next {
                        if let Ok(pkt) = res {
                            recovered = Some(pkt);
                        }
                        next = parser.poll();
                    }
                }
            }
            assert_eq!(recovered, Some(expected), "round {round} failed recovery");
        }
    }

    // spec: crsf-mux / Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
    #[test]
    fn ghst_link_tracker_overall_uplink_gap_handles_zero_origin_and_exact_150ms_boundary() {
        let primary = [GHST_TICKS_MID; 4];
        let pkt_ls = GhstPacket::LinkStatistics {
            primary,
            stats: GhstLinkStatistics {
                link_quality: 99,
                rssi_neg_dbm: 38,
                rf_mode: 5,
                tx_power_dbm: 20,
            },
        };
        let pkt_ch5_8 = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch5To8,
            primary,
            aux: [176, 176, GHST_TICKS_MID, GHST_TICKS_MID],
        };

        // First timestamp `0` followed by first `0x10` at exact `150_000 us` with no intervening
        // uplink must not panic (guards against `now_us / prev_us`) and must yield Ready:
        let mut zero_tracker = GhstLinkTracker::new();
        assert_eq!(zero_tracker.push_packet(0, &pkt_ls), None);
        let zero_snap = zero_tracker
            .push_packet(GHST_TIMEOUT_US, &pkt_ch5_8)
            .expect("0 -> 150_000 us exact boundary must yield ready snapshot");
        assert_eq!(zero_snap.last_rx_us, GHST_TIMEOUT_US);
        assert_eq!(zero_snap.last_frame_us, GHST_TIMEOUT_US);
        assert_eq!(zero_snap.last_link_stats_us, 0);

        // Non-zero origin (`1_000`): exact `150_000 us` gap (`151_000`) succeeds while `150_001 us`
        // (`151_001`) resets link stats and returns `None`:
        let mut ok_tracker = GhstLinkTracker::new();
        assert_eq!(ok_tracker.push_packet(1_000, &pkt_ls), None);
        let ok_snap = ok_tracker
            .push_packet(1_000 + GHST_TIMEOUT_US, &pkt_ch5_8)
            .expect("1_000 -> 151_000 us exact boundary must yield ready snapshot");
        assert_eq!(ok_snap.last_rx_us, 1_000 + GHST_TIMEOUT_US);
        assert_eq!(ok_snap.last_frame_us, 1_000 + GHST_TIMEOUT_US);
        assert_eq!(ok_snap.last_link_stats_us, 1_000);

        let mut exp_tracker = GhstLinkTracker::new();
        assert_eq!(exp_tracker.push_packet(1_000, &pkt_ls), None);
        assert_eq!(
            exp_tracker.push_packet(1_000 + GHST_TIMEOUT_US + 1, &pkt_ch5_8),
            None
        );
        assert_eq!(exp_tracker.last_link_stats_us(), None);
    }
}
