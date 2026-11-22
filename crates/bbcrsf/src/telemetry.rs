// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::{
    CRSF_CHANNEL_MAX_RAW, CRSF_NUM_CHANNELS, CRSF_SYNC_BYTE, LinkStatistics,
    PACKET_TYPE_BATTERY_SENSOR, PACKET_TYPE_FLIGHT_MODE, PACKET_TYPE_GPS,
    PACKET_TYPE_LINK_STATISTICS, PACKET_TYPE_RC_CHANNELS_PACKED, crsf_crc8,
    parser::{
        BATTERY_SENSOR_PAYLOAD_LEN, GPS_PAYLOAD_LEN, LINK_STATISTICS_PAYLOAD_LEN,
        RC_CHANNELS_PAYLOAD_LEN,
    },
};

/// Maximum non-NUL ASCII characters permitted in a CRSF `FLIGHT_MODE` (`0x21`) packet
/// (`62` max `frame_length` - `1` type byte - `1` CRC-8 byte - `1` trailing NUL = `59`).
pub const MAX_FLIGHT_MODE_STR_LEN: usize = 59;

/// Maximum 24-bit unsigned mAh capacity representable in CRSF `BATTERY_SENSOR` (`0x08`).
pub const MAX_BATTERY_CAPACITY_MAH: u32 = 0x00FF_FFFF;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EncodeError {
    /// Caller-supplied buffer is smaller than the encoded CRSF packet length.
    OutputBufferTooSmall,
    /// An RC channel exceeded the 11-bit CRSF tick range (`0..=2047`).
    ChannelOutOfRange { channel: usize, value: u16 },
    /// A numeric telemetry field exceeded its wire representation bounds.
    ValueOutOfRange,
    /// Flight mode string was empty, non-ASCII, contained interior NULs, or exceeded 59 bytes.
    InvalidFlightMode,
}

/// CRSF `0x08` (`BATTERY_SENSOR`) return telemetry payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BatterySensor {
    /// Pack voltage in `0.1 V` units (`168` = `16.8 V`, big-endian `u16` on wire).
    pub voltage_dv: u16,
    /// Pack current in `0.1 A` units (`125` = `12.5 A`, big-endian `u16` on wire).
    pub current_da: u16,
    /// Consumed capacity in `mAh` (`0..=16_777_215`, big-endian `u24` on wire).
    pub capacity_mah: u32,
    /// Remaining state of charge (`0..=100` %).
    pub remaining_pct: u8,
}

/// CRSF `0x02` (`GPS`) return telemetry payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GpsTelemetry {
    /// Geodetic latitude (`deg * 1e7`, big-endian `i32`).
    pub latitude_deg_e7: i32,
    /// Geodetic longitude (`deg * 1e7`, big-endian `i32`).
    pub longitude_deg_e7: i32,
    /// Groundspeed in `0.1 km/h` units (`km/h * 10`, big-endian `u16`).
    pub groundspeed_d_kmh: u16,
    /// Ground course / heading in `0.01 deg` units (`0..=36_000`, big-endian `u16`).
    pub heading_cdeg: u16,
    /// Altitude in meters (`-1_000..=64_535`, encoded on wire as `u16` `altitude_m + 1000`).
    pub altitude_m: i32,
    /// Visible / used GNSS satellites.
    pub satellites: u8,
}

/// Fixed-capacity zero-allocation ASCII flight-mode label for CRSF `0x21` (`FLIGHT_MODE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlightMode {
    bytes: [u8; MAX_FLIGHT_MODE_STR_LEN],
    len: u8,
}

impl FlightMode {
    pub fn from_ascii(label: &str) -> Result<Self, EncodeError> {
        let raw = label.as_bytes();
        if raw.is_empty()
            || raw.len() > MAX_FLIGHT_MODE_STR_LEN
            || raw.contains(&0x00)
            || !raw.is_ascii()
        {
            return Err(EncodeError::InvalidFlightMode);
        }
        let mut bytes = [0u8; MAX_FLIGHT_MODE_STR_LEN];
        bytes[..raw.len()].copy_from_slice(raw);
        Ok(Self {
            bytes,
            len: raw.len() as u8,
        })
    }

    pub fn as_str(&self) -> &str {
        let n = usize::from(self.len);
        // Validated ASCII at construction time; fallback to "" without unsafe.
        core::str::from_utf8(&self.bytes[..n]).unwrap_or("")
    }
}

/// Packs 16x 11-bit channel ticks (`0..=2047`) into 22 little-endian bytes.
pub fn pack_rc_channels(
    channels: &[u16; CRSF_NUM_CHANNELS],
) -> Result<[u8; RC_CHANNELS_PAYLOAD_LEN], EncodeError> {
    for (idx, &value) in channels.iter().enumerate() {
        if value > CRSF_CHANNEL_MAX_RAW {
            return Err(EncodeError::ChannelOutOfRange {
                channel: idx,
                value,
            });
        }
    }

    let mut out = [0u8; RC_CHANNELS_PAYLOAD_LEN];
    let mut bit_buf: u32 = 0;
    let mut bits_in_buf: u32 = 0;
    let mut out_idx = 0usize;

    for &ch in channels {
        bit_buf |= u32::from(ch) << bits_in_buf;
        bits_in_buf += 11;
        while bits_in_buf >= 8 {
            out[out_idx] = (bit_buf & 0xFF) as u8;
            out_idx += 1;
            bit_buf >>= 8;
            bits_in_buf -= 8;
        }
    }

    Ok(out)
}

fn finalize_frame<'a>(
    sync_byte: u8,
    packet_type: u8,
    payload: &[u8],
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    let total_len = payload.len() + 4;
    if out.len() < total_len {
        return Err(EncodeError::OutputBufferTooSmall);
    }
    let frame_len = u8::try_from(payload.len() + 2).map_err(|_| EncodeError::ValueOutOfRange)?;
    out[0] = sync_byte;
    out[1] = frame_len;
    out[2] = packet_type;
    out[3..3 + payload.len()].copy_from_slice(payload);
    out[total_len - 1] = crsf_crc8(&out[2..total_len - 1]);
    Ok(&out[..total_len])
}

/// Encodes a CRSF `0x16` (`RC_CHANNELS_PACKED`) frame (26 bytes total) into `out`.
pub fn encode_rc_channels<'a>(
    channels: &[u16; CRSF_NUM_CHANNELS],
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    let payload = pack_rc_channels(channels)?;
    finalize_frame(
        CRSF_SYNC_BYTE,
        PACKET_TYPE_RC_CHANNELS_PACKED,
        &payload,
        out,
    )
}

/// Encodes a CRSF `0x14` (`LINK_STATISTICS`) frame (14 bytes total) into `out`.
pub fn encode_link_statistics<'a>(
    stats: &LinkStatistics,
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    let payload: [u8; LINK_STATISTICS_PAYLOAD_LEN] = [
        stats.uplink_rssi_ant1,
        stats.uplink_rssi_ant2,
        stats.uplink_link_quality,
        stats.uplink_snr_db as u8,
        stats.active_antenna,
        stats.rf_mode,
        stats.uplink_tx_power,
        stats.downlink_rssi,
        stats.downlink_link_quality,
        stats.downlink_snr_db as u8,
    ];
    finalize_frame(CRSF_SYNC_BYTE, PACKET_TYPE_LINK_STATISTICS, &payload, out)
}

/// Encodes a CRSF `0x08` (`BATTERY_SENSOR`) telemetry frame (12 bytes total) into `out`.
pub fn encode_battery_sensor<'a>(
    sensor: &BatterySensor,
    out: &'a mut [u8],
) -> Result<&'a [u8], EncodeError> {
    if sensor.capacity_mah > MAX_BATTERY_CAPACITY_MAH || sensor.remaining_pct > 100 {
        return Err(EncodeError::ValueOutOfRange);
    }
    let v = sensor.voltage_dv.to_be_bytes();
    let c = sensor.current_da.to_be_bytes();
    let cap = sensor.capacity_mah.to_be_bytes();
    let payload: [u8; BATTERY_SENSOR_PAYLOAD_LEN] = [
        v[0],
        v[1],
        c[0],
        c[1],
        cap[1],
        cap[2],
        cap[3],
        sensor.remaining_pct,
    ];
    finalize_frame(CRSF_SYNC_BYTE, PACKET_TYPE_BATTERY_SENSOR, &payload, out)
}

/// Encodes a CRSF `0x02` (`GPS`) telemetry frame (19 bytes total) into `out`.
pub fn encode_gps<'a>(gps: &GpsTelemetry, out: &'a mut [u8]) -> Result<&'a [u8], EncodeError> {
    if !(-1_000..=64_535).contains(&gps.altitude_m) || gps.heading_cdeg > 36_000 {
        return Err(EncodeError::ValueOutOfRange);
    }
    let lat = gps.latitude_deg_e7.to_be_bytes();
    let lon = gps.longitude_deg_e7.to_be_bytes();
    let spd = gps.groundspeed_d_kmh.to_be_bytes();
    let hdg = gps.heading_cdeg.to_be_bytes();
    let alt = u16::try_from(gps.altitude_m + 1_000)
        .map_err(|_| EncodeError::ValueOutOfRange)?
        .to_be_bytes();

    let payload: [u8; GPS_PAYLOAD_LEN] = [
        lat[0],
        lat[1],
        lat[2],
        lat[3],
        lon[0],
        lon[1],
        lon[2],
        lon[3],
        spd[0],
        spd[1],
        hdg[0],
        hdg[1],
        alt[0],
        alt[1],
        gps.satellites,
    ];
    finalize_frame(CRSF_SYNC_BYTE, PACKET_TYPE_GPS, &payload, out)
}

/// Encodes a CRSF `0x21` (`FLIGHT_MODE`) telemetry frame (NUL-terminated ASCII) into `out`.
pub fn encode_flight_mode<'a>(mode: &str, out: &'a mut [u8]) -> Result<&'a [u8], EncodeError> {
    let validated = FlightMode::from_ascii(mode)?;
    let text = validated.as_str().as_bytes();
    let mut payload = [0u8; MAX_FLIGHT_MODE_STR_LEN + 1];
    payload[..text.len()].copy_from_slice(text);
    payload[text.len()] = 0x00;
    finalize_frame(
        CRSF_SYNC_BYTE,
        PACKET_TYPE_FLIGHT_MODE,
        &payload[..=text.len()],
        out,
    )
}
