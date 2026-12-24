// SPDX-License-Identifier: Apache-2.0 OR MIT
//
// Clean-room `#![no_std]` DYNAMIXEL Protocol 2.0 wire codec and XL430-W250-T unit conversions.
// Wire specification and CRC-16 (`0x8005`) / byte-stuffing rules cross-checked against Tier-1
// Apache-2.0 `ROBOTIS-GIT/DynamixelSDK` `c++/src/dynamixel_sdk/protocol2_packet_handler.cpp`
// @ `1710dbd784d0ccf59ce1cdb3ac85a811e6726b06`:
//   Copyright 2017 ROBOTIS CO., LTD. (Apache License, Version 2.0)
// Mirrored in `THIRD_PARTY_NOTICES`.

#![no_std]
#![forbid(unsafe_code)]

/// Protocol 2.0 4-byte packet preamble (`0xFF 0xFF 0xFD 0x00`).
pub const DXL_HEADER: [u8; 4] = [0xFF, 0xFF, 0xFD, 0x00];

/// Protocol 2.0 broadcast destination ID (`0xFE`).
pub const DXL_BROADCAST_ID: u8 = 0xFE;

/// Highest valid unicast servo ID (`0..=252`; `253` reserved, `254` broadcast, `255` invalid).
pub const DXL_MAX_SERVO_ID: u8 = 252;

/// Protocol 2.0 `Status` instruction byte (`0x55`).
pub const DXL_INST_STATUS: u8 = 0x55;

/// Protocol 2.0 `Sync Read` instruction byte (`0x82`).
pub const DXL_INST_SYNC_READ: u8 = 0x82;

/// Protocol 2.0 `Sync Write` instruction byte (`0x83`).
pub const DXL_INST_SYNC_WRITE: u8 = 0x83;

/// `Status` packet `Error` hardware alert bit (`bit 7 = 0x80`).
pub const DXL_ERR_ALERT_BIT: u8 = 0x80;

/// `Status` packet `Error` protocol error code mask (`bits 6:0 = 0x7F`).
pub const DXL_ERR_CODE_MASK: u8 = 0x7F;

/// Standard Gate-1 half-duplex serial bus baud rate (`2,000,000` bps `8N1`).
pub const DXL_BAUDRATE_2M: u32 = 2_000_000;

/// Maximum joints supported in a single Sync Read / Sync Write transaction (`16`).
pub const DXL_MAX_JOINTS: usize = 16;

/// Fixed upper bound for an encoded or received Protocol 2.0 frame (`256` bytes).
pub const DXL_MAX_FRAME_LEN: usize = 256;

/// Maximum unstuffed parameter payload held inside [`DxlStatusFrame`] (`32` bytes).
pub const DXL_MAX_STATUS_PARAMS: usize = 32;

/// XL430-W250-T EEPROM `Return Delay Time` register address (`1` byte; `5` = `10 us`).
pub const XL430_ADDR_RETURN_DELAY_TIME: u16 = 9;

/// XL430-W250-T RAM `Torque Enable` register address (`1` byte: `0` = off, `1` = on).
pub const XL430_ADDR_TORQUE_ENABLE: u16 = 64;

/// XL430-W250-T RAM `Goal Position` register address (`4` bytes LE).
pub const XL430_ADDR_GOAL_POSITION: u16 = 116;

/// XL430-W250-T RAM `Present Velocity` register address (`4` bytes LE, `0.229 rpm/LSB`).
pub const XL430_ADDR_PRESENT_VELOCITY: u16 = 128;

/// XL430-W250-T RAM `Present Position` register address (`4` bytes LE, `0..=4095`).
pub const XL430_ADDR_PRESENT_POSITION: u16 = 132;

/// XL430-W250-T RAM `Present Input Voltage` register address (`2` bytes LE, `0.1 V/LSB`).
pub const XL430_ADDR_PRESENT_INPUT_VOLTAGE: u16 = 144;

/// XL430-W250-T RAM `Present Temperature` register address (`1` byte, `1 °C/LSB`).
pub const XL430_ADDR_PRESENT_TEMPERATURE: u16 = 146;

/// Combined `Sync Read` byte count for `Present Velocity` (`4 B`) + `Present Position` (`4 B`).
pub const XL430_SYNC_READ_LEN: u16 = 8;

/// Combined `Sync Read` byte count for `Addr 128..=146` (`Present Velocity` `4 B` +
/// `Present Position` `4 B` + trajectories `8 B` + `Present Input Voltage` `2 B` +
/// `Present Temperature` `1 B`).
pub const XL430_SYNC_READ_TELEM_LEN: u16 = 19;

/// Maximum raw `Present Input Voltage` value (`655` = `65.5 V` = `65_500 mV`) representable in `u16`.
pub const XL430_VBUS_MAX_RAW: u16 = 655;

/// Maximum raw `Present Temperature` value (`127 °C`) representable in `i8`.
pub const XL430_TEMP_MAX_RAW: u8 = 127;

/// Minimum XL430-W250-T single-turn position tick (`0` = `-pi rad`).
pub const XL430_POS_MIN_TICKS: i32 = 0;

/// Maximum XL430-W250-T single-turn position tick (`4095`).
pub const XL430_POS_MAX_TICKS: i32 = 4095;

/// Neutral XL430-W250-T center tick (`2048` = `0.0 rad`).
pub const XL430_POS_CENTER_TICKS: i32 = 2048;

/// Maximum valid magnitude of XL430-W250-T `Present Velocity` raw ticks (`±1023`).
pub const XL430_VEL_MAX_RAW: i32 = 1023;

/// XL430-W250-T velocity unit scale (`0.229 rev/min` per LSB).
pub const XL430_VEL_RPM_PER_LSB: f64 = 0.229;

/// Protocol 2.0 `CRC-16` polynomial (`0x8005`, MSB-first, init `0x0000`).
pub const DXL_CRC16_POLY: u16 = 0x8005;

const fn build_crc16_table() -> [u16; 256] {
    let mut table = [0u16; 256];
    let mut idx = 0usize;
    while idx < 256 {
        let mut crc = (idx as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ DXL_CRC16_POLY;
            } else {
                crc <<= 1;
            }
            bit += 1;
        }
        table[idx] = crc;
        idx += 1;
    }
    table
}

const CRC16_TABLE: [u16; 256] = build_crc16_table();

/// Updates a Protocol 2.0 `CRC-16` (`0x8005` MSB-first) accumulator over `data`.
#[must_use]
pub const fn crc16_update(mut crc: u16, data: &[u8]) -> u16 {
    let mut i = 0usize;
    while i < data.len() {
        let idx = (((crc >> 8) as u8) ^ data[i]) as usize;
        crc = (crc << 8) ^ CRC16_TABLE[idx];
        i += 1;
    }
    crc
}

/// Computes Protocol 2.0 `CRC-16` (`0x8005`, init `0x0000`) over `data`.
#[must_use]
pub const fn crc16(data: &[u8]) -> u16 {
    crc16_update(0, data)
}

/// Deterministic zero-allocation error type for DYNAMIXEL Protocol 2.0 encoding/decoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DxlError {
    /// Destination buffer cannot fit the encoded (and byte-stuffed) frame.
    BufferTooSmall,
    /// Servo ID is outside `0..=252` (or invalid broadcast context).
    InvalidServoId(u8),
    /// Duplicate servo ID supplied in one Sync Read or Sync Write transaction.
    DuplicateServoId(u8),
    /// Empty or over-capacity (`> DXL_MAX_JOINTS`) servo entry list.
    InvalidJointCount(usize),
    /// Non-finite or out-of-range physical/raw XL430 value.
    OutOfRange,
    /// Received header declared an invalid servo ID or frame length (`< 4` or `> DXL_MAX_FRAME_LEN`).
    InvalidHeader,
    /// Received frame instruction byte was not `DXL_INST_STATUS` (`0x55`).
    UnexpectedInstruction(u8),
    /// Received frame failed Protocol 2.0 `CRC-16` verification.
    BadCrc,
    /// Received payload contained an unstuffed `0xFF 0xFF 0xFD` sequence or exceeded status param capacity.
    MalformedStuffing,
    /// Status frame parameter payload length did not match the expected register block size.
    UnexpectedParamLen { expected: usize, actual: usize },
}

#[inline]
fn canonical_zero(v: f32) -> f32 {
    if v == 0.0 { 0.0 } else { v }
}

/// Converts a true-joint angle in radians to an XL430-W250-T single-turn tick (`0..=4095`, `2048 = 0 rad`).
///
/// Rejects non-finite values and angles that round outside `0..=4095`.
pub fn xl430_rad_to_ticks(pos_rad: f32) -> Result<u32, DxlError> {
    if !pos_rad.is_finite() {
        return Err(DxlError::OutOfRange);
    }
    let ticks_f =
        (XL430_POS_CENTER_TICKS as f64) + (f64::from(pos_rad) / core::f64::consts::TAU) * 4096.0;
    if !(-0.5..4095.5).contains(&ticks_f) {
        return Err(DxlError::OutOfRange);
    }
    let rounded = (ticks_f + 0.5) as i32;
    Ok(rounded as u32)
}

/// Converts an XL430-W250-T `Present Position` tick (`0..=4095`) to radians (`2048 = 0.0 rad`).
pub fn xl430_ticks_to_rad(ticks: i32) -> Result<f32, DxlError> {
    if !(XL430_POS_MIN_TICKS..=XL430_POS_MAX_TICKS).contains(&ticks) {
        return Err(DxlError::OutOfRange);
    }
    let rad = ((ticks - XL430_POS_CENTER_TICKS) as f64) * core::f64::consts::TAU / 4096.0;
    Ok(canonical_zero(rad as f32))
}

/// Converts an XL430-W250-T `Present Velocity` raw tick (`-1023..=1023`, `0.229 rpm/LSB`) to `rad/s`.
pub fn xl430_raw_vel_to_rad_s(raw_vel: i32) -> Result<f32, DxlError> {
    if !(-XL430_VEL_MAX_RAW..=XL430_VEL_MAX_RAW).contains(&raw_vel) {
        return Err(DxlError::OutOfRange);
    }
    let rad_s = (raw_vel as f64) * XL430_VEL_RPM_PER_LSB * core::f64::consts::TAU / 60.0;
    Ok(canonical_zero(rad_s as f32))
}

/// Converts an XL430-W250-T `Present Input Voltage` raw register (`0..=655`, `0.1 V/LSB`) to `mV`.
pub const fn xl430_raw_voltage_to_mv(raw_0p1v: u16) -> Result<u16, DxlError> {
    if raw_0p1v > XL430_VBUS_MAX_RAW {
        return Err(DxlError::OutOfRange);
    }
    Ok(raw_0p1v * 100)
}

/// Converts an XL430-W250-T `Present Temperature` raw register (`0..=127`, `1 °C/LSB`) to `°C`.
pub const fn xl430_raw_temp_to_c(raw_temp: u8) -> Result<i8, DxlError> {
    if raw_temp > XL430_TEMP_MAX_RAW {
        return Err(DxlError::OutOfRange);
    }
    Ok(raw_temp as i8)
}

fn validate_unique_ids(ids: impl Iterator<Item = u8>, count: usize) -> Result<(), DxlError> {
    if count == 0 || count > DXL_MAX_JOINTS {
        return Err(DxlError::InvalidJointCount(count));
    }
    let mut seen = [0u8; DXL_MAX_JOINTS];
    for (n, id) in ids.enumerate() {
        if id > DXL_MAX_SERVO_ID {
            return Err(DxlError::InvalidServoId(id));
        }
        let mut i = 0;
        while i < n {
            if seen[i] == id {
                return Err(DxlError::DuplicateServoId(id));
            }
            i += 1;
        }
        seen[n] = id;
    }
    Ok(())
}

struct StuffedWriter<'a> {
    out: &'a mut [u8],
    pos: usize,
    prev2: u8,
    prev1: u8,
}

impl<'a> StuffedWriter<'a> {
    fn new(out: &'a mut [u8], id: u8) -> Result<Self, DxlError> {
        if out.len() < 9 {
            return Err(DxlError::BufferTooSmall);
        }
        out[0..4].copy_from_slice(&DXL_HEADER);
        out[4] = id;
        out[5] = 0;
        out[6] = 0;
        Ok(Self {
            out,
            pos: 7,
            prev2: 0,
            prev1: 0,
        })
    }

    fn push_byte(&mut self, byte: u8) -> Result<(), DxlError> {
        if self.pos + 2 >= self.out.len() {
            return Err(DxlError::BufferTooSmall);
        }
        self.out[self.pos] = byte;
        self.pos += 1;

        if self.prev2 == 0xFF && self.prev1 == 0xFF && byte == 0xFD {
            if self.pos + 2 >= self.out.len() {
                return Err(DxlError::BufferTooSmall);
            }
            self.out[self.pos] = 0xFD;
            self.pos += 1;
            self.prev2 = 0xFD;
            self.prev1 = 0xFD;
        } else {
            self.prev2 = self.prev1;
            self.prev1 = byte;
        }
        Ok(())
    }

    fn push_slice(&mut self, bytes: &[u8]) -> Result<(), DxlError> {
        for &b in bytes {
            self.push_byte(b)?;
        }
        Ok(())
    }

    fn finish(self) -> Result<usize, DxlError> {
        let total_len = self.pos + 2;
        if total_len > DXL_MAX_FRAME_LEN {
            return Err(DxlError::BufferTooSmall);
        }
        let body_plus_crc = total_len - 7;
        let len_le = (body_plus_crc as u16).to_le_bytes();
        self.out[5] = len_le[0];
        self.out[6] = len_le[1];
        let crc = crc16(&self.out[..self.pos]);
        let crc_le = crc.to_le_bytes();
        self.out[self.pos] = crc_le[0];
        self.out[self.pos + 1] = crc_le[1];
        Ok(total_len)
    }
}

/// Encodes an arbitrary Protocol 2.0 instruction packet with `0xFF 0xFF 0xFD` byte-stuffing and `CRC-16`.
pub fn encode_instruction_packet(
    id: u8,
    instruction: u8,
    params: &[u8],
    out: &mut [u8],
) -> Result<usize, DxlError> {
    if id > DXL_MAX_SERVO_ID && id != DXL_BROADCAST_ID {
        return Err(DxlError::InvalidServoId(id));
    }
    let mut w = StuffedWriter::new(out, id)?;
    w.push_byte(instruction)?;
    w.push_slice(params)?;
    w.finish()
}

/// Encodes a Protocol 2.0 `Sync Write (0x83)` packet writing `Torque Enable` (`Addr 64`, `1 B x N`).
pub fn encode_sync_write_torque_enable(
    entries: &[(u8, bool)],
    out: &mut [u8],
) -> Result<usize, DxlError> {
    validate_unique_ids(entries.iter().map(|&(id, _)| id), entries.len())?;
    let mut w = StuffedWriter::new(out, DXL_BROADCAST_ID)?;
    w.push_byte(DXL_INST_SYNC_WRITE)?;
    w.push_slice(&XL430_ADDR_TORQUE_ENABLE.to_le_bytes())?;
    w.push_slice(&1u16.to_le_bytes())?;
    for &(id, enable) in entries {
        w.push_byte(id)?;
        w.push_byte(u8::from(enable))?;
    }
    w.finish()
}

/// Encodes a Protocol 2.0 `Sync Write (0x83)` packet writing `Goal Position` (`Addr 116`, `4 B LE x N`).
pub fn encode_sync_write_goal_position(
    entries: &[(u8, u32)],
    out: &mut [u8],
) -> Result<usize, DxlError> {
    validate_unique_ids(entries.iter().map(|&(id, _)| id), entries.len())?;
    for &(_, ticks) in entries {
        if ticks > XL430_POS_MAX_TICKS as u32 {
            return Err(DxlError::OutOfRange);
        }
    }
    let mut w = StuffedWriter::new(out, DXL_BROADCAST_ID)?;
    w.push_byte(DXL_INST_SYNC_WRITE)?;
    w.push_slice(&XL430_ADDR_GOAL_POSITION.to_le_bytes())?;
    w.push_slice(&4u16.to_le_bytes())?;
    for &(id, ticks) in entries {
        w.push_byte(id)?;
        w.push_slice(&ticks.to_le_bytes())?;
    }
    w.finish()
}

fn encode_sync_read_block(
    start_addr: u16,
    data_len: u16,
    ids: &[u8],
    out: &mut [u8],
) -> Result<usize, DxlError> {
    validate_unique_ids(ids.iter().copied(), ids.len())?;
    let mut w = StuffedWriter::new(out, DXL_BROADCAST_ID)?;
    w.push_byte(DXL_INST_SYNC_READ)?;
    w.push_slice(&start_addr.to_le_bytes())?;
    w.push_slice(&data_len.to_le_bytes())?;
    w.push_slice(ids)?;
    w.finish()
}

/// Encodes a Protocol 2.0 `Sync Read (0x82)` packet reading `Present Velocity` + `Present Position`
/// (`Addr 128`, `8 B x N`).
pub fn encode_sync_read_present_vel_pos(ids: &[u8], out: &mut [u8]) -> Result<usize, DxlError> {
    encode_sync_read_block(XL430_ADDR_PRESENT_VELOCITY, XL430_SYNC_READ_LEN, ids, out)
}

/// Encodes a Protocol 2.0 `Sync Read (0x82)` packet reading `Addr 128..=146` (`19 B x N`):
/// `Present Velocity`, `Present Position`, trajectories (ignored), `Present Input Voltage`, and
/// `Present Temperature` in a single bus transaction.
pub fn encode_sync_read_present_telemetry(ids: &[u8], out: &mut [u8]) -> Result<usize, DxlError> {
    encode_sync_read_block(
        XL430_ADDR_PRESENT_VELOCITY,
        XL430_SYNC_READ_TELEM_LEN,
        ids,
        out,
    )
}

/// Decoded Protocol 2.0 `Status (0x55)` frame with unstuffed parameter bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DxlStatusFrame {
    pub id: u8,
    pub error: u8,
    param_len: usize,
    params: [u8; DXL_MAX_STATUS_PARAMS],
}

impl DxlStatusFrame {
    /// Returns the unstuffed parameter slice of this `Status` packet.
    #[inline]
    #[must_use]
    pub fn params(&self) -> &[u8] {
        &self.params[..self.param_len]
    }

    /// Returns `true` when the servo set the Hardware Error Alert bit (`0x80`).
    #[inline]
    #[must_use]
    pub const fn has_hardware_alert(&self) -> bool {
        (self.error & DXL_ERR_ALERT_BIT) != 0
    }

    /// Returns the 7-bit Protocol 2.0 error code (`0` = no protocol error).
    #[inline]
    #[must_use]
    pub const fn protocol_error_code(&self) -> u8 {
        self.error & DXL_ERR_CODE_MASK
    }

    /// Decodes an 8-byte XL430-W250-T `Sync Read (Addr 128, 8 B)` status payload into
    /// `(present_velocity_raw, present_position_ticks)` after checking XL430 bounds.
    pub fn parse_xl430_vel_pos_raw(&self) -> Result<(i32, i32), DxlError> {
        let p = self.params();
        if p.len() != XL430_SYNC_READ_LEN as usize {
            return Err(DxlError::UnexpectedParamLen {
                expected: XL430_SYNC_READ_LEN as usize,
                actual: p.len(),
            });
        }
        let vel_raw = i32::from_le_bytes([p[0], p[1], p[2], p[3]]);
        let pos_ticks = i32::from_le_bytes([p[4], p[5], p[6], p[7]]);
        if !(-XL430_VEL_MAX_RAW..=XL430_VEL_MAX_RAW).contains(&vel_raw)
            || !(XL430_POS_MIN_TICKS..=XL430_POS_MAX_TICKS).contains(&pos_ticks)
        {
            return Err(DxlError::OutOfRange);
        }
        Ok((vel_raw, pos_ticks))
    }

    /// Decodes an 8-byte XL430-W250-T `Sync Read (Addr 128, 8 B)` status payload directly into
    /// `(vel_rad_s, pos_rad)`.
    pub fn parse_xl430_vel_pos_si(&self) -> Result<(f32, f32), DxlError> {
        let (vel_raw, pos_ticks) = self.parse_xl430_vel_pos_raw()?;
        Ok((
            xl430_raw_vel_to_rad_s(vel_raw)?,
            xl430_ticks_to_rad(pos_ticks)?,
        ))
    }

    /// Decodes a 19-byte XL430-W250-T `Sync Read (Addr 128, 19 B)` status payload into
    /// `(present_velocity_raw, present_position_ticks, present_input_voltage_0p1v, present_temp_c)`
    /// after validating all XL430 bounds (ignoring trajectory bytes `8..16`).
    pub fn parse_xl430_telemetry_raw(&self) -> Result<(i32, i32, u16, u8), DxlError> {
        let p = self.params();
        if p.len() != XL430_SYNC_READ_TELEM_LEN as usize {
            return Err(DxlError::UnexpectedParamLen {
                expected: XL430_SYNC_READ_TELEM_LEN as usize,
                actual: p.len(),
            });
        }
        let vel_raw = i32::from_le_bytes([p[0], p[1], p[2], p[3]]);
        let pos_ticks = i32::from_le_bytes([p[4], p[5], p[6], p[7]]);
        let vbus_raw = u16::from_le_bytes([p[16], p[17]]);
        let temp_raw = p[18];
        if !(-XL430_VEL_MAX_RAW..=XL430_VEL_MAX_RAW).contains(&vel_raw)
            || !(XL430_POS_MIN_TICKS..=XL430_POS_MAX_TICKS).contains(&pos_ticks)
            || vbus_raw > XL430_VBUS_MAX_RAW
            || temp_raw > XL430_TEMP_MAX_RAW
        {
            return Err(DxlError::OutOfRange);
        }
        Ok((vel_raw, pos_ticks, vbus_raw, temp_raw))
    }

    /// Decodes a 19-byte XL430-W250-T `Sync Read (Addr 128, 19 B)` status payload directly into
    /// `(vel_rad_s, pos_rad, vbus_mv, temp_c)`.
    pub fn parse_xl430_telemetry_si(&self) -> Result<(f32, f32, u16, i8), DxlError> {
        let (vel_raw, pos_ticks, vbus_raw, temp_raw) = self.parse_xl430_telemetry_raw()?;
        Ok((
            xl430_raw_vel_to_rad_s(vel_raw)?,
            xl430_ticks_to_rad(pos_ticks)?,
            xl430_raw_voltage_to_mv(vbus_raw)?,
            xl430_raw_temp_to_c(temp_raw)?,
        ))
    }
}

/// Zero-allocation streaming Protocol 2.0 `Status (0x55)` parser with 1-byte sliding resync.
#[derive(Debug, Clone)]
pub struct DxlStatusParser {
    buf: [u8; DXL_MAX_FRAME_LEN],
    len: usize,
}

impl Default for DxlStatusParser {
    fn default() -> Self {
        Self::new()
    }
}

impl DxlStatusParser {
    /// Constructs an empty streaming parser.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            buf: [0u8; DXL_MAX_FRAME_LEN],
            len: 0,
        }
    }

    /// Clears any buffered partial bytes (e.g., on hardware UART framing/overrun error).
    pub fn reset(&mut self) {
        self.len = 0;
    }

    fn align_to_header(&mut self) {
        let mut start = 0usize;
        while start < self.len {
            let check_len = (self.len - start).min(4);
            if self.buf[start..start + check_len] == DXL_HEADER[..check_len] {
                break;
            }
            start += 1;
        }
        if start > 0 {
            let new_len = self.len - start;
            self.buf.copy_within(start..self.len, 0);
            self.len = new_len;
        }
    }

    fn drop_one_and_resync(&mut self) {
        self.buf.copy_within(1..self.len, 0);
        self.len -= 1;
        self.align_to_header();
    }

    fn decode_buffered_frame(&mut self) -> Option<Result<DxlStatusFrame, DxlError>> {
        self.align_to_header();
        if self.len < 7 {
            return None;
        }
        let id = self.buf[4];
        let pkt_len = usize::from(u16::from_le_bytes([self.buf[5], self.buf[6]]));
        let total_len = 7usize.saturating_add(pkt_len);
        if id > DXL_MAX_SERVO_ID || pkt_len < 4 || total_len > DXL_MAX_FRAME_LEN {
            self.drop_one_and_resync();
            return Some(Err(DxlError::InvalidHeader));
        }
        if self.len < total_len {
            // In a valid Protocol 2.0 frame, `0xFF 0xFF 0xFD 0x00` can never occur strictly
            // before `total_len - 4` (payload occurrences of `0xFF 0xFF 0xFD` are byte-stuffed
            // with `0xFD`, ID <= 252, and LEN_H == 0 for `total_len <= 256`). Finding a full
            // unstuffed header while still short of `total_len` proves the current candidate has
            // a corrupted length field, so resync directly onto the subsequent frame header.
            if self.len >= 5 {
                for pos in 1..=(self.len - 4) {
                    if self.buf[pos..pos + 4] == DXL_HEADER {
                        let new_len = self.len - pos;
                        self.buf.copy_within(pos..self.len, 0);
                        self.len = new_len;
                        return Some(Err(DxlError::InvalidHeader));
                    }
                }
            }
            return None;
        }

        let expected_crc = crc16(&self.buf[..total_len - 2]);
        let actual_crc = u16::from_le_bytes([self.buf[total_len - 2], self.buf[total_len - 1]]);
        if expected_crc != actual_crc {
            self.drop_one_and_resync();
            return Some(Err(DxlError::BadCrc));
        }
        let inst = self.buf[7];
        if inst != DXL_INST_STATUS {
            self.drop_one_and_resync();
            return Some(Err(DxlError::UnexpectedInstruction(inst)));
        }

        let stuffed_body = &self.buf[7..total_len - 2];
        let mut unstuffed = [0u8; DXL_MAX_STATUS_PARAMS + 2];
        let mut out_len = 0usize;
        let mut i = 0usize;
        let mut prev2 = 0u8;
        let mut prev1 = 0u8;
        while i < stuffed_body.len() {
            let b = stuffed_body[i];
            if out_len >= unstuffed.len() {
                self.drop_one_and_resync();
                return Some(Err(DxlError::MalformedStuffing));
            }
            unstuffed[out_len] = b;
            out_len += 1;
            if prev2 == 0xFF && prev1 == 0xFF && b == 0xFD {
                if i + 1 >= stuffed_body.len() || stuffed_body[i + 1] != 0xFD {
                    self.drop_one_and_resync();
                    return Some(Err(DxlError::MalformedStuffing));
                }
                i += 2;
                prev2 = 0;
                prev1 = 0;
            } else {
                prev2 = prev1;
                prev1 = b;
                i += 1;
            }
        }

        let param_len = out_len - 2;
        let mut params = [0u8; DXL_MAX_STATUS_PARAMS];
        params[..param_len].copy_from_slice(&unstuffed[2..out_len]);

        let remaining = self.len - total_len;
        self.buf.copy_within(total_len..self.len, 0);
        self.len = remaining;

        Some(Ok(DxlStatusFrame {
            id,
            error: unstuffed[1],
            param_len,
            params,
        }))
    }

    /// Pushes a slice of RX bytes into the parser, invoking `on_outcome` for every decoded frame or error.
    pub fn push_bytes<F>(&mut self, bytes: &[u8], mut on_outcome: F)
    where
        F: FnMut(Result<DxlStatusFrame, DxlError>),
    {
        for &byte in bytes {
            if self.len >= DXL_MAX_FRAME_LEN {
                self.drop_one_and_resync();
            }
            self.buf[self.len] = byte;
            self.len += 1;
            while let Some(outcome) = self.decode_buffered_frame() {
                on_outcome(outcome);
            }
        }
    }
}

/// Fault bit set on any expected servo that fails to return a timely valid `Status (0x55)` reply
/// before the `Sync Read` response deadline.
pub const DXL_FAULT_TIMEOUT_BIT: u8 = 0x40;

/// Validated `Sync Write` plan for `N` `XL430-W250-T` servos in a single bus cycle.
///
/// Any requested axis whose goal position is non-finite or outside `XL430`'s representable tick
/// range (`xl430_rad_to_ticks` returns `Err`) is cleared from `torque_mask` and omitted from
/// `goal_entries`, ensuring a previously enabled or newly requested axis is forced torque-off
/// rather than left enabled with a stale goal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Xl430WritePlan<const N: usize> {
    pub torque_mask: u16,
    pub torque_entries: [(u8, bool); N],
    pub goal_entries: [(u8, u32); N],
    pub goal_count: usize,
}

/// Validates every requested `XL430` goal position BEFORE deriving the torque-enable mask and
/// `Sync Write` entry lists.
#[must_use]
pub fn plan_xl430_writes<const N: usize>(
    servo_ids: &[u8; N],
    energized: bool,
    requested_mask: u16,
    pos_rad: &[f32],
) -> Xl430WritePlan<N> {
    let mut torque_mask = 0u16;
    let mut torque_entries = [(0u8, false); N];
    let mut goal_entries = [(0u8, 0u32); N];
    let mut goal_count = 0usize;

    for (i, &id) in servo_ids.iter().enumerate() {
        let bit = 1u16.checked_shl(i as u32).unwrap_or(0);
        let enable = if energized
            && (requested_mask & bit) != 0
            && let Some(&rad) = pos_rad.get(i)
            && let Ok(ticks) = xl430_rad_to_ticks(rad)
        {
            torque_mask |= bit;
            goal_entries[goal_count] = (id, ticks);
            goal_count += 1;
            true
        } else {
            false
        };
        torque_entries[i] = (id, enable);
    }

    Xl430WritePlan {
        torque_mask,
        torque_entries,
        goal_entries,
        goal_count,
    }
}

/// Decoded `Sync Read` response summary across `N` servos for one bounded response window.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Xl430SyncReadResult<const N: usize> {
    pub seen_mask: u16,
    pub vel_rad_s: [f32; N],
    pub pos_rad: [f32; N],
    pub fault: [u8; N],
}

impl<const N: usize> Xl430SyncReadResult<N> {
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            seen_mask: 0,
            vel_rad_s: [0.0; N],
            pos_rad: [0.0; N],
            fault: [0; N],
        }
    }
}

/// Hardware-neutral async RX + monotonic clock seam for isolated, deadline-bounded `Sync Read`
/// response collection.
pub trait DxlRxSource {
    type Error;

    /// Returns the current monotonic timestamp in microseconds.
    fn now_us(&self) -> u64;

    /// Non-blockingly drains one chunk of queued/stale RX bytes while RX echo is blanked,
    /// returning `Ok(0)` once no queued bytes remain.
    fn try_drain_rx(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error>;

    /// Re-enables / restarts the RX stream after a hardware framing or overrun error.
    fn restart_rx(&mut self);

    /// Awaits either `deadline_us` (polled FIRST so expiry coinciding with a ready read or error
    /// never accepts late bytes or retries) or the next RX chunk. Returns `None` on expiry.
    fn read_until_deadline(
        &mut self,
        buf: &mut [u8],
        deadline_us: u64,
    ) -> impl core::future::Future<Output = Option<Result<usize, Self::Error>>>;
}

/// Discards all prior/stale RX bytes while RX echo is blanked and resets `parser` before opening
/// a fresh `Sync Read` response window.
pub fn drain_stale_rx<S: DxlRxSource>(
    source: &mut S,
    parser: &mut DxlStatusParser,
    max_chunks: usize,
) {
    parser.reset();
    let mut discard = [0u8; 64];
    for _ in 0..max_chunks {
        match source.try_drain_rx(&mut discard) {
            Ok(0) => break,
            Ok(_) => {}
            Err(_) => source.restart_rx(),
        }
    }
}

/// Decoded extended `Sync Read (Addr 128, 19 B)` telemetry summary across `N` servos for one
/// bounded response window, carrying per-servo input voltage (`mV`) and temperature (`°C`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Xl430TelemetrySyncReadResult<const N: usize> {
    pub seen_mask: u16,
    pub vel_rad_s: [f32; N],
    pub pos_rad: [f32; N],
    pub vbus_mv: [u16; N],
    pub temp_c: [i8; N],
    pub fault: [u8; N],
}

impl<const N: usize> Xl430TelemetrySyncReadResult<N> {
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            seen_mask: 0,
            vel_rad_s: [0.0; N],
            pos_rad: [0.0; N],
            vbus_mv: [0; N],
            temp_c: [0; N],
            fault: [0; N],
        }
    }

    /// Returns the lowest valid `Present Input Voltage` (`mV`) across servos that responded in
    /// this cycle, or `0 mV` when zero expected servos responded (never substituting stale data).
    #[must_use]
    pub fn min_seen_vbus_mv(&self) -> u16 {
        let mut min_mv: Option<u16> = None;
        for i in 0..N {
            let bit = 1u16.checked_shl(i as u32).unwrap_or(0);
            if (self.seen_mask & bit) != 0 {
                let v = self.vbus_mv[i];
                min_mv = Some(match min_mv {
                    Some(cur) => cur.min(v),
                    None => v,
                });
            }
        }
        min_mv.unwrap_or(0)
    }
}

async fn collect_xl430_frames<const N: usize, S: DxlRxSource, F>(
    source: &mut S,
    parser: &mut DxlStatusParser,
    servo_ids: &[u8; N],
    deadline_us: u64,
    seen_mask: &mut u16,
    fault: &mut [u8; N],
    mut on_frame: F,
) where
    F: FnMut(usize, &DxlStatusFrame) -> bool,
{
    let mut expected_mask = 0u16;
    for k in 0..N {
        expected_mask |= 1u16.checked_shl(k as u32).unwrap_or(0);
    }

    let mut rx_chunk = [0u8; 64];
    while *seen_mask != expected_mask {
        if source.now_us() >= deadline_us {
            break;
        }
        match source.read_until_deadline(&mut rx_chunk, deadline_us).await {
            None => break,
            Some(Ok(0)) => {}
            Some(Ok(n)) => {
                if source.now_us() >= deadline_us {
                    break;
                }
                parser.push_bytes(&rx_chunk[..n], |outcome| {
                    if let Ok(frame) = outcome {
                        for (idx, &sid) in servo_ids.iter().enumerate() {
                            if sid == frame.id {
                                fault[idx] = frame.error;
                                if on_frame(idx, &frame) {
                                    let bit = 1u16.checked_shl(idx as u32).unwrap_or(0);
                                    *seen_mask |= bit;
                                }
                                break;
                            }
                        }
                    }
                });
            }
            Some(Err(_)) => {
                parser.reset();
                source.restart_rx();
            }
        }
    }

    for (i, slot) in fault.iter_mut().enumerate().take(N) {
        let bit = 1u16.checked_shl(i as u32).unwrap_or(0);
        if (*seen_mask & bit) == 0 {
            *slot |= DXL_FAULT_TIMEOUT_BIT;
        }
    }
}

/// Collects `Sync Read` `Status (0x55)` replies for `servo_ids` up to absolute `deadline_us`,
/// checking absolute time BEFORE every read/retry AND BEFORE accepting returned bytes, and
/// marking every missing servo with [`DXL_FAULT_TIMEOUT_BIT`].
pub async fn collect_xl430_sync_read<const N: usize, S: DxlRxSource>(
    source: &mut S,
    parser: &mut DxlStatusParser,
    servo_ids: &[u8; N],
    deadline_us: u64,
) -> Xl430SyncReadResult<N> {
    let mut result = Xl430SyncReadResult::<N>::empty();
    let mut seen_mask = 0u16;
    let mut fault = [0u8; N];
    collect_xl430_frames(
        source,
        parser,
        servo_ids,
        deadline_us,
        &mut seen_mask,
        &mut fault,
        |idx, frame| {
            if let Ok((vel_rad_s, pos_rad)) = frame.parse_xl430_vel_pos_si() {
                result.vel_rad_s[idx] = vel_rad_s;
                result.pos_rad[idx] = pos_rad;
                true
            } else {
                false
            }
        },
    )
    .await;
    result.seen_mask = seen_mask;
    result.fault = fault;
    result
}

/// Collects extended `19 B` `Sync Read (Addr 128..=146)` `Status (0x55)` replies for `servo_ids`
/// up to absolute `deadline_us`, decoding velocity, position, input voltage (`mV`), and
/// temperature (`°C`) while marking every missing or invalid servo with [`DXL_FAULT_TIMEOUT_BIT`].
pub async fn collect_xl430_telemetry_sync_read<const N: usize, S: DxlRxSource>(
    source: &mut S,
    parser: &mut DxlStatusParser,
    servo_ids: &[u8; N],
    deadline_us: u64,
) -> Xl430TelemetrySyncReadResult<N> {
    let mut result = Xl430TelemetrySyncReadResult::<N>::empty();
    let mut seen_mask = 0u16;
    let mut fault = [0u8; N];
    collect_xl430_frames(
        source,
        parser,
        servo_ids,
        deadline_us,
        &mut seen_mask,
        &mut fault,
        |idx, frame| {
            if let Ok((vel_rad_s, pos_rad, vbus_mv, temp_c)) = frame.parse_xl430_telemetry_si() {
                result.vel_rad_s[idx] = vel_rad_s;
                result.pos_rad[idx] = pos_rad;
                result.vbus_mv[idx] = vbus_mv;
                result.temp_c[idx] = temp_c;
                true
            } else {
                false
            }
        },
    )
    .await;
    result.seen_mask = seen_mask;
    result.fault = fault;
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Independent bitwise `CRC-16/UMTS` (`0x8005` MSB-first, init `0x0000`, no reflect/xorout)
    /// oracle computed bit-by-bit without sharing `CRC16_TABLE`.
    fn bitwise_crc16_oracle(data: &[u8]) -> u16 {
        let mut crc: u16 = 0x0000;
        for &byte in data {
            crc ^= u16::from(byte) << 8;
            for _ in 0..8 {
                if (crc & 0x8000) != 0 {
                    crc = (crc << 1) ^ 0x8005;
                } else {
                    crc <<= 1;
                }
            }
        }
        crc
    }

    // spec: dxl-bus / Clean-room `#![no_std]` DYNAMIXEL Protocol 2.0 codec (`crates/bbdxl`)
    #[test]
    fn crc16_matches_independent_bitwise_oracle_and_robotis_golden_ping() {
        // Official ROBOTIS Protocol 2.0 e-Manual Ping ID 1 golden packet:
        // FF FF FD 00 01 03 00 01 [19 4E] -> CRC = 0x4E19
        let ping_body = [0xFFu8, 0xFF, 0xFD, 0x00, 0x01, 0x03, 0x00, 0x01];
        assert_eq!(bitwise_crc16_oracle(&ping_body), 0x4E19);
        assert_eq!(crc16(&ping_body), 0x4E19);

        let mut encoded = [0u8; 32];
        let n = encode_instruction_packet(1, 0x01, &[], &mut encoded).unwrap();
        assert_eq!(
            &encoded[..n],
            &[0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x03, 0x00, 0x01, 0x19, 0x4E]
        );

        // Verify table matches bitwise oracle on every single-byte input and multi-byte stream.
        for b in 0u8..=255 {
            assert_eq!(crc16(&[b]), bitwise_crc16_oracle(&[b]));
        }
        let sample = [
            0xFF, 0xFF, 0xFD, 0x00, 0xFE, 0x09, 0x00, 0x82, 0x80, 0x00, 0x08, 0x00, 0x01, 0x02,
        ];
        assert_eq!(crc16(&sample), bitwise_crc16_oracle(&sample));
    }

    // spec: dxl-bus / Clean-room `#![no_std]` DYNAMIXEL Protocol 2.0 codec (`crates/bbdxl`)
    #[test]
    fn byte_stuffing_and_unstuffing_roundtrip_and_length_accounting() {
        // Payload containing literal 0xFF 0xFF 0xFD followed by 0xFD, plus a second 0xFF 0xFF 0xFD.
        let raw_params = [0x01u8, 0xFF, 0xFF, 0xFD, 0xFD, 0xAA, 0xFF, 0xFF, 0xFD];
        let mut wire = [0u8; 64];
        let n = encode_instruction_packet(7, DXL_INST_STATUS, &raw_params, &mut wire).unwrap();

        // Exact expected stuffed bytes:
        // Header: FF FF FD 00, ID: 07, Len: 1 (inst) + 9 (params) + 2 (stuffed) + 2 (crc) = 14 (0x000E)
        let expected_prefix = [
            0xFFu8, 0xFF, 0xFD, 0x00, 0x07, 0x0E, 0x00, 0x55, 0x01, 0xFF, 0xFF, 0xFD, 0xFD, 0xFD,
            0xAA, 0xFF, 0xFF, 0xFD, 0xFD,
        ];
        let expected_crc = bitwise_crc16_oracle(&expected_prefix).to_le_bytes();
        assert_eq!(n, expected_prefix.len() + 2);
        assert_eq!(&wire[..expected_prefix.len()], &expected_prefix);
        assert_eq!(&wire[expected_prefix.len()..n], &expected_crc);

        // Decode chunk-by-chunk (1 byte at a time) through DxlStatusParser.
        let mut parser = DxlStatusParser::new();
        let mut decoded = [None; 2];
        let mut count = 0usize;
        for &b in &wire[..n] {
            parser.push_bytes(&[b], |res| {
                decoded[count] = Some(res);
                count += 1;
            });
        }
        assert_eq!(count, 1);
        let frame = decoded[0].unwrap().unwrap();
        assert_eq!(frame.id, 7);
        assert_eq!(frame.error, 0x01);
        assert_eq!(frame.params(), &raw_params[1..]);

        // Unstuffed 0xFF 0xFF 0xFD inside a valid-CRC status packet must fail with MalformedStuffing.
        let mut bad_unstuffed = [
            0xFFu8, 0xFF, 0xFD, 0x00, 0x02, 0x08, 0x00, 0x55, 0x00, 0xFF, 0xFF, 0xFD, 0x11, 0x00,
            0x00,
        ];
        let bad_crc = bitwise_crc16_oracle(&bad_unstuffed[..13]).to_le_bytes();
        bad_unstuffed[13] = bad_crc[0];
        bad_unstuffed[14] = bad_crc[1];
        let mut err_seen = None;
        parser.push_bytes(&bad_unstuffed, |res| err_seen = Some(res));
        assert_eq!(err_seen, Some(Err(DxlError::MalformedStuffing)));
    }

    // spec: dxl-bus / Clean-room `#![no_std]` DYNAMIXEL Protocol 2.0 codec (`crates/bbdxl`)
    #[test]
    fn sync_write_and_sync_read_wire_layouts_and_validation() {
        let mut buf = [0u8; DXL_MAX_FRAME_LEN];

        // 1. Sync Write Torque Enable (Addr 64, 1 B x 2)
        let n_tq = encode_sync_write_torque_enable(&[(1, true), (13, false)], &mut buf).unwrap();
        let expected_tq_prefix = [
            0xFFu8, 0xFF, 0xFD, 0x00, 0xFE, // Broadcast
            0x0B, 0x00, // Len = 1 (inst) + 4 (addr/len) + 4 (2*(1+1)) + 2 (crc) = 11
            0x83, // Sync Write
            0x40, 0x00, // Addr 64
            0x01, 0x00, // Data len 1
            0x01, 0x01, // ID 1 -> 1
            0x0D, 0x00, // ID 13 -> 0
        ];
        let tq_crc = bitwise_crc16_oracle(&expected_tq_prefix).to_le_bytes();
        assert_eq!(n_tq, expected_tq_prefix.len() + 2);
        assert_eq!(&buf[..expected_tq_prefix.len()], &expected_tq_prefix);
        assert_eq!(&buf[expected_tq_prefix.len()..n_tq], &tq_crc);

        // 2. Sync Write Goal Position (Addr 116, 4 B LE x 2)
        let n_pos = encode_sync_write_goal_position(&[(1, 2048), (2, 4095)], &mut buf).unwrap();
        let expected_pos_prefix = [
            0xFFu8, 0xFF, 0xFD, 0x00, 0xFE, 0x11, 0x00, // Len = 1 + 4 + 10 + 2 = 17
            0x83, 0x74, 0x00, // Addr 116
            0x04, 0x00, // Data len 4
            0x01, 0x00, 0x08, 0x00, 0x00, // ID 1 -> 2048 LE
            0x02, 0xFF, 0x0F, 0x00, 0x00, // ID 2 -> 4095 LE
        ];
        let pos_crc = bitwise_crc16_oracle(&expected_pos_prefix).to_le_bytes();
        assert_eq!(n_pos, expected_pos_prefix.len() + 2);
        assert_eq!(&buf[..expected_pos_prefix.len()], &expected_pos_prefix);
        assert_eq!(&buf[expected_pos_prefix.len()..n_pos], &pos_crc);

        // 3. Sync Read Present Velocity + Present Position (Addr 128, 8 B x 13)
        let ids: [u8; 13] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13];
        let n_rd = encode_sync_read_present_vel_pos(&ids, &mut buf).unwrap();
        let expected_rd_prefix = [
            0xFFu8, 0xFF, 0xFD, 0x00, 0xFE, 0x14, 0x00, // Len = 1 + 4 + 13 + 2 = 20
            0x82, 0x80, 0x00, // Addr 128
            0x08, 0x00, // Data len 8
            1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
        ];
        let rd_crc = bitwise_crc16_oracle(&expected_rd_prefix).to_le_bytes();
        assert_eq!(n_rd, expected_rd_prefix.len() + 2);
        assert_eq!(&buf[..expected_rd_prefix.len()], &expected_rd_prefix);
        assert_eq!(&buf[expected_rd_prefix.len()..n_rd], &rd_crc);

        // Validation rejections & exact boundaries
        let max_ids: [u8; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 252];
        assert!(encode_sync_read_present_vel_pos(&max_ids, &mut buf).is_ok());
        let too_many = [0u8; 17];
        assert_eq!(
            encode_sync_read_present_vel_pos(&too_many, &mut buf),
            Err(DxlError::InvalidJointCount(17))
        );
        assert_eq!(
            encode_sync_read_present_vel_pos(&[], &mut buf),
            Err(DxlError::InvalidJointCount(0))
        );
        assert_eq!(
            encode_sync_read_present_vel_pos(&[1, 1], &mut buf),
            Err(DxlError::DuplicateServoId(1))
        );
        assert!(encode_sync_read_present_vel_pos(&[1, 2, 0], &mut buf).is_ok());
        assert_eq!(
            encode_sync_read_present_vel_pos(&[253], &mut buf),
            Err(DxlError::InvalidServoId(253))
        );
        assert_eq!(
            encode_sync_write_goal_position(&[(1, 4096)], &mut buf),
            Err(DxlError::OutOfRange)
        );
        assert_eq!(
            encode_sync_write_torque_enable(&[(1, true)], &mut buf[..10]),
            Err(DxlError::BufferTooSmall)
        );
        // Instruction packet ID & exact buffer/max-frame-len boundaries (including stuffing growth).
        assert!(encode_instruction_packet(252, 0x01, &[], &mut buf).is_ok());
        assert!(encode_instruction_packet(DXL_BROADCAST_ID, 0x01, &[], &mut buf).is_ok());
        assert_eq!(
            encode_instruction_packet(253, 0x01, &[], &mut buf),
            Err(DxlError::InvalidServoId(253))
        );
        assert_eq!(
            encode_instruction_packet(255, 0x01, &[], &mut buf),
            Err(DxlError::InvalidServoId(255))
        );
        let stuff_params = [0xFFu8, 0xFF, 0xFD];
        // 7 hdr + 1 inst + 3 params + 1 stuffed + 2 crc = 14 bytes exact
        assert_eq!(
            encode_instruction_packet(1, 0x03, &stuff_params, &mut buf[..13]),
            Err(DxlError::BufferTooSmall)
        );
        assert_eq!(
            encode_instruction_packet(1, 0x03, &stuff_params, &mut buf[..14]),
            Ok(14)
        );
        let max_params = [0x11u8; DXL_MAX_FRAME_LEN - 10]; // total = 256 exact
        let mut big = [0u8; DXL_MAX_FRAME_LEN + 4];
        assert_eq!(
            encode_instruction_packet(1, 0x03, &max_params, &mut big),
            Ok(DXL_MAX_FRAME_LEN)
        );
        let over_params = [0x11u8; DXL_MAX_FRAME_LEN - 9]; // total = 257 > DXL_MAX_FRAME_LEN
        assert_eq!(
            encode_instruction_packet(1, 0x03, &over_params, &mut big),
            Err(DxlError::BufferTooSmall)
        );
    }

    // spec: dxl-bus / Clean-room `#![no_std]` DYNAMIXEL Protocol 2.0 codec (`crates/bbdxl`)
    #[test]
    fn status_parser_resynchronizes_after_noise_and_corrupted_crc_and_decodes_xl430() {
        // Build a valid 8-byte Status frame for ID 5: vel = -100 LSB, pos = 3072 ticks (+pi/2), alert bit set.
        let mut status_params = [0u8; 9];
        status_params[0] = DXL_ERR_ALERT_BIT | 0x02;
        status_params[1..5].copy_from_slice(&(-100i32).to_le_bytes());
        status_params[5..9].copy_from_slice(&3072i32.to_le_bytes());
        let mut valid_wire = [0u8; 32];
        let valid_len =
            encode_instruction_packet(5, DXL_INST_STATUS, &status_params, &mut valid_wire).unwrap();

        // Build a corrupted frame with bad CRC directly preceding the valid frame.
        let mut corrupt_wire = valid_wire;
        corrupt_wire[valid_len - 1] ^= 0x01;

        // Prepend random noise + extra 0xFF sync false start + corrupt frame + valid frame.
        let mut stream = [0u8; 96];
        let mut idx = 0usize;
        for &b in &[0x12u8, 0xFF, 0x00, 0xFF, 0xFF, 0xFF] {
            stream[idx] = b;
            idx += 1;
        }
        stream[idx..idx + valid_len].copy_from_slice(&corrupt_wire[..valid_len]);
        idx += valid_len;
        stream[idx..idx + valid_len].copy_from_slice(&valid_wire[..valid_len]);
        idx += valid_len;

        let mut parser = DxlStatusParser::new();
        let mut bad_crc_count = 0usize;
        let mut good_frame = None;
        parser.push_bytes(&stream[..idx], |res| match res {
            Ok(f) => good_frame = Some(f),
            Err(DxlError::BadCrc) => bad_crc_count += 1,
            Err(_) => {}
        });
        assert_eq!(bad_crc_count, 1);
        let frame = good_frame.expect("valid status frame recovered after bad CRC");
        assert_eq!(frame.id, 5);
        assert!(frame.has_hardware_alert());
        assert_eq!(frame.protocol_error_code(), 2);
        assert_eq!(frame.parse_xl430_vel_pos_raw(), Ok((-100, 3072)));

        let (vel_rad_s, pos_rad) = frame.parse_xl430_vel_pos_si().unwrap();
        let expected_vel = (-100.0_f64 * 0.229 * core::f64::consts::TAU / 60.0) as f32;
        assert!((vel_rad_s - expected_vel).abs() < 1e-6);
        assert!((pos_rad - core::f32::consts::FRAC_PI_2).abs() < 1e-5);

        // Two back-to-back frames in one push, error-free alert==false, and 0-param status (pkt_len == 4).
        let mut zero_param_wire = [0u8; 16];
        let z_len =
            encode_instruction_packet(252, DXL_INST_STATUS, &[0x03], &mut zero_param_wire).unwrap();
        let mut back_to_back = [0u8; 64];
        back_to_back[..z_len].copy_from_slice(&zero_param_wire[..z_len]);
        back_to_back[z_len..z_len + valid_len].copy_from_slice(&valid_wire[..valid_len]);
        let mut count = 0usize;
        let mut ids_seen = [0u8; 2];
        parser.push_bytes(&back_to_back[..z_len + valid_len], |res| {
            let f = res.unwrap();
            ids_seen[count] = f.id;
            if count == 0 {
                assert!(!f.has_hardware_alert());
                assert_eq!(f.protocol_error_code(), 3);
                assert_eq!(
                    f.parse_xl430_vel_pos_raw(),
                    Err(DxlError::UnexpectedParamLen {
                        expected: 8,
                        actual: 0
                    })
                );
            }
            count += 1;
        });
        assert_eq!(count, 2);
        assert_eq!(ids_seen, [252, 5]);

        // Parser reset() drops partial header so a fresh frame decodes with zero errors.
        parser.push_bytes(&valid_wire[..5], |_| panic!("no frame expected yet"));
        parser.reset();
        let mut after_reset_ok = 0usize;
        let mut after_reset_err = 0usize;
        parser.push_bytes(&valid_wire[..valid_len], |res| match res {
            Ok(f) => {
                assert_eq!(f.id, 5);
                after_reset_ok += 1;
            }
            Err(_) => after_reset_err += 1,
        });
        assert_eq!(after_reset_ok, 1);
        assert_eq!(after_reset_err, 0);

        // Exact 32-byte max Status params decodes cleanly (kills DXL_MAX_STATUS_PARAMS - 2 mutant).
        let mut max_status_wire = [0u8; 64];
        let mut max_status_params = [0x42u8; DXL_MAX_STATUS_PARAMS + 1];
        max_status_params[0] = 0x00;
        let ms_len =
            encode_instruction_packet(3, DXL_INST_STATUS, &max_status_params, &mut max_status_wire)
                .unwrap();
        parser.reset();
        let mut ms_decoded = None;
        parser.push_bytes(&max_status_wire[..ms_len], |res| ms_decoded = Some(res));
        assert_eq!(
            ms_decoded.unwrap().unwrap().params().len(),
            DXL_MAX_STATUS_PARAMS
        );

        // Exact 256-byte frame passes header check (total_len == DXL_MAX_FRAME_LEN) and hits MalformedStuffing,
        // whereas 257-byte frame fails InvalidHeader.
        let mut exact_256 = [0u8; DXL_MAX_FRAME_LEN];
        let e256_len = encode_instruction_packet(
            1,
            DXL_INST_STATUS,
            &[0x11u8; DXL_MAX_FRAME_LEN - 10],
            &mut exact_256,
        )
        .unwrap();
        assert_eq!(e256_len, DXL_MAX_FRAME_LEN);
        parser.reset();
        let mut got_256 = None;
        parser.push_bytes(&exact_256, |res| got_256 = Some(res));
        assert_eq!(got_256, Some(Err(DxlError::MalformedStuffing)));

        // Bad header overlapping a real header at byte 4 verifies drop_one_and_resync length decrement.
        let mut overlap = [0u8; 40];
        overlap[..4].copy_from_slice(&DXL_HEADER);
        overlap[4..4 + valid_len].copy_from_slice(&valid_wire[..valid_len]);
        parser.reset();
        let mut ov_err = 0usize;
        let mut ov_ok = 0usize;
        parser.push_bytes(&overlap[..4 + valid_len], |res| match res {
            Ok(f) => {
                assert_eq!(f.id, 5);
                ov_ok += 1;
            }
            Err(_) => ov_err += 1,
        });
        assert_eq!(ov_err, 1);
        assert_eq!(ov_ok, 1);

        // Invalid header cases (id=253, pkt_len=3, total_len=257) and UnexpectedInstruction.
        for bad_hdr in [
            [0xFFu8, 0xFF, 0xFD, 0x00, 253, 4, 0],
            [0xFF, 0xFF, 0xFD, 0x00, 1, 3, 0],
            [0xFF, 0xFF, 0xFD, 0x00, 1, 250, 0],
        ] {
            parser.reset();
            let mut got = None;
            parser.push_bytes(&bad_hdr, |res| got = Some(res));
            assert_eq!(got, Some(Err(DxlError::InvalidHeader)));
        }
        let mut non_status = [0u8; 16];
        let ns_len = encode_instruction_packet(1, 0x83, &[0x00], &mut non_status).unwrap();
        parser.reset();
        let mut got_inst = None;
        parser.push_bytes(&non_status[..ns_len], |res| got_inst = Some(res));
        assert_eq!(got_inst, Some(Err(DxlError::UnexpectedInstruction(0x83))));

        // Malformed stuffing at exact end of body and >32-byte status params.
        let mut tail_unstuffed = [
            0xFFu8, 0xFF, 0xFD, 0x00, 1, 7, 0, 0x55, 0x00, 0xFF, 0xFF, 0xFD, 0, 0,
        ];
        let tc = bitwise_crc16_oracle(&tail_unstuffed[..12]).to_le_bytes();
        tail_unstuffed[12] = tc[0];
        tail_unstuffed[13] = tc[1];
        parser.reset();
        let mut got_tail = None;
        parser.push_bytes(&tail_unstuffed, |res| got_tail = Some(res));
        assert_eq!(got_tail, Some(Err(DxlError::MalformedStuffing)));

        let mut big_status = [0u8; 64];
        let bs_len =
            encode_instruction_packet(1, DXL_INST_STATUS, &[0u8; 34], &mut big_status).unwrap();
        parser.reset();
        let mut got_big = None;
        parser.push_bytes(&big_status[..bs_len], |res| got_big = Some(res));
        assert_eq!(got_big, Some(Err(DxlError::MalformedStuffing)));

        // Individual out-of-range vel vs pos in parse_xl430_vel_pos_raw.
        for (bad_vel, bad_pos) in [(1024i32, 2048i32), (0, 4096)] {
            let mut sp = [0u8; 9];
            sp[1..5].copy_from_slice(&bad_vel.to_le_bytes());
            sp[5..9].copy_from_slice(&bad_pos.to_le_bytes());
            let mut w = [0u8; 32];
            let wl = encode_instruction_packet(2, DXL_INST_STATUS, &sp, &mut w).unwrap();
            parser.reset();
            let mut decoded = None;
            parser.push_bytes(&w[..wl], |res| decoded = Some(res.unwrap()));
            assert_eq!(
                decoded.unwrap().parse_xl430_vel_pos_raw(),
                Err(DxlError::OutOfRange)
            );
        }
    }

    // spec: dxl-bus / Clean-room `#![no_std]` DYNAMIXEL Protocol 2.0 codec (`crates/bbdxl`)
    #[test]
    fn xl430_unit_conversion_boundaries_and_rejections() {
        assert_eq!(xl430_rad_to_ticks(0.0), Ok(2048));
        assert_eq!(xl430_rad_to_ticks(-core::f32::consts::PI), Ok(0));
        assert_eq!(xl430_rad_to_ticks(core::f32::consts::FRAC_PI_2), Ok(3072));
        let max_valid_rad = (2047.0_f64 * core::f64::consts::PI / 2048.0) as f32;
        assert_eq!(xl430_rad_to_ticks(max_valid_rad), Ok(4095));

        assert_eq!(xl430_rad_to_ticks(f32::NAN), Err(DxlError::OutOfRange));
        assert_eq!(xl430_rad_to_ticks(f32::INFINITY), Err(DxlError::OutOfRange));
        assert_eq!(
            xl430_rad_to_ticks(core::f32::consts::PI),
            Err(DxlError::OutOfRange)
        );
        assert_eq!(
            xl430_rad_to_ticks(-core::f32::consts::PI - 0.01),
            Err(DxlError::OutOfRange)
        );

        assert_eq!(xl430_ticks_to_rad(2048), Ok(0.0));
        assert!((xl430_ticks_to_rad(0).unwrap() + core::f32::consts::PI).abs() < 1e-6);
        assert_eq!(xl430_ticks_to_rad(-1), Err(DxlError::OutOfRange));
        assert_eq!(xl430_ticks_to_rad(4096), Err(DxlError::OutOfRange));

        assert_eq!(xl430_raw_vel_to_rad_s(0), Ok(0.0));
        assert!(xl430_raw_vel_to_rad_s(1023).is_ok());
        assert!(xl430_raw_vel_to_rad_s(-1023).is_ok());
        assert_eq!(xl430_raw_vel_to_rad_s(1024), Err(DxlError::OutOfRange));
        assert_eq!(xl430_raw_vel_to_rad_s(-1024), Err(DxlError::OutOfRange));
    }

    fn encode_xl430_status_frame(
        id: u8,
        error: u8,
        raw_vel: i32,
        raw_pos: i32,
    ) -> ([u8; 32], usize) {
        let mut params = [0u8; 9];
        params[0] = error;
        params[1..5].copy_from_slice(&raw_vel.to_le_bytes());
        params[5..9].copy_from_slice(&raw_pos.to_le_bytes());
        let mut out = [0u8; 32];
        let len = encode_instruction_packet(id, DXL_INST_STATUS, &params, &mut out).unwrap();
        (out, len)
    }

    // spec: dxl-bus / Clean-room `#![no_std]` DYNAMIXEL Protocol 2.0 codec (`crates/bbdxl`)
    #[test]
    fn corrupt_status_lengths_resync_on_subsequent_header_and_retain_suffix_across_chunks() {
        let (f1_orig, l1) = encode_xl430_status_frame(1, 0, 0, 2048);
        let (f2, l2) = encode_xl430_status_frame(2, 0, 0, 2048);
        let (f3, l3) = encode_xl430_status_frame(3, 0, 0, 2048);
        assert_eq!((l1, l2, l3), (19, 19, 19));
        assert_eq!(f1_orig[5], 12);

        // One-bit corruptions of byte 5 (`12 -> 44` and `12 -> 76`) across 1-byte, 7-byte,
        // and whole-stream chunks MUST both recover `[2, 3]`.
        for bad_len_lo in [44u8, 76u8] {
            let mut stream = [0u8; 57];
            let mut f1 = f1_orig;
            f1[5] = bad_len_lo;
            stream[0..19].copy_from_slice(&f1[..19]);
            stream[19..38].copy_from_slice(&f2[..19]);
            stream[38..57].copy_from_slice(&f3[..19]);

            for chunk_size in [1usize, 7, 57] {
                let mut parser = DxlStatusParser::new();
                let mut ids = [0u8; 4];
                let mut count = 0usize;
                for chunk in stream.chunks(chunk_size) {
                    parser.push_bytes(chunk, |res| {
                        if let Ok(frame) = res {
                            ids[count] = frame.id;
                            count += 1;
                        }
                    });
                }
                assert_eq!(
                    &ids[..count],
                    &[2, 3],
                    "bad_len_lo={bad_len_lo} chunk_size={chunk_size}"
                );
            }
        }

        // Control: valid stuffed `0xFF 0xFF 0xFD 0xFD` inside payload MUST NOT trigger false resync,
        // and trailing suffix bytes already buffered after a short frame MUST be preserved.
        let stuffed_params = [0x00u8, 0xFF, 0xFF, 0xFD, 0x00, 0xAA, 0xFF, 0xFF, 0xFD];
        let mut sf = [0u8; 32];
        let sfl = encode_instruction_packet(7, DXL_INST_STATUS, &stuffed_params, &mut sf).unwrap();
        let mut combined = [0u8; 64];
        combined[..sfl].copy_from_slice(&sf[..sfl]);
        combined[sfl..sfl + l3].copy_from_slice(&f3[..l3]);
        for chunk_size in [1usize, 7, sfl + l3] {
            let mut parser = DxlStatusParser::new();
            let mut got_ids = [0u8; 4];
            let mut n = 0usize;
            for chunk in combined[..sfl + l3].chunks(chunk_size) {
                parser.push_bytes(chunk, |res| {
                    let frame = res.unwrap();
                    got_ids[n] = frame.id;
                    if frame.id == 7 {
                        assert_eq!(frame.params(), &stuffed_params[1..]);
                    }
                    n += 1;
                });
            }
            assert_eq!(&got_ids[..n], &[7, 3]);
        }

        // Explicit suffix-retention check: pre-fill parser buffer with 1 junk byte + frame 2 + frame 3
        // in one buffer state (simulating a resync where suffix bytes sit behind total_len).
        let mut parser = DxlStatusParser::new();
        parser.buf[0] = 0xAA;
        parser.buf[1..20].copy_from_slice(&f2[..19]);
        parser.buf[20..39].copy_from_slice(&f3[..19]);
        parser.len = 39;
        let first = parser.decode_buffered_frame().unwrap().unwrap();
        assert_eq!(first.id, 2);
        assert_eq!(parser.len, 19);
        let second = parser.decode_buffered_frame().unwrap().unwrap();
        assert_eq!(second.id, 3);
        assert_eq!(parser.len, 0);
    }

    // spec: dxl-bus / Clean-room `#![no_std]` DYNAMIXEL Protocol 2.0 codec (`crates/bbdxl`)
    #[test]
    fn plan_xl430_writes_validates_goals_before_deriving_torque_mask() {
        let ids = [1u8, 2, 3, 4];
        // Axis 0 valid (0.0 rad -> 2048), Axis 1 out-of-range (3.999977 rad from wire 4 rad),
        // Axis 2 NaN, Axis 3 valid (-pi/2 -> 1024).
        let pos = [0.0f32, 3.999_977, f32::NAN, -core::f32::consts::FRAC_PI_2];
        let plan = plan_xl430_writes(&ids, true, 0b1111, &pos);

        // Previously enabled axes 1 and 2 MUST be cleared from torque_mask (Torque Enable = false)
        // and omitted from goal_entries; valid axes 0 and 3 remain enabled with exact ticks.
        assert_eq!(plan.torque_mask, 0b1001);
        assert_eq!(
            plan.torque_entries,
            [(1, true), (2, false), (3, false), (4, true)]
        );
        assert_eq!(plan.goal_count, 2);
        assert_eq!(plan.goal_entries[..2], [(1, 2048), (4, 1024)]);

        // TorqueOff forces every axis false and zero goal writes regardless of valid positions.
        let off = plan_xl430_writes(&ids, false, 0b1111, &[0.0; 4]);
        assert_eq!(off.torque_mask, 0);
        assert_eq!(off.goal_count, 0);
        assert_eq!(
            off.torque_entries,
            [(1, false), (2, false), (3, false), (4, false)]
        );

        // Partial requested_mask leaves unrequested valid axes disabled.
        let partial = plan_xl430_writes(&ids, true, 0b0101, &[0.0; 4]);
        assert_eq!(partial.torque_mask, 0b0101);
        assert_eq!(
            partial.torque_entries,
            [(1, true), (2, false), (3, true), (4, false)]
        );
        assert_eq!(partial.goal_count, 2);
        assert_eq!(partial.goal_entries[..2], [(1, 2048), (3, 2048)]);
    }

    fn block_on_ready<F: core::future::Future>(fut: F) -> F::Output {
        use core::pin::pin;
        use core::task::{Context, Poll, Waker};
        let mut cx = Context::from_waker(Waker::noop());
        let mut fut = pin!(fut);
        match fut.as_mut().poll(&mut cx) {
            Poll::Ready(v) => v,
            Poll::Pending => panic!("deterministic mock future must resolve immediately"),
        }
    }

    #[derive(Clone, Copy)]
    enum MockRxEvent {
        Chunk {
            at_us: u64,
            data: [u8; 32],
            len: usize,
        },
        Error {
            at_us: u64,
        },
        Timeout,
    }

    struct MockDxlRx {
        now_us: u64,
        stale_queue: [([u8; 32], usize); 4],
        stale_count: usize,
        stale_idx: usize,
        stale_err_once: bool,
        events: [MockRxEvent; 16],
        event_count: usize,
        event_idx: usize,
        restarts: usize,
        reads_attempted: usize,
    }

    impl MockDxlRx {
        fn new(now_us: u64) -> Self {
            Self {
                now_us,
                stale_queue: [([0u8; 32], 0); 4],
                stale_count: 0,
                stale_idx: 0,
                stale_err_once: false,
                events: [MockRxEvent::Timeout; 16],
                event_count: 0,
                event_idx: 0,
                restarts: 0,
                reads_attempted: 0,
            }
        }

        fn push_stale(&mut self, bytes: &[u8]) {
            let mut slot = [0u8; 32];
            slot[..bytes.len()].copy_from_slice(bytes);
            self.stale_queue[self.stale_count] = (slot, bytes.len());
            self.stale_count += 1;
        }

        fn push_event(&mut self, ev: MockRxEvent) {
            self.events[self.event_count] = ev;
            self.event_count += 1;
        }
    }

    impl DxlRxSource for MockDxlRx {
        type Error = ();

        fn now_us(&self) -> u64 {
            self.now_us
        }

        fn try_drain_rx(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
            if self.stale_err_once {
                self.stale_err_once = false;
                return Err(());
            }
            if self.stale_idx < self.stale_count {
                let (data, len) = self.stale_queue[self.stale_idx];
                self.stale_idx += 1;
                buf[..len].copy_from_slice(&data[..len]);
                Ok(len)
            } else {
                Ok(0)
            }
        }

        fn restart_rx(&mut self) {
            self.restarts += 1;
        }

        async fn read_until_deadline(
            &mut self,
            buf: &mut [u8],
            deadline_us: u64,
        ) -> Option<Result<usize, Self::Error>> {
            self.reads_attempted += 1;
            if self.now_us >= deadline_us {
                return None;
            }
            if self.event_idx >= self.event_count {
                self.now_us = deadline_us;
                return None;
            }
            let ev = self.events[self.event_idx];
            self.event_idx += 1;
            match ev {
                MockRxEvent::Chunk { at_us, data, len } => {
                    self.now_us = at_us;
                    buf[..len].copy_from_slice(&data[..len]);
                    Some(Ok(len))
                }
                MockRxEvent::Error { at_us } => {
                    self.now_us = at_us;
                    Some(Err(()))
                }
                MockRxEvent::Timeout => {
                    self.now_us = deadline_us;
                    None
                }
            }
        }
    }

    // spec: dxl-bus / Clean-room `#![no_std]` DYNAMIXEL Protocol 2.0 codec (`crates/bbdxl`)
    #[test]
    fn sync_read_window_drains_stale_replies_enforces_deadline_on_ready_read_or_error_and_collects_13_timely()
     {
        let ids: [u8; 13] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13];
        let mut parser = DxlStatusParser::new();

        // 1. Queued stale ID 13 from prior cycle is discarded during echo-blanked drain;
        //    only IDs 1..=12 reply in current cycle -> ID 13 MUST be absent with TIMEOUT bit!
        let mut mock1 = MockDxlRx::new(10_000);
        let (stale_13, s13_len) = encode_xl430_status_frame(13, 0, 0, 2048);
        mock1.stale_err_once = true;
        mock1.push_stale(&stale_13[..s13_len]);
        for id in 1..=12u8 {
            let (f, l) = encode_xl430_status_frame(id, 0, 0, 2048);
            mock1.push_event(MockRxEvent::Chunk {
                at_us: 10_000 + u64::from(id) * 100,
                data: f,
                len: l,
            });
        }
        mock1.push_event(MockRxEvent::Timeout);
        drain_stale_rx(&mut mock1, &mut parser, 16);
        assert_eq!(mock1.restarts, 1);
        let r1 = block_on_ready(collect_xl430_sync_read(
            &mut mock1,
            &mut parser,
            &ids,
            13_000,
        ));
        assert_eq!(r1.seen_mask, 0x0FFF);
        assert_eq!(r1.fault[12] & DXL_FAULT_TIMEOUT_BIT, DXL_FAULT_TIMEOUT_BIT);
        for &f in &r1.fault[..12] {
            assert_eq!(f, 0);
        }

        // 2. Expiry coinciding with a ready read (`at_us == deadline_us`): late reply MUST be
        //    rejected by the absolute deadline check before accepting bytes.
        let mut mock2 = MockDxlRx::new(20_000);
        let (f1, l1) = encode_xl430_status_frame(1, 0, 0, 2048);
        mock2.push_event(MockRxEvent::Chunk {
            at_us: 23_000, // arrives at exact deadline
            data: f1,
            len: l1,
        });
        drain_stale_rx(&mut mock2, &mut parser, 16);
        let r2 = block_on_ready(collect_xl430_sync_read(
            &mut mock2,
            &mut parser,
            &ids,
            23_000,
        ));
        assert_eq!(r2.seen_mask, 0);
        assert_eq!(r2.fault[0] & DXL_FAULT_TIMEOUT_BIT, DXL_FAULT_TIMEOUT_BIT);

        // 3. Expiry coinciding with a ready UART error (`at_us == deadline_us`) MUST break
        //    without looping or retrying past the deadline.
        let mut mock3 = MockDxlRx::new(30_000);
        mock3.push_event(MockRxEvent::Error { at_us: 33_000 });
        mock3.push_event(MockRxEvent::Chunk {
            at_us: 33_100,
            data: f1,
            len: l1,
        });
        drain_stale_rx(&mut mock3, &mut parser, 16);
        let r3 = block_on_ready(collect_xl430_sync_read(
            &mut mock3,
            &mut parser,
            &ids,
            33_000,
        ));
        assert_eq!(r3.seen_mask, 0);
        assert_eq!(mock3.reads_attempted, 1);
        assert_eq!(mock3.restarts, 1);

        // 4. All 13 timely replies before deadline (including mid-window error recovery) succeed
        //    with seen_mask == 0x1FFF, zero timeout faults, and exact decoded positions/velocities.
        let mut mock4 = MockDxlRx::new(40_000);
        mock4.push_event(MockRxEvent::Error { at_us: 40_050 });
        for id in 1..=13u8 {
            let (f, l) = encode_xl430_status_frame(id, 0, i32::from(id), 2048 + i32::from(id) * 10);
            mock4.push_event(MockRxEvent::Chunk {
                at_us: 40_050 + u64::from(id) * 100,
                data: f,
                len: l,
            });
        }
        drain_stale_rx(&mut mock4, &mut parser, 16);
        let r4 = block_on_ready(collect_xl430_sync_read(
            &mut mock4,
            &mut parser,
            &ids,
            43_000,
        ));
        assert_eq!(r4.seen_mask, 0x1FFF);
        assert_eq!(mock4.restarts, 1);
        for i in 0..13 {
            assert_eq!(r4.fault[i], 0);
            let expected_pos = xl430_ticks_to_rad(2048 + ((i as i32) + 1) * 10).unwrap();
            let expected_vel = xl430_raw_vel_to_rad_s((i as i32) + 1).unwrap();
            assert!((r4.pos_rad[i] - expected_pos).abs() < 1e-6);
            assert!((r4.vel_rad_s[i] - expected_vel).abs() < 1e-6);
        }
    }

    fn encode_xl430_telem_status_frame(
        id: u8,
        error: u8,
        vel_raw: i32,
        pos_ticks: i32,
        traj_bytes: [u8; 8],
        vbus_raw: u16,
        temp_raw: u8,
    ) -> ([u8; 40], usize) {
        let mut params = [0u8; 20];
        params[0] = error;
        params[1..5].copy_from_slice(&vel_raw.to_le_bytes());
        params[5..9].copy_from_slice(&pos_ticks.to_le_bytes());
        params[9..17].copy_from_slice(&traj_bytes);
        params[17..19].copy_from_slice(&vbus_raw.to_le_bytes());
        params[19] = temp_raw;
        let mut out = [0u8; 40];
        let len = encode_instruction_packet(id, DXL_INST_STATUS, &params, &mut out).unwrap();
        (out, len)
    }

    // spec: dxl-bus / `XL430-W250-T` voltage and temperature `Sync Read` decoding (`crates/bbdxl`)
    #[test]
    fn sync_read_19b_telemetry_matches_bitwise_crc16_oracle_and_decodes_voltage_temp_bounds() {
        let ids: [u8; 13] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13];
        let mut wire = [0u8; 64];
        let n = encode_sync_read_present_telemetry(&ids, &mut wire).unwrap();
        // Header (4) + ID=0xFE (1) + LEN=20 (2) + INST=0x82 (1) + ADDR=128 (2) + DATA_LEN=19 (2) + 13 IDs + CRC (2) = 27 B.
        assert_eq!(n, 27);
        let expected_body: [u8; 25] = [
            0xFF, 0xFF, 0xFD, 0x00, 0xFE, 0x14, 0x00, 0x82, 0x80, 0x00, 0x13, 0x00, 1, 2, 3, 4, 5,
            6, 7, 8, 9, 10, 11, 12, 13,
        ];
        assert_eq!(&wire[..25], &expected_body);
        let expected_crc = bitwise_crc16_oracle(&expected_body);
        assert_eq!(u16::from_le_bytes([wire[25], wire[26]]), expected_crc);

        // Literal-oracle voltage (`0.1 V/LSB -> mV`) and temperature (`1 C/LSB -> i8`) bounds.
        assert_eq!(xl430_raw_voltage_to_mv(0), Ok(0));
        assert_eq!(xl430_raw_voltage_to_mv(102), Ok(10_200));
        assert_eq!(xl430_raw_voltage_to_mv(111), Ok(11_100));
        assert_eq!(xl430_raw_voltage_to_mv(655), Ok(65_500));
        assert_eq!(xl430_raw_voltage_to_mv(656), Err(DxlError::OutOfRange));
        assert_eq!(xl430_raw_voltage_to_mv(u16::MAX), Err(DxlError::OutOfRange));

        assert_eq!(xl430_raw_temp_to_c(0), Ok(0));
        assert_eq!(xl430_raw_temp_to_c(25), Ok(25));
        assert_eq!(xl430_raw_temp_to_c(80), Ok(80));
        assert_eq!(xl430_raw_temp_to_c(127), Ok(127));
        assert_eq!(xl430_raw_temp_to_c(128), Err(DxlError::OutOfRange));
        assert_eq!(xl430_raw_temp_to_c(u8::MAX), Err(DxlError::OutOfRange));

        // 19 B Status packet containing byte-stuffed `0xFF 0xFF 0xFD` inside ignored trajectory bytes.
        let (frame_bytes, frame_len) = encode_xl430_telem_status_frame(
            5,
            0x00,
            -100,
            3072,
            [0xFF, 0xFF, 0xFD, 0x11, 0x22, 0x33, 0x44, 0x55],
            111,
            42,
        );
        let mut parser = DxlStatusParser::new();
        let mut decoded = None;
        parser.push_bytes(&frame_bytes[..frame_len], |res| {
            decoded = Some(res.unwrap());
        });
        let frame = decoded.unwrap();
        assert_eq!(frame.parse_xl430_telemetry_raw(), Ok((-100, 3072, 111, 42)));
        let (vel, pos, vbus_mv, temp_c) = frame.parse_xl430_telemetry_si().unwrap();
        assert!((vel - (-100.0 * 0.229 * core::f64::consts::TAU / 60.0) as f32).abs() < 1e-5);
        assert!((pos - core::f32::consts::FRAC_PI_2).abs() < 1e-5);
        assert_eq!(vbus_mv, 11_100);
        assert_eq!(temp_c, 42);

        // Wrong length (8 B instead of 19 B) and out-of-range voltage/temp fail closed.
        let (short_bytes, short_len) = encode_xl430_status_frame(5, 0, 0, 2048);
        let mut short_frame = None;
        parser.push_bytes(&short_bytes[..short_len], |res| {
            short_frame = Some(res.unwrap());
        });
        assert_eq!(
            short_frame.unwrap().parse_xl430_telemetry_raw(),
            Err(DxlError::UnexpectedParamLen {
                expected: 19,
                actual: 8,
            })
        );

        let (bad_v, bad_v_len) = encode_xl430_telem_status_frame(5, 0, 0, 2048, [0; 8], 656, 25);
        let mut bad_v_frame = None;
        parser.push_bytes(&bad_v[..bad_v_len], |res| {
            bad_v_frame = Some(res.unwrap());
        });
        assert_eq!(
            bad_v_frame.unwrap().parse_xl430_telemetry_raw(),
            Err(DxlError::OutOfRange)
        );

        let (bad_t, bad_t_len) = encode_xl430_telem_status_frame(5, 0, 0, 2048, [0; 8], 111, 128);
        let mut bad_t_frame = None;
        parser.push_bytes(&bad_t[..bad_t_len], |res| {
            bad_t_frame = Some(res.unwrap());
        });
        assert_eq!(
            bad_t_frame.unwrap().parse_xl430_telemetry_raw(),
            Err(DxlError::OutOfRange)
        );

        // Inclusive upper bounds (`vbus_raw = 655`, `temp_raw = 127`) succeed, while out-of-range
        // `vel_raw` (`1024`) and `pos_ticks` (`4096`) each fail closed independently.
        let (max_ok, max_ok_len) =
            encode_xl430_telem_status_frame(5, 0, 1023, 4095, [0; 8], 655, 127);
        let mut max_ok_frame = None;
        parser.push_bytes(&max_ok[..max_ok_len], |res| {
            max_ok_frame = Some(res.unwrap());
        });
        assert_eq!(
            max_ok_frame.unwrap().parse_xl430_telemetry_raw(),
            Ok((1023, 4095, 655, 127))
        );

        for (vel, pos) in [(1024, 2048), (-1024, 2048), (0, 4096), (0, -1)] {
            let (bad_k, bad_k_len) =
                encode_xl430_telem_status_frame(5, 0, vel, pos, [0; 8], 111, 30);
            let mut bad_k_frame = None;
            parser.push_bytes(&bad_k[..bad_k_len], |res| {
                bad_k_frame = Some(res.unwrap());
            });
            assert_eq!(
                bad_k_frame.unwrap().parse_xl430_telemetry_raw(),
                Err(DxlError::OutOfRange)
            );
        }
    }

    struct MockTelemRx {
        now_us: u64,
        events: [([u8; 40], usize, u64); 16],
        event_count: usize,
        event_idx: usize,
    }

    impl MockTelemRx {
        fn new(now_us: u64) -> Self {
            Self {
                now_us,
                events: [([0u8; 40], 0, 0); 16],
                event_count: 0,
                event_idx: 0,
            }
        }

        fn push(&mut self, data: [u8; 40], len: usize, at_us: u64) {
            self.events[self.event_count] = (data, len, at_us);
            self.event_count += 1;
        }
    }

    impl DxlRxSource for MockTelemRx {
        type Error = ();

        fn now_us(&self) -> u64 {
            self.now_us
        }

        fn try_drain_rx(&mut self, _buf: &mut [u8]) -> Result<usize, Self::Error> {
            Ok(0)
        }

        fn restart_rx(&mut self) {}

        async fn read_until_deadline(
            &mut self,
            buf: &mut [u8],
            deadline_us: u64,
        ) -> Option<Result<usize, Self::Error>> {
            if self.now_us >= deadline_us || self.event_idx >= self.event_count {
                self.now_us = deadline_us;
                return None;
            }
            let (data, len, at_us) = self.events[self.event_idx];
            self.event_idx += 1;
            self.now_us = at_us;
            buf[..len].copy_from_slice(&data[..len]);
            Some(Ok(len))
        }
    }

    // spec: dxl-bus / `XL430-W250-T` voltage and temperature `Sync Read` decoding (`crates/bbdxl`)
    #[test]
    fn collect_xl430_telemetry_aggregates_min_seen_vbus_and_marks_missing_or_invalid_servos() {
        let ids: [u8; 13] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13];
        let mut parser = DxlStatusParser::new();

        // 1. All 13 healthy with one servo sagging to 10.1 V (10_100 mV) while others are 11.2+ V.
        let mut rx_sag = MockTelemRx::new(1_000);
        for id in 1..=13u8 {
            let v_raw = if id == 7 {
                101
            } else {
                112 + u16::from(id) % 3
            };
            let (f, l) =
                encode_xl430_telem_status_frame(id, 0, i32::from(id), 2048, [0; 8], v_raw, 30 + id);
            rx_sag.push(f, l, 1_000 + u64::from(id) * 100);
        }
        let res_sag = block_on_ready(collect_xl430_telemetry_sync_read(
            &mut rx_sag,
            &mut parser,
            &ids,
            5_000,
        ));
        assert_eq!(res_sag.seen_mask, 0x1FFF);
        assert_eq!(res_sag.min_seen_vbus_mv(), 10_100);
        assert_eq!(res_sag.vbus_mv[6], 10_100);
        assert_eq!(res_sag.temp_c[6], 37);
        assert_eq!(res_sag.fault, [0; 13]);

        // 2. Partial timeout (ID 13 silent) + invalid out-of-range voltage on ID 12 (raw 656):
        //    only IDs 1..=11 count as seen (`min = 11_300 mV`); IDs 12 and 13 carry TIMEOUT bit.
        let mut rx_partial = MockTelemRx::new(10_000);
        for id in 1..=11u8 {
            let (f, l) = encode_xl430_telem_status_frame(
                id,
                0,
                0,
                2048,
                [0; 8],
                113 + u16::from(id) % 2,
                35,
            );
            rx_partial.push(f, l, 10_000 + u64::from(id) * 100);
        }
        let (bad12, bad12_len) =
            encode_xl430_telem_status_frame(12, 0x00, 0, 2048, [0; 8], 656, 35);
        rx_partial.push(bad12, bad12_len, 11_200);
        let res_partial = block_on_ready(collect_xl430_telemetry_sync_read(
            &mut rx_partial,
            &mut parser,
            &ids,
            15_000,
        ));
        assert_eq!(res_partial.seen_mask, 0x07FF);
        assert_eq!(res_partial.min_seen_vbus_mv(), 11_300);
        assert_eq!(
            res_partial.fault[11] & DXL_FAULT_TIMEOUT_BIT,
            DXL_FAULT_TIMEOUT_BIT
        );
        assert_eq!(
            res_partial.fault[12] & DXL_FAULT_TIMEOUT_BIT,
            DXL_FAULT_TIMEOUT_BIT
        );
        for &f in &res_partial.fault[..11] {
            assert_eq!(f, 0);
        }

        // 3. All silent -> seen_mask == 0, min_seen_vbus_mv() == 0, all 13 carry TIMEOUT bit.
        let mut rx_empty = MockTelemRx::new(20_000);
        let res_empty = block_on_ready(collect_xl430_telemetry_sync_read(
            &mut rx_empty,
            &mut parser,
            &ids,
            25_000,
        ));
        assert_eq!(res_empty.seen_mask, 0);
        assert_eq!(res_empty.min_seen_vbus_mv(), 0);
        for &f in &res_empty.fault {
            assert_eq!(f & DXL_FAULT_TIMEOUT_BIT, DXL_FAULT_TIMEOUT_BIT);
        }
    }
}
