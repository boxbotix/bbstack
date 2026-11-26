// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]` `32`-byte-aligned Castagnoli `CRC-32C` (`crc::CRC_32_ISCSI`) A/B dual-sector
//! append-log parameter store over [`embedded_storage::nor_flash::NorFlash`].
//!
//! Designed for `STM32H743` internal Bank 2 NOR Flash (`WRITE_SIZE = 32` bytes ECC flashword,
//! `ERASE_SIZE = 128 KB` sector):
//! - Each `v2` record occupies [`PARAM_RECORD_SIZE`] (`256` bytes = `8 × 32`-byte flashwords),
//!   while legacy `v1` records (`64` bytes = `2 × 32`-byte flashwords) up-migrate losslessly in place.
//! - Appends target only erased (`0xFF`) slots so no programmed STM32H7 ECC flashword is ever
//!   written twice before an erase.
//! - [`ParamStore::load_or_init`] performs **zero** Flash writes or erases when a valid record is
//!   already present, avoiding boot-time Flash wear across watchdog/reset cycles.
//! - Corrupt or mid-write torn trailing slots fall back deterministically to the highest-generation
//!   valid record across `Sector A` and `Sector B`.

use crate::actuator::ArmLatchState;
use crate::imu::BoardRotation;
use crate::mixer::{DOMAIN_GAINS_BYTES, DomainGains};
use crc::{CRC_32_ISCSI, Crc};
use embedded_storage::nor_flash::{ErrorType as NorFlashErrorType, NorFlash, ReadNorFlash};

/// STM32H7 ECC flashword alignment boundary (`32` bytes = `256` bits).
pub const FLASHWORD_BYTES: usize = 32;

/// Legacy `BBPM` `v1` record size (`64` bytes = `2 × 32`-byte flashwords).
pub const PARAM_V1_RECORD_SIZE: usize = 64;

/// Legacy `BBPM` `v1` payload length (`48` bytes).
pub const PARAM_V1_PAYLOAD_BYTES: usize = 48;

/// Current `BBPM` `v2` record size (`256` bytes = `8 × 32`-byte flashwords).
pub const PARAM_RECORD_SIZE: usize = 256;

/// Four-byte little-endian magic (`"BBPM"` = `bbstack` parameter record).
pub const PARAM_MAGIC: [u8; 4] = *b"BBPM";

/// Parameter record wire-schema version (`2`).
pub const PARAM_SCHEMA_VERSION: u16 = 2;

const PAYLOAD_OFFSET: usize = 12;
const PAYLOAD_BYTES: usize = 240;
const CRC_OFFSET: usize = PAYLOAD_OFFSET + PAYLOAD_BYTES;
const V1_CRC_OFFSET: usize = PAYLOAD_OFFSET + PARAM_V1_PAYLOAD_BYTES;
const RECORD_FLASHWORDS: usize = PARAM_RECORD_SIZE / FLASHWORD_BYTES;
const V2_GAINS_END: usize = PARAM_V1_PAYLOAD_BYTES + DOMAIN_GAINS_BYTES;
const MAX_FUTURE_PAYLOAD_BYTES: usize = 1008;
const MAX_FUTURE_RECORD_SIZE: usize = 1024;
const _: () = assert!(MAX_FUTURE_RECORD_SIZE == PAYLOAD_OFFSET + MAX_FUTURE_PAYLOAD_BYTES + 4);

const CRC32C: Crc<u32> = Crc::<u32>::new(&CRC_32_ISCSI);

/// Hardware RC receiver physical topology on `ARK FPV` `RC` (`USART6`, `420,000` baud uninverted).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum RcReceiverMode {
    /// Passively alternates `250 ms` listen windows across 1-wire `GHST` (`PC6` Pin 3) and 2-wire
    /// `CRSF` (`PC6`/`PC7` Pins 2–3), locking onto whichever physical bus delivers a valid CRC-8
    /// uplink frame and re-scanning only after `> 1_000 ms` of silence (`0x00` default, binary-compatible
    /// with existing `BBPM` v1 Flash records).
    #[default]
    Auto,
    /// Dedicated 1-wire half-duplex `GHST` on Pin 3 (`PC6` `USART6_TX`, Orqa / ImmersionRC Ghost Atto).
    GhstHalfDuplexPc6,
    /// Dedicated 2-wire full-duplex `CRSF` on Pin 3 (`PC6` `USART6_TX`) + Pin 2 (`PC7` `USART6_RX`).
    CrsfFullDuplexPc6Pc7,
    /// Single-wire half-duplex `GHST` remapped onto Pin 2 (`PC7` `USART6_RX` via `USART_CR2.SWAP`).
    GhstHalfDuplexPc7,
}

impl RcReceiverMode {
    /// Wire byte representation in [`ParamBlock`] payload byte `40` (`0..=3`).
    #[inline]
    #[must_use]
    pub const fn to_raw(self) -> u8 {
        match self {
            Self::Auto => 0,
            Self::GhstHalfDuplexPc6 => 1,
            Self::CrsfFullDuplexPc6Pc7 => 2,
            Self::GhstHalfDuplexPc7 => 3,
        }
    }

    /// Decodes [`RcReceiverMode`] from [`ParamBlock`] payload byte `40`.
    #[inline]
    #[must_use]
    pub const fn from_raw(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Auto),
            1 => Some(Self::GhstHalfDuplexPc6),
            2 => Some(Self::CrsfFullDuplexPc6Pc7),
            3 => Some(Self::GhstHalfDuplexPc7),
            _ => None,
        }
    }
}

/// Provisioning-only RC link policy governing armed RC-loss behavior and network arming.
///
/// Stored at [`ParamBlock`] payload byte `41` (`0x00` = [`RcPolicy::Required`] default, binary-compatible
/// with existing `BBPM` v1 records) with zero write path over the companion trunk.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum RcPolicy {
    /// RC link is required while armed: RC loss drops authority to `McuFailsafe`, and network
    /// arming is rejected (`0x00` default).
    #[default]
    Required,
    /// RC link is optional: a healthy companion retains authority across RC loss, and network
    /// arming is permitted when all safety preconditions hold (`0x01`). Any fresh RC frame with
    /// `arm_switch_active == false` still hard-disarms immediately.
    Optional,
}

impl RcPolicy {
    /// Wire byte representation in [`ParamBlock`] payload byte `41` (`0..=1`).
    #[inline]
    #[must_use]
    pub const fn to_raw(self) -> u8 {
        match self {
            Self::Required => 0,
            Self::Optional => 1,
        }
    }

    /// Decodes [`RcPolicy`] from [`ParamBlock`] payload byte `41`.
    #[inline]
    #[must_use]
    pub const fn from_raw(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Required),
            1 => Some(Self::Optional),
            _ => None,
        }
    }
}

/// Non-volatile flight-controller calibration, policy, and domain controller parameters (`240`-byte `v2` payload).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParamBlock {
    /// Body-FRD gyroscope static zero-rate bias `[bx, by, bz]` in `rad/s`.
    pub gyro_bias_rad_s: [f32; 3],
    /// Body-FRD accelerometer static offset `[ax, ay, az]` in `m/s^2`.
    pub accel_bias_m_s2: [f32; 3],
    /// Body-FRD accelerometer diagonal scale-factor trim `[sx, sy, sz]` (nominal `[1.0, 1.0, 1.0]`).
    pub accel_scale: [f32; 3],
    /// IMU chip-to-body mounting rotation (`Roll180Yaw270` = PX4 `-R 14` default on `ARK FPV`).
    pub imu_rotation: BoardRotation,
    /// Configured actuator PWM update frequency in `Hz` (`400` default).
    pub actuator_pwm_hz: u16,
    /// Configured vehicle airframe / domain ID (`0` = Quad, `1` = Rover, `2` = USV Boat).
    pub vehicle_domain: u8,
    /// Configured `USART6` RC receiver topology (`Auto` = `0` default, backwards-compatible with v1).
    pub rc_receiver_mode: RcReceiverMode,
    /// Provisioning-only RC link policy (`Required` = `0` default, backwards-compatible with v1).
    pub rc_policy: RcPolicy,
    /// Multi-domain outer-loop and allocation gains (`80` bytes in `BBPM` `v2`, seeded from `mixer` defaults on `v1` upgrade).
    pub gains: DomainGains,
}

impl Default for ParamBlock {
    fn default() -> Self {
        Self::ark_fpv_default()
    }
}

impl ParamBlock {
    /// Clean factory defaults (`0.0` biases, `1.0` accel scale, `Roll180Yaw270`, `400 Hz`, `Auto` RC, seed gains).
    #[must_use]
    pub const fn ark_fpv_default() -> Self {
        Self {
            gyro_bias_rad_s: [0.0; 3],
            accel_bias_m_s2: [0.0; 3],
            accel_scale: [1.0; 3],
            imu_rotation: BoardRotation::Roll180Yaw270,
            actuator_pwm_hz: 400,
            vehicle_domain: 0,
            rc_receiver_mode: RcReceiverMode::Auto,
            rc_policy: RcPolicy::Required,
            gains: DomainGains::SEED_DEFAULTS,
        }
    }

    /// Returns `true` when every calibration and gain field is finite and within valid bounds.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.gyro_bias_rad_s.iter().all(|v| v.is_finite())
            && self.accel_bias_m_s2.iter().all(|v| v.is_finite())
            && self.accel_scale.iter().all(|v| v.is_finite() && *v > 0.0)
            && self.actuator_pwm_hz >= 50
            && self.vehicle_domain <= 2
            && self.gains.is_valid()
    }

    /// Bitwise payload equality so `NaN` or `-0.0` edge cases never cause infinite write loops.
    #[must_use]
    pub fn payload_eq(&self, other: &Self) -> bool {
        self.encode_payload() == other.encode_payload()
    }

    fn encode_v1_prefix(&self) -> [u8; PARAM_V1_PAYLOAD_BYTES] {
        let mut buf = [0u8; PARAM_V1_PAYLOAD_BYTES];
        let mut pos = 0;

        for &v in &self.gyro_bias_rad_s {
            buf[pos..pos + 4].copy_from_slice(&v.to_le_bytes());
            pos += 4;
        }
        for &v in &self.accel_bias_m_s2 {
            buf[pos..pos + 4].copy_from_slice(&v.to_le_bytes());
            pos += 4;
        }
        for &v in &self.accel_scale {
            buf[pos..pos + 4].copy_from_slice(&v.to_le_bytes());
            pos += 4;
        }
        buf[pos] = match self.imu_rotation {
            BoardRotation::Identity => 0,
            BoardRotation::Roll180Yaw270 => 1,
        };
        buf[pos + 1] = self.vehicle_domain;
        buf[pos + 2..pos + 4].copy_from_slice(&self.actuator_pwm_hz.to_le_bytes());
        buf[pos + 4] = self.rc_receiver_mode.to_raw();
        buf[pos + 5] = self.rc_policy.to_raw();
        // Bytes `42..48` stay deterministic `0x00` reserved padding.
        buf
    }

    fn encode_payload(&self) -> [u8; PAYLOAD_BYTES] {
        let mut buf = [0u8; PAYLOAD_BYTES];
        buf[0..PARAM_V1_PAYLOAD_BYTES].copy_from_slice(&self.encode_v1_prefix());
        buf[PARAM_V1_PAYLOAD_BYTES..V2_GAINS_END].copy_from_slice(&self.gains.encode_le());
        // Remaining `112` bytes (`buf[128..240]`) stay deterministic `0x00` reserved padding.
        buf
    }

    fn decode_v1_payload(buf: &[u8; PARAM_V1_PAYLOAD_BYTES]) -> Option<Self> {
        let read_f32 = |offset: usize| -> f32 {
            f32::from_le_bytes([
                buf[offset],
                buf[offset + 1],
                buf[offset + 2],
                buf[offset + 3],
            ])
        };

        let gyro_bias_rad_s = [read_f32(0), read_f32(4), read_f32(8)];
        let accel_bias_m_s2 = [read_f32(12), read_f32(16), read_f32(20)];
        let accel_scale = [read_f32(24), read_f32(28), read_f32(32)];
        let imu_rotation = match buf[36] {
            0 => BoardRotation::Identity,
            1 => BoardRotation::Roll180Yaw270,
            _ => return None,
        };
        let vehicle_domain = buf[37];
        let actuator_pwm_hz = u16::from_le_bytes([buf[38], buf[39]]);
        let rc_receiver_mode = RcReceiverMode::from_raw(buf[40])?;
        let rc_policy = RcPolicy::from_raw(buf[41])?;

        // Reserved v1 tail bytes (`buf[42..48]`) must remain zeroed.
        if buf[42..PARAM_V1_PAYLOAD_BYTES].iter().any(|&b| b != 0) {
            return None;
        }

        let block = Self {
            gyro_bias_rad_s,
            accel_bias_m_s2,
            accel_scale,
            imu_rotation,
            actuator_pwm_hz,
            vehicle_domain,
            rc_receiver_mode,
            rc_policy,
            gains: DomainGains::SEED_DEFAULTS,
        };
        block.is_valid().then_some(block)
    }

    fn decode_payload(buf: &[u8; PAYLOAD_BYTES]) -> Option<Self> {
        let mut v1_prefix = [0u8; PARAM_V1_PAYLOAD_BYTES];
        v1_prefix.copy_from_slice(&buf[0..PARAM_V1_PAYLOAD_BYTES]);
        let mut block = Self::decode_v1_payload(&v1_prefix)?;

        let mut gains_bytes = [0u8; DOMAIN_GAINS_BYTES];
        gains_bytes.copy_from_slice(&buf[PARAM_V1_PAYLOAD_BYTES..V2_GAINS_END]);
        block.gains = DomainGains::decode_le(&gains_bytes)?;

        // Reserved v2 tail bytes (`buf[128..240]`, `112` bytes) must remain zeroed.
        if buf[V2_GAINS_END..PAYLOAD_BYTES].iter().any(|&b| b != 0) {
            return None;
        }

        block.is_valid().then_some(block)
    }
}

/// Encodes a legacy `64`-byte `BBPM` `v1` `CRC-32C`-guarded parameter slot (`48`-byte payload).
#[must_use]
pub fn encode_v1_record(generation: u32, params: &ParamBlock) -> [u8; PARAM_V1_RECORD_SIZE] {
    let mut rec = [0u8; PARAM_V1_RECORD_SIZE];
    rec[0..4].copy_from_slice(&PARAM_MAGIC);
    rec[4..6].copy_from_slice(&1u16.to_le_bytes());
    rec[6..8].copy_from_slice(&(PARAM_V1_PAYLOAD_BYTES as u16).to_le_bytes());
    rec[8..12].copy_from_slice(&generation.to_le_bytes());
    let payload = params.encode_v1_prefix();
    rec[PAYLOAD_OFFSET..V1_CRC_OFFSET].copy_from_slice(&payload);
    let crc = CRC32C.checksum(&rec[0..V1_CRC_OFFSET]);
    rec[V1_CRC_OFFSET..PARAM_V1_RECORD_SIZE].copy_from_slice(&crc.to_le_bytes());
    rec
}

/// Decodes and up-migrates a `64`-byte `BBPM` `v1` parameter slot onto [`ParamBlock`] (`v2` defaults for gains).
pub fn decode_v1_record(
    rec: &[u8; PARAM_V1_RECORD_SIZE],
) -> Result<(u32, ParamBlock), ParamRecordError> {
    if rec.iter().all(|&b| b == 0xFF) {
        return Err(ParamRecordError::ErasedSlot);
    }
    if rec[0..4] != PARAM_MAGIC {
        return Err(ParamRecordError::BadMagic);
    }
    let version = u16::from_le_bytes([rec[4], rec[5]]);
    if version != 1 {
        return Err(ParamRecordError::UnsupportedVersion(version));
    }
    let len = u16::from_le_bytes([rec[6], rec[7]]) as usize;
    if len != PARAM_V1_PAYLOAD_BYTES {
        return Err(ParamRecordError::BadLength(len as u16));
    }
    let expected_crc = CRC32C.checksum(&rec[0..V1_CRC_OFFSET]);
    let actual_crc = u32::from_le_bytes([rec[60], rec[61], rec[62], rec[63]]);
    if actual_crc != expected_crc {
        return Err(ParamRecordError::CrcMismatch {
            expected: expected_crc,
            actual: actual_crc,
        });
    }
    let generation = u32::from_le_bytes([rec[8], rec[9], rec[10], rec[11]]);
    if generation == 0 || generation == u32::MAX {
        return Err(ParamRecordError::InvalidGeneration(generation));
    }
    let mut payload = [0u8; PARAM_V1_PAYLOAD_BYTES];
    payload.copy_from_slice(&rec[PAYLOAD_OFFSET..V1_CRC_OFFSET]);
    let params = ParamBlock::decode_v1_payload(&payload).ok_or(ParamRecordError::InvalidPayload)?;
    Ok((generation, params))
}

/// Encodes a `256`-byte `BBPM` `v2` `CRC-32C`-guarded parameter slot.
#[must_use]
pub fn encode_record(generation: u32, params: &ParamBlock) -> [u8; PARAM_RECORD_SIZE] {
    let mut rec = [0u8; PARAM_RECORD_SIZE];
    rec[0..4].copy_from_slice(&PARAM_MAGIC);
    rec[4..6].copy_from_slice(&PARAM_SCHEMA_VERSION.to_le_bytes());
    rec[6..8].copy_from_slice(&(PAYLOAD_BYTES as u16).to_le_bytes());
    rec[8..12].copy_from_slice(&generation.to_le_bytes());
    let payload = params.encode_payload();
    rec[PAYLOAD_OFFSET..CRC_OFFSET].copy_from_slice(&payload);
    let crc = CRC32C.checksum(&rec[0..CRC_OFFSET]);
    rec[CRC_OFFSET..PARAM_RECORD_SIZE].copy_from_slice(&crc.to_le_bytes());
    rec
}

/// Decodes and validates a `256`-byte `BBPM` `v2` parameter slot, returning `(generation, ParamBlock)`.
pub fn decode_record(rec: &[u8; PARAM_RECORD_SIZE]) -> Result<(u32, ParamBlock), ParamRecordError> {
    if rec.iter().all(|&b| b == 0xFF) {
        return Err(ParamRecordError::ErasedSlot);
    }
    if rec[0..4] != PARAM_MAGIC {
        return Err(ParamRecordError::BadMagic);
    }
    let version = u16::from_le_bytes([rec[4], rec[5]]);
    if version != PARAM_SCHEMA_VERSION {
        return Err(ParamRecordError::UnsupportedVersion(version));
    }
    let len = u16::from_le_bytes([rec[6], rec[7]]) as usize;
    if len != PAYLOAD_BYTES {
        return Err(ParamRecordError::BadLength(len as u16));
    }
    let expected_crc = CRC32C.checksum(&rec[0..CRC_OFFSET]);
    let actual_crc = u32::from_le_bytes([
        rec[CRC_OFFSET],
        rec[CRC_OFFSET + 1],
        rec[CRC_OFFSET + 2],
        rec[CRC_OFFSET + 3],
    ]);
    if actual_crc != expected_crc {
        return Err(ParamRecordError::CrcMismatch {
            expected: expected_crc,
            actual: actual_crc,
        });
    }
    let generation = u32::from_le_bytes([rec[8], rec[9], rec[10], rec[11]]);
    if generation == 0 || generation == u32::MAX {
        return Err(ParamRecordError::InvalidGeneration(generation));
    }
    let mut payload = [0u8; PAYLOAD_BYTES];
    payload.copy_from_slice(&rec[PAYLOAD_OFFSET..CRC_OFFSET]);
    let params = ParamBlock::decode_payload(&payload).ok_or(ParamRecordError::InvalidPayload)?;
    Ok((generation, params))
}

/// Single-slot validation error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamRecordError {
    ErasedSlot,
    BadMagic,
    UnsupportedVersion(u16),
    BadLength(u16),
    CrcMismatch { expected: u32, actual: u32 },
    InvalidGeneration(u32),
    InvalidPayload,
}

/// Store-level NOR-flash parameter error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamStoreError<E> {
    /// Underlying NOR-flash geometry violates alignment or minimum two-sector constraints.
    InvalidGeometry,
    /// Caller attempted to persist a non-finite or out-of-bounds [`ParamBlock`].
    InvalidParamBlock,
    /// Caller attempted [`ParamStore::save`] or [`ParamStore::save_if_changed`] before a successful
    /// [`ParamStore::load_or_init`] or [`ParamStore::format_with_defaults`].
    NotMounted,
    /// Caller attempted a parameter write or sector erase while hardware `nARMED` or the arm-preload
    /// latch was not disarmed.
    BusyArmed,
    /// Flash contains a `CRC-32C`-valid record stamped with `version > PARAM_SCHEMA_VERSION`;
    /// writes and formats are refused so downgraded firmware never wipes newer calibration.
    UnsupportedNewerVersion { version: u16, generation: u32 },
    /// Non-blank flash contained corrupt/torn bytes in every slot with no valid fallback generation.
    CorruptNoFallback,
    /// Written `256`-byte record failed immediate readback `CRC-32C` verification.
    ReadbackVerifyFailed,
    /// Generation counter reached `u32::MAX - 1`.
    GenerationOverflow,
    /// Underlying `embedded_storage::nor_flash::NorFlash` driver error.
    Flash(E),
}

/// Rejects non-volatile parameter saves or erases with [`ParamStoreError::BusyArmed`] whenever
/// hardware `nARMED` is asserted (`armed == true`) or [`ArmLatchState`] is not [`ArmLatchState::Disarmed`].
pub const fn ensure_disarmed_for_param_save<E>(
    armed: bool,
    latch_state: ArmLatchState,
) -> Result<(), ParamStoreError<E>> {
    if armed || !matches!(latch_state, ArmLatchState::Disarmed) {
        Err(ParamStoreError::BusyArmed)
    } else {
        Ok(())
    }
}

/// Dual-bank Flash status register busy bit (`BSY`, `bit 0`).
pub const BANK_ERASE_SR_BSY: u32 = 0x0000_0001;
/// Dual-bank Flash status register write-buffer-not-empty bit (`WBNE`, `bit 1`).
pub const BANK_ERASE_SR_WBNE: u32 = 0x0000_0002;
/// Dual-bank Flash status register wait-queue flag (`QW`, `bit 2`).
pub const BANK_ERASE_SR_QW: u32 = 0x0000_0004;
/// Dual-bank Flash status register end-of-operation flag (`EOP`, `bit 16`).
pub const BANK_ERASE_SR_EOP: u32 = 0x0001_0000;
/// Dual-bank Flash status register program/erase error mask (`WRPERR | PGSERR | STRBERR | INCERR | OPERR | RDPERR | RDSERR`).
pub const BANK_ERASE_SR_ERROR_MASK: u32 = 0x01EE_0000;
/// Dual-bank Flash control register lock bit (`LOCK`, `bit 0`).
pub const BANK_ERASE_CR_LOCK: u32 = 0x0000_0001;
/// Dual-bank Flash control register sector-erase enable bit (`SER`, `bit 2`).
pub const BANK_ERASE_CR_SER: u32 = 0x0000_0004;
/// Dual-bank Flash control register `64`-bit parallelism (`PSIZE = 0b11`, `bits 5:4`).
pub const BANK_ERASE_CR_PSIZE_64BIT: u32 = 0x0000_0030;
/// Dual-bank Flash control register erase start bit (`STRT`, `bit 7`).
pub const BANK_ERASE_CR_STRT: u32 = 0x0000_0080;

const BANK_ERASE_SR_BUSY_MASK: u32 = 0x0000_0007;
const BANK_ERASE_SR_CLEAR_ALL_MASK: u32 = 0x01EF_0000;
const _: () = {
    assert!(BANK_ERASE_SR_BSY == (1 << 0));
    assert!(BANK_ERASE_SR_WBNE == (1 << 1));
    assert!(BANK_ERASE_SR_QW == (1 << 2));
    assert!(BANK_ERASE_SR_EOP == (1 << 16));
    assert!(
        BANK_ERASE_SR_ERROR_MASK
            == ((1 << 17) | (1 << 18) | (1 << 19) | (1 << 21) | (1 << 22) | (1 << 23) | (1 << 24))
    );
    assert!(BANK_ERASE_CR_LOCK == (1 << 0));
    assert!(BANK_ERASE_CR_SER == (1 << 2));
    assert!(BANK_ERASE_CR_PSIZE_64BIT == (0b11 << 4));
    assert!(BANK_ERASE_CR_STRT == (1 << 7));
    assert!(BANK_ERASE_SR_BUSY_MASK == (BANK_ERASE_SR_BSY | BANK_ERASE_SR_WBNE | BANK_ERASE_SR_QW));
    assert!(BANK_ERASE_SR_CLEAR_ALL_MASK == (BANK_ERASE_SR_ERROR_MASK | BANK_ERASE_SR_EOP));
};

/// Non-blocking poll result for a dual-bank sector erase operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BankErasePoll {
    /// Erase queue/operation is still in progress (`BSY | WBNE | QW != 0`, zero error flags).
    Busy,
    /// Sector erase completed cleanly (`BSY == 0`, `QW == 0`, zero error flags); `clear_mask` clears `EOP` if set.
    Completed { clear_mask: u32 },
    /// Hardware Flash controller raised one or more write-protection / sequence / operation error flags.
    Fault { clear_mask: u32, error_flags: u32 },
}

/// Maps a Bank 2 byte offset and erase span strictly onto parameter Sector `6` (`0x000C_0000`) or
/// Sector `7` (`0x000E_0000`) of size `128 KB`, rejecting Sectors `0..=5` or unaligned spans.
#[must_use]
pub const fn bank2_param_sector_number(bank2_offset: u32, erase_len: u32) -> Option<u8> {
    if erase_len != 0x0002_0000 {
        return None;
    }
    match bank2_offset {
        0x000C_0000 => Some(6),
        0x000E_0000 => Some(7),
        _ => None,
    }
}

/// Encodes the unlocked Bank 2 `CR2` value (`PSIZE = 64-bit | SER | SNB | STRT`) exclusively for
/// parameter Sectors `6` and `7`.
#[must_use]
pub const fn build_bank_erase_cr(sector_number: u8) -> Option<u32> {
    match sector_number {
        6 => Some(0x0000_06B4),
        7 => Some(0x0000_07B4),
        _ => None,
    }
}

/// Classifies a dual-bank Flash status register (`SR2`) snapshot during a non-masking sector erase.
#[must_use]
pub const fn evaluate_bank_erase_sr(sr: u32) -> BankErasePoll {
    let err = sr & BANK_ERASE_SR_ERROR_MASK;
    if err != 0 {
        BankErasePoll::Fault {
            clear_mask: sr & BANK_ERASE_SR_CLEAR_ALL_MASK,
            error_flags: err,
        }
    } else if (sr & BANK_ERASE_SR_BUSY_MASK) != 0 {
        BankErasePoll::Busy
    } else {
        BankErasePoll::Completed {
            clear_mask: sr & BANK_ERASE_SR_EOP,
        }
    }
}

/// Extension trait over [`NorFlash`] distinguishing localized uncorrectable slot ECC errors
/// (`STM32H7` `FLASH_SR2.DBECCERR2` on a power-cut torn `32`-byte flashword) from unrelated bus or
/// driver errors.
pub trait SlotReadFlash: NorFlash {
    /// Returns `true` ONLY when `err` indicates an uncorrectable ECC / media fault localized to the
    /// requested slot read so [`ParamStore`] can skip the damaged slot and recover valid records.
    #[must_use]
    fn is_uncorrectable_slot_error(err: &Self::Error) -> bool {
        let _ = err;
        false
    }
}

impl<T: SlotReadFlash> SlotReadFlash for &mut T {
    fn is_uncorrectable_slot_error(err: &Self::Error) -> bool {
        T::is_uncorrectable_slot_error(err)
    }
}

/// Conservative [`SlotReadFlash`] adapter wrapping any third-party [`NorFlash`] implementation
/// (`is_uncorrectable_slot_error == false`).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct PlainNorFlash<F>(pub F);

impl<F: NorFlashErrorType> NorFlashErrorType for PlainNorFlash<F> {
    type Error = F::Error;
}

impl<F: ReadNorFlash> ReadNorFlash for PlainNorFlash<F> {
    const READ_SIZE: usize = F::READ_SIZE;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        self.0.read(offset, bytes)
    }

    fn capacity(&self) -> usize {
        self.0.capacity()
    }
}

impl<F: NorFlash> NorFlash for PlainNorFlash<F> {
    const WRITE_SIZE: usize = F::WRITE_SIZE;
    const ERASE_SIZE: usize = F::ERASE_SIZE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        self.0.erase(from, to)
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        self.0.write(offset, bytes)
    }
}

impl<F: NorFlash> SlotReadFlash for PlainNorFlash<F> {}

/// `STM32H7` `FLASH_SR1` / `FLASH_SR2` single-bit ECC correction flag (`bit 25`).
pub const STM32H7_FLASH_SR_SNECCERR: u32 = 1 << 25;

/// `STM32H7` `FLASH_SR1` / `FLASH_SR2` double-bit uncorrectable ECC error flag (`bit 26`).
pub const STM32H7_FLASH_SR_DBECCERR: u32 = 1 << 26;

/// `STM32H7` `FLASH_ECC_FA1R` / `FLASH_ECC_FA2R` 15-bit flashword index mask (`bits 14:0`).
pub const STM32H7_FLASH_ECC_FAR_MASK: u32 = 0x7FFF;

/// Cortex-M7 `SCB->CFSR` BusFault Status Register byte mask (`BFSR`, `bits 15:8`).
pub const STM32H7_SCB_CFSR_BUSFAULT_MASK: u32 = 0x0000_FF00;

/// Cortex-M7 `SCB->CFSR` synchronous precise data BusFault flag (`PRECISERR`, `bit 9`).
pub const STM32H7_SCB_CFSR_PRECISERR: u32 = 1 << 9;

/// Cortex-M7 `SCB->CFSR` asynchronous imprecise data BusFault flag (`IMPRECISERR`, `bit 10`).
pub const STM32H7_SCB_CFSR_IMPRECISERR: u32 = 1 << 10;

/// Cortex-M7 `SCB->CFSR` BusFault Address Register valid flag (`BFARVALID`, `bit 15`).
pub const STM32H7_SCB_CFSR_BFARVALID: u32 = 1 << 15;

/// Cortex-M7 `SCB->CFSR` `BFSR` bits that can NEVER be raised by a synchronous `32`-byte Flash
/// data load (`IBUSERR | IMPRECISERR | UNSTKERR | STKERR | LSPERR | bit14 = 0x0000_7D00`).
pub const STM32H7_SCB_CFSR_NON_PRECISE_BUSFAULT_MASK: u32 =
    STM32H7_SCB_CFSR_BUSFAULT_MASK & !(STM32H7_SCB_CFSR_PRECISERR | STM32H7_SCB_CFSR_BFARVALID);

/// Cortex-M7 `SCB->SHCSR` pended BusFault flag (`BUSFAULTPENDED`, `bit 14`).
pub const STM32H7_SCB_SHCSR_BUSFAULTPENDED: u32 = 1 << 14;

/// Classification of a guarded `STM32H7` `32`-byte (`256`-bit) flashword read probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stm32h7FlashwordReadOutcome {
    /// Flashword read completed cleanly with no ECC or BusFault flags.
    Clean,
    /// Single-bit ECC error (`SNECCERR`) was hardware-corrected in-place.
    SingleBitCorrected,
    /// Double-bit ECC error (`DBECCERR`) matched `expected_flashword_index` in `FLASH_ECC_FAxR`
    /// with no unrelated processor `BusFault` bits present.
    UncorrectableSlotEcc,
    /// Synchronous/asynchronous `BusFault` or unattributed `DBECCERR` occurred; caller MUST NOT
    /// clear unrelated processor fault state.
    UnrelatedBusFault,
}

/// Hardware register snapshot captured immediately after a guarded `STM32H7` `32`-byte flashword probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stm32h7FlashwordProbeSnapshot {
    pub flashword_addr: u32,
    pub expected_flashword_index: u32,
    pub flash_sr: u32,
    pub flash_ecc_far: u32,
    pub scb_cfsr: u32,
    pub scb_bfar: u32,
    pub scb_shcsr: u32,
}

/// Outcome and selective register-clear decision for a guarded `STM32H7` `32`-byte flashword probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stm32h7FlashwordProbeDecision {
    pub outcome: Stm32h7FlashwordReadOutcome,
    /// Exact `FLASH_CCR1`/`FLASH_CCR2` write-1-to-clear mask authorized to clear (`0` on unrelated faults).
    pub flash_ccr_clear_mask: u32,
    /// Exact `SCB->CFSR` write-1-to-clear mask authorized to clear (`0` on unrelated faults).
    pub scb_cfsr_clear_mask: u32,
    /// `true` ONLY when `SCB->SHCSR.BUSFAULTPENDED` is attributable to this isolated `DBECCERR` probe.
    pub clear_busfault_pended: bool,
}

/// Returns `true` ONLY when no prior uncorrectable `DBECCERR`, `SCB->CFSR` `BusFault` (`BFSR`), or
/// `SCB->SHCSR.BUSFAULTPENDED` is already pending before entering a guarded flashword probe.
///
/// If `false`, the BSP MUST abort without clearing any `FLASH_CCRx` / `CFSR` / `SHCSR` bits so
/// pre-existing processor faults (such as an asynchronous `IMPRECISERR` buffered write fault) are
/// never swallowed.
#[must_use]
pub const fn stm32h7_can_start_flashword_probe(
    pre_flash_sr: u32,
    pre_scb_cfsr: u32,
    pre_scb_shcsr: u32,
) -> bool {
    (pre_flash_sr & STM32H7_FLASH_SR_DBECCERR) == 0
        && (pre_scb_cfsr & STM32H7_SCB_CFSR_BUSFAULT_MASK) == 0
        && (pre_scb_shcsr & STM32H7_SCB_SHCSR_BUSFAULTPENDED) == 0
}

/// Evaluates post-probe `STM32H7` `FLASH_SRx`/`FLASH_ECC_FAxR` and Cortex-M7 `SCB->CFSR`/`BFAR`/`SHCSR`
/// registers and computes the exact non-destructive clear masks.
#[must_use]
pub const fn evaluate_stm32h7_flashword_probe(
    snap: Stm32h7FlashwordProbeSnapshot,
) -> Stm32h7FlashwordProbeDecision {
    let flashword_base_mask: u32 = !((FLASHWORD_BYTES as u32) - 1);
    let dbecc = (snap.flash_sr & STM32H7_FLASH_SR_DBECCERR) != 0;
    let snecc = (snap.flash_sr & STM32H7_FLASH_SR_SNECCERR) != 0;
    let far_matches = (snap.flash_ecc_far & STM32H7_FLASH_ECC_FAR_MASK)
        == (snap.expected_flashword_index & STM32H7_FLASH_ECC_FAR_MASK);
    let bfsr = snap.scb_cfsr & STM32H7_SCB_CFSR_BUSFAULT_MASK;
    let pended = (snap.scb_shcsr & STM32H7_SCB_SHCSR_BUSFAULTPENDED) != 0;

    let bfsr_matches_probe = if bfsr == 0 {
        !pended
    } else {
        let only_precise_bits = (bfsr & STM32H7_SCB_CFSR_NON_PRECISE_BUSFAULT_MASK) == 0
            && (bfsr & STM32H7_SCB_CFSR_PRECISERR) != 0;
        let bfar_matches = (bfsr & STM32H7_SCB_CFSR_BFARVALID) == 0
            || (snap.scb_bfar & flashword_base_mask) == (snap.flashword_addr & flashword_base_mask);
        only_precise_bits && bfar_matches
    };

    if dbecc && far_matches && bfsr_matches_probe {
        Stm32h7FlashwordProbeDecision {
            outcome: Stm32h7FlashwordReadOutcome::UncorrectableSlotEcc,
            flash_ccr_clear_mask: snap.flash_sr
                & (STM32H7_FLASH_SR_DBECCERR | STM32H7_FLASH_SR_SNECCERR),
            scb_cfsr_clear_mask: bfsr,
            clear_busfault_pended: pended,
        }
    } else if dbecc || bfsr != 0 || pended {
        Stm32h7FlashwordProbeDecision {
            outcome: Stm32h7FlashwordReadOutcome::UnrelatedBusFault,
            flash_ccr_clear_mask: 0,
            scb_cfsr_clear_mask: 0,
            clear_busfault_pended: false,
        }
    } else if snecc {
        Stm32h7FlashwordProbeDecision {
            outcome: Stm32h7FlashwordReadOutcome::SingleBitCorrected,
            flash_ccr_clear_mask: STM32H7_FLASH_SR_SNECCERR,
            scb_cfsr_clear_mask: 0,
            clear_busfault_pended: false,
        }
    } else {
        Stm32h7FlashwordProbeDecision {
            outcome: Stm32h7FlashwordReadOutcome::Clean,
            flash_ccr_clear_mask: 0,
            scb_cfsr_clear_mask: 0,
            clear_busfault_pended: false,
        }
    }
}

/// Classifies the `STM32H7` `FLASH_SRx`, `FLASH_ECC_FAxR`, and Cortex-M7 `SCB->CFSR` registers
/// captured immediately after a fault-masked `32`-byte flashword probe.
#[must_use]
pub const fn classify_stm32h7_flashword_probe(
    expected_flashword_index: u32,
    flash_sr: u32,
    flash_ecc_far: u32,
    scb_cfsr: u32,
) -> Stm32h7FlashwordReadOutcome {
    evaluate_stm32h7_flashword_probe(Stm32h7FlashwordProbeSnapshot {
        flashword_addr: 0,
        expected_flashword_index,
        flash_sr,
        flash_ecc_far,
        scb_cfsr,
        scb_bfar: 0,
        scb_shcsr: 0,
    })
    .outcome
}

/// Outcome of [`ParamStore::load_or_init`] for boot telemetry and health reporting.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParamLoadOutcome {
    pub params: ParamBlock,
    pub generation: u32,
    /// `true` when blank/unformatted Flash was formatted with initial defaults on this boot.
    pub formatted_fresh: bool,
    /// Count of corrupt, mid-write torn, or uncorrectable-ECC slots skipped while scanning.
    pub corrupt_slots_skipped: u32,
}

#[derive(Debug, Clone, Copy)]
struct SectorScan {
    best: Option<(u32, ParamBlock)>,
    newer_unsupported: Option<(u16, u32)>,
    trailing_erased_fw: usize,
    all_erased: bool,
    corrupt_slots: u32,
}

/// Dual-sector (`A`/`B`) append-only `CRC-32C` NOR-flash parameter store.
///
/// Intentionally neither [`Copy`] nor [`Clone`]: a mounted [`ParamStore`] owns mutable write-cursor
/// state (`active_sector`, `next_free_fw`) for its two erase sectors, enforced at compile time via
/// exclusive `&mut F` access to the underlying NOR Flash region (`OPEN-Q-3` Option A).
#[derive(Debug, PartialEq)]
pub struct ParamStore {
    sector_a_offset: u32,
    sector_b_offset: u32,
    sector_size: u32,
    active_sector: u8,
    next_free_fw: usize,
    inactive_pre_erased: bool,
    sector_corrupt_slots: [u32; 2],
    generation: u32,
    cached: Option<ParamBlock>,
    mounted: bool,
    needs_rescan: bool,
}

impl ParamStore {
    /// Constructs an unmounted [`ParamStore`] over two non-overlapping erase sectors of `sector_size` bytes.
    pub const fn new(
        sector_a_offset: u32,
        sector_b_offset: u32,
        sector_size: u32,
    ) -> Result<Self, ParamStoreError<()>> {
        if sector_size < (PARAM_RECORD_SIZE as u32) * 2
            || !(sector_size as usize).is_multiple_of(PARAM_RECORD_SIZE)
            || !(sector_a_offset as usize).is_multiple_of(FLASHWORD_BYTES)
            || !(sector_b_offset as usize).is_multiple_of(FLASHWORD_BYTES)
        {
            return Err(ParamStoreError::InvalidGeometry);
        }
        let a_end = match sector_a_offset.checked_add(sector_size) {
            Some(v) => v,
            None => return Err(ParamStoreError::InvalidGeometry),
        };
        let b_end = match sector_b_offset.checked_add(sector_size) {
            Some(v) => v,
            None => return Err(ParamStoreError::InvalidGeometry),
        };
        if !(a_end <= sector_b_offset || b_end <= sector_a_offset) {
            return Err(ParamStoreError::InvalidGeometry);
        }

        Ok(Self {
            sector_a_offset,
            sector_b_offset,
            sector_size,
            active_sector: 0,
            next_free_fw: 0,
            inactive_pre_erased: false,
            sector_corrupt_slots: [0; 2],
            generation: 0,
            cached: None,
            mounted: false,
            needs_rescan: false,
        })
    }

    #[must_use]
    pub const fn slots_per_sector(&self) -> usize {
        (self.sector_size as usize) / PARAM_RECORD_SIZE
    }

    #[must_use]
    pub const fn flashwords_per_sector(&self) -> usize {
        (self.sector_size as usize) / FLASHWORD_BYTES
    }

    #[must_use]
    pub const fn generation(&self) -> u32 {
        self.generation
    }

    #[must_use]
    pub const fn cached(&self) -> Option<&ParamBlock> {
        self.cached.as_ref()
    }

    #[must_use]
    pub const fn is_mounted(&self) -> bool {
        self.mounted
    }

    #[must_use]
    pub const fn needs_rescan(&self) -> bool {
        self.needs_rescan
    }

    #[must_use]
    pub const fn corrupt_slots_skipped(&self) -> u32 {
        self.sector_corrupt_slots[0].saturating_add(self.sector_corrupt_slots[1])
    }

    /// Returns `true` when the mounted active sector lacks `256` bytes (`8` flashwords) of trailing
    /// erased space and the inactive sector has not yet been pre-erased for compaction.
    #[must_use]
    pub const fn next_save_requires_erase(&self) -> bool {
        self.mounted
            && self.next_free_fw + RECORD_FLASHWORDS > self.flashwords_per_sector()
            && !self.inactive_pre_erased
    }

    /// Returns `(from, to)` of the inactive sector when mounted, enabling non-blocking split-phase
    /// pre-compaction erases while disarmed.
    #[must_use]
    pub const fn inactive_sector_range(&self) -> Option<(u32, u32)> {
        if !self.mounted {
            return None;
        }
        let from = self.sector_offset(self.active_sector ^ 1);
        Some((from, from + self.sector_size))
    }

    /// Records that the inactive sector was freshly erased (`0xFF`) by a split-phase pre-compaction
    /// pass so the next rollover write skips redundant sector erase.
    pub const fn mark_inactive_sector_pre_erased(&mut self) {
        if self.mounted {
            self.inactive_pre_erased = true;
            self.sector_corrupt_slots[(self.active_sector ^ 1) as usize] = 0;
        }
    }

    const fn mark_unmounted(&mut self) {
        self.active_sector = 0;
        self.next_free_fw = 0;
        self.inactive_pre_erased = false;
        self.sector_corrupt_slots = [0; 2];
        self.generation = 0;
        self.cached = None;
        self.mounted = false;
        self.needs_rescan = false;
    }

    const fn sector_offset(&self, sector_idx: u8) -> u32 {
        if sector_idx == 0 {
            self.sector_a_offset
        } else {
            self.sector_b_offset
        }
    }

    fn fw_addr(&self, sector_idx: u8, fw_idx: usize) -> u32 {
        self.sector_offset(sector_idx) + (fw_idx * FLASHWORD_BYTES) as u32
    }

    fn validate_flash_caps<F: NorFlash>(&self, flash: &F) -> Result<(), ParamStoreError<F::Error>> {
        if F::WRITE_SIZE == 0
            || F::WRITE_SIZE > FLASHWORD_BYTES
            || !PARAM_RECORD_SIZE.is_multiple_of(F::WRITE_SIZE)
            || F::ERASE_SIZE == 0
            || !(self.sector_size as usize).is_multiple_of(F::ERASE_SIZE)
            || !(self.sector_a_offset as usize).is_multiple_of(F::ERASE_SIZE)
            || !(self.sector_b_offset as usize).is_multiple_of(F::ERASE_SIZE)
        {
            return Err(ParamStoreError::InvalidGeometry);
        }
        let capacity = flash.capacity();
        let max_end = (self.sector_a_offset + self.sector_size)
            .max(self.sector_b_offset + self.sector_size) as usize;
        if max_end > capacity {
            return Err(ParamStoreError::InvalidGeometry);
        }
        Ok(())
    }

    fn candidate_record_bytes(version: u16, payload_len: usize) -> Option<usize> {
        if version == 1 && payload_len == PARAM_V1_PAYLOAD_BYTES {
            Some(PARAM_V1_RECORD_SIZE)
        } else if version == PARAM_SCHEMA_VERSION && payload_len == PAYLOAD_BYTES {
            Some(PARAM_RECORD_SIZE)
        } else if version > PARAM_SCHEMA_VERSION
            && (PARAM_V1_PAYLOAD_BYTES..=MAX_FUTURE_PAYLOAD_BYTES).contains(&payload_len)
            && (PAYLOAD_OFFSET + payload_len + 4).is_multiple_of(FLASHWORD_BYTES)
        {
            Some(PAYLOAD_OFFSET + payload_len + 4)
        } else {
            None
        }
    }

    /// Consumes up to `RECORD_FLASHWORDS - 1` additional corrupt non-erased flashwords following an
    /// unrecognized or ECC-damaged flashword at `start_fw`, stopping before any erased (`0xFF`) or
    /// `"BBPM"`-magic flashword so valid `64 B` `v1` or `256 B` `v2` neighbours are never skipped.
    fn advance_past_raw_corruption<F: SlotReadFlash>(
        &self,
        flash: &mut F,
        sector_idx: u8,
        start_fw: usize,
        total_fw: usize,
    ) -> Result<usize, ParamStoreError<F::Error>> {
        let mut fw = start_fw + 1;
        let max_fw = (start_fw + RECORD_FLASHWORDS).min(total_fw);
        let mut probe = [0u8; FLASHWORD_BYTES];
        while fw < max_fw {
            match flash.read(self.fw_addr(sector_idx, fw), &mut probe) {
                Ok(()) => {
                    if probe.iter().all(|&b| b == 0xFF) || probe[0..4] == PARAM_MAGIC {
                        break;
                    }
                    fw += 1;
                }
                Err(err) if F::is_uncorrectable_slot_error(&err) => {
                    fw += 1;
                }
                Err(err) => return Err(ParamStoreError::Flash(err)),
            }
        }
        Ok(fw)
    }

    fn scan_sector<F: SlotReadFlash>(
        &self,
        flash: &mut F,
        sector_idx: u8,
    ) -> Result<SectorScan, ParamStoreError<F::Error>> {
        let total_fw = self.flashwords_per_sector();
        let mut best: Option<(u32, ParamBlock)> = None;
        let mut newer_unsupported: Option<(u16, u32)> = None;
        let mut all_erased = true;
        let mut corrupt_slots = 0u32;
        let mut trailing_erased_fw = 0usize;

        let mut rec_buf = [0u8; MAX_FUTURE_RECORD_SIZE];
        let mut fw = 0usize;
        while fw < total_fw {
            let addr = self.fw_addr(sector_idx, fw);
            if let Err(err) = flash.read(addr, &mut rec_buf[0..FLASHWORD_BYTES]) {
                if F::is_uncorrectable_slot_error(&err) {
                    all_erased = false;
                    corrupt_slots = corrupt_slots.saturating_add(1);
                    fw = self.advance_past_raw_corruption(flash, sector_idx, fw, total_fw)?;
                    trailing_erased_fw = fw;
                    continue;
                }
                return Err(ParamStoreError::Flash(err));
            }

            if rec_buf[0..FLASHWORD_BYTES].iter().all(|&b| b == 0xFF) {
                fw += 1;
                continue;
            }

            all_erased = false;
            if rec_buf[0..4] == PARAM_MAGIC {
                let version = u16::from_le_bytes([rec_buf[4], rec_buf[5]]);
                let payload_len = u16::from_le_bytes([rec_buf[6], rec_buf[7]]) as usize;
                if let Some(rec_bytes) = Self::candidate_record_bytes(version, payload_len) {
                    let rec_fw = rec_bytes / FLASHWORD_BYTES;
                    if fw + rec_fw <= total_fw {
                        let mut ecc_damaged = false;
                        for k in 1..rec_fw {
                            let dst = &mut rec_buf[k * FLASHWORD_BYTES..(k + 1) * FLASHWORD_BYTES];
                            if let Err(err) = flash.read(self.fw_addr(sector_idx, fw + k), dst) {
                                if F::is_uncorrectable_slot_error(&err) {
                                    ecc_damaged = true;
                                } else {
                                    return Err(ParamStoreError::Flash(err));
                                }
                            }
                        }

                        if !ecc_damaged {
                            let crc_off = rec_bytes - 4;
                            let expected_crc = CRC32C.checksum(&rec_buf[0..crc_off]);
                            let actual_crc = u32::from_le_bytes([
                                rec_buf[crc_off],
                                rec_buf[crc_off + 1],
                                rec_buf[crc_off + 2],
                                rec_buf[crc_off + 3],
                            ]);
                            let rec_gen = u32::from_le_bytes([
                                rec_buf[8],
                                rec_buf[9],
                                rec_buf[10],
                                rec_buf[11],
                            ]);

                            if actual_crc == expected_crc && rec_gen != 0 && rec_gen != u32::MAX {
                                if version == 1 {
                                    let mut p1 = [0u8; PARAM_V1_PAYLOAD_BYTES];
                                    p1.copy_from_slice(&rec_buf[PAYLOAD_OFFSET..V1_CRC_OFFSET]);
                                    if let Some(block) = ParamBlock::decode_v1_payload(&p1) {
                                        fw += rec_fw;
                                        trailing_erased_fw = fw;
                                        if best.is_none_or(|(bg, _)| rec_gen > bg) {
                                            best = Some((rec_gen, block));
                                        }
                                        continue;
                                    }
                                } else if version == PARAM_SCHEMA_VERSION {
                                    let mut p2 = [0u8; PAYLOAD_BYTES];
                                    p2.copy_from_slice(&rec_buf[PAYLOAD_OFFSET..CRC_OFFSET]);
                                    if let Some(block) = ParamBlock::decode_payload(&p2) {
                                        fw += rec_fw;
                                        trailing_erased_fw = fw;
                                        if best.is_none_or(|(bg, _)| rec_gen > bg) {
                                            best = Some((rec_gen, block));
                                        }
                                        continue;
                                    }
                                } else {
                                    fw += rec_fw;
                                    trailing_erased_fw = fw;
                                    if newer_unsupported.is_none_or(|(_, ng)| rec_gen > ng) {
                                        newer_unsupported = Some((version, rec_gen));
                                    }
                                    continue;
                                }
                            }
                        }

                        corrupt_slots = corrupt_slots.saturating_add(1);
                        let mut skip_fw = rec_fw;
                        for k in 1..rec_fw {
                            let off = k * FLASHWORD_BYTES;
                            if rec_buf[off..off + 4] == PARAM_MAGIC {
                                skip_fw = k;
                                break;
                            }
                        }
                        fw += skip_fw;
                        trailing_erased_fw = fw;
                        continue;
                    }
                }
            }

            corrupt_slots = corrupt_slots.saturating_add(1);
            fw = self.advance_past_raw_corruption(flash, sector_idx, fw, total_fw)?;
            trailing_erased_fw = fw;
        }

        Ok(SectorScan {
            best,
            newer_unsupported,
            trailing_erased_fw,
            all_erased,
            corrupt_slots,
        })
    }

    fn select_newer_unsupported(scan_a: &SectorScan, scan_b: &SectorScan) -> Option<(u16, u32)> {
        match (scan_a.newer_unsupported, scan_b.newer_unsupported) {
            (Some((va, ga)), Some((vb, gb))) => {
                if gb > ga {
                    Some((vb, gb))
                } else {
                    Some((va, ga))
                }
            }
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        }
    }

    fn select_latest(
        scan_a: &SectorScan,
        scan_b: &SectorScan,
    ) -> Option<(u8, u32, ParamBlock, usize)> {
        match (scan_a.best, scan_b.best) {
            (Some((ga, pa)), Some((gb, pb))) => {
                if gb > ga {
                    Some((1u8, gb, pb, scan_b.trailing_erased_fw))
                } else {
                    Some((0u8, ga, pa, scan_a.trailing_erased_fw))
                }
            }
            (Some((ga, pa)), None) => Some((0u8, ga, pa, scan_a.trailing_erased_fw)),
            (None, Some((gb, pb))) => Some((1u8, gb, pb, scan_b.trailing_erased_fw)),
            (None, None) => None,
        }
    }

    /// Re-synchronizes in-memory slot/generation pointers against Flash after an interrupted write,
    /// erase, or readback verification error so retrying on the same [`ParamStore`] never re-targets
    /// a dirty `32`-byte ECC flashword.
    fn rescan_mounted<F: SlotReadFlash>(
        &mut self,
        flash: &mut F,
    ) -> Result<(), ParamStoreError<F::Error>> {
        let scan_a = self.scan_sector(flash, 0)?;
        let scan_b = self.scan_sector(flash, 1)?;
        if let Some((version, generation)) = Self::select_newer_unsupported(&scan_a, &scan_b) {
            self.mark_unmounted();
            return Err(ParamStoreError::UnsupportedNewerVersion {
                version,
                generation,
            });
        }
        if let Some((sector, rec_gen, params, next_fw)) = Self::select_latest(&scan_a, &scan_b) {
            self.active_sector = sector;
            self.next_free_fw = next_fw;
            self.inactive_pre_erased = if sector == 0 {
                scan_b.all_erased
            } else {
                scan_a.all_erased
            };
            self.sector_corrupt_slots = [scan_a.corrupt_slots, scan_b.corrupt_slots];
            self.generation = rec_gen;
            self.cached = Some(params);
            self.needs_rescan = false;
            Ok(())
        } else {
            self.mark_unmounted();
            Err(ParamStoreError::CorruptNoFallback)
        }
    }

    /// Scans both sectors over any [`NorFlash`] (`WRITE_SIZE <= 32`) without writing when valid
    /// state exists; see [`Self::load_or_init_ecc`] for ECC-aware Flash wrappers.
    pub fn load_or_init<F: NorFlash>(
        &mut self,
        flash: &mut F,
        defaults: &ParamBlock,
    ) -> Result<ParamLoadOutcome, ParamStoreError<F::Error>> {
        let mut plain = PlainNorFlash(flash);
        self.load_or_init_ecc(&mut plain, defaults)
    }

    /// ECC-aware variant of [`Self::load_or_init`] over [`SlotReadFlash`].
    ///
    /// - If any `CRC-32C`-valid record has `version > PARAM_SCHEMA_VERSION`, fails closed with
    ///   [`ParamStoreError::UnsupportedNewerVersion`] and **zero** Flash writes or erases.
    /// - If valid `v1` (`64 B`) or `v2` (`256 B`) record(s) exist across `Sector A` / `Sector B`,
    ///   selects the highest `generation` (up-migrating `v1` records in memory) with **zero** Flash writes.
    /// - If both sectors are completely erased (`0xFF`), writes `defaults` (`v2`) at `generation = 1`
    ///   into `Sector A` offset `0` (without erasing an already-blank sector) and verifies readback.
    /// - If non-blank corruption exists in every slot with no valid fallback, leaves the store
    ///   unmounted and returns `Err(ParamStoreError::CorruptNoFallback)` unless the caller explicitly
    ///   invokes [`Self::format_with_defaults`].
    pub fn load_or_init_ecc<F: SlotReadFlash>(
        &mut self,
        flash: &mut F,
        defaults: &ParamBlock,
    ) -> Result<ParamLoadOutcome, ParamStoreError<F::Error>> {
        self.mark_unmounted();
        self.validate_flash_caps(flash)?;
        if !defaults.is_valid() {
            return Err(ParamStoreError::InvalidParamBlock);
        }

        let scan_a = self.scan_sector(flash, 0)?;
        let scan_b = self.scan_sector(flash, 1)?;
        if let Some((version, generation)) = Self::select_newer_unsupported(&scan_a, &scan_b) {
            return Err(ParamStoreError::UnsupportedNewerVersion {
                version,
                generation,
            });
        }
        let corrupt_slots_skipped = scan_a.corrupt_slots.saturating_add(scan_b.corrupt_slots);

        if let Some((sector, rec_gen, params, next_fw)) = Self::select_latest(&scan_a, &scan_b) {
            self.active_sector = sector;
            self.next_free_fw = next_fw;
            self.inactive_pre_erased = if sector == 0 {
                scan_b.all_erased
            } else {
                scan_a.all_erased
            };
            self.sector_corrupt_slots = [scan_a.corrupt_slots, scan_b.corrupt_slots];
            self.generation = rec_gen;
            self.cached = Some(params);
            self.mounted = true;
            self.needs_rescan = false;
            return Ok(ParamLoadOutcome {
                params,
                generation: rec_gen,
                formatted_fresh: false,
                corrupt_slots_skipped,
            });
        }

        if scan_a.all_erased && scan_b.all_erased {
            self.write_fw_verified(flash, 0, 0, 1, defaults)?;
            self.active_sector = 0;
            self.next_free_fw = RECORD_FLASHWORDS;
            self.inactive_pre_erased = true;
            self.sector_corrupt_slots = [0; 2];
            self.generation = 1;
            self.cached = Some(*defaults);
            self.mounted = true;
            self.needs_rescan = false;
            return Ok(ParamLoadOutcome {
                params: *defaults,
                generation: 1,
                formatted_fresh: true,
                corrupt_slots_skipped: 0,
            });
        }

        Err(ParamStoreError::CorruptNoFallback)
    }

    /// Power-loss-safe format over any [`NorFlash`] (`WRITE_SIZE <= 32`) writing `defaults` at
    /// `generation = 1` before erasing the remaining non-blank sector.
    pub fn format_with_defaults<F: NorFlash>(
        &mut self,
        flash: &mut F,
        defaults: &ParamBlock,
    ) -> Result<ParamLoadOutcome, ParamStoreError<F::Error>> {
        let mut plain = PlainNorFlash(flash);
        self.format_with_defaults_ecc(&mut plain, defaults)
    }

    /// ECC-aware variant of [`Self::format_with_defaults`] over [`SlotReadFlash`].
    ///
    /// Refuses to format with [`ParamStoreError::UnsupportedNewerVersion`] if either sector holds
    /// a `CRC-32C`-valid record stamped with `version > PARAM_SCHEMA_VERSION`. Otherwise preserves
    /// non-blank provisioning evidence across power loss at any erase/write boundary.
    pub fn format_with_defaults_ecc<F: SlotReadFlash>(
        &mut self,
        flash: &mut F,
        defaults: &ParamBlock,
    ) -> Result<ParamLoadOutcome, ParamStoreError<F::Error>> {
        self.validate_flash_caps(flash)?;
        if !defaults.is_valid() {
            return Err(ParamStoreError::InvalidParamBlock);
        }
        self.mark_unmounted();
        let scan_a = self.scan_sector(flash, 0)?;
        let scan_b = self.scan_sector(flash, 1)?;
        if let Some((version, generation)) = Self::select_newer_unsupported(&scan_a, &scan_b) {
            return Err(ParamStoreError::UnsupportedNewerVersion {
                version,
                generation,
            });
        }

        let (target_sector, target_all_erased, other_all_erased) =
            if !scan_a.all_erased && scan_b.all_erased {
                (1u8, true, false)
            } else {
                (0u8, scan_a.all_erased, scan_b.all_erased)
            };
        let other_sector = target_sector ^ 1;

        if !target_all_erased {
            self.erase_sector(flash, target_sector)?;
        }
        self.write_fw_verified(flash, target_sector, 0, 1, defaults)?;
        if !other_all_erased {
            self.erase_sector(flash, other_sector)?;
        }

        self.active_sector = target_sector;
        self.next_free_fw = RECORD_FLASHWORDS;
        self.inactive_pre_erased = true;
        self.sector_corrupt_slots = [0; 2];
        self.generation = 1;
        self.cached = Some(*defaults);
        self.mounted = true;
        self.needs_rescan = false;
        Ok(ParamLoadOutcome {
            params: *defaults,
            generation: 1,
            formatted_fresh: true,
            corrupt_slots_skipped: 0,
        })
    }

    /// Appends `params` over any [`NorFlash`] only if its serialized payload differs from the
    /// currently persisted block, returning `Ok(true)` if written or `Ok(false)` if unchanged.
    pub fn save_if_changed<F: NorFlash>(
        &mut self,
        flash: &mut F,
        params: &ParamBlock,
    ) -> Result<bool, ParamStoreError<F::Error>> {
        let mut plain = PlainNorFlash(flash);
        self.save_if_changed_ecc(&mut plain, params)
    }

    /// ECC-aware variant of [`Self::save_if_changed`] over [`SlotReadFlash`].
    pub fn save_if_changed_ecc<F: SlotReadFlash>(
        &mut self,
        flash: &mut F,
        params: &ParamBlock,
    ) -> Result<bool, ParamStoreError<F::Error>> {
        if !self.mounted {
            return Err(ParamStoreError::NotMounted);
        }
        self.validate_flash_caps(flash)?;
        if !params.is_valid() {
            return Err(ParamStoreError::InvalidParamBlock);
        }
        if self.needs_rescan {
            self.rescan_mounted(flash)?;
        }
        if let Some(current) = &self.cached
            && current.payload_eq(params)
        {
            return Ok(false);
        }
        self.save_verified_cursor(flash, params)?;
        Ok(true)
    }

    /// Unconditionally persists a new `generation + 1` slot over any [`NorFlash`], compacting into
    /// the alternate sector before erasing the old sector if the active sector is full.
    pub fn save<F: NorFlash>(
        &mut self,
        flash: &mut F,
        params: &ParamBlock,
    ) -> Result<u32, ParamStoreError<F::Error>> {
        let mut plain = PlainNorFlash(flash);
        self.save_ecc(&mut plain, params)
    }

    /// ECC-aware variant of [`Self::save`] over [`SlotReadFlash`].
    pub fn save_ecc<F: SlotReadFlash>(
        &mut self,
        flash: &mut F,
        params: &ParamBlock,
    ) -> Result<u32, ParamStoreError<F::Error>> {
        if !self.mounted {
            return Err(ParamStoreError::NotMounted);
        }
        self.validate_flash_caps(flash)?;
        if !params.is_valid() {
            return Err(ParamStoreError::InvalidParamBlock);
        }
        if self.needs_rescan {
            self.rescan_mounted(flash)?;
        }
        self.save_verified_cursor(flash, params)
    }

    fn save_verified_cursor<F: SlotReadFlash>(
        &mut self,
        flash: &mut F,
        params: &ParamBlock,
    ) -> Result<u32, ParamStoreError<F::Error>> {
        if self.generation >= u32::MAX - 1 {
            return Err(ParamStoreError::GenerationOverflow);
        }
        let next_gen = self.generation + 1;

        if self.next_free_fw + RECORD_FLASHWORDS <= self.flashwords_per_sector() {
            let target_fw = self.next_free_fw;
            self.needs_rescan = true;
            self.write_fw_verified(flash, self.active_sector, target_fw, next_gen, params)?;
            self.next_free_fw = target_fw + RECORD_FLASHWORDS;
            self.generation = next_gen;
            self.cached = Some(*params);
            self.needs_rescan = false;
            return Ok(next_gen);
        }

        // Active sector lacks 256 B of trailing 0xFF space: erase the alternate sector first
        // (unless pre-erased while disarmed), write + verify the new generation into offset 0 of
        // the alternate sector, and leave the previous sector intact as power-loss history.
        let target_sector = self.active_sector ^ 1;
        let skip_erase = self.inactive_pre_erased;
        self.inactive_pre_erased = false;
        self.needs_rescan = true;
        if !skip_erase {
            self.erase_sector(flash, target_sector)?;
        }
        self.write_fw_verified(flash, target_sector, 0, next_gen, params)?;
        self.active_sector = target_sector;
        self.next_free_fw = RECORD_FLASHWORDS;
        self.sector_corrupt_slots[usize::from(target_sector)] = 0;
        self.generation = next_gen;
        self.cached = Some(*params);
        self.needs_rescan = false;
        Ok(next_gen)
    }

    fn erase_sector<F: NorFlash>(
        &self,
        flash: &mut F,
        sector_idx: u8,
    ) -> Result<(), ParamStoreError<F::Error>> {
        let from = self.sector_offset(sector_idx);
        let to = from + self.sector_size;
        flash.erase(from, to).map_err(ParamStoreError::Flash)
    }

    fn write_fw_verified<F: NorFlash>(
        &self,
        flash: &mut F,
        sector_idx: u8,
        fw_idx: usize,
        generation: u32,
        params: &ParamBlock,
    ) -> Result<(), ParamStoreError<F::Error>> {
        let addr = self.fw_addr(sector_idx, fw_idx);
        let rec = encode_record(generation, params);
        flash.write(addr, &rec).map_err(ParamStoreError::Flash)?;

        let mut readback = [0u8; PARAM_RECORD_SIZE];
        flash
            .read(addr, &mut readback)
            .map_err(ParamStoreError::Flash)?;
        if readback != rec {
            return Err(ParamStoreError::ReadbackVerifyFailed);
        }
        Ok(())
    }
}

/// Decodes `ParamBlock::vehicle_domain` onto [`bbwire::VehicleDomain`], defaulting unknown raw
/// values to [`bbwire::VehicleDomain::Quadcopter`].
#[must_use]
pub const fn decode_vehicle_domain(raw: u8) -> bbwire::VehicleDomain {
    match raw {
        1 => bbwire::VehicleDomain::Rover,
        2 => bbwire::VehicleDomain::SurfaceBoat,
        _ => bbwire::VehicleDomain::Quadcopter,
    }
}

/// Outcome of loading non-volatile parameters at boot for actuator-profile safety gating.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootParamStatus {
    /// Persisted parameters (or freshly formatted blank storage) loaded cleanly from Flash.
    Loaded {
        generation: u32,
        formatted_fresh: bool,
        corrupt_slots_skipped: u32,
    },
    /// Flash holds a `CRC-32C`-valid record stamped with `version > PARAM_SCHEMA_VERSION`;
    /// actuators stay locked at [`crate::actuator::ActuatorConfig::all_zero_safe`] and writes/formats
    /// are refused so newer calibration is preserved across firmware downgrades.
    UnsupportedNewerVersion { version: u16, generation: u32 },
    /// Non-blank storage contained zero valid `CRC-32C` slots; Flash is left untouched and
    /// actuators stay locked at [`crate::actuator::ActuatorConfig::all_zero_safe`] until an
    /// explicit valid save.
    CorruptUnrecovered,
    /// Flash read/write/capability error prevented recovering `vehicle_domain`; actuators stay
    /// locked at [`crate::actuator::ActuatorConfig::all_zero_safe`].
    FlashReadFailed,
}

/// Safety-gated boot parameter snapshot pairing `active_params` with the resolved
/// [`crate::actuator::ActuatorConfig`].
///
/// If Flash reading fails, all persisted slots are corrupt, or a newer schema version is present,
/// `actuator_config` remains [`crate::actuator::ActuatorConfig::all_zero_safe`] (`0 us` zero pulses
/// across all 9 channels) rather than falling back to `Quadcopter` `400 Hz / 900 us` pulses on a
/// surface vehicle whose `vehicle_domain` could not be recovered.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BootParamState {
    pub active_params: ParamBlock,
    pub actuator_config: crate::actuator::ActuatorConfig,
    pub status: BootParamStatus,
}

impl BootParamState {
    /// Loads non-volatile parameters over `flash` and derives the boot [`crate::actuator::ActuatorConfig`].
    pub fn load_ecc<F: SlotReadFlash>(
        store: &mut ParamStore,
        flash: &mut F,
        fallback_defaults: &ParamBlock,
    ) -> Self {
        match store.load_or_init_ecc(flash, fallback_defaults) {
            Ok(ParamLoadOutcome {
                params,
                generation,
                formatted_fresh,
                corrupt_slots_skipped,
            }) => {
                let domain = decode_vehicle_domain(params.vehicle_domain);
                Self {
                    active_params: params,
                    actuator_config: crate::mixer::domain_actuator_config(domain),
                    status: BootParamStatus::Loaded {
                        generation,
                        formatted_fresh,
                        corrupt_slots_skipped,
                    },
                }
            }
            Err(ParamStoreError::UnsupportedNewerVersion {
                version,
                generation,
            }) => Self {
                active_params: *fallback_defaults,
                actuator_config: crate::actuator::ActuatorConfig::all_zero_safe(),
                status: BootParamStatus::UnsupportedNewerVersion {
                    version,
                    generation,
                },
            },
            Err(ParamStoreError::CorruptNoFallback) => Self {
                active_params: *fallback_defaults,
                actuator_config: crate::actuator::ActuatorConfig::all_zero_safe(),
                status: BootParamStatus::CorruptUnrecovered,
            },
            Err(_) => Self {
                active_params: *fallback_defaults,
                actuator_config: crate::actuator::ActuatorConfig::all_zero_safe(),
                status: BootParamStatus::FlashReadFailed,
            },
        }
    }

    /// Saves `params` when changed (recovering `CorruptUnrecovered` storage via power-loss-safe
    /// [`ParamStore::format_with_defaults_ecc`], rescanning after a transient `FlashReadFailed`, and
    /// refusing writes when `UnsupportedNewerVersion` is active) and reconciles `self` with the
    /// confirmed [`ParamStore`] snapshot even when a retry after a post-write readback fault
    /// performed zero physical writes.
    pub fn save_if_changed_ecc<F: SlotReadFlash>(
        &mut self,
        store: &mut ParamStore,
        flash: &mut F,
        params: &ParamBlock,
    ) -> Result<bool, ParamStoreError<F::Error>> {
        if let BootParamStatus::UnsupportedNewerVersion {
            version,
            generation,
        } = self.status
        {
            return Err(ParamStoreError::UnsupportedNewerVersion {
                version,
                generation,
            });
        }

        if matches!(self.status, BootParamStatus::FlashReadFailed) {
            match store.load_or_init_ecc(flash, params) {
                Ok(out) => {
                    let domain = decode_vehicle_domain(out.params.vehicle_domain);
                    self.active_params = out.params;
                    self.actuator_config = crate::mixer::domain_actuator_config(domain);
                    self.status = BootParamStatus::Loaded {
                        generation: out.generation,
                        formatted_fresh: out.formatted_fresh,
                        corrupt_slots_skipped: out.corrupt_slots_skipped,
                    };
                    if out.formatted_fresh {
                        return Ok(true);
                    }
                }
                Err(ParamStoreError::UnsupportedNewerVersion {
                    version,
                    generation,
                }) => {
                    self.status = BootParamStatus::UnsupportedNewerVersion {
                        version,
                        generation,
                    };
                    return Err(ParamStoreError::UnsupportedNewerVersion {
                        version,
                        generation,
                    });
                }
                Err(ParamStoreError::CorruptNoFallback) => {
                    self.status = BootParamStatus::CorruptUnrecovered;
                }
                Err(err) => return Err(err),
            }
        }

        if matches!(self.status, BootParamStatus::CorruptUnrecovered) {
            let out = store.format_with_defaults_ecc(flash, params)?;
            let domain = decode_vehicle_domain(out.params.vehicle_domain);
            self.active_params = out.params;
            self.actuator_config = crate::mixer::domain_actuator_config(domain);
            self.status = BootParamStatus::Loaded {
                generation: out.generation,
                formatted_fresh: true,
                corrupt_slots_skipped: 0,
            };
            return Ok(true);
        }

        let rescanned = store.needs_rescan();
        let changed = store.save_if_changed_ecc(flash, params)?;
        if let Some(&confirmed) = store.cached() {
            let synced_with_store = matches!(
                self.status,
                BootParamStatus::Loaded { generation, .. } if generation == store.generation()
            ) && self.active_params.payload_eq(&confirmed);
            if rescanned || !synced_with_store {
                let domain = decode_vehicle_domain(confirmed.vehicle_domain);
                self.active_params = confirmed;
                self.actuator_config = crate::mixer::domain_actuator_config(domain);
                self.status = BootParamStatus::Loaded {
                    generation: store.generation(),
                    formatted_fresh: false,
                    corrupt_slots_skipped: store.corrupt_slots_skipped(),
                };
            }
        }
        Ok(changed)
    }

    /// Returns `Some(target)` ONLY when fully disarmed AND the desired [`crate::actuator::ActuatorConfig`]
    /// differs from `current`, avoiding redundant timer stops/counter resets on identical saves or
    /// unrelated parameter edits.
    #[must_use]
    pub fn disarmed_reconfigure_target(
        &self,
        current: &crate::actuator::ActuatorConfig,
        armed: bool,
        latch_disarmed: bool,
    ) -> Option<crate::actuator::ActuatorConfig> {
        if armed || !latch_disarmed || *current == self.actuator_config {
            None
        } else {
            Some(self.actuator_config)
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use embedded_storage::nor_flash::{ErrorType, NorFlashError, NorFlashErrorKind, ReadNorFlash};
    use std::vec;
    use std::vec::Vec;

    /// Strict STM32H7-accurate simulated NOR flash:
    /// - `WRITE_SIZE = 32` bytes (256-bit ECC flashword)
    /// - `ERASE_SIZE = 256` bytes (4 slots/sector in tests; real H7 uses 128 KB = 2048 slots/sector)
    /// - Forbids writing to any 32-byte flashword that is not completely `0xFF` (detects illegal
    ///   STM32H7 ECC double-writes immediately!).
    #[derive(Clone)]
    struct StrictH7SimFlash {
        bytes: Vec<u8>,
        write_calls: usize,
        erase_calls: usize,
        flash_ops_attempted: usize,
        fail_at_flash_op: Option<usize>,
        partial_erase_on_fail: bool,
        fail_second_flashword_once: bool,
        uncorrectable_ecc_flashwords: Vec<usize>,
        device_bus_fault_offset: Option<u32>,
        corrupt_readback_once: bool,
        fail_readback_err_once: bool,
        post_write_readback_pending: bool,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum SimFlashErr {
        NotAligned,
        OutOfBounds,
        DoubleWriteWithoutErase,
        SimulatedPowerCut,
        UncorrectableEcc,
        DeviceBusFault,
    }

    impl NorFlashError for SimFlashErr {
        fn kind(&self) -> NorFlashErrorKind {
            match self {
                Self::NotAligned => NorFlashErrorKind::NotAligned,
                Self::OutOfBounds => NorFlashErrorKind::OutOfBounds,
                Self::DoubleWriteWithoutErase
                | Self::SimulatedPowerCut
                | Self::UncorrectableEcc
                | Self::DeviceBusFault => NorFlashErrorKind::Other,
            }
        }
    }

    impl ErrorType for StrictH7SimFlash {
        type Error = SimFlashErr;
    }

    impl SlotReadFlash for StrictH7SimFlash {
        fn is_uncorrectable_slot_error(err: &Self::Error) -> bool {
            matches!(err, SimFlashErr::UncorrectableEcc)
        }
    }

    impl StrictH7SimFlash {
        fn new(total_bytes: usize) -> Self {
            Self {
                bytes: vec![0xFF; total_bytes],
                write_calls: 0,
                erase_calls: 0,
                flash_ops_attempted: 0,
                fail_at_flash_op: None,
                partial_erase_on_fail: false,
                fail_second_flashword_once: false,
                uncorrectable_ecc_flashwords: Vec::new(),
                device_bus_fault_offset: None,
                corrupt_readback_once: false,
                fail_readback_err_once: false,
                post_write_readback_pending: false,
            }
        }
    }

    impl ReadNorFlash for StrictH7SimFlash {
        const READ_SIZE: usize = 1;

        fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
            let is_post_write_readback = self.post_write_readback_pending;
            self.post_write_readback_pending = false;

            let start = offset as usize;
            let end = start
                .checked_add(bytes.len())
                .ok_or(SimFlashErr::OutOfBounds)?;
            if end > self.bytes.len() {
                return Err(SimFlashErr::OutOfBounds);
            }
            if self.device_bus_fault_offset == Some(offset) {
                return Err(SimFlashErr::DeviceBusFault);
            }
            if is_post_write_readback && self.fail_readback_err_once {
                self.fail_readback_err_once = false;
                return Err(SimFlashErr::DeviceBusFault);
            }
            if !bytes.is_empty() {
                let first_fw = start / FLASHWORD_BYTES;
                let last_fw = (end - 1) / FLASHWORD_BYTES;
                for fw in first_fw..=last_fw {
                    if self.uncorrectable_ecc_flashwords.contains(&fw) {
                        return Err(SimFlashErr::UncorrectableEcc);
                    }
                }
            }
            bytes.copy_from_slice(&self.bytes[start..end]);
            if is_post_write_readback && self.corrupt_readback_once && !bytes.is_empty() {
                self.corrupt_readback_once = false;
                bytes[0] ^= 0x80;
            }
            Ok(())
        }

        fn capacity(&self) -> usize {
            self.bytes.len()
        }
    }

    impl NorFlash for StrictH7SimFlash {
        const WRITE_SIZE: usize = 32;
        const ERASE_SIZE: usize = 1024;

        fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
            let start = from as usize;
            let end = to as usize;
            if start >= end
                || !start.is_multiple_of(Self::ERASE_SIZE)
                || !end.is_multiple_of(Self::ERASE_SIZE)
                || end > self.bytes.len()
            {
                return Err(SimFlashErr::NotAligned);
            }
            self.flash_ops_attempted += 1;
            if self.fail_at_flash_op == Some(self.flash_ops_attempted) {
                self.fail_at_flash_op = None;
                if self.partial_erase_on_fail {
                    self.partial_erase_on_fail = false;
                    let mid = start + (end - start) / 2;
                    self.bytes[start..mid].fill(0xFF);
                }
                return Err(SimFlashErr::SimulatedPowerCut);
            }
            self.bytes[start..end].fill(0xFF);
            let first_fw = start / FLASHWORD_BYTES;
            let end_fw = end / FLASHWORD_BYTES;
            self.uncorrectable_ecc_flashwords
                .retain(|&fw| !(first_fw..end_fw).contains(&fw));
            self.erase_calls += 1;
            Ok(())
        }

        fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
            let start = offset as usize;
            let end = start
                .checked_add(bytes.len())
                .ok_or(SimFlashErr::OutOfBounds)?;
            if !start.is_multiple_of(Self::WRITE_SIZE)
                || !bytes.len().is_multiple_of(Self::WRITE_SIZE)
            {
                return Err(SimFlashErr::NotAligned);
            }
            if end > self.bytes.len() {
                return Err(SimFlashErr::OutOfBounds);
            }

            for (chunk_idx, src_word) in bytes
                .as_chunks::<{ Self::WRITE_SIZE }>()
                .0
                .iter()
                .enumerate()
            {
                let word_start = start + chunk_idx * Self::WRITE_SIZE;
                let fw_idx = word_start / Self::WRITE_SIZE;
                let dst_word = &mut self.bytes[word_start..word_start + Self::WRITE_SIZE];
                if dst_word.iter().any(|&b| b != 0xFF)
                    || self.uncorrectable_ecc_flashwords.contains(&fw_idx)
                {
                    return Err(SimFlashErr::DoubleWriteWithoutErase);
                }
                self.flash_ops_attempted += 1;
                if self.fail_at_flash_op == Some(self.flash_ops_attempted) {
                    self.fail_at_flash_op = None;
                    return Err(SimFlashErr::SimulatedPowerCut);
                }
                if self.fail_second_flashword_once && chunk_idx == 1 {
                    self.fail_second_flashword_once = false;
                    // Program partial bytes of second flashword without valid CRC to simulate brownout
                    dst_word[0..8].copy_from_slice(&src_word[0..8]);
                    return Err(SimFlashErr::SimulatedPowerCut);
                }
                dst_word.copy_from_slice(src_word);
            }
            self.write_calls += 1;
            self.post_write_readback_pending = true;
            Ok(())
        }
    }

    // spec: openspec/specs/param-store/spec.md#Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    #[test]
    fn blank_format_multi_generation_append_ab_compaction_and_zero_write_reboot() {
        let mut flash = StrictH7SimFlash::new(2048); // 2 sectors × 1024 B = 4 × 256 B slots per sector
        let defaults = ParamBlock::ark_fpv_default();

        let mut store = ParamStore::new(0, 1024, 1024).unwrap();
        assert!(!store.is_mounted());
        let boot1 = store.load_or_init(&mut flash, &defaults).unwrap();
        assert!(store.is_mounted());
        assert!(boot1.formatted_fresh);
        assert_eq!(boot1.generation, 1);
        assert_eq!(boot1.params, defaults);
        assert_eq!(flash.erase_calls, 0);
        assert_eq!(flash.write_calls, 1);

        // Clean reboot performs ZERO Flash writes and ZERO Flash erases!
        let mut reboot_store = ParamStore::new(0, 1024, 1024).unwrap();
        let boot2 = reboot_store.load_or_init(&mut flash, &defaults).unwrap();
        assert!(!boot2.formatted_fresh);
        assert_eq!(boot2.generation, 1);
        assert_eq!(boot2.params, defaults);
        assert_eq!(flash.erase_calls, 0);
        assert_eq!(flash.write_calls, 1);

        // `save_if_changed` with identical payload performs zero writes.
        assert!(!reboot_store.save_if_changed(&mut flash, &defaults).unwrap());
        assert_eq!(flash.write_calls, 1);

        // Append 9 distinct updates across Sector A -> Sector B -> Sector A compactions without any
        // illegal STM32H7 32-byte double-writes.
        let mut latest = defaults;
        for step in 1..=9u16 {
            latest.gyro_bias_rad_s = [
                f32::from(step) * 0.001,
                -f32::from(step) * 0.002,
                f32::from(step) * 0.0005,
            ];
            latest.accel_bias_m_s2 = [0.05 * f32::from(step), -0.03, 0.12];
            latest.actuator_pwm_hz = 400 + step;
            latest.imu_rotation = if step % 2 == 0 {
                BoardRotation::Identity
            } else {
                BoardRotation::Roll180Yaw270
            };
            assert!(reboot_store.save_if_changed(&mut flash, &latest).unwrap());
        }
        assert_eq!(reboot_store.generation(), 10);

        // Cold mount recovers exact generation 10 with zero writes.
        let writes_before = flash.write_calls;
        let erases_before = flash.erase_calls;
        let mut cold_store = ParamStore::new(0, 1024, 1024).unwrap();
        let recovered = cold_store.load_or_init(&mut flash, &defaults).unwrap();
        assert_eq!(recovered.generation, 10);
        assert_eq!(recovered.params, latest);
        assert!(!recovered.formatted_fresh);
        assert_eq!(flash.write_calls, writes_before);
        assert_eq!(flash.erase_calls, erases_before);
    }

    // spec: openspec/specs/param-store/spec.md#Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    #[test]
    fn every_single_bit_crc32c_flip_and_mid_write_power_cut_fall_back_safely() {
        let params_v1 = ParamBlock::ark_fpv_default();
        let rec = encode_record(7, &params_v1);
        assert_eq!(decode_record(&rec), Ok((7, params_v1)));

        // Exhaustively flip every single bit across all 256 bytes (2048 single-bit corruptions) and
        // verify `CRC-32C` / header validation rejects 100% of them.
        for byte_idx in 0..PARAM_RECORD_SIZE {
            for bit in 0..8 {
                let mut mutated = rec;
                mutated[byte_idx] ^= 1u8 << bit;
                assert!(
                    decode_record(&mutated).is_err(),
                    "bit flip at byte {byte_idx} bit {bit} escaped detection"
                );
            }
        }

        // Now verify multi-generation fallback on both mid-write power loss and single-bit corruption:
        let mut flash = StrictH7SimFlash::new(2048);
        let mut store = ParamStore::new(0, 1024, 1024).unwrap();
        store.load_or_init(&mut flash, &params_v1).unwrap();

        let mut params_v2 = params_v1;
        params_v2.gyro_bias_rad_s = [0.012, -0.008, 0.003];
        store.save(&mut flash, &params_v2).unwrap(); // generation 2 in slot 1

        // Simulate brownout mid-way through slot 2 (generation 3):
        let mut params_v3 = params_v2;
        params_v3.accel_bias_m_s2 = [0.25, -0.15, 0.05];
        flash.fail_second_flashword_once = true;
        assert_eq!(
            store.save(&mut flash, &params_v3),
            Err(ParamStoreError::Flash(SimFlashErr::SimulatedPowerCut))
        );

        // Reboot after brownout: skips torn slot 2, recovers generation 2, and appends generation 3
        // into clean slot 3 without touching torn slot 2!
        let mut recovered_store = ParamStore::new(0, 1024, 1024).unwrap();
        let outcome = recovered_store
            .load_or_init(&mut flash, &params_v1)
            .unwrap();
        assert_eq!(outcome.generation, 2);
        assert_eq!(outcome.params, params_v2);
        assert_eq!(outcome.corrupt_slots_skipped, 1);

        let gen3 = recovered_store.save(&mut flash, &params_v3).unwrap();
        assert_eq!(gen3, 3);

        // Flip 1 bit in slot 3's payload -> falls back to generation 2 on next boot:
        flash.bytes[3 * PARAM_RECORD_SIZE + 20] ^= 0x04;
        let mut fallback_store = ParamStore::new(0, 1024, 1024).unwrap();
        let fb = fallback_store.load_or_init(&mut flash, &params_v1).unwrap();
        assert_eq!(fb.generation, 2);
        assert_eq!(fb.params, params_v2);
        assert_eq!(fb.corrupt_slots_skipped, 2);

        // Totally garbage non-blank flash returns `CorruptNoFallback` until explicitly formatted:
        flash.bytes.fill(0xA5);
        let mut corrupt_store = ParamStore::new(0, 1024, 1024).unwrap();
        assert_eq!(
            corrupt_store.load_or_init(&mut flash, &params_v1),
            Err(ParamStoreError::CorruptNoFallback)
        );
        assert!(!corrupt_store.is_mounted());
        let formatted = corrupt_store
            .format_with_defaults(&mut flash, &params_v1)
            .unwrap();
        assert_eq!(formatted.generation, 1);
        assert_eq!(formatted.params, params_v1);
        assert_eq!(corrupt_store.cached(), Some(&params_v1));

        // Verify Identity rotation round-trips cleanly across cold mount:
        let mut id_params = params_v1;
        id_params.imu_rotation = BoardRotation::Identity;
        corrupt_store.save(&mut flash, &id_params).unwrap();
        let mut id_reload = ParamStore::new(0, 1024, 1024).unwrap();
        assert_eq!(
            id_reload
                .load_or_init(&mut flash, &params_v1)
                .unwrap()
                .params
                .imu_rotation,
            BoardRotation::Identity
        );

        // Verify when ONE sector has garbage and the other is blank (0xFF), `load_or_init` returns
        // `CorruptNoFallback` rather than formatting over non-blank flash without explicit consent:
        let mut half_corrupt = StrictH7SimFlash::new(2048);
        half_corrupt.bytes[0..256].fill(0x5A); // Sector A dirty/corrupt, Sector B blank
        let mut half_store = ParamStore::new(0, 1024, 1024).unwrap();
        assert_eq!(
            half_store.load_or_init(&mut half_corrupt, &params_v1),
            Err(ParamStoreError::CorruptNoFallback)
        );

        // Verify generation 0 and u32::MAX records are rejected even when CRC-32C matches:
        for bad_gen in [0u32, u32::MAX] {
            let bad_rec = encode_record(bad_gen, &params_v1);
            assert_eq!(
                decode_record(&bad_rec),
                Err(ParamRecordError::InvalidGeneration(bad_gen))
            );
        }

        // Verify invalid ParamBlock bounds (`NaN`, `<= 0.0` scale, `< 50 Hz` PWM, `> 2` domain) are rejected:
        for invalid in [
            ParamBlock {
                gyro_bias_rad_s: [f32::NAN, 0.0, 0.0],
                ..params_v1
            },
            ParamBlock {
                accel_bias_m_s2: [0.0, f32::INFINITY, 0.0],
                ..params_v1
            },
            ParamBlock {
                accel_scale: [1.0, 0.0, 1.0],
                ..params_v1
            },
            ParamBlock {
                actuator_pwm_hz: 49,
                ..params_v1
            },
            ParamBlock {
                vehicle_domain: 3,
                ..params_v1
            },
        ] {
            assert!(!invalid.is_valid());
            assert_eq!(
                corrupt_store.save(&mut flash, &invalid),
                Err(ParamStoreError::InvalidParamBlock)
            );
        }

        // Verify geometry guards (overlapping sectors, undersized capacity, unaligned offsets):
        assert_eq!(
            ParamStore::new(0, 512, 1024),
            Err(ParamStoreError::InvalidGeometry)
        );
        assert_eq!(
            ParamStore::new(16, 1040, 1024),
            Err(ParamStoreError::InvalidGeometry)
        );
        let mut out_of_bounds_store = ParamStore::new(0, 2048, 1024).unwrap();
        assert_eq!(
            out_of_bounds_store.load_or_init(&mut flash, &params_v1),
            Err(ParamStoreError::InvalidGeometry)
        );

        // Verify Sector B -> Sector A rollover erases Sector A (`0..1024`) and preserves Sector B (`1024..2048`):
        let mut roll_flash = StrictH7SimFlash::new(2048);
        let mut roll_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut p = params_v1;
        roll_store.load_or_init(&mut roll_flash, &p).unwrap(); // Sector A slot 0 (gen 1)
        for g in 2..=8u16 {
            p.actuator_pwm_hz = 400 + g;
            roll_store.save(&mut roll_flash, &p).unwrap();
        }
        // After gen 8: Sector B holds gens 5, 6, 7, 8 (full). Next save (gen 9) MUST erase Sector A (0..1024)
        // and write gen 9 into Sector A slot 0 while keeping Sector B slot 3 (gen 8) intact!
        p.actuator_pwm_hz = 409;
        assert_eq!(roll_store.save(&mut roll_flash, &p).unwrap(), 9);
        let mut slot_a0 = [0u8; PARAM_RECORD_SIZE];
        let mut slot_a1 = [0u8; PARAM_RECORD_SIZE];
        let mut slot_b3 = [0u8; PARAM_RECORD_SIZE];
        roll_flash.read(0, &mut slot_a0).unwrap();
        roll_flash.read(256, &mut slot_a1).unwrap();
        roll_flash.read(1024 + 3 * 256, &mut slot_b3).unwrap();
        assert_eq!(decode_record(&slot_a0).unwrap().0, 9);
        assert_eq!(decode_record(&slot_b3).unwrap().0, 8);
        assert_eq!(decode_record(&slot_a1), Err(ParamRecordError::ErasedSlot));
    }

    // spec: openspec/specs/param-store/spec.md#Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    #[test]
    fn uncorrectable_ecc_flashwords_skip_to_predecessor_and_preserve_unrelated_processor_faults() {
        // 1. Pre-probe entry guard: ONLY clean registers (or benign `SNECCERR`) may enter a probe;
        // any pre-existing `DBECCERR`, `IMPRECISERR`, `PRECISERR`, or `BUSFAULTPENDED` aborts before
        // touching `FLASH_CCR2` / `SCB->CFSR` / `SCB->SHCSR`!
        assert!(stm32h7_can_start_flashword_probe(0, 0, 0));
        assert!(stm32h7_can_start_flashword_probe(
            STM32H7_FLASH_SR_SNECCERR,
            0x0001_0001, // unrelated MMFSR / UFSR bits outside BFSR do not falsely block or get cleared
            0,
        ));
        assert!(!stm32h7_can_start_flashword_probe(
            STM32H7_FLASH_SR_DBECCERR,
            0,
            0
        ));
        assert!(!stm32h7_can_start_flashword_probe(
            0,
            STM32H7_SCB_CFSR_IMPRECISERR,
            0
        ));
        assert!(!stm32h7_can_start_flashword_probe(
            0,
            STM32H7_SCB_CFSR_PRECISERR,
            0
        ));
        assert!(!stm32h7_can_start_flashword_probe(
            0,
            0,
            STM32H7_SCB_SHCSR_BUSFAULTPENDED
        ));

        // 2. Post-probe classifier & selective clear masks:
        let probed_addr = 0x081C_0060_u32; // Bank 2 offset 0x000C_0060 -> fw_index = 0x6003
        let probed_fw = 0x6003_u32;

        // Clean read:
        assert_eq!(
            evaluate_stm32h7_flashword_probe(Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: 0,
                flash_ecc_far: 0,
                scb_cfsr: 0,
                scb_bfar: 0,
                scb_shcsr: 0,
            }),
            Stm32h7FlashwordProbeDecision {
                outcome: Stm32h7FlashwordReadOutcome::Clean,
                flash_ccr_clear_mask: 0,
                scb_cfsr_clear_mask: 0,
                clear_busfault_pended: false,
            }
        );

        // Single-bit ECC corrected: clears ONLY `SNECCERR`:
        assert_eq!(
            evaluate_stm32h7_flashword_probe(Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_SNECCERR,
                flash_ecc_far: probed_fw,
                scb_cfsr: 0,
                scb_bfar: 0,
                scb_shcsr: 0,
            }),
            Stm32h7FlashwordProbeDecision {
                outcome: Stm32h7FlashwordReadOutcome::SingleBitCorrected,
                flash_ccr_clear_mask: STM32H7_FLASH_SR_SNECCERR,
                scb_cfsr_clear_mask: 0,
                clear_busfault_pended: false,
            }
        );

        // Isolated flashword `DBECCERR` (both `BFSR == 0` under `BFHFNMIGN` and `BFARVALID | PRECISERR`
        // pointing at word `+28` inside the same 32B flashword): clears ONLY `DBECCERR` and `0x8200`!
        assert_eq!(
            evaluate_stm32h7_flashword_probe(Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: 0x8000 | probed_fw,
                scb_cfsr: 0,
                scb_bfar: 0,
                scb_shcsr: 0,
            }),
            Stm32h7FlashwordProbeDecision {
                outcome: Stm32h7FlashwordReadOutcome::UncorrectableSlotEcc,
                flash_ccr_clear_mask: STM32H7_FLASH_SR_DBECCERR,
                scb_cfsr_clear_mask: 0,
                clear_busfault_pended: false,
            }
        );
        assert_eq!(
            evaluate_stm32h7_flashword_probe(Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR | STM32H7_FLASH_SR_SNECCERR,
                flash_ecc_far: 0x8000 | probed_fw,
                scb_cfsr: 0x0001_0000 | STM32H7_SCB_CFSR_BFARVALID | STM32H7_SCB_CFSR_PRECISERR,
                scb_bfar: probed_addr + 28,
                scb_shcsr: STM32H7_SCB_SHCSR_BUSFAULTPENDED,
            }),
            Stm32h7FlashwordProbeDecision {
                outcome: Stm32h7FlashwordReadOutcome::UncorrectableSlotEcc,
                flash_ccr_clear_mask: STM32H7_FLASH_SR_DBECCERR | STM32H7_FLASH_SR_SNECCERR,
                // Preserves UFSR bit 16 (`0x0001_0000`) while clearing only `BFARVALID | PRECISERR`:
                scb_cfsr_clear_mask: STM32H7_SCB_CFSR_BFARVALID | STM32H7_SCB_CFSR_PRECISERR,
                clear_busfault_pended: true,
            }
        );
        // `PRECISERR` without `BFARVALID` (`0x0200`) ignores stale `SCB->BFAR` when `DBECCERR` + `ECC_FAR` match:
        assert_eq!(
            evaluate_stm32h7_flashword_probe(Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: probed_fw,
                scb_cfsr: STM32H7_SCB_CFSR_PRECISERR,
                scb_bfar: 0xDEAD_BEE0,
                scb_shcsr: 0,
            }),
            Stm32h7FlashwordProbeDecision {
                outcome: Stm32h7FlashwordReadOutcome::UncorrectableSlotEcc,
                flash_ccr_clear_mask: STM32H7_FLASH_SR_DBECCERR,
                scb_cfsr_clear_mask: STM32H7_SCB_CFSR_PRECISERR,
                clear_busfault_pended: false,
            }
        );

        // Regression proof for Finding 2: mixed `CFSR = 0x8600` (`BFARVALID | PRECISERR | IMPRECISERR`),
        // `BFAR` in another flashword (`probed_addr + 32`), `BFARVALID` without `PRECISERR`, pended
        // fault with `BFSR == 0`, mismatched `ECC_FA2R`, or `PRECISERR` without `DBECCERR` MUST ALL
        // classify as `UnrelatedBusFault` with ZERO register clear masks!
        assert_eq!(
            classify_stm32h7_flashword_probe(
                probed_fw,
                STM32H7_FLASH_SR_DBECCERR,
                probed_fw,
                0x0000_8600, // BFARVALID | PRECISERR | IMPRECISERR
            ),
            Stm32h7FlashwordReadOutcome::UnrelatedBusFault
        );
        for unrelated_snap in [
            // Matching DBECCERR + matching BFAR, but asynchronous IMPRECISERR also latched (`0x8600`):
            Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: probed_fw,
                scb_cfsr: 0x0000_8600,
                scb_bfar: probed_addr,
                scb_shcsr: STM32H7_SCB_SHCSR_BUSFAULTPENDED,
            },
            // Matching DBECCERR, but SCB->BFAR points to a DIFFERENT flashword (`probed_addr + 32`):
            Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: probed_fw,
                scb_cfsr: STM32H7_SCB_CFSR_BFARVALID | STM32H7_SCB_CFSR_PRECISERR,
                scb_bfar: probed_addr + 32,
                scb_shcsr: 0,
            },
            // Matching DBECCERR, but BFARVALID set without PRECISERR (`0x8000`):
            Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: probed_fw,
                scb_cfsr: STM32H7_SCB_CFSR_BFARVALID,
                scb_bfar: probed_addr,
                scb_shcsr: 0,
            },
            // Matching DBECCERR, BFSR == 0, but BUSFAULTPENDED was pended externally:
            Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: probed_fw,
                scb_cfsr: 0,
                scb_bfar: 0,
                scb_shcsr: STM32H7_SCB_SHCSR_BUSFAULTPENDED,
            },
            // DBECCERR on a DIFFERENT flashword index (`0x6004`):
            Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: probed_fw + 1,
                scb_cfsr: STM32H7_SCB_CFSR_BFARVALID | STM32H7_SCB_CFSR_PRECISERR,
                scb_bfar: probed_addr,
                scb_shcsr: 0,
            },
            // BusFault (`PRECISERR`) without `DBECCERR`:
            Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: 0,
                flash_ecc_far: probed_fw,
                scb_cfsr: STM32H7_SCB_CFSR_PRECISERR,
                scb_bfar: probed_addr,
                scb_shcsr: 0,
            },
        ] {
            let dec = evaluate_stm32h7_flashword_probe(unrelated_snap);
            assert_eq!(dec.outcome, Stm32h7FlashwordReadOutcome::UnrelatedBusFault);
            assert_eq!(dec.flash_ccr_clear_mask, 0);
            assert_eq!(dec.scb_cfsr_clear_mask, 0);
            assert!(!dec.clear_busfault_pended);
        }

        // 3. Unreadable newest slot in the SAME sector (`Sector A` slot 1 has DBECCERR on 2nd 32B flashword):
        let mut flash = StrictH7SimFlash::new(2048);
        let p1 = ParamBlock::ark_fpv_default();
        let mut p2 = p1;
        p2.actuator_pwm_hz = 420;
        let mut p3 = p2;
        p3.actuator_pwm_hz = 440;

        let mut store = ParamStore::new(0, 1024, 1024).unwrap();
        store.load_or_init_ecc(&mut flash, &p1).unwrap(); // gen 1 in Sector A slot 0 (fw 0..8)
        store.save_ecc(&mut flash, &p2).unwrap(); // gen 2 in Sector A slot 1 (fw 8..16)

        // Mark second flashword of slot 1 (`fw = 9`) with uncorrectable ECC:
        flash.uncorrectable_ecc_flashwords.push(9);
        let mut reboot_same = ParamStore::new(0, 1024, 1024).unwrap();
        let recovered_same = reboot_same.load_or_init_ecc(&mut flash, &p1).unwrap();
        assert_eq!(recovered_same.generation, 1);
        assert_eq!(recovered_same.params, p1);
        assert_eq!(recovered_same.corrupt_slots_skipped, 1);

        // Subsequent save skips ECC-damaged slot 1 and writes cleanly into erased slot 2 (`fw 16..24`)!
        assert_eq!(reboot_same.save_ecc(&mut flash, &p3).unwrap(), 2);

        // 4. Unreadable newest slot in the ALTERNATE sector (`Sector B` slot 0 has DBECCERR after rollover):
        let mut p4 = p3;
        p4.actuator_pwm_hz = 460;
        let mut p5 = p4;
        p5.actuator_pwm_hz = 480;
        assert_eq!(reboot_same.save_ecc(&mut flash, &p4).unwrap(), 3); // Sector A slot 3 (Sector A now full)
        assert_eq!(reboot_same.save_ecc(&mut flash, &p5).unwrap(), 4); // Compacts to Sector B slot 0 (`fw 32..40`)

        // Mark Sector B slot 0 (`fw = 32`) with uncorrectable ECC (e.g. power cut during compaction write):
        flash.uncorrectable_ecc_flashwords.push(32);
        let mut reboot_alt = ParamStore::new(0, 1024, 1024).unwrap();
        let recovered_alt = reboot_alt.load_or_init_ecc(&mut flash, &p1).unwrap();
        assert_eq!(recovered_alt.generation, 3);
        assert_eq!(recovered_alt.params, p4);
        assert_eq!(recovered_alt.corrupt_slots_skipped, 2);

        // Saving now erases Sector B (clearing the ECC-damaged flashword `fw = 32`!) and writes gen 4 cleanly:
        assert_eq!(reboot_alt.save_ecc(&mut flash, &p5).unwrap(), 4);
        assert!(!flash.uncorrectable_ecc_flashwords.contains(&32));

        // 5. Unrelated device/bus read error (`DeviceBusFault`, `is_uncorrectable_slot_error == false`)
        // MUST NOT be swallowed as a corrupt slot — it propagates immediately!
        assert!(
            <&mut StrictH7SimFlash as SlotReadFlash>::is_uncorrectable_slot_error(
                &SimFlashErr::UncorrectableEcc
            )
        );
        assert!(
            !<&mut StrictH7SimFlash as SlotReadFlash>::is_uncorrectable_slot_error(
                &SimFlashErr::DeviceBusFault
            )
        );

        flash.device_bus_fault_offset = Some(256);
        let mut bus_err_store = ParamStore::new(0, 1024, 1024).unwrap();
        assert_eq!(
            bus_err_store.load_or_init_ecc(&mut flash, &p1),
            Err(ParamStoreError::Flash(SimFlashErr::DeviceBusFault))
        );
        assert!(!bus_err_store.is_mounted());
    }

    // spec: openspec/specs/param-store/spec.md#Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    #[test]
    fn same_store_retries_after_partial_write_or_failed_readback_never_double_write_and_unmounted_saves_fail()
     {
        let defaults = ParamBlock::ark_fpv_default();
        let mut updated = defaults;
        updated.gyro_bias_rad_s = [0.005, -0.004, 0.003];

        // 1. Fresh unmounted ParamStore AND a PREVIOUSLY mounted store whose subsequent `load_or_init`
        // fails (`mark_unmounted`) MUST reject `save` / `save_if_changed` with `NotMounted` and zero writes:
        let mut flash = StrictH7SimFlash::new(2048);
        let mut unmounted = ParamStore::new(0, 1024, 1024).unwrap();
        assert_eq!(
            unmounted.save(&mut flash, &updated),
            Err(ParamStoreError::NotMounted)
        );
        assert_eq!(
            unmounted.save_if_changed(&mut flash, &updated),
            Err(ParamStoreError::NotMounted)
        );
        assert_eq!(flash.write_calls, 0);

        unmounted.load_or_init(&mut flash, &defaults).unwrap();
        assert!(unmounted.is_mounted());
        flash.bytes[0..256].fill(0xA5); // Corrupt Sector A slot 0 so reload fails with CorruptNoFallback
        let writes_before_failed_reload = flash.write_calls;
        assert_eq!(
            unmounted.load_or_init(&mut flash, &defaults),
            Err(ParamStoreError::CorruptNoFallback)
        );
        assert!(!unmounted.is_mounted());
        assert_eq!(unmounted.generation(), 0);
        assert_eq!(unmounted.cached(), None);
        assert_eq!(
            unmounted.save(&mut flash, &updated),
            Err(ParamStoreError::NotMounted)
        );
        assert_eq!(
            unmounted.save_if_changed(&mut flash, &updated),
            Err(ParamStoreError::NotMounted)
        );
        assert_eq!(flash.write_calls, writes_before_failed_reload);

        // 2. Same-store retry after a partial write (2nd 32B flashword brownout) advances past the
        // torn slot via `rescan_mounted` and succeeds (`Ok(2)`) with ZERO double-writes:
        let mut retry_flash = StrictH7SimFlash::new(2048);
        let mut store = ParamStore::new(0, 1024, 1024).unwrap();
        store.load_or_init(&mut retry_flash, &defaults).unwrap(); // gen 1 in slot 0

        retry_flash.fail_second_flashword_once = true;
        assert_eq!(
            store.save(&mut retry_flash, &updated),
            Err(ParamStoreError::Flash(SimFlashErr::SimulatedPowerCut))
        );
        assert_eq!(store.generation(), 1);
        assert_eq!(store.cached(), Some(&defaults));

        // Retry on the SAME `ParamStore` instance -> writes gen 2 into clean slot 2 (skipping torn slot 1)!
        assert_eq!(store.save(&mut retry_flash, &updated), Ok(2));
        assert_eq!(store.generation(), 2);
        assert_eq!(store.cached(), Some(&updated));

        // 3. Same-store retry after a completed Flash write whose immediate readback failed:
        // (a) Transient readback byte glitch (`ReadbackVerifyFailed`) followed by `save_if_changed`:
        //     rescan discovers `v3` already committed validly at gen 3 and performs zero redundant writes!
        let mut v3 = updated;
        v3.actuator_pwm_hz = 450;
        retry_flash.corrupt_readback_once = true;
        assert_eq!(
            store.save_if_changed(&mut retry_flash, &v3),
            Err(ParamStoreError::ReadbackVerifyFailed)
        );
        let writes_after_committed_v3 = retry_flash.write_calls;
        assert_eq!(store.save_if_changed(&mut retry_flash, &v3), Ok(false));
        assert_eq!(store.generation(), 3);
        assert_eq!(store.cached(), Some(&v3));
        assert_eq!(retry_flash.write_calls, writes_after_committed_v3);

        // (b) Transient readback bus error (`Flash(DeviceBusFault)`) followed by unconditional `save(v4)`:
        //     Sector A had slot 0 (gen 1), slot 1 (torn), slot 2 (gen 2), slot 3 (gen 3) -> full, so
        //     saving `v4` compacts into Sector B slot 0 (gen 4), readback fails once, and retrying
        //     `save(v5)` rescans Sector B slot 0 (gen 4) and writes `v5` into Sector B slot 1 (gen 5)
        //     without double-writing Sector B slot 0!
        let mut v4 = v3;
        v4.actuator_pwm_hz = 460;
        retry_flash.fail_readback_err_once = true;
        assert_eq!(
            store.save(&mut retry_flash, &v4),
            Err(ParamStoreError::Flash(SimFlashErr::DeviceBusFault))
        );
        let mut v5 = v4;
        v5.actuator_pwm_hz = 470;
        assert_eq!(store.save(&mut retry_flash, &v5), Ok(5));
        assert_eq!(store.generation(), 5);
        assert_eq!(store.cached(), Some(&v5));
    }

    // spec: openspec/specs/param-store/spec.md#Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    #[test]
    fn equal_generation_tie_breaking_rescan_fault_propagation_and_plain_norflash_drivers() {
        let p1 = ParamBlock::default();
        let mut p2 = p1;
        p2.actuator_pwm_hz = 420;
        let mut p3 = p2;
        p3.actuator_pwm_hz = 440;

        // 1. Trigger `rescan_mounted` while `Sector B` (`sector == 1`) is active and verify hard
        // `DeviceBusFault` propagation during rescan:
        let mut flash = StrictH7SimFlash::new(2048);
        let mut store = ParamStore::new(0, 1024, 1024).unwrap();
        store.load_or_init_ecc(&mut flash, &p1).unwrap();
        assert_eq!(store.save_ecc(&mut flash, &p2), Ok(2));
        assert_eq!(store.save_ecc(&mut flash, &p3), Ok(3));
        assert_eq!(store.save_ecc(&mut flash, &p2), Ok(4)); // Sector A full
        assert_eq!(store.save_ecc(&mut flash, &p3), Ok(5)); // Sector B slot 0

        flash.corrupt_readback_once = true;
        assert_eq!(
            store.save_ecc(&mut flash, &p2),
            Err(ParamStoreError::ReadbackVerifyFailed)
        );
        for fault_offset in [0_u32, 1024_u32, 1280_u32] {
            flash.device_bus_fault_offset = Some(fault_offset);
            assert_eq!(
                store.save_ecc(&mut flash, &p1),
                Err(ParamStoreError::Flash(SimFlashErr::DeviceBusFault))
            );
        }
        flash.device_bus_fault_offset = None;
        assert_eq!(store.save_if_changed_ecc(&mut flash, &p2), Ok(false));
        assert_eq!(store.generation(), 6);

        // 2. Equal-generation deterministic tie-breaking (`>` not `>=`):
        // - Within a sector, slot `0` (`p1`, gen `1`) beats duplicate gen `1` (`p2`) in slot `1`.
        // - Across sectors, `Sector A` (`p1`, gen `1`) beats duplicate gen `1` (`p3`) in `Sector B`.
        let mut tie_flash = StrictH7SimFlash::new(2048);
        tie_flash.bytes[0..256].copy_from_slice(&encode_record(1, &p1));
        tie_flash.bytes[256..512].copy_from_slice(&encode_record(1, &p2));
        tie_flash.bytes[1024..1280].copy_from_slice(&encode_record(1, &p3));
        let mut tie_store = ParamStore::new(0, 1024, 1024).unwrap();
        let tie_out = tie_store.load_or_init_ecc(&mut tie_flash, &p1).unwrap();
        assert_eq!(tie_out.generation, 1);
        assert_eq!(tie_out.params, p1);

        // 3. Third-party driver implementing ONLY `ErrorType + ReadNorFlash + NorFlash`
        // (NO `SlotReadFlash` implementation!) works directly with `ParamStore` primary methods:
        struct ExternalNorFlashOnly(StrictH7SimFlash);
        impl ErrorType for ExternalNorFlashOnly {
            type Error = SimFlashErr;
        }
        impl ReadNorFlash for ExternalNorFlashOnly {
            const READ_SIZE: usize = 1;
            fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
                self.0.read(offset, bytes)
            }
            fn capacity(&self) -> usize {
                self.0.capacity()
            }
        }
        impl NorFlash for ExternalNorFlashOnly {
            const WRITE_SIZE: usize = 32;
            const ERASE_SIZE: usize = 1024;
            fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
                self.0.erase(from, to)
            }
            fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
                self.0.write(offset, bytes)
            }
        }

        let mut ext_flash = ExternalNorFlashOnly(StrictH7SimFlash::new(2048));
        let mut ext_store = ParamStore::new(0, 1024, 1024).unwrap();
        let init_out = ext_store.load_or_init(&mut ext_flash, &p1).unwrap();
        assert_eq!(init_out.generation, 1);
        assert!(ext_store.save_if_changed(&mut ext_flash, &p2).unwrap());
        assert!(!ext_store.save_if_changed(&mut ext_flash, &p2).unwrap());
        assert_eq!(ext_store.save(&mut ext_flash, &p3).unwrap(), 3);
        let fmt_out = ext_store.format_with_defaults(&mut ext_flash, &p1).unwrap();
        assert_eq!(fmt_out.generation, 1);
    }

    // spec: firmware-bsp / `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and `< 2 ms` `1 kHz` `CommandMux` bridge
    #[test]
    fn rc_receiver_mode_roundtrip_and_bbpm_v1_zero_byte_compatibility() {
        assert_eq!(RcReceiverMode::default(), RcReceiverMode::Auto);
        for (raw, expected) in [
            (0_u8, RcReceiverMode::Auto),
            (1_u8, RcReceiverMode::GhstHalfDuplexPc6),
            (2_u8, RcReceiverMode::CrsfFullDuplexPc6Pc7),
            (3_u8, RcReceiverMode::GhstHalfDuplexPc7),
        ] {
            assert_eq!(expected.to_raw(), raw);
            assert_eq!(RcReceiverMode::from_raw(raw), Some(expected));

            let block = ParamBlock {
                rc_receiver_mode: expected,
                ..ParamBlock::ark_fpv_default()
            };
            let rec = encode_record(7, &block);
            assert_eq!(rec[PAYLOAD_OFFSET + 40], raw);
            assert_eq!(decode_record(&rec), Ok((7, block)));
        }

        // Legacy BBPM v1 prefix (payload byte 40 == 0, bytes 41..48 == 0) decodes identically to Auto:
        let legacy_rec = encode_record(1, &ParamBlock::ark_fpv_default());
        assert_eq!(
            &legacy_rec[PAYLOAD_OFFSET + 40..PAYLOAD_OFFSET + 48],
            &[0u8; 8]
        );
        let (_, decoded_legacy) = decode_record(&legacy_rec).unwrap();
        assert_eq!(decoded_legacy.rc_receiver_mode, RcReceiverMode::Auto);
        assert_eq!(decoded_legacy.rc_policy, RcPolicy::Required);

        // Out-of-range raw RcReceiverMode values (`4..=255`) and non-zero reserved tail bytes (`42..48`) fail closed:
        for bad_raw in [4_u8, 5_u8, 0xFF_u8] {
            assert_eq!(RcReceiverMode::from_raw(bad_raw), None);
            let mut bad_rec = legacy_rec;
            bad_rec[PAYLOAD_OFFSET + 40] = bad_raw;
            let crc = CRC32C.checksum(&bad_rec[..CRC_OFFSET]);
            bad_rec[CRC_OFFSET..PARAM_RECORD_SIZE].copy_from_slice(&crc.to_le_bytes());
            assert_eq!(
                decode_record(&bad_rec),
                Err(ParamRecordError::InvalidPayload)
            );
        }

        for reserved_idx in 42..48 {
            let mut bad_tail = legacy_rec;
            bad_tail[PAYLOAD_OFFSET + reserved_idx] = 1;
            let crc = CRC32C.checksum(&bad_tail[..CRC_OFFSET]);
            bad_tail[CRC_OFFSET..PARAM_RECORD_SIZE].copy_from_slice(&crc.to_le_bytes());
            assert_eq!(
                decode_record(&bad_tail),
                Err(ParamRecordError::InvalidPayload)
            );
        }
    }

    // spec: param-store / Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    #[test]
    fn rc_policy_roundtrip_legacy_default_and_invalid_raw_rejection() {
        assert_eq!(RcPolicy::default(), RcPolicy::Required);
        for (raw, policy) in [(0_u8, RcPolicy::Required), (1_u8, RcPolicy::Optional)] {
            assert_eq!(policy.to_raw(), raw);
            assert_eq!(RcPolicy::from_raw(raw), Some(policy));

            let block = ParamBlock {
                rc_policy: policy,
                ..ParamBlock::default()
            };
            let rec = encode_record(9, &block);
            assert_eq!(rec[PAYLOAD_OFFSET + 41], raw);
            assert_eq!(&rec[PAYLOAD_OFFSET + 42..PAYLOAD_OFFSET + 48], &[0u8; 6]);
            assert_eq!(decode_record(&rec), Ok((9, block)));
        }

        let mut flash = StrictH7SimFlash::new(2048);
        let mut store = ParamStore::new(0, 1024, 1024).unwrap();
        let defaults = ParamBlock::default();
        let boot = store.load_or_init(&mut flash, &defaults).unwrap();
        assert_eq!(boot.params.rc_policy, RcPolicy::Required);

        let opt_block = ParamBlock {
            rc_policy: RcPolicy::Optional,
            ..defaults
        };
        assert!(store.save_if_changed(&mut flash, &opt_block).unwrap());
        assert!(!store.save_if_changed(&mut flash, &opt_block).unwrap());

        let mut reload_store = ParamStore::new(0, 1024, 1024).unwrap();
        let writes_before = flash.write_calls;
        let erases_before = flash.erase_calls;
        let reloaded = reload_store.load_or_init(&mut flash, &defaults).unwrap();
        assert_eq!(reloaded.params.rc_policy, RcPolicy::Optional);
        assert_eq!(flash.write_calls, writes_before);
        assert_eq!(flash.erase_calls, erases_before);

        let base_rec = encode_record(1, &defaults);
        for bad_policy in [2_u8, 3_u8, 128_u8, 0xFF_u8] {
            assert_eq!(RcPolicy::from_raw(bad_policy), None);
            let mut bad_rec = base_rec;
            bad_rec[PAYLOAD_OFFSET + 41] = bad_policy;
            let crc = CRC32C.checksum(&bad_rec[..CRC_OFFSET]);
            bad_rec[CRC_OFFSET..PARAM_RECORD_SIZE].copy_from_slice(&crc.to_le_bytes());
            assert_eq!(
                decode_record(&bad_rec),
                Err(ParamRecordError::InvalidPayload)
            );
        }
    }

    // spec: actuator-pwm / Pre-parameter universal zero-pulse configuration and per-domain PWM rate selection
    #[test]
    fn boot_param_state_keeps_zero_pulses_on_rover_read_failure_and_skips_redundant_reconfig() {
        use crate::actuator::ActuatorConfig;
        use crate::mixer::domain_actuator_config;
        use bbwire::VehicleDomain;

        assert_eq!(decode_vehicle_domain(0), VehicleDomain::Quadcopter);
        assert_eq!(decode_vehicle_domain(1), VehicleDomain::Rover);
        assert_eq!(decode_vehicle_domain(2), VehicleDomain::SurfaceBoat);
        assert_eq!(decode_vehicle_domain(99), VehicleDomain::Quadcopter);

        let quad_defaults = ParamBlock::default();
        let rover_params = ParamBlock {
            vehicle_domain: 1,
            actuator_pwm_hz: 50,
            ..quad_defaults
        };

        // 1. Persist valid Rover parameters (`vehicle_domain = 1`) into NOR Flash.
        let mut flash = StrictH7SimFlash::new(2048);
        let mut init_store = ParamStore::new(0, 1024, 1024).unwrap();
        init_store
            .load_or_init_ecc(&mut flash, &rover_params)
            .unwrap();

        // 2. Simulate a Flash read fault (`DeviceBusFault` on slot 0) on the Rover store:
        //    `BootParamState::load_ecc` MUST retain `ActuatorConfig::all_zero_safe()` (`0 us` / `0`
        //    compare duty across all 9 channels) rather than falling back to Quad `400 Hz / 900 us`
        //    reverse pulses!
        flash.device_bus_fault_offset = Some(0);
        let mut failed_store = ParamStore::new(0, 1024, 1024).unwrap();
        let failed_boot = BootParamState::load_ecc(&mut failed_store, &mut flash, &quad_defaults);
        assert_eq!(failed_boot.status, BootParamStatus::FlashReadFailed);
        assert_eq!(failed_boot.actuator_config, ActuatorConfig::all_zero_safe());
        assert_eq!(
            failed_boot.disarmed_reconfigure_target(&ActuatorConfig::all_zero_safe(), false, true),
            None
        );
        assert_eq!(
            failed_boot.actuator_config.map_pulses_us(false, &[0.0; 9]),
            [0; 9]
        );
        assert_eq!(
            failed_boot
                .actuator_config
                .map_duties(false, &[0.0; 9], &[60_000; 9]),
            [0; 9]
        );

        // 3. Clear the transient bus fault on the exact same Rover Flash store:
        //    `BootParamState::load_ecc` recovers `Rover` (`50 Hz` / `20_000 us` period, `1_500 us`
        //    neutral on Ch 1-2, `0 us` on Ch 3-9) and yields `Some(rover_cfg)` for initial boot reconfigure.
        flash.device_bus_fault_offset = None;
        let mut clean_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut clean_boot = BootParamState::load_ecc(&mut clean_store, &mut flash, &quad_defaults);
        let expected_rover_cfg = domain_actuator_config(VehicleDomain::Rover);
        assert_eq!(
            clean_boot.status,
            BootParamStatus::Loaded {
                generation: 1,
                formatted_fresh: false,
                corrupt_slots_skipped: 0,
            }
        );
        assert_eq!(clean_boot.actuator_config, expected_rover_cfg);
        assert_eq!(clean_boot.actuator_config.pwm_hz(), 50);
        assert_eq!(
            clean_boot.actuator_config.map_pulses_us(false, &[0.0; 9]),
            [1_500, 1_500, 0, 0, 0, 0, 0, 0, 0]
        );
        assert_eq!(
            clean_boot.disarmed_reconfigure_target(&ActuatorConfig::all_zero_safe(), false, true),
            Some(expected_rover_cfg)
        );
        // Armed or pending-latch states never reconfigure timers:
        assert_eq!(
            clean_boot.disarmed_reconfigure_target(&ActuatorConfig::all_zero_safe(), true, true),
            None
        );
        assert_eq!(
            clean_boot.disarmed_reconfigure_target(&ActuatorConfig::all_zero_safe(), false, false),
            None
        );

        // 4. Identical save (`Ok(false)`) and unrelated parameter edits (`imu_rotation`, `rc_policy`)
        //    return `None` from `disarmed_reconfigure_target(&expected_rover_cfg, false, true)` so
        //    running 50 Hz timers are NOT stopped or truncated mid-pulse.
        assert!(
            !clean_boot
                .save_if_changed_ecc(&mut clean_store, &mut flash, &rover_params)
                .unwrap()
        );
        assert_eq!(
            clean_boot.disarmed_reconfigure_target(&expected_rover_cfg, false, true),
            None
        );

        let unrelated_rover_edit = ParamBlock {
            imu_rotation: BoardRotation::Identity,
            rc_policy: RcPolicy::Optional,
            ..rover_params
        };
        assert!(
            clean_boot
                .save_if_changed_ecc(&mut clean_store, &mut flash, &unrelated_rover_edit)
                .unwrap()
        );
        assert_eq!(
            clean_boot.disarmed_reconfigure_target(&expected_rover_cfg, false, true),
            None
        );

        // 5. Genuine `vehicle_domain` change (`Rover -> Quadcopter`) returns `Some(quad_cfg)`:
        let quad_edit = ParamBlock {
            vehicle_domain: 0,
            actuator_pwm_hz: 400,
            ..unrelated_rover_edit
        };
        assert!(
            clean_boot
                .save_if_changed_ecc(&mut clean_store, &mut flash, &quad_edit)
                .unwrap()
        );
        let expected_quad_cfg = domain_actuator_config(VehicleDomain::Quadcopter);
        assert_eq!(
            clean_boot.disarmed_reconfigure_target(&expected_rover_cfg, false, true),
            Some(expected_quad_cfg)
        );

        // 6. Non-blank corrupt Flash (`CorruptUnrecovered`) keeps `all_zero_safe()` across reboots
        //    without formatting over the store until an explicit `save_if_changed_ecc`.
        let mut corrupt_flash = StrictH7SimFlash::new(2048);
        corrupt_flash.bytes.fill(0xA5);
        let mut corrupt_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut corrupt_boot =
            BootParamState::load_ecc(&mut corrupt_store, &mut corrupt_flash, &quad_defaults);
        assert_eq!(corrupt_boot.status, BootParamStatus::CorruptUnrecovered);
        assert_eq!(corrupt_boot.erase_guard_check(&corrupt_flash), 0);
        assert_eq!(
            corrupt_boot.actuator_config,
            ActuatorConfig::all_zero_safe()
        );
        assert_eq!(
            corrupt_boot.disarmed_reconfigure_target(&ActuatorConfig::all_zero_safe(), false, true),
            None
        );

        assert!(
            corrupt_boot
                .save_if_changed_ecc(&mut corrupt_store, &mut corrupt_flash, &rover_params)
                .unwrap()
        );
        assert_eq!(corrupt_boot.actuator_config, expected_rover_cfg);
        assert_eq!(
            corrupt_boot.disarmed_reconfigure_target(&ActuatorConfig::all_zero_safe(), false, true),
            Some(expected_rover_cfg)
        );

        // 7. Transient `FlashReadFailed` on blank Flash persists `rover_params` at generation 1 on
        //    the first explicit `save_if_changed_ecc` (`Ok(true)`) and reports unchanged (`Ok(false)`)
        //    on the next identical save with zero additional writes:
        let mut blank_flash = StrictH7SimFlash::new(2048);
        blank_flash.device_bus_fault_offset = Some(0);
        let mut transient_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut transient_boot =
            BootParamState::load_ecc(&mut transient_store, &mut blank_flash, &quad_defaults);
        assert_eq!(transient_boot.status, BootParamStatus::FlashReadFailed);
        blank_flash.device_bus_fault_offset = None;
        assert!(
            transient_boot
                .save_if_changed_ecc(&mut transient_store, &mut blank_flash, &rover_params)
                .unwrap()
        );
        assert_eq!(blank_flash.write_calls, 1);
        assert_eq!(
            transient_boot.status,
            BootParamStatus::Loaded {
                generation: 1,
                formatted_fresh: true,
                corrupt_slots_skipped: 0,
            }
        );
        assert_eq!(transient_boot.actuator_config, expected_rover_cfg);
        assert!(
            !transient_boot
                .save_if_changed_ecc(&mut transient_store, &mut blank_flash, &rover_params)
                .unwrap()
        );
        assert_eq!(blank_flash.write_calls, 1);
        assert_eq!(
            transient_boot.status,
            BootParamStatus::Loaded {
                generation: 1,
                formatted_fresh: true,
                corrupt_slots_skipped: 0,
            }
        );
    }

    // spec: param-store / Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    // spec: actuator-pwm / Pre-parameter universal zero-pulse configuration and per-domain PWM rate selection
    #[test]
    fn power_loss_during_corrupt_and_transient_read_recovery_never_emits_quad_pulses_on_rover() {
        use crate::actuator::ActuatorConfig;
        use crate::mixer::domain_actuator_config;
        use bbwire::VehicleDomain;

        let quad_defaults = ParamBlock::default();
        let rover_params = ParamBlock {
            vehicle_domain: 1,
            actuator_pwm_hz: 50,
            ..quad_defaults
        };
        let expected_rover_cfg = domain_actuator_config(VehicleDomain::Rover);
        let zero_cfg = ActuatorConfig::all_zero_safe();

        // 1. Formatting already-blank Flash performs zero unnecessary erases (`erase_calls == 0`):
        let mut already_blank = StrictH7SimFlash::new(2048);
        let mut blank_fmt_store = ParamStore::new(0, 1024, 1024).unwrap();
        let blank_fmt = blank_fmt_store
            .format_with_defaults_ecc(&mut already_blank, &rover_params)
            .unwrap();
        assert_eq!(blank_fmt.generation, 1);
        assert_eq!(already_blank.erase_calls, 0);
        assert_eq!(already_blank.write_calls, 1);

        // 2. Restart at EVERY erase / 32-byte flashword write boundary across:
        //    - both sectors corrupt (`expected_erases = 2`)
        //    - corruption confined to Sector A only (`expected_erases = 1`)
        //    - corruption confined to Sector B only (`expected_erases = 1`)
        //    - uncorrectable ECC confined to Sector A (`expected_erases = 1`) and both sectors (`2`)
        let make_corrupt_topology = |kind: u8| -> (StrictH7SimFlash, usize) {
            let mut f = StrictH7SimFlash::new(2048);
            match kind {
                0 => {
                    f.bytes.fill(0xA5);
                    (f, 2)
                }
                1 => {
                    f.bytes[0..256].fill(0xA5); // Sector A corrupt, Sector B blank
                    (f, 1)
                }
                2 => {
                    f.bytes[1024..1280].fill(0xA5); // Sector A blank, Sector B corrupt
                    (f, 1)
                }
                3 => {
                    f.uncorrectable_ecc_flashwords.push(0); // Sector A ECC fault, Sector B blank
                    (f, 1)
                }
                _ => {
                    f.uncorrectable_ecc_flashwords.extend([0, 32]); // Both sectors ECC fault
                    (f, 2)
                }
            }
        };

        for kind in 0..=4 {
            let (base_flash, expected_erases) = make_corrupt_topology(kind);
            let total_ops = expected_erases + 8; // 8 × 32B flashwords per 256B ParamBlock v2 record

            for partial_erase in [false, true] {
                for cut_op in 1..=total_ops {
                    let mut flash = base_flash.clone();
                    let mut store = ParamStore::new(0, 1024, 1024).unwrap();
                    let mut boot = BootParamState::load_ecc(&mut store, &mut flash, &quad_defaults);
                    assert_eq!(boot.status, BootParamStatus::CorruptUnrecovered);
                    assert_eq!(boot.actuator_config, zero_cfg);

                    flash.flash_ops_attempted = 0;
                    flash.fail_at_flash_op = Some(cut_op);
                    flash.partial_erase_on_fail = partial_erase;
                    assert_eq!(
                        boot.save_if_changed_ecc(&mut store, &mut flash, &rover_params),
                        Err(ParamStoreError::Flash(SimFlashErr::SimulatedPowerCut))
                    );

                    // Cold reboot on the interrupted NOR image MUST select either `0 V` zero output
                    // (`all_zero_safe`) or the recovered `Rover` 50 Hz neutral config — NEVER Quad 400 Hz!
                    let mut reboot_flash = flash.clone();
                    reboot_flash.fail_at_flash_op = None;
                    let mut reboot_store = ParamStore::new(0, 1024, 1024).unwrap();
                    let mut reboot_boot = BootParamState::load_ecc(
                        &mut reboot_store,
                        &mut reboot_flash,
                        &quad_defaults,
                    );
                    if reboot_boot.actuator_config == zero_cfg {
                        assert_eq!(reboot_boot.status, BootParamStatus::CorruptUnrecovered);
                        assert_eq!(
                            reboot_boot.actuator_config.map_pulses_us(false, &[0.0; 9]),
                            [0; 9]
                        );
                        // Completing recovery after reboot lands cleanly on Rover with 0 corrupt slots left:
                        assert!(
                            reboot_boot
                                .save_if_changed_ecc(
                                    &mut reboot_store,
                                    &mut reboot_flash,
                                    &rover_params
                                )
                                .unwrap()
                        );
                    } else {
                        assert_eq!(reboot_boot.actuator_config, expected_rover_cfg);
                        assert_eq!(
                            reboot_boot.actuator_config.map_pulses_us(false, &[0.0; 9]),
                            [1_500, 1_500, 0, 0, 0, 0, 0, 0, 0]
                        );
                    }
                    assert_eq!(reboot_boot.actuator_config, expected_rover_cfg);

                    // Retrying without rebooting from the interrupted `boot` state also converges cleanly:
                    flash.fail_at_flash_op = None;
                    assert!(
                        boot.save_if_changed_ecc(&mut store, &mut flash, &rover_params)
                            .unwrap()
                    );
                    assert_eq!(boot.actuator_config, expected_rover_cfg);
                    let mut verify_store = ParamStore::new(0, 1024, 1024).unwrap();
                    let verify_boot =
                        BootParamState::load_ecc(&mut verify_store, &mut flash, &quad_defaults);
                    assert_eq!(
                        verify_boot.status,
                        BootParamStatus::Loaded {
                            generation: 1,
                            formatted_fresh: false,
                            corrupt_slots_skipped: 0,
                        }
                    );
                    assert_eq!(verify_boot.actuator_config, expected_rover_cfg);
                }
            }

            // Uninterrupted recovery performs the exact minimal sector-erase count (`1` or `2`):
            let (mut clean_run, _) = make_corrupt_topology(kind);
            let mut clean_store = ParamStore::new(0, 1024, 1024).unwrap();
            let mut clean_boot =
                BootParamState::load_ecc(&mut clean_store, &mut clean_run, &quad_defaults);
            assert!(
                clean_boot
                    .save_if_changed_ecc(&mut clean_store, &mut clean_run, &rover_params)
                    .unwrap()
            );
            assert_eq!(clean_run.erase_calls, expected_erases);
            assert_eq!(clean_run.write_calls, 1);
        }

        // 3. Transient `FlashReadFailed` followed by readable corrupt storage:
        //    - Persistent read fault returns `Err(Flash(DeviceBusFault))` and stays `FlashReadFailed`.
        //    - Once readable, if the first recovery save is interrupted mid-recovery (`fail_at_flash_op = 2`),
        //      status reclassifies to `CorruptUnrecovered` (`0 V` zero output), and a retry WITHOUT
        //      rebooting recovers Rover (`Ok(true)`), followed by `Ok(false)` on an identical save!
        let mut read_then_corrupt = StrictH7SimFlash::new(2048);
        read_then_corrupt.bytes.fill(0xA5);
        read_then_corrupt.device_bus_fault_offset = Some(0);
        let mut rtc_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut rtc_boot =
            BootParamState::load_ecc(&mut rtc_store, &mut read_then_corrupt, &quad_defaults);
        assert_eq!(rtc_boot.status, BootParamStatus::FlashReadFailed);
        assert_eq!(
            rtc_boot.save_if_changed_ecc(&mut rtc_store, &mut read_then_corrupt, &rover_params),
            Err(ParamStoreError::Flash(SimFlashErr::DeviceBusFault))
        );
        assert_eq!(rtc_boot.status, BootParamStatus::FlashReadFailed);

        // Clear read fault, inject power cut after 1st sector erase on the 1st save attempt, then retry:
        read_then_corrupt.device_bus_fault_offset = None;
        read_then_corrupt.flash_ops_attempted = 0;
        read_then_corrupt.fail_at_flash_op = Some(2);
        assert_eq!(
            rtc_boot.save_if_changed_ecc(&mut rtc_store, &mut read_then_corrupt, &rover_params),
            Err(ParamStoreError::Flash(SimFlashErr::SimulatedPowerCut))
        );
        assert_eq!(rtc_boot.status, BootParamStatus::CorruptUnrecovered);
        assert_eq!(rtc_boot.actuator_config, zero_cfg);

        // Retry without rebooting succeeds (`Ok(true)`), and next identical save returns `Ok(false)`:
        assert!(
            rtc_boot
                .save_if_changed_ecc(&mut rtc_store, &mut read_then_corrupt, &rover_params)
                .unwrap()
        );
        assert_eq!(rtc_boot.actuator_config, expected_rover_cfg);
        assert!(
            !rtc_boot
                .save_if_changed_ecc(&mut rtc_store, &mut read_then_corrupt, &rover_params)
                .unwrap()
        );

        // Also verify immediate 1-step recovery when read fault clears on corrupt storage with no cut:
        let mut rtc_direct = StrictH7SimFlash::new(2048);
        rtc_direct.bytes[0..256].fill(0xA5);
        rtc_direct.device_bus_fault_offset = Some(0);
        let mut direct_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut direct_boot =
            BootParamState::load_ecc(&mut direct_store, &mut rtc_direct, &quad_defaults);
        rtc_direct.device_bus_fault_offset = None;
        assert!(
            direct_boot
                .save_if_changed_ecc(&mut direct_store, &mut rtc_direct, &rover_params)
                .unwrap()
        );
        assert_eq!(direct_boot.actuator_config, expected_rover_cfg);

        // 4. Transient `FlashReadFailed` over ALREADY-VALID Rover storage:
        //    - Identical `rover_params` save mounts with 0 writes and returns `Ok(false)`.
        //    - Changed save failing mid-write still promotes `status` to `Loaded` (`expected_rover_cfg`)
        //      from the mounted Rover slot, and retrying without rebooting appends gen 2 (`Ok(true)`).
        let mut valid_rover_flash = StrictH7SimFlash::new(2048);
        let mut seed_store = ParamStore::new(0, 1024, 1024).unwrap();
        seed_store
            .load_or_init_ecc(&mut valid_rover_flash, &rover_params)
            .unwrap();
        let writes_seeded = valid_rover_flash.write_calls;

        valid_rover_flash.device_bus_fault_offset = Some(0);
        let mut rec_same_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut rec_same_boot =
            BootParamState::load_ecc(&mut rec_same_store, &mut valid_rover_flash, &quad_defaults);
        valid_rover_flash.device_bus_fault_offset = None;
        assert!(
            !rec_same_boot
                .save_if_changed_ecc(&mut rec_same_store, &mut valid_rover_flash, &rover_params)
                .unwrap()
        );
        assert_eq!(valid_rover_flash.write_calls, writes_seeded);
        assert_eq!(rec_same_boot.actuator_config, expected_rover_cfg);
        assert_eq!(rec_same_boot.active_params, rover_params);

        valid_rover_flash.device_bus_fault_offset = Some(0);
        let mut rec_diff_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut rec_diff_boot =
            BootParamState::load_ecc(&mut rec_diff_store, &mut valid_rover_flash, &quad_defaults);
        valid_rover_flash.device_bus_fault_offset = None;
        valid_rover_flash.fail_second_flashword_once = true;
        let rover_opt = ParamBlock {
            rc_policy: RcPolicy::Optional,
            ..rover_params
        };
        assert_eq!(
            rec_diff_boot.save_if_changed_ecc(
                &mut rec_diff_store,
                &mut valid_rover_flash,
                &rover_opt
            ),
            Err(ParamStoreError::Flash(SimFlashErr::SimulatedPowerCut))
        );
        assert_eq!(rec_diff_boot.active_params, rover_params);
        assert_eq!(rec_diff_boot.actuator_config, expected_rover_cfg);
        assert_eq!(
            rec_diff_boot.status,
            BootParamStatus::Loaded {
                generation: 1,
                formatted_fresh: false,
                corrupt_slots_skipped: 0,
            }
        );
        assert!(
            rec_diff_boot
                .save_if_changed_ecc(&mut rec_diff_store, &mut valid_rover_flash, &rover_opt)
                .unwrap()
        );
        assert_eq!(rec_diff_boot.active_params, rover_opt);
        assert_eq!(
            rec_diff_boot.status,
            BootParamStatus::Loaded {
                generation: 2,
                formatted_fresh: false,
                corrupt_slots_skipped: 1,
            }
        );
        let mut verify_rec_diff_store = ParamStore::new(0, 1024, 1024).unwrap();
        let verify_rec_diff_boot = BootParamState::load_ecc(
            &mut verify_rec_diff_store,
            &mut valid_rover_flash.clone(),
            &quad_defaults,
        );
        assert_eq!(rec_diff_boot, verify_rec_diff_boot);
    }

    // spec: param-store / Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    // spec: actuator-pwm / Pre-parameter universal zero-pulse configuration and per-domain PWM rate selection
    #[test]
    fn readback_fault_retry_reconciles_live_domain_snapshot_with_zero_extra_writes() {
        use crate::mixer::domain_actuator_config;
        use bbwire::VehicleDomain;

        let quad_defaults = ParamBlock::default();
        let rover_params = ParamBlock {
            vehicle_domain: 1,
            actuator_pwm_hz: 50,
            ..quad_defaults
        };
        let quad_cfg = domain_actuator_config(VehicleDomain::Quadcopter);
        let expected_rover_cfg = domain_actuator_config(VehicleDomain::Rover);

        // 1. Both one-shot verification readback faults (`DeviceBusFault` and `ReadbackVerifyFailed`)
        //    after programming complete `rover_params` at generation 2:
        //    - Retry returns `Ok(false)` with ZERO extra physical writes.
        //    - Reconciled `BootParamState` equals a fresh `BootParamState::load_ecc` mount of the
        //      exact NOR bytes (`generation = 2`, `50 Hz`, `[1_500, 1_500, 0, ...]`).
        //    - Requests the Rover timer configuration (`Some(expected_rover_cfg)`) EXACTLY ONCE.
        for use_bus_fault in [true, false] {
            let mut flash = StrictH7SimFlash::new(2048);
            let mut store = ParamStore::new(0, 1024, 1024).unwrap();
            let mut boot = BootParamState::load_ecc(&mut store, &mut flash, &quad_defaults);
            let mut cur_cfg = quad_cfg;
            let mut reconfig_requests = 0_u32;
            assert_eq!(boot.actuator_config, quad_cfg);
            assert_eq!(flash.write_calls, 1);

            if use_bus_fault {
                flash.fail_readback_err_once = true;
                assert_eq!(
                    boot.save_if_changed_ecc(&mut store, &mut flash, &rover_params),
                    Err(ParamStoreError::Flash(SimFlashErr::DeviceBusFault))
                );
            } else {
                flash.corrupt_readback_once = true;
                assert_eq!(
                    boot.save_if_changed_ecc(&mut store, &mut flash, &rover_params),
                    Err(ParamStoreError::ReadbackVerifyFailed)
                );
            }
            assert!(store.needs_rescan());
            let writes_after_first_attempt = flash.write_calls;
            assert_eq!(writes_after_first_attempt, 2);

            // Identical retry performs zero extra writes (`Ok(false)`) and reconciles `boot`:
            assert_eq!(
                boot.save_if_changed_ecc(&mut store, &mut flash, &rover_params),
                Ok(false)
            );
            assert!(!store.needs_rescan());
            assert_eq!(flash.write_calls, writes_after_first_attempt);
            assert_eq!(boot.actuator_config.pwm_hz(), 50);
            assert_eq!(
                boot.actuator_config.map_pulses_us(false, &[0.0; 9]),
                [1_500, 1_500, 0, 0, 0, 0, 0, 0, 0]
            );

            let mut fresh_flash = flash.clone();
            let mut fresh_store = ParamStore::new(0, 1024, 1024).unwrap();
            let fresh_boot =
                BootParamState::load_ecc(&mut fresh_store, &mut fresh_flash, &quad_defaults);
            assert_eq!(boot, fresh_boot);

            if let Some(next_cfg) = boot.disarmed_reconfigure_target(&cur_cfg, false, true) {
                assert_eq!(next_cfg, expected_rover_cfg);
                cur_cfg = next_cfg;
                reconfig_requests += 1;
            }
            assert_eq!(reconfig_requests, 1);

            // Next identical save is a genuine no-op (`Ok(false)`, zero writes, `None` reconfigure):
            assert_eq!(
                boot.save_if_changed_ecc(&mut store, &mut flash, &rover_params),
                Ok(false)
            );
            assert_eq!(flash.write_calls, writes_after_first_attempt);
            assert_eq!(
                boot.disarmed_reconfigure_target(&cur_cfg, false, true),
                None
            );
            assert_eq!(boot, fresh_boot);
        }

        // 2. Pre-write power cut (`fail_at_flash_op = Some(1)`, 0 bytes written to slot 1) right
        //    after blank-Flash mount (`formatted_fresh: true`), followed by `save_if_changed_ecc(&quad_defaults)`:
        //    `rescanned == true` reconciles `formatted_fresh: false` so `boot == fresh_boot`!
        let mut prewrite_flash = StrictH7SimFlash::new(2048);
        let mut prewrite_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut prewrite_boot =
            BootParamState::load_ecc(&mut prewrite_store, &mut prewrite_flash, &quad_defaults);
        assert_eq!(
            prewrite_boot.status,
            BootParamStatus::Loaded {
                generation: 1,
                formatted_fresh: true,
                corrupt_slots_skipped: 0,
            }
        );
        prewrite_flash.flash_ops_attempted = 0;
        prewrite_flash.fail_at_flash_op = Some(1);
        assert_eq!(
            prewrite_boot.save_if_changed_ecc(
                &mut prewrite_store,
                &mut prewrite_flash,
                &rover_params
            ),
            Err(ParamStoreError::Flash(SimFlashErr::SimulatedPowerCut))
        );
        assert!(prewrite_store.needs_rescan());
        assert_eq!(
            prewrite_boot.save_if_changed_ecc(
                &mut prewrite_store,
                &mut prewrite_flash,
                &quad_defaults
            ),
            Ok(false)
        );
        let mut fresh_pw_store = ParamStore::new(0, 1024, 1024).unwrap();
        let fresh_pw_boot = BootParamState::load_ecc(
            &mut fresh_pw_store,
            &mut prewrite_flash.clone(),
            &quad_defaults,
        );
        assert_eq!(prewrite_boot, fresh_pw_boot);

        // 3. `corrupt_slots_skipped` parity across Sector A + Sector B and full-sector compaction:
        //    - Seed Sector A slot 0 (`gen 1`), tear Sector A slot 1 (`1` corrupt in A), corrupt
        //      Sector B slots 1 & 2 (`2` corrupt in B), preserve across genuine no-ops and appends, and
        //      verify compacting into Sector B clears Sector B's corrupt slots (`3 -> 1`) matching a
        //      fresh mount at every step!
        let mut ab_flash = StrictH7SimFlash::new(2048);
        let mut ab_store = ParamStore::new(0, 1024, 1024).unwrap();
        ab_store
            .load_or_init_ecc(&mut ab_flash, &quad_defaults)
            .unwrap();
        ab_flash.bytes[256..512].fill(0xA5); // 1 corrupt slot in Sector A (slot 1)
        ab_flash.bytes[1280..1536].fill(0x5A); // 2 corrupt slots in Sector B (slots 1 & 2)
        ab_flash.bytes[1536..1792].fill(0x5A);

        let mut boot_ab_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut boot_ab =
            BootParamState::load_ecc(&mut boot_ab_store, &mut ab_flash, &quad_defaults);
        assert_eq!(boot_ab_store.corrupt_slots_skipped(), 3);
        assert_eq!(
            boot_ab.status,
            BootParamStatus::Loaded {
                generation: 1,
                formatted_fresh: false,
                corrupt_slots_skipped: 3,
            }
        );
        // Genuine no-op preserves `corrupt_slots_skipped == 3`:
        assert_eq!(
            boot_ab.save_if_changed_ecc(&mut boot_ab_store, &mut ab_flash, &quad_defaults),
            Ok(false)
        );
        assert_eq!(
            boot_ab.status,
            BootParamStatus::Loaded {
                generation: 1,
                formatted_fresh: false,
                corrupt_slots_skipped: 3,
            }
        );

        // Append into Sector A slots 2 and 3 (`corrupt_slots_skipped` stays 3), then compact into
        // Sector B (`erase_sector(1)` clears Sector B's 2 corrupt slots -> `corrupt_slots_skipped == 1`):
        let mut step_params = rover_params;
        for pwm in [50_u16, 60, 70] {
            step_params.actuator_pwm_hz = pwm;
            assert!(
                boot_ab
                    .save_if_changed_ecc(&mut boot_ab_store, &mut ab_flash, &step_params)
                    .unwrap()
            );
            let mut check_store = ParamStore::new(0, 1024, 1024).unwrap();
            let check_boot =
                BootParamState::load_ecc(&mut check_store, &mut ab_flash.clone(), &quad_defaults);
            assert_eq!(boot_ab, check_boot);
        }
        assert_eq!(boot_ab_store.corrupt_slots_skipped(), 1);

        // 4. Reconciles when caller advanced `store` directly (either higher `generation` with same
        //    payload, or mismatched `active_params` at same `generation`):
        let mut direct_flash = StrictH7SimFlash::new(2048);
        let mut direct_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut direct_boot =
            BootParamState::load_ecc(&mut direct_store, &mut direct_flash, &quad_defaults);
        assert_eq!(
            direct_store.save_ecc(&mut direct_flash, &quad_defaults),
            Ok(2)
        );
        assert_eq!(
            direct_boot.save_if_changed_ecc(&mut direct_store, &mut direct_flash, &quad_defaults),
            Ok(false)
        );
        assert_eq!(
            direct_boot.status,
            BootParamStatus::Loaded {
                generation: 2,
                formatted_fresh: false,
                corrupt_slots_skipped: 0,
            }
        );

        direct_boot.active_params = rover_params;
        direct_boot.actuator_config = expected_rover_cfg;
        assert_eq!(
            direct_boot.save_if_changed_ecc(&mut direct_store, &mut direct_flash, &quad_defaults),
            Ok(false)
        );
        assert_eq!(direct_boot.active_params, quad_defaults);
        assert_eq!(direct_boot.actuator_config, quad_cfg);

        // 5. `u32::MAX - 1` generation boundary rejects writing reserved `0xFFFF_FFFF` (`u32::MAX`)
        //    sentinel with zero Flash writes:
        let mut ovf_flash = StrictH7SimFlash::new(2048);
        let max_valid_rec = encode_record(u32::MAX - 1, &quad_defaults);
        ovf_flash.write(0, &max_valid_rec).unwrap();
        let mut ovf_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut ovf_boot = BootParamState::load_ecc(&mut ovf_store, &mut ovf_flash, &quad_defaults);
        assert_eq!(ovf_store.generation(), u32::MAX - 1);
        let writes_before_ovf = ovf_flash.write_calls;
        assert_eq!(
            ovf_boot.save_if_changed_ecc(&mut ovf_store, &mut ovf_flash, &rover_params),
            Err(ParamStoreError::GenerationOverflow)
        );
        assert_eq!(ovf_flash.write_calls, writes_before_ovf);
    }

    // spec: param-store / Versioned `256`-byte `BBPM` `v2` migration and newer-schema preservation
    #[test]
    fn v1_records_migrate_losslessly_to_v2_with_domain_gains_and_ab_compaction() {
        use crate::mixer::{DOMAIN_GAINS_BYTES, DomainGains};

        assert_eq!(PARAM_RECORD_SIZE, 256);
        assert_eq!(PARAM_SCHEMA_VERSION, 2);
        assert_eq!(PARAM_V1_RECORD_SIZE, 64);
        assert_eq!(PARAM_V1_PAYLOAD_BYTES, 48);
        assert_eq!(DOMAIN_GAINS_BYTES, 80);

        let defaults = ParamBlock::default();
        assert_eq!(defaults.gains, DomainGains::SEED_DEFAULTS);

        // 1. Verify `encode_v1_record` / `decode_v1_record` exact wire layout and rejection guards:
        let v1_calibrated = ParamBlock {
            gyro_bias_rad_s: [0.015, -0.022, 0.007],
            accel_bias_m_s2: [-0.14, 0.08, -0.19],
            accel_scale: [1.003, 0.997, 1.005],
            imu_rotation: BoardRotation::Roll180Yaw270,
            actuator_pwm_hz: 50,
            vehicle_domain: 1,
            rc_receiver_mode: RcReceiverMode::CrsfFullDuplexPc6Pc7,
            rc_policy: RcPolicy::Optional,
            gains: DomainGains::SEED_DEFAULTS,
        };
        let raw_v1_gen1 = encode_v1_record(1, &defaults);
        let raw_v1_gen2 = encode_v1_record(2, &v1_calibrated);
        assert_eq!(&raw_v1_gen2[0..4], b"BBPM");
        assert_eq!(u16::from_le_bytes([raw_v1_gen2[4], raw_v1_gen2[5]]), 1);
        assert_eq!(u16::from_le_bytes([raw_v1_gen2[6], raw_v1_gen2[7]]), 48);
        assert_eq!(decode_v1_record(&raw_v1_gen2), Ok((2, v1_calibrated)));
        assert_eq!(
            decode_v1_record(&[0xFF; PARAM_V1_RECORD_SIZE]),
            Err(ParamRecordError::ErasedSlot)
        );
        let mut bad_v1_magic = raw_v1_gen2;
        bad_v1_magic[0] = b'X';
        assert_eq!(
            decode_v1_record(&bad_v1_magic),
            Err(ParamRecordError::BadMagic)
        );
        let mut bad_v1_ver = raw_v1_gen2;
        bad_v1_ver[4..6].copy_from_slice(&2u16.to_le_bytes());
        assert_eq!(
            decode_v1_record(&bad_v1_ver),
            Err(ParamRecordError::UnsupportedVersion(2))
        );
        let mut bad_v1_len = raw_v1_gen2;
        bad_v1_len[6..8].copy_from_slice(&240u16.to_le_bytes());
        assert_eq!(
            decode_v1_record(&bad_v1_len),
            Err(ParamRecordError::BadLength(240))
        );
        assert_eq!(
            decode_v1_record(&encode_v1_record(0, &defaults)),
            Err(ParamRecordError::InvalidGeneration(0))
        );
        let mut bad_v1_crc = raw_v1_gen2;
        bad_v1_crc[20] ^= 0x01;
        assert!(matches!(
            decode_v1_record(&bad_v1_crc),
            Err(ParamRecordError::CrcMismatch { .. })
        ));
        let mut bad_v1_payload = raw_v1_gen2;
        bad_v1_payload[PAYLOAD_OFFSET + 37] = 9;
        let v1_crc = CRC32C.checksum(&bad_v1_payload[..V1_CRC_OFFSET]);
        bad_v1_payload[V1_CRC_OFFSET..PARAM_V1_RECORD_SIZE].copy_from_slice(&v1_crc.to_le_bytes());
        assert_eq!(
            decode_v1_record(&bad_v1_payload),
            Err(ParamRecordError::InvalidPayload)
        );

        // 2. Seed NOR Flash Sector A with two `64 B` `v1` records (`0..64`, `64..128`) plus one
        //    mid-write torn `v1` header (`128..160`), then mount with `BootParamState::load_ecc`:
        //    ZERO Flash writes/erases on boot, exact `v1` calibration + `DomainGains::SEED_DEFAULTS`!
        let mut flash = StrictH7SimFlash::new(2048);
        flash.bytes[0..64].copy_from_slice(&raw_v1_gen1);
        flash.bytes[64..128].copy_from_slice(&raw_v1_gen2);
        flash.bytes[128..160].copy_from_slice(&raw_v1_gen2[0..32]); // torn v1 record (2nd fw 0xFF)

        let mut store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut boot = BootParamState::load_ecc(&mut store, &mut flash, &defaults);
        assert_eq!(flash.write_calls, 0);
        assert_eq!(flash.erase_calls, 0);
        assert_eq!(
            boot.status,
            BootParamStatus::Loaded {
                generation: 2,
                formatted_fresh: false,
                corrupt_slots_skipped: 1,
            }
        );
        assert_eq!(boot.active_params, v1_calibrated);
        assert_eq!(boot.active_params.gains, DomainGains::SEED_DEFAULTS);
        assert_eq!(boot.actuator_config.pwm_hz(), 50);

        // 3. Customize all 20 `DomainGains` fields and save: appends a `256 B` `v2` record right
        //    at `192..448` (`32 B`-aligned after the `v1` slots) without erasing Sector A, then
        //    survives full A/B compaction and cold-boot reload!
        let custom_gains = DomainGains {
            quad_hover_throttle_norm: 0.42,
            quad_descent_throttle_norm: 0.22,
            quad_descent_max_throttle_norm: 0.34,
            quad_max_tilt_rad: 0.55,
            quad_max_yaw_rate_rad_s: 2.1,
            quad_vel_xy_kp: 0.21,
            quad_vel_z_kp: 0.36,
            quad_att_kp: 7.2,
            quad_rate_rp_kp: 0.22,
            quad_rate_yaw_kp: 0.14,
            rover_max_speed_m_s: 3.5,
            rover_max_yaw_rate_rad_s: 2.4,
            rover_speed_kp: 1.35,
            rover_yaw_rate_kp: 0.85,
            rover_course_kp: 1.15,
            boat_max_surge_m_s: 2.2,
            boat_max_yaw_rate_rad_s: 1.4,
            boat_surge_kp: 0.95,
            boat_yaw_rate_kp: 0.75,
            boat_lat_trim_kp: 0.52,
        };
        assert!(custom_gains.is_valid());
        assert_ne!(custom_gains, DomainGains::SEED_DEFAULTS);
        assert_eq!(DomainGains::default(), DomainGains::SEED_DEFAULTS);
        assert_eq!(
            DomainGains::decode_le(&custom_gains.encode_le()),
            Some(custom_gains)
        );
        // Boundary: `quad_descent_throttle_norm == quad_descent_max_throttle_norm` IS valid (`<=`):
        let equal_descent = DomainGains {
            quad_descent_throttle_norm: 0.34,
            quad_descent_max_throttle_norm: 0.34,
            ..custom_gains
        };
        assert!(equal_descent.is_valid());

        let mut v2_tuned = v1_calibrated;
        v2_tuned.gains = custom_gains;
        assert!(
            boot.save_if_changed_ecc(&mut store, &mut flash, &v2_tuned)
                .unwrap()
        );
        assert_eq!(flash.write_calls, 1);
        assert_eq!(flash.erase_calls, 0);
        let mut appended_v2 = [0u8; PARAM_RECORD_SIZE];
        flash.read(192, &mut appended_v2).unwrap();
        assert_eq!(decode_record(&appended_v2), Ok((3, v2_tuned)));

        // Advance through Sector A -> Sector B -> Sector A compactions:
        for step in 1..=6u16 {
            v2_tuned.gains.rover_max_speed_m_s = 3.5 + 0.1 * f32::from(step);
            assert!(
                boot.save_if_changed_ecc(&mut store, &mut flash, &v2_tuned)
                    .unwrap()
            );
        }
        let mut cold_store = ParamStore::new(0, 1024, 1024).unwrap();
        let cold_out = cold_store.load_or_init_ecc(&mut flash, &defaults).unwrap();
        assert_eq!(cold_out.generation, 9);
        assert_eq!(cold_out.params, v2_tuned);

        // 4. Reject invalid `DomainGains` invariants (each of the 20 scalars `<= 0` or `NaN`, plus
        //    sub-hover descent envelope bounds) and non-zero `v2` reserved bytes (`128..240`):
        let base_raw = custom_gains.encode_le();
        for idx in 0..20usize {
            for bad_scalar in [0.0f32, -0.1, f32::NAN, f32::INFINITY] {
                let mut raw = base_raw;
                raw[idx * 4..idx * 4 + 4].copy_from_slice(&bad_scalar.to_le_bytes());
                assert_eq!(DomainGains::decode_le(&raw), None);
            }
        }
        for bad_gains in [
            DomainGains {
                quad_hover_throttle_norm: 1.0,
                ..custom_gains
            },
            DomainGains {
                quad_hover_throttle_norm: 1.05,
                ..custom_gains
            },
            DomainGains {
                quad_descent_throttle_norm: 0.35,
                quad_descent_max_throttle_norm: 0.34,
                ..custom_gains
            },
            DomainGains {
                quad_descent_max_throttle_norm: 0.42,
                quad_hover_throttle_norm: 0.42,
                ..custom_gains
            },
            DomainGains {
                boat_lat_trim_kp: 0.0,
                ..custom_gains
            },
        ] {
            assert!(!bad_gains.is_valid());
            assert_eq!(DomainGains::decode_le(&bad_gains.encode_le()), None);
            let bad_block = ParamBlock {
                gains: bad_gains,
                ..v2_tuned
            };
            assert!(!bad_block.is_valid());
            assert_eq!(
                decode_record(&encode_record(1, &bad_block)),
                Err(ParamRecordError::InvalidPayload)
            );
        }

        let clean_v2 = encode_record(4, &v2_tuned);
        for res_byte_off in [128usize, 180, 239] {
            let mut dirty_res = clean_v2;
            dirty_res[PAYLOAD_OFFSET + res_byte_off] = 0x01;
            let crc = CRC32C.checksum(&dirty_res[..CRC_OFFSET]);
            dirty_res[CRC_OFFSET..PARAM_RECORD_SIZE].copy_from_slice(&crc.to_le_bytes());
            assert_eq!(
                decode_record(&dirty_res),
                Err(ParamRecordError::InvalidPayload)
            );
        }

        // 5. Embedded `"BBPM"` magic guard, `v1` equal-generation tie-breaking, and
        //    `advance_past_raw_corruption` stopping at `0xFF`, skipping ECC flashwords, and
        //    propagating non-ECC bus faults:
        let mut embedded_flash = StrictH7SimFlash::new(2048);
        embedded_flash.bytes[0..32].copy_from_slice(&clean_v2[0..32]);
        embedded_flash.bytes[64..128].copy_from_slice(&raw_v1_gen2);
        let mut v1_alt_gen2 = v1_calibrated;
        v1_alt_gen2.actuator_pwm_hz = 333;
        embedded_flash.bytes[128..192].copy_from_slice(&encode_v1_record(2, &v1_alt_gen2));
        let mut embedded_store = ParamStore::new(0, 1024, 1024).unwrap();
        let embedded_out = embedded_store
            .load_or_init_ecc(&mut embedded_flash, &defaults)
            .unwrap();
        assert_eq!(embedded_out.generation, 2);
        assert_eq!(embedded_out.params, v1_calibrated); // first equal-gen `v1` slot wins (`>` not `>=`)
        assert_eq!(embedded_out.corrupt_slots_skipped, 1);

        // Raw non-magic corruption at `0..32`, `0xFF` at `32..64`, valid `v1` at `64..128`:
        let mut raw_gap_flash = StrictH7SimFlash::new(2048);
        raw_gap_flash.bytes[0..32].fill(0xA5);
        raw_gap_flash.bytes[64..128].copy_from_slice(&raw_v1_gen2);
        let mut raw_gap_store = ParamStore::new(0, 1024, 1024).unwrap();
        assert_eq!(
            raw_gap_store
                .load_or_init_ecc(&mut raw_gap_flash, &defaults)
                .unwrap()
                .params,
            v1_calibrated
        );

        // Raw corruption at `0..32`, localized ECC error at `32..64`, valid `v1` at `64..128`:
        let mut raw_ecc_flash = StrictH7SimFlash::new(2048);
        raw_ecc_flash.bytes[0..32].fill(0xA5);
        raw_ecc_flash.bytes[32..64].fill(0x5A);
        raw_ecc_flash.uncorrectable_ecc_flashwords.push(1);
        raw_ecc_flash.bytes[64..128].copy_from_slice(&raw_v1_gen2);
        let mut raw_ecc_store = ParamStore::new(0, 1024, 1024).unwrap();
        assert_eq!(
            raw_ecc_store
                .load_or_init_ecc(&mut raw_ecc_flash, &defaults)
                .unwrap()
                .params,
            v1_calibrated
        );

        // Raw corruption at `0..32`, non-ECC bus fault at `32..64` -> propagates `DeviceBusFault`:
        let mut raw_bus_flash = StrictH7SimFlash::new(2048);
        raw_bus_flash.bytes[0..32].fill(0xA5);
        raw_bus_flash.device_bus_fault_offset = Some(32);
        let mut raw_bus_store = ParamStore::new(0, 1024, 1024).unwrap();
        assert_eq!(
            raw_bus_store.load_or_init_ecc(&mut raw_bus_flash, &defaults),
            Err(ParamStoreError::Flash(SimFlashErr::DeviceBusFault))
        );

        // Records with valid CRC32C over the candidate size MUST still be rejected as corrupt if
        // `(version, payload_len)` violates the exact schema contract:
        let raw_v2_gen3 = encode_record(3, &v1_calibrated);
        for (forged, label) in [
            (
                {
                    let mut b = raw_v1_gen2.to_vec();
                    b[6..8].copy_from_slice(&240u16.to_le_bytes());
                    let crc = CRC32C.checksum(&b[0..60]);
                    b[60..64].copy_from_slice(&crc.to_le_bytes());
                    b
                },
                "v1 with payload_len=240",
            ),
            (
                {
                    let mut b = raw_v1_gen2.to_vec();
                    b[4..6].copy_from_slice(&0u16.to_le_bytes());
                    let crc = CRC32C.checksum(&b[0..60]);
                    b[60..64].copy_from_slice(&crc.to_le_bytes());
                    b
                },
                "v0 with payload_len=48",
            ),
            (
                {
                    let mut b = raw_v2_gen3.to_vec();
                    b[6..8].copy_from_slice(&48u16.to_le_bytes());
                    let crc = CRC32C.checksum(&b[0..252]);
                    b[252..256].copy_from_slice(&crc.to_le_bytes());
                    b
                },
                "v2 with payload_len=48",
            ),
            (
                {
                    let mut b = raw_v2_gen3.to_vec();
                    b[4..6].copy_from_slice(&0u16.to_le_bytes());
                    let crc = CRC32C.checksum(&b[0..252]);
                    b[252..256].copy_from_slice(&crc.to_le_bytes());
                    b
                },
                "v0 with payload_len=240",
            ),
            (
                {
                    let mut b = vec![0u8; 320];
                    b[0..256].copy_from_slice(&raw_v2_gen3);
                    b[6..8].copy_from_slice(&304u16.to_le_bytes());
                    let crc = CRC32C.checksum(&b[0..316]);
                    b[316..320].copy_from_slice(&crc.to_le_bytes());
                    b
                },
                "v2 with future payload_len=304",
            ),
        ] {
            let mut forged_flash = StrictH7SimFlash::new(2048);
            forged_flash.bytes[0..forged.len()].copy_from_slice(&forged);
            let mut forged_store = ParamStore::new(0, 1024, 1024).unwrap();
            assert_eq!(
                forged_store.load_or_init_ecc(&mut forged_flash, &defaults),
                Err(ParamStoreError::CorruptNoFallback),
                "{label} must be rejected despite matching CRC32C"
            );
        }
    }

    // spec: param-store / Versioned `256`-byte `BBPM` `v2` migration and newer-schema preservation
    #[test]
    fn newer_schema_version_locks_store_read_only_and_holds_zero_pulses() {
        use crate::actuator::ActuatorConfig;

        let make_future_record = |version: u16, generation: u32, total_bytes: usize| -> Vec<u8> {
            let payload_len = total_bytes - 16;
            let mut buf = vec![0x11u8; total_bytes];
            buf[0..4].copy_from_slice(&PARAM_MAGIC);
            buf[4..6].copy_from_slice(&version.to_le_bytes());
            buf[6..8].copy_from_slice(&(payload_len as u16).to_le_bytes());
            buf[8..12].copy_from_slice(&generation.to_le_bytes());
            let crc = CRC32C.checksum(&buf[..total_bytes - 4]);
            buf[total_bytes - 4..total_bytes].copy_from_slice(&crc.to_le_bytes());
            buf
        };

        let defaults = ParamBlock::default();
        let v3_256 = make_future_record(3, 6, 256);
        let mut v3_arr = [0u8; PARAM_RECORD_SIZE];
        v3_arr.copy_from_slice(&v3_256);
        assert_eq!(
            decode_record(&v3_arr),
            Err(ParamRecordError::UnsupportedVersion(3))
        );

        // 1. Sector A holds valid `v2` (`gen 5`), Sector B holds valid `v3` (`320 B`, `gen 6`) and
        //    `v4` (`1024 B = MAX_FUTURE_RECORD_SIZE`, `gen 9`): highest newer record (`v4`, `gen 9`)
        //    locks `load_or_init_ecc`, `format_with_defaults_ecc`, and `BootParamState` with 0 writes!
        let mut flash = StrictH7SimFlash::new(2048);
        flash.bytes[0..256].copy_from_slice(&encode_record(5, &defaults));
        let v3_320 = make_future_record(3, 6, 320);
        flash.bytes[256..576].copy_from_slice(&v3_320);
        let v4_1024 = make_future_record(4, 9, 1024);
        flash.bytes[1024..2048].copy_from_slice(&v4_1024);

        let mut store = ParamStore::new(0, 1024, 1024).unwrap();
        assert_eq!(
            store.load_or_init_ecc(&mut flash, &defaults),
            Err(ParamStoreError::UnsupportedNewerVersion {
                version: 4,
                generation: 9,
            })
        );
        assert!(!store.is_mounted());
        assert_eq!(
            store.format_with_defaults_ecc(&mut flash, &defaults),
            Err(ParamStoreError::UnsupportedNewerVersion {
                version: 4,
                generation: 9,
            })
        );
        assert_eq!(flash.write_calls, 0);
        assert_eq!(flash.erase_calls, 0);

        let mut boot = BootParamState::load_ecc(&mut store, &mut flash, &defaults);
        assert_eq!(
            boot.status,
            BootParamStatus::UnsupportedNewerVersion {
                version: 4,
                generation: 9,
            }
        );
        assert_eq!(boot.actuator_config, ActuatorConfig::all_zero_safe());
        assert_eq!(boot.actuator_config.map_pulses_us(false, &[0.0; 9]), [0; 9]);
        assert_eq!(
            boot.save_if_changed_ecc(&mut store, &mut flash, &defaults),
            Err(ParamStoreError::UnsupportedNewerVersion {
                version: 4,
                generation: 9,
            })
        );
        assert_eq!(flash.write_calls, 0);
        assert_eq!(flash.erase_calls, 0);

        // Intra-sector & cross-sector generation ordering / tie-breaking on newer records:
        // Sector A has `v5` (`gen 9`), `v4` (`gen 9`, tie -> `v5` wins), then `v3` (`gen 6`, lower -> `v5` stays);
        // Sector B has `v6` (`gen 9`, cross-sector tie -> Sector A `v5` wins):
        let mut order_flash = StrictH7SimFlash::new(2048);
        order_flash.bytes[0..256].copy_from_slice(&make_future_record(5, 9, 256));
        order_flash.bytes[256..512].copy_from_slice(&make_future_record(4, 9, 256));
        order_flash.bytes[512..768].copy_from_slice(&make_future_record(3, 6, 256));
        order_flash.bytes[1024..1280].copy_from_slice(&make_future_record(6, 9, 256));
        let mut order_store = ParamStore::new(0, 1024, 1024).unwrap();
        assert_eq!(
            order_store.load_or_init_ecc(&mut order_flash, &defaults),
            Err(ParamStoreError::UnsupportedNewerVersion {
                version: 5,
                generation: 9,
            })
        );

        // 2. Transient `FlashReadFailed` followed by clearing the bus fault over a `v3` store
        //    transitions `BootParamState` to `UnsupportedNewerVersion` without writing or erasing:
        let mut transient_v3 = StrictH7SimFlash::new(2048);
        transient_v3.bytes[0..256].copy_from_slice(&v3_256);
        transient_v3.device_bus_fault_offset = Some(0);
        let mut tr_store = ParamStore::new(0, 1024, 1024).unwrap();
        let mut tr_boot = BootParamState::load_ecc(&mut tr_store, &mut transient_v3, &defaults);
        assert_eq!(tr_boot.status, BootParamStatus::FlashReadFailed);
        transient_v3.device_bus_fault_offset = None;
        assert_eq!(
            tr_boot.save_if_changed_ecc(&mut tr_store, &mut transient_v3, &defaults),
            Err(ParamStoreError::UnsupportedNewerVersion {
                version: 3,
                generation: 6,
            })
        );
        assert_eq!(
            tr_boot.status,
            BootParamStatus::UnsupportedNewerVersion {
                version: 3,
                generation: 6,
            }
        );
        assert_eq!(transient_v3.write_calls, 0);
        assert_eq!(transient_v3.erase_calls, 0);

        // 3. `rescan_mounted` also fails closed with `UnsupportedNewerVersion`:
        let mut rescan_flash = StrictH7SimFlash::new(2048);
        let mut rescan_store = ParamStore::new(0, 1024, 1024).unwrap();
        rescan_store
            .load_or_init_ecc(&mut rescan_flash, &defaults)
            .unwrap();
        rescan_flash.corrupt_readback_once = true;
        let mut p2 = defaults;
        p2.actuator_pwm_hz = 420;
        assert_eq!(
            rescan_store.save_ecc(&mut rescan_flash, &p2),
            Err(ParamStoreError::ReadbackVerifyFailed)
        );
        rescan_flash.bytes[1024..1280].copy_from_slice(&v3_256);
        assert_eq!(
            rescan_store.save_ecc(&mut rescan_flash, &defaults),
            Err(ParamStoreError::UnsupportedNewerVersion {
                version: 3,
                generation: 6,
            })
        );
        assert!(!rescan_store.is_mounted());

        // 4. Corrupt-CRC, `gen == 0`, mismatched `(version, payload_len)`, non-32B-aligned, or
        //    `> 1008 B` payload headers are treated as corrupt slots rather than falsely locking a valid `v2` store:
        let mut corrupt_future = StrictH7SimFlash::new(2048);
        corrupt_future.bytes[0..256].copy_from_slice(&encode_record(2, &defaults));
        let mut bad_crc_v3 = v3_256.clone();
        bad_crc_v3[20] ^= 0x80;
        corrupt_future.bytes[256..512].copy_from_slice(&bad_crc_v3);
        let gen0_v3 = make_future_record(3, 0, 256);
        corrupt_future.bytes[512..768].copy_from_slice(&gen0_v3);
        let unaligned_v3 = make_future_record(3, 8, 272); // 272 is NOT a multiple of 32
        corrupt_future.bytes[1024..1296].copy_from_slice(&unaligned_v3);

        let mut ok_store = ParamStore::new(0, 1024, 1024).unwrap();
        let ok_out = ok_store
            .load_or_init_ecc(&mut corrupt_future, &defaults)
            .unwrap();
        assert_eq!(ok_out.generation, 2);
        assert_eq!(ok_out.params, defaults);
        assert!(ok_out.corrupt_slots_skipped >= 3);

        for (bad_ver, bad_total) in [
            (1u16, 256usize),  // v1 with v2 payload_len (240)
            (2u16, 64usize),   // v2 with v1 payload_len (48)
            (2u16, 320usize),  // v2 with future payload_len (304)
            (0u16, 320usize),  // v0 with future payload_len (304)
            (3u16, 32usize),   // v3 with payload_len = 16 (< 48)
            (3u16, 1056usize), // v3 with payload_len = 1040 (> 1008)
        ] {
            let mut hdr_flash = StrictH7SimFlash::new(4096);
            hdr_flash.bytes[0..256].copy_from_slice(&encode_record(2, &defaults));
            let rec = make_future_record(bad_ver, 9, bad_total);
            hdr_flash.bytes[2048..2048 + bad_total].copy_from_slice(&rec);
            let mut hdr_store = ParamStore::new(0, 2048, 2048).unwrap();
            let hdr_out = hdr_store
                .load_or_init_ecc(&mut hdr_flash, &defaults)
                .unwrap();
            assert_eq!(hdr_out.generation, 2);
            assert!(hdr_out.corrupt_slots_skipped >= 1);
        }
    }

    // spec: firmware-bsp / Strict `1024 KB` Bank 1 firmware `FLASH` isolation and disarmed-only Bank 2 parameter saves
    #[test]
    fn disarmed_save_gate_bank2_erase_state_machine_and_pre_compaction() {
        use crate::actuator::ArmLatchState;

        // 1. `ensure_disarmed_for_param_save` rejects every armed or arm-pending latch combination:
        assert_eq!(
            ensure_disarmed_for_param_save::<SimFlashErr>(false, ArmLatchState::Disarmed),
            Ok(())
        );
        assert_eq!(
            ensure_disarmed_for_param_save::<SimFlashErr>(true, ArmLatchState::Disarmed),
            Err(ParamStoreError::BusyArmed)
        );
        assert_eq!(
            ensure_disarmed_for_param_save::<SimFlashErr>(
                false,
                ArmLatchState::ArmingPendingLatch {
                    bank_latched: [false; 3],
                    pending_duties: [0; 9],
                },
            ),
            Err(ParamStoreError::BusyArmed)
        );
        assert_eq!(
            ensure_disarmed_for_param_save::<SimFlashErr>(false, ArmLatchState::ArmedLatched),
            Err(ParamStoreError::BusyArmed)
        );
        assert_eq!(
            ensure_disarmed_for_param_save::<SimFlashErr>(true, ArmLatchState::ArmedLatched),
            Err(ParamStoreError::BusyArmed)
        );

        // 2. `bank2_param_sector_number` permits ONLY Bank 2 Sectors 6 & 7 (`0x000C_0000` / `0x000E_0000`, `128 KB`):
        assert_eq!(bank2_param_sector_number(0x000C_0000, 128 * 1024), Some(6));
        assert_eq!(bank2_param_sector_number(0x000E_0000, 128 * 1024), Some(7));
        for (bad_off, bad_len) in [
            (0x0000_0000, 128 * 1024), // Sector 0
            (0x000A_0000, 128 * 1024), // Sector 5
            (0x000C_0020, 128 * 1024), // unaligned
            (0x000C_0000, 64 * 1024),  // wrong size
            (0x000C_0000, 256 * 1024), // multi-sector span
            (0x0010_0000, 128 * 1024), // past 1 MB Bank 2
        ] {
            assert_eq!(bank2_param_sector_number(bad_off, bad_len), None);
        }

        // 3. `build_bank_erase_cr` & `evaluate_bank_erase_sr` state machine:
        let cr6 = build_bank_erase_cr(6).unwrap();
        let cr7 = build_bank_erase_cr(7).unwrap();
        assert_eq!(
            cr6,
            BANK_ERASE_CR_PSIZE_64BIT | BANK_ERASE_CR_SER | (6 << 8) | BANK_ERASE_CR_STRT
        );
        assert_eq!(
            cr7,
            BANK_ERASE_CR_PSIZE_64BIT | BANK_ERASE_CR_SER | (7 << 8) | BANK_ERASE_CR_STRT
        );
        assert_eq!(cr6 & BANK_ERASE_CR_LOCK, 0);
        for bad_sector in [0u8, 1, 2, 3, 4, 5, 8, 15, u8::MAX] {
            assert_eq!(build_bank_erase_cr(bad_sector), None);
        }

        assert_eq!(
            evaluate_bank_erase_sr(0),
            BankErasePoll::Completed { clear_mask: 0 }
        );
        assert_eq!(
            evaluate_bank_erase_sr(BANK_ERASE_SR_EOP),
            BankErasePoll::Completed {
                clear_mask: BANK_ERASE_SR_EOP,
            }
        );
        for busy_bit in [BANK_ERASE_SR_BSY, BANK_ERASE_SR_WBNE, BANK_ERASE_SR_QW] {
            assert_eq!(evaluate_bank_erase_sr(busy_bit), BankErasePoll::Busy);
            assert_eq!(
                evaluate_bank_erase_sr(busy_bit | BANK_ERASE_SR_EOP),
                BankErasePoll::Busy
            );
        }
        for err_bit in [
            1u32 << 17,
            1u32 << 18,
            1u32 << 19,
            1u32 << 21,
            1u32 << 22,
            1u32 << 23,
            1u32 << 24,
        ] {
            assert_eq!(
                evaluate_bank_erase_sr(err_bit | BANK_ERASE_SR_QW),
                BankErasePoll::Fault {
                    clear_mask: err_bit,
                    error_flags: err_bit,
                }
            );
            assert_eq!(
                evaluate_bank_erase_sr(err_bit | BANK_ERASE_SR_EOP),
                BankErasePoll::Fault {
                    clear_mask: err_bit | BANK_ERASE_SR_EOP,
                    error_flags: err_bit,
                }
            );
        }

        // 4. Split-phase pre-compaction lifecycle across full sectors, cold-boot `load_or_init_ecc`
        //    over full Sector A + blank Sector B, `rescan_mounted`, and corrupt-slot clearing on BOTH sectors:
        let mut flash = StrictH7SimFlash::new(2048);
        let mut store = ParamStore::new(0, 1024, 1024).unwrap();
        assert!(!store.next_save_requires_erase());
        assert_eq!(store.inactive_sector_range(), None);
        store.mark_inactive_sector_pre_erased();
        assert!(!store.next_save_requires_erase());

        let mut p = ParamBlock::default();
        store.load_or_init_ecc(&mut flash, &p).unwrap(); // Sector A slot 0 (gen 1); Sector B already blank!
        assert_eq!(store.inactive_sector_range(), Some((1024, 2048)));
        for g in 2..=4u16 {
            p.actuator_pwm_hz = 400 + g;
            store.save_ecc(&mut flash, &p).unwrap();
        }
        // Cold-boot `load_or_init_ecc` AND `rescan_mounted` over full Sector A (`sector == 0`) +
        // blank Sector B (`scan_b.all_erased == true`) MUST keep `next_save_requires_erase() == false`:
        let mut reload_store = ParamStore::new(0, 1024, 1024).unwrap();
        reload_store.load_or_init_ecc(&mut flash, &p).unwrap();
        assert!(!reload_store.next_save_requires_erase());

        let mut rescan_blank_b = flash.clone();
        rescan_blank_b.corrupt_readback_once = true;
        let mut p_rescan = p;
        p_rescan.actuator_pwm_hz = 450;
        assert_eq!(
            reload_store.save_ecc(&mut rescan_blank_b, &p_rescan),
            Err(ParamStoreError::ReadbackVerifyFailed)
        );
        // Trigger `rescan_mounted` with `save_if_changed_ecc` over a full Sector A + blank Sector B:
        let mut full_a_blank_b = flash.clone();
        let mut rs = ParamStore::new(0, 1024, 1024).unwrap();
        rs.load_or_init_ecc(&mut full_a_blank_b, &p).unwrap();
        // Force `needs_rescan = true` on `rs` by failing readback into slot 0 of Sector B, then erasing Sector B back to blank:
        full_a_blank_b.corrupt_readback_once = true;
        assert_eq!(
            rs.save_ecc(&mut full_a_blank_b, &p_rescan),
            Err(ParamStoreError::ReadbackVerifyFailed)
        );
        full_a_blank_b.erase(1024, 2048).unwrap();
        assert_eq!(rs.save_if_changed_ecc(&mut full_a_blank_b, &p), Ok(false));
        assert!(!rs.next_save_requires_erase());

        // Also test `mark_inactive_sector_pre_erased` when `active_sector == 0` AND Sector B (`1`) had a corrupt slot:
        let mut dirty_b = flash.clone();
        dirty_b.bytes[1024] = 0x00; // corrupt byte in Sector B
        let mut dirty_b_store = ParamStore::new(0, 1024, 1024).unwrap();
        dirty_b_store.load_or_init_ecc(&mut dirty_b, &p).unwrap();
        assert!(dirty_b_store.next_save_requires_erase());
        assert_eq!(dirty_b_store.corrupt_slots_skipped(), 1);
        dirty_b.erase(1024, 2048).unwrap();
        dirty_b_store.mark_inactive_sector_pre_erased();
        assert!(!dirty_b_store.next_save_requires_erase());
        assert_eq!(dirty_b_store.corrupt_slots_skipped(), 0);

        // Sector B is still blank (`0xFF`) on `flash` from initial mount, so first rollover needs ZERO erases!
        assert!(!store.next_save_requires_erase());
        p.actuator_pwm_hz = 405;
        assert_eq!(store.save_ecc(&mut flash, &p), Ok(5)); // Sector B slot 0; Sector A is now dirty!
        assert_eq!(flash.erase_calls, 0);
        assert_eq!(store.inactive_sector_range(), Some((0, 1024)));

        // Inject a corrupt slot in inactive Sector A (`0`), re-mount so `active_sector == 1` and
        // `sector_corrupt_slots[0] >= 1`, fill Sector B, then verify `mark_inactive_sector_pre_erased()` clears `[0]`:
        flash.bytes[768] ^= 0xFF; // corrupt slot 3 in Sector A (`gen 4` damaged; Sector B has `gen 5`)
        let mut store = ParamStore::new(0, 1024, 1024).unwrap();
        store.load_or_init_ecc(&mut flash, &p).unwrap();
        assert_eq!(store.corrupt_slots_skipped(), 1);

        // Fill remaining 3 slots of Sector B (gens 6, 7, 8):
        for g in 6..=8u16 {
            assert!(!store.next_save_requires_erase());
            p.actuator_pwm_hz = 400 + g;
            store.save_ecc(&mut flash, &p).unwrap();
        }
        // Now Sector B is full AND Sector A is dirty -> `next_save_requires_erase()` is TRUE!
        assert!(store.next_save_requires_erase());
        let (erase_from, erase_to) = store.inactive_sector_range().unwrap();
        assert_eq!((erase_from, erase_to), (0, 1024));

        // Perform split-phase pre-erase while disarmed, mark pre-erased, and verify rollover save
        // (`gen 9`) performs ZERO synchronous erases during `save_ecc` AND cleared `[0]` corrupt count!
        flash.erase(erase_from, erase_to).unwrap();
        let erases_after_pre = flash.erase_calls;
        store.mark_inactive_sector_pre_erased();
        assert!(!store.next_save_requires_erase());
        assert_eq!(store.corrupt_slots_skipped(), 0);

        p.actuator_pwm_hz = 409;
        assert_eq!(store.save_ecc(&mut flash, &p), Ok(9));
        assert_eq!(flash.erase_calls, erases_after_pre); // zero extra erases during `save_ecc`!
    }

    impl BootParamState {
        fn erase_guard_check(&self, flash: &StrictH7SimFlash) -> usize {
            flash.erase_calls
        }
    }
}
