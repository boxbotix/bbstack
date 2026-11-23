// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]` `32`-byte-aligned Castagnoli `CRC-32C` (`crc::CRC_32_ISCSI`) A/B dual-sector
//! append-log parameter store over [`embedded_storage::nor_flash::NorFlash`].
//!
//! Designed for `STM32H743` internal Bank 2 NOR Flash (`WRITE_SIZE = 32` bytes ECC flashword,
//! `ERASE_SIZE = 128 KB` sector):
//! - Each record occupies [`PARAM_RECORD_SIZE`] (`64` bytes = `2 × 32`-byte flashwords).
//! - Appends target only erased (`0xFF`) slots so no programmed STM32H7 ECC flashword is ever
//!   written twice before an erase.
//! - [`ParamStore::load_or_init`] performs **zero** Flash writes or erases when a valid record is
//!   already present, avoiding boot-time Flash wear across watchdog/reset cycles.
//! - Corrupt or mid-write torn trailing slots fall back deterministically to the highest-generation
//!   valid record across `Sector A` and `Sector B`.

use crate::imu::BoardRotation;
use crc::{CRC_32_ISCSI, Crc};
use embedded_storage::nor_flash::NorFlash;

/// STM32H7 ECC flashword alignment boundary (`32` bytes = `256` bits).
pub const FLASHWORD_BYTES: usize = 32;

/// Fixed record size (`64` bytes = `2 × 32`-byte STM32H7 flashwords).
pub const PARAM_RECORD_SIZE: usize = 64;

/// Four-byte little-endian magic (`"BBPM"` = `bbstack` parameter record).
pub const PARAM_MAGIC: [u8; 4] = *b"BBPM";

/// Parameter record wire-schema version (`1`).
pub const PARAM_SCHEMA_VERSION: u16 = 1;

const PAYLOAD_OFFSET: usize = 12;
const PAYLOAD_BYTES: usize = 48;
const CRC_OFFSET: usize = 60;

const CRC32C: Crc<u32> = Crc::<u32>::new(&CRC_32_ISCSI);

/// Non-volatile flight-controller calibration and board configuration parameters (`48`-byte payload).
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
}

impl Default for ParamBlock {
    fn default() -> Self {
        Self::ark_fpv_default()
    }
}

impl ParamBlock {
    /// Clean factory defaults for `ARK FPV` (`0.0` biases, `1.0` accel scale, `Roll180Yaw270`, `400 Hz`).
    #[must_use]
    pub const fn ark_fpv_default() -> Self {
        Self {
            gyro_bias_rad_s: [0.0; 3],
            accel_bias_m_s2: [0.0; 3],
            accel_scale: [1.0; 3],
            imu_rotation: BoardRotation::Roll180Yaw270,
            actuator_pwm_hz: 400,
            vehicle_domain: 0,
        }
    }

    /// Returns `true` when every floating-point calibration field is finite and `accel_scale` is positive.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.gyro_bias_rad_s.iter().all(|v| v.is_finite())
            && self.accel_bias_m_s2.iter().all(|v| v.is_finite())
            && self.accel_scale.iter().all(|v| v.is_finite() && *v > 0.0)
            && self.actuator_pwm_hz >= 50
            && self.vehicle_domain <= 2
    }

    /// Bitwise payload equality so `NaN` or `-0.0` edge cases never cause infinite write loops.
    #[must_use]
    pub fn payload_eq(&self, other: &Self) -> bool {
        self.encode_payload() == other.encode_payload()
    }

    fn encode_payload(&self) -> [u8; PAYLOAD_BYTES] {
        let mut buf = [0u8; PAYLOAD_BYTES];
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
        // Remaining 8 bytes (`buf[40..48]`) stay deterministic `0x00` reserved padding.
        buf
    }

    fn decode_payload(buf: &[u8; PAYLOAD_BYTES]) -> Option<Self> {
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

        // Reserved tail bytes must remain zeroed.
        if buf[40..48].iter().any(|&b| b != 0) {
            return None;
        }

        let block = Self {
            gyro_bias_rad_s,
            accel_bias_m_s2,
            accel_scale,
            imu_rotation,
            actuator_pwm_hz,
            vehicle_domain,
        };
        block.is_valid().then_some(block)
    }
}

/// Encodes a `64`-byte `CRC-32C`-guarded parameter slot.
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

/// Decodes and validates a `64`-byte parameter slot, returning `(generation, ParamBlock)`.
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
    /// Non-blank flash contained corrupt/torn bytes in every slot with no valid fallback generation.
    CorruptNoFallback,
    /// Written `64`-byte record failed immediate readback `CRC-32C` verification.
    ReadbackVerifyFailed,
    /// Generation counter reached `u32::MAX - 1`.
    GenerationOverflow,
    /// Underlying `embedded_storage::nor_flash::NorFlash` driver error.
    Flash(E),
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

/// `STM32H7` `FLASH_SR1` / `FLASH_SR2` single-bit ECC correction flag (`bit 25`).
pub const STM32H7_FLASH_SR_SNECCERR: u32 = 1 << 25;

/// `STM32H7` `FLASH_SR1` / `FLASH_SR2` double-bit uncorrectable ECC error flag (`bit 26`).
pub const STM32H7_FLASH_SR_DBECCERR: u32 = 1 << 26;

/// `STM32H7` `FLASH_ECC_FA1R` / `FLASH_ECC_FA2R` 15-bit flashword index mask (`bits 14:0`).
pub const STM32H7_FLASH_ECC_FAR_MASK: u32 = 0x7FFF;

/// Cortex-M7 `SCB->CFSR` BusFault Status Register byte mask (`BFSR`, `bits 15:8`).
pub const STM32H7_SCB_CFSR_BUSFAULT_MASK: u32 = 0x0000_FF00;

/// Classification of a guarded `STM32H7` `32`-byte (`256`-bit) flashword read probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stm32h7FlashwordReadOutcome {
    /// Flashword read completed cleanly with no ECC or BusFault flags.
    Clean,
    /// Single-bit ECC error (`SNECCERR`) was hardware-corrected in-place.
    SingleBitCorrected,
    /// Double-bit ECC error (`DBECCERR`) matched `expected_flashword_index` in `FLASH_ECC_FAxR`.
    UncorrectableSlotEcc,
    /// Synchronous/asynchronous `BusFault` occurred without a matching bank `DBECCERR` address.
    UnrelatedBusFault,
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
    if (flash_sr & STM32H7_FLASH_SR_DBECCERR) != 0 {
        if (flash_ecc_far & STM32H7_FLASH_ECC_FAR_MASK)
            == (expected_flashword_index & STM32H7_FLASH_ECC_FAR_MASK)
        {
            Stm32h7FlashwordReadOutcome::UncorrectableSlotEcc
        } else {
            Stm32h7FlashwordReadOutcome::UnrelatedBusFault
        }
    } else if (scb_cfsr & STM32H7_SCB_CFSR_BUSFAULT_MASK) != 0 {
        Stm32h7FlashwordReadOutcome::UnrelatedBusFault
    } else if (flash_sr & STM32H7_FLASH_SR_SNECCERR) != 0 {
        Stm32h7FlashwordReadOutcome::SingleBitCorrected
    } else {
        Stm32h7FlashwordReadOutcome::Clean
    }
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
    next_erased_slot: Option<usize>,
    all_erased: bool,
    corrupt_slots: u32,
}

/// Dual-sector (`A`/`B`) append-only `CRC-32C` NOR-flash parameter store.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParamStore {
    sector_a_offset: u32,
    sector_b_offset: u32,
    sector_size: u32,
    active_sector: u8,
    next_slot_index: usize,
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
            next_slot_index: 0,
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

    const fn mark_unmounted(&mut self) {
        self.active_sector = 0;
        self.next_slot_index = 0;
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

    fn scan_sector<F: SlotReadFlash>(
        &self,
        flash: &mut F,
        sector_idx: u8,
    ) -> Result<SectorScan, ParamStoreError<F::Error>> {
        let base = self.sector_offset(sector_idx);
        let slots = self.slots_per_sector();
        let mut best: Option<(u32, ParamBlock)> = None;
        let mut all_erased = true;
        let mut corrupt_slots = 0u32;
        // Track the first slot after which EVERY remaining slot in the sector is completely erased (0xFF),
        // ensuring we never write prior to a torn/ECC-damaged slot or rewrite any non-erased flashword.
        let mut trailing_erased_start: Option<usize> = Some(0);

        let mut buf = [0u8; PARAM_RECORD_SIZE];
        for slot in 0..slots {
            let addr = base + (slot * PARAM_RECORD_SIZE) as u32;
            if let Err(err) = flash.read(addr, &mut buf) {
                if F::is_uncorrectable_slot_error(&err) {
                    all_erased = false;
                    corrupt_slots = corrupt_slots.saturating_add(1);
                    trailing_erased_start = Some(slot + 1);
                    continue;
                }
                return Err(ParamStoreError::Flash(err));
            }

            match decode_record(&buf) {
                Ok((rec_gen, block)) => {
                    all_erased = false;
                    trailing_erased_start = Some(slot + 1);
                    if best.is_none_or(|(best_gen, _)| rec_gen > best_gen) {
                        best = Some((rec_gen, block));
                    }
                }
                Err(ParamRecordError::ErasedSlot) => {
                    // Leave `trailing_erased_start` pointing at the start of this contiguous erased run.
                }
                Err(_) => {
                    all_erased = false;
                    corrupt_slots = corrupt_slots.saturating_add(1);
                    trailing_erased_start = Some(slot + 1);
                }
            }
        }

        let next_erased_slot = trailing_erased_start.filter(|&idx| idx < slots);
        Ok(SectorScan {
            best,
            next_erased_slot,
            all_erased,
            corrupt_slots,
        })
    }

    fn select_latest(
        scan_a: &SectorScan,
        scan_b: &SectorScan,
    ) -> Option<(u8, u32, ParamBlock, Option<usize>)> {
        match (scan_a.best, scan_b.best) {
            (Some((ga, pa)), Some((gb, pb))) => {
                if gb > ga {
                    Some((1u8, gb, pb, scan_b.next_erased_slot))
                } else {
                    Some((0u8, ga, pa, scan_a.next_erased_slot))
                }
            }
            (Some((ga, pa)), None) => Some((0u8, ga, pa, scan_a.next_erased_slot)),
            (None, Some((gb, pb))) => Some((1u8, gb, pb, scan_b.next_erased_slot)),
            (None, None) => None,
        }
    }

    /// Re-synchronizes in-memory slot/generation pointers against Flash after an interrupted write,
    /// erase, or readback verification error so retrying on the same [`ParamStore`] never re-targets
    /// a dirty `32`-byte `STM32H7` ECC flashword.
    fn rescan_mounted<F: SlotReadFlash>(
        &mut self,
        flash: &mut F,
    ) -> Result<(), ParamStoreError<F::Error>> {
        let scan_a = self.scan_sector(flash, 0)?;
        let scan_b = self.scan_sector(flash, 1)?;
        if let Some((sector, rec_gen, params, next_erased)) = Self::select_latest(&scan_a, &scan_b)
        {
            self.active_sector = sector;
            self.next_slot_index = next_erased.unwrap_or_else(|| self.slots_per_sector());
            self.generation = rec_gen;
            self.cached = Some(params);
            self.needs_rescan = false;
            Ok(())
        } else {
            self.mark_unmounted();
            Err(ParamStoreError::CorruptNoFallback)
        }
    }

    /// Scans both sectors without writing when valid state exists.
    ///
    /// - If valid record(s) exist across `Sector A` / `Sector B`, selects the highest `generation`
    ///   and performs **zero** Flash writes or erases.
    /// - If both sectors are completely erased (`0xFF`), writes `defaults` at `generation = 1` into
    ///   `Sector A` slot `0` (without erasing an already-blank sector) and verifies readback.
    /// - If non-blank corruption exists in every slot with no valid fallback, leaves the store
    ///   unmounted and returns `Err(ParamStoreError::CorruptNoFallback)` unless the caller explicitly
    ///   invokes [`Self::format_with_defaults`].
    pub fn load_or_init<F: SlotReadFlash>(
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
        let corrupt_slots_skipped = scan_a.corrupt_slots.saturating_add(scan_b.corrupt_slots);

        if let Some((sector, rec_gen, params, next_erased)) = Self::select_latest(&scan_a, &scan_b)
        {
            self.active_sector = sector;
            self.next_slot_index = next_erased.unwrap_or_else(|| self.slots_per_sector());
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
            self.write_slot_verified(flash, 0, 0, 1, defaults)?;
            self.active_sector = 0;
            self.next_slot_index = 1;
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

    /// Explicitly erases `Sector A` and `Sector B` and writes `defaults` at `generation = 1`.
    pub fn format_with_defaults<F: SlotReadFlash>(
        &mut self,
        flash: &mut F,
        defaults: &ParamBlock,
    ) -> Result<ParamLoadOutcome, ParamStoreError<F::Error>> {
        self.validate_flash_caps(flash)?;
        if !defaults.is_valid() {
            return Err(ParamStoreError::InvalidParamBlock);
        }
        self.mark_unmounted();
        self.erase_sector(flash, 0)?;
        self.erase_sector(flash, 1)?;
        self.write_slot_verified(flash, 0, 0, 1, defaults)?;
        self.active_sector = 0;
        self.next_slot_index = 1;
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

    /// Appends `params` only if its serialized payload differs from the currently cached block,
    /// returning `Ok(true)` if a new generation was written or `Ok(false)` if skipped.
    pub fn save_if_changed<F: SlotReadFlash>(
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
        self.save(flash, params)?;
        Ok(true)
    }

    /// Unconditionally persists a new `generation + 1` slot, compacting into the alternate sector
    /// before erasing the old sector if the active sector has no remaining erased tail slots.
    pub fn save<F: SlotReadFlash>(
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
        if self.generation >= u32::MAX - 1 {
            return Err(ParamStoreError::GenerationOverflow);
        }
        let next_gen = self.generation + 1;

        if self.next_slot_index < self.slots_per_sector() {
            self.needs_rescan = true;
            self.write_slot_verified(
                flash,
                self.active_sector,
                self.next_slot_index,
                next_gen,
                params,
            )?;
            self.next_slot_index += 1;
            self.generation = next_gen;
            self.cached = Some(*params);
            self.needs_rescan = false;
            return Ok(next_gen);
        }

        // Active sector is full: erase the alternate sector first, write + verify the new generation
        // into slot 0 of the alternate sector, and leave the previous sector intact as power-loss history
        // until the next rollover.
        let target_sector = self.active_sector ^ 1;
        self.needs_rescan = true;
        self.erase_sector(flash, target_sector)?;
        self.write_slot_verified(flash, target_sector, 0, next_gen, params)?;
        self.active_sector = target_sector;
        self.next_slot_index = 1;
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

    fn write_slot_verified<F: NorFlash>(
        &self,
        flash: &mut F,
        sector_idx: u8,
        slot_idx: usize,
        generation: u32,
        params: &ParamBlock,
    ) -> Result<(), ParamStoreError<F::Error>> {
        let addr = self.sector_offset(sector_idx) + (slot_idx * PARAM_RECORD_SIZE) as u32;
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
    struct StrictH7SimFlash {
        bytes: Vec<u8>,
        write_calls: usize,
        erase_calls: usize,
        fail_second_flashword_once: bool,
        uncorrectable_ecc_flashwords: Vec<usize>,
        device_bus_fault_offset: Option<u32>,
        corrupt_readback_once: bool,
        fail_readback_err_once: bool,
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
                fail_second_flashword_once: false,
                uncorrectable_ecc_flashwords: Vec::new(),
                device_bus_fault_offset: None,
                corrupt_readback_once: false,
                fail_readback_err_once: false,
            }
        }
    }

    impl ReadNorFlash for StrictH7SimFlash {
        const READ_SIZE: usize = 1;

        fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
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
            if self.fail_readback_err_once {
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
            if self.corrupt_readback_once && !bytes.is_empty() {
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
        const ERASE_SIZE: usize = 256;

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
                if self.fail_second_flashword_once && chunk_idx == 1 {
                    self.fail_second_flashword_once = false;
                    // Program partial bytes of second flashword without valid CRC to simulate brownout
                    dst_word[0..8].copy_from_slice(&src_word[0..8]);
                    return Err(SimFlashErr::SimulatedPowerCut);
                }
                dst_word.copy_from_slice(src_word);
            }
            self.write_calls += 1;
            Ok(())
        }
    }

    // spec: openspec/specs/param-store/spec.md#Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    #[test]
    fn blank_format_multi_generation_append_ab_compaction_and_zero_write_reboot() {
        let mut flash = StrictH7SimFlash::new(512); // 2 sectors × 256 B = 4 slots per sector
        let defaults = ParamBlock::ark_fpv_default();

        let mut store = ParamStore::new(0, 256, 256).unwrap();
        assert!(!store.is_mounted());
        let boot1 = store.load_or_init(&mut flash, &defaults).unwrap();
        assert!(store.is_mounted());
        assert!(boot1.formatted_fresh);
        assert_eq!(boot1.generation, 1);
        assert_eq!(boot1.params, defaults);
        assert_eq!(flash.erase_calls, 0);
        assert_eq!(flash.write_calls, 1);

        // Clean reboot performs ZERO Flash writes and ZERO Flash erases!
        let mut reboot_store = ParamStore::new(0, 256, 256).unwrap();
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
        let mut cold_store = ParamStore::new(0, 256, 256).unwrap();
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

        // Exhaustively flip every single bit across all 64 bytes (512 single-bit corruptions) and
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
        let mut flash = StrictH7SimFlash::new(512);
        let mut store = ParamStore::new(0, 256, 256).unwrap();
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
        let mut recovered_store = ParamStore::new(0, 256, 256).unwrap();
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
        let mut fallback_store = ParamStore::new(0, 256, 256).unwrap();
        let fb = fallback_store.load_or_init(&mut flash, &params_v1).unwrap();
        assert_eq!(fb.generation, 2);
        assert_eq!(fb.params, params_v2);
        assert_eq!(fb.corrupt_slots_skipped, 2);

        // Totally garbage non-blank flash returns `CorruptNoFallback` until explicitly formatted:
        flash.bytes.fill(0xA5);
        let mut corrupt_store = ParamStore::new(0, 256, 256).unwrap();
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
        let mut id_reload = ParamStore::new(0, 256, 256).unwrap();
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
        let mut half_corrupt = StrictH7SimFlash::new(512);
        half_corrupt.bytes[0..64].fill(0x5A); // Sector A dirty/corrupt, Sector B blank
        let mut half_store = ParamStore::new(0, 256, 256).unwrap();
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
            ParamStore::new(0, 128, 256),
            Err(ParamStoreError::InvalidGeometry)
        );
        assert_eq!(
            ParamStore::new(16, 272, 256),
            Err(ParamStoreError::InvalidGeometry)
        );
        let mut out_of_bounds_store = ParamStore::new(0, 512, 256).unwrap();
        assert_eq!(
            out_of_bounds_store.load_or_init(&mut flash, &params_v1),
            Err(ParamStoreError::InvalidGeometry)
        );

        // Verify Sector B -> Sector A rollover erases Sector A (`0..256`) and preserves Sector B (`256..512`):
        let mut roll_flash = StrictH7SimFlash::new(512);
        let mut roll_store = ParamStore::new(0, 256, 256).unwrap();
        let mut p = params_v1;
        roll_store.load_or_init(&mut roll_flash, &p).unwrap(); // Sector A slot 0 (gen 1)
        for g in 2..=8u16 {
            p.actuator_pwm_hz = 400 + g;
            roll_store.save(&mut roll_flash, &p).unwrap();
        }
        // After gen 8: Sector B holds gens 5, 6, 7, 8 (full). Next save (gen 9) MUST erase Sector A (0..256)
        // and write gen 9 into Sector A slot 0 while keeping Sector B slot 3 (gen 8) intact!
        p.actuator_pwm_hz = 409;
        assert_eq!(roll_store.save(&mut roll_flash, &p).unwrap(), 9);
        let mut slot_a0 = [0u8; PARAM_RECORD_SIZE];
        let mut slot_a1 = [0u8; PARAM_RECORD_SIZE];
        let mut slot_b3 = [0u8; PARAM_RECORD_SIZE];
        roll_flash.read(0, &mut slot_a0).unwrap();
        roll_flash.read(64, &mut slot_a1).unwrap();
        roll_flash.read(256 + 3 * 64, &mut slot_b3).unwrap();
        assert_eq!(decode_record(&slot_a0).unwrap().0, 9);
        assert_eq!(decode_record(&slot_b3).unwrap().0, 8);
        assert_eq!(decode_record(&slot_a1), Err(ParamRecordError::ErasedSlot));
    }

    // spec: openspec/specs/param-store/spec.md#Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    #[test]
    fn uncorrectable_ecc_flashwords_skip_to_predecessor_while_unrelated_bus_errors_propagate() {
        // 1. Verify STM32H7 hardware ECC register probe classifier across all 4 hardware outcomes:
        assert_eq!(
            classify_stm32h7_flashword_probe(0x6003, 0, 0, 0),
            Stm32h7FlashwordReadOutcome::Clean
        );
        assert_eq!(
            classify_stm32h7_flashword_probe(0x6003, STM32H7_FLASH_SR_SNECCERR, 0x6003, 0),
            Stm32h7FlashwordReadOutcome::SingleBitCorrected
        );
        assert_eq!(
            classify_stm32h7_flashword_probe(
                0x6003,
                STM32H7_FLASH_SR_DBECCERR,
                0x8000 | 0x6003, // upper reserved bit ignored, 15-bit index matches
                0x0000_8200,     // BFARVALID | PRECISERR accompanying DBECCERR
            ),
            Stm32h7FlashwordReadOutcome::UncorrectableSlotEcc
        );
        // DBECCERR on a DIFFERENT flashword index or BusFault without DBECCERR is an unrelated fault:
        assert_eq!(
            classify_stm32h7_flashword_probe(
                0x6003,
                STM32H7_FLASH_SR_DBECCERR,
                0x6004,
                0x0000_8200
            ),
            Stm32h7FlashwordReadOutcome::UnrelatedBusFault
        );
        assert_eq!(
            classify_stm32h7_flashword_probe(0x6003, 0, 0x6003, 0x0000_0200),
            Stm32h7FlashwordReadOutcome::UnrelatedBusFault
        );

        // 2. Unreadable newest slot in the SAME sector (`Sector A` slot 1 has DBECCERR on 2nd 32B flashword):
        let mut flash = StrictH7SimFlash::new(512);
        let p1 = ParamBlock::ark_fpv_default();
        let mut p2 = p1;
        p2.actuator_pwm_hz = 420;
        let mut p3 = p2;
        p3.actuator_pwm_hz = 440;

        let mut store = ParamStore::new(0, 256, 256).unwrap();
        store.load_or_init(&mut flash, &p1).unwrap(); // gen 1 in Sector A slot 0 (fw 0, 1)
        store.save(&mut flash, &p2).unwrap(); // gen 2 in Sector A slot 1 (fw 2, 3)

        // Mark second flashword of slot 1 (`fw = 3`) with uncorrectable ECC:
        flash.uncorrectable_ecc_flashwords.push(3);
        let mut reboot_same = ParamStore::new(0, 256, 256).unwrap();
        let recovered_same = reboot_same.load_or_init(&mut flash, &p1).unwrap();
        assert_eq!(recovered_same.generation, 1);
        assert_eq!(recovered_same.params, p1);
        assert_eq!(recovered_same.corrupt_slots_skipped, 1);

        // Subsequent save skips ECC-damaged slot 1 and writes cleanly into erased slot 2 (`fw 4, 5`)!
        assert_eq!(reboot_same.save(&mut flash, &p3).unwrap(), 2);

        // 3. Unreadable newest slot in the ALTERNATE sector (`Sector B` slot 0 has DBECCERR after rollover):
        let mut p4 = p3;
        p4.actuator_pwm_hz = 460;
        let mut p5 = p4;
        p5.actuator_pwm_hz = 480;
        assert_eq!(reboot_same.save(&mut flash, &p4).unwrap(), 3); // Sector A slot 3 (Sector A now full)
        assert_eq!(reboot_same.save(&mut flash, &p5).unwrap(), 4); // Compacts to Sector B slot 0 (`fw 8, 9`)

        // Mark Sector B slot 0 (`fw = 8`) with uncorrectable ECC (e.g. power cut during compaction write):
        flash.uncorrectable_ecc_flashwords.push(8);
        let mut reboot_alt = ParamStore::new(0, 256, 256).unwrap();
        let recovered_alt = reboot_alt.load_or_init(&mut flash, &p1).unwrap();
        assert_eq!(recovered_alt.generation, 3);
        assert_eq!(recovered_alt.params, p4);
        assert_eq!(recovered_alt.corrupt_slots_skipped, 2);

        // Saving now erases Sector B (clearing the ECC-damaged flashword `fw = 8`!) and writes gen 4 cleanly:
        assert_eq!(reboot_alt.save(&mut flash, &p5).unwrap(), 4);
        assert!(!flash.uncorrectable_ecc_flashwords.contains(&8));

        // 4. Unrelated device/bus read error (`DeviceBusFault`, `is_uncorrectable_slot_error == false`)
        // MUST NOT be swallowed as a corrupt slot — it propagates immediately! Also verify `&mut F`
        // forwarding and conservative default `SlotReadFlash::is_uncorrectable_slot_error == false`:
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

        struct DefaultTraitFlash(StrictH7SimFlash);
        impl embedded_storage::nor_flash::ErrorType for DefaultTraitFlash {
            type Error = SimFlashErr;
        }
        impl ReadNorFlash for DefaultTraitFlash {
            const READ_SIZE: usize = 1;
            fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
                self.0.read(offset, bytes)
            }
            fn capacity(&self) -> usize {
                self.0.capacity()
            }
        }
        impl NorFlash for DefaultTraitFlash {
            const WRITE_SIZE: usize = FLASHWORD_BYTES;
            const ERASE_SIZE: usize = 256;
            fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
                self.0.erase(from, to)
            }
            fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
                self.0.write(offset, bytes)
            }
        }
        impl SlotReadFlash for DefaultTraitFlash {}
        assert!(!DefaultTraitFlash::is_uncorrectable_slot_error(
            &SimFlashErr::UncorrectableEcc
        ));

        flash.device_bus_fault_offset = Some(64);
        let mut bus_err_store = ParamStore::new(0, 256, 256).unwrap();
        assert_eq!(
            bus_err_store.load_or_init(&mut flash, &p1),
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
        let mut flash = StrictH7SimFlash::new(512);
        let mut unmounted = ParamStore::new(0, 256, 256).unwrap();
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
        flash.bytes[0..64].fill(0xA5); // Corrupt Sector A slot 0 so reload fails with CorruptNoFallback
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
        let mut retry_flash = StrictH7SimFlash::new(512);
        let mut store = ParamStore::new(0, 256, 256).unwrap();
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
}
