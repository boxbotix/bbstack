// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]` `STM32H743` and Cortex-M7 register-level hardware helpers and host-testable
//! state machines (`PLL1` / `SPI1` clock derivation, Bank 2 non-masking sector erase, ECC
//! flashword fault classification, stack-guard bounds, and non-blocking RTT panic progress).

use bbcore::FLASHWORD_BYTES;

use crate::imu::{IIM42653_MAX_SPI_HZ, IMU_PROBE_MAX_SPI_HZ, LSM6DSV32X_MAX_SPI_HZ};

// ============================================================================
// STM32H743 PLL1 / SPI1 kernel clock & fixed ARK target rates
// ============================================================================

/// Shared `STM32H743` `PLL1` VCO frequency (`960 MHz`: `16 MHz / 1 * 60` on `ARK FPV`,
/// `8 MHz / 1 * 120` on `Lucid H7`).
pub const STM32H7_PLL1_VCO_HZ: u32 = 960_000_000;

/// Shared `STM32H743` `PLL1_Q` divider (`DIV6` -> `960 MHz / 6 = 160 MHz` `SPI1` kernel clock).
pub const STM32H7_PLL1_Q_DIV: u32 = 6;

/// `STM32H743` `PLL1_Q` kernel clock driving `SPI1` (`960 MHz / 6 = 160 MHz`), derived from the
/// same `PLL1` inputs used to configure `RCC`.
pub const STM32H7_PLL1_Q_HZ: u32 = STM32H7_PLL1_VCO_HZ / STM32H7_PLL1_Q_DIV;

/// Derived `ARK FPV` `SPI1` boot probe target (`PLL1_Q / 256 = 625 kHz <= 1 MHz`).
///
/// Under `STM32H7` power-of-two `MBR` prescalers (`embassy-stm32` maps `kernel / freq` in
/// `96..=191` to `DIV128`), requesting a raw `1_000_000 Hz` at `160 MHz` (`ratio = 160`) would
/// select `1.25 MHz > 1 MHz`. Using `PLL1_Q / 256` (`625 kHz`, `ratio = 256 >= 192`) selects
/// `DIV256` cleanly at construction, rail reset, and probe.
pub const STM32H7_SPI1_PROBE_HZ: u32 = STM32H7_PLL1_Q_HZ / 256;

/// Derived `ARK FPV` `SPI1` operational target for `IIM-42653` (`PLL1_Q / 8 = 20 MHz <= 24 MHz`).
pub const STM32H7_SPI1_IIM42653_RUN_HZ: u32 = STM32H7_PLL1_Q_HZ / 8;

/// Derived `ARK FPV` `SPI1` operational target for `LSM6DSV32X` (`PLL1_Q / 16 = 10 MHz <= 10 MHz`).
pub const STM32H7_SPI1_LSM6DSV32X_RUN_HZ: u32 = STM32H7_PLL1_Q_HZ / 16;

/// Checks that a board's nominal `HSE` frequency, `DIVM1` predivider, and `DIVN1` multiplier
/// produce the exact shared [`STM32H7_PLL1_VCO_HZ`] (`960 MHz`) with zero remainder and no
/// overflow.
#[must_use]
pub const fn stm32h7_pll1_vco_matches(hse_hz: u32, prediv: u32, mul: u32) -> bool {
    if prediv == 0 || !hse_hz.is_multiple_of(prediv) {
        return false;
    }
    match (hse_hz / prediv).checked_mul(mul) {
        Some(vco_hz) => vco_hz == STM32H7_PLL1_VCO_HZ,
        None => false,
    }
}

/// Computes the effective `STM32H7` SPI master clock produced by `embassy-stm32`'s `MBR`
/// power-of-two baud-rate divider selection (`DIV2..=DIV256`) for `kernel_hz` and `target_hz`.
#[must_use]
pub const fn stm32h7_spi_effective_hz(kernel_hz: u32, target_hz: u32) -> u32 {
    if target_hz == 0 {
        return 0;
    }
    let div = match kernel_hz / target_hz {
        0 => return 0,
        1..=2 => 2,
        3..=5 => 4,
        6..=11 => 8,
        12..=23 => 16,
        24..=39 => 32,
        40..=95 => 64,
        96..=191 => 128,
        _ => 256,
    };
    kernel_hz / div
}

/// Maps the three supported IMU SPI clock ceilings (`1 MHz` probe, `24 MHz` `IIM-42653`, `10 MHz`
/// `LSM6DSV32X`) to the derived `STM32H7` `PLL1_Q` `/256`, `/8`, and `/16` target clocks,
/// rejecting any unsupported request with `None`.
#[must_use]
pub const fn stm32h7_spi1_target_hz_for_ceiling(max_spi_hz: u32) -> Option<u32> {
    match max_spi_hz {
        IMU_PROBE_MAX_SPI_HZ => Some(STM32H7_SPI1_PROBE_HZ),
        IIM42653_MAX_SPI_HZ => Some(STM32H7_SPI1_IIM42653_RUN_HZ),
        LSM6DSV32X_MAX_SPI_HZ => Some(STM32H7_SPI1_LSM6DSV32X_RUN_HZ),
        _ => None,
    }
}

const _: () = {
    assert!(STM32H7_PLL1_VCO_HZ.is_multiple_of(STM32H7_PLL1_Q_DIV));
    assert!(STM32H7_PLL1_Q_HZ == 160_000_000);
    assert!(stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, STM32H7_SPI1_PROBE_HZ) == 625_000);
    assert!(STM32H7_SPI1_PROBE_HZ <= IMU_PROBE_MAX_SPI_HZ);
    assert!(
        stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, STM32H7_SPI1_IIM42653_RUN_HZ) == 20_000_000
    );
    assert!(STM32H7_SPI1_IIM42653_RUN_HZ <= IIM42653_MAX_SPI_HZ);
    assert!(
        stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, STM32H7_SPI1_LSM6DSV32X_RUN_HZ) == 10_000_000
    );
    assert!(STM32H7_SPI1_LSM6DSV32X_RUN_HZ <= LSM6DSV32X_MAX_SPI_HZ);
};

// ============================================================================
// STM32H743 Bank 2 Sector 6/7 non-masking sector erase state machine
// ============================================================================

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
    /// Erase queue/operation is still in progress (`BSY | WBNE | QW != 0`); `error_flags` carries
    /// any hardware error bits currently asserted to be latched until busy bits clear.
    Busy { error_flags: u32 },
    /// Sector erase completed cleanly (`BSY == 0`, `WBNE == 0`, `QW == 0`, zero error flags);
    /// `clear_mask` clears `EOP` if set.
    Completed { clear_mask: u32 },
    /// Hardware Flash controller is idle (`BSY | WBNE | QW == 0`) with one or more error flags set.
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

/// Maps parameter Sector `6` or `7` back to its `(from, to)` byte span within Bank 2.
#[must_use]
pub const fn bank2_param_sector_range(sector_number: u8) -> Option<(u32, u32)> {
    match sector_number {
        6 => Some((0x000C_0000, 0x000E_0000)),
        7 => Some((0x000E_0000, 0x0010_0000)),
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

/// Classifies a dual-bank Flash status register (`SR2`) snapshot during a non-masking sector erase,
/// keeping the operation in [`BankErasePoll::Busy`] whenever `BSY | WBNE | QW != 0` even if an
/// error bit has already asserted.
#[must_use]
pub const fn evaluate_bank_erase_sr(sr: u32) -> BankErasePoll {
    let err = sr & BANK_ERASE_SR_ERROR_MASK;
    if (sr & BANK_ERASE_SR_BUSY_MASK) != 0 {
        BankErasePoll::Busy { error_flags: err }
    } else if err != 0 {
        BankErasePoll::Fault {
            clear_mask: sr & BANK_ERASE_SR_CLEAR_ALL_MASK,
            error_flags: err,
        }
    } else {
        BankErasePoll::Completed {
            clear_mask: sr & BANK_ERASE_SR_EOP,
        }
    }
}

/// Lifecycle state returned by [`BankEraseTracker::poll_sr`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BankEraseOutcome {
    /// No erase is currently tracked.
    Idle,
    /// Hardware still asserts `BSY | WBNE | QW != 0`; bank reads, writes, and `CR` relock MUST wait.
    Busy,
    /// Hardware reached idle (`BSY | WBNE | QW == 0`) with zero latched or current error flags.
    Completed { sector: u8 },
    /// Hardware reached idle (`BSY | WBNE | QW == 0`) after latching one or more error flags.
    Fault { sector: u8, error_flags: u32 },
}

/// Register action and poll outcome returned by [`BankEraseTracker::poll_sr`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BankEraseStep {
    /// Write-1-to-clear status mask to apply on this poll (`0` while busy or when no flags need clearing).
    pub clear_sr_mask: u32,
    /// `true` ONLY when an active erase transitions to hardware idle (`BSY | WBNE | QW == 0`),
    /// authorizing `CR` relock and release of the bank read/write access guard.
    pub relock_cr: bool,
    /// Poll outcome evaluated against accumulated error flags.
    pub outcome: BankEraseOutcome,
}

/// Stateful dual-bank non-masking sector-erase tracker.
///
/// Latches error flags observed while `BSY | WBNE | QW != 0` and defers `CR` relock and guard
/// release until all busy bits clear.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct BankEraseTracker {
    active_sector: Option<u8>,
    latched_errors: u32,
}

impl BankEraseTracker {
    /// Creates an idle [`BankEraseTracker`].
    #[must_use]
    pub const fn new() -> Self {
        Self {
            active_sector: None,
            latched_errors: 0,
        }
    }

    /// Returns `true` while an erase is active in hardware (including `busy + error` states).
    #[must_use]
    pub const fn is_active(&self) -> bool {
        self.active_sector.is_some()
    }

    /// Returns the sector number of the active erase, if any.
    #[must_use]
    pub const fn active_sector(&self) -> Option<u8> {
        self.active_sector
    }

    /// Returns error flags latched across busy polls of the active erase.
    #[must_use]
    pub const fn latched_errors(&self) -> u32 {
        self.latched_errors
    }

    /// Marks `sector` as having an active hardware erase in flight with zero latched errors.
    pub const fn begin(&mut self, sector: u8) {
        self.active_sector = Some(sector);
        self.latched_errors = 0;
    }

    /// Evaluates a status-register sample, keeping the guard active while `BSY | WBNE | QW != 0`
    /// and releasing + relocking only once hardware reaches idle.
    pub const fn poll_sr(&mut self, sr: u32) -> BankEraseStep {
        let Some(sector) = self.active_sector else {
            return BankEraseStep {
                clear_sr_mask: 0,
                relock_cr: false,
                outcome: BankEraseOutcome::Idle,
            };
        };

        if let BankErasePoll::Busy { error_flags } = evaluate_bank_erase_sr(sr) {
            self.latched_errors |= error_flags;
            return BankEraseStep {
                clear_sr_mask: 0,
                relock_cr: false,
                outcome: BankEraseOutcome::Busy,
            };
        }

        let total_errors = self.latched_errors | (sr & BANK_ERASE_SR_ERROR_MASK);
        let clear_sr_mask = (sr & BANK_ERASE_SR_CLEAR_ALL_MASK) | total_errors;
        self.active_sector = None;
        self.latched_errors = 0;
        let outcome = if total_errors != 0 {
            BankEraseOutcome::Fault {
                sector,
                error_flags: total_errors,
            }
        } else {
            BankEraseOutcome::Completed { sector }
        };
        BankEraseStep {
            clear_sr_mask,
            relock_cr: true,
            outcome,
        }
    }
}

// ============================================================================
// STM32H743 FLASH_SR / SCB->CFSR 32-byte flashword ECC fault classifier
// ============================================================================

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

// ============================================================================
// Cortex-M7 stack-guard & defmt-rtt panic-write progress models
// ============================================================================

/// Size of the bottom-of-SRAM Cortex-M7 `MPU` Region 0 `No Access` guard (`32 KB` = `2^(14+1)`).
pub const STACK_GUARD_SIZE_BYTES: u32 = 32 * 1024;

/// Usable downward-growing call-stack budget above the `32 KB` `MPU` guard (`64 KB`).
pub const STACK_USABLE_BYTES: u32 = 64 * 1024;

/// Dedicated 8-byte-aligned emergency stack (`512` B in `.bss` above `_stack_start`) switched onto
/// `MSP` at the very first instructions of `HardFault` prior to any `push`.
pub const FAULT_EMERGENCY_STACK_BYTES: usize = 512;

/// Worst-case Cortex-M7 hardware exception frame size with FPU state (`S0..S15`, `FPSCR`, aligner).
pub const CORTEX_M7_FPU_EXCEPTION_FRAME_BYTES: u32 = 104;

/// RTT control-block `flags & 0b11` mode requesting the target to spin when the up-buffer is full.
pub const RTT_MODE_BLOCK_IF_FULL: u32 = 2;

/// Classification of a downward stack allocation (`sp_before - alloc_bytes`) against a bottom-of-SRAM
/// `MPU` Region 0 guard (`[sram_base, sram_base + guard_bytes)`) with `HFNMIENA = 0`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StackOverflowOutcome {
    /// Allocation remains inside `[sram_base + guard_bytes, sram_base + guard_bytes + usable_bytes]`.
    WithinUsableStack,
    /// Allocation crosses below `_stack_end` into mapped `MPU` Region 0 SRAM, tripping `MemManage`
    /// -> `HardFault`, and hardware exception stacking (`hw_frame_bytes`) still lands `>= sram_base`
    /// so `HardFault` pivots `MSP` cleanly without Cortex-M7 `Lockup`.
    TrappedInMappedGuard {
        fault_sp: u32,
        post_hw_stack_sp: u32,
    },
    /// Allocation or hardware exception frame underflows below `sram_base` into unmapped address
    /// space, risking `STKERR` -> Cortex-M `Lockup`.
    UnmappedUnderflowLockup,
}

/// Evaluates whether a single-frame stack allocation of `alloc_bytes` starting from `sp_before`
/// stays in usable stack, traps cleanly inside the mapped `MPU` Region 0 guard, or underflows
/// unmapped memory below `sram_base`.
#[must_use]
pub const fn evaluate_stack_overflow_guard(
    sram_base: u32,
    guard_bytes: u32,
    usable_bytes: u32,
    sp_before: u32,
    alloc_bytes: u32,
    hw_frame_bytes: u32,
) -> StackOverflowOutcome {
    let Some(stack_end) = sram_base.checked_add(guard_bytes) else {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    };
    let Some(stack_start) = stack_end.checked_add(usable_bytes) else {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    };
    if sp_before < stack_end || sp_before > stack_start {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    }
    let Some(fault_sp) = sp_before.checked_sub(alloc_bytes) else {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    };
    if fault_sp >= stack_end {
        return StackOverflowOutcome::WithinUsableStack;
    }
    let Some(post_hw_stack_sp) = fault_sp.checked_sub(hw_frame_bytes) else {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    };
    if post_hw_stack_sp < sram_base {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    }
    StackOverflowOutcome::TrappedInMappedGuard {
        fault_sp,
        post_hw_stack_sp,
    }
}

/// Outcome of emitting a diagnostic frame in `#[panic_handler]` over a `defmt-rtt` 1.3 up-channel
/// prior to `SCB::sys_reset()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RttPanicWriteOutcome {
    /// `Channel::write_all` completes in `write_passes` bounded loop iterations and proceeds
    /// immediately to `SCB::sys_reset()`.
    BoundedProgress { write_passes: usize },
    /// `Channel::write_all` enters `blocking_write` and spins forever once `available == 0` waiting
    /// for a detached debug probe to advance the RTT read cursor (or `buf_size == 0` with non-empty
    /// input).
    SpinsWaitingForHost,
}

/// Evaluates `defmt-rtt` 1.3 `Channel::write_all` bounded progress in `#[panic_handler]` given the
/// `disable-blocking-mode` compile-time feature flag, runtime `channel_flags`, ring `buf_size`, and
/// `available_buffer_size` (`free_bytes <= buf_size - 1`).
#[must_use]
pub const fn evaluate_rtt_panic_write(
    disable_blocking_mode: bool,
    channel_flags: u32,
    buf_size: usize,
    free_bytes: usize,
    message_bytes: usize,
) -> RttPanicWriteOutcome {
    if message_bytes == 0 {
        return RttPanicWriteOutcome::BoundedProgress { write_passes: 0 };
    }
    if buf_size == 0 {
        return RttPanicWriteOutcome::SpinsWaitingForHost;
    }
    let host_requested_blocking = (channel_flags & 0b11) == RTT_MODE_BLOCK_IF_FULL;
    if !disable_blocking_mode && host_requested_blocking {
        let max_avail = buf_size - 1;
        let avail = if free_bytes <= max_avail {
            free_bytes
        } else {
            max_avail
        };
        if message_bytes > avail {
            return RttPanicWriteOutcome::SpinsWaitingForHost;
        }
        return RttPanicWriteOutcome::BoundedProgress { write_passes: 1 };
    }
    RttPanicWriteOutcome::BoundedProgress {
        write_passes: message_bytes.div_ceil(buf_size),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::imu::{ImuError, validate_spi_clock_hz};

    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: `ARK FPV` `SPI1` DMA `1 kHz` IMU auto-probe and `Bank2Region` Flash parameter boot initialization
    #[test]
    fn shared_pll1_clock_derivation_fixed_ark_targets_and_1mhz_rounding_trap() {
        // Independent arithmetic oracle:
        // - ARK FPV: 16 MHz HSE / 1 * 60 = 960 MHz VCO; 960 MHz / 6 = 160 MHz PLL1_Q
        // - Lucid H7: 8 MHz HSE / 1 * 120 = 960 MHz VCO; 960 MHz / 6 = 160 MHz PLL1_Q
        assert!(stm32h7_pll1_vco_matches(16_000_000, 1, 60));
        assert!(stm32h7_pll1_vco_matches(8_000_000, 1, 120));
        assert!(stm32h7_pll1_vco_matches(16_000_000, 2, 120)); // non-unit prediv must divide, not multiply
        assert!(!stm32h7_pll1_vco_matches(16_000_000, 0, 120));
        assert!(!stm32h7_pll1_vco_matches(16_000_001, 2, 120)); // truncating division would yield 960 MHz, must reject non-exact prediv
        assert!(!stm32h7_pll1_vco_matches(16_000_000, 3, 180)); // non-exact prediv
        assert!(!stm32h7_pll1_vco_matches(16_000_000, 2, 100)); // 800 MHz != 960 MHz
        assert!(!stm32h7_pll1_vco_matches(24_000_000, 2, 120)); // 1440 MHz != 960 MHz
        assert!(!stm32h7_pll1_vco_matches(u32::MAX, 1, 2)); // overflow fails closed

        assert_eq!(STM32H7_PLL1_Q_HZ, 160_000_000);
        assert_eq!(STM32H7_SPI1_PROBE_HZ, 625_000);
        assert_eq!(STM32H7_SPI1_IIM42653_RUN_HZ, 20_000_000);
        assert_eq!(STM32H7_SPI1_LSM6DSV32X_RUN_HZ, 10_000_000);

        // Supported chip ceilings map exclusively to the three derived targets:
        assert_eq!(
            stm32h7_spi1_target_hz_for_ceiling(IMU_PROBE_MAX_SPI_HZ),
            Some(625_000)
        );
        assert_eq!(
            stm32h7_spi1_target_hz_for_ceiling(IIM42653_MAX_SPI_HZ),
            Some(20_000_000)
        );
        assert_eq!(
            stm32h7_spi1_target_hz_for_ceiling(LSM6DSV32X_MAX_SPI_HZ),
            Some(10_000_000)
        );
        // Unsupported ceilings (including raw derived rates or arbitrary frequencies) fail closed:
        for unsupported in [
            0,
            625_000,
            999_999,
            1_000_001,
            8_000_000,
            12_000_000,
            20_000_000,
            24_000_001,
            u32::MAX,
        ] {
            assert_eq!(stm32h7_spi1_target_hz_for_ceiling(unsupported), None);
        }

        // Independent check of `stm32h7_spi_effective_hz` against 625 kHz, 20 MHz, 10 MHz,
        // edge dividers, and the 1 MHz rounding trap (160 MHz / 1 MHz = 160 -> DIV128 = 1.25 MHz > 1 MHz):
        assert_eq!(stm32h7_spi_effective_hz(160_000_000, 0), 0);
        assert_eq!(stm32h7_spi_effective_hz(160_000_000, 160_000_001), 0);
        let trap_hz = stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, IMU_PROBE_MAX_SPI_HZ);
        assert_eq!(trap_hz, 1_250_000);
        assert_eq!(
            validate_spi_clock_hz(trap_hz, IMU_PROBE_MAX_SPI_HZ),
            Err(ImuError::SpiClockOutOfRange {
                actual_hz: 1_250_000,
                max_hz: 1_000_000,
            })
        );

        let probe_actual = stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, STM32H7_SPI1_PROBE_HZ);
        assert_eq!(probe_actual, 625_000);
        assert_eq!(
            validate_spi_clock_hz(probe_actual, IMU_PROBE_MAX_SPI_HZ),
            Ok(())
        );

        let iim_actual = stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, STM32H7_SPI1_IIM42653_RUN_HZ);
        assert_eq!(iim_actual, 20_000_000);
        assert_eq!(
            validate_spi_clock_hz(iim_actual, IIM42653_MAX_SPI_HZ),
            Ok(())
        );

        let lsm_actual =
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, STM32H7_SPI1_LSM6DSV32X_RUN_HZ);
        assert_eq!(lsm_actual, 10_000_000);
        assert_eq!(
            validate_spi_clock_hz(lsm_actual, LSM6DSV32X_MAX_SPI_HZ),
            Ok(())
        );
    }

    // spec: openspec/specs/param-store/spec.md#Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    #[test]
    fn stm32h7_flashword_probe_classifies_ecc_and_preserves_unrelated_processor_faults() {
        assert!(stm32h7_can_start_flashword_probe(0, 0, 0));
        assert!(stm32h7_can_start_flashword_probe(
            STM32H7_FLASH_SR_SNECCERR,
            0x0001_0001,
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

        let probed_addr = 0x081C_0060_u32;
        let probed_fw = 0x6003_u32;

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
                scb_cfsr_clear_mask: STM32H7_SCB_CFSR_BFARVALID | STM32H7_SCB_CFSR_PRECISERR,
                clear_busfault_pended: true,
            }
        );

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

        assert_eq!(
            classify_stm32h7_flashword_probe(
                probed_fw,
                STM32H7_FLASH_SR_DBECCERR,
                probed_fw,
                0x0000_8600,
            ),
            Stm32h7FlashwordReadOutcome::UnrelatedBusFault
        );

        for unrelated_snap in [
            Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: probed_fw,
                scb_cfsr: 0x0000_8600,
                scb_bfar: probed_addr,
                scb_shcsr: STM32H7_SCB_SHCSR_BUSFAULTPENDED,
            },
            Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: probed_fw,
                scb_cfsr: STM32H7_SCB_CFSR_BFARVALID | STM32H7_SCB_CFSR_PRECISERR,
                scb_bfar: probed_addr + 32,
                scb_shcsr: 0,
            },
            Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: probed_fw,
                scb_cfsr: STM32H7_SCB_CFSR_BFARVALID,
                scb_bfar: probed_addr,
                scb_shcsr: 0,
            },
            Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: probed_fw,
                scb_cfsr: 0,
                scb_bfar: 0,
                scb_shcsr: STM32H7_SCB_SHCSR_BUSFAULTPENDED,
            },
            Stm32h7FlashwordProbeSnapshot {
                flashword_addr: probed_addr,
                expected_flashword_index: probed_fw,
                flash_sr: STM32H7_FLASH_SR_DBECCERR,
                flash_ecc_far: probed_fw + 1,
                scb_cfsr: STM32H7_SCB_CFSR_BFARVALID | STM32H7_SCB_CFSR_PRECISERR,
                scb_bfar: probed_addr,
                scb_shcsr: 0,
            },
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
    }

    // spec: firmware-bsp / Strict `1024 KB` Bank 1 firmware `FLASH` isolation and disarmed-only Bank 2 parameter saves
    #[test]
    fn bank2_sector_mapping_erase_cr_and_busy_error_latching_state_machine() {
        assert_eq!(bank2_param_sector_number(0x000C_0000, 128 * 1024), Some(6));
        assert_eq!(bank2_param_sector_number(0x000E_0000, 128 * 1024), Some(7));
        assert_eq!(
            bank2_param_sector_range(6),
            Some((0x000C_0000, 0x000E_0000))
        );
        assert_eq!(
            bank2_param_sector_range(7),
            Some((0x000E_0000, 0x0010_0000))
        );
        for bad_sector in [0u8, 5, 8, u8::MAX] {
            assert_eq!(bank2_param_sector_range(bad_sector), None);
        }
        for (bad_off, bad_len) in [
            (0x0000_0000, 128 * 1024),
            (0x000A_0000, 128 * 1024),
            (0x000C_0020, 128 * 1024),
            (0x000C_0000, 64 * 1024),
            (0x000C_0000, 256 * 1024),
            (0x0010_0000, 128 * 1024),
        ] {
            assert_eq!(bank2_param_sector_number(bad_off, bad_len), None);
        }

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
            assert_eq!(
                evaluate_bank_erase_sr(busy_bit),
                BankErasePoll::Busy { error_flags: 0 }
            );
            assert_eq!(
                evaluate_bank_erase_sr(busy_bit | BANK_ERASE_SR_EOP),
                BankErasePoll::Busy { error_flags: 0 }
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
            for busy_bit in [BANK_ERASE_SR_BSY, BANK_ERASE_SR_WBNE, BANK_ERASE_SR_QW] {
                assert_eq!(
                    evaluate_bank_erase_sr(err_bit | busy_bit),
                    BankErasePoll::Busy {
                        error_flags: err_bit,
                    }
                );
            }
            assert_eq!(
                evaluate_bank_erase_sr(err_bit),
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

        let mut tracker = BankEraseTracker::new();
        assert!(!tracker.is_active());
        assert_eq!(tracker.active_sector(), None);
        assert_eq!(tracker.latched_errors(), 0);
        assert_eq!(
            tracker.poll_sr(BANK_ERASE_SR_BSY),
            BankEraseStep {
                outcome: BankEraseOutcome::Idle,
                clear_sr_mask: 0,
                relock_cr: false,
            }
        );

        // 1. Overlapping busy/idle error flags (`QW | WRPERR` -> `BSY` -> `WRPERR | PGSPERR | EOP`):
        let wrperr = 1u32 << 17;
        let pgsperr = 1u32 << 18;
        tracker.begin(6);
        assert!(tracker.is_active());
        assert_eq!(tracker.active_sector(), Some(6));
        assert_eq!(
            tracker.poll_sr(BANK_ERASE_SR_QW | wrperr),
            BankEraseStep {
                clear_sr_mask: 0,
                relock_cr: false,
                outcome: BankEraseOutcome::Busy,
            }
        );
        assert_eq!(tracker.latched_errors(), wrperr);
        assert_eq!(
            tracker.poll_sr(BANK_ERASE_SR_BSY),
            BankEraseStep {
                clear_sr_mask: 0,
                relock_cr: false,
                outcome: BankEraseOutcome::Busy,
            }
        );
        assert_eq!(
            tracker.poll_sr(wrperr | pgsperr | BANK_ERASE_SR_EOP),
            BankEraseStep {
                clear_sr_mask: wrperr | pgsperr | BANK_ERASE_SR_EOP,
                relock_cr: true,
                outcome: BankEraseOutcome::Fault {
                    sector: 6,
                    error_flags: wrperr | pgsperr,
                },
            }
        );
        assert!(!tracker.is_active());
        assert_eq!(tracker.active_sector(), None);
        assert_eq!(tracker.latched_errors(), 0);

        // 2. Transient erase fault disappearing before idle (`QW | WRPERR` -> `BSY` -> `0`):
        //    latched `WRPERR` must survive even when `sr == 0` on the final idle poll.
        tracker.begin(6);
        assert!(tracker.is_active());
        assert_eq!(tracker.active_sector(), Some(6));
        assert_eq!(
            tracker.poll_sr(BANK_ERASE_SR_QW | wrperr),
            BankEraseStep {
                clear_sr_mask: 0,
                relock_cr: false,
                outcome: BankEraseOutcome::Busy,
            }
        );
        assert!(tracker.is_active());
        assert_eq!(tracker.active_sector(), Some(6));
        assert_eq!(tracker.latched_errors(), wrperr);
        assert_eq!(
            tracker.poll_sr(BANK_ERASE_SR_BSY),
            BankEraseStep {
                clear_sr_mask: 0,
                relock_cr: false,
                outcome: BankEraseOutcome::Busy,
            }
        );
        assert!(tracker.is_active());
        assert_eq!(tracker.active_sector(), Some(6));
        assert_eq!(tracker.latched_errors(), wrperr);
        assert_eq!(
            tracker.poll_sr(0),
            BankEraseStep {
                clear_sr_mask: wrperr,
                relock_cr: true,
                outcome: BankEraseOutcome::Fault {
                    sector: 6,
                    error_flags: wrperr,
                },
            }
        );
        assert!(!tracker.is_active());
        assert_eq!(tracker.active_sector(), None);
        assert_eq!(tracker.latched_errors(), 0);

        // 3. Disjoint busy fault followed by a different final error with `EOP`
        //    (`WBNE | WRPERR` -> `PGSPERR | EOP`): both `WRPERR` and `PGSPERR` must survive.
        tracker.begin(7);
        assert_eq!(
            tracker.poll_sr(BANK_ERASE_SR_WBNE | wrperr),
            BankEraseStep {
                clear_sr_mask: 0,
                relock_cr: false,
                outcome: BankEraseOutcome::Busy,
            }
        );
        assert!(tracker.is_active());
        assert_eq!(tracker.active_sector(), Some(7));
        assert_eq!(tracker.latched_errors(), wrperr);
        assert_eq!(
            tracker.poll_sr(pgsperr | BANK_ERASE_SR_EOP),
            BankEraseStep {
                clear_sr_mask: wrperr | pgsperr | BANK_ERASE_SR_EOP,
                relock_cr: true,
                outcome: BankEraseOutcome::Fault {
                    sector: 7,
                    error_flags: wrperr | pgsperr,
                },
            }
        );
        assert!(!tracker.is_active());
        assert_eq!(tracker.active_sector(), None);
        assert_eq!(tracker.latched_errors(), 0);

        // 4. Clean completion (`EOP` with zero latched or current errors):
        tracker.begin(7);
        assert_eq!(
            tracker.poll_sr(BANK_ERASE_SR_EOP),
            BankEraseStep {
                clear_sr_mask: BANK_ERASE_SR_EOP,
                relock_cr: true,
                outcome: BankEraseOutcome::Completed { sector: 7 },
            }
        );
        assert!(!tracker.is_active());
        assert_eq!(tracker.active_sector(), None);
        assert_eq!(tracker.latched_errors(), 0);
    }

    /// Cycle-accurate STM32 RM0433 edge-aligned upcounting (`PWM Mode 1`: pin HIGH iff `ccxe && moe && cnt < active_ccr`)
    /// counter & output model verifying boot first-edge latency/pulse-width invariance.
    struct Rm0433UpcountPwmModel {
        arr: u32,
        cnt: u32,
        cen: bool,
        moe: bool,
        ccxe: [bool; 4],
        preload_ccr: [u32; 4],
        active_ccr: [u32; 4],
        uif: bool,
    }

    impl Rm0433UpcountPwmModel {
        fn new_stopped(arr: u32) -> Self {
            Self {
                arr,
                cnt: 0,
                cen: false,
                moe: false,
                ccxe: [false; 4],
                preload_ccr: [0; 4],
                active_ccr: [0; 4],
                uif: false,
            }
        }

        fn pin_high(&self, ch: usize) -> bool {
            self.ccxe[ch] && self.moe && (self.cnt < self.active_ccr[ch])
        }

        fn software_ug(&mut self) {
            self.cnt = 0;
            self.active_ccr = self.preload_ccr;
            self.uif = false;
        }

        fn tick_clock(&mut self) {
            if !self.cen {
                return;
            }
            if self.cnt >= self.arr {
                self.cnt = 0;
                self.active_ccr = self.preload_ccr;
                self.uif = true;
            } else {
                self.cnt += 1;
            }
        }
    }

    // spec: firmware-bsp / ARK FPV `PE6` (`nARMED`) high-Z disarm interlock and 9-channel disarmed PWM initialization
    #[test]
    fn boot_counter_parked_at_arr_keeps_pins_low_before_start_and_preserves_exact_first_pulse_width()
     {
        let arr = 2_499_u32;
        let disarmed_ccr = 900_u32;
        let pre_start_delay_ticks = 373_u32;

        let mut m = Rm0433UpcountPwmModel::new_stopped(arr);
        m.preload_ccr = [disarmed_ccr; 4];
        m.software_ug();
        m.cnt = arr;
        m.moe = true;

        let mut high_ticks_before_cen = [0_u32; 4];
        for ch_enable in 0..4 {
            m.ccxe[ch_enable] = true;
            for _ in 0..pre_start_delay_ticks {
                for ch in 0..4 {
                    if m.pin_high(ch) {
                        high_ticks_before_cen[ch] += 1;
                    }
                }
                m.tick_clock();
            }
        }
        assert_eq!(high_ticks_before_cen, [0; 4]);

        m.cen = true;
        assert!(!m.pin_high(0));

        let mut first_rising_tick = [None; 4];
        let mut first_pulse_high_ticks = [0_u32; 4];
        for t in 1..=(arr + 1) {
            m.tick_clock();
            for ch in 0..4 {
                if m.pin_high(ch) {
                    if first_rising_tick[ch].is_none() {
                        first_rising_tick[ch] = Some(t);
                    }
                    first_pulse_high_ticks[ch] += 1;
                }
            }
        }

        assert_eq!(first_rising_tick, [Some(1); 4]);
        assert_eq!(first_pulse_high_ticks, [disarmed_ccr; 4]);
    }

    // spec: actuator-pwm / Pre-parameter universal zero-pulse configuration and per-domain PWM rate selection
    #[test]
    fn two_phase_zero_safe_to_domain_reconfigure_holds_pins_low_until_rollover() {
        use bbcore::actuator::{ACTUATOR_CHANNELS, ActuatorConfig};
        use bbcore::mixer::domain_actuator_config;
        use bbwire::VehicleDomain;

        let safe_cfg = ActuatorConfig::all_zero_safe();
        let phase1_arr = u32::from(safe_cfg.period_us) - 1;
        let phase1_duties =
            safe_cfg.disarmed_duties(&[u32::from(safe_cfg.period_us); ACTUATOR_CHANNELS]);

        let mut m = Rm0433UpcountPwmModel::new_stopped(phase1_arr);
        m.preload_ccr = [
            phase1_duties[0],
            phase1_duties[1],
            phase1_duties[2],
            phase1_duties[3],
        ];
        m.software_ug();
        m.cnt = phase1_arr;
        m.ccxe = [true; 4];
        m.moe = true;
        m.cen = true;

        for _ in 0..(2 * (phase1_arr + 1)) {
            m.tick_clock();
            for ch in 0..4 {
                assert!(!m.pin_high(ch));
            }
        }

        let surface_cfg = domain_actuator_config(VehicleDomain::Rover);
        assert_eq!(surface_cfg.pwm_hz(), 50);
        let phase2_max_duty = u32::from(surface_cfg.period_us);
        let phase2_arr = phase2_max_duty - 1;
        let phase2_duties = surface_cfg.disarmed_duties(&[phase2_max_duty; ACTUATOR_CHANNELS]);

        m.cen = false;
        m.preload_ccr = [0; 4];
        m.software_ug();
        m.ccxe = [false; 4];
        m.arr = phase2_arr;
        m.preload_ccr = [
            phase2_duties[0],
            phase2_duties[1],
            phase2_duties[2],
            phase2_duties[3],
        ];
        m.software_ug();
        m.cnt = phase2_arr;

        for ch_enable in 0..4 {
            m.ccxe[ch_enable] = true;
            for ch in 0..4 {
                assert!(!m.pin_high(ch));
            }
        }

        m.cen = true;
        let mut high_ticks = [0_u32; 4];
        for _ in 1..=(phase2_arr + 1) {
            m.tick_clock();
            for (ch, count) in high_ticks.iter_mut().enumerate() {
                if m.pin_high(ch) {
                    *count += 1;
                }
            }
        }
        assert_eq!(high_ticks, [1_500, 1_500, 0, 0]);
    }

    // spec: actuator-pwm / Pre-parameter universal zero-pulse configuration and per-domain PWM rate selection
    #[test]
    fn free_running_pwm_preserves_neutral_pulse_across_core_halt_and_unchanged_saves() {
        use bbcore::imu::BoardRotation;
        use bbcore::mixer::domain_actuator_config;
        use bbcore::param::{BootParamState, BootParamStatus, ParamBlock, decode_vehicle_domain};
        use bbwire::VehicleDomain;

        let rover_cfg = domain_actuator_config(VehicleDomain::Rover);
        let arr = u32::from(rover_cfg.period_us) - 1;
        let neutral_ccr = 1_500_u32;

        let make_running_surface_bank = || {
            let mut m = Rm0433UpcountPwmModel::new_stopped(arr);
            m.preload_ccr = [neutral_ccr, neutral_ccr, 0, 0];
            m.software_ug();
            m.cnt = arr;
            m.ccxe = [true; 4];
            m.moe = true;
            m.cen = true;
            m
        };

        let measure_max_pulse_under_halt = |freeze_timer_on_halt: bool| -> u32 {
            let mut m = make_running_surface_bank();
            let mut cur_high = 0_u32;
            let mut max_high = 0_u32;
            for wall_us in 1..=70_000_u32 {
                let cpu_halted = (701..=50_700).contains(&wall_us);
                if !(cpu_halted && freeze_timer_on_halt) {
                    m.tick_clock();
                }
                if m.pin_high(0) {
                    cur_high += 1;
                    max_high = max_high.max(cur_high);
                } else {
                    cur_high = 0;
                }
            }
            max_high
        };
        assert_eq!(measure_max_pulse_under_halt(true), 51_500);
        assert_eq!(measure_max_pulse_under_halt(false), neutral_ccr);

        let mut m = make_running_surface_bank();
        let mut cur_cfg = rover_cfg;
        let mut reconfigure_ops = 0_u32;
        let mut pulse_widths_observed = [0_u32; 2];
        let mut pulse_idx = 0_usize;
        let mut cur_high = 0_u32;

        let mut boot_state = BootParamState {
            active_params: ParamBlock {
                vehicle_domain: 1,
                actuator_pwm_hz: 50,
                ..ParamBlock::default()
            },
            actuator_config: rover_cfg,
            status: BootParamStatus::Loaded {
                generation: 1,
                formatted_fresh: false,
                corrupt_slots_skipped: 0,
            },
        };

        for step in 1..=(2 * (arr + 1)) {
            m.tick_clock();
            if step == 700 {
                if let Some(next_cfg) = boot_state.disarmed_reconfigure_target(&cur_cfg, false) {
                    reconfigure_ops += 1;
                    m.cen = false;
                    m.preload_ccr = [0; 4];
                    m.software_ug();
                    cur_cfg = next_cfg;
                }
            } else if step == 20_700 {
                boot_state.active_params.imu_rotation = BoardRotation::Identity;
                boot_state.actuator_config = domain_actuator_config(decode_vehicle_domain(
                    boot_state.active_params.vehicle_domain,
                ));
                if let Some(next_cfg) = boot_state.disarmed_reconfigure_target(&cur_cfg, false) {
                    reconfigure_ops += 1;
                    m.cen = false;
                    m.preload_ccr = [0; 4];
                    m.software_ug();
                    cur_cfg = next_cfg;
                }
            }

            if m.pin_high(0) {
                cur_high += 1;
            } else if cur_high > 0 {
                pulse_widths_observed[pulse_idx] = cur_high;
                pulse_idx += 1;
                cur_high = 0;
            }
        }
        assert_eq!(reconfigure_ops, 0);
        assert_eq!(pulse_widths_observed, [1_500, 1_500]);

        boot_state.active_params.vehicle_domain = 0;
        boot_state.actuator_config = domain_actuator_config(VehicleDomain::Quadcopter);
        let next = boot_state
            .disarmed_reconfigure_target(&cur_cfg, false)
            .expect("domain change must reconfigure disarmed timers");
        assert_eq!(next.pwm_hz(), 400);
    }

    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: Safe-pins-first `panic` / `HardFault` reset handlers, control-loop-only `IWDG1` supervision, and `RCC.RSR` reset-reason reporting
    #[test]
    fn stack_guard_32kb_traps_oversized_frames_where_1kb_underflows_unmapped_sram() {
        let sram_base = 0x2400_0000_u32;
        let hw_frame = CORTEX_M7_FPU_EXCEPTION_FRAME_BYTES;

        for oversized_frame in [921_u32, 0x670, 0x840, 0x958, 16_384] {
            assert_eq!(
                evaluate_stack_overflow_guard(
                    sram_base,
                    1_024,
                    63 * 1024,
                    sram_base + 1_024,
                    oversized_frame,
                    hw_frame,
                ),
                StackOverflowOutcome::UnmappedUnderflowLockup,
            );

            let expected_fault_sp = (sram_base + STACK_GUARD_SIZE_BYTES) - oversized_frame;
            let expected_post_hw_sp = expected_fault_sp - hw_frame;
            assert!(expected_fault_sp < sram_base + STACK_GUARD_SIZE_BYTES);
            assert!(expected_post_hw_sp >= sram_base);
            assert_eq!(
                evaluate_stack_overflow_guard(
                    sram_base,
                    STACK_GUARD_SIZE_BYTES,
                    STACK_USABLE_BYTES,
                    sram_base + STACK_GUARD_SIZE_BYTES,
                    oversized_frame,
                    hw_frame,
                ),
                StackOverflowOutcome::TrappedInMappedGuard {
                    fault_sp: expected_fault_sp,
                    post_hw_stack_sp: expected_post_hw_sp,
                },
            );
        }

        let stack_end = sram_base + STACK_GUARD_SIZE_BYTES;
        let stack_start = stack_end + STACK_USABLE_BYTES;
        assert_eq!(stack_end, 0x2400_8000);
        assert_eq!(stack_start, 0x2401_8000);
        assert_eq!(
            evaluate_stack_overflow_guard(
                sram_base,
                STACK_GUARD_SIZE_BYTES,
                STACK_USABLE_BYTES,
                stack_start,
                2_392,
                hw_frame,
            ),
            StackOverflowOutcome::WithinUsableStack,
        );
        assert_eq!(
            evaluate_stack_overflow_guard(
                sram_base,
                STACK_GUARD_SIZE_BYTES,
                STACK_USABLE_BYTES,
                stack_end + 2_392,
                2_392,
                hw_frame,
            ),
            StackOverflowOutcome::WithinUsableStack,
        );
        assert_eq!(
            evaluate_stack_overflow_guard(
                sram_base,
                STACK_GUARD_SIZE_BYTES,
                STACK_USABLE_BYTES,
                stack_end,
                1,
                hw_frame,
            ),
            StackOverflowOutcome::TrappedInMappedGuard {
                fault_sp: stack_end - 1,
                post_hw_stack_sp: stack_end - 1 - hw_frame,
            },
        );
        assert_eq!(
            evaluate_stack_overflow_guard(
                sram_base,
                STACK_GUARD_SIZE_BYTES,
                STACK_USABLE_BYTES,
                stack_end,
                STACK_GUARD_SIZE_BYTES - hw_frame,
                hw_frame,
            ),
            StackOverflowOutcome::TrappedInMappedGuard {
                fault_sp: sram_base + hw_frame,
                post_hw_stack_sp: sram_base,
            },
        );
        assert_eq!(
            evaluate_stack_overflow_guard(
                sram_base,
                STACK_GUARD_SIZE_BYTES,
                STACK_USABLE_BYTES,
                stack_end,
                STACK_GUARD_SIZE_BYTES - hw_frame + 1,
                hw_frame,
            ),
            StackOverflowOutcome::UnmappedUnderflowLockup,
        );
        for bad_sp in [stack_end - 1, stack_start + 1] {
            assert_eq!(
                evaluate_stack_overflow_guard(
                    sram_base,
                    STACK_GUARD_SIZE_BYTES,
                    STACK_USABLE_BYTES,
                    bad_sp,
                    16,
                    hw_frame,
                ),
                StackOverflowOutcome::UnmappedUnderflowLockup,
            );
        }
        assert_eq!(
            evaluate_stack_overflow_guard(u32::MAX, 32_768, 65_536, u32::MAX, 16, hw_frame),
            StackOverflowOutcome::UnmappedUnderflowLockup,
        );
    }

    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: Safe-pins-first `panic` / `HardFault` reset handlers, control-loop-only `IWDG1` supervision, and `RCC.RSR` reset-reason reporting
    #[test]
    fn panic_rtt_nonblocking_policy_never_spins_on_full_blocking_flagged_ring_before_watchdog() {
        let sim_defmt_rtt_write_all = |disable_blocking: bool,
                                       flags: u32,
                                       buf_size: usize,
                                       free_bytes: usize,
                                       msg_bytes: usize|
         -> RttPanicWriteOutcome {
            let mut rem = msg_bytes;
            let mut passes = 0_usize;
            let host_connected = (flags & 0b11) == RTT_MODE_BLOCK_IF_FULL;
            let use_nonblocking = disable_blocking || !host_connected;
            let mut avail = if buf_size == 0 {
                0
            } else {
                free_bytes.min(buf_size - 1)
            };
            while rem > 0 {
                let consumed = if use_nonblocking {
                    rem.min(buf_size)
                } else if avail == 0 {
                    0
                } else {
                    let n = rem.min(avail);
                    avail -= n;
                    n
                };
                if consumed == 0 {
                    return RttPanicWriteOutcome::SpinsWaitingForHost;
                }
                rem -= consumed;
                passes += 1;
            }
            RttPanicWriteOutcome::BoundedProgress {
                write_passes: passes,
            }
        };

        let buf_size = 64_usize;
        for flags in [RTT_MODE_BLOCK_IF_FULL, 0b100 | RTT_MODE_BLOCK_IF_FULL] {
            for free_bytes in [0_usize, 12, 47] {
                assert_eq!(
                    evaluate_rtt_panic_write(false, flags, buf_size, free_bytes, 48),
                    RttPanicWriteOutcome::SpinsWaitingForHost,
                );
                assert_eq!(
                    evaluate_rtt_panic_write(true, flags, buf_size, free_bytes, 48),
                    RttPanicWriteOutcome::BoundedProgress { write_passes: 1 },
                );
                for disable in [false, true] {
                    assert_eq!(
                        evaluate_rtt_panic_write(disable, flags, buf_size, free_bytes, 48),
                        sim_defmt_rtt_write_all(disable, flags, buf_size, free_bytes, 48),
                    );
                }
            }
        }

        for (msg_bytes, expected_passes) in [
            (0_usize, 0_usize),
            (1, 1),
            (64, 1),
            (65, 2),
            (128, 2),
            (129, 3),
        ] {
            let expected = RttPanicWriteOutcome::BoundedProgress {
                write_passes: expected_passes,
            };
            assert_eq!(
                evaluate_rtt_panic_write(true, RTT_MODE_BLOCK_IF_FULL, buf_size, 0, msg_bytes),
                expected,
            );
            assert_eq!(
                sim_defmt_rtt_write_all(true, RTT_MODE_BLOCK_IF_FULL, buf_size, 0, msg_bytes),
                expected,
            );
        }

        assert_eq!(
            evaluate_rtt_panic_write(false, RTT_MODE_BLOCK_IF_FULL, 0, 0, 0),
            RttPanicWriteOutcome::BoundedProgress { write_passes: 0 },
        );
        assert_eq!(
            evaluate_rtt_panic_write(true, 0, 0, 0, 1),
            RttPanicWriteOutcome::SpinsWaitingForHost,
        );
        assert_eq!(
            evaluate_rtt_panic_write(false, RTT_MODE_BLOCK_IF_FULL, buf_size, 64, 63),
            RttPanicWriteOutcome::BoundedProgress { write_passes: 1 },
        );
        assert_eq!(
            evaluate_rtt_panic_write(false, RTT_MODE_BLOCK_IF_FULL, buf_size, 64, 64),
            RttPanicWriteOutcome::SpinsWaitingForHost,
        );
        assert_eq!(
            evaluate_rtt_panic_write(false, RTT_MODE_BLOCK_IF_FULL, buf_size, 48, 48),
            RttPanicWriteOutcome::BoundedProgress { write_passes: 1 },
        );
        for nonblocking_flag in [0_u32, 1, 3] {
            assert_eq!(
                evaluate_rtt_panic_write(false, nonblocking_flag, buf_size, 0, 48),
                RttPanicWriteOutcome::BoundedProgress { write_passes: 1 },
            );
        }
    }
}
