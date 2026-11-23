# param-store Specification

## Purpose
Defines the pure `#![no_std]`, `32`-byte-aligned (`64`-byte record) `CRC-32C` (`CRC_32_ISCSI`) dual-sector A/B NOR-flash parameter store (`bbcore::param`) for wear-safe, tear-resistant `STM32H7` calibration and configuration persistence.

## Requirements
### Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
The `bbcore::param` module SHALL compile under `#![no_std]`, `#![forbid(unsafe_code)]`, and zero heap allocation, storing versioned parameter blocks over any `embedded_storage::nor_flash::NorFlash` (`WRITE_SIZE <= 32`) using `32`-byte-multiple (`64`-byte) fixed-size records protected by magic bytes, schema version, monotonic `u32` generation counter, and Castagnoli `CRC-32C` (`crc::CRC_32_ISCSI`) across two alternating erase sectors (`Sector A` and `Sector B`).

#### Scenario: Multi-generation append, A/B sector compaction, and zero-write clean boot load
- **WHEN** `ParamStore` formats blank (`0xFF`) simulated NOR flash, appends multiple parameter updates across sector capacity until compacting into the alternate sector, and re-mounts on a subsequent boot
- **THEN** every write is `32`-byte aligned and targets only erased (`0xFF`) flashwords without rewriting previously programmed slots, `load_or_init` recovers the highest-generation valid `ParamBlock` with **zero** Flash erases or writes when already valid, and identical `save_if_changed` calls skip redundant writes

#### Scenario: Single-bit `CRC-32C` corruption and mid-write power loss fall back to last valid generation
- **WHEN** any header, payload, or `CRC-32C` bit in the newest slot is flipped, or a simulated mid-write power cut leaves a partially programmed trailing slot
- **THEN** `ParamStore` rejects the corrupted/torn slot via `CRC-32C` / header validation and deterministically loads the preceding valid generation (or returns `CorruptNoFallback` / initializes defaults only when no valid record exists in either sector)
