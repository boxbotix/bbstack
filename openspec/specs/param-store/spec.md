# param-store Specification

## Purpose
Defines the pure `#![no_std]`, `32`-byte-aligned (`64`-byte record) `CRC-32C` (`CRC_32_ISCSI`) dual-sector A/B NOR-flash parameter store (`bbcore::param`) for wear-safe, tear-resistant `STM32H7` calibration and configuration persistence.
## Requirements
### Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
The `bbcore::param` module SHALL compile under `#![no_std]`, `#![forbid(unsafe_code)]`, and zero heap allocation, storing versioned parameter blocks over any `embedded_storage::nor_flash::NorFlash` (`WRITE_SIZE <= 32`) using `32`-byte-multiple (`64`-byte) fixed-size records protected by magic bytes, schema version, monotonic `u32` generation counter, and Castagnoli `CRC-32C` (`crc::CRC_32_ISCSI`) across two alternating erase sectors (`Sector A` and `Sector B`), including the provisioning-only `RcPolicy` (`0x00` = `Required` default, `0x01` = `Optional`, failing closed on `2..=255` and non-zero reserved tail bytes `42..48`) at payload byte `41` with binary backward compatibility for existing `BBPM` v1 records and zero write path over the companion trunk.

#### Scenario: Multi-generation append, A/B sector compaction, provisioning RcPolicy round-trip, and zero-write clean boot load
- **WHEN** `ParamStore` formats blank (`0xFF`) simulated NOR flash, appends parameter updates across `RcPolicy::{Required, Optional}` and sector capacity until compacting into the alternate sector, decodes legacy zero-padded `BBPM` v1 records, and rejects out-of-range `RcPolicy` (`2..=255`) or non-zero reserved tail bytes (`42..48`)
- **THEN** every write is `32`-byte aligned and targets only erased (`0xFF`) flashwords without rewriting previously programmed slots, legacy `0x00` byte `41` decodes as `RcPolicy::Required`, `RcPolicy::Optional` round-trips losslessly, out-of-range or non-zero reserved bytes fail closed with `InvalidPayload`, `load_or_init` recovers the highest-generation valid `ParamBlock` with **zero** Flash erases or writes when already valid, and identical `save_if_changed` calls skip redundant writes

#### Scenario: Single-bit `CRC-32C` corruption and mid-write power loss fall back to last valid generation
- **WHEN** any header, payload, or `CRC-32C` bit in the newest slot is flipped, or a simulated mid-write power cut leaves a partially programmed trailing slot
- **THEN** `ParamStore` rejects the corrupted/torn slot via `CRC-32C` / header validation and deterministically loads the preceding valid generation (or returns `CorruptNoFallback` / initializes defaults only when no valid record exists in either sector)

### Requirement: Versioned `256`-byte `BBPM` `v2` migration and newer-schema preservation
`bbcore::param` SHALL write `256`-byte (`32`-byte-aligned, `240`-byte payload) `BBPM` `v2` records carrying IMU calibration, board/RC policy, and per-domain controller gains, losslessly up-migrating existing `64`-byte `BBPM` `v1` records on read with zero boot Flash writes, and refusing to overwrite or format storage when a `CRC-32C`-valid record with `version > PARAM_SCHEMA_VERSION` is present.

#### Scenario: `v1` calibration upgrades losslessly to `v2` while `version > 2` records stay intact
- **WHEN** `ParamStore` loads a sector containing `64`-byte `BBPM` `v1` records (followed by `v2` saves and A/B compaction), or encounters a `CRC-32C`-valid record stamped with `version = 3`
- **THEN** `v1` calibration, domain, PWM rate, `RcReceiverMode`, and `RcPolicy` load verbatim alongside default `DomainGains` with zero boot writes, subsequent saves append `256`-byte `v2` records, and a `version = 3` store returns `UnsupportedNewerVersion` and refuses `save` or `format_with_defaults` while holding `BootParamState` at `all_zero_safe()`

### Requirement: Bench SWD recovery procedure for corrupt Bank 2 parameter storage
`docs/hardware/bench-wiring.md` (linked once from `docs/BOOTSTRAP.md`) SHALL document destructive SWD erase and reflash recovery for `CorruptUnrecovered` (distinguishing Bank 2 `0x081C_0000..0x0820_0000` from full-chip erase scope, warning of firmware and calibration loss first, and verifying `Loaded`, intended domain, and restored settings), preserve `UnsupportedNewerVersion`, and diagnose `FlashReadFailed` separately.

#### Scenario: Bench documentation covers CorruptUnrecovered SWD recovery while preserving UnsupportedNewerVersion and diagnosing FlashReadFailed separately
- **WHEN** an operator consults `docs/hardware/bench-wiring.md` after observing `CorruptUnrecovered`, `UnsupportedNewerVersion`, or `FlashReadFailed` in telemetry or `defmt`
- **THEN** the guide distinguishes Bank 2 (`0x081C_0000..0x0820_0000`) from the full-chip scope of `probe-rs erase --chip STM32H743IIKx`, warns of firmware and calibration loss before the command, and requires reflashing, verifying `Loaded` and intended domain, and restoring required settings before use
- **AND** it preserves `UnsupportedNewerVersion` (upgrade instead of erase) and diagnoses `FlashReadFailed` separately without assuming permanent ECC damage or that erasing fixes it
