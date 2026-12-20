# param-store Specification

## Purpose
Defines the pure `#![no_std]`, `32`-byte-aligned (`64`-byte record) `CRC-32C` (`CRC_32_ISCSI`) dual-sector A/B NOR-flash parameter store (`bbcore::param`) for wear-safe, tear-resistant `STM32H7` calibration and configuration persistence.
## Requirements
### Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
`bbcore::param` SHALL compile `#![no_std]` / `#![forbid(unsafe_code)]` with zero heap allocation, storing `32`-byte-aligned `CRC-32C` records across two alternating NOR-flash sectors, defaulting `ParamBlock::ark_fpv_default()` and `RcReceiverMode::default()` to fixed `GhstHalfDuplex` (`0x01`) while preserving stored `Auto` (`0x00`)..=`GhstHalfDuplexSwapped` (`0x03`) at byte `40` and provisioning-only `RcPolicy` (`0x00`/`0x01`) at byte `41` with `BBPM` v1 compatibility.

#### Scenario: Multi-generation append, A/B sector compaction, provisioning RcPolicy round-trip, and zero-write clean boot load
- **WHEN** `ParamStore` formats blank flash, appends updates across `RcReceiverMode` and `RcPolicy` until A/B compaction, decodes legacy zero-padded `BBPM` v1 records, and rejects out-of-range mode/policy or non-zero reserved tail bytes (`42..48`)
- **THEN** writes stay `32`-byte aligned on erased slots, `ark_fpv_default()` and `RcReceiverMode::default()` equal `GhstHalfDuplex` (`0x01`), legacy byte `40 == 0x00` decodes as `Auto` and byte `41 == 0x00` as `Required`, and `RcPolicy::Optional` round-trips losslessly
- **AND** invalid bytes fail closed with `InvalidPayload`, `load_or_init` recovers the highest valid generation with zero boot writes, and unchanged `save_if_changed` skips redundant writes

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

### Requirement: Provisioned trunk baud profile and legged vehicle domain IDs in `BBPM` v2 `ParamBlock`
`bbcore::param::ParamBlock` SHALL store a provisioning-only `TrunkBaudProfile` (`Standard921k6 = 0x00` -> `921_600` bps default; `HighSpeed3M = 0x01` -> `3_000_000` bps) at `BBPM` v2 payload byte `128` while keeping `PARAM_SCHEMA_VERSION = 2` and bytes `129..240` zero-checked, and SHALL accept `vehicle_domain` values `3` (`Biped`) and `4` (`Quadruped`) mapped to `ActuatorConfig::all_zero_safe()`.

#### Scenario: Legacy `BBPM` v1/v2 records default to `921_600` bps while `HighSpeed3M` and legged domains round-trip and invalid bytes fail closed
- **WHEN** `ParamStore` loads an existing `BBPM` v1 record or a `BBPM` v2 record with zeroed bytes `128..240`, saves and reloads `TrunkBaudProfile::HighSpeed3M` (`3_000_000` bps) with `vehicle_domain = 3` (`Biped`) and `4` (`Quadruped`), and decodes a `BBPM` v2 record with byte `128 == 0x02` or `vehicle_domain == 5`
- **THEN** legacy v1/v2 records load losslessly as `Standard921k6` (`921_600` bps) with zero boot writes, `HighSpeed3M` and `Biped`/`Quadruped` round-trip with `BootParamState.actuator_config == ActuatorConfig::all_zero_safe()`, and invalid baud-profile (`>= 2`) or domain (`>= 5`) bytes fail closed with `ParamRecordError::InvalidPayload`
