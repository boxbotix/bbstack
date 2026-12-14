## ADDED Requirements

### Requirement: Bench SWD recovery procedure for corrupt Bank 2 parameter storage
`docs/hardware/bench-wiring.md` (linked once from `docs/BOOTSTRAP.md`) SHALL document destructive SWD erase and reflash recovery for `CorruptUnrecovered` (distinguishing Bank 2 `0x081C_0000..0x0820_0000` from full-chip erase scope, warning of firmware and calibration loss first, and verifying `Loaded`, intended domain, and restored settings), preserve `UnsupportedNewerVersion`, and diagnose `FlashReadFailed` separately.

#### Scenario: Bench documentation covers CorruptUnrecovered SWD recovery while preserving UnsupportedNewerVersion and diagnosing FlashReadFailed separately
- **WHEN** an operator consults `docs/hardware/bench-wiring.md` after observing `CorruptUnrecovered`, `UnsupportedNewerVersion`, or `FlashReadFailed` in telemetry or `defmt`
- **THEN** the guide distinguishes Bank 2 (`0x081C_0000..0x0820_0000`) from the full-chip scope of `probe-rs erase --chip STM32H743IIKx`, warns of firmware and calibration loss before the command, and requires reflashing, verifying `Loaded` and intended domain, and restoring required settings before use
- **AND** it preserves `UnsupportedNewerVersion` (upgrade instead of erase) and diagnoses `FlashReadFailed` separately without assuming permanent ECC damage or that erasing fixes it
