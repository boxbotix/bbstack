## ADDED Requirements

### Requirement: Bench SWD recovery procedure for corrupt Bank 2 parameter storage
`docs/hardware/bench-wiring.md` (linked from `docs/BOOTSTRAP.md`) SHALL document how to diagnose non-`Loaded` `param_status`, recover `CorruptUnrecovered` or uncorrectable Bank 2 ECC `FlashReadFailed` (`0x081C_0000..0x0820_0000`) via `probe-rs erase --chip STM32H743IIKx` and reflash, and avoid erasing `UnsupportedNewerVersion`.

#### Scenario: Bench documentation covers diagnosing and recovering a corrupt Bank 2 store without erasing newer schemas
- **WHEN** an operator consults `docs/hardware/bench-wiring.md` after observing `CorruptUnrecovered` or `UnsupportedNewerVersion` in telemetry or `defmt`
- **THEN** the guide specifies the exact Bank 2 parameter range (`0x081C_0000..0x0820_0000`), the `probe-rs erase --chip STM32H743IIKx` + `cargo run` reflash recovery sequence for `CorruptUnrecovered` (and post-recovery re-provisioning of non-default settings), and an explicit warning not to erase `UnsupportedNewerVersion` storage
