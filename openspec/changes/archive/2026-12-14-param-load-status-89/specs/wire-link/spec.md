## ADDED Requirements

### Requirement: Boot parameter load status and explicit unknown vehicle domain in McuTelemetry (Wire v4)
`bbwire` SHALL bump `WIRE_PROTOCOL_VERSION` to `4`, carry `param_status: ParamLoadStatus` (`Loaded`, `UnsupportedNewerVersion`, `CorruptUnrecovered`, `FlashReadFailed`) in `McuTelemetry`, and type `McuTelemetry.domain` as `Option<VehicleDomain>` (`Some(domain)` when `Loaded`, `None` on failure) within `MAX_WIRE_FRAME_LEN` (`256` bytes).

#### Scenario: Round-trip distinguishes every param load failure state from Loaded and reports unknown domain
- **WHEN** `McuTelemetry` frames for `ParamLoadStatus::Loaded` (with `Some(VehicleDomain::{Quadcopter, Rover, SurfaceBoat})`) and each failure state (`UnsupportedNewerVersion`, `CorruptUnrecovered`, `FlashReadFailed` with `domain: None`) are COBS+CRC32 encoded into `MAX_WIRE_FRAME_LEN` buffers and decoded, and a Wire v3 frame is fed to the Wire v4 decoder
- **THEN** every frame fits within `256` bytes with no interior `0x00`, decodes losslessly preserving the exact `ParamLoadStatus` variant and `Option<VehicleDomain>`, and the Wire v3 frame fails pre-deserialize with `DecodeError::UnsupportedVersion(3)`
