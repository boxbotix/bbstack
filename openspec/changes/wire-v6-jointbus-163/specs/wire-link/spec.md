## ADDED Requirements

### Requirement: Wire v6 16-axis fixed-LE JointBus framing and high-speed trunk support
Under Wire v6 (`WIRE_PROTOCOL_VERSION = 6`), `bbwire` SHALL define `MAX_JOINTS = 16`, append `VehicleDomain::{Biped, Quadruped}`, add `CompanionMode::{LeggedJointTargets, BellyFlopPerch}` and `McuFrame::JointTelemetry` with fixed 2-byte LE `i16` slabs (`96 B`) + `[u8; 16]` gain scales (`<= 244 B` raw / `<= 256 B` COBS), reject non-finite quantizer inputs, and `bbnav::trunk` SHALL decode `JointTelemetry` and support `/dev/ttyAMA3` or `/dev/ttyAMA2` (`RTS`/`CTS`, `3_000_000` bps).

#### Scenario: Worst-case 16-axis LeggedJointTargets and JointTelemetry match the independent bitwise CRC-32C + COBS oracle within 244 B raw / 256 B COBS
- **WHEN** `LeggedJointTargets` (`active_mask`, `pos_le`/`vel_le`/`trq_le: [u8; 32]` for `±2π rad`, `±60 rad/s`, `±60 N·m`, `kp_scale`/`kd_scale: [u8; 16]` for `0..=2.0x`), `BellyFlopPerch`, `JointTelemetry` (`uptime_us`, `active_mask`, slabs, `vbus_mv: [u16; 2]`, `temp_c: [i8; 16]`, `fault: [u8; 16]`), and all five `VehicleDomain` variants are encoded at `i16::MIN`/`i16::MAX` and max varints
- **AND** a Wire v5 frame and non-finite quantization floats are evaluated against the v6 decoder and quantizers
- **THEN** every raw payload is `<= 244 B`, every wire frame fits within `256 B` with zero interior `0x00` bytes and matches the independent bitwise `CRC-32C` + COBS oracle byte-for-byte
- **AND** non-finite quantization inputs return `None`, and Wire v5 fails pre-deserialize with `DecodeError::UnsupportedVersion(5)`

#### Scenario: Companion trunk exchanges Wire v6 JointTelemetry and LeggedJointTargets and configures `/dev/ttyAMA2` at `3_000_000` bps with `RTS`/`CTS`
- **WHEN** `bbnav::trunk` runs over `tokio::io::duplex` against an `McuTrunkEndpoint` emitting `McuFrame::JointTelemetry` while staging `CompanionMode::LeggedJointTargets` and `CompanionMode::BellyFlopPerch`, and validates `build_serial_port_builder` for `/dev/ttyAMA3` and `/dev/ttyAMA2` at `3_000_000` bps
- **THEN** `CompanionTrunkCore` counts `rx_joint_telemetry_frames`, exposes the latest `JointTelemetry` snapshot, sends Wire v6 legged commands once `ClockSync` locks, and configures `8N1` hardware `RTS`/`CTS` at `3_000_000` bps without error
