## ADDED Requirements

### Requirement: Wire v6 16-axis fixed-LE JointBus framing and high-speed trunk support
Under Wire v6 (`WIRE_PROTOCOL_VERSION = 6`), `bbwire` SHALL define `MAX_JOINTS = 16`, append `VehicleDomain::{Biped, Quadruped}`, add `CompanionMode::{LeggedJointTargets, BellyFlopPerch}` and `McuFrame::JointTelemetry` with `96 B` fixed-LE slabs + `[u8; 16]` gain scales (`<= 244 B` raw / `<= 256 B` COBS), reject non-finite/out-of-range inputs (`±32767` endpoints; `-32768 ->` negative full scale), and `bbnav::trunk` SHALL decode `JointTelemetry` using its existing CLI/builder.

#### Scenario: Worst-case 16-axis LeggedJointTargets and JointTelemetry match the independent oracle and endpoint bounds
- **WHEN** `LeggedJointTargets`, `BellyFlopPerch`, `JointTelemetry`, and all five `VehicleDomain` variants are encoded at `i16::MIN`/`i16::MAX` and max varints, and quantizers/decoders are evaluated at `0`, `±32767`, `-32768`, and non-finite or out-of-range physical values (`|pos| > 2π`, `|vel| > 60`, `|trq| > 60`, gain outside `0..=2.0`), plus a Wire v5 frame
- **THEN** the three joint slabs remain invariant at `96 B` (while metadata varints may vary total length), every raw payload is `<= 244 B` and wire frame `<= 256 B` matching the bitwise `CRC-32C` + COBS oracle byte-for-byte
- **AND** valid endpoints encode as `±32767` (`0`/`255` gains), `-32768` decodes to negative full scale (never below `-2π` or `-60.0`), non-finite and out-of-range inputs return `None`, and Wire v5 fails with `DecodeError::UnsupportedVersion(5)`

#### Scenario: Companion trunk exchanges Wire v6 JointTelemetry and LeggedJointTargets and tests existing CLI/builder at 3 Mbps
- **WHEN** `bbnav::trunk` runs over `tokio::io::duplex` against an `McuTrunkEndpoint` emitting `McuFrame::JointTelemetry` while staging `LeggedJointTargets` and `BellyFlopPerch`, and evaluates the existing `parse_trunk_args` and `build_serial_port_builder` for `/dev/ttyAMA3` and `/dev/ttyAMA2` at `3_000_000` bps
- **THEN** `CompanionTrunkCore` counts `rx_joint_telemetry_frames`, exposes the latest `JointTelemetry`, sends Wire v6 legged commands once `ClockSync` locks, and configures both named paths at `3_000_000` bps with `8N1` hardware `RTS`/`CTS` while preserving existing CLI behavior
