## ADDED Requirements

### Requirement: Wire v6 16-axis fixed-LE JointBus framing and high-speed trunk support
Under Wire v6 (`WIRE_PROTOCOL_VERSION = 6`), `bbwire` SHALL define `MAX_JOINTS = 16`, append `VehicleDomain::{Biped, Quadruped}`, add `CompanionMode::{LeggedJointTargets, BellyFlopPerch}` and `McuFrame::JointTelemetry` (both carrying `active_mask`, three `96 B` fixed LE slabs, and both 16-byte gain arrays; `JointTelemetry` also carrying `uptime_us`, `vbus_mv`, `temp_c`, `fault`, max `180 B` raw `<= 244 B`), reject non-finite/out-of-range inputs, and `bbnav::trunk` SHALL decode `JointTelemetry`.

#### Scenario: Worst-case 16-axis LeggedJointTargets and JointTelemetry match the independent oracle and endpoint bounds
- **WHEN** `LeggedJointTargets` (max `163 B` raw), `BellyFlopPerch`, `JointTelemetry` (max `180 B` raw, carrying distinct `kp_scale`/`kd_scale` gain bytes alongside `uptime_us`, `vbus_mv`, `temp_c`, and `fault`), and all five `VehicleDomain` variants are encoded at `i16::MIN`/`i16::MAX` and max varints, and quantizers/decoders are evaluated at `0`, `±32767`, `-32768`, non-finite/out-of-range inputs, and a Wire v5 frame
- **THEN** the three joint slabs remain invariant at `96 B` (while metadata varints may vary total length), every raw payload is `<= 244 B` and wire frame `<= 256 B` matching the independent bitwise `CRC-32C` + COBS oracle (including distinct gain bytes) byte-for-byte
- **AND** valid endpoints encode as `±32767` (`0`/`255` gains), `-32768` decodes to negative full scale (never below `-2π` or `-60.0`), non-finite and out-of-range inputs return `None`, and Wire v5 fails with `DecodeError::UnsupportedVersion(5)`

#### Scenario: Companion trunk exchanges Wire v6 JointTelemetry and LeggedJointTargets and tests existing CLI/builder at 3 Mbps
- **WHEN** `bbnav::trunk` runs over `tokio::io::duplex` against an `McuTrunkEndpoint` emitting `McuFrame::JointTelemetry` while staging `LeggedJointTargets` and `BellyFlopPerch`, and evaluates the existing `parse_trunk_args` and `build_serial_port_builder` for `/dev/ttyAMA3` and `/dev/ttyAMA2` at `3_000_000` bps
- **THEN** the latest decoded `JointTelemetry` equals the injected sample, the endpoint receives both staged modes after clock lock, and both named paths configure at `3_000_000` bps with `8N1` hardware `RTS`/`CTS` while preserving existing CLI behavior
