## ADDED Requirements

### Requirement: Wire v8 calibrated board power telemetry in `McuTelemetry`, `bbnav::trunk`, and `bbsim`
Under Wire v8 (`WIRE_PROTOCOL_VERSION = 8`), `bbwire::McuTelemetry` SHALL carry `power: PowerTelemetry` (`Unavailable` or `Sample { voltage_mv: u32, current_ma: Option<i32> }`) within `256` bytes and reject Wire v7 with `UnsupportedVersion(7)`. `bbnav::trunk::TrunkHealthSnapshot` SHALL expose `mcu_power_available`, `mcu_battery_voltage_mv`, and `mcu_battery_current_ma`, and `bbsim::VirtualReflexNode` SHALL emit deterministic simulated `PowerTelemetry`.

#### Scenario: Wire v8 golden parity, Wire v7 rejection, trunk health propagation, and deterministic SITL power telemetry
- **WHEN** `McuTelemetry` frames carrying `PowerTelemetry::Unavailable`, `VBAT`-only `Sample { voltage_mv: 11_100, current_ma: None }`, and high-voltage/signed-current `Sample { voltage_mv: 50_400, current_ma: Some(-12_500) }` (and `Some(105_000)`) are encoded, checked against the independent bitwise `CRC-32C` + COBS oracle, and fed alongside a Wire v7 frame through `bbnav::trunk` and `bbsim::VirtualReflexNode`
- **THEN** every worst-case Wire v8 `McuTelemetry` frame encodes in `<= 256` bytes without interior `0x00` bytes and matches the independent wire oracle byte-for-byte, while the Wire v7 frame fails pre-deserialize with `DecodeError::UnsupportedVersion(7)`
- **AND** `bbnav::trunk::TrunkHealthSnapshot` and `bbnav trunk` CLI output report exact `mcu_power_available`, `mcu_battery_voltage_mv`, and `mcu_battery_current_ma` across `Unavailable`, `VBAT`-only, and full `V+I` frames, and `bbsim::VirtualReflexNode` emits deterministic domain-nominal readings and honors explicit `set_power_telemetry(...)` overrides
