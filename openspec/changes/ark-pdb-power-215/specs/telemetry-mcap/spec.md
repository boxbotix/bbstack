## ADDED Requirements

### Requirement: Board power telemetry fields on `/mcu/telemetry` and `/trunk/health` `.mcap` and Foxglove channels
`bbnav::mcap_log` SHALL expose `power_available: bool`, `battery_voltage_mv: Option<u32>`, and `battery_current_ma: Option<i32>` on `/mcu/telemetry` (`McuTelemetryRecord`) and `mcu_power_available: bool`, `mcu_battery_voltage_mv: Option<u32>`, and `mcu_battery_current_ma: Option<i32>` on `/trunk/health` (`TrunkHealthRecord`) with matching embedded `jsonschema` across both `McapRecorder` and read-only `FoxgloveLive`.

#### Scenario: Independent MCAP reader and read-only Foxglove client validate `Unavailable`, `VBAT`-only, and full `V+I` power telemetry
- **WHEN** a simulated trunk run records and streams `McuTelemetry` frames transitioning across `PowerTelemetry::Unavailable`, `Sample { voltage_mv, current_ma: None }`, and `Sample { voltage_mv, current_ma: Some(i32) }` via `--mcap-out` and `--foxglove-listen 127.0.0.1:0`
- **THEN** every `/mcu/telemetry` and `/trunk/health` record validates against its embedded `jsonschema` in both the `.mcap` file and the live Foxglove WebSocket stream, serializing absent voltage/current as `null` while preserving exact `mV`/`mA` integers when present and advertising zero Foxglove client-publish, parameter, or service capabilities
