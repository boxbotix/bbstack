## ADDED Requirements

### Requirement: Derived board power telemetry fields on `/trunk/health` `.mcap` and Foxglove channels
`bbnav::mcap_log` SHALL derive `power_available: bool`, `battery_voltage_mv: Option<u32>`, and `battery_current_ma: Option<i32>` directly from `TrunkHealthSnapshot.power` on `/trunk/health` (`TrunkHealthRecord`) with embedded `jsonschema` across both `McapRecorder` and read-only `FoxgloveLive`, leaving `/mcu/telemetry` unchanged at Wire v7.

#### Scenario: Independent MCAP reader and read-only Foxglove client validate derived `Unavailable`, voltage-only, and full `/trunk/health` power fields
- **WHEN** a simulated trunk run records and streams `/trunk/health` snapshots carrying `PowerTelemetry::Unavailable`, `Sample { voltage_mv, current_ma: None }`, and `Sample { voltage_mv, current_ma: Some(i32) }` via `--mcap-out` and `--foxglove-listen 127.0.0.1:0`
- **THEN** every `/trunk/health` record validates against its embedded `jsonschema` in both the `.mcap` file and the live Foxglove WebSocket stream, keeping `power_available == battery_voltage_mv.is_some()` and serializing absent voltage/current as `null` while preserving exact `mV`/`mA` integers and advertising zero Foxglove client-publish, parameter, or service capabilities
