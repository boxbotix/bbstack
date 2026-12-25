## ADDED Requirements

### Requirement: Self-describing `/joint/telemetry` `.mcap` and read-only Foxglove channel
`bbnav::mcap_log` SHALL reuse its shared channel registry to add `/joint/telemetry` (`bbnav.JointTelemetryRecord`, 7th trunk channel) as `json` + embedded `jsonschema` across `McapRecorder` and read-only `FoxgloveLive`, sharing `/bbnav/recorder_drops` and recording `uptime_us`, `clock_domain`, `active_mask`, `pos_rad`, `vel_rad_s`, `trq_nm` (non-finite as `null`), `vbus_mv`, `servo_vbus_mv`, `temp_c`, `fault`, `supervisor_phase`, and `latency_timer_ms`, keeping prior schemas intact.

#### Scenario: Independent MCAP reader and read-only Foxglove client validate `/joint/telemetry` alongside `/trunk/health` `ARK 12S PAB` board power
- **WHEN** a `U2D2`-enabled trunk run records and streams `/trunk/health` (`ARK 12S PAB` `INA238` board power) and `/joint/telemetry` (`XL430` per-servo `mV`/`°C`, faults, crouch phase, and a non-finite float fixture) via `--mcap-out` and `--foxglove-listen 127.0.0.1:0`
- **THEN** an independent MCAP reader and a Foxglove WebSocket client validate every `/joint/telemetry` and `/trunk/health` record against its embedded `jsonschema` and serialize non-finite floats as `null`
- **AND** all six prior trunk channel names and schemas stay unchanged while Foxglove advertises zero client-publish, parameter, or service capabilities
