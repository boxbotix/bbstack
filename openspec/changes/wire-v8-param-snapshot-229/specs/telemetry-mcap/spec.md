## ADDED Requirements

### Requirement: Wire v8 arm_blockers and /mcu/param_snapshot observability in .mcap and Foxglove
`bbnav::mcap_log` SHALL add additive `arm_blockers: u16` on `/mcu/telemetry` and `mcu_arm_blockers: Option<u16>` + `rx_param_snapshot_frames: u64` on `/trunk/health`, plus a dedicated 8th trunk channel `/mcu/param_snapshot` (`bbnav.ParamSnapshotRecord`, `json` + embedded `jsonschema`, `log_time = publish_time = rx_companion_us`) across `McapRecorder` and read-only `FoxgloveLive` via `TrunkTapEvent::ParamSnapshot`, keeping all seven prior channel names and fields intact.

#### Scenario: Independent MCAP reader and read-only Foxglove client validate Wire v8 arm_blockers and /mcu/param_snapshot
- **WHEN** a simulated Wire v8 trunk run emitting `Hello`, `ParamSnapshot` (`Loaded` and non-`Loaded`), and `McuTelemetry` with non-zero and zero `arm_blockers` records to `--mcap-out` and streams on `--foxglove-listen 127.0.0.1:0`
- **THEN** an independent MCAP reader and a connected Foxglove WebSocket client validate every `/mcu/telemetry`, `/trunk/health`, and `/mcu/param_snapshot` record against embedded `jsonschema` (serializing absent values and non-finite floats as `null`)
- **AND** all seven prior trunk channel names and existing fields stay unchanged, message plus drop accounting stays exact, and Foxglove advertises zero client-publish, parameter, or service capabilities
