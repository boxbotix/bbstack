## ADDED Requirements

### Requirement: Opt-in `bbnav trunk --dxl-serial` CLI validation, exclusivity, and companion-clock `JointTelemetry` observation
`bbnav::trunk` SHALL accept opt-in `--dxl-serial <path>` (default `None`), reject empty paths or combinations with `--bench-hold` or `--mavlink-udp`, allow combinations with `--policy-onnx`/`--policy-config`, `--bblink-ipc`, `--mcap-out`, and `--foxglove-listen` (or standalone torque-off soak), fail before `.mcap` creation on invalid config or unconfirmed `latency_timer = 1 ms`, and expose `JointClockDomain::{Mcu, Companion}` in `TrunkStateObservation` without changing Wire v7.

#### Scenario: Invalid or conflicting `--dxl-serial` flags fail before serial open or `.mcap` creation and local `Companion` `JointTelemetry` publishes cleanly
- **WHEN** `parse_trunk_args`, `TrunkConfig::validate`, and `run_trunk_session` run with default flags, empty `--dxl-serial`, `--dxl-serial` with `--bench-hold` or `--mavlink-udp`, or a failing `--dxl-serial` alongside `--mcap-out`
- **AND** local `Companion` `JointTelemetry` is injected alongside `McuFrame::JointTelemetry`
- **THEN** default startup stays passive (`tx_cmds == 0`), invalid or conflicting `--dxl-serial` flags and failed FTDI checks exit non-zero without creating or truncating `.mcap` files
- **AND** `observe_state()` preserves exact `JointClockDomain` attribution without changing Wire v7 framing
