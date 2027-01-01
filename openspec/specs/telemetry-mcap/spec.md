# telemetry-mcap Specification

## Purpose
Defines `bbnav`'s opt-in companion flight recorder and live view: a never-awaiting trunk telemetry tap with counted drop-oldest loss, a self-describing `.mcap` file (JSON messages with embedded JSON Schema, stated `log_time` / `publish_time` clocks, and `clock` and `vehicle` metadata), and a read-only Foxglove WebSocket server fed from the same tap.

## Requirements

### Requirement: Self-describing `.mcap` flight recorder channels
`bbnav` SHALL, when started with `--mcap-out <path>`, write an `.mcap` file whose channels `/mcu/telemetry` (`McuTelemetry`), `/companion/command` (each `CompanionCommand` sent on the trunk), `/trunk/health` (`TrunkHealthSnapshot` including `ClockSync` offset and RTT) and `/bbnav/recorder_drops` each use message encoding `json` with a `jsonschema` `Schema` record embedded in the file, so that every message decodes from the file alone without `bbwire` type definitions.

#### Scenario: Independent reader decodes every channel from embedded schemas
- **WHEN** a simulated trunk run over `Quadcopter`, `Rover` and `SurfaceBoat` domains, including a trunk blackout, is recorded to a temporary `.mcap` file and read back with an independent MCAP reader
- **THEN** every channel has a `jsonschema` schema, every message validates against its channel's embedded schema, per-channel message counts plus recorded drop counts equal the counts the simulated peer produced, and `log_time` is non-decreasing within each channel

### Requirement: Non-blocking trunk telemetry tap with counted drop-oldest loss
`bbnav::trunk` SHALL publish recorded telemetry, health and sent commands to an optional bounded tap using a send that never awaits a consumer; a consumer that falls behind SHALL lose the oldest unread items and the recorder SHALL write the exact number lost. With no tap attached the trunk SHALL behave as it does without this capability.

#### Scenario: Stalled recorder or slow Foxglove client never delays trunk ticks
- **WHEN** the MCAP writer is stalled or a Foxglove WebSocket client stops reading while the trunk runs at its configured `Ping` and `CompanionCommand` intervals
- **THEN** every `Ping` and `CompanionCommand` is still written within its interval, the vehicle receives the same commands as with recording off, and the recorder's drop count equals the items the stalled consumer did not receive

### Requirement: Recorder clock semantics and vehicle identity metadata
Each message SHALL carry `log_time` = companion monotonic time at receipt or, for `/companion/command`, local write completion (ns since trunk start) and `publish_time` = MCU time mapped by `ClockSync` offset (encode-time for commands) when locked and fitting unsigned ns, else `log_time` (raw MCU timestamp and offset kept). The file SHALL hold `clock` (UNIX + monotonic start) and `vehicle` (`--sysid`, default `1`; first valid domain & non-null build id delivered; schema hash; `bbnav` version).

#### Scenario: Recording carries clock anchor and vehicle identity
- **WHEN** a recording made with `--sysid 7` after `ClockSync` locks is read back
- **THEN** the `vehicle` metadata names system id `7`, the first valid telemetry domain delivered to the recorder, and the first non-null MCU build id delivered to the recorder, the `clock` metadata holds a wall-clock and monotonic pair, and each `/mcu/telemetry` message's `publish_time` equals its `uptime_us` shifted by the recorded `ClockSync` offset

#### Scenario: Multi-boot recording preserves first-seen MCU identity in vehicle metadata
- **WHEN** a single recording spans an MCU reboot or build change emitting two distinct identified `Hello` frames and distinguishable valid telemetry domains (including unidentified health snapshots before the first `Hello`)
- **THEN** `vehicle` metadata independently records the first valid telemetry domain and the first non-null MCU build id delivered to the recorder, while per-event `/mcu/telemetry` and `/trunk/health` retain each delivered event's live domain and build id
- **AND** when the tap delivers identified health snapshots for both boots, `/trunk/health` preserves both build ids in order and `vehicle` metadata keeps the first boot's build id; when both `Hello` frames arrive before any health publication, `vehicle` metadata records the first non-null build id actually delivered on `/trunk/health`

#### Scenario: Delayed command write records write completion in log_time while keeping producer timestamp
- **WHEN** a locked trunk sends a valid pre-lock startup `CompanionCommand` (whose backdated producer timestamp maps below zero) and a subsequent representable `CompanionCommand` through a delayed writer inside the bounded write timeout, while a later command write exceeds the timeout
- **THEN** each accepted `/companion/command` message's `log_time` falls within the independently observed local write-completion window rather than the pre-write encode instant, its `producer_mcu_us` matches the peer-decoded wire command, and its `clock_offset_us` keeps the encode-time offset
- **AND** `publish_time` equals `producer_mcu_us` mapped by that encode-time offset when representable in unsigned nanoseconds or falls back to `log_time` when it falls outside unsigned nanoseconds, while the timed-out write is excluded from `/companion/command`

### Requirement: Read-only Foxglove WebSocket live telemetry server
`bbnav` SHALL, when started with `--foxglove-listen <addr>` (no default listener; documented address `127.0.0.1:8765`), serve the recorder's channels and schemas over the Foxglove WebSocket protocol without advertising client publishing, parameters or services, so a connected client cannot send commands to the vehicle.

#### Scenario: Live client receives telemetry and cannot publish
- **WHEN** a Foxglove WebSocket client connects to `--foxglove-listen 127.0.0.1:0` during a simulated trunk run
- **THEN** it receives the advertised channels with their `jsonschema` schemas and live `/mcu/telemetry` messages, the server advertises no client-publish, parameter or service capability, and the trunk sends no command that originated from the client

### Requirement: Self-describing `/policy/observation` and `/policy/action` `.mcap` and Foxglove channels
`bbnav::mcap_log` SHALL add `/policy/observation` (`bbnav.PolicyObservationRecord`) and `/policy/action` (`bbnav.PolicyActionRecord`) as `json` + embedded `jsonschema` channels across `McapRecorder` and read-only `FoxgloveLive`, sharing `/bbnav/recorder_drops` accounting. Fail-closed non-finite floats SHALL serialize as `null` (`Option<f32>`) with the rejection reason, using companion monotonic `log_time` and `publish_time = log_time`.

#### Scenario: Policy observations, actions, and fail-closed ticks record to `.mcap` and stream on Foxglove
- **WHEN** a policy-enabled trunk run executes healthy and fail-closed (including non-finite input/output) ticks with `--mcap-out` and `--foxglove-listen 127.0.0.1:0`
- **THEN** an independent MCAP reader and a connected Foxglove WebSocket client both receive `/policy/observation` and `/policy/action` schemas and messages validating against their embedded `jsonschema`, fail-closed ticks serialize non-finite values as `null` with their rejection reason, existing four channels remain unchanged, and Foxglove advertises no client-publish, parameter, or service capabilities

### Requirement: Self-describing `/sim/truth_pose` ground-truth channel and multi-vehicle SITL per-sink recording
`bbnav::mcap_log` SHALL define `SimTruthPoseRecord` (`bbnav.SimTruthPoseRecord`, `/sim/truth_pose`) carrying `sysid`, `domain`, `mcu_us`, `armed`, `active_authority`, `VehicleState`, and `Wgs84Pose` as `json` + embedded `jsonschema` (`null` for non-finite floats). SITL SHALL reuse each vehicle's trunk tap and a per-vehicle bounded `50 Hz` truth broadcast drained independently per sink, reporting lag per `(sysid, sink)` on `/sysid/<n>/bbnav/recorder_drops` while keeping `bbnav trunk` unchanged.

#### Scenario: Independent sink stalls attribute unequal per-vehicle losses without affecting the healthy sink
- **WHEN** interleaved multi-vehicle trunk and `50 Hz` `/sim/truth_pose` broadcasts (including a non-finite float fixture) feed both `.mcap` and Foxglove sinks, and one sink is stalled while vehicles publish at unequal rates so the other sink keeps up (tested with each sink stalled separately)
- **THEN** producers never block, non-finite floats serialize as `null` matching the embedded `jsonschema`, and after draining each `(sysid, sink)` satisfies produced events during subscription equal data events written or forwarded (excluding generated drop reports) plus the sum of that sink's loss increments
- **AND** the stalled sink records the exact per-vehicle unequal loss increments on `/sysid/<n>/bbnav/recorder_drops` while the unaffected sink independently retains zero loss and all data events for every vehicle

### Requirement: Derived board power telemetry fields on `/trunk/health` `.mcap` and Foxglove channels
`bbnav::mcap_log` SHALL derive `power_available: bool`, `battery_voltage_mv: Option<u32>`, and `battery_current_ma: Option<i32>` directly from `TrunkHealthSnapshot.power` on `/trunk/health` (`TrunkHealthRecord`) with embedded `jsonschema` across both `McapRecorder` and read-only `FoxgloveLive`, leaving `/mcu/telemetry` unchanged at Wire v7.

#### Scenario: Independent MCAP reader and read-only Foxglove client validate derived `Unavailable`, voltage-only, and full `/trunk/health` power fields
- **WHEN** a simulated trunk run records and streams `/trunk/health` snapshots carrying `PowerTelemetry::Unavailable`, `Sample { voltage_mv, current_ma: None }`, and `Sample { voltage_mv, current_ma: Some(i32) }` via `--mcap-out` and `--foxglove-listen 127.0.0.1:0`
- **THEN** every `/trunk/health` record validates against its embedded `jsonschema` in both the `.mcap` file and the live Foxglove WebSocket stream, keeping `power_available == battery_voltage_mv.is_some()` and serializing absent voltage/current as `null` while preserving exact `mV`/`mA` integers and advertising zero Foxglove client-publish, parameter, or service capabilities

### Requirement: Self-describing `/joint/telemetry` `.mcap` and read-only Foxglove channel
`bbnav::mcap_log` SHALL reuse its shared channel registry to add `/joint/telemetry` (`bbnav.JointTelemetryRecord`, 7th trunk channel) as `json` + embedded `jsonschema` across `McapRecorder` and read-only `FoxgloveLive`, sharing `/bbnav/recorder_drops` and recording `uptime_us`, `clock_domain`, `active_mask`, `pos_rad`, `vel_rad_s`, `trq_nm` (non-finite as `null`), `vbus_mv`, `servo_vbus_mv`, `temp_c`, `fault`, `supervisor_phase`, and `latency_timer_ms`, keeping prior schemas intact.

#### Scenario: Independent MCAP reader and read-only Foxglove client validate `/joint/telemetry` alongside `/trunk/health` `ARK 12S PAB` board power
- **WHEN** a `U2D2`-enabled trunk run records and streams `/trunk/health` (`ARK 12S PAB` `INA238` board power) and `/joint/telemetry` (`XL430` per-servo `mV`/`°C`, faults, crouch phase, and a non-finite float fixture) via `--mcap-out` and `--foxglove-listen 127.0.0.1:0`
- **THEN** an independent MCAP reader and a Foxglove WebSocket client validate every `/joint/telemetry` and `/trunk/health` record against its embedded `jsonschema` and serialize non-finite floats as `null`
- **AND** all six prior trunk channel names and schemas stay unchanged while Foxglove advertises zero client-publish, parameter, or service capabilities

### Requirement: Wire v8 arm_blockers and /mcu/param_snapshot observability in .mcap and Foxglove
`bbnav::mcap_log` SHALL record additive `arm_blockers: u16` on `/mcu/telemetry` (`McuTelemetryRecord`) and add a dedicated 8th trunk channel `/mcu/param_snapshot` (`bbnav.ParamSnapshotRecord`, `json` + embedded `jsonschema`, `log_time = publish_time = rx_companion_us`) through the shared `McapRecorder` and read-only `FoxgloveLive` path via `TrunkTapEvent::ParamSnapshot`, keeping `/trunk/health` and all other six prior channel names, fields, and drop accounting unchanged.

#### Scenario: Independent MCAP reader and read-only Foxglove client validate Wire v8 arm_blockers and /mcu/param_snapshot
- **WHEN** a simulated Wire v8 trunk run emitting `Hello`, `ParamSnapshot` (`Loaded` and non-`Loaded`), and `McuTelemetry` with non-zero and zero `arm_blockers` records to `--mcap-out` and streams on `--foxglove-listen 127.0.0.1:0`
- **THEN** an independent MCAP reader and a connected Foxglove WebSocket client validate every `/mcu/telemetry` and `/mcu/param_snapshot` record against embedded `jsonschema` (serializing absent values and non-finite floats as `null`)
- **AND** `/trunk/health` and all six other prior channel names and schemas stay unchanged, message plus drop accounting stays exact, and Foxglove advertises zero client-publish, parameter, or service capabilities
