## ADDED Requirements

### Requirement: Self-describing `/sim/truth_pose` ground-truth channel and multi-vehicle SITL per-sink recording
`bbnav::mcap_log` SHALL define `SimTruthPoseRecord` (`bbnav.SimTruthPoseRecord`, `/sim/truth_pose`) carrying `sysid`, `domain`, `mcu_us`, `armed`, `active_authority`, `VehicleState`, and `Wgs84Pose` as `json` + embedded `jsonschema` (`null` for non-finite floats). SITL SHALL reuse each vehicle's trunk tap and a per-vehicle bounded `50 Hz` truth broadcast drained independently per sink, reporting lag per `(sysid, sink)` on `/sysid/<n>/bbnav/recorder_drops` while keeping `bbnav trunk` unchanged.

#### Scenario: Independent sink stalls attribute unequal per-vehicle losses without affecting the healthy sink
- **WHEN** interleaved multi-vehicle trunk and `50 Hz` `/sim/truth_pose` broadcasts (including a non-finite float fixture) feed both `.mcap` and Foxglove sinks, and one sink is stalled while vehicles publish at unequal rates so the other sink keeps up (tested with each sink stalled separately)
- **THEN** producers never block, non-finite floats serialize as `null` matching the embedded `jsonschema`, and after draining each `(sysid, sink)` satisfies produced events during subscription equal data events written or forwarded (excluding generated drop reports) plus the sum of that sink's loss increments
- **AND** the stalled sink records the exact per-vehicle unequal loss increments on `/sysid/<n>/bbnav/recorder_drops` while the unaffected sink independently retains zero loss and all data events for every vehicle
