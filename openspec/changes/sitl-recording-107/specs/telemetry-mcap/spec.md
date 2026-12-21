## ADDED Requirements

### Requirement: Self-describing `/sim/truth_pose` ground-truth channel and multi-vehicle SITL recorder/live fan-in
`bbnav::mcap_log` SHALL define `SimTruthPoseRecord` (`bbnav.SimTruthPoseRecord`, `/sim/truth_pose`) with `sysid`, `domain`, `mcu_us`, `armed`, `active_authority`, `VehicleState`, and `Wgs84Pose` as `json` + embedded `jsonschema` (`null` for non-finite floats). SITL SHALL emit `50 Hz` truth samples (`publish_time` on shared SITL clock, monotonic `log_time`) through a bounded drop-oldest fan-in reporting lag on `/sysid/<n>/bbnav/recorder_drops`, keeping `bbnav trunk` channels unchanged.

#### Scenario: Stalled SITL consumer drops oldest without delaying simulation and accounts exact per-vehicle loss
- **WHEN** a multi-vehicle SITL tap publishes trunk events and `50 Hz` `/sim/truth_pose` samples (including a non-finite float fixture) into a bounded fan-in whose `.mcap` or Foxglove consumer is stalled
- **THEN** producers never block, non-finite floats serialize as `null` matching the embedded `jsonschema`, and once drained the recorded message count plus `/sysid/<n>/bbnav/recorder_drops` drop count equals the exact per-vehicle produced count
