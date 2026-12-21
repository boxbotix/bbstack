## ADDED Requirements

### Requirement: Opt-in multi-vehicle `.mcap` recording and read-only Foxglove live view on `bbnav sitl`
`bbnav sitl` SHALL accept opt-in `--mcap-out <path>` and `--foxglove-listen <ip:port>` flags, off by default. `start_sitl` SHALL validate config and bind UDP and Foxglove sockets before atomic create-new `.mcap` creation (never truncating an existing file; removing a newly created file on header error). Active runs SHALL share one `.mcap` file and/or one read-only Foxglove server under `/sysid/<n>/...` on one clock with `vehicle:<sysid>` metadata, draining cleanly on exit.

#### Scenario: Multi-vehicle SITL run records all vehicles and `/sim/truth_pose` across a blackout and streams live on one Foxglove server
- **WHEN** `bbnav sitl` runs `Quadcopter`, `Rover`, and `SurfaceBoat` with `--mcap-out <path>` and `--foxglove-listen 127.0.0.1:0`, the rover moves under `#84` setpoints, and one vehicle hits a `MAV_CMD_USER_1` blackout before shutdown
- **THEN** an independent MCAP reader validates every `/sysid/<n>/...` message against its embedded `jsonschema`, finds `clock` and `vehicle:<sysid>` metadata for all three vehicles, and observes continuous `/sysid/<n>/sim/truth_pose` updates across the blackout and rover motion with non-decreasing `log_time`
- **AND** for each `(sysid, sink)`, source events produced during subscription equal data events written or forwarded (excluding drop reports) plus that sink's loss increments, while a Foxglove client receives `/sysid/<n>/...` channels and live telemetry and ground-truth frames with no client-publish, parameter, or service capabilities

#### Scenario: Occupied ports or existing `--mcap-out` paths fail without truncating or leaving partial recordings
- **WHEN** `start_sitl` is invoked with an occupied `--mavlink-udp` or `--foxglove-listen` address alongside a fresh `--mcap-out` path, or with an `--mcap-out` path that already exists
- **THEN** startup returns an error, the fresh path does not exist and succeeds on retry once the port is free, and the existing file's bytes remain unchanged
