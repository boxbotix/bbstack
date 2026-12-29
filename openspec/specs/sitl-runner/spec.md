# sitl-runner Specification

## Purpose
Defines `bbnav sitl`: simulated vehicles (`bbsim::VirtualReflexNode` with physics) on the real companion trunk, served behind one loopback-default MAVLink v2 UDP socket with one `SitlLocal` edge adapter per vehicle, and the `MAV_CMD_USER_1` fault lab that applies trunk blackouts, synthetic CRSF arm and override switches, and drift to them.

## Requirements

### Requirement: Live loopback MAVLink UDP multi-vehicle SITL runner
`bbnav sitl` SHALL run each listed vehicle as a `bbsim::VirtualReflexNode` with physics joined to its own companion trunk over an in-memory stream, behind one MAVLink v2 UDP socket bound through the `#41` bind policy, with one `SitlLocal` `MavlinkEdgeAdapter` per vehicle at consecutive system ids. Inbound frames SHALL reach every adapter, telemetry SHALL go to the latest inbound source address, and teleop SHALL be staged with its setpoint receive time as source time.

#### Scenario: Three vehicles are discovered, driven and stopped by the deadman over loopback UDP
- **WHEN** a runner with a `Quadcopter`, a `Rover` and a `SurfaceBoat` bound at `127.0.0.1:0` is sent a GCS `HEARTBEAT`, a mode command and an arm-switch directive for each vehicle, then `#84` `LOCAL_NED` velocity setpoints for the rover that stop
- **THEN** the client receives `HEARTBEAT`s from three distinct system ids with the `0xB1` custom mode for each domain, the armed rover's ground-truth position advances along the commanded direction while setpoints flow, and the rover's MCU telemetry reports zero commanded motion no later than `304_000 us` of MCU time after the last setpoint

#### Scenario: A network bind runs telemetry only and leaves the simulation untouched
- **WHEN** the runner is started on a non-loopback address with the network override and is sent `MAV_CMD_USER_1` and `#84` frames
- **THEN** it prints the startup warning, answers every command `MAV_RESULT_DENIED`, and no simulated vehicle changes authority, arming, drift or position because of them

### Requirement: SitlLocal fault lab directives applied to the simulated vehicles
The runner SHALL apply each accepted `SitlFaultDirective` to the addressed vehicle: a positive `trunk_blackout_ms` silences its trunk both ways for that long (`0` changes nothing); `crsf_override_active` and `arm_switch_high` set the switches of its synthetic CRSF receiver (centred, idle-throttle channels every `2_000 us`); `drift_ned_m_s` sets water current on a `SurfaceBoat`, wind on a `Quadcopter`, and nothing on a `Rover`.

#### Scenario: A 350 ms blackout fails the vehicle safe and the link recovers
- **WHEN** an armed vehicle under companion authority receives `MAV_CMD_USER_1` with `param1 = 350`
- **THEN** its MCU telemetry reports `McuFailsafe` no later than `204_000 us` of MCU time after the last delivered companion command, the trunk reports healthy again after the blackout ends, and the vehicle reaches the domain outcome its launch state requires

#### Scenario: Synthetic safety-pilot override preempts companion teleop
- **WHEN** a vehicle under active `#84` teleop receives `MAV_CMD_USER_1` with `param2 = 1`, and later `param2 = 0`
- **THEN** its MCU telemetry reports `DirectCrsfOverride` no later than `6_000 us` of MCU time after the directive is applied, and companion authority returns after the override is released while setpoints stay fresh

### Requirement: Opt-in multi-vehicle `.mcap` recording and read-only Foxglove live view on `bbnav sitl`
`bbnav sitl` SHALL accept opt-in `--mcap-out <path>` and `--foxglove-listen <ip:port>` flags, off by default. `start_sitl` SHALL validate config and bind UDP and Foxglove sockets before atomic create-new `.mcap` creation (never truncating an existing file; removing a newly created file on header error). Active runs SHALL share one `.mcap` file and/or one read-only Foxglove server under `/sysid/<n>/...` on one clock with `vehicle:<sysid>` metadata, draining cleanly on exit.

#### Scenario: Multi-vehicle SITL run records all vehicles and `/sim/truth_pose` across a blackout and streams live on one Foxglove server
- **WHEN** `bbnav sitl` runs `Quadcopter`, `Rover`, and `SurfaceBoat` with `--mcap-out <path>` and `--foxglove-listen 127.0.0.1:0`, the rover moves under `#84` setpoints, and one vehicle hits a `MAV_CMD_USER_1` blackout before shutdown
- **THEN** an independent MCAP reader validates every `/sysid/<n>/...` message against its embedded `jsonschema`, finds `clock` and `vehicle:<sysid>` metadata for all three vehicles, and observes continuous `/sysid/<n>/sim/truth_pose` updates across the blackout and rover motion with non-decreasing `log_time`
- **AND** for each `(sysid, sink)`, source events produced during subscription equal data events written or forwarded (excluding drop reports) plus that sink's loss increments, while a Foxglove client receives `/sysid/<n>/...` channels and live telemetry and ground-truth frames with no client-publish, parameter, or service capabilities

#### Scenario: Occupied ports or existing `--mcap-out` paths fail without truncating or leaving partial recordings
- **WHEN** `start_sitl` is invoked with an occupied `--mavlink-udp` or `--foxglove-listen` address alongside a fresh `--mcap-out` path, or with an `--mcap-out` path that already exists
- **THEN** startup returns an error, the fresh path does not exist and succeeds on retry once the port is free, and the existing file's bytes remain unchanged

### Requirement: Multi-domain 2D waypoint mission execution over `bbnav sitl` UDP
`bbnav sitl` (`EdgeVehicle::tick` polling `MavlinkEdgeAdapter` before staging onto `CompanionTrunkHandle`) SHALL execute uploaded `0xB1` integer waypoint missions end-to-end over loopback UDP for both `Rover` and `SurfaceBoat` simulated vehicles while keeping `Quadcopter` mission execution denied and preserving `P1` synthetic RC override and `P4` `200 ms` trunk failsafe laws.

#### Scenario: Live UDP Rover boustrophedon hairpin sweep, SurfaceBoat cross-current sweep, GCS-silence completion, and takeover pause-to-hold without auto-resume
- **WHEN** a loopback UDP GCS uploads, downloads, clears, and runs multi-leg `0xB1` missions on `bbnav sitl` `Rover` (boustrophedon `180°` hairpin sweep) and `SurfaceBoat` (`MAV_CMD_USER_1` lateral cross-current), exercises pause/resume/`224`, stops GCS heartbeats mid-run, and injects `DirectCrsfOverride`, `#84` teleop through `> 300 ms` release, a `350 ms` trunk blackout, and disarm
- **THEN** both vehicles reach every waypoint in order (`#46 MISSION_ITEM_REACHED`), report `AutonomousVelocity` under `CompanionAutonomous` while `Running`, and enter `Completed -> HoldPosition` (including under GCS heartbeat silence)
- **AND** `DirectCrsfOverride` release, `#84` teleop release, and trunk-blackout recovery each leave the runner `Paused` at preserved `current_seq` holding position without auto-resuming, while disarm transitions to `Idle` and `Quadcopter` denies mission execution
