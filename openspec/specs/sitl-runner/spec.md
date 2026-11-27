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

