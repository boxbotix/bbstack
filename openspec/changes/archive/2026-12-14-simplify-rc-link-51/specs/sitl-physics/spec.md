## MODIFIED Requirements

### Requirement: Firmware-faithful simulated MCU and closed companion-to-vehicle loop
`bbsim::VirtualReflexNode` SHALL be the workspace's only simulated MCU, built from `McuTrunkEndpoint`, `McuRcEndpoint` applying decoded snapshots directly to `CommandMux::update_crsf` in arrival order, `step_inputs`, and `SitlVehicle`; it SHALL keep only the newest companion command between ticks, stamp outbound frames at the harness TX time, and queue telemetry every fourth tick. A deterministic test SHALL close the loop from `bbnav::CompanionTrunkCore` to `SitlVehicle` motion and back.

#### Scenario: Companion teleop moves the simulated rover and a command blackout brakes it
- **WHEN** a `Rover` `VirtualReflexNode` with physics is armed by synthetic CRSF with override off, and `CompanionTrunkCore` locks its clock, streams `TeleopVelocity` north `1.0 m/s` for `2 s`, then stops commands while `Ping`s continue
- **THEN** decoded telemetry reports `CompanionTeleop` while commands flow, north position grows by more than `0.5 m` with east drift under `0.1 m`, authority becomes `McuFailsafe` on the first tick with command age over `200_000 us` (at most `201_000 us`), and ground speed falls below `0.05 m/s` within `3 s`
