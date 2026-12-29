## ADDED Requirements

### Requirement: Multi-domain 2D waypoint mission execution over `bbnav sitl` UDP
`bbnav sitl` (`EdgeVehicle::tick` polling `MavlinkEdgeAdapter` before staging onto `CompanionTrunkHandle`) SHALL execute uploaded `0xB1` integer waypoint missions end-to-end over loopback UDP for both `Rover` and `SurfaceBoat` simulated vehicles while keeping `Quadcopter` mission execution denied and preserving `P1` synthetic RC override and `P4` `200 ms` trunk failsafe laws.

#### Scenario: Live UDP Rover boustrophedon hairpin sweep, SurfaceBoat cross-current sweep, GCS-silence completion, and takeover pause-to-hold without auto-resume
- **WHEN** a loopback UDP GCS uploads, downloads, clears, and runs multi-leg `0xB1` missions on `bbnav sitl` `Rover` (boustrophedon `180°` hairpin sweep) and `SurfaceBoat` (`MAV_CMD_USER_1` lateral cross-current), exercises pause/resume/`224`, stops GCS heartbeats mid-run, and injects `DirectCrsfOverride`, `#84` teleop through `> 300 ms` release, a `350 ms` trunk blackout, and disarm
- **THEN** both vehicles reach every waypoint in order (`#46 MISSION_ITEM_REACHED`), report `AutonomousVelocity` under `CompanionAutonomous` while `Running`, and enter `Completed -> HoldPosition` (including under GCS heartbeat silence)
- **AND** `DirectCrsfOverride` release, `#84` teleop release, and trunk-blackout recovery each leave the runner `Paused` at preserved `current_seq` holding position without auto-resuming, while disarm transitions to `Idle` and `Quadcopter` denies mission execution
