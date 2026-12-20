## ADDED Requirements

### Requirement: Wire v6 legged domain and mode nibbles on the MAVLink edge
`bbnav::mavlink` SHALL encode and decode `0xB1` `HEARTBEAT.custom_mode` for `VehicleDomain` `0..=4` (`3 = Biped`, `4 = Quadruped`, mapping to `MAV_TYPE_GENERIC = 0`) and `CompanionMode` `0..=5` (`4 = LeggedJointTargets`, `5 = BellyFlopPerch`). `MAV_CMD_DO_SET_MODE` SHALL allow `BellyFlopPerch` only on legged domains and SHALL deny `LeggedJointTargets` everywhere and `BellyFlopPerch` on rigid domains without mutating staged mode.

#### Scenario: Legged nibbles round-trip in 0xB1 HEARTBEAT while DO_SET_MODE enforces domain/mode allowlist
- **WHEN** `encode_vehicle_heartbeat`/`decode_vehicle_heartbeat` run across all `VehicleDomain` (`0..=4`) and `CompanionMode` (`0..=5`) tuples and `MavlinkEdgeAdapter` receives `MAV_CMD_DO_SET_MODE` with `BellyFlopPerch` (`5`) and `LeggedJointTargets` (`4`) on `Quadcopter`, `Rover`, `SurfaceBoat`, `Biped`, and `Quadruped` after staging `HoldPosition`
- **THEN** every valid `(domain, mode)` tuple round-trips with `MAV_TYPE_GENERIC (0)` for `Biped`/`Quadruped` and out-of-range nibbles (`domain >= 5`, `mode >= 6`) fail with `CustomModeError`
- **AND** `MAV_CMD_DO_SET_MODE` accepts `BellyFlopPerch` only on `Biped` and `Quadruped`, while denying `BellyFlopPerch` on all three rigid domains and denying `LeggedJointTargets` on all five domains with `MAV_RESULT_DENIED` and unchanged staged mode
