## REMOVED Requirements

### Requirement: Wire v6 legged domain and mode nibbles on the MAVLink edge
**Reason**: `#164` activates `BellyFlopPerch` mode switching on legged domains (`Biped`, `Quadruped`) while preserving rigid-domain denial of both legged modes.
**Migration**: Replaced by `Wire v6 legged HEARTBEAT nibbles and legged BellyFlopPerch DO_SET_MODE on the MAVLink edge` below.

## ADDED Requirements

### Requirement: Wire v6 legged `HEARTBEAT` nibbles and legged `BellyFlopPerch` `DO_SET_MODE` on the MAVLink edge
`bbnav::mavlink` SHALL encode/decode `0xB1` `HEARTBEAT` for `VehicleDomain` `0..=4` (`MAV_TYPE_GENERIC = 0` for legged) and `CompanionMode` `0..=5`. `MAV_CMD_DO_SET_MODE (176)` SHALL keep denying both legged modes on rigid domains, SHALL accept `BellyFlopPerch` (exempt from the `NetworkSigned` `5 s` start clock bound) and `HoldPosition` on legged domains, and SHALL deny `LeggedJointTargets` and rigid velocity modes on legged domains without mutating staged mode.

#### Scenario: Legged `DO_SET_MODE` accepts `BellyFlopPerch` (stop-exempt) and `HoldPosition` while denying joint-target/velocity modes and preserving rigid rejection
- **WHEN** `MavlinkEdgeAdapter` receives `MAV_CMD_DO_SET_MODE` for all six mode nibbles across `Quadcopter`, `Rover`, `SurfaceBoat`, `Biped`, and `Quadruped` (including `BellyFlopPerch` at a `6 s` clock offset under `NetworkSigned`)
- **THEN** rigid domains deny both `LeggedJointTargets` and `BellyFlopPerch` with `MAV_RESULT_DENIED` without mutating staged mode, while `0xB1` `HEARTBEAT` round-trips all five domains and six modes
- **AND** legged domains accept `BellyFlopPerch` (including at a `6 s` clock offset under `NetworkSigned`) and `HoldPosition`, while denying `LeggedJointTargets`, `TeleopVelocity`, `AutonomousVelocity`, and `Disarmed`
