## ADDED Requirements

### Requirement: `aux_posture_stand` RC switch projection in `RcChannelMap` and `CrsfInput`
`bbcrsf::RcChannelMap` SHALL map a third validated base-bank switch (`aux_posture_stand`, default `Ch 7` / index `6` in `4..8`, threshold `1500` in `993..=1811`, distinct from `arm` and `override_sw`), expose `RcMuxSnapshot::aux_posture_stand(&self, map)`, and project `aux_posture_stand: bool` in `RcMuxSnapshot::to_crsf_input` onto `bbcore::CrsfInput::aux_posture_stand`, failing closed to `false` when `link_quality == 0`.

#### Scenario: `aux_posture_stand` projects from `CRSF` and `GHST` base bank and fails closed on link loss with last sample high
- **WHEN** `CRSF` (`0x16`) and `GHST` (`0x10` `Ch5To8`) snapshots with default (`Ch 7`) and custom (`Ch 8` in `4..8`) `RcChannelMap` configurations cross the inclusive threshold, drop to `link_quality == 0` with the last switch channel sample still high, and invalid maps with duplicate or out-of-bank `aux_posture_stand` are constructed
- **THEN** `aux_posture_stand(&map)` and `to_crsf_input(&map)` set `aux_posture_stand` inclusively at threshold, force `false` whenever `link_quality == 0` even with the last switch sample high, and invalid maps fail construction with `RcChannelMapError`

### Requirement: Fail-closed legged domain disarm and legged-mode rejection in `CommandMux`
In `#163` (before `#164` introduces `JointBus` and `LeggedPostureSupervisor`), `bbcore::CommandMux` SHALL classify `CompanionMode::LeggedJointTargets` and `CompanionMode::BellyFlopPerch` as invalid on every domain before neutral-arming or authority selection (taking the existing invalid-command failsafe path on rigid domains), and SHALL keep `VehicleDomain::{Biped, Quadruped}` strictly disarmed (`McuFailsafe(FailsafeAction::Disarm)`, `DomainMixOutput::disarmed()`) across RC and network arming.

#### Scenario: Legged modes are rejected on all domains without disarming launched rigid vehicles, and legged domains never arm
- **WHEN** `CommandMux` for `Quadcopter`, `Rover`, and `SurfaceBoat` receives `LeggedJointTargets` or `BellyFlopPerch` during override-off RC arming, optional network arming, and post-launch flight/motion, and `CommandMux` for `Biped` and `Quadruped` receives clean RC arm cycles (with or without override) and valid `RcPolicy::Optional` network arm requests
- **THEN** rigid domains reject both legged modes on both arming routes and enter their existing domain post-launch failsafe (`LevelDescent`, `SurfaceBrake`, `ZeroThrust`) while staying armed and launched, and `Biped` and `Quadruped` refuse both RC and network arming (`armed == false`, `McuFailsafe(Disarm)`, `DomainMixOutput::disarmed()`)
