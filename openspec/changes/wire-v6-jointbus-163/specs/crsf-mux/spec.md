## ADDED Requirements

### Requirement: `aux_posture_stand` RC switch projection in `RcChannelMap` and `CrsfInput`
`bbcrsf::RcChannelMap` SHALL map a third validated base-bank switch (`aux_posture_stand`, default `Ch 7` / index `6` in `4..8`, threshold `1500` in `993..=1811`, distinct from `arm` and `override_sw`), expose `RcMuxSnapshot::aux_posture_stand(&self, map)`, and project `aux_posture_stand: bool` in `RcMuxSnapshot::to_crsf_input` onto `bbcore::CrsfInput::aux_posture_stand`, failing closed to `false` when `link_quality == 0`.

#### Scenario: `aux_posture_stand` projects from `CRSF` and `GHST` base bank and fails closed on disconnect
- **WHEN** `CRSF` (`0x16`) and `GHST` (`0x10` `Ch5To8`) snapshots with default (`Ch 7`) and custom (`Ch 8` in `4..8`) `RcChannelMap` configurations cross the inclusive switch threshold or drop to `link_quality == 0`, and invalid maps with duplicate or out-of-bank `aux_posture_stand` are constructed
- **THEN** `to_crsf_input` sets `aux_posture_stand` inclusively at the configured threshold, forces `false` whenever `link_quality == 0`, and invalid maps fail construction with `RcChannelMapError`

### Requirement: `#![no_std]` legged `CommandMux`, `JointBus` traits, and `LeggedPostureSupervisor` `P1_CROUCH_SAFE` reflex
`bbcore` SHALL extend `CommandMux` for `VehicleDomain::{Biped, Quadruped}` (centered bipolar pre-arm idle, `#85` neutral arming rejecting `LeggedJointTargets`, immediate RC arm-low hard veto, armed `FailsafeAction::CrouchSafe`) and provide `#![no_std]` `JointBus` traits plus `LeggedPostureSupervisor` enforcing the `700 ms` cosine `P1_CROUCH_SAFE` -> `0 W` reflex, latched split-rail VBUS cutoff, and `Biped` `P1_KINEMATIC_STAND` lockout.

#### Scenario: `LeggedPostureSupervisor` enforces `700 ms` cosine `P1_CROUCH_SAFE` to `0 W`, latched split-rail VBUS cutoff, `Biped` lockout, and immediate RC arm-low hard veto
- **WHEN** an armed `Quadruped` or `Biped` `CommandMux` + `LeggedPostureSupervisor` receives physical RC `arm_switch_active == false`
- **AND** separately receives `McuFailsafe`, companion `Disarm`, `BellyFlopPerch`, `P1` with `!aux_posture_stand`, or Front/Rear `vbus_mv <= 15_300` (followed by rebound to `16_500 mV`), or `P1` with `aux_posture_stand == true` on `Biped` vs `Quadruped` (sticks deflected vs centered)
- **THEN** physical RC `arm_switch_active == false` cuts immediately to `0 W` `TorqueOff` on the same tick with zero ramp
- **AND** fault, disarm, belly-perch, low-VBUS, and `!aux_posture_stand` triggers execute the `700 ms` cosine ramp from `q_meas` to `Q_BELLY_REST` with high `kd` (`tau_ff = 0`) into `0 W` `TorqueOff`, latching VBUS under-voltage across rebound until disarmed with healthy VBUS
- **AND** `P1_KINEMATIC_STAND` stays hard-disabled on `Biped` (always crouching to `0 W`) and gates `Quadruped` stand-up on centered sticks
