## ADDED Requirements

### Requirement: `aux_posture_stand` RC switch projection in `RcChannelMap` and `CrsfInput`
`bbcrsf::RcChannelMap` SHALL map a third validated base-bank switch (`aux_posture_stand`, default `Ch 7` / index `6` in `4..8`, threshold `1500` in `993..=1811`, distinct from `arm` and `override_sw`), expose `RcMuxSnapshot::aux_posture_stand(&self, map)`, and project `aux_posture_stand: bool` in `RcMuxSnapshot::to_crsf_input` onto `bbcore::CrsfInput::aux_posture_stand`, failing closed to `false` when `link_quality == 0`.

#### Scenario: `aux_posture_stand` projects from `CRSF` and `GHST` base bank and fails closed on link loss with last sample high
- **WHEN** `CRSF` (`0x16`) and `GHST` (`0x10` `Ch5To8`) snapshots with default (`Ch 7`) and custom (`Ch 8` in `4..8`) `RcChannelMap` configurations cross the inclusive threshold, drop to `link_quality == 0` with the last switch channel sample still high, and invalid maps with duplicate or out-of-bank `aux_posture_stand` are constructed
- **THEN** `aux_posture_stand(&map)` and `to_crsf_input(&map)` set `aux_posture_stand` inclusively at threshold, force `false` whenever `link_quality == 0` even with the last switch sample high, and invalid maps fail construction with `RcChannelMapError`

### Requirement: `#![no_std]` legged `CommandMux`, `JointBus` traits, and single-owner-timed `LeggedPostureSupervisor`
`bbcore` SHALL extend `CommandMux` for `VehicleDomain::{Biped, Quadruped}` (centered bipolar pre-arm idle, `#85` neutral arming rejecting `LeggedJointTargets`, physical RC arm-low veto, companion `Disarm`, and `FailsafeAction::CrouchSafe` request with no competing mux timer) and provide `#![no_std]` `JointBus` traits plus `LeggedPostureSupervisor` owning the single `700 ms` cosine `P1_CROUCH_SAFE` -> `0 W` ramp, `Biped` stand lockout, `Quadruped` stand gate, and direct active-rail VBUS latch.

#### Scenario: Single-owner `700 ms` non-preemptible crouch commands damped cosine targets to rest, immediate physical RC arm-low veto, companion Disarm, and `P1` stand behavior
- **WHEN** an armed `Quadruped` or `Biped` `CommandMux` + `LeggedPostureSupervisor` with unequal `q_meas` and `Q_BELLY_REST` angles enters `P1_CROUCH_SAFE` via `McuFailsafe` or companion `Disarm` and receives repeated triggers, recovered companion `LeggedJointTargets` at `350 ms`, or a `P1` stand request at `350 ms`
- **AND** separately receives physical RC `arm_switch_active == false` mid-ramp, or `P1` with `aux_posture_stand == true` on `Biped`, or on `Quadruped` with sticks deflected on entry vs sticks moved after centered entry
- **THEN** `q_meas` is captured once on entry; before `700 ms` each active joint commands `q_start + s(t) × (Q_BELLY_REST − q_start)` with configured high `kd` (including at the `350 ms` midpoint under recovery or stand requests); at `700 ms` it commands `TorqueOff`; companion `Disarm` leaves `CommandMux` disarmed requiring fresh arming before torque can resume
- **AND** physical RC `arm_switch_active == false` cuts torque immediately in every phase; `Biped` locks out `P1_KINEMATIC_STAND` (always crouching); `Quadruped` denied stand on deflected sticks crouches rather than holding prior targets, while sticks moved after centered stand entry keep `q_stand_neutral` steady

#### Scenario: Direct active-rail VBUS cutoff boundary and rebound latch across split-rail and single-rail 3S configurations
- **WHEN** `LeggedPostureSupervisor` runs with `active_vbus_rails = 2, vbus_cutoff_mv = 15_300` testing each rail independently at `15_300` vs `15_301 mV` followed by rebound to `16_500 mV`
- **AND** separately runs with a single-rail `3S` configuration (`active_vbus_rails = 1`, explicit `vbus_cutoff_mv` such as `10_200 mV`) tested at its boundary with the absent second rail at `0 mV`
- **THEN** the split-rail configuration trips `700 ms` crouch -> `0 W` at `15_300 mV` on either active rail, stays healthy at `15_301 mV`, and remains latched across rebound until disarmed with both rails healthy
- **AND** the single-rail `3S` configuration trips at `<= vbus_cutoff_mv`, stays healthy at `vbus_cutoff_mv + 1` (including healthy `11_100 mV`), and ignores the absent second rail
