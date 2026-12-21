# Design: DYNAMIXEL Protocol 2.0 (`bbdxl`), `USART1` `DxlUartBus`, and single-table legged posture supervisor

## Context

Inventory opened this session (`origin/main` at `adf3c1f` including `#90`; `#31`, `#32`, `#41`, `#85`, `#163` Option R1 transfer `issuecomment-7890841987`, `docs/ARCHITECTURE.md` §§4–5, Tier-1 Apache-2.0 `ROBOTIS-GIT/DynamixelSDK` @ `1710dbd784d0ccf59ce1cdb3ac85a811e6726b06`):

- `Cargo.toml:1-38`, `Taskfile.yml:27-35,80`, `tools/check_boundary.sh:6-8`, `tools/check_boundary_test.sh:10-24`, `THIRD_PARTY_NOTICES:1-99`: workspace checks `bbcore`/`bbwire`/`bbcrsf` (`Taskfile.yml` is a gate file); `check_boundary.sh` scans pure `no_std` crates; adding `crates/bbdxl` and ROBOTIS notice.
- `crates/bbwire/src/lib.rs:58-219`: Wire v7 (`#90`) preserves `MAX_JOINTS = 16`, `VehicleDomain::{Biped, Quadruped}`, `LeggedJointTargets`, `CompanionMode::{LeggedJointTargets, BellyFlopPerch}`, and `McuFrame::JointTelemetry` (`vbus_mv: [u16; 2]`, `temp_c`, `fault`).
- `crates/bbcore/src/lib.rs:5-47`, `imu.rs:36-50`, `mux.rs:7,25,470,526-605,863-899,1140,1430-1530`, `reflex.rs:19-33,415-426`, `mixer.rs:365-391,452-527`, `crates/bbsim/src/reflex_node.rs:1840-1865`: `#90` added `StationaryDetector` (`0.08 rad/s` gyro, `500 ms` dwell, `20 ms` freshness), `request_network_arm_at(rx_us, eval_us, req)` with active RC override veto, and 4-step `step_inputs`; `#90`'s canonical `openspec/specs/crsf-mux/spec.md:145-159` cites `legged UnsupportedDomain` and notes `#164` adds zero-joint-velocity gating.
- `crates/bbnav/src/mavlink.rs:226-281,2715-2730,2866-2884,2934-2951`: `0xB1` `HEARTBEAT` round-trips domains `0..=4` and modes `0..=5`; `decode_set_mode_param2` previously denied both legged modes everywhere.
- `firmware/bbpilot/Cargo.toml:7-22`, `src/main.rs:133-340`, `src/bsp/ark_h7.rs:53-62,1675-1820,1917-1962,2018-2065`, `docs/BOOTSTRAP.md:36`: `DMA1_CH6`/`DMA1_CH7`, `USART1`, and `PB6`–`PB9` are free; `main.rs` wires `StationaryDetector` + `ARM_REQUEST_SIGNAL` while keeping `board.enforce_disarmed()` (`PE6` high-Z).

## Goals / Non-Goals

- **Goals:** Land `#![no_std]`/`#![forbid(unsafe_code)]` zero-heap `crates/bbdxl` (with `Taskfile.yml` `check:nostd`, `check_boundary.sh`, `THIRD_PARTY_NOTICES`), `bbcore::legged` (`JointBus` + single-table `LeggedPostureSupervisor` + zero-joint-velocity stationary check), legged `CommandMux` + `#90` `step_inputs`/`VirtualReflexNode` + `bbnav::mavlink` activation, and `ARK FPV` `USART1` `2 Mbps` `DxlUartBus` (`200 Hz` break-before-make DMA).
- **Non-Goals:** Lifting `board.enforce_disarmed()`, `bbmoteus`/`FDCAN1`, 4-bar knee Jacobian (M4.1), `P1_KINEMATIC_STAND` stick trim/stand ramp (M4.2), `MuJoCo` SITL, or board ADC `VBUS` sampling (`DxlUartBus` reports fail-closed `vbus_mv = [0, 0]`).

## Decisions

### Decision 1: Clean-room `#![no_std]` `crates/bbdxl` Protocol 2.0 codec & boundary gates
- **Option A (Recommended):** New workspace member `crates/bbdxl` (`#![no_std]`, `#![forbid(unsafe_code)]`, zero `alloc`, zero board/pin/chip strings), added to `Taskfile.yml` `check:nostd`, `tools/check_boundary.sh` (+ test), and `THIRD_PARTY_NOTICES` (`ROBOTIS-GIT/DynamixelSDK` Apache-2.0 @ `1710dbd784d0ccf59ce1cdb3ac85a811e6726b06`). Implements Protocol 2.0 header `0xFF 0xFF 0xFD 0x00`, stuffing (`0xFF 0xFF 0xFD -> +0xFD`, length-adjusted before CRC), `CRC-16` (`0x8005` MSB-first), `Sync Write (0x83)` (Addr `64`, Addr `116`), `Sync Read (0x82)` (Addr `128`, `8 B x N`), streaming `Status (0x55)` parser with 1-byte sliding resync, and `XL430-W250-T` conversions (`0..=4095`, `2048 = 0 rad`, `0.229 rpm/LSB`).
  - *Cost / Blast radius:* Low; adds 1 crate and touches gate file `Taskfile.yml` + `Cargo.toml`/`check_boundary.sh`/`THIRD_PARTY_NOTICES`. *Forecloses:* Embedding framing in `bbpilot`. *Adopter seam:* Drivers encode into `[u8; 256]` and feed RX bytes to `DxlStatusParser`; rigid/quadruped builds ignore `bbdxl`.
- **Option B:** Inline Protocol 2.0 framing in `firmware/bbpilot` or add an external `dynamixel2` crate.
  - *Cost / Blast radius:* Blocks host tests/`cargo mutants`, adds an unapproved dependency, and fails `#164` DoD.

### Decision 2: Single-table `LeggedPostureSupervisor` & `JointBus` (`crates/bbcore/src/legged.rs`)
- **Option A (Recommended):** Define `JointOutputMode::{TorqueOff, ImpedanceControl}`, `JointAxisTarget`, `JointBusCommand`, `JointBusTelemetry`, and `JointBus` in `crates/bbcore/src/legged.rs`, paired with `LeggedPostureSupervisor` (validating `Biped | Quadruped`, `active_vbus_rails: 1 | 2`, `vbus_cutoff_mv > 0`, finite angles/gains) and `step_legged_reflex`. `LeggedPostureSupervisor` is the **sole owner** of the `700 ms` (`700_000 us`) damped cosine crouch timer (`q_start + 0.5*(1 - cos(pi*clamp(dt/700ms, 0, 1)))*(q_belly_rest - q_start)`, high `kd`, `tau_ff = 0`); `CommandMux` runs zero legged crouch timer and skips `has_launched` on legged domains. All transitions obey rows `T0..T9`:

| Row | Priority Input | From Phase | Joint Output | Next Phase | Armed / Latches |
| --- | --- | --- | --- | --- | --- |
| T0 | RC `arm == false` OR `!mux.armed` | Any | `TorqueOff (0 W)` same tick | `Disarmed` | `stand_cont=0`; `vbus_latch = rail_fault_now` |
| T1 | Active rail `<= vbus_cutoff_mv` OR `vbus_latch` | `Standing` / `CompanionActive` | `Crouch(t0=now, q0=q_meas)` | `Crouching(now, lock=1)` | `vbus_latch=1`, `stand_cont=0` |
| T2 | Active rail `<= vbus_cutoff_mv` OR `vbus_latch` | `ArmedIdle` / `FaultLatched` | `TorqueOff (0 W)` | `FaultLatched` | `vbus_latch=1`, `request_mux_disarm=1` |
| T3 | Active `Crouching(t0, lock)` (`dt < 700 ms`) | `Crouching` | `Crouch(t0, q0)` (no restart!) | `Crouching(t0, lock\|fault)` | Ignores recovered targets / stand / repeats |
| T4 | Active `Crouching(t0, lock)` (`dt >= 700 ms`) | `Crouching` | `TorqueOff (0 W)` | `FaultLatched` if `lock\|vbus` else `ArmedIdle` | If `lock\|vbus`: `request_mux_disarm=1` |
| T5 | `FaultLatched` (any armed) OR `CrouchSafe`/`Disarm` from `ArmedIdle` | `FaultLatched` / `ArmedIdle` | `TorqueOff (0 W)` | `FaultLatched` | `request_mux_disarm=1` (no torque until fresh arm) |
| T6 | `McuFailsafe(CrouchSafe)` OR companion `Disarm` | `Standing` / `CompanionActive` | `Crouch(t0=now, q0=q_meas)` | `Crouching(now, lock=1)` | `stand_cont=0` |
| T7 | `P1`: `Quadruped && aux_stand && (stand_cont \|\| sticks_centered)` | `ArmedIdle`/`Standing`/`CompanionActive` | `Impedance(q_stand_neutral)` | `Standing` | `stand_cont=1` (holds across continuous-`P1` moves) |
| T8 | `P1`: `Biped` OR `!aux_stand` OR denied `!sticks_centered` | `Standing` / `CompanionActive` (else `ArmedIdle`) | `Crouch(now, q_meas)` (else `TorqueOff`) | `Crouching(now, lock=0)` (else `ArmedIdle`) | `stand_cont=0` |
| T9 | `P3`: active `LeggedJointTargets` (`mask & joints != 0`); else `BellyFlopPerch`/`Hold`/`mask==0` | `ArmedIdle`/`Standing`/`CompanionActive` | `Impedance(masked)` ; else `Crouch(now, lock=0)` / `TorqueOff` | `CompanionActive` ; else `Crouching`/`ArmedIdle` | `stand_cont=0` on every `P3` tick |

  - *Cost / Blast radius:* Medium (`legged.rs` + legged arms in `mux.rs`: bipolar centered sticks `|roll|,|pitch|,|yaw| <= 0.05`, neutral companion pre-arm = `HoldPosition | BellyFlopPerch | zero-mask`, rejecting rigid velocity modes on legged and preserving rigid rejection of legged modes). *Forecloses:* Two-timer drift. *Adopter seam:* Callers use `step_legged_reflex`; rigid behavior is unchanged.
- **Option B:** Keep `has_launched` and a second `700 ms` timer inside `CommandMux` (reintroduces `#163` Round-limit read failure mode).

### Decision 3: Round-limit read cells (post-failsafe torque lock & `10 s` legged idle disarm) + `MAVLink` activation
- **Option A (Recommended):** (1) Rows `T4`/`T5` latch `FaultLatched` and call `mux.note_legged_crouch_disarm()` (`armed=false`, `seen_clean_disarm=false`) when any failsafe/disarm/VBUS crouch reaches `TorqueOff`, blocking returning companion torque without a fresh arm cycle. (2) One `10 s` (`GROUND_IDLE_DISARM_US`) idle auto-disarm applies identically pre-walk and post-walk to `BellyFlopPerch`, `HoldPosition`, zero-mask `LeggedJointTargets`, and non-standing `P1` rest. (3) `bbnav::mavlink` `DO_SET_MODE` accepts `BellyFlopPerch` (stop-exempt under `NetworkSigned`) and `HoldPosition` on legged domains while denying `LeggedJointTargets`/rigid velocity modes on legged and both legged modes on rigid.
  - *Cost / Blast radius:* Low (`mux.rs` + `mavlink.rs`). *Forecloses:* Unattended stand-up after blackout or `> 10 s` perch without re-arming. *Adopter seam:* `bbops` can command `BellyFlopPerch` on legged rigs; resume uses normal arming.
- **Option B:** Resume torque without re-arming after failsafe crouch, or exempt post-walk perch from `10 s` idle disarm (risks uncommanded snap-up / reintroduces launch split).

### Decision 4: `DxlUartBus` on `ARK FPV` `USART1` (`PB6`–`PB9`, `DMA1_CH6`/`DMA1_CH7`) & `PE6` disarm boundary
- **Option A (Recommended):** Implement `DxlUartBus` in `firmware/bbpilot/src/bsp/ark_h7.rs` on `USART1` (`2 Mbps` `8N1`, `PB6` TX `DMA1_CH6`, `PB7` RX `DMA1_CH7` `Pull::Up`, `PB8` `nTX_EN` & `PB9` `nRX_EN` break-before-make + `ISR.TC` wait, `D1 AXISRAM` ring, `PB8=HIGH` in `emergency_safe_actuators()`). Spawn decoupled `200 Hz` `IDs 1..=13` task (`<= 3 ms` RX deadline, `trq = 0`, fail-closed `vbus_mv = [0, 0]`) **only on `Biped`**, leaving `PB6`–`PB9` untouched for `GPS`/`I2C1` on other domains and keeping `board.enforce_disarmed()` (`PE6` high-Z, `Torque Enable = 0`).
  - *Cost / Blast radius:* Medium (`firmware/bbpilot`); preserves `1 kHz` / `< 2 ms` RC preemption and `Bank 1 < 0x0810_0000`. *Forecloses:* Inline blocking `USART1` I/O. *Adopter seam:* Non-`Biped` boards keep `GPS` pins untouched; `Biped` stays torque-off until bench hardware lifts `enforce_disarmed()`.
- **Option B:** Poll `USART1` synchronously in `1 kHz` loop or claim `PB6`–`PB9` across all domains (breaks `< 2 ms` RC budget or `GPS`/`I2C1`).

### Decision 5: `#90` network-arming & zero-joint-velocity stationary reconciliation (`crsf-mux`, `bbcore`, `bbpilot`)
- **Option A (Recommended):** Update `#90`'s canonical `crsf-mux` requirements via `## MODIFIED Requirements`: (1) in `Shared 4-step network-arm tick ordering in bbcore::reflex::step_inputs`, replace `legged UnsupportedDomain` with `Biped`/`Quadruped` `RcPolicy::Optional` network arming enforcing every `#31` precondition, `#90` active RC override veto (`SetpointNotNeutral`, even centered), and neutral legged command (`HoldPosition`/`BellyFlopPerch`/zero-mask `LeggedJointTargets`); (2) in `MCU-side IMU stationary proxy for network arming`, fulfill `#90`'s explicit handoff note by adding `JointBusTelemetry::is_stationary(joint_mask, max_abs_vel_rad_s, now_us, max_age_us)` (`LEGGED_STATIONARY_JOINT_VEL_RAD_S = 0.08 rad/s`, `LEGGED_STATIONARY_MAX_AGE_US = 20_000 us` matching `StationaryDetector`, requiring all bits of `joint_mask` present in `active_mask`, fresh `uptime_us`, and finite `|vel_rad_s| <= 0.08 rad/s`, failing closed on missing/stale/moving joints) and AND-gating `vehicle_stationary` with it in `firmware/bbpilot/src/main.rs` whenever `biped_dxl` is active.
  - *Cost / Blast radius:* Small (`~25` lines in `legged.rs` + `main.rs`, plus `reflex.rs`/`reflex_node.rs` tests and `crsf-mux` spec delta). *Forecloses:* Leaving `#90`'s `UnsupportedDomain` spec contradicting `#164` or allowing network arming on a moving/disconnected `DxlUartBus`. *Adopter seam:* Rigid builds use IMU `StationaryDetector` unchanged; `Biped` with active `DxlUartBus` requires both quiet IMU and fresh near-zero joint velocities (`<= 0.08 rad/s`) before network arming succeeds.
- **Option B:** Update only the `UnsupportedDomain` spec text and defer zero-joint-velocity gating to a later issue.
  - *Cost / Blast radius:* Leaves `#90`'s explicit `#164` zero-joint-velocity contract unfulfilled after `JointBus` becomes active.

## Risks / Trade-offs

- **No hardware execution yet:** `board.enforce_disarmed()` stays active; `DxlUartBus` timing (`~1.90 ms`) and `SN74LV125AN` turnaround are `modelled`/`compile-checked`, not hardware-`measured`.
- **Gate file (`Taskfile.yml`):** Adding `-p bbdxl` to `check:nostd` requires direct owner approval at proposal refresh and final head SHA per `.agents/protocol.md` § 4.
- **Unmeasured `VBUS` on `DxlUartBus`:** `Sync Read (Addr 128, 8 B)` reads velocity + position only; `DxlUartBus` reports `vbus_mv = [0, 0]` fail-closed.

## Migration Plan

1. Obtain direct owner re-approval (`Approved-by:`) on the refreshed `#90`-reconciled digest (`Taskfile.yml` gate file) and clear Task `1.1` hold.
2. Implement Task `3.3` (`JointBusTelemetry::is_stationary` + `bbpilot` `Biped` `vehicle_stationary` gate + unit tests + scoped `cargo mutants`), verify `/tmp` archive dry-run + `task verify` + `CI/Required`, pass cross-provider review, archive in one docs-only commit, and obtain final `gate-change-approved: <sha>` before arming auto-merge. Rollback: `git revert`.

## Open Questions

1. **OPEN-Q-1 (Needs owner ruling — Recommended: Decision 1 Option A):** Approve `crates/bbdxl` (`#![no_std]`, `#![forbid(unsafe_code)]`, zero-heap, `ROBOTIS-GIT/DynamixelSDK` Apache-2.0) and adding `-p bbdxl` to gate file `Taskfile.yml` `check:nostd` and `tools/check_boundary.sh`.
2. **OPEN-Q-2 (Needs owner ruling — Recommended: Decision 2 Option A):** Approve `bbcore::legged` `JointBus` and single-owner-timed `T0..T9` `LeggedPostureSupervisor` (bipolar `|roll|,|pitch|,|yaw| <= 0.05` centered-stick gate, fail-closed `0 mV` unmeasured `VBUS`).
3. **OPEN-Q-3 (Needs owner ruling — Recommended: Decision 3 Option A):** Confirm post-failsafe torque lock requiring fresh arm, single `10 s` pre/post-walk legged idle disarm, and `DO_SET_MODE` accepting `BellyFlopPerch` (stop-exempt) on legged while rigid keeps denying both legged modes.
4. **OPEN-Q-4 (Needs owner ruling — Recommended: Decision 4 Option A):** Approve `DxlUartBus` on `ARK FPV` `USART1` (`PB6`–`PB9`, `DMA1_CH6`/`DMA1_CH7`, break-before-make + `ISR.TC`, `PB8=HIGH` in `emergency_safe_actuators()`, `Biped`-only `200 Hz` spawn while keeping `board.enforce_disarmed()`).
5. **OPEN-Q-5 (Needs owner ruling — Recommended: Decision 5 Option A):** Approve `#90` `crsf-mux` spec reconciliation replacing `legged UnsupportedDomain` with `Biped`/`Quadruped` `RcPolicy::Optional` network arming (preserving active RC override veto) and adding `JointBusTelemetry::is_stationary` (`<= 0.08 rad/s`, `<= 20 ms` freshness across all configured joints, fail-closed) gated into `Biped` `vehicle_stationary`.
