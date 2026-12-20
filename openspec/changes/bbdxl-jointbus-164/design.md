# Design: DYNAMIXEL Protocol 2.0 (`bbdxl`), `USART1` `DxlUartBus`, and single-table legged posture supervisor

## Context

Inventory opened this session (`origin/main` at `b2d1211`; `#31`, `#32`, `#41`, `#85`, `#163` Option R1 transfer `issuecomment-7890841987`, `docs/ARCHITECTURE.md` §§4–5, Tier-1 Apache-2.0 `ROBOTIS-GIT/DynamixelSDK` @ `1710dbd784d0ccf59ce1cdb3ac85a811e6726b06`):

- `Cargo.toml:1-33`, `Taskfile.yml:27-35,80`, `tools/check_boundary.sh:6-8`, `tools/check_boundary_test.sh:10-14`, `THIRD_PARTY_NOTICES:1-99`: workspace has `bbcore`, `bbdrv`, `bbwire`, `bbcrsf`, `bbnav`, `bblink`, `bbsim`; `check:nostd` checks `bbcore`/`bbwire`/`bbcrsf` (`Taskfile.yml` is a gate file); `check_boundary.sh` scans `bbcore`/`bbcrsf`/`bbwire`; no `bbdxl` crate or ROBOTIS notice exists yet.
- `crates/bbwire/src/lib.rs:58-219`: Wire v6 defines `MAX_JOINTS = 16`, `VehicleDomain::{Biped, Quadruped}`, `LeggedJointTargets` (`active_mask`, 3x `32 B` LE slabs, `kp_scale`/`kd_scale`), `CompanionMode::{LeggedJointTargets, BellyFlopPerch}`, and `McuFrame::JointTelemetry` (`vbus_mv: [u16; 2]`, `temp_c`, `fault`).
- `crates/bbcore/src/lib.rs:5-47`, `mux.rs:7,25,470,526-566,589-605,863-899,1140,1300-1795`, `mixer.rs:365-391,452-527`: no `bbcore::legged` module; `is_legged_domain` forces `Biped`/`Quadruped` disarmed (`UnsupportedDomain`, `McuFailsafe(Disarm)`), `CompanionIntent::from_wire` rejects both legged modes everywhere, and `mixer` returns `all_zero_safe()`/`disarmed()`.
- `crates/bbnav/src/mavlink.rs:226-281,2715-2730,2866-2884,2934-2951`: `0xB1` `HEARTBEAT` round-trips domains `0..=4` and modes `0..=5`; `decode_set_mode_param2` denies both legged modes on all domains.
- `firmware/bbpilot/Cargo.toml:7-22`, `src/main.rs:133-260`, `src/bsp/ark_h7.rs:53-62,1675-1820,1917-1962,2018-2065`, `docs/BOOTSTRAP.md:36`: `DMA1_CH0..5` serve `SPI1`/`UART7`/`USART6`, leaving `DMA1_CH6`/`DMA1_CH7`, `USART1`, and `GPS` pins `PB6`/`PB7`/`PB8`/`PB9` free; `main.rs:251` enforces `board.enforce_disarmed()` (`PE6` high-Z, PWM disarmed).

## Goals / Non-Goals

- **Goals:** Land `#![no_std]`/`#![forbid(unsafe_code)]` zero-heap `crates/bbdxl` (with `Taskfile.yml` `check:nostd`, `check_boundary.sh`, `THIRD_PARTY_NOTICES`), `bbcore::legged` (`JointBus` trait + single-table `LeggedPostureSupervisor`), legged `CommandMux` + `bbnav::mavlink` activation, and `ARK FPV` `USART1` `2 Mbps` `DxlUartBus` (`200 Hz` break-before-make DMA).
- **Non-Goals:** Lifting `board.enforce_disarmed()` / energizing physical servos on bench hardware, `bbmoteus` / `FDCAN1`, 4-bar knee Jacobian (M4.1), `P1_KINEMATIC_STAND` stick trim or `1.0 s` stand ramp (M4.2), `bbpolicy` (`#165`), `MuJoCo` SITL, `#90` wire `ArmRequest`, or board ADC `VBUS` sampling (`DxlUartBus` reports fail-closed `vbus_mv = [0, 0]`).

## Decisions

### Decision 1: Clean-room `#![no_std]` `crates/bbdxl` Protocol 2.0 codec & boundary gates
- **Option A (Recommended):** New workspace member `crates/bbdxl` (`#![no_std]`, `#![forbid(unsafe_code)]`, zero `alloc`, zero board/pin/chip strings), added to `Taskfile.yml` `check:nostd`, `tools/check_boundary.sh` (+ test), and `THIRD_PARTY_NOTICES` (`ROBOTIS-GIT/DynamixelSDK` Apache-2.0 @ `1710dbd784d0ccf59ce1cdb3ac85a811e6726b06`). Implements Protocol 2.0 header `0xFF 0xFF 0xFD 0x00`, payload stuffing (`0xFF 0xFF 0xFD -> +0xFD`, length-adjusted before CRC), `CRC-16` (`0x8005`, MSB-first, init `0`, LE trailer), `Sync Write (0x83)` (`Torque Enable` Addr `64` `1 B x N`, `Goal Position` Addr `116` `4 B LE x N`), `Sync Read (0x82)` (`Present Velocity + Present Position` Addr `128` `8 B x N`), streaming `Status (0x55)` parser with 1-byte sliding resync and unstuffing after CRC check, and `XL430-W250-T` tick/unit helpers (`0..=4095`, center `2048 = 0 rad`, `0.229 rpm/LSB`).
  - *Cost / Blast radius:* Low; adds 1 crate and touches gate file `Taskfile.yml` plus `Cargo.toml`/`check_boundary.sh`/`THIRD_PARTY_NOTICES`. *Forecloses:* Embedding framing in `bbpilot`. *Adopter seam:* Drivers encode into caller-owned `[u8; 256]` slices and feed RX bytes to `DxlStatusParser`; rigid/quadruped callers ignore `bbdxl`.
- **Option B:** Inline Protocol 2.0 framing in `firmware/bbpilot` or add an external `dynamixel2` crate.
  - *Cost / Blast radius:* Blocks host `cargo test`/`cargo mutants`, adds an unapproved dependency, and violates `#164` DoD.

### Decision 2: Single-table `LeggedPostureSupervisor` & `JointBus` (`crates/bbcore/src/legged.rs`)
- **Option A (Recommended):** Define `JointOutputMode::{TorqueOff, ImpedanceControl}`, `JointAxisTarget`, `JointBusCommand`, `JointBusTelemetry`, and `JointBus` trait in `crates/bbcore/src/legged.rs`, paired with `LeggedPostureSupervisor` (config validates `Biped | Quadruped`, `active_vbus_rails: 1 | 2`, `vbus_cutoff_mv > 0`, finite `q_belly_rest`/`q_stand_neutral`/`kp`/`kd`) and `step_legged_reflex(&mut mux, &mut sup, ...)`. `LeggedPostureSupervisor` is the **sole owner** of the `700 ms` (`700_000 us`) damped cosine crouch timer (`q_start + 0.5*(1 - cos(pi*clamp(dt/700ms, 0, 1)))*(q_belly_rest - q_start)`, high `kd`, `tau_ff = 0`); `CommandMux` runs zero legged crouch timer and skips rigid `has_launched` tracking on legged domains. All transitions obey one authoritative priority table (cited by row `T0..T9` in specs and tests):

| Row | Priority Input | From Phase | Joint Output | Next Phase | Armed / Latches |
| --- | --- | --- | --- | --- | --- |
| T0 | RC `arm == false` OR `!mux.armed` | Any | `TorqueOff (0 W)` same tick | `Disarmed` | `stand_cont=0`; `vbus_latch = rail_fault_now` |
| T1 | Active rail `<= vbus_cutoff_mv` OR `vbus_latch` | `Standing` / `CompanionActive` | `Crouch(t0=now, q0=q_meas)` | `Crouching(now, lock=1)` | `vbus_latch=1`, `stand_cont=0` (armed while crouching) |
| T2 | Active rail `<= vbus_cutoff_mv` OR `vbus_latch` | `ArmedIdle` / `FaultLatched` | `TorqueOff (0 W)` | `FaultLatched` | `vbus_latch=1`, `request_mux_disarm=1` |
| T3 | Active `Crouching(t0, lock)` (`dt < 700 ms`) | `Crouching` | `Crouch(t0, q0)` (no restart!) | `Crouching(t0, lock\|fault)` | Ignores recovered targets / stand / repeated triggers |
| T4 | Active `Crouching(t0, lock)` (`dt >= 700 ms`) | `Crouching` | `TorqueOff (0 W)` | `FaultLatched` if `lock\|vbus` else `ArmedIdle` | If `lock\|vbus`: `request_mux_disarm=1` |
| T5 | `FaultLatched` (any armed input) OR `CrouchSafe`/`Disarm` from `ArmedIdle` | `FaultLatched` / `ArmedIdle` | `TorqueOff (0 W)` | `FaultLatched` | `request_mux_disarm=1` (no torque until fresh arm) |
| T6 | `McuFailsafe(CrouchSafe)` OR companion `Disarm` | `Standing` / `CompanionActive` | `Crouch(t0=now, q0=q_meas)` | `Crouching(now, lock=1)` | `stand_cont=0` |
| T7 | `P1`: `Quadruped && aux_stand && (stand_cont \|\| sticks_centered)` | `ArmedIdle`/`Standing`/`CompanionActive` | `Impedance(q_stand_neutral)` | `Standing` | `stand_cont=1` (holds steady across continuous-`P1` stick moves) |
| T8 | `P1`: `Biped` OR `!aux_stand` OR denied `!sticks_centered` | `Standing` / `CompanionActive` (else `ArmedIdle`) | `Crouch(now, q_meas)` (else `TorqueOff`) | `Crouching(now, lock=0)` (else `ArmedIdle`) | `stand_cont=0` |
| T9 | `P3`: active `LeggedJointTargets` (`mask & joints != 0`); else `BellyFlopPerch`/`Hold`/`mask==0` | `ArmedIdle`/`Standing`/`CompanionActive` | `Impedance(masked)` ; else `Crouch(now, lock=0)` from energized / `TorqueOff` from `ArmedIdle` | `CompanionActive` ; else `Crouching`/`ArmedIdle` | `stand_cont=0` on every `P3` tick |

  - *Cost / Blast radius:* Medium; adds `crates/bbcore/src/legged.rs` and clean legged arms in `mux.rs` (`FailsafeAction::CrouchSafe`, `AutonomousAction::{LeggedJointTargets, BellyFlopPerch}`, bipolar centered-stick RC pre-arm `|roll|,|pitch|,|yaw| <= 0.05`, neutral companion pre-arm = `HoldPosition | BellyFlopPerch | zero-mask LeggedJointTargets`, rejecting rigid velocity modes on legged domains and preserving rigid-domain rejection of both legged modes). *Forecloses:* Two-timer drift between `CommandMux` and supervisor. *Adopter seam:* Callers step `step_legged_reflex(&mut mux, &mut sup, ...)` (calling `mux.note_legged_crouch_disarm()` on `request_mux_disarm`); doing nothing on rigid domains changes zero rigid behavior.
- **Option B:** Keep `has_launched` and a second `700 ms` timer inside `CommandMux`.
  - *Cost / Blast radius:* Reintroduces the two-state-machine/two-timer mechanism flagged in `#163`'s `## Round-limit read`.

### Decision 3: Round-limit read cells (post-failsafe torque lock & `10 s` legged idle disarm) + `MAVLink` activation
- **Option A (Recommended — matches architect recommendations):** (1) Rows `T4`/`T5` latch `FaultLatched` and call `mux.note_legged_crouch_disarm()` (`armed=false`, `seen_clean_disarm=false`) when any failsafe/disarm/VBUS crouch finishes at `TorqueOff`, so a returning companion cannot resume torque without a fresh arm cycle. (2) Legged `CommandMux` applies one `10 s` (`GROUND_IDLE_DISARM_US`) idle auto-disarm to both pre-walk and post-walk `BellyFlopPerch`, `HoldPosition`, zero-mask `LeggedJointTargets`, and non-standing `P1` crouch rest. (3) `bbnav::mavlink` `MAV_CMD_DO_SET_MODE` accepts `BellyFlopPerch` (and exempts it from the `NetworkSigned` `5 s` start clock bound as a stop command) and `HoldPosition` on `Biped`/`Quadruped`, while denying `LeggedJointTargets` and rigid velocity modes on legged domains and still denying both legged modes on rigid domains.
  - *Cost / Blast radius:* Low (`mux.rs` + `mavlink.rs`); zero extra launch state. *Forecloses:* Unattended stand-up after companion blackout or `> 10 s` perch without a fresh arm cycle. *Adopter seam:* `bbops` can command `BellyFlopPerch` on legged rigs; post-perch or post-fault resume uses the normal arm sequence.
- **Option B:** Allow returning companion torque without re-arming after failsafe crouch, or exempt post-walk `BellyFlopPerch` from `10 s` idle disarm.
  - *Cost / Blast radius:* Risks uncommanded leg snap-up after flaky link recovery and adds a second launch-tracked legged branch.

### Decision 4: `DxlUartBus` on `ARK FPV` `USART1` (`PB6`–`PB9`, `DMA1_CH6`/`DMA1_CH7`) & `PE6` disarm boundary
- **Option A (Recommended):** Implement `DxlUartBus` in `firmware/bbpilot/src/bsp/ark_h7.rs` on `USART1` (`2,000,000` bps `8N1`, `PB6` TX `DMA1_CH6`, `PB7` RX `DMA1_CH7` w/ `Pull::Up`, `PB8` `nTX_EN` active-low, `PB9` `nRX_EN` active-low, DMA buffers in `D1 AXISRAM`). Enforce break-before-make turnaround (`idle RX`: `PB8=HIGH, PB9=LOW`; `TX`: `PB9=HIGH -> PB8=LOW -> DMA TX + wait USART1 ISR.TC -> PB8=HIGH -> PB9=LOW`), plus `PB8=HIGH` tri-state in `emergency_safe_actuators()`. Spawn a decoupled `200 Hz` (`5 ms`) async task (`IDs 1..=13`, bounded per-cycle RX deadline `<= 3 ms`, ignoring `tau_ff`, reporting `trq = 0`, `vbus_mv = [0, 0]` fail-closed) **only when `vehicle_domain == Biped`**, leaving `PB6`–`PB9` free for `GPS`/`I2C1` on other domains and keeping `board.enforce_disarmed()` (`PE6` high-Z, `Torque Enable = 0`) in `main.rs`.
  - *Cost / Blast radius:* Medium (`firmware/bbpilot`); preserves `1 kHz` IMU/`< 2 ms` RC preemption budget and `Bank 1 < 0x0810_0000`. *Forecloses:* Inline `1 kHz` blocking `USART1` I/O. *Adopter seam:* Non-`Biped` vehicles keep `GPS` pins untouched; `Biped` boots disarmed (`Torque Enable = 0`) until a future bench-hardware PR lifts `enforce_disarmed()`.
- **Option B:** Poll `USART1` synchronously in the `1 kHz` loop or initialize `PB6`–`PB9` unconditionally across all domains.
  - *Cost / Blast radius:* Breaks `1 kHz` / `< 2 ms` RC latency (`~1.90 ms` bus cycle) or breaks `GPS`/`I2C1` on non-`Biped` vehicles.

## Risks / Trade-offs

- **No hardware execution yet:** `board.enforce_disarmed()` stays active; `DxlUartBus` timing (`~1.90 ms` at `2 Mbps` across 13 `XL430`s with `Return Delay Time = 5`) and `SN74LV125AN` turnaround are `modelled` and `compile-checked`, not hardware-`measured`.
- **Gate file (`Taskfile.yml`):** Adding `-p bbdxl` to `check:nostd` touches a gate file, requiring direct owner approval at proposal and final head SHA per `.agents/protocol.md` § 4.
- **Unmeasured `VBUS` on `DxlUartBus`:** `Sync Read (Addr 128, 8 B)` reads velocity + position only; `DxlUartBus` reports `vbus_mv = [0, 0]` fail-closed rather than spoofing a constant voltage.

## Migration Plan

1. Obtain direct owner approval (`Approved-by:`) on this proposal digest (gate-file change) and clear Task `1.1` hold.
2. Implement `crates/bbdxl` + boundary/`Taskfile.yml`/`THIRD_PARTY_NOTICES` updates, `bbcore::legged` + `mux.rs` + `bbnav::mavlink`, and `bbpilot` `DxlUartBus` + tests + scoped `cargo mutants` + `task verify` + cross-provider review + archive + final gate-file confirmation. Rollback: `git revert`.

## Open Questions

1. **OPEN-Q-1 (Needs owner ruling — Recommended: Decision 1 Option A):** Approve `crates/bbdxl` (`#![no_std]`, `#![forbid(unsafe_code)]`, zero-heap, `ROBOTIS-GIT/DynamixelSDK` Apache-2.0 attribution) and adding `-p bbdxl` to gate file `Taskfile.yml` `check:nostd` and `tools/check_boundary.sh`.
2. **OPEN-Q-2 (Needs owner ruling — Recommended: Decision 2 Option A):** Approve `bbcore::legged` `JointBus` trait and the single-owner-timed `T0..T9` `LeggedPostureSupervisor` transition table (including bipolar centered-stick gate `|roll|,|pitch|,|yaw| <= 0.05` and fail-closed `0 mV` unmeasured `VBUS`).
3. **OPEN-Q-3 (Needs owner ruling — Recommended: Decision 3 Option A):** Confirm the two Round-limit read cells (no companion torque resume after failsafe crouch without fresh arm; `10 s` idle auto-disarm on both pre-walk and post-walk `BellyFlopPerch` / zero-mask) and `MAV_CMD_DO_SET_MODE` accepting `BellyFlopPerch` (stop-exempt) on legged domains while keeping rigid domains denying both legged modes.
4. **OPEN-Q-4 (Needs owner ruling — Recommended: Decision 4 Option A):** Approve `DxlUartBus` on `ARK FPV` `USART1` (`PB6`–`PB9`, `DMA1_CH6`/`DMA1_CH7`, break-before-make + `ISR.TC` wait, `PB8` tri-state in `emergency_safe_actuators()`, `Biped`-only `200 Hz` spawn while keeping `board.enforce_disarmed()`).
