# Design: `failsafe-policy-31-32`

Architect: `gemini` (`gemini-4-carbon`, `low`)

## Context

- `crates/bbcore/src/mux.rs:778-793,845-849` sets `self.armed = false` whenever CRSF reports `link_quality == 0`, non-finite axes, or age `> 150_000 us` (`CRSF_TIMEOUT_US`), cutting motors mid-mission (`#31`) and requiring an arm-switch cycle on reconnect even if the vehicle was airborne.
- `crates/bbcore/src/mux.rs:795-807,851-884,919-925` arms on `arm_switch_active: false -> true` at neutral propulsion (`<= 0.05`) even when `!rc.override_switch_active` and no companion command is fresh (`#32`), has no launch/airborne latch or `10 s` ground auto-disarm, and cuts `self.armed = false` immediately on `AutonomousAction::Disarm` (`mux.rs:919-925`).
- `crates/bbcore/src/mux.rs:395-397,504-550` and `crates/bbcore/src/mixer.rs:29,271-302,350-351,449-558` define only `FailsafeAction::HoldPosition`, routing `P4` (`McuFailsafe`) to `mix_velocity(..., VelocitySetpoint::ZERO, feedback)`, which commands `QUAD_HOVER_THROTTLE_NORM` (`0.50`) on `Quadcopter` (`#32`) and cross-current thruster weathervaning on `SurfaceBoat`.
- `crates/bbcore/src/param.rs:83-100,138-202` stores `rc_receiver_mode` at `buf[40]` with `buf[41..48]` zero-reserved (`0x00` in existing `BBPM` v1 records) and exposes zero trunk write path; `firmware/bbpilot/src/main.rs:76-77,129` constructs `CommandMux::for_domain(domain)` while `board.enforce_disarmed()` keeps bench outputs disarmed.
- Downstream callers/tests: `crates/bbcrsf/src/ghst.rs:1556,1754-1780`, `crates/bbcrsf/src/rc_link.rs:912,1167,1395-1431`, `crates/bbsim/src/fault_soak.rs:74,446-483,690-760`, `crates/bbsim/src/physics.rs:1069,1263,1786`, `crates/bbnav/src/soak.rs:117-130,193-203,262-269`, and `crates/bbnav/src/mavlink.rs:2004-2006,4971,5126-5136`.

## Goals / Non-Goals

**Goals:**
- Encode `#31` and `#32` owner rulings in `bbcore` (`param`, `mux`, `mixer`) and `bbpilot` with zero `crates/bbwire` changes (`modelled` in host tests/SITL, `compile-checked` on Cortex-M).
- Guarantee on-ground `P4` disarms immediately, pre-arm rejects arming without an active command source, RC loss never disarms directly, RC `arm=false` always vetoes/disarms, and airborne `P4` / remote disarm executes bounded domain failsafe actions ending in disarm.

**Non-Goals:**
- Adding the one-shot `bbwire` `ArmRequest` wire frame or `bbnav::mavlink` `ARM_DISARM` handler (sequenced with/after `#34` per `#30` and `#31`), `#35` (`bbnav::trunk` producer timestamps), or M2.1 EKF position-hold landing.

## Decisions

### Decision 1: Provisioning `RcPolicy` & `bbcore` Network-Arm Precondition Seam Ahead of `#34` (`OPEN-Q-1`)
- **Option A: Persist `RcPolicy::{Required = 0, Optional = 1}` at `ParamBlock` byte `buf[41]` AND ship `CommandMux::request_network_arm(rx_us, NetworkArmRequest)` in `bbcore` now (zero `bbwire` changes).** `NetworkArmRequest { seq, timestamp_us, clock_locked, vehicle_stationary }` enforces all five `#31` preconditions (`RcPolicy::Optional` with no fresh RC `arm=false` veto, fresh companion heartbeat + `clock_locked`, `Disarmed` command seen since boot/last disarm, fresh neutral `HoldPosition` or zero-velocity setpoint, `vehicle_stationary && !has_launched`, and one-shot `seq` + `<= 200 ms` freshness).
  - *Cost:* ~95 LOC across `crates/bbcore/src/{param.rs,mux.rs}` and `firmware/bbpilot/src/main.rs`.
  - *Blast radius:* `bbcore`, `bbpilot` (`crates/bbwire` untouched).
  - *Forecloses:* Postponing `bbcore` network-arm precondition design; `#34`'s wire `ArmRequest` must supply `(seq, timestamp_us)`.
  - *Adopter seam:* `bbpilot` passes `board.params().rc_policy` to `CommandMux`; `#34` forwards wire `ArmRequest` straight into `mux.request_network_arm` without reopening `mux.rs`; callers doing nothing default to `RcPolicy::Required` and reject network arming.
- **Option B: Persist `RcPolicy` at `buf[41]` and implement RC-loss retention + RC veto now, deferring `CommandMux::request_network_arm` to `#34`.**
  - *Cost:* ~45 LOC across `crates/bbcore/src/{param.rs,mux.rs}` and `firmware/bbpilot/src/main.rs`.
  - *Blast radius:* Smaller `mux.rs` diff now, but reopens `mux.rs` in a second `safety-path.md` design cycle during/after `#34`.
  - *Forecloses:* Auditing and mutation-testing all `#31` `CommandMux` arming invariants in a single slice.
  - *Adopter seam:* `RcPolicy::Optional` retains companion authority across RC loss after bench RC arming, while headless arming waits for `#34`; callers doing nothing default to `RcPolicy::Required`.

### Decision 2: Pre-EKF Launch Latch, On-Ground Quad Hover Suppression & `10 s` Auto-Disarm (`OPEN-Q-2`)
- **Option A: Domain-aware launch-intent dwell (`LAUNCH_DWELL_US = 500_000`, `GROUND_IDLE_DISARM_US = 10_000_000`) + on-ground neutral idle envelope.** `has_launched` latches after `500 ms` of active launch demand (`Quadcopter`: manual `throttle_norm > 0.25` or companion climb `vz_m_s < -0.05` or horizontal speed `> 0.05 m/s`; `Rover`/`SurfaceBoat`: non-idle manual propulsion `> 0.05` or companion planar speed `> 0.05 m/s` or `|yaw_rate| > 0.05 rad/s`), with `CommandMux::note_touchdown()` clearing it when contact feedback exists. While `armed && !has_launched`, `HoldPosition` / zero-velocity companion commands emit `SafeAutonomousDemand::GroundIdle` (zero collective quad thrust instead of `0.50` hover), and exceeding `10 s` without latching `has_launched` auto-disarms.
  - *Cost:* ~85 LOC across `mux.rs` and `mixer.rs`.
  - *Blast radius:* `crates/bbcore/src/{mux.rs,mixer.rs}`, `crates/bbsim/src/fault_soak.rs`, `crates/bbnav/src/{soak.rs,mavlink.rs}`.
  - *Forecloses:* Treating stationary on-ground `HoldPosition` as immediate hover thrust before a climb/motion command is issued.
  - *Adopter seam:* Companion planners must command `vz_m_s < -0.05` (or horizontal velocity) within `10 s` of arming to take off rather than relying on `HoldPosition` hover bias; callers doing nothing stay safely at ground idle and auto-disarm at `10 s`.
- **Option B: Latch `has_launched` after `500 ms` of any non-idle RC throttle (`> 0.05`) or any non-`Disarm` companion mode (including `HoldPosition`), leaving `mixer.rs` `HoldPosition` (`0.50` quad hover) unchanged.**
  - *Cost:* ~45 LOC in `mux.rs` only.
  - *Blast radius:* `crates/bbcore/src/mux.rs`, `crates/bbnav/src/soak.rs`.
  - *Forecloses:* Safe on-ground companion `HoldPosition` staging on real quads whose hover throttle is `< 0.50` (they lift off on tick 1 and defeat the `10 s` ground auto-disarm after `0.5 s`).
  - *Adopter seam:* Existing `SafeAutonomousDemand` arms compile unchanged, but any quad armed under `HoldPosition` immediately spins `50%` thrust.

### Decision 3: Domain `P4` `FailsafeAction` Variants, Mixer Allocation & Timed Disarm (`OPEN-Q-3`)
- **Option A: Replace `FailsafeAction::HoldPosition` with `{Disarm, LevelDescent, SurfaceBrake, ZeroThrust}` using fixed compile-time domain constants (`QUAD_DESCENT_THROTTLE_NORM = 0.35` with tilt boost capped at `0.45`, timeouts `30 s` Quad / `2 s` Rover / `1 s` Boat), keeping `SafeAutonomousDemand::HoldPosition` for `P3`.** `mix_quadcopter` handles `LevelDescent` purely from `quat_wxyz` + `body_rates_rad_s` (`roll_sp = 0`, `pitch_sp = 0`, `yaw_rate_sp = 0`, never reading `vel_ned_m_s`); `Rover` runs zero-speed braking for `2 s` then disarms; `SurfaceBoat` outputs `[0.0; 9]` thrust for `1 s` then disarms; `!has_launched` immediately emits `Disarm`.
  - *Cost:* ~90 LOC across `mux.rs`, `mixer.rs`, and `bbsim`/`bbnav` tests.
  - *Blast radius:* `crates/bbcore/src/{lib.rs,mux.rs,mixer.rs}`, `crates/bbsim/src/{physics.rs,fault_soak.rs}`, `crates/bbnav/src/{soak.rs,mavlink.rs}`.
  - *Forecloses:* Selecting estimator-dependent `HoldPosition` inside `P4` before M2.1 EKF lands.
  - *Adopter seam:* Exhaustive matches on `FailsafeAction` update from `HoldPosition` to `{Disarm, LevelDescent, SurfaceBrake, ZeroThrust}`; `physics.rs:1069` tests cross-current station-keeping via `SafeAutonomousDemand::HoldPosition`; callers doing nothing fail to compile cleanly at `FailsafeAction::HoldPosition`.
- **Option B: Keep `FailsafeAction::HoldPosition` alongside `{Disarm, LevelDescent, SurfaceBrake, ZeroThrust}` with a `ParamBlock` surface failsafe-mode byte.**
  - *Cost:* ~125 LOC across `param.rs`, `mux.rs`, `mixer.rs`.
  - *Blast radius:* `bbcore`, `bbpilot`, `bbsim`, `bbnav` (consumes a second `ParamBlock` byte ahead of `#38`).
  - *Forecloses:* Compile-time guarantee that pre-EKF `P4` never enters velocity-feedback `HoldPosition` on hardware where `vel_ned_m_s == [0; 3]`.
  - *Adopter seam:* Existing `FailsafeAction::HoldPosition` test sites compile unchanged, but operators could configure an unbacked `HoldPosition` failsafe before M2.1.

## Risks / Trade-offs

- **[Risk] Pre-lock `bbnav soak` arms on tick 1 before `ClockSync` locks (`crates/bbnav/src/soak.rs:193`)** -> Mitigation: Hold `arm_switch_active = false` in `SimulatedMcuEndpoint` until the first valid companion command arrives, exercising the new `#32` active-command-source arm gate realistically.
- **[Risk] Repeated `CompanionMode::Disarmed` frames while airborne (`mux.rs:919-925`)** -> Mitigation: While `armed && has_launched`, `AutonomousAction::Disarm` enters/maintains timed `P4` (`LevelDescent` / `SurfaceBrake` / `ZeroThrust`) without resetting the `P4` countdown on subsequent 50 Hz `Disarmed` packets, while physical RC `arm_switch_active == false` remains an immediate motor kill.

## Migration Plan

1. Obtain owner rulings on `OPEN-Q-1..3` and `Approved-by:` `sha256` digest in `proposal.md` and `design.md`.
2. Implement `RcPolicy` in `ParamBlock`, `CommandMux` `#31/#32` state machine, and `mixer.rs` `FailsafeAction` allocation; wire `board.params().rc_policy` in `firmware/bbpilot/src/main.rs`.
3. Update `bbcrsf`, `bbsim`, and `bbnav` tests, add `// spec:` independent-oracle tests, run scoped `cargo mutants` (`0` survivors), archive `failsafe-policy-31-32`, and pass `task verify`.

## Open Questions

- **OPEN-Q-1 (Needs Owner Ruling — Decision 1 `bbcore` Network-Arm Seam):** Choose **Option A** (ship `ParamBlock.rc_policy` + `CommandMux::request_network_arm` preconditions in `bbcore` now, zero `bbwire` edits) or **Option B** (ship `ParamBlock.rc_policy` + RC-loss retention/veto now, defer `request_network_arm` to `#34`)?
- **OPEN-Q-2 (Needs Owner Ruling — Decision 2 Launch Latch & Ground Idle):** Choose **Option A** (`500 ms` domain launch-intent dwell + on-ground `GroundIdle` suppressing `0.50` quad hover until climb/motion is commanded + `10 s` auto-disarm) or **Option B** (`500 ms` timer on any non-`Disarm` command, keeping `0.50` `HoldPosition` quad thrust on the ground)?
- **OPEN-Q-3 (Needs Owner Ruling — Decision 3 `FailsafeAction` Set & Timeouts):** Choose **Option A** (replace `FailsafeAction::HoldPosition` with `{Disarm, LevelDescent, SurfaceBrake, ZeroThrust}` at `0.35` quad descent thrust and `30 s` / `2 s` / `1 s` timeouts) or **Option B** (retain `FailsafeAction::HoldPosition` + extra `ParamBlock` override byte)?
