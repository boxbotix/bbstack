# Design: `sitl-physics-m0-2`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

- `crates/bbcore/{Cargo.toml:9-15,src/lib.rs:1-36}` compiles under `#![no_std]`, `#![forbid(unsafe_code)]`, zero `alloc`, with `bbwire`, `nalgebra` (`libm`), and `num-traits` (`libm`) already installed; `git log -S 'SitlPhysics'`, `'Wgs84Origin'`, and `'current_ned_m_s'` return empty.
- `crates/bbcore/src/{mux.rs:114-167,192-253,actuator.rs:12-90,184-255,imu.rs:56}` defines `SafeEnvelope`, `ACTUATOR_CHANNELS = 9`, `ChannelProfile::{UnipolarMotor, BipolarServo, ZeroOutput}`, and `STANDARD_GRAVITY_M_S2 = 9.806_65`.
- `crates/bbwire/src/lib.rs:24-77` defines `VehicleDomain::{Quadcopter, Rover, SurfaceBoat}` and `McuTelemetry` (`quat_wxyz`, `body_rates_rad_s`, `accel_body_m_s2`, `loop_dt_us`, `max_loop_dt_us`, `failsafe_count`, `crc_error_count`).
- `crates/bbsim/{Cargo.toml:9-13,src/lib.rs:1-6,src/fault_soak.rs:48-83,211-249,331-336}` depends on `bbcore`/`bbcrsf`/`bbwire` and hardcodes `quat_wxyz: [1.0, 0.0, 0.0, 0.0]`, `body_rates_rad_s: [0.0; 3]`, and `accel_body_m_s2: [0.0, 0.0, -9.806_65]` inside `VirtualReflexNode::step_1khz`.
- `firmware/bbpilot/src/{main.rs:126-155,bsp/ark_h7.rs:1571-1593,bsp/lucid_h7.rs:119-135}` holds `PE6` (`nARMED`) high-Z via `board.enforce_disarmed()` (`main.rs:128` `// shortcut:`) while `main.rs:147` still emits placeholder `quat_wxyz: [1.0, 0.0, 0.0, 0.0]` pending `M2.1` EKF attitude fusion.

## Goals / Non-Goals

**Goals:**
- Map `SafeEnvelope` (`DirectCrsfOverride` sticks, `CompanionTeleop`/`CompanionAutonomous` NED velocity + yaw rate, `HoldPosition`/`McuFailsafe` active braking, and `!armed` hard zeroing) into deterministic multi-domain actuation across `Quadcopter`, `Rover`, and `SurfaceBoat`.
- Deliver fixed-timestep (`dt_us`) `NaN`-free 6-DOF integration (`quat_wxyz`, `body_rates_rad_s`, `accel_body_m_s2`, NED `[x, y, z]`, `[vx, vy, vz]`), USV Fossen cross-current crab-angle divergence (`current_ned_m_s`), `f64` WGS84 ellipsoidal (`M(phi)`, `N(phi)`) `degE7`/`mm`/`cdeg` round-trip projection, and live `VirtualReflexNode` `McuTelemetry` coupling.

**Non-Goals:**
- `4 kHz` dynamic notch / bidirectional DShot motor harmonics (`Phase 3` `M3.1`/`M3.2`) and async Tokio UDP / MAVLink v2 sockets (`#23` `M1.5a`, `#24` `M1.5b`).

## Decisions

### Decision 1: Multi-Domain Outer-Loop / Mixer Seed Placement (`bbcore::mixer` `#![no_std]` vs `bbsim`-Only)
- **Option A: Implement `#![no_std]`, `#![forbid(unsafe_code)]`, zero-heap `crates/bbcore/src/mixer.rs` (`BodyFeedback`, `DomainWrench`, `DomainMixOutput`, per-domain `ActuatorConfig` profiles, and roll/pitch/steering-prioritized desaturation), consumed by `crates/bbsim/src/physics.rs`.**
  - *Cost:* ~210 LOC in `crates/bbcore/src/mixer.rs` (`0` new dependencies; checked under `thumbv7em-none-eabihf`).
  - *Blast radius:* `crates/bbcore/src/{lib.rs,mixer.rs}` and `crates/bbsim/src/physics.rs`.
  - *Forecloses:* Using `std`-only math or heap collections in the outer-loop/allocation layer.
  - *Adopter seam:* `bbsim` and `firmware/bbpilot` share one canonical `SafeEnvelope -> [f32; 9]` mixer (`Quadcopter` X-4 Ch 1–4 `UnipolarMotor`, `Rover` steer/throttle Ch 1–2 `BipolarServo`, `SurfaceBoat` port/starboard Ch 1–2 `BipolarServo`); callers passing `!armed` or non-finite feedback get exact zero wrench and `[0.0; 9]`.
- **Option B: Implement the `SafeEnvelope` kinematic mapper solely inside `crates/bbsim/src/physics.rs` (`std`) and defer `bbcore` allocation to Phase 3 (`M3.1`/`M3.3`).**
  - *Cost:* ~120 fewer LOC in `crates/bbcore`.
  - *Blast radius:* `crates/bbsim` only.
  - *Forecloses:* Sharing verified domain control allocation between SITL (`bbsim`) and MCU (`bbpilot`) per `docs/ARCHITECTURE.md:18,92-95`.
  - *Adopter seam:* Firmware callers opening `bbcore` find no mixer and must duplicate/port `bbsim` math into `#![no_std]` later.

### Decision 2: `firmware/bbpilot/src/main.rs:128` Physical `PE6` (`nARMED`) Interlock Before `M2.1` EKF Attitude
- **Option A: Keep `#22` scoped to `crates/bbcore` + `crates/bbsim`, retaining `board.enforce_disarmed()` in `firmware/bbpilot/src/main.rs:128` and narrowing its `// shortcut:` revisit trigger to `M2.1`/`M3.3` closed-loop attitude bring-up once bench hardware arrives.**
  - *Cost:* `1` existing `// shortcut:` remains in `firmware/bbpilot/src/main.rs:128`.
  - *Blast radius:* Zero MCU runtime change; `openspec/specs/firmware-bsp/spec.md:46-51` stays untouched.
  - *Forecloses:* Driving `PE6` LOW on physical `ARK FPV` hardware prior to `M2.1` EKF attitude estimation (`main.rs:147` currently has placeholder `quat_wxyz = [1, 0, 0, 0]`).
  - *Adopter seam:* Doing nothing on `bbpilot` keeps flashed hardware fail-safe disarmed while `bbcore::mixer` is already Cortex-M verified for `M2.1`/`M3.3`.
- **Option B: Wire `bbcore::mixer` -> `board.apply_actuators(safe.armed, &mix.actuators)` + `board.poll_arm_latch()` in `firmware/bbpilot/src/main.rs:128` now (gyro-rate damping + identity attitude until `M2.1`) and update `firmware-bsp/spec.md`.**
  - *Cost:* ~35 LOC in `firmware/bbpilot/src/main.rs` + `openspec/specs/firmware-bsp/spec.md` delta.
  - *Blast radius:* `firmware/bbpilot/src/main.rs` and `openspec/specs/firmware-bsp/spec.md`.
  - *Forecloses:* Safe prop-on bench RC arming before `M2.1` EKF attitude closes `Quadcopter` tilt/velocity loops.
  - *Adopter seam:* Bench operators arming `Ch 5` immediately assert `PE6` LOW (`<= 3_000 us`) and drive live PWM pulses without tilt stabilization in companion velocity modes.

### Decision 3: `VirtualReflexNode` Physics Activation Mode (`with_physics` Opt-In vs Default-On in `new`)
- **Option A: Add `VirtualReflexNode::with_physics(domain, SitlConfig)` (plus `physics()` / `physics_mut()`) while keeping `VirtualReflexNode::new(domain)` (`physics: None`) at static pose for pure wire/mux `M1.4a` fault-soak runs.**
  - *Cost:* `Option<SitlVehicle>` branch (`~15` LOC) in `crates/bbsim/src/fault_soak.rs:48-249`.
  - *Blast radius:* Zero change to existing `M1.4a` `run_fault_campaign` wire bytes or timing.
  - *Forecloses:* Implicit 6-DOF integration when callers construct `VirtualReflexNode::new(domain)` instead of `with_physics`.
  - *Adopter seam:* Existing `fault_soak` callers see identical behavior if they do nothing; SITL runners (`#24`, `#25`) call `VirtualReflexNode::with_physics(...)` to stream live pose, rates, specific-force accel, and WGS84 state.
- **Option B: Enable default `SitlVehicle` inside `VirtualReflexNode::new(domain)` (with `without_physics(domain)` opt-out) so `run_fault_campaign` (`100,000` ticks) steps 6-DOF physics on every tick.**
  - *Cost:* ~2–5 ms extra CPU in `run_fault_campaign`; changes `McuTelemetry` float varint lengths in `M1.4a` soak streams.
  - *Blast radius:* All `VirtualReflexNode::new` callers in `crates/bbsim/src/fault_soak.rs`.
  - *Forecloses:* Isolating pure `bbwire`/`CommandMux` byte-level fault tests from vehicle dynamics state by default.
  - *Adopter seam:* Every `VirtualReflexNode` caller automatically gets live physics telemetry without changing constructor calls.

## Risks / Trade-offs

- **[Risk] `f32` precision loss (~`5.3 cm` ULP at mid-latitudes) corrupting `1e-7 deg` (`1.11 cm`) WGS84 coordinates** -> Mitigation: Compute WGS84 meridional `M(phi)` and prime-vertical `N(phi)` ellipsoidal local-tangent projections in `f64` (`lat_deg_e7: i32`, `lon_deg_e7: i32`, `alt_mm: i32`, `hdg_cdeg: u16`) while keeping inner vehicle dynamics in deterministic `f32`.
- **[Risk] Specific-force accelerometer convention mismatch with `bbcore::imu` / `McuTelemetry`** -> Mitigation: Emit body-FRD proper acceleration `a_meas_body = R_nb^T * (a_ned - [0, 0, g])` so level stationary rest reads `[0.0, 0.0, -9.806_65]` matching `fault_soak.rs:232` and `main.rs:138`.
- **[Risk] Oversized `dt_us` or extreme `f32::MAX`/`NaN` inputs destabilizing explicit Euler/RK steps** -> Mitigation: Clamp integration `dt_s` to `[0.0, MAX_PHYSICS_DT_S]` (`0.05 s`) or substep bounded `1 ms` slices, sanitize non-finite inputs to zero actuation, and re-normalize unit quaternions every step.

## Migration Plan

1. Obtain owner `Approved-by:` digest on `sitl-physics-m0-2` (`proposal.md` + `design.md`) with rulings on `OPEN-Q-1..3`, clearing task `1.1` hold in `tasks.md`.
2. Implement the multi-domain mixer seed and `crates/bbsim/src/physics.rs` + `VirtualReflexNode` coupling with independent-oracle unit/property tests (`// spec:` cited) and `0`-survivor scoped `cargo mutants` runs.
3. Archive `sitl-physics-m0-2`, pass `task verify`, and request cross-provider review on the PR.

## Open Questions

- **OPEN-Q-1 (Needs Owner Ruling — Decision 1):** Approve **Option A** (shared `#![no_std]` `crates/bbcore/src/mixer.rs` consumed by `bbsim`) or **Option B** (`bbsim`-only kinematic mapper, deferring `bbcore` mixer to `M3.1`)?
- **OPEN-Q-2 (Needs Owner Ruling — Decision 2):** Approve **Option A** (keep `firmware/bbpilot/src/main.rs:128` `PE6` `nARMED` interlocked high-Z until bench hardware + `M2.1` EKF attitude arrive) or **Option B** (wire `bbcore::mixer` -> `board.apply_actuators` in `bbpilot` now)?
- **OPEN-Q-3 (Needs Owner Ruling — Decision 3):** Approve **Option A** (`VirtualReflexNode::with_physics` opt-in, preserving exact `M1.4a` `VirtualReflexNode::new` static-pose behavior) or **Option B** (default-on physics inside `VirtualReflexNode::new`)?
