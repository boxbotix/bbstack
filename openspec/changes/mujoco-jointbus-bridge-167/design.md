# Design: MuJoCo External Multibody `JointBus` Stepper Bridge onto `VirtualReflexNode`

## Context

Inventory opened this session (`origin/main` at `1940b2a`, merged into `agy/mujoco-jointbus-bridge-167`; `#31`, `#41`, `#163`, `#164`, `#165`, `#90`, `docs/ARCHITECTURE.md` §§4–5, Tier-1 Apache-2.0 `mjbots/moteus` & `ROBOTIS-GIT/DynamixelSDK`):

- `crates/bbcore/src/legged.rs:14-154,183-348,605-859` & `crates/bbcore/src/reflex.rs:58-97`: `#![no_std]` `JointBus` trait, `JointOutputMode`, `JointAxisTarget`, `JointBusCommand`, `JointBusTelemetry`, `LeggedSupervisorConfig`, `LeggedPostureSupervisor` (`700 ms` `P1_CROUCH_SAFE` cosine ramp, rows `T0..T9`), and `step_inputs_with_legged`.
- `crates/bbdxl/Cargo.toml:1-10` & `crates/bbdxl/src/lib.rs:67-80,155-176`: zero-dep `XL430-W250-T` tick helpers (`0..=4095`, `2048 = 0 rad`, `xl430_rad_to_ticks`, `xl430_ticks_to_rad`).
- `Cargo.toml:25-33`, `crates/bbwire/Cargo.toml:1-13`, `crates/bbwire/src/lib.rs:64-85,403-491`, `crates/bbwire/src/trunk.rs:699-731`: workspace `crc` (`3.4`, `CRC_32_ISCSI`), Wire v7 `LeggedJointTargets`/`JointTelemetry::from_physical`, and `McuTrunkEndpoint::encode_joint_telemetry`.
- `crates/bbsim/Cargo.toml:1-16`, `src/lib.rs:1-12`, `src/reflex_node.rs:43-128,250-427`, `src/main.rs:9-33`: `VirtualReflexNode` already runs `step_inputs_with_legged` and `250 Hz` `McuTelemetry`, but lacks a `JointBus` plant seam, custom `LeggedSupervisorConfig`, `200 Hz` `McuFrame::JointTelemetry` TX, and plant-sourced base IMU.
- `crates/bbpolicy/src/lib.rs:1-155`, `crates/bbnav/src/policy.rs:30-400`, `crates/bbnav/src/trunk.rs:29-31`, `crates/bbnav/tests/closed_loop.rs:1-193`: `50 Hz` `PolicyRunner` (`mlp_4dof.onnx`) + `PolicySupervisor` (`50 ms` budget on `tokio::time::Instant`) consuming `McuTelemetry` + `JointTelemetry`.

## Goals / Non-Goals

- **Goals:** Couple `VirtualReflexNode` to a `200 Hz` `JointBus` plant (`XL430` & `moteus` conventions) and a packed lockstep loopback-UDP stepper contract (`UdpJointPlant`) for external `MuJoCo`/`MJX` runners with zero C/Python build deps, plus simulated joint-tracking and companion-loss integration tests.
- **Non-Goals:** Multi-contact physics or walking dynamics in Rust, Python/C/MuJoCo build deps in `cargo test`, safety-path or gate-file edits, wire-tunable actuator parameters, or `bbsim mcu --pty` CLI flags (`#168`).

## Decisions

### Decision 1: Single `JointBus` Read Path & `200 Hz` `VirtualReflexNode` Coupling (`crates/bbsim`)
- **Option A (Recommended):** Define `PlantImuState`, `JointPlantError`, and `pub trait JointPlant: bbcore::JointBus<Error = JointPlantError> + Send` (`fn step_plant(&mut self, now_us: u64, dt_us: u64) -> Result<PlantImuState, JointPlantError>`) in `crates/bbsim/src/joint_plant.rs` (no duplicate feedback struct or unconsumed fault counter). Add `VirtualReflexNode::with_joint_plant(domain, rc_policy, supervisor_config, plant: Box<dyn JointPlant>) -> Result<Self, JointPlantError>` validating `supervisor_config.domain() == domain` on legged domains. At each fifth `1 kHz` tick (`(self.tick % 5) == 0`, `dt_us` clamped to `MAX_TOTAL_STEP_US`): write the command via `JointBus::write_command`, advance the plant and obtain base IMU state via `step_plant`, then read the joint snapshot through `JointBus::read_telemetry` and queue `McuFrame::JointTelemetry` (drained in `poll_companion_tx` after `Pong`/`Hello`/`McuTelemetry`). On any failure (write, step, read, or wire quantization), discard pending joint TX, mark IMU unreadable (`read_ok = false`), and supply `JointBusTelemetry::empty()` (`vbus_mv = [0, 0]`) to the supervisor: from `Standing` or `CompanionActive`, the next `1 kHz` tick latches low VBUS (Row `T1`) and starts a locked `700 ms` crouch from `last_commanded_pos` (absent measurements) before disarming (this does not guarantee an immediate torque cut at a disconnected peer); from `ArmedIdle`, Row `T2` disarms on the next tick.
  - *Cost / Blast radius:* Low (`crates/bbsim` only). *Forecloses:* Running `SitlVehicle` and `JointPlant` on one node. *Adopter seam:* Rigid constructors (`new`/`with_physics`) are unchanged; legged callers attach a `JointPlant` via `with_joint_plant`.
- **Option B:** Return joint telemetry from `step_plant` alongside `JointBus::read_telemetry` and add diagnostic fault counters.
  - *Cost / Blast radius:* Duplicates `JointBus::read_telemetry` and adds unconsumed state.

### Decision 2: Fixed Actuator Model Conventions & Deterministic Runner Fixture
- **Option A (Recommended):** Reuse workspace `bbdxl` in `crates/bbsim/Cargo.toml`. Export only `ActuatorModel::{Xl430PositionServo = 0, MoteusFocImpedance = 1}` and the fixed model conventions every external runner must implement (the wire carries the model tag only, never tuning parameters):
  - `Xl430PositionServo (0)`: `UdpJointPlant` quantizes `pos_rad` via `bbdxl::xl430_rad_to_ticks` / `xl430_ticks_to_rad` (failing closed to `TorqueOff` on invalid goals) and zeroes `vel_rad_s`, `tau_ff_nm`, `kp_scale`, and `kd_scale` before sending; the runner ignores `vel_rad_s`, `tau_ff_nm`, `kp_scale`, and `kd_scale`, applies its fixed servo PID/torque/speed limits (`TorqueOff` -> `0 N·m`), and `UdpJointPlant` forces decoded `trq_nm = [0.0; 16]`.
  - `MoteusFocImpedance (1)`: the runner evaluates `30 kHz` inner FOC PD+torque impedance (`tau = clamp(kp_base * kp_scale * (q_des - q) + kd_base * kd_scale * (dq_des - dq) + tau_ff_nm, ±max_torque_nm)`, `0.0` in `TorqueOff`) using its fixed robot model `kp_base`/`kd_base`/`max_torque_nm`, reporting applied `trq_nm` and dual-rail `vbus_mv`.
  - Provide one minimal deterministic runner fixture (e.g. `JointActuatorFixture` used by the loopback mock runner and unit tests) implementing both actuator calculations (`1.4 N·m` / `6.0 rad/s` XL430; `40 N·m/rad`, `1.5 N·m·s/rad`, `18 N·m`, `30 kHz` / `150` substeps per `5 ms` moteus) without exposing a second public `LocalJointPlant` or configurable injection API.
  - *Cost / Blast radius:* Low (`crates/bbsim`). *Forecloses:* Runtime-tunable actuator parameters over the UDP wire. *Adopter seam:* Bridge callers use `UdpJointPlant` + `ActuatorModel`; external runners implement the two fixed conventions.
- **Option B:** Export a second public `LocalJointPlant` with a configurable parameter/injection API or ship tuning gains in every UDP request.
  - *Cost / Blast radius:* Unneeded second public plant surface (only mock runner calls local dynamics) and bloated wire schema.

### Decision 3: Packed Lockstep Loopback-UDP Wire Contract (`crates/bbsim/src/mujoco_udp.rs`)
- **Option A (Recommended):** Add workspace `crc.workspace = true` (`crc::Crc::<u32>::new(&crc::CRC_32_ISCSI)`) in production, keeping bitwise `0x82F6_3B78` `CRC-32C` solely as the independent test oracle. Enforce loopback-only (`is_loopback()`) bind and peer addresses (`#41`). Exchange packed little-endian datagrams with zero padding:
  - `StepRequest` (`357 B`, `CRC-32C` over `0..353`): `0..4` magic `b"BBMJ"`, `4` version `u8=1`, `5` `actuator_model` `u8` (`0=Xl430`, `1=Moteus`), `6` `mode` `u8` (`0=TorqueOff`, `1=ImpedanceControl`), `7..15` `step_seq: u64` (`1..`), `15..23` `now_us: u64`, `23..31` `dt_us: u64`, `31..33` `active_mask: u16` (bit `i` = joint `i`), `33..97` `pos_rad: [f32; 16]` (`rad`), `97..161` `vel_rad_s: [f32; 16]` (`rad/s`), `161..225` `tau_ff_nm: [f32; 16]` (`N·m`), `225..289` `kp_scale: [f32; 16]`, `289..353` `kd_scale: [f32; 16]`, `353..357` `crc32c: u32`.
  - `StepResponse` (`300 B`, `CRC-32C` over `0..296`): `0..4` magic `b"BBMR"`, `4` version `u8=1`, `5` `imu_read_ok` `u8` (`0|1`), `6..8` `active_mask: u16`, `8..16` `step_seq: u64`, `16..24` `sim_time_us: u64`, `24..40` `quat_wxyz: [f32; 4]` (FRD, `norm_sq >= 2^-20` when `imu_read_ok==1`), `40..52` `body_rates_rad_s: [f32; 3]` (FRD `rad/s`), `52..64` `accel_body_m_s2: [f32; 3]` (FRD proper `m/s²`), `64..68` `imu_temp_c: f32` (`°C`), `68..132` `pos_rad: [f32; 16]` (`rad`, `±2π`), `132..196` `vel_rad_s: [f32; 16]` (`rad/s`, `±60`), `196..260` `trq_nm: [f32; 16]` (`N·m`, `±60`), `260..264` `vbus_mv: [u16; 2]` (`mV`), `264..280` `temp_c: [i8; 16]` (`°C`), `280..296` `fault: [u8; 16]`, `296..300` `crc32c: u32`.
  - Track `confirmed_sim_time_us: u64` (starts `0`), expecting `response.sim_time_us == confirmed_sim_time_us.checked_add(dt_us)` on each step (advancing only on accepted response) and rejecting a matching `step_seq` with wrong `sim_time_us`. Drain stale `step_seq < expected` within `step_timeout`; fail closed (`JointPlantError`) on timeout, wrong peer, length/magic/version/enum/CRC mismatch, future `step_seq`, wrong `sim_time_us`, non-finite/out-of-range joints, or invalid IMU when `imu_read_ok==1`.
  - *Cost / Blast radius:* Low (`crates/bbsim`, zero new external deps). *Forecloses:* Unauthenticated remote UDP stepping. *Adopter seam:* Python runners use `<4sBBBQQQH80fI` (`357 B`) and `<4sBBHQQ59f2H16b16BI` (`300 B`) on `127.0.0.1`.
- **Option B:** Unpacked/padded `360 B` framing, bespoke production CRC, or omitting `sim_time_us` verification.
  - *Cost / Blast radius:* Ambiguous padding, duplicated CRC code, and inability to detect a runner that did not advance by `dt_us`.

### Decision 4: Simulated Joint-Tracking & Companion-Loss Integration Test (Off-Cycle Aware, No CLI Change)
- **Option A (Recommended):** Add `crates/bbnav/tests/mujoco_jointbus.rs` verifying simulated joint tracking and companion-loss recovery (`50 Hz` `bbpolicy::PolicyRunner` `mlp_4dof.onnx` + `bbnav::PolicySupervisor` -> `bbnav::trunk` `bbwire` over `tokio::io::duplex` -> `VirtualReflexNode` `1 kHz` mux + `LeggedPostureSupervisor` + `200 Hz` `UdpJointPlant` <-> loopback `127.0.0.1:0` mock runner thread) for `Biped`/`XL430` and `Quadruped`/`moteus`: clock lock, arming, active `50 Hz` joint tracking, companion kill (including an explicit off-cycle onset where the `201 ms` timeout lands between scheduled `200 Hz` bus ticks), `700 ms` `P1_CROUCH_SAFE` cosine ramp, asserting supervisor requests `TorqueOff` and disarm at `crouch_start + 700 ms`, asserting the plant receives `TorqueOff` on the first scheduled bus cycle at or after that tick (`0–4 ms` later at `1 kHz`), and verifying post-fault companion restart refusal without a fresh arm cycle. Keep `bbsim mcu --pty` CLI untouched (`#168`).
  - *Cost / Blast radius:* Low (test file only). *Forecloses:* `--mujoco-udp` CLI flags in `#167`. *Adopter seam:* `cargo test --workspace` verifies end-to-end joint tracking and companion-loss behavior with zero external tools.
- **Option B:** Add `bbsim mcu --pty` CLI flags or assert same-tick plant `TorqueOff` delivery on `crouch_start + 700 ms`.
  - *Cost / Blast radius:* Unrequested CLI surface and brittle/false timing assertion when crouch onset falls off the `5 ms` bus phase.

## Risks / Trade-offs

- **External runner interop & physical motion unverified in CI:** CI verifies packed byte parity (`357 B`/`300 B`), `sim_time_us` lockstep, and simulated joint tracking/companion-loss via an in-process loopback UDP mock runner; real `MuJoCo`/`MJX` contact dynamics and walking remain unverified until a live runner attaches.
- **Disconnected peer during fault:** When the external runner drops out while `Standing`/`CompanionActive`, the supervisor latches low VBUS on the next tick and starts a locked crouch from `last_commanded_pos`, which cannot guarantee an immediate torque cut at an unreachable peer.

## Migration Plan

1. Obtain approval (`Judged-by:` under `hold_my_beer: true` or owner `Approved-by:`, zero gate files) on this refreshed digest and clear Task `1.1` hold.
2. Implement `joint_plant.rs`, `reflex_node.rs`, `mujoco_udp.rs`, and `crates/bbnav/tests/mujoco_jointbus.rs`, run scoped `cargo mutants -p bbsim` and `task verify`, pass CI + independent cross-provider review, and archive. Rollback: `git revert`.

## Open Questions

1. **OPEN-Q-1 (Needs owner ruling — Recommended: Decision 1 Option A):** Approve single-path `JointBus::write_command -> JointPlant::step_plant -> JointBus::read_telemetry` at `200 Hz` in `VirtualReflexNode::with_joint_plant` and the exact post-failure low-VBUS crouch behavior.
2. **OPEN-Q-2 (Needs owner ruling — Recommended: Decision 2 Option A):** Approve fixed wire model conventions (`Xl430PositionServo = 0`, `MoteusFocImpedance = 1`, no tunings on wire) and the minimal deterministic runner fixture without a second public `LocalJointPlant` API.
3. **OPEN-Q-3 (Needs owner ruling — Recommended: Decision 3 Option A):** Approve the packed `357 B` (`BBMJ`) / `300 B` (`BBMR`) loopback-only UDP contract with `crc::CRC_32_ISCSI` in production and strict `sim_time_us == confirmed_sim_time_us + dt_us` validation.
4. **OPEN-Q-4 (Needs owner ruling — Recommended: Decision 4 Option A):** Approve simulated joint-tracking and companion-loss tests (including off-cycle onset and `0–4 ms` post-`700 ms` bus-cycle `TorqueOff` assertion) in `crates/bbnav/tests/mujoco_jointbus.rs`, deferring `bbsim mcu --pty` CLI flags to `#168`.
