# Design: 50 Hz tract-onnx True-Joint-Space Policy Runner (`#165`)

## Context
- `Cargo.toml:1-14`: Host workspace (`edition = "2024"`, `Apache-2.0 OR MIT`) currently lists `bbcore`, `bbdrv`, `bbwire`, `bbcrsf`, `bbnav`, `bblink`, `bbsim`; `PROVENANCE.md:13` permits `sonos/tract` (`Apache-2.0 OR MIT`) for `bbpolicy`.
- `crates/bbwire/src/lib.rs:58-77,133-168,193-250,412-526`: Wire v6 defines `MAX_JOINTS = 16`, `VehicleDomain::{Biped, Quadruped}`, `CompanionMode::LeggedJointTargets`, `McuFrame::JointTelemetry`, and strict finite/range quantizers (`±2π rad`, `±60 rad/s`, `±60 N·m`, `kp/kd` `0..=2.0`).
- `crates/bbcore/src/imu.rs:64-73`, `crates/bbcore/src/mixer.rs:101,277-289,388-404`, `crates/bbcore/src/mux.rs:15-16`: Wire `quat_wxyz` is aerospace ZYX FRD->NED (`QUAT_NORM_MIN_SQ = 2^-20`), `body_rates_rad_s` is FRD (`+X` fwd, `+Y` right, `+Z` down), `COMPANION_TIMEOUT_US = 200_000`, `TELEOP_DEADMAN_US = 300_000`.
- `crates/bbnav/src/trunk.rs:97-288,410-486,638-687,1039-1054,1227-1237,1318-1391`: `CompanionTrunkCore` decodes `McuFrame::JointTelemetry` into `latest_joint_telemetry` (cleared on boot invalidation) but does not stamp `latest_joint_telemetry_rx_companion_us` or expose `joint_telemetry` atomically in `TrunkStateObservation`. `TrunkCommandHandle` stages boot-bound commands via `set_command_mode_for_boot` and clears via `clear_command_mode`.
- `crates/bbnav/src/mcap_log.rs:34-41,377-410,444-490,555-635,775-805`, `crates/bbnav/src/main.rs:76-165`: Single non-blocking `broadcast::Sender<TrunkTapEvent>` feeds both `McapRecorder` and read-only `FoxgloveLive` across 4 JSON+`jsonschema` channels; `run_trunk_session` completes all fallible setup before creating the `.mcap` file.
- `crates/bbnav/src/mavlink_udp.rs:95-145`: Reference pattern for a `20 ms` (`50 Hz`) `TrunkCommandHandle` producer using `observe_state()` + `boot_session_epoch`.
- `Taskfile.yml:1-92`: Workspace `fmt`, `clippy`, `test`, and `ateam test-spec` automatically cover new workspace members; zero gate-file edits needed.

## Goals / Non-Goals
- **Goals:** Deterministic pure-Rust `bbpolicy` (`tract-onnx`, `#![forbid(unsafe_code)]`), finite/freshness-checked true-joint observation assembly (`1..=16` active joints), `50 Hz` `bbnav` `LeggedJointTargets` producer failing closed without altering MCU mux behavior, `/policy/observation` + `/policy/action` `.mcap`/Foxglove channels, golden `.onnx` parity test vs independent Rust oracle, scoped `cargo mutants`.
- **Non-Goals:** Changing `bbcore::CommandMux`/`firmware/bbpilot`, `#164` `DxlUartBus`/`P1_CROUCH_SAFE`, `#167` `MuJoCo` `bbsim` bridge, `#168` `bblink` IPC wiring, hardware bench timing claims.

## Decisions

### Decision 1 (`OPEN-Q-1`): Observation layout, body frame (`FRD` vs `FLU`), and `active_mask` packing
- **Option 1A (Recommended):** Pack active bits of `active_mask` in ascending bit order (`N = active_mask.count_ones()`, `1 <= N <= 16`) into `[1, 9 + 3*N]`: `[g_body(3), body_rates(3), cmd_twist(3), q_delta(N), dq(N), prev_action(N)]`. Require explicit `obs_frame: ObsFrame` (`Frd` or `Flu`) in `PolicyConfig`: `Frd` projects `R(q)^T [0, 0, +1]` and preserves FRD gyro/twist; `Flu` applies `diag(+1, -1, -1)` to gravity (`[0, 0, -1]` level), gyro, and `[+vx, -vy, -yaw_rate]`. Reject non-finite inputs or `quat` `norm_sq < 2^-20` (never silently default to identity), missing `active_mask` coverage, or non-zero active `JointTelemetry.fault[i]`.
  - *Cost / blast radius:* Low (~60 LOC in `bbpolicy`); isolated to new crate.
  - *Forecloses:* Implicit undocumented frame assumptions; requires explicit `obs_frame` in `PolicyConfig`.
- **Option 1B:** Fixed padded `[1, 57] -> [1, 16]` tensors in FRD only.
  - *Cost / blast radius:* Forces 12-DoF quadruped / 13-DoF biped MJX models to wrap padding and Y/Z sign flips at export time.
  - *Forecloses:* Direct loading of native `N`-DoF MJX `.onnx` exports.
- **Adopter seam:** `#167`/`#168` callers construct or load `PolicyConfig` with explicit `active_mask` and `obs_frame`; omitting `obs_frame` in JSON fails deserialization at startup rather than flipping axes silently.

### Decision 2 (`OPEN-Q-2`): Model validation, action decoding, and joint-target clamping
- **Option 2A (Recommended):** Validate `PolicyConfig` once at load (`active_mask != 0`, all finite, `q_min <= q_default <= q_max` within `±2π`, `kp_scale`/`kd_scale` in `[0.0, 2.0]`, `action_scale >= 0`, `action_clip > 0`, optional finite `obs_clip > 0`). Load `.onnx` via `tract-onnx` with static `[1, 9 + 3*N]` `f32` input fact, verify 1 input and 1 `[1, N]` `f32` output at load. On each tick: reject non-finite raw outputs before clamping, clip to `±action_clip`, store clamped vector as `prev_action`, compute `q_target[i] = (q_default[i] + action_scale[i] * clamped[k]).clamp(q_min[i], q_max[i])` for active bits (zeros for inactive bits), set `vel=0, trq=0`, and pack via `LeggedJointTargets::from_physical`.
  - *Cost / blast radius:* Low; zero dynamic tensor allocation beyond `tract` plan execution.
  - *Forecloses:* Dynamic-batch or multi-output ONNX graphs without an explicit spec extension.
- **Option 2B:** Infer `active_mask` (`0..N`) from ONNX output width and read config from custom ONNX `metadata_props`.
  - *Cost / blast radius:* Breaks sparse masks and couples MJX export scripts to custom protobuf keys.
  - *Forecloses:* Reusing one config struct cleanly across CLI and Rust tests (`#167`).
- **Adopter seam:** Callers supply `(onnx_path_or_bytes, PolicyConfig)`; shape or range mismatches fail before any trunk command is staged.

### Decision 3 (`OPEN-Q-3`): Fail-closed supervision, freshness bounds, and CLI exclusion in `bbnav` (Safety Path)
- **Option 3A (Recommended):** Stamp `latest_joint_telemetry_rx_companion_us` in `CompanionTrunkCore` (`trunk.rs:1039`, cleared in `invalidate_boot_session`) and expose `joint_telemetry: Option<(JointTelemetry, u64)>` in `TrunkStateObservation` (`trunk.rs:410,1227`). At each `50 Hz` (`20 ms`) tick: require `Healthy` + `clock_locked`, `Loaded` `Biped`/`Quadruped` domain, fresh `McuTelemetry` + `ImuTelemetry::Sample { latest_read_ok: true }` (both companion receipt age and `uptime_us - sample_mcu_us` `<= max_imu_age_us`, default `50 ms`), fresh `JointTelemetry` (companion age and `|telem.uptime_us - jt.uptime_us|` `<= max_joint_age_us`, default `50 ms`), active mask/fault checks, and finite twist (zeroing stale twist past `300 ms` `TELEOP_DEADMAN_US`). On any failure or `boot_session_epoch` change: call `cmd.clear_command_mode()` and zero `prev_action`, letting MCU `P4` fire within `200 ms` (`Disarm` under `#163`, `P1_CROUCH_SAFE` under `#164`). On `bbnav trunk`, `--policy-onnx` + `--policy-config` are opt-in (required together) and mutually exclusive with `--bench-hold` and `--mavlink-udp`; invalid files fail before `.mcap` creation.
  - *Cost / blast radius:* Small, localized edits to `trunk.rs` and `main.rs`; new `bbnav/src/policy.rs`.
  - *Forecloses:* Sending immediate `BellyFlopPerch`/`Disarmed` frames from `bbnav` on single-tick telemetry jitter.
- **Option 3B:** Emit `CompanionMode::BellyFlopPerch` or `CompanionMode::Disarmed` immediately on any failed policy tick.
  - *Cost / blast radius:* Turns a `55 ms` transient jitter into an immediate lay-down/disarm and emits `BellyFlopPerch` before `#164` implements it.
  - *Forecloses:* Clean transient recovery within the MCU's `200 ms` `P4` budget.
- **Adopter seam:** Default `bbnav trunk` stays strictly passive (`tx_cmds == 0`). `#168` feeds twist via `watch::Sender<Option<StampedTwist>>`; `#167` reuses `PolicyRunner` and `PolicySupervisor` directly.

### Decision 4 (`OPEN-Q-4`): `.mcap` and Foxglove recording channels for policy ticks
- **Option 4A (Recommended):** Extend `TrunkTapEvent` (`trunk.rs:420`) with `PolicyObservation(Arc<PolicyObservationTap>)` and `PolicyAction(Arc<PolicyActionTap>)` (keeping `TrunkTapEvent` small and non-blocking via `TrunkCommandHandle::publish_policy_tap` with monotonic companion `log_time`, `publish_time = log_time`, and `Option<f32>` JSON fields so non-finite faults record as `null` without panicking). Add `/policy/observation` (`bbnav.PolicyObservationRecord`) and `/policy/action` (`bbnav.PolicyActionRecord`) to `mcap_log::channel_specs()` (`[ChannelSpec; 6]`), automatically served by both `McapRecorder` and read-only `FoxgloveLive` with shared `/bbnav/recorder_drops` accounting.
  - *Cost / blast radius:* Removes `Copy` from `TrunkTapEvent` (no caller requires `Copy`; `Clone` stays); zero extra threads or servers.
  - *Forecloses:* `Copy` bound on `TrunkTapEvent`.
- **Option 4B:** Separate policy broadcast channel and second recorder/Foxglove pipeline.
  - *Cost / blast radius:* Duplicates drop accounting, channel registration, and timestamp ordering.
  - *Forecloses:* Unified single-tap drop counts.
- **Adopter seam:** Existing 4-channel readers see unchanged schemas plus 2 additive self-describing channels when policy runs; `tap_capacity: None` publishes nothing.

## Risks / Trade-offs
- `tract-onnx` adds a `std`-only dependency tree to the host workspace; `#![no_std]` crates (`bbcore`, `bbwire`, `bbcrsf`, `bbdrv`, `bbpilot`) remain strictly isolated.
- `50 Hz` real-time jitter on CM5 is `modelled`/`compile-checked` in `#165`; physical CM5 latency measurement is deferred to Gate-1 bench integration (`#168`).
- `LeggedJointTargets` emitted by `bbnav` remains rejected by `bbcore::CommandMux` until `#164` lands; end-to-end closed-loop walking is covered in `#167`/`#168`.

## Migration Plan
Additive workspace crate `crates/bbpolicy` + opt-in `bbnav trunk` flags; existing rigid-body CLI flags, tests, and 4 `.mcap` channels remain backward-compatible.

## Open Questions
- **OPEN-Q-1 (Owner ruling):** Approve Decision 1 Option 1A (active-bit packed `[1, 9 + 3*N]` observation with explicit `ObsFrame::{Frd, Flu}` and fail-closed `quat`/fault checks)? **Recommended: Option 1A.**
- **OPEN-Q-2 (Owner ruling):** Approve Decision 2 Option 2A (load-time `PolicyConfig` + static `[1, N]` ONNX validation, reject non-finite output before clipping, clamp into `q_min..=q_max` + static `kp/kd` scales)? **Recommended: Option 2A.**
- **OPEN-Q-3 (Owner ruling):** Approve Decision 3 Option 3A (atomic `joint_telemetry` timestamp in `TrunkStateObservation`, `50 ms` IMU/joint freshness, `300 ms` twist deadman, fail-closed `clear_command_mode()` + `prev_action = 0`, opt-in mutually exclusive CLI flags)? **Recommended: Option 3A.**
- **OPEN-Q-4 (Owner ruling):** Approve Decision 4 Option 4A (`TrunkTapEvent` `Arc` variants + `/policy/observation` and `/policy/action` channels in `mcap_log`)? **Recommended: Option 4A.**
