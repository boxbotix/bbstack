# Design: 50 Hz tract-onnx True-Joint-Space Policy Runner (`#165`)

## Context
- `Cargo.toml:1-14`: Host workspace (`edition = "2024"`, `Apache-2.0 OR MIT`) lists `bbcore`, `bbdrv`, `bbwire`, `bbcrsf`, `bbnav`, `bblink`, `bbsim`; `PROVENANCE.md:13` permits `sonos/tract` (`Apache-2.0 OR MIT`) for `bbpolicy`.
- `crates/bbwire/src/lib.rs:58-77,133-168,193-250,412-526,557-587`: Wire v6 defines `MAX_JOINTS = 16`, `VehicleDomain::{Biped, Quadruped}`, `CompanionMode::LeggedJointTargets`, `McuFrame::JointTelemetry`, strict finite/range quantizers (`±2π rad`, `±60 rad/s`, `±60 N·m`, `kp/kd` `0..=2.0`), and `McuTelemetry::fresh_body_rates(max_age_us)`.
- `crates/bbcore/src/imu.rs:64-73`, `crates/bbcore/src/mixer.rs:101,277-289,388-404`, `crates/bbcore/src/mux.rs:15-16`: Wire `quat_wxyz` is aerospace ZYX FRD->NED (`QUAT_NORM_MIN_SQ = 2^-20`), `body_rates_rad_s` is FRD (`+X` fwd, `+Y` right, `+Z` down), `COMPANION_TIMEOUT_US = 200_000`, `TELEOP_DEADMAN_US = 300_000`.
- `crates/bbnav/src/trunk.rs:97-288,410-486,638-687,1039-1054,1227-1237,1318-1391`: `CompanionTrunkCore` decodes `McuFrame::JointTelemetry` into `latest_joint_telemetry` (cleared on boot invalidation) without stamping `latest_joint_telemetry_rx_companion_us` or exposing `joint_telemetry` atomically in `TrunkStateObservation`. `TrunkCommandHandle` stages boot-bound commands via `set_command_mode_for_boot` and clears via `clear_command_mode`.
- `crates/bbnav/src/mcap_log.rs:34-41,377-410,444-490,555-635,775-805`, `crates/bbnav/src/main.rs:76-165`: Single non-blocking `broadcast::Sender<TrunkTapEvent>` feeds both `McapRecorder` and read-only `FoxgloveLive` across 4 JSON+`jsonschema` channels; `run_trunk_session` completes all fallible setup before creating the `.mcap` file.
- `crates/bbnav/src/mavlink_udp.rs:95-145`: Reference pattern for a `20 ms` (`50 Hz`) `TrunkCommandHandle` producer using `observe_state()` + `boot_session_epoch`.

## Goals / Non-Goals
- **Goals:** Deterministic pure-Rust `bbpolicy` (`tract-onnx`, `#![forbid(unsafe_code)]`), finite/freshness-checked true-joint observation assembly (`1..=16` active joints), `50 Hz` `bbnav` `LeggedJointTargets` producer failing closed under a fixed `50 ms` combined feedback budget, `/policy/observation` + `/policy/action` `.mcap`/Foxglove channels, golden `.onnx` parity test vs independent Rust oracle, scoped `cargo mutants`.
- **Non-Goals:** Changing `bbcore::CommandMux`/`firmware/bbpilot`, `#164` `DxlUartBus`/`P1_CROUCH_SAFE`, `#167` `MuJoCo` `bbsim` bridge, `#168` `bblink` IPC/watch channel wiring, hardware bench timing claims.

## Decisions

### Decision 1 (`OPEN-Q-1`): Observation layout, single MJX-facing FLU convention, and `active_mask` packing
- **Option 1A (Recommended):** Pack active bits of `active_mask` in ascending bit order (`N = active_mask.count_ones()`, `1 <= N <= 16`) into `[1, 9 + 3*N]`: `[g_flu(3), gyro_flu(3), twist_flu(3), q_delta(N), dq(N), prev_action(N)]`. Use one documented MJX-facing FLU tensor convention: project `f64`-normalized FRD gravity (`R(q)^T [0, 0, +1]`) and convert gravity, gyro, and commanded twist once with `(+x, -y, -z)` (so level gravity is `[0, 0, -1]`, `+vy` left, `+yaw` CCW), keeping true joint coordinates unchanged. Reject non-finite inputs, `quat` `norm_sq < 2^-20`, missing `active_mask` coverage, or non-zero active `JointTelemetry.fault[i]`.
  - *Cost / blast radius:* Minimal (~50 LOC in `bbpolicy`); one golden contract, zero frame-selector branches.
  - *Forecloses:* Runtime FRD-only tensor export without a future config extension.
- **Option 1B:** Add a runtime `ObsFrame::{Frd, Flu}` selector or fixed `[1, 57] -> [1, 16]` padded tensors.
  - *Cost / blast radius:* Adds an unused config branch and dual golden contracts (or dummy padding ops in 12/13-DoF MJX models).
  - *Forecloses:* Single canonical `#165` tensor contract.
- **Adopter seam:** `#167`/`#168` callers supply FRD `McuTelemetry` + FRD twist + true-joint `JointTelemetry`; `bbpolicy` always converts gravity/gyro/twist once into MJX-facing FLU without extra flags.

### Decision 2 (`OPEN-Q-2`): Model validation, pre-clamp non-finite checks, and joint-limit clamping
- **Option 2A (Recommended):** Validate `PolicyConfig` once at load (`active_mask != 0`, all finite, `q_min <= q_default <= q_max` within `±2π`, `kp_scale`/`kd_scale` in `[0.0, 2.0]`, `action_scale >= 0`, `action_clip > 0`; no `obs_clip`). Load `.onnx` via `tract-onnx` with static `[1, 9 + 3*N]` `f32` input and verify single `[1, N]` `f32` output. Reject non-finite observations, raw outputs, and scaled targets (`q_default + action_scale * clamped_action`) *before* clipping or limiting; clip finite actions to `±action_clip`, clamp finite targets to `[q_min, q_max]` (zeros on inactive bits, `vel = 0`, `trq = 0`), pack via `LeggedJointTargets::from_physical`, and retain `prev_action` only on full step success.
  - *Cost / blast radius:* Low; prevents `f32` finite-product overflow from silently saturating to joint limits.
  - *Forecloses:* Dynamic-batch or multi-output ONNX graphs without a spec extension.
- **Option 2B:** Clamp raw outputs and scaled targets unconditionally or infer `active_mask` (`0..N`) from ONNX metadata.
  - *Cost / blast radius:* Masks overflow/NaN bugs behind clamps or breaks sparse masks and couples MJX exports to custom protobuf keys.
  - *Forecloses:* Clean separation of finite overflow failure vs finite joint-limit saturation.
- **Adopter seam:** Callers pass `(onnx_path_or_bytes, PolicyConfig)`; shape, range, or non-finite failures return typed errors without updating `prev_action` or staging commands.

### Decision 3 (`OPEN-Q-3`): Fixed `50 ms` combined feedback budget, per-tick twist, and fail-closed staging (Safety Path)
- **Option 3A (Recommended):** Stamp `latest_joint_telemetry_rx_companion_us` in `CompanionTrunkCore` (`trunk.rs:1039`, cleared in `invalidate_boot_session`) and expose `joint_telemetry: Option<(JointTelemetry, u64)>` in `TrunkStateObservation` (`trunk.rs:410,1227`). Use a fixed `50 ms` (`50_000 us`) feedback budget (no configurable age overrides). Reuse `McuTelemetry::fresh_body_rates(50_000)` (`bbwire/src/lib.rs:571`) plus `latest_read_ok == true`, `Healthy` + `clock_locked`, and `Loaded` legged domain. Account for elapsed time since receipt (`now - telem_rx_us`, `now - jt_rx_us`) plus MCU sample age (`imu_mcu_age_us`) and joint/telemetry MCU clock offset against the same clock at both tick entry and staging; reject stale inputs at staging even if newer frames arrived during inference. Bind `set_command_mode_for_boot` to the original `boot_session_epoch` and original feedback source time. Accept an optional stamped twist directly per tick (`Option<StampedTwist>`, no `#168` watch channel): absent or `> 300 ms` (`TELEOP_DEADMAN_US`) means zero commanded twist with policy active; invalid supplied twist (non-finite or future timestamp) fails closed. On any failure or boot change, call `clear_command_mode()` and zero `prev_action` (noting clearing staging cannot recall a frame already taken by the writer; under `#163`, legged domains remain strictly disarmed). On `bbnav trunk`, `--policy-onnx` + `--policy-config` are opt-in (paired), mutually exclusive with `--bench-hold`/`--mavlink-udp`, and validated before `.mcap` creation.
  - *Cost / blast radius:* Localized edits to `trunk.rs` and `main.rs`; new `bbnav/src/policy.rs`.
  - *Forecloses:* Runtime tuning of feedback staleness bounds or emitting `BellyFlopPerch`/`Disarmed` on tick failure.
- **Option 3B:** Check MCU and companion ages independently at tick entry only, or emit `BellyFlopPerch`/`Disarmed` on failure.
  - *Cost / blast radius:* Allows split ages (`40 ms + 40 ms = 80 ms`) and delayed inference to stage stale targets, or turns transient jitter into immediate lay-down/disarm before `#164` exists.
  - *Forecloses:* End-to-end `50 ms` freshness enforcement at staging.
- **Adopter seam:** Default `bbnav trunk` stays passive (`tx_cmds == 0`); `#167`/`#168` pass `Option<StampedTwist>` per tick directly to the supervisor.

### Decision 4 (`OPEN-Q-4`): `.mcap` and Foxglove recording channels for policy ticks
- **Option 4A (Recommended):** Publish `/policy/observation` (`bbnav.PolicyObservationRecord`) and `/policy/action` (`bbnav.PolicyActionRecord`) through the existing non-blocking `TrunkTapEvent` (`trunk.rs:420`, `mcap_log.rs:377,444,775`) with monotonic companion timestamps (`publish_time = log_time`), `Option<f32>` nullable floats, explicit rejection reasons, shared `/bbnav/recorder_drops` accounting, and zero work when the tap is disabled (`tap_capacity: None`), leaving `Arc` vs inline storage to implementation based on actual payload size.
  - *Cost / blast radius:* Zero extra threads or servers; additive 2 channels alongside existing 4.
  - *Forecloses:* Separate policy-only recorder pipelines.
- **Option 4B:** Separate policy broadcast channel and second recorder/Foxglove pipeline.
  - *Cost / blast radius:* Duplicates drop accounting, channel registration, and monotonic ordering.
  - *Forecloses:* Unified single-tap drop accounting.
- **Adopter seam:** Existing 4-channel readers see unchanged schemas plus 2 additive self-describing channels when policy runs; disabled taps incur zero formatting or allocation work.

## Risks / Trade-offs
- `tract-onnx` adds a `std`-only dependency tree to the host workspace; `#![no_std]` crates (`bbcore`, `bbwire`, `bbcrsf`, `bbdrv`, `bbpilot`) remain strictly isolated.
- Timing is `modelled`/`compile-checked` in `#165`; CM5 inference latency and future legged actuation (`#164`, `#167`, `#168`) remain unmeasured.

## Migration Plan
Additive workspace crate `crates/bbpolicy` + opt-in `bbnav trunk` flags; existing rigid-body CLI flags, tests, and 4 `.mcap` channels remain backward-compatible.

## Open Questions
- **OPEN-Q-1 (Owner/Judge ruling):** Approve Decision 1 Option 1A (ascending active-bit `[1, 9 + 3*N]` packing, single MJX-facing FLU conversion `(+x, -y, -z)` of FRD gravity/gyro/twist, true joint coordinates unchanged)? **Recommended: Option 1A.**
- **OPEN-Q-2 (Owner/Judge ruling):** Approve Decision 2 Option 2A (load-time validation, reject non-finite observations/raw outputs/scaled targets before clipping/limiting, clamp finite targets to joint limits, retain clipped `prev_action` only on success, no `obs_clip`)? **Recommended: Option 2A.**
- **OPEN-Q-3 (Owner/Judge ruling):** Approve Decision 3 Option 3A (fixed `50 ms` combined feedback budget checked at entry and staging via `fresh_body_rates` + `latest_read_ok` + joint clock alignment, original boot/source-time binding, direct per-tick `Option<StampedTwist>` with `300 ms` zero-twist deadman, fail-closed `clear_command_mode()` + zero history)? **Recommended: Option 3A.**
- **OPEN-Q-4 (Owner/Judge ruling):** Approve Decision 4 Option 4A (publish `/policy/observation` and `/policy/action` through existing non-blocking tap with monotonic stamps, nullable floats, rejection reasons, shared drop accounting, and zero work when disabled)? **Recommended: Option 4A.**
