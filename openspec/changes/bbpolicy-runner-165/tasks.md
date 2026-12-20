## Approval

- [ ] 1. Proposal and design approval for `proposal.md`, `design.md` (`OPEN-Q-1`..`OPEN-Q-4`), and spec deltas (`policy-runner`, `wire-link`, `telemetry-mcap`). Hold: OPEN-Q proposal awaits owner approval.
  - Premise: `.agents/protocol.md:19`, `openspec/config.yaml:3-13`, `.agents/rules/safety-path.md:1-13`, `openspec/changes/bbpolicy-runner-165/design.md:16-66`. Acceptance: `Approved-by:` (or judge `Judged-by:` under `hold_my_beer`) carries approval at the current `ateam state spec-queue` digest, this hold is removed, and `ateam state spec-check` passes with 0 warnings.

## Crate creation: `crates/bbpolicy`

- [ ] 2. Create `crates/bbpolicy` (`Cargo.toml`, `src/lib.rs`, `#![forbid(unsafe_code)]`, `tract-onnx`, `bbwire`, `serde`, `serde_json`), add `"crates/bbpolicy"` to root `Cargo.toml`, and implement `PolicyConfig` validation, `ObsFrame::{Frd, Flu}`, finite-checked true-joint-space observation assembly (`projected_gravity`, `body_rates`, twist, `q - q_default`, `dq`, `prev_action`), `tract-onnx` load-time shape verification + inference, action clipping, `q_target` clamping, and `LeggedJointTargets::from_physical` packing.
  - Premise: `Cargo.toml:1-14`, `PROVENANCE.md:13`, `crates/bbwire/src/lib.rs:58-77,133-168,193-250,412-526`, `crates/bbcore/src/imu.rs:64-73`, `crates/bbcore/src/mixer.rs:101,277-289,388-404`. Acceptance: `cargo test -p bbpolicy` passes, `#![forbid(unsafe_code)]` holds, `bbcore`/`bbwire`/`bbcrsf`/`firmware/bbpilot` stay untouched and `#![no_std]` checks pass.

- [ ] 3. Add checked-in deterministic `.onnx` fixture(s) (`crates/bbpolicy/tests/fixtures/`) and independent pure-Rust reference forward-pass golden-tensor tests (FRD + FLU, multi-tick `prev_action`, clamping, inactive zeroing, and fail-closed non-finite input/output, degenerate quaternion, mask mismatch, and joint fault cases) with `// spec:` citations, plus run scoped non-destructive `cargo mutants` on observation assembly and clamping.
  - Premise: `.agents/protocol.md:27-35`, `openspec/changes/bbpolicy-runner-165/specs/policy-runner/spec.md:1-23`. Acceptance: golden-tensor parity `<= 1e-5` vs independent oracle, `0` survivors in scoped `cargo mutants` on observation assembly/clamping, and `ateam test-spec` passes.

## Companion integration & recording: `crates/bbnav`

- [ ] 4. Extend `crates/bbnav/src/trunk.rs` to stamp `latest_joint_telemetry_rx_companion_us` (cleared in `invalidate_boot_session`), expose `joint_telemetry: Option<(JointTelemetry, u64)>` in `TrunkStateObservation`, add `TrunkTapEvent::{PolicyObservation, PolicyAction}` (`Arc`-wrapped) with non-blocking monotonic `TrunkCommandHandle::publish_policy_tap`, and add opt-in mutually exclusive `--policy-onnx` / `--policy-config` CLI parsing and validation.
  - Premise: `crates/bbnav/src/trunk.rs:97-288,410-486,638-687,1039-1054,1227-1237,1318-1391`, `openspec/changes/bbpolicy-runner-165/specs/wire-link/spec.md:1-8`. Acceptance: unit tests verify atomic boot-invalidation clearing, monotonic tap stamps, CLI validation/exclusions, and default passive `tx_cmds == 0`.

- [ ] 5. Implement `crates/bbnav/src/policy.rs` (`50 Hz` `PolicySupervisor` + `start_trunk_policy`) wired into `crates/bbnav/src/main.rs` (`run_trunk_session` fail-before-recording startup and clean shutdown) and `crates/bbnav/src/lib.rs`, with `50 ms` IMU/joint freshness gates, `300 ms` twist deadman, `Loaded` legged-domain check, `boot_session_epoch`-bound `LeggedJointTargets` staging, and fail-closed `clear_command_mode()` + `prev_action = 0`.
  - Premise: `crates/bbnav/Cargo.toml:9-21`, `crates/bbnav/src/main.rs:76-165`, `crates/bbnav/src/mavlink_udp.rs:95-145`, `crates/bbcore/src/mux.rs:15-16`. Acceptance: async `tokio::io::duplex` tests cover healthy `50 Hz` staging, stale IMU/joint, `latest_read_ok == false`, joint fault, non-legged domain, reboot invalidation, `300 ms` twist deadman, and failed startup leaving no partial `.mcap`.

- [ ] 6. Extend `crates/bbnav/src/mcap_log.rs` with `/policy/observation` (`bbnav.PolicyObservationRecord`) and `/policy/action` (`bbnav.PolicyActionRecord`) JSON + `jsonschema` channels across `McapRecorder` and read-only `FoxgloveLive`, including `Option<f32>` serialization of fail-closed non-finite ticks and shared `/bbnav/recorder_drops` accounting.
  - Premise: `crates/bbnav/src/mcap_log.rs:34-41,377-410,444-490,555-635,775-805`, `openspec/changes/bbpolicy-runner-165/specs/telemetry-mcap/spec.md:1-8`. Acceptance: independent MCAP reader and Foxglove WebSocket client tests validate all 6 embedded JSON schemas, `null` serialization on non-finite fail-closed ticks, and zero client-publish capabilities.

## Verification & OpenSpec archive

- [ ] 7. Run full `task verify`, scoped `cargo mutants`, and rename-inclusive gate-files check, obtain cross-provider review `Verdict: APPROVE`, then archive `openspec/changes/bbpolicy-runner-165/` into `openspec/changes/archive/<date>-bbpolicy-runner-165/` (promoting `specs/policy-runner/spec.md` and updating `wire-link` and `telemetry-mcap`) in one docs-only commit before holding for coordinator merge release.
  - Premise: `.agents/protocol.md:23-24,49`, `Taskfile.yml:1-92`. Acceptance: `task verify` exits `0`, rename-inclusive gate-files check prints `gate-files at <sha>: none`, archived change passes `ateam state spec-check` and `ateam test-spec`.
