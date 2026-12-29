# Tasks: `0xB1` Waypoint Mission Store, 2D Pure Pursuit Follower & Multi-Domain SITL Execution (Slice 2)

## 1. Proposal Approval Gate

- [ ] 1.1 Hold: OPEN-Q proposal awaits owner approval (`proposal.md`, `design.md`, and `specs/{mavlink-edge,sitl-runner}/spec.md` approved with `Approved-by:` / `Judged-by:` matching `ateam state spec-queue` digest; planned gate files: `none`).
  - *Premise:* `openspec/changes/mavlink-mission-sitl-224/{proposal.md,design.md,specs/mavlink-edge/spec.md,specs/sitl-runner/spec.md}` against `docs/architecture/mavlink-0xb1-mission-contract.md:1-253` and `openspec/changes/archive/2026-12-29-mavlink-mission-contract-223/design.md:36-53`.
  - *Acceptance:* `ateam state spec-check` and `openspec validate --all --strict` pass with zero holds remaining.

## 2. Sans-I/O Mission Store, Transfer State Machine & 2D Pure Pursuit Follower

- [ ] 2.1 Implement `crates/bbnav/src/mission.rs` (exported via `crates/bbnav/src/lib.rs`) with bounded `1..=128` candidate-staged mission store, § 2 field validation, duplicate/lost-ACK/retry (`500 ms`)/timeout (`1_500 ms`) transfer machine, staging cancellation invariant, `224` endpoint update (`selected > last_seq` sets `last_seq = selected`, else retains `last_seq`, never starts/resumes motion, final waypoint emits `#46` + `Completed` + `HoldPosition`), `MISSION_STATE` / `#42` / `#46` telemetry model, and clean-room planar line-segment Pure Pursuit follower projecting `1e-7 deg` waypoints via default SITL `bbsim::Wgs84Origin::unproject_to_ned_f64`.
  - *Premise:* `docs/architecture/mavlink-0xb1-mission-contract.md:107-253`, `crates/bbsim/src/physics.rs:82-206`, `crates/bbcore/src/mixer.rs:765-915`.
  - *Acceptance:* Pure unit and reference-model history tests in `mission.rs` with `// spec:` citations pass against independent geometric and state-machine oracles, covering upload/retry/interleaving and `START(0, 1)` -> `224(3, 0)` while `Running`, `Paused`, and after `Completed` with reset including explicit `Continue` from `Paused`.

## 3. Edge Adapter Integration, Authority Takeover & Contract Promotion

- [ ] 3.1 Wire `bbnav::mission` into `MavlinkEdgeAdapter` (`crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/lib.rs`, keeping adapter constructors unchanged and omitting any public origin setter) and update `EdgeVehicle::tick` (`crates/bbnav/src/mavlink_udp.rs:237-255`): add `MAV_RESULT_FAILED = 4`, replace the Slice-1 `evaluate_trusted` deferral (`mavlink.rs:3097-3109`), implement `300`/`193`/`224` (`SitlLocal` `Rover`/`SurfaceBoat` only, `193(0)` stop-exempt on `NetworkSigned`, `224` `last_seq` endpoint update), `1 Hz` + burst `#42` & `#46`, lost-GCS continuation, `OPEN-Q-3` Option 1 teleop takeover & release to `HoldPosition`, RC/failsafe/trunk-loss pause-to-`HoldPosition`, and disarm to `Idle`; promote §§ 2–5 (including the § 4 `224` endpoint rule) in `docs/architecture/mavlink-0xb1-mission-contract.md` from provisional to binding.
  - *Premise:* `crates/bbnav/src/mavlink.rs:155-160,2430-2460,2671-3240`, `crates/bbnav/src/mavlink_udp.rs:202-255`, `crates/bbnav/src/bblink_ipc.rs:1207-1211`, `docs/architecture/mavlink-0xb1-mission-contract.md:1-253`.
  - *Acceptance:* Existing `bbnav` tests stay green (updating Slice-1 ignored-deferral test to Slice-2 live behavior) and new adapter unit + reference-model history tests with `// spec:` citations pass.

## 4. Live Multi-Domain `bbnav sitl` UDP Tests, Mutation Check & Full Verification

- [ ] 4.1 Add end-to-end live loopback UDP `bbnav sitl` integration tests (`crates/bbnav/tests/sitl_mission.rs`) with independent geometric/literal oracles and `// spec:` citations covering: upload/download/clear & rejection codes, multi-leg boustrophedon (lawnmower) `Rover` sweep with `180°` hairpin turns, `SurfaceBoat` sweep under `MAV_CMD_USER_1` cross-current drift, pause/resume/set-current, GCS-silence continuation to final-waypoint `HoldPosition`, and `DirectCrsfOverride` / `#84` teleop / `MAV_CMD_USER_1` trunk-blackout pre-emption holding position without auto-resume, plus disarm to `Idle`.
  - *Premise:* `crates/bbnav/tests/sitl_udp.rs:1-200`, `crates/bbnav/src/sitl.rs:413,641-682,855-862`.
  - *Acceptance:* `cargo test --workspace`, scoped non-destructive `cargo mutants` on changed `bbnav` mission/edge logic (0 survivors), `task verify` (including `no_std`, both firmware BSPs, boundary check, `ateam state spec-check`, `ateam test-spec`, `openspec validate --all --strict`), disposable `/tmp` archive dry-run, and `cargo clean` (+ firmware `cargo clean`) keeping `> 10.0 GiB` free disk all pass.

## 5. Review, Archive & Close

- [ ] 5.1 Pass required CI and cross-provider review (`Verdict: APPROVE`), archive `openspec/changes/mavlink-mission-sitl-224/` to `openspec/changes/archive/<date>-mavlink-mission-sitl-224/` in one docs-only commit ticking all tasks, merge on coordinator instruction, and clean up worktree.
  - *Premise:* `.agents/protocol.md` § 2 step 5 & `.agents/contracts/developer.md`.
  - *Acceptance:* `Verdict: APPROVE` recorded, change archived cleanly, `ateam state spec-check` green, and PR merged on coordinator release.
