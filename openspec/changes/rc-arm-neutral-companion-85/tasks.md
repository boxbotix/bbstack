## 1. Approval Gate

- [x] 1.1 Proposal and design approved by judge.
  - Premise: `.agents/protocol.md:19`, `.agents/rules/safety-path.md:10-13`, `openspec/changes/rc-arm-neutral-companion-85/{proposal.md,design.md,specs/crsf-mux/spec.md}` (no gate files modified by this change). Acceptance: owner or Hold-my-beer judge records `Approved-by:` / `Judged-by:` matching `ateam state spec-queue` digest, removes this hold in the approval commit, and `ateam state spec-check` passes.

## 2. Failing-First Per-Domain Probe

- [x] 2.1 Add a deterministic test in `crates/bbcore/src/mux.rs` driving real `CommandMux` and `mix_safe_envelope` with `BodyFeedback::level_at_rest()`, `override_switch_active == false`, and fresh `AutonomousVelocity { vx_m_s: 3.0, vy_m_s: 0.0, vz_m_s: -2.0, yaw_rate_rad_s: 0.0 }` across `Quadcopter`, `Rover`, and `SurfaceBoat`, asserting `DomainMixOutput::disarmed()` (`armed == false`, zero wrench, `[0.0; 9]` actuators) on the arming step; confirm it fails on pre-fix code reproducing `#85`'s outputs (`0.86` quad collective / two motors at `1.0`, rover throttle `1.0`, boat `[1.0, 1.0]`).
  - Premise: `#85` defect/acceptance, `crates/bbcore/src/mux.rs:1418-1443`, `crates/bbcore/src/mixer.rs:442-490,620-780`. Acceptance: test fails before Task 3.1 with `#85`'s pre-fix outputs and passes after Task 3.1 with valid `// spec:` attribution.

## 3. Implementation, Tests, and Documentation

- [x] 3.1 Replace `CommandMux::has_fresh_active_companion_command` in `crates/bbcore/src/mux.rs` with shared private helpers (`is_companion_heartbeat_fresh` and `has_fresh_neutral_companion_cmd`) enforcing `COMPANION_TIMEOUT_US` (`200_000 us`) heartbeat and source freshness plus `HoldPosition` or `VelocitySetpoint::is_zero()`, wire both `update_crsf` (`override_switch_active == false`) and `request_network_arm` (preserving reject-variant precedence), keep `seen_clean_disarm = false` on rejection, update the six existing tests (`crates/bbcore/src/mux.rs:2678,2777,4574,5018,5159` and `crates/bbcore/src/mixer.rs:1256`), and add coverage for per-axis non-zero `TeleopVelocity`/`AutonomousVelocity`, `200_000` vs `200_001 us` neutrality freshness, hot-switch non-auto-arm after companion becomes neutral until switch cycle, and `override_switch_active == true` still arming with idle RC sticks.
  - Premise: `crates/bbcore/src/mux.rs:1226-1244,1325-1347,1418-1443`, `crates/bbcore/src/mixer.rs:1256-1315`, `design.md` Decisions 1–2. Acceptance: `cargo test --workspace` passes, all new tests carry valid `// spec:` citations, and non-destructive mutation checks (`cargo mutants` or `cp` + `shasum -a 256`) detect all boundary and neutrality-guard mutants (`0` survivors).
- [x] 3.2 Record the `#85` owner ruling in `docs/ARCHITECTURE.md` §5 and apply `specs/crsf-mux/spec.md` to canonical `openspec/specs/crsf-mux/spec.md`.
  - Premise: `#85` acceptance, `docs/ARCHITECTURE.md:100-111`, `openspec/specs/crsf-mux/spec.md`. Acceptance: `docs/ARCHITECTURE.md` §5 states the RC-switch companion-authority neutral-setpoint rule and `ateam state spec-check` + `ateam test-spec` pass.

## 4. Verification, Review, and Archive

- [ ] 4.1 Run full `task verify` (no gate files touched), mark PR ready after confirming CI runs on the pushed head, complete independent cross-provider review, and archive `openspec/changes/rc-arm-neutral-companion-85/` in one docs-only commit after `Verdict: APPROVE` before arming auto-merge when released by the coordinator.
  - Premise: `.agents/protocol.md:23-24`, `.agents/contracts/developer.md:13-19`, `Taskfile.yml`. Acceptance: `task verify` exits `0`, required CI checks pass, approving `reviewed-by:` record is posted, and the archive commit passes `ateam state spec-check`.

## Evidence

- 2.1: Three per-domain probe tests (`quadcopter_`, `rover_`, `surface_boat_rc_switch_arm_without_override_rejects_non_neutral_companion_setpoint`) failed on pre-fix code reproducing `#85`'s exact literal outputs (`Quadcopter`: `armed: true`, `throttle_or_surge_norm: 0.86`, `actuators: [0.05926752, 1.0, 0.05926752, 1.0, 0.0, ...]`; `Rover`: `armed: true`, `actuators[1]: 1.0`; `SurfaceBoat`: `armed: true`, `actuators[0..2]: [1.0, 1.0]`) and pass after Task 3.1 asserting `DomainMixOutput::disarmed()`.
- 3.1: Replaced `has_fresh_active_companion_command` with shared `is_companion_heartbeat_fresh`, `has_fresh_neutral_companion_cmd`, and `has_fresh_neutral_companion_command` in `crates/bbcore/src/mux.rs` (`-12` net production lines); updated existing tests in `crates/bbcore/src/{mux,mixer}.rs`, `crates/bbcrsf/src/rc_link.rs`, `crates/bbnav/src/{soak.rs,soak/fault.rs}`, and `crates/bbnav/tests/closed_loop.rs` so RC-switch companion-authority arming holds neutral before streaming velocity. `cargo mutants -p bbcore --in-diff` on `crates/bbcore/src/mux.rs`: `16` tested, `16` `detection`, `0` `survivor`, `0` `invalid`, `0` `inconclusive`. All evidence is `modelled` / `compile-checked` (`firmware/bbpilot/src/main.rs:251` keeps physical outputs disarmed).
- 3.2: Recorded `#85` ruling in `docs/ARCHITECTURE.md` §5 and applied `Neutral companion setpoint gate on RC-switch arming without override` to `openspec/specs/crsf-mux/spec.md` while leaving `openspec/changes/rc-arm-neutral-companion-85/{proposal.md,design.md,specs/crsf-mux/spec.md}` unchanged at `sha256:3c4faf4f9f1e`.
