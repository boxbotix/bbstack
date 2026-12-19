## Approval

- [ ] 1. Proposal approval — `Hold: OPEN-Q proposal awaits owner approval` on `proposal.md`, `design.md` (`OPEN-Q-1`, `OPEN-Q-2`), and `specs/sitl-physics/spec.md`.
  - Premise: `.agents/protocol.md:19`, `.agents/rules/safety-path.md:10-13`, `openspec/changes/rover-velocity-deadlock-98/design.md:26-67`. Acceptance: `Approved-by:` (or judge `Judged-by:` under `hold_my_beer`) carries approval at the current `ateam state spec-queue` digest, this hold is removed, and `ateam state spec-check` passes.

## Implementation and verification

- [ ] 2. Add failing-first independent-oracle tests in `crates/bbsim/src/physics.rs` (stopped Ackermann rover commanded `90°` due East, `135°` South-East, and `180°` due South converges onto the commanded NED course while bounding turn-in speed), then implement `ROVER_TURN_CREEP_SPEED_M_S = 0.5_f32` and the `v_creep = course_speed.min(ROVER_TURN_CREEP_SPEED_M_S)` forward-speed floor in `crates/bbcore/src/mixer.rs` (`mix_rover`, with `// shortcut:` noting skid-steer zero-radius velocity pivot deferral) and re-export `ROVER_TURN_CREEP_SPEED_M_S` from `crates/bbcore/src/lib.rs`.
  - Premise: `crates/bbcore/src/mixer.rs:61-73,91,442-510,747-791`, `crates/bbcore/src/lib.rs:31-37`, `crates/bbsim/src/physics.rs:559-581,1024-1078`. Acceptance: failing-first SITL probe fails on base `mix_rover` (deadlocked at `0.0 m/s`, `0.0 rad` yaw) and passes after the fix; `cargo check -p bbcore -p bbwire -p bbcrsf --target thumbv7em-none-eabihf` passes.

- [ ] 3. Update the two deadlock-pinning assertions in `crates/bbcore/src/mixer.rs:2058-2075` and the `#98` note at `crates/bbsim/src/physics.rs:1024-1026`; add independent-oracle tests covering `90°`/`135°`/`180°` unit & SITL convergence, slow-command cap (`v_creep <= course_speed`), `< 75.5°` continuity, fast-forward-to-rearward braking-turn, `HoldPosition`/`FailsafeAction::SurfaceBrake`/pre-launch/manual-RC/disarmed zero-creep invariants, and `f32::MAX` finiteness; run non-destructive scoped `cargo mutants -p bbcore -f crates/bbcore/src/mixer.rs --re mix_rover`.
  - Premise: `crates/bbcore/src/mixer.rs:1991-2085,2200-2258`, `crates/bbsim/src/physics.rs:1024-1078`, `.agents/protocol.md:27-30`. Acceptance: `cargo test -p bbcore -p bbsim` passes with every new test attributed via `// spec:` to `sitl-physics`, and scoped mutation checks catch mutations on the new creep floor and course-speed cap.

- [ ] 4. Run full verification (`task verify`) with the spec delta in `openspec/changes/rover-velocity-deadlock-98/specs/sitl-physics/spec.md` and confirm no gate files are touched.
  - Premise: `openspec/changes/rover-velocity-deadlock-98/specs/sitl-physics/spec.md`, `.agents/protocol.md:23,49`, `Taskfile.yml`. Acceptance: `task verify` exits `0` and the rename-inclusive gate-files check prints `gate-files at <sha>: none`.

- [ ] 5. Mark PR ready once pushed and CI runs exist, confirm required checks pass, obtain cross-provider review (`Verdict: APPROVE`), archive `openspec/changes/rover-velocity-deadlock-98/` (applying `specs/sitl-physics/spec.md` into `openspec/specs/sitl-physics/spec.md` and ticking all tasks) in one docs-only commit, and hold for coordinator merge release.
  - Premise: `.agents/protocol.md:23-24`, `.agents/contracts/developer.md:13-19`. Acceptance: `ateam review gate` passes, archived change passes `ateam state spec-check` and `ateam test-spec`, and handoff reports `holding`.
