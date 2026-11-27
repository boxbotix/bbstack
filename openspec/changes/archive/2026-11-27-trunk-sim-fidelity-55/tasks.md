## 1. Design Approval Gate

- [x] 1.1 Owner rulings recorded: `OPEN-Q-1` Option B (`// shortcut:` + pinning test, no `trunk.rs` behaviour change), `OPEN-Q-2` Option A (kinematic bicycle rover yaw), `OPEN-Q-3` Option A (separate unmilestoned `area:safety-path` mixer issue), `OPEN-Q-4` Option A (`dropped_time_us()` accessor) — Premise: `openspec/changes/trunk-sim-fidelity-55/proposal.md:6` and `design.md` D1–D4. Check: `Approved-by: coby (2026-11-27) sha256:e43371abbb55` in `proposal.md`; `ateam state spec-check` passes.

## 2. Trunk CTS-only stall bound (`OPEN-Q-1`)

- [x] 2.1 Per the ruling, add the `// shortcut:` (Option B) or the purge (Option A) at the sync-age expiry, plus a core-level test: RX-alive telemetry every 4 ms, no `Pong` for `> 1_000_000 us`, then health is `Syncing` and `encode_command` yields `None` (Option A also asserts `has_pending_stale_tx_purge()`) — Premise: `crates/bbnav/src/trunk.rs:437-455,575-594`, `crates/bbwire/src/clock_sync.rs:127-132,235-238`. Check: `cargo test -p bbnav`; the test is cited `// spec: wire-link / CTS-only trunk stall is bounded by clock-sync lock expiry` and shown able to fail with `cargo mutants -p bbnav -f crates/bbnav/src/trunk.rs --in-diff` (or a `cp` + SHA-256 copy for the comment-only Option B).

## 3. Rover curvature-limited yaw (`OPEN-Q-2`, `OPEN-Q-3`)

- [x] 3.1 Replace the rover yaw-rate target with the ruled model, add the standstill-steering test (DoD 2) with literal oracles, re-derive the turn-oracle literals by hand, and move the cross-heading test to a course under 90° off heading — Premise: `crates/bbsim/src/physics.rs:536-552,949-1018`. Check: `cargo test -p bbsim`; tests cite `sitl-physics / Rover yaw rate is curvature-limited by forward speed`; `cargo mutants -p bbsim -f crates/bbsim/src/physics.rs --in-diff` shows no survivors on the changed lines.
- [x] 3.2 Under OPEN-Q-3 Option A, file a `bug`, `area:safety-path` issue for the rover mixer beyond-90° standstill deadlock and link it from the PR — Premise: `crates/bbcore/src/mixer.rs:771-778`. Check: issue URL in the PR body.

## 4. Step dropped-time counter (`OPEN-Q-4`)

- [x] 4.1 Add the ruled reporting (Option A: `dropped_time_us()` accessor) and a test for in-cap, `250_000 us`, and `u64::MAX` steps — Premise: `crates/bbsim/src/physics.rs:28-33,394-414,1429-1455`. Check: `cargo test -p bbsim`; test cites `sitl-physics / SITL step reports time dropped beyond the per-call cap`; mutation check on the counter.

## 5. Fidelity limits docs and close

- [x] 5.1 Document the physics limits in `crates/bbsim/src/physics.rs:3-10`, `docs/ARCHITECTURE.md:32`, and the `sitl-physics` Purpose; archive the change; run `task verify` — Premise: design D5. Check: `task verify` exit `0`; `ateam state spec-check` passes after archive.

## Evidence

- 2.1: Option B `// shortcut:` in `expire_if_stale`; test `cts_only_stall_with_rx_alive_stops_command_encoding_after_sync_age`. `cargo mutants -p bbnav -f crates/bbnav/src/trunk.rs --re expire_if_stale -- cts_only_stall` caught all three sync-age boundary mutants (`>` to `==`, `<`, `>=`) and the whole-function stub. The four RX-stale-branch mutants it missed are outside this test's scope.
- 3.1 / 4.1: `cargo mutants -p bbsim -f crates/bbsim/src/physics.rs --re 'SitlVehicle::(step|step_rover|dropped_time_us)\b'`: 97 mutants, 96 caught, 1 unviable, 0 missed.
- 3.2: filed #98 (`bug`, `area:safety-path`, unmilestoned).

