## 1. Design Approval Gate

- [x] 1.1 Owner ruled `OPEN-Q-1` A, `OPEN-Q-2` A, `OPEN-Q-3` A (2026-11-27, conversation; recorded on #47) — Premise: `design.md` Decisions D1, D2, D5 and Open Questions. Check: rulings match the recommended options, so tasks 2-6 stand unchanged.
- [x] 1.2 Owner approved `OPEN-Q-1..3` Option A at `sha256:783fa1d5df9b` (2026-11-27, conversation decision); `Approved-by` stamped at the owner's direction and the hold removed — Check: `ateam state spec-check` clean with the hold removed.

## 2. Shared per-tick input step (`crsf-mux`)

- [x] 2.1 Add the shared step and the single RC snapshot mapping per the `OPEN-Q-1` ruling — Premise: `firmware/bbpilot/src/main.rs:102-123`, `firmware/bbpilot/src/rc.rs:62-83`. Check: a host test cited `crsf-mux / Shared MCU per-tick input ordering for firmware and SITL` compares against a reference mux fed literal inputs, and `cargo mutants` scoped to the new function reports 0 missed. Done: `bbcore::reflex::step_inputs` + `RcMuxSnapshot::to_crsf_input` (`bbcrsf` → `bbcore` normal dependency); tests assert literal outcomes, not a reference mux (a reference mux cannot tell per-frame from newest-only). `cargo mutants -f crates/bbcore/src/reflex.rs` generated 1 mutant, unviable (`invalid`); four `cp` + SHA-256 hand mutants (reversed RC order, command after step, command dropped, RC dropped) were each caught (`detection`), file restored at `2e52ddb612e0`.
- [x] 2.2 Call it from all three firmware sites; delete `snapshot_to_crsf_input` and `apply_drain_to_mux` from firmware — Premise: `main.rs:198`, `:206`, `:223`; `rc.rs:62-83`. Check: firmware `cargo check` for `bsp-ark-h7` and `bsp-lucid-h7`; diff shows the same calls in the same order (compile-checked only; no hardware run). Done: `rc::drain_rc` + `step_mux_with_inputs` → `step_inputs`; both BSPs compile-checked.

## 3. Firmware-faithful `VirtualReflexNode` (`sitl-physics`)

- [x] 3.1 Rebuild on `McuRcEndpoint` + `RcPendingBridge`, a latest-command slot, the shared step and `encode_next_outbound` at harness TX time; telemetry every 4th tick; move `build_crsf_rc_bytes` to `bbsim::rc_frames` — Premise: `crates/bbsim/src/fault_soak.rs:52-299`, `:361-378`; `firmware/bbpilot/src/bsp/ark_h7.rs:1467-1472`; `firmware/bbpilot/src/main.rs:232`. Check: existing `physics.rs` coupling tests still pass; a test shows two commands in one tick apply only the newer. Done: `crates/bbsim/src/reflex_node.rs` (was `fault_soak.rs`), `feed_rc_bytes`, `poll_companion_tx`, `crsf_rc_frame`; `two_commands_before_one_tick_apply_only_the_newer`. Node tests now send `0x14` link statistics with each RC frame (the real endpoint expires them after `300 ms`; the old fake never did) and feed a companion command a tick before the arm edge (RC applies before the tick's command, as on the board).
- [x] 3.2 Remove the `+25 us` Pong offset and per-frame command application — Premise: `fault_soak.rs:186`, `:191`. Check: `grep -n 'saturating_add(25)' crates/bbsim` empty.

## 4. Soaks on the real endpoints (`fault-soak`)

- [x] 4.1 Add `bbsim` to `bbnav` dependencies and move `run_fault_campaign` + its tests into `bbnav::soak`, with `bbnav fault-soak` replacing `bbsim fault-soak` (per `OPEN-Q-2`) — Premise: `crates/bbnav/Cargo.toml:9-13`; `crates/bbsim/src/main.rs:8`; `fault_soak.rs:393`. Check: `cargo run -p bbnav -- fault-soak` exits 0; `ateam test-spec` passes. Done: `bbnav::soak::fault`.
- [x] 4.2 Drive both campaigns' well-formed companion traffic through `CompanionTrunkCore`; inject faults as raw bytes — Premise: `crates/bbnav/src/trunk.rs:266-306`; `soak.rs:308-318`. Check: `CampaignReport::invariants_hold()` and `SoakSummary` pass at the default seeds. Done: non-finite, `+8 ms` skew and wire-pull faults rewrite or truncate a core-encoded frame so seqs stay consistent; seed pins re-measured (`crc_error_count` 852 → 867, `schema_mismatch_count` 2,398 → 2,384). The soak's failsafe bound widens to one telemetry period (`200_000 + 4 × max_loop_dt_us`), because telemetry now has the firmware's 4-tick cadence; the per-tick bound stays proven by the campaign and node tests.
- [x] 4.3 Delete `SimulatedMcuEndpoint`; move the heartbeat-hold fault knob into the `SoakTransport` (delay delivery) so the deadline-regression test keeps detecting an overdue failsafe — Premise: `soak.rs:99-150`, `:236-243`. Check: the regression test reports an overdue failsafe with the knob set and passes without it. Done: `SimulatedLink::with_artificial_heartbeat_hold_us` re-stamps the last command into the mux directly (delaying delivery cannot extend producer-anchored liveness).
- [x] 4.4 Delete the inline `SplitMix64` in `run_soak`; use `bbsim::SplitMix64` — Premise: `soak.rs:312-318`, `fault_soak.rs:21-47`. Check: one non-test `SplitMix64` in the tree.

## 5. Closed loop

- [x] 5.1 Add the deterministic e2e test in `crates/bbnav/tests/` cited `sitl-physics / Firmware-faithful simulated MCU and closed companion-to-vehicle loop`; expected values are the scenario's literals — Premise: `crates/bbsim/src/physics.rs:394-398`. Check: passes; fails when the latest-command slot is never taken (mutation recorded). Done: `crates/bbnav/tests/closed_loop.rs` measured north 1.85 m, east 0 m, failsafe at command age 200,127 µs, stopped 403 ms after; `cp` + SHA-256 mutant `latest_cmd.take()` → `None` caught (`detection`), restored at `b2fbf3ddf791`.

## 6. Land

- [x] 6.1 Update `docs/architecture/control-mux-and-protocols.md:13` and file the pty follow-up if `OPEN-Q-3` defers it. Check: link in PR body. Done: #100.
- [x] 6.2 Archive the change, `task verify` green (pinned `ateam v0.4.6`), request review with `ateam review request <n>` — Premise: `.agents/protocol.md` § 2 step 5. Check: `reviewed-by` record not weaker than `claude (opus, high)`. Done: archived and `task verify` green; PR #96 marked ready. Review launch is left to the M1.5 coordinator at the owner's direction, so the `reviewed-by` record is still pending.
