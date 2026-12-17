# Design: Replace self-restating test oracles with independent ones

## Context

- `crates/bbcore/src/mux.rs:1472-1479,2442-2987`: `deterministic_history_matches_independent_reference_oracle_and_transition_counts` (545 lines) duplicates every internal state field and branch of `update_crsf`, `update_companion_command`, and `step` line-by-line.
- `crates/bbcore/src/mixer.rs:1464-1477,1849-2179`: `domain_p4_failsafe_actions_and_prelaunch_ground_idle_avoid_unbounded_hover_or_ekf_velocity` and `heading_frame_and_outer_loop_formulas_match_independent_oracle_across_all_domains` compute `exp_*` values by repeating production formulas with `QUAD_*`, `ROVER_*`, `BOAT_*` constants and calling `allocate_differential_thrusters`.
- `crates/bbcrsf/src/lib.rs:382-488`, `crates/bbcrsf/src/ghst.rs:1-38,887-960`, `THIRD_PARTY_NOTICES:5-31`: `ghst.rs` embeds BSD-3-Clause captures from `PX4/PX4-Autopilot` `test_data/ghst_rc_channels.txt`; `lib.rs` uses self-made CRSF frames. Tier-1 `PX4/PX4-Autopilot` `test_data/crsf_rc_channels.txt` (`1fb5353a6026b13282b281559142fa25395b1926`) holds 2,408 captures (961 split-read, 952 distinct vectors spanning `988..=2010 us` via `src/lib/rc/crsf.cpp:244-255`, checked within `<= 10 us` in `src/lib/rc/rc_tests/RCTest.cpp:115`).
- `crates/bbcrsf/src/rc_link.rs:423-429,2130-2334`, `firmware/bbpilot/src/bsp/ark_h7.rs:1501-1506,1627-1628`, `openspec/specs/crsf-mux/spec.md:79`, `openspec/specs/firmware-bsp/spec.md:53`: `embassy-stm32` v0.6.0 `src/usart/ringbuffered.rs:34-49,161` enables `w.set_idleie(true)` (IDLE wakeup on gaps > 1 byte time) and falls back to DMA HT/TC (`RING_BYTES / 2` or `RING_BYTES`) only on continuous zero-idle streams. `measure_modeled_dma_override_latency_us` (`git log -S`: `a34e0ba`) checks a test-local formula against `RC_USART6_DMA_RING_BYTES = 32` (`a34e0ba`, `82f6035`).
- `crates/bbnav/src/soak.rs:122-125,148-151,206,221-225,240-250,894-906`, `crates/bbnav/src/soak/fault.rs:113-703`, `crates/bbnav/src/main.rs:277`: `SimulatedLink::with_artificial_heartbeat_hold_us` (`git log -S`: `c87294e`, `cf9f7d4`; sole caller `soak.rs:897`) is a public production test knob; `soak.rs:206` uses command-seen state (`last_rx_cmd.is_some()`) for the arm gate, and `soak.rs:899` checks only `> 200_000 + max_loop_dt_us` (one tick, not `4 * max_loop_dt_us`). `fault.rs:470-594` runs all live detectors on `(out, safe_env)` returned by `node.step_1khz(now_mcu_us)`, with zero negative controls.
- Host check: `cargo-mutants 27.1.0` was installed on this host per owner authorization (2026-12-17) and ran baseline (`origin/main`) vs replacement mutation comparisons on `mux.rs` and `mixer.rs`.

## Goals / Non-Goals

- **Goals:** Replace self-restating `mux.rs` and `mixer.rs` oracles with hand-derived literal tables confirmed by scoped baseline-vs-replacement `cargo mutants`; add attributed PX4 CRSF hardware captures; replace the self-defined `rc_link.rs` latency loop with chunk-split/idle-delimited override checks and accurate wakeup docs; remove the production soak knob and add knob-free negative controls to `run_soak` and `run_fault_campaign`.
- **Non-Goals:** Changing vehicle safety-path behavior, resizing `USART6` DMA ring (`32` B), modifying `bbnav` CLI flags, or claiming host arithmetic measures hardware latency.

## Decisions

### Decision 1: Hand-derived literal tables in `mux.rs` and `mixer.rs`
- **Option A (Recommended):** Delete `deterministic_history_matches_independent_reference_oracle_and_transition_counts` (`mux.rs:2442-2987`) and add concise, table-driven multi-step scenarios asserting literal `(armed, has_launched, authority, command, transitions)` tuples across pre-arm, override, teleop deadman, autonomous disarm, launch dwell, 10 s ground auto-disarm, 30 s airborne failsafe, and transition-counter edges. In `mixer.rs`, replace all formula-restating `exp_*` blocks (`:1464-1477,1892-1932,2020-2053,2107-2109,2144-2177`) with hand-derived numeric literal tables (closed-form derivation comments without reading production constants or calling `allocate_differential_thrusters`).
  - *Cost:* Net ~350 lines deleted in `mux.rs`, ~100 lines rewritten in `mixer.rs`; zero production changes.
  - *Blast radius:* `#[cfg(test)]` only; gain, sign, timeout, or state-machine regressions fail literal assertions.
  - *Forecloses:* Mirroring `CommandMux` logic inside a PRNG test loop.
- **Option B:** Freeze the PRNG trace's current `MuxOutput` stream as a generated golden fixture.
  - *Cost:* ~100 lines of serialized trace literals.
  - *Blast radius:* Pins current behavior without independent derivation from requirements.
  - *Forecloses:* Spec-traceable hand-derived assertions.
- **Adopter seam:** None (test-only); future gain or transition edits must update literal expectations explicitly.

### Decision 2: Curated inline PX4 CRSF captures with separate raw-tick and PWM tolerance checks
- **Option A (Recommended):** Embed curated representative single-read and split-read captures from `PX4/PX4-Autopilot` `test_data/crsf_rc_channels.txt` (`1fb5353a6026b13282b281559142fa25395b1926`) directly in `crates/bbcrsf/src/lib.rs` (matching `ghst.rs`). Keep exact 11-bit raw tick assertions separate from clamped `ticks_to_bipolar`/`ticks_to_unipolar` normalization; compare unpacked ticks against PX4 `DECODED` PWM µs values using `crsf.cpp:244-255` linear scaling (`988 + (ticks - 172) * 1024 / 1639`, truncated to `u16`, tolerance `<= 10 us` per `RCTest.cpp:115`). Keep existing boundary/extension/telemetry tests and add BSD-3-Clause header + `THIRD_PARTY_NOTICES` entry.
  - *Cost:* ~100 lines in `bbcrsf/src/lib.rs` + ~10 lines in `THIRD_PARTY_NOTICES`; `#![no_std]` with zero filesystem I/O.
  - *Blast radius:* Test-only + provenance notices; uniform with `ghst.rs`.
  - *Forecloses:* Replaying all 2,408 repetitive capture frames from disk.
- **Option B:** Vendor the full 684 KB `crsf_rc_channels.txt` under `crates/bbcrsf/tests/fixtures/` with a `std` integration test.
  - *Cost:* +684 KB git history plus a file parser harness.
  - *Blast radius:* Repo bloat and divergence from `ghst.rs`'s compact inline capture style.
  - *Forecloses:* Keeping `bbcrsf` test vectors compact and uniform.
- **Adopter seam:** `crates/bbcrsf/src/lib.rs` carries the upstream BSD-3-Clause header mirrored in `THIRD_PARTY_NOTICES` (`PROVENANCE.md` § 2.3).

### Decision 3: Keep `RC_USART6_DMA_RING_BYTES = 32`, document IDLE + HT/TC wakeup, replace latency loop
- **Option A (Recommended):** Keep `RC_USART6_DMA_RING_BYTES = 32` unchanged (preserves `firmware-bsp/spec.md:53` and continuous zero-idle HT/TC fallback). Update doc comments in `rc_link.rs:423-428` and `ark_h7.rs:1501-1505` to state both STM32 IDLE-line wakeup (intermittent frames) and 16-byte HT/TC stride (continuous zero-idle fallback), and accurately state hardware evidence per `docs/hardware/bench-verification-m1b.md` §1–2 and `#156`. Replace `measure_modeled_dma_override_latency_us` and `circular_dma_32b_ring_bounds_modeled_wakeup_under_2ms_for_all_frame_lengths_and_phases` (`rc_link.rs:2130-2334`) with `16`-byte half-ring chunk-split and idle-delimited override delivery tests across all supported CRSF (`26..=64` B) and GHST (`14..=18` B) frame lengths and all `32` ring phases; update `openspec/specs/crsf-mux/spec.md:79`.
  - *Cost:* ~60 lines net deletion in `rc_link.rs`, doc comments in `rc_link.rs`/`ark_h7.rs`, 1-line spec update.
  - *Blast radius:* Zero firmware binary or runtime change; removes self-defined latency claims while preserving real chunk-split ingest coverage.
  - *Forecloses:* Nothing; enlarging the ring stays a separate hardware-measured decision if future bench testing (`#156`) observes overruns.
- **Option B:** Resize `RC_USART6_DMA_RING_BYTES` (e.g., to `64`/`128` B) relying on IDLE-line wakeup alone.
  - *Cost:* Changes firmware DMA buffer, `firmware-bsp/spec.md`, and `crsf-mux/spec.md`.
  - *Blast radius:* Alters safety-path firmware outside #49's test-oracle scope and drops the continuous-stream HT/TC bound.
  - *Forecloses:* Continuous zero-idle `< 2 ms` HT/TC fallback.
- **Adopter seam:** `RC_USART6_DMA_RING_BYTES` remains `32`; bench `#56` (`docs/hardware/bench-verification-m1b.md` §1–2) measured sustained `55.5 Hz` `GHST` reception (`>50,000` frames, `0` overruns) without a frame-to-override latency trace, so physical end-to-end override latency remains unmeasured here and deferred to post-MVP bench issue `#156`.

### Decision 4: Knob-free negative controls in `run_soak` and `run_fault_campaign`
- **Option A (Recommended, per judge ruling #1):**
  1. In `crates/bbnav/src/soak.rs`, keep `SoakTransport` and command-seen state (`seen_rx_cmd: bool`) for the arm gate at `:206`, and delete `heartbeat_hold_us` and `pub fn with_artificial_heartbeat_hold_us` (`:125,148-151,240-250`). Replace `:894-906` with a `#[cfg(test)]` `SoakTransport` wrapper injecting one fresh, advancing `CompanionCommand` about `30 ms` into blackout, asserting a bracketed `observed_blackout_to_failsafe_us` strictly above `200_000 + 4 * u64::from(sum.max_loop_dt_us)` and `!sum.passed()`.
  2. In `crates/bbnav/src/soak/fault.rs`, keep concrete `VirtualReflexNode` and `pub fn run_fault_campaign(seed, ticks)` unchanged; pass ONLY the step operation to a private campaign loop (`run_fault_campaign_with_step`), using `VirtualReflexNode::step_1khz` normally. Test closures step the real node and alter only selected tick results `(out, safe_env)` for each observable fault (overdue blackout failsafe, missed stale-teleop deadman, delayed 1-tick CRSF override preemption, non-finite/disarmed-motion output), confirming the same seed and duration pass unaltered, asserting the specific violation counter, and requiring `invariants_hold()` to fail.
  - *Cost:* Deletes ~18 lines of production knob code; adds 1 private step-closure parameter + ~90 lines of `#[cfg(test)]` negative controls.
  - *Blast radius:* Removes unused-in-production `with_artificial_heartbeat_hold_us` (zero non-test callers); CLI and determinism pins stay identical.
  - *Forecloses:* Production trait/wrapper machinery for byte feeds, telemetry, and counters.
- **Option B:** Wrap `VirtualReflexNode` in a production `CampaignMcu` trait forwarding all methods.
  - *Cost:* Extra trait + forwarding boilerplate with no additional detector coverage (rejected in judge ruling #1).
  - *Blast radius:* Unnecessary abstraction in production code.
  - *Forecloses:* Keeping `fault.rs` minimal around `VirtualReflexNode`.
- **Adopter seam:** `SimulatedLink::with_artificial_heartbeat_hold_us` is removed; `run_soak`, `run_fault_campaign`, and CLI flags are unchanged.

### Decision 5: Scoped `cargo mutants` baseline vs replacement comparison on `mux.rs` and `mixer.rs`
- **Option A (Recommended, per judge ruling #1):** Run scoped `cargo mutants` on `crates/bbcore/src/mux.rs` and `crates/bbcore/src/mixer.rs` on both the baseline (`origin/main`) and replacement using the same `cargo-mutants` version and settings on a host with the tool. Report comparable per-file results (`caught`/`missed`/`unviable`/`timeout`) and require no increase in survivors. Keep this acceptance criterion open until both runs complete; manual `cp` + `shasum -a 256` checks may supplement but never replace it.
  - *Cost:* Requires `cargo-mutants` installed on this host (or an owner-approved host) before closing #49.
  - *Blast radius:* Meets #49's explicit Definition of Done without waiving generated-mutant coverage.
  - *Forecloses:* Closing #49 on hand-picked manual mutations alone without an owner waiver.
- **Option B:** Owner explicitly waives #49's `cargo mutants` DoD in favor of `.agents/protocol.md:29` scoped non-destructive `cp` + `shasum -a 256` before/after comparison.
  - *Cost:* Zero host installs.
  - *Blast radius:* Hand-picked mutations can miss regressions among other generated mutants; requires explicit owner waiver.
  - *Forecloses:* Automated full-file mutant comparison on #49.
- **Adopter seam:** None.

## Risks / Trade-offs

- **Standing rulings:** Preserves `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` § 5 with zero vehicle behavior changes.
- **Evidence level:** All checks in this change are `modelled` (host tests, PX4 hardware UART captures, scoped `cargo mutants`) and `compile-checked` (`bsp-ark-h7` / `bsp-lucid-h7` ELFs); bench `#56` (`docs/hardware/bench-verification-m1b.md` §1–2) measured sustained `55.5 Hz` `GHST` reception (`>50,000` frames, `0` overruns) with no frame-to-override latency trace, so live STM32H743 `USART6` end-to-end override latency remains unmeasured here and deferred to `#156`.
- **Clean-room provenance:** Only Tier-1 BSD-3-Clause `PX4/PX4-Autopilot` `test_data/crsf_rc_channels.txt` is referenced, with full header and `THIRD_PARTY_NOTICES` attribution.

## Migration Plan

1. Settle Open Question 1 (`cargo-mutants` host availability vs owner waiver) and obtain proposal approval at the `ateam state spec-queue` digest, clearing Task 1's hold.
2. Execute Tasks 2–5 with baseline vs replacement `cargo mutants` evidence, merge spec deltas, pass `task verify` and cross-provider review, and archive `openspec/changes/independent-oracles-49/`. Rollback: `git revert` the squash commit.

## Open Questions

1. **Revised proposal approval (Round-1 review Finding 3 hardware-evidence correction):** `design.md` was updated after Round-1 review (`#issuecomment-7816250202`) to correct the `RC_USART6_DMA_RING_BYTES = 32` hardware evidence statements against `docs/hardware/bench-verification-m1b.md` §1–2 and `#156` (noting that `#56` measured sustained `55.5 Hz` `GHST` reception with `0` overruns and no frame-to-override latency trace, so physical end-to-end override latency remains unmeasured here and deferred to `#156`), align Decision 3's frame-length sweep (`26..=64` B CRSF, `14..=18` B GHST), and fix PX4 line references (`crsf.cpp:244-255`, `RCTest.cpp:115`). Approving the new `ateam state spec-queue` digest re-approves Option A on Decisions 1–5 (`Hold: OPEN-Q proposal awaits owner approval` stays open until approved).
