# Design: Replace self-restating test oracles with independent ones

## Context

- `crates/bbcore/src/mux.rs:1472-1479,2442-2987`: `deterministic_history_matches_independent_reference_oracle_and_transition_counts` (545 lines) duplicates every internal state field and branch of `update_crsf`, `update_companion_command`, and `step` line-by-line.
- `crates/bbcore/src/mixer.rs:1464-1477,1849-2179`: `domain_p4_failsafe_actions_and_prelaunch_ground_idle_avoid_unbounded_hover_or_ekf_velocity` and `heading_frame_and_outer_loop_formulas_match_independent_oracle_across_all_domains` compute `exp_*` values by repeating production formulas with `QUAD_*`, `ROVER_*`, `BOAT_*` constants and calling `allocate_differential_thrusters`.
- `crates/bbcrsf/src/lib.rs:382-488`, `crates/bbcrsf/src/ghst.rs:1-38,887-960`, `THIRD_PARTY_NOTICES:5-31`: `ghst.rs` already embeds BSD-3-Clause hardware captures from `PX4/PX4-Autopilot` `test_data/ghst_rc_channels.txt`; `lib.rs` uses only self-made CRSF frames. Tier-1 `PX4/PX4-Autopilot` `test_data/crsf_rc_channels.txt` (`1fb5353a6026b13282b281559142fa25395b1926`) contains 2,408 hardware UART captures (961 split-read, 952 distinct decoded vectors spanning `988..=2010 us` via `src/lib/rc/crsf.cpp:217-228`, checked in `src/lib/rc/rc_tests/RCTest.cpp:69-153`).
- `crates/bbcrsf/src/rc_link.rs:423-429,2130-2334`, `firmware/bbpilot/src/bsp/ark_h7.rs:1501-1506,1627-1628`, `openspec/specs/crsf-mux/spec.md:79`, `openspec/specs/firmware-bsp/spec.md:53`: `embassy-stm32` v0.6.0 `src/usart/ringbuffered.rs:34-49,161` enables `w.set_idleie(true)` (IDLE line wakeup on intermittent gaps > 1 byte time) and falls back to DMA half/full transfer (`RING_BYTES / 2` or `RING_BYTES`) only on continuous zero-idle streams. `measure_modeled_dma_override_latency_us` (`git log -S`: added in `a34e0ba`) checks a test-local byte-time formula against `RC_USART6_DMA_RING_BYTES = 32` (`a34e0ba`, `82f6035`).
- `crates/bbnav/src/soak.rs:125,148-151,240-250,894-906`, `crates/bbnav/src/soak/fault.rs:113-703`, `crates/bbnav/src/main.rs:277`: `SimulatedLink::with_artificial_heartbeat_hold_us` (`git log -S`: `c87294e`, `cf9f7d4`; sole caller `soak.rs:897`) is a public production test knob; `fault.rs` hardcodes `VirtualReflexNode::new(VehicleDomain::Rover)` and has one positive test with zero negative controls.
- Host check: `cargo-mutants` is not installed (`command -v cargo-mutants` absent); `.agents/protocol.md:29` sanctions non-destructive `cp` + `shasum -a 256` when `cargo-mutants` is absent.

## Goals / Non-Goals

- **Goals:** Replace self-restating `mux.rs` and `mixer.rs` oracles with hand-derived literal tables preserving or improving mutation catch rate; add attributed PX4 CRSF hardware UART captures; replace the self-defined `rc_link.rs` latency arithmetic test with honest chunk-split/idle-delimited override checks and accurate wakeup docs; remove the production soak test knob and add knob-free negative controls to both `run_soak` and `run_fault_campaign`.
- **Non-Goals:** Changing vehicle runtime/safety-path behavior, resizing `USART6` DMA ring (`32` bytes), modifying `bbnav` CLI flags, or claiming host arithmetic measures hardware latency.

## Decisions

### Decision 1: Hand-derived literal tables in `mux.rs` and `mixer.rs`
- **Option A (Recommended):** Delete `deterministic_history_matches_independent_reference_oracle_and_transition_counts` (`mux.rs:2442-2987`) and add concise, table-driven multi-step scenarios asserting literal `(armed, has_launched, authority, command, transitions)` tuples across pre-arm, override, teleop deadman, autonomous disarm, launch dwell, 10 s ground auto-disarm, 30 s airborne failsafe, and transition-counter edges. In `mixer.rs`, replace all formula-restating `exp_*` blocks (`:1464-1477,1892-1932,2020-2053,2107-2109,2144-2177`) with hand-derived numeric literal tables (showing closed-form derivation comments without reading production constants or calling `allocate_differential_thrusters`).
  - *Cost:* Net ~350 lines deleted in `mux.rs`, ~100 lines rewritten in `mixer.rs`; zero production changes.
  - *Blast radius:* `#[cfg(test)]` only; gain, sign, timeout, or state-machine regressions fail literal assertions.
  - *Forecloses:* Mirroring `CommandMux` logic inside a PRNG test loop.
- **Option B:** Freeze the PRNG trace's current `MuxOutput` stream as a generated golden fixture.
  - *Cost:* ~100 lines of serialized trace literals.
  - *Blast radius:* Pins current behavior without independent derivation from requirements.
  - *Forecloses:* Spec-traceable hand-derived assertions.
- **Adopter seam:** None (test-only); future gain or transition edits must update literal expectations explicitly.

### Decision 2: Curated inline PX4 CRSF captures vs vendoring the full 684 KB capture file
- **Option A (Recommended):** Embed curated representative frames (single-read and split-read, covering min/mid/max sticks and switches across channels `0..=15`) from `PX4/PX4-Autopilot` `test_data/crsf_rc_channels.txt` (`1fb5353a6026b13282b281559142fa25395b1926`) directly in `crates/bbcrsf/src/lib.rs` (matching `ghst.rs`), asserting exact 11-bit raw tick decode and PX4 `DECODED` PWM µs parity via `ticks_to_bipolar`/`ticks_to_unipolar`, keeping existing boundary/extension/telemetry tests, and adding full BSD-3-Clause provenance header + `THIRD_PARTY_NOTICES` entry.
  - *Cost:* ~100 lines in `bbcrsf/src/lib.rs` + ~10 lines in `THIRD_PARTY_NOTICES`; stays `#![no_std]` with zero filesystem I/O.
  - *Blast radius:* Test-only + provenance notices; uniform with `ghst.rs`.
  - *Forecloses:* Replaying all 2,408 repetitive capture frames from disk.
- **Option B:** Vendor the full 684 KB `crsf_rc_channels.txt` under `crates/bbcrsf/tests/fixtures/` with a `std` integration test.
  - *Cost:* +684 KB git history plus a file parser harness.
  - *Blast radius:* Repo bloat and divergence from `ghst.rs`'s compact inline capture style.
  - *Forecloses:* Keeping `bbcrsf` test vectors compact and uniform.
- **Adopter seam:** `crates/bbcrsf/src/lib.rs` carries the upstream BSD-3-Clause header mirrored in `THIRD_PARTY_NOTICES` (`PROVENANCE.md` § 2.3).

### Decision 3: Keep `RC_USART6_DMA_RING_BYTES = 32`, document IDLE + HT/TC wakeup, replace latency loop
- **Option A (Recommended):** Keep `RC_USART6_DMA_RING_BYTES = 32` unchanged (preserves `firmware-bsp/spec.md:53` and zero-idle continuous-stream HT/TC fallback). Update doc comments in `rc_link.rs:423-428` and `ark_h7.rs:1501-1505` to state both STM32 IDLE-line wakeup (intermittent frames) and 16-byte HT/TC stride (continuous zero-idle fallback). Replace `measure_modeled_dma_override_latency_us` and `circular_dma_32b_ring_bounds_modeled_wakeup_under_2ms_for_all_frame_lengths_and_phases` (`rc_link.rs:2130-2334`) with direct `16`-byte half-ring chunk-split and idle-delimited override delivery tests across standard/extended CRSF (`26`, `64` B) and GHST (`14`, `18` B) frames and ring phases; update `openspec/specs/crsf-mux/spec.md:79`.
  - *Cost:* ~60 lines net deletion in `rc_link.rs`, doc comments in `rc_link.rs`/`ark_h7.rs`, 1-line spec update.
  - *Blast radius:* Zero firmware binary or runtime change; removes self-defined latency claims while preserving real chunk-split ingest coverage.
  - *Forecloses:* Nothing; enlarging the ring stays a separate hardware-measured decision if bench #56 observes overruns.
- **Option B:** Resize `RC_USART6_DMA_RING_BYTES` (e.g., to `64`/`128` B) relying on IDLE-line wakeup alone.
  - *Cost:* Changes firmware DMA buffer, `firmware-bsp/spec.md`, and `crsf-mux/spec.md`.
  - *Blast radius:* Alters safety-path firmware outside #49's test-oracle scope and drops the continuous-stream HT/TC bound.
  - *Forecloses:* Continuous zero-idle `< 2 ms` HT/TC fallback.
- **Adopter seam:** `RC_USART6_DMA_RING_BYTES` remains `32`; hardware override latency remains `measured` on bench (#56).

### Decision 4: Knob-free negative controls in `run_soak` and `run_fault_campaign`
- **Option A (Recommended):** Delete `heartbeat_hold_us` and `pub fn with_artificial_heartbeat_hold_us` from `SimulatedLink` (`soak.rs:125,148-151,240-250`); replace `soak.rs:894-906` with a `#[cfg(test)]`-only `OverdueFailsafeTransport` wrapping `SimulatedLink` that injects re-stamped wire `CompanionCommand` frames with advancing `seq` for `+30_000 us` into blackout so `VirtualReflexNode` genuinely enters `McuFailsafe` late and `run_soak` rejects it. In `fault.rs`, add a private module-local trait `CampaignMcu` implemented for `VirtualReflexNode` (`run_fault_campaign` keeps its exact public signature and zero production fault branches) plus `#[cfg(test)]` faulty `CampaignMcu` wrappers confirming `run_fault_campaign_on` + `CampaignReport::invariants_hold()` catch overdue blackout failsafe, missed teleop deadman, missed 1-tick CRSF override preemption, and non-finite/disarmed-motion outputs.
  - *Cost:* Deletes ~18 lines of production knob code; adds ~45 lines of private trait plumbing + ~120 lines of `#[cfg(test)]` negative controls.
  - *Blast radius:* Removes unused-in-production `with_artificial_heartbeat_hold_us` (zero non-test callers); CLI and determinism pins stay identical.
  - *Forecloses:* External callers using `SimulatedLink::with_artificial_heartbeat_hold_us`.
- **Option B:** Unit-test `CampaignReport::invariants_hold()` on hand-built structs without running `run_fault_campaign`.
  - *Cost:* ~20 lines.
  - *Blast radius:* Never exercises `run_fault_campaign`'s live detector loops (`fault.rs:472-594`).
  - *Forecloses:* End-to-end negative controls on `run_fault_campaign`.
- **Adopter seam:** `SimulatedLink::with_artificial_heartbeat_hold_us` is removed; `run_soak`, `run_fault_campaign`, and CLI flags are unchanged.

### Decision 5: Scoped mutation comparison without `cargo-mutants` installed
- **Option A (Recommended):** Per `.agents/protocol.md:29`, run an identical scoped set of non-destructive `cp` + `shasum -a 256` mutations on `mux.rs` and `mixer.rs` (covering replaced branches, timeouts, gains, signs, clamps, and transition counters) before and after removing the mirror tests, confirming same or fewer survivors.
  - *Cost:* Zero host dependency changes; deterministic, reproducible evidence recorded in handoff.
  - *Blast radius:* Verification method only.
  - *Forecloses:* Nothing; `cargo mutants -p bbcore -f mux.rs -f mixer.rs` can also run whenever installed.
- **Option B:** Pause #49 until `cargo-mutants` is installed on the host.
  - *Cost:* External host setup blocking M1b queue progress.
  - *Blast radius:* Delays #49 without changing the deliverable.
  - *Forecloses:* Completing #49 with the sanctioned `protocol.md` § 3 fallback.
- **Adopter seam:** None.

## Risks / Trade-offs

- **Standing rulings:** Preserves `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` § 5 with zero vehicle behavior changes.
- **Evidence level:** All checks are `modelled` (host tests, PX4 hardware UART captures, non-destructive mutations) and `compile-checked` (`bsp-ark-h7` / `bsp-lucid-h7` ELFs); live STM32H743 `USART6` DMA override latency remains `measured` on bench (#56).
- **Clean-room provenance:** Only Tier-1 BSD-3-Clause `PX4/PX4-Autopilot` `test_data/crsf_rc_channels.txt` is referenced, with full header and `THIRD_PARTY_NOTICES` attribution.

## Migration Plan

1. Obtain approval on `proposal.md`, `design.md`, and spec deltas at the `ateam state spec-queue` digest, clearing Task 1's hold.
2. Execute Tasks 2–5 with before/after mutation evidence, merge spec deltas, pass `task verify` and cross-provider review, and archive `openspec/changes/independent-oracles-49/`. Rollback: `git revert` the squash commit.

## Open Questions

All five decisions carry a recommended option (Option A on Decisions 1–5) so one approval at the `ateam state spec-queue` digest settles them all: (1) hand-derived literal tables in `mux.rs`/`mixer.rs`, (2) curated inline PX4 CRSF captures with BSD-3-Clause attribution, (3) keep `RC_USART6_DMA_RING_BYTES = 32` while documenting IDLE + HT/TC wakeup and replacing the latency loop with chunk-split override checks, (4) delete `with_artificial_heartbeat_hold_us` and add knob-free test negative controls to both `run_soak` and `run_fault_campaign`, and (5) accept `.agents/protocol.md` § 3 `cp` + `shasum -a 256` before/after scoped mutation checks while `cargo-mutants` is absent on this host. `Hold: OPEN-Q proposal awaits owner approval` stays open until approved.
