# Design: Exercise dead command producer with live Pings in fault-soak (#115)

## Context

Inventory opened on `origin/main` (`5915aad`) in this session:
- `crates/bbnav/src/soak/fault.rs:52-101`: `CampaignReport` (re-exported by `crates/bbnav/src/lib.rs:29` and `crates/bbnav/src/soak.rs:6`) holds `min/max_blackout_to_failsafe_us`, `min/max_stale_teleop_to_zero_us`, `deadline_window_violations`, and health counters checked in `pub const fn invariants_hold(&self) -> bool`.
- `crates/bbnav/src/soak/fault.rs:176-185,249-260,315-333`: the `10_000`-tick cycle defines `in_kill9_blackout` (`1_500..2_200`) and `in_wire_pull` (`2_600..3_050`), and gates `Hello` (`:319-324`), `Ping` (`:328-333`), and `CompanionCommand` (`:395-478`) behind `!in_kill9_blackout && !in_wire_pull`. Neither phase keeps `Ping`/`Hello` alive while stopping commands.
- `crates/bbnav/src/soak/fault.rs:336-392,458,616`: compound stochastic faults (`tick % 53`), `+8 ms` command skew, and `7.5 ms` return-delay spikes activate at `phase_tick >= 6_000`.
- `crates/bbnav/src/soak/fault.rs:395-428`: frozen-stick teleop (`3_500..4_150`) keeps sending advancing `CompanionCommand` frames every 40 ticks (`:412-428`).
- `crates/bbnav/src/soak/fault.rs:680-858`: `100k`-tick test pins `crc_error_count == 847` and `schema_mismatch_count == 2_393` (`:704-705`), and knob-free negative controls use private `run_fault_campaign_with_step` (`:122-125`) over `1_675..1_730`, `3_750..3_850`, `4_200..5_200`, and tick `500`.
- `crates/bbnav/src/trunk.rs:355-387,916-972`: `CompanionTrunkCore::snapshot` already exposes `clock_locked`, `valid_clock_samples`, `rx_pong_frames`, `tx_pings_sent`, `tx_hellos_sent`, and `tx_commands_sent`; `ingest_rx_bytes` updates `clock_sync` only on matched in-flight `Ping`/`Pong` pairs (`:937-968`).
- `crates/bbnav/src/main.rs:322-340`: `bbnav fault-soak` invokes `run_fault_campaign(0xB07B_071C_5EED_0001, 100_000)` and prints one summary line; no other crate depends on `bbnav` or constructs `CampaignReport` literals.
- `crates/bbsim/src/reflex_node.rs:1536-1646`: standalone closed-loop test exercises dead producer with `40 Hz` `Ping` + `1 Hz` `Hello`, separate from `run_fault_campaign`. `firmware/bbpilot/src/main.rs:231` holds outputs disarmed (`board.enforce_disarmed()`).
- `openspec/specs/fault-soak/spec.md:6-24`: promises dead-producer command dropouts while `40 Hz` `Ping`s continue in the seeded campaign.

## Goals / Non-Goals

- **Goals:** Add a distinct command-only outage phase to `run_fault_campaign`; count completed phases; verify live matched `Ping`/`Pong` continuity (and `Hello` activity with zero commands sent); record and enforce raw dead-producer failsafe transition ages in `(200_000, 200_000 + dt_us]`; fail closed if the phase never ran; add knob-free negative controls.
- **Non-Goals:** Altering `firmware/bbpilot`, `bbcore`, `bbwire`, `bbnav::trunk`, `run_soak`, `run_hitl_soak`, CLI flags, or gate files.

## Decisions

### Decision 1: Dead-producer phase placement in the 10,000-tick cycle
- **Option A (Recommended):** Place `in_dead_producer` at `5_900..6_350` (450 ticks) after 400 ms recovery (`5_500..5_900`), with 150 ms recovery (`6_350..6_500`) and compound stochastic faults shifted from `6_000..10_000` to `6_500..10_000`.
  - *Cost:* Adjusts 3 `phase_tick >= 6_000` checks to `>= 6_500` and re-measures the 2 seed determinism pins at `fault.rs:704-705`.
  - *Blast radius:* Leaves all `0..5_500` phases and existing negative-control windows (`1_675..1_730`, `3_750..3_850`, `4_200..5_200`, `500`) unchanged; naturally spans `phase_tick == 6_000` so both `40 Hz` `Ping`/`Pong` (8 pre-failsafe + 10 post-failsafe = 18 per cycle) and `1 Hz` `Hello` fire cleanly before the `200 ms` deadline with zero stochastic RTT-spike interference.
  - *Forecloses:* Keeping `6_000..6_500` in the stochastic mix (`35,000` stochastic ticks remain per `100k` run).
- **Option B:** Fit dead-producer into `5_600..5_950` inside the existing `5_500..6_000` gap.
  - *Cost:* Avoids shifting `6_000..10_000`, but narrows recovery to `100 ms`/`50 ms` and never crosses a `1_000`-tick `Hello` boundary.
  - *Blast radius:* Shorter post-failsafe hold (`~150 ms` vs `~270 ms`) and omits `1 Hz` `Hello` non-refresh during the outage.
  - *Forecloses:* Exercising `1 Hz` `Hello` during dead-producer without altering the `1 Hz` cadence.
- **Adopter seam:** `bbnav fault-soak` (`100_000` ticks) and `>= 10_000`-tick callers run 1+ full cycles; callers passing `< 6_350` ticks now get `invariants_hold() == false` because no dead-producer phase completes.

### Decision 2: `CampaignReport` exported fields and `invariants_hold()` checks
- **Option A (Recommended):** Add 5 `pub` fields to `CampaignReport` (`dead_producer_phases: u32`, `dead_producer_pongs_observed: u32`, `dead_producer_ping_pong_violations: u64`, `min_dead_producer_to_failsafe_us: u64`, `max_dead_producer_to_failsafe_us: u64`), keeping `min/max_blackout_to_failsafe_us` dedicated to `kill-9` + `wire-pull`. Require `dead_producer_phases > 0`, `dead_producer_pongs_observed > 0`, `dead_producer_ping_pong_violations == 0`, `min_dead_producer_to_failsafe_us > COMPANION_TIMEOUT_US`, `max_dead_producer_to_failsafe_us <= COMPANION_TIMEOUT_US + max_dt_us`, and `min_dead_producer_to_failsafe_us <= max_dead_producer_to_failsafe_us` in `invariants_hold()`. Print dead-producer counts and max age in `bbnav fault-soak` stdout (`main.rs:325`).
  - *Cost:* 5 fields on `CampaignReport`, ~60 lines in `fault.rs`, 1 `println!` update in `main.rs`.
  - *Blast radius:* Exported struct in `bbnav`; no workspace crate depends on `bbnav` or builds `CampaignReport` literals.
  - *Forecloses:* Conflating dead-producer transition ages with `kill-9`/`wire-pull` blackouts or folding link-continuity loss into `deadline_window_violations`.
- **Option B:** Keep `CampaignReport` unchanged and fold dead-producer timing/errors into `min/max_blackout_to_failsafe_us` and `deadline_window_violations`.
  - *Cost:* Zero struct change, but callers cannot observe phase count, `Ping`/`Pong` continuity, or distinct dead-producer transition age, failing #115's acceptance criteria.
  - *Blast radius:* Masks regressions where dead-producer fails to run while `kill-9` still populates blackout metrics.
  - *Forecloses:* Separate observability of dead-producer coverage.
- **Adopter seam:** External code constructing `CampaignReport` by struct literal fails to compile until updated; callers checking `invariants_hold()` automatically enforce the new gate.

### Decision 3: `Ping`/`Pong` continuity checks and knob-free negative controls
- **Option A (Recommended):** On every `tick.is_multiple_of(25)` during `in_dead_producer`, compare `core.snapshot` across Step 5 unconditionally (even when `mcu_tx_scratch` is empty) to require `ping_sent_this_tick`, `rx_pong_frames + 1`, `valid_clock_samples + 1`, and `clock_locked == true`, splitting observed `Pong`s into pre-failsafe and post-failsafe counts and incrementing `dead_producer_ping_pong_violations` on any miss. At `phase_tick == 6_349`, increment `dead_producer_phases` only if failsafe transitioned, `pongs_before > 0 && pongs_after > 0`, `tx_hellos_sent` advanced, `tx_commands_sent` did not advance, and phase `Ping`/`Pong` violations are zero (otherwise record the specific violation). Add `#[cfg(test)]` negative controls via `run_fault_campaign_with_step`: overdue failsafe (`6_075..6_130`), post-failsafe escape (`6_150`), dropped `Pong` (draining `node.poll_companion_tx` at tick `6_000`), and short run (`ticks = 5_950` -> `dead_producer_phases == 0`).
  - *Cost:* Reuses `CompanionTrunkCore::snapshot` and existing `run_fault_campaign_with_step`; zero production fault knobs.
  - *Blast radius:* Confined to `crates/bbnav/src/soak/fault.rs`.
  - *Forecloses:* Passing if `Ping` stops, any `Pong` drops, `ClockSync` unlocks, or a command leaks into the outage.
- **Option B:** Check only `valid_clock_samples > start` at phase end.
  - *Cost:* Fewer lines, but passes even if most `Pong`s drop or all `Pong`s occur only after failsafe.
  - *Blast radius:* Weakens continuity guarantee.
  - *Forecloses:* Per-`Ping` continuity detection.
- **Adopter seam:** None; `run_fault_campaign(seed, ticks)` signature stays unchanged.

## Risks / Trade-offs

- **Evidence level:** `modelled` host simulation (`CompanionTrunkCore` + `VirtualReflexNode`) and `compile-checked` firmware builds; live bench hardware testing of dead-producer liveness belongs to `bbnav hitl-soak` (`#9`) and bench closeout (`#56`).
- **Determinism pins:** Shifting the stochastic window from `6_000` to `6_500` updates the two seed-specific `crc_error_count` / `schema_mismatch_count` pins (`fault.rs:704-705`), keeping both non-trivial and deterministic.

## Migration Plan

1. Approve this proposal + design digest (`ateam state spec-queue`) and clear Task 1's hold.
2. Implement Tasks 2–4, run scoped `cargo mutants` on `crates/bbnav/src/soak/fault.rs`, pass `task verify` and cross-provider review, and archive `openspec/changes/fault-soak-dead-producer-115/`. Rollback: `git revert` the squash commit.

## Open Questions

None blocking: approving the `ateam state spec-queue` digest accepts Option A on Decisions 1–3 unless the owner or judge selects another option.
