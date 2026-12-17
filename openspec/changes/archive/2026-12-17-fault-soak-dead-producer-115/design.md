# Design: Exercise dead command producer with live Pings in fault-soak (#115)

## Context

Inventory opened on `origin/main` (`5915aad`) in this session:
- `crates/bbnav/src/soak/fault.rs:52-101`: `CampaignReport` (re-exported by `crates/bbnav/src/lib.rs:29` and `crates/bbnav/src/soak.rs:6`) holds `min/max_blackout_to_failsafe_us`, `min/max_stale_teleop_to_zero_us`, `deadline_window_violations`, and health counters checked in `pub const fn invariants_hold(&self) -> bool`.
- `crates/bbnav/src/soak/fault.rs:176-185,249-260,315-333`: the `10_000`-tick cycle defines `in_kill9_blackout` (`1_500..2_200`) and `in_wire_pull` (`2_600..3_050`), gating `Hello` (`:319-324`), `Ping` (`:328-333`), and `CompanionCommand` (`:395-478`) behind `!in_kill9_blackout && !in_wire_pull`. Neither keeps `Ping`/`Hello` alive while stopping commands.
- `crates/bbnav/src/soak/fault.rs:336-392,458,616`: compound stochastic faults (`tick % 53`), `+8 ms` command skew, and `7.5 ms` return-delay spikes activate at `phase_tick >= 6_000`.
- `crates/bbnav/src/soak/fault.rs:395-428,536-564`: frozen-stick teleop (`3_500..4_150`) keeps sending advancing commands every 40 ticks; `:536-564` checks command-loss failsafe per tick against `COMPANION_TIMEOUT_US + dt_us` from `last_valid_companion_rx_us`.
- `crates/bbnav/src/soak/fault.rs:680-858`: `100k`-tick test pins `crc_error_count == 847` and `schema_mismatch_count == 2_393` (`:704-705`); knob-free negative controls use private `run_fault_campaign_with_step` (`:122-125`) over tick `500`, `1_675..1_730`, `3_750..3_850`, and `4_200..5_200`.
- `crates/bbnav/src/trunk.rs:355-387,916-972`: `CompanionTrunkCore::snapshot` exposes `valid_clock_samples`, `tx_hellos_sent`, and `tx_commands_sent`; `ingest_rx_bytes` advances `valid_clock_samples` only when a decoded `Pong` matches an in-flight `Ping` and passes `ClockSync::observe` (`:937-968`).
- `crates/bbnav/src/main.rs:322-340`: `bbnav fault-soak` invokes `run_fault_campaign(0xB07B_071C_5EED_0001, 100_000)`; no other workspace crate depends on `bbnav` or constructs `CampaignReport` literals.
- `crates/bbsim/src/reflex_node.rs:1536-1646`: standalone closed-loop test exercises dead producer with `40 Hz` `Ping` + `1 Hz` `Hello`, separate from `run_fault_campaign`. `firmware/bbpilot/src/main.rs:231` holds outputs disarmed (`board.enforce_disarmed()`).
- `openspec/specs/fault-soak/spec.md:6-24`: promises dead-producer command dropouts while `40 Hz` `Ping`s continue in the seeded campaign.

## Goals / Non-Goals

- **Goals:** Add a distinct command-only outage phase (`900..1_350`) to `run_fault_campaign`; expose and require positive `dead_producer_phases`; verify per-`Ping` matched `ClockSync` continuity, `Hello` activity, zero commands sent, and per-tick failsafe timing in `(200_000, 200_000 + dt_us]` with sticky cross-cycle failures; prove failure via knob-free negative controls, independent transition-age assertion, truncated-run check, and isolated zero-phase report check.
- **Non-Goals:** Altering `firmware/bbpilot`, `bbcore`, `bbwire`, `bbnav::trunk`, `crates/bbnav/src/main.rs`, `run_soak`, `run_hitl_soak`, `6_000..10_000` stochastic schedule, or gate files.

## Decisions

### Decision 1: Dead-producer phase placement (`900..1_350`)
- **Option A (Recommended):** Suppress only nominal `CompanionCommand` at `phase_tick` `900..1_350` (450 ticks). Keep `40 Hz` `Ping` and `1 Hz` `Hello` on their existing schedule, resume nominal commands on `1_350..1_500`, and leave the compound stochastic mix at `6_000..10_000` unchanged.
  - *Cost:* Minimal edits inside `crates/bbnav/src/soak/fault.rs`; leaves all stochastic ticks (`40,000` per `100k` run) and RNG calls untouched so seed determinism pins (`:704-705`) stay preserved unless measured evidence shows a change.
  - *Blast radius:* Fits cleanly after startup (`0..120`) and the tick-`500` NaN control, spans `1_000` (`1 Hz` `Hello`) and `18` `Ping`s (`8` pre-failsafe, `10` post-failsafe), and leaves `150` ticks (`1_350..1_500`, `7` commands) to recover `CompanionAutonomous` before `kill-9` at `1_500`.
  - *Forecloses:* Nothing; existing `1_500..10_000` phases and controls remain untouched.
- **Option B:** Place dead-producer at `5_900..6_350` and shift compound stochastic faults to `6_500..10_000`.
  - *Cost:* Drops `5,000` stochastic ticks from the `100k` run and forces re-measuring seed pins (`:704-705`) without adding coverage.
  - *Blast radius:* Unnecessary schedule churn in `6_000..10_000`.
  - *Forecloses:* Preserving the existing `6_000..10_000` compound window and seed pins.
- **Adopter seam:** `bbnav fault-soak` (`100_000` ticks) and `>= 10_000`-tick runs hit every phase; runs ending before tick `1_350` report `dead_producer_phases == 0` and fail `invariants_hold()`.

### Decision 2: Minimal `CampaignReport` API and shared command-loss enforcement
- **Option A (Recommended):** Add only `pub dead_producer_phases: u32` to `CampaignReport` and require `self.dead_producer_phases > 0` in `invariants_hold()`. Reuse the existing command-loss deadline check (`:536-564`, keeping per-tick checking against `COMPANION_TIMEOUT_US + dt_us` from `last_valid_companion_rx_us`, clearing `awaiting_blackout_failsafe` only when `!in_kill9_blackout && !in_wire_pull && !in_dead_producer`), raw `min/max_blackout_to_failsafe_us`, and sticky `deadline_window_violations` across all three outages. Assert the actual dead-producer transition age independently in the step test via `run_fault_campaign_with_step`. Keep `crates/bbnav/src/main.rs` unchanged.
  - *Cost:* 1 new `pub` field on `CampaignReport`, minimal diff in `fault.rs`, zero changes to `main.rs`.
  - *Blast radius:* Exported struct in `bbnav`; no other workspace crate depends on `bbnav` or constructs `CampaignReport` literals. Sticky `deadline_window_violations` ensures one good cycle cannot mask a bad cycle.
  - *Forecloses:* Separate public min/max, `Pong`, and link-error fields on `CampaignReport` and extra CLI output fields not required by #115.
- **Option B:** Add 5 separate `pub` dead-producer fields (`dead_producer_phases`, `dead_producer_pongs_observed`, `dead_producer_ping_pong_violations`, `min/max_dead_producer_to_failsafe_us`) and update `main.rs` stdout.
  - *Cost:* Larger exported API surface, extra synthetic field tests, and CLI output churn beyond #115's requirements.
  - *Blast radius:* Avoidable public API expansion.
  - *Forecloses:* Minimal report surface.
- **Adopter seam:** External code constructing `CampaignReport` by struct literal must supply `dead_producer_phases`; callers checking `invariants_hold()` automatically fail closed if no dead-producer phase completes.

### Decision 3: Per-`Ping` matched clock-sample continuity and knob-free controls
- **Option A (Recommended):** On every `tick.is_multiple_of(25)` during `in_dead_producer` (`900..1_350`), require `ping_sent_this_tick` and `core.snapshot(...).valid_clock_samples == samples_before + 1` unconditionally after Step 5 (including when `mcu_tx_scratch` is empty), incrementing `deadline_window_violations` on any miss. Also verify companion authority at entry (`phase_tick == 900`), companion authority through `<= 200_000 us`, sustained zero-motion `McuFailsafe` thereafter, zero commands sent (`tx_commands_sent` unchanged), and `Hello` activity (`tx_hellos_sent` advanced). Increment `dead_producer_phases` at `phase_tick == 1_349` only when the phase completes cleanly (failsafe transitioned, zero commands, `Hello` sent, and zero violations added during the phase; otherwise record a sticky violation). Retarget knob-free `run_fault_campaign_with_step` negative controls to `900..1_350` (overdue failsafe `1_075..1_130`, post-failsafe escape `1_150`, dropped `Pong` by draining `node.poll_companion_tx` at tick `1_000`) against a passing baseline; independently assert the dead-producer transition age, a truncated `< 1_350`-tick run (`dead_producer_phases == 0`, `!invariants_hold()`), and a passing full report mutated with only `dead_producer_phases = 0` (`!invariants_hold()`).
  - *Cost:* Reuses `CompanionTrunkCore::snapshot` (`valid_clock_samples`) and `run_fault_campaign_with_step`; zero production fault knobs or extra counters.
  - *Blast radius:* Confined to `crates/bbnav/src/soak/fault.rs`.
  - *Forecloses:* Redundant before/after `Pong` tallies, raw `Pong` deltas, and separate lock-state gates when the fixed `40 Hz` schedule already straddles the checked transition and `valid_clock_samples` requires matched `ClockSync`-valid replies.
- **Option B:** Track separate pre/post-failsafe `Pong` counters, raw `rx_pong_frames` deltas, and an extra `clock_locked` gate alongside `valid_clock_samples`.
  - *Cost:* Extra state and branches without adding required continuity evidence beyond per-`Ping` `valid_clock_samples + 1`.
  - *Blast radius:* Larger state machine in `fault.rs`.
  - *Forecloses:* Minimal continuity check.
- **Adopter seam:** None; `run_fault_campaign(seed, ticks)` keeps its signature and remains free of test knobs.

## Risks / Trade-offs

- **Evidence level:** `modelled` host simulation (`CompanionTrunkCore` + `VirtualReflexNode`) and `compile-checked` firmware builds; live bench dead-producer testing belongs to `bbnav hitl-soak` (`#9`) and bench closeout (`#56`).
- **Determinism pins:** `900..1_350` does not touch `rng` or `6_000..10_000`; `crc_error_count` and `schema_mismatch_count` pins (`fault.rs:704-705`) stay preserved unless measured runs show otherwise.

## Migration Plan

After proposal approval clears Task 1's hold, Tasks 2–3 implement the phase, report gate, independent transition-age test, knob-free controls, and scoped `cargo mutants` check on `crates/bbnav/src/soak/fault.rs`, followed by `task verify`, cross-provider review, and archival under `openspec/changes/archive/`. Rollback is reverting the squash commit.

## Open Questions

None blocking: approving the `ateam state spec-queue` digest accepts Option A on Decisions 1–3 unless the owner or judge selects another option.
