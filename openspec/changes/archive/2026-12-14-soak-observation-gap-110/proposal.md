# Proposal: Reject soak failsafe timing claims across telemetry observation gaps

Track: `quick` (host soak monitor logic, unit tests, and `fault-soak` spec wording only; adds no spec requirement, exported surface, or gate-file edit, and touches no safety-path, boot-path, or durability/ack file)
Addresses: #110
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:47c643ce32c5

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When telemetry stops arriving shortly before a simulated companion blackout or across the failsafe transition:** the host soak monitor rejects the run instead of certifying a failsafe deadline from stale pre-blackout state or an unbracketed first failsafe report, requiring both a fresh pre-blackout observation within one telemetry period of blackout start and a non-failsafe companion-authority observation within one telemetry period before the first blackout failsafe report. No flight-controller firmware or live vehicle behaviour changes.

## Why

In `crates/bbnav/src/soak.rs:303-325,447-479`, `run_soak` retains `last_pre_blackout_authority` and `pre_blackout_failsafe_count` without recording the pre-blackout observation timestamp, and attributes `observed_blackout_to_failsafe_us` to the first visible blackout `McuFailsafe` telemetry frame without checking how long telemetry was absent before it. Wrapping `SimulatedLink::new(420_000, 180)` (`ticks = 3_000`, `seed = 0x1234_5678_9ABC_DEF0`, `blackout_ms = 350`) to omit outgoing `Command` frames on `[700, 1000)` and returning `Telemetry` on `[700, 1198)` while keeping `Ping`/`Pong` leaves `VirtualReflexNode` already in `McuFailsafe` at tick `1_000`, yet `run_soak` returns `passed() = true`, `pre_blackout_authority_confirmed = true`, `observed_blackout_to_failsafe_us = Some(200_208)`, and `recovered_after_blackout = true`.

## What Changes

- `crates/bbnav/src/soak.rs`:
  - Track `last_pre_blackout_obs_mcu_us` and `pre_blackout_max_loop_dt_us` monotonically for telemetry at `t.uptime_us <= start_mcu`, and require `start_mcu.saturating_sub(pre_mcu_us) <= MCU_TELEMETRY_TICKS * u64::from(pre_blackout_max_loop_dt_us)` inside `is_pre_blackout_confirmed` so stale pre-blackout observations fail `pre_blackout_authority_confirmed` and `passed()`.
  - Track `last_pre_failsafe_obs_mcu_us` across contiguous `CompanionAutonomous | CompanionTeleop` frames with `t.failsafe_count == 0` (clearing it on any other authority or unexpected failsafe increment before `McuFailsafe`). At the first blackout `McuFailsafe` frame (`t.failsafe_count > pre_blackout_failsafe_count`), require both `is_pre_blackout_confirmed` and a tight bracket (`t.uptime_us > prev_mcu_us && t.uptime_us - prev_mcu_us <= MCU_TELEMETRY_TICKS * u64::from(max_loop_dt_us)`) before recording `observed_blackout_to_failsafe_us`.
  - Decouple `failsafe_transition_mcu_us` from `observed_blackout_to_failsafe_us`: when pre-blackout authority is confirmed, latch `failsafe_transition_mcu_us` on the first blackout `McuFailsafe` frame even if unbracketed so later `McuFailsafe` frames cannot claim timing and premature authority escapes still count as `envelope_violations`, while leaving `observed_blackout_to_failsafe_us = None` and `passed() = false`. When pre-blackout authority is unconfirmed, claim neither `observed_blackout_to_failsafe_us` nor `recovered_after_blackout`.
  - Keep `SoakSummary`'s public fields and `passed()` signature unchanged.
- `openspec/specs/fault-soak/spec.md`: refine `Companion soak runner and failsafe deadline verification` to require a recent pre-blackout observation and a tightly bracketed transition pair, and add a scenario rejecting observation gaps that prevent timing attribution.
- `crates/bbnav/src/soak.rs` tests: exercise the exact `#110` selective-drop probe against `SimulatedLink` / `VirtualReflexNode` (confirming the node is already `McuFailsafe` at tick `1_000`), a mid-blackout telemetry gap hiding a premature failsafe (`Command` `[850, 1000)`, `Telemetry` `[1000, 1198)`), a narrow missed-frame gap across the transition, and a pre-blackout-only telemetry gap (`[700, 1000)`).
- Out of scope: firmware (`firmware/bbpilot`), `bbcore`, `bbwire`, `bbnav::trunk`, `SoakSummary` API changes, and gate files.

## Capabilities

- Modified capability: `fault-soak` (refines existing `Companion soak runner and failsafe deadline verification`; adds no new Requirement).

## Impact

- Modified files: `crates/bbnav/src/soak.rs`, `openspec/specs/fault-soak/spec.md`.
- Gate files touched: none.
