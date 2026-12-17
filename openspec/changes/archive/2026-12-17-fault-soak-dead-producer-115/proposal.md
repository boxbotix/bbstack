# Proposal: Exercise dead command producer with live Pings in fault-soak

Track: `design` (adds exported `CampaignReport::dead_producer_phases` field re-exported by `crates/bbnav/src/lib.rs` and updates `openspec/specs/fault-soak/spec.md`)
Addresses: #115
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:16a8f351c71a

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the seeded host fault campaign runs a full cycle:** it suppresses only nominal commands during a dedicated window after startup while periodic clock-sync pings and handshake frames continue on their existing schedule, resuming commands before the first blackout and leaving the later compound fault window untouched. Flight-controller firmware and live vehicle behaviour do not change.
- **When the fault campaign reports results or checks whether its safety invariants passed:** the report adds only a completed command-only outage count required to be positive, reuses the existing command-loss deadline check, raw blackout age bounds, and sticky violation counter across all three outages, and verifies the command-only transition age independently in the step test. Any caller constructing the report struct by literal must include the new count; live vehicle and CLI output do not change.
- **When verifying link continuity and negative controls during the command-only outage:** each scheduled ping must be sent and advance the matched valid clock-sample count across receive handling even on empty reads, alongside zero commands sent, handshake activity, and sustained failsafe, counting a phase only on clean completion; test-only step hooks verify injected faults against a passing baseline, while truncated runs and an isolated zero-phase report independently prove failure when the phase never completes.

## Why

In `crates/bbnav/src/soak/fault.rs:249-333`, both scheduled command-stop phases (`in_kill9_blackout` at `1_500..2_200` and `in_wire_pull` at `2_600..3_050`) disable `40 Hz` `Ping` and `1 Hz` `Hello` alongside `CompanionCommand`. Meanwhile, the frozen-stick phase (`3_500..4_150`) continues sending advancing `CompanionCommand` frames every 40 ticks (`:409-428`). Neither exercises the dead-producer command-only outage promised by `openspec/specs/fault-soak/spec.md:7-12`. The standalone test in `crates/bbsim/src/reflex_node.rs:1536-1646` covers the node in isolation but cannot prove the user-facing `bbnav fault-soak` campaign ran that case. Firmware holds physical outputs disarmed at `firmware/bbpilot/src/main.rs:231`.

## What Changes

- `crates/bbnav/src/soak/fault.rs`:
  - Add a distinct dead-producer phase (`phase_tick` `900..1_350`) suppressing only nominal `CompanionCommand` frames while keeping `40 Hz` `Ping` and `1 Hz` `Hello` on their existing schedule, resuming nominal commands on `1_350..1_500`, and keeping the compound stochastic mix at `6_000..10_000`.
  - Add `pub dead_producer_phases: u32` to `CampaignReport` and require `dead_producer_phases > 0` in `CampaignReport::invariants_hold()`; reuse the existing per-tick command-loss deadline check (`(200_000, 200_000 + dt_us]` from the last valid producer stamp), raw `min/max_blackout_to_failsafe_us`, and sticky `deadline_window_violations` across all three outages.
  - Require every scheduled `Ping` in `900..1_350` to be sent and advance `valid_clock_samples` by `+1` across RX (including when RX is empty), alongside zero commands sent, `Hello` activity, companion authority through `<= 200_000 us`, and sustained zero-motion `McuFailsafe` thereafter, incrementing `dead_producer_phases` only on clean completion.
  - Extend `fault.rs` tests to assert `dead_producer_phases`, independently assert the dead-producer transition age via `run_fault_campaign_with_step`, add knob-free negative controls (overdue failsafe, post-failsafe escape, dropped `Pong` reply) against a passing baseline, verify a truncated run (`< 1_350` ticks) reports `dead_producer_phases == 0` and fails, and independently set only `dead_producer_phases = 0` on a passing full report to confirm failure.
- `openspec/specs/fault-soak/spec.md`: refine `Seeded 1 kHz multi-fault reflex campaign` with a counted dead-producer continuity scenario and separated injected-fault vs missing-phase negative controls.
- Out of scope: firmware (`firmware/bbpilot`), `bbcore`, `bbwire`, `bbnav::trunk`, `crates/bbnav/src/main.rs`, and gate files.

## Capabilities

- Modified capability: `fault-soak` (refines existing `Seeded 1 kHz multi-fault reflex campaign`; adds no new Requirement).

## Impact

- Modified files: `crates/bbnav/src/soak/fault.rs`, `openspec/specs/fault-soak/spec.md`.
- Gate files touched: none.
