# Proposal: Exercise dead command producer with live Pings in fault-soak

Track: `design` (adds exported `CampaignReport` fields re-exported by `crates/bbnav/src/lib.rs` and updates `openspec/specs/fault-soak/spec.md`)
Addresses: #115
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the seeded host fault campaign runs a full cycle:** it executes a dedicated command-only outage where commands stop while periodic clock-sync pings and handshake frames continue without stochastic link noise, shifting the later compound fault window slightly later in the cycle. Flight-controller firmware and live vehicle behaviour do not change.
- **When the fault campaign reports results or checks whether its safety invariants passed:** the report exposes dedicated counters for completed command-only outages, matched ping replies observed during them, continuity failures, and raw failsafe transition ages, and the campaign fails closed if no command-only outage ran. Any caller constructing the report struct by literal must include the new fields; live vehicle behaviour does not change.
- **When verifying link continuity and negative controls during the command-only outage:** each scheduled ping must receive a matched clock-valid reply both before and after failsafe while zero commands are sent, and test-only step hooks confirm the campaign rejects late failsafe transitions, post-failsafe authority escapes, dropped replies, and truncated runs without adding production fault knobs.

## Why

In `crates/bbnav/src/soak/fault.rs:249-333`, both scheduled command-stop phases (`in_kill9_blackout` at `1_500..2_200` and `in_wire_pull` at `2_600..3_050`) disable `40 Hz` `Ping` and `1 Hz` `Hello` alongside `CompanionCommand`. Meanwhile, the frozen-stick phase (`3_500..4_150`) continues sending advancing `CompanionCommand` frames every 40 ticks (`:409-428`). Neither exercises the dead-producer command-only outage promised by `openspec/specs/fault-soak/spec.md:7-12`. The standalone test in `crates/bbsim/src/reflex_node.rs:1536-1646` covers the node in isolation but cannot prove the user-facing `bbnav fault-soak` campaign ran that case. Firmware holds physical outputs disarmed at `firmware/bbpilot/src/main.rs:231`.

## What Changes

- `crates/bbnav/src/soak/fault.rs`:
  - Add a distinct dead-producer phase (`5_900..6_350` per `10_000`-tick cycle) that suppresses `CompanionCommand` while keeping `40 Hz` `Ping`/`Pong` and `1 Hz` `Hello` active, shifting the compound stochastic window from `6_000..10_000` to `6_500..10_000`.
  - Add `dead_producer_phases`, `dead_producer_pongs_observed`, `dead_producer_ping_pong_violations`, `min_dead_producer_to_failsafe_us`, and `max_dead_producer_to_failsafe_us` to `CampaignReport`, enforce them in `CampaignReport::invariants_hold()`, and verify per-`Ping` matched `ClockSync`-valid `Pong` continuity before and after failsafe, `Hello` transmission, and zero commands transmitted during each phase.
  - Extend unit tests and knob-free negative controls (`run_fault_campaign_with_step`) to assert dead-producer phase counts, `Ping`/`Pong` continuity, raw transition ages, overdue/escaped failsafe rejection, dropped-`Pong` rejection, and failure when the phase never ran; re-measure seed determinism pins (`:704-705`).
- `crates/bbnav/src/main.rs`: print dead-producer phase count, observed `Pong` count, and max dead-producer failsafe age in the `bbnav fault-soak` summary line (`:325`).
- `openspec/specs/fault-soak/spec.md`: refine `Seeded 1 kHz multi-fault reflex campaign` and add a scenario requiring counted dead-producer phases, `Ping`/`Pong` continuity, raw transition ages, and fail-closed checks when skipped.
- Out of scope: firmware (`firmware/bbpilot`), `bbcore`, `bbwire`, `bbnav::trunk`, and gate files.

## Capabilities

- Modified capability: `fault-soak` (refines existing `Seeded 1 kHz multi-fault reflex campaign`; adds no new Requirement).

## Impact

- Modified files: `crates/bbnav/src/soak/fault.rs`, `crates/bbnav/src/main.rs`, `openspec/specs/fault-soak/spec.md`.
- Gate files touched: none.
