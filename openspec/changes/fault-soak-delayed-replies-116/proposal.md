# Proposal: Release delayed MCU replies in fault-soak only at arrival

Track: `quick` (modifies only host fault-soak reply scheduling and tests in `crates/bbnav/src/soak/fault.rs` and existing `fault-soak` requirement wording; adds no spec Requirement, touches 1 capability, adds no exported surface, and touches no boot path, durability/ack behavior, gate file, safety-path file, or `design_paths`)
Addresses: #116
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the seeded host fault campaign models delayed replies from the flight controller:** every reply waits in a first-in, first-out queue until the simulated companion clock reaches its modelled arrival time, with later replies never overtaking an earlier delayed reply on the serial stream. Companion state and link counters remain unchanged until the arrival step, and flight-controller firmware and live vehicle behaviour do not change.
- **When verifying reply delay spikes and command-only outage continuity in the host campaign:** the campaign checks each scheduled ping reply after its modelled arrival step rather than before it arrives, and adds deterministic tests confirming that delayed replies stay hidden before arrival and appear in order at arrival without adding new public fields or test knobs.

## Why

In `crates/bbnav/src/soak/fault.rs:642-665`, Step 5 calls `core.ingest_rx_bytes(rx_comp_us, &mcu_tx_scratch)` immediately on the MCU transmission tick with `rx_comp_us = now_comp_us + 90` (nominal) or `now_comp_us + 7_500` (stochastic scheduling spike during `phase_tick >= 6_000`), even though the next tick advances by at most `1_420 us` (`:179-189`). Companion state (`last_rx_companion_us`, `rx_frames_ok`, `rx_telemetry_frames`, `rx_pong_frames`, `latest_telemetry`, and `observed_telemetry_frames`) therefore becomes visible up to several ticks before the modelled receive time arrives (`crates/bbnav/src/trunk.rs:916-1000,1073-1116`), whereas `SimulatedLink` in `crates/bbnav/src/soak.rs:246-264` already queues scheduled replies until `rx_companion_us <= companion_now_us`. Firmware holds outputs disarmed at `firmware/bbpilot/src/main.rs:231`.

## What Changes

- `crates/bbnav/src/soak/fault.rs`:
  - Introduce a private FIFO `McuReplyQueue` (`VecDeque` + monotonic `last_scheduled_rx_us`) that schedules every non-empty `node.poll_companion_tx` chunk at `rx_comp_us = now_comp_us.saturating_add(return_delay_us).max(last_scheduled_rx_us)` so bytes never overtake earlier serial bytes and `rx_comp_us` stays monotonically non-decreasing (preserving UART FIFO order and preventing false MCU uptime regressions).
  - Drain due replies (`front.rx_comp_us <= now_comp_us`) into `core.ingest_rx_bytes` at the start of each tick once `now_comp_us` advances (before companion TX) and do not flush future (`> now_comp_us`) replies at loop end.
  - Update the dead-producer `Ping`/`Pong` continuity check (`phase_tick` `900..1_350`) to verify each scheduled `Ping` advances `valid_clock_samples` by `+1` via `clock_sample_advanced_by_one` on the tick its nominal `90 us` `Pong` arrives (`p + 1`) using `core.snapshot(now_comp_us)`, requiring no pending `Ping` at `phase_tick == 1_349` and keeping all `100k`/`20k` invariants and negative controls intact.
  - Keep `CampaignReport` and `run_fault_campaign` public signatures unchanged; add a private read-only tick observer hook so tests inspect `CompanionTrunkCore` visibility without production fault knobs.
  - Add unit and end-to-end tests covering exact boundary release (`arrival_us - 1` vs `arrival_us`), FIFO head-of-line blocking and monotonic `rx_comp_us` across overlapping delays, and a deterministic `7_500 us` spike in `run_fault_campaign` checking visibility on both sides of the arrival tick for telemetry, `Pong` RTT rejection, `rx_frames_ok`, and monotonic `uptime_us`.
- `openspec/specs/fault-soak/spec.md`: refine `Seeded 1 kHz multi-fault reflex campaign` with a scenario specifying causal FIFO release of delayed MCU replies and visibility on both sides of the arrival tick.
- Out of scope: firmware (`firmware/bbpilot`), `bbcore`, `bbwire`, `bbnav::trunk`, `crates/bbnav/src/soak.rs`, `CampaignReport` public API, and gate files.

## Capabilities

- Modified capability: `fault-soak` (refines existing `Seeded 1 kHz multi-fault reflex campaign`; adds no new Requirement).

## Impact

- Modified files: `crates/bbnav/src/soak/fault.rs`, `openspec/specs/fault-soak/spec.md`.
- Gate files touched: none.
