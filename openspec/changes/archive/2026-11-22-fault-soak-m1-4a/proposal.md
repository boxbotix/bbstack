# Proposal: `fault-soak-m1-4a` — Deterministic Fault-Injection Harness, MCU Health Telemetry & `bbnav soak` Runner

Track: `design` (new `fault-soak` capability, `McuTelemetry` wire-schema diagnostics, and `bbcore`/`bbsim`/`bbnav` safety seams)
Addresses: #9 (Parent epic: #3, Roadmap milestone `M1.4` — laptop-verifiable fault-injection & soak slice)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: Coby (2026-11-22) sha256:0e0ac68e5072

## Why

`bbwire` (`M1.2a`) and `bbcrsf` + `bbcore::CommandMux` (`M1.3a`) are verified in isolation, but no integrated 1 kHz harness exercises them together under compound UART faults (wire pulls, `kill -9` companion blackouts, truncated COBS bursts, CRC-32C/CRC-8 corruption, clock skew, and rapid CRSF override toggles). In addition, `McuTelemetry` (`crates/bbwire/src/lib.rs:60-69`) lacks cumulative `failsafe_count`, `crc_error_count`, and `max_loop_dt_us` watchdog counters, `CommandMux` (`crates/bbcore/src/mux.rs:262-277`) does not yet guard against non-finite (`NaN`/`Inf`) velocity setpoints, and `crates/bbnav/src/main.rs:1-3` has no `soak` runner subcommand. Building this deterministic host campaign and soak CLI now proves all `M1.4` safety invariants on a laptop before connecting physical Pixracer + Pi 4 UART hardware.

## What Changes

- Extend `McuTelemetry` in `crates/bbwire/src/lib.rs:60-69` with `max_loop_dt_us: u16`, `failsafe_count: u32`, and `crc_error_count: u32` health/watchdog diagnostics.
- Harden `bbcore::mux` (`crates/bbcore/src/mux.rs`) with non-finite (`NaN`/`Inf`) setpoint rejection and a disarmed/authority-transition safe-output envelope helper guaranteeing zero `NaN` or uncommanded outputs when disarmed or transitioning.
- Implement a seeded, deterministic 1 kHz `VirtualReflexNode` + `FaultCampaign` in `crates/bbsim` coupling `bbwire::FrameDecoder`, `bbcrsf::CrsfParser`, and `bbcore::CommandMux` across `100,000+` ticks of injected link faults, recording true transition timestamps reconciled with `crsf-mux` inclusive freshness (`(200_000, 200_000 + step_dt_us]` failsafe, `(300_000, 300_000 + step_dt_us]` teleop deadman).
- Add `bbnav soak` in `crates/bbnav` (`SoakTransport` timestamped `SoakRxChunk` seam + scheduled-delay simulated endpoint) logging genuine `ClockSync` RTT/offset and health counters while asserting confirmed pre-blackout companion authority and a fresh `McuFailsafe` transition during blackout.

## Capabilities

### New Capabilities
- `fault-soak`: Seeded 1 kHz multi-fault reflex soak campaign (`bbsim`) and companion `bbnav soak` runner asserting discrete-tick `McuFailsafe` (`(200_000, 200_000 + step_dt_us]`) and teleop zero-velocity deadman (`(300_000, 300_000 + step_dt_us]`) reconciled with `crsf-mux`, same-tick CRSF override preemption, genuine transport-scheduled `ClockSync` RTT, confirmed pre-blackout companion authority, and zero `NaN` or uncommanded outputs.

### Modified Capabilities
- `wire-link`: Adds `max_loop_dt_us`, `failsafe_count`, and `crc_error_count` health/watchdog fields to `McuTelemetry`.
- `crsf-mux`: Rejects non-finite (`NaN`/`Inf`) CRSF/companion setpoints and enforces zero output while disarmed across all authority transitions.

## Impact

- `crates/bbwire/src/lib.rs` (`McuTelemetry` fields + round-trip fixtures), `crates/bbcore/src/{lib,mux}.rs` (`NaN`/`Inf` & safe-output guard).
- `crates/bbsim/Cargo.toml` (adds path dep `bbcrsf`) + `crates/bbsim/src/{lib,fault_soak,main}.rs`, and `crates/bbnav/src/{lib,soak,main}.rs`.
- Zero new external crates; `#9` stays open for the physical 24-hour Pixracer F4 + Pi 4 HITL UART burn-in once `#7` and `#8` bench hardware arrives.
