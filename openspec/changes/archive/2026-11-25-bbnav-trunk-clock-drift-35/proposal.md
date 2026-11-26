# Proposal: `bbnav-trunk-clock-drift-35`

Track: design
Addresses: #35 (Parent epic: #30)
Author: gemini (gemini-4-carbon, medium)
Approved-by: coby (2026-11-25) sha256:d06f7589d717

## Why
Cross-agent review of PR #65 at `4f283bf` confirmed that asymmetric `Ping`/`Pong` sample bounds, Wire v3 schema hash notes (`0xc35071fb`), and `fault-soak` `source_age_us` wording are closed, and identified one remaining `P1` safety-path gap across oscillator skew and prolonged `Pong` RTT rejection (plus non-blocking doc consistency items):
1. **Unbounded extrapolation across sustained RTT-rejected `Pong`s**: In `CompanionTrunkCore::ingest_rx_bytes` (`crates/bbnav/src/trunk.rs:576,596-611`), every decoded `Pong` or `McuTelemetry` frame refreshes `last_rx_companion_us` even when `ClockSync::observe` rejects the `Pong` (`rtt_us > max_rtt_us`), so `expire_if_stale` (`crates/bbnav/src/trunk.rs:379-387`) never invalidates `clock_sync`, while `ClockSync::companion_to_mcu_lower_bound_us` (`crates/bbwire/src/clock_sync.rs:189-201`) subtracts a fixed `25 us` regardless of how many seconds have elapsed since the last **accepted** `Pong`. After `30 s` of `6_200 us`-RTT rejected `Pong`s at `+80 ppm` relative drift, `producer_mcu_us` is stamped `+2_275 us` in the future; when transit delay is `3_500 us`, MCU receipt clamping leaves `2_275 us` of forward error (`1 m/s` held at `301_000 us` true stick age and `CompanionTeleop` held at `202_000 us` true producer age).
2. **Relative `source_age_us` lacks its own oscillator-skew bound**: `CompanionTrunkCore::encode_command_staged` (`crates/bbnav/src/trunk.rs:528`) computes `source_age_us = staged_at_companion_us - source_companion_us` in companion ticks without scaling for a slow companion crystal (`-80 ppm` counts `299_976 us` during `300_000 us` of true MCU stick age), and when `staged_at_companion_us == t4_companion_rx_us` the post-`Pong` floor (`crates/bbwire/src/clock_sync.rs:195-197`) absorbs all `25 us` of producer margin when `d_rev == 1 us`, leaving `1 m/s` active at `300_010 us` true stick age even on a fresh `Pong`.

## What Changes
- Bound `ClockSync` lower-bound timestamp extrapolation by the elapsed time since the last **accepted** `Pong` (`OPEN-Q-1`: either scale the conservative drift deduction dynamically at a configured worst-case `ppm` rate and gate commands past a maximum accepted-`Pong` age, or gate commands as soon as the fixed drift budget is exhausted).
- Conservatively inflate relative `source_age_us` into the MCU reference time domain using the same worst-case crystal-skew bound so a slow companion crystal combined with the post-`Pong` floor never undercounts stick or setpoint age, and document near-boot drop vs `<= 5.025 ms` early-expiry consistently.

## Decisions you are making by approving
- **Sustained high-jitter serial ping-pong replies while telemetry continues:** When serial round-trip ping replies repeatedly exceed the five-millisecond jitter limit while flight-controller telemetry keeps arriving, under the bounded-window + drift-scaling option the companion widens its clock-drift safety margin in proportion to time since the last clean ping reply and stops sending companion velocity or hold commands — reporting clock sync lost so the vehicle enters standalone flight-controller failsafe — once no clean ping reply has been accepted within the configured sync-freshness window (for example one second), resuming automatically on the next clean ping reply; under the long-extrapolation option the companion keeps streaming commands across arbitrary durations of rejected ping replies while subtracting cumulative crystal-drift margin until that margin consumes the command lifetime itself.
- **Oscillator rate skew across stick-deadman and near-boot intervals:** By scaling relative stick and setpoint ages by the worst-case crystal frequency skew (`<= 100 ppm`, up to thirty microseconds over three tenths of a second) and dropping any command staged before its lower-bound flight-controller uptime reaches zero, the vehicle never holds remote-stick motion past three tenths of a second or companion authority past two tenths of a second under either fast or slow companion crystals, at the cost of expiring single unrefreshed commands up to one full round-trip plus drift margin (`<= 5.1 ms`) early.

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `wire-link`: Bound `ClockSync` lower-bound translation and `LinkHealthState` / `clock_locked` by accepted-`Pong` age + proportional `ppm` drift margin, and conservatively scale `CompanionCommand.source_age_us` for worst-case crystal rate skew (`OPEN-Q-1`).

## Impact
- **Modified files**: `crates/bbwire/src/{clock_sync.rs,lib.rs}`, `crates/bbnav/src/{trunk.rs,mavlink.rs}`, `openspec/specs/wire-link/spec.md`.
- **Safety & Determinism**: Zero wire-frame layout change (`WIRE_PROTOCOL_VERSION = 3`, `WIRE_SCHEMA_HASH = 0xc35071fb` preserved); `#![no_std]`, `#![forbid(unsafe_code)]`, and zero `alloc` preserved.
