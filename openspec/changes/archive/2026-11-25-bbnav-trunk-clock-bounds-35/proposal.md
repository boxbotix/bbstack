# Proposal: `bbnav-trunk-clock-bounds-35`

Track: design
Addresses: #35 (Parent epic: #30)
Author: gemini (gemini-4-carbon, medium)
Approved-by: coby (2026-11-25) sha256:c3ccfa17af49

## Why
Cross-agent review of PR #65 at `a363743` confirmed that coordinated Wire v3 rollout (`0xc35071fb`) and exact-offset pre-reboot stick deadman expiry are closed, and identified one remaining `P1` safety-path gap when `ClockSync` observes asymmetric `Ping`/`Pong` propagation delays (plus two non-blocking doc/spec items):
1. **Asymmetric `Ping`/`Pong` delay shifts `producer_mcu_us` and boot-epoch checks**: `ClockSync::observe` (`crates/bbwire/src/clock_sync.rs:123`) estimates `offset_us = ((t2 - t1) + (t3 - t4)) / 2`, which differs from the true offset by `(d_fwd - d_rev) / 2` (up to `±rtt_us / 2`, or `±2_500 us` under `DEFAULT_MAX_RTT_US = 5_000 us`, plus any unslewed step). When `d_fwd > d_rev` — e.g. `(t1, t2, t3, t4) = (295_000, 4_200, 4_300, 299_500)` (`rtt = 4_400 us`, `offset_est = -293_000` vs true `-295_000`) — `encode_command_staged` (`crates/bbnav/src/trunk.rs:519-536`) stamps `producer_mcu_us` `2 ms` late (`12_000` at `t = 305_000`), and `CommandMux::update_companion_command` (`crates/bbcore/src/mux.rs:1361`) cannot clamp that `2 ms` error when delivery occurs at `rx_us = 12_200`. Consequently, a single retained `295 ms`-old stick still commands non-zero velocity at `15_001 us` (`300_001 us` true stick age), producer failsafe slips to `212_001 us`, and a pre-boot `HoldPosition` at `t = 294_000` (`1 ms` before MCU boot) is accepted instead of rejected.

## What Changes
- Resolve how `ClockSync` offset uncertainty is carried into command expiry and MCU boot-epoch checks (`OPEN-Q-1`): either enforce conservative physical-time lower/upper bounds on `ClockSync` translations so deadlines never slip late and uncertain pre-boot commands fail closed, or specify an explicit bounded clock-sync tolerance (`±max_rtt_us / 2`) in the canonical specs.
- Correct PR #65 rollout notes (`WIRE_SCHEMA_HASH = 0xc35071fb`) and update `openspec/specs/fault-soak/spec.md:14` from `estimated_mcu_us` to relative `source_age_us`.

## Decisions you are making by approving
- **Asymmetric serial ping-pong delay between companion computer and flight controller:** When one direction of the serial ping-pong exchange experiences up to five milliseconds of scheduling or buffering delay while the return direction is fast, under the conservative physical-time option the companion subtracts the measured clock-offset uncertainty from command lifetimes and requires certainty that non-teleop commands originated after the flight controller booted — guaranteeing the vehicle never holds remote-stick motion past three tenths of a second, never delays companion failsafe past two tenths of a second, and drops ambiguous near-boot commands at the cost of expiring commands up to one half-round-trip (`<= 2.5 ms`) early during asymmetric bursts — whereas under the bounded-tolerance option the vehicle accepts up to half of the accepted round-trip delay (`<= 2.5 ms`) of late stick clamping, late failsafe entry, and near-boot acceptance during asymmetric ping-pong bursts without early expiry.

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `wire-link`: Carry `ClockSync` offset uncertainty bounds (`offset_lower_bound_us` / `offset_upper_bound_us`) into `bbnav::trunk` staging expiry and MCU boot-epoch rejection (or document bounded `±max_rtt_us / 2` tolerance) per `OPEN-Q-1`.
- `crsf-mux`: Align `CommandMux` `200 ms` producer failsafe and `300 ms` teleop deadman scenario guarantees under asymmetric `ClockSync` delay with `OPEN-Q-1`.
- `fault-soak`: Update stale `estimated_mcu_us` wording in `openspec/specs/fault-soak/spec.md:14` to `source_age_us`.

## Impact
- **Modified files**: `crates/bbwire/src/clock_sync.rs`, `crates/bbnav/src/trunk.rs`, `crates/bbnav/src/soak.rs`, `openspec/specs/{wire-link,crsf-mux,fault-soak}/spec.md`.
- **Safety & Determinism**: Zero wire-frame layout change (`WIRE_PROTOCOL_VERSION = 3`, `WIRE_SCHEMA_HASH = 0xc35071fb` preserved); `#![no_std]`, `#![forbid(unsafe_code)]`, and zero `alloc` preserved.
