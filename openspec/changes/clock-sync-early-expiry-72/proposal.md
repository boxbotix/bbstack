# Proposal: Document and test worst-case single-packet early-expiry bound

Track: `quick` (rustdoc, deterministic unit tests, and existing `wire-link` spec wording only; adds no spec requirement, exported surface, or gate-file edit, and alters zero safety-path behaviour under `.agents/rules/safety-path.md` § 1)
Addresses: #72
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a single unrefreshed companion command waits out its freshness window after a slow ping reply and crystal drift:** no flight-controller or companion runtime behaviour changes; the wire-link specification, code documentation, and unit tests record the combined conservative timing deduction and actual relative crystal gain so operators and engineers see the true modelled worst-case early-expiry bound alongside the existing late-expiry limit.

## Why

The non-blocking review finding on PR #65 (`401eebc`, comment `7178636707`) showed that in a `d_fwd = 1 us`, `d_rev = 4_999 us`, `+80 ppm` MCU clock-gain trace over `DEFAULT_MAX_SYNC_AGE_US = 1_000_000 us`, `ClockSync::companion_to_mcu_lower_bound_us` (`crates/bbwire/src/clock_sync.rs:235-249`) stamped `HoldPosition` at `1_999_876 us` for a true MCU staging time of `2_005_080 us`, entering failsafe at `194_797 us` true MCU producer age (`5_204 us` early). Prior PR #65 notes accounted only for the conservative drift deduction (`5.025..5.155 ms`), omitting actual relative MCU oscillator gain. Currently `crates/bbwire/src/clock_sync.rs:227-235`, `crates/bbnav/src/trunk.rs:673-686`, and `openspec/specs/wire-link/spec.md:32-46,65-75` document and test only the late-expiry upper bound.

## What Changes

- Document the combined deduction + actual relative `+MAX_CLOCK_SKEW_PPM` (`+100 ppm`) MCU oscillator-gain early-expiry formula (`modelled`) in `crates/bbwire/src/clock_sync.rs` rustdoc, `crates/bbnav/src/trunk.rs` rustdoc, and `openspec/specs/wire-link/spec.md` without modifying any file under `openspec/changes/archive/`:
  - MCU-clock staging shortfall: `M_s - producer_mcu_us = d_rev + CLOCK_DRIFT_GUARD_US + skew_bound_us(sync_age) + delta_sync <= d_rev + 25 + 2 * skew_bound_us(sync_age) <= 5_225 us` at `d_rev <= DEFAULT_MAX_RTT_US` (`5_000 us`) and `sync_age <= DEFAULT_MAX_SYNC_AGE_US` (`1_000_000 us`) (`+1 us` if `+100 ppm` RTT skew rounds up `d_rev` at `d_fwd = 0`).
  - Physical/companion-time combined early expiry across `200 ms` failsafe and `300 ms` teleop deadman: conservative deductions (`d_rev + 25 + skew_bound_us(sync_age) + skew_bound_us(source_age) <= d_rev + 155 us`) plus actual `+100 ppm` relative MCU oscillator gain across `sync_age` (`<= 100 us`) and the `200..300 ms` hold (`<= 20..30 us`), giving tight steady-skew early expiry `<= 5_245 us` (`200 ms` failsafe) / `<= 5_255 us` (`300 ms` teleop deadman) and bounded conservatively by the independent-term sum `d_rev + 25 + 2 * skew_bound_us(sync_age) + skew_bound_us(source_age) + skew_bound_us(hold) <= d_rev + 285 us <= 5_285 us` (`5.285 ms`).
- Add deterministic unit assertions with independent arithmetic oracles in `crates/bbwire/src/clock_sync.rs` and `crates/bbnav/src/trunk.rs` checking the modelled early-expiry lower bound (including the `d_fwd = 1, d_rev = 4_999, +80 ppm` `5_204 us` trace and worst-case `+100 ppm` `HoldPosition` / `TeleopVelocity` bounds) alongside the late-expiry upper bound.
- Out of scope: production logic changes, wire schema changes (`WIRE_PROTOCOL_VERSION = 3`, `WIRE_SCHEMA_HASH = 0xc35071fb`), archived OpenSpec proposals (`openspec/changes/archive/*`), and gate files.

## Capabilities

- Modified capability: `wire-link` (refines existing `Four-timestamp ping-pong microsecond clock synchronization` and `Async Tokio companion serial trunk...` prose/scenarios; adds no new Requirement).

## Impact

- Modified files: `crates/bbwire/src/clock_sync.rs`, `crates/bbnav/src/trunk.rs`, `openspec/specs/wire-link/spec.md`.
- Gate files touched: none.
