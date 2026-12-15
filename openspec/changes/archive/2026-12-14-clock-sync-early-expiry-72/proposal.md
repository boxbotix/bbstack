# Proposal: Document and test worst-case single-packet early-expiry bound

Track: `quick` (rustdoc, deterministic unit tests, and `wire-link` spec wording only; adds no spec requirement, exported surface, or gate-file edit, and alters zero safety-path behaviour under `.agents/rules/safety-path.md` § 1)
Addresses: #72
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:647bad466ef9

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a single unrefreshed companion command waits out its freshness window after a slow ping reply and crystal drift:** no flight-controller or companion runtime behaviour changes; the wire-link specification, code documentation, and unit tests record the combined conservative timing deduction, slew lag, and actual relative crystal gain so operators and engineers see one conservative modelled worst-case early-expiry bound alongside the existing late-expiry limit.

## Why

PR #65's non-blocking review finding (`401eebc`, comment `7178636707`) showed that in a `d_fwd = 1 us`, `d_rev = 4_999 us`, `+80 ppm` MCU-gain trace over `DEFAULT_MAX_SYNC_AGE_US = 1_000_000 us`, `ClockSync::companion_to_mcu_lower_bound_us` (`crates/bbwire/src/clock_sync.rs:235-249`) stamped `HoldPosition` at `1_999_876 us` for true MCU time `2_005_080 us`, entering failsafe at `194_797 us` (`5_204 us` early). Prior PR #65 notes omitted actual relative MCU oscillator gain and upward slew lag. `crates/bbwire/src/clock_sync.rs:227-235`, `crates/bbnav/src/trunk.rs:673-686`, and `openspec/specs/wire-link/spec.md:32-46` currently document and test only the late-expiry upper bound.

## What Changes

- Append one conservative modelled early-expiry bound to `crates/bbwire/src/clock_sync.rs` rustdoc, `crates/bbnav/src/trunk.rs` rustdoc, and `openspec/specs/wire-link/spec.md` (preserving all existing translation, `t3` floor, scaling, and recovery requirements and leaving `openspec/changes/archive/` untouched):
  - For staging at `c >= t4`, MCU-clock staging shortfall satisfies `M_s - producer_mcu_us <= d_rev_mcu + max(0, (t3 - t4) - offset_us) + CLOCK_DRIFT_GUARD_US + skew_bound_us(sync_age) + delta_sync` (the `t3` floor can only reduce this shortfall; when `sample_min = t3 - t4` controls, the lag term is `0`).
  - Effective delay `d_eff = d_rev_mcu + max(0, (t3 - t4) - offset_us) = max(d_rev_mcu, Delta(t4) - offset_us)` stays `<= 5_001 us` under the default trunk lock model (`DEFAULT_MAX_RTT_US = 5_000 us`, `DEFAULT_MAX_SLEW_US = 500 us`, caller calls `clear_lock()` on `> DEFAULT_MAX_SYNC_AGE_US = 1_000_000 us` gaps before observing the next `Pong` and before staging, `±MAX_CLOCK_SKEW_PPM = ±100 ppm`, no unreset clock step, and bounded MCU ISR turnaround `<= 1_000 us`): `d_rev_mcu <= 5_001 us` including `+100 ppm` RTT rounding, and by induction `Delta(t4) - offset_us <= 2_501 us` because `max_slew_us = 500 >= 100` outpaces `1 s` drift.
  - Adding `CLOCK_DRIFT_GUARD_US` (`25 us`), `skew_bound_us(sync_age) + delta_sync` (`<= 200 us`), and physical/companion expiry terms `skew_bound_us(source_age_raw) + delta_hold` over the remaining freshness window (`<= 31 us` for `source_age_raw + hold <= 300_000 us`; under `-100 ppm` slow MCU, `delta_sync` cancels sync skew while `source_age_us` adds `<= 60 us`) yields one conservative modelled budget `<= 5_285 us` (`5.285 ms`, with rounding headroom).
- Add deterministic unit assertions with independent arithmetic oracles: cover a return-delay drop (`5_000 us -> 1 us` under `+100 ppm`) and `t3`-floor clamping alongside the existing slew test in `crates/bbwire/src/clock_sync.rs`, and retain the `#72` `+80 ppm` trace plus `+100 ppm` early-expiry (`<= 5_285 us`) and late-expiry (`<= 200_001 us` / `<= 300_001 us`) checks in `crates/bbnav/src/trunk.rs`.
- Out of scope: runtime logic changes, wire schema changes, archived OpenSpec proposals (`openspec/changes/archive/*`), and gate files.

## Capabilities

- Modified capability: `wire-link` (appends the modelled early-expiry bound to `Four-timestamp ping-pong microsecond clock synchronization`; leaves `Async Tokio companion serial trunk...` untouched and adds no new Requirement).

## Impact

- Modified files: `crates/bbwire/src/clock_sync.rs`, `crates/bbnav/src/trunk.rs`, `openspec/specs/wire-link/spec.md`.
- Gate files touched: none.
