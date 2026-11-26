# Design: `bbnav-trunk-clock-bounds-35`

Architect: gemini (gemini-4-carbon, medium)

## Context
Live codebase inventory on `gemini/bbnav-trunk-liveness-35` at `a363743` (`git log -S 'companion_to_mcu_us'` confirming `ClockSync::companion_to_mcu_us` in `crates/bbwire/src/clock_sync.rs:156` has been midpoint-only since `7eeee40`):
- **Midpoint offset asymmetry**: For any causal four-timestamp sample `(t1, t2, t3, t4)` accepted by `ClockSync::observe` (`crates/bbwire/src/clock_sync.rs:90-151`) with non-negative one-way delays `d_fwd >= 0`, `d_rev >= 0`, and `rtt_us = d_fwd + d_rev = (t4 - t1) - (t3 - t2)`, true clock offset `theta = mcu_us - companion_us` is strictly bounded in `[t2 - t4, t3 - t1]`:
  - Exact sample bounds: `lower_raw = t2 - t4` (`<= theta`) and `upper_raw = t3 - t1` (`>= theta`), with width `(t3 - t1) - (t2 - t4) = rtt_us + (t3 - t2)`. Even more tightly, since `t2 - t1 = theta + d_fwd >= theta` and `t3 - t4 = theta - d_rev <= theta` (`d_fwd, d_rev >= 0`), **`theta` always lies inside `[t3 - t4, t2 - t1]`** of width `rtt_us` (`<= max_rtt_us`, `5_000 us` default)!
- **Why deadlines slip late at `a363743`**:
  1. `ClockSync::observe` (`clock_sync.rs:123-141`) stores only the slewed midpoint `offset_us` (`((t2 - t1) + (t3 - t4)) / 2`), which can exceed true `theta` by up to `ceil(rtt_us / 2)` when `d_fwd > d_rev` (or more if slew-clamping lags a downward offset step at `clock_sync.rs:131-140`).
  2. `CompanionTrunkCore::encode_command_staged` (`crates/bbnav/src/trunk.rs:519-536`) computes `now_mcu_us = companion_to_mcu_us(now_companion_us)` and `producer_mcu_us = now_mcu_us.checked_sub(producer_age_us)`. On `(t1, t2, t3, t4) = (295_000, 4_200, 4_300, 299_500)` (`theta = -295_000`, `offset_us = -293_000`, `t3 - t4 = -295_200`, `t2 - t1 = -290_800`), staging at `305_000` yields `producer_mcu_us = 12_000` (`2_000 us` later than true MCU `10_000`), and staging a pre-boot `HoldPosition` at `294_000` yields `producer_mcu_us = 1_000` instead of underflowing.
  3. When that frame arrives at `rx_us = 12_200`, `CommandMux::update_companion_command` (`crates/bbcore/src/mux.rs:1361`) computes `producer_ts = 12_000.min(12_200) = 12_000`, so `300_001 us` stick clamping slips to `17_001 us` and `200_001 us` failsafe slips to `212_001 us`.
- **Non-blocking cleanups**: PR #65 rollout notes cite `0xfa1a_5d1e` instead of actual `WIRE_SCHEMA_HASH = 0xc35071fb` (`crates/bbwire/src/lib.rs:66,366`), and `openspec/specs/fault-soak/spec.md:14` still mentions `estimated_mcu_us`.

## Goals / Non-Goals
- **Goals**: (1) Eliminate or explicitly bound `ClockSync` asymmetry error in producer/stick expiry and pre-boot rejection without changing Wire v3 (`0xc35071fb`); (2) cover the reviewer's asymmetric `(295_000, 4_200, 4_300, 299_500)` trace with known boot time as the oracle; (3) fix PR #65 schema hash text and `fault-soak` spec wording.
- **Non-Goals**: Changing `bbwire` wire layout (`WIRE_PROTOCOL_VERSION = 3` and `WIRE_SCHEMA_HASH = 0xc35071fb` stay untouched) or MCU `bbcore::CommandMux` signatures.

## Decisions

### Decision 1 (`OPEN-Q-1`): Clock-Offset Uncertainty Policy — Conservative Physical-Time Bounds vs Bounded Asymmetry Tolerance
- **Option A (Recommended) — Conservative physical-time lower bound (`t3 - t4`) for `producer_mcu_us` and boot-epoch certainty:**
  - Track the latest valid sample's causal offset interval `[sample_min_offset_us, sample_max_offset_us] = [t3 - t4, t2 - t1]` alongside the slewed midpoint in `ClockSync` (`crates/bbwire/src/clock_sync.rs:38-161`), exposing `companion_to_mcu_lower_bound_us(companion_us)` (`companion_us + min(offset_us, sample_min_offset_us)`).
  - Because `t3 - t4 = theta - d_rev <= theta` for every causal sample (`d_rev >= 0`) and `min(offset_us, t3 - t4) <= t3 - t4 <= theta` even during post-lock slew clamping, `companion_to_mcu_lower_bound_us(staged_at_companion_us)` is **guaranteed `<=` true MCU staging time** (and `< 0` -> `None` whenever true MCU time is `< 0`, i.e. before MCU boot!).
  - In `CompanionTrunkCore::encode_command_staged` (`crates/bbnav/src/trunk.rs:519-545`):
    1. Reject non-teleop pre-boot sources using `clock_sync.companion_to_mcu_lower_bound_us(source_companion_us).is_none()` (guarantees any `HoldPosition`/`AutonomousVelocity`/`Disarmed` staged before MCU boot — or ambiguous within `d_rev` of boot — is rejected, e.g. `294_000 + (-295_200) = -1_200 -> None`).
    2. Translate `staged_at_companion_us` with `companion_to_mcu_lower_bound_us(staged_at_companion_us)`:
       - For non-teleop commands, require `Some(producer_mcu_us)` (rejecting pre-boot / uncertain near-boot staging).
       - For `TeleopVelocity` commands staged within `<= d_rev` after MCU boot (`295_000 + (-295_200) < 0` when `staged_at = 295_100`), fold any negative lower-bound deficit `deficit_us = (-(translated_i128)) as u64` into `source_age_us = (staged_at - source).saturating_add(deficit_us)` with `producer_mcu_us = 0` (unless `producer_age_us + deficit_us > COMPANION_TIMEOUT_US` or `source_age_us > TELEOP_DEADMAN_US`, in which case return `Ok(None)`).
  - On the reviewer's trace `(295_000, 4_200, 4_300, 299_500)` (`min_offset = -295_200`), staging at `305_000` (`true MCU = 10_000`) stamps `producer_mcu_us = 9_800` (`source_age_us = 295_000`): at MCU `15_001` (`true stick age 300_001`), `(15_001 - 9_800) + 295_000 = 300_201 > 300_000` -> **clamped to `0.0 m/s`**; at MCU `210_001` (`true producer age 200_001`), `210_001 - 9_800 = 200_201 > 200_000` -> **`McuFailsafe`**; and `HoldPosition` at `294_000` yields `294_000 - 295_200 = -1_200 -> None` (**rejected**).
  - *Cost / blast radius*: ~45 LOC across `crates/bbwire/src/clock_sync.rs`, `crates/bbnav/src/trunk.rs`, and `crates/bbnav/src/soak.rs`; zero `bbwire` schema or `bbcore` changes.
  - *Forecloses*: Keeping a single unrefreshed command alive during the final `d_rev` (`<= 5 ms` worst-case, `< 0.2 ms` typical UART) of its `200 ms`/`300 ms` timeout window (no effect on healthy `>= 10 Hz` / `50 Hz` command streams).
- **Option B — Bounded physical-time tolerance (`±(max_rtt_us / 2 + crystal_drift)`) in specs:**
  - Keep midpoint `companion_to_mcu_us` in `crates/bbnav/src/trunk.rs:519` (tightening `ClockSync::observe` so downward raw offsets are not held high across slew steps if needed) and update `openspec/specs/{wire-link,crsf-mux}/spec.md` to permit up to `ceil(max_rtt_us / 2)` (`2_500 us` at default `5_000 us` max RTT) of late deadline slip and pre-boot acceptance window.
  - *Cost / blast radius*: ~25 LOC in `openspec/specs/{wire-link,crsf-mux}/spec.md` and `clock_sync.rs`.
  - *Forecloses*: Strict physical-time upper bounds (`<= 200.000 ms` producer failsafe, `<= 300.000 ms` stick deadman, and zero pre-boot acceptance).
- **Adopter seam**: `ClockSync::companion_to_mcu_lower_bound_us` (`crates/bbwire/src/clock_sync.rs`) and `CompanionTrunkCore::encode_command_staged` (`crates/bbnav/src/trunk.rs:500-549`). Callers of `CompanionTrunkHandle` do nothing and automatically gain conservative physical-time deadline enforcement (Option A) or documented `±2.5 ms` midpoint tolerance (Option B).

## Risks / Trade-offs
- **Crystal drift between `Ping`s under Option A**: At `40 Hz` `Ping` (`25 ms` interval) and `±100 ppm` worst-case crystal skew (`2.5 us` per `25 ms`, or `20 us` across `200 ms` silence before session expiry at `trunk.rs:420`), subtracting a `25 us` (`CLOCK_DRIFT_GUARD_US`) margin from `sample_min_offset_us` covers worst-case inter-ping oscillator drift across the entire `200 ms` window while shaving `< 0.03 ms` off nominal timeouts (`modelled`).

## Migration Plan
1. Apply owner's `OPEN-Q-1` ruling in `crates/bbwire/src/clock_sync.rs` and `crates/bbnav/src/{trunk.rs,soak.rs}`, plus update `openspec/specs/fault-soak/spec.md:14` and PR #65's `0xc35071fb` rollout note.
2. Add deterministic unit and full-duplex async tests reproducing `(295_000, 4_200, 4_300, 299_500)` (plus slew-lag and crystal-drift boundaries) against known MCU boot time.
3. Run `cargo mutants` (`0` missed) and `task verify`, archive this OpenSpec change, push, and request re-review.

## Open Questions
- **`OPEN-Q-1` (Needs Owner Ruling)**: Adopt Option A (use causal lower-bound clock offset `min(offset_us, t3 - t4) - 25 us` for command staging and boot-epoch checks so `200 ms` failsafe and `300 ms` stick deadman never slip past physical time and pre-boot/ambiguous near-boot commands fail closed, expiring single unrefreshed frames up to `d_rev <= 5 ms` early) or Option B (keep midpoint offset translation and widen `wire-link` / `crsf-mux` specs to allow `<= 2.5 ms` late expiry and near-boot acceptance under asymmetric `Ping`/`Pong` delay)?
