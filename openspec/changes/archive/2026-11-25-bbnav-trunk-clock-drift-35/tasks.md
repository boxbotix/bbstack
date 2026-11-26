## 1. Design Ruling & Proposal Approval

- [x] 1.1 Owner ruling recorded on `OPEN-Q-1` (Option A: scale `producer_mcu_us` & `source_age_us` by `MAX_CLOCK_SKEW_PPM = 100` and expire `ClockSync` lock to `Syncing` after `1 s` without an accepted `Pong`, auto-recovering on next valid `Pong`) — Premise: `openspec/changes/bbnav-trunk-clock-drift-35/proposal.md:6` and `openspec/changes/bbnav-trunk-clock-drift-35/design.md:56` Check: Owner stamped `Approved-by: coby (2026-11-25) sha256:d06f7589d717` in `proposal.md` and `ateam state spec-check` passes

## 2. Accepted-Pong Sync Freshness & Bidirectional Oscillator-Skew Bounds (`bbwire`, `bbnav`)

- [x] 2.1 Implement the approved `OPEN-Q-1` accepted-`Pong` age bounding and `MAX_CLOCK_SKEW_PPM` scaling across `ClockSync::companion_to_mcu_lower_bound_us` and `CompanionTrunkCore::encode_command_staged` (`source_age_us` + `producer_mcu_us`) — Premise: `crates/bbnav/src/trunk.rs:576,379-387` keeps `clock_sync` alive indefinitely on rejected `Pong`s while `crates/bbwire/src/clock_sync.rs:193-199` subtracts a fixed `25 us` and `crates/bbnav/src/trunk.rs:528` leaves `source_age_us` in unscaled companion ticks Check: `cargo test --workspace` passes with deterministic unit and async tests covering `30 s` of `40 Hz` `6_200 us` rejected `Pong`s + `+80 ppm` drift + `3_500 us` transit + valid-`Pong` recovery, and `-80 ppm` / `+80 ppm` stick-age skew at `staged_at == t4` (`d_rev = 1 us`) across `300_000` -> `300_001` / `300_010 us` true stick age

## 3. Mutation Sensitivity, Spec Archive & Full Verification Gates

- [x] 3.1 Run `cargo mutants` on all touched `bbwire`/`bbnav` hunks, archive the OpenSpec delta, reconcile PR #65 rollout/early-expiry/near-boot notes, and pass `task verify` — Premise: `.agents/protocol.md` § 2–3 and `.agents/rules/safety-path.md` require zero surviving mutants, archived OpenSpec specs, consistent physical-behaviour documentation, and green workspace + STM32H743 BSP gates Check: `cargo mutants --in-diff` reports `0` missed mutants and `task verify` exits `0`
