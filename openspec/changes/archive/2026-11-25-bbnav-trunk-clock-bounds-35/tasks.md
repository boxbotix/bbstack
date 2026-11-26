## 1. Design Ruling & Proposal Approval

- [x] 1.1 Owner ruling recorded on `OPEN-Q-1` (Option A: use causal lower-bound `ClockSync` offset `min(offset_us, t3 - t4) - 25 us` so `200 ms` failsafe and `300 ms` stick deadman never slip late and pre-boot commands fail closed) — Premise: `openspec/changes/bbnav-trunk-clock-bounds-35/proposal.md:6` and `openspec/changes/bbnav-trunk-clock-bounds-35/design.md:54` Check: Owner stamped `Approved-by: coby (2026-11-25) sha256:c3ccfa17af49` in `proposal.md` and `ateam state spec-check` passes

## 2. ClockSync Offset Uncertainty & Asymmetric Deadline Enforcement (`bbwire`, `bbnav`)

- [x] 2.1 Implement the approved `OPEN-Q-1` clock-offset uncertainty handling in `ClockSync` and `bbnav::trunk` (plus `bbnav::soak` if applicable) and update `fault-soak` / PR #65 `0xc35071fb` notes — Premise: `crates/bbwire/src/clock_sync.rs:123,156` translates timestamps with midpoint `offset_us` only and `crates/bbnav/src/trunk.rs:519-536` derives `producer_mcu_us` and boot-epoch checks from that midpoint, allowing asymmetric `(t1, t2, t3, t4) = (295_000, 4_200, 4_300, 299_500)` (`rtt = 4_400 us`, true boot at `295_000 us`) to stamp `producer_mcu_us` `2_000 us` late and accept a pre-boot `HoldPosition` at `294_000 us` Check: `cargo test --workspace` passes with deterministic unit and async tests covering `(295_000, 4_200, 4_300, 299_500)` against the known boot-time oracle across `300_001 us` true stick age, `200_001 us` true producer age, pre-boot `294_000 us` rejection, slew-clamp lag, and inter-ping crystal drift

## 3. Mutation Sensitivity, Spec Archive & Full Verification Gates

- [x] 3.1 Run `cargo mutants` on all touched `bbwire`/`bbnav` hunks, archive the OpenSpec delta, update PR #65 description (`0xc35071fb`), and pass `task verify` — Premise: `.agents/protocol.md` § 2–3 and `.agents/rules/safety-path.md` require zero surviving mutants, archived OpenSpec specs, and green workspace + STM32H743 BSP gates Check: `cargo mutants --in-diff` reports `0` missed mutants and `task verify` exits `0`
