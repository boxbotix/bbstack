## 1. Clarification & Owner Sign-Off

- [x] 1.1 Proposal approved by owner (`sha256:0e0ac68e5072`, `OPEN-Q-2` ruled Decision 4 Option A) — Premise: `.agents/protocol.md:19` requires owner re-approval (`Approved-by: <name> (<YYYY-MM-DD>) sha256:<12 hex>`) after updating `proposal.md`, `design.md`, and `specs/fault-soak/spec.md` for PR #13 review findings and removing the hold in the same edit before code commits. Acceptance: `ateam state spec-check` passes with no active hold.

## 2. `bbwire` Health Telemetry & `bbcore` Safe-Output Guard

- [x] 2.1 Extend `McuTelemetry` in `crates/bbwire/src/lib.rs:60-69` with `max_loop_dt_us: u16`, `failsafe_count: u32`, and `crc_error_count: u32`, updating `sample_envelopes()` (`crates/bbwire/src/lib.rs:144-154`) and adding round-trip + `MAX_WIRE_FRAME_LEN` bounds tests
- [x] 2.2 Add `.is_finite()` setpoint validation to `arbitrate_authority` and `CommandMux` in `crates/bbcore/src/mux.rs:70-96,175-292` plus a `#![no_std]` `SafeEnvelope` / `MuxOutput::safe_envelope()` helper (`crates/bbcore/src/lib.rs:8-11`) enforcing zeroed disarmed outputs and immediate `McuFailsafe` on `NaN`/`±Inf` companion commands

## 3. `bbsim` 1 kHz Virtual Reflex Harness & `100,000+`-Tick Seeded Fault Campaign

- [x] 3.1 Add `bbcrsf = { path = "../bbcrsf" }` to `crates/bbsim/Cargo.toml:9-12` and implement `VirtualReflexNode` + deterministic `SplitMix64` `FaultCampaign` in `crates/bbsim/src/{lib,fault_soak}.rs` (wired into `crates/bbsim/src/main.rs:1-4`)
- [x] 3.2 Add deterministic `100,000+`-tick multi-seed integration tests in `crates/bbsim` asserting `McuFailsafe` on companion blackout/wire pull, teleop deadman zeroing, `<= 1_000 us` (`1` tick) CRSF override preemption, `crc_error_count` / `max_loop_dt_us` tracking, and zero `NaN` or uncommanded disarmed outputs

## 4. `bbnav soak` Runner & Initial Verification Gates

- [x] 4.1 Implement `SoakTransport`, deterministic loopback/blackout MCU endpoint, and `run_soak` health/deadline verifier in `crates/bbnav/src/{lib,soak}.rs` and wire `bbnav soak [--ticks N] [--seed HEX] [--blackout-ms M]` in `crates/bbnav/src/main.rs:1-4` (marking the `M1.4b` OS serial adapter deferral with `// shortcut:`)
- [x] 4.2 Prove initial `bbwire`, `bbcore`, `bbsim`, and `bbnav` tests fail under `cp` + SHA-256 mutation and pass `task verify`

## 5. PR #13 Review Fixes (Discrete-Tick Deadlines, Pre-Blackout Authority Gate & Timestamped `SoakTransport`)

- [x] 5.1 Remove `saturating_sub(dt_us)` in `crates/bbsim/src/fault_soak.rs:274-289,671-710,842-868` to record true transition elapsed timestamps bounded by `(200_000, 200_000 + step_dt_us]` and `(300_000, 300_000 + step_dt_us]`, and add spec-literal unit tests covering both aligned (`1_000 us` -> `201_000 us` / `301_000 us`) and jittered (`201_250 us` / `301_250 us`) boundary crossings — Premise: `crates/bbsim/src/fault_soak.rs:676-705` underreported transition age by `dt_us` against `openspec/specs/crsf-mux/spec.md:29-30`. Acceptance: `cargo test -p bbsim` passes and off-by-one-tick regressions fail.
- [x] 5.2 Update `SoakTransport` + `SimulatedMcuEndpoint` + `run_soak` in `crates/bbnav/src/soak.rs:13-70,145-184,361-409` to deliver timestamped `SoakRxChunk { rx_companion_us, bytes }` scheduled by actual link delay and to require confirmed pre-blackout companion authority plus a fresh `failsafe_count` increment during blackout, with unit tests for `180 us` vs `1_000 us` delays, `> 5_000 us` RTT rejection, and pre-blackout TX drop (`ticks 700..999`) failure — Premise: `crates/bbnav/src/soak.rs:369,390` hardcoded `t4_us = companion_now_us + 390` and passed pre-existing failsafes. Acceptance: `cargo test -p bbnav` passes.
- [x] 5.3 Re-prove mutation kills (`cp` + `shasum -a 256` restore) on the new `bbsim` and `bbnav` checks, archive `openspec/changes/fault-soak-m1-4a` into `openspec/specs/{fault-soak,wire-link,crsf-mux}/spec.md`, pass `task verify`, and re-request review on PR #13 — Premise: `.agents/protocol.md:22-28`. Acceptance: All mutants killed (`detection`) and `task verify` exits `0`.
