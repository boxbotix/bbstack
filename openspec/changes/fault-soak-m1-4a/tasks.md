## 1. Clarification & Owner Sign-Off

- [ ] 1.1 Hold: OPEN-Q proposal awaits owner approval (`OPEN-Q-1` on Decision 3 Option A in `openspec/changes/fault-soak-m1-4a/design.md` and `Approved-by:` stamp in `openspec/changes/fault-soak-m1-4a/proposal.md`)

## 2. `bbwire` Health Telemetry & `bbcore` Safe-Output Guard

- [ ] 2.1 Extend `McuTelemetry` in `crates/bbwire/src/lib.rs:60-69` with `max_loop_dt_us: u16`, `failsafe_count: u32`, and `crc_error_count: u32`, updating `sample_envelopes()` (`crates/bbwire/src/lib.rs:144-154`) and adding round-trip + `MAX_WIRE_FRAME_LEN` bounds tests
- [ ] 2.2 Add `.is_finite()` setpoint validation to `arbitrate_authority` and `CommandMux` in `crates/bbcore/src/mux.rs:70-96,175-292` plus a `#![no_std]` `SafeSetpoint` / `MuxOutput::safe_envelope()` helper (`crates/bbcore/src/lib.rs:8-11`) enforcing zeroed disarmed outputs and immediate `McuFailsafe` on `NaN`/`±Inf` companion commands

## 3. `bbsim` 1 kHz Virtual Reflex Harness & `100,000+`-Tick Seeded Fault Campaign

- [ ] 3.1 Add `bbcrsf = { path = "../bbcrsf" }` to `crates/bbsim/Cargo.toml:9-12` and implement `VirtualReflexNode` + deterministic `SplitMix64` `FaultCampaign` in `crates/bbsim/src/{lib,fault_soak}.rs` (wired into `crates/bbsim/src/main.rs:1-4`)
- [ ] 3.2 Add deterministic `100,000+`-tick multi-seed integration tests in `crates/bbsim` asserting `<= 200_000 us` `McuFailsafe` on companion blackout/wire pull, `<= 300_000 us` teleop deadman zeroing, `<= 1_000 us` (`1` tick) CRSF override preemption, `crc_error_count` / `max_loop_dt_us` tracking, and zero `NaN` or uncommanded disarmed outputs

## 4. `bbnav soak` Runner & Mutation / Verification Gates

- [ ] 4.1 Implement `SoakTransport`, deterministic loopback/blackout MCU endpoint, and `run_soak` health/deadline verifier in `crates/bbnav/src/{lib,soak}.rs` and wire `bbnav soak [--ticks N] [--seed HEX] [--blackout-ms M]` in `crates/bbnav/src/main.rs:1-4` (marking the `M1.4b` OS serial adapter deferral with `// shortcut:`)
- [ ] 4.2 Prove new `bbwire`, `bbcore`, `bbsim`, and `bbnav` tests fail under `cp` + SHA-256 mutation and pass `task verify` (`cargo clippy --workspace -- -D warnings`, `cargo test --workspace`, `thumbv7em-none-eabihf` `no_std` + both `bbpilot` BSP checks, `ateam state spec-check`, and `ateam doctor --check`)
