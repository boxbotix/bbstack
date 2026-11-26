## 1. Design Approval Gate

- [ ] 1.1 Hold: OPEN-Q proposal awaits owner approval (`OPEN-Q-1`, `OPEN-Q-2`, `OPEN-Q-3`) — Premise: `openspec/changes/bench-trunk-telemetry-69/proposal.md:6` and `openspec/changes/bench-trunk-telemetry-69/design.md:57-61`. Check: Owner stamps `Approved-by: <name> (<YYYY-MM-DD>) sha256:<12 hex>` in `proposal.md` and removes this hold.

## 2. Wire Schema & Firmware IMU Telemetry Composition (`#69`, `OPEN-Q-1`)

- [ ] 2.1 Add explicit IMU sample availability, sample MCU timestamp/freshness, and `imu_fault_count` to `bbwire::McuTelemetry` per `OPEN-Q-1`, track last valid IMU sample timestamp in `firmware/bbpilot`, and extract a pure `#![no_std]` telemetry composition helper exercised through `encode_mcu_frame` / `decode_mcu_frame` across no-first-sample, post-sample disconnect, stale age advancement, and recovery — Premise: `crates/bbwire/src/lib.rs:151-164,1081-1102`, `crates/bbcore/src/imu.rs:1279-1320`, and `firmware/bbpilot/src/main.rs:194-252`. Check: `cargo test -p bbwire -p bbcore`, `check:nostd`, and dual-BSP `check:firmware` pass; independent-oracle wire round-trip test is shown able to fail via `cargo mutants`.

## 3. Companion MAVLink, Soak & SITL Telemetry Consumers (`#69`, `OPEN-Q-1`)

- [ ] 3.1 Gate `bbnav::mavlink` `#31 ATTITUDE_QUATERNION` body-rate emission on valid, fresh `McuTelemetry` IMU data (withholding `#31` when IMU is unavailable or stale) and update `bbnav::{main,trunk,soak}` and `bbsim::fault_soak` telemetry constructors/summaries — Premise: `crates/bbnav/src/mavlink.rs:1785-1810`, `crates/bbnav/src/soak.rs:265-282`, `crates/bbnav/src/main.rs:36-56`, and `crates/bbsim/src/fault_soak.rs:271-287`. Check: `cargo test -p bbnav -p bbsim` passes with regression coverage for pre-sample and disconnected IMU withholding `#31 ATTITUDE_QUATERNION`, verified with `cargo mutants`.

## 4. Companion Trunk `--bench-hold`, Port Exclusivity & `Stale` TX Purge (`#9`, `#55`, `OPEN-Q-2`, `OPEN-Q-3`)

- [ ] 4.1 Enforce `set_exclusive(true)` failure in `open_serial_trunk`, purge OS tty output buffers on `LinkHealthState::Stale` / write timeout per `OPEN-Q-3`, add opt-in `--bench-hold` `50 Hz` `HoldPosition` staging per `OPEN-Q-2`, update `docs/hardware/bench-wiring.md` Gate 1–3, archive `bench-trunk-telemetry-69`, and run full verification — Premise: `crates/bbnav/src/trunk.rs:83-108,146-181,814-820,1083-1377,1404-1436` and `docs/hardware/bench-wiring.md:129-139`. Check: Unix pty contention/stall tests, `--bench-hold` `P3 -> P4` failsafe test, `cargo mutants -p bbnav -f crates/bbnav/src/trunk.rs --in-diff`, and `task verify` exit `0`.
