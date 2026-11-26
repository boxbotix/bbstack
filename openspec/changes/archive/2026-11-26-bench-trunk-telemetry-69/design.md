# Design: `bench-trunk-telemetry-69`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

Session `file:line` inventory (`git log -S 'let _ = matches!'` verified the `#55` `soak.rs` item was already removed in `3c75ee9`):
- `crates/bbwire/src/lib.rs:64,68,151-164,1081-1102`: `McuTelemetry` (`WIRE_PROTOCOL_VERSION = 3`, `WIRE_SCHEMA_HASH` auto-computed by `crates/bbwire/build.rs`) carries raw `body_rates_rad_s: [f32; 3]` and `accel_body_m_s2: [f32; 3]` (`worst_case_telem` encodes in `<= 128 B` inside `MAX_WIRE_FRAME_LEN = 256`), with zero fields for IMU validity, sample timestamp/age, or IMU fault counts.
- `crates/bbcore/src/imu.rs:1279-1320`: `ImuSession::sample_1khz` returns `None` on `DRDY` timeout without fresh status, SPI transfer error, disconnected `WHO_AM_I`, `0x8000` reset sentinel, or non-finite calibrated output, preserving `self.last_sample` and incrementing `ImuHealth` (`invalid_samples`, `spi_errors`, `drdy_timeouts`).
- `firmware/bbpilot/src/main.rs:194-212,230-252` & `firmware/bbpilot/src/bsp/{ark_h7.rs:1544-1551,lucid_h7.rs:87-100}`: `main` never records when the last valid `ImuSample` arrived; at `250 Hz` (`:231-235`) it substitutes `board.last_imu_sample()` indefinitely on disconnect or `[0.0; 3]` / `[0.0, 0.0, -9.806_65]` before first sample while `uptime_us` advances (`board.enforce_disarmed()` at `:224` keeps hardware disarmed).
- `crates/bbnav/src/mavlink.rs:1785-1810`: `#31 ATTITUDE_QUATERNION` checks only `body_rates_rad_s.iter().all(|v| v.is_finite())`, which passes stale cached or pre-boot `[0.0; 3]` rates.
- `crates/bbnav/src/trunk.rs:83-108,146-181,814-820,1083-1312,1334-1377`, `crates/bbnav/src/main.rs:34-56`, `docs/hardware/bench-wiring.md:138`:
  - `open_serial_trunk` (`trunk.rs:818`) ignores `let _ = stream.set_exclusive(true);`, permitting concurrent writers on `/dev/ttyAMA3`.
  - After `#35` (`0df33c5`), `bbnav trunk` starts with `staged = None` (`tx_cmds=0`), so `bench-wiring.md:138` (`bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --duration-ms 10000`) stays in `McuFailsafe` instead of entering `CompanionAutonomous` (`P3`) to test `P3 -> P4` wire pulls.
  - On a stalled real tty (`CTS` deasserted / wire pull), `writer_task` (`trunk.rs:1083-1312`) queues frames into the OS tty buffer without calling `SerialPort::clear(ClearBuffer::Output)` (`tcflush(TCOFLUSH)`) when `LinkHealthState::Stale` or write timeouts occur.

## Goals / Non-Goals

- **Goals:** Make missing vs stale vs live IMU samples unambiguous on `bbwire` and in `bbnav::mavlink`; add an opt-in `--bench-hold` `50 Hz` `HoldPosition` producer for Gate 3; fail closed on `set_exclusive(true)` port contention and purge queued OS tty TX bytes on `Stale` / write timeout.
- **Non-Goals:** Enabling physical actuator outputs in `bbpilot` (`main.rs:224` remains disarmed); `bbsim` Ackermann zero-speed yaw / `step()` >100 ms physics changes (tracked separately on `#55` for `M1.5` SITL); 24-hour hardware soak execution (`M1.4b` on `#9`).

## Decisions

### Decision 1 (`OPEN-Q-1`): Wire representation of IMU validity, sample timestamp/age & fault count in `McuTelemetry`
- **Option A (Recommended): Replace raw top-level `body_rates_rad_s` / `accel_body_m_s2` on `McuTelemetry` with `imu: ImuTelemetry` (`Unavailable` | `Sample { sample_mcu_us: u64, latest_read_ok: bool, body_rates_rad_s: [f32; 3], accel_body_m_s2: [f32; 3], temp_c: f32 }`) + `imu_fault_count: u32`.** Before first valid read (or `imu_variant == None`), `bbpilot` sends `ImuTelemetry::Unavailable` (zero fabricated gravity/rates). After a valid read at `t_s`, `Sample` carries exact `sample_mcu_us = t_s` (`age = uptime_us.saturating_sub(sample_mcu_us)`) and `latest_read_ok = imu_sample.is_some()` (`false` within `1 ms` of a missed read), while `imu_fault_count` sums `invalid_samples + spi_errors + drdy_timeouts`. Worst-case frame stays `< 145 B` (`<= 256 B`). *Cost:* ~95 LoC across `bbwire`, `bbpilot`, `bbnav`, `bbsim`. *Blast radius:* All `McuTelemetry` constructors/readers (`WIRE_SCHEMA_HASH` auto-updates). *Forecloses:* Silent accidental consumption of placeholder `[0, 0, -9.81]` floats.
- **Option B: Keep flat `body_rates_rad_s` / `accel_body_m_s2` fields and append `imu_valid: bool`, `imu_age_us: u32` (`u32::MAX` when unavailable), and `imu_fault_count: u32`.** *Cost:* ~55 LoC. *Blast radius:* Same crates, smaller struct-literal diff. *Forecloses:* Compile-time prevention of reading placeholder floats when `imu_valid == false`.
- **Adopter seam:** `McuTelemetry` consumers pattern-match `telem.imu` (`Option A`) and check `latest_read_ok` / `uptime_us.saturating_sub(sample_mcu_us) <= max_age_us` (`mavlink.rs:1785` withholds `#31 ATTITUDE_QUATERNION` when `Unavailable` or stale). Doing nothing fails compilation at any direct `.body_rates_rad_s` access rather than silently using stale data.

### Decision 2 (`OPEN-Q-2`): Bench Gate 3 `50 Hz` `HoldPosition` producer mode (`#9`)
- **Option A (Recommended): Add opt-in `--bench-hold` (`TrunkConfig.bench_hold: bool`, default `false`) to `bbnav trunk` and update `docs/hardware/bench-wiring.md:138`.** Default `bbnav trunk` remains passive (`tx_cmds = 0`, preserving `#35`). With `--bench-hold`, `drive_trunk_until_exit` ticks every `command_interval_us` (`20 ms` = `50 Hz`) and stages a fresh `CompanionMode::HoldPosition` whenever `clock_locked == true` (never sending `NetworkArmRequest`), driving `CommandMux` into disarmed `P3 CompanionAutonomous` so cable pulls / `kill -9` increment `mcu_failsafes` (`P3 -> P4`). *Cost:* ~45 LoC in `bbnav` + doc update. *Blast radius:* `crates/bbnav/src/{main.rs,trunk.rs}`, `docs/hardware/bench-wiring.md`. *Forecloses:* Accidentally commanding `P3` without passing `--bench-hold`.
- **Option B: Keep `bbnav trunk` flagless and add a separate `bbnav bench-gate3` subcommand.** *Cost:* ~90 LoC duplicating CLI arg parsing and summary output. *Blast radius:* `crates/bbnav/src/{main.rs,lib.rs}`, `bench-wiring.md`. *Forecloses:* Single-command flag parity with existing `bbnav trunk` diagnostics.
- **Adopter seam:** Library callers of `TrunkConfig::default()` get `bench_hold: false` (`tx_cmds = 0`); bench operators pass `--bench-hold` for Gate 3. Doing nothing keeps `bbnav trunk` passive.

### Decision 3 (`OPEN-Q-3`): Exclusive serial port lock & OS tty TX buffer purge on `Stale` (`#55`)
- **Option A (Recommended): Propagate `stream.set_exclusive(true)` errors as `TrunkError::SerialOpen` in `open_serial_trunk` (`trunk.rs:818`), AND pass an optional `TxDiscardFn` (`tokio_serial::SerialPort::clear(&port, ClearBuffer::Output)` on OS serial streams) into `spawn_companion_trunk_io`, invoked on transition to `LinkHealthState::Stale` or `WriteOutcome::TimedOut` alongside `need_resync_delimiter = true`.** Verified against a real Unix `pty` pair test (`openpty` / `tokio::io::unix`) for both exclusive-open rejection and stalled-slave buffer drain. *Cost:* ~65 LoC + Unix pty test. *Blast radius:* `crates/bbnav/src/trunk.rs`. *Forecloses:* Sharing one serial device across two concurrent processes.
- **Option B: Enforce `set_exclusive(true)` error only, omitting `ClearBuffer::Output` (`tcflush`).** Relies on MCU-side `producer_mcu_us` (`200 ms`) rejecting burst-drained stale commands on reconnect. *Cost:* ~15 LoC. *Blast radius:* `open_serial_trunk` only. *Forecloses:* Immediate wire clearance after long `CTS` stalls (`~4 KB` queued bytes take `~45 ms` to drain at `921.6 kbaud`).
- **Adopter seam:** `open_serial_trunk` now fails immediately (`EBUSY`) if another process holds `/dev/ttyAMA3` (e.g., an orphaned background `bbnav trunk`); callers of generic `spawn_companion_trunk_io` need no changes.

## Risks / Trade-offs

- **[Wire schema hash bump]** Modifying `McuTelemetry` changes `WIRE_SCHEMA_HASH`, causing mismatched companion/MCU builds to reject frames via `schema_mismatch_count` -> Flash `bbpilot` and rebuild `bbnav` from the same commit before Gate 3.
- **[`ClearBuffer::Output` mid-frame cut]** Calling `tcflush(TCOFLUSH)` during a stall can truncate a partially transmitted COBS frame in the UART FIFO -> Setting `need_resync_delimiter = true` prepends `0x00` before the next frame so `McuTrunkEndpoint` discards the torn fragment cleanly (`crc_error_count += 1`).

## Migration Plan

1. Update `bbwire::McuTelemetry` (`ImuTelemetry` + `imu_fault_count`), golden round-trip vectors, and `bbpilot` `1 kHz` sample timestamp tracking (`bsp-ark-h7` + `bsp-lucid-h7`).
2. Update `bbnav::{mavlink,soak,trunk,main}` and `bbsim::fault_soak` for `ImuTelemetry`, `--bench-hold`, `set_exclusive(true)` fail-closed check, and `ClearBuffer::Output` on `Stale`/timeout.
3. Update `docs/hardware/bench-wiring.md` Gate 1/2/3 notes, archive `bench-trunk-telemetry-69`, and run `task verify` + `cargo mutants`.

## Open Questions

- **`OPEN-Q-1` (Needs Owner Ruling):** `McuTelemetry` IMU schema — Option A (recommended: `ImuTelemetry::{Unavailable, Sample { sample_mcu_us, latest_read_ok, body_rates_rad_s, accel_body_m_s2, temp_c }}` + `imu_fault_count`) vs Option B (flat arrays + `imu_valid: bool`, `imu_age_us: u32`, `imu_fault_count: u32`)?
- **`OPEN-Q-2` (Needs Owner Ruling):** Gate 3 `HoldPosition` producer — Option A (recommended: opt-in `--bench-hold` flag on `bbnav trunk`) vs Option B (separate `bbnav bench-gate3` subcommand)?
- **`OPEN-Q-3` (Needs Owner Ruling):** Companion serial trunk hardening — Option A (recommended: fail on `set_exclusive(true)` error + `ClearBuffer::Output` TX purge on `Stale`/write-timeout with Unix pty test) vs Option B (`set_exclusive(true)` error check only)?
