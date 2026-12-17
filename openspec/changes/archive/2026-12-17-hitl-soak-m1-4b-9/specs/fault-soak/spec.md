## ADDED Requirements

### Requirement: Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
`bbnav` SHALL expose `bbnav hitl-soak` (`run_hitl_soak` on `CompanionTrunkHandle` + `TrunkTapEvent`) exercising `#35` stale-producer liveness on `/dev/ttyAMA3` and `tokio::io::duplex`. After warmup confirms `ClockSync`, `Loaded`, and `P3`, it SHALL pause the `50 Hz` producer without clearing staged input, verify stale input stops fresh commands, enforce `P3 <= 200_000 us < P4 <= 200_000 us + 4 * max_loop_dt_us` bracketing and recovery, log diagnostics, and exit zero only on a complete pass.

#### Scenario: Multi-cycle duplex HITL soak verifies paused stale producer, P3 equality boundary, bracketed failsafe latency, and recovery
- **WHEN** `run_hitl_soak` runs over `tokio::io::duplex` against `McuTrunkEndpoint` and `CommandMux` from a non-zero prior `failsafe_count` baseline across multiple scheduled paused-producer blackouts (without calling `clear_command_mode()`, including a cycle where the final pre-failsafe `P3` sample lands at exact age `200_000 us`) for its full duration
- **THEN** warmup locks `ClockSync` and confirms `CompanionAutonomous`, zero fresh `CompanionCommand` frames are transmitted from stale staged input during any pause, and relative to the final transmitted command `producer_mcu_us` each cycle observes consecutive samples with `P3` age `<= 200_000 us <` first `P4` age `<= 200_000 us + 4 * max_loop_dt_us`, gap `<= 4 * max_loop_dt_us`, and exact `+1` `failsafe_count`
- **AND** every cycle recovers to `CompanionAutonomous` after resuming the `50 Hz` producer, records checkpoint, per-cycle bracket, and final diagnostic output, and returns `HitlSoakSummary::passed() == true`

#### Scenario: Late P3 sample, stale command emission, observation gap, overdue or early failsafe, override, reboot, error delta, or early stop fails closed
- **WHEN** `run_hitl_soak` encounters a late `P3` sample past `200_000 us` even when `P4` is in range (such as `P3` at `200_500 us` and `P4` at `204_500 us` with `max_loop_dt_us = 1_200 us`), a fresh command from stale input during pause, gap `> 4 * max_loop_dt_us`, tap lag, overdue/early `P4`, `DirectCrsfOverride`, MCU reboot, error delta, `max_loop_dt_us > cfg.max_loop_dt_us`, or early stop
- **THEN** `run_hitl_soak` records the specific failure counter, returns `HitlSoakSummary::passed() == false`, and the CLI exits non-zero

#### Scenario: HITL soak CLI argument, serial-open, and shutdown failure handling
- **WHEN** `parse_hitl_soak_args` receives an invalid baud, zero duration, `blackout_ms < 300`, a blackout interval unable to fit a cycle inside `duration_s`, `max_loop_dt_us < 1_000`, or an unknown flag, or `bbnav hitl-soak` fails to open `--serial-port` or terminates early on shutdown signal
- **THEN** invalid arguments fail validation before opening any serial port, failed serial open and early shutdown exit non-zero, and existing recording commands remain unchanged
