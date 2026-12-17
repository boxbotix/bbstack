## ADDED Requirements

### Requirement: Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
`bbnav` SHALL expose `bbnav hitl-soak` (`run_hitl_soak` on `CompanionTrunkHandle` + `TrunkTapEvent`) exercising `#35` stale-producer liveness on `/dev/ttyAMA3` and `tokio::io::duplex`. After warmup confirms `ClockSync`, `Loaded` domain, and `CompanionAutonomous`, it SHALL pause the `50 Hz` producer without clearing staged input, verify stale input stops fresh commands, check bracketed failsafe latency and recovery, reject faults or early stops, support `--mcap-out`, and exit non-zero on failure.

#### Scenario: Multi-cycle duplex HITL soak verifies paused stale producer, bracketed MCU failsafe latency, and recovery
- **WHEN** `run_hitl_soak` runs over `tokio::io::duplex` against `McuTrunkEndpoint` and `CommandMux` from a non-zero prior `failsafe_count` baseline across multiple scheduled paused-producer blackouts (without calling `clear_command_mode()`) for its full duration
- **THEN** warmup locks `ClockSync` and confirms `CompanionAutonomous`, zero fresh `CompanionCommand` frames are transmitted from stale staged input during any pause, and each blackout observes consecutive `CompanionAutonomous` and `McuFailsafe` telemetry at most `4 * max_loop_dt_us` apart (with `max_loop_dt_us <= cfg.max_loop_dt_us`) and an exact `+1` `failsafe_count`
- **AND** every cycle records the observed bracket with first `McuFailsafe` age `uptime_us - last_cmd.producer_mcu_us` in `(200_000, 200_000 + 4 * max_loop_dt_us]`, recovers to `CompanionAutonomous` after resuming the `50 Hz` producer, and returns `HitlSoakSummary::passed() == true`

#### Scenario: Stale command emission, observation gap, overdue or early failsafe, override, reboot, error delta, or early stop fails closed
- **WHEN** `run_hitl_soak` encounters a fresh command transmitted from stale input during pause, a missing telemetry bracket (`uptime_us - prev_us > 4 * max_loop_dt_us`), tap lag, an overdue (`> 200_000 + 4 * max_loop_dt_us`) or early (`<= 200_000 us`) failsafe, `DirectCrsfOverride`, an MCU reboot (`uptime_us` regression or `boot_session_epoch` change), any post-warmup wire/IMU/decode/TX-timeout error delta, `max_loop_dt_us > cfg.max_loop_dt_us`, or early stop
- **THEN** `run_hitl_soak` records the specific failure counter, returns `HitlSoakSummary::passed() == false`, and the CLI exits non-zero

#### Scenario: HITL soak CLI validation and non-truncating `--mcap-out` safety before serial open
- **WHEN** `parse_hitl_soak_args` receives an invalid baud, zero duration, `blackout_ms < 300`, a blackout interval unable to fit a cycle inside `duration_s`, `max_loop_dt_us < 1_000`, or an unknown flag, or `bbnav hitl-soak` fails to open `--serial-port` with `--mcap-out`
- **THEN** validation fails before opening any serial port, and a failed open neither truncates an existing `--mcap-out` file nor leaves a partial new file
