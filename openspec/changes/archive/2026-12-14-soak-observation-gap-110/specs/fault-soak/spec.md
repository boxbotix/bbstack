## MODIFIED Requirements

### Requirement: Companion soak runner and failsafe deadline verification
`bbnav` SHALL expose `bbnav soak` running `CompanionTrunkCore` against `bbsim::VirtualReflexNode` over `SoakTransport` (`SoakRxChunk`) exchanging `Ping`/`Pong` and `CompanionCommand`/`McuTelemetry` with genuine transport-scheduled arrivals, tracking `ClockSync` RTT/offset and `failsafe_count`/`crc_error_count`/`max_loop_dt_us`, requiring recent pre-blackout authority and a bracketed fresh blackout `failsafe_count` increment, and exiting non-zero on deadline, observation, lock, or safety failure.

#### Scenario: CLI soak run verifies genuine transport RTT, pre-blackout authority, and fresh blackout failsafe transition
- **WHEN** `bbnav soak` executes a deterministic multi-thousand-tick soak including an injected companion blackout and recovery over `SoakTransport` delivering `SoakRxChunk` frames scheduled by link one-way delay
- **THEN** `bbnav soak` locks `ClockSync` using true `rx_companion_us` `Pong` timestamps (rejecting over-threshold RTT) and confirms companion authority (`CompanionAutonomous` or `CompanionTeleop`) with zero prior failsafes from the latest telemetry at or before blackout start, no more than four times the pre-blackout maximum loop duration (`4 * u64::from(pre_blackout_max_loop_dt_us)`) before that start
- **AND** it requires the first blackout `McuFailsafe` report to show a fresh `failsafe_count` increment whose immediately preceding telemetry shows companion authority with zero failsafes and has an MCU timestamp strictly earlier by at most four times `max_loop_dt_us` (`4 * u64::from(max_loop_dt_us)`)
- **AND** the first blackout `McuFailsafe` report has heartbeat age in `(200_000, 200_000 + 4 * u64::from(max_loop_dt_us)]` measured from the last pre-blackout command's producer timestamp; if either observation check fails, `observed_blackout_to_failsafe_us` stays unset and the run fails
- **AND** it verifies post-blackout recovery, prints a structured summary, and exits `0` (or non-zero if a pre-blackout failsafe, either observation check failure, RTT rejection, overdue transition, or output safety violation occurs)

#### Scenario: Telemetry observation gap before blackout or across transition precludes a pass
- **WHEN** a `SoakTransport` preserves `Ping`/`Pong` against `VirtualReflexNode` while omitting `McuTelemetry` so the latest pre-blackout telemetry is older than `4 * u64::from(pre_blackout_max_loop_dt_us)` (such as omitting `Command` on `[700, 1000)` and `Telemetry` on `[700, 1198)`) or the telemetry immediately preceding the first blackout `McuFailsafe` report is missing or earlier by more than `4 * u64::from(max_loop_dt_us)`
- **THEN** `run_soak` leaves `observed_blackout_to_failsafe_us` unset (`None`), clears `pre_blackout_authority_confirmed` whenever the pre-blackout observation check fails, and returns `SoakSummary::passed() == false`
