## MODIFIED Requirements

### Requirement: Companion soak runner and failsafe deadline verification
The `bbnav` crate SHALL expose `bbnav soak` running `CompanionTrunkCore` against `bbsim::VirtualReflexNode` over timestamped `SoakTransport` (`SoakRxChunk`) frames, tracking `ClockSync` and MCU health counters, requiring recent pre-blackout authority and a bracketed blackout `McuFailsafe` transition, and exiting non-zero on any deadline, observation-gap, `ClockSync`, or safety violation.

#### Scenario: CLI soak run verifies genuine transport RTT, pre-blackout authority, and fresh blackout failsafe transition
- **WHEN** `bbnav soak` runs a deterministic multi-thousand-tick soak with a companion blackout and recovery over a delayed `SoakTransport`
- **THEN** it locks `ClockSync` from true `rx_companion_us` `Pong` timestamps (rejecting over-threshold RTT) and confirms active companion authority (`CompanionAutonomous` or `CompanionTeleop`, zero prior failsafes) from telemetry within one 4-tick period (`<= 4 * u64::from(pre_blackout_max_loop_dt_us)`) of blackout start
- **AND** it observes a fresh `failsafe_count` increment into `McuFailsafe` bracketed within one 4-tick period (`<= 4 * u64::from(max_loop_dt_us)`) after a pre-transition companion-authority observation at heartbeat age in `(200_000, 200_000 + 4 * u64::from(max_loop_dt_us)]`
- **AND** it verifies post-blackout recovery, prints a structured summary, and exits `0` (or non-zero on any pre-blackout failsafe, observation gap, RTT rejection, or overdue transition)

#### Scenario: Telemetry observation gap before blackout or across transition precludes a pass
- **WHEN** a `SoakTransport` preserves `Ping`/`Pong` against `VirtualReflexNode` while omitting `McuTelemetry` before blackout (such as omitting `Command` on `[700, 1000)` and `Telemetry` on `[700, 1198)`) or across the transition so consecutive observations span more than one 4-tick period
- **THEN** `run_soak` leaves `observed_blackout_to_failsafe_us` as `None`, clears `pre_blackout_authority_confirmed` whenever pre-blackout telemetry is stale past `4 * u64::from(pre_blackout_max_loop_dt_us)`, and returns `SoakSummary::passed() == false`
