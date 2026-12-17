# fault-soak Specification

## Purpose
Defines the deterministic, seeded 1 kHz host fault-injection campaign (`bbsim`) and companion `bbnav soak` runner that exercise `bbwire`, `bbcrsf`, and `bbcore::CommandMux` together under compound link faults and verify bounded failsafe, deadman, override preemption, and finite-output invariants.
## Requirements
### Requirement: Seeded 1 kHz multi-fault reflex campaign
The `bbnav` crate SHALL provide a seeded `FaultCampaign` (`bbnav fault-soak`) whose well-formed companion traffic comes from `CompanionTrunkCore`, with faults injected as raw bytes, against a `bbsim::VirtualReflexNode` MCU, across `100,000+` ticks of injected UART wire pulls, `kill -9` companion blackouts, dead-producer command dropouts while `Ping`/`Hello` continue, echoed MCU-to-companion loopback frames, mismatched wire version/schema frames, truncated COBS frames, CRC-32C and CRC-8 corruption bursts, companion clock skews, non-finite setpoint injections, and rapid CRSF override toggles, recording actual transition elapsed ages without subtracting tick step deltas (`dt_us`).

#### Scenario: Companion blackout, wire pull, or echoed MCU loopback enters domain McuFailsafe on the first discrete tick past 200 ms
- **WHEN** companion `CompanionCommand` traffic halts (simulated `kill -9`, dead companion producer while `40 Hz` `Ping`s continue, UART wire pull, or serial loopback echoing the MCU's own `McuTelemetry` and `Pong` bytes back into MCU RX) while `VirtualReflexNode` is running in `CompanionAutonomous` or `CompanionTeleop` without CRSF override and stepping by `step_dt_us` (bounded by `max_loop_dt_us`)
- **THEN** neither echoed MCU frames nor bare `Ping`/`Hello` frames refresh `CommandMux` companion authority, `VirtualReflexNode` retains companion authority while genuine `CompanionCommand` liveness age is `<= 200_000 us` (matching `crsf-mux` inclusive freshness), transitions to `MuxCommand::McuFailsafe` with the domain's configured `FailsafeAction` (`ControlAuthority::McuFailsafe`) on the first discrete tick strictly past `200_000 us` with actual elapsed command-liveness age in `(200_000, 200_000 + step_dt_us]` (`<= 200_000 + u64::from(max_loop_dt_us)`), and increments `McuTelemetry.failsafe_count`

#### Scenario: Stale mesh teleop sticks zero on the first discrete tick past 300 ms while heartbeat stays alive
- **WHEN** an alive companion teleop relay continues delivering advancing `CompanionCommand(TeleopVelocity)` frames within `200_000 us` whose relative `source_age_us` grows with the age of an unrefreshed operator stick sample across discrete ticks stepping by `step_dt_us`
- **THEN** `VirtualReflexNode` preserves commanded velocity while stick-source command age is `<= 300_000 us` and clamps commanded velocity to exact `0.0` (`deadman_active == true`) on the first discrete tick strictly past `300_000 us` with actual stick-source command age in `(300_000, 300_000 + step_dt_us]` (`<= 300_000 + u64::from(max_loop_dt_us)`) while remaining in `ControlAuthority::CompanionTeleop`

#### Scenario: Hardware CRSF override preempts companion within 1 tick and 100k-tick campaign separates CRC noise from schema/direction mismatches
- **WHEN** a valid CRSF packet with `override_switch_active == true` arrives during companion control and a seeded `100,000+`-tick fault campaign injects compound framing, CRC, version/schema mismatch, echo, skew, and blackout faults
- **THEN** `DirectCrsfOverride` engages on the current 1 kHz tick (`<= 1_000 us`), corrupted frames increment `McuTelemetry.crc_error_count` while version/schema/direction rejections increment `McuTelemetry.schema_mismatch_count` / `wrong_direction_count` without panicking, and zero `NaN` or uncommanded disarmed outputs occur on any tick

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

