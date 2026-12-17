# fault-soak Specification

## Purpose
Defines the deterministic, seeded 1 kHz host fault-injection campaign (`bbsim`) and companion `bbnav soak` runner that exercise `bbwire`, `bbcrsf`, and `bbcore::CommandMux` together under compound link faults and verify bounded failsafe, deadman, override preemption, and finite-output invariants.
## Requirements
### Requirement: Seeded 1 kHz multi-fault reflex campaign
`bbnav` SHALL provide a seeded `FaultCampaign` (`bbnav fault-soak`) driving `CompanionTrunkCore` with raw-byte fault injection against `bbsim::VirtualReflexNode` across `100,000+` ticks of blackouts, dead-producer command dropouts, wire pulls, loopback echoes, schema/CRC/COBS faults, clock skews, non-finite setpoints, and CRSF overrides, recording raw transition elapsed ages and backed by knob-free test negative controls.

#### Scenario: Companion blackout, wire pull, or echoed MCU loopback enters domain McuFailsafe on the first discrete tick past 200 ms
- **WHEN** companion `CompanionCommand` traffic halts (`kill -9`, dead producer while `40 Hz` `Ping`s continue, wire pull, or echoed MCU `McuTelemetry`/`Pong` loopback) while `VirtualReflexNode` runs in `CompanionAutonomous` or `CompanionTeleop` without CRSF override stepping by `step_dt_us`
- **THEN** echoed frames and bare `Ping`/`Hello` never refresh companion authority, and `VirtualReflexNode` holds companion authority through `<= 200_000 us`
- **AND** `VirtualReflexNode` enters `MuxCommand::McuFailsafe` (`ControlAuthority::McuFailsafe`) on the first tick strictly past `200_000 us` with elapsed age in `(200_000, 200_000 + step_dt_us]` (`<= 200_000 + u64::from(max_loop_dt_us)`) and increments `McuTelemetry.failsafe_count`

#### Scenario: Stale mesh teleop sticks zero on the first discrete tick past 300 ms while heartbeat stays alive
- **WHEN** an alive companion teleop relay continues delivering advancing `CompanionCommand(TeleopVelocity)` frames within `200_000 us` whose relative `source_age_us` grows with the age of an unrefreshed operator stick sample across discrete ticks stepping by `step_dt_us`
- **THEN** `VirtualReflexNode` preserves commanded velocity while stick-source command age is `<= 300_000 us` and clamps commanded velocity to exact `0.0` (`deadman_active == true`) on the first discrete tick strictly past `300_000 us` with actual stick-source command age in `(300_000, 300_000 + step_dt_us]` (`<= 300_000 + u64::from(max_loop_dt_us)`) while remaining in `ControlAuthority::CompanionTeleop`

#### Scenario: Hardware CRSF override preempts companion within 1 tick and 100k-tick campaign separates CRC noise from schema/direction mismatches
- **WHEN** a valid CRSF packet with `override_switch_active == true` arrives during companion control and a seeded `100,000+`-tick fault campaign injects compound framing, CRC, version/schema mismatch, echo, skew, and blackout faults
- **THEN** `DirectCrsfOverride` engages on the current 1 kHz tick (`<= 1_000 us`), corrupted frames increment `McuTelemetry.crc_error_count` while version/schema/direction rejections increment `McuTelemetry.schema_mismatch_count` / `wrong_direction_count` without panicking, and zero `NaN` or uncommanded disarmed outputs occur on any tick

#### Scenario: Knob-free negative controls demonstrate the multi-fault campaign rejects defective MCU responses
- **WHEN** an otherwise passing seeded campaign encounters an injected overdue blackout failsafe (`> 200_000 + dt_us`), a missed stale-teleop deadman (`> 300_000 + dt_us`), a delayed 1-tick CRSF override preemption, or a non-finite/disarmed-motion envelope with no production-code fault knob
- **THEN** each fault increments its specific violation counter and causes `CampaignReport::invariants_hold()` to return `false` while the unaltered run at the same seed and duration passes

### Requirement: Companion soak runner and failsafe deadline verification
`bbnav` SHALL expose `bbnav soak` running `CompanionTrunkCore` against `bbsim::VirtualReflexNode` over `SoakTransport` (`SoakRxChunk`) with genuine transport-scheduled arrivals and no production-code test knob on `SimulatedLink`, tracking `ClockSync` RTT/offset and MCU health counters, requiring recent pre-blackout authority and a bracketed fresh blackout failsafe increment, and exiting non-zero on deadline, observation, lock, or safety failure.

#### Scenario: CLI soak run verifies genuine transport RTT, pre-blackout authority, and fresh blackout failsafe transition
- **WHEN** `bbnav soak` executes a deterministic multi-thousand-tick soak including an injected companion blackout and recovery over `SoakTransport` delivering `SoakRxChunk` frames scheduled by link one-way delay
- **THEN** `bbnav soak` locks `ClockSync` using true `rx_companion_us` `Pong` timestamps (rejecting over-threshold RTT) and confirms companion authority (`CompanionAutonomous` or `CompanionTeleop`) with zero prior failsafes from the latest telemetry at or before blackout start, no more than four times `pre_blackout_max_loop_dt_us` before that start
- **AND** it requires the first blackout `McuFailsafe` report to show a fresh `failsafe_count` increment whose immediately preceding telemetry shows companion authority with zero failsafes and has an MCU timestamp strictly earlier by at most `4 * u64::from(max_loop_dt_us)`
- **AND** the first blackout `McuFailsafe` report has heartbeat age in `(200_000, 200_000 + 4 * u64::from(max_loop_dt_us)]` measured from the last pre-blackout command's producer timestamp; if either observation check fails, `observed_blackout_to_failsafe_us` stays unset and the run fails
- **AND** it checks post-blackout recovery, prints a structured summary, and exits `0` (or non-zero if a pre-blackout failsafe, observation check failure, RTT rejection, overdue transition, or output safety violation occurs)

#### Scenario: Telemetry observation gap before blackout or across transition precludes a pass
- **WHEN** a `SoakTransport` preserves `Ping`/`Pong` against `VirtualReflexNode` while omitting `McuTelemetry` so the latest pre-blackout telemetry is older than `4 * u64::from(pre_blackout_max_loop_dt_us)` (such as omitting `Command` on `[700, 1000)` and `Telemetry` on `[700, 1198)`) or the telemetry immediately preceding the first blackout `McuFailsafe` report is missing or earlier by more than `4 * u64::from(max_loop_dt_us)`
- **THEN** `run_soak` leaves `observed_blackout_to_failsafe_us` unset (`None`), clears `pre_blackout_authority_confirmed` whenever the pre-blackout observation check fails, and returns `SoakSummary::passed() == false`
