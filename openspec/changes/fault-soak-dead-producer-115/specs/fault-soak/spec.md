## MODIFIED Requirements

### Requirement: Seeded 1 kHz multi-fault reflex campaign
`bbnav` SHALL provide a seeded `FaultCampaign` (`bbnav fault-soak`) driving `CompanionTrunkCore` with raw-byte fault injection against `bbsim::VirtualReflexNode` across `100,000+` ticks of blackouts, counted dead-producer outages with live `Ping`/`Pong`, wire pulls, loopback echoes, schema/CRC/COBS faults, clock skews, non-finite setpoints, and CRSF overrides, recording raw transition ages, failing closed if dead-producer never ran, and backed by knob-free negative controls.

#### Scenario: Companion blackout, wire pull, or echoed MCU loopback enters domain McuFailsafe on the first discrete tick past 200 ms
- **WHEN** companion `CompanionCommand` traffic halts (`kill -9`, dead producer while `40 Hz` `Ping`s continue, wire pull, or echoed MCU `McuTelemetry`/`Pong` loopback) while `VirtualReflexNode` runs in `CompanionAutonomous` or `CompanionTeleop` without CRSF override stepping by `step_dt_us`
- **THEN** echoed frames and bare `Ping`/`Hello` never refresh companion authority, and `VirtualReflexNode` holds companion authority through `<= 200_000 us`
- **AND** `VirtualReflexNode` enters `MuxCommand::McuFailsafe` (`ControlAuthority::McuFailsafe`) on the first tick strictly past `200_000 us` with elapsed age in `(200_000, 200_000 + step_dt_us]` (`<= 200_000 + u64::from(max_loop_dt_us)`) and increments `McuTelemetry.failsafe_count`

#### Scenario: Distinct command-only outage in the seeded campaign proves Ping/Pong continuity and fails closed when skipped
- **WHEN** `run_fault_campaign` executes its distinct dead-producer command-only outage phase, emitting zero `CompanionCommand` frames while `40 Hz` `Ping`/`Pong` and `1 Hz` `Hello` traffic continue against `VirtualReflexNode`
- **THEN** `CampaignReport` increments `dead_producer_phases` only when the phase completes with a valid failsafe transition, zero commands sent, `Hello` activity, and matched `ClockSync`-valid `Ping`/`Pong` exchanges before and after failsafe (`dead_producer_pongs_observed`, `dead_producer_ping_pong_violations == 0`)
- **AND** `min_dead_producer_to_failsafe_us` and `max_dead_producer_to_failsafe_us` record raw transition ages in `(200_000, 200_000 + step_dt_us]` (`<= 200_000 + u64::from(max_loop_dt_us)`), and `CampaignReport::invariants_hold()` returns `false` if `dead_producer_phases == 0`, if `Ping`/`Pong` continuity breaks, or if failsafe is early, late, or escapes zero-motion `McuFailsafe`

#### Scenario: Stale mesh teleop sticks zero on the first discrete tick past 300 ms while heartbeat stays alive
- **WHEN** an alive companion teleop relay continues delivering advancing `CompanionCommand(TeleopVelocity)` frames within `200_000 us` whose relative `source_age_us` grows with the age of an unrefreshed operator stick sample across discrete ticks stepping by `step_dt_us`
- **THEN** `VirtualReflexNode` preserves commanded velocity while stick-source command age is `<= 300_000 us` and clamps commanded velocity to exact `0.0` (`deadman_active == true`) on the first discrete tick strictly past `300_000 us` with actual stick-source command age in `(300_000, 300_000 + step_dt_us]` (`<= 300_000 + u64::from(max_loop_dt_us)`) while remaining in `ControlAuthority::CompanionTeleop`

#### Scenario: Hardware CRSF override preempts companion within 1 tick and 100k-tick campaign separates CRC noise from schema/direction mismatches
- **WHEN** a valid CRSF packet with `override_switch_active == true` arrives during companion control and a seeded `100,000+`-tick fault campaign injects compound framing, CRC, version/schema mismatch, echo, skew, and blackout faults
- **THEN** `DirectCrsfOverride` engages on the current 1 kHz tick (`<= 1_000 us`), corrupted frames increment `McuTelemetry.crc_error_count` while version/schema/direction rejections increment `McuTelemetry.schema_mismatch_count` / `wrong_direction_count` without panicking, and zero `NaN` or uncommanded disarmed outputs occur on any tick

#### Scenario: Knob-free negative controls demonstrate the multi-fault campaign rejects defective MCU responses
- **WHEN** an otherwise passing seeded campaign encounters an injected overdue blackout or dead-producer failsafe (`> 200_000 + dt_us`), a dead-producer authority escape or dropped `Pong`, a missed stale-teleop deadman (`> 300_000 + dt_us`), a delayed 1-tick CRSF override, a non-finite/disarmed-motion envelope, or a truncated run skipping dead-producer with no production fault knob
- **THEN** each fault increments its specific violation counter (or leaves `dead_producer_phases == 0`) and causes `CampaignReport::invariants_hold()` to return `false` while the unaltered run at the same seed and duration passes
