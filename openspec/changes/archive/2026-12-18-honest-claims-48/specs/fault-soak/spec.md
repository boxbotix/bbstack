## MODIFIED Requirements

### Requirement: Seeded 1 kHz multi-fault reflex campaign
`bbnav` SHALL provide a seeded host-simulated `FaultCampaign` (`bbnav fault-soak`) driving `CompanionTrunkCore` with raw-byte faults (blackouts, dead-producer + `Ping`/`Pong`, wire pulls, echoes, schema/CRC/COBS, skew, non-finite inputs, simulated CRSF overrides) against `VirtualReflexNode` across `100,000+` ticks (10x10 s), queuing FIFO replies, recording transition ages, suppressing unlocked commands, printing `IN-PROCESS SIMULATION / NO UART`, and failing closed with knob-free controls.

#### Scenario: Companion blackout, wire pull, or echoed MCU loopback enters domain McuFailsafe on the first discrete tick past 200 ms
- **WHEN** companion `CompanionCommand` traffic halts (`kill -9`, dead producer while `40 Hz` `Ping`s continue, wire pull, or echoed MCU `McuTelemetry`/`Pong` loopback) while `VirtualReflexNode` runs in `CompanionAutonomous` or `CompanionTeleop` without CRSF override stepping by `step_dt_us`
- **THEN** echoed frames and bare `Ping`/`Hello` never refresh companion authority, and `VirtualReflexNode` holds companion authority through `<= 200_000 us`
- **AND** `VirtualReflexNode` enters `MuxCommand::McuFailsafe` (`ControlAuthority::McuFailsafe`) on the first tick strictly past `200_000 us` with recorded transition age in `(200_000, 200_000 + step_dt_us]` (`<= 200_000 + u64::from(max_loop_dt_us)`) and increments `McuTelemetry.failsafe_count`

#### Scenario: Simulated command-only outage checks Ping/Pong continuity and fails closed when skipped
- **WHEN** `run_fault_campaign` suppresses only nominal `CompanionCommand` frames during its host-modelled dead-producer phase while `40 Hz` `Ping`/`Pong` and `1 Hz` `Hello` continue on schedule against `VirtualReflexNode`
- **THEN** each scheduled `Ping` is sent and advances matched `ClockSync` `valid_clock_samples` by one across RX (even on empty RX), zero commands are sent, `Hello` fires, companion authority holds through `<= 200_000 us`, zero-motion `McuFailsafe` starts within `(200_000, 200_000 + step_dt_us]` from the last valid producer stamp and holds thereafter
- **AND** `CampaignReport` increments `dead_producer_phases` only on clean phase completion, keeps failures sticky across cycles in `deadline_window_violations`, and returns `invariants_hold() == false` if `dead_producer_phases == 0` or any deadline, continuity, or failsafe check fails

#### Scenario: Distinct command-only outage in the seeded campaign proves Ping/Pong continuity and fails closed when skipped
- **WHEN** `openspec` validates this pending `MODIFIED` delta before Task 5 merges into `openspec/specs/fault-soak/spec.md`
- **THEN** Task 5 replaces this pre-merge title in `openspec/specs/fault-soak/spec.md` with `Simulated command-only outage checks Ping/Pong continuity and fails closed when skipped`

#### Scenario: Delayed MCU replies stay hidden until their modelled arrival tick in FIFO transport order
- **WHEN** `run_fault_campaign` schedules outbound MCU replies with nominal (`90 us`) or scheduling-spike (`7_500 us`) return delays against `CompanionTrunkCore`
- **THEN** each reply chunk stays queued with a monotonically non-decreasing `rx_companion_us` in FIFO serial order and is released to `CompanionTrunkCore::ingest_rx_bytes` only once `now_comp_us >= rx_companion_us`
- **AND** across a deterministic delay spike, neither the delayed reply nor any later reply queued behind it becomes visible to `CompanionTrunkCore` (`rx_frames_ok`, telemetry, or `Pong` / `ClockSync` counters) before the arrival tick, and all due replies become visible in FIFO order on the arrival tick without MCU uptime regression

#### Scenario: Stale mesh teleop sticks zero on the first discrete tick past 300 ms while heartbeat stays alive
- **WHEN** an alive companion teleop relay continues delivering advancing `CompanionCommand(TeleopVelocity)` frames within `200_000 us` whose relative `source_age_us` grows with the age of an unrefreshed operator stick sample across discrete ticks stepping by `step_dt_us`
- **THEN** `VirtualReflexNode` preserves commanded velocity while stick-source command age is `<= 300_000 us` and clamps commanded velocity to exact `0.0` (`deadman_active == true`) on the first discrete tick strictly past `300_000 us` with recorded transition age in `(300_000, 300_000 + step_dt_us]` (`<= 300_000 + u64::from(max_loop_dt_us)`) while remaining in `ControlAuthority::CompanionTeleop`

#### Scenario: Simulated CRSF override preempts companion within 1 modelled tick and the host campaign separates CRC noise from schema/direction mismatches
- **WHEN** a valid simulated CRSF packet with `override_switch_active == true` arrives during companion control and a seeded `100,000+`-tick host simulation (ten repeats of a 10 s fault schedule) injects raw-byte COBS truncation/overflow, CRC, version/schema mismatch, echo, clock skew, non-finite (`NaN`/`±Inf`) companion input setpoints, and blackout faults
- **THEN** Simulated CRSF override preempts companion control (`DirectCrsfOverride`) on the current modelled 1 kHz tick (`<= 1_000 us`), corrupted COBS/CRC frames increment `McuTelemetry.crc_error_count` while version/schema/direction rejections increment `McuTelemetry.schema_mismatch_count` / `wrong_direction_count` without panicking, non-finite input setpoints are rejected safely, and zero `NaN` or uncommanded disarmed outputs occur on any tick

#### Scenario: Hardware CRSF override preempts companion within 1 tick and 100k-tick campaign separates CRC noise from schema/direction mismatches
- **WHEN** `openspec` validates this pending `MODIFIED` delta before Task 5 merges into `openspec/specs/fault-soak/spec.md`
- **THEN** Task 5 replaces this pre-merge title in `openspec/specs/fault-soak/spec.md` with `Simulated CRSF override preempts companion within 1 modelled tick and the host campaign separates CRC noise from schema/direction mismatches`

#### Scenario: Knob-free negative controls demonstrate the multi-fault campaign rejects defective MCU responses
- **WHEN** an otherwise passing seeded campaign encounters an injected overdue blackout or dead-producer failsafe (`> 200_000 + dt_us`), a dead-producer authority escape or dropped `Pong` reply, a missed stale-teleop deadman (`> 300_000 + dt_us`), a delayed 1-tick CRSF override, or a non-finite/disarmed-motion envelope with no production fault knob
- **THEN** the unaltered run at the same seed and duration passes while each injected fault increments its specific violation counter and causes `CampaignReport::invariants_hold()` to return `false`
- **AND** a truncated run ending before the first dead-producer phase completes reports `dead_producer_phases == 0` and fails `invariants_hold()`, and independently setting only `dead_producer_phases = 0` on a passing full `CampaignReport` causes `invariants_hold()` to return `false`

#### Scenario: Unlocked scheduled command opportunity emits no command before lock and CLI stdout labels host simulation
- **WHEN** `run_fault_campaign` hits scheduled nominal command opportunities while `ClockSync` is unlocked (including after `HelloAck`) and then reaches lock under nominal traffic, and the `bbnav fault-soak` CLI executes
- **THEN** both `CompanionTrunkCore` (`tx_commands_sent == 0`) and `VirtualReflexNode::last_command()` (`None`) confirm zero commands reached the simulated MCU while unlocked, a nominal command stamped with receive time `now_mcu_us` reaches `VirtualReflexNode` after lock, and actual `bbnav fault-soak` stdout includes `IN-PROCESS SIMULATION / NO UART` alongside `ok=true` and no serial device path

### Requirement: Companion soak runner and failsafe deadline verification
`bbnav` SHALL expose `bbnav soak` running in-process simulated `CompanionTrunkCore` against `VirtualReflexNode` over `SoakTransport` (`SoakRxChunk`) with transport-scheduled arrivals and no test knob on `SimulatedLink`, tracking `ClockSync` RTT/offset and MCU health counters, requiring recent pre-blackout authority and a bracketed fresh blackout failsafe increment, printing `IN-PROCESS SIMULATION / NO UART` on stdout, and exiting non-zero on deadline, observation, lock, or safety failure.

#### Scenario: CLI soak checks simulated RTT, pre-blackout authority and a fresh blackout failsafe transition
- **WHEN** `bbnav soak` executes a deterministic multi-thousand-tick host simulation including an injected companion blackout and recovery over `SoakTransport` delivering `SoakRxChunk` frames scheduled by link one-way delay
- **THEN** `bbnav soak` locks `ClockSync` using true `rx_companion_us` `Pong` timestamps (rejecting over-threshold RTT) and confirms companion authority (`CompanionAutonomous` or `CompanionTeleop`) with zero prior failsafes from the latest telemetry at or before blackout start, no more than four times `pre_blackout_max_loop_dt_us` before that start
- **AND** it requires the first blackout `McuFailsafe` report to show a fresh `failsafe_count` increment whose immediately preceding telemetry shows companion authority with zero failsafes and has an MCU timestamp strictly earlier by at most `4 * u64::from(max_loop_dt_us)`
- **AND** the first blackout `McuFailsafe` report has heartbeat age in `(200_000, 200_000 + 4 * u64::from(max_loop_dt_us)]` measured from the last pre-blackout command's producer timestamp; if either observation check fails, `observed_blackout_to_failsafe_us` stays unset and the run fails
- **AND** it checks post-blackout recovery, prints a structured summary to actual stdout containing `IN-PROCESS SIMULATION / NO UART` alongside `passed=true` and no serial device path, and exits `0` (or non-zero if a pre-blackout failsafe, observation check failure, RTT rejection, overdue transition, or output safety violation occurs)

#### Scenario: CLI soak run verifies genuine transport RTT, pre-blackout authority, and fresh blackout failsafe transition
- **WHEN** `openspec` validates this pending `MODIFIED` delta before Task 5 merges into `openspec/specs/fault-soak/spec.md`
- **THEN** Task 5 replaces this pre-merge title in `openspec/specs/fault-soak/spec.md` with `CLI soak checks simulated RTT, pre-blackout authority and a fresh blackout failsafe transition`

#### Scenario: Telemetry observation gap before blackout or across transition precludes a pass
- **WHEN** a `SoakTransport` preserves `Ping`/`Pong` against `VirtualReflexNode` while omitting `McuTelemetry` so the latest pre-blackout telemetry is older than `4 * u64::from(pre_blackout_max_loop_dt_us)` (such as omitting `Command` on `[700, 1000)` and `Telemetry` on `[700, 1198)`) or the telemetry immediately preceding the first blackout `McuFailsafe` report is missing or earlier by more than `4 * u64::from(max_loop_dt_us)`
- **THEN** `run_soak` leaves `observed_blackout_to_failsafe_us` unset (`None`), clears `pre_blackout_authority_confirmed` whenever the pre-blackout observation check fails, and returns `SoakSummary::passed() == false`
