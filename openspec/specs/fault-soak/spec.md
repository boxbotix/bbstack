# fault-soak Specification

## Purpose
Defines the deterministic, seeded 1 kHz host fault-injection campaign (`bbsim`) and companion `bbnav soak` runner that exercise `bbwire`, `bbcrsf`, and `bbcore::CommandMux` together under compound link faults and verify bounded failsafe, deadman, override preemption, and finite-output invariants.
## Requirements
### Requirement: Seeded 1 kHz multi-fault reflex campaign
The `bbsim` crate SHALL provide a deterministic 1 kHz `VirtualReflexNode` and seeded `FaultCampaign` exercising directional `bbwire` decoding (`CompanionFrameDecoder`), `bbcrsf::CrsfParser`, and `bbcore::CommandMux` across `100,000+` ticks of injected UART wire pulls, `kill -9` companion blackouts, dead-producer command dropouts while `Ping`/`Hello` continue, echoed MCU-to-companion loopback frames, mismatched wire version/schema frames, truncated COBS frames, CRC-32C and CRC-8 corruption bursts, companion clock skews, non-finite setpoint injections, and rapid CRSF override toggles, recording actual transition elapsed ages without subtracting tick step deltas (`dt_us`).

#### Scenario: Companion blackout, wire pull, or echoed MCU loopback enters domain McuFailsafe on the first discrete tick past 200 ms
- **WHEN** companion `CompanionCommand` traffic halts (simulated `kill -9`, dead companion producer while `40 Hz` `Ping`s continue, UART wire pull, or serial loopback echoing the MCU's own `McuTelemetry` and `Pong` bytes back into MCU RX) while `VirtualReflexNode` is running in `CompanionAutonomous` or `CompanionTeleop` without CRSF override and stepping by `step_dt_us` (bounded by `max_loop_dt_us`)
- **THEN** neither echoed MCU frames nor bare `Ping`/`Hello` frames refresh `CommandMux` companion authority, `VirtualReflexNode` retains companion authority while genuine `CompanionCommand` liveness age is `<= 200_000 us` (matching `crsf-mux` inclusive freshness), transitions to `MuxCommand::McuFailsafe` with the domain's configured `FailsafeAction` (`ControlAuthority::McuFailsafe`) on the first discrete tick strictly past `200_000 us` with actual elapsed command-liveness age in `(200_000, 200_000 + step_dt_us]` (`<= 200_000 + u64::from(max_loop_dt_us)`), and increments `McuTelemetry.failsafe_count`

#### Scenario: Stale mesh teleop sticks zero on the first discrete tick past 300 ms while heartbeat stays alive
- **WHEN** an alive companion teleop relay continues delivering advancing `CompanionCommand(TeleopVelocity)` frames within `200_000 us` whose stick-source `estimated_mcu_us` stops advancing across discrete ticks stepping by `step_dt_us`
- **THEN** `VirtualReflexNode` preserves commanded velocity while stick-source command age is `<= 300_000 us` and clamps commanded velocity to exact `0.0` (`deadman_active == true`) on the first discrete tick strictly past `300_000 us` with actual stick-source command age in `(300_000, 300_000 + step_dt_us]` (`<= 300_000 + u64::from(max_loop_dt_us)`) while remaining in `ControlAuthority::CompanionTeleop`

#### Scenario: Hardware CRSF override preempts companion within 1 tick and 100k-tick campaign separates CRC noise from schema/direction mismatches
- **WHEN** a valid CRSF packet with `override_switch_active == true` arrives during companion control and a seeded `100,000+`-tick fault campaign injects compound framing, CRC, version/schema mismatch, echo, skew, and blackout faults
- **THEN** `DirectCrsfOverride` engages on the current 1 kHz tick (`<= 1_000 us`), corrupted frames increment `McuTelemetry.crc_error_count` while version/schema/direction rejections increment `McuTelemetry.schema_mismatch_count` / `wrong_direction_count` without panicking, and zero `NaN` or uncommanded disarmed outputs occur on any tick

### Requirement: Companion soak runner and failsafe deadline verification
The `bbnav` crate SHALL expose a `soak` CLI subcommand (`bbnav soak`) and timestamped byte-stream `SoakTransport` (`SoakRxChunk`) driver that exchange `Ping`/`Pong` and `CompanionCommand`/`McuTelemetry` frames with genuine transport-scheduled arrival timestamps, track `ClockSync` RTT/offset and MCU health counters (`failsafe_count`, `crc_error_count`, `max_loop_dt_us`), require confirmed pre-blackout companion authority and a fresh `failsafe_count` increment during blackout, and exit non-zero if any failsafe deadline, pre-blackout authority precondition, `ClockSync` lock, or output safety invariant is violated.

#### Scenario: CLI soak run verifies genuine transport RTT, pre-blackout authority, and fresh blackout failsafe transition
- **WHEN** `bbnav soak` executes a deterministic multi-thousand-tick soak including an injected companion blackout and recovery over `SoakTransport` delivering `SoakRxChunk` frames scheduled by link one-way delay
- **THEN** `bbnav soak` locks `ClockSync` using true `rx_companion_us` `Pong` timestamps (rejecting over-threshold RTT), confirms active companion authority (`CompanionAutonomous` or `CompanionTeleop` with zero unexpected pre-blackout failsafes) immediately prior to blackout, observes a fresh `failsafe_count` increment into `McuFailsafe` within `(200_000, 200_000 + u64::from(max_loop_dt_us)]` MCU heartbeat age during blackout, verifies post-blackout recovery, prints a structured summary, and exits `0` (or non-zero if pre-blackout failsafe, RTT rejection, or overdue transition occurs)

