# fault-soak Specification

## Purpose
Defines the deterministic, seeded 1 kHz host fault-injection campaign (`bbsim`) and companion `bbnav soak` runner that exercise `bbwire`, `bbcrsf`, and `bbcore::CommandMux` together under compound link faults and verify bounded failsafe, deadman, override preemption, and finite-output invariants.
## Requirements
### Requirement: Seeded 1 kHz multi-fault reflex campaign
The `bbsim` crate SHALL provide a deterministic 1 kHz `VirtualReflexNode` and seeded `FaultCampaign` exercising `bbwire::FrameDecoder`, `bbcrsf::CrsfParser`, and `bbcore::CommandMux` across `100,000+` ticks of injected UART wire pulls, `kill -9` companion blackouts, truncated COBS frames, CRC-32C and CRC-8 corruption bursts, companion clock skews, non-finite setpoint injections, and rapid CRSF override toggles.

#### Scenario: Companion blackout and wire pull enter McuFailsafe within 200 ms
- **WHEN** companion wire traffic halts (simulated `kill -9` or UART wire pull) while `VirtualReflexNode` is running in `CompanionAutonomous` or `CompanionTeleop` without CRSF override
- **THEN** `VirtualReflexNode` transitions to `ControlAuthority::McuFailsafe` (`CompanionMode::HoldPosition`) in `<= 200_000 us` (`200` ticks at 1 kHz) and increments `McuTelemetry.failsafe_count`

#### Scenario: Stale mesh teleop sticks zero within 300 ms while heartbeat stays alive
- **WHEN** companion `Ping` / `LinkStatus` heartbeats continue within `200_000 us` while `TeleopVelocity` command timestamps stop advancing
- **THEN** `VirtualReflexNode` clamps commanded velocity to exact `0.0` within `<= 300_000 us` while remaining in `ControlAuthority::CompanionTeleop`

#### Scenario: Hardware CRSF override preempts companion within 1 tick and 100k-tick campaign emits zero NaN or uncommanded pulses
- **WHEN** a valid CRSF packet with `override_switch_active == true` arrives during companion control and a seeded `100,000+`-tick fault campaign injects compound framing, CRC, skew, and blackout faults
- **THEN** `DirectCrsfOverride` engages on the current 1 kHz tick (`<= 1_000 us`), corrupted frames increment `McuTelemetry.crc_error_count` without panicking, and zero `NaN` or uncommanded disarmed outputs occur on any tick

### Requirement: Companion soak runner and failsafe deadline verification
The `bbnav` crate SHALL expose a `soak` CLI subcommand (`bbnav soak`) and byte-stream `SoakTransport` driver that exchange `Ping`/`Pong` and `CompanionCommand`/`McuTelemetry` frames, track `ClockSync` RTT/offset and MCU health counters (`failsafe_count`, `crc_error_count`, `max_loop_dt_us`), and exit non-zero if any failsafe deadline (`> 200_000 us`) or output safety invariant is violated.

#### Scenario: CLI soak run passes nominal + injected blackout verification and reports health metrics
- **WHEN** `bbnav soak` executes a deterministic multi-thousand-tick soak including an injected companion blackout and recovery against the simulated link endpoint
- **THEN** `bbnav soak` verifies `ClockSync` lock, observes `McuFailsafe` engagement within `<= 200_000 us` of the blackout, prints a structured summary of ticks, RTT, `failsafe_count`, `crc_error_count`, and `max_loop_dt_us`, and exits with status `0`
