## MODIFIED Requirements

### Requirement: Seeded 1 kHz multi-fault reflex campaign
The `bbsim` crate SHALL provide a deterministic 1 kHz `VirtualReflexNode` and seeded `FaultCampaign` exercising directional `bbwire` decoding, `bbcrsf::CrsfParser`, and `bbcore::CommandMux` across `100,000+` ticks of injected UART wire pulls, `kill -9` companion blackouts, echoed MCU-to-companion loopback frames, mismatched wire version/schema frames, truncated COBS frames, CRC-32C and CRC-8 corruption bursts, companion clock skews, non-finite setpoint injections, and rapid CRSF override toggles, recording actual transition elapsed ages without subtracting tick step deltas (`dt_us`).

#### Scenario: Companion blackout, wire pull, or echoed MCU loopback enters domain McuFailsafe on the first discrete tick past 200 ms
- **WHEN** companion wire traffic halts (simulated `kill -9`, UART wire pull, or serial loopback echoing the MCU's own `McuTelemetry` and `Pong` bytes back into MCU RX) while `VirtualReflexNode` is running in `CompanionAutonomous` or `CompanionTeleop` without CRSF override and stepping by `step_dt_us` (bounded by `max_loop_dt_us`)
- **THEN** echoed MCU frames never refresh the companion heartbeat, `VirtualReflexNode` retains companion authority while genuine companion heartbeat age is `<= 200_000 us` (matching `crsf-mux` inclusive freshness), transitions to `MuxCommand::McuFailsafe` with the domain's configured `FailsafeAction` (`ControlAuthority::McuFailsafe`) on the first discrete tick strictly past `200_000 us` with actual elapsed heartbeat age in `(200_000, 200_000 + step_dt_us]` (`<= 200_000 + u64::from(max_loop_dt_us)`), and increments `McuTelemetry.failsafe_count`

#### Scenario: Stale mesh teleop sticks zero on the first discrete tick past 300 ms while heartbeat stays alive
- **WHEN** companion `Ping` / `Hello` heartbeats continue within `200_000 us` while `TeleopVelocity` command timestamps stop advancing across discrete ticks stepping by `step_dt_us`
- **THEN** `VirtualReflexNode` preserves commanded velocity while command age is `<= 300_000 us` and clamps commanded velocity to exact `0.0` (`deadman_active == true`) on the first discrete tick strictly past `300_000 us` with actual command age in `(300_000, 300_000 + step_dt_us]` (`<= 300_000 + u64::from(max_loop_dt_us)`) while remaining in `ControlAuthority::CompanionTeleop`

#### Scenario: Hardware CRSF override preempts companion within 1 tick and 100k-tick campaign separates CRC noise from schema/direction mismatches
- **WHEN** a valid CRSF packet with `override_switch_active == true` arrives during companion control and a seeded `100,000+`-tick fault campaign injects compound framing, CRC, version/schema mismatch, echo, skew, and blackout faults
- **THEN** `DirectCrsfOverride` engages on the current 1 kHz tick (`<= 1_000 us`), corrupted frames increment `McuTelemetry.crc_error_count` while version/schema/direction rejections increment `McuTelemetry.schema_mismatch_count` without panicking, and zero `NaN` or uncommanded disarmed outputs occur on any tick
