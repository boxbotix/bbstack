## MODIFIED Requirements

### Requirement: Seeded 1 kHz multi-fault reflex campaign
The `bbsim` crate SHALL provide a deterministic 1 kHz `VirtualReflexNode` and seeded `FaultCampaign` exercising `bbwire::FrameDecoder`, `bbcrsf::CrsfParser`, and `bbcore::CommandMux` across `100,000+` ticks of injected UART wire pulls, `kill -9` companion blackouts, truncated COBS frames, CRC-32C and CRC-8 corruption bursts, companion clock skews, non-finite setpoint injections, and rapid CRSF override toggles, recording actual transition elapsed ages without subtracting tick step deltas (`dt_us`).

#### Scenario: Companion blackout and wire pull enter domain McuFailsafe on the first discrete tick past 200 ms
- **WHEN** companion wire traffic halts (simulated `kill -9` or UART wire pull) while `VirtualReflexNode` is running in `CompanionAutonomous` or `CompanionTeleop` without CRSF override and stepping by `step_dt_us` (bounded by `max_loop_dt_us`)
- **THEN** `VirtualReflexNode` retains companion authority while heartbeat age is `<= 200_000 us`, transitions to `MuxCommand::McuFailsafe` with the domain's configured `FailsafeAction` (`ControlAuthority::McuFailsafe`) on the first discrete tick strictly past `200_000 us` with actual elapsed heartbeat age in `(200_000, 200_000 + step_dt_us]` (`<= 200_000 + u64::from(max_loop_dt_us)`), and increments `McuTelemetry.failsafe_count`
