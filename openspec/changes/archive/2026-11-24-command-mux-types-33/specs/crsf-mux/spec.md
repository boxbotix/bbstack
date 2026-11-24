## MODIFIED Requirements

### Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
The `bbcore` `CommandMux` SHALL convert inbound `bbwire::CompanionCommand` frames at its ingestion boundary into `bbcore`-owned internal command types (storing zero `bbwire` mode or command enums in `CommandMux` state), arbitrate control authority deterministically at 1 kHz in strict priority order (`DirectCrsfOverride` > `CompanionTeleop` > `CompanionAutonomous` > `McuFailsafe`) onto a compile-checked authority-indexed sum type (`MuxCommand` with a dedicated `FailsafeAction` enum for `McuFailsafe` so new `P4` failsafe actions require zero `bbwire` edits and invalid `(authority, action)` pairs are unrepresentable), share one authoritative manual RC stick-to-propulsion mapping per `VehicleDomain` with `bbcore::mixer` to enforce a domain-aware pre-arm disarmed + neutral-propulsion (`<= 0.05`: `throttle_norm in 0.0..=0.05` on `Quadcopter`, `|pitch_norm| <= 0.05` on `Rover`, and `|pitch_norm| + |roll_norm| + |yaw_norm| <= 0.05` on `SurfaceBoat`) safety latch before arming, clear both the arm and pre-arm latches whenever the configured domain changes or an effective companion disarm (`AutonomousAction::Disarm`) takes effect, enforce a `150_000 us` CRSF freshness timeout, enforce a `200_000 us` companion heartbeat failsafe timeout, and clamp `CompanionTeleop` velocity commands older than `300_000 us` to zero velocity while the companion heartbeat remains fresh.

#### Scenario: Hardware CRSF override preempts companion and expires after 150 ms
- **WHEN** a CRSF frame with `link_quality > 0` and `override_switch_active == true` is `<= 150_000 us` old alongside a fresh companion command, and subsequently ages to `150_001 us`
- **THEN** `CommandMux` emits `MuxCommand::DirectCrsfOverride` (`ControlAuthority::DirectCrsfOverride`) at `150_000 us` and drops out of `DirectCrsfOverride` at `150_001 us`

#### Scenario: Companion heartbeat 200 ms failsafe and 300 ms teleop zero-velocity deadman
- **WHEN** companion heartbeat age is `<= 200_000 us` while a `TeleopVelocity` command ages from `300_000 us` to `300_001 us`, and subsequently the companion heartbeat ages to `200_001 us`
- **THEN** `CommandMux` passes the commanded velocity at `300_000 us`, clamps `MuxCommand::CompanionTeleop` to zero velocity (`deadman_active == true`) at `300_001 us`, and transitions to `MuxCommand::McuFailsafe(FailsafeAction::HoldPosition)` once companion heartbeat age reaches `200_001 us`

#### Scenario: Pre-arm latch blocks hot-switch, non-neutral propulsion, or post-companion-disarm re-arming
- **WHEN** `CommandMux` boots, reconnects, switches `VehicleDomain`, or exits an effective companion disarm (`AutonomousAction::Disarm`, including via companion heartbeat expiry) with `arm_switch_active == true` or non-neutral domain propulsion (`throttle_norm < 0.0` or `> 0.05` on `Quadcopter`, `|pitch_norm| > 0.05` on `Rover`, or `|pitch_norm| + |roll_norm| + |yaw_norm| > 0.05` on `SurfaceBoat`)
- **THEN** `armed` remains `false` until at least one fresh CRSF update is observed with `arm_switch_active == false` and neutral domain propulsion followed by `arm_switch_active == true` at neutral domain propulsion

### Requirement: Non-finite setpoint rejection and disarmed zero-output safety invariant
`CommandMux` SHALL serve as the sole public authority-arbitration entry point in `bbcore` (with no divergent stateless `arbitrate_authority` export) and SHALL reject any `CrsfInput` or `CompanionCommand` carrying non-finite (`NaN` or `±Inf`) floating-point setpoints, treating non-finite `CrsfInput` axes as an invalid RC frame (disarming and clearing the pre-arm latch) and routing non-finite `CompanionMode` velocity/yaw-rate commands to `MuxCommand::McuFailsafe(FailsafeAction::HoldPosition)`, and `MuxOutput::safe_envelope` SHALL project onto a sanitized `SafeEnvelope` whose outputs are strictly finite and exhibit zero motion whenever disarmed (`!armed` or `AutonomousAction::Disarm`).

#### Scenario: Non-finite companion velocity command trips immediate McuFailsafe
- **WHEN** `CommandMux` receives a fresh `CompanionCommand` whose `TeleopVelocity` or `AutonomousVelocity` carries `NaN`, `+Inf`, or `-Inf` on any axis while no CRSF override is active
- **THEN** `CommandMux::step` rejects the command into `MuxCommand::McuFailsafe(FailsafeAction::HoldPosition)` (`ControlAuthority::McuFailsafe`), increments `to_mcu_failsafe`, and emits zero non-finite values in its `SafeEnvelope`

#### Scenario: Disarmed state and authority transitions emit strictly finite zeroed outputs
- **WHEN** `CommandMux` steps across any authority transition (`DirectCrsfOverride`, `CompanionTeleop`, `CompanionAutonomous`, `McuFailsafe`) while `armed == false` or under `AutonomousAction::Disarm`
- **THEN** the emitted `SafeEnvelope` is strictly finite and disarmed (`!is_armed()` and `is_zero_motion()`) with no uncommanded stick or velocity pulse
