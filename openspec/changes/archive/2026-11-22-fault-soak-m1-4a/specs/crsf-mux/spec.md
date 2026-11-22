## ADDED Requirements

### Requirement: Non-finite setpoint rejection and disarmed zero-output safety invariant
`CommandMux` and `arbitrate_authority` SHALL reject any `CrsfInput` or `CompanionCommand` carrying non-finite (`NaN` or `±Inf`) floating-point setpoints, treating non-finite `CrsfInput` axes as an invalid RC frame (disarming and clearing the pre-arm latch) and routing non-finite `CompanionMode` velocity/yaw-rate commands to `ControlAuthority::McuFailsafe` (`CompanionMode::HoldPosition`), and `MuxOutput` SHALL expose a sanitized actuator/velocity envelope whose outputs are strictly finite and identically `0.0` whenever `armed == false` or `mode == CompanionMode::Disarmed`.

#### Scenario: Non-finite companion velocity command trips immediate McuFailsafe
- **WHEN** `CommandMux` receives a fresh `CompanionCommand` whose `TeleopVelocity` or `AutonomousVelocity` carries `NaN`, `+Inf`, or `-Inf` on any axis while no CRSF override is active
- **THEN** `CommandMux::step` rejects the command into `ControlAuthority::McuFailsafe` (`CompanionMode::HoldPosition`), increments `to_mcu_failsafe`, and emits zero non-finite values in its safe output envelope

#### Scenario: Disarmed state and authority transitions emit strictly finite zeroed outputs
- **WHEN** `CommandMux` steps across any authority transition (`DirectCrsfOverride`, `CompanionTeleop`, `CompanionAutonomous`, `McuFailsafe`) while `armed == false` or `mode == CompanionMode::Disarmed`
- **THEN** every axis of the sanitized output envelope is finite and equal to `0.0` with no uncommanded stick or velocity pulse
