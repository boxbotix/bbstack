## ADDED Requirements

### Requirement: Neutral companion setpoint gate on RC-switch arming without override
When `CommandMux::update_crsf` evaluates a clean RC-switch arm transition with `override_switch_active == false`, `CommandMux` SHALL require a fresh companion heartbeat and neutral command (`<= 200_000 us`, `HoldPosition` or `VelocitySetpoint::is_zero()`), matching `request_network_arm` across all domains. Otherwise it SHALL reject arming, clear `seen_clean_disarm`, and emit disarmed zeroed outputs until a fresh disarm-to-arm cycle occurs while neutral.

#### Scenario: RC-switch arming without override rejects non-neutral companion velocity across all domains
- **WHEN** `CommandMux` for `Quadcopter`, `Rover`, or `SurfaceBoat` receives a clean RC disarm frame followed by `arm_switch_active == true` with `override_switch_active == false` and idle RC propulsion while the companion streams a fresh non-neutral `AutonomousVelocity` (such as `vx = 3.0`, `vy = 0.0`, `vz = -2.0`, `yaw_rate = 0.0`, or any single non-zero axis) or non-neutral `TeleopVelocity`
- **THEN** `CommandMux` refuses to arm (`armed == false`), clears `seen_clean_disarm`, and `mix_safe_envelope` produces `DomainMixOutput::disarmed()` (`armed == false`, zero wrench, `[0.0; 9]` actuators) on the arming step
- **AND** subsequently switching the companion to a neutral command while `arm_switch_active` remains high does not arm until the pilot cycles `arm_switch_active` low and high again

#### Scenario: Neutral companion setpoint within 200 ms arms cleanly without override while stale neutral or override-on paths preserve contract
- **WHEN** `CommandMux` receives a clean RC disarm-to-arm cycle with `override_switch_active == false` against `HoldPosition`, `TeleopVelocity(ZERO)`, or `AutonomousVelocity(ZERO)` at `200_000 us` vs `200_001 us` source age
- **AND** separately receives a clean RC disarm-to-arm cycle with `override_switch_active == true` and idle RC propulsion while the companion streams a non-neutral velocity
- **THEN** `override_switch_active == false` arms cleanly at `<= 200_000 us` (emitting `DomainMixOutput::armed_idle()` with `[0.0; 9]` actuators on the arming step) and rejects arming at `200_001 us`
- **AND** `override_switch_active == true` still arms cleanly into `DirectCrsfOverride` gated by idle RC propulsion
