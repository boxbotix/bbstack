## ADDED Requirements

### Requirement: Pre-parameter universal zero-pulse configuration and per-domain PWM rate selection
`bbcore::actuator` SHALL provide `ActuatorConfig::all_zero_safe()` configuring all 9 `ARK FPV` channels as `ChannelProfile::ZeroOutput` (`0 us` pulse width and `0` compare ticks regardless of `armed`), and `bbcore::mixer::domain_actuator_config` SHALL configure `period_us = 2_500` (`400 Hz`) for `VehicleDomain::Quadcopter` (Ch 1–4 `UnipolarMotor`, Ch 5–9 `ZeroOutput`) and `period_us = 20_000` (`50 Hz`) for `VehicleDomain::Rover` and `VehicleDomain::SurfaceBoat` (Ch 1–2 `BipolarServo`, Ch 3–9 `ZeroOutput`).

#### Scenario: Pre-parameter safe config emits `0 us` and `0` compare ticks across all 9 channels
- **WHEN** `ActuatorOutputs::new_disarmed(ActuatorConfig::all_zero_safe(), max_duties)` (or `compute` with `armed == false` or `armed == true` and `[1.0; 9]`) evaluates outputs
- **THEN** all 9 channels emit `0 us` pulse widths and `0` compare ticks

#### Scenario: Surface domains select `50 Hz` (`20_000 us`) period while Quadcopter selects `400 Hz` (`2_500 us`)
- **WHEN** `domain_actuator_config` is called for `VehicleDomain::Quadcopter`, `VehicleDomain::Rover`, and `VehicleDomain::SurfaceBoat` with `max_duty = 60_000`
- **THEN** `Quadcopter` configures `period_us = 2_500` (`400 Hz`) on Ch 1–4 (`UnipolarMotor`) and `ZeroOutput` on Ch 5–9, whereas `Rover` and `SurfaceBoat` configure `period_us = 20_000` (`50 Hz`, `1_500 us` neutral = `4_500` ticks rather than `36_000` ticks at `400 Hz`) on Ch 1–2 (`BipolarServo`) and `ZeroOutput` on Ch 3–9
