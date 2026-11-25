# actuator-pwm Specification

## Purpose
Defines the pure `#![no_std]` normalized-command to microsecond pulse-width and hardware timer compare-tick mapping contract (`bbcore::actuator`), including unipolar motor and bipolar servo profiles, `NaN`/`±Inf` rejection, clamping, and hard disarmed-safe interlock behavior.
## Requirements
### Requirement: Pure `#![no_std]` actuator pulse-width and timer duty mapping
The `bbcore::actuator` module SHALL compile under `#![no_std]`, `#![forbid(unsafe_code)]`, and zero heap allocation, mapping normalized commands into microsecond pulse widths (using exact `f64` scaling of the `f32` value with half-away-from-zero rounding so inputs just below a `0.5 us` boundary never double-round upward) and hardware timer compare ticks (`u32`) for unipolar motor channels (`[0.0, 1.0] -> [min_us, max_us]`, default `1_000..=2_000 us`, disarmed `900 us`) and bipolar surface/servo channels (`[-1.0, 1.0] -> [min_us, max_us]` around `center_us`, default `1_000..=2_000 us` centered at `1_500 us`, disarmed `1_500 us`), plus an explicit zero-pulse profile (`0 us`).

#### Scenario: Armed unipolar motor command maps linearly with clamping and exact half-microsecond rounding
- **WHEN** an armed `UnipolarMotor` channel (`disarmed_us = 900`, `min_us = 1_000`, `max_us = 2_000`) receives `0.0`, `f32::from_bits(1)`, `f32::from_bits(0x3b23d70a)`, `f32::from_bits(0x3b23d70b)`, `0.5`, `1.0`, `-0.25`, and `1.5` at a `400 Hz` (`2_500 us`) PWM period
- **THEN** `bbcore::actuator` emits `1_000 us`, `1_000 us`, `1_002 us`, `1_003 us`, `1_500 us`, `2_000 us`, clamped `1_000 us`, and clamped `2_000 us`, and converts each pulse width to compare ticks saturated to `[0, max_duty]`

#### Scenario: Armed bipolar servo command maps symmetrically around neutral with clamping
- **WHEN** an armed `BipolarServo` channel (`disarmed_us = 1_500`, `min_us = 1_000`, `center_us = 1_500`, `max_us = 2_000`) receives `-1.0`, `0.0`, `1.0`, `-2.0`, and `2.0`
- **THEN** `bbcore::actuator` emits `1_000 us`, `1_500 us`, `2_000 us`, clamped `1_000 us`, and clamped `2_000 us`

### Requirement: Hard disarmed-safe interlock and non-finite setpoint rejection
Whenever `armed == false` OR the normalized command is non-finite (`NaN`, `+Inf`, `-Inf`), `bbcore::actuator` SHALL ignore the command magnitude and emit the channel's configured disarmed pulse width (`900 us` for default `UnipolarMotor`, `1_500 us` for default `BipolarServo`, `0 us` for `ZeroOutput`), returning `0` compare ticks if `period_us == 0` or `max_duty == 0`.

#### Scenario: Disarmed state overrides full-throttle command
- **WHEN** `armed == false` and a channel receives `1.0` (full throttle)
- **THEN** `bbcore::actuator` emits the channel's `disarmed_us` pulse width (`900 us` for `UnipolarMotor`) and corresponding disarmed compare duty, never an active throttle pulse

#### Scenario: Non-finite command while armed falls back to disarmed pulse width
- **WHEN** `armed == true` and a channel receives `f32::NAN`, `f32::INFINITY`, or `f32::NEG_INFINITY`
- **THEN** `bbcore::actuator` rejects the non-finite input and emits `disarmed_us` rather than saturating to full throttle or producing `0`/wrapped ticks

### Requirement: Pre-parameter universal zero-pulse configuration and per-domain PWM rate selection
`bbcore::actuator` SHALL provide `ActuatorConfig::all_zero_safe()` configuring all 9 `ARK FPV` channels as `ChannelProfile::ZeroOutput` (`0 us` pulse width and `0` compare ticks regardless of `armed`), and `bbcore::mixer::domain_actuator_config` SHALL configure `period_us = 2_500` (`400 Hz`) for `VehicleDomain::Quadcopter` (Ch 1–4 `UnipolarMotor`, Ch 5–9 `ZeroOutput`) and `period_us = 20_000` (`50 Hz`) for `VehicleDomain::Rover` and `VehicleDomain::SurfaceBoat` (Ch 1–2 `BipolarServo`, Ch 3–9 `ZeroOutput`).

#### Scenario: Pre-parameter safe config emits `0 us` and `0` compare ticks across all 9 channels
- **WHEN** `ActuatorOutputs::new_disarmed(ActuatorConfig::all_zero_safe(), max_duties)` (or `compute` with `armed == false` or `armed == true` and `[1.0; 9]`) evaluates outputs
- **THEN** all 9 channels emit `0 us` pulse widths and `0` compare ticks

#### Scenario: Surface domains select `50 Hz` (`20_000 us`) period while Quadcopter selects `400 Hz` (`2_500 us`)
- **WHEN** `domain_actuator_config` is called for `VehicleDomain::Quadcopter`, `VehicleDomain::Rover`, and `VehicleDomain::SurfaceBoat` with `max_duty = 60_000`
- **THEN** `Quadcopter` configures `period_us = 2_500` (`400 Hz`) on Ch 1–4 (`UnipolarMotor`) and `ZeroOutput` on Ch 5–9, whereas `Rover` and `SurfaceBoat` configure `period_us = 20_000` (`50 Hz`, `1_500 us` neutral = `4_500` ticks rather than `36_000` ticks at `400 Hz`) on Ch 1–2 (`BipolarServo`) and `ZeroOutput` on Ch 3–9

