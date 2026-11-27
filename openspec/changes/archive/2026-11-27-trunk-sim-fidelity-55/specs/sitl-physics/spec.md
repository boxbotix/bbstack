## ADDED Requirements

### Requirement: Rover yaw rate is curvature-limited by forward speed
`bbsim::physics` SHALL model `VehicleDomain::Rover` steering as a kinematic bicycle: the yaw-rate target is forward speed × normalized steering × a fixed maximum curvature (`ROVER_MAX_YAW_RATE_RAD_S / ROVER_MAX_SPEED_M_S`), so a stationary rover does not yaw under any steering command and yaw direction reverses with travel direction.

#### Scenario: Steering at standstill and in a steady turn
- **WHEN** an armed `Rover` at rest receives full steering with zero drive for `2 s` at `1 kHz`, and separately holds manual steer `0.5` / drive `0.5` until speed settles near `3.0 m/s`
- **THEN** the stationary rover's yaw and yaw rate stay exactly `0.0`, and the turning rover settles near `0.5 rad/s` on a circle of radius `v / omega` (about `6 m`)

### Requirement: SITL step reports time dropped beyond the per-call cap
`SitlVehicle::step` SHALL integrate at most `MAX_TOTAL_STEP_US` per call and SHALL accumulate every microsecond requested beyond it into a saturating counter readable through `SitlVehicle::dropped_time_us()`, which stays `0` while every call is within the cap.

#### Scenario: Over-cap step is counted, in-cap steps are not
- **WHEN** a fresh `SitlVehicle` steps `1_000 us` repeatedly, then once with `250_000 us`, then once with `u64::MAX`
- **THEN** `dropped_time_us()` reads `0` after the in-cap steps, `150_000` after the `250_000 us` step, saturates at `u64::MAX` after the last, and the over-cap step leaves the same state as a `100_000 us` step
