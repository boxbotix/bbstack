## ADDED Requirements

### Requirement: Rover velocity mixer breaks >=90-degree standstill deadlock with bounded forward turn-in creep
For an active `VehicleDomain::Rover` velocity command above `1/32 m/s`, `mix_safe_envelope` SHALL clamp `v_fwd_sp` to `[min(course_speed, 0.5 m/s), ROVER_MAX_SPEED_M_S]`, raising `v_fwd_sp` whenever `v_fwd_proj` falls below that floor (including shallow low-speed forward turns) while preserving additive `yaw_rate_rad_s` steering. `HoldPosition`, `SurfaceBrake`, sub-threshold, pre-launch neutral, manual RC, and disarmed states SHALL NOT apply creep.

#### Scenario: Stopped Ackermann rover with zero yaw demand commanded 90°, 135°, or 180° off heading reaches the course
- **WHEN** a stopped North-facing `Rover` in `bbsim::physics::SitlVehicle` receives armed zero-yaw velocity commands at attainable speed due East (`90°`), South-East (`135°`), or due South (`180°`)
- **THEN** the simulated rover drives forward into the turn with target bounded at `min(course_speed, 0.5 m/s)` during turn-in, accelerates once forward projection exceeds the floor, and settles onto the commanded NED velocity and heading

#### Scenario: Projection threshold, slow forward turn, opposing yaw demand, and zero-creep invariants hold
- **WHEN** `mix_safe_envelope` evaluates a stopped `Rover` across both sides of the projection floor (including `0.4 m/s` at `60°` and `1.0 m/s` at `70°`), slow rearward commands (`< 0.5 m/s`), due East with `-pi rad/s` yaw demand, and `HoldPosition`, `SurfaceBrake`, sub-threshold, pre-launch neutral, manual RC steer-only, and disarmed states
- **THEN** below-floor projections lift to `min(course_speed, 0.5 m/s)`, above-floor projections stay unchanged, opposing yaw demand reduces or cancels steering while forward drive applies, and every non-course, pre-launch neutral, manual steer-only, and disarmed case emits zero forward throttle at rest
