## ADDED Requirements

### Requirement: Rover velocity mixer breaks >=90-degree standstill deadlock with bounded forward turn-in creep
When `VehicleDomain::Rover` executes an active velocity command with horizontal speed above `ROVER_COURSE_MIN_SPEED_M_S` (`1/32 m/s`), `bbcore::mixer::mix_safe_envelope` SHALL clamp `v_fwd_sp` to `[min(course_speed, ROVER_TURN_CREEP_SPEED_M_S), ROVER_MAX_SPEED_M_S]` (`ROVER_TURN_CREEP_SPEED_M_S = 0.5 m/s`) while steering onto the NED course. `HoldPosition`, `SurfaceBrake`, sub-threshold, pre-launch neutral, manual RC, and disarmed states SHALL NOT apply creep.

#### Scenario: Stopped Ackermann rover commanded 90°, 135°, or 180° off heading reaches the course
- **WHEN** a stopped North-facing `Rover` in `bbsim::physics::SitlVehicle` receives armed velocity commands due East (`90°`), South-East (`135°`), or due South (`180°`)
- **THEN** the simulated rover steers toward the course, creeps forward within `min(course_speed, 0.5 m/s)` along its turning arc, and settles onto the commanded NED velocity and heading

#### Scenario: Slow rearward commands cap creep and non-course modes emit zero creep at rest
- **WHEN** `mix_safe_envelope` evaluates a stopped `Rover` under a slow rearward command (`course_speed < 0.5 m/s`), `HoldPosition`, `FailsafeAction::SurfaceBrake`, sub-threshold (`<= 1/32 m/s`), pre-launch neutral, manual RC steer-only, and disarmed envelopes
- **THEN** the slow rearward command never exceeds `course_speed`, and every non-course, pre-launch neutral, manual steer-only, and disarmed case emits zero forward throttle at rest
