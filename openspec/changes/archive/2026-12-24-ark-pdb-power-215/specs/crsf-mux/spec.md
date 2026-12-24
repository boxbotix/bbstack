## MODIFIED Requirements

### Requirement: MCU-side IMU stationary proxy for network arming
`bbcore::imu::StationaryDetector` (`#![no_std]`, zero-`libm`) SHALL gate network arming on `>= 500 ms` quiet IMU dwell (`<= 20 ms` age, `|gyro| <= 0.08 rad/s`, `||a||` within `±0.5 m/s²` of `g`, spread `<= 0.5 m/s²`), failing closed on faults or absent IMU. When a `JointBus` is active (such as `bbsim::VirtualReflexNode` or an MCU `JointBus` driver), `JointBusTelemetry::is_stationary` SHALL also require fresh (`<= 20 ms`) finite joint velocities `<= 0.08 rad/s` on all configured joints.

#### Scenario: StationaryDetector enforces dwell, freshness, slope-agnostic gravity norm, and fault resets
- **WHEN** `StationaryDetector` runs across `499_999` vs `500_000 us` dwell, `20_000` vs `20_001 us` age, `0.08` vs `0.081 rad/s` gyro, level and statically tilted `1 g` rest, freefall, launch acceleration, slow tilt, vibration (`> 0.5 m/s²` spread), `None`, `NaN`, and rollback
- **AND** `JointBusTelemetry::is_stationary` runs across `0.08` vs `0.081 rad/s` joint velocity, `20_000` vs `20_001 us` telemetry age, missing joint mask bits, and `NaN` velocity
- **THEN** `StationaryDetector` returns `true` only for continuous `>= 500_000 us` quiet finite IMU streams within `<= 20_000 us` freshness and resets immediately on violations or absent IMU
- **AND** `JointBusTelemetry::is_stationary` returns `true` only when every configured joint is present, fresh (`<= 20_000 us`), finite, and `|vel_rad_s| <= 0.08 rad/s`, failing closed otherwise
