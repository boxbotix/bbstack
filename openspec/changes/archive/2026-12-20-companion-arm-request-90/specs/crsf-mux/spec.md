## ADDED Requirements

### Requirement: MCU-side IMU stationary proxy for network arming
`bbcore::imu` SHALL provide a `#![no_std]` zero-`libm` `StationaryDetector` (IMU stillness proxy) fed every `1 kHz` `(now_mcu_us, Option<ImuSample>)` poll, returning `true` only after `>= 500 ms` of finite samples (`<= 20 ms` old, `|gyro| <= 0.08 rad/s`, `||a||` within `±0.5 m/s²` of `g`, per-axis accel spread `<= 0.5 m/s²`), failing closed on faults or absent IMU (`#164` adds zero-joint-velocity gating with its own tolerance when `JointBus` becomes active).

#### Scenario: StationaryDetector enforces dwell, freshness, slope-agnostic gravity norm, and fault resets
- **WHEN** `StationaryDetector` runs across `499_999` vs `500_000 us` dwell, `20_000` vs `20_001 us` age, `0.08` vs `0.081 rad/s` gyro, level and statically tilted `1 g` rest, freefall, launch acceleration, slow tilt, vibration (`> 0.5 m/s²` spread), `None`, `NaN`, and timestamp rollback
- **THEN** it returns `true` only for continuous `>= 500_000 us` quiet finite IMU streams (including static slopes) within `<= 20_000 us` freshness, and resets immediately to `false` on every violation, rollback, gap, or absent IMU

### Requirement: Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
`bbcore::reflex::step_inputs` SHALL run RC snapshots in order, newest `CompanionCommand`, at most one `NetworkArmRequest` via `request_network_arm_at(rx_us, now_us, req)`, then `step(now_us)`. Fresh active RC override (`override_switch_active == true`, even centered) SHALL veto network arming (`SetpointNotNeutral`, `[0.0; 9]` disarmed) while keeping RC arming and armed `P1` takeover intact. Rejected requests never change arming state; `AlreadyArmed` never cuts propulsion.

#### Scenario: End-to-end precondition enforcement, same-tick veto ordering, active-override refusal, and AlreadyArmed propulsion preservation
- **WHEN** `step_inputs` and `VirtualReflexNode` evaluate `ArmRequest` across every `NetworkArmReject` (`RcPolicy::Required`, unloaded params, legged `UnsupportedDomain`, wrong nonce, replay, consumption-time stale, `#88` `+2_000` vs `+2_001 us` future skew from `rx_us`, missing/evicted/expired `1_000_000` vs `1_000_001 us` resident `Pong`, missing `Disarmed`, same-tick non-neutral command, moving/absent IMU, and `AlreadyArmed` in motion)
- **AND** evaluate fresh active RC override (deflected or centered sticks across `Quadcopter`, `Rover`, and `SurfaceBoat`) and same-tick RC arm-low veto alongside independent RC arming and armed `P1` takeover
- **THEN** an `RcPolicy::Optional` rigid vehicle arms into idle (`[0.0; 9]`) only when all `#31` preconditions hold with no fresh active RC override, rejected requests leave arming state unchanged (disarmed stays `[0.0; 9]` absent RC arming), and `AlreadyArmed` never cuts propulsion
