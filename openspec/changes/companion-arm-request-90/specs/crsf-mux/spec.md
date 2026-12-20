## ADDED Requirements

### Requirement: MCU-side IMU stationary proxy for network arming
`bbcore::imu` SHALL provide a `#![no_std]` zero-`libm` `StationaryDetector` (IMU stillness proxy) fed every `1 kHz` `(now_mcu_us, Option<ImuSample>)` poll, returning `true` only after `>= 500 ms` of finite samples (`<= 20 ms` old, `|gyro| <= 0.08 rad/s`, `||a||` within `±0.5 m/s²` of `g`, per-axis accel spread `<= 0.5 m/s²`), failing closed on faults or absent IMU (`#164` adds zero-joint-velocity gating with its own tolerance when `JointBus` becomes active).

#### Scenario: StationaryDetector enforces dwell, freshness, slope-agnostic gravity norm, and fault resets
- **WHEN** `StationaryDetector` runs across `499_999` vs `500_000 us` dwell, `20_000` vs `20_001 us` age, `0.08` vs `0.081 rad/s` gyro, level and statically tilted `1 g` rest, freefall, launch acceleration, slow tilt, vibration (`> 0.5 m/s²` spread), `None`, `NaN`, and timestamp rollback
- **THEN** it returns `true` only for continuous `>= 500_000 us` quiet finite IMU streams (including static slopes) within `<= 20_000 us` freshness, and resets immediately to `false` on every violation, rollback, gap, or absent IMU

### Requirement: Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
`bbcore::reflex::step_inputs` SHALL execute one tick in the fixed order: pending RC snapshots in arrival order, then newest `CompanionCommand`, then at most one one-shot `NetworkArmRequest` via `CommandMux::request_network_arm`, then `CommandMux::step(now_us)`, returning `(MuxOutput, Option<Result<(), NetworkArmReject>>)`. A rejected request SHALL NOT change arming state: a disarmed vehicle remains off absent independent RC arming, and `AlreadyArmed` SHALL NOT cut propulsion.

#### Scenario: End-to-end precondition enforcement, same-tick veto ordering, and AlreadyArmed propulsion preservation
- **WHEN** `step_inputs` and `VirtualReflexNode` evaluate one-shot `ArmRequest` across every `NetworkArmReject` condition (`RcPolicy::Required`, unloaded params, legged `UnsupportedDomain`, wrong nonce, replay, stale, `#88` `+2_000` vs `+2_001 us` future stamp, missing/evicted/expired `Pong` echo, missing `Disarmed`, same-tick RC veto, same-tick non-neutral command, moving/absent IMU, and `AlreadyArmed` in flight or alongside independent RC arming)
- **THEN** an `RcPolicy::Optional` rigid vehicle arms into idle (`0.0` actuators) only when all `#31` preconditions hold, every rejected request leaves arming state unchanged (disarmed stays off absent independent RC arming; `AlreadyArmed` does not cut propulsion)
