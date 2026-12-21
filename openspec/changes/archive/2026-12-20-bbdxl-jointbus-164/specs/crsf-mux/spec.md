## REMOVED Requirements

### Requirement: Fail-closed legged domain disarm and legged-mode rejection in `CommandMux`
**Reason**: `#164` lands `JointBus` and `LeggedPostureSupervisor`, activating legged arming, `FailsafeAction::CrouchSafe`, `LeggedJointTargets`, and `BellyFlopPerch` on `Biped` and `Quadruped` while preserving rigid-domain rejection of both legged modes.
**Migration**: Replaced by `Legged CommandMux arming, CrouchSafe failsafe, single 10 s idle disarm, and rigid-domain rejection` below.

## MODIFIED Requirements

### Requirement: MCU-side IMU stationary proxy for network arming
`bbcore::imu::StationaryDetector` (`#![no_std]`, zero-`libm`) SHALL gate network arming on `>= 500 ms` quiet IMU dwell (`<= 20 ms` age, `|gyro| <= 0.08 rad/s`, `||a||` within `±0.5 m/s²` of `g`, spread `<= 0.5 m/s²`), failing closed on faults or absent IMU. When `JointBus` is active (`Biped` `DxlUartBus`), `JointBusTelemetry::is_stationary` SHALL also require fresh (`<= 20 ms`) finite joint velocities `<= 0.08 rad/s` on all configured joints.

#### Scenario: StationaryDetector enforces dwell, freshness, slope-agnostic gravity norm, and fault resets
- **WHEN** `StationaryDetector` runs across `499_999` vs `500_000 us` dwell, `20_000` vs `20_001 us` age, `0.08` vs `0.081 rad/s` gyro, level and statically tilted `1 g` rest, freefall, launch acceleration, slow tilt, vibration (`> 0.5 m/s²` spread), `None`, `NaN`, and rollback
- **AND** `JointBusTelemetry::is_stationary` runs across `0.08` vs `0.081 rad/s` joint velocity, `20_000` vs `20_001 us` telemetry age, missing joint mask bits, and `NaN` velocity
- **THEN** `StationaryDetector` returns `true` only for continuous `>= 500_000 us` quiet finite IMU streams within `<= 20_000 us` freshness and resets immediately on violations or absent IMU
- **AND** `JointBusTelemetry::is_stationary` returns `true` only when every configured joint is present, fresh (`<= 20_000 us`), finite, and `|vel_rad_s| <= 0.08 rad/s`, failing closed otherwise

### Requirement: Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
`bbcore::reflex::step_inputs` SHALL run RC snapshots, newest `CompanionCommand`, at most one `NetworkArmRequest` via `request_network_arm_at`, then `step(now_us)` across all five domains (rigid and legged). Fresh active RC override (even centered) SHALL veto network arming (`SetpointNotNeutral`) while preserving RC arming and `P1` takeover; rejected requests never alter arming and `AlreadyArmed` never cuts propulsion.

#### Scenario: End-to-end precondition enforcement, same-tick veto ordering, active-override refusal, and AlreadyArmed propulsion preservation
- **WHEN** `step_inputs` and `VirtualReflexNode` evaluate `ArmRequest` across every active `NetworkArmReject` (`RcPolicy::Required`, unloaded params, wrong nonce, replay, consumption-time stale, `#88` `+2_000` vs `+2_001 us` future skew from `rx_us`, missing/evicted/expired `1_000_000` vs `1_000_001 us` resident `Pong`, missing `Disarmed`, same-tick non-neutral command, moving/absent IMU, and `AlreadyArmed` in motion)
- **AND** evaluate fresh active RC override (deflected or centered sticks across rigid and legged domains), legged `Biped`/`Quadruped` `RcPolicy::Optional` arming with neutral `BellyFlopPerch`/`HoldPosition`/zero-mask targets, and same-tick RC arm-low veto alongside independent RC arming and armed `P1` takeover
- **THEN** an `RcPolicy::Optional` rigid or legged vehicle arms into idle (`[0.0; 9]` PWM; `ArmedIdle` `TorqueOff` on legged) only when all `#31` preconditions hold with no fresh active RC override, rejected requests leave arming state unchanged, and `AlreadyArmed` never cuts propulsion

## ADDED Requirements

### Requirement: Legged `CommandMux` arming, `CrouchSafe` failsafe, single `10 s` idle disarm, and rigid-domain rejection
`bbcore::CommandMux` SHALL preserve rigid-domain rejection of `LeggedJointTargets` and `BellyFlopPerch` as `Invalid`, and SHALL activate `Biped`/`Quadruped` arming, `FailsafeAction::CrouchSafe`, `LeggedJointTargets`, and `BellyFlopPerch` while rejecting rigid velocity modes on legged domains, enforcing neutral pre-arm gates, applying one `10 s` idle auto-disarm pre/post-walk (no legged `has_launched`), and disarming via `note_legged_crouch_disarm()` when a fault crouch finishes.

#### Scenario: Legged arming, single 10 s pre/post-walk idle disarm, CrouchSafe fault disarm, and rigid-domain rejection parity
- **WHEN** `CommandMux` exercises rigid domains with `LeggedJointTargets` and `BellyFlopPerch` across arming and post-launch motion, and exercises `Biped`/`Quadruped` across RC (`|roll|,|pitch|,|yaw| <= 0.05`) and optional network arming with neutral vs non-zero `active_mask` targets and rigid velocity modes
- **AND** exercises active walking followed by `BellyFlopPerch` / zero-mask past `10_000_000 us`, plus companion blackout or companion `Disarm` followed by `note_legged_crouch_disarm()` and returning targets
- **THEN** rigid domains reject both legged modes at pre-arm and keep their post-launch failsafes (`LevelDescent`, `SurfaceBrake`, `ZeroThrust`) without disarming, while legged domains reject non-zero `active_mask` targets and rigid velocity modes at pre-arm
- **AND** both pre-walk and post-walk `BellyFlopPerch` / zero-mask idle auto-disarm at `10_000_001 us`, and armed legged faults/disarms emit `FailsafeAction::CrouchSafe` and require a fresh arm cycle after `note_legged_crouch_disarm()`
