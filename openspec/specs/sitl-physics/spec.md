# sitl-physics Specification

## Purpose
Defines the shared `#![no_std]` multi-domain outer-loop and control-allocation mixer (`bbcore::mixer`), the deterministic fixed-timestep 6-DOF SITL dynamics (`bbsim::physics::SitlVehicle` across `Quadcopter`, `Rover`, and Fossen `SurfaceBoat` hydrodynamics with 2D water-current crab-angle drift), `f64` WGS84 local-tangent ellipsoidal projection (`Wgs84Origin` / `Wgs84Pose`), and opt-in `VirtualReflexNode` live `McuTelemetry` coupling.

Fidelity limits: the model is lightweight rigid-body, not full 6-DOF dynamics. It has no inertia tensor or gyroscopic coupling, no motor or servo lag, linear drag only, a flat `z == 0` ground/water plane, a kinematic-bicycle rover (no pivot-in-place), and controllers read perfect truth state with no sensor noise. Each `step` integrates at most `MAX_TOTAL_STEP_US` and counts the excess in `SitlVehicle::dropped_time_us()`.

## Requirements

### Requirement: Multi-domain SafeEnvelope outer-loop and control-allocation mixer seed
`bbstack` SHALL provide a deterministic, `NaN`-safe multi-domain outer-loop and control-allocation mixer mapping `(VehicleDomain, &SafeEnvelope, BodyFeedback)` onto bounded domain wrench setpoints and normalized `9`-channel actuator commands (`[f32; ACTUATOR_CHANNELS]`, compiling under `#![no_std]`, `#![forbid(unsafe_code)]`, and zero heap allocation where shared in `bbcore`), enforcing exact zero wrench and `[0.0; ACTUATOR_CHANNELS]` whenever `!safe.is_armed()`, `FailsafeAction::Disarm`, `!safe.is_all_finite()`, a `FailsafeAction` does not match `VehicleDomain`, or `BodyFeedback` is non-finite or degenerate (`!feedback.is_valid()`, except attitude-only `FailsafeAction::LevelDescent` on `Quadcopter` which requires only finite non-degenerate `quat_wxyz` and finite `body_rates_rad_s` without reading `vel_ned_m_s`), decoding `DirectCrsfOverride` manual RC sticks through the single `DomainManualControl` mapping shared with `CommandMux` pre-arm idle gating, suppressing pre-launch neutral or sub-threshold `CompanionTeleop` / `CompanionAutonomous` velocity demands (`!safe.has_launched()` without domain launch intent) via `DomainMixOutput::armed_idle()` across `Quadcopter`, `Rover`, and `SurfaceBoat` while supporting active local-NED velocity + yaw-rate tracking (`vx_m_s`, `vy_m_s`, `vz_m_s`, `yaw_rate_rad_s`) and `SafeAutonomousDemand::HoldPosition` active velocity damping once launched (or when launch demand is commanded), and executing domain `McuFailsafe` actions (`FailsafeAction::LevelDescent` attitude-only level sub-hover collective descent on `Quadcopter` bounded at mean motor collective `<= QUAD_DESCENT_MAX_THROTTLE_NORM` (`< QUAD_HOVER_THROTTLE_NORM`) independent of `vel_ned_m_s`, `FailsafeAction::SurfaceBrake` zero-speed braking on `Rover`, and `FailsafeAction::ZeroThrust` zero actuator thrust on `SurfaceBoat`) while prioritizing roll/pitch/steering differential authority over collective throttle during actuator desaturation across `Quadcopter`, `Rover`, and `SurfaceBoat`.

#### Scenario: Disarmed interlock, non-finite rejection, attitude-only quad descent, surface failsafe actions, and prioritized desaturation
- **WHEN** the domain mixer evaluates `Quadcopter`, `Rover`, and `SurfaceBoat` across disarmed `SafeEnvelope`, non-finite `BodyFeedback` (`NaN` / `±Inf` on `quat_wxyz`, `body_rates_rad_s`, or `vel_ned_m_s`), `SafeAutonomousDemand::HoldPosition` braking, `FailsafeAction::{LevelDescent, SurfaceBrake, ZeroThrust, Disarm}`, and full-throttle + roll/steering saturation commands
- **THEN** disarmed, `FailsafeAction::Disarm`, non-finite `SafeEnvelope`, or invalid `BodyFeedback` inputs emit exact zero wrench and `[0.0; 9]` actuator outputs across all manual/autonomous/surface demands while `Quadcopter` `FailsafeAction::LevelDescent` levels roll/pitch/yaw-rate at bounded sub-hover mean motor collective (`<= QUAD_DESCENT_MAX_THROTTLE_NORM < QUAD_HOVER_THROTTLE_NORM`) even when `vel_ned_m_s` is non-finite (rejecting non-finite/degenerate `quat_wxyz` or `body_rates_rad_s`), `FailsafeAction::SurfaceBrake` brakes `Rover` toward rest, `FailsafeAction::ZeroThrust` outputs `[0.0; 9]` thrust on `SurfaceBoat`, and saturated combined commands preserve differential roll/pitch/steering sign and margin within channel bounds

### Requirement: Deterministic fixed-timestep 6-DOF multi-domain SITL dynamics and USV crab-angle drift
The `bbsim::physics` module SHALL provide a deterministic, seed-free fixed-timestep (`dt_us`) 6-DOF vehicle simulator (`SitlVehicle`) across `VehicleDomain::{Quadcopter, Rover, SurfaceBoat}` accumulating substep local-NED position in `f64` (so sub-millimeter `1 kHz` increments never freeze at multi-kilometer offsets) and emitting finite unit quaternion attitude (`quat_wxyz`), body-FRD angular rates (`body_rates_rad_s`), body-FRD proper accelerometer specific force (`accel_body_m_s2`, reading `[0.0, 0.0, -9.806_65]` at level stationary rest), local-NED position `[x, y, z]` (`m`), and local-NED velocity `[vx, vy, vz]` (`m/s`), enforcing:
1. **Disarmed stationary & passive-drift invariant:** In calm ambient conditions (`current_ned_m_s == [0.0, 0.0]` and sub-breakaway wind), a disarmed vehicle on the surface/ground (`z == 0`, zero initial velocity) exhibits exact zero translational and rotational motion across arbitrary steps; on water (`SurfaceBoat`) with non-zero `current_ned_m_s`, an unpowered/disarmed hull (or `FailsafeAction::ZeroThrust`) passively drifts toward `current_ned_m_s` under Fossen linear drag while rotational rates damp to zero.
2. **Quadcopter 6-DOF aerodynamics:** Collective thrust, linear aerodynamic drag, attitude tilt/rate tracking of manual RC, NED velocity setpoints, and `FailsafeAction::LevelDescent`, and contact-corrected ground clamp (`z <= 0.0` at ground level when landed/disarmed, deriving position and proper specific force from post-contact velocity).
3. **Rover planar kinematics:** Planar `z == 0.0`, `vz == 0.0`, zero roll/pitch surface constraint with course-aligned steering, longitudinal speed tracking, `FailsafeAction::SurfaceBrake` deceleration, lateral tire slip damping, and yaw-rate / turn-radius consistency (`R ≈ v / omega`).
4. **SurfaceBoat Fossen hydrodynamics & current crab-angle:** Surge, sway, and yaw hydrodynamic damping relative to configurable 2D water current `current_ned_m_s: [f32; 2]` (`v_rel = v_ned - current_ned`) such that holding a cross-current course, station-keeping in `SafeAutonomousDemand::HoldPosition`, or holding bow heading produces a steady-state crab/weathervane angle opposing `current_ned_m_s`.

#### Scenario: Disarmed zero-motion, Quadcopter hover/descent, Rover turn/brake, SurfaceBoat cross-current HoldPosition crab angle, and extreme-input finiteness
- **WHEN** `SitlVehicle` steps at `1 kHz` (`dt_us = 1_000`) across disarmed rest in calm ambient conditions, armed `Quadcopter` hover, forward `vx_m_s` tracking, and `FailsafeAction::LevelDescent` from altitude, armed `Rover` cross-heading NED velocity tracking, slow (`0.05 m/s`) travel at multi-kilometer offsets, `FailsafeAction::SurfaceBrake`, and circular turn, armed `SurfaceBoat` forward surge, `SafeAutonomousDemand::HoldPosition` under non-zero `current_ned_m_s` cross-current, and `FailsafeAction::ZeroThrust`, and extreme `dt_us` / `±f32::MAX` / `NaN` inputs
- **THEN** disarmed ground/surface state in calm conditions remains stationary, `Quadcopter` maintains altitude at hover, converges toward `vx_m_s`, and descends smoothly to `z == 0.0` under `FailsafeAction::LevelDescent`, `Rover` tracks courses, advances smoothly at multi-kilometer offsets, and decelerates to rest under `FailsafeAction::SurfaceBrake`, `SurfaceBoat` opposes cross-current drift in `SafeAutonomousDemand::HoldPosition` with a steady-state crab angle while coasting at zero thrust under `FailsafeAction::ZeroThrust`, unit quaternion norm stays within `1e-5` of `1.0`, and zero `NaN` or `±Inf` values ever appear

### Requirement: WGS84 local-tangent projection and VirtualReflexNode telemetry coupling
The `bbsim::physics` module SHALL project local-NED `[x, y, z]` (`m`), velocity `[vx, vy, vz]`, and attitude yaw against a configurable `Wgs84Origin` (`lat_deg`, `lon_deg`, `alt_msl_m`) using `f64` WGS84 ellipsoidal meridional (`M(phi)`) and prime-vertical (`N(phi)`) radii of curvature into integer `lat_deg_e7: i32`, `lon_deg_e7: i32`, `alt_mm: i32`, `relative_alt_mm: i32`, and `hdg_cdeg: u16` (`0..36_000`) with sub-centimeter (`<= 1 degE7`, `<= 1 mm`) NED <-> WGS84 round-trip accuracy across multi-kilometer offsets, and `bbsim::VirtualReflexNode` SHALL couple to `SitlVehicle` so outbound `bbwire::McuTelemetry` frames carry live simulated `quat_wxyz`, `body_rates_rad_s`, and `accel_body_m_s2` while preserving all `M1.4a` `100,000`-tick fault-soak safety invariants.

#### Scenario: WGS84 ellipsoidal round-trip parity and live VirtualReflexNode McuTelemetry pose streaming
- **WHEN** local-NED offsets up to `±5_000 m` North/East and `±500 m` Down are projected to `Wgs84Pose` and inverted back to local NED against an independent `f64` ellipsoidal geodesy oracle, and `VirtualReflexNode` with physics enabled executes an armed `CompanionTeleop` maneuver followed by a `> 200 ms` companion blackout into `McuFailsafe`
- **THEN** WGS84 round-trip error stays within `<= 1 degE7` (`~1.11 cm`) horizontally and `<= 1 mm` vertically with `hdg_cdeg` normalized to `0..36_000`, `VirtualReflexNode` emits non-identity `McuTelemetry.{quat_wxyz, body_rates_rad_s, accel_body_m_s2}` reflecting physical motion and braking into `McuFailsafe`, and `run_fault_campaign` continues to pass all `CampaignReport::invariants_hold()` checks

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

### Requirement: Firmware-faithful simulated MCU and closed companion-to-vehicle loop
`bbsim::VirtualReflexNode` SHALL be the workspace's only simulated MCU, built from `McuTrunkEndpoint`, `McuRcEndpoint` applying decoded snapshots directly to `CommandMux::update_crsf` in arrival order, `step_inputs`, and `SitlVehicle`; it SHALL keep only the newest companion command between ticks, stamp outbound frames at the harness TX time, and queue telemetry every fourth tick. A deterministic test SHALL close the loop from `bbnav::CompanionTrunkCore` to `SitlVehicle` motion and back.

#### Scenario: Companion teleop moves the simulated rover and a command blackout brakes it
- **WHEN** a `Rover` `VirtualReflexNode` with physics is armed by synthetic CRSF with override off, and `CompanionTrunkCore` locks its clock, streams `TeleopVelocity` north `1.0 m/s` for `2 s`, then stops commands while `Ping`s continue
- **THEN** decoded telemetry reports `CompanionTeleop` while commands flow, north position grows by more than `0.5 m` with east drift under `0.1 m`, authority becomes `McuFailsafe` on the first tick with command age over `200_000 us` (at most `201_000 us`), and ground speed falls below `0.05 m/s` within `3 s`

### Requirement: Pseudo-terminal simulated MCU for the unchanged companion trunk binary
`bbsim mcu --pty` SHALL open a non-blocking pseudo-terminal pair, print the slave path on one stdout line as `pty: <path>`, keep the slave open for the process lifetime, and drive `VirtualReflexNode::with_physics` at wall-clock 1 kHz over the master side: each tick feeds every available master byte to the node, steps it, and writes the node's outbound frames, dropping the remainder of a tick's bytes when the master would block. No synthetic RC is sent, so the simulated vehicle stays disarmed.

#### Scenario: The runner answers a Ping over a pty and never blocks without a reader
- **WHEN** the runner is driven over a pty pair for 2,000 simulated ticks with nothing reading the slave, and separately for 50 ticks over a fresh pair after a test writes one encoded companion `Ping` (`ping_seq` `0x1234_5678`, `t1` `777_000 us`) to the slave and reads it
- **THEN** no unread tick waits on the full pty (each returns within `100 ms`), some outbound bytes are written and some are dropped, and the slave reader decodes a `Pong` echoing `ping_seq` `0x1234_5678` and `t1` `777_000 us`

#### Scenario: `bbsim mcu` requires `--pty` and a known domain
- **WHEN** `bbsim mcu` is parsed with `--pty`, `--pty --domain quad`, `--pty --domain boat`, no arguments, `--pty --domain plane`, `--pty --domain` and `--pty --serial`
- **THEN** the first three select `Rover`, `Quadcopter` and `SurfaceBoat`, and the rest are rejected

#### Scenario: Manual smoke against the unchanged companion binary
- **WHEN** `bbsim mcu --pty` runs and `bbnav trunk --serial-port <printed path> --duration-ms 3000` is started against it on macOS or Linux
- **THEN** the final `bbnav trunk` status line reports `clock_locked=true` and `transport_closed=false`

### Requirement: Rover velocity mixer breaks >=90-degree standstill deadlock with bounded forward turn-in creep
For an active `VehicleDomain::Rover` velocity command above `1/32 m/s`, `mix_safe_envelope` SHALL clamp `v_fwd_sp` to `[min(course_speed, 0.5 m/s), ROVER_MAX_SPEED_M_S]`, raising `v_fwd_sp` whenever `v_fwd_proj` falls below that floor (including shallow low-speed forward turns) while preserving additive `yaw_rate_rad_s` steering. `HoldPosition`, `SurfaceBrake`, sub-threshold, pre-launch neutral, manual RC, and disarmed states SHALL NOT apply creep.

#### Scenario: Stopped Ackermann rover with zero yaw demand commanded 90°, 135°, or 180° off heading reaches the course
- **WHEN** a stopped North-facing `Rover` in `bbsim::physics::SitlVehicle` receives armed zero-yaw velocity commands at attainable speed due East (`90°`), South-East (`135°`), or due South (`180°`)
- **THEN** the simulated rover drives forward into the turn with target bounded at `min(course_speed, 0.5 m/s)` during turn-in, accelerates once forward projection exceeds the floor, and settles onto the commanded NED velocity and heading

#### Scenario: Projection threshold, slow forward turn, opposing yaw demand, and zero-creep invariants hold
- **WHEN** `mix_safe_envelope` evaluates a stopped `Rover` across both sides of the projection floor (including `0.4 m/s` at `60°` and `1.0 m/s` at `70°`), slow rearward commands (`< 0.5 m/s`), due East with `-pi rad/s` yaw demand, and `HoldPosition`, `SurfaceBrake`, sub-threshold, pre-launch neutral, manual RC steer-only, and disarmed states
- **THEN** below-floor projections lift to `min(course_speed, 0.5 m/s)`, above-floor projections stay unchanged, opposing yaw demand reduces or cancels steering while forward drive applies, and every non-course, pre-launch neutral, manual steer-only, and disarmed case emits zero forward throttle at rest

### Requirement: `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
`bbsim::VirtualReflexNode` SHALL couple a legged `JointPlant` (`bbcore::JointBus`) at `200 Hz` (`write_command`, `step_plant`, `read_telemetry`, own-stream monotonic non-future joint stamps), drain `Pong`/`Hello` then `McuTelemetry` and `JointTelemetry` in ascending sample time (`McuTelemetry` first on ties, skipping joint frames older than sent telemetry), and fail closed on plant, quantization, or stamp errors.

#### Scenario: `200 Hz` `JointBus` plant drives live `JointTelemetry`, base IMU, and post-failure locked crouch
- **WHEN** a legged `VirtualReflexNode::with_joint_plant` steps at `1 kHz` with a healthy plant, and separately encounters a plant write/step/read, quantization, future-stamp, or own-stream-rollback failure while `CompanionActive` vs `ArmedIdle`
- **THEN** every fifth tick writes the command, advances the plant for base IMU state, reads joints through `JointBus::read_telemetry`, accepts only own-stream monotonic non-future quantizable snapshots, and queues `McuFrame::JointTelemetry`
- **AND** any failure discards pending joint TX, marks IMU unreadable, and supplies `JointBusTelemetry::empty()` (`vbus_mv = [0, 0]`), so `CompanionActive` latches low VBUS on the next tick and starts a locked crouch from `last_commanded_pos` while `ArmedIdle` disarms

#### Scenario: Ascending-timestamp telemetry drain across delayed polls and lagged joint samples
- **WHEN** a legged node with a healthy plant is polled every tick, every 5, 10 or 20 ms at every phase, or switches from per-tick to delayed polls, with joint samples stamped at the tick or up to one tick earlier
- **THEN** each poll sends `Pong` and `Hello` first, then the newest `McuTelemetry` and `JointTelemetry` in ascending sample time with `McuTelemetry` first on ties, each keeping its original stamp
- **AND** the receiver keeps its boot epoch and clock lock and gets joint feedback at most `max(poll, 5 ms) + 4 ms` apart and at most `4 ms + lag` old (`<= 29 ms` at `20 ms` polls against the `50 ms` policy budget)
- **AND** when joint samples lag past one tick, armed state, posture, rail voltage and IMU fault count stay independent of TX poll timing, joint frames older than sent telemetry are skipped, lag past one tick carries no delivery-rate promise, and `bbpilot` emission order is deferred to the firmware change that enables it

### Requirement: Fixed `XL430` and `moteus` `30 kHz` actuator model conventions and runner fixture (`bbsim::joint_plant`)
`bbsim` SHALL define fixed wire model tags `ActuatorModel::{Xl430PositionServo = 0, MoteusFocImpedance = 1}` (no wire tunings) and a deterministic runner fixture: `XL430` SHALL quantize goals via `bbdxl` 12-bit ticks, zero `vel_rad_s`/`tau_ff_nm`/gain scales on the wire, cut torque on invalid goals, and force `trq_nm = [0.0; 16]`; `moteus` SHALL run `30 kHz` inner FOC PD+torque substeps using fixed runner bounds (`0.0` in `TorqueOff`) and report applied `trq_nm` and dual-rail `vbus_mv`.

#### Scenario: `XL430` enforces quantized zero-torque conventions while `moteus` tracks `30 kHz` impedance and torque feedback
- **WHEN** the deterministic runner fixture and bridge evaluate `Xl430PositionServo` and `MoteusFocImpedance` across `ImpedanceControl` commands with non-zero `pos_rad`, `vel_rad_s`, `tau_ff_nm`, and `kp_scale`/`kd_scale`, invalid `XL430` goals, and `TorqueOff`
- **THEN** `XL430` zeroes `vel_rad_s`/`tau_ff_nm`/gain scales on the wire, tracks `bbdxl`-quantized goals identically regardless of ignored inputs, forces `0.0` torque telemetry, and cuts torque on invalid goals or `TorqueOff`
- **AND** `moteus` converges across `30 kHz` inner substeps, honors `tau_ff_nm` and gain scales within fixed runner torque limits, reports applied torque and dual-rail `vbus_mv`, and drops torque to `0.0` in `TorqueOff`

### Requirement: Packed lockstep loopback-UDP external `MuJoCo` stepper contract and closed-loop `bbpolicy` verification
`bbsim` SHALL provide a loopback-only packed LE binary UDP stepper (`357 B` `BBMJ` request / `300 B` `BBMR` response, exact offsets, workspace `crc::CRC_32_ISCSI`, monotonic `step_seq`, `sim_time_us == confirmed_sim_time_us + dt_us`, bounded `step_timeout`, fail-closed rejection of invalid/stale-time/non-loopback replies) with zero C/Python build deps, verified by simulated joint-tracking and companion-loss tests driving `50 Hz` `bbpolicy` -> `bbwire` -> `VirtualReflexNode`.

#### Scenario: Packed `357 B` / `300 B` wire parity and fail-closed rejection of wrong `sim_time_us`, bad CRC, or non-loopback peers
- **WHEN** `StepRequest` (`357 B`) and `StepResponse` (`300 B`) are checked against an independent bitwise `CRC-32C` (`0x82F6_3B78`) and exact byte-offset oracle
- **AND** non-loopback addresses, bad CRCs/lengths/enums, wrong-peer or future-seq packets, matching `step_seq` with wrong `sim_time_us`, timeouts, and non-finite/degenerate-quat/out-of-range replies are injected into `UdpJointPlant`
- **THEN** wire bytes match the independent oracle and every invalid, wrong-`sim_time_us`, non-loopback, or timed-out reply fails closed with `JointPlantError`

#### Scenario: Simulated joint tracking and off-cycle companion-loss crouch verification over loopback UDP
- **WHEN** `50 Hz` `bbpolicy::PolicyRunner` (`mlp_4dof.onnx`) and `bbnav::PolicySupervisor` drive `VirtualReflexNode` over `tokio::io::duplex` and loopback UDP for `Biped`/`XL430` and `Quadruped`/`moteus`, followed by a simulated companion kill with an off-cycle timeout onset
- **THEN** the loop locks clock sync, tracks live `50 Hz` policy joint targets across the `200 Hz` UDP plant, enters `McuFailsafe(CrouchSafe)` within `201 ms`, and runs the `700 ms` `P1_CROUCH_SAFE` cosine ramp toward `q_belly_rest_rad`
- **AND** the supervisor requests `TorqueOff` and disarm at `crouch_start + 700 ms`, the plant receives `TorqueOff` on the first scheduled bus cycle at or after that tick (`0–4 ms` later at `1 kHz`), and returning companion torque is refused without a fresh arm cycle

### Requirement: VirtualReflexNode active ParamBlock snapshot and arm_blockers emission
`bbsim::VirtualReflexNode` SHALL derive one active `BootParamState` from `(VehicleDomain, RcPolicy)` (`CrsfFullDuplex`, `Identity` IMU, `domain_actuator_config(domain).pwm_hz()`, `DomainGains::SEED_DEFAULTS`) for both `CommandMux::from_boot_params` execution and Wire v8 reporting, emit `CommandMux::arm_blockers` on `McuTelemetry`, and queue `McuFrame::ParamSnapshot` via the existing `1 Hz` `Hello` (keeping failure-state injection in `#[cfg(test)]` fixtures).

#### Scenario: VirtualReflexNode emits active ParamBlock gains and live arm_blockers across Loaded and test failure fixtures
- **WHEN** `VirtualReflexNode` runs across all five domains (`RcPolicy::Required` and `Optional`, stationary vs moving, disarmed vs armed) and a `#[cfg(test)]` failure fixture exercises a non-`Loaded` boot state (`CorruptUnrecovered`)
- **THEN** outbound Wire v8 bytes emit `Hello` followed by one `ParamSnapshot` carrying the node's real active `ParamBlock` / `DomainGains` (`Some` when `Loaded`, `None` when non-`Loaded`) and repeat with the existing `1 Hz` `Hello`
- **AND** `McuTelemetry.arm_blockers` matches `CommandMux::arm_blockers`, reports `ARM_BLOCKER_PARAMS_NOT_LOADED` on the non-`Loaded` fixture, and clears to `0` when armed
