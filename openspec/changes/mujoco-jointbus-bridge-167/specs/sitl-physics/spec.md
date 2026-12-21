## ADDED Requirements

### Requirement: `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
`bbsim::VirtualReflexNode` SHALL support attaching a `JointPlant` (`bbcore::JointBus`) with a domain-matched `LeggedSupervisorConfig`, writing commands, advancing the plant for base IMU state, and reading joints solely via `JointBus::read_telemetry` every fifth `1 kHz` tick (`200 Hz`, clamped to `MAX_TOTAL_STEP_US`), queuing `JointTelemetry` after `Pong`/`Hello`/`McuTelemetry`, and on failure discarding joint TX, marking IMU unreadable, and supplying empty telemetry.

#### Scenario: `200 Hz` `JointBus` plant drives live `JointTelemetry`, base IMU, and post-failure locked crouch
- **WHEN** a legged `VirtualReflexNode::with_joint_plant` steps at `1 kHz` with a healthy plant, and separately encounters a plant step/read failure while `CompanionActive` vs `ArmedIdle`
- **THEN** every fifth tick writes the command, advances the plant for base IMU state, reads joints through `JointBus::read_telemetry`, and queues `McuFrame::JointTelemetry` after `Pong`/`Hello`/`McuTelemetry`
- **AND** any failure discards pending joint TX, marks IMU unreadable, and supplies `JointBusTelemetry::empty()` (`vbus_mv = [0, 0]`), so `CompanionActive` latches low VBUS on the next tick and starts a locked crouch from `last_commanded_pos` while `ArmedIdle` disarms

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
