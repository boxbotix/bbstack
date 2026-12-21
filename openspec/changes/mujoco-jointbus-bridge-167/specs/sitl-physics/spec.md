## ADDED Requirements

### Requirement: `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
`bbsim::VirtualReflexNode` SHALL support attaching a `JointPlant` (extending `bbcore::JointBus`) with a domain-matched `LeggedSupervisorConfig`, feeding `StationaryDetector` and `250 Hz` `McuTelemetry` from plant base IMU state, stepping the plant at `200 Hz` (every fifth `1 kHz` tick, clamped to `MAX_TOTAL_STEP_US`), queuing `McuFrame::JointTelemetry` after `Pong`/`Hello`/`McuTelemetry`, and failing closed on plant or quantization errors without altering rigid constructors.

#### Scenario: `200 Hz` `JointBus` plant drives live `JointTelemetry`, base IMU, and fail-closed fault handling
- **WHEN** a legged `VirtualReflexNode::with_joint_plant` steps at `1 kHz` with a healthy plant, and separately encounters a plant step error or non-finite feedback while armed
- **THEN** the node dispatches `JointBusCommand` and queues `McuFrame::JointTelemetry` every fifth tick (`200 Hz`) while preserving `Pong` and `Hello` TX priority
- **AND** it propagates finite plant attitude and IMU samples into `McuTelemetry` and `StationaryDetector`, while resetting `joint_telemetry` to `JointBusTelemetry::empty()` (`vbus_mv = [0, 0]`) and IMU `read_ok = false` on plant errors

### Requirement: `XL430` position-servo and `moteus` `30 kHz` FOC PD+torque impedance actuator models (`bbsim::joint_plant`)
`bbsim` SHALL provide validated `ActuatorModel::{Xl430PositionServo, MoteusFocImpedance}` and pure-Rust `LocalJointPlant`: `XL430` SHALL quantize target angles via `bbdxl` 12-bit ticks, ignore `vel_rad_s`/`tau_ff_nm`/gain scales, fail closed to `TorqueOff` on invalid goals, and report `trq_nm = [0.0; 16]`; `moteus` SHALL run `30 kHz` FOC PD+torque substeps clamped to `±max_torque_nm` (`0.0` in `TorqueOff`) and report applied `trq_nm` and dual-rail `vbus_mv`.

#### Scenario: `XL430` ignores torque feedforward and reports zero torque while `moteus` tracks `30 kHz` impedance and torque feedback
- **WHEN** `LocalJointPlant` steps `Xl430PositionServo` and `MoteusFocImpedance` across `ImpedanceControl` commands carrying non-zero `pos_rad`, `vel_rad_s`, `tau_ff_nm`, and `kp_scale`/`kd_scale`, out-of-range `XL430` goals, and `TorqueOff`
- **THEN** `XL430` tracks the `bbdxl`-quantized angle identically regardless of `tau_ff_nm`/`vel_rad_s`, reports `0.0` torque, and cuts torque on unrepresentable goals or `TorqueOff`
- **AND** `moteus` converges stably across `30 kHz` inner substeps, honors `tau_ff_nm` and gain scaling within `±max_torque_nm`, reports applied torque under load, and drops torque to `0.0` in `TorqueOff`

### Requirement: Deterministic lockstep loopback-UDP external `MuJoCo` stepper bridge and closed-loop `bbpolicy` verification
`bbsim` SHALL provide a loopback-only fixed-LE binary `CRC-32C` lockstep UDP stepper (`360 B` `BBMJ` request / `300 B` `BBMR` response, monotonic `step_seq`, bounded `step_timeout`, `XL430` sanitization and zero-torque projection, fail-closed rejection of non-loopback/corrupt/invalid replies) with zero C/Python build deps, verified by a closed-loop test driving `50 Hz` `bbpolicy` -> `bbwire` -> `VirtualReflexNode` (`1 kHz` mux + `200 Hz` `JointBus` + `P1_CROUCH_SAFE` ramp on companion kill).

#### Scenario: Lockstep UDP wire parity and fail-closed rejection of malformed, non-loopback, or timed-out replies
- **WHEN** `StepRequest` (`360 B`) and `StepResponse` (`300 B`) are checked against an independent bitwise `CRC-32C` and byte-offset oracle
- **AND** non-loopback binds/peers, bad CRCs, wrong-peer or future-seq packets, timeouts, and non-finite, degenerate-quat, or out-of-range replies are injected into `UdpJointPlant`
- **THEN** wire bytes match the independent oracle and every malformed, non-loopback, timed-out, or invalid reply fails closed with `JointPlantError`

#### Scenario: Closed-loop `50 Hz` `bbpolicy` drives `VirtualReflexNode` over loopback UDP and completes `P1_CROUCH_SAFE` on companion kill
- **WHEN** `50 Hz` `bbpolicy::PolicyRunner` (`mlp_4dof.onnx`) and `bbnav::PolicySupervisor` drive `VirtualReflexNode` over `tokio::io::duplex` and loopback UDP for `Biped`/`XL430` and `Quadruped`/`moteus`, followed by a simulated companion kill
- **THEN** the loop locks clock sync, tracks live `50 Hz` policy joint targets across the `200 Hz` UDP plant, and enters `McuFailsafe(CrouchSafe)` within `201 ms` of companion kill
- **AND** the `700 ms` `P1_CROUCH_SAFE` cosine ramp converges toward `q_belly_rest_rad`, cuts to `TorqueOff (0 W)` and disarms at `700 ms`, and refuses returning companion torque without a fresh arm cycle
