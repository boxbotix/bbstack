# Proposal: MuJoCo external multibody JointBus stepper bridge onto VirtualReflexNode

Track: `design` (adds new spec Requirements to `sitl-physics` and exported public `JointBus` plant, actuator model, and lockstep UDP stepper APIs in `bbsim`; zero safety-path or gate files modified)
Addresses: #167
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:3957e62400e7

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the simulated microcontroller drives a legged robot at two hundred hertz:** the virtual reflex node writes each command, advances the attached plant for torso inertial state, and reads joint state through the single existing joint-bus interface; on any failure it drops pending joint transmission, marks the inertial sensor unreadable, and supplies empty telemetry so an active robot latches low voltage on the next tick and starts a locked crouch from its last commanded positions rather than guaranteeing an immediate torque cut at a disconnected peer.
- **When simulated actuators model either serial servos or high-rate motor drives:** serial-servo mode quantizes target angles to single-turn servo steps, zeroes velocity, torque feedforward, and gains on the wire, and reports zero torque feedback using fixed runner servo limits, whereas motor-drive mode uses fixed runner base stiffness, damping, and torque bounds with high-rate internal impedance stepping and reports applied torque and dual rail voltage without sending tuning parameters on the wire.
- **When an external multibody physics engine steps in lockstep with the simulator:** the bridge exchanges packed fixed-size checksummed binary datagrams strictly over local loopback networking with explicit sequence and simulated-time verification, reusing the workspace checksum crate in production and keeping zero C or Python build requirements in the workspace test suite.
- **When automated workspace tests verify simulated joint tracking and companion loss:** a dedicated integration test runs the fifty-hertz neural policy over the companion link into the virtual reflex node and loopback stepper across both actuator models, then cuts the companion link—including an off-cycle timeout—to confirm the supervisor requests torque-off and disarm at crouch completion and the plant receives torque-off on the next scheduled bus cycle, while leaving the command-line pseudo-terminal runner unchanged.

## Why

`crates/bbsim` intentionally models only single-rigid-body Quadcopter, Rover, and SurfaceBoat dynamics and should not re-implement articulated multi-contact physics in Rust. Now that `#164` landed `bbcore::legged` (`JointBus`, `LeggedPostureSupervisor`, `step_inputs_with_legged`) and `#165` landed `bbpolicy` + `bbnav::PolicySupervisor`, `VirtualReflexNode` needs a `200 Hz` `JointBus` plant seam (`XL430` and `moteus` conventions) and a deterministic lockstep loopback UDP bridge for an external `MuJoCo` / `MJX` runner, backed by simulated joint-tracking and companion-loss tests with zero C/Python build dependencies. All verification evidence is `modelled` or `compile-checked` (no physical robot hardware, walking, or contact dynamics).

## What Changes

- `crates/bbsim`: add `joint_plant.rs` (`JointPlant: bbcore::JointBus`, `PlantImuState`, `JointPlantError`, `ActuatorModel::{Xl430PositionServo, MoteusFocImpedance}`, deterministic runner actuator fixture), add `mujoco_udp.rs` (packed fixed-LE `357 B` / `300 B` `crc::CRC_32_ISCSI` lockstep loopback-only UDP contract with exact offsets and `sim_time_us` validation + `UdpJointPlant`), wire `VirtualReflexNode::with_joint_plant` (`200 Hz` `write_command -> step_plant -> read_telemetry` cycle + `McuFrame::JointTelemetry` TX), and reuse workspace `bbdxl` and `crc`.
- `crates/bbnav`: add `tests/mujoco_jointbus.rs` verifying simulated joint tracking and companion-loss recovery (`50 Hz` `bbpolicy` `mlp_4dof.onnx` + `PolicySupervisor` -> `bbwire` -> `VirtualReflexNode` `1 kHz` mux + `200 Hz` `JointBus` over loopback UDP mock runner -> off-cycle companion kill -> `P1_CROUCH_SAFE` `700 ms` ramp -> supervisor `TorqueOff` + disarm and `0–4 ms` bus-cycle delivery).

## Capabilities

- Modified capability: `sitl-physics`.

## Impact

- Modified/added crates & files: `crates/bbsim/{Cargo.toml,src/{lib.rs,reflex_node.rs,joint_plant.rs,mujoco_udp.rs}}`, `crates/bbnav/tests/mujoco_jointbus.rs`, `openspec/specs/sitl-physics/spec.md`.
- Safety-path files modified: none (`bbcore`, `bbwire`, `bbcrsf`, `bbdxl`, `bbnav/src/trunk.rs`, and `firmware/bbpilot` stay untouched).
- Planned gate files touched: none.
