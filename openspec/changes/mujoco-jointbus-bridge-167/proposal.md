# Proposal: MuJoCo external multibody JointBus stepper bridge onto VirtualReflexNode

Track: `design` (adds new spec Requirements to `sitl-physics` and exported public `JointBus` plant, actuator model, and lockstep UDP stepper APIs in `bbsim`; zero safety-path or gate files modified)
Addresses: #167
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the simulated microcontroller drives a legged robot at two hundred hertz:** the virtual reflex node couples to a pluggable joint-bus plant that supplies live joint states and torso motion back onto the companion wire alongside the existing rigid-body simulator, failing closed to zero voltage and an unreadable inertial sensor whenever the plant faults.
- **When simulated actuators model either serial servos or high-rate motor drives:** serial-servo mode ignores torque feedforward and velocity setpoints, quantizes target angles to single-turn servo steps, and reports zero torque feedback just like the real serial driver, whereas motor-drive mode evaluates high-rate internal stiffness, damping, and feedforward torque impedance and reports applied torque and dual power-rail voltage.
- **When an external multibody physics engine steps in lockstep with the simulator:** the bridge exchanges fixed-size binary checksummed packets strictly over local loopback networking with explicit sequence tracking and bounded step timeouts, rejecting non-loopback addresses, corrupt packets, and non-finite states while keeping zero C or Python build requirements in the workspace test suite.
- **When automated workspace tests verify closed-loop legged walking and companion failure:** a dedicated integration test runs the fifty-hertz neural policy over the real companion link into the virtual reflex node and loopback stepper across both actuator models, then cuts the companion link to verify the smooth crouch descent into zero-power disarm while leaving the command-line pseudo-terminal runner unchanged.

## Why

`crates/bbsim` intentionally models only single-rigid-body Quadcopter, Rover, and SurfaceBoat dynamics and should not re-implement articulated multi-contact physics in Rust. Now that `#164` landed `bbcore::legged` (`JointBus`, `LeggedPostureSupervisor`, `step_inputs_with_legged`) and `#165` landed `bbpolicy` + `bbnav::PolicySupervisor`, `VirtualReflexNode` needs a `200 Hz` `JointBus` plant seam (`XL430` and `moteus` models) and a deterministic lockstep loopback UDP bridge for an external `MuJoCo` / `MJX` runner, proven end-to-end by a closed-loop `bbpolicy -> bbwire -> VirtualReflexNode` test with zero C/Python build dependencies. All verification evidence is `modelled` or `compile-checked` (no physical robot hardware).

## What Changes

- `crates/bbsim`: add `joint_plant.rs` (`JointPlant: bbcore::JointBus`, `PlantImuState`, `ActuatorModel::{Xl430PositionServo, MoteusFocImpedance}`, deterministic in-process `LocalJointPlant`), add `mujoco_udp.rs` (fixed-LE `360 B`/`300 B` `CRC-32C` lockstep loopback-only UDP stepper contract `UdpJointPlant`), wire `VirtualReflexNode::with_joint_plant` (`200 Hz` bus cycle + `McuFrame::JointTelemetry` TX + plant IMU feed + fail-closed fault handling), and depend on workspace `bbdxl` for exact `XL430` tick quantization.
- `crates/bbnav`: add `tests/mujoco_jointbus.rs` closed-loop integration test (`50 Hz` `bbpolicy` `mlp_4dof.onnx` + `PolicySupervisor` -> `bbwire` -> `VirtualReflexNode` `1 kHz` mux + `200 Hz` `JointBus` over loopback UDP mock `MuJoCo` runner -> simulated companion kill -> `P1_CROUCH_SAFE` `700 ms` cosine ramp -> `TorqueOff` + disarm).

## Capabilities

- Modified capability: `sitl-physics`.

## Impact

- Modified/added crates & files: `crates/bbsim/{Cargo.toml,src/{lib.rs,reflex_node.rs,joint_plant.rs,mujoco_udp.rs}}`, `crates/bbnav/tests/mujoco_jointbus.rs`, `openspec/specs/sitl-physics/spec.md`.
- Safety-path files modified: none (`bbcore`, `bbwire`, `bbcrsf`, `bbdxl`, `bbnav/src/trunk.rs`, and `firmware/bbpilot` stay untouched).
- Planned gate files touched: none.
