# Proposal: 50 Hz tract-onnx true-joint-space policy runner and legged target producer

Track: `design` (modifies safety-path `crates/bbnav/src/trunk.rs` per `.agents/rules/safety-path.md`, adds new capability `policy-runner`, and extends `wire-link` and `telemetry-mcap`)
Addresses: #165
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:6a63238b0807

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a legged locomotion model reads inertial, twist, and joint feedback from the robot:** only the configured active joints are packed in ascending joint order rather than dummy slots, and attitude gravity, angular rates, and commanded motion convert once into one fixed upward-vertical model orientation while joint coordinates stay in true joint space; an absent or expired motion command defaults to zero commanded motion, whereas any invalid attitude, angular rate, supplied motion command, or joint reading refuses that cycle.
- **When a locomotion model is loaded and produces joint commands:** input and output tensor shapes are verified against the active joints at startup, any invalid observation, raw model output, or scaled target is rejected before clipping or limiting, finite actions are clipped, finite targets are clamped to configured safe joint limits with configured stiffness and damping scales, and stored prior actions update only on a fully valid step.
- **When feedback becomes stale, inference runs past the fifty-millisecond feedback budget, a fault occurs, or the controller reboots:** the companion clears its staged command and zeroes prior-action history so no new joint targets are staged, while noting that clearing staging cannot recall a frame already taken by the serial writer; legged domains remain strictly disarmed under the current controller until future legged posture control lands, and starting the trunk without policy flags stays passive without competing against bench hold or ground-station command producers.
- **When recording flight logs or streaming live views during policy runs:** policy observations and policy actions publish through the existing non-blocking telemetry tap into two self-describing channels with monotonic timestamps, nullable invalid floats, rejection reasons, and shared drop accounting, doing zero recording work when the tap is disabled.

## Why

`crates/bbnav` has no pure-Rust inference runtime to run `50 Hz` (`20 ms`) `MuJoCo MJX` `.onnx` locomotion policies against `200 Hz` upward IMU and Wire v6 `McuFrame::JointTelemetry` frames (`#163`), nor `.mcap`/Foxglove visibility into policy observations, actions, and fail-closed rejections. All `#165` verification is `modelled` or `compile-checked` (zero hardware measurements; legged domains remain strictly disarmed in `bbcore::CommandMux` until `#164` lands).

## What Changes

- Create `crates/bbpolicy` (`std` Rust, `#![forbid(unsafe_code)]`, `tract-onnx`, Apache-2.0 OR MIT per `PROVENANCE.md`) with validated `PolicyConfig`, one documented MJX-facing FLU observation convention (single `(+x, -y, -z)` conversion of projected FRD gravity, gyro, and twist; true joint space unchanged), `tract-onnx` inference, pre-clamp non-finite rejection (observations, raw outputs, scaled targets), finite joint-limit clamping, and `LeggedJointTargets` packing.
- Extend `crates/bbnav/src/trunk.rs` so `TrunkStateObservation` atomically exposes `joint_telemetry` with its companion receive timestamp (cleared on boot invalidation) and `TrunkTapEvent` publishes policy observation and action records with zero work when disabled; add `crates/bbnav/src/policy.rs` (`50 Hz` supervisor enforcing a fixed `50 ms` combined feedback budget at entry and staging, direct optional stamped twist per tick with `300 ms` zero-twist deadman, and `boot_session_epoch`/source-time binding) plus opt-in `bbnav trunk --policy-onnx <path> --policy-config <path>`.
- Extend `crates/bbnav/src/mcap_log.rs` with `/policy/observation` and `/policy/action` JSON + `jsonschema` channels across `.mcap` and Foxglove WebSocket.
- Add deterministic golden-tensor parity tests against a checked-in `.onnx` fixture using an independent Rust reference forward pass (level/tilted poses, signed twist, finite overflow vs finite saturation), split-age/delayed-inference duplex tests, and scoped `cargo mutants` on observation assembly and clamping.

Out of scope: modifying `bbcore::CommandMux` or `firmware/bbpilot`, `#164` `DxlUartBus`/`P1_CROUCH_SAFE`, `#167` `MuJoCo` `bbsim` bridge, and `#168` `bblink` HaLow teleop wiring.

## Capabilities

- New capability: `policy-runner`
- Modified capabilities: `wire-link`, `telemetry-mcap`

## Impact

- New crate: `crates/bbpolicy` (added to root `Cargo.toml` workspace members).
- Modified crates: `crates/bbnav` (`Cargo.toml`, `src/lib.rs`, `src/main.rs`, `src/trunk.rs`, `src/mcap_log.rs`, new `src/policy.rs`).
- Gate files touched: none.
