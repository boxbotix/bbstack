# Proposal: 50 Hz tract-onnx true-joint-space policy runner and legged target producer

Track: `design` (modifies safety-path `crates/bbnav/src/trunk.rs` per `.agents/rules/safety-path.md`, adds new capability `policy-runner`, and extends `wire-link` and `telemetry-mcap`)
Addresses: #165
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a legged locomotion model reads inertial and joint feedback from the robot:** only the configured active joints are packed in ascending joint order rather than forcing unused dummy slots, and each model configuration explicitly states whether its body axes follow downward or upward vertical orientation so sign flips never happen silently; if any attitude, angular rate, twist, or joint reading is missing or invalid, the policy refuses to run for that cycle.
- **When a locomotion model is loaded and produces joint commands:** the model's input and output dimensions are checked against the active joints at startup before control begins, valid outputs are clipped and scaled around default standing angles within configured safe joint limits with configured stiffness and damping scales, and any invalid model output or out-of-range target is rejected without sending commands to the robot.
- **When inertial feedback, joint feedback, link health, or model outputs fail during walking:** the companion immediately stops sending new joint target commands and resets its stored prior action instead of forcing an abrupt disarm or lay-down frame, so a brief single-tick hiccup can recover cleanly while sustained telemetry loss or faults trigger the controller's built-in failsafe within two hundred milliseconds (staying strictly disarmed until legged posture control lands, and entering a controlled crouch-to-rest thereafter); starting the trunk without policy flags stays passive and never competes with bench hold or ground-station command producers.
- **When recording flight logs or streaming live views during policy runs:** policy observations and policy actions flow through the existing non-blocking telemetry tap into two self-describing channels alongside existing telemetry, preserving counted drop-oldest behavior so slow disks or viewers can never delay the fifty-hertz control loop.

## Why

`crates/bbnav` has no pure-Rust inference runtime to run `50 Hz` (`20 ms`) `MuJoCo MJX` `.onnx` locomotion policies against `200 Hz` upward IMU and Wire v6 `McuFrame::JointTelemetry` frames (`#163`), nor `.mcap`/Foxglove visibility into policy observations, actions, and fail-closed rejections. All `#165` verification is `modelled` or `compile-checked` (zero hardware measurements; legged domains stay strictly disarmed in `bbcore::CommandMux` until `#164` lands).

## What Changes

- Create `crates/bbpolicy` (`std` Rust, `#![forbid(unsafe_code)]`, `tract-onnx`, Apache-2.0 OR MIT per `PROVENANCE.md`) with validated `PolicyConfig`, finite-checked true-joint-space observation assembly (`projected_gravity`, `body_rates`, commanded twist, `q - q_default`, `dq`, `prev_action` over `active_mask`), `tract-onnx` inference, action clipping, and `LeggedJointTargets` packing.
- Extend `crates/bbnav/src/trunk.rs` so `TrunkStateObservation` atomically carries `joint_telemetry` with its companion receive timestamp (cleared on boot invalidation) and `TrunkTapEvent` carries non-blocking policy observation and action records; add `crates/bbnav/src/policy.rs` (`50 Hz` runner staging `CompanionMode::LeggedJointTargets` with `boot_session_epoch` binding, `300 ms` twist deadman, and fail-closed command clearing) plus opt-in `bbnav trunk --policy-onnx <path> --policy-config <path>`.
- Extend `crates/bbnav/src/mcap_log.rs` with `/policy/observation` and `/policy/action` JSON + `jsonschema` channels across `.mcap` and Foxglove WebSocket.
- Add deterministic golden-tensor parity tests against a checked-in `.onnx` fixture using an independent Rust reference forward pass, plus scoped `cargo mutants` on observation assembly and clamping.

Out of scope: modifying `bbcore::CommandMux` or `firmware/bbpilot`, `#164` `DxlUartBus`/`P1_CROUCH_SAFE`, `#167` `MuJoCo` `bbsim` bridge, and `#168` `bblink` HaLow teleop wiring.

## Capabilities

- New capability: `policy-runner`
- Modified capabilities: `wire-link`, `telemetry-mcap`

## Impact

- New crate: `crates/bbpolicy` (added to root `Cargo.toml` workspace members).
- Modified crates: `crates/bbnav` (`Cargo.toml`, `src/lib.rs`, `src/main.rs`, `src/trunk.rs`, `src/mcap_log.rs`, new `src/policy.rs`).
- Gate files touched: none (`Taskfile.yml`, `.github/workflows/`, `.agents/review-policy.json`, `.agents/hosts/` untouched).
