# Proposal: Companion one-shot ArmRequest frame and MCU stationary/clock-sync gating

Track: `design` (safety-path changes across `bbwire`, `bbcore`, `bbnav/src/trunk.rs`, and `firmware/bbpilot` per `.agents/rules/safety-path.md`, plus new requirements across three capabilities)
Addresses: #90
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the onboard computer asks an RC-optional vehicle to arm over the serial link:** the wire protocol upgrades to a new version carrying a one-shot arm request bound to the flight controller's current boot session and recent clock synchronization, and any request sent while the link is unlocked, stale, or from before a controller reboot is discarded rather than held to arm later; an older mismatched build refuses the link until both sides match.
- **When the flight controller checks whether the vehicle is still before accepting a remote arm request:** the flight controller evaluates half a second of continuous stillness from its own inertial sensor (low rotation rate, near-gravity total acceleration, and steady readings regardless of ground slope); if the vehicle is moving, vibrating, being handled, or has a missing or stalled inertial sensor, arming is refused and all motors, wheels, and thrusters stay off, while future legged vehicles stay disarmed until their joint bus adds a matching zero-joint-speed check.
- **When radio frames, companion commands, and a remote arm request arrive on the same control tick:** the flight controller applies radio frames first, then the newest companion command, then at most one pending remote arm request before stepping the safety arbiter, so a radio arm-low veto or a new non-neutral command in that tick blocks arming and keeps all actuators off; physical motor enable outputs remain locked disarmed on bench hardware until a later hardware-arming change lifts that lock.
- **When a ground station sends an arm or disarm command over the telemetry link:** those ground-station commands remain denied for now so forced in-air motor cuts stay impossible and no replayable disarm state is introduced, leaving remote arming on the companion trunk interface while architecture documents reflect what is built today.

## Why

Audit finding F16 (`#81`, `#90`) showed that the `#31` owner ruling's companion network-arm path is only half built: `CommandMux::request_network_arm` exists in `bbcore`, but `bbwire` has no arm-request frame, `firmware/bbpilot` never calls it, and both `clock_locked` and `vehicle_stationary` are caller-supplied booleans rather than MCU-checked facts, leaving RC-optional vehicles unarmable (fail-closed). On `2026-12-17` (`#90#issuecomment-7822211791`), the owner placed `#90` in M2 after `#163` and ruled to deliver `ArmRequest` in M2, evaluate `stationary` on the MCU from fresh `ImuSession` gyro/accel quietness (plus zero joint velocity when `JointBus` is active), and align `docs/ARCHITECTURE.md` §5. Because `#163` already merged Wire v6 (`4fdb17a`), `#90` bumps `bbwire` `6 -> 7`, and because `firmware/bbpilot/src/main.rs:252` keeps physical outputs disarmed, all verification evidence here is `modelled` or `compile-checked` (not hardware-`measured`).

## What Changes

- `crates/bbwire`: bump `WIRE_PROTOCOL_VERSION` to `7`, add `ArmRequestFrame { seq, mcu_session_nonce, timestamp_us }` and `CompanionFrame::ArmRequest`; verify `mcu_session_nonce == self.session_nonce` and track `last_pong_tx_mcu_us` (`is_clock_sync_recent`) in `McuTrunkEndpoint` without refreshing `CommandMux` command liveness.
- `crates/bbcore`: add pure `#![no_std]` `StationaryDetector` in `crates/bbcore/src/imu.rs` (`500 ms` continuous dwell, `<= 20 ms` sample age, `<= 0.08 rad/s` gyro, `||a||` within `±0.5 m/s²` of `g`, per-axis accel span `<= 0.5 m/s²`, fail-closed on missing/non-finite IMU); extend `bbcore::reflex::step_inputs` to run `RC -> Command -> ArmRequest -> step(now_us)`.
- `firmware/bbpilot`, `crates/bbnav`, `crates/bbsim`, docs: wire one-shot `ArmRequest`, `ImuSession`-fed `StationaryDetector`, and `trunk::is_clock_sync_recent` in `bbpilot` (keeping `PE6` disarmed and `bsp-lucid-h7` parity) and `bbsim::VirtualReflexNode`; add one-shot `encode_arm_request` and `TrunkCommandHandle::request_network_arm[_for_boot]` in `bbnav::trunk`; keep `MAV_CMD_COMPONENT_ARM_DISARM` denied with an updated `// shortcut:`; align `docs/ARCHITECTURE.md` §5, `docs/architecture/control-mux-and-protocols.md`, and canonical specs.

Out of scope: lifting `board.enforce_disarmed()`, `JointBus` / legged arming (`#164`), MAVLink `ARM_DISARM` translation (`OPEN-Q-4` / `#168`), and hardware-measured flight arming.

## Capabilities

- Modified capabilities: `wire-link`, `crsf-mux`, `firmware-bsp`.

## Impact

- Modified crates/docs: `bbwire`, `bbcore`, `bbnav`, `bbsim`, `firmware/bbpilot`, `docs/ARCHITECTURE.md`, `docs/architecture/{control-mux-and-protocols,ras-a-iop-v1.2-assessment}.md`, `openspec/specs/{wire-link,crsf-mux,firmware-bsp}/spec.md`.
- Gate files touched: none (`Taskfile.yml`, `.github/workflows/`, `.agents/review-policy.json`, `.agents/hosts/` untouched).
