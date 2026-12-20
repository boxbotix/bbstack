# Proposal: Wire v6 16-axis fixed-LE JointBus schema, 3 Mbps trunk baud, and legged P1 crouch-safe mux

Track: `design` (safety-path changes across `bbwire`, `bbcrsf`, `bbcore`, `bbnav`, and `firmware/bbpilot` per `.agents/rules/safety-path.md`, plus new requirements across five capabilities)
Addresses: #163
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the onboard computer and controller exchange sixteen-joint legged commands or telemetry at extreme joint angles:** the joint slabs stay fixed at ninety-six bytes so every full packet remains safely below the wire limit (even as metadata varints vary total length), rejecting invalid or out-of-range physical values before sending and decoding the lowest raw integer as negative full scale rather than letting variable-length encoding overflow or producing angles past full scale.
- **When a vehicle is provisioned for standard versus high-speed legged communication:** the stored board configuration chooses between the default nine-hundred-twenty-one-kilobit rate (preserving all existing stored board records) and the three-megabit legged rate on the existing flow-controlled serial link and command-line flags, rather than allowing arbitrary uncharacterized intermediate rates or adding duplicate port lists.
- **When the safety pilot toggles the posture switch on the radio:** the switch is mapped through the configurable radio channel map inside the primary switch bank and fails closed to crouched rest on radio loss even when the last received switch sample was high, rather than hard-coding a fixed channel inside the raw radio snapshot.
- **When an armed legged robot loses the onboard computer, receives a computer disarm or belly-perch command, sags below its configured active-rail voltage cutoff, or enters direct radio override without a valid stand request (including any override on a biped or a quadruped with deflected sticks):** the posture supervisor alone runs one uninterruptible seven-tenths-of-a-second damped lowering ramp to belly rest and then removes all motor power; repeated triggers, a recovered computer, or a stand request cannot restart or cancel that descent; flipping the physical radio arm switch down cuts all motor power immediately in every phase; computer disarm leaves the robot disarmed until freshly armed; moving sticks after a quadruped enters radio stand leaves the neutral stand steady; and low-voltage faults stay latched across voltage rebound until disarmed with healthy voltage on every active rail.

## Why

`bbwire` (protocol v5) and `bbcore` currently support only rigid-body `Quadcopter`, `Rover`, and `SurfaceBoat` domains with 9-channel PWM mixers. Variable-length `postcard` `[i16; 16]` encoding expands to 3 bytes/joint past `±90°`, risking `MAX_RAW_PAYLOAD_LEN` (`244 B`) overflow. Gate-1 legged bring-up (`PhoneBot` 13-DoF Biped & Quadruped) needs fixed-LE 16-axis joint slabs, `3_000_000` bps trunk provisioning, the `aux_posture_stand` RC input, `#![no_std]` `JointBus` traits, and `LeggedPostureSupervisor` enforcing `P1_CROUCH_SAFE` -> `0 W` torque-off. Because `firmware/bbpilot/src/main.rs:251` keeps outputs disarmed and no physical legged bus hardware is wired in `#163`, all verification evidence is `modelled` or `compile-checked` (not hardware-`measured`).

## What Changes

- `crates/bbwire`: bump `WIRE_PROTOCOL_VERSION` to `6`, add `VehicleDomain::{Biped, Quadruped}`, `MAX_JOINTS = 16`, fixed-LE 16-axis `LeggedJointTargets` + `BellyFlopPerch` in `CompanionMode`, and `McuFrame::JointTelemetry` (`<= 244 B` raw / `<= 256 B` COBS across `i16::MIN..=i16::MAX` with strict endpoint quantization checks).
- `crates/bbcore` & `crates/bbcrsf`: add `TrunkBaudProfile` (`BBPM` v2-compatible) + legged domain IDs in `ParamBlock`, `aux_posture_stand` switch mapping in `RcChannelMap` -> `CrsfInput`, legged `CommandMux` crouch request, and `#![no_std]` `JointBus` traits + single-owner-timed `LeggedPostureSupervisor`.
- `firmware/bbpilot`, `crates/bbnav`, `crates/bbsim`: wire provisioned trunk baud into `UART7`, keep existing `bbnav::trunk` serial builder/CLI tested on `/dev/ttyAMA3` and `/dev/ttyAMA2` at `3_000_000` bps (`RTS`/`CTS`), handle `McuFrame::JointTelemetry` and legged domains/modes across `bbnav` and `bbsim`, and update `mavlink-edge` for `0xB1` domains `0..=4` (`MAV_TYPE_GENERIC = 0` for legged) and modes `0..=5` while denying `LeggedJointTargets` on all domains and `BellyFlopPerch` on rigid domains at both `MAV_CMD_DO_SET_MODE` and MCU `CommandMux` ingress.

Out of scope: `bbdxl` `USART1` driver (`#164`), `bbmoteus` `FDCAN1` driver, 4-bar knee Jacobian, `P1_KINEMATIC_STAND` stick trim (Gate-3 M4.2), `#90` wire `ArmRequest`, and lifting `board.enforce_disarmed()`.

## Capabilities

- Modified capabilities: `wire-link`, `param-store`, `crsf-mux`, `firmware-bsp`, `mavlink-edge`.

## Impact

- Modified crates: `bbwire`, `bbcore`, `bbcrsf`, `bbnav`, `bbsim`, `firmware/bbpilot`, plus OpenSpec specs.
- Gate files touched: none (`Taskfile.yml`, `.github/workflows/`, `.agents/review-policy.json`, `.agents/hosts/` untouched).
