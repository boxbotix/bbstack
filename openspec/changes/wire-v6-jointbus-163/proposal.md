# Proposal: Wire v6 16-axis fixed-LE JointBus schema, 3 Mbps trunk baud, and legged P1 crouch-safe mux

Track: `design` (safety-path changes across `bbwire`, `bbcrsf`, `bbcore`, `bbnav`, and `firmware/bbpilot` per `.agents/rules/safety-path.md`, plus new requirements across four capabilities)
Addresses: #163
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the onboard computer and controller exchange sixteen-joint legged commands or telemetry at extreme joint angles:** every frame uses fixed two-byte little-endian joint slabs so packet length stays constant and safely below the wire limit at all angles, rejecting invalid numbers before sending rather than letting variable-length encoding overflow or silently zeroing bad targets.
- **When a vehicle is provisioned for standard versus high-speed legged communication:** the stored board configuration chooses between the default nine-hundred-twenty-one-kilobit rate (preserving all existing stored board records) and the three-megabit legged rate on the hardware flow-controlled link, rather than allowing arbitrary uncharacterized intermediate rates.
- **When the safety pilot toggles the posture switch on the radio:** the switch is mapped through the configurable radio channel map inside the primary switch bank and fails closed to crouched rest whenever the radio link is lost, rather than hard-coding a fixed channel inside the raw radio snapshot.
- **When an armed legged robot loses the onboard computer, receives a computer disarm or belly-perch command, sags below its configured power-rail cutoff on any active rail, or enters direct radio override without the stand switch (or any direct override on a biped):** the robot smoothly lowers over seven tenths of a second with high damping to its belly rest posture and then removes all motor power, latching low-voltage faults until disarmed with healthy voltage; flipping the physical radio arm switch down cuts all motor power immediately with no ramp, and arming without radio override refuses raw joint targets until a neutral posture command is active.

## Why

`bbwire` (protocol v5) and `bbcore` currently support only rigid-body `Quadcopter`, `Rover`, and `SurfaceBoat` domains with 9-channel PWM mixers. Variable-length `postcard` `[i16; 16]` encoding expands to 3 bytes/joint past `±90°`, risking `MAX_RAW_PAYLOAD_LEN` (`244 B`) overflow and variable jitter. Gate-1 legged bring-up (`PhoneBot` 13-DoF Biped & Quadruped) needs fixed-size 16-axis wire framing, `3_000_000` bps trunk provisioning, the `aux_posture_stand` RC input, `#![no_std]` `JointBus` traits, and `LeggedPostureSupervisor` enforcing `P1_CROUCH_SAFE` -> `0 W` torque-off. Because `firmware/bbpilot/src/main.rs:251` keeps outputs disarmed and no physical legged bus hardware is wired in `#163`, all verification evidence is `modelled` or `compile-checked` (not hardware-`measured`).

## What Changes

- `crates/bbwire`: bump `WIRE_PROTOCOL_VERSION` to `6`, add `VehicleDomain::{Biped, Quadruped}`, `MAX_JOINTS = 16`, fixed-LE 16-axis `LeggedJointTargets` + `BellyFlopPerch` in `CompanionMode`, and `McuFrame::JointTelemetry` (`<= 244 B` raw / `<= 256 B` COBS across `i16::MIN..=i16::MAX` against the bitwise `CRC-32C` + COBS oracle).
- `crates/bbcore` & `crates/bbcrsf`: add `TrunkBaudProfile` (`BBPM` v2-compatible) + legged domain IDs in `ParamBlock`, `aux_posture_stand` switch mapping in `RcChannelMap` -> `CrsfInput`, legged `CommandMux` `FailsafeAction::CrouchSafe`, and `#![no_std]` `JointBus` traits + `LeggedPostureSupervisor`.
- `firmware/bbpilot`, `crates/bbnav`, `crates/bbsim`: wire provisioned trunk baud into `UART7` and `bbnav::trunk` (`/dev/ttyAMA3` or `/dev/ttyAMA2` w/ `CTS`/`RTS`), handle `McuFrame::JointTelemetry` and legged domains/modes cleanly across `bbnav` (`trunk`, `mavlink`, `mcap_log`) and `bbsim`.

Out of scope: `bbdxl` `USART1` driver (`#164`), `bbmoteus` `FDCAN1` driver, 4-bar knee Jacobian, `P1_KINEMATIC_STAND` stick trim (Gate-3 M4.2), `#90` wire `ArmRequest`, and lifting `board.enforce_disarmed()`.

## Capabilities

- Modified capabilities: `wire-link`, `param-store`, `crsf-mux`, `firmware-bsp`.

## Impact

- Modified crates: `bbwire`, `bbcore`, `bbcrsf`, `bbnav`, `bbsim`, `firmware/bbpilot`, plus OpenSpec specs.
- Gate files touched: none (`Taskfile.yml`, `.github/workflows/`, `.agents/review-policy.json`, `.agents/hosts/` untouched).
