# Proposal: Wire v6 16-axis fixed-LE JointBus schema, 3 Mbps trunk baud, and fail-closed legged boundary

Track: `design` (safety-path changes across `bbwire`, `bbcrsf`, `bbcore`, `bbnav`, and `firmware/bbpilot` per `.agents/rules/safety-path.md`, plus new requirements across five capabilities)
Addresses: #163
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by: coby (2026-12-20) sha256:811b0e6894ce

## Decisions you are making by approving

Approving accepts Option R1 (owner-selected split from the `## Round-limit read` by the Claude architect in `design.md`, keeping Decisions 1–3 in `#163` and moving the legged posture supervisor and `JointBus` trait whole to `#164`) and the recommended option of each decision below unless you name another.

- **When the onboard computer and controller exchange sixteen-joint legged commands or telemetry at extreme joint angles:** the joint slabs stay fixed at ninety-six bytes so every full packet remains safely below the wire limit (even as metadata varints vary total length), rejecting invalid or out-of-range physical values before sending, decoding the lowest raw integer as negative full scale, and invalidating prior-boot chunk telemetry if a joint telemetry uptime regresses.
- **When a vehicle is provisioned for standard versus high-speed legged communication:** the stored board configuration chooses between the default nine-hundred-twenty-one-kilobit rate (preserving all existing stored board records) and the three-megabit legged rate on the existing flow-controlled serial link and command-line flags, while legged domain IDs (`3 = Biped`, `4 = Quadruped`) map to all-zero safe PWM outputs.
- **When the safety pilot toggles the posture switch on the radio:** the switch is mapped through the configurable radio channel map inside the primary switch bank and fails closed to false on radio loss even when the last received switch sample was high, rather than hard-coding a fixed channel inside the raw radio snapshot.
- **Until `#164` adds the first `JointBus` driver and legged posture supervisor:** both legged wire modes (`LeggedJointTargets`, `BellyFlopPerch`) are rejected as invalid on every domain at MCU `CommandMux` ingress and denied by `MAV_CMD_DO_SET_MODE` at the MAVLink edge (without mutating staged mode or disarming a launched rigid vehicle), and provisioned legged domains (`Biped`, `Quadruped`) remain strictly disarmed (`McuFailsafe(Disarm)`, all-zero PWM) in `#163`.

## Why

`bbwire` (protocol v5) currently supports only rigid-body `Quadcopter`, `Rover`, and `SurfaceBoat` domains, and variable-length `postcard` `[i16; 16]` encoding expands to 3 bytes/joint past `±90°`, risking `MAX_RAW_PAYLOAD_LEN` (`244 B`) overflow. Gate-1 legged bring-up needs fixed-LE 16-axis Wire v6 slabs, `3_000_000` bps `UART7` trunk provisioning, legged `ParamBlock` domain IDs, and the fail-closed `aux_posture_stand` RC projection. Per the owner's Option R1 ruling on `design.md` `## Round-limit read`, `#163` lands that wire, provisioning, and RC foundation while keeping legged domains strictly disarmed and transferring the `JointBus` trait and `LeggedPostureSupervisor` (`P1_CROUCH_SAFE` / `P1_KINEMATIC_STAND` / VBUS latch) whole to `#164`, where the first physical bus (`DxlUartBus`) provides a real caller and complete transition table. Because `firmware/bbpilot/src/main.rs:251` keeps outputs disarmed and no physical legged bus hardware is wired in `#163`, all verification evidence is `modelled` or `compile-checked` (not hardware-`measured`).

## What Changes

- `crates/bbwire`: bump `WIRE_PROTOCOL_VERSION` to `6`, add `VehicleDomain::{Biped, Quadruped}`, `MAX_JOINTS = 16`, fixed-LE 16-axis `LeggedJointTargets` + `BellyFlopPerch` in `CompanionMode`, and `McuFrame::JointTelemetry` (`<= 244 B` raw / `<= 256 B` COBS across `i16::MIN..=i16::MAX` with strict endpoint quantization checks) plus `McuTrunkEndpoint::encode_joint_telemetry`.
- `crates/bbcore` & `crates/bbcrsf`: add `TrunkBaudProfile` (`BBPM` v2-compatible) + legged domain IDs (`3 = Biped`, `4 = Quadruped`, PWM `all_zero_safe()`) in `ParamBlock`; add `aux_posture_stand` switch mapping in `RcChannelMap` -> `CrsfInput`; keep legged domains strictly disarmed in `CommandMux` and reject `LeggedJointTargets` and `BellyFlopPerch` as invalid on every domain at `CommandMux` ingress (preserving existing rigid-body arming and failsafe behavior).
- `firmware/bbpilot`, `crates/bbnav`, `crates/bbsim`: wire provisioned trunk baud into `UART7` keeping `bsp-lucid-h7` parity and `PE6` disarmed; keep existing `bbnav::trunk` serial builder/CLI tested on `/dev/ttyAMA3` and `/dev/ttyAMA2` at `3_000_000` bps (`RTS`/`CTS`); decode `McuFrame::JointTelemetry` (clearing `chunk_telemetry` on uptime-regression boot invalidation); update `bbnav::mavlink` for `0xB1` domains `0..=4` (`MAV_TYPE_GENERIC = 0` for legged) and modes `0..=5` while denying `MAV_CMD_DO_SET_MODE` into `LeggedJointTargets` or `BellyFlopPerch` on every domain; update `mcap_log`, `sitl`, `bbsim`, and `docs/ROADMAP.md` M2.1/M2.2 note.

Out of scope (transferred to `#164` per Option R1): `bbcore::legged`, `JointBus` trait, `LeggedPostureSupervisor`, `FailsafeAction::CrouchSafe`, `bbdxl` `USART1` driver, `bbmoteus` `FDCAN1` driver, 4-bar knee Jacobian, `P1_KINEMATIC_STAND` stick trim (Gate-3 M4.2), `#90` wire `ArmRequest`, and lifting `board.enforce_disarmed()`.

## Capabilities

- Modified capabilities: `wire-link`, `param-store`, `crsf-mux`, `firmware-bsp`, `mavlink-edge`.

## Impact

- Modified crates: `bbwire`, `bbcore`, `bbcrsf`, `bbnav`, `bbsim`, `firmware/bbpilot`, plus OpenSpec specs and `docs/ROADMAP.md`.
- Gate files touched: none (`Taskfile.yml`, `.github/workflows/`, `.agents/review-policy.json`, `.agents/hosts/` untouched).
