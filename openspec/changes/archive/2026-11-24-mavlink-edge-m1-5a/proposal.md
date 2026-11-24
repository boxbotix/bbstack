# Proposal: `mavlink-edge-m1-5a` — Clean-Room MAVLink v2 (`0xB1`) Edge Codec, Rate Scheduler & Command Translator

Track: `design` (introduces canonical `openspec/specs/mavlink-edge/spec.md` capability and defines the exported `bbnav` <-> `boxbotix/bbops` `0xB1` MAVLink v2 wire contract)
Addresses: #23 (Parent epic: #21 — Milestone `M1.5a`; cross-repo contract with `boxbotix/bbops#4`–`bbops#11`)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-11-23) sha256:0005eb60521b

## Why

`crates/bbnav/src/lib.rs:3-16` currently exposes only `soak` and `trunk` (`bbwire::WireEnvelope` COBS serial trunk in `crates/bbnav/src/trunk.rs:223-250`), while `git log -S 'mavlink'`, `'custom_mode'`, and `'LinkTier'` return empty across the repository. Meanwhile, `boxbotix/bbops` (`bbops#4`–`bbops#6`, `bbops#10`–`bbops#11`) already specifies and decodes the canonical `0xB1` MAVLink v2 (`0xFD`, MIT `minimal.xml` + `common.xml`) edge contract. Delivering a deterministic, sans-I/O MAVLink v2 edge codec, `LinkTier`-aware rate/edge-burst scheduler, and bounded inbound command translator in `crates/bbnav/src/mavlink.rs` closes `#23` (`M1.5a`) and unblocks `#24` (`M1.5b` live `:14550` multi-vehicle SITL UDP runner) without leaking MAVLink into any `#![no_std]` crate (`bbcore`, `bbwire`, `bbcrsf`, `firmware/bbpilot`).

## What Changes

- Add `crates/bbnav/src/mavlink.rs` (`crates/bbnav/src/lib.rs:3-16`) implementing clean-room MAVLink v2 (`0xFD`, MIT `minimal.xml` + `common.xml` 9-message allowlist `#0, #1, #31, #32, #33, #76, #77, #84, #253`; zero `ardupilotmega`) wire framing per `OPEN-Q-1` and lossless pack/unpack of the 32-bit `0xB1` `HEARTBEAT.custom_mode` bitfield (`[31:24] = 0xB1`, `[23:20] = LinkTier`, `[19:16] = HealthFlags`, `[15:12] = VehicleDomain`, `[11:8] = CompanionMode`, `[7:0] = ControlAuthority`).
- Add a deterministic, monotonic-`now_us` outbound telemetry scheduler emitting `#0 HEARTBEAT` (`1 Hz` + immediate out-of-band burst paired with `#253 STATUSTEXT` on any `armed` / `ControlAuthority` / `CompanionMode` / `LinkTier` / `HealthFlags` edge), `#1 SYS_STATUS` (`2 Hz` high-rate / `0.2 Hz` `MeshSupervisory` LoRa), `#31 ATTITUDE_QUATERNION` (`20 Hz` / `1 Hz` LoRa), `#32 LOCAL_POSITION_NED` (`20 Hz` / `1 Hz` LoRa), and `#33 GLOBAL_POSITION_INT` (`5 Hz` / `1 Hz` LoRa), gated on pose availability per `OPEN-Q-3`.
- Add bounded inbound validation and translation for `#0 HEARTBEAT` (GCS liveness), `#84 SET_POSITION_TARGET_LOCAL_NED` (`coordinate_frame` in `{LOCAL_NED (1), BODY_NED (8)}`, `type_mask = 0x07C7`, `BODY_NED -> LOCAL_NED` yaw rotation, `bbcore::mode_is_finite`, rejected on `MeshSupervisory`), and `#76 COMMAND_LONG -> #77 COMMAND_ACK` (`ARM_DISARM (400)`, mode switches per `OPEN-Q-2`, and `SitlLocal`-only `MAV_CMD_USER_1 (31010)` fault/current directives), while rejecting `#70 RC_CHANNELS_OVERRIDE`, `PARAM_*`, and `MISSION_*`.

## Capabilities

### New Capabilities
- `mavlink-edge`: Clean-room MAVLink v2 (`0xFD`, MIT `minimal.xml` + `common.xml`) 9-message codec, `0xB1` `HEARTBEAT.custom_mode` bitfield contract, `LinkTier`-aware outbound telemetry scheduler with instant transition bursts, and bounded inbound command translation in `bbnav`.

### Modified Capabilities
- None (`bbcore`, `bbwire`, `bbcrsf`, and `firmware/bbpilot` remain untouched and 100% MAVLink-free).

## Impact

- `crates/bbnav/src/{lib.rs,mavlink.rs}` and `THIRD_PARTY_NOTICES` (`0` new Cargo dependencies under `OPEN-Q-1` Option A; `Cargo.toml`/`crates/bbnav/Cargo.toml` touched only under Option B).
- Strictly MIT `mavlink/mavlink` (`minimal.xml` + `common.xml`) schema attribution (`PROVENANCE.md:14`); zero GPLv3 or `ardupilotmega` contamination. Closes `#23` and unblocks `#24`.
