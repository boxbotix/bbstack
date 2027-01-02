# Proposal: Wire v8 Read-Only `ParamSnapshot` and `CommandMux` `arm_blockers` Telemetry

Track: `design` (safety-path files `crates/bbcore/src/mux.rs`, `crates/bbwire/src/**`, `crates/bbnav/src/trunk.rs`, and `firmware/bbpilot/src/**` per `.agents/rules/safety-path.md`, plus new Requirements across five capabilities and a setup-contract preflight-table amendment)
Addresses: #229
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:ef264b48183b

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the controller reports its active configuration to the companion computer:** it projects every active parameter field into a validated read-only snapshot and omits parameter values whenever storage failed to load rather than sending fabricated defaults; zero write frames are added and vehicle arming, authority, failsafe, and actuator behavior stay unchanged.
- **When the vehicle is disarmed and checked for preflight readiness:** telemetry carries a compact blocker bitmask derived directly from the controller's existing pre-arm checks, keeping the pilot's physical disarmed switch position separate from faults and amending the setup contract to report a warning whenever a required-radio vehicle still awaits a fresh clean low radio frame after a companion disarm or configuration switch; vehicle arming, authority, failsafe, and actuator outputs stay unchanged.
- **When the controller or simulator boots, reconnects, or updates configuration:** the existing periodic session handshake queues one parameter snapshot behind clock-sync replies, coalesces coincident changes into that single pending send, stamps the active session identifier once at transmission, targets the single supported flight-controller board, and shares one active parameter state for simulator execution and reporting; physical arming and actuator outputs stay unchanged.
- **When the companion receives controller telemetry and configuration snapshots:** it exposes the session-validated snapshot and existing telemetry together through the atomic trunk observation, clears both on reboot, and records blockers on controller telemetry plus snapshots on a dedicated flight-log and read-only live stream channel without altering other channel formats; no commands are sent to the vehicle.

## Why

`bbnav` currently receives neither the MCU's active `BBPM` v2 `ParamBlock` nor `CommandMux`'s pre-arm gate blockers, and `bbsim::VirtualReflexNode` hardcodes `ParamLoadStatus::Loaded` without reporting the gains it runs (`#227` items 1a and 2). Wire v8 adds strictly read-only MCU-to-companion observability so `#230` (`PARAM_*`) and `#231` (`PREARM_CHECK` / `401` / `STATUSTEXT`) read MCU truth directly with zero duplicate store and zero arming/safety behavior change. All `#229` verification is `modelled` and `compile-checked`.

## What Changes

- `crates/bbwire`: bump `WIRE_PROTOCOL_VERSION` to `8`; add `arm_blockers: u16` and `ARM_BLOCKER_*` bits `0..=8` on `McuTelemetry`; add bounded typed `McuFrame::ParamSnapshot` (`<= 137 B` raw / `<= 150 B` COBS, 35 fields with gains pinned to § 3 indices `15..=34`); piggyback one coalesced `ParamSnapshot` send onto the existing `1 Hz` `Hello` in `McuTrunkEndpoint` (`Pong > Hello > ParamSnapshot > Telemetry`), stamping `self.session_nonce` once at TX.
- `crates/bbcore` & `docs/architecture/mavlink-0xb1-setup-contract.md`: implement `CommandMux::arm_blockers` using canonical `bbwire` constants directly (zero duplicate exports, zero mux behavior change), add `BootParamState::to_wire_snapshot` (no reverse constructor), and amend contract § 5.2 to map bit `8` (`Required`-only reachable pending clean-disarm state) to health `0` and `PREARM: clean RC disarm pending` (`31 B`, `WARNING`), clearing on clean disarm.
- `firmware/bbpilot` (`bsp-ark-h7`; `bsp-lucid-h7` removed in `b2d1211`) & `crates/bbsim`: emit `arm_blockers` and `ParamSnapshot`; back `VirtualReflexNode` execution and reporting with one active `BootParamState` (keeping fault injection in `#[cfg(test)]` fixtures).
- `crates/bbnav`: validate `ParamSnapshot` against `peer_hello.session_nonce`, invalidate it alongside telemetry on boot change, expose both through `observe_state()` (no extra handle getter or health fields), and record `arm_blockers` on `/mcu/telemetry` plus `/mcu/param_snapshot` in `.mcap` and read-only Foxglove.

Out of scope: companion-to-MCU writes or runtime `save_params_if_changed`, MAVLink `#20`–`#23` serving (`#230`), MAVLink `PREARM_CHECK`/`401`/`STATUSTEXT` (`#231`), and lifting `board.enforce_disarmed()`.

## Capabilities

- Modified capabilities: `wire-link`, `crsf-mux`, `sitl-physics`, `telemetry-mcap`, `firmware-bsp`.

## Impact

- Modified crates/docs: `bbwire`, `bbcore`, `bbsim`, `bbnav`, `bbdrv` (test fixture), `firmware/bbpilot`, `docs/architecture/mavlink-0xb1-setup-contract.md`, plus OpenSpec specs.
- Planned gate files touched by `tasks.md`: `none`.
