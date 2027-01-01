# Proposal: Wire v8 Read-Only `ParamSnapshot` and `CommandMux` `arm_blockers` Telemetry

Track: `design` (safety-path files `crates/bbcore/src/mux.rs`, `crates/bbwire/src/**`, `crates/bbnav/src/trunk.rs`, and `firmware/bbpilot/src/**` per `.agents/rules/safety-path.md`, plus new Requirements across five capabilities)
Addresses: #229
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the controller reports its active configuration to the companion computer:** it sends a read-only snapshot carrying all active parameter fields and load status, omitting parameter values whenever storage failed to load rather than sending fabricated defaults; zero write frames are added and vehicle arming, authority, failsafe, and actuator behavior do not change.
- **When the vehicle is disarmed and checked for preflight readiness:** telemetry carries a compact pre-arm blocker bitmask computed directly from the same controller arm-gate checks, keeping the pilot's physical disarmed switch position on a separate bit so ground readiness distinguishes a ready vehicle from a fault; vehicle arming, authority, failsafe, and actuator outputs remain completely unchanged.
- **When the controller or simulator boots, reconnects, or updates configuration:** the shared link responder sends the parameter snapshot right after the session handshake and repeats it periodically or on change strictly behind clock-sync replies, targeting the single supported flight-controller board and reporting the simulator's real active gains; physical arming and actuator outputs stay unchanged.
- **When the companion receives controller telemetry and configuration snapshots:** it caches parameter snapshots only for the current boot session, clears them immediately on reboot, exposes blockers and snapshots atomically to companion services, and records them to flight logs and live read-only streams without breaking existing channel formats; no commands are sent to the vehicle.

## Why

The companion (`bbnav`) currently receives neither the MCU's active `BBPM` v2 `ParamBlock` nor `CommandMux`'s pre-arm gate blockers (`StationaryDetector`, `BootParamState`, neutral companion setpoint, `RcPolicy` RC health), and `bbsim::VirtualReflexNode` hardcodes `ParamLoadStatus::Loaded` without reporting the gains it runs (`#227` items 1a and 2). Wire v8 adds strictly read-only MCU-to-companion observability so `#230` (read-only `PARAM_*`) and `#231` (`SYS_STATUS` `PREARM_CHECK` / `401` / `STATUSTEXT`) read MCU truth directly with zero duplicate parameter store and zero behavior change on the arming/safety path. All verification in `#229` is `modelled` and `compile-checked` (not hardware-`measured`).

## What Changes

- `crates/bbwire`: bump `WIRE_PROTOCOL_VERSION` to `8`; add `arm_blockers: u16` and `ARM_BLOCKER_*` constants to `McuTelemetry`; add bounded `McuFrame::ParamSnapshot` (`<= 137 B` raw / `<= 150 B` COBS) with encode/decode validity checks; schedule `ParamSnapshot` (`Pong > Hello > ParamSnapshot > Telemetry`) in `McuTrunkEndpoint`.
- `crates/bbcore`: add drift-free `CommandMux::arm_blockers(now_us, vehicle_stationary)` sharing internal predicates with `update_crsf` and `request_network_arm_at` (zero arming/failsafe behavior change), plus `BootParamState::to_wire_snapshot` and `ParamBlock::from_wire_snapshot`.
- `firmware/bbpilot` (`bsp-ark-h7`; `bsp-lucid-h7` was removed in `b2d1211`) & `crates/bbsim`: emit `arm_blockers` on `McuTelemetry` and `McuFrame::ParamSnapshot` after `Hello` and at `1 Hz` / on change; back `VirtualReflexNode` with a real `BootParamState` reporting its actual `ParamBlock` / `DomainGains`.
- `crates/bbnav`: session-validate (`HelloFrame.session_nonce`) and cache `ParamSnapshot` per boot session in `CompanionTrunkCore`, expose `param_snapshot` and `arm_blockers` on `TrunkStateObservation` / `TrunkHealthSnapshot`, and record additive `arm_blockers` fields plus `/mcu/param_snapshot` in `.mcap` and read-only Foxglove.

Out of scope: companion-to-MCU parameter write RPCs or runtime `save_params_if_changed`, MAVLink `#20`–`#23` serving (`#230`), MAVLink `PREARM_CHECK` / `401` / `STATUSTEXT` (`#231`), and lifting `board.enforce_disarmed()`.

## Capabilities

- Modified capabilities: `wire-link`, `crsf-mux`, `sitl-physics`, `telemetry-mcap`, `firmware-bsp`.

## Impact

- Modified crates: `bbwire`, `bbcore`, `bbsim`, `bbnav`, `bbdrv` (test fixture), `firmware/bbpilot`, plus OpenSpec specs.
- Planned gate files touched by `tasks.md`: `none`.
