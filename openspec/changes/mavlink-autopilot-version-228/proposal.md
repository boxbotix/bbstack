# Proposal: Serve `#148 AUTOPILOT_VERSION` via `MAV_CMD_REQUEST_MESSAGE (512)` from MCU `HelloFrame` Build Identity

Track: `design` (adds a `mavlink-edge` Requirement and extends `EdgeStateInput` public surface for live `#148 AUTOPILOT_VERSION` discovery)
Addresses: #228
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a ground station requests vehicle firmware and capability details:** the companion validates the message request and extra parameters strictly, replies with the version report only for the supported version-discovery request (including signed network requests regardless of the start-command clock window), denies malformed or broadcast-addressed requests and untrusted network requests, and rejects unimplemented or deprecated requests as unsupported.
- **Before and after the flight controller sends its startup identity frame:** the companion reports an all-zero firmware custom version until that identity arrives, populates it immediately from the controller's live build identity once received without modifying the trunk safety core, and clears or updates it automatically across controller reboots.
- **When a bench vehicle has not yet confirmed its loaded vehicle type:** the companion keeps denying version-discovery requests until the current boot confirms the vehicle type so a legged vehicle never advertises unsupported velocity-setpoint capabilities from a placeholder type, while simulated vehicles whose type is fixed at startup answer immediately both before and after the controller identity arrives.

## Why

Slice 1 (`#227`, PR `#232`) bound the `0xB1` vehicle setup wire contract (`docs/architecture/mavlink-0xb1-setup-contract.md`) and sans-I/O `#148 AUTOPILOT_VERSION` codecs so `boxbotix/bbops#202` can discover firmware/companion versions and genuinely implemented protocol capabilities. `bbnav::trunk` already captures `HelloFrame.build_id` in `TrunkHealthSnapshot.peer_build_id`, so `#228` plumbs that identity into `EdgeStateInput` and serves `#148 AUTOPILOT_VERSION` via `MAV_CMD_REQUEST_MESSAGE (512)` with zero `bbwire` or `trunk.rs` changes. All `#228` verification is `modelled` and `compile-checked`.

## What Changes

- `crates/bbnav/src/mavlink.rs`: add `mcu_build_id: Option<u64>` to `EdgeStateInput` and `latest_mcu_build_id` + `set_mcu_build_id` on `MavlinkEdgeAdapter`; implement `MAV_CMD_REQUEST_MESSAGE (512)` for `param1 == 148.0` (`#77 ACCEPTED` + `#148 AUTOPILOT_VERSION` with workspace/companion versions, `flight_custom_version` from `mcu_build_id`, `middleware_custom_version` from `bbwire::WIRE_BUILD_ID`, and implemented-only capabilities omitting `PARAM_ENCODE_C_CAST` until `#230`), query-exempt valid `512(148.0)` from the `NetworkSigned` `5 s` start clock bound/watermark, reject unsupported/deprecated IDs (`#300`, etc.) with `UNSUPPORTED` and malformed/broadcast/untrusted requests with `DENIED`, and keep `#300` excluded at the decoder and `519` unsupported on `#76`.
- `crates/bbnav/src/{mavlink_udp.rs,sitl.rs,bblink_ipc.rs}`: plumb `peer_build_id` into `EdgeStateInput` across `DirectBench`, `SitlLocal`, and `bblink_ipc`, sync `set_mcu_build_id` on `EdgeVehicle` inbound/boot sync, and keep `DirectBench`'s pre-confirmation boot gate intact.
- `docs/architecture/mavlink-0xb1-setup-contract.md` & tests (`crates/bbnav/src/{mavlink.rs,mavlink_udp.rs}`, `crates/bbnav/tests/{sitl_udp.rs,trunk_mavlink_udp.rs}`): promote `#228` `512` parameter-validation rules from § 6 provisional to § 4 binding and add unit, mutation, and live loopback UDP tests.

## Capabilities

- Modified capabilities: `mavlink-edge`.

## Impact

- Modified files: `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/mavlink_udp.rs`, `crates/bbnav/src/sitl.rs`, `crates/bbnav/src/bblink_ipc.rs`, `crates/bbnav/tests/sitl_udp.rs`, `crates/bbnav/tests/trunk_mavlink_udp.rs`, `docs/architecture/mavlink-0xb1-setup-contract.md`, `openspec/specs/mavlink-edge/spec.md` (at archive).
- Planned gate files touched by `tasks.md`: `none`.
