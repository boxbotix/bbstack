# Proposal: `0xB1` Waypoint Mission Wire Contract and Sans-I/O `MISSION_*` Codecs (Slice 1)

Track: `design` (modifies and adds `mavlink-edge` Requirements and specifies the normative cross-repo autonomous mission contract and authority-takeover rules for `#223` / `#224` / `boxbotix/bbops#165`)
Addresses: #223
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a ground station downloads a stored waypoint mission from the vehicle:** the vehicle accepts the standard mission list request message alongside the seven already-approved mission messages so a ground station can ask for the stored waypoint count directly instead of waiting for periodic progress telemetry.
- **Before the mission store and path follower land in the follow-up slice:** the companion encodes and decodes the integer mission wire messages cleanly, while the live edge adapter drops inbound mission transfer frames and answers mission execution commands as unsupported with no change to vehicle motion, armed state, or safety overrides.
- **When a ground station uploads, starts, pauses, or interrupts a two-dimensional waypoint mission:** the published wire contract pins the exact integer waypoint layouts, field bounds, rejection codes, single-shot execution commands, lost-link continuation to hold on final arrival, and immediate pause-to-hold without automatic resume on safety-pilot override, manual teleoperation, hold, failsafe, or disarm so ground and vehicle software stay aligned.

## Why

The owner approved the two-slice split and seven-point `0xB1` waypoint mission contract on `#223` (`issuecomment-8192107244`) so Slice 1 (`#223`) commits the normative wire contract and sans-I/O `common.xml` codecs to unblock `boxbotix/bbops#165` immediately, while Slice 2 (`#224`) implements the mission store, 2D Pure Pursuit follower, and `Rover`/`SurfaceBoat` SITL execution. Pinning exact byte layouts, `CRC_EXTRA`, validation rules, and rejection codes here prevents cross-repo wire drift (`boxbotix/bbops#150`). All verification in Slice 1 is `modelled` and `compile-checked` (no physical hardware runs).

## What Changes

- `docs/architecture/mavlink-0xb1-mission-contract.md`: commit the normative `0xB1` waypoint mission wire contract covering all seven owner-approved items (`common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`), exact field offsets, `CRC_EXTRA`, `MAV_MISSION_RESULT` / `COMMAND_ACK` mappings, limits, lost-link continuation, and authority-takeover pause-to-hold rules.
- `openspec/specs/mavlink-edge/spec.md` & `THIRD_PARTY_NOTICES`: expand the clean-room allowlist for integer `MISSION_*` messages while keeping legacy float/set-current/fence/rally excluded and recording the normative mission contract and Slice-1 fail-closed runtime stub.
- `crates/bbnav/src/{mavlink.rs,lib.rs}`: add pure, panic-free, sans-I/O `common.xml` wire structs, enum/command/`CRC_EXTRA` constants, encoders/decoders, `MavlinkStreamParser` support, golden X.25 / zero-trimming / fuzz-resync tests, and a fail-closed `MavlinkEdgeAdapter` stub tagged `// shortcut:` for `#224` (zero MAVLink imports outside `bbnav`).

## Capabilities

- Modified capabilities: `mavlink-edge`.

## Impact

- Modified/added files: `docs/architecture/mavlink-0xb1-mission-contract.md`, `THIRD_PARTY_NOTICES`, `openspec/specs/mavlink-edge/spec.md`, `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/lib.rs`.
- Planned gate files touched by `tasks.md`: `none`.
