# Proposal: `0xB1` Waypoint Mission Wire Contract and Sans-I/O `MISSION_*` Codecs (Slice 1)

Track: `design` (modifies and adds `mavlink-edge` Requirements and publishes the single normative cross-repo autonomous mission contract and authority-takeover rules for `#223` / `#224` / `boxbotix/bbops#165`)
Addresses: #223
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:fd58fa176746

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a ground station downloads a stored waypoint mission from the vehicle:** the vehicle accepts the standard mission list request message alongside the seven already-approved mission messages so a newly connected ground station can request the stored waypoint count directly instead of waiting for optional periodic progress telemetry.
- **Before the mission store and path follower land in the follow-up slice:** the companion encodes and decodes all eight integer mission wire messages cleanly, adds them to the existing ignored-message path, and leaves command handling and ingress trust checks unchanged so inbound mission traffic produces no vehicle motion change while preserving normal teleoperation timeout clamping.
- **When a ground station uploads, downloads, starts, pauses, or interrupts a two-dimensional waypoint mission:** one normative contract document pins the wire layouts, field validation, rejection codes, empty-store download versus zero-count upload distinction, profile-specific rules, single-shot execution preconditions, continuation to final hold during GCS silence while pose and the local trunk remain healthy, and the following takeover rules. RC override, teleoperation, hold or MCU failsafe immediately pauses a running mission, preserves the current waypoint and stages HoldPosition without automatic resume. Disarm sends the mission runner to Idle.

## Why

The owner approved the two-slice split and seven-point `0xB1` waypoint mission contract on `#223` (`issuecomment-8192107244`) so Slice 1 (`#223`) commits the normative wire contract and sans-I/O `common.xml` codecs to unblock `boxbotix/bbops#165` immediately, while Slice 2 (`#224`) implements the mission store, 2D Pure Pursuit follower, and `Rover`/`SurfaceBoat` SITL execution. Design judge ruling `issuecomment-8192395066` resolved `OPEN-Q-1` (include `#43`) and simplified Decisions 2–3 to eliminate duplicate tables and extra runtime mechanisms. All Slice-1 verification is `modelled` and `compile-checked`.

## What Changes

- `docs/architecture/mavlink-0xb1-mission-contract.md`: single normative `0xB1` waypoint mission wire contract (`common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`), separating XML definitions, the owner's seven points, and profile-specific field rules, and distinguishing zero-count upload (`INVALID`) from empty-store download (`count = 0`).
- `openspec/specs/mavlink-edge/spec.md` & `THIRD_PARTY_NOTICES`: expand the clean-room allowlist to 17 messages (adding the 8 integer `MISSION_*` messages) and require conformance to `docs/architecture/mavlink-0xb1-mission-contract.md` by reference without duplicating validation tables.
- `crates/bbnav/src/{mavlink.rs,lib.rs}`: add pure, panic-free, sans-I/O `common.xml` codecs, constants, and `CRC_EXTRA` for the 8 integer mission messages; add the 8 variants to the existing ignored-message arm in `evaluate_trusted` (tagged `// shortcut:` for `#224`) while leaving command dispatch and ingress checks unchanged; add golden X.25, zero-trimming, fuzz-resync, and ingress/deadman tests.

## Capabilities

- Modified capabilities: `mavlink-edge`.

## Impact

- Modified/added files: `docs/architecture/mavlink-0xb1-mission-contract.md`, `THIRD_PARTY_NOTICES`, `openspec/specs/mavlink-edge/spec.md`, `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/lib.rs`.
- Planned gate files touched by `tasks.md`: `none`.
