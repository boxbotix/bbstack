# Proposal: `0xB1` Waypoint Mission Wire Contract and Sans-I/O `MISSION_*` Codecs (Slice 1)

Track: `design` (modifies and adds `mavlink-edge` Requirements and publishes the single normative cross-repo autonomous mission contract and authority-takeover rules for `#223` / `#224` / `boxbotix/bbops#165`)
Addresses: #223
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by: cglusky (2026-12-29) sha256:f0195f296579

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a ground station downloads a stored waypoint mission from the vehicle:** the vehicle accepts the standard mission list request message alongside the seven already-approved mission messages so a newly connected ground station can request the stored waypoint count directly instead of waiting for optional periodic progress telemetry.
- **Before the mission store and path follower land in the follow-up slice:** the companion encodes and decodes all eight integer mission wire messages cleanly, adds them to the existing ignored-message path, and leaves command handling and ingress trust checks unchanged so inbound mission traffic produces no vehicle motion change while preserving normal teleoperation timeout clamping.
- **When a ground station and the follow-up mission slice build against the waypoint mission contract:** the first slice binds only the wire message tables, standard mission list request, and the owner's seven-point decision quoted verbatim, while keeping detailed state-machine profile rules provisional until the follow-up slice's approved design and history tests adopt or revise them (with the recommended teleoperation takeover behavior letting fresh pilot commands move the vehicle and holding position once pilot commands stop).

## Why

The owner approved the two-slice split and seven-point `0xB1` waypoint mission contract on `#223` (`issuecomment-8192107244`) so Slice 1 (`#223`) commits the normative wire contract and sans-I/O `common.xml` codecs to unblock `boxbotix/bbops#165` immediately, while Slice 2 (`#224`) implements the mission store, 2D Pure Pursuit follower, and `Rover`/`SurfaceBoat` SITL execution. Design judge ruling `issuecomment-8192395066` resolved `OPEN-Q-1` (include `#43`) and simplified Decisions 2–3 to eliminate duplicate tables and extra runtime mechanisms. All Slice-1 verification is `modelled` and `compile-checked`.

## What Changes

- `docs/architecture/mavlink-0xb1-mission-contract.md`: binding Slice-1 wire tables (`common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`) and `#43` plus the verbatim owner seven-point contract (`#223` `issuecomment-8192107244`), with `(Profile)` behaviour rules in §§ 2–5 marked provisional for `#224`.
- `openspec/specs/mavlink-edge/spec.md` & `THIRD_PARTY_NOTICES`: preserve the base framing requirement verbatim with only the five allowlist/exclusion token edits (expanding from 9 to 17 messages), and reference the binding contract sections without restating provisional state-machine rules.
- `crates/bbnav/src/{mavlink.rs,lib.rs}`: add pure, panic-free, sans-I/O `common.xml` codecs, constants, and `CRC_EXTRA` for the 8 integer mission messages; add the 8 variants to the existing ignored-message arm in `evaluate_trusted` (tagged `// shortcut:` for `#224`) while leaving command dispatch and ingress checks unchanged; add golden X.25, zero-trimming, fuzz-resync, and ingress/deadman tests.

## Capabilities

- Modified capabilities: `mavlink-edge`.

## Impact

- Modified/added files: `docs/architecture/mavlink-0xb1-mission-contract.md`, `THIRD_PARTY_NOTICES`, `openspec/specs/mavlink-edge/spec.md`, `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/lib.rs`.
- Planned gate files touched by `tasks.md`: `none`.
