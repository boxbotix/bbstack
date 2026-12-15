# Proposal: Keep first-seen MCU identity consistent in MCAP vehicle metadata

Track: `quick` (modifies only host MCAP recorder metadata retention in `crates/bbnav/src/mcap_log.rs`, tests in `crates/bbnav/src/mcap_log.rs` and `crates/bbnav/tests/telemetry_mcap.rs`, and existing `telemetry-mcap` requirement wording; adds no spec Requirement, touches 1 capability, adds no exported surface, and touches no boot path, durability/ack behavior, gate file, safety-path file, or `design_paths`)
Addresses: #114
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:2aa576480635

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a single recording spans a flight-controller reboot or firmware change with a new build identifier and a different vehicle type:** the recording's summary vehicle metadata keeps the first observed firmware build identifier alongside the first observed vehicle type rather than overwriting the build identifier with the later run, while per-message health and telemetry records continue carrying each message's live values so the full multi-boot history stays reconstructible.

## Why

In `crates/bbnav/src/mcap_log.rs:568-581`, `McapRecorder::record` preserves the first-seen `domain` (`self.domain.get_or_insert(telemetry.domain)`) but overwrites `self.peer_build_id` on every identified `TrunkTapEvent::Health` snapshot (`if health.peer_build_id.is_some() { self.peer_build_id = health.peer_build_id; }`). Because the trunk accepts a new `Hello` after an MCU reboot (`crates/bbnav/src/trunk.rs:844-854`), a recording spanning a firmware change can write a `vehicle` metadata record combining the first-seen `domain` with a later `peer_build_id` that were never observed together, contradicting archived #25 Decision 5 (`first-seen domain, peer_build_id`) and misidentifying bench firmware evidence.

## What Changes

- Change `McapRecorder::record` in `crates/bbnav/src/mcap_log.rs:573-577` to preserve the first identified `peer_build_id` (`if let Some(id) = health.peer_build_id { self.peer_build_id.get_or_insert(id); }`) instead of overwriting it, while keeping `TrunkHealthRecord` per-event `peer_build_id` unchanged so per-message reconstruction stays intact.
- Clarify `openspec/specs/telemetry-mcap/spec.md:21-26` (`Recorder clock semantics and vehicle identity metadata`) to specify first-seen `domain` and first-seen identified MCU build id in the `vehicle` metadata record while per-event `/mcu/telemetry` and `/trunk/health` retain live values, plus add a multi-boot scenario.
- Add unit coverage in `crates/bbnav/src/mcap_log.rs` (including unidentified `None` snapshots before/after identification and two distinct identified build IDs with distinguishable domains) and an end-to-end trunk-to-MCAP integration test in `crates/bbnav/tests/telemetry_mcap.rs` driving two distinct identified `Hello` frames and distinguishable domains over duplex and verifying the readback with the independent `mcap` + `jsonschema` oracle.
- Out of scope: changing `McapRecorder` public APIs, adding multi-segment metadata records, touching `crates/bbnav/src/trunk.rs` or firmware, or modifying gate files.

## Capabilities

- Modified capability: `telemetry-mcap` (tightens `Recorder clock semantics and vehicle identity metadata` and adds one multi-boot scenario; adds no new Requirement).

## Impact

- Modified files: `crates/bbnav/src/mcap_log.rs`, `crates/bbnav/tests/telemetry_mcap.rs`, `openspec/specs/telemetry-mcap/spec.md`.
- Gate files touched: none.
