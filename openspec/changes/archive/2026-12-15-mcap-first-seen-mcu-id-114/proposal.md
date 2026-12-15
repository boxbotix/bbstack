# Proposal: Keep first-seen MCU identity consistent in MCAP vehicle metadata

Track: `quick` (modifies only host MCAP recorder metadata retention in `crates/bbnav/src/mcap_log.rs`, tests in `crates/bbnav/src/mcap_log.rs` and `crates/bbnav/tests/telemetry_mcap.rs`, and existing `telemetry-mcap` requirement wording; adds no spec Requirement, touches 1 capability, adds no exported surface, and touches no boot path, durability/ack behavior, gate file, safety-path file, or `design_paths`)
Addresses: #114
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:ac64baa27373

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a single recording spans a flight-controller reboot or firmware change with a new build identifier and a different vehicle type:** the recording's summary vehicle metadata independently keeps the first valid vehicle type and the first non-empty firmware build identifier delivered to the recorder rather than overwriting the build identifier on later health snapshots, while per-message health and telemetry records continue carrying each delivered message's live values (if two handshakes coalesce before the trunk publishes a health snapshot, the summary records the first build identifier the recorder actually receives).

## Why

In `crates/bbnav/src/mcap_log.rs:604-621`, `McapRecorder::record` preserves the first-seen valid `domain` (`telemetry.param_status == ParamLoadStatus::Loaded` and `Some(domain)`) via `get_or_insert` but overwrote `self.peer_build_id` on every identified `TrunkTapEvent::Health` snapshot. Because the trunk accepts a new `Hello` after an MCU reboot (`crates/bbnav/src/trunk.rs:894-919`), a recording spanning a firmware change whose tap delivers both identified health snapshots wrote a `vehicle` metadata record combining the first-seen `domain` with the later `peer_build_id`, contradicting archived #25 Decision 5 (`first-seen domain, peer_build_id`). Trunk health snapshots remain sampled on periodic writer ticks, EOF, or writer failure (`crates/bbnav/src/trunk.rs:1437-1468,1801-1804`), so intermediate identities replaced before a health publication are never delivered to `McapRecorder`.

## What Changes

- Change `McapRecorder::record` in `crates/bbnav/src/mcap_log.rs:613-617` to preserve the first non-null `peer_build_id` delivered on `TrunkTapEvent::Health` (`if let Some(id) = health.peer_build_id { self.peer_build_id.get_or_insert(id); }`), leaving per-event `TrunkHealthRecord` encoding unchanged.
- Clarify `openspec/specs/telemetry-mcap/spec.md:21-38` (`Recorder clock semantics and vehicle identity metadata`) to define first-seen independently over valid telemetry domains and non-null build IDs delivered to the recorder, condition the two-ID history on the tap delivering both identified health snapshots, and preserve #112's write-completion clock wording and delayed-write scenario.
- Add unit coverage in `crates/bbnav/src/mcap_log.rs` (`None` before/after identification and two distinct identified build IDs with distinguishable domains) and two duplex integration tests in `crates/bbnav/tests/telemetry_mcap.rs`: a spaced two-Hello boot change where the tap delivers both identified health snapshots, and a single-write coalesced two-Hello case asserting `vehicle.peer_build_id` matches the first non-null ID actually delivered on `/trunk/health`.
- Out of scope: publishing extra health snapshots on `Hello` ingestion in `crates/bbnav/src/trunk.rs` (safety-path file), changing `McapRecorder` public APIs, adding multi-segment metadata records, or modifying gate files.

## Capabilities

- Modified capability: `telemetry-mcap` (tightens `Recorder clock semantics and vehicle identity metadata` to match the recorder scope and adds one multi-boot scenario; adds no new Requirement).

## Impact

- Modified files: `crates/bbnav/src/mcap_log.rs`, `crates/bbnav/tests/telemetry_mcap.rs`, `openspec/specs/telemetry-mcap/spec.md`.
- Gate files touched: none.
