# Proposal: `.mcap` Flight Recorder & Foxglove Live Telemetry (`bbnav`, M0.4)

Track: `design` (adds a new capability `telemetry-mcap`, new `bbnav` CLI and library surface, and a telemetry tap inside the safety-path file `crates/bbnav/src/trunk.rs`)
Addresses: #25 (Parent epic: #21; consumer request: boxbotix/bbops#59)
Author: `claude` (`opus`, `high`)
Approved-by: coby (2026-11-27) sha256:938a13acbe8a

## Decisions you are making by approving

- When the companion is told to record, every telemetry sample, every command it sends, and every link-health update is written to a flight-log file in a format that names its own fields, so the ground-control software and Foxglove can open an old log on its own, even after the wire format changes, at the cost of files several times larger than a packed binary log.
- When the recorder or a live viewer cannot keep up, it loses its oldest unsent samples and writes down how many it lost; the companion keeps sending commands to the flight controller on schedule, so the vehicle flies, drives or holds exactly as it would with recording switched off.
- When someone opens a live view in Foxglove Studio, the companion serves telemetry it can only read; the viewer cannot send commands, change settings or arm anything, and the server listens only on the companion itself unless an operator names another address.
- When a log is opened later, each entry carries both the companion's own clock at the moment it arrived and the flight controller's clock translated onto the companion's clock, plus a wall-clock anchor, so a ground-station recording of the same flight can be lined up against it.
- When a log is opened later, it names the vehicle that produced it (its ground-control identity number, vehicle type and firmware build), so it can be tied to the same vehicle the operations software tracks.
- The simulator's ground-truth position is not recorded in this change; it arrives with the live simulator runner, which is the first place that ground truth exists inside the companion.

## Why

`bbnav` has no recorder and no live view: `crates/bbnav/src/main.rs:109-115` exposes only `trunk` and `soak`, and trunk telemetry leaves `CompanionTrunkHandle` only through a latest-value `watch` channel (`crates/bbnav/src/trunk.rs:1015-1018,1121,1181`) that silently overwrites samples a slow reader misses. M0.4 (`docs/ROADMAP.md`) needs a deterministic blackbox for EKF/DSP tuning and a Foxglove live view, and boxbotix/bbops#59 asks that the file be self-describing rather than raw `postcard`, with stated clocks and vehicle identity.

## What Changes

- Add an opt-in, never-awaiting telemetry tap to the trunk reader/writer tasks that drops oldest under lag and counts every drop (`OPEN-Q-3`).
- Add `crates/bbnav/src/mcap_log.rs`: a recorder task writing JSON messages with embedded JSON Schema per channel (`OPEN-Q-1`), `log_time`/`publish_time` per `OPEN-Q-4`, and `vehicle` / `clock` metadata records (`OPEN-Q-5`).
- Add a read-only Foxglove WebSocket live server fed from the same tap (`OPEN-Q-2`).
- Add `--mcap-out <path>`, `--foxglove-listen <addr>` and `--sysid <1..=255>` to `bbnav trunk`, all off by default (`OPEN-Q-6`).

## Capabilities

### New Capabilities
- `telemetry-mcap`: self-describing `.mcap` flight recorder, non-blocking trunk telemetry tap, clock and identity metadata, and read-only Foxglove live server.

### Modified Capabilities
- None (the trunk tap is additive; `wire-link` behaviour is unchanged when no tap is attached).

## Impact

- `crates/bbnav/{Cargo.toml,src/lib.rs,src/main.rs,src/trunk.rs,src/mcap_log.rs}`, new `crates/bbnav/tests/` integration test, `THIRD_PARTY_NOTICES`, `Cargo.lock`.
- New MIT-licensed dependencies (`mcap` or `foxglove`, `serde_json`, `schemars`); zero GPLv3 sources.
