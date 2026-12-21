# Proposal: SITL recording — `.mcap`, Foxglove, and `/sim/truth_pose` for `bbnav sitl`

Track: `design` (touches two capabilities `sitl-runner` and `telemetry-mcap` and adds spec requirements)
Addresses: #107
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:17654701cb67

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When recording a simulation run to a log file:** the simulator writes every simulated vehicle into one log file under per-vehicle channels keyed by system number on one shared simulation clock, rather than creating separate files per vehicle. Reopening the log plays all vehicles together without topic collisions, and starting with an already-existing log path fails without overwriting the earlier recording.
- **When ground-truth vehicle state is recorded or streamed from the simulation:** each vehicle emits a self-describing ground-truth channel at fifty samples per second carrying its full simulated position, velocity, orientation, body rates, acceleration, actuator outputs, geodetic coordinates, arming state, and active control authority, continuing uninterrupted across simulated link blackouts. Non-finite numbers are stored as null values instead of failing serialization.
- **When live viewing is enabled on a simulation run:** one read-only live telemetry server streams every simulated vehicle's channels under the same per-vehicle channel names as the log file, without advertising client publishing, parameters, or services, so a single viewer window observes all vehicles live and cannot command them.

## Why

`bbnav sitl` (#24) runs one or more simulated vehicles (`Quadcopter`, `Rover`, `SurfaceBoat`) with full trunk and physics loops but records nothing, while #25 deferred ground-truth recording to #107 (`crates/bbnav/src/mcap_log.rs:15`). Operators and tests need opt-in `.mcap` recording, read-only live Foxglove viewing, and a self-describing `/sim/truth_pose` channel alongside trunk telemetry so simulated flight, blackouts, and deadman behavior can be inspected offline and live without touching `bbnav trunk`.

## What Changes

- Extend `SitlRunConfig` and `parse_sitl_args` (`crates/bbnav/src/sitl.rs`) with opt-in `--mcap-out <path>` and `--foxglove-listen <ip:port>` flags, preserving default behavior when off and failing atomically before leaving any partial file.
- Reuse each vehicle's existing bounded trunk tap and add a per-vehicle bounded truth broadcast when recording or live viewing is enabled; each enabled sink (`.mcap` writer and read-only Foxglove forwarder) drains its own per-vehicle subscriptions directly into shared encoding, metadata, and server helpers in `crates/bbnav/src/mcap_log.rs` under `/sysid/<n>/...` prefixes, preserving existing `bbnav trunk` APIs and removing the `#107` `// shortcut:` at `crates/bbnav/src/mcap_log.rs:15`.
- Emit `50 Hz` (`20 ms`) `SimTruthPoseRecord` (`bbnav.SimTruthPoseRecord`) samples from `SimMcu::tick` on the shared SITL clock, attributing `RecvError::Lagged` directly at each source receiver to `(sysid, sink)` so source events produced during subscription equal data events written/forwarded plus that sink's loss increments (excluding generated drop reports from data counts).
- Add independent-reader `.mcap` (`mcap` + `jsonschema`), read-only Foxglove WebSocket, interleaved multi-vehicle independent-sink stall, blackout continuity, and atomic-startup tests; update `openspec/specs/sitl-runner/spec.md` and `openspec/specs/telemetry-mcap/spec.md`.

Out of scope: modifying `crates/bbnav/src/trunk.rs` or any safety-path file, changing `bbnav trunk`'s unprefixed channel names, adding `Biped`/`Quadruped` or MuJoCo vehicles to `bbnav sitl`, or adding Foxglove `PoseInFrame`/`LocationFix` standard-schema adapters.

## Impact

- `crates/bbnav/src/mcap_log.rs`, `crates/bbnav/src/sitl.rs`, `crates/bbnav/src/main.rs`, `crates/bbnav/tests/`, `openspec/specs/sitl-runner/spec.md`, `openspec/specs/telemetry-mcap/spec.md`.
- No safety-path files touched (`crates/bbnav/src/trunk.rs` untouched). No gate files touched.
