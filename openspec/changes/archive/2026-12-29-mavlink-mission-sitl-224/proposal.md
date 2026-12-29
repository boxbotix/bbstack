# Proposal: `0xB1` Waypoint Mission Store, 2D Pure Pursuit Follower & Multi-Domain SITL Execution (Slice 2)

Track: `design` (modifies `mavlink-edge` Requirements, adds `sitl-runner` Requirement, and changes autonomous authority pre-emption and pause-to-hold behavior on the MAVLink edge per `.agents/rules/safety-path.md`)
Addresses: #224
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:f272553e5e4a

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an active autonomous waypoint mission updates its steering velocity or reaches its final waypoint:** the companion computes the new movement or position-hold command from the newest vehicle state and sends it to the flight controller link in the same update cycle rather than waiting an extra cycle, while keeping mission planning logic isolated in its own companion module.
- **When a ground station uploads, downloads, clears, pauses, resumes, or repositions a mission over normal or lossy links:** the companion enforces strict waypoint validation, retries stalled item requests before cancelling timed-out uploads without disturbing an active mission, allows signed pause commands even under clock skew, blocks untrusted network links from altering missions, stops the active mission if the operator sends a conflicting manual mode command, and when repositioning selects a stored waypoint past the current run's end makes that waypoint the new stopping point where the vehicle finishes and holds position without ever starting motion from selection alone.
- **When ground-station heartbeats drop, a safety pilot or manual operator takes over, the local controller link fails, or the vehicle disarms during an autonomous mission:** losing ground-station heartbeats alone lets the vehicle finish its waypoints and hold position; hardware safety-pilot override, controller link loss, or an explicit hold pauses the mission and holds position on release with no automatic resume; manual velocity takeover pauses the mission while letting fresh pilot commands steer and then holds position once pilot commands stop; and disarming resets the mission to idle so re-arming requires a fresh start.
- **When a rover or surface boat follows a multi-leg waypoint sweep:** the companion projects latitude and longitude waypoints into local North-East meters and guides the vehicle smoothly back onto each straight leg between waypoints at domain cruise speeds, turning smoothly through sharp hairpin reversals and steering into water cross-currents before holding position at the final waypoint.

## Why

Slice 1 (`#223` / PR `#225` at `ae03846`) landed the binding `0xB1` mission wire tables, verbatim owner seven-point contract, `#43` download initiation, and sans-I/O `MISSION_*` codecs, keeping §§ 2–5 `(Profile)` rules provisional under Option B until Slice 2 (`#224`) adopts them with executable reference-model history tests and live `Rover` / `SurfaceBoat` SITL verification. All Slice-2 evidence is `modelled` and `compile-checked` (no physical hardware run).

## What Changes

- `crates/bbnav/src/mission.rs` (new) & `crates/bbnav/src/{mavlink.rs,mavlink_udp.rs,lib.rs}`: bounded sans-I/O `1..=128` candidate-staged mission store, transfer/retry/timeout state machine, single-shot `300`/`193`/`224` execution commands (`MAV_RESULT_FAILED` added), `1 Hz` + edge-burst `#42 MISSION_CURRENT` and `#46 MISSION_ITEM_REACHED`, authority pre-emption / pause-to-hold (`OPEN-Q-3` Option 1), and clean-room 2D Pure Pursuit follower over `bbsim::Wgs84Origin`. Zero MAVLink imports outside `bbnav` and zero new dependencies.
- `docs/architecture/mavlink-0xb1-mission-contract.md`: promote provisional §§ 2–5 `(Profile)` rules to binding once adopted and verified by reference-model history tests.
- `crates/bbnav/src/mission.rs`, `crates/bbnav/src/mavlink.rs`, `crates/bbnav/tests/sitl_mission.rs`: independent-oracle unit tests, reference-model transfer/takeover history tests, and live loopback UDP `bbnav sitl` multi-domain (`Rover` boustrophedon hairpin sweep + `SurfaceBoat` cross-current sweep + lost-GCS continuation + RC/teleop/blackout takeover) tests.

## Capabilities

- Modified capabilities: `mavlink-edge`, `sitl-runner`.

## Impact

- Modified/added files: `docs/architecture/mavlink-0xb1-mission-contract.md`, `openspec/specs/mavlink-edge/spec.md`, `openspec/specs/sitl-runner/spec.md`, `crates/bbnav/src/mission.rs`, `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/mavlink_udp.rs`, `crates/bbnav/src/lib.rs`, `crates/bbnav/tests/sitl_mission.rs`.
- Planned gate files touched by `tasks.md`: `none`.
