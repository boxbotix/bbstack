# Design: SITL recording — `.mcap`, Foxglove, and `/sim/truth_pose` for `bbnav sitl` (#107)

Author: `gemini` (`gemini-4-neon`, `high`).

## Context

Inventory opened this session (`origin/main` = `3a588c1`):

- `crates/bbnav/src/mcap_log.rs:15`: `// shortcut: no SITL ground-truth channel, add /sim/truth_pose when bbnav sitl gains recording (#107)`.
- `crates/bbnav/src/mcap_log.rs:41-57,120-141,474-570`: six `bbnav trunk` channels (`channel_specs()`), `finite(f32) -> Option<f32>`, `mcu_us_to_companion_ns`, and `encode_tap_event`.
- `crates/bbnav/src/mcap_log.rs:646-798,868-954`: single-vehicle `McapRecorder` (`clock` + `vehicle` metadata, zstd `64 KiB` chunks) and read-only `FoxgloveLive` / `start_foxglove_live`.
- `crates/bbnav/src/sitl.rs:36-130`: `SITL_MCU_OFFSET_STEP_US = 1_000_000`, `SitlRunConfig` (no `--mcap-out` or `--foxglove-listen`), `parse_sitl_args`, `validate_sitl_config`.
- `crates/bbnav/src/sitl.rs:215-243,349-495`: `SimObservation` (carries `mcu_us`, `authority`, `armed`, `state: VehicleState`, `pose: Wgs84Pose`, `faults`), `SimMcu::tick` (`1 kHz` deterministic loop), and `run_vehicle_node` (`mcu_at` anchored to `base` + `mcu_offset_us`).
- `crates/bbnav/src/sitl.rs:580-668`: `SitlRunner` and `start_sitl` (spawns each vehicle trunk with `tap_capacity: Some(DEFAULT_TAP_CAPACITY)` and `base = Instant::now()`).
- `crates/bbnav/src/mavlink_udp.rs:60-78,249-254,424-427`: `EdgeVehicle::new_sitl` consumes `trunk.tap_receiver()`, and `run_mavlink_udp_edge` shuts down every vehicle trunk on stop.
- `crates/bbnav/src/main.rs:18-20,82-227,266-302`: `create_recording` (`create_new(true)`), `run_trunk_session` atomic startup/rollback order, and `run_sitl_cli`.
- `crates/bbnav/src/trunk.rs:503-525,1801-1805,2026-2034` (read-only, untouched): `TrunkTapEvent`, `companion_us_at`, and `tap_receiver` (first call gets events since spawn).
- `crates/bbsim/src/physics.rs:206-214,237-247`: `Wgs84Pose` (`lat_deg_e7`, `lon_deg_e7`, `alt_mm`, `relative_alt_mm`, `hdg_cdeg`) and `VehicleState` (`pos_ned_m`, `vel_ned_m_s`, `quat_wxyz`, `body_rates_rad_s`, `accel_body_m_s2`, `actuators: [f32; ACTUATOR_CHANNELS]`).

## Goals / Non-Goals

- **Goals:** Opt-in `--mcap-out <path>` and `--foxglove-listen <ip:port>` on `bbnav sitl`; self-describing `/sim/truth_pose` (`json` + `jsonschema`) across blackouts; zero extra intermediate queues by reusing each vehicle's bounded trunk tap plus a per-vehicle bounded truth broadcast drained independently by each enabled sink; exact per-`(sysid, sink)` lag attribution; atomic fail-fast startup; zero edits to `crates/bbnav/src/trunk.rs`.
- **Non-Goals:** Changing `bbnav trunk` channel names or single-vehicle public APIs, modifying `trunk.rs` or safety-path files, adding legged/MuJoCo domains to `bbnav sitl`, or adding Foxglove `PoseInFrame`/`LocationFix` standard schemas.

## Decisions

### Decision 1 (`OPEN-Q-1`, needs ruling): Multi-vehicle `.mcap` layout and sink buffering

- **Option A (Recommended): One `.mcap` file with uniform `/sysid/<n>/...` channels, reusing per-vehicle bounded broadcasts drained directly by each sink.**
  - Reuses the 6 `channel_specs()` schemas plus `bbnav.SimTruthPoseRecord` (7 shared MCAP schemas across all vehicles) under `/sysid/<n>/mcu/telemetry`, `/sysid/<n>/companion/command`, `/sysid/<n>/trunk/health`, `/sysid/<n>/bbnav/recorder_drops`, `/sysid/<n>/policy/observation`, `/sysid/<n>/policy/action`, and `/sysid/<n>/sim/truth_pose` (even for 1 vehicle). Aligns each vehicle onto `start_sitl`'s shared `base` clock via `trunk.companion_us_at(now)` at startup (no `trunk.rs` change). Writes one `clock` record and one `vehicle:<sysid>` record per vehicle (`sysid`, `topic_prefix`, first valid `domain`, first non-null `peer_build_id`, `wire_schema_hash`, `bbnav_version`) via shared MCAP channel/encoding/metadata helpers parameterized by prefix and time offset (no duplicate recorder copy; existing `McapRecorder` API preserved).
  - Reuses each vehicle's bounded `TrunkTapEvent` broadcast and adds one per-vehicle bounded `SimTruthPoseTap` broadcast (`DEFAULT_TAP_CAPACITY`) when recording or live viewing is enabled — no shared cross-vehicle ring buffer. Each enabled sink subscribes directly to every vehicle's trunk and truth broadcasts and drains them on its own OS thread, attributing `RecvError::Lagged(n)` at each source receiver directly to `(sysid, sink)` onto `/sysid/<n>/bbnav/recorder_drops`. After draining, for each `(sysid, sink)`, source events produced during subscription equal data events written/forwarded plus the sum of that sink's loss increments (excluding generated drop reports from data counts).
  - *Cost & blast radius:* Shared helpers in `mcap_log.rs` + wiring in `sitl.rs` / `main.rs`; single `create_new(true)` guard and rollback; single Foxglove file with zero topic collisions; `bbnav trunk` untouched.
  - *Forecloses:* Reusing unprefixed single-vehicle `bbnav trunk` Foxglove layouts directly on `bbnav sitl` files without the `/sysid/<n>` prefix.
- **Option B: One `.mcap` file per vehicle (path-mangled `<stem>-sysid-<n>.mcap` or directory `--mcap-out`).**
  - *Cost & blast radius:* Breaks `--mcap-out <file>` symmetry with `bbnav trunk`, needs N writer threads and N-file atomic rollback, and causes unprefixed topic collisions when opening multiple files together in Foxglove Studio.
  - *Forecloses:* Single-file multi-vehicle replay and matching topic names with a shared Foxglove server.
- **Adopter seam:** `bbnav trunk` keeps its unprefixed topics and `McapRecorder` API unchanged; `bbnav sitl` consumers read `/sysid/<n>/...` channels and `vehicle:<sysid>` metadata. Leaving the new flags unset preserves current `bbnav sitl` behavior.

### Decision 2 (`OPEN-Q-2`, needs ruling): `/sim/truth_pose` schema, cadence, and clock semantics

- **Option A (Recommended): Flat `bbnav.SimTruthPoseRecord` at `50 Hz` (`SITL_TRUTH_POSE_PERIOD_US = 20_000`) from `SimMcu::tick`.**
  - Fields: `sysid`, `domain`, `mcu_us`, `armed`, `active_authority`, `pos_ned_m`, `vel_ned_m_s`, `quat_wxyz`, `body_rates_rad_s`, `accel_body_m_s2`, `actuators` (all floats `Option<f32>` via `finite()`), plus `Wgs84Pose` (`lat_deg_e7`, `lon_deg_e7`, `alt_mm`, `relative_alt_mm`, `hdg_cdeg`). Emitted every `20 ms` of simulated MCU time inside `SimMcu::tick` onto that vehicle's bounded truth broadcast when enabled. `log_time` = companion monotonic ns since `base` (monotonically clamped per channel); `publish_time` = `(mcu_us - mcu_offset_us) * 1_000` (exact simulated time on `base`, continuous across blackouts and aligned with locked `ClockSync` `publish_time`).
  - *Cost & blast radius:* Compact record type in `mcap_log.rs` + scheduled publish in `sitl.rs`; zero overhead when off; fast `jsonschema` validation in tests.
  - *Forecloses:* Intermediate `250 Hz` truth samples between `20 ms` ticks (adjustable via `SITL_TRUTH_POSE_PERIOD_US` if needed).
- **Option B: Minimal pose-only record (`mcu_us`, `pos_ned_m`, `quat_wxyz`, `Wgs84Pose`) or `250 Hz` emission.**
  - *Cost & blast radius:* Minimal fields omit velocity, rates, accel, actuators, and mux state needed to diagnose deadman/blackout runs; `250 Hz` multiplies JSON/WebSocket load 5x without improving trajectory inspection.
  - *Forecloses:* Blackout velocity/actuator/authority inspection (minimal) or lean multi-vehicle live bandwidth (`250 Hz`).
- **Adopter seam:** Readers decode `/sysid/<n>/sim/truth_pose` strictly from its embedded `jsonschema`; `SimObservation` public fields stay unchanged.

### Decision 3 (`OPEN-Q-3`, needs ruling): `--foxglove-listen` server topology for `bbnav sitl`

- **Option A (Recommended): One read-only Foxglove WebSocket server on `--foxglove-listen <addr>` serving all vehicles under `/sysid/<n>/...` via shared live helpers.**
  - Mirrors `--mavlink-udp` and matches Decision 1's `/sysid/<n>/...` topics identically so live and offline Foxglove layouts are interchangeable. Reuses shared channel-registration, encoding, and `WebSocketServer::new().name("bbnav")` helpers (no duplicate server copy; existing `FoxgloveLive` / `start_foxglove_live` preserved) with no client publish, parameters, or services. Drains its own per-vehicle trunk and truth receivers independently of `.mcap` so a stall in one sink never charges loss to or stalls the other. Bound before creating `--mcap-out` so an occupied port leaves no partial file.
  - *Cost & blast radius:* Small shared helper refactor in `mcap_log.rs` + wiring in `sitl.rs`; `bbnav trunk` live API unchanged.
  - *Forecloses:* Separate per-vehicle Foxglove TCP ports.
- **Option B: One Foxglove server per vehicle (consecutive ports or single-vehicle only).**
  - *Cost & blast radius:* Breaks single-window Foxglove Studio viewing (one WebSocket per window) or forbids multi-vehicle live viewing.
  - *Forecloses:* Simultaneous multi-vehicle live telemetry in Foxglove Studio.
- **Adopter seam:** Operators pass `--foxglove-listen 127.0.0.1:8765` as on `bbnav trunk`; `SitlRunner::foxglove_port()` exposes the bound port for port-`0` tests.

## Risks / Trade-offs

- Startup `trunk.companion_us_at(now)` alignment to `base` can differ by `<= 1..2 us` from exact trunk creation (well below the `1 ms` physics step); per-channel `log_time` monotonicity is enforced unconditionally.
- Both enabled sinks subscribe to each vehicle's trunk and truth broadcasts before `EdgeVehicle::new_sitl` and before `run_vehicle_node` starts so sink subscription lifetimes are well-defined and the `.mcap` recorder receives `first_rx`.
- Evidence is host `modelled` / `compile-checked` (SITL only; no MCU firmware or hardware path changes).

## Migration Plan

Approve `proposal.md` + `design.md` + spec deltas at the `ateam state spec-queue` digest, implement in `crates/bbnav` with independent-reader `.mcap`, read-only Foxglove, independent-sink stall, and scoped `cargo-mutants` tests, pass `task verify`, obtain cross-provider review, archive in one docs-only commit, and hold for coordinator merge release. Rollback: plain `git revert`.

## Open Questions

- **OPEN-Q-1 (needs ruling):** Adopt Option A (one `.mcap` file with uniform `/sysid/<n>/...` channels, `vehicle:<sysid>` metadata, and direct per-sink draining of per-vehicle broadcasts) or Option B (one `.mcap` file per vehicle)? **Recommended: Option A.**
- **OPEN-Q-2 (needs ruling):** Adopt Option A (flat `bbnav.SimTruthPoseRecord` at `50 Hz` with full `VehicleState`, `Wgs84Pose`, `armed`, and `active_authority`, `publish_time` on shared SITL clock) or Option B (minimal pose-only schema or `250 Hz`)? **Recommended: Option A.**
- **OPEN-Q-3 (needs ruling):** Adopt Option A (one read-only Foxglove WebSocket server on `--foxglove-listen` serving all vehicles under `/sysid/<n>/...` via shared live helpers and independent subscriptions) or Option B (one server per vehicle / single-vehicle only)? **Recommended: Option A.**
