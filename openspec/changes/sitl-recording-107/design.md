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

- **Goals:** Opt-in `--mcap-out <path>` and `--foxglove-listen <ip:port>` on `bbnav sitl`; self-describing `/sim/truth_pose` (`json` + `jsonschema`) with continuous blackout coverage; non-blocking bounded drop-oldest recording/streaming with exact per-vehicle drop counts; atomic fail-fast startup (no truncation, no partial file on failure); zero edits to `crates/bbnav/src/trunk.rs`.
- **Non-Goals:** Changing `bbnav trunk` channel names or single-vehicle APIs, modifying `trunk.rs` or safety-path files, adding legged/MuJoCo domains to `bbnav sitl`, or adding Foxglove built-in `PoseInFrame`/`LocationFix` schemas.

## Decisions

### Decision 1 (`OPEN-Q-1`, needs ruling): Multi-vehicle `.mcap` layout

- **Option A (Recommended): One `.mcap` file per run with uniform `/sysid/<n>/...` channel prefixes.**
  - Reuses the 6 `channel_specs()` schemas plus `bbnav.SimTruthPoseRecord` (7 shared MCAP schemas across all vehicles) under `/sysid/<n>/mcu/telemetry`, `/sysid/<n>/companion/command`, `/sysid/<n>/trunk/health`, `/sysid/<n>/bbnav/recorder_drops`, `/sysid/<n>/policy/observation`, `/sysid/<n>/policy/action`, and `/sysid/<n>/sim/truth_pose` (even for 1 vehicle, keeping SITL layouts uniform). Aligns every vehicle onto `start_sitl`'s shared `base` monotonic clock using `trunk.companion_us_at(now)` at startup (no `trunk.rs` change). Writes one `clock` metadata record and one `vehicle:<sysid>` metadata record per vehicle (`sysid`, `topic_prefix`, first valid `domain`, first non-null `peer_build_id`, `wire_schema_hash`, `bbnav_version`). A single blocking writer drains a shared bounded drop-oldest ring (capacity `DEFAULT_TAP_CAPACITY * n_vehicles`), counting exact per-vehicle lag on `/sysid/<n>/bbnav/recorder_drops`.
  - *Cost & blast radius:* ~150 lines in `mcap_log.rs` + wiring in `sitl.rs` / `main.rs`; single `create_new(true)` guard and single file to open in Foxglove Studio with zero topic collisions; `bbnav trunk` untouched.
  - *Forecloses:* Reusing unprefixed single-vehicle `bbnav trunk` Foxglove layouts directly on `bbnav sitl` files without the `/sysid/<n>` prefix.
- **Option B: One `.mcap` file per vehicle (path-mangled `<stem>-sysid-<n>.mcap` or directory `--mcap-out`).**
  - Reuses single-vehicle `McapRecorder` with one added `/sim/truth_pose` channel per file and unprefixed topics.
  - *Cost & blast radius:* Breaks `--mcap-out <file>` CLI symmetry with `bbnav trunk`, requires N writer threads and N-file atomic rollback, and causes unprefixed topic collisions when opening multiple files together in Foxglove Studio.
  - *Forecloses:* Single-file multi-vehicle replay and matching topic names with a shared Foxglove server.
- **Adopter seam:** `bbnav trunk` keeps its unprefixed topics and `McapRecorder` API untouched; `bbnav sitl` consumers/scripts read `/sysid/<n>/...` channels and `vehicle:<sysid>` metadata. If callers ignore the new flags, `bbnav sitl` behaves identically to today.

### Decision 2 (`OPEN-Q-2`, needs ruling): `/sim/truth_pose` schema, cadence, and clock semantics

- **Option A (Recommended): Flat `bbnav.SimTruthPoseRecord` at `50 Hz` (`SITL_TRUTH_POSE_PERIOD_US = 20_000`) from `SimMcu::tick`.**
  - Fields: `sysid`, `domain`, `mcu_us`, `armed`, `active_authority`, `pos_ned_m`, `vel_ned_m_s`, `quat_wxyz`, `body_rates_rad_s`, `accel_body_m_s2`, `actuators` (all floats `Option<f32>` via `finite()`), plus `Wgs84Pose` (`lat_deg_e7`, `lon_deg_e7`, `alt_mm`, `relative_alt_mm`, `hdg_cdeg`). Emitted every `20 ms` of simulated MCU time inside `SimMcu::tick` (aligning with every 5th `250 Hz` `McuTelemetry` tick and the `20 ms` edge loop) onto a non-blocking bounded path when recording or Foxglove is enabled, with exact produced counts. `log_time` = companion monotonic ns since `base` (monotonically clamped); `publish_time` = `(mcu_us - mcu_offset_us) * 1_000` (exact simulated time on the shared `base` clock, continuous across blackouts and aligned with locked `ClockSync` `publish_time`).
  - *Cost & blast radius:* ~80 lines in `mcap_log.rs` + ~25 lines in `sitl.rs`; zero overhead when recording/Foxglove are off; fast `jsonschema` validation in tests.
  - *Forecloses:* 1:1 `250 Hz` truth samples on intermediate `4 ms` ticks between `20 ms` boundaries (easily changed via `SITL_TRUTH_POSE_PERIOD_US` if ever needed).
- **Option B: Minimal pose-only record (`mcu_us`, `pos_ned_m`, `quat_wxyz`, `Wgs84Pose`) or `250 Hz` emission.**
  - Minimal fields omit velocity, rates, accel, actuators, and mux state needed to diagnose deadman/blackout runs; `250 Hz` multiplies JSON/WebSocket load 5x for multi-vehicle live runs without improving trajectory inspection.
  - *Cost & blast radius:* Lower per-message payload (minimal) or 5x higher throughput (`250 Hz`).
  - *Forecloses:* Plotting ground-truth velocity/actuators/authority during blackouts (minimal) or lean multi-vehicle live bandwidth (`250 Hz`).
- **Adopter seam:** Readers decode `/sysid/<n>/sim/truth_pose` strictly from its embedded `jsonschema`; `SimObservation` public fields stay unchanged.

### Decision 3 (`OPEN-Q-3`, needs ruling): `--foxglove-listen` server topology for `bbnav sitl`

- **Option A (Recommended): One read-only Foxglove WebSocket server on `--foxglove-listen <addr>` serving all vehicles under `/sysid/<n>/...`.**
  - Mirrors `--mavlink-udp` (one socket for all vehicles) and matches Decision 1's `/sysid/<n>/...` topics identically so live and offline Foxglove layouts are interchangeable. Advertises no client publish, parameters, or services; bound before creating `--mcap-out` so an occupied port leaves no partial file.
  - *Cost & blast radius:* ~70 lines in `mcap_log.rs` (`SitlFoxgloveLive`, `start_sitl_foxglove_live`), reusing `WebSocketServer::new().name("bbnav")` and bounded drop-oldest ring; `start_foxglove_live` untouched.
  - *Forecloses:* Separate per-vehicle Foxglove TCP ports.
- **Option B: One Foxglove server per vehicle (consecutive ports or single-vehicle only).**
  - *Cost & blast radius:* Breaks single-window Foxglove Studio viewing (one WebSocket per window) or forbids multi-vehicle live viewing.
  - *Forecloses:* Simultaneous multi-vehicle live telemetry in Foxglove Studio.
- **Adopter seam:** Operators pass `--foxglove-listen 127.0.0.1:8765` just as on `bbnav trunk`; `SitlRunner::foxglove_port()` exposes the bound port for port-`0` tests.

## Risks / Trade-offs

- Aligning per-trunk timestamps to `start_sitl`'s `base` via `trunk.companion_us_at(now)` at startup can differ by `<= 1..2 us` from the exact trunk `Instant::now()` creation instant, which is well below the `1 ms` physics step and `4 ms` telemetry period; per-channel `log_time` monotonicity is enforced unconditionally.
- Startup grabs each recorder/live `trunk.tap_receiver()` before `EdgeVehicle::new_sitl` so the recorder receives `first_rx` (every tap event since spawn) while `EdgeVehicle` receives live updates.
- Evidence is host `modelled` / `compile-checked` (SITL only; no MCU firmware or hardware path changes).

## Migration Plan

Approve `proposal.md` + `design.md` + spec deltas at the `ateam state spec-queue` digest, implement in `crates/bbnav` with independent-reader `.mcap` and Foxglove WebSocket tests and scoped `cargo-mutants` checks, pass `task verify`, obtain cross-provider review, archive in one docs-only commit, and hold for coordinator merge release. Rollback: plain `git revert`.

## Open Questions

- **OPEN-Q-1 (needs ruling):** Adopt Option A (one `.mcap` file with uniform `/sysid/<n>/...` channels and `vehicle:<sysid>` metadata) or Option B (one `.mcap` file per vehicle)? **Recommended: Option A.**
- **OPEN-Q-2 (needs ruling):** Adopt Option A (flat `bbnav.SimTruthPoseRecord` at `50 Hz` with full `VehicleState`, `Wgs84Pose`, `armed`, and `active_authority`, `publish_time` on shared SITL clock) or Option B (minimal pose-only schema or `250 Hz`)? **Recommended: Option A.**
- **OPEN-Q-3 (needs ruling):** Adopt Option A (one read-only Foxglove WebSocket server on `--foxglove-listen` serving all vehicles under `/sysid/<n>/...`) or Option B (one server per vehicle / single-vehicle only)? **Recommended: Option A.**
