# Design: `0xB1` Waypoint Mission Store, 2D Pure Pursuit Follower & Multi-Domain SITL Execution (Slice 2)

## Context

Inventory opened this session (`origin/main` at `ae03846`; owner 7-point contract `#223` `issuecomment-8192107244`, `#43` download initiation `PR #225` `issuecomment-8192395066`, Option B provisional §§ 2–5 adoption rule and `OPEN-Q-3` Option 1 approved on `PR #225` at `sha256:f0195f296579`; standing rulings `#31`/`#32`/`#41` and `docs/ARCHITECTURE.md:109-116` preserved without contradiction):

- `docs/architecture/mavlink-0xb1-mission-contract.md:1-253`: binding § 1 wire layouts + § 1.4 verbatim owner 7 points + provisional §§ 2–5 `(Profile)` rules + § 6 limits.
- `crates/bbnav/src/mavlink.rs:97-205`: integer mission IDs/constants; `MAV_RESULT_ACCEPTED/DENIED/UNSUPPORTED` (`155-160`) lacks `MAV_RESULT_FAILED = 4` needed by `DO_SET_MISSION_CURRENT (224)`.
- `crates/bbnav/src/mavlink.rs:2363-2460,2671-2930`: `EdgeStateInput`, `MavlinkEdgeAdapter` (`staged_mode`, `last_teleop_rx_us`, `teleop_deadman_clamped`), `expire_teleop_deadman` (`2676-2685`), `poll_outbound` (`2713-2930`, authority latch clear at `2761-2770`). Currently caches attitude/ground contact but not latest armed/authority/trunk-health/2D-pose observations.
- `crates/bbnav/src/mavlink.rs:2937-3270`: `handle_inbound_frame` (`UntrustedNetworkTelemetryOnly` calls `deny_if_addressed` at `2940-2943`), `handle_inbound_received` (`2975-3033`), `exempt_from_start_clock_bound` (`3037-3052`, no `193(0)` pause exemption yet), `evaluate_trusted` Slice-1 ignored-message deferral (`3097-3109`), `translate_position_target` (`3122-3176`), `translate_command_long` (`3178-3240`).
- `crates/bbnav/src/mavlink_udp.rs:202-255`: `EdgeVehicle::handle_inbound` stages `out.command` immediately; `EdgeVehicle::tick` (`237-255`) currently calls `stage_mode` before `poll_outbound` on `Sitl`, delaying `poll_outbound`-generated mode updates by one `20 ms` tick.
- `crates/bbnav/src/sitl.rs:413,641-682,855-862`: `SitlConfig::default()` (`Wgs84Origin::default()`), `sitl_edge_state_input` supplies finite `local_position` and `global_position`. `crates/bbnav/src/bblink_ipc.rs:1207-1211` calls `sync_external_command_state`.
- `crates/bbsim/src/physics.rs:64-75,82-206,561-685`: `Wgs84Origin::unproject_to_ned_f64` (`193-206`), Ackermann Rover (`ROVER_MAX_CURVATURE_1_M` = `1/3 m^-1`, `3 m` min radius), Fossen USV boat with water current (`step_surface_boat`).
- `crates/bbcore/src/mixer.rs:765-915`: `mix_rover` steers onto NED velocity vectors with `0.5 m/s` forward turn-in creep (preventing `>= 90°` standstill deadlock); `mix_surface_boat` tracks inertial NED velocity and weathervanes against lateral error.
- `crates/bbnav/Cargo.toml:9-26` & `tools/check_boundary.sh:6-7`: `bbsim` already a `bbnav` dep; zero MAVLink imports in `bbcore`/`bbwire`/`bbcrsf`/`firmware/bbpilot`.

## Goals / Non-Goals

- **Goals:** Implement bounded sans-I/O mission transfer/store, single-shot `300`/`193`/`224` commands, `1 Hz` + burst `#42`/`#46`, fail-closed authority takeover (`OPEN-Q-3` Option 1), and clean-room 2D Pure Pursuit over `bbsim::Wgs84Origin` strictly inside `crates/bbnav`; promote contract §§ 2–5 from provisional to binding backed by reference-model history tests and live `bbnav sitl` UDP tests for `Rover` and `SurfaceBoat`.
- **Non-Goals:** Changing `bbcore`/`bbwire`/`bbcrsf`/`firmware/bbpilot`; adding Cargo dependencies; supporting `Quadcopter`/`Biped`/`Quadruped` missions, `DirectBench`/mesh missions, `FENCE`/`RALLY`, float `#39`/`#40`, `#41`, or timed waypoint holds (`param1 > 0`).

## Decisions

### Decision 1: Dedicated sans-I/O `bbnav::mission` module and same-tick `Sitl` staging order
- **Option A (Recommended):** Implement mission store, upload/download state machine, validation, runner state machine, and 2D Pure Pursuit in `crates/bbnav/src/mission.rs` composed into `MavlinkEdgeAdapter`, and in `EdgeVehicle::tick` (`mavlink_udp.rs:237-255`) poll `adapter.poll_outbound` before calling `stage_mode` on `Sitl` so updated `AutonomousVelocity` and pause-to-`HoldPosition` transitions reach the trunk on the same `20 ms` tick.
  - *Cost / Blast radius:* One new module in `bbnav`, small hook in `mavlink.rs` and 4-line reorder in `mavlink_udp.rs`; zero changes to `DirectBench` or `bblink_ipc`. *Forecloses:* Blooming `mavlink.rs` past 10k lines and 20 ms stale commands on completion/takeover. *Adopter seam:* Use the existing SITL `Wgs84Origin` for projection. Keep adapter constructors unchanged and omit the public origin setter.
- **Option B:** Inline all mission logic into `mavlink.rs` and keep `stage_mode` before `poll_outbound`.
  - *Cost / Blast radius:* Hurts readability and mutation-test scope; introduces a `20 ms` delay before completion/takeover `HoldPosition` reaches the trunk.

### Decision 2: Adopt contract §§ 2–5 as binding with reference-model history tests and strict ingress/timeout rules
- **Option A (Recommended):** Adopt all provisional `(Profile)` rules in `docs/architecture/mavlink-0xb1-mission-contract.md` §§ 2–5 as binding, verified against a test-owned reference model across duplicate retries, lost final ACK recovery, upload-vs-start/continue/clear interleavings, and `224` endpoint/reset histories (`START(0, 1)` then `224(3, 0)` while `Running`, `Paused`, and after completion with reset including explicit `Continue` from `Paused`), clarifying four edge details: (1) `UntrustedNetworkTelemetryOnly` keeps `deny_if_addressed` (`mavlink.rs:2940`) so inbound `MISSION_*` frames stay silent with zero state change (no UDP amplification); (2) upload retries emit `#51` every `500 ms` inside `poll_outbound` and enforce the `1_500 ms` deadline (`MAV_MISSION_OPERATION_CANCELLED`) on both `poll_outbound` and inbound arrival; (3) `300`/`193`/`224` gate to `SitlLocal` `Rover`/`SurfaceBoat` before parameter checks, `193(0)` Pause is stop-exempt in `exempt_from_start_clock_bound` (when params are finite) and idempotent on `Paused`, and `DO_SET_MODE(AutonomousVelocity)` while `Running` pauses the mission so the follower never fights an explicit manual mode command; (4) an accepted `224` selects the requested stored waypoint and bursts `#42`, makes that waypoint the new final waypoint if the selected index exceeds the active run's `last_seq` (otherwise retaining `last_seq`), never starts or resumes motion by selection alone, and emits `#46`, `Completed`, and `HoldPosition` on reaching the final waypoint.
  - *Cost / Blast radius:* Updates contract status banner + § 3.1.1/§ 3.1.3/§ 4 wording and adds reference-model history tests in `mission.rs`/`mavlink.rs`. *Forecloses:* Leaving `bbops#165` on non-binding provisional edge rules or leaving `224` past `last_seq` uncompletable. *Adopter seam:* `bbops#165` gets a single finalized contract backed by executable history tests; doing nothing leaves §§ 2–5 provisional.
- **Option B:** Keep §§ 2–5 provisional or skip retry/interleaving/reset handling.
  - *Cost / Blast radius:* Fails #223 Option B adoption rule and leaves race conditions untested.

### Decision 3: Safety-path authority takeover, lost-GCS continuation, teleop release (`OPEN-Q-3` Option 1), and disarm
- **Option A (Recommended):** Implement owner points 4–5 and approved `OPEN-Q-3` Option 1 inside `MavlinkEdgeAdapter`: GCS `HEARTBEAT` silence continues `Running` to `Completed -> HoldPosition` while local trunk (`<= 200 ms`) and finite 2D pose stay healthy; `DirectCrsfOverride`, `McuFailsafe`, trunk/pose loss, `NAV_LOITER_UNLIM`, and `DO_SET_MODE(HoldPosition)` immediately pause `Running -> Paused` (preserving `current_seq`) and stage `HoldPosition` with no auto-resume; valid `#84` or `DO_SET_MODE(TeleopVelocity)` pauses `Running -> Paused` (bursting `#42 PAUSED`) while letting live `P2` `TeleopVelocity` steer and switching to `P3` `HoldPosition` on explicit `Hold` or `> 300 ms` teleop expiry (standalone teleop keeps existing zero-velocity clamp); disarm resets the runner to `Idle` (preserving waypoints) and replaces active mission `AutonomousVelocity` with `HoldPosition` so re-arming cannot lunge and requires fresh `MISSION_START`.
  - *Cost / Blast radius:* `MavlinkEdgeAdapter` state transitions only; zero change to `bbcore::CommandMux` `P1`/`P4` laws. *Forecloses:* Surprise auto-resume after RC/teleop/blackout or post-disarm velocity replay. *Adopter seam:* Operators always regain immediate manual control and predictable `HoldPosition` on release; doing nothing would leave `MISSION_*` ignored.
- **Option B:** Immediate `HoldPosition` on teleop takeover (ignoring pilot sticks) or auto-resume after RC override release.
  - *Cost / Blast radius:* Violates approved `OPEN-Q-3` Option 1 and owner point 5 ("no surprise auto-resume").

### Decision 4: Clean-room planar line-segment Pure Pursuit over `bbsim::Wgs84Origin`
- **Option A (Recommended):** Project `(x, y)` `1e-7 deg` waypoints via `bbsim::Wgs84Origin::unproject_to_ned_f64` (`physics.rs:193-206`), track line segment `A -> B` (`A` = previous waypoint or captured pose on start/resume/set-current) with first-principles planar Pure Pursuit (Coulter 1992, `L_d = max(2.0 * cruise_speed, accept_radius)`, `Rover` `2.0 m/s`/`2.0 m`, `SurfaceBoat` `1.5 m/s`/`3.0 m`, `param2` override `[0.5, 50.0] m`), emitting finite `AutonomousVelocity { vx_m_s, vy_m_s, vz_m_s: 0.0, yaw_rate_rad_s: 0.0 }` driven into existing `mix_rover`/`mix_surface_boat` (`mixer.rs:765-915`).
  - *Cost / Blast radius:* Pure `f64` geometry (~80 lines in `mission.rs`), zero `bbcore` edits, independent geometric oracle. *Forecloses:* Cross-track drift accumulation on long legs or cross-current sweeps. *Adopter seam:* Use the existing SITL `Wgs84Origin` for projection. Keep adapter constructors unchanged and omit the public origin setter.
- **Option B:** Direct point-to-waypoint carrot pursuit without line-segment cross-track projection.
  - *Cost / Blast radius:* Allows unbounded lateral bow-out under `SurfaceBoat` cross-current drift and wide Rover hairpin overshoot.

## Risks / Trade-offs

- **All evidence is `modelled` / `compile-checked`:** No physical hardware run in Slice 2; real-world GPS/EKF noise waits for hardware EKF (`#51` / M2.1).
- **Live UDP test wall-clock time:** `bbnav sitl` runs on a 1 ms real-time tick (`sitl.rs:568`); compact multi-leg sweeps (`~6-8 m` legs, `6.5 m` lane spacing `> 2 * 3 m` Rover min turn radius) keep integration runtime fast while proving true `180°` hairpins and cross-current crabbing.
- **Zero gate files:** `Taskfile.yml`, `.github/workflows/`, `.agents/review-policy.json`, and `.agents/hosts/` stay untouched.

## Migration Plan

1. Obtain formal proposal approval (`Approved-by:` / `Judged-by:`) on this digest and clear Task `1.1`.
2. Execute Tasks `2.1`–`5.1`: promote contract §§ 2–5, implement `bbnav::mission` + `MavlinkEdgeAdapter` + `EdgeVehicle` wiring, add independent-oracle unit/history/live-UDP SITL tests, run scoped `cargo mutants`, `task verify`, and `cargo clean`, pass CI + cross-provider review, and archive in one docs-only commit. Rollback: `git revert`.

## Open Questions

None. All design parameters are settled by the owner's 7-point contract (`#223` `issuecomment-8192107244`), `#43` download initiation (`PR #225` `issuecomment-8192395066`), and owner-approved Option B + `OPEN-Q-3` Option 1 (`PR #225` `Approved-by: cglusky (2026-12-29) sha256:f0195f296579`). Only formal proposal approval on this digest remains to clear Task `1.1`.
