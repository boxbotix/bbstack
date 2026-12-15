# Design: Live MAVLink v2 UDP edge on `bbnav trunk` (`DirectBench`, `--mavlink-peer`)

## Context

Inventory opened on `origin/main` at `73a3a2b`:
- `crates/bbnav/src/main.rs:75-202`: `run_trunk_session` takes `recorder_rx` first (`:80-84`), starts `--foxglove-listen` (`:85-99`) before `create_recording` (`:102`) so bind errors leave no partial `.mcap`, runs `drive_trunk_until_exit_or` (`:133`), and joins recorder / stops live server (`:135-159`).
- `crates/bbnav/src/trunk.rs:98-180,185-249`: `TrunkConfig` and `parse_trunk_args` handle `--serial-port`, `--baud`, `--duration-ms`, `--bench-hold`, `--mcap-out`, `--foxglove-listen`, `--sysid` (`1..=255`); `--mcap-out` / `--foxglove-listen` auto-enable `tap_capacity` (`:244-246`).
- `crates/bbnav/src/trunk.rs:313-319,368-372,531-537,1142-1292,1406-1440,1672-1700,2081-2142`: `CompanionTrunkCore::invalidate_boot_session()` increments `boot_session_epoch` and clears `latest_telemetry`, `mcu_domain`, and `mcu_param_status`. The writer deduplicates `StagedCommand` by `(revision, clock_lock_epoch)` (`:1684-1686`) and wakes on `reader_cmd_wake` when `ClockSync` relocks (`:1426-1428,1497-1499`), so a reboot + relock before the next edge tick would otherwise replay an old staged revision. `drive_trunk_until_exit_or` owns `CompanionTrunkHandle` and drives `--bench-hold` (`:2124-2135`).
- `crates/bbnav/src/sitl.rs:536-742,788-856`: `EdgeVehicle`, `drain_telemetry_tap`, `dispatch_datagram`, `send_frames`, and `run_edge` implement the `#24` UDP loop (`20 ms` tick, `last_peer: Option<SocketAddr>`, calling `stage` before `edge_input` at `:726-730`). `start_sitl` uses `MavlinkUdpBind::resolve`, `bind_mavlink_udp`, and prints `startup_warning()` to stderr (`:790-797`).
- `crates/bbnav/src/mavlink.rs:1844-1939,2036-2055,2130-2169,2356-2405,2580-2606,2805-2850,2951-3001`: `MavlinkUdpBind::resolve` enforces `#41`; `MavlinkEdgeAdapter::new` requires `system_id` in `1..=254`; `poll_outbound` updates `self.domain` on `Loaded` + `Some(d)`, emits `MAV_STATE_CRITICAL` + `#253 STATUSTEXT` on param faults, zeroes latched `TeleopVelocity` on `DirectCrsfOverride`/`McuFailsafe`, withholds `#31`/`#32`/`#33` when unavailable, and bursts `#0` + `#253` on edges. `MAV_CMD_USER_1` is denied outside `SitlLocal`; `ARM_DISARM` is denied (`#90`).
- `firmware/bbpilot/src/main.rs:230-257`: `CommandMux` runs at `1 kHz`, `board.enforce_disarmed()` holds `PE6` (`nARMED`) high-Z and PWM disarmed (`:233`), and `McuTelemetry` publishes placeholder `quat_wxyz = [1, 0, 0, 0]` (`:248`) with no RC link-health bit.
- `docs/hardware/bench-wiring.md:420-424`: Gate 4 specifies `bbops` as the sole M1 GCS over `:14550` with `--mavlink-udp`, `--mavlink-allow-network-bind`, and `--mavlink-peer`, unsigned LAN telemetry-only with `#76` denied, `#31`/`#32`/`#33` withheld pre-EKF, and immediate transition bursts.

## Goals / Non-Goals

- **Goals:** Shared MAVLink v2 UDP edge loop backing both `bbnav sitl` (`SitlLocal`) and `bbnav trunk` (`DirectBench`); `--mavlink-udp`, `--mavlink-allow-network-bind`, and `--mavlink-peer` on `bbnav trunk`; race-free boot-epoch command binding under the trunk lock, pre-EKF inputs, and `--bench-hold` exclusion; host integration tests over `tokio::io::duplex` against `McuTrunkEndpoint` + `CommandMux`.
- **Non-Goals:** `#95` signing CLI flags (`--mavlink-signing-key`), `#90` companion arming, `bbcore`/`bbwire`/firmware edits, lifting `board.enforce_disarmed()`, `--mavlink-peer` on `bbnav sitl`, or generic-GCS/QGC qualification (`#108`).

## Decisions

### Decision 1 (`OPEN-Q-1`): `--mavlink-peer` validation and untrusted-network destination pinning
- **Option A (Recommended, ruled Yes by judge):** Validate `--mavlink-peer <ip:port>` as a literal `SocketAddr` with non-zero port, non-unspecified/non-multicast/non-broadcast IP, same IP family as `--mavlink-udp`, and loopback IP whenever `--mavlink-udp` is loopback. Pass `initial_peer: Option<SocketAddr>` into the shared edge loop (`last_peer = initial_peer`). On `LoopbackTrusted`, a later decoded inbound datagram updates `last_peer = Some(src)`. On `UntrustedNetworkTelemetryOnly`, an explicit `--mavlink-peer` stays pinned so unauthenticated LAN packets cannot hijack `bbops`'s telemetry stream, while `#77 COMMAND_ACK(DENIED)` replies still go to `src` and omitting `--mavlink-peer` still learns from the first decoded inbound frame.
  - *Cost:* ~15 LoC in validation + 1 guard in `run_edge`. *Blast radius:* `bbnav::trunk`, `bbnav::mavlink_udp`. *Forecloses:* Dynamic LAN peer switching when `--mavlink-peer` is explicitly supplied on an unsigned network bind.
- **Option B:** Always replace `last_peer` with `src` on every decoded inbound frame regardless of ingress.
  - *Cost:* 1 line (`let mut last_peer = initial_peer`). *Blast radius:* Any LAN host or denied-command probe steals periodic telemetry from `bbops`. *Forecloses:* Protecting `--mavlink-peer` against untrusted LAN redirection.
- **Option C:** Always pin `last_peer` whenever `--mavlink-peer` is set, even on `LoopbackTrusted`.
  - *Cost:* Same as A. *Blast radius:* A local GCS started on a different port after `--mavlink-peer` cannot take over telemetry. *Forecloses:* Initial-destination semantics on loopback.
- **Adopter seam:** `bbnav sitl` passes `initial_peer: None` (unchanged); `bbnav trunk` passes `cfg.mavlink_peer`. Omitting `--mavlink-peer` preserves learn-on-first-inbound behavior.

### Decision 2 (`OPEN-Q-2`): Keyless `#41` bind policy on `bbnav trunk` (defer `#95` signing CLI wiring)
- **Option A (Recommended, ruled Yes by judge):** Use `MavlinkUdpBind::resolve` and keyless `MavlinkEdgeAdapter::new` in `bbnav trunk`, keeping non-loopback binds strictly `UntrustedNetworkTelemetryOnly` with the `#41` stderr warning and zero forwarded commands. Leave `--mavlink-signing-key` / `resolve_signed` / `new_signed` CLI wiring to a dedicated follow-up issue.
  - *Cost:* Minimal; directly matches `#106` DoD and `docs/hardware/bench-wiring.md:420-424`. *Blast radius:* `bbnav` only. *Forecloses:* Signed LAN command authority from `bbnav trunk` until that follow-up lands.
- **Option B:** Also wire `--mavlink-signing-key <path>` and `--mavlink-link-id <u8>` (`NetworkSigned`, wall-clock signing timestamps) in `#106`.
  - *Cost:* +120 LoC plus clock/key CLI validation and signed integration tests unrequested by `#106` or M1 Gate 4. *Blast radius:* Enables real-board LAN command ingress immediately. *Forecloses:* Keeping M1 Gate 4 strictly telemetry-only on LAN.
- **Adopter seam:** Operators on a bench LAN pass `--mavlink-udp 0.0.0.0:14550 --mavlink-allow-network-bind --mavlink-peer <bbops:14550>` and get telemetry-only mode; doing nothing leaves `bbnav trunk` with no UDP socket (`tx_cmds == 0`).

### Decision 3 (`OPEN-Q-3`): Exclusive command ownership, boot-epoch session check under trunk lock, and pre-EKF `DirectBench` inputs
- **Option A (Recommended, revised per judge ruling):** (1) Reject `--bench-hold` combined with `--mavlink-udp`, reject `--mavlink-allow-network-bind` / `--mavlink-peer` without `--mavlink-udp`, and reject `--sysid 255` when `--mavlink-udp` is set (`TrunkConfig::validate`). (2) Use the trunk’s existing boot epoch for `DirectBench`. Accept and refresh commands only from a `Loaded`, known-domain observation of the current boot. Carry that observation’s epoch with the staged command (`StagedCommand.boot_session_epoch: Option<u64>`) and reject a mismatched epoch under the existing trunk lock before encoding. On epoch change discard old telemetry, mode and teleop receipt time before dispatch or refresh. Require a new command after current-boot confirmation. Preserve same-boot clock recovery. Reuse the existing boot epoch and current telemetry snapshot (recording `latest_telemetry_rx_companion_us` alongside `latest_telemetry` in `CompanionTrunkCore`), avoiding a second reboot detector or enabling a broadcast tap solely for `DirectBench` (while still emitting `MAV_STATE_CRITICAL` + `#253 STATUSTEXT` on param faults per `#89`). (3) Populate `EdgeStateInput` with `AttitudeObservation::Unavailable`, `MainloopLoad::UNAVAILABLE`, `GroundContact::Unknown`, `local_position: None`, `global_position: None`, and `crsf_link_healthy: telemetry.active_authority == ControlAuthority::DirectCrsfOverride` (positive evidence only, with `// shortcut:` tags).
  - *Cost:* ~55 LoC across `trunk.rs`, `mavlink.rs`, and `mavlink_udp.rs`; zero `bbwire`/MCAP schema change. *Blast radius:* Prevents dual-producer fights, wrong-domain acceptance, placeholder attitude/RC health, and stale command replay across reboot + clock relock before the next edge tick. *Forecloses:* Simultaneous `--bench-hold` + `--mavlink-udp` or carrying commands across MCU reboots.
- **Option B:** Clear staged commands only on the next 20 ms edge tick (without carrying `boot_session_epoch` into `StagedCommand` under the trunk lock), allow `--bench-hold` + `--mavlink-udp`, or default `DirectBench` domain to `Quadcopter` before first telemetry.
  - *Cost:* Slightly fewer lines. *Blast radius:* A reboot + clock relock before the next edge tick replays the old staged command through the writer's `(revision, clock_lock_epoch)` check; `--bench-hold` fights MAVLink staging; a Rover/Boat accepts Quadcopter `DO_SET_MODE` pre-telemetry. *Forecloses:* Race-free zero-replay reboot boundaries.
- **Adopter seam:** Bench runs use either `--bench-hold` (Gate 3) or `--mavlink-udp` (Gate 4); `--mavlink-udp` does not require a tap unless `--mcap-out`/`--foxglove-listen` is set; after an MCU reboot, loopback operators issue a fresh command after current-boot confirmation, while same-boot clock loss/relock recovers seamlessly.

## Physical outcomes (`.agents/rules/safety-path.md`)

Compatible with standing rulings `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` §5. Physical motors and `PE6` (`nARMED`) remain held disarmed on hardware by `firmware/bbpilot/src/main.rs:233` (`board.enforce_disarmed()`). All `#106` evidence is `modelled` (host duplex tests against `McuTrunkEndpoint` + `CommandMux`, `cargo-mutants`) and `compile-checked` (firmware ELFs untouched/checked); hardware bench runs are Gate 4 (`docs/hardware/bench-wiring.md:420`), not CI.

| Case | Edge & trunk | Board `CommandMux` & actuators |
| --- | --- | --- |
| Passive `--mavlink-udp` (no inbound commands) | `current_companion_mode == None`; `tx_cmds == 0` | Unchanged (`P1` if RC override on, else `P4 McuFailsafe`); motors/`PE6` disarmed |
| Unsigned LAN bind (`--mavlink-allow-network-bind`) | `#41` stderr warning; `UntrustedNetworkTelemetryOnly`; telemetry to `--mavlink-peer`; `#76` `DENIED`, `#84` dropped | Zero commands sent; authority unchanged; motors/`PE6` disarmed |
| Loopback before current-boot `Loaded` telemetry or on param fault | `#76` `DENIED`, `#84` dropped; param fault emits `MAV_STATE_CRITICAL` + `#253 STATUSTEXT` | Zero commands sent; faulted mux stays disarmed `McuFailsafe(Disarm)`; motors/`PE6` disarmed |
| Loopback `NAV_LOITER_UNLIM` / `DO_SET_MODE` (matching current-boot domain) | `ACCEPTED`; stages mode tagged with `boot_session_epoch` at `50 Hz` once clock locked | With RC override off: `P3 CompanionAutonomous` (or `P2` for teleop); RC override on retains `P1`; motors/`PE6` disarmed |
| Loopback `#84` `LOCAL_NED` teleop, then silence `> 300 ms` | Stages `TeleopVelocity` with datagram receipt timestamp and `boot_session_epoch`; clamps to zero past `300 ms` + edge burst | `P2 CompanionTeleop` then zero-velocity deadman by `300 ms` (`source_age_us`); `BODY_NED` rejected pre-EKF; motors/`PE6` disarmed |
| Loopback `ARM_DISARM` or `MAV_CMD_USER_1` | Answered `MAV_RESULT_DENIED`; no staged change (`#90` / `DirectBench != SitlLocal`) | No arm/disarm or fault; motors/`PE6` disarmed |
| Same-boot trunk cable pull (`> 200 ms`) + reconnect, or `bbnav trunk` exit | Trunk enters `Stale`, stops encoding commands; edge bursts `#0` + `#253`; same-boot relock preserves matching epoch | RC override off -> `P4 McuFailsafe` (`failsafe_count += 1`); RC override on -> stays `P1`; reconnect zeroes latched teleop |
| MCU reboot + clock relock before next edge tick (with old staged `HoldPosition`) | Writer rejects mismatched `boot_session_epoch` under trunk lock before encoding; edge discards old telemetry/mode/teleop stamp before dispatch or refresh | Zero old commands reach the new mux or retake companion authority until a fresh command arrives after current-boot confirmation; motors/`PE6` disarmed |

## Risks / Trade-offs

- **20 ms edge tick cadence:** Shared `SITL_EDGE_PERIOD_US` (`20 ms`) is exact for `1 Hz` `#0` and `2 Hz` `#1` (the only active pre-EKF streams on `DirectBench`); `20 Hz` kinematics cadence remains tracked in `#113` (M2).
- **Pre-EKF shortcuts:** `AttitudeObservation::Unavailable` and `crsf_link_healthy = (active_authority == DirectCrsfOverride)` are tagged `// shortcut:` until M2.1 EKF / wire RC health arrive.

## Migration Plan

1. Obtain proposal approval on the revised `proposal.md`, `design.md`, and `specs/mavlink-edge/spec.md`, clearing Task 1's hold.
2. Add `StagedCommand.boot_session_epoch`, `latest_telemetry_rx_companion_us`, `TrunkCommandHandle`, and CLI flags/validation in `trunk.rs` plus `clear_staged_mode` / `set_domain` in `mavlink.rs`; extract shared UDP edge loop into `crates/bbnav/src/mavlink_udp.rs`; wire `sitl.rs` and `main.rs`.
3. Add independent-oracle duplex tests against `McuTrunkEndpoint` + `CommandMux` (including reboot + relock before next edge tick), run `cargo-mutants` and `task verify`, complete review, and archive. Rollback: `git revert` the squash commit.

## Open Questions

All three design questions were resolved by the hold-my-beer judge ruling (`PR #151#issuecomment-7718144980`, `codex` `gpt-6.3-astra` `medium`): `OPEN-Q-1` Yes (Option A), `OPEN-Q-2` Yes (Option A), and `OPEN-Q-3` Option A with the judge's boot-epoch session check carried into `StagedCommand` under the trunk lock and direct current-boot telemetry snapshot observation. No open design questions remain; proposal approval (`Hold: OPEN-Q proposal awaits owner approval`) stays open at the updated digest.
