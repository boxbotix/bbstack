# Design: Live MAVLink v2 UDP edge on `bbnav trunk` (`DirectBench`, `--mavlink-peer`)

## Context

Inventory opened on `origin/main` at `73a3a2b`:
- `crates/bbnav/src/main.rs:75-202`: `run_trunk_session` takes `recorder_rx` first (`:80-84`), starts `--foxglove-listen` (`:85-99`) before `create_recording` (`:102`) so bind errors leave no partial `.mcap`, runs `drive_trunk_until_exit_or` (`:133`), and joins recorder / stops live server (`:135-159`).
- `crates/bbnav/src/trunk.rs:98-180,185-249`: `TrunkConfig` and `parse_trunk_args` handle `--serial-port`, `--baud`, `--duration-ms`, `--bench-hold`, `--mcap-out`, `--foxglove-listen`, `--sysid` (`1..=255`); `--mcap-out` / `--foxglove-listen` auto-enable `tap_capacity = Some(DEFAULT_TAP_CAPACITY)` (`:244-246`).
- `crates/bbnav/src/trunk.rs:273-305,368,531-537,1142-1292,2081-2142`: `CompanionTrunkHandle` owns `boot`, `next_cmd_revision`, `mode_tx`, `health_rx`, `tap`, and background tasks; `CompanionTrunkCore::invalidate_boot_session()` increments `boot_session_epoch` and clears `latest_telemetry`, `mcu_domain`, and `mcu_param_status`, though `TrunkHealthSnapshot` does not yet expose `boot_session_epoch`. `drive_trunk_until_exit_or` takes ownership of `CompanionTrunkHandle` and drives `--bench-hold` (`:2124-2135`).
- `crates/bbnav/src/sitl.rs:536-742,788-856`: `EdgeVehicle`, `drain_telemetry_tap`, `dispatch_datagram`, `send_frames`, and `run_edge` implement the `#24` UDP loop (`20 ms` tick, `last_peer: Option<SocketAddr>` learned from latest decoded inbound frame). `start_sitl` uses `MavlinkUdpBind::resolve`, `bind_mavlink_udp`, and prints `startup_warning()` to stderr (`:790-797`).
- `crates/bbnav/src/mavlink.rs:1844-1939,2036-2055,2130-2169,2356-2405,2580-2606,2805-2850,2951-3001`: `MavlinkUdpBind::resolve` enforces `#41` loopback-only default and `UntrustedNetworkTelemetryOnly` with override; `MavlinkEdgeAdapter::new` requires `system_id` in `1..=254`; `poll_outbound` updates `self.domain` on `Loaded` + `Some(d)`, emits `MAV_STATE_CRITICAL` + `#253 STATUSTEXT` on param faults, zeroes latched `TeleopVelocity` on `DirectCrsfOverride`/`McuFailsafe`, withholds `#31` when `AttitudeObservation::Unavailable` and `#32`/`#33` when `None`, and emits immediate `#0 HEARTBEAT` + `#253 STATUSTEXT` on authority/arming/deadman/health-flag edges. `MAV_CMD_USER_1` is denied outside `SitlLocal`; `ARM_DISARM` is denied (`#90`).
- `firmware/bbpilot/src/main.rs:230-257`: `CommandMux` runs at `1 kHz`, `board.enforce_disarmed()` holds `PE6` (`nARMED`) high-Z and PWM disarmed (`:233`), and `McuTelemetry` publishes placeholder `quat_wxyz = [1, 0, 0, 0]` (`:248`) with no RC link-health bit.
- `docs/hardware/bench-wiring.md:420-424`: Gate 4 specifies `bbops` as the sole M1 GCS over `:14550` with `--mavlink-udp`, `--mavlink-allow-network-bind`, and `--mavlink-peer`, unsigned LAN telemetry-only with `#76` denied, `#31`/`#32`/`#33` withheld pre-EKF, and immediate transition bursts.

## Goals / Non-Goals

- **Goals:** Shared MAVLink v2 UDP edge loop backing both `bbnav sitl` (`SitlLocal`) and `bbnav trunk` (`DirectBench`); `--mavlink-udp`, `--mavlink-allow-network-bind`, and `--mavlink-peer` on `bbnav trunk`; safe pre-EKF, unknown-domain, reboot, and `--bench-hold` handling; host integration tests over `tokio::io::duplex` against `McuTrunkEndpoint` + `CommandMux`.
- **Non-Goals:** `#95` signing CLI flags (`--mavlink-signing-key`), `#90` companion arming, `bbcore`/`bbwire`/firmware edits, lifting `board.enforce_disarmed()`, `--mavlink-peer` on `bbnav sitl`, or generic-GCS/QGC qualification (`#108`).

## Decisions

### Decision 1 (`OPEN-Q-1`): `--mavlink-peer` validation and untrusted-network destination pinning
- **Option A (Recommended):** Validate `--mavlink-peer <ip:port>` as a literal `SocketAddr` with non-zero port, non-unspecified/non-multicast/non-broadcast IP, same IP family as `--mavlink-udp`, and loopback IP whenever `--mavlink-udp` is loopback. Pass `initial_peer: Option<SocketAddr>` into the shared edge loop (`last_peer = initial_peer`). On `LoopbackTrusted`, a later decoded inbound datagram updates `last_peer = Some(src)`. On `UntrustedNetworkTelemetryOnly`, an explicit `--mavlink-peer` stays pinned so unauthenticated LAN packets (including Gate 4 denied-command probes from another socket/host) cannot hijack `bbops`'s telemetry stream, while `#77 COMMAND_ACK(DENIED)` replies still go to `src` and omitting `--mavlink-peer` still learns from the first decoded inbound frame.
  - *Cost:* ~15 LoC in validation + 1 guard in `run_edge`. *Blast radius:* `bbnav::trunk`, `bbnav::mavlink_udp`. *Forecloses:* Dynamic LAN peer switching when `--mavlink-peer` is explicitly supplied on an unsigned network bind.
- **Option B:** Always replace `last_peer` with `src` on every decoded inbound frame regardless of ingress.
  - *Cost:* 1 line (`let mut last_peer = initial_peer`). *Blast radius:* Any LAN host or Gate 4 command-denial test socket sending a decoded MAVLink frame steals periodic telemetry from `bbops`. *Forecloses:* Protecting `--mavlink-peer` against untrusted LAN redirection.
- **Option C:** Always pin `last_peer` whenever `--mavlink-peer` is set, even on `LoopbackTrusted`.
  - *Cost:* Same as A. *Blast radius:* A local GCS started on a different port after `--mavlink-peer` cannot take over telemetry. *Forecloses:* Initial-destination semantics on loopback.
- **Adopter seam:** `bbnav sitl` passes `initial_peer: None` (unchanged); `bbnav trunk` passes `cfg.mavlink_peer`. Omitting `--mavlink-peer` preserves learn-on-first-inbound behavior.

### Decision 2 (`OPEN-Q-2`): Keyless `#41` bind policy on `bbnav trunk` (defer `#95` signing CLI wiring)
- **Option A (Recommended):** Use `MavlinkUdpBind::resolve` and keyless `MavlinkEdgeAdapter::new` in `bbnav trunk`, keeping non-loopback binds strictly `UntrustedNetworkTelemetryOnly` with the `#41` stderr warning and zero forwarded commands. Leave `--mavlink-signing-key` / `resolve_signed` / `new_signed` CLI wiring to a dedicated follow-up issue.
  - *Cost:* Minimal; directly matches `#106` DoD and `docs/hardware/bench-wiring.md:420-424`. *Blast radius:* `bbnav` only. *Forecloses:* Signed LAN command authority from `bbnav trunk` until that follow-up lands.
- **Option B:** Also wire `--mavlink-signing-key <path>` and `--mavlink-link-id <u8>` (`NetworkSigned`, wall-clock signing timestamps) in `#106`.
  - *Cost:* +120 LoC plus clock/key CLI validation and signed integration tests unrequested by `#106` or M1 Gate 4. *Blast radius:* Enables real-board LAN command ingress immediately. *Forecloses:* Keeping M1 Gate 4 strictly telemetry-only on LAN.
- **Adopter seam:** Operators on a bench LAN pass `--mavlink-udp 0.0.0.0:14550 --mavlink-allow-network-bind --mavlink-peer <bbops:14550>` and get telemetry-only mode; doing nothing leaves `bbnav trunk` with no UDP socket (`tx_cmds == 0`).

### Decision 3 (`OPEN-Q-3`): Exclusive command ownership, unknown/rebooted MCU gating, and pre-EKF `DirectBench` inputs
- **Option A (Recommended):** (1) Reject `--bench-hold` combined with `--mavlink-udp`, reject `--mavlink-allow-network-bind` / `--mavlink-peer` without `--mavlink-udp`, and reject `--sysid 255` when `--mavlink-udp` is set (`TrunkConfig::validate`). (2) On `DirectBench`, withhold outbound telemetry until the first `McuTelemetry` arrives; gate trusted loopback inbound commands (`#76`, `#84`) until `Loaded` `McuTelemetry` confirms `VehicleDomain` (answering `#76` with `MAV_RESULT_DENIED` and dropping `#84` while unknown/param-faulted, while still updating `last_peer` on inbound frames and emitting `MAV_STATE_CRITICAL` + `#253 STATUSTEXT` on param faults per `#89`); expose `boot_session_epoch` on `TrunkHealthSnapshot` and clear cached telemetry, adapter staged mode (`clear_staged_mode`), and trunk staged command (`clear_command_mode`) whenever `boot_session_epoch` changes. (3) Populate `EdgeStateInput` with `AttitudeObservation::Unavailable`, `MainloopLoad::UNAVAILABLE`, `GroundContact::Unknown`, `local_position: None`, `global_position: None`, and `crsf_link_healthy: telemetry.active_authority == ControlAuthority::DirectCrsfOverride` (with `// shortcut:` tags).
  - *Cost:* ~45 LoC across `trunk.rs`, `mavlink.rs`, and `mavlink_udp.rs`; zero `bbwire`/MCAP schema change. *Blast radius:* Prevents dual-producer fights, placeholder-Quadcopter `DO_SET_MODE` acceptance on Rover/Boat, stale command replay across MCU reboot, and fabricated RC/attitude health. *Forecloses:* Simultaneous `--bench-hold` + `--mavlink-udp` or issuing loopback commands before MCU link/param lock.
- **Option B:** Allow `--bench-hold` + `--mavlink-udp`, default `DirectBench` domain to `Quadcopter` before first telemetry, retain staged commands across MCU reboots, and hardcode `crsf_link_healthy: false` (or `true`).
  - *Cost:* Slightly fewer lines. *Blast radius:* `--bench-hold` fights MAVLink staging or contradicts `HEARTBEAT.custom_mode`; a Rover/Boat accepts Quadcopter `DO_SET_MODE` pre-telemetry; rebooted MCUs receive stale commands; `crsf_link_healthy` lies during `P1` or RC loss. *Forecloses:* Fail-closed domain/reboot boundaries.
- **Adopter seam:** Bench runs use either `--bench-hold` (Gate 3) or `--mavlink-udp` (Gate 4); after an MCU power cycle, loopback operators re-issue mode commands; pre-EKF `#31`/`#32`/`#33` stay withheld and `BODY_NED` `#84` is rejected until M2.1 EKF lands.

## Physical outcomes (`.agents/rules/safety-path.md`)

Compatible with standing rulings `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` §5. Physical motors and `PE6` (`nARMED`) remain held disarmed on hardware by `firmware/bbpilot/src/main.rs:233` (`board.enforce_disarmed()`). All `#106` evidence is `modelled` (host duplex tests against `McuTrunkEndpoint` + `CommandMux`, `cargo-mutants`) and `compile-checked` (firmware ELFs untouched/checked); hardware bench runs are Gate 4 (`docs/hardware/bench-wiring.md:420`), not CI.

| Case | Edge & trunk | Board `CommandMux` & actuators |
| --- | --- | --- |
| Passive `--mavlink-udp` (no inbound commands) | `current_companion_mode == None`; `tx_cmds == 0` | Unchanged (`P1` if RC override on, else `P4 McuFailsafe`); motors/`PE6` disarmed |
| Unsigned LAN bind (`--mavlink-allow-network-bind`) | `#41` stderr warning; `UntrustedNetworkTelemetryOnly`; telemetry to `--mavlink-peer`; `#76` `DENIED`, `#84` dropped | Zero commands sent; authority unchanged; motors/`PE6` disarmed |
| Loopback before `Loaded` telemetry or on param fault | `#76` `DENIED`, `#84` dropped; param fault emits `MAV_STATE_CRITICAL` + `#253 STATUSTEXT` | Zero commands sent; faulted mux stays disarmed `McuFailsafe(Disarm)`; motors/`PE6` disarmed |
| Loopback `NAV_LOITER_UNLIM` / `DO_SET_MODE` (matching domain) | `ACCEPTED`; stages `HoldPosition` / zeroed mode at `50 Hz` once clock locked | With RC override off: `P3 CompanionAutonomous` (or `P2` for teleop); RC override on retains `P1`; motors/`PE6` disarmed |
| Loopback `#84` `LOCAL_NED` teleop, then silence `> 300 ms` | Stages `TeleopVelocity` with datagram receipt timestamp; clamps to zero past `300 ms` + edge burst | `P2 CompanionTeleop` then zero-velocity deadman by `300 ms` (`source_age_us`); `BODY_NED` rejected pre-EKF; motors/`PE6` disarmed |
| Loopback `ARM_DISARM` or `MAV_CMD_USER_1` | Answered `MAV_RESULT_DENIED`; no staged change (`#90` / `DirectBench != SitlLocal`) | No arm/disarm or fault; motors/`PE6` disarmed |
| Trunk cable pull (`> 200 ms`) or `bbnav trunk` exit | Trunk enters `Stale`, stops encoding commands; edge bursts `#0 HEARTBEAT` + `#253 STATUSTEXT` | RC override off -> `P4 McuFailsafe` (`failsafe_count += 1`); RC override on -> stays `P1`; reconnect zeroes latched teleop |
| MCU reboot while `bbnav trunk` stays open | `boot_session_epoch` advances; cached telemetry and staged mode cleared | Fresh MCU boot receives zero stale commands until re-commanded; motors/`PE6` disarmed |

## Risks / Trade-offs

- **20 ms edge tick cadence:** Shared `SITL_EDGE_PERIOD_US` (`20 ms`) is exact for `1 Hz` `#0` and `2 Hz` `#1` (the only active pre-EKF streams on `DirectBench`); `20 Hz` kinematics cadence remains tracked in `#113` (M2).
- **Pre-EKF shortcuts:** `AttitudeObservation::Unavailable` and `crsf_link_healthy = (active_authority == DirectCrsfOverride)` are tagged `// shortcut:` until M2.1 EKF / wire RC health arrive.

## Migration Plan

1. Obtain proposal approval on `proposal.md`, `design.md`, and `specs/mavlink-edge/spec.md`, clearing Task 1's hold.
2. Add `TrunkCommandHandle` + `boot_session_epoch` + CLI flags/validation in `trunk.rs` and `clear_staged_mode` in `mavlink.rs`; extract shared UDP edge loop into `crates/bbnav/src/mavlink_udp.rs`; wire `sitl.rs` and `main.rs`.
3. Add independent-oracle duplex tests against `McuTrunkEndpoint` + `CommandMux`, run `cargo-mutants` and `task verify`, complete review, and archive. Rollback: `git revert` the squash commit.

## Open Questions

- **`OPEN-Q-1` (Decision 1, needs ruling):** Recommended **Option A** (literal validated `--mavlink-peer`, pinned on `UntrustedNetworkTelemetryOnly`, updatable by inbound sender on `LoopbackTrusted`).
- **`OPEN-Q-2` (Decision 2, needs ruling):** Recommended **Option A** (keyless `#41` bind policy on `bbnav trunk`, deferring `#95` signing CLI flags to a follow-up issue).
- **`OPEN-Q-3` (Decision 3, needs ruling):** Recommended **Option A** (reject `--bench-hold` + `--mavlink-udp`, gate loopback commands until `Loaded` telemetry and clear on MCU reboot, conservative pre-EKF `DirectBench` inputs).
