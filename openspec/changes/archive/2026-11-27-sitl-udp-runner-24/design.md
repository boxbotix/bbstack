# Design: Live Loopback MAVLink UDP Multi-Vehicle SITL Runner and `MAV_CMD_USER_1` Fault Lab (#24)

## Context

Every claim below was opened on `main` at `c1ba7d9` in this session.

- **CLI.** `bbnav` dispatches `fault-soak`, `soak`, `trunk` by first argument (`crates/bbnav/src/main.rs:195-262`); no `sitl` subcommand and no MAVLink flag exist. `TrunkConfig` carries `--sysid` for recordings only (`crates/bbnav/src/trunk.rs:97-117`, `:184-246`).
- **Bind policy (#41).** `MavlinkUdpBind::resolve` and `bind_mavlink_udp` (`crates/bbnav/src/mavlink.rs:1407-1478`), `startup_warning()` (`:1430`), `MAVLINK_NETWORK_BIND_FLAG` (`:1364`). #41 left both flags to #24 (`openspec/changes/archive/2026-11-27-mavlink-bind-policy-41/proposal.md:27`).
- **Edge adapter.** `MavlinkEdgeAdapter` is sans-I/O: `new(sysid, compid, domain, tier, ingress)` (`mavlink.rs:1653`), `poll_outbound(now, &EdgeStateInput)` (`:1804`), `handle_inbound_frame` (`:2009`) whose untrusted-ingress gate denies every command (`:2011-2033`), `current_companion_mode` with the 300 ms teleop clamp (`:1763-1779`). `MAV_CMD_USER_1` yields `SitlFaultDirective {trunk_blackout_ms, crsf_override_active, drift_ned_m_s}` only on `SitlLocal` (`:1595-1606`, `:2188-2210`). `ARM_DISARM` is denied (`:2160`, #90). Nothing consumes `SitlFaultDirective` yet.
- **Trunk.** `spawn_companion_trunk_io(reader, writer, cfg)` over any `AsyncRead`/`AsyncWrite` (`trunk.rs:1228`); `CompanionTrunkHandle::set_command_mode_at(source_us, mode)` carries source age so the MCU enforces the teleop deadman (`:1127-1146`); `latest_telemetry`, `latest_health` (`:1180-1189`). Clock is tokio wall time (`:1086`).
- **Simulated MCU (#47).** `VirtualReflexNode::{with_physics_and_rc_policy, feed_companion_bytes, feed_rc_bytes, step_1khz, poll_companion_tx, physics_mut}` (`crates/bbsim/src/reflex_node.rs:95-262`), `crsf_rc_frame(.., arm_high, override_high, ..)` (`:265`). #47's adopter seam: a 1 ms task joined to the trunk by `tokio::io::duplex`, MCU time = companion time + fixed offset. Drift setters `set_current_ned_m_s`, `set_wind_ned_m_s` (`crates/bbsim/src/physics.rs:367-382`).
- **Mux facts that shape the lab.** Arming needs a clean arm-switch cycle, neutral sticks and an active source (override on, or a fresh companion command) (`openspec/specs/crsf-mux/spec.md:22`). Armed without launch auto-disarms after 10 s (`crates/bbcore/src/mux.rs:14`, `:1583`). `McuFailsafe` before launch disarms at once; after launch it runs the domain action (`crsf-mux/spec.md:22`). `McuTelemetry` has no position field.
- **Recorder (#25).** Ground truth deferred to #24 (`crates/bbnav/src/mcap_log.rs:12`). Recording is wired only on `bbnav trunk` (`main.rs:74-193`).
- **Bench Gate 4** expects QGC on the LAN to see `:14550` telemetry from the Pi (`docs/hardware/bench-wiring.md:420`), which needs `bbnav trunk` to run the edge and to send first.

## Goals / Non-Goals

- Goals: `bbnav sitl` runs N simulated vehicles behind one loopback MAVLink v2 UDP socket on the real trunk and simulated-MCU code; `MAV_CMD_USER_1` drives blackout, override, drift and (per `OPEN-Q-3`) the synthetic arm switch; the DoD's 3-vehicle loopback integration test.
- Non-goals: firmware, `bbcore`, `bbwire` or `CommandMux` changes; MAVLink signing (#95); companion arm frame (#90); broadcast-target policy (audit F12); Reticulum; recording in `bbnav sitl` (`OPEN-Q-5`).

## Decisions

### D1. Socket topology (`OPEN-Q-1`)
- **A (recommended):** one socket from `--mavlink-udp` (default `127.0.0.1:14550`) for all vehicles. Each decoded inbound frame goes to every vehicle's adapter, which already filters on `target_system` (`mavlink.rs:2091`); outbound frames carry each vehicle's sysid. Like a MAVLink router. A `target_system = 0` frame reaches every vehicle.
- **B:** one socket per vehicle at `port + i`. More ports, no shared fan-out; bbops must open N links.

### D2. Where outbound telemetry goes (`OPEN-Q-2`)
- **A (recommended):** to the source address of the most recent decoded inbound frame; nothing is sent before a GCS speaks. bbops sends a GCS `HEARTBEAT` first. QGC autoconnect, which listens and waits, does not see the vehicles.
- **B:** also add `--mavlink-peer <ip:port>` as a fixed first destination. About 15 lines; it is what Gate 4 needs.

### D3. Arming in SITL (`OPEN-Q-3`)
MAVLink arm is denied until #90, so the lab must arm through the simulated safety pilot, as the closed-loop test does.
- **A (recommended):** each vehicle has a synthetic CRSF receiver sending link statistics plus channels every 2 ms, arm low and override low at boot. `MAV_CMD_USER_1` `param5` drives its arm switch: `1.0` high, `0.0` low, `< 0` unchanged, anything else `DENIED`. The real mux then applies its arm gate. Extends `SitlFaultDirective` with `arm_switch_high: Option<bool>`.
- **B:** raise the synthetic arm switch automatically when a vehicle first sees a companion command. No new parameter, but arming happens without an arm command.
- **C:** arm once at boot. Needs a companion command first (arm gate) and the 10 s ground-idle disarm leaves no way back.

### D4. Edge task reuse and `bbnav trunk` (`OPEN-Q-4`)
- **A (recommended):** the edge loop is one `bbnav` function taking a socket, ingress and per-vehicle `(MavlinkEdgeAdapter, CompanionTrunkHandle, fault sink)`. `bbnav sitl` calls it with `SitlLocal`. `bbnav trunk --mavlink-udp` (`DirectBench`) is a follow-up issue with Gate 4, because it puts MAVLink commands on the real board's mux.
- **B:** also wire `--mavlink-udp` / `--mavlink-allow-network-bind` on `bbnav trunk` here. The board's motors and `PE6` stay held disarmed (`firmware/bbpilot/src/main.rs:230` shortcut), but its mux authority follows MAVLink mode commands.

### D5. Recording and ground truth (`OPEN-Q-5`)
- **A (recommended):** `bbnav sitl` takes no `--mcap-out` / `--foxglove-listen`; re-point the `mcap_log.rs:12` shortcut to a new follow-up issue (one file per vehicle or a sysid-keyed channel is its own decision).
- **B:** record per-vehicle `.mcap` with `/sim/truth_pose` here. Roughly doubles the change.

### D6. Commands, position and attitude into the edge (no owner question)
- Every 20 ms (`DEFAULT_COMMAND_INTERVAL_US`) the runner stages `current_companion_mode` on the vehicle's trunk with `set_command_mode_at`, using the last `#84` receive time as source for `TeleopVelocity` and now otherwise. Both the adapter (300 ms clamp) and the MCU (source age) enforce the teleop deadman. `None` stages nothing.
- `EdgeStateInput`: attitude from trunk telemetry `quat_wxyz` (the simulator integrates it); local and global position and ground contact from `SitlVehicle` ground truth, marked `// shortcut: SITL feeds ground-truth position to the edge, replace with trunk EKF position when it crosses bbwire`.

### D7. Fault application (no owner question)
- Blackout: a per-vehicle shim between the trunk duplex and the node drops bytes in both directions until `now + param1 ms` (a wire pull). `param1 = 0` leaves an active blackout unchanged; a new value replaces it.
- Override: `param2` sets the synthetic receiver's override channel; sticks stay centred with throttle at idle.
- Drift (`param3`, `param4`): `SurfaceBoat` water current, `Quadcopter` wind `[n, e, 0]`, `Rover` no effect (still `ACCEPTED`).

### D8. Time and the test (no owner question)
- Wall-clock tokio time, one 1 ms task per vehicle with `MissedTickBehavior::Skip`; MCU time = companion time + a per-vehicle offset (`1 s × (i + 1)`) so `ClockSync` has real work. A virtual clock would mean reworking `trunk.rs`'s tokio timing; not done.
- The test asserts on the MCU clock carried in `McuTelemetry` (`uptime_us`, `active_authority`, `armed`, 250 Hz), with literal bounds: failsafe ≤ `200_000 + 4_000 us` after the last command, override ≤ `2_000 + 4_000 us` after the directive is applied (one RC frame period plus one telemetry period), teleop stop ≤ `300_000 + 4_000 us`.

### Physical outcome per case (`.agents/rules/safety-path.md`)
- **Board (`OPEN-Q-4` A):** nothing changes; no firmware, `bbcore`, `bbwire` or `bbnav trunk` edit. With B: motors and `PE6` stay disarmed; only mux authority changes. Compile-checked.
- **Sim, boot:** every vehicle disarmed, zero actuator output, `McuFailsafe`. Modelled.
- **Sim, arm (`OPEN-Q-3` A):** after a mode command and `param5 = 1`, the vehicle arms and holds still; a quad stays on the ground; never launched → disarms at 10 s. Modelled.
- **Sim, `#84` teleop:** the vehicle moves at the commanded NED velocity; 300 ms after the last setpoint it is commanded to zero velocity. Modelled.
- **Sim, blackout ≤ 200 ms:** no authority change. **> 200 ms:** `McuFailsafe` on the first tick past 200 ms; not launched → disarms; launched → quad level descent, rover brake, boat zero thrust. When bytes resume and it is still armed, companion authority returns on the next fresh command; otherwise it stays disarmed until re-armed. Modelled.
- **Sim, override on:** `DirectCrsfOverride` on the next RC frame; centred sticks at idle throttle stop the rover and boat and bring an airborne quad down. Override off → back to a fresh companion command or `McuFailsafe`. Modelled.
- **Network bind:** telemetry only; every `MAV_CMD_USER_1` is `DENIED` and the simulation is untouched. Modelled.

## Risks / Trade-offs

- Wall-clock tests on a loaded CI runner can miss a 4 ms bound; the slack is one telemetry period, and a failure prints the measured MCU times.
- `target_system = 0` teleop or fault commands move every vehicle (D1 A); intended for swarm faults, open in audit F12.
- Ground-truth position in the edge (D6) shows SITL operators positions the real vehicle cannot report yet.

## Migration Plan

One PR: edge loop + `bbnav sitl` CLI → fault shim and synthetic receiver → integration test → docs. No wire, parameter or firmware migration.

## Open Questions

- **OPEN-Q-1..5:** D1–D5 above; each recommends A.
