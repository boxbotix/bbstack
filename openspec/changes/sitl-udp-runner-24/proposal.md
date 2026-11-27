# Proposal: Live Loopback MAVLink UDP Multi-Vehicle SITL Runner and Fault Lab

Track: `design` (adds a `bbnav sitl` boot path and a spec Requirement; touches `crates/bbnav/src/main.rs` and `mavlink.rs`; decides how simulated vehicles arm, fail safe and yield to the safety pilot; touches `mavlink-edge` and a new `sitl-runner` capability)
Addresses: #24 (epic #21); adopts #41's bind policy and #47's simulated MCU
Author: `claude` (`opus`, `high`)
Approved-by: coby (2026-11-27) sha256:bf9ff20f6468

## Decisions you are making by approving

- When someone runs `bbnav sitl`, it starts the listed simulated vehicles (for example a quad, a rover and a boat) on the real companion trunk and simulated-board code, behind one MAVLink UDP address that defaults to `127.0.0.1:14550`. All vehicles share that one address and are told apart by system id (`OPEN-Q-1`).
- When a ground station has not sent anything yet, the simulator sends it nothing; telemetry goes to whoever last spoke. bbops works this way; QGroundControl's listen-only autoconnect does not see the vehicles until a fixed-destination flag is added (`OPEN-Q-2`).
- When an operator wants a simulated vehicle armed, they flip its simulated safety-pilot arm switch with a new fifth parameter on the lab command. The simulated board then applies its normal arming checks. MAVLink arm stays refused until #90 (`OPEN-Q-3`).
- When the lab command asks for a trunk blackout, a safety-pilot override or drift, the simulated vehicle gets exactly that: the wire goes silent both ways, the override switch flips, or water current (boat) or wind (quad) changes. The rover ignores drift. On a network address every lab command is refused.
- When a vehicle loses its companion for more than 200 ms, it does what the real board does: it disarms if it has not launched, otherwise the quad descends, the rover brakes and the boat cuts thrust. Its companion takes control back if it is still armed when the link returns.
- The real board is not touched: `bbnav trunk` gets no MAVLink socket here. That, and the bench check where QGroundControl watches the real vehicle, move to a follow-up issue (`OPEN-Q-4`).
- `bbnav sitl` does not record `.mcap` files or serve Foxglove in this change; simulator ground-truth recording moves to a follow-up issue (`OPEN-Q-5`).

## Why

#24 is the first place MAVLink, the companion trunk and the simulator run together. The pieces are on `main`: the bind policy (#41, `crates/bbnav/src/mavlink.rs:1407-1478`), a sans-I/O edge adapter that already decodes `MAV_CMD_USER_1` into a `SitlFaultDirective` nobody consumes (`:1595-1606`, `:2188-2210`), the trunk over any byte stream (`crates/bbnav/src/trunk.rs:1228`) and the firmware-faithful simulated board (#47, `crates/bbsim/src/reflex_node.rs:95-262`). No socket, CLI or runner joins them, and bbops has nothing to connect to.

## What Changes

- `bbnav sitl --vehicles quad,rover,boat [--sysid-base 1] [--mavlink-udp 127.0.0.1:14550] [--mavlink-allow-network-bind] [--duration-ms N]`: binds through `MavlinkUdpBind::resolve` + `bind_mavlink_udp`, prints `startup_warning()`, and runs one `VirtualReflexNode` + `CompanionTrunkCore` pair per vehicle over `tokio::io::duplex`, sysids `base..base+n-1` (≤ 254).
- One edge loop in `bbnav` (socket, ingress, per-vehicle adapter + trunk handle + fault sink) that stages adapter modes on the trunk with source age, so both the adapter and the simulated board enforce the 300 ms teleop deadman.
- A per-vehicle fault shim (blackout), a synthetic CRSF receiver (arm and override switches) and drift applied to `SitlVehicle`.
- `SitlFaultDirective` gains `arm_switch_high` from `param5` (`OPEN-Q-3` A).
- A 3-vehicle `127.0.0.1:0` UDP integration test: discovery, teleop motion and deadman stop, 350 ms blackout to `McuFailsafe`, override preemption.

## Capabilities

### New Capabilities
- `sitl-runner`: the live loopback runner, its fault lab and the integration test.

### Modified Capabilities
- `mavlink-edge`: `MAV_CMD_USER_1` `param5` synthetic arm switch.

## Impact

- Code: `crates/bbnav/src/{main,lib,mavlink}.rs`, a new `crates/bbnav/src/sitl.rs`, `crates/bbnav/tests/`, `crates/bbnav/src/mcap_log.rs:12` (shortcut re-pointed). No firmware, `bbcore`, `bbwire`, `bbcrsf` or wire-format change.
- Follow-up issues: `bbnav trunk --mavlink-udp` + `--mavlink-peer` for Gate 4 (`OPEN-Q-4`/`-2`), SITL recording and ground truth (`OPEN-Q-5`).
