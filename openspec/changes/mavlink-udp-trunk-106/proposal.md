# Proposal: Live MAVLink v2 UDP edge on `bbnav trunk` for bench Gate 4

Track: `design` (alters command-forwarding and authority-facing behaviour on safety-path file `crates/bbnav/src/trunk.rs` and adds `mavlink-edge` requirements)
Addresses: #106
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an operator starts the bench serial link with an initial ground-station address:** telemetry streams to that ground station immediately without waiting for the ground station to speak first; on an unsigned local-network bind, later packets from other hosts on the network receive denial replies but cannot redirect telemetry away from that configured ground station, while on a local-machine loopback bind a later local client can take over as the telemetry recipient.
- **When an operator binds the bench telemetry socket to a local-network address instead of the local machine:** the process refuses to start unless the operator explicitly opts in to a network bind, logs a loud warning at startup, runs strictly telemetry-only with every inbound command denied, and never forwards commands to the flight controller; signed network command authority remains out of scope for this change, so the vehicle's actuators stay disarmed and unaffected by network traffic.
- **When the bench link is started with the ground-station bridge enabled, or before the flight controller reports a valid vehicle type, or after the flight controller reboots:** combining the ground-station bridge with the standalone bench hold generator is refused at startup so two producers cannot fight over vehicle commands; on a local-machine loopback bind, inbound commands are refused until the flight controller confirms a valid parameter store and vehicle type, and any flight-controller reboot clears previously staged commands so stale commands are never re-sent; while flight-controller attitude and position estimators are absent, those telemetry messages stay withheld and body-frame velocity commands are refused, while physical motors and the arming enable line stay held disarmed by firmware.

## Why

`#24` built the MAVLink v2 UDP edge loop in `crates/bbnav/src/sitl.rs` and wired it only to `bbnav sitl` (`LinkTier::SitlLocal`), sending outbound telemetry solely to the latest inbound sender. Bench Gate 4 (`docs/hardware/bench-wiring.md:420-424`, aligned to `bbops` by `#118`) needs `bbnav trunk` to run that shared edge loop at `LinkTier::DirectBench` over the real serial trunk, enforce the `#41` bind policy and startup warning, and accept `--mavlink-peer <ip:port>` so telemetry reaches a listening ground station immediately.

## What Changes

- Extract the shared async MAVLink v2 UDP edge loop from `crates/bbnav/src/sitl.rs` into `crates/bbnav/src/mavlink_udp.rs`, add a cloneable command handle and `boot_session_epoch` to `crates/bbnav/src/trunk.rs`, and wire `bbnav sitl` (`SitlLocal`, `initial_peer: None`) and `bbnav trunk` (`DirectBench`, `initial_peer: cfg.mavlink_peer`) to the same loop.
- Extend `TrunkConfig` and `parse_trunk_args` (`crates/bbnav/src/trunk.rs`) with `--mavlink-udp <ip:port>`, `--mavlink-allow-network-bind`, and `--mavlink-peer <ip:port>`; enforce bind policy, peer bounds, `--bench-hold` exclusion, and `--sysid` (`1..=254`) validation before opening the serial port; and start/stop the edge in `run_trunk_session` (`crates/bbnav/src/main.rs`) before creating any `--mcap-out` file.
- Keep `DirectBench` keyless (`UntrustedNetworkTelemetryOnly` on network binds, `LoopbackTrusted` on loopback), pass pre-EKF `AttitudeObservation::Unavailable` / `MainloopLoad::UNAVAILABLE` / `GroundContact::Unknown` / `None` poses and `crsf_link_healthy` derived only from active `DirectCrsfOverride`, gate trusted inbound commands until `Loaded` `McuTelemetry` confirms `VehicleDomain`, and clear cached telemetry and staged commands on MCU reboot.
- Add independent-oracle host tests over `tokio::io::duplex` against `McuTrunkEndpoint` and `CommandMux` (plus `cargo-mutants` check) and add the `DirectBench` trunk edge requirements to `openspec/specs/mavlink-edge/spec.md`.

Out of scope: `#95` signing CLI flags (`--mavlink-signing-key`), `#90` remote arming, firmware/`bbcore`/`bbwire` edits, lifting `board.enforce_disarmed()` (`firmware/bbpilot/src/main.rs:233`), or generic-GCS / QGC qualification (`#108`).

## Impact

- `crates/bbnav/src/{mavlink_udp.rs,trunk.rs,sitl.rs,mavlink.rs,main.rs,lib.rs}`, `openspec/specs/mavlink-edge/spec.md`. No gate files touched.
