## ADDED Requirements

### Requirement: Posture-gated bblink IPC teleop and supervisory integration in bbnav
`crates/bbnav` SHALL provide an RNS-free `#128` `0600` UDS + `Ed25519` client (`bblink_ipc`) receiving `LinkState` and bounded commands from vehicle `bblink` and returning `0xB1` telemetry and `CmdReject`. At age `>= 300 ms` (with no next packet), Rover SHALL command zero velocity and `Walk` SHALL supply zero twist. Leaving `Walk` clears prior twist; `CrouchSafe` and `Disarm` immediately request `700 ms` crouch to `0 W` (disarming on `Disarm`); `Arm` uses `request_network_arm_for_boot`.

#### Scenario: End-to-end Rover and 13-DoF Biped teleop, exact 300 ms boundary with scheduling delay, Walk exit hygiene, and mid-walk kill
- **WHEN** `bblink` + `bbnav` run with independent clock origins over UDS, UDP, and `tokio::io::duplex` against `VirtualReflexNode` (`Rover` and 13-DoF `Biped`) across pre-boot denial, delayed post-signing velocity/`Arm` expiry, `Disarm` -> neutral -> `Arm`, and `Stand` (rejecting velocity)
- **AND** `Walk` twist reaches `>= 300 ms` (no next packet and with downstream trunk scheduling delay), leaves and re-enters `Walk` without fresh velocity, receives `CrouchSafe`/`Disarm`/LoRa velocity, or suffers mid-walk companion kill
- **THEN** Rover commands zero velocity and `Walk` supplies zero twist at age `>= 300 ms` (including downstream scheduling delay), and re-entering `Walk` supplies zero twist until fresh post-entry velocity arrives
- **AND** `CrouchSafe` and `Disarm` immediately request `700 ms` `P1_CROUCH_SAFE` -> `0 W` (with mux disarm on `Disarm` and mid-walk kill), and route-matched `0xB1` `UxsTelemetry` returns to ground IPC
