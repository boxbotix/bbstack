## ADDED Requirements

### Requirement: Posture-gated bblink IPC teleop and supervisory integration in bbnav
`crates/bbnav` SHALL provide an RNS-free `0600` UDS + `Ed25519` client (`bblink_ipc`, `payload_len<=281`) receiving `17 B` `LinkState` and absolute-deadline commands from vehicle `bblink` and returning `0xB1` telemetry and `CmdReject`. At age `>= 300 ms` (no next packet), Rover SHALL command zero velocity and `Walk` SHALL supply zero twist. Leaving `Walk` clears twist; `CrouchSafe` and `Disarm` request `700 ms` crouch to `0 W` (disarming on `Disarm`); `Arm` carries expiry to dispatch.

#### Scenario: End-to-end Rover and 13-DoF Biped teleop, exact 300 ms boundary with scheduling delay, Walk invalidation, pending Arm expiry, and mid-walk kill
- **WHEN** `bblink` + `bbnav` run with independent clock origins over UDS, plain IP/UDP, and `tokio::io::duplex` against `VirtualReflexNode` (`Rover` and 13-DoF `Biped`) across pre-boot denial, delayed post-signing velocity/`Arm` expiry (tight-sample fast-ground and nonzero RTT), `Arm` enqueued just before expiry and dispatched at expiry, and `Stand` (rejecting velocity)
- **AND** `Walk` twist reaches `>= 300 ms` (no next packet and with downstream trunk scheduling delay), a queued old velocity crosses `Walk -> Stand -> Walk`, `CrouchSafe`/`Disarm`/`Unavailable`-tier velocity arrive, or mid-walk companion kill occurs
- **THEN** Rover commands zero velocity and `Walk` supplies zero twist at age `>= 300 ms` (including downstream scheduling delay), queued pre-entry velocity never moves `Walk` after `Walk -> Stand -> Walk`, and expired pending `Arm` discards at trunk dispatch
- **AND** `CrouchSafe` and `Disarm` immediately request `700 ms` `P1_CROUCH_SAFE` -> `0 W` (with mux disarm on `Disarm` and mid-walk kill), `Unavailable`-tier velocity emits `CmdReject(reason=5)`, and route-matched `0xB1` `UxsTelemetry` returns to ground IPC
