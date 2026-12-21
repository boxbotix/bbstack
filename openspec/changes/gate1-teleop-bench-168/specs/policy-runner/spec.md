## ADDED Requirements

### Requirement: Posture-gated bblink IPC teleop and supervisory integration in bbnav
`crates/bbnav` SHALL provide an RNS-free `#128` `0600` UDS + `Ed25519` client (`bbnav::bblink_ipc`) gating commands on current-boot `Loaded` domain and `ClockSync`, preserving creation-derived `300 ms` deadman across Rover `TeleopVelocity` and Biped `Walk` `PolicySupervisor`, coordinating `CrouchSafe`/`Hold`/`Stand`/`Walk`/`Disarm`/one-shot `Arm`, emitting `LinkState`-paced `0xB1` `UxsTelemetry`, and clearing staging/history on reboot or disconnect.

#### Scenario: End-to-end Indoor Rover and 13-DoF Biped teleop, posture transitions, 300 ms deadman, and mid-walk kill to P1_CROUCH_SAFE
- **WHEN** `bblink` + `bbnav` run over UDS + loopback UDP + `tokio::io::duplex` against `VirtualReflexNode` (`Rover` and 13-DoF `Biped` with `PolicyRunner` + `LeggedPostureSupervisor`) across pre-boot denial, `Disarm` -> neutral -> `Arm` (`RcPolicy::Optional`), `Stand` (rejecting velocity), `Walk` with live `TeleopVelocity` expiring past `300 ms`, `CrouchSafe` (`BellyFlopPerch`), `Disarm`, LoRa velocity rejection, and simulated mid-walk companion kill (closing the duplex trunk)
- **THEN** Rover clamps velocity to zero at `> 300 ms` total creation-to-MCU age, Biped holds zero-twist policy in `Stand`, walks and clamps to balanced zero-twist in `Walk` past `300 ms`, executes `700 ms` `P1_CROUCH_SAFE` -> `0 W` on `CrouchSafe`, `Disarm`, and mid-walk companion kill (disarming `CommandMux` on fault/disarm), and streams route-matched `0xB1` `UxsTelemetry` back to ground IPC
