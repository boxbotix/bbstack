## ADDED Requirements

### Requirement: Loopback-default MAVLink UDP bind policy
`bbnav::mavlink` SHALL resolve the MAVLink UDP bind from a literal IP socket address plus an explicit network override, and SHALL never resolve hostnames. Only `127.0.0.0/8` and `::1` resolve to `EdgeIngress::LoopbackTrusted`. Every other address is a network bind. A network bind SHALL fail with a typed error without the override, and SHALL resolve to `EdgeIngress::UntrustedNetworkTelemetryOnly` with a startup warning when the override is given.

#### Scenario: Address classification and off-host reachability of the default bind
- **WHEN** the resolver is given loopback, unspecified, LAN, IPv4-mapped and hostname addresses with and without the override, and a default-policy socket is sent a datagram at a non-loopback host address that a positive control shows delivering
- **THEN** only `127.0.0.0/8` and `::1` resolve trusted without a warning, other addresses fail without the override and resolve untrusted with a warning when it is given, hostnames fail as non-literal, and the default-policy socket receives nothing

### Requirement: Bind-derived EdgeIngress fixed at construction
`MavlinkEdgeAdapter` SHALL take its `EdgeIngress` only at construction, with no implicit default and no runtime setter. The bind helper SHALL re-check the bound socket's local address against the resolved trust, so that trust follows the bound address and no peer can claim it.

#### Scenario: Commands from a resolved network bind are denied end to end
- **WHEN** an adapter built from a resolved network bind receives `MAV_CMD_COMPONENT_ARM_DISARM` with `param1` `1.0` and `0.0`, mode-switch commands and `#84` setpoints
- **THEN** every command is answered `MAV_RESULT_DENIED`, no companion command is staged, and no setpoint is applied
