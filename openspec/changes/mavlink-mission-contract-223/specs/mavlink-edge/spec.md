## ADDED Requirements

### Requirement: 0xB1 integer waypoint mission wire contract
`docs/architecture/mavlink-0xb1-mission-contract.md` SHALL publish the binding Slice-1 `0xB1` mission contract (`#223`/`#224`/`bbops#165`): § 1 wire tables and `CRC_EXTRA` for `#42`–`#47`, `#51`, `#73` (including `#43` download initiation) pinned to `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`, plus the verbatim 7-point owner contract (`#223` `issuecomment-8192107244`). `(Profile)` rules in §§ 2–5 stay provisional for `#224`.

#### Scenario: Binding wire tables and verbatim owner seven-point contract with provisional Slice-2 profile rules
- **WHEN** `docs/architecture/mavlink-0xb1-mission-contract.md` is audited against `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` and `#223` `issuecomment-8192107244`
- **THEN** § 1 pins exact wire layouts, `CRC_EXTRA`, and enum constants for `#42`–`#47`, `#51`, and `#73`, and the document quotes the owner's seven points verbatim as binding alongside `#43`
- **AND** §§ 2–5 carry an explicit status banner marking `(Profile)` behaviour rules provisional until `#224`'s approved design and history tests adopt or revise them

### Requirement: Sans-I/O integer MISSION_* wire codecs and Slice-1 ignored-message deferral
`bbnav::mavlink` SHALL export pure, panic-free, sans-I/O `common.xml` codecs, `CRC_EXTRA`, and enum/command constants conforming to `docs/architecture/mavlink-0xb1-mission-contract.md` (`#42`–`#47`, `#51`, `#73`, `MAV_FRAME_GLOBAL*_INT`, `MAV_CMD_NAV_WAYPOINT`, `300`, `193`, `224`). In Slice 1 (`#223`), `MavlinkEdgeAdapter` SHALL add the eight variants to `evaluate_trusted`'s existing ignored-message arm (marking `#224` deferral) and leave command dispatch and ingress checks unchanged.

#### Scenario: Golden integer MISSION_* wire codecs, #43 extension trimming, fuzz-resync, and unchanged Slice-1 ingress/dispatch
- **WHEN** all 8 integer mission messages (including `#43` trimmed `mission_type = 0` and populated v2 extension) are coded against `common.xml` fixtures and an independent bitwise X.25 CRC oracle, interleaved with noise, bad CRCs, and excluded `#39`/`#40`/`#41` in `MavlinkStreamParser`
- **AND** decoded `MISSION_*` frames and addressed/off-target `300`/`193`/`224` `COMMAND_LONG`s hit `MavlinkEdgeAdapter` across `LoopbackTrusted`, `UntrustedNetworkTelemetryOnly`, and `NetworkSigned` (admitted and failed admission) during active teleop
- **THEN** all 8 messages match the wire tables and `CRC_EXTRA` in `docs/architecture/mavlink-0xb1-mission-contract.md`, excluded `#39`/`#40`/`#41` fail with `UnsupportedMessageId`, and `MavlinkStreamParser` resynchronizes linearly across all chunk sizes
- **AND** `MavlinkEdgeAdapter` ignores `MISSION_*` frames with zero mission-induced `CompanionMode` changes, preserves `300_000 us` teleop deadman expiry, answers addressed `300`/`193`/`224` with `UNSUPPORTED` (admitted trusted) or `DENIED` (telemetry-only), and stays silent on failed signed admission and off-target commands
