## MODIFIED Requirements

### Requirement: Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
`bbnav::mavlink` SHALL provide a clean-room, sans-I/O MAVLink v2 (`0xFD`, MIT `mavlink/mavlink` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`; zero GPLv3 or non-`bbnav` imports) codec for 17 `0xB1` messages (`#0`, `#1`, `#31`, `#32`, `#33`, `#76`, `#77`, `#84`, `#253`, plus integer mission `#42`, `#43`, `#44`, `#45`, `#46`, `#47`, `#51`, `#73`) and the 32-bit `0xB1` `HEARTBEAT.custom_mode` bitfield, rejecting `#39`, `#40`, `#41`, `#70`, `PARAM_*`, and `SETUP_SIGNING`.

#### Scenario: Lossless 0xB1 custom_mode bitfield round-trip, golden v2 wire parity, and out-of-contract frame rejection
- **WHEN** all valid `(LinkTier, HealthFlags, VehicleDomain, CompanionMode, ControlAuthority, armed)` tuples and invalid magic/nibble words are coded, and all 17 contract messages are tested with trailing-zero trimming, zero-extension, and `SYS_STATUS.load` `[0..=1_000]` bounds against `common.xml` fixtures and an independent X.25 CRC oracle
- **AND** chunked streams with bad CRCs, damaged headers, MAVLink v1 (`0xFE`), `#70`, `PARAM_*`, `#39`, `#40`, or `#41` hit `MavlinkStreamParser`
- **THEN** valid `0xB1` tuples round-trip, invalid words return typed `CustomModeError`, and all 17 messages match exact `common.xml` field layouts, trimming, and `CRC_EXTRA`
- **AND** excluded IDs fail with `UnsupportedMessageId`, and unverified headers or bad checksums resynchronize byte-by-byte to the next `0xFD` without trusting unverified payload lengths

## ADDED Requirements

### Requirement: 0xB1 integer waypoint mission wire contract
`docs/architecture/mavlink-0xb1-mission-contract.md` SHALL be the single normative source for the `0xB1` waypoint mission wire contract (`#223`/`#224`/`boxbotix/bbops#165`), pinning layouts, field validation, rejection codes, command preconditions, and physical outcomes once (distinguishing `common.xml` definitions, the owner's seven points, profile-specific rules, and zero-count upload vs empty-store download) for conformance by `#224` and `bbops#165`.

#### Scenario: Single normative contract document conforms to pinned common.xml and the owner's seven points
- **WHEN** `docs/architecture/mavlink-0xb1-mission-contract.md` is audited against `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` and `#223` `issuecomment-8192107244`
- **THEN** its tables pin the 8 integer mission messages (`#42`–`#47`, `#51`, `#73`), field validation, `MAV_MISSION_RESULT` codes, `COMMAND_LONG` (`300`/`193`/`224`) preconditions, and physical outcomes once, separating XML definitions, owner rules, and profile-specific field rules
- **AND** it distinguishes zero-count upload (`MAV_MISSION_INVALID`) from empty-store download (`#44` `count = 0`, no item requests), and preserves retryable transfer, single-shot actuation, healthy lost-link continuation to final `HoldPosition`, takeover pause without auto-resume, and disarm to `Idle`

### Requirement: Sans-I/O integer MISSION_* wire codecs and Slice-1 ignored-message deferral
`bbnav::mavlink` SHALL export pure, panic-free, sans-I/O `common.xml` codecs, `CRC_EXTRA`, and enum/command constants conforming to `docs/architecture/mavlink-0xb1-mission-contract.md` (`#42`–`#47`, `#51`, `#73`, `MAV_FRAME_GLOBAL*_INT`, `MAV_CMD_NAV_WAYPOINT`, `300`, `193`, `224`). In Slice 1 (`#223`), `MavlinkEdgeAdapter` SHALL add the eight variants to `evaluate_trusted`'s existing ignored-message arm (marking `#224` deferral) and leave command dispatch and ingress checks unchanged.

#### Scenario: Golden integer MISSION_* wire codecs, #43 extension trimming, fuzz-resync, and unchanged Slice-1 ingress/dispatch
- **WHEN** all 8 integer mission messages (including `#43` trimmed `mission_type = 0` and populated v2 extension) are coded against `common.xml` fixtures and an independent bitwise X.25 CRC oracle, interleaved with noise, bad CRCs, and excluded `#39`/`#40`/`#41` in `MavlinkStreamParser`
- **AND** decoded `MISSION_*` frames and addressed/off-target `300`/`193`/`224` `COMMAND_LONG`s hit `MavlinkEdgeAdapter` across `LoopbackTrusted`, `UntrustedNetworkTelemetryOnly`, and `NetworkSigned` (admitted and failed admission) during active teleop
- **THEN** all 8 messages match the wire tables and `CRC_EXTRA` in `docs/architecture/mavlink-0xb1-mission-contract.md`, excluded `#39`/`#40`/`#41` fail with `UnsupportedMessageId`, and `MavlinkStreamParser` resynchronizes linearly across all chunk sizes
- **AND** `MavlinkEdgeAdapter` ignores `MISSION_*` frames with zero mission-induced `CompanionMode` changes, preserves `300_000 us` teleop deadman expiry, answers addressed `300`/`193`/`224` with `UNSUPPORTED` (admitted trusted) or `DENIED` (telemetry-only), and stays silent on failed signed admission and off-target commands
