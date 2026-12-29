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
`docs/architecture/mavlink-0xb1-mission-contract.md` SHALL specify the 7-point `0xB1` mission contract (`#223`/`#224`/`bbops#165`): integer `MISSION_*` (`mission_type = 0`), `NAV_WAYPOINT` global-int (`5`/`6`), single-shot `COMMAND_LONG` (`300`/`193`/`224`) for 2D `Rover`/`SurfaceBoat` (`SitlLocal`), GCS-silence continuation, takeover pause-to-hold without auto-resume (disarm -> `Idle`), retriable transfer vs ADR-111 actuation, and `1..=128` / `1_500 ms` / `[0.5, 50.0] m` limits.

#### Scenario: Contract pins exact common.xml layouts, validation errors, authority takeover, and limits
- **WHEN** `docs/architecture/mavlink-0xb1-mission-contract.md` is audited against pinned `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` and `#223` `issuecomment-8192107244`
- **THEN** every message ID, byte offset, `CRC_EXTRA`, `MISSION_STATE`, `MAV_MISSION_RESULT` rejection code (`count == 0 -> INVALID`, `count > 128 -> NO_SPACE`, upload/clear while `Running -> DENIED`, `1_500 ms` timeout -> `OPERATION_CANCELLED`), and `COMMAND_LONG` precondition matches verbatim
- **AND** lost GCS `HEARTBEAT` continuation to `HoldPosition`, `P1`/`P4` 1 kHz authority, takeover `Running -> Paused` (`HoldPosition`, no auto-resume; disarm -> `Idle`), and `Rover`/`SurfaceBoat` defaults (`2.0 m/s` & `2.0 m`; `1.5 m/s` & `3.0 m`) are stated normatively

### Requirement: Sans-I/O integer MISSION_* wire codecs and Slice-1 fail-closed edge stub
`bbnav::mavlink` SHALL export pure, panic-free, sans-I/O `common.xml` codecs, `CRC_EXTRA`, and enum/command constants for `#42`, `#43`, `#44`, `#45`, `#46`, `#47`, `#51`, `#73`, `MAV_FRAME_GLOBAL*_INT`, `MAV_CMD_NAV_WAYPOINT`, `MAV_CMD_MISSION_START`, `MAV_CMD_DO_PAUSE_CONTINUE`, and `MAV_CMD_DO_SET_MISSION_CURRENT`. In Slice 1 (`#223`), `MavlinkEdgeAdapter` SHALL remain fail-closed (`InboundOutcome::none()` on `MISSION_*` frames; `UNSUPPORTED`/`DENIED` on `300`/`193`/`224`) until `#224`.

#### Scenario: Golden integer MISSION_* wire codecs, zero-trimming, fuzz-resync, and Slice-1 fail-closed MavlinkEdgeAdapter
- **WHEN** all 8 integer mission messages are coded across populated, zero-trimmed, untrimmed, and v2-extension payloads against `common.xml` fixtures and an independent bitwise X.25 CRC oracle, interleaved with noise, bad CRCs, and excluded `#39`/`#40`/`#41` in `MavlinkStreamParser`
- **AND** inbound `MISSION_*` frames and `300`/`193`/`224` `COMMAND_LONG`s reach `MavlinkEdgeAdapter` across `LoopbackTrusted`, `UntrustedNetworkTelemetryOnly`, and `NetworkSigned`
- **THEN** all 8 messages match exact `common.xml` offsets, trimming, and `CRC_EXTRA` (`28`, `132`, `221`, `232`, `11`, `153`, `196`, `38`), excluded `#39`/`#40`/`#41` fail with `UnsupportedMessageId`, and `MavlinkStreamParser` resynchronizes linearly across all chunk sizes
- **AND** Slice-1 `MavlinkEdgeAdapter` drops inbound `MISSION_*` frames with `InboundOutcome::none()` and answers `300`/`193`/`224` with `MAV_RESULT_UNSUPPORTED` (trusted) or `MAV_RESULT_DENIED` (untrusted) without mutating staged `CompanionMode`
