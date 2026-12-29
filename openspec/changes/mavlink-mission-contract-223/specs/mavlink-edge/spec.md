## MODIFIED Requirements

### Requirement: Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
`bbnav::mavlink` SHALL provide a pure, deterministic, sans-I/O MAVLink v2 (`0xFD`, zero-trimmed LE payload, X.25 `CRC-16/MCRF4XX` + `CRC_EXTRA` from MIT `mavlink/mavlink` `minimal`/`standard`/`common.xml` @ `b864fb4`, attributed in `THIRD_PARTY_NOTICES`) codec for 17 `0xB1` messages (`#0`, `#1`, `#31`–`#33`, `#76`, `#77`, `#84`, `#253`, plus `#42`–`#47`, `#51`, `#73`) and a lossless, panic-free 32-bit `0xB1` `HEARTBEAT.custom_mode` codec.

#### Scenario: Lossless 0xB1 custom_mode bitfield round-trip, golden v2 wire parity, and out-of-contract frame rejection
- **WHEN** all valid `(LinkTier, HealthFlags, VehicleDomain, CompanionMode, ControlAuthority, armed)` tuples and invalid magic/nibble words are coded, and all 17 contract messages are tested with trailing-zero trimming, zero-extension, `SYS_STATUS.load` `[0..=1_000] d%` bounds, and `STATUSTEXT` `<= 50` non-NUL ASCII/UTF-8 bounds against `common.xml` fixtures and an independent X.25 CRC oracle
- **AND** chunked streams with bad CRCs, damaged headers, out-of-range `SYS_STATUS.load`, MAVLink v1 (`0xFE`), `#70`, `PARAM_*`, `SETUP_SIGNING`, `#39`, `#40`, or `#41` hit `MavlinkStreamParser`
- **THEN** the `custom_mode` codec is lossless and panic-free, including invalid magic and out-of-range enum bytes, returning typed `CustomModeError` values; all 17 messages match exact `common.xml` field layouts, trimming, `[0..=1_000] d%` load bounds, `50`-byte non-NUL `STATUSTEXT` cap, and `CRC_EXTRA`
- **AND** no `ardupilotmega` or GPLv3 dependencies are allowed, no MAVLink imports enter `bbcore`, `bbwire`, `bbcrsf`, or `firmware/bbpilot`, excluded IDs fail with `UnsupportedMessageId`, and unverified headers or bad checksums resynchronize byte-by-byte to the next `0xFD` without trusting unverified payload lengths

#### Scenario: Exact 0xB1 HEARTBEAT custom_mode bitfield, flags, and MAV_TYPE mappings
- **WHEN** vehicle `#0 HEARTBEAT` frames are encoded and decoded across all domains, modes, link tiers, health flags, authorities, and armed states
- **THEN** `custom_mode` packs `[31:24] = 0xB1`, `[23:20] = LinkTier` (`0..=3`), `[19:16] = HealthFlags` (`{bit16: clock_sync_locked, bit17: teleop_deadman_clamped, bit18: crsf_link_healthy, bit19: companion_trunk_healthy}`), and `[15:12] = VehicleDomain` (`{0: Quadcopter, 1: Rover, 2: SurfaceBoat, 3: Biped, 4: Quadruped}`)
- **AND** `custom_mode` packs `[11:8] = CompanionMode` (`{0: Disarmed, 1: TeleopVelocity, 2: AutonomousVelocity, 3: HoldPosition, 4: LeggedJointTargets, 5: BellyFlopPerch}`) and `[7:0] = ControlAuthority` (`{0: DirectCrsfOverride, 1: CompanionTeleop, 2: CompanionAutonomous, 3: McuFailsafe}`)
- **AND** `autopilot == MAV_AUTOPILOT_GENERIC (0)`, `compid == MAV_COMP_ID_AUTOPILOT1 (1)`, `base_mode` sets `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED (1)` and `MAV_MODE_FLAG_SAFETY_ARMED (128)` reflecting `armed`, and `HEARTBEAT.type` maps `Quadcopter -> 2`, `Rover -> 10`, `SurfaceBoat -> 11`, and `Biped`/`Quadruped -> 0 (MAV_TYPE_GENERIC)`

## ADDED Requirements

### Requirement: 0xB1 integer waypoint mission wire contract
`docs/architecture/mavlink-0xb1-mission-contract.md` SHALL be the single normative source for the `0xB1` waypoint mission wire contract (`#223`/`#224`/`boxbotix/bbops#165`), pinning layouts, field validation, rejection codes, retry and staging-cancellation rules, command preconditions, and physical outcomes once (distinguishing `common.xml` definitions, the owner's seven points, profile-specific rules, and zero-count upload vs empty-store download) for conformance by `#224` and `bbops#165`.

#### Scenario: Single normative contract document conforms to pinned common.xml and the owner's seven points
- **WHEN** `docs/architecture/mavlink-0xb1-mission-contract.md` is audited against `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` and `#223` `issuecomment-8192107244`
- **THEN** its tables pin the 8 integer mission messages (`#42`–`#47`, `#51`, `#73`), field validation (`param4` `NaN` XML vs 2D profile yaw), `MAV_MISSION_RESULT` codes, `COMMAND_LONG` (`300`/`193`/`224`, with `224` `Completed -> Paused` and `MAV_RESULT_FAILED` on empty/out-of-range seq), and physical outcomes once
- **AND** it pins empty-store `#42.total = 65535` vs empty download `#44.count = 0` vs zero-count upload `INVALID`, staging cancellation on `Start`/`Continue`/`Clear`, idempotent duplicate/lost-ACK retries, healthy lost-link continuation to hold, teleop live-`P2` vs release-to-`HoldPosition` fallback without auto-resume, and disarm to `Idle`

### Requirement: Sans-I/O integer MISSION_* wire codecs and Slice-1 ignored-message deferral
`bbnav::mavlink` SHALL export pure, panic-free, sans-I/O `common.xml` codecs, `CRC_EXTRA`, and enum/command constants conforming to `docs/architecture/mavlink-0xb1-mission-contract.md` (`#42`–`#47`, `#51`, `#73`, `MAV_FRAME_GLOBAL*_INT`, `MAV_CMD_NAV_WAYPOINT`, `300`, `193`, `224`). In Slice 1 (`#223`), `MavlinkEdgeAdapter` SHALL add the eight variants to `evaluate_trusted`'s existing ignored-message arm (marking `#224` deferral) and leave command dispatch and ingress checks unchanged.

#### Scenario: Golden integer MISSION_* wire codecs, #43 extension trimming, fuzz-resync, and unchanged Slice-1 ingress/dispatch
- **WHEN** all 8 integer mission messages (including `#43` trimmed `mission_type = 0` and populated v2 extension) are coded against `common.xml` fixtures and an independent bitwise X.25 CRC oracle, interleaved with noise, bad CRCs, and excluded `#39`/`#40`/`#41` in `MavlinkStreamParser`
- **AND** decoded `MISSION_*` frames and addressed/off-target `300`/`193`/`224` `COMMAND_LONG`s hit `MavlinkEdgeAdapter` across `LoopbackTrusted`, `UntrustedNetworkTelemetryOnly`, and `NetworkSigned` (admitted and failed admission) during active teleop
- **THEN** all 8 messages match the wire tables and `CRC_EXTRA` in `docs/architecture/mavlink-0xb1-mission-contract.md`, excluded `#39`/`#40`/`#41` fail with `UnsupportedMessageId`, and `MavlinkStreamParser` resynchronizes linearly across all chunk sizes
- **AND** `MavlinkEdgeAdapter` ignores `MISSION_*` frames with zero mission-induced `CompanionMode` changes, preserves `300_000 us` teleop deadman expiry, answers addressed `300`/`193`/`224` with `UNSUPPORTED` (admitted trusted) or `DENIED` (telemetry-only), and stays silent on failed signed admission and off-target commands
