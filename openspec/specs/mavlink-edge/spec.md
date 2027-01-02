# mavlink-edge Specification

## Purpose
Defines the clean-room, sans-I/O MAVLink v2 (`0xFD`, MIT `mavlink/mavlink` `minimal.xml` + `standard.xml` + `common.xml` 22-message allowlist) edge codec in `bbnav::mavlink`, the cross-repo `0xB1` `HEARTBEAT.custom_mode` bitfield contract shared with `boxbotix/bbops`, the `LinkTier`-aware outbound telemetry scheduler and instant transition edge-burst generator, and the fail-closed inbound velocity, mode-switch, non-disarming `ARM_DISARM`, `EdgeIngress`, and `SitlLocal`-only fault command translator.

## Requirements

### Requirement: Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
The `bbnav::mavlink` module SHALL implement a pure, deterministic, sans-I/O MAVLink v2 (`0xFD` start byte, zero-trimmed little-endian payload, X.25 `CRC-16/MCRF4XX` with `CRC_EXTRA` derived strictly from MIT `mavlink/mavlink` `minimal.xml` + `standard.xml` + `common.xml` and attributed in `THIRD_PARTY_NOTICES`; zero `ardupilotmega` or GPLv3 dependencies, and zero MAVLink imports in `bbcore`, `bbwire`, `bbcrsf`, or `firmware/bbpilot`) frame encoder/decoder restricted to the 22-message `0xB1` edge contract (`#0 HEARTBEAT`, `#1 SYS_STATUS` with `load` validated in `[0..=1_000]` `d%`, `#31 ATTITUDE_QUATERNION`, `#32 LOCAL_POSITION_NED`, `#33 GLOBAL_POSITION_INT`, `#76 COMMAND_LONG`, `#77 COMMAND_ACK`, `#84 SET_POSITION_TARGET_LOCAL_NED`, `#253 STATUSTEXT` capped at `50` non-NUL ASCII/UTF-8 bytes, `#42 MISSION_CURRENT`, `#43 MISSION_REQUEST_LIST`, `#44 MISSION_COUNT`, `#45 MISSION_CLEAR_ALL`, `#46 MISSION_ITEM_REACHED`, `#47 MISSION_ACK`, `#51 MISSION_REQUEST_INT`, `#73 MISSION_ITEM_INT`, `#20 PARAM_REQUEST_READ`, `#21 PARAM_REQUEST_LIST`, `#22 PARAM_VALUE`, `#23 PARAM_SET`, `#148 AUTOPILOT_VERSION`) alongside a lossless, panic-free 32-bit `0xB1` `HEARTBEAT.custom_mode` codec (`[31:24] = 0xB1`, `[23:20] = LinkTier` `0..=3`, `[19:16] = HealthFlags` `{bit16: clock_sync_locked, bit17: teleop_deadman_clamped, bit18: crsf_link_healthy, bit19: companion_trunk_healthy}`, `[15:12] = VehicleDomain` `{0: Quadcopter, 1: Rover, 2: SurfaceBoat, 3: Biped, 4: Quadruped}`, `[11:8] = CompanionMode` `{0: Disarmed, 1: TeleopVelocity, 2: AutonomousVelocity, 3: HoldPosition, 4: LeggedJointTargets, 5: BellyFlopPerch}`, `[7:0] = ControlAuthority` `{0: DirectCrsfOverride, 1: CompanionTeleop, 2: CompanionAutonomous, 3: McuFailsafe}`) with `MAV_AUTOPILOT_GENERIC (0)`, `MAV_COMP_ID_AUTOPILOT1 (1)`, `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED (1)`, `MAV_MODE_FLAG_SAFETY_ARMED (128)` reflecting `armed`, and `HEARTBEAT.type` mapped from `VehicleDomain` (`2 = QUADROTOR`, `10 = GROUND_ROVER`, `11 = SURFACE_BOAT`, `0 = MAV_TYPE_GENERIC` for `Biped` and `Quadruped`).

#### Scenario: Lossless 0xB1 custom_mode bitfield round-trip, golden v2 wire parity, and out-of-contract frame rejection
- **WHEN** all valid combinations of `(LinkTier, HealthFlags, VehicleDomain, CompanionMode, ControlAuthority, armed)` are packed and unpacked, non-`0xB1` magic bytes or out-of-range nibbles/bytes are decoded, all 22 contract messages (including trailing-zero payload trimming, untrimmed zero-extension, and `SYS_STATUS.load` `[0..=1_000]` `d%` bounds) are encoded and decoded against static `common.xml` wire fixtures and an independent X.25 CRC oracle, and chunked streams with corrupted CRCs, damaged headers, out-of-range `SYS_STATUS.load`, MAVLink v1 (`0xFE`), `#70 RC_CHANNELS_OVERRIDE`, `#110 FILE_TRANSFER_PROTOCOL`, `#256 SETUP_SIGNING`, `#300 PROTOCOL_VERSION`, or `#39`, `#40`, `#41` bytes are fed into `MavlinkStreamParser`
- **THEN** every valid `0xB1` tuple round-trips identically, invalid magic bytes or out-of-range enum fields return typed `CustomModeError` values without panicking, all 22 messages match exact `common.xml` field order, trailing-zero trimming, `[0..=1_000]` `SYS_STATUS.load` bounds, and `CRC_EXTRA` checksums, and unverified headers or bad checksums resynchronize byte-by-byte to the next `0xFD` without trusting unverified payload lengths

### Requirement: LinkTier-aware outbound telemetry rate scheduler and edge-triggered state bursts
The `bbnav::mavlink` outbound scheduler SHALL be driven solely by caller-supplied monotonic `now_us: u64` and `EdgeStateInput` (carrying `LinkTier`, `McuTelemetry`, explicit `telemetry_rx_us: u64`, `AttitudeObservation`, `MainloopLoad`, `GroundContact`, trunk/link health booleans, `last_rtt_us`, and optional `LocalPositionSample` / `GlobalPositionSample`), never refreshing sample observation timestamps from `poll_outbound`'s `now_us` or reading `McuTelemetry.quat_wxyz` / `loop_dt_us` as implicit attitude / CPU load, and emitting:
1. `#0 HEARTBEAT` every `1_000_000 us` (`1 Hz`) across all `LinkTier` values **plus an immediate out-of-band burst** whenever `armed`, `ControlAuthority`, reported `CompanionMode` nibble, `LinkTier`, or `HealthFlags` changes relative to the last emitted `HEARTBEAT`, paired with an edge-triggered `#253 STATUSTEXT` describing authority, arming, failsafe, or teleop-deadman transitions.
2. On high-rate tiers (`SitlLocal`, `DirectBench`, `MeshHighRate`): `#1 SYS_STATUS` at `2 Hz` (`500_000 us`, encoding `MainloopLoad` in `0..=1_000 d%` with `MainloopLoad::UNAVAILABLE -> 0` and preserving `loop_dt_us` in `errors_count4`), `#31 ATTITUDE_QUATERNION` at `20 Hz` (`50_000 us`, gated on fresh `AttitudeObservation::Valid` and fresh finite body rates), `#32 LOCAL_POSITION_NED` at `20 Hz` (`50_000 us`, gated on `Some(...)` finite local pose), and `#33 GLOBAL_POSITION_INT` at `5 Hz` (`200_000 us`, gated on `Some(...)` finite global pose).
3. On `LinkTier::MeshSupervisory` (US915 LoRa): automatic rate step-down to `#1 SYS_STATUS` at `0.2 Hz` (`5_000_000 us`) and `#31`, `#32`, `#33` at `1 Hz` (`1_000_000 us`).

#### Scenario: High-rate vs MeshSupervisory LoRa cadence step-down, tenths-of-percent mainloop load, and sub-millisecond authority/deadman edge burst
- **WHEN** `MavlinkEdgeAdapter` steps across a `10_000_000 us` (`10 s`) monotonic timeline under `SitlLocal` / `MeshHighRate` and then under `MeshSupervisory` (LoRa), evaluates equal loop periods with distinct busy fractions and `MainloopLoad::UNAVAILABLE`, exercises `AttitudeObservation::Unavailable` and `None` poses, and experiences mid-interval transitions into `DirectCrsfOverride`, `McuFailsafe`, and `300_000 us` (`TELEOP_DEADMAN_US`) teleop timeout
- **THEN** periodic frame counts match the exact high-rate (`1 Hz` `#0`, `2 Hz` `#1`, `20 Hz` `#31`/`#32`, `5 Hz` `#33`) and `MeshSupervisory` (`1 Hz` `#0`/`#31`/`#32`/`#33`, `0.2 Hz` `#1`) intervals without wall-clock jitter, `#1 SYS_STATUS.load` stays within `[0..=1_000]` `d%` (`0` when `UNAVAILABLE`, never copying microsecond `loop_dt_us`), `#31`/`#32`/`#33` stay withheld when attitude or pose inputs are unavailable, and each mid-interval state/flag transition emits an immediate `#0 HEARTBEAT` + `#253 STATUSTEXT` pair on the exact `now_us` tick of the transition

### Requirement: Bounded inbound velocity, mode, arming, and SitlLocal-only fault command translation
The `bbnav::mavlink` inbound translator SHALL represent "no companion command staged" as `None` (`current_companion_mode(&mut self, now_us) -> Option<CompanionMode>`, never defaulting to `CompanionMode::Disarmed`), enforce `EdgeIngress` (`OPEN-Q-5`: rejecting all inbound `#76` commands with `MAV_RESULT_DENIED`, `#84` setpoints, and unsigned `#0` liveness updates on `UntrustedNetworkTelemetryOnly`), and on `LoopbackTrusted` enforce for frames addressed to `(sysid, compid)` (or broadcast `0`):
1. `#0 HEARTBEAT`: Records peer GCS liveness (`last_gcs_heartbeat_us`) when `type == MAV_TYPE_GCS (6)` without mutating vehicle authority or staged mode.
2. `#84 SET_POSITION_TARGET_LOCAL_NED`: Requires `LinkTier != MeshSupervisory`, `coordinate_frame` in `{MAV_FRAME_LOCAL_NED (1), MAV_FRAME_BODY_NED (8)}`, `type_mask == 0x07C7`, and finite setpoints passing `bbcore::mode_is_finite`; keeps `LOCAL_NED` independent of attitude while requiring an explicit `AttitudeObservation::Valid` with a usable quaternion whose original `observed_us` is fresh (`now_us - observed_us <= 200_000 us` on a healthy trunk, unaffected by `McuTelemetry.quat_wxyz` placeholders or repeated `poll_outbound` calls on an unchanged snapshot) to yaw-rotate `BODY_NED` `(vx, vy)` into `LOCAL_NED`; stages `Some(CompanionMode::TeleopVelocity)` with a `300_000 us` (`TELEOP_DEADMAN_US`) clamp to zero velocity; and drops invalid/LoRa/unavailable-or-stale-heading `#84` frames without mutating staged commands.
3. `#76 COMMAND_LONG -> #77 COMMAND_ACK`: Emits a deterministic `#77 COMMAND_ACK` targeting the sender `(sysid, compid)` for every addressed `#76` frame: enforces `OPEN-Q-4` on `MAV_CMD_COMPONENT_ARM_DISARM (400)` so an unsupported arm or unverified/delayed disarm never cuts propulsion on `CommandMux` handover; translates active mode-switch commands (`MAV_CMD_NAV_LOITER_UNLIM (17)` -> `HoldPosition`, and `MAV_CMD_DO_SET_MODE (176)` -> `HoldPosition`, zeroed `TeleopVelocity`, or zeroed `AutonomousVelocity`) into `Some(CompanionMode)` (`MAV_RESULT_ACCEPTED`) while rejecting `CompanionMode::Disarmed`, `CompanionMode::LeggedJointTargets`, and `CompanionMode::BellyFlopPerch` (`MAV_RESULT_DENIED`) on every domain without mutating staged mode; translates `MAV_CMD_USER_1 (31010)` into `SitlFaultDirective` **only when `LinkTier == SitlLocal`** (`MAV_RESULT_DENIED` otherwise); rejects non-finite parameters (`MAV_RESULT_DENIED`); and returns `MAV_RESULT_UNSUPPORTED` for unsupported `MAV_CMD` IDs while ignoring `#70`, `PARAM_*`, and `MISSION_*`.

#### Scenario: Startup-airborne handover safety, pre-EKF placeholder vs valid attitude gating, unrefreshed receipt-timestamp expiry, untrusted network-bind lockout, and SitlLocal fault gate
- **WHEN** `MavlinkEdgeAdapter` starts while `CommandMux` is armed and airborne under `DirectCrsfOverride` and RC override then hands control over to the companion via `CompanionTrunkCore` before and after active mode/velocity commands, pre-EKF `DirectBench` `McuTelemetry` with `quat_wxyz = [1, 0, 0, 0]` and `AttitudeObservation::Unavailable` is compared against a genuine identity `AttitudeObservation::Valid`, an unchanged `EdgeStateInput` snapshot is polled repeatedly past `200_000 us` before a genuinely new sample arrives, commands and `#84` setpoints hit `UntrustedNetworkTelemetryOnly` vs `LoopbackTrusted`, and `ARM_DISARM` / `DO_SET_MODE` / `MAV_CMD_USER_1` / `#70` / `PARAM_*` / `MISSION_*` are exercised
- **THEN** startup `current_companion_mode` returns `None` so ping-only `CompanionTrunkCore` -> `CommandMux` handover enters `McuFailsafe` (`HoldPosition`, `armed == true`) without cutting propulsion, `AttitudeObservation::Unavailable` rejects `BODY_NED` `#84` even when `McuTelemetry.quat_wxyz == [1, 0, 0, 0]` while genuine `AttitudeObservation::Valid` `[1, 0, 0, 0]` accepts `BODY_NED` and `LOCAL_NED` works in both states, repeated polls of an old snapshot never refresh attitude or ground freshness until a new `AttitudeObservation` / `GroundContact` sample arrives, `UntrustedNetworkTelemetryOnly` denies all inbound `#76` and drops `#84` / `#0` without mutating state, `ARM_DISARM` and `DO_SET_MODE(Disarmed)` never leave a replayable `CompanionMode::Disarmed` that can cut an airborne `CommandMux`, and `MAV_CMD_USER_1` succeeds only on `LoopbackTrusted` + `SitlLocal`

### Requirement: Bounded MavlinkStreamParser input, retained buffer, outcomes, and resynchronization work
`MavlinkStreamParser::push_bytes` and `push_received` SHALL accept at most `MAVLINK_STREAM_MAX_BATCH_BYTES` (`4096`) bytes per call, rejecting a larger input whole with one `Err(MavlinkError::BatchTooLarge { len, max })` and unchanged state; retain fewer than `280` bytes between calls without growing the buffer; return at most one outcome per byte consumed; and resynchronize in linear work, decoding the same frames however a stream is split (error counts may differ).

#### Scenario: Magic-byte runs, fragmented frames, and oversized batches stay bounded and resynchronize
- **WHEN** a run of `N` `0xFD` bytes followed by a valid `#0 HEARTBEAT`, and separately a signed `#0 HEARTBEAT` via `push_received`, are pushed in chunks of 1 to `4096` bytes, and a `4097`-byte batch arrives between the halves of a split heartbeat
- **THEN** outcomes are `N − 1` `UnsupportedIncompatFlags(0xFD)`, one `UnsupportedIncompatFlags(9)`, then `Ok(heartbeat)` at every chunking, the signed heartbeat decodes with its trailer, the oversized batch yields only `BatchTooLarge`, the split heartbeat decodes, and retained bytes, capacity and compaction stay within bounds

#### Scenario: Exact-limit and noise batches stay bounded
- **WHEN** a full `4096`-byte batch is pushed alone, an exactly `4096`-byte zero-filled batch is pushed, and `[0x00, 0x00]` is pushed in one call vs two 1-byte calls
- **THEN** the zero-filled batch yields one `NonV2Magic(0)`, and `[0x00, 0x00]` yields one `NonV2Magic(0)` in one call and two across two calls

### Requirement: Loopback-default MAVLink UDP bind policy
`bbnav::mavlink` SHALL resolve the MAVLink UDP bind from a literal IP socket address and a network override, never resolving hostnames. Only `127.0.0.0/8` and `::1` resolve to `EdgeIngress::LoopbackTrusted`. Every other address is a network bind. A network bind SHALL fail with a typed error without the override. With the override, keyless `resolve` SHALL yield `EdgeIngress::UntrustedNetworkTelemetryOnly` and keyed `resolve_signed` `EdgeIngress::NetworkSigned`, each with a startup warning.

#### Scenario: Address classification and off-host reachability of the default bind
- **WHEN** the keyless and keyed resolvers are given loopback, unspecified, LAN, IPv4-mapped and hostname addresses with and without the override, and a default-policy socket is sent a datagram at a non-loopback host address that a positive control shows delivering
- **THEN** only `127.0.0.0/8` and `::1` resolve trusted without a warning, other addresses fail without the override and resolve untrusted (keyless) or `NetworkSigned` (keyed) with a warning when it is given, hostnames fail as non-literal, and the default-policy socket receives nothing

### Requirement: Bind-derived EdgeIngress fixed at construction
`MavlinkEdgeAdapter` SHALL take its `EdgeIngress` only at construction, with no implicit default and no runtime setter. The bind helper SHALL re-check the bound socket's local address against the resolved trust, so that trust follows the bound address and no peer can claim it.

#### Scenario: Commands from a resolved network bind are denied end to end
- **WHEN** an adapter built from a keyless resolved network bind receives `MAV_CMD_COMPONENT_ARM_DISARM` with `param1` `1.0` and `0.0`, mode-switch commands and `#84` setpoints
- **THEN** every command is answered `MAV_RESULT_DENIED`, no companion command is staged, and no setpoint is applied

### Requirement: SitlLocal MAV_CMD_USER_1 synthetic arm switch parameter
`MavlinkEdgeAdapter` SHALL decode `MAV_CMD_USER_1 (31010)` `param5` into `SitlFaultDirective::arm_switch_high`: `None` when `param5 < 0.0`, `Some(false)` when `param5 == 0.0`, `Some(true)` when `param5 == 1.0`, and SHALL answer `MAV_RESULT_DENIED` with no directive for any other value, under the same `LoopbackTrusted` + `SitlLocal` conditions as the other directive parameters.

#### Scenario: Arm switch parameter values
- **WHEN** a `LoopbackTrusted` `SitlLocal` adapter receives `MAV_CMD_USER_1` with `param5` of `-1.0`, `0.0`, `1.0` and `0.5`, and a `DirectBench` adapter receives `param5 = 1.0`
- **THEN** the first three are accepted with `arm_switch_high` of `None`, `Some(false)` and `Some(true)`, and `0.5` and the `DirectBench` command are `MAV_RESULT_DENIED` with no directive

### Requirement: Signed MAVLink v2 frame verification
`bbnav::mavlink` SHALL decode frames whose `incompat_flags` equal `MAVLINK_IFLAG_SIGNED` (`0x01`) with their 13-byte trailer (`link_id`, 48-bit LE timestamp in 10 µs since 2015-01-01 UTC, 6-byte signature) and SHALL reject any other non-zero flags. A signature SHALL verify only when it equals the first 6 bytes of SHA-256 over `key || header || payload || CRC || link_id || timestamp` as received. Only the decoder SHALL build a `ReceivedFrame`, and its message and trailer SHALL be read-only.

#### Scenario: Golden signature and single-bit tamper
- **WHEN** a signed frame built from a fixed key, header, payload, CRC, link ID and timestamp is checked against a signature computed by an independent SHA-256 implementation, and then any one covered bit or the key is changed
- **THEN** the golden frame verifies and every changed variant fails

### Requirement: Signed-frame replay stream table
A fixed table of 64 streams keyed by `(system_id, component_id, link_id)` SHALL accept a verified frame only when its timestamp exceeds its stream's last accepted one, or, for a new stream, is not more than 60 s behind the caller-supplied local signing time. A new stream SHALL be refused when the table is full. Only a frame that passes every check, including the start-command clock bound, SHALL change the table, and incoming timestamps SHALL never move local signing time.

#### Scenario: Replay rejection and forgeries that change no replay state
- **WHEN** a verified frame is replayed, a wrong-key frame with a far-future timestamp precedes a genuine frame timestamped between the last genuine frame and the forgery, a new stream's first frame is 61 s behind local time, and a 65th stream arrives at a full table
- **THEN** the replay is dropped, the forgery is dropped and the genuine frame is accepted, the 61 s-old first frame is dropped, and the 65th stream is refused while stream 1 still accepts its next frame

#### Scenario: A refused start changes no replay state
- **WHEN** a signed start 6 s ahead of local time is followed on the same stream by a signed hold timestamped below it, and with 63 streams in use a refused start on a 64th stream is followed by a hold on another new stream
- **THEN** both holds are accepted, and the table is full only after the second

### Requirement: Signed network ingress
`EdgeIngress` SHALL include `NetworkSigned`, set only at construction for a keyed network bind; a network bind without a key SHALL remain `UntrustedNetworkTelemetryOnly`. On `NetworkSigned`, a frame that is unsigned or fails verification, replay or table checks SHALL produce no outbound frame, no companion command and no state change. A verified frame SHALL be evaluated by the `LoopbackTrusted` rules, subject to the start-command clock bound, except that `MAV_CMD_USER_1` SHALL be denied.

#### Scenario: Unsigned and forged commands have no effect; signed commands match loopback
- **WHEN** a `NetworkSigned` adapter receives unsigned and wrong-key `ARM_DISARM` `1.0` and `0.0` and `DO_SET_MODE` Hold, then the same commands correctly signed
- **THEN** unsigned and wrong-key frames yield no frames and no command, and each signed command yields the ack result and staged mode a `LoopbackTrusted` adapter yields for it

#### Scenario: Signed fault injection is denied on the network
- **WHEN** a correctly signed `MAV_CMD_USER_1` reaches `NetworkSigned` and keyed `LoopbackTrusted` adapters on `LinkTier::SitlLocal`, and the same command reaches an unkeyed `LoopbackTrusted` adapter unsigned
- **THEN** only the loopback adapters yield a fault directive; `NetworkSigned` answers `MAV_RESULT_DENIED`

### Requirement: Keyed loopback verification
A `LoopbackTrusted` adapter MAY hold a verification key. With a key, unsigned frames SHALL take the `LoopbackTrusted` rules unchanged, a signed frame SHALL be accepted only when its signature and replay checks pass, and outbound frames SHALL stay unsigned. Without a key, a signed frame on loopback SHALL be dropped.

#### Scenario: Keyed loopback input and output
- **WHEN** a keyed loopback adapter receives an unsigned command, a correctly signed command, its replay and a wrong-key command, and encodes an outbound frame
- **THEN** the unsigned and correctly signed commands are accepted, the replay and the wrong-key command have no effect, and the outbound frame is unsigned

### Requirement: Signed start-command clock bound
On `NetworkSigned`, a verified start command (`DO_SET_MODE` resolving to `TeleopVelocity` or `AutonomousVelocity`, any `#84 SET_POSITION_TARGET_LOCAL_NED`, `ARM_DISARM` `param1 = 1.0`, and any other command not listed as a stop) SHALL be dropped when local signing time is unset (`0`) or differs from its timestamp by more than 5 s. Stop commands (`NAV_LOITER_UNLIM`, `DO_SET_MODE` resolving to `HoldPosition`, `ARM_DISARM` `param1 = 0.0`) and `#0 HEARTBEAT` SHALL NOT be subject to that bound.

#### Scenario: Start dropped and stop honoured at a 6 s clock offset
- **WHEN** correctly signed `DO_SET_MODE` Teleop, `#84` setpoint and `NAV_LOITER_UNLIM` frames arrive 6 s from local signing time, then a `DO_SET_MODE` Teleop arrives 4 s from it
- **THEN** the 6 s-off start commands are dropped with no reply, the 6 s-off `NAV_LOITER_UNLIM` stages `HoldPosition`, and the 4 s-off `DO_SET_MODE` is accepted

#### Scenario: Unset local clock allows holds only
- **WHEN** local signing time is unset and correctly signed `DO_SET_MODE` Teleop and `#84` frames timestamped `0` and `100`, then a signed `NAV_LOITER_UNLIM`, arrive
- **THEN** both start commands are dropped and the `NAV_LOITER_UNLIM` stages `HoldPosition`

### Requirement: Signed start watermark across companion restarts
On `NetworkSigned`, the adapter SHALL record the first local signing time in `1..=0xFFFF_FFFF_FFFF` that an inbound call (before any packet check) or outbound call supplies as its start watermark `W`, and SHALL drop a verified start timestamped at or before `W + 5 s`, or seen while no `W` is set, without changing replay state. Stops and `#0 HEARTBEAT` SHALL be honoured from the first frame. `W` SHALL be held in memory only.

#### Scenario: Restart boundary across sender clock skew
- **WHEN** a fresh adapter first reads `W`, then receives a signed start, `#84` setpoint and hold sent one tick before `W` by senders whose clocks run 5 s behind, in step with, and 5 s ahead of the companion, and later a fresh start from each stamped `W + 5 s + 1 tick`
- **THEN** every captured start and setpoint is dropped with no reply, every hold is accepted at once, and every fresh start is accepted

#### Scenario: Startup gate boundary
- **WHEN** after the watermark `W` a signed start stamped exactly `W + 5 s` arrives, then one stamped `W + 5 s + 1 tick`
- **THEN** the first is dropped with no reply and the second is accepted

#### Scenario: Watermark sampling
- **WHEN** an adapter's first inbound call carries an unsigned or forged frame, a later valid start past the startup gate is timestamped before its own call's local time, and another adapter first sees an out-of-range local time and then a corrected one
- **THEN** the valid start is accepted, the out-of-range time sets no watermark, and signed starts work after the corrected sample once past the startup gate

### Requirement: Signed outbound frames on NetworkSigned
On `NetworkSigned` every outbound frame SHALL carry `MAVLINK_IFLAG_SIGNED` and a trailer with the socket's link ID and a timestamp that is at least local signing time and greater than the previous outbound timestamp. When no such timestamp fits in 48 bits, encoding SHALL fail without emitting a frame or changing the previous timestamp. Outbound frames on `LoopbackTrusted` and `UntrustedNetworkTelemetryOnly` SHALL stay unsigned.

#### Scenario: Outbound telemetry verifies with increasing timestamps
- **WHEN** a `NetworkSigned` adapter emits telemetry and command acks across repeated polls at a constant local signing time
- **THEN** every frame verifies with the key and the socket's link ID, and timestamps strictly increase

#### Scenario: Outbound timestamp exhaustion
- **WHEN** a `NetworkSigned` adapter encodes at local signing time `0xFFFF_FFFF_FFFF`, encodes again, and a fresh adapter first encodes at `0x1_0000_0000_0000`
- **THEN** the first frame carries `0xFFFF_FFFF_FFFF`, the second and the out-of-range first encode fail, and the last timestamp stays `0xFFFF_FFFF_FFFF` and unset respectively

### Requirement: Local-only signing key provisioning
`bbnav::mavlink` SHALL load the 32-byte signing key only from a local file supplied at startup, SHALL refuse a file of any other length or whose Unix permissions grant group or other access, SHALL never accept a key over MAVLink (`SETUP_SIGNING` stays outside the allowlist), and SHALL never expose key bytes through `Debug`, `Display`, serialization, logs, the flight recorder, parameters or the `bbwire` trunk.

#### Scenario: Key file validation and redaction
- **WHEN** key files of 31, 32 and 33 bytes with modes `0o600` and `0o644` are loaded, the loaded key is formatted with `Debug`, and a `SETUP_SIGNING` frame is pushed into the parser
- **THEN** only the 32-byte `0o600` file loads, the `Debug` output contains no key byte, and the `SETUP_SIGNING` frame is rejected as unsupported

### Requirement: DO_SET_MODE accepts only the bbstack 0xB1 custom-mode word
`MAV_CMD_DO_SET_MODE (176)` SHALL stage a `CompanionMode` only when `param1` has `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED` and `param2` is an `f32`-exact `0xB1` word for the adapter's own domain with a non-`Disarmed` mode. Any other `param2`, including every integer below `2^31` and so every PX4-convention `main_mode`, SHALL get `MAV_RESULT_DENIED` and leave the staged mode unchanged. `param3` SHALL NOT select a mode.

#### Scenario: PX4-convention main_mode and sub_mode pairs are denied without staging
- **WHEN** a `LoopbackTrusted` adapter with a staged `HoldPosition` receives `DO_SET_MODE(1, param2, param3)` for every integer `param2` and `param3` in `0..=255`, and for `param2 = 2^31 - 128`
- **THEN** every command is answered `MAV_RESULT_DENIED`, no companion command is produced, and the staged mode stays `HoldPosition`

#### Scenario: 0xB1 words select modes only for the adapter's own domain
- **WHEN** a `SurfaceBoat` adapter receives `DO_SET_MODE(1, word as f32, 0)` for words `0xB100_2100`, `0xB100_2200`, `0xB100_2300`, `0xB100_0300` and `0xB100_2000`
- **THEN** the first three stage zeroed `TeleopVelocity`, zeroed `AutonomousVelocity` and `HoldPosition` with `MAV_RESULT_ACCEPTED`, and the wrong-domain and `Disarmed` words are answered `MAV_RESULT_DENIED` with nothing staged

### Requirement: Live DirectBench MAVLink v2 UDP edge and initial peer on bbnav trunk
`bbnav trunk` SHALL run the shared MAVLink v2 UDP edge loop at `LinkTier::DirectBench` via `--mavlink-udp <ip:port>`, `--mavlink-allow-network-bind`, and `--mavlink-peer <ip:port>`, enforcing the `#41` keyless bind policy and stderr warning. An explicit `--mavlink-peer` SHALL receive outbound telemetry without waiting for inbound traffic and SHALL stay pinned against unauthenticated LAN redirection on `UntrustedNetworkTelemetryOnly` (replies still go to each sender).

#### Scenario: Unsigned LAN DirectBench streams telemetry to `--mavlink-peer`, denies commands without hijacking telemetry, and bursts transitions
- **WHEN** `bbnav trunk` runs over `tokio::io::duplex` against `McuTrunkEndpoint` on a non-loopback `--mavlink-udp` with `--mavlink-allow-network-bind` and a passive `--mavlink-peer`, another socket sends `#76` and `#84`, and the MCU switches to `DirectCrsfOverride` then goes silent past `200_000 us`
- **THEN** `--mavlink-peer` receives `0xB1` `#0 HEARTBEAT` (`DirectBench`) and `#1 SYS_STATUS` with `#31`/`#32`/`#33` withheld, the second socket receives `MAV_RESULT_DENIED` with zero commands reaching the MCU while telemetry stays pinned, and both transitions burst `#0` + `#253`

### Requirement: Trunk MAVLink CLI validation and pre-EKF DirectBench inputs
Before opening serial or creating `--mcap-out`, `bbnav trunk` SHALL reject invalid bind/peer flags, `--bench-hold` with `--mavlink-udp`, and `--sysid 255` with `--mavlink-udp`. Pre-EKF `DirectBench` SHALL pass unavailable attitude, load, and ground contact, no poses, and `crsf_link_healthy` only when `active_authority == DirectCrsfOverride`.

#### Scenario: Trunk MAVLink CLI validation and bind-failure safety before recording
- **WHEN** `parse_trunk_args` / `TrunkConfig::validate` receives an unallowed network bind, orphan `--mavlink-peer`/`--mavlink-allow-network-bind`, invalid `--mavlink-peer` (port `0`, unspecified, multicast, broadcast, family mismatch, or non-loopback on loopback bind), `--bench-hold` with `--mavlink-udp`, or `--sysid 255` with `--mavlink-udp`, and `run_trunk_session` hits an occupied UDP port with `--mcap-out`
- **THEN** every invalid configuration fails validation before opening any serial port, and the occupied UDP bind fails `run_trunk_session` without creating a partial `.mcap` file so the path can be retried

### Requirement: DirectBench current-boot domain and guarded-write epoch gating
`DirectBench` SHALL accept and refresh commands only from a current-boot `Loaded` known-domain observation, tagging each staged command with `boot_session_epoch`. The trunk writer SHALL check that epoch under the core lock before encoding and at each nonblocking guarded write poll (never across an `await`), abandoning remaining bytes and resynchronizing framing after a partial write while continuing the trunk and preserving same-boot recovery; OS-submitted bytes cannot be recalled.

#### Scenario: Loopback DirectBench gates commands to current-boot Loaded domain and enforces teleop deadman
- **WHEN** loopback `bbnav trunk` runs over `tokio::io::duplex` against `McuTrunkEndpoint` + `CommandMux`, receives `DO_SET_MODE` before `Loaded` telemetry, then after `Loaded` `Rover` telemetry receives `MAV_CMD_USER_1`, `ARM_DISARM`, `BODY_NED` `#84`, `DO_SET_MODE` Hold, and `LOCAL_NED` `#84` velocity setpoints stopping past `300_000 us`
- **THEN** pre-telemetry `DO_SET_MODE`, `MAV_CMD_USER_1`, `ARM_DISARM`, and `BODY_NED` `#84` are denied/dropped with zero staged change, and post-`Loaded` Hold and `LOCAL_NED` `#84` drive `CommandMux` into `CompanionAutonomous` and `CompanionTeleop` and clamp velocity to zero by `300 ms`

#### Scenario: Pre-tick MCU reboot and clock relock never replays an old staged Hold while same-boot recovery works
- **WHEN** loopback `DirectBench` has a staged `HoldPosition` on a `Loaded` boot, survives a same-boot clock loss and relock, and then the MCU reboots (`HelloFrame.session_nonce` change) and relocks `ClockSync` before the next edge tick with old telemetry still queued
- **THEN** same-boot clock recovery preserves `CompanionAutonomous`, while across the pre-tick reboot and relock the mismatched `boot_session_epoch` is rejected under the trunk lock so zero old commands reach the new `McuTrunkEndpoint` or retake authority until a fresh command arrives after current-boot confirmation

#### Scenario: Encoded boot-tagged Hold blocked in TX is abandoned on reboot without stalling the trunk
- **WHEN** a boot-tagged `HoldPosition` passes the pre-encode check and blocks in guarded TX before its first byte, the reader observes a changed `HelloFrame.session_nonce` while TX stays blocked, TX is then released before write timeout, and a fresh current-boot command is later issued after confirmation
- **THEN** the guarded write detects the `boot_session_epoch` mismatch under the core lock on write poll, abandons the old `HoldPosition` (resynchronizing framing if partially written), delivers zero old `HoldPosition` frames to the new `McuTrunkEndpoint`, keeps the trunk running, and delivers the subsequent fresh command

### Requirement: Wire v6 legged `HEARTBEAT` nibbles and legged `BellyFlopPerch` `DO_SET_MODE` on the MAVLink edge
`bbnav::mavlink` SHALL encode/decode `0xB1` `HEARTBEAT` for `VehicleDomain` `0..=4` (`MAV_TYPE_GENERIC = 0` for legged) and `CompanionMode` `0..=5`. `MAV_CMD_DO_SET_MODE (176)` SHALL keep denying both legged modes on rigid domains, SHALL accept `BellyFlopPerch` (exempt from the `NetworkSigned` `5 s` start clock bound) and `HoldPosition` on legged domains, and SHALL deny `LeggedJointTargets` and rigid velocity modes on legged domains without mutating staged mode.

#### Scenario: Legged `DO_SET_MODE` accepts `BellyFlopPerch` (stop-exempt) and `HoldPosition` while denying joint-target/velocity modes and preserving rigid rejection
- **WHEN** `MavlinkEdgeAdapter` receives `MAV_CMD_DO_SET_MODE` for all six mode nibbles across `Quadcopter`, `Rover`, `SurfaceBoat`, `Biped`, and `Quadruped` (including `BellyFlopPerch` at a `6 s` clock offset under `NetworkSigned`)
- **THEN** rigid domains deny both `LeggedJointTargets` and `BellyFlopPerch` with `MAV_RESULT_DENIED` without mutating staged mode, while `0xB1` `HEARTBEAT` round-trips all five domains and six modes
- **AND** legged domains accept `BellyFlopPerch` (including at a `6 s` clock offset under `NetworkSigned`) and `HoldPosition`, while denying `LeggedJointTargets`, `TeleopVelocity`, `AutonomousVelocity`, and `Disarmed`

### Requirement: 0xB1 integer waypoint mission wire contract
`docs/architecture/mavlink-0xb1-mission-contract.md` SHALL publish the binding `0xB1` mission contract (`#223`/`#224`/`bbops#165`): § 1 wire tables and `CRC_EXTRA` (`common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`), the verbatim 7-point owner contract (`#223` `issuecomment-8192107244`) plus `#43`, and binding §§ 2–5 behaviour rules adopted and backed by executable reference-model history tests in `#224`.

#### Scenario: Binding wire tables and verbatim owner seven-point contract with provisional Slice-2 profile rules
- **WHEN** `docs/architecture/mavlink-0xb1-mission-contract.md` is audited against `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`, `#223` `issuecomment-8192107244`, and the `#224` reference-model history tests
- **THEN** § 1 pins exact wire layouts, `CRC_EXTRA`, and enum constants for `#42`–`#47`, `#51`, and `#73`, and § 1.4 quotes the owner's seven points verbatim alongside `#43`
- **AND** §§ 2–5 carry binding status matching the `#224` reference-model history tests

### Requirement: Sans-I/O integer MISSION_* wire codecs and Slice-1 ignored-message deferral
`bbnav::mavlink` SHALL export pure, panic-free, sans-I/O `common.xml` codecs, `CRC_EXTRA`, and constants conforming to `docs/architecture/mavlink-0xb1-mission-contract.md` (`#42`–`#47`, `#51`, `#73`, `MAV_FRAME_GLOBAL*_INT`, `MAV_CMD_NAV_WAYPOINT`, `300`, `193`, `224`, `MAV_RESULT_FAILED = 4`). Slice 2 (`#224`) supersedes the Slice-1 ignored-message deferral via the live mission requirements below.

#### Scenario: Golden integer MISSION_* wire codecs, #43 extension trimming, fuzz-resync, and unchanged Slice-1 ingress/dispatch
- **WHEN** all 8 integer mission messages (including `#43` trimmed `mission_type = 0` and populated v2 extension) are coded against `common.xml` fixtures and an independent bitwise X.25 CRC oracle, interleaved with noise, bad CRCs, and excluded `#39`/`#40`/`#41` in `MavlinkStreamParser`
- **THEN** all 8 messages match the wire tables and `CRC_EXTRA` in `docs/architecture/mavlink-0xb1-mission-contract.md`, excluded `#39`/`#40`/`#41` fail with `UnsupportedMessageId`, and `MavlinkStreamParser` resynchronizes linearly across all chunk sizes
- **AND** live `MavlinkEdgeAdapter` dispatch follows the Slice-2 mission requirements below while preserving untrusted denial, silent failed `NetworkSigned` admission, silent off-target commands, and `300_000 us` standalone teleop deadman expiry

### Requirement: Bounded sans-I/O 0xB1 mission transfer, candidate staging, and progress telemetry
`bbnav::mission` and `MavlinkEdgeAdapter` SHALL implement the bounded sans-I/O `1..=128` candidate-staged mission store, upload/download/clear handshakes, per-item validation, `500 ms` retries / `1_500 ms` upload timeout, lost final ACK recovery, staging cancellation, `1 Hz` + burst `#42 MISSION_CURRENT`, and `#46 MISSION_ITEM_REACHED` per `docs/architecture/mavlink-0xb1-mission-contract.md` §§ 2–3 strictly inside `crates/bbnav`.

#### Scenario: Upload/download/clear, all rejection codes, retries, timeout, lost final ACK, and interleaving reference-model parity
- **WHEN** `bbnav::mission` and `MavlinkEdgeAdapter` run upload/download/clear, every § 2/§ 3 rejection code, duplicate retries, `500 ms` retries, `1_500 ms` timeout, lost final `MISSION_ACK`, untrusted/failed-signed drops, and staged-upload interleavings against `MISSION_START`, `Continue`, and `MISSION_CLEAR_ALL`
- **THEN** every emitted `#51`, `#44`, `#73`, `#47`, and `#42` frame and store/runner state matches the test-owned reference model bit-for-bit
- **AND** aborted, timed-out, or cancelled uploads leave any active mission store untouched

### Requirement: Single-shot mission execution commands, 0xB1 reporting, and fail-closed authority takeover
`MavlinkEdgeAdapter` SHALL execute single-shot `300`, `193`, and `224` (`SitlLocal` `Rover`/`SurfaceBoat`, trusted ingress; `193(0)` stop-exempt on `NetworkSigned`) per `docs/architecture/mavlink-0xb1-mission-contract.md` §§ 4–5: report `AutonomousVelocity` while `Running`, continue across GCS silence to `Completed -> HoldPosition`, pause to `HoldPosition` on RC/failsafe/trunk/hold without auto-resume, release teleop takeover to `HoldPosition` (`OPEN-Q-3` Option 1), and disarm to `Idle`.

#### Scenario: Execution command gates, lost-GCS continuation, authority pre-emption, OPEN-Q-3 Option 1 teleop release, and disarm to Idle
- **WHEN** `MavlinkEdgeAdapter` runs `300`, `193`, and `224` across supported/denied domains, tiers, and ingress modes (including 6 s clock-offset `NetworkSigned` Pause vs Start/Continue), `START(0, 1)` then `224(3, 0)` while `Running`, `Paused`, and after `Completed` with reset + explicit `Continue`, GCS silence, `DirectCrsfOverride`, `McuFailsafe`, trunk/pose loss, `#84` and `DO_SET_MODE(TeleopVelocity)` takeover past `300_000 us` and `Hold`, `NAV_LOITER_UNLIM`, and disarm
- **THEN** denied domains/tiers/preconditions return `MAV_RESULT_DENIED` (empty/out-of-range `224` returns `MAV_RESULT_FAILED`), 6 s-offset Pause succeeds while Start/Continue/SetCurrent drop silently, and GCS silence completes to `HoldPosition`
- **AND** an accepted `224` selects the requested stored waypoint and bursts `#42`, makes that waypoint the new final waypoint if the selected index exceeds `last_seq` (otherwise retaining `last_seq`), never starts or resumes motion by selection alone, and emits `#46`, `Completed`, and `HoldPosition` on reaching the final waypoint
- **AND** RC/failsafe/trunk-loss/hold pre-emption pauses and holds without auto-resume, teleop takeover steers live then stages `P3` `HoldPosition` on expiry or hold without auto-resume, and disarm transitions to `Idle` requiring fresh `MISSION_START`

### Requirement: Clean-room 2D Pure Pursuit waypoint follower over WGS84 local-NED projection
`bbnav::mission` SHALL project `1e-7 deg` WGS84 waypoints to local North-East meters via `bbsim::Wgs84Origin::unproject_to_ned_f64` and compute finite `AutonomousVelocity` (`vz = 0`, `yaw_rate = 0`) using planar line-segment Pure Pursuit (Coulter 1992) at domain defaults (`Rover` `2.0 m/s`/`2.0 m`; `SurfaceBoat` `1.5 m/s`/`3.0 m`; `param2` override `[0.5, 50.0] m`), advancing legs and emitting `#46` within `accept_radius`.

#### Scenario: Independent geometric oracle parity for planar line-segment Pure Pursuit and WGS84 projection
- **WHEN** `bbnav::mission` projects waypoints across `Wgs84Origin` and evaluates on-track, off-track (`e_ct < L_d` and `e_ct >= L_d`), near-target clamped, degenerate zero-length segment, and arrival-boundary (`<= accept_radius`) poses for `Rover` and `SurfaceBoat` (with `param2` overrides)
- **THEN** projected North-East meters match `Wgs84Origin::project_ned_f64` inverse within `1e-7 deg` quantization and commanded velocity matches the closed-form geometric oracle within `1e-5 m/s`
- **AND** arrival emits `#46 MISSION_ITEM_REACHED` and transitions cleanly to the next leg or `Completed -> HoldPosition`

### Requirement: 0xB1 vehicle setup, parameter, and preflight wire contract
`docs/architecture/mavlink-0xb1-setup-contract.md` SHALL bind pinned XML layouts/CRCs/constants (`#20`–`#23`, `#148`), owner roadmap and 9-parameter fence (`#227` `issuecomment-8289930120`), fixed `param_id` (`<= 16 B`) `ParamBlock` `C-cast` `f32` projection, `#148` field/capability mapping, `PREARM_CHECK`/`401`/`<= 50 B` `STATUSTEXT` blocker table, and `#64` record (`N6` `#148`/512 only, `C10` read-only, pre-arm; `N7` overlap non-adopted); only open runtime details stay provisional.

#### Scenario: Binding setup wire tables, projections, owner roadmap, and #64 record with open runtime details provisional
- **WHEN** `docs/architecture/mavlink-0xb1-setup-contract.md` is audited against pinned `common.xml`/`standard.xml`, `#227` `issuecomment-8289930120`, `bbcore` `ParamBlock`/`DomainGains`/`CommandMux` fields, and `docs/architecture/ras-a-iop-v1.2-assessment.md`
- **THEN** it binds wire layouts, `CRC_EXTRA`, and constants for `#20`–`#23`, `#148`, `512`, `401`, `MAV_SYS_STATUS_PREARM_CHECK`, `MAV_PARAM_TYPE_*`, and `MAV_PROTOCOL_CAPABILITY_*`, plus the owner roadmap, permanent 9-parameter fence, and `#64` record (`N6` `#148` via `512` only, `C10` read-only, pre-arm readiness; `N7` overlap documented without claiming adoption)
- **AND** it binds the fixed `param_id` (`<= 16 B`) to `ParamBlock` field/type/`C-cast` `f32` projection, the `#148` field and implemented-capability mapping, and the `SYS_STATUS` `PREARM_CHECK` / `401` / `<= 50 B` `STATUSTEXT` blocker table, marking only additional runtime details left open by owner decisions provisional while `#228`–`#231` implement and test the services

### Requirement: Sans-I/O PARAM_* and AUTOPILOT_VERSION wire codecs and Slice-1 ignored-message deferral
`bbnav::mavlink` SHALL export pure, panic-free, sans-I/O codecs, `CRC_EXTRA`, and constants (`#20`–`#23`, `#148` up to `78 B`, `512`, `401`, `MAV_SYS_STATUS_PREARM_CHECK`, `MAV_PARAM_TYPE_*`, `MAV_PROTOCOL_CAPABILITY_*`, `MAV_RESULT_TEMPORARILY_REJECTED`) per `docs/architecture/mavlink-0xb1-setup-contract.md`. Slices 2 (`#228`) and 4 (`#230`) supersede the Slice-1 ignored-message deferral while keeping inbound `#22` and `#148` permanently ignored.

#### Scenario: Golden PARAM_* and AUTOPILOT_VERSION codecs, #148 uid2 trimming, chunked stream-resync, and unchanged Slice-1 dispatch
- **WHEN** all 5 setup messages (including `#148` zeroed `uid2` trimmed `<= 60 B`, populated `78 B` `uid2`, and full/NUL-padded `param_id`) are coded against pinned XML fixtures and an independent bitwise X.25 CRC oracle, interleaved with noise, bad CRCs, and excluded `#37`–`#41`/`#70`/`#110`/`#256`/`#300` in `MavlinkStreamParser`
- **AND** decoded setup frames and addressed/off-target `512`/`401` `COMMAND_LONG`s hit `MavlinkEdgeAdapter` across `LoopbackTrusted`, `UntrustedNetworkTelemetryOnly`, and `NetworkSigned` (admitted and failed admission) during active teleop
- **THEN** all 5 messages match the wire tables and `CRC_EXTRA` (`214`, `159`, `220`, `168`, `178`), excluded IDs fail with `UnsupportedMessageId`, and `MavlinkStreamParser` resynchronizes linearly across all chunk sizes
- **AND** live `MavlinkEdgeAdapter` dispatch follows the Slice-2 (`#228`) and Slice-4 (`#230`) setup requirements below while preserving zero `CompanionMode` or teleop-deadman mutation, silent drop on `UntrustedNetworkTelemetryOnly` for `#20`–`#23`, silent failed `NetworkSigned` admission, and silent off-target handling

### Requirement: Runtime #148 AUTOPILOT_VERSION discovery via MAV_CMD_REQUEST_MESSAGE (512)
`bbnav` SHALL plumb `mcu_build_id: Option<u64>` into `EdgeStateInput` (`DirectBench`, `SitlLocal`, `bblink_ipc`), and `MavlinkEdgeAdapter` SHALL answer addressed `512` on trusted ingress (`LoopbackTrusted`, query-exempt `NetworkSigned`) via one shared predicate (`param1 == 148.0`, `param2..=param6 == 0.0`, `param7 in {0.0, 1.0}`) with `#77(ACCEPTED)` + `#148` per contract § 4 (setting `PARAM_ENCODE_C_CAST`), denying untrusted/invalid requests and marking other valid IDs `UNSUPPORTED`.

#### Scenario: Unit #148 fields, implemented-only capability matrix, parameter validation, and ingress/clock-bound rules
- **WHEN** `MavlinkEdgeAdapter` handles `MAV_CMD_REQUEST_MESSAGE (512)` across all 5 domains and 4 link tiers before/after `HelloFrame` and `clear_staged_mode()`, tests `param7` in `{0.0, 1.0}` vs `2.0`, non-zero `param2..=param6`, invalid `param1`, unimplemented/deprecated IDs (`#300`, `#0`, `#110`), deprecated `#76(519)`, `UntrustedNetworkTelemetryOnly`, and `NetworkSigned` (6 s skew and pre-watermark valid `512(148.0)`, admitted malformed `512`, and forged, replayed, unsigned, or skewed malformed/unsupported `512`)
- **THEN** valid `512(148.0)` on trusted ingress emits `#77(ACCEPTED)` + `#148` carrying packed `0.1.0` (`0x0001_0000`), `[0u8; 8]` pre-`Hello` or `build_id.to_le_bytes()` post-`Hello`, `WIRE_BUILD_ID.to_le_bytes()`, and zeroed `os_*`/`board_version`/`vendor_id`/`product_id`/`uid`/`uid2`
- **AND** `capabilities` sets only `MAVLINK2 | MISSION_INT | PARAM_ENCODE_C_CAST` plus `SET_POSITION_TARGET_LOCAL_NED` on rigid non-`MeshSupervisory` tiers (clearing all forbidden bits while keeping `MISSION_INT` transfer separate from mission execution)
- **AND** valid `512(148.0)` succeeds on `NetworkSigned` at 6 s clock skew and pre-watermark while enforcing signature/replay checks, admitted other valid 24-bit integer IDs return `UNSUPPORTED`, admitted invalid parameters and `UntrustedNetworkTelemetryOnly` return `DENIED` with no `#148`, skewed malformed/unsupported `512` fails signed admission silently with replay state unchanged, and `#300` stays decoder-excluded while `519` stays `UNSUPPORTED`/`DENIED`

#### Scenario: Live loopback UDP bbnav sitl, DirectBench, and bblink_ipc pre-Hello, post-Hello, reboot, signed, and untrusted behavior
- **WHEN** live loopback UDP `bbnav sitl` serves `512(148.0)` before/after `HelloFrame` (including blackout-cleared `peer_build_id`), under `UntrustedNetworkTelemetryOnly`, and configured for `NetworkSigned` (fresh signed `512(148)` with `6 s` clock skew, its replay, and an unsigned `512(148)`), live duplex `DirectBench` handles `512(148.0)` pre-`Loaded`, post-`Loaded` pre-`Hello`, post-`Hello`, and post-reboot with a new `build_id`, and `bblink_ipc` builds `EdgeStateInput` from `peer_build_id`
- **THEN** `bbnav sitl` returns `[0u8; 8]` without `peer_build_id` and `WIRE_BUILD_ID.to_le_bytes()` once `HelloFrame` arrives, and returns `DENIED` with no `#148` under `UntrustedNetworkTelemetryOnly`
- **AND** over live `bbnav sitl` loopback UDP configured for `NetworkSigned`, a correctly signed, fresh `512(148)` request with `6 s` clock skew returns `#77 ACCEPTED` and `#148` to the requester, while replaying that frame or sending it unsigned produces neither reply
- **AND** `DirectBench` denies pre-`Loaded` requests then serves `[0u8; 8]` -> first `build_id` -> rebooted `build_id` with accurate capabilities, and `bblink_ipc` plumbs `peer_build_id` with zero `bbwire` or `trunk.rs` edits

### Requirement: Runtime read-only 0xB1 MAVLink PARAM_* list/read service and permanent safety fence
`bbnav` SHALL plumb `param_snapshot: Option<ParamSnapshot>` via `EdgeStateInput` and atomic `observe_state()` refresh, project validated `Loaded` snapshots onto the 35-entry `C-cast` table (contract § 3), advertise `PARAM_ENCODE_C_CAST`, serve `#21`/`#20` on trusted ingress (query-exempt on `NetworkSigned`, routed to `src`, silent on `UntrustedNetworkTelemetryOnly`), withhold `#22` pre-snapshot, and refuse `#23` read-only with the 9-parameter safety fence.

#### Scenario: Reference-model 35-parameter C-cast projection, pre-snapshot withholding, #20/#21 lookup, #23 fence/read-only refusal, and ingress/clock-bound rules
- **WHEN** `MavlinkEdgeAdapter` projects a distinguishable 35-field `ParamSnapshot` and handles `#21 PARAM_REQUEST_LIST`, `#20 PARAM_REQUEST_READ` (by `param_id` including 16-byte names and NUL-terminated bytes, by `param_index` `0..=34` ignoring `param_id`, and invalid/unknown inputs), and `#23 PARAM_SET` (across all 9 fenced parameters, non-fenced parameters, unknown/non-UTF-8 `param_id`, and non-finite/wrong-type values)
- **AND** the adapter is tested pre-snapshot, on non-`Loaded`/invalid snapshots, after `clear_staged_mode()`, off-target, on `UntrustedNetworkTelemetryOnly`, and on `NetworkSigned` (6 s skew and pre-watermark `#21`/valid `#20`/invalid `#20`/`#23`, replay, unsigned, wrong-key, and in-window `#23`)
- **THEN** `#21` and valid `#20` match the 35-entry `C-cast` reference model bit-for-bit once a valid current-boot `Loaded` snapshot is cached, withhold `#22` before snapshot arrival or on non-`Loaded`/invalid/cleared snapshots, and stay silent on unknown `param_id`, out-of-range/invalid `param_index`, and off-target requests
- **AND** `#23 PARAM_SET` stays subject to existing signed freshness and targeting rules and changes no parameter, vehicle, or teleop state
- **AND** every admitted, addressed `#23` echoes unchanged `#22` first only if the ID resolves and a valid current-boot `Loaded` value is available, and always follows the echo (or responds alone) with one `#253` `MAV_SEVERITY_WARNING` containing `PARAM: read-only` (exercising each of the nine contract § 2.2 permanent exclusions by name)
- **AND** `UntrustedNetworkTelemetryOnly` silently drops `#20`/`#21`/`#23` with zero replies, while `NetworkSigned` accepts 6 s-skewed `#21` and valid `#20` with signature/replay checks and silently drops forged, replayed, unsigned, skewed invalid `#20`, and skewed/pre-watermark `#23` with replay state unchanged

#### Scenario: Multi-socket UDP routing, live loopback UDP bbnav sitl, DirectBench reboot, and bblink_ipc ParamSnapshot plumbing
- **WHEN** multi-socket UDP tests stream telemetry to Socket A while Socket B (and concurrently Socket A) send `#21`/`#20`/`#23`, and live loopback UDP `bbnav sitl` serves multi-vehicle `#21`/`#20`/`#23` across normal operation, `400 ms` trunk blackout/recovery, `UntrustedNetworkTelemetryOnly`, and `NetworkSigned` (`+6 s` skewed `#21`/valid `#20`, replay/unsigned/wrong-key/skewed-invalid `#20`/skewed `#23`, and in-window `#23`)
- **AND** live duplex `DirectBench` runs pre-`Loaded` -> post-`Loaded` pre-snapshot -> post-snapshot -> reboot withholding -> new-boot snapshot, and `bblink_ipc` builds `EdgeStateInput`
- **THEN** every `#22 PARAM_VALUE` and `#253 STATUSTEXT` reply routes strictly to the requesting peer socket with zero cross-socket leakage and zero `last_peer` telemetry redirection, and `UntrustedNetworkTelemetryOnly` emits zero frames on `#20`/`#21`/`#23`
- **AND** live `bbnav sitl` serves all 35 `BootParamState` parameters per vehicle, refuses `#23` without mutating subsequent reads, withholds `#22` during blackout until recovery, and enforces `NetworkSigned` verification/replay/clock rules over live UDP
- **AND** `DirectBench` withholds `#20`/`#21`/`#23` pre-`Loaded`, withholds `#22` pre-snapshot and across MCU reboot until the new boot's `ParamSnapshot` arrives, and `bblink_ipc` plumbs `param_snapshot` with zero `bbwire`, `bbcore`, `bbsim`, or `trunk.rs` edits
