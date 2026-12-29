# `0xB1` Waypoint Mission Wire Contract (`bbnav` <-> `bbops`)

**Status:** Normative (`boxbotix/bbstack#223` Slice 1 — Deliverable 1; owner-approved 2026-12-29 in [`#223` `issuecomment-8192107244`](https://github.com/boxbotix/bbstack/issues/223#issuecomment-8192107244), refined in [`PR #225` `issuecomment-8192395066`](https://github.com/boxbotix/bbstack/pull/225#issuecomment-8192395066)).
**Paired Issues:** `boxbotix/bbstack#223` (contract + sans-I/O wire codecs), `boxbotix/bbstack#224` (mission store, 2D Pure Pursuit follower, and `Rover` / `SurfaceBoat` SITL execution), `boxbotix/bbops#165` (GCS mission planner and `internal/mocksitl`, pinned to the merged `main` SHA of `#223`).
**Upstream Provenance:** Clean-room wire definitions derived strictly from MIT-licensed `mavlink/mavlink` `message_definitions/v1.0/common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` (blob `f7bd39611b2531d69ead7e65084b9c54153f3f32`; see `THIRD_PARTY_NOTICES`). Zero `ardupilotmega` or GPLv3 sources.
**Crate Boundary:** Mission state, transfer, and 2D guidance live strictly in `crates/bbnav`. Zero MAVLink imports or protocol types enter `bbcore`, `bbwire`, `bbcrsf`, or `firmware/bbpilot`.

**Rule provenance tags used in this document:**
- **`(XML)`** — Wire schema, field types, offsets, `CRC_EXTRA`, or enum values defined by pinned `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`.
- **`(Owner)`** — Binding decision from the owner's seven-point contract (`#223` `issuecomment-8192107244`) or `#43` download initiation (`PR #225` `issuecomment-8192395066`).
- **`(Profile)`** — `0xB1`-profile-specific field validation, default, or state rule pinned here so `bbstack#224` and `bbops#165` stay bit-for-bit aligned without cross-repo drift (`boxbotix/bbops#150`).

**Slice-1 vs. Slice-2 implementation boundary:**
- **Slice 1 (`#223`):** Commits this contract and implements pure, panic-free, sans-I/O encoders/decoders, `CRC_EXTRA`, and constants for all 8 integer mission messages in `crates/bbnav/src/mavlink.rs`. `MavlinkEdgeAdapter` adds the 8 decoded variants to `evaluate_trusted`'s existing ignored-message arm (marked with `// shortcut:` for `#224`) and leaves command dispatch (`300`/`193`/`224` -> `MAV_RESULT_UNSUPPORTED` on admitted trusted ingress, `MAV_RESULT_DENIED` on `UntrustedNetworkTelemetryOnly`) and ingress/deadman checks unchanged.
- **Slice 2 (`#224`):** Implements the candidate-staged mission store, transfer state machine, single-shot execution commands, `0xB1` mode transitions, 2D Pure Pursuit follower, and `Rover` + `SurfaceBoat` `bbnav sitl` execution against the normative rules below.

---

## 1. Message Set, Wire Layouts & `CRC_EXTRA`

The `0xB1` MAVLink v2 (`0xFD`) allowlist extends the 9 core messages (`#0`, `#1`, `#31`, `#32`, `#33`, `#76`, `#77`, `#84`, `#253`) with the **8 integer mission messages** below (`17` total).

### 1.1 Allowed Integer Mission Messages `(XML, Owner)`

| ID | Message | `CRC_EXTRA` | Base Len | Full v2 Len | Direction | Role |
| ---: | :--- | ---: | ---: | ---: | :--- | :--- |
| `42` | `MISSION_CURRENT` | `28` | `2 B` | `18 B` | Vehicle -> GCS | `1 Hz` periodic + immediate transition burst progress report |
| `43` | `MISSION_REQUEST_LIST` | `132` | `2 B` | `3 B` | GCS -> Vehicle | Initiate mission download; vehicle replies `#44 MISSION_COUNT` |
| `44` | `MISSION_COUNT` | `221` | `4 B` | `9 B` | Bidirectional | GCS starts upload (`1..=128`); vehicle replies to `#43` (`0..=128`) |
| `45` | `MISSION_CLEAR_ALL` | `232` | `2 B` | `3 B` | GCS -> Vehicle | Clear stored mission when not `Running` |
| `46` | `MISSION_ITEM_REACHED` | `11` | `2 B` | `2 B` | Vehicle -> GCS | Outbound edge burst when a waypoint is reached |
| `47` | `MISSION_ACK` | `153` | `3 B` | `8 B` | Bidirectional | Upload/clear/error result from vehicle; download completion from GCS |
| `51` | `MISSION_REQUEST_INT` | `196` | `4 B` | `5 B` | Bidirectional | Vehicle requests item `seq` during upload; GCS requests item `seq` during download |
| `73` | `MISSION_ITEM_INT` | `38` | `37 B` | `38 B` | Bidirectional | Single integer-coordinate waypoint (`x`/`y` in `1e-7 deg`) |

**Excluded legacy / non-contract messages `(Owner, Profile)`:**
- Float legacy mission messages `#39 MISSION_ITEM` and `#40 MISSION_REQUEST` are **excluded** and rejected at the wire decoder with `UnsupportedMessageId`.
- Standalone `#41 MISSION_SET_CURRENT`, partial-list `#37 MISSION_REQUEST_PARTIAL_LIST`, and `#38 MISSION_WRITE_PARTIAL_LIST` are **excluded** (`UnsupportedMessageId`); setting current uses `COMMAND_LONG(MAV_CMD_DO_SET_MISSION_CURRENT = 224)`.
- `#70 RC_CHANNELS_OVERRIDE`, `PARAM_*`, and `SETUP_SIGNING` remain excluded (`UnsupportedMessageId`).

### 1.2 Exact Little-Endian Wire Field Layouts `(XML)`

MAVLink v2 sorts base fields descending by scalar type width (preserving XML order on ties) and appends `<extensions/>` fields in XML order. Encoders strip trailing `0x00` payload bytes down to a minimum of `1` byte; decoders zero-extend shorter valid payloads up to the message's full v2 length (`1..=Full v2 Len`).

- **`#42 MISSION_CURRENT`** (`CRC_EXTRA = 28`, base `2 B`, full `18 B`):
  - `0..2` `u16 seq` *(base)*
  - `2..4` `u16 total` *(ext)*
  - `4..5` `u8 mission_state` *(ext, `MISSION_STATE`)*
  - `5..6` `u8 mission_mode` *(ext; `0` = unknown/unused in `0xB1`, authority/mode live in `HEARTBEAT.custom_mode`)*
  - `6..10` `u32 mission_id` *(ext; `0` when unused)*
  - `10..14` `u32 fence_id` *(ext; `0`)*
  - `14..18` `u32 rally_points_id` *(ext; `0`)*
- **`#43 MISSION_REQUEST_LIST`** (`CRC_EXTRA = 132`, base `2 B`, full `3 B`):
  - `0..1` `u8 target_system` *(base)*
  - `1..2` `u8 target_component` *(base)*
  - `2..3` `u8 mission_type` *(ext; trims to `2 B` on the wire when `mission_type == 0`, encodes `3 B` when non-zero)*
- **`#44 MISSION_COUNT`** (`CRC_EXTRA = 221`, base `4 B`, full `9 B`):
  - `0..2` `u16 count` *(base)*
  - `2..3` `u8 target_system` *(base)*
  - `3..4` `u8 target_component` *(base)*
  - `4..5` `u8 mission_type` *(ext)*
  - `5..9` `u32 opaque_id` *(ext; `0` when unused)*
- **`#45 MISSION_CLEAR_ALL`** (`CRC_EXTRA = 232`, base `2 B`, full `3 B`):
  - `0..1` `u8 target_system` *(base)*
  - `1..2` `u8 target_component` *(base)*
  - `2..3` `u8 mission_type` *(ext)*
- **`#46 MISSION_ITEM_REACHED`** (`CRC_EXTRA = 11`, base `2 B`, full `2 B`):
  - `0..2` `u16 seq` *(base)*
- **`#47 MISSION_ACK`** (`CRC_EXTRA = 153`, base `3 B`, full `8 B`):
  - `0..1` `u8 target_system` *(base)*
  - `1..2` `u8 target_component` *(base)*
  - `2..3` `u8 ack_type` (`type` in XML, `MAV_MISSION_RESULT`) *(base)*
  - `3..4` `u8 mission_type` *(ext)*
  - `4..8` `u32 opaque_id` *(ext; `0` when unused)*
- **`#51 MISSION_REQUEST_INT`** (`CRC_EXTRA = 196`, base `4 B`, full `5 B`):
  - `0..2` `u16 seq` *(base)*
  - `2..3` `u8 target_system` *(base)*
  - `3..4` `u8 target_component` *(base)*
  - `4..5` `u8 mission_type` *(ext)*
- **`#73 MISSION_ITEM_INT`** (`CRC_EXTRA = 38`, base `37 B`, full `38 B`):
  - `0..4` `f32 param1` *(base)*
  - `4..8` `f32 param2` *(base)*
  - `8..12` `f32 param3` *(base)*
  - `12..16` `f32 param4` *(base)*
  - `16..20` `i32 x` *(base, latitude in `1e-7 deg`)*
  - `20..24` `i32 y` *(base, longitude in `1e-7 deg`)*
  - `24..28` `f32 z` *(base, altitude in meters)*
  - `28..30` `u16 seq` *(base)*
  - `30..32` `u16 command` *(base)*
  - `32..33` `u8 target_system` *(base)*
  - `33..34` `u8 target_component` *(base)*
  - `34..35` `u8 frame` *(base)*
  - `35..36` `u8 current` *(base)*
  - `36..37` `u8 autocontinue` *(base)*
  - `37..38` `u8 mission_type` *(ext)*

### 1.3 Enum Constants `(XML)`

- **`MAV_MISSION_TYPE`:** `0 = MAV_MISSION_TYPE_MISSION` *(sole supported type `(Owner)`)*, `1 = MAV_MISSION_TYPE_FENCE`, `2 = MAV_MISSION_TYPE_RALLY`, `255 = MAV_MISSION_TYPE_ALL`.
- **`MAV_FRAME` (global integer subset):** `5 = MAV_FRAME_GLOBAL_INT`, `6 = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT`.
- **`MAV_CMD` (mission subset):** `16 = MAV_CMD_NAV_WAYPOINT`, `193 = MAV_CMD_DO_PAUSE_CONTINUE`, `224 = MAV_CMD_DO_SET_MISSION_CURRENT`, `300 = MAV_CMD_MISSION_START`.
- **`MISSION_STATE` (`#42.mission_state`):** `0 = UNKNOWN`, `1 = NO_MISSION` (empty store), `2 = NOT_STARTED` (`Idle` with `1..=128` items loaded), `3 = ACTIVE` (`Running`), `4 = PAUSED` (`Paused`), `5 = COMPLETE` (`Completed`).
- **`MAV_MISSION_RESULT` (`#47.type`):** `0 = ACCEPTED`, `1 = ERROR`, `2 = UNSUPPORTED_FRAME`, `3 = UNSUPPORTED`, `4 = NO_SPACE`, `5 = INVALID`, `6 = INVALID_PARAM1`, `7 = INVALID_PARAM2`, `8 = INVALID_PARAM3`, `9 = INVALID_PARAM4`, `10 = INVALID_PARAM5_X`, `11 = INVALID_PARAM6_Y`, `12 = INVALID_PARAM7`, `13 = INVALID_SEQUENCE`, `14 = DENIED`, `15 = OPERATION_CANCELLED`.

---

## 2. Waypoint Item Validation & Rejection Codes

Every `#73 MISSION_ITEM_INT` in an upload is validated strictly before committing the candidate list. Checks run in the order listed so error reporting is deterministic across `bbstack#224` and `bbops#165`.

| Field | Rule Source | Accepted Values | Rejection (`MAV_MISSION_RESULT`) |
| :--- | :--- | :--- | :--- |
| `mission_type` | `(Owner)` | `MAV_MISSION_TYPE_MISSION (0)` only | `MAV_MISSION_UNSUPPORTED (3)` |
| `seq` | `(XML, Owner)` | Exact requested sequence `0..count-1` | `MAV_MISSION_INVALID_SEQUENCE (13)` |
| `command` | `(Owner)` | `MAV_CMD_NAV_WAYPOINT (16)` only | `MAV_MISSION_UNSUPPORTED (3)` |
| `frame` | `(Owner)` | `MAV_FRAME_GLOBAL_RELATIVE_ALT_INT (6)` or `MAV_FRAME_GLOBAL_INT (5)` | `MAV_MISSION_UNSUPPORTED_FRAME (2)` |
| `x` (lat `1e-7 deg`) | `(Profile)` | `[-900_000_000, 900_000_000]` | `MAV_MISSION_INVALID_PARAM5_X (10)` |
| `y` (lon `1e-7 deg`) | `(Profile)` | `[-1_800_000_000, 1_800_000_000]` | `MAV_MISSION_INVALID_PARAM6_Y (11)` |
| `z` (alt `m`) | `(Profile)` | Any finite `f32` (ignored by 2D follower; stored verbatim for download) | `MAV_MISSION_INVALID_PARAM7 (12)` |
| `param1` (hold `s`) | `(Profile)` | Finite `0.0` (timed holds not supported in 2D Slice 2) | `MAV_MISSION_INVALID_PARAM1 (6)` |
| `param2` (accept `m`) | `(Owner, Profile)` | Finite `0.0` (domain default) OR finite value in `[0.5, 50.0]` | `MAV_MISSION_INVALID_PARAM2 (7)` |
| `param3` (pass `m`) | `(Profile)` | Finite `0.0` (pass-through only; no orbit radius) | `MAV_MISSION_INVALID_PARAM3 (8)` |
| `param4` (yaw `deg`) | `(XML, Profile)` | `NaN` (standard `common.xml` "face next waypoint") or any finite `f32`; `±Inf` rejected | `MAV_MISSION_INVALID_PARAM4 (9)` |
| `autocontinue` | `(Profile)` | `1` only | `MAV_MISSION_INVALID (5)` |
| `current` | `(Profile)` | Any `u8` (ignored on upload; stored as `0`; active index comes from execution state) | — |

---

## 3. Transfer Handshakes & Retries vs. ADR-111 Actuation

**Data transfer vs. actuation split `(Owner)`:** Mission upload, download, and clear are staged data-transfer exchanges where packet retransmissions are permitted and expected. Only the three `COMMAND_LONG` execution commands in §4 are non-retrying ADR-111 actuation commands.

### 3.1 Upload (`GCS -> Vehicle`) `(XML, Owner, Profile)`
1. **Addressing & ingress `(Profile)`:** Frames not targeting `(self.system_id, self.component_id)` (or broadcast `0`) are ignored silently. On `UntrustedNetworkTelemetryOnly` or failed `NetworkSigned` admission, mission transfer frames produce no state change (`UntrustedNetworkTelemetryOnly` denies commands and ignores transfer mutations; failed `NetworkSigned` stays silent).
2. **Initiation (`#44 MISSION_COUNT`):**
   - `mission_type != MAV_MISSION_TYPE_MISSION (0)` -> `#47 MISSION_ACK(MAV_MISSION_UNSUPPORTED (3))`.
   - Mission runner is `Running` -> `#47 MISSION_ACK(MAV_MISSION_DENIED (14))` (operator must pause to `HoldPosition` before uploading).
   - **`count == 0` (zero-count upload) `(Owner)`:** Rejected with `#47 MISSION_ACK(MAV_MISSION_INVALID (5))` — callers MUST use `#45 MISSION_CLEAR_ALL` to clear the mission store. *(Distinct from an empty-store download in §3.2.)*
   - `count > 128` -> `#47 MISSION_ACK(MAV_MISSION_NO_SPACE (4))`.
   - `1..=128` -> allocates/resets a staged candidate buffer (never touching the active store) and sends `#51 MISSION_REQUEST_INT(seq = 0, mission_type = 0)`.
3. **Item exchange (`#51` <-> `#73`):**
   - Vehicle validates each `#73 MISSION_ITEM_INT` per §2. On validation error, candidate staging aborts with the matching `#47 MISSION_ACK` error code and the previously active store remains untouched.
   - **Per-item timeout `(Owner)`:** `1_500 ms` per item. Vehicle may retransmit `#51 MISSION_REQUEST_INT(seq)` within the `1_500 ms` window; if no valid `#73` arrives before `1_500 ms`, candidate staging aborts with `#47 MISSION_ACK(MAV_MISSION_OPERATION_CANCELLED (15))` and the active store remains untouched.
4. **Atomic swap `(Owner)`:** Once all `0..count-1` items validate, the candidate buffer swaps atomically into the active store, runner state becomes `Idle` (`current_seq = 0`, `MISSION_STATE_NOT_STARTED`), vehicle sends `#47 MISSION_ACK(MAV_MISSION_ACCEPTED (0))`, and vehicle emits an immediate `#42 MISSION_CURRENT` transition burst.

### 3.2 Download (`GCS <- Vehicle`) `(XML, Owner, Profile)`
1. GCS sends `#43 MISSION_REQUEST_LIST(mission_type = 0)`. Non-zero `mission_type` replies `#47 MISSION_ACK(MAV_MISSION_UNSUPPORTED (3))`. Download is read-only and allowed in every runner state (including `Running`).
2. Vehicle replies `#44 MISSION_COUNT(count = stored_len, mission_type = 0)`.
   - **Empty-store download `(Profile)`:** When no mission is stored, vehicle replies `#44 MISSION_COUNT(count = 0, mission_type = 0)` and **no item requests follow** (distinct from a zero-count upload, which returns `MAV_MISSION_INVALID`).
3. For `stored_len > 0`, GCS sends `#51 MISSION_REQUEST_INT(seq, mission_type = 0)` for `0..stored_len-1`. Vehicle replies `#73 MISSION_ITEM_INT(seq, ...)` (wrong `mission_type` -> `#47 MISSION_ACK(MAV_MISSION_UNSUPPORTED (3))`; `seq >= stored_len` -> `#47 MISSION_ACK(MAV_MISSION_INVALID_SEQUENCE (13))`).
4. GCS concludes download with `#47 MISSION_ACK(MAV_MISSION_ACCEPTED (0))`.

### 3.3 Clear (`#45 MISSION_CLEAR_ALL`) `(Owner, Profile)`
- `mission_type != MAV_MISSION_TYPE_MISSION (0)` -> `#47 MISSION_ACK(MAV_MISSION_UNSUPPORTED (3))`.
- Runner state is `Running` -> `#47 MISSION_ACK(MAV_MISSION_DENIED (14))`.
- Otherwise clears the active mission store, transitions runner to `Idle` (`current_seq = 0`, `total = 0`, `MISSION_STATE_NO_MISSION`), replies `#47 MISSION_ACK(MAV_MISSION_ACCEPTED (0))`, and emits an immediate `#42 MISSION_CURRENT` transition burst.

### 3.4 Progress Telemetry `(Owner, Profile)`
- **`#42 MISSION_CURRENT`:** Emitted periodically at `1 Hz` (`1_000_000 us`) **plus an immediate out-of-band burst** on any `(seq, total, mission_state)` transition.
- **`#46 MISSION_ITEM_REACHED`:** Emitted as an immediate outbound edge burst carrying the reached `seq` when the vehicle enters the waypoint acceptance radius (before advancing `current_seq` or entering `Completed`).

---

## 4. Execution Commands, Preconditions & `0xB1` Reporting

All mission execution controls are single-shot `#76 COMMAND_LONG -> #77 COMMAND_ACK` actuation commands (non-retrying per `bbops` ADR-111 `(Owner)`). Non-finite parameters always return `MAV_RESULT_DENIED`.

| Command | Parameters `(XML, Owner, Profile)` | `NetworkSigned` Clock Bound & Watermark `(Owner)` | State Transition & `0xB1` Mode `(Owner, Profile)` |
| :--- | :--- | :--- | :--- |
| `MAV_CMD_MISSION_START (300)` | `param1`: first `seq` (`0.0` or integer in `0..count-1`); `param2`: last `seq` (`0.0` = `count - 1`, or integer in `first..count-1`); `param3..7 = 0.0` | Enforced (`5 s` bound + startup watermark) | Starts `Running` from `first` through `last`; stages `CompanionMode::AutonomousVelocity (2)` (reported under `ControlAuthority::CompanionAutonomous (2)`). |
| `MAV_CMD_DO_PAUSE_CONTINUE (193)` | `param1 == 0.0` (Pause) or `param1 == 1.0` (Continue); any other `param1` -> `DENIED` | Pause (`0.0`) is **stop-exempt**; Continue (`1.0`) is **enforced** (`5 s` bound + startup watermark) | Pause: `Running -> Paused` (preserves `current_seq`, stages `CompanionMode::HoldPosition (3)`). Continue: `Paused -> Running` from preserved `current_seq`, stages `AutonomousVelocity (2)`. |
| `MAV_CMD_DO_SET_MISSION_CURRENT (224)` | `param1`: integer `seq` in `0..count-1` (or `-1.0` to keep current `seq`); `param2`: reset (`0.0` or `1.0`) | Enforced (`5 s` bound + startup watermark) | Updates `current_seq` on a non-empty store (`param2 == 1.0` resets `Completed -> Idle`/`Paused` per state) and bursts `#42 MISSION_CURRENT`. |

**Domain, `LinkTier`, and `EdgeIngress` preconditions `(Owner)`:**
- **Supported 2D domains in `LinkTier::SitlLocal`:** `VehicleDomain::Rover` and `VehicleDomain::SurfaceBoat`.
- **Denied domains/tiers (`MAV_RESULT_DENIED`):** `Quadcopter`, `Biped`, `Quadruped`, `EdgeIngress::UntrustedNetworkTelemetryOnly`, and pre-EKF `LinkTier::DirectBench`.
- **Run preconditions for `MISSION_START` and `Continue` `(Profile)`:** Non-empty mission store, `McuTelemetry.armed == true`, active authority not `DirectCrsfOverride` or `McuFailsafe`, healthy companion-to-MCU trunk (`<= 200 ms`), and fresh finite 2D pose; otherwise `MAV_RESULT_DENIED` with no state change.
- **Completion `(Owner)`:** Reaching the final waypoint (`last_seq`) emits `#46 MISSION_ITEM_REACHED`, transitions runner to `Completed` (`MISSION_STATE_COMPLETE (5)`), bursts `#42 MISSION_CURRENT`, and stages `CompanionMode::HoldPosition (3)`.

---

## 5. Lost GCS Link & Authority Takeover (Physical Vehicle Outcomes)

| Trigger | Physical Vehicle & Mission Runner Outcome `(Owner)` |
| :--- | :--- |
| **GCS `HEARTBEAT` silence during `Running` (trunk and pose healthy)** | Mission **continues** to completion (`Completed`), then stages `CompanionMode::HoldPosition` (Rover brakes/holds; SurfaceBoat holds station). `P1` safety-pilot RC override (`<= 150 ms`) and `P4` `200 ms` MCU trunk failsafe remain active at `1 kHz`. |
| **`DirectCrsfOverride` (`P1` RC override switch ON)** | Immediately pauses `Running -> Paused` (preserving `current_seq`) and stages `CompanionMode::HoldPosition` on the companion so releasing RC override **holds position with no automatic resume** until an explicit operator `DO_PAUSE_CONTINUE(1)` or `MISSION_START`. |
| **`CompanionTeleop` (`#84` velocity setpoint or `DO_SET_MODE(TeleopVelocity)`)** | Immediately pauses `Running -> Paused` (preserving `current_seq`); teleop velocity drives the vehicle under `P2` with its `300 ms` zero-velocity deadman, and never auto-resumes the mission when teleop stops. |
| **`HoldPosition` (`NAV_LOITER_UNLIM` or `DO_SET_MODE(HoldPosition)`)** | Immediately pauses `Running -> Paused` (preserving `current_seq`) and holds position (`CompanionMode::HoldPosition`) without automatic resume. |
| **`McuFailsafe` (`P4`, e.g., `> 200 ms` companion trunk loss)** | Immediately pauses `Running -> Paused` (preserving `current_seq`) and stages `CompanionMode::HoldPosition` so trunk recovery does not auto-resume mission travel (MCU `P4` failsafe law applies while trunk is down). |
| **Vehicle Disarm (`McuTelemetry.armed == false`)** | Transitions the mission runner to **`Idle`** (`MISSION_STATE_NOT_STARTED` if waypoints are stored, `MISSION_STATE_NO_MISSION` if empty), preserving stored waypoints and requiring a fresh `MISSION_START` after re-arming (a prior paused run is not resumable via `Continue`). |

---

## 6. Limits & 2D Guidance Defaults `(Owner, Profile)`

| Parameter | Value | Rule Source |
| :--- | :--- | :--- |
| Stored waypoint count | `1..=128` (`0` upload -> `MAV_MISSION_INVALID`, `> 128` -> `MAV_MISSION_NO_SPACE`) | `(Owner)` |
| Per-item upload timeout | `1_500 ms` (`MAV_MISSION_OPERATION_CANCELLED`) | `(Owner)` |
| `Rover` default cruise speed / acceptance radius | `2.0 m/s` / `2.0 m` | `(Owner)` |
| `SurfaceBoat` default cruise speed / acceptance radius | `1.5 m/s` / `3.0 m` | `(Owner)` |
| Per-waypoint acceptance radius override (`param2 > 0`) | `[0.5, 50.0] m` (outside range -> `MAV_MISSION_INVALID_PARAM2`) | `(Owner)` |
| `MISSION_CURRENT` periodic rate | `1 Hz` (`1_000_000 us`) + immediate transition burst | `(Owner)` |
