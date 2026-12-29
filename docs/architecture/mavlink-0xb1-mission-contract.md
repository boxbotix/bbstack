# `0xB1` Waypoint Mission Wire Contract (`bbnav` <-> `bbops`)

**Status:** Binding `0xB1` waypoint mission contract (`§ 1` wire tables + `#43` + verbatim owner seven-point contract in `§ 1.4` from `boxbotix/bbstack#223` Slice 1, and `§§ 2–6` behaviour rules adopted and backed by executable reference-model history and live `bbnav sitl` tests in `boxbotix/bbstack#224` Slice 2; owner-approved 2026-12-29 in [`#223` `issuecomment-8192107244`](https://github.com/boxbotix/bbstack/issues/223#issuecomment-8192107244), `#43` download initiation in [`PR #225` `issuecomment-8192395066`](https://github.com/boxbotix/bbstack/pull/225#issuecomment-8192395066), Option B + `OPEN-Q-3` Option 1 on `PR #225` at `sha256:f0195f296579`, and `#224` Slice 2 `design`-track approval at `sha256:f272553e5e4a`).
**Paired Issues:** `boxbotix/bbstack#223` (contract + sans-I/O wire codecs), `boxbotix/bbstack#224` (mission store, 2D Pure Pursuit follower, and `Rover` / `SurfaceBoat` SITL execution), `boxbotix/bbops#165` (GCS mission planner and `internal/mocksitl`, pinned to the merged `main` SHA of `#223`).
**Upstream Provenance:** Clean-room wire definitions derived strictly from MIT-licensed `mavlink/mavlink` `message_definitions/v1.0/common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` (blob `f7bd39611b2531d69ead7e65084b9c54153f3f32`; see `THIRD_PARTY_NOTICES`). Zero `ardupilotmega` or GPLv3 sources.
**Crate Boundary:** Mission state, transfer, and 2D guidance live strictly in `crates/bbnav`. Zero MAVLink imports or protocol types enter `bbcore`, `bbwire`, `bbcrsf`, or `firmware/bbpilot`.

**Rule provenance tags used in this document:**
- **`(XML)`** — Wire schema, field types, offsets, `CRC_EXTRA`, or enum values defined by pinned `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`.
- **`(Owner)`** — Binding decision from the owner's seven-point contract (`#223` `issuecomment-8192107244`) or `#43` download initiation (`PR #225` `issuecomment-8192395066`).
- **`(Profile)`** — Binding `0xB1`-profile-specific behaviour rules in `§§ 2–6`, adopted and verified by executable reference-model history tests and live `bbnav sitl` execution in `#224`.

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
  - `0..2` `u16 seq` *(base; `0` when no mission is stored)*
  - `2..4` `u16 total` *(ext; `(XML)` L5476: `1..=128` when loaded, **`65535` (`UINT16_MAX`) when no mission is present on the vehicle** — never `0`, which in `common.xml` means `total` is unsupported)*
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
  - `0..2` `u16 count` *(base; `0..=128` on vehicle download reply, `1..=128` on GCS upload)*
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
- **`MAV_RESULT` (`#77.result` subset):** `0 = MAV_RESULT_ACCEPTED`, `2 = MAV_RESULT_DENIED`, `3 = MAV_RESULT_UNSUPPORTED`, `4 = MAV_RESULT_FAILED` *(used by `224` on absent/out-of-range sequence per `common.xml` L1696)*.
- **`MISSION_STATE` (`#42.mission_state`):** `0 = UNKNOWN`, `1 = NO_MISSION` (empty store; paired with `total = 65535`), `2 = NOT_STARTED` (`Idle` with `1..=128` items loaded), `3 = ACTIVE` (`Running`), `4 = PAUSED` (`Paused`), `5 = COMPLETE` (`Completed`).
- **`MAV_MISSION_RESULT` (`#47.type`):** `0 = ACCEPTED`, `1 = ERROR`, `2 = UNSUPPORTED_FRAME`, `3 = UNSUPPORTED`, `4 = NO_SPACE`, `5 = INVALID`, `6 = INVALID_PARAM1`, `7 = INVALID_PARAM2`, `8 = INVALID_PARAM3`, `9 = INVALID_PARAM4`, `10 = INVALID_PARAM5_X`, `11 = INVALID_PARAM6_Y`, `12 = INVALID_PARAM7`, `13 = INVALID_SEQUENCE`, `14 = DENIED`, `15 = OPERATION_CANCELLED`.

### 1.4 Binding Owner-Approved Seven-Point Contract (`#223` `issuecomment-8192107244`, verbatim) & `#43`

Quoted word-for-word from [`#223` `issuecomment-8192107244`](https://github.com/boxbotix/bbstack/issues/223#issuecomment-8192107244) (binding in Slice 1 together with `§ 1.1–1.3` and `#43 MISSION_REQUEST_LIST` per [`PR #225` `issuecomment-8192395066`](https://github.com/boxbotix/bbstack/pull/225#issuecomment-8192395066)):

> 1. **Message set (`common.xml` only, integer mission protocol only):**
>    - `#44 MISSION_COUNT`, `#51 MISSION_REQUEST_INT`, `#73 MISSION_ITEM_INT`, `#47 MISSION_ACK`, `#45 MISSION_CLEAR_ALL`, `#42 MISSION_CURRENT` (`1 Hz` periodic + immediate transition burst), and `#46 MISSION_ITEM_REACHED` (outbound edge burst).
>    - `mission_type == MAV_MISSION_TYPE_MISSION (0)` only (`FENCE` / `RALLY` rejected with `MAV_MISSION_UNSUPPORTED`). Float `#39 MISSION_ITEM` / `#40 MISSION_REQUEST` are excluded.
> 2. **Item types & coordinate frames:**
>    - `MAV_CMD_NAV_WAYPOINT (16)` only in global integer frames (`MAV_FRAME_GLOBAL_RELATIVE_ALT_INT (6)` or `MAV_FRAME_GLOBAL_INT (5)`); other commands/frames answer `MAV_MISSION_UNSUPPORTED` / `MAV_MISSION_UNSUPPORTED_FRAME`.
> 3. **Execution commands & `0xB1` `HEARTBEAT.custom_mode` reporting:**
>    - Single-shot `#76 COMMAND_LONG -> #77 COMMAND_ACK` (aligned with `bbops` ADR-111): `MAV_CMD_MISSION_START (300)`, `MAV_CMD_DO_PAUSE_CONTINUE (193)` (`param1 = 0` Pause, `param1 = 1` Continue), and `MAV_CMD_DO_SET_MISSION_CURRENT (224)` (instead of standalone `#41 MISSION_SET_CURRENT`).
>    - Supported 2D domains in `LinkTier::SitlLocal`: **both `Rover` and `SurfaceBoat`** (`Quadcopter` and legged domains denied; `UntrustedNetworkTelemetryOnly` and pre-EKF `DirectBench` denied; `NetworkSigned` 5-second start-command clock bound and startup watermark enforced on start/continue while pause is stop-exempt).
>    - Active `Running` mission reports `CompanionMode::AutonomousVelocity` (nibble `2`) under `ControlAuthority::CompanionAutonomous` (`2`); `Paused` or `Completed` (final waypoint reached) stages `CompanionMode::HoldPosition` (nibble `3`).
> 4. **Lost GCS link:**
>    - GCS `HEARTBEAT` silence **continues the mission** to completion (`HoldPosition`) as long as the local companion-to-MCU trunk and pose remain healthy (`P1` safety-pilot RC override and `P4` `200 ms` MCU trunk failsafe remain active at `1 kHz`).
> 5. **Authority ladder & takeover (no surprise auto-resume):**
>    - Any transition into `DirectCrsfOverride`, `CompanionTeleop` (`#84` velocity or `DO_SET_MODE(TeleopVelocity)`), `HoldPosition` (`NAV_LOITER_UNLIM` / `DO_SET_MODE`), or `McuFailsafe` immediately pauses the active mission (`Running -> Paused`, preserving `current_seq`) and stages `HoldPosition` so releasing RC override holds position until an explicit operator resume or start command; disarm transitions the mission runner to `Idle`.
> 6. **Upload retries vs ADR-111 actuation:**
>    - Confirmed: mission upload/download is staged candidate data transfer (retransmissions allowed, atomic swap only when all `0..count` items validate, and uploads or `MISSION_CLEAR_ALL` are rejected with `MAV_MISSION_DENIED` while a mission is `Running` until paused); only `MISSION_START`, `DO_PAUSE_CONTINUE`, and `DO_SET_MISSION_CURRENT` are non-retrying `COMMAND_LONG` actuation commands.
> 7. **Limits:**
>    - `1..=128` items (`count == 0` -> `MAV_MISSION_INVALID` — use `MISSION_CLEAR_ALL`; `count > 128` -> `MAV_MISSION_NO_SPACE`), `1_500 ms` per-item upload timeout (`MAV_MISSION_OPERATION_CANCELLED`), default cruise speed / acceptance radius `2.0 m/s` & `2.0 m` (`Rover`) and `1.5 m/s` & `3.0 m` (`SurfaceBoat`), with per-waypoint `param2 > 0` acceptance radius override in `[0.5, 50.0] m`.

---

> **Binding Status for `§§ 2–6` (`#224` Slice 2 adoption):**
> `§ 1` wire tables, `#43` download initiation, the verbatim owner seven-point contract in `§ 1.4`, and the `(Profile)` behaviour rules in `§§ 2–6` below are **binding** (`boxbotix/bbstack#224` Slice 2, backed by executable reference-model history tests in `crates/bbnav/src/mission.rs` and `crates/bbnav/src/mavlink.rs` and live UDP `bbnav sitl` execution in `crates/bbnav/tests/sitl_mission.rs`).

## 2. Waypoint Item Validation & Rejection Codes

After duplicate-retry filtering (§3.1.3), every expected `#73 MISSION_ITEM_INT` in an upload is validated in the order below so error reporting is deterministic across `bbstack#224` and `bbops#165`.

| Field | Rule Source | Accepted Values | Rejection (`MAV_MISSION_RESULT`) |
| :--- | :--- | :--- | :--- |
| `mission_type` | `(Owner)` | `MAV_MISSION_TYPE_MISSION (0)` only | `MAV_MISSION_UNSUPPORTED (3)` |
| `seq` | `(XML, Owner)` | Exact expected `next_seq` (`item.seq < next_seq` handled as idempotent duplicate in §3.1.3; `item.seq > next_seq` rejected here) | `MAV_MISSION_INVALID_SEQUENCE (13)` |
| `command` | `(Owner)` | `MAV_CMD_NAV_WAYPOINT (16)` only | `MAV_MISSION_UNSUPPORTED (3)` |
| `frame` | `(Owner)` | `MAV_FRAME_GLOBAL_RELATIVE_ALT_INT (6)` or `MAV_FRAME_GLOBAL_INT (5)` | `MAV_MISSION_UNSUPPORTED_FRAME (2)` |
| `x` (lat `1e-7 deg`) | `(Profile)` | `[-900_000_000, 900_000_000]` | `MAV_MISSION_INVALID_PARAM5_X (10)` |
| `y` (lon `1e-7 deg`) | `(Profile)` | `[-1_800_000_000, 1_800_000_000]` | `MAV_MISSION_INVALID_PARAM6_Y (11)` |
| `z` (alt `m`) | `(Profile)` | Any finite `f32` (ignored by 2D follower; stored verbatim for download) | `MAV_MISSION_INVALID_PARAM7 (12)` |
| `param1` (hold `s`) | `(Profile)` | Finite `0.0` (timed holds not supported in 2D Slice 2) | `MAV_MISSION_INVALID_PARAM1 (6)` |
| `param2` (accept `m`) | `(Owner, Profile)` | Finite `0.0` (domain default) OR finite value in `[0.5, 50.0]` | `MAV_MISSION_INVALID_PARAM2 (7)` |
| `param3` (pass `m`) | `(Profile)` | Finite `0.0` (pass-through only; no orbit radius) | `MAV_MISSION_INVALID_PARAM3 (8)` |
| `param4` (yaw `deg`) | `(XML, Profile)` | `(XML)` L1127: `NaN` selects the current system yaw heading mode (yaw towards next waypoint is an example, not mandated by XML). `(Profile)`: 2D `Rover`/`SurfaceBoat` Pure Pursuit ignores `param4` and steers along the active leg toward the lookahead point; `NaN` or any finite `f32` is accepted and stored verbatim for download; `±Inf` rejected | `MAV_MISSION_INVALID_PARAM4 (9)` |
| `autocontinue` | `(Profile)` | `1` only | `MAV_MISSION_INVALID (5)` |
| `current` | `(Profile)` | Any `u8` (ignored on upload; stored as `0`; active index comes from execution state) | — |

---

## 3. Transfer Handshakes & Retries vs. ADR-111 Actuation

**Data transfer vs. actuation split `(Owner)`:** Mission upload, download, and clear are staged data-transfer exchanges where packet retransmissions are permitted and expected. Only the three `COMMAND_LONG` execution commands in §4 are non-retrying ADR-111 actuation commands.

### 3.1 Upload (`GCS -> Vehicle`) `(XML, Owner, Profile)`

1. **Addressing & ingress `(Profile)`:** Frames not targeting `(self.system_id, self.component_id)` (or broadcast `0`) are ignored silently. On `UntrustedNetworkTelemetryOnly`, `#76` commands are answered `MAV_RESULT_DENIED` and inbound `MISSION_*` transfer frames are dropped silently with zero state change (avoiding unauthenticated UDP reply amplification); on failed `NetworkSigned` admission, all frames stay silent with zero state change.
2. **Initiation (`#44 MISSION_COUNT`):**
   - `mission_type != MAV_MISSION_TYPE_MISSION (0)` -> `#47 MISSION_ACK(MAV_MISSION_UNSUPPORTED (3))`.
   - Mission runner is `Running` -> `#47 MISSION_ACK(MAV_MISSION_DENIED (14))` (operator must pause to `HoldPosition` before uploading).
   - **`count == 0` (zero-count upload) `(Owner)`:** Rejected with `#47 MISSION_ACK(MAV_MISSION_INVALID (5))` — callers MUST use `#45 MISSION_CLEAR_ALL` to clear the mission store. *(Distinct from an empty-store download in §3.2.)*
   - `count > 128` -> `#47 MISSION_ACK(MAV_MISSION_NO_SPACE (4))`.
   - `1..=128` -> starts/replaces a staged candidate upload session for peer `(frame.system_id, frame.component_id)` with `expected_count = count`, `next_seq = 0`, and per-item deadline `now_us + 1_500_000` (never touching the active store, and clearing any prior repeat-ACK peer eligibility), then emits `#51 MISSION_REQUEST_INT(seq = 0, mission_type = 0)`.
3. **Duplicate handling, item validation & lost final ACK `(Owner, Profile)`:**
   - **When an upload staging session is active (expecting `next_seq` in `0..expected_count`):**
     - Frames from a different `(system_id, component_id)` than the active upload peer are ignored silently.
     - `mission_type != MAV_MISSION_TYPE_MISSION (0)` -> `#47 MISSION_ACK(MAV_MISSION_UNSUPPORTED (3))` and abort candidate staging (active store untouched).
     - **Duplicate already-accepted item (`item.seq < next_seq`):** Handled **before** §2 sequence validation. Ignored silently while **preserving** the already-staged bytes at `item.seq` and **preserving** the existing `1_500 ms` deadline for `next_seq` (no deadline reset, no abort, no request storm).
     - **Expected item (`item.seq == next_seq`):** Validated per §2. On failure, abort candidate staging (active store untouched) and emit the matching `#47 MISSION_ACK` error code. On success, store in candidate slot `next_seq` (with `current` normalized to `0`), increment `next_seq += 1`, and reset the `1_500 ms` per-item deadline. If `next_seq < expected_count`, emit `#51 MISSION_REQUEST_INT(seq = next_seq, mission_type = 0)`. If `next_seq == expected_count`, execute step 5 (atomic swap).
     - **Genuinely out-of-order item (`item.seq > next_seq` or `item.seq >= expected_count`):** Abort candidate staging (active store untouched) and emit `#47 MISSION_ACK(MAV_MISSION_INVALID_SEQUENCE (13))`.
   - **Per-item timeout `(Owner, Profile)`:** Vehicle retransmits `#51 MISSION_REQUEST_INT(next_seq)` every `500 ms` (`500_000 us`) within the `1_500 ms` window; if no valid `#73` for `next_seq` arrives before `1_500 ms` (checked on periodic polls and inbound arrival), abort candidate staging (active store untouched) and emit `#47 MISSION_ACK(MAV_MISSION_OPERATION_CANCELLED (15))`.
   - **When no upload staging session is active — lost final ACK recovery vs. unsolicited items `(Profile)`:**
     - Remember only the peer `(system_id, component_id)` eligible for a repeat ACK until the next accepted `#44 MISSION_COUNT`, `#45 MISSION_CLEAR_ALL`, `MAV_CMD_MISSION_START (300)`, or `MAV_CMD_DO_PAUSE_CONTINUE (193, param1 = 1)` (Continue).
     - With no active staging session and the runner stopped (`runner_state != Running`), compare that eligible peer's repeated final `#73 MISSION_ITEM_INT` (`mission_type == 0`) to the last committed item in the mission store after normalizing the ignored `current` byte to `0` (comparing floats by IEEE-754 `to_bits()`). On an exact match, re-send `#47 MISSION_ACK(MAV_MISSION_ACCEPTED (0))` without changing the store or runner. Otherwise stay silent (no ACK, no store or runner change).
4. **Retry & out-of-order walkthroughs `(Profile)`:**
   - *Retried item `0` in a 2-item upload:* `COUNT(2)` -> vehicle sends `REQUEST_INT(0)` (and a retry) -> GCS sends two copies of item `0` within `1_500 ms`. First item `0` validates, stores slot `0`, advances `next_seq = 1`, sets deadline `t1 + 1_500 ms`, sends `REQUEST_INT(1)`. Second item `0` has `seq (0) < next_seq (1)`, so it is ignored before validation, preserving slot `0` bytes and deadline `t1 + 1_500 ms`. Item `1` arrives before deadline, validates, swaps atomically, and emits `MISSION_ACK(ACCEPTED)`.
   - *Lost final `MISSION_ACK(ACCEPTED)` (1-item `seq = 0, current = 1`):* GCS uploads one valid waypoint with `seq = 0, current = 1`. The vehicle validates it, stores it with `current = 0`, remembers only the uploading peer as eligible for a repeat ACK, sets runner `Idle`, and emits `MISSION_ACK(ACCEPTED)` (lost in transit). The same peer retransmits the identical item (`seq = 0, current = 1`). With no staging active and the runner stopped, the vehicle normalizes the incoming `current` byte to `0`, compares all fields (floats by IEEE-754 bits) against the last committed store item, finds a match, and re-sends `MISSION_ACK(ACCEPTED)` without changing the store or runner.
   - *Genuinely out-of-order item:* Upload expecting `next_seq = 0` receives `seq = 1` (`1 > 0`). Vehicle aborts candidate staging, leaves the previously active store untouched, and emits `MISSION_ACK(MAV_MISSION_INVALID_SEQUENCE (13))`.
5. **Single staging-cancellation invariant & atomic swap `(Owner, Profile)`:**
   - **Ordering rule:** Any accepted `MAV_CMD_MISSION_START (300)`, `MAV_CMD_DO_PAUSE_CONTINUE (193, param1 = 1)` (Continue), or `#45 MISSION_CLEAR_ALL` **immediately cancels and discards** any active upload staging session and clears repeat-ACK peer eligibility. On `MISSION_START` or `Continue`, if staging was active, the vehicle emits `#47 MISSION_ACK(MAV_MISSION_OPERATION_CANCELLED (15))` to the upload peer alongside the `COMMAND_ACK(ACCEPTED)`; on `MISSION_CLEAR_ALL`, the vehicle discards staging and emits only the clear's `#47 MISSION_ACK(MAV_MISSION_ACCEPTED (0))` + `#42 MISSION_CURRENT` burst.
   - **Atomic swap precondition:** Reaching `next_seq == expected_count` commits only when the staging session is still active and `runner_state != Running`. Commit swaps candidate -> active store atomically, sets runner to `Idle` (`current_seq = 0`, `MISSION_STATE_NOT_STARTED (2)`), records the uploading peer as eligible for a repeat ACK, emits `#47 MISSION_ACK(MAV_MISSION_ACCEPTED (0))`, and bursts `#42 MISSION_CURRENT`.
   - **Interleaving traces:**
     1. *Paused A -> `COUNT` for B -> `Continue` A -> late last item of B:* Staging B begins with A untouched; `Continue` A succeeds (`COMMAND_ACK(ACCEPTED)`), enters `Running` on A, cancels staging B and emits `MISSION_ACK(OPERATION_CANCELLED)` to B's peer; late item of B finds no active staging session and is ignored silently -> store stays A, runner stays `Running` on A.
     2. *Idle A -> `COUNT` for B -> `MISSION_START` A -> late last item of B:* Staging B begins with A untouched; `MISSION_START` A succeeds (`COMMAND_ACK(ACCEPTED)`), enters `Running` on A, cancels staging B and emits `MISSION_ACK(OPERATION_CANCELLED)` to B's peer; late item of B is ignored silently -> store stays A, runner stays `Running` on A.
     3. *Paused/Idle A -> `COUNT` for B -> `MISSION_CLEAR_ALL` -> late last item of B:* Staging B begins; `MISSION_CLEAR_ALL` clears A, cancels staging B, sets runner to `Idle` (`NO_MISSION`, `#42.total = 65535`), emits `MISSION_ACK(ACCEPTED)` + `#42 MISSION_CURRENT` burst; late item of B finds no active staging session and is ignored silently -> store stays empty (`0` items), runner stays `Idle` (`NO_MISSION`).

### 3.2 Download (`GCS <- Vehicle`) `(XML, Owner, Profile)`
1. GCS sends `#43 MISSION_REQUEST_LIST(mission_type = 0)`. Non-zero `mission_type` replies `#47 MISSION_ACK(MAV_MISSION_UNSUPPORTED (3))`. Download is read-only and allowed in every runner state (including `Running`).
2. Vehicle replies `#44 MISSION_COUNT(count = stored_len, mission_type = 0)`.
   - **Empty-store download vs. `#42.total` `(XML, Profile)`:** Both at empty startup and after `#45 MISSION_CLEAR_ALL`, `#44 MISSION_COUNT` replies `count = 0` with **no subsequent item requests** (distinct from a zero-count upload, which returns `MAV_MISSION_INVALID`), while periodic/burst `#42 MISSION_CURRENT` reports `seq = 0`, `total = 65535 (UINT16_MAX)`, and `mission_state = MISSION_STATE_NO_MISSION (1)` per `common.xml` L5476 (distinguishing empty store from `total = 0` unsupported).
3. For `stored_len > 0`, GCS sends `#51 MISSION_REQUEST_INT(seq, mission_type = 0)` for `0..stored_len-1`. Each request selects a stored index idempotently (retries simply re-serve `stored[seq]`): vehicle replies `#73 MISSION_ITEM_INT(seq, ...)` (wrong `mission_type` -> `#47 MISSION_ACK(MAV_MISSION_UNSUPPORTED (3))`; `seq >= stored_len` -> `#47 MISSION_ACK(MAV_MISSION_INVALID_SEQUENCE (13))`).
4. GCS concludes download with `#47 MISSION_ACK(MAV_MISSION_ACCEPTED (0))`.

### 3.3 Clear (`#45 MISSION_CLEAR_ALL`) `(Owner, Profile)`
- `mission_type != MAV_MISSION_TYPE_MISSION (0)` -> `#47 MISSION_ACK(MAV_MISSION_UNSUPPORTED (3))`.
- Runner state is `Running` -> `#47 MISSION_ACK(MAV_MISSION_DENIED (14))`.
- Otherwise cancels any active upload staging and clears repeat-ACK peer eligibility (§3.1.5), clears the active mission store, transitions runner to `Idle` (`current_seq = 0`, `MISSION_STATE_NO_MISSION (1)`), replies `#47 MISSION_ACK(MAV_MISSION_ACCEPTED (0))`, and bursts `#42 MISSION_CURRENT(seq = 0, total = 65535, mission_state = MISSION_STATE_NO_MISSION)`.

### 3.4 Progress Telemetry `(XML, Owner, Profile)`
- **`#42 MISSION_CURRENT`:** Emitted periodically at `1 Hz` (`1_000_000 us`) **plus an immediate out-of-band burst** on any `(seq, total, mission_state)` transition and following every accepted `MAV_CMD_DO_SET_MISSION_CURRENT (224)` (whether or not `seq` changed, per `common.xml` L1684). When empty (startup or post-clear), `seq = 0`, `total = 65535 (UINT16_MAX)`, `mission_state = MISSION_STATE_NO_MISSION (1)`; when loaded (`1..=128`), `total = stored_len`.
- **`#46 MISSION_ITEM_REACHED`:** Emitted as an immediate outbound edge burst carrying the reached `seq` when the vehicle enters the waypoint acceptance radius (before advancing `current_seq` or entering `Completed`).

---

## 4. Execution Commands, Preconditions & `0xB1` Reporting

All mission execution controls are single-shot `#76 COMMAND_LONG -> #77 COMMAND_ACK` actuation commands (non-retrying per `bbops` ADR-111 `(Owner)`). Non-finite parameters always return `MAV_RESULT_DENIED`.

| Command | Parameters `(XML, Owner, Profile)` | `NetworkSigned` Clock Bound & Watermark `(Owner)` | State Transition & `0xB1` Mode `(XML, Owner, Profile)` |
| :--- | :--- | :--- | :--- |
| `MAV_CMD_MISSION_START (300)` | `param1`: first `seq` (`0.0` or integer in `0..count-1`); `param2`: last `seq` (`0.0` = `count - 1`, or integer in `first..count-1`); `param3..7 = 0.0` | Enforced (`5 s` bound + startup watermark) | Cancels any active upload staging (§3.1.5); starts `Running` from `first` through `last`; stages `CompanionMode::AutonomousVelocity (2)` (reported under `ControlAuthority::CompanionAutonomous (2)`). |
| `MAV_CMD_DO_PAUSE_CONTINUE (193)` | `param1 == 0.0` (Pause) or `param1 == 1.0` (Continue); any other `param1` -> `DENIED` | Pause (`0.0`, finite params) is **stop-exempt**; Continue (`1.0`) is **enforced** (`5 s` bound + startup watermark) | Pause: `Running -> Paused` (preserves `current_seq`, stages `CompanionMode::HoldPosition (3)`), idempotent on `Paused`, `DENIED` on `Idle`/`Completed`. Continue: cancels any active upload staging (§3.1.5), resumes `Paused -> Running` from preserved `current_seq`, stages `AutonomousVelocity (2)`. |
| `MAV_CMD_DO_SET_MISSION_CURRENT (224)` | `param1`: integer `seq` in `0..count-1`, or `-1.0` (`common.xml` L1697: keep current `seq`); `param2`: reset (`0.0` or `1.0`, `MAV_BOOL`). Empty store or out-of-range `seq` (`seq >= count`, including `seq == count`, or `seq < -1`) -> **`MAV_RESULT_FAILED (4)`** (`common.xml` L1696). Non-finite, non-integer `param1`, or `param2` not in `{0.0, 1.0}` -> `MAV_RESULT_DENIED (2)`. | Enforced (`5 s` bound + startup watermark) | Selects the requested stored waypoint (unchanged when `param1 == -1.0`) and always bursts `#42 MISSION_CURRENT` (`common.xml` L1684). If the selected index exceeds the active run's `last_seq`, that waypoint becomes the new final waypoint (`last_seq = selected`); otherwise `last_seq` is retained. When `param2 == 1.0` and runner is `Completed`, transitions **`Completed -> Paused` (`MISSION_STATE_PAUSED`)** (`(XML)` L1694 + `(Profile)` safety rule). Selection alone never starts or resumes motion; reaching the final waypoint emits `#46`, reports `Completed`, and stages `HoldPosition`. |

**Domain, `LinkTier`, and `EdgeIngress` preconditions `(Owner)`:**
- **Supported 2D domains in `LinkTier::SitlLocal`:** `VehicleDomain::Rover` and `VehicleDomain::SurfaceBoat`.
- **Denied domains/tiers (`MAV_RESULT_DENIED`):** `Quadcopter`, `Biped`, `Quadruped`, `EdgeIngress::UntrustedNetworkTelemetryOnly`, and non-`SitlLocal` tiers (`DirectBench`, `MeshHighRate`, `MeshSupervisory`) (checked before parameter/store evaluation).
- **Run preconditions for `MISSION_START` and `Continue` `(Profile)`:** Non-empty mission store, `McuTelemetry.armed == true`, active authority not `DirectCrsfOverride` or `McuFailsafe`, healthy companion-to-MCU trunk (`<= 200 ms`), and fresh finite 2D pose; otherwise `MAV_RESULT_DENIED` with no state change.
- **Completion `(Owner)`:** Reaching the final waypoint (`last_seq`) emits `#46 MISSION_ITEM_REACHED`, transitions runner to `Completed` (`MISSION_STATE_COMPLETE (5)`), bursts `#42 MISSION_CURRENT`, and stages `CompanionMode::HoldPosition (3)`.

---

## 5. Lost GCS Link & Authority Takeover (Physical Vehicle Outcomes)

| Trigger | Physical Vehicle & Mission Runner Outcome `(Owner, Profile)` |
| :--- | :--- |
| **GCS `HEARTBEAT` silence during `Running` (trunk and pose healthy)** | Mission **continues** to completion (`Completed`), then stages `CompanionMode::HoldPosition` (Rover brakes/holds; SurfaceBoat holds station). `P1` safety-pilot RC override (`<= 150 ms`) and `P4` `200 ms` MCU trunk failsafe remain active at `1 kHz`. |
| **`DirectCrsfOverride` (`P1` RC override switch ON)** | Immediately pauses `Running -> Paused` (preserving `current_seq`) and stages `CompanionMode::HoldPosition` on the companion so releasing RC override **holds position with no automatic resume** until an explicit operator `DO_PAUSE_CONTINUE(1)` or `MISSION_START`. |
| **`CompanionTeleop` (`#84` velocity or `DO_SET_MODE(TeleopVelocity)`)** | Immediately pauses `Running -> Paused` (preserving `current_seq`, bursting `#42 MISSION_CURRENT(PAUSED)`). **Live pilot control vs. hold on release `(Profile)`:** while paused after takeover, live `P2` (`CompanionMode::TeleopVelocity`) controls the vehicle. On explicit `Hold` (`NAV_LOITER_UNLIM` / `DO_SET_MODE(HoldPosition)`) or teleop expiry (`> 300 ms`, `TELEOP_DEADMAN_US`), stage `P3` `CompanionMode::HoldPosition` (`HEARTBEAT` nibble `3`), preserve `current_seq`, and remain `Paused` until explicit restart (`MISSION_START`) or resume (`DO_PAUSE_CONTINUE(1)`). Standalone teleop retains its existing clamp. |
| **`HoldPosition` (`NAV_LOITER_UNLIM`, `DO_SET_MODE(HoldPosition)`, or explicit `DO_SET_MODE(AutonomousVelocity)`)** | Immediately pauses `Running -> Paused` (preserving `current_seq`) and stages `CompanionMode::HoldPosition` (or zeroed `AutonomousVelocity` on explicit `DO_SET_MODE(AutonomousVelocity)` so the follower never fights an explicit manual mode command) without automatic resume. |
| **`McuFailsafe` (`P4`, e.g., `> 200 ms` companion trunk loss)** | Immediately pauses `Running -> Paused` (preserving `current_seq`) and stages `CompanionMode::HoldPosition` so trunk recovery does not auto-resume mission travel (MCU `P4` failsafe law applies while trunk is down). |
| **Vehicle Disarm (`McuTelemetry.armed == false`)** | Transitions the mission runner to **`Idle`** (`MISSION_STATE_NOT_STARTED` if waypoints are stored, `MISSION_STATE_NO_MISSION` with `total = 65535` if empty), preserving stored waypoints and requiring a fresh `MISSION_START` after re-arming (a prior paused run is not resumable via `Continue`). |

**Teleop takeover traces through release `(Profile)`:**
1. **`#84` velocity takeover:** Mission `Running` at `seq = k` (`AutonomousVelocity`, `P3`) -> GCS sends `#84` velocity -> runner immediately transitions `Running -> Paused` (`seq = k`, bursts `#42 PAUSED`) and live `P2` `TeleopVelocity` controls the vehicle while `#84` continues (`<= 300 ms`). On explicit `Hold` or teleop expiry (`> 300 ms`), the companion stages `P3` `CompanionMode::HoldPosition`, preserves `seq = k`, and remains `Paused` without auto-resume until explicit restart or resume.
2. **`DO_SET_MODE(TeleopVelocity)` takeover:** Mission `Running` at `seq = k` (`AutonomousVelocity`, `P3`) -> GCS sends `DO_SET_MODE(TeleopVelocity)` -> runner immediately transitions `Running -> Paused` (`seq = k`, bursts `#42 PAUSED`) and stages zeroed `P2` `TeleopVelocity` anchored at receipt; subsequent `#84` setpoints drive live `P2` control. On explicit `Hold` or teleop expiry (`> 300 ms`, with or without intermediate `#84` frames), the companion stages `P3` `CompanionMode::HoldPosition`, preserves `seq = k`, and remains `Paused` without auto-resume until explicit restart or resume.

---

## 6. Limits & 2D Guidance Defaults `(Owner, Profile)`

| Parameter | Value | Rule Source |
| :--- | :--- | :--- |
| Stored waypoint count | `1..=128` (`0` upload -> `MAV_MISSION_INVALID`, `> 128` -> `MAV_MISSION_NO_SPACE`, empty download `#44.count = 0`, empty `#42.total = 65535`) | `(XML, Owner)` |
| Per-item upload timeout | `1_500 ms` (`MAV_MISSION_OPERATION_CANCELLED`) | `(Owner)` |
| `Rover` default cruise speed / acceptance radius | `2.0 m/s` / `2.0 m` | `(Owner)` |
| `SurfaceBoat` default cruise speed / acceptance radius | `1.5 m/s` / `3.0 m` | `(Owner)` |
| Per-waypoint acceptance radius override (`param2 > 0`) | `[0.5, 50.0] m` (outside range -> `MAV_MISSION_INVALID_PARAM2`) | `(Owner)` |
| `MISSION_CURRENT` periodic rate | `1 Hz` (`1_000_000 us`) + immediate transition burst | `(Owner)` |
