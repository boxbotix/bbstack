# `0xB1` Vehicle Setup, Read-Only Parameters & Preflight Readiness Wire Contract (`bbnav` <-> `bbops`)

**Status:** Binding Slice-1 `0xB1` vehicle setup contract (`boxbotix/bbstack#227`; owner-approved 2027-01-01 in [`#227` `issuecomment-8289930120`](https://github.com/boxbotix/bbstack/issues/227#issuecomment-8289930120); proposal approved on `PR #232` at `sha256:4dc657d34f32` via [`issuecomment-8290174285`](https://github.com/boxbotix/bbstack/pull/232#issuecomment-8290174285)).
**Paired Issues:** `boxbotix/bbstack#227` (Slice 1: normative setup wire contract & sans-I/O `#20`–`#23` / `#148` codecs), `#228` (`#148 AUTOPILOT_VERSION` via `MAV_CMD_REQUEST_MESSAGE = 512`), `#229` (Wire v8 read-only `ParamSnapshot` & `arm_blockers`), `#230` (read-only `PARAM_*` service), `#231` (`SYS_STATUS` `PREARM_CHECK`, `401`, & `STATUSTEXT` preflight readiness), and `boxbotix/bbops#202` (GCS setup, parameter, version, and preflight UX).
**Upstream Provenance:** Clean-room wire definitions derived strictly from MIT-licensed `mavlink/mavlink` `message_definitions/v1.0/{minimal,standard,common}.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` (see `THIRD_PARTY_NOTICES`). Zero `ardupilotmega` or GPLv3 sources.
**Crate Boundary:** MAVLink setup codecs and services live strictly in `crates/bbnav`. Zero MAVLink imports or protocol types enter `bbcore`, `bbwire`, `bbcrsf`, or `firmware/bbpilot`.

**Rule provenance & binding scope in Slice 1 (`#227`):**
- **Bound in Slice 1 (`(XML)`, `(Owner)`, `(Audited)`):**
  - `§ 1`: Pinned `common.xml` / `standard.xml` (`b864fb4d6da1ca9edf41ca23669e9a1b5543329c`) wire layouts, `CRC_EXTRA`, and enum/command/capability constants for `#20`–`#23` and `#148` (verified by golden bitwise X.25 CRC tests in `crates/bbnav/src/mavlink.rs`).
  - `§ 2`: Verbatim owner six-item `bbops` roadmap & mechanism table and permanent nine-parameter read-only safety fence (`#227` `issuecomment-8289930120`), plus the `#64` RAS-A row adoption record (`N6` `#148` via `512` only, `C10` read-only, pre-arm readiness; `N7` capability overlap documented without claiming adoption).
  - `§ 3`: Fixed `param_id` (`<= 16 B`) to `bbcore::param::ParamBlock` / `bbcore::mixer::DomainGains` field, `MAV_PARAM_TYPE`, and `C-cast` `f32` projection (35 parameters audited against `crates/bbcore/src/param.rs` and `crates/bbcore/src/mixer.rs`).
  - `§ 4`: `#148 AUTOPILOT_VERSION` field and implemented-only `MAV_PROTOCOL_CAPABILITY` mapping.
  - `§ 5`: `#1 SYS_STATUS` `MAV_SYS_STATUS_PREARM_CHECK` / `MAV_CMD_RUN_PREARM_CHECKS (401)` / `<= 50 B` `#253 STATUSTEXT` blocker table (audited against `crates/bbcore/src/mux.rs`, `crates/bbcore/src/param.rs`, and `crates/bbcore/src/imu.rs`).
- **Provisional (`(Provisional)`):** Only additional runtime details left open by the owner decisions in `#227` `issuecomment-8289930120` (for example per-peer rate pacing or retry cadence details) remain provisional while `#228`–`#231` implement and test the runtime services.
- **Slice-1 runtime deferral:** In `#227`, `bbnav::mavlink` exports the pure sans-I/O codecs and constants for `#20`–`#23` and `#148`, adds the five decoded variants to `MavlinkEdgeAdapter::evaluate_trusted`'s existing ignored-message arm (`// shortcut:` deferred to `#228` / `#230` / `#231`), and leaves runtime command dispatch (`512` / `401` -> `MAV_RESULT_UNSUPPORTED` on admitted trusted ingress, `MAV_RESULT_DENIED` on `UntrustedNetworkTelemetryOnly`) and ingress/deadman checks unchanged.

---

## 1. Message Set, Wire Layouts, `CRC_EXTRA` & Constants `(XML)`

The `0xB1` MAVLink v2 (`0xFD`) closed allowlist expands from 17 messages (9 core + 8 integer mission) to **22 messages** by adding the five setup messages below.

> **Provenance note for `bbops` Rule 2 `(Owner)`:** At our pinned MIT `mavlink/mavlink` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`, `#148 AUTOPILOT_VERSION` (like `#33 GLOBAL_POSITION_INT` already in use) is defined in `standard.xml`, which `common.xml` line 3 `<include>`s.

### 1.1 Added Setup Messages `(XML, Owner)`

| ID | Message | XML Source | `CRC_EXTRA` | Base Len | Full v2 Len | Direction | Role |
| ---: | :--- | :--- | ---: | ---: | ---: | :--- | :--- |
| `20` | `PARAM_REQUEST_READ` | `common.xml` | `214` | `20 B` | `20 B` | GCS -> Vehicle | Read one parameter by `param_id` (`param_index == -1`) or `param_index` |
| `21` | `PARAM_REQUEST_LIST` | `common.xml` | `159` | `2 B` | `2 B` | GCS -> Vehicle | Request full list of all `35` MCU `ParamBlock` parameters |
| `22` | `PARAM_VALUE` | `common.xml` | `220` | `25 B` | `25 B` | Vehicle -> GCS | Single parameter value (`C-cast` `f32`) with `param_count` and `param_index` |
| `23` | `PARAM_SET` | `common.xml` | `168` | `23 B` | `23 B` | GCS -> Vehicle | Read-only in M2.6: mutates nothing, echoes unchanged `#22` + `#253` warning |
| `148` | `AUTOPILOT_VERSION` | `standard.xml` | `178` | `60 B` | `78 B` | Vehicle -> GCS | Firmware/companion versions and implemented-only protocol capabilities |

**Excluded setup / legacy message IDs (rejected at wire decoder with `UnsupportedMessageId`) `(Owner, XML)`:**
- `#110 FILE_TRANSFER_PROTOCOL` (firmware updates remain out-of-band OS/SSH), `#256 SETUP_SIGNING` (local-only key provisioning), `#300 PROTOCOL_VERSION` (upstream-deprecated in `common.xml`), `#117`–`#122 LOG_*` (`.mcap` retrieval is out-of-band OS SFTP/HTTPS), `PARAM_EXT_*`, `#37`–`#41`, and `#70 RC_CHANNELS_OVERRIDE` stay outside the allowlist and fail wire decoding with `MavlinkError::UnsupportedMessageId`.

**Deprecated / unsupported `MAV_CMD` inside `#76 COMMAND_LONG` `(Owner, XML)`:**
- `MAV_CMD_REQUEST_PROTOCOL_VERSION (519)` (upstream-deprecated in `common.xml`) is a `MAV_CMD` carried inside a decodable `#76 COMMAND_LONG`, not a message ID. It follows the existing `#76` command-dispatch rules: addressed finite `519` answers `#77 COMMAND_ACK(MAV_RESULT_UNSUPPORTED = 3)` on admitted trusted ingress (`LoopbackTrusted` and verified `NetworkSigned`), answers `#77 COMMAND_ACK(MAV_RESULT_DENIED = 2)` on `UntrustedNetworkTelemetryOnly` or non-finite parameters, and stays silent (`InboundOutcome::none()`) when off-target or on failed `NetworkSigned` admission.

### 1.2 Exact Little-Endian Wire Field Layouts `(XML)`

MAVLink v2 sorts base fields descending by scalar width (preserving XML order on ties) and appends `<extensions/>` fields in XML order. Encoders strip trailing `0x00` payload bytes down to a minimum of `1 B`; decoders zero-extend shorter valid payloads (`1..=Full v2 Len`).

- **`#20 PARAM_REQUEST_READ`** (`CRC_EXTRA = 214`, base `20 B`, full `20 B`):
  - `0..2` `i16 param_index` *(base; `-1` selects lookup by `param_id`)*
  - `2..3` `u8 target_system` *(base)*
  - `3..4` `u8 target_component` *(base)*
  - `4..20` `[u8; 16] param_id` (`char[16]`, NUL-padded when `< 16 B`, not NUL-terminated at `16 B`) *(base)*
- **`#21 PARAM_REQUEST_LIST`** (`CRC_EXTRA = 159`, base `2 B`, full `2 B`):
  - `0..1` `u8 target_system` *(base)*
  - `1..2` `u8 target_component` *(base)*
- **`#22 PARAM_VALUE`** (`CRC_EXTRA = 220`, base `25 B`, full `25 B`):
  - `0..4` `f32 param_value` *(base; `C-cast` encoding per `§ 3`)*
  - `4..6` `u16 param_count` *(base)*
  - `6..8` `u16 param_index` *(base)*
  - `8..24` `[u8; 16] param_id` (`char[16]`) *(base)*
  - `24..25` `u8 param_type` (`MAV_PARAM_TYPE`) *(base)*
- **`#23 PARAM_SET`** (`CRC_EXTRA = 168`, base `23 B`, full `23 B`):
  - `0..4` `f32 param_value` *(base)*
  - `4..5` `u8 target_system` *(base)*
  - `5..6` `u8 target_component` *(base)*
  - `6..22` `[u8; 16] param_id` (`char[16]`) *(base)*
  - `22..23` `u8 param_type` (`MAV_PARAM_TYPE`) *(base)*
- **`#148 AUTOPILOT_VERSION`** (`CRC_EXTRA = 178`, base `60 B`, full `78 B`):
  - `0..8` `u64 capabilities` (`MAV_PROTOCOL_CAPABILITY`) *(base)*
  - `8..16` `u64 uid` *(base)*
  - `16..20` `u32 flight_sw_version` *(base)*
  - `20..24` `u32 middleware_sw_version` *(base)*
  - `24..28` `u32 os_sw_version` *(base)*
  - `28..32` `u32 board_version` *(base)*
  - `32..34` `u16 vendor_id` *(base)*
  - `34..36` `u16 product_id` *(base)*
  - `36..44` `[u8; 8] flight_custom_version` *(base)*
  - `44..52` `[u8; 8] middleware_custom_version` *(base)*
  - `52..60` `[u8; 8] os_custom_version` *(base)*
  - `60..78` `[u8; 18] uid2` *(ext; trims to `<= 60 B` when all zero, encodes up to `78 B` when non-zero)*

### 1.3 Enum, Command & Capability Constants `(XML)`

- **`MAV_CMD` (setup subset):** `401 = MAV_CMD_RUN_PREARM_CHECKS`, `512 = MAV_CMD_REQUEST_MESSAGE` (and `241 = MAV_CMD_PREFLIGHT_CALIBRATION` settled for post-1b calibration; `519 = MAV_CMD_REQUEST_PROTOCOL_VERSION` deprecated and excluded).
- **`MAV_RESULT` (`#77.result` addition):** `1 = MAV_RESULT_TEMPORARILY_REJECTED` (alongside existing `0 = ACCEPTED`, `2 = DENIED`, `3 = UNSUPPORTED`, `4 = FAILED`).
- **`MAV_SYS_STATUS_SENSOR` (`#1 SYS_STATUS` preflight subset):** `0x0000_0001 = MAV_SYS_STATUS_SENSOR_3D_GYRO`, `0x0000_0002 = MAV_SYS_STATUS_SENSOR_3D_ACCEL`, `0x0001_0000 = MAV_SYS_STATUS_SENSOR_RC_RECEIVER`, `0x1000_0000 = MAV_SYS_STATUS_PREARM_CHECK`.
- **`MAV_PARAM_TYPE` (`#22` / `#23`):** `1 = UINT8`, `2 = INT8`, `3 = UINT16`, `4 = INT16`, `5 = UINT32`, `6 = INT32`, `7 = UINT64`, `8 = INT64`, `9 = REAL32`, `10 = REAL64`.
- **`MAV_PROTOCOL_CAPABILITY` (`#148.capabilities`, `u64` bitmask from `standard.xml`):**
  - `1 << 0 (1)` `MISSION_FLOAT` *(never set)*
  - `1 << 2 (4)` `MISSION_INT`
  - `1 << 3 (8)` `COMMAND_INT` *(never set)*
  - `1 << 4 (16)` `PARAM_ENCODE_BYTEWISE` *(never set)*
  - `1 << 5 (32)` `FTP` *(never set)*
  - `1 << 6 (64)` `SET_ATTITUDE_TARGET` *(never set)*
  - `1 << 7 (128)` `SET_POSITION_TARGET_LOCAL_NED`
  - `1 << 8 (256)` `SET_POSITION_TARGET_GLOBAL_INT` *(never set)*
  - `1 << 9 (512)` `TERRAIN` *(never set)*
  - `1 << 11 (2048)` `FLIGHT_TERMINATION` *(never set)*
  - `1 << 12 (4096)` `COMPASS_CALIBRATION` *(never set)*
  - `1 << 13 (8192)` `MAVLINK2`
  - `1 << 14 (16384)` `MISSION_FENCE` *(never set in M2.6)*
  - `1 << 15 (32768)` `MISSION_RALLY` *(never set in M2.6)*
  - `1 << 17 (131072)` `PARAM_ENCODE_C_CAST`

---

## 2. Owner Six-Item Roadmap, Permanent Read-Only Fence & `#64` Record `(Owner)`

### 2.1 Verbatim Six-Item `bbops` Roadmap & Mechanism Table (`#227` `issuecomment-8289930120`)

Quoted verbatim from the owner-approved 2027-01-01 decision in [`#227` `issuecomment-8289930120`](https://github.com/boxbotix/bbstack/issues/227#issuecomment-8289930120) (`Order: #227 -> #228 -> #229 -> #230 -> #231`):

| # | `bbops` Requested Service | Planned? | Milestone | Mechanism (`minimal.xml` / `standard.xml` / `common.xml` or Out-of-Band) | Rationale & Safety Seam |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **1a** | **Parameters: list & read** | **Yes** | **`M2.6`** (`#227`, `#229`, `#230`) | `common.xml` `#20 PARAM_REQUEST_READ`, `#21 PARAM_REQUEST_LIST`, `#22 PARAM_VALUE` using **`C-cast` `f32` encoding** (`PARAM_ENCODE_C_CAST` advertised in `#148`; key on `param_id`, not index), projected by `bbnav` from a **Wire v8** MCU `ParamBlock` snapshot (`McuFrame::ParamSnapshot`, `<= 244 B` raw). Silently dropped on `UntrustedNetworkTelemetryOnly` (`~35x` UDP amplification guard). | Gives `bbops` real MCU-reported `BBPM` v2 parameters in SITL and bench with zero duplicate companion store. In `M2.6`, `#23 PARAM_SET` mutates nothing, echoes `#22 PARAM_VALUE` with the unchanged MCU value, and emits a `<= 50 B` `#253 STATUSTEXT` read-only refusal. |
| **1b** | **Parameters: write** | **Yes, bounded** | **Physical bench (design track, post-`#168`)** | `common.xml` `#23 PARAM_SET` (disarmed-only, retry-safe absolute value confirmed by `#22 PARAM_VALUE` echo) -> bounded companion-to-MCU write RPC + per-parameter range bounds + STM32 Bank 2 Flash `save_params_if_changed`. | `save_params_if_changed` has zero runtime callers on STM32 today and needs real Bank 2 Flash bench verification plus per-parameter safety bounds (`DomainGains::is_valid` currently checks positive/finite only). See **Permanent Read-Only Safety Fence** below. |
| **2** | **Preflight readiness (ready or why not)** | **Yes** | **`M2.6`** (`#227`, `#229`, `#231`) | `common.xml` `#1 SYS_STATUS` `MAV_SYS_STATUS_PREARM_CHECK` (`0x1000_0000`) + `MAV_CMD_RUN_PREARM_CHECKS (401)` (`#76` -> `#77`) + `<= 50 B` `#253 STATUSTEXT` reasons, driven by **Wire v8** `McuTelemetry.arm_blockers` (computed from the real `CommandMux` / `StationaryDetector` / `BootParamState` gates) + companion trunk/link health. | Only the STM32 knows stationary quietness, `BootParamState`, neutral setpoint, and `RcPolicy`. On RC-required vehicles with healthy RC link, a disarmed physical RC arm switch is treated as normal preflight state (`PREARM_CHECK = 1` when all other vehicle/trunk gates pass), while `401` re-emits active blockers on demand for late-connecting GCS peers (`TEMPORARILY_REJECTED` when armed). |
| **3** | **Calibration (start, progress, result)** | **Mechanism settled; build deferred** | **Gyro: post-1b bench; Accel/Mag: `M6a` (`#45`)** | `common.xml` `MAV_CMD_PREFLIGHT_CALIBRATION (241)` (`#76`, disarmed + stationary only): single-shot non-retrying send (fits `bbops` ADR-111; duplicate while running -> `MAV_RESULT_TEMPORARILY_REJECTED`), answered with `#77 COMMAND_ACK(MAV_RESULT_IN_PROGRESS, progress)` + `#253 STATUSTEXT` prompts and one final `ACCEPTED` / `FAILED` ACK on hard timeout (no `COMMAND_CANCEL #80`; durable completion recoverable via `PARAM_*` read). | `bbsim` has zero sensor noise, Bank 2 runtime Flash write is not wired yet, and accel/mag calibration has no consumer until the `M6a` 24-state SymForce GNSS/Mag EKF (`#45`). |
| **4a** | **Firmware: version report** | **Yes** | **`M2.6`** (`#227`, `#228`, pulled forward from `#108`) | `standard.xml` (included by `common.xml`) `#148 AUTOPILOT_VERSION` requested via `MAV_CMD_REQUEST_MESSAGE (512)` on trusted ingress (`flight_custom_version[8]` = MCU `HelloFrame.build_id`, zero before first `Hello`; companion version metadata; capability bits set strictly for implemented features only — never `FLIGHT_TERMINATION`, `FTP`, `MISSION_FLOAT`, `MISSION_FENCE`, `MISSION_RALLY`, or `COMMAND_INT`; deprecated `#300`/`519` excluded). | `HelloFrame.build_id` already reaches `bbnav::trunk` today, so `#228` requires zero `bbwire` changes. |
| **4b** | **Firmware: update path** | **Not over MAVLink** | **Out-of-band (OS/SSH)** | Out-of-band OS/SSH package & image deployment on the CM5 Linux companion (and local SWD / future CM5-to-STM32 bootloader flashing), never MAVLink `#110 FILE_TRANSFER_PROTOCOL`. | `#110` is an opaque 251-byte tunnel whose sub-protocol is outside `PROVENANCE.md`, and `bbops#202` `VISION.md` marks firmware management BoxBotix-only rather than mixed-fleet MAVLink. |
| **5a** | **Air missions with altitude** | **Yes** | **`M6`** (after `#45`, `#46`, `#84`, `#86`, `#87`) | Existing `0xB1` integer mission codecs (`#42`–`#47`, `#51`, `#73`) + `MAV_CMD_NAV_TAKEOFF (22)`, `MAV_CMD_NAV_LAND (21)`, and 3D `z` altitude tracking. (`bbops` can already round-trip `z` verbatim in `M2.5` plans.) | Requires `M6` 3D altitude estimation (`#45`), `BodyRateSetpoint` (`#46`), and multirotor pre-launch/touchdown safety latches (`#84`, `#86`, `#87`). |
| **5b** | **Geofence & rally points** | **Yes** | **`M6a`** (after `#45`) | Existing integer mission wire codecs with `mission_type = MAV_MISSION_TYPE_FENCE (1)` / `MAV_MISSION_TYPE_RALLY (2)`, `#162 FENCE_STATUS`, and `MAV_CMD_NAV_RETURN_TO_LAUNCH (20)`. (`MAV_MISSION_UNSUPPORTED` remains the honest reply until `M6a`.) | Real missions are `SitlLocal`-only until `M6a` GNSS pose lands, rally requires `RTL`, and a companion-only fence is not an MCU safety barrier. |
| **6** | **Log retrieval** | **Yes, out-of-band** | **Gate-1 bench (`#168` docs)** | Read-only `.mcap` recordings directory on the CM5 Linux companion served over **OS SFTP or HTTPS** (files self-identify via embedded `.mcap` `clock` and `vehicle` metadata), outside MAVLink Rule 2 (not `common.xml` `#117`–`#122 LOG_*` and not an HTTP server inside `bbnav`). | `LOG_DATA` (`90 B`/frame) shares the UDP telemetry socket, violates `bbnav::mavlink`'s sans-I/O boundary, and buys zero mixed-fleet reuse because third-party stacks emit vendor binary logs rather than `.mcap`. |

### 2.2 Permanent Read-Only Parameter Safety Fence `(Owner)`

The following **nine** `BBPM` v2 parameters are **permanently read-only over MAVLink** (even after bounded disarmed parameter write `1b` lands on physical bench):

1. `RcPolicy` (`SYS_RC_POLICY`) — provisioning-only; zero write path over the companion trunk.
2. `vehicle_domain` (`SYS_VEH_DOMAIN`) — selects physical actuator profile.
3. `TrunkBaudProfile` (`SYS_TRUNK_BAUD`) — mismatched baud severs the companion-MCU trunk on reboot.
4. `RcReceiverMode` (`SYS_RC_RX_MODE`) — mismatched receiver mode drops the `2.4 GHz` safety pilot link.
5. `imu_rotation` (`SYS_IMU_ROT`) — board orientation frame.
6. `actuator_pwm_hz` (`SYS_ACT_PWM_HZ`) — actuator timer configuration.
7. `quad_descent_throttle_norm` (`QUAD_DESC_THR`) — governs the MCU `P4` level-descent failsafe law.
8. `quad_descent_max_throttle_norm` (`QUAD_DESC_MAX`) — governs the MCU `P4` level-descent failsafe law.
9. `quad_hover_throttle_norm` (`QUAD_HOVER_THR`) — governs the MCU `P4` level-descent failsafe law.

### 2.3 `#64` RAS-A IOP v1.2 Row Adoption Record `(Owner)`

Recording the bounded `0xB1` adoption scope against [`docs/architecture/ras-a-iop-v1.2-assessment.md`](./ras-a-iop-v1.2-assessment.md) (clean-room `minimal.xml` / `standard.xml` / `common.xml` only; zero `ras_a.xml` definitions; zero claim of RAS-A conformance):

- **`N6` (`#148 AUTOPILOT_VERSION` via `512` only):** Adopted via `standard.xml` `#148` requested by `MAV_CMD_REQUEST_MESSAGE (512)` (`#227`, `#228`). Upstream-deprecated `#300 PROTOCOL_VERSION` and `MAV_CMD_REQUEST_PROTOCOL_VERSION (519)` remain excluded.
- **`C10` (read-only parameter protocol):** Adopted read-only in M2.6 (`#227`, `#229`, `#230`) as a bounded `C-cast` projection of the MCU `BBPM` v2 `ParamBlock` subject to the permanent nine-parameter safety fence in `§ 2.2`; `#23 PARAM_SET` mutates nothing in M2.6 and never writes failsafe selection over MAVLink.
- **Pre-arm readiness (`#1 SYS_STATUS` `PREARM_CHECK`, `401`, `<= 50 B` `#253 STATUSTEXT`):** Adopted (`#227`, `#229`, `#231`) without changing `C5` (`MAV_CMD_COMPONENT_ARM_DISARM = 400` stays `MAV_RESULT_DENIED`).
- **`N7` capability overlap (documented, NOT adopted):** `#148.capabilities` shares standard `MAV_PROTOCOL_CAPABILITY` bit definitions with `N7`, but **`N7` is not adopted**. Only genuinely implemented bits are advertised (`§ 4.2`), and `FLIGHT_TERMINATION` (conflicts with `C6` / `P1` RC supremacy), `MISSION_FLOAT`, `COMMAND_INT`, `PARAM_ENCODE_BYTEWISE`, `FTP`, `MISSION_FENCE`, and `MISSION_RALLY` stay cleared.

---

## 3. Fixed `param_id` (`<= 16 B`) `BBPM` v2 `ParamBlock` `C-Cast` Projection `(Owner, Audited)`

Every non-padding field of `bbcore::param::ParamBlock` (`crates/bbcore/src/param.rs:189-245`, `129` used bytes) and `bbcore::mixer::DomainGains` (`crates/bbcore/src/mixer.rs:114-135`, `20 × f32`) projects 1-to-1 onto the **35** fixed ASCII `param_id` entries below (`param_count = 35`, canonical `param_index = 0..=34`).

**Wire encoding (`C-cast` `f32`, `MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST`):**
- Every `REAL32` parameter carries its `f32` value directly in `PARAM_VALUE.param_value`.
- Every `UINT8` (`0..=4`) and `UINT16` (`>= 50`, `<= 65535`) parameter converts losslessly via `raw as f32` (every integer `<= 2^24` is exact in IEEE-754 `f32`) while `PARAM_VALUE.param_type` advertises the true integer `MAV_PARAM_TYPE_*` so `bbops` renders discrete enums and integer rates accurately.
- `bbops` MUST key on `param_id` (not `param_index`). Names of length `< 16` are NUL-padded on the wire; 16-byte names (`QUAD_RATE_YAW_KP`, `BOAT_LAT_TRIM_KP`) occupy all 16 bytes with no NUL terminator per `common.xml`.

| Idx | `param_id` (`<= 16 B`) | Len | `ParamBlock` / `DomainGains` Source Field | `BBPM` v2 Offset | `MAV_PARAM_TYPE` | Units / Enum Values | Write Policy |
| ---: | :--- | ---: | :--- | :--- | :--- | :--- | :--- |
| `0` | `CAL_GYRO0_XOFF` | `14` | `gyro_bias_rad_s[0]` | `0..4` | `REAL32 (9)` | `rad/s` | Read-only in M2.6 (`1b` candidate) |
| `1` | `CAL_GYRO0_YOFF` | `14` | `gyro_bias_rad_s[1]` | `4..8` | `REAL32 (9)` | `rad/s` | Read-only in M2.6 (`1b` candidate) |
| `2` | `CAL_GYRO0_ZOFF` | `14` | `gyro_bias_rad_s[2]` | `8..12` | `REAL32 (9)` | `rad/s` | Read-only in M2.6 (`1b` candidate) |
| `3` | `CAL_ACC0_XOFF` | `13` | `accel_bias_m_s2[0]` | `12..16` | `REAL32 (9)` | `m/s^2` | Read-only in M2.6 (`1b` candidate) |
| `4` | `CAL_ACC0_YOFF` | `13` | `accel_bias_m_s2[1]` | `16..20` | `REAL32 (9)` | `m/s^2` | Read-only in M2.6 (`1b` candidate) |
| `5` | `CAL_ACC0_ZOFF` | `13` | `accel_bias_m_s2[2]` | `20..24` | `REAL32 (9)` | `m/s^2` | Read-only in M2.6 (`1b` candidate) |
| `6` | `CAL_ACC0_XSCALE` | `15` | `accel_scale[0]` | `24..28` | `REAL32 (9)` | dimensionless (`> 0`) | Read-only in M2.6 (`1b` candidate) |
| `7` | `CAL_ACC0_YSCALE` | `15` | `accel_scale[1]` | `28..32` | `REAL32 (9)` | dimensionless (`> 0`) | Read-only in M2.6 (`1b` candidate) |
| `8` | `CAL_ACC0_ZSCALE` | `15` | `accel_scale[2]` | `32..36` | `REAL32 (9)` | dimensionless (`> 0`) | Read-only in M2.6 (`1b` candidate) |
| `9` | `SYS_IMU_ROT` | `11` | `imu_rotation` (`BoardRotation`) | `36` | `UINT8 (1)` | `0=Identity, 1=Roll180Yaw270` | **Permanent Read-Only (Fence)** |
| `10` | `SYS_VEH_DOMAIN` | `14` | `vehicle_domain` | `37` | `UINT8 (1)` | `0=Quad, 1=Rover, 2=Boat, 3=Biped, 4=Quadruped` | **Permanent Read-Only (Fence)** |
| `11` | `SYS_ACT_PWM_HZ` | `14` | `actuator_pwm_hz` | `38..40` | `UINT16 (3)` | `Hz` (`>= 50`, default `400`) | **Permanent Read-Only (Fence)** |
| `12` | `SYS_RC_RX_MODE` | `14` | `rc_receiver_mode` (`RcReceiverMode`) | `40` | `UINT8 (1)` | `0=Auto, 1=GhstHD, 2=CrsfFD, 3=GhstHDSwap` | **Permanent Read-Only (Fence)** |
| `13` | `SYS_RC_POLICY` | `13` | `rc_policy` (`RcPolicy`) | `41` | `UINT8 (1)` | `0=Required, 1=Optional` | **Permanent Read-Only (Fence)** |
| `14` | `SYS_TRUNK_BAUD` | `14` | `trunk_baud` (`TrunkBaudProfile`) | `128` | `UINT8 (1)` | `0=Standard921k6, 1=HighSpeed3M` | **Permanent Read-Only (Fence)** |
| `15` | `QUAD_HOVER_THR` | `14` | `gains.quad_hover_throttle_norm` | `48..52` | `REAL32 (9)` | norm `(0, 1)` | **Permanent Read-Only (Fence)** |
| `16` | `QUAD_DESC_THR` | `13` | `gains.quad_descent_throttle_norm` | `52..56` | `REAL32 (9)` | norm `(0, max_desc]` | **Permanent Read-Only (Fence)** |
| `17` | `QUAD_DESC_MAX` | `13` | `gains.quad_descent_max_throttle_norm` | `56..60` | `REAL32 (9)` | norm `[desc, hover)` | **Permanent Read-Only (Fence)** |
| `18` | `QUAD_MAX_TILT` | `13` | `gains.quad_max_tilt_rad` | `60..64` | `REAL32 (9)` | `rad` | Read-only in M2.6 (`1b` candidate) |
| `19` | `QUAD_MAX_YAWR` | `13` | `gains.quad_max_yaw_rate_rad_s` | `64..68` | `REAL32 (9)` | `rad/s` | Read-only in M2.6 (`1b` candidate) |
| `20` | `QUAD_VEL_XY_KP` | `14` | `gains.quad_vel_xy_kp` | `68..72` | `REAL32 (9)` | `rad/(m/s)` | Read-only in M2.6 (`1b` candidate) |
| `21` | `QUAD_VEL_Z_KP` | `13` | `gains.quad_vel_z_kp` | `72..76` | `REAL32 (9)` | `norm/(m/s)` | Read-only in M2.6 (`1b` candidate) |
| `22` | `QUAD_ATT_KP` | `11` | `gains.quad_att_kp` | `76..80` | `REAL32 (9)` | `(rad/s)/rad` | Read-only in M2.6 (`1b` candidate) |
| `23` | `QUAD_RATE_RP_KP` | `15` | `gains.quad_rate_rp_kp` | `80..84` | `REAL32 (9)` | `norm/(rad/s)` | Read-only in M2.6 (`1b` candidate) |
| `24` | `QUAD_RATE_YAW_KP` | `16` | `gains.quad_rate_yaw_kp` | `84..88` | `REAL32 (9)` | `norm/(rad/s)` | Read-only in M2.6 (`1b` candidate) |
| `25` | `ROVER_MAX_SPD` | `13` | `gains.rover_max_speed_m_s` | `88..92` | `REAL32 (9)` | `m/s` | Read-only in M2.6 (`1b` candidate) |
| `26` | `ROVER_MAX_YAWR` | `14` | `gains.rover_max_yaw_rate_rad_s` | `92..96` | `REAL32 (9)` | `rad/s` | Read-only in M2.6 (`1b` candidate) |
| `27` | `ROVER_SPD_KP` | `12` | `gains.rover_speed_kp` | `96..100` | `REAL32 (9)` | `norm/(m/s)` | Read-only in M2.6 (`1b` candidate) |
| `28` | `ROVER_YAWR_KP` | `13` | `gains.rover_yaw_rate_kp` | `100..104` | `REAL32 (9)` | `norm/(rad/s)` | Read-only in M2.6 (`1b` candidate) |
| `29` | `ROVER_COURSE_KP` | `15` | `gains.rover_course_kp` | `104..108` | `REAL32 (9)` | `(rad/s)/rad` | Read-only in M2.6 (`1b` candidate) |
| `30` | `BOAT_MAX_SURGE` | `14` | `gains.boat_max_surge_m_s` | `108..112` | `REAL32 (9)` | `m/s` | Read-only in M2.6 (`1b` candidate) |
| `31` | `BOAT_MAX_YAWR` | `13` | `gains.boat_max_yaw_rate_rad_s` | `112..116` | `REAL32 (9)` | `rad/s` | Read-only in M2.6 (`1b` candidate) |
| `32` | `BOAT_SURGE_KP` | `13` | `gains.boat_surge_kp` | `116..120` | `REAL32 (9)` | `norm/(m/s)` | Read-only in M2.6 (`1b` candidate) |
| `33` | `BOAT_YAWR_KP` | `12` | `gains.boat_yaw_rate_kp` | `120..124` | `REAL32 (9)` | `norm/(rad/s)` | Read-only in M2.6 (`1b` candidate) |
| `34` | `BOAT_LAT_TRIM_KP` | `16` | `gains.boat_lat_trim_kp` | `124..128` | `REAL32 (9)` | `(rad/s)/(m/s)` | Read-only in M2.6 (`1b` candidate) |

**Bound M2.6 ingress & read-only rules (`#227` `issuecomment-8289930120`, bound in `#230`):**
- On `UntrustedNetworkTelemetryOnly`, inbound `#20`, `#21`, and `#23` are silently dropped (`~35x` UDP amplification guard) and never select or redirect `last_peer`.
- Before a current-boot valid `Loaded` Wire v8 `ParamSnapshot` arrives (`#229`), or after reboot/blackout clears it, the adapter withholds `#22 PARAM_VALUE` replies rather than fabricating defaults.
- On trusted ingress (`LoopbackTrusted` and verified `NetworkSigned`), addressed `#21 PARAM_REQUEST_LIST` emits a synchronous burst of all `35` `#22 PARAM_VALUE` frames (`0..=34`) and addressed `#20 PARAM_REQUEST_READ` resolves `param_index == -1` by first-NUL `param_id` slice or `param_index in 0..35` by index (ignoring `param_id`) and stays silent on unknown `param_id` or out-of-range/invalid `param_index`. `#21` and valid `#20` share the same resolver for `NetworkSigned` `5 s` start clock-bound / startup-watermark exemption (while enforcing signature and replay checks; skewed invalid/unknown `#20` fails signed admission silently with replay state unchanged). All `#22`/`#253` replies route strictly to the requesting peer socket without redirecting periodic telemetry `last_peer`; inbound `#22` stays permanently ignored.
- In M2.6, `#23 PARAM_SET` stays subject to the existing `NetworkSigned` `5 s` start clock bound, startup watermark, and target addressing rules. For every admitted, addressed `#23`, the adapter mutates zero parameter, vehicle, or teleop state, echoes `#22 PARAM_VALUE` with the unchanged MCU value first only if `param_id` resolves and a valid current-boot `Loaded` snapshot is available, and always follows the echo (or responds alone) with one `#253 STATUSTEXT` (`MAV_SEVERITY_WARNING`) containing the fixed ASCII text `PARAM: read-only` (`16 B <= 50 B`). All nine permanent safety exclusions in `§ 2.2` remain enforced unconditionally in M2.6 and MUST be preserved when future item `1b` introduces writes.

---

## 4. `#148 AUTOPILOT_VERSION` Field & Implemented-Capability Mapping `(Owner, Audited)`

### 4.1 Field Mapping

| `#148` Field | Type | Bound `0xB1` Source & Semantics |
| :--- | :--- | :--- |
| `capabilities` | `u64` | Bitmask of genuinely implemented capabilities per `§ 4.2` only |
| `flight_sw_version` | `u32` | Packed `(major << 24) \| (minor << 16) \| (patch << 8) \| version_type` (`0` = `FIRMWARE_VERSION_TYPE_DEV`) from workspace version (`Cargo.toml`: `0.1.0`) |
| `middleware_sw_version` | `u32` | Packed `bbnav` companion crate version in the same format (`0.1.0` -> `0x0001_0000`) |
| `os_sw_version` | `u32` | `0` (not reported over MAVLink) |
| `board_version` | `u32` | `0` (not reported over MAVLink in M2.6) |
| `flight_custom_version` | `[u8; 8]` | MCU `HelloFrame.build_id.to_le_bytes()` (`crates/bbwire/src/lib.rs:261`); **`[0u8; 8]` before first current-boot `HelloFrame`** |
| `middleware_custom_version` | `[u8; 8]` | Companion `bbwire::WIRE_BUILD_ID.to_le_bytes()` (`crates/bbwire/src/lib.rs:84`) |
| `os_custom_version` | `[u8; 8]` | `[0u8; 8]` |
| `vendor_id` / `product_id` | `u16` / `u16` | `0` / `0` |
| `uid` | `u64` | `0` |
| `uid2` | `[u8; 18]` | `[0u8; 18]` (v2 extension; zero-trimmed off the wire when all zero) |

### 4.2 Implemented-Only Capability Bit Policy

| Capability Bit | Value | Bound `0xB1` Policy |
| :--- | ---: | :--- |
| `MAV_PROTOCOL_CAPABILITY_MAVLINK2` | `8192` | **Always set** |
| `MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED` | `128` | **Set** when `LinkTier != MeshSupervisory` and rigid domain (`Quadcopter`, `Rover`, `SurfaceBoat`); **cleared** on `MeshSupervisory` or legged domains |
| `MAV_PROTOCOL_CAPABILITY_MISSION_INT` | `4` | **Set** whenever integer `MISSION_ITEM_INT` transfer (`#43`–`#45`, `#47`, `#51`, `#73`) is supported by the adapter (`standard.xml` lines 27–30); always set on `MavlinkEdgeAdapter` today independent of mission-execution domain/tier gates |
| `MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST` | `131072` | **Set** once `#230` read-only `PARAM_*` service is active; **cleared** prior to `#230` |
| `FLIGHT_TERMINATION`, `FTP`, `MISSION_FLOAT`, `MISSION_FENCE`, `MISSION_RALLY`, `COMMAND_INT`, `PARAM_ENCODE_BYTEWISE`, and all other bits | — | **Always cleared (`0`)** in M2.6 |

**Mission execution restriction (separate from `MISSION_INT` bit `4`):** `MAV_PROTOCOL_CAPABILITY_MISSION_INT (4)` advertises integer mission-item wire/store transfer support (`#43`–`#45`, `#47`, `#51`, `#73`), which works on trusted ingress across vehicle domains and tiers (`mavlink.rs` / `mission.rs`). Mission **execution** commands (`MAV_CMD_MISSION_START = 300`, `MAV_CMD_DO_PAUSE_CONTINUE = 193`, `MAV_CMD_DO_SET_MISSION_CURRENT = 224`) remain independently gated to `LinkTier::SitlLocal` on `VehicleDomain::Rover` and `VehicleDomain::SurfaceBoat` per [`docs/architecture/mavlink-0xb1-mission-contract.md`](./mavlink-0xb1-mission-contract.md) § 4 (`MAV_RESULT_DENIED` on `Quadcopter`, `Biped`, `Quadruped`, `DirectBench`, `MeshHighRate`, `MeshSupervisory`, and `UntrustedNetworkTelemetryOnly`).

**Trigger & validation (`#228`, bound):** Requested via `COMMAND_LONG(MAV_CMD_REQUEST_MESSAGE = 512, param1 = 148.0, param2..=param6 = 0.0, param7 in {0.0, 1.0})` on trusted ingress (`LoopbackTrusted` or verified `NetworkSigned`, using one shared validity predicate for dispatch and `5 s` start clock-bound / startup-watermark exemption; `MAV_RESULT_DENIED` on `UntrustedNetworkTelemetryOnly` with no `#148`), replying `#77 COMMAND_ACK(MAV_RESULT_ACCEPTED)` + `#148 AUTOPILOT_VERSION`. Existing `target_system` / `target_component` filtering is preserved, while `param7 = 2.0` (unimplemented broadcast reply selection), non-zero `param2..=param6`, and non-finite or non-24-bit-integer `param1` return `MAV_RESULT_DENIED` after admission (and fail `NetworkSigned` admission silently without updating replay state when skewed or before the startup watermark). Any other valid 24-bit integer message ID in `param1` (including deprecated `#300`) returns `MAV_RESULT_UNSUPPORTED` after admission (silent when skewed on `NetworkSigned`). On `DirectBench`, pre-`Loaded` requests continue to return `MAV_RESULT_DENIED` until current-boot `Loaded` known-domain confirmation arrives so placeholder domain capabilities never leak; `SitlLocal` answers immediately both pre-`Hello` (`[0u8; 8]`) and post-`Hello` (`build_id.to_le_bytes()`). Deprecated `#300 PROTOCOL_VERSION` fails wire decoding (`UnsupportedMessageId`), while deprecated `#76 COMMAND_LONG(MAV_CMD_REQUEST_PROTOCOL_VERSION = 519)` follows the existing unsupported-command path (`MAV_RESULT_UNSUPPORTED` on admitted trusted ingress, `MAV_RESULT_DENIED` on `UntrustedNetworkTelemetryOnly` or non-finite parameters, silent when off-target or on failed `NetworkSigned` admission).

---

## 5. Preflight Readiness: `#1 SYS_STATUS` `PREARM_CHECK`, `401`, and `<= 50 B` `#253 STATUSTEXT` `(Owner, Audited)`

### 5.1 `#1 SYS_STATUS` Sensor & Pre-Arm Bitmask Rules

- **`MAV_SYS_STATUS_PREARM_CHECK (0x1000_0000)`:**
  - `present = 1`, `enabled = 1` on every emitted `#1 SYS_STATUS`.
  - `health = 1` when `McuTelemetry.armed == true` (`common.xml`: always healthy when armed) **OR** when disarmed and zero applicable blockers in `§ 5.2` are active for the vehicle's configured `RcPolicy` (`Required` vs `Optional`) and `VehicleDomain`.
  - **Shared predicates (used across both policies in `§ 5.2`):**
    - *Fresh valid RC (`fresh_rc`):* `CrsfInput::is_fresh_at(now_us)` (`last_frame_us <= 150_000 us` AND `last_link_stats_us` within protocol-specific `link_stats_timeout`: `150_000 us` for `GHST` `Standard150Ms`, `300_000 us` for `CRSF` `Crsf300Ms`; `crates/bbcrsf/src/rc_link.rs:327-331`, `crates/bbcore/src/mux.rs:113-124,1492-1512`) **and** `link_quality > 0` **and** `has_finite_axes()`. Applies identically to link-loss (`Required`), low-switch veto (`Optional`), and RC override checks.
    - *Domain-aware neutral companion setpoint (`has_fresh_neutral_companion_cmd` / `has_fresh_neutral_companion_command`):* Fresh within `200_000 us` (`COMPANION_TIMEOUT_US`) and neutral for the active `VehicleDomain` per `crates/bbcore/src/mux.rs:932-985,1390-1410`: `HoldPosition` on all five domains; zero `TeleopVelocity` or zero `AutonomousVelocity` on rigid domains (`Quadcopter`, `Rover`, `SurfaceBoat`) only (rejected as `SetpointNotNeutral` on `Biped` / `Quadruped`); `BellyFlopPerch` or zero-mask `LeggedJointTargets` (`active_mask == 0`) on legged domains (`Biped`, `Quadruped`) only (rejected on rigid domains); `CompanionMode::Disarmed` is never a neutral active setpoint.
    - *Complete MCU stationarity (`vehicle_stationary`):* `StationaryDetector::is_stationary(now_us) && joints_stationary` (`crates/bbsim/src/reflex_node.rs:350-373`, `firmware/bbpilot/src/main.rs:121-151`). On rigid domains `joints_stationary == true`. On legged domains (`Biped`, `Quadruped`), `joints_stationary` also requires an available local `JointBus` (`false` on current `firmware/bbpilot` without a local `JointBus`) with all configured domain joints present in `active_mask`, fresh within `LEGGED_STATIONARY_MAX_AGE_US = 20_000 us`, and `|vel_rad_s| <= LEGGED_STATIONARY_JOINT_VEL_RAD_S = 0.08 rad/s`.
  - Under `RcPolicy::Required`, a disarmed physical RC arm switch (`arm_switch_active == false` on `fresh_rc` with idle propulsion and `seen_clean_disarm == true`) is normal preflight state and keeps `PREARM_CHECK` `health = 1` (`PREARM: ready (RC arm switch low)`) **only when all remaining applicable gates in `§ 5.2` pass**.
  - Under `RcPolicy::Optional` (`CommandMux::request_network_arm_at`), `fresh_rc` with `arm_switch_active == false` is an explicit `NetworkArmReject::RcSwitchVeto` (`PREARM_CHECK` `health = 0`, `PREARM: RC arm switch veto`), whereas absent or non-fresh RC (expired channels, expired protocol link stats, `LQ == 0`, or non-finite axes) does **not** veto. `RcPolicy::Optional` also requires `seen_companion_disarm == true`, a fresh domain-aware neutral companion setpoint, and no `fresh_rc` override (`override_switch_active`).
  - **Preliminary `CommandMux` acceptance vs. post-mux supervisor fault:** Clearing all `§ 5.2` gates reflects `CommandMux` pre-arm admission only. On legged domains, a post-mux `LeggedPostureSupervisor` fault (for example zero/unmeasured rail voltage `vbus_mv = [0, 0]` in `crates/bbsim/src/reflex_node.rs:3448-3470` or absent local `JointBus` in `firmware/bbpilot/src/main.rs:145-151`) can still immediately return an accepted arm to disarmed `FaultLatchedTorqueOff` (`TorqueOff`).
  - `health = 0` when disarmed and any applicable blocker in `§ 5.2` is active (including missing current-boot `HelloFrame` / `McuTelemetry`).
- **Observed hardware/link bits (`present`, `enabled`, `health`):**
  - `MAV_SYS_STATUS_SENSOR_3D_GYRO (0x0000_0001)` & `MAV_SYS_STATUS_SENSOR_3D_ACCEL (0x0000_0002)`: present/enabled when IMU telemetry is reported (`ImuTelemetry::Sample`); healthy iff `latest_read_ok` and fresh within `MAX_IMU_SAMPLE_AGE_US` (`50_000 us`).
  - `MAV_SYS_STATUS_SENSOR_RC_RECEIVER (0x0001_0000)`: present/enabled when `RcPolicy::Required` or RC link observed; healthy iff `crsf_link_healthy`.

### 5.2 Fixed `<= 50 B` `#253 STATUSTEXT` Blocker & Readiness Table

Every line is strict ASCII `<= 50 B` (`MAX_STATUSTEXT_LEN = 50`) and maps 1-to-1 to the real `bbcore::mux` (`update_crsf` / `request_network_arm_at`), `bbcore::param`, MCU stationarity (`StationaryDetector` + legged `JointBus`), or `bbnav::trunk` gate scoped to `RcPolicy`, `VehicleDomain`, and the shared predicates in `§ 5.1`:

| Blocker / State | `RcPolicy` Scope | Exact Source Gate (`bbcore` / `bbsim` / `bbpilot` / `bbnav`) | `PREARM_CHECK` Health | `#253 STATUSTEXT` (`<= 50 B`) | Bytes | Severity |
| :--- | :--- | :--- | :---: | :--- | ---: | :--- |
| Trunk offline / stale | Both | `bbnav::trunk` (`> 200 ms` or no current-boot `Hello`/`McuTelemetry`) | `0` | `PREARM: trunk offline` | `21` | `WARNING (4)` |
| Clock sync unlocked | Both | `bbwire::ClockSync::is_locked() == false` (`NetworkArmReject::CompanionUnhealthyOrUnlocked`) | `0` | `PREARM: clock sync unlocked` | `27` | `WARNING (4)` |
| Parameters not loaded | Both | `ParamLoadStatus != Loaded` / `CommandMux.config == None` (`NetworkArmReject::ParamsNotLoaded`) | `0` | `PREARM: params not loaded` | `25` | `WARNING (4)` |
| IMU fault or stale | Both | `ImuTelemetry::Unavailable` or `!latest_read_ok` / stale IMU sample | `0` | `PREARM: IMU fault or stale` | `26` | `WARNING (4)` |
| Vehicle not stationary | Both | Complete MCU `vehicle_stationary == false` (`!StationaryDetector::is_stationary(now_us)` OR legged `!joints_stationary`: missing local `JointBus`, missing domain `active_mask` bit, joint age `> 20_000 us`, or `\|vel\| > 0.08 rad/s`; `NetworkArmReject::VehicleNotStationary`) | `0` | `PREARM: vehicle not stationary` | `30` | `WARNING (4)` |
| RC link lost | `Required` only | No `fresh_rc` (`!is_fresh_at`, `LQ == 0`, or non-finite axes; `CommandMux::update_crsf`) | `0` | `PREARM: RC link lost` | `20` | `WARNING (4)` |
| RC propulsion not idle | `Required` only | `fresh_rc` with `!DomainManualControl::is_raw_propulsion_idle(domain, &rc)` (`CommandMux::update_crsf`) | `0` | `PREARM: RC throttle not idle` | `28` | `WARNING (4)` |
| RC arm switch hot | `Required` only | `fresh_rc` with `arm_switch_active == true && !seen_clean_disarm` (never triggered by absent RC or low switch with non-idle throttle) | `0` | `PREARM: RC arm switch hot at boot` | `33` | `WARNING (4)` |
| Clean RC disarm pending | `Required` only | `fresh_rc` with `arm_switch_active == false`, idle propulsion, and `!seen_clean_disarm` (`ARM_BLOCKER_RC_CLEAN_DISARM_PENDING`, bit `8`; e.g., after `AutonomousAction::Disarm` or `set_domain`/`set_rc_policy` before the next clean low RC frame; clears on clean disarm; `#229` amendment) | `0` | `PREARM: clean RC disarm pending` | `31` | `WARNING (4)` |
| Prior companion disarm missing | `Optional` only | `!seen_companion_disarm` (e.g., `HoldPosition` sent first without prior `CompanionMode::Disarmed`; `NetworkArmReject::MissingPriorDisarmCommand`) | `0` | `PREARM: prior companion disarm required` | `39` | `WARNING (4)` |
| RC arm switch veto | `Optional` only | `fresh_rc` (`is_fresh_at`, `LQ > 0`, finite axes) with `arm_switch_active == false` (`NetworkArmReject::RcSwitchVeto`; absent or non-fresh RC does not veto) | `0` | `PREARM: RC arm switch veto` | `26` | `WARNING (4)` |
| Companion setpoint / override not neutral | Both | `Required`: `fresh_rc` with `!override_switch_active && !has_fresh_neutral_companion_command`; `Optional`: `fresh_rc.is_some_and(\|rc\| rc.override_switch_active) \|\| !has_fresh_neutral_companion_cmd` using the domain-aware neutral predicate in `§ 5.1` (`NetworkArmReject::SetpointNotNeutral`) | `0` | `PREARM: companion setpoint not neutral` | `38` | `WARNING (4)` |
| All gates pass (`Optional` / no RC veto) | `Optional` | Zero blockers above (`seen_companion_disarm == true`, fresh domain-aware neutral companion setpoint, complete MCU stationarity, no `fresh_rc` override, and no `fresh_rc` low-switch veto; preliminary `CommandMux` admission — subject to post-mux legged supervisor rail/bus checks) | `1` | `PREARM: ready` | `13` | `NOTICE (5)` |
| All gates pass (`Required` healthy RC low) | `Required` | Zero remaining blockers above (trunk/clock, params, IMU, complete MCU stationarity, neutral command source when `!override_switch_active`) and `fresh_rc` with `arm_switch_active == false`, idle propulsion, and `seen_clean_disarm == true` (`is_rc_arm_switch_low`; subject to post-mux legged supervisor checks) | `1` | `PREARM: ready (RC arm switch low)` | `33` | `NOTICE (5)` |

### 5.3 `MAV_CMD_RUN_PREARM_CHECKS (401)` Behavior `(Owner)`

- `UntrustedNetworkTelemetryOnly` -> `#77 COMMAND_ACK(MAV_RESULT_DENIED)`.
- Trusted ingress (`LoopbackTrusted` or verified `NetworkSigned`, query-exempt from the `5 s` start clock bound):
  - Already armed (`McuTelemetry.armed == true`) -> `#77 COMMAND_ACK(MAV_RESULT_TEMPORARILY_REJECTED)`.
  - Disarmed -> `#77 COMMAND_ACK(MAV_RESULT_ACCEPTED)` plus one `<= 50 B` `#253 STATUSTEXT` per active blocker (in table order), or the matching `PREARM: ready` / `PREARM: ready (RC arm switch low)` notice when clear.
- `MAV_CMD_COMPONENT_ARM_DISARM (400)` stays `MAV_RESULT_DENIED` (unchanged).

---

## 6. Provisional Runtime Details Left Open for `#231` `(Provisional)`

> **Provisional Status:** `#228`'s `MAV_CMD_REQUEST_MESSAGE (512)` parameter-validation and `DirectBench` pre-`Loaded` gating rules are bound in `§ 4.2`, `#229`'s Wire v8 `ParamSnapshot` and `arm_blockers` bit positions (`0..=8`) are bound in `bbwire` and `§ 5.2`, and `#230`'s `#21` synchronous 35-frame burst, `#20` first-NUL lookup / silent unknown handling, requester-only routing, and `#23` unconditional `PARAM: read-only` refusal rules are bound in `§ 3`. Only additional `#231` runtime details left open by the owner decisions in `#227` `issuecomment-8289930120` — such as disarmed `STATUSTEXT` transition debounce cadence — remain provisional until `#231`'s own approved design and executable tests adopt or revise them.
