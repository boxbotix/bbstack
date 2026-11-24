# Design: `mavlink-edge-m1-5a`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

- `Cargo.toml:22-33` and `crates/bbnav/{Cargo.toml:9-17,src/lib.rs:3-16,src/main.rs:61-110}` depend only on `bbcore`, `bbwire`, `tokio`, and `tokio-serial`, exposing `soak` and `trunk`; `git log -S 'mavlink'`, `'custom_mode'`, and `'LinkTier'` return empty.
- `crates/bbwire/src/lib.rs:24-99` defines `VehicleDomain` (`Quadcopter`, `Rover`, `SurfaceBoat`), `CompanionMode` (`Disarmed`, `TeleopVelocity`, `AutonomousVelocity`, `HoldPosition`), `ControlAuthority` (`DirectCrsfOverride`, `CompanionTeleop`, `CompanionAutonomous`, `McuFailsafe`), `McuTelemetry`, and `LinkStatus`.
- `crates/bbcore/src/mux.rs:5-16,59-80` defines `COMPANION_TIMEOUT_US = 200_000`, `TELEOP_DEADMAN_US = 300_000`, and `mode_is_finite(&CompanionMode)`.
- `crates/bbnav/src/trunk.rs:50-61,187-207` defines `LinkHealthState` and `TrunkHealthSnapshot` (`clock_locked`, `last_rtt_us`, `mcu_crc_error_count`, `mcu_failsafe_count`, `mcu_max_loop_dt_us`), while `crates/bbsim/src/physics.rs:205-248` defines `Wgs84Pose` and `VehicleState` (`pos_ned_m`, `vel_ned_m_s`, `quat_wxyz`).
- `PROVENANCE.md:14,19-30` and `THIRD_PARTY_NOTICES:1-59` classify `mavlink/mavlink` (`MIT`) XML schemas as Tier-1 for `bbnav` GCS edge adapters while banning GPLv3/`ardupilotmega`. `boxbotix/bbops` (`internal/mavcodec/{custom_mode.go,frame.go}`) already enforces the 9-message `0xB1` contract (`CompanionMode`: `0=Disarmed`, `1=TeleopVelocity`, `2=AutonomousVelocity`, `3=HoldPosition`).

## Goals / Non-Goals

**Goals:**
- Provide a deterministic, sans-I/O `MavlinkEdgeAdapter` in `crates/bbnav/src/mavlink.rs` matching `boxbotix/bbops` `internal/mavcodec` bit-for-bit on the 32-bit `0xB1` `HEARTBEAT.custom_mode` layout and 9 `minimal.xml`/`common.xml` messages (`#0, #1, #31, #32, #33, #76, #77, #84, #253`).
- Enforce `LinkTier`-aware (`SitlLocal`, `DirectBench`, `MeshHighRate` vs. `MeshSupervisory` LoRa) telemetry scheduling, instant edge-triggered `#0 HEARTBEAT` + `#253 STATUSTEXT` bursts, `300 ms` teleop deadman tracking, `NaN`/`±Inf` rejection (`bbcore::mode_is_finite`), `SitlLocal`-only `MAV_CMD_USER_1 (31010)` gating, and hard isolation from all `#![no_std]` crates.

**Non-Goals:**
- Async Tokio UDP socket binding or `bbnav sitl` CLI wiring (deferred to `#24` `M1.5b`).
- `PARAM_*`, `MISSION_*`, `RC_CHANNELS_OVERRIDE (#70)`, MAVLink v1 (`0xFE`), or packet signing.

## Decisions

### Decision 1: MAVLink v2 (`0xFD`) `common.xml` Framing Implementation (Zero-Dep Clean-Room Codec vs. `mavlink` Crate)
- **Option A: Implement a self-contained clean-room MAVLink v2 (`0xFD` header, zero-trimmed little-endian payload, X.25 `CRC-16/MCRF4XX` + MIT `mavlink/mavlink` `minimal.xml`/`common.xml` `CRC_EXTRA` constants) codec in `crates/bbnav/src/mavlink.rs` for the closed 9-message `0xB1` contract, recording MIT `mavlink/mavlink` attribution in `THIRD_PARTY_NOTICES`.**
  - *Cost:* ~260 LOC in `crates/bbnav/src/mavlink.rs`; `0` new external Cargo dependencies or build scripts.
  - *Blast radius:* `crates/bbnav/src/{lib.rs,mavlink.rs}` and `THIRD_PARTY_NOTICES` (`Cargo.toml` and `Cargo.lock` untouched).
  - *Forecloses:* Decoding arbitrary out-of-contract `common.xml` messages without explicitly adding their payload layout and `CRC_EXTRA`.
  - *Adopter seam:* `boxbotix/bbops` (`gomavlib` `dialects/common`) interoperates over standard MAVLink v2 `0xFD` zero-trimmed frames bit-for-bit, while out-of-contract frames (`#70`, `PARAM_*`, `MISSION_*`) fail closed as typed unsupported IDs with zero XML codegen compile overhead and zero `ardupilotmega` dependency surface.
- **Option B: Add external `mavlink` crate (`default-features = false, features = ["common", "mav2"]`) to `Cargo.toml` and `crates/bbnav/Cargo.toml`.**
  - *Cost:* XML `build.rs` codegen across ~250 `common.xml` messages + `Cargo.lock` expansion + `cargo metadata` test guarding against `ardupilotmega`.
  - *Blast radius:* `Cargo.toml`, `Cargo.lock`, `crates/bbnav/Cargo.toml`, `crates/bbnav/src/{lib.rs,mavlink.rs}`, `THIRD_PARTY_NOTICES`.
  - *Forecloses:* Zero-new-dependency host builds in `bbnav`.
  - *Adopter seam:* Internal `bbnav` callers can reference pre-generated `common` structs, though `MavlinkEdgeAdapter` still drops everything outside the 9-message `0xB1` allowlist.

### Decision 2: `#76 COMMAND_LONG` Mode-Switch Encoding & IEEE-754 `f32` `param2` Precision Guard
- **Option A: Translate `MAV_CMD_DO_SET_MODE (176)` (`param1` carrying `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1`, `param2` carrying either bare `CompanionMode` index `0.0..=3.0` OR an exact `0xB1` word with `[31:24] == 0xB1`, matching `VehicleDomain`, and `[7:0] == 0` so IEEE-754 `f32` `24`-bit mantissa `ULP = 256` is exact), `MAV_CMD_NAV_LOITER_UNLIM (17)` -> `HoldPosition`, and `MAV_CMD_COMPONENT_ARM_DISARM (400)` (`0.0 -> Disarmed`, `1.0 -> HoldPosition` when companion is `Disarmed`), initializing velocity modes (`1`, `2`) to zeroed setpoints.**
  - *Cost:* ~35 LOC in `COMMAND_LONG` parameter validation.
  - *Blast radius:* `crates/bbnav/src/mavlink.rs` inbound `#76` command handler.
  - *Forecloses:* Silently accepting `f32`-rounded `0xB1` words whose low byte `[7:0]` was non-zero before float cast.
  - *Adopter seam:* `bbops#10`/`bbops#11` callers sending `DO_SET_MODE (param1=1, param2=0..3)`, `0xB1xx_xx00`, or `NAV_LOITER_UNLIM (17)` get deterministic `MAV_RESULT_ACCEPTED`/`MAV_RESULT_DENIED` `#77 COMMAND_ACK` without float-rounding corruption, while MCU hardware RC pre-arm (`CommandMux`) remains authoritative for physical arming.
- **Option B: Accept only bare `CompanionMode` index `0.0..=3.0` in `MAV_CMD_DO_SET_MODE (176)` `param2` (plus `NAV_LOITER_UNLIM (17)` and `COMPONENT_ARM_DISARM (400)`), rejecting any `0xB1`-prefixed `param2` with `MAV_RESULT_DENIED`.**
  - *Cost:* ~15 fewer LOC in `param2` decoding.
  - *Blast radius:* Cross-repo `bbops#11` `DO_SET_MODE` encoder must strip `0xB1` upper bytes and send `0.0..=3.0` only.
  - *Forecloses:* Standard MAVLink tools echoing `HEARTBEAT.custom_mode & !0xFF` in `DO_SET_MODE.param2`.
  - *Adopter seam:* Callers passing a `0xB1`-prefixed `custom_mode` in `DO_SET_MODE.param2` receive `MAV_RESULT_DENIED`.

### Decision 3: Outbound `#32 LOCAL_POSITION_NED` & `#33 GLOBAL_POSITION_INT` Emission Prior to First Pose Sample
- **Option A: Accept `Option<LocalPositionSample>` and `Option<GlobalPositionSample>` inputs alongside `McuTelemetry` and gate `#32` / `#33` scheduled emission until their respective sample is `Some(...)` (`#0`, `#1`, `#31`, `#253` still emit on schedule).**
  - *Cost:* ~20 LOC `Option` gate in the outbound scheduler.
  - *Blast radius:* `crates/bbnav/src/mavlink.rs` state-update API consumed by `#24` (`M1.5b`).
  - *Forecloses:* Emitting synthetic `(0, 0, 0)` NED or `(0°N, 0°E)` Null-Island coordinates on bench trunks lacking GNSS/EKF.
  - *Adopter seam:* `#24` SITL supplies `Some(...)` from `SitlVehicle` + `Wgs84Origin::project_ned` and streams all 6 frames immediately; bench runs without EKF/GNSS withhold `#32`/`#33`, matching `bbops#6` Lane 2's pre-`#33` sentinel handling.
- **Option B: Emit `#32` and `#33` unconditionally on schedule using zero-filled defaults when pose samples are `None`.**
  - *Cost:* ~10 fewer LOC in scheduler gating.
  - *Blast radius:* Downstream `bbops#6` / `bbops#9` geospatial COP state.
  - *Forecloses:* Distinguishing an uninitialized GNSS/EKF source from a vehicle physically at `(0°N, 0°E)`.
  - *Adopter seam:* Bench runs without GNSS broadcast continuous `lat=0, lon=0` `#33` frames at `5 Hz`, overwriting `bbops#6` pre-fix sentinels.

## Risks / Trade-offs

- **[Risk] MAVLink v2 zero-trimming or `CRC_EXTRA` mismatch with `boxbotix/bbops` (`gomavlib` `dialects/common`)** -> Mitigation: Compute X.25 `CRC-16/MCRF4XX` over header `[1..10]` + zero-trimmed payload + exact `minimal.xml`/`common.xml` `CRC_EXTRA` (`#0: 50`, `#1: 124`, `#31: 246`, `#32: 185`, `#33: 104`, `#76: 152`, `#77: 143`, `#84: 143`, `#253: 83`), zero-extending truncated payloads on decode, verified against independent golden wire vectors.
- **[Risk] Stale `#84` velocity setpoints persisting across silent GCS drops** -> Mitigation: Stamp every accepted `#84` frame at `now_us` and clamp outbound companion teleop setpoints to zero (`HealthFlags.teleop_deadman_clamped = true`, triggering immediate `#0` + `#253` edge burst) once `now_us - last_teleop_rx_us > TELEOP_DEADMAN_US` (`300_000 us`).
- **[Risk] `BODY_NED (8)` `#84` horizontal velocity sign/quadrant error on rotated hulls** -> Mitigation: Rotate `(vx_body, vy_body)` into `LOCAL_NED` via `vx_ned = vx_b * cos(psi) - vy_b * sin(psi)`, `vy_ned = vx_b * sin(psi) + vy_b * cos(psi)` using quaternion yaw `psi` from `bbcore::quat_to_euler_rad`, rejecting non-unit/NaN quaternions or non-finite setpoints.

## Migration Plan

1. Obtain owner `Approved-by:` digest on `mavlink-edge-m1-5a` (`proposal.md` + `design.md`) with rulings on `OPEN-Q-1..3`, clearing task `1.1` hold in `tasks.md`.
2. Implement `crates/bbnav/src/mavlink.rs` + `THIRD_PARTY_NOTICES` attribution with `// spec:`-cited golden-byte, exhaustive/property `0xB1` bitfield, LoRa rate-stepdown, `300 ms` deadman, and `SitlLocal` `MAV_CMD_USER_1` gating tests, plus `0`-survivor scoped `cargo mutants`.
3. Archive `mavlink-edge-m1-5a`, pass `task verify` (confirming zero `#![no_std]` leakage), and request cross-provider review.

## Open Questions

- **OPEN-Q-1 (Needs Owner Ruling — Decision 1):** Approve **Option A** (zero-new-dependency clean-room MAVLink v2 `0xFD` 9-message codec in `crates/bbnav/src/mavlink.rs`) or **Option B** (external `mavlink` crate dependency with `common`/`mav2` XML codegen)?
- **OPEN-Q-2 (Needs Owner Ruling — Decision 2):** Approve **Option A** (`MAV_CMD_DO_SET_MODE (176)` accepting bare `CompanionMode` `0..=3` or `f32`-exact `0xB1xx_xx00` words + `NAV_LOITER_UNLIM (17)` + `COMPONENT_ARM_DISARM (400)`) or **Option B** (bare `0..=3` index only in `DO_SET_MODE.param2`)?
- **OPEN-Q-3 (Needs Owner Ruling — Decision 3):** Approve **Option A** (gate `#32 LOCAL_POSITION_NED` and `#33 GLOBAL_POSITION_INT` emission on `Some(...)` pose samples so unfixed bench trunks never broadcast `(0, 0)` Null Island) or **Option B** (always emit zero-filled `#32`/`#33` on schedule)?
