# Design: Wire v8 Read-Only `ParamSnapshot` and `CommandMux` `arm_blockers` Telemetry

## Context

Inventory opened this session (`origin/main` at `7036ad9`; `#227` `docs/architecture/mavlink-0xb1-setup-contract.md` §§ 3, 5):
- `crates/bbwire/src/lib.rs:58,120-275`, `frame.rs:14-27,199-231`, `build_support.rs:171-257`: `WIRE_PROTOCOL_VERSION = 7`, `MAX_RAW_PAYLOAD_LEN = 244`, `MAX_WIRE_FRAME_LEN = 256`; `McuTelemetry` and `McuFrame::{Telemetry, Pong, Hello, JointTelemetry}` hashed inside `// BEGIN_WIRE_SCHEMA .. // END_WIRE_SCHEMA`; `encode_mcu_frame`/`decode_mcu_frame` enforce `McuTelemetry::has_consistent_domain_status()`.
- `crates/bbwire/src/trunk.rs:39-44,244-275,470-529`: `McuTrunkEndpoint` prioritizes `Pong > due Hello (1 Hz) > Telemetry` and stamps `self.session_nonce` (`!= 0`).
- `crates/bbcore/src/param.rs:189-365,1738-1845`, `mixer.rs:110-185,361-386,450-515`: `ParamBlock` holds 35 active `BBPM` v2 fields (`129` used bytes including `20 × f32` `DomainGains::SEED_DEFAULTS`); `BootParamState` pairs `active_params` with `BootParamStatus`; `domain_actuator_config` sets `400 Hz` (Quad/Legged) or `50 Hz` (Rover/Boat).
- `crates/bbcore/src/mux.rs:113-124,932-985,1124-1260,1390-1625,1735-1770`, `imu.rs:171-265`: `CommandMux` enforces pre-arm checks in `update_crsf` (`Required`) and `request_network_arm_at` (`Optional`); `StationaryDetector::is_stationary(now_us)` gates stillness.
- `firmware/bbpilot/Cargo.toml:23-25`, `src/main.rs:118-220,310-345`, `src/rc.rs:101-145`, `src/trunk.rs:144-219`, `src/bsp/ark_h7.rs:1417-1475,1703-1715`: `bsp-ark-h7` is the sole board feature (`git log -S bsp-lucid-h7` confirms `b2d1211` removed `bsp-lucid-h7`); `board.boot_param_state()` exposes `BootParamState`, `rc::step_mux` locks `RC_STATE`, and `board.enforce_disarmed()` keeps `PE6` high-Z.
- `crates/bbsim/src/reflex_node.rs:51-190,340-595`, `physics.rs:420,441`: `VirtualReflexNode` runs `mix_safe_envelope` (`DomainGains::SEED_DEFAULTS`), hardcodes `ParamLoadStatus::Loaded`, and drains `wire_trunk.encode_next_outbound` before telemetry.
- `crates/bbnav/src/trunk.rs:545-660,795-985,1601-1990`, `mcap_log.rs:47-61,178-245,339-415,650-710,785-865,1145-1180`: `CompanionTrunkCore` invalidates per-boot state in `invalidate_boot_session()`; `mcap_log` defines 7 trunk channels (`TRUNK_CHANNEL_COUNT = 7`) with embedded `jsonschema` across `McapRecorder` and read-only `FoxgloveLive`.

## Goals / Non-Goals

- **Goals:** Bump `bbwire` to Wire v8 with strictly read-only MCU-to-companion additions (`McuTelemetry.arm_blockers` and `McuFrame::ParamSnapshot <= 244 B` raw / `<= 256 B` COBS); compute `arm_blockers` directly from `CommandMux`, `StationaryDetector`, and `BootParamState` with zero arming/failsafe behavior change; emit both from `firmware/bbpilot` (`bsp-ark-h7`) and `bbsim::VirtualReflexNode` (reporting real active `ParamBlock`/`DomainGains`); cache per boot session (`HelloFrame.session_nonce`) in `bbnav::trunk` and record observability in `.mcap`/Foxglove without breaking existing schemas; verify with independent-oracle tests, `firmware/bbpilot` dev+release ELF gates, scoped `cargo mutants`, and `task verify`.
- **Non-Goals:** Companion-to-MCU parameter writes or runtime `save_params_if_changed`, MAVLink `PARAM_*` (`#230`) or `PREARM_CHECK`/`401`/`STATUSTEXT` (`#231`), or lifting `board.enforce_disarmed()`.

## Decisions

### Decision 1: Typed `McuFrame::ParamSnapshot` with `Option<ParamSnapshotValues>` (`crates/bbwire`, `crates/bbcore`)
- **Option A (Recommended) — Typed `ParamSnapshot { session_nonce: u32, param_status: ParamLoadStatus, generation: u32, values: Option<ParamSnapshotValues> }`.**
  - *Mechanism:* `ParamSnapshotValues` carries all 35 active `BBPM` v2 fields (`gyro_bias_rad_s`, `accel_bias_m_s2`, `accel_scale`: `[f32; 3]`; `imu_rotation`, `vehicle_domain`, `rc_receiver_mode`, `rc_policy`, `trunk_baud`: `u8`; `actuator_pwm_hz: u16`; `gains: [f32; 20]`). Max raw payload is `137 B` (`<= 150 B` COBS, well inside `244 B` / `256 B`) when `Loaded` and `<= 13 B` raw when non-`Loaded`. `encode_mcu_frame`/`decode_mcu_frame` enforce `ParamSnapshot::is_valid()` (`session_nonce != 0`, `(param_status == Loaded) == values.is_some()`, valid generation `1..u32::MAX` when `Loaded`, valid enum bounds, `actuator_pwm_hz >= 50`, finite floats, positive `accel_scale`, and valid `DomainGains` sub-hover bounds). `bbcore::param` adds `BootParamState::to_wire_snapshot(session_nonce)` and `ParamBlock::from_wire_snapshot(&ParamSnapshotValues)`.
  - *Cost / Blast radius:* Low; zero new dependencies (all arrays `<= 32` for native `serde`), hashed automatically by `bbwire/build.rs`, bumps `WIRE_PROTOCOL_VERSION = 8`.
  - *Forecloses:* Carrying the 6 reserved `BBPM` v1 padding bytes without a wire bump.
  - *Adopter seam:* Exhaustive `McuFrame` matches must add `ParamSnapshot`; Wire v7 fails pre-deserialize with `UnsupportedVersion(7)`. Doing nothing fails compilation.
- **Option B — Raw `[u8; 129]` `BBPM` v2 byte slab with custom `serde` visitor.**
  - *Cost / Blast radius:* Adds custom `serde` boilerplate, hides fields from `WIRE_SCHEMA_HASH`, wastes 6 padding bytes, and forces `#230`/`.mcap` to re-parse raw byte offsets. Forecloses schema-hashed typed fields and compact `values: None` error frames.

### Decision 2: Drift-free `CommandMux::arm_blockers` bitmask (`crates/bbwire`, `crates/bbcore`)
- **Option A (Recommended) — `McuTelemetry.arm_blockers: u16` with canonical `ARM_BLOCKER_*` bits computed via shared `CommandMux` predicates.**
  - *Mechanism:* Bits `0..=8` (`ARM_BLOCKER_KNOWN_MASK = 0x01FF`; reserved bits `9..=15` rejected by `encode_mcu_frame`/`decode_mcu_frame`): `0: PARAMS_NOT_LOADED`, `1: VEHICLE_NOT_STATIONARY`, `2: RC_LINK_LOST` (`Required`), `3: RC_PROPULSION_NOT_IDLE` (`Required`), `4: RC_ARM_SWITCH_HOT` (`Required`: `fresh_rc && arm_switch_active && !seen_clean_disarm`), `5: MISSING_PRIOR_COMPANION_DISARM` (`Optional`), `6: RC_ARM_SWITCH_LOW` (`Both`: `fresh_rc && !arm_switch_active`; normal disarmed switch under `Required`, `RcSwitchVeto` under `Optional`), `7: COMPANION_SETPOINT_NOT_NEUTRAL` (`Required`: `fresh_rc && !override && !has_fresh_neutral_companion_command`; `Optional`: `fresh_rc.override || !has_fresh_neutral_companion_command`), `8: RC_CLEAN_DISARM_PENDING` (`Required`: `fresh_rc && !arm_switch_active && idle_propulsion && !seen_clean_disarm`, e.g. post-`set_domain` before next low frame). `CommandMux::arm_blockers(&self, now_us, vehicle_stationary)` returns `0` when `self.armed`, sets `PARAMS_NOT_LOADED` (+ `VEHICLE_NOT_STATIONARY` if moving) when `config.is_none()`, and reuses internal `fresh_rc_at` / `has_fresh_neutral_companion_command` / `DomainManualControl::is_raw_propulsion_idle` directly with `update_crsf` and `request_network_arm_at`.
  - *Physical outcome (`.agents/rules/safety-path.md`):* Zero change to arming, authority, failsafe, or actuator output in every case; `update_crsf` remains ungated by `StationaryDetector` while `arm_blockers` reports `VEHICLE_NOT_STATIONARY` for `#231` preflight readiness.
  - *Cost / Blast radius:* Low (`1..=3 B` varint per `McuTelemetry`, max telemetry `~98 B <= 244 B`); updates `McuTelemetry` struct literals.
  - *Forecloses:* Embedding companion-only gates (trunk offline, `ClockSync` lock) or duplicating `McuTelemetry.imu` freshness in `arm_blockers` (`#231` computes those from trunk health and `McuTelemetry.imu`).
  - *Adopter seam:* `#231` masks off `RC_ARM_SWITCH_LOW` under `Required` for ready state and maps it to `PREARM: RC arm switch veto` under `Optional`. Doing nothing fails compilation on `McuTelemetry` literals.
- **Option B — Put `arm_blockers` in `1 Hz` `ParamSnapshot` or evaluate pre-arm checks outside `CommandMux`.**
  - *Cost / Blast radius:* Adds `1 s` preflight lag or duplicates private `seen_clean_disarm`/`seen_companion_disarm` logic with drift risk.

### Decision 3: Shared `McuTrunkEndpoint` scheduling for `bbpilot` (`bsp-ark-h7`) and `bbsim::VirtualReflexNode`
- **Option A (Recommended) — Optional `ParamSnapshot` slot inside `McuTrunkEndpoint` (`Pong > due Hello > due ParamSnapshot > Telemetry`).**
  - *Mechanism:* `McuTrunkEndpoint::set_param_snapshot` stores the active snapshot and queues immediate TX on change; `encode_hello` sets `param_snapshot_pending = true` so `ParamSnapshot` always follows `Hello`, repeats at `DEFAULT_PARAM_SNAPSHOT_INTERVAL_US = 1_000_000 us` (`1 Hz`), and stamps `self.session_nonce` on encode. `firmware/bbpilot` (`bsp-ark-h7`, sole BSP after `b2d1211`) installs `boot_params.to_wire_snapshot` at boot, computes `arm_blockers` inside `rc::step_mux` under `RC_STATE`, and keeps `PE6` disarmed. `VirtualReflexNode` stores a real `BootParamState` (`Loaded`, `gen = 1`, actual `domain`, `rc_policy`, `RcReceiverMode::CrsfFullDuplex`, `BoardRotation::Identity`, `domain_actuator_config(domain).pwm_hz()`, `DomainGains::SEED_DEFAULTS`, plus `with_boot_params` for fault/custom tests).
  - *Cost / Blast radius:* Small; one `#![no_std]` scheduler serves firmware and SITL without delaying `Pong` (`#1` priority).
  - *Forecloses:* Separate per-producer snapshot timers in `bbpilot` vs `bbsim`.
  - *Adopter seam:* Endpoints without `set_param_snapshot` emit zero snapshots (existing unit tests unchanged); firmware and SITL install their active `BootParamState` at startup.
- **Option B — Separate `1 Hz` timers and `Watch` channels in `bbpilot/src/main.rs` and `bbsim/src/reflex_node.rs`.**
  - *Cost / Blast radius:* Duplicates scheduling, risks `ParamSnapshot` arriving before `Hello`, and adds firmware static RAM.

### Decision 4: `bbnav::trunk` session-bound caching and `.mcap` / Foxglove observability (`crates/bbnav`)
- **Option A (Recommended) — Nonce-checked `ParamSnapshot` cache in `CompanionTrunkCore`, additive `arm_blockers` fields, and 8th trunk channel `/mcu/param_snapshot`.**
  - *Mechanism:* `CompanionTrunkCore` caches `McuFrame::ParamSnapshot` only when `self.peer_hello.is_some_and(|h| h.session_nonce == snap.session_nonce)` (ignoring pre-`Hello`/stale-session snapshots), clears `latest_param_snapshot` atomically in `invalidate_boot_session()`, and exposes `param_snapshot: Option<(ParamSnapshot, u64)>` in `TrunkStateObservation`, `mcu_arm_blockers: Option<u16>` + `rx_param_snapshot_frames: u64` in `TrunkHealthSnapshot`, and `latest_param_snapshot()` on trunk handles. `bbnav::mcap_log` adds additive `arm_blockers: u16` on `/mcu/telemetry` (`McuTelemetryRecord`), additive `mcu_arm_blockers: Option<u16>` + `rx_param_snapshot_frames: u64` on `/trunk/health` (`TrunkHealthRecord`), and dedicated 8th trunk channel `/mcu/param_snapshot` (`bbnav.ParamSnapshotRecord`, `json` + embedded `jsonschema`, `log_time = publish_time = rx_companion_us`) across `McapRecorder` and read-only `FoxgloveLive` via `TrunkTapEvent::ParamSnapshot`.
  - *Cost / Blast radius:* Low; matches `#217`/`#218` precedent, keeps all 7 prior channel names and existing fields unchanged, and gives `#230`/`#231` one atomic `observe_state()` read.
  - *Forecloses:* Recording pre-`Hello` or cross-session `ParamSnapshot` frames on `/mcu/param_snapshot`.
  - *Adopter seam:* `#230` reads `observe_state().param_snapshot`; `#231` reads `observe_state().telemetry` (`arm_blockers`) + `observe_state().health`; existing `.mcap` readers ignore unknown additive JSON fields cleanly. Doing nothing leaves `bbnav::mavlink` unchanged until `#230`/`#231`.
- **Option B — Inline all 35 parameter fields onto `/trunk/health` or omit `ParamSnapshot` from `.mcap`.**
  - *Cost / Blast radius:* Bloats `20–50 Hz` `/trunk/health` frames or leaves MCU parameters unrecorded in `.mcap`.

## Risks / Trade-offs

- **Wire v7 -> v8 breaking bump:** Companion and MCU must deploy matching Wire v8 builds (caught pre-deserialize by `UnsupportedVersion(7)`).
- **Evidence level:** `firmware/bbpilot` keeps `PE6` disarmed and no hardware bench run is performed in `#229`; all evidence is `modelled` and `compile-checked`.
- **Single BSP (`bsp-ark-h7`):** `bsp-lucid-h7` was removed in `b2d1211`; dev and release ELF gates verify `bsp-ark-h7`.

## Migration Plan

1. Wait for proposal approval (`Approved-by:` or `Judged-by:` under `hold_my_beer`) and hold clearance on Task `1.1`.
2. Implement `bbwire` -> `bbcore` -> `bbpilot`/`bbsim` -> `bbnav` and update callers/tests; run scoped `cargo mutants`, `firmware/bbpilot` dev+release ELF gates, disposable `/tmp` archive dry-run, `task verify`, and `cargo clean`; pass CI and cross-provider review; archive in one docs-only commit; arm auto-merge only on coordinator release. Rollback: `git revert`.

## Open Questions

None. All four decisions carry recommended options under this single approval digest; parameter fields and preflight blocker semantics are already bound in `docs/architecture/mavlink-0xb1-setup-contract.md` §§ 3, 5 (`#227` `issuecomment-8289930120`), and `bsp-lucid-h7` removal is settled in `b2d1211`.
