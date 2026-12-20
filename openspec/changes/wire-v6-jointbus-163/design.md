# Design: Wire v6 16-axis fixed-LE JointBus schema, 3 Mbps trunk baud, and legged P1 crouch-safe mux

## Context

Inventory opened this session (`origin/main` at `70d9307`; `#52`, `#85`, `#31`, `#32`, `#41`, `docs/ARCHITECTURE.md` §§4–5):

- `crates/bbwire/src/lib.rs:58,100-198`, `frame.rs:18-27`, `build_support.rs:171-257`: `WIRE_PROTOCOL_VERSION = 5`, `MAX_RAW_PAYLOAD_LEN = 244`, `MAX_WIRE_FRAME_LEN = 256`; `VehicleDomain` (`Quadcopter`/`Rover`/`SurfaceBoat`), `CompanionMode`, `McuFrame`. `build.rs` hashes `// BEGIN_WIRE_SCHEMA .. // END_WIRE_SCHEMA`.
- `crates/bbwire/src/trunk.rs:21-29`: `DEFAULT_TRUNK_BAUD = 921_600`, `MIN_TRUNK_BAUD = 921_600`, `MAX_TRUNK_BAUD = 3_000_000`, `is_valid_trunk_baud`.
- `crates/bbcore/src/param.rs:155-268,1674-1680`: `ParamBlock` `BBPM` v2 (`240 B` payload) checks `vehicle_domain <= 2` and leaves bytes `128..240` zero-checked reserved padding; `decode_vehicle_domain` maps `0..=2`.
- `crates/bbcrsf/src/rc_link.rs:116-275`, `ghst.rs:64-103`: `#52` keeps `RcMuxSnapshot` raw (`channels: [u16; 16]`) and projects `arm` (`4`) / `override_sw` (`5`) in base bank `Ch 5–8` (`4..8`) via `RcChannelMap::AETR_DEFAULT` in `to_crsf_input`.
- `crates/bbcore/src/mux.rs:73-112,363-620,842-883,1218-1748` & `mixer.rs:365-391,444-518`: `CommandMux` and `domain_actuator_config` cover rigid-body domains only.
- `firmware/bbpilot/src/main.rs:159-165,251`, `bsp/ark_h7.rs:1337-1394`, `bsp/lucid_h7.rs:127`: `main.rs` passes `DEFAULT_TRUNK_BAUD` to `spawn_companion_trunk` (already validating `921_600..=3_000_000`); `board.enforce_disarmed()` keeps outputs disarmed.
- `crates/bbnav/src/trunk.rs:55,102-270,811-1025`, `mavlink.rs:224-359`, `mcap_log.rs:55-245`, `crates/bbsim/src/{physics.rs:443-446,reflex_node.rs:163-245}`: `bbnav::trunk` already supports `--serial-port`, `--baud` (`921_600..=3_000_000`), and `FlowControl::Hardware`; exhaustive matches on `VehicleDomain`, `CompanionMode`, `McuFrame` exist in `bbnav` and `bbsim`.

## Goals / Non-Goals

- **Goals:** Bump `bbwire` to v6 with invariant-`96 B` 16-axis fixed-LE joint slabs (`<= 244 B` raw / `<= 256 B` COBS); add `BBPM` v2-compatible trunk baud provisioning (`921_600` / `3_000_000`) wired into `bbpilot` (`UART7`) while reusing existing `bbnav::trunk` serial builder/CLI; add `aux_posture_stand` projection; implement `#![no_std]` `JointBus` traits + single-owner-timed `LeggedPostureSupervisor`.
- **Non-Goals:** `bbdxl` (`#164`), `bbmoteus`, 4-bar knee Jacobian, `P1_KINEMATIC_STAND` stick trim (Gate-3 M4.2), `#90` wire `ArmRequest`, `MuJoCo` SITL bridge, new `bbnav` port/baud constants or allowlists, or lifting `board.enforce_disarmed()`.

## Decisions

### Decision 1: Wire v6 16-axis fixed-LE slab encoding (`crates/bbwire`)
- **Option A (Recommended) — Fixed `[u8; 32]` LE slabs inside `LeggedJointTargets` & `McuFrame::JointTelemetry`.**
  - *Mechanism:* `LeggedJointTargets` and `JointTelemetry` carry `active_mask: u16`, the three fixed LE slabs (`pos_le`/`vel_le`/`trq_le: [u8; 32]`, invariant `96 B`), and both 16-byte gain arrays (`kp_scale`/`kd_scale: [u8; 16]`, `0..=255 -> 0.0..=2.0x`). `JointTelemetry` also carries `uptime_us: u64`, `vbus_mv: [u16; 2]`, `temp_c: [i8; 16]`, and `fault: [u8; 16]`. Metadata varints may vary total frame length, while maximum raw payloads are `163 B` (`LeggedJointTargets`) and `180 B` (`JointTelemetry`), strictly `<= 244 B` (`<= 256 B` COBS) with native `serde` `[u8; 32]` derives. Quantizers: reject non-finite and out-of-range physical inputs (`|pos| > 2π`, `|vel| > 60`, `|trq| > 60`, `scale` outside `0..=2.0`); encode valid endpoints as `±32767` (`0`/`255` gains); decode `-32768` as negative full scale (`-2π`, `-60.0`), never below it. Include distinct gain bytes in the independent bitwise `CRC-32C` + COBS oracle.
  - *Cost / Blast radius:* Low; bumps `WIRE_PROTOCOL_VERSION = 6`, updates golden wire + endpoint tests and `bbnav`/`bbsim` enum matches.
  - *Forecloses:* Postcard varint compression on joint axes (traded for bounded `96 B` slabs).
  - *Adopter seam:* Callers use `bbwire` slab quantize/decode helpers; doing nothing fails compilation on `McuFrame`/`CompanionMode` matches and rejects Wire v5 (`UnsupportedVersion(5)`).
- **Option B — `postcard` `[i16; 16]` ZigZag varints or custom `[u8; 96]` serde visitor.**
  - *Cost / Blast radius:* Varints expand to `3 B/axis` past `±90°` (`144 B` vs `96 B`); `[u8; 96]` requires custom `serde::Visitor` boilerplate. Forecloses bounded `96 B` slabs or zero-boilerplate derives.

### Decision 2: `ParamBlock`-provisioned trunk baud (`crates/bbcore/src/param.rs`)
- **Option A (Recommended) — 1-byte `TrunkBaudProfile` at `BBPM` v2 byte `128`, reusing existing `bbnav::trunk` CLI/builder.**
  - *Mechanism:* `0x00 = Standard921k6` (`921_600` legacy default), `0x01 = HighSpeed3M` (`3_000_000`), `>= 2` rejected (`InvalidPayload`); bytes `129..240` stay zero-checked. Keeps `PARAM_SCHEMA_VERSION = 2` so all v1/v2 records (`0x00` at byte `128`) load as `921_600`. `vehicle_domain` extends `0..=4` (`3 = Biped`, `4 = Quadruped`, PWM `all_zero_safe()`). `bbpilot` wires `boot_params.active_params.trunk_baud.as_bps()` into `UART7`; `bbnav::trunk` adds zero new port/baud constants or allowlists and uses its existing serial builder, `FlowControl::Hardware`, CLI, and `bbwire::MAX_TRUNK_BAUD`.
  - *Cost / Blast radius:* Minimal (`~30` lines); zero Flash migration or CLI breakage.
  - *Forecloses:* Provisioning arbitrary uncharacterized intermediate bauds on STM32H7 `120 MHz` `APB1`.
  - *Adopter seam:* Unmodified Flash boots at `921_600`; legged benches provision `HighSpeed3M` and pass existing `--serial-port /dev/ttyAMA3` (or `/dev/ttyAMA2`) `--baud 3000000`.
- **Option B — Raw `u32` LE baud at bytes `128..132` (`0` sentinel = `921_600`) plus companion port/baud constants.**
  - *Cost / Blast radius:* Adds sentinel special-casing, uncharacterized fractional bauds, and redundant companion constants/allowlists duplicating existing CLI support.

### Decision 3: `aux_posture_stand` projection across `bbcrsf` and `bbcore`
- **Option A (Recommended) — Extend `RcChannelMap` (`Ch 7` / index `6` default in `4..8`) with mapped `RcMuxSnapshot` accessor and `to_crsf_input` projection.**
  - *Mechanism:* Keep `RcMuxSnapshot` raw-channel-only per `#52`; add distinct `aux_posture_stand` index (`6` in `4..8`) and threshold (`1500` in `993..=1811`) to `RcChannelMap`, expose `RcMuxSnapshot::aux_posture_stand(&self, map) -> bool` (failing closed to `false` on `link_quality == 0` even when the last channel sample was high), and project onto `bbcore::CrsfInput::aux_posture_stand`. Inherits `GHST` `0x10` (`Ch 5–8`) `150 ms` freshness with zero tracker edits.
  - *Cost / Blast radius:* Small (`RcChannelMap::new` callers updated; `AETR_DEFAULT` preserved).
  - *Forecloses:* Reading `aux_posture_stand` without an `RcChannelMap`.
  - *Adopter seam:* `CrsfInput` literal builders set `aux_posture_stand` (default `false`); `RcChannelMap::new` callers supply the 3rd switch channel/threshold.
- **Option B — Hardcode `pub aux_posture_stand: bool` field directly on `RcMuxSnapshot`.**
  - *Cost / Blast radius:* Contradicts `#52` board-neutral channel mapping and duplicates switch decoding outside `RcChannelMap`.

### Decision 4: Single-owner legged crouch timing, `P1` stand denial, and direct active-rail VBUS config (`crates/bbcore`)
- **Option A (Recommended) — Mux requests crouch; `LeggedPostureSupervisor` owns the single non-preemptible `700 ms` ramp, stand gate, and direct `(active_vbus_rails, vbus_cutoff_mv)` latch.**
  - *Mechanism:* Add `FailsafeAction::CrouchSafe` (no competing mux timer), `AutonomousAction::{LeggedJointTargets, BellyFlopPerch}`, and `#![no_std]` `bbcore::legged` (`JointBus` trait + `LeggedPostureSupervisor`). The mux requests crouch (`McuFailsafe`, `BellyFlopPerch`, `P1` without valid stand, or companion `Disarm`); `CommandMux` also exposes physical RC arm-low veto (`arm_switch_active == false`). Capture `q_meas` and `start_us` once on crouch entry. Repeated triggers, a recovered companion sending targets at `350 ms`, or a stand request cannot restart or cancel the descent. For each active joint before `700 ms` (`700_000 us`) command `q_start + s(t) × (Q_BELLY_REST − q_start)` (`s(t) = 0.5 * (1 - cos(pi * t / 700_000))`) with the configured high `kd` (`tau_ff = 0`). At `700 ms` command `TorqueOff` (`0 W`). Physical arm-low still cuts torque immediately in every phase (`0 W` same tick). Companion `Disarm` disarms `CommandMux` (`armed = false`, `seen_clean_disarm = false`) while the supervisor finishes its `700 ms` crouch, leaving the vehicle disarmed and requiring fresh arming before torque can resume. On `Biped`, `P1_KINEMATIC_STAND` is hard-disabled (any `P1` requests crouch -> `0 W`). On `Quadruped`, entering `P1` with `aux_posture_stand == true` and deflected sticks (`|roll|,|pitch|,|yaw| > 0.05`) denies stand entry and commands crouch (never holding prior joint targets); once entered with centered sticks, subsequent stick movement is ignored so `q_stand_neutral` holds steady (`// shortcut:` Gate-3 M4.2 trim). VBUS uses `active_vbus_rails: u8` (`1` or `2`) and explicit `vbus_cutoff_mv: u16` directly (no profile registry): split-rail uses `2` rails @ `15_300 mV`; single-rail `3S` requires an explicit cutoff and ignores the absent rail. VBUS faults latch across rebound until disarmed with all active rails `> vbus_cutoff_mv`. Legged pre-arm idle checks centered bipolar sticks (`|roll|,|pitch|,|yaw| <= 0.05`, permitting `0.5` throttle); `#85` override-off arming accepts `HoldPosition`/`BellyFlopPerch`/`Velocity(ZERO)` and rejects `LeggedJointTargets`.
  - *Cost / Blast radius:* Self-contained `bbcore::legged` + focused legged branches in `mux.rs`/`mixer.rs`; rigid-body domains unchanged.
  - *Forecloses:* Overlapping mux/supervisor timers, mid-crouch cancellation, unlatched VBUS rebound re-standing, and holding stale targets on denied `P1` stand.
  - *Adopter seam:* Gate-1 `DxlUartBus` (`#164`) and Gate-2 `MoteusCanBus` implement `JointBus` and feed `LeggedPostureSupervisor` with explicit `(active_vbus_rails, vbus_cutoff_mv)`; doing nothing keeps PWM `all_zero_safe()` and `TorqueOff`.
- **Option B — Duplicate `700 ms` timeouts in both `CommandMux` and supervisor, allow mid-crouch preemption, or hardcode `15_300 mV` across both rails for all domains.**
  - *Cost / Blast radius:* Creates split-brain timer races, drops robots on mid-descent preemption, leaves denied-stand targets ambiguous, and permanently trips healthy `3S 11.1 V` `Biped` packs.

## Risks / Trade-offs

- **No hardware execution yet:** `firmware/bbpilot/src/main.rs:251` keeps outputs disarmed and no physical `DxlUartBus`/`MoteusCanBus` is wired in `#163`; evidence is `modelled` and `compile-checked`.
- **Wire v5 -> v6 breaking bump:** Companion and MCU must deploy matching Wire v6 builds (caught pre-deserialize by `UnsupportedVersion(5)`).
- **`MAVLink` / `bbsim` rigid-body boundary:** `bbnav::mavlink` maps `Biped`/`Quadruped` to `MAV_TYPE_GENERIC` (`0`) with `0xB1` nibbles `3`/`4` and rejects GCS `DO_SET_MODE` into `LeggedJointTargets`; `bbsim` rigid-body `SitlVehicle` keeps legged domains stationary until Gate-1 M2.3 `MuJoCo` bridge.

## Migration Plan

1. Wait for proposal/design approval (`Approved-by:` or `Judged-by:`) and hold clearance.
2. Implement `bbwire` v6, `bbcore::param` + `bbcrsf` + `bbcore::{mux,mixer,legged}`, `bbpilot`, `bbnav`, and `bbsim` with independent-oracle tests and scoped `cargo mutants`; pass `task verify` + cross-provider review; archive and squash-merge. Rollback: `git revert`.

## Open Questions

1. **OPEN-Q-1 (Needs ruling — Recommended: Decision 1 Option A):** Confirm `LeggedJointTargets` and `JointTelemetry` both carry `active_mask`, the three `96 B` fixed LE slabs, and both 16-byte gain arrays (`JointTelemetry` max `180 B` raw), strict out-of-range/non-finite rejection, `±32767` endpoints, and `-32768 ->` negative full scale decode.
2. **OPEN-Q-2 (Needs ruling — Recommended: Decision 2 Option A):** Confirm 1-byte `TrunkBaudProfile` at `BBPM` v2 byte `128` (`PARAM_SCHEMA_VERSION = 2`) and reusing existing `bbnav::trunk` serial builder and CLI with zero new port/baud constants or allowlists.
3. **OPEN-Q-3 (Needs ruling — Recommended: Decision 3 Option A):** Confirm keeping `RcMuxSnapshot` raw-channel-only per `#52` with mapped `aux_posture_stand(&map)` accessor and `to_crsf_input` projection failing closed on link loss even when the last switch sample was high.
4. **OPEN-Q-4 (Needs ruling — Recommended: Decision 4 Option A):** Confirm single-owner `LeggedPostureSupervisor` `700 ms` non-preemptible crouch commanding `q_start + s(t) × (Q_BELLY_REST − q_start)` with configured high `kd` into `TorqueOff` at `700 ms`, immediate RC arm-low veto, companion `Disarm` requiring fresh arming, denied-stand crouch + post-entry stick ignore on `Quadruped`, `Biped` stand lockout, and direct `(active_vbus_rails, vbus_cutoff_mv)` VBUS latch.
