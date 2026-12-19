# Design: Wire v6 16-axis fixed-LE JointBus schema, 3 Mbps trunk baud, and legged P1 crouch-safe mux

## Context

Inventory opened this session (`origin/main` at `70d9307`; `#52`, `#85`, `#31`, `#32`, `#41`, `docs/ARCHITECTURE.md` §§4–5):

- `crates/bbwire/src/lib.rs:58,100-198`, `frame.rs:18-27`, `build_support.rs:171-257`: `WIRE_PROTOCOL_VERSION = 5`, `MAX_RAW_PAYLOAD_LEN = 244`, `MAX_WIRE_FRAME_LEN = 256`; `VehicleDomain` has `Quadcopter`/`Rover`/`SurfaceBoat`; `CompanionMode` has `Disarmed`/`TeleopVelocity`/`AutonomousVelocity`/`HoldPosition`; `McuFrame` has `Telemetry`/`Pong`/`Hello`. `build.rs` hashes `// BEGIN_WIRE_SCHEMA .. // END_WIRE_SCHEMA`.
- `crates/bbwire/src/trunk.rs:21-29`: `DEFAULT_TRUNK_BAUD = 921_600`, `MIN_TRUNK_BAUD = 921_600`, `MAX_TRUNK_BAUD = 3_000_000`, `is_valid_trunk_baud`.
- `crates/bbcore/src/param.rs:155-268,1674-1680`: `ParamBlock` `BBPM` v2 (`240 B` payload) checks `vehicle_domain <= 2` and leaves bytes `128..240` (`112 B`) zero-checked reserved padding; `decode_vehicle_domain` maps `0..=2`.
- `crates/bbcrsf/src/rc_link.rs:116-275`, `ghst.rs:64-103`: `#52` keeps `RcMuxSnapshot` raw (`channels: [u16; 16]`) and projects `arm` (`4`) / `override_sw` (`5`) in base bank `Ch 5–8` (`4..8`) through `RcChannelMap::AETR_DEFAULT` in `RcMuxSnapshot::to_crsf_input(&RcChannelMap) -> bbcore::CrsfInput`.
- `crates/bbcore/src/mux.rs:73-112,363-620,842-883,1218-1748` & `mixer.rs:365-391,444-518`: `CommandMux` models `Quadcopter`/`Rover`/`SurfaceBoat` only; `FailsafeAction` has `Disarm`/`LevelDescent`/`SurfaceBrake`/`ZeroThrust`; `domain_actuator_config` configures 9 PWM channels.
- `firmware/bbpilot/src/main.rs:159-165,251`, `bsp/ark_h7.rs:1337-1394`, `bsp/lucid_h7.rs:127`: `main.rs` passes hardcoded `DEFAULT_TRUNK_BAUD` to `spawn_companion_trunk` (which already validates `921_600..=3_000_000`); `board.enforce_disarmed()` keeps outputs disarmed.
- `crates/bbnav/src/trunk.rs:55,102-270,811-1025`, `mavlink.rs:224-359`, `mcap_log.rs:55-245`, `crates/bbsim/src/{physics.rs:443-446,reflex_node.rs:163-245}`: `bbnav::trunk` defaults to `/dev/ttyAMA3` @ `921_600` (`8N1`, `FlowControl::Hardware`) and accepts `--serial-port /dev/ttyAMA2 --baud 3000000`; exhaustive matches on `VehicleDomain`, `CompanionMode`, and `McuFrame` exist in `bbnav` and `bbsim`.

## Goals / Non-Goals

- **Goals:** Bump `bbwire` to v6 with invariant-size 16-axis fixed-LE `LeggedJointTargets`, `BellyFlopPerch`, and `McuFrame::JointTelemetry` (`<= 244 B` raw / `<= 256 B` COBS); add `BBPM` v2-compatible trunk baud provisioning (`921_600` / `3_000_000`) wired into `bbpilot` (`UART7`) and `bbnav::trunk` (`/dev/ttyAMA3` or `/dev/ttyAMA2` w/ `CTS`/`RTS`); add `aux_posture_stand` projection; implement `#![no_std]` `JointBus` traits + `LeggedPostureSupervisor` (`P1_CROUCH_SAFE` `700 ms` cosine ramp -> `0 W`, split-rail VBUS latch, `Biped` hard-disabled `P1_KINEMATIC_STAND`, immediate RC arm-low veto).
- **Non-Goals:** `bbdxl` (`#164`), `bbmoteus`, 4-bar knee Jacobian, `P1_KINEMATIC_STAND` stick trim (Gate-3 M4.2), `#90` wire `ArmRequest`, `MuJoCo` SITL bridge, or lifting `board.enforce_disarmed()`.

## Decisions

### Decision 1: Wire v6 16-axis fixed-LE slab encoding (`crates/bbwire`)
- **Option A (Recommended) — Fixed `[u8; 32]` LE slabs inside `LeggedJointTargets` & `McuFrame::JointTelemetry`.**
  - *Mechanism:* Store `pos_le: [u8; 32]`, `vel_le: [u8; 32]`, `trq_le: [u8; 32]` (`96 B` invariant), `kp_scale`/`kd_scale: [u8; 16]` (`0..=255 -> 0.0..=2.0x`), `active_mask: u16`; `JointTelemetry` adds `uptime_us: u64`, `vbus_mv: [u16; 2]`, `temp_c: [i8; 16]`, `fault: [u8; 16]`. Symmetric `32_767`-LSB quantization (`±2π rad`, `±60 rad/s`, `±60 N·m`) returns `None` on non-finite floats. Worst-case raw payloads: `163 B` (`LeggedJointTargets`) and `148 B` (`JointTelemetry`), strictly `<= 244 B` (`<= 256 B` COBS) across `i16::MIN..=i16::MAX` using native `serde` `[u8; 32]` derives (zero custom serde, zero deps).
  - *Cost / Blast radius:* Low; updates `WIRE_PROTOCOL_VERSION = 6`, golden wire tests, and `bbnav`/`bbsim` enum matches.
  - *Forecloses:* Postcard varint compression for small angles (traded for constant wire size and jitter-free framing).
  - *Adopter seam:* Callers use `bbwire` encode/decode helpers (`from_axes` / `to_axes`); doing nothing fails at compile time on `McuFrame`/`CompanionMode` matches and at runtime on Wire v5 (`UnsupportedVersion(5)`).
- **Option B — `postcard` `[i16; 16]` ZigZag varints or custom `[u8; 96]` serde visitor.**
  - *Cost / Blast radius:* Varints expand to `3 B/axis` past `±90°` (`144 B` vs `96 B`, variable frame size); `[u8; 96]` adds custom `serde::Visitor` boilerplate since `serde` array derives stop at `32`. Forecloses deterministic fixed-size framing (varints) or simple derive maintenance (`[u8; 96]`). Adopter seam: same wire break, higher framing risk or code size.

### Decision 2: `ParamBlock`-provisioned trunk baud (`crates/bbcore/src/param.rs`)
- **Option A (Recommended) — 1-byte `TrunkBaudProfile` at `BBPM` v2 payload byte `128`.**
  - *Mechanism:* `0x00 = Standard921k6` (`921_600` default), `0x01 = HighSpeed3M` (`3_000_000`), `>= 2` fails closed (`InvalidPayload`); bytes `129..240` stay zero-checked. Keeps `PARAM_SCHEMA_VERSION = 2` so every existing v1/v2 Flash record (`0x00` at byte `128`) decodes cleanly as `921_600`. `ParamBlock::vehicle_domain` extends `0..=4` (`3 = Biped`, `4 = Quadruped`, PWM `all_zero_safe()`). `bbpilot` wires `boot_params.active_params.trunk_baud.as_bps()` into `UART7`; `bbnav::trunk` validates `/dev/ttyAMA3` and `/dev/ttyAMA2` (`ALT_SERIAL_PORT`) with `CTS`/`RTS` at `921_600` and `3_000_000` (`HIGH_SPEED_TRUNK_BAUD`).
  - *Cost / Blast radius:* Minimal (`~30` lines); zero Flash migration.
  - *Forecloses:* Provisioning arbitrary uncharacterized intermediate bauds with fractional STM32H7 `120 MHz` `APB1` clock error.
  - *Adopter seam:* Unmodified Flash boots at `921_600`; legged benches provision `HighSpeed3M` + `--baud 3000000` (`--serial-port /dev/ttyAMA3` or `/dev/ttyAMA2`).
- **Option B — Raw `u32` LE baud at bytes `128..132` (`0` sentinel = `921_600`).**
  - *Cost / Blast radius:* Adds sentinel special-casing and allows uncharacterized intermediate bauds; forecloses enum exhaustiveness on tested STM32H7/CM5 clock dividers. Adopter seam: callers must remember `0` means `921_600`.

### Decision 3: `aux_posture_stand` projection across `bbcrsf` and `bbcore`
- **Option A (Recommended) — Extend `RcChannelMap` (`Ch 7` / index `6` default in `4..8`) and project onto `bbcore::CrsfInput::aux_posture_stand`.**
  - *Mechanism:* Keep `RcMuxSnapshot` raw-channel-only per `#52`; add distinct `aux_posture_stand` index (`6` default in `4..8`) and threshold (`1500` in `993..=1811`) to `RcChannelMap`, expose `RcMuxSnapshot::aux_posture_stand(&self, map: &RcChannelMap) -> bool`, and project `aux_posture_stand` in `to_crsf_input` (failing closed to `false` when `link_quality == 0`). Inherits `GHST` `0x10` (`Ch 5–8`) `150 ms` freshness with zero tracker edits.
  - *Cost / Blast radius:* Small (`RcChannelMap::new` callers updated; `AETR_DEFAULT` unchanged for default callers).
  - *Forecloses:* Reading `aux_posture_stand` without an `RcChannelMap`.
  - *Adopter seam:* Callers passing `CrsfInput` literals set `aux_posture_stand` (default `false`); `RcChannelMap::new` callers supply the 3rd switch channel/threshold.
- **Option B — Add hardcoded `pub aux_posture_stand: bool` field directly to `RcMuxSnapshot`.**
  - *Cost / Blast radius:* Hardcodes Ch 7 / `1500` in `CrsfLinkTracker` and `from_ghst`, contradicting `#52`'s board-neutral `RcChannelMap` contract. Forecloses remapping the posture switch without changing `bbcrsf`.

### Decision 4: Legged `CommandMux` `CrouchSafe`, split-rail VBUS latch, and `LeggedPostureSupervisor` (`crates/bbcore`)
- **Option A (Recommended) — Immediate RC hard veto, unconditional armed `700 ms` `P1_CROUCH_SAFE` -> `0 W`, latched per-profile split-rail VBUS cutoff, and `Biped` hard-disabled `P1_KINEMATIC_STAND`.**
  - *Mechanism:* Add `FailsafeAction::CrouchSafe` (`700_000 us`), `AutonomousAction::{LeggedJointTargets, BellyFlopPerch}`, and pure `#![no_std]` `bbcore::legged` (`JointBus` trait + `LeggedPostureSupervisor`). Physical RC `arm_switch_active == false` cuts immediately to `TorqueOff` (`0 W`, zero ramp). Armed `McuFailsafe` (any time after arming, not gated by `500 ms` launch dwell), armed companion `Disarm`, `BellyFlopPerch`, split-rail under-voltage (`vbus_mv[i] <= vbus_cutoff_mv` across active rails: default `2` rails @ `15_300 mV` for `Quadruped`, configurable `1`-rail profile for `3S 11.1 V` `PhoneBot` `Biped`), or `P1` with `!aux_posture_stand` execute the `700 ms` cosine ramp `s(t) = 0.5 * (1 - cos(pi * t / T))` from captured `q_meas` to `q_belly_rest` with high `kd` (`tau_ff = 0`), ending in `0 W` `TorqueOff`. VBUS faults latch until disarmed with healthy VBUS (preventing unload-rebound oscillation). `P1_KINEMATIC_STAND` is hard-disabled on `Biped` (every `P1` runs `P1_CROUCH_SAFE -> 0 W`) and gated on centered sticks (`|roll|,|pitch|,|yaw| <= 0.05`) on `Quadruped` (`// shortcut:` stick trim deferred to M4.2). Legged pre-arm idle checks centered bipolar sticks (`|roll|,|pitch|,|yaw| <= 0.05`, allowing spring-centered `0.5` throttle); `#85` override-off arming accepts `HoldPosition`, `BellyFlopPerch`, or `Velocity(ZERO)` and rejects `LeggedJointTargets`.
  - *Cost / Blast radius:* Self-contained `bbcore::legged` module + focused legged branches in `mux.rs`/`mixer.rs`; rigid-body `Quadcopter`/`Rover`/`SurfaceBoat` behavior unchanged.
  - *Forecloses:* Unlatched auto-stand after VBUS sag or sub-500ms instant drop on companion crash.
  - *Adopter seam:* Gate-1 `DxlUartBus` (`#164`) and Gate-2 `MoteusCanBus` implement `bbcore::legged::JointBus` and feed `LeggedPostureSupervisor`; doing nothing keeps PWM `all_zero_safe()` and `TorqueOff`.
- **Option B — Gate legged `CrouchSafe` on `500 ms` `has_launched`, hardcode `<= 15_300 mV` on both rails for all legged domains, and auto-clear VBUS on rebound.**
  - *Cost / Blast radius:* Permanently trips `3S 11.1 V` `PhoneBot` Biped (`11.1 V <= 15.3 V`), drops newly-standing robots on sub-500ms faults, and causes unload-rebound stand/squat oscillation.

## Risks / Trade-offs

- **No hardware execution yet:** `firmware/bbpilot/src/main.rs:251` keeps outputs disarmed and no physical `DxlUartBus`/`MoteusCanBus` is attached in `#163`; evidence is `modelled` (unit + oracle + mutation tests) and `compile-checked`.
- **Wire v5 -> v6 breaking bump:** Companion and MCU must deploy matching Wire v6 builds (caught pre-deserialize by `UnsupportedVersion(5)`).
- **`MAVLink` / `bbsim` rigid-body boundary:** `bbnav::mavlink` maps `Biped`/`Quadruped` to `MAV_TYPE_GENERIC` (`0`) with `0xB1` domain nibbles `3`/`4` and rejects GCS `DO_SET_MODE` into `LeggedJointTargets`; `bbsim` rigid-body `SitlVehicle` keeps legged domains stationary until Gate-1 M2.3 `MuJoCo` bridge.

## Migration Plan

1. Approve proposal/design (`Approved-by:` or `Judged-by:`) and clear Task 1.1.
2. Implement `bbwire` v6, `bbcore::param` + `bbcrsf` + `bbcore::{mux,mixer,legged}`, `bbpilot`, `bbnav`, and `bbsim` with independent-oracle tests and scoped `cargo mutants`; pass `task verify` + cross-provider review; archive and squash-merge. Rollback: `git revert`.

## Open Questions

1. **OPEN-Q-1 (Needs ruling — Recommended: Decision 1 Option A):** Confirm fixed `[u8; 32]` LE slabs (`pos_le`/`vel_le`/`trq_le`) + `[u8; 16]` gain scales and symmetric `32_767`-LSB quantization rejecting non-finite floats in `bbwire` v6.
2. **OPEN-Q-2 (Needs ruling — Recommended: Decision 2 Option A):** Confirm 1-byte `TrunkBaudProfile` (`0x00 = 921_600`, `0x01 = 3_000_000`) at `BBPM` v2 byte `128` preserving `PARAM_SCHEMA_VERSION = 2`.
3. **OPEN-Q-3 (Needs ruling — Recommended: Decision 3 Option A):** Confirm keeping `RcMuxSnapshot` raw-channel-only per `#52` and projecting `aux_posture_stand` (`Ch 7` default) via `RcChannelMap` onto `bbcore::CrsfInput`.
4. **OPEN-Q-4 (Needs ruling — Recommended: Decision 4 Option A):** Confirm unconditional armed `700 ms` `P1_CROUCH_SAFE` -> `0 W` (with immediate RC arm-low hard veto), latched per-profile split-rail VBUS cutoff (`2`-rail `15_300 mV` default on `Quadruped`, configurable `1`-rail `3S` profile for `PhoneBot` `Biped`), and `Biped` hard-disabled `P1_KINEMATIC_STAND`.
