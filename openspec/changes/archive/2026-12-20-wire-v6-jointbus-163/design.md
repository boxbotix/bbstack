# Design: Wire v6 16-axis fixed-LE JointBus schema, 3 Mbps trunk baud, and fail-closed legged boundary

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

- **Goals:** Per owner Option R1 ruling on `## Round-limit read`: bump `bbwire` to v6 with invariant-`96 B` 16-axis fixed-LE joint slabs (`<= 244 B` raw / `<= 256 B` COBS); add `BBPM` v2-compatible trunk baud provisioning (`921_600` / `3_000_000`) and legged domain IDs (`3 = Biped`, `4 = Quadruped`, PWM `all_zero_safe()`) wired into `bbpilot` (`UART7`) while reusing existing `bbnav::trunk` serial builder/CLI and clearing `chunk_telemetry` on `JointTelemetry` uptime-regression boot invalidation; keep the fail-closed `aux_posture_stand` RC projection; enforce fail-closed legged domain disarm and reject both legged modes (`LeggedJointTargets`, `BellyFlopPerch`) on every domain in `CommandMux` and `bbnav::mavlink` `MAV_CMD_DO_SET_MODE`.
- **Non-Goals (transferred to `#164` per Option R1):** `bbcore::legged`, `JointBus` trait, `LeggedPostureSupervisor`, `FailsafeAction::CrouchSafe`, `bbdxl` (`#164`), `bbmoteus`, 4-bar knee Jacobian, `P1_KINEMATIC_STAND` stick trim (Gate-3 M4.2), `#90` wire `ArmRequest`, `MuJoCo` SITL bridge, new `bbnav` port/baud constants or allowlists, or lifting `board.enforce_disarmed()`.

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

### Decision 4: Fail-closed legged boundary in `#163` and transfer of posture supervisor to `#164` (Option R1)
- **Option R1 (Owner-selected) — Reject both legged modes on every domain, keep legged domains disarmed in `#163`, and move `JointBus` + `LeggedPostureSupervisor` + `CrouchSafe` whole to `#164`.**
  - *Mechanism:* In `crates/bbcore/src/mux.rs`, `CompanionIntent::from_wire` classifies both `CompanionMode::LeggedJointTargets(_)` and `CompanionMode::BellyFlopPerch` as `CompanionIntent::Invalid` on **every** domain before neutral-arming or authority selection (so rigid domains reject both on override-off RC arming and optional network arming, and launched rigid vehicles enter their existing domain `McuFailsafe` — `LevelDescent` / `SurfaceBrake` / `ZeroThrust` — rather than zeroing motors). `CommandMux` refuses RC and network arming whenever `domain` is `VehicleDomain::Biped` or `VehicleDomain::Quadruped` (emitting `armed == false`, `McuFailsafe(FailsafeAction::Disarm)`), and `mix_safe_envelope` / `domain_actuator_config` emit `DomainMixOutput::disarmed()` / `ActuatorConfig::all_zero_safe()`. No `crates/bbcore/src/legged.rs`, no `FailsafeAction::CrouchSafe`, no `LeggedManualControl`, no legged `SafeAutonomousDemand` variants, and no legged arming/launch/idle branches exist in `#163`. In `crates/bbnav/src/mavlink.rs`, `0xB1` `HEARTBEAT.custom_mode` encodes/decodes domains `0..=4` (`MAV_TYPE_GENERIC = 0` for legged) and modes `0..=5`, while `MAV_CMD_DO_SET_MODE (176)` denies both `LeggedJointTargets` and `BellyFlopPerch` on **every** domain (`MAV_RESULT_DENIED`, staged mode unchanged). In `crates/bbnav/src/trunk.rs`, `McuFrame::JointTelemetry` uptime regression clears `chunk_telemetry = None` alongside `invalidate_boot_session()` so prior-boot armed telemetry is never republished.
  - *Physical outcome (`.agents/rules/safety-path.md`):* Rigid-body vehicles behave identically to `origin/main` (plus rejecting two new unsupported wire variants through the existing invalid-command failsafe path). Provisioned `Biped` and `Quadruped` vehicles boot cleanly, emit all-zero PWM (`all_zero_safe()`), stay disarmed across all RC and network arm attempts, and never energize any actuator output in `#163`.
  - *Cost / Blast radius:* Removes `crates/bbcore/src/legged.rs` and all legged mux/mixer arming, launch, and crouch branches; zero rigid-body behavior change.
  - *Forecloses:* Closing M2.1's crouch reflex in `#163`; `#164` inherits the full `JointBus` + `LeggedPostureSupervisor` state-table design alongside the first real bus driver (`DxlUartBus`).
  - *Adopter seam:* A legged board provisioned today boots at `3_000_000` bps (`HighSpeed3M`) and exchanges Wire v6 `JointTelemetry`, while staying strictly disarmed until `#164` lands the `JointBus` trait and state-table posture supervisor.
- **Option R2 / R3 (Not selected — superseded by owner Option R1 ruling):** Keep `LeggedPostureSupervisor` inside `#163` before any `JointBus` implementor exists (see `## Round-limit read` below).

## Risks / Trade-offs

- **No hardware execution yet:** `firmware/bbpilot/src/main.rs:251` keeps outputs disarmed and no physical `DxlUartBus`/`MoteusCanBus` is wired in `#163`; evidence is `modelled` and `compile-checked`.
- **Wire v5 -> v6 breaking bump:** Companion and MCU must deploy matching Wire v6 builds (caught pre-deserialize by `UnsupportedVersion(5)`).
- **Deferred legged reflex (`#164`):** `Biped` and `Quadruped` remain strictly disarmed in `#163` and `docs/ROADMAP.md` M2.1/M2.2 records the Option R1 transfer to `#164`.
- **`MAVLink` / `bbsim` boundary:** `bbnav::mavlink` maps `Biped`/`Quadruped` to `MAV_TYPE_GENERIC` (`0`) with `0xB1` nibbles `3`/`4` and denies GCS `DO_SET_MODE` into `LeggedJointTargets` and `BellyFlopPerch` on every domain; `bbsim` rigid-body `SitlVehicle` keeps legged domains stationary until Gate-1 M2.3 `MuJoCo` bridge.

## Migration Plan

1. Wait for owner approval (`Approved-by:`) on the refreshed Option-R1 proposal digest and hold clearance.
2. Reshape `bbcore::{mux,mixer}` (removing `bbcore::legged` and `CrouchSafe`, keeping `Biped`/`Quadruped` strictly disarmed and rejecting both legged modes on every domain), update `bbnav::mavlink` (`DO_SET_MODE` denying both legged modes everywhere), verify `bbwire` v6 + `bbcore::param` + `bbcrsf` + `bbnav::trunk` (`JointTelemetry` boot-epoch `chunk_telemetry` clear) + `bbpilot` + canonical `openspec/specs/` + `docs/ROADMAP.md` with independent-oracle tests and scoped `cargo mutants`; pass `task verify` + cross-provider review; archive and squash-merge. Rollback: `git revert`.

## Open Questions

1. **OPEN-Q-1 (Needs approval — Recommended: Decision 1 Option A):** Confirm Wire v6 `LeggedJointTargets` (max `163 B` raw) and `JointTelemetry` (max `180 B` raw) both carry `active_mask`, the three `96 B` fixed LE slabs, and both 16-byte gain arrays, with strict out-of-range/non-finite rejection, `±32767` endpoints, `-32768 ->` negative full scale decode, and `bbnav::trunk` clearing `chunk_telemetry` on `JointTelemetry` uptime-regression boot invalidation.
2. **OPEN-Q-2 (Needs approval — Recommended: Decision 2 Option A):** Confirm 1-byte `TrunkBaudProfile` at `BBPM` v2 byte `128` (`PARAM_SCHEMA_VERSION = 2`), legged domain IDs `3 = Biped` / `4 = Quadruped` (`all_zero_safe()` PWM), `bbpilot` `UART7` wiring, and reusing existing `bbnav::trunk` serial builder and CLI with zero new port/baud constants or allowlists.
3. **OPEN-Q-3 (Needs approval — Recommended: Decision 3 Option A):** Confirm keeping `RcMuxSnapshot` raw-channel-only per `#52` with mapped `aux_posture_stand(&map)` accessor and `to_crsf_input` projection failing closed on link loss even when the last switch sample was high.
4. **OPEN-Q-4 (Needs approval — Recommended: Decision 4 Option R1):** Confirm rejecting both legged modes (`LeggedJointTargets`, `BellyFlopPerch`) on every domain in `CommandMux` and `MAV_CMD_DO_SET_MODE`, keeping `Biped` and `Quadruped` strictly disarmed (`McuFailsafe(Disarm)`) in `#163`, and transferring `bbcore::legged` (`JointBus`, `LeggedPostureSupervisor`, `CrouchSafe`) whole to `#164`.

## Round-limit read

Outside design read after three judge rulings of No on this change (PR #194 comments `7888658310`, `7889047547`, `7889854116`). It is not a review and rules on nothing. Reader: claude (`claude-fable-5-2`, high, host-reported). Implementer: gemini (`gemini-4-neon`, high). Reviewer and rejecting judges: codex (`gpt-6.3-astra`, high and medium). Read at head `b4cb024` against base `c47fb91`: those rulings, the approving ruling `7889130189`, the Round-1 record `7889657309` and audit `7889821987`, #163, this change, and the base-to-head diff. Every claim below was read from the cited lines; nothing was built, run or mutated.

### 1. Do the open findings share a mechanism?
Yes for ten of fourteen.
- **Shared (10):** ruling 1 Q4 (two ramp timers, denied-stand output, one voltage cutoff for both domains); ruling 2 Q4 (commanded motion unstated); ruling 3 (MCU ingress, `P1` re-entry, launch dwell); Round-1 findings 1–3.
- **Not shared (4):** wire layout wording (rulings 1–2 Q1), duplicate companion constants (ruling 1 Q2) and Round-1 finding 4 (boot epoch, fixed at `crates/bbnav/src/trunk.rs:1047-1050`). Ruling 3 reopened none of them.
- **The mechanism:** Decision 4 makes legged behaviour the product of two state machines and states that product as a list of cases instead of a table. In code the legged rules are branches inside the rigid-body mux (`crates/bbcore/src/mux.rs:130,473,592,606,935-951,1279,1362-1367,1380,1400,1497-1532,1654-1662,1707,1747,1814,1854`; `mixer.rs:378,457,494,504,516,544`) feeding a second machine with its own state (`legged.rs:326-333`) through a one-way `MuxOutput` (`legged.rs:450-457`). By hand count the supervisor alone has 4 phases × 9 command kinds × armed × arm-low × voltage latch × stand continuity × 2 domains = 1,152 cells, before the mux's arming and launch state; `design.md:51` names about a dozen.
- **Why each round found more:** that one sentence list is copied into `proposal.md:15,25`, `design.md:74`, `tasks.md:20-23` and `specs/crsf-mux/spec.md:11-17`, so every ruling rewrote a few cells in every copy. Ruling 3's first finding is two copies that diverged (`proposal.md:25` against `specs/mavlink-edge/spec.md:4`). Its other two are rules the Round-1 fix put in code (`legged.rs:458-459,497`; `mux.rs:1279-1282,1654-1658,1854-1856`) that never reached this file or the crsf-mux delta, both last edited at `e24ecb0`.
- **The list is still incomplete.** One cell this read found unstated: an armed, launched legged vehicle that loses the companion gets `CrouchSafe` with no disarm and no timer (`mux.rs:1812-1818`). After the supervisor reaches torque-off (`legged.rs:478-482`) the mux is still armed, so the next fresh targets energize the legs from rest (`mux.rs:1755-1758`, `legged.rs:543-571`). The companion `Disarm` path forbids exactly that (`legged.rs:986-1004`); no text or test says which is intended after a failsafe (`legged.rs:954-959` stops at `701 ms`).

### 2. Is that mechanism needed?
Not by anything that runs on this branch; only by #163's wording.
- **No caller.** `JointBus` has one implementor, a test mock (`legged.rs:803`). Outside `legged.rs`, `LeggedPostureSupervisor` and `rc_arm_low_veto` appear only in a re-export and doc comments (`lib.rs:21-26`; `mux.rs:578,598,1222-1226,1816`). The firmware change is baud only (`firmware/bbpilot/src/main.rs:148,156,196`) and outputs stay disarmed (`main.rs:253`); the mixer returns disarmed for legged domains (`mixer.rs:457`); `bbsim` does nothing for them (`crates/bbsim/src/physics.rs:447`).
- **No consumer inside the change either.** `LeggedManualControl` (`mux.rs:284-290,402-436`) is discarded at `mixer.rs:494`. The legged `SafeAutonomousDemand` variants (`mux.rs:653-654`) exist to be mapped to disarmed at `mixer.rs:515-518`. The legged arms at `mux.rs:592,606-608` cannot run: `mux.rs:1814` returns before their only callers at `mux.rs:1825,1827`. `git log -S` shows all but `timeout_us_for_domain` introduced by this branch (`1b2e782`).
- **Launch tracking.** On legged domains `has_launched` keeps one effect, the ten-second idle disarm at `mux.rs:1880`; its other uses are skipped at `mux.rs:1500,1532,1747`. Round-1 finding 3 and ruling 3's dwell rule exist to keep that one effect right.
- **What does need it:** #163's fourth Definition-of-Done bullet and `docs/ROADMAP.md` M2.1 name the supervisor. Every ruling since ruling 2 calls Decisions 1–3 sound. Decisions 1 and 2 have consumers (`crates/bbnav/src/trunk.rs:1039-1053`; `firmware/bbpilot/src/main.rs:156`). Decision 3's projected switch is read only by Decision 4 (`legged.rs:495`; `mux.rs:1380-1382`).

### 3. What is the simplest design that is never worse than the base branch?
- **Option R1 (Recommended) — split at the seam that has a caller.** #163 keeps Decisions 1–2 and the legged domain IDs; Decision 3 either stays as a fail-closed switch nothing reads yet or moves with Decision 4. In the mux both legged modes are invalid on every domain and a legged domain never arms: no `legged.rs`, no `CrouchSafe`, no legged arming, launch or idle branches. Decision 4 moves whole to the change that adds the first `JointBus` implementor (#164), where a bus or simulator can exercise it and its state table is the design's subject.
  - *Never worse than base:* rigid paths are the base mux plus two wire variants that take the existing invalid-command path (`mux.rs:1760-1765`). A legged domain gives the base's physical outcome, no outputs: base rejects the domain at load (`c47fb91:crates/bbcore/src/param.rs:208`); R1 loads it and stays disarmed with all-zero PWM (`mixer.rs:378-380`).
  - *Cost / blast radius:* removes `legged.rs` (about 1,740 lines) and the mux sites listed in § 1; the MAVLink edge denies both legged modes everywhere. Round-1 findings 1–3 and ruling 3's three wordings have nothing left to apply to.
  - *Forecloses:* closing M2.1's crouch reflex with #163; #164 inherits the reflex design.
  - *Adopter seam:* a legged vehicle provisioned today boots disarmed and stays so; whoever adds a bus driver brings the reflex change first.
- **Option R2 — keep the reflex here, restated as one table.** Replace the sentence list with one transition table in this file (state × input → joint output, next state, armed) that the spec scenario and tests cite by row and the other files reference instead of copying. Take legged domains out of launch tracking and give idle disarm one legged rule.
  - *Never worse than base:* only while every legged branch stays domain-guarded and the rigid regression tests are unchanged; legged output stays unreachable on hardware.
  - *Cost / blast radius:* rework of the mux legged branches plus the table; at least a fourth ruling and Round 2. *Forecloses:* nothing on schedule, but fixes the damping and timing law before any bus exists to measure it. *Adopter seam:* #164 implements `JointBus` and calls the supervisor each tick.
- **Option R3 — continue as is.** Apply ruling 3's three wordings to the proposal, this file and the crsf-mux delta, then re-judge; the code at `b4cb024` already claims them. Smallest edit now. The mechanism is unchanged, so the next unstated cell (§ 1, last bullet) reopens the hold after the next review round. *Forecloses / seam:* as Decision 4 Option A.

**Needs owner ruling:**
1. R1, R2 or R3 (recommended: R1). R1 changes #163's Definition of Done and `docs/ROADMAP.md` M2.1, which only the owner can change. Under R1, also whether Decision 3 stays (recommended: stays; it changes no vehicle behaviour without a reader and removing it is churn).
2. Under R2 or R3: after a failsafe crouch has finished, may a returning companion resume torque without a new arm cycle? (Recommended: no, matching companion `Disarm`.)
3. Under R2 or R3: a legged vehicle that perches from rest disarms after ten idle seconds, but one that perches after walking stays armed without limit, because the idle disarm applies only before launch (`mux.rs:1840-1841,1880`). Which is intended? (Recommended: disarm in both, the base rule; it needs no new state.)

Not checked: no test, build, mutation or hardware run; the audit's claimed Round-1 fixes were read at the cited lines only. Residual risk: the 1,152 figure is a hand count of supervisor inputs, and other unstated cells may exist beyond the one named.
