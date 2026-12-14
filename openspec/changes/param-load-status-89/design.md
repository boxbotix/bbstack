# Design: Report boot parameter load status on the wire and inhibit arming on load failure

## Context

- `crates/bbcore/src/param.rs:187-199`: `ParamBlock::ark_fpv_default()` sets `vehicle_domain: 0`, `rc_receiver_mode: RcReceiverMode::Auto`, `rc_policy: RcPolicy::Required`. `param.rs:2056-2062`: `decode_vehicle_domain` maps `1 -> Rover`, `2 -> SurfaceBoat`, `_ -> Quadcopter`.
- `crates/bbcore/src/param.rs:2066-2146`: `BootParamStatus` has four variants (`Loaded { .. }`, `UnsupportedNewerVersion { .. }`, `CorruptUnrecovered`, `FlashReadFailed`). On all three failure variants, `BootParamState::load_ecc` holds `actuator_config = ActuatorConfig::all_zero_safe()` but sets `active_params = *fallback_defaults` (`vehicle_domain = 0`).
- `firmware/bbpilot/src/bsp/ark_h7.rs:70-104`: Bank 2 base is `0x0810_0000`; `PARAM_SECTOR_A_OFFSET = 0x000C_0000` and `PARAM_SECTOR_B_OFFSET = 0x000E_0000` (`128 KB` each, `0x081C_0000..0x0820_0000`). `ark_h7.rs:1254-1290` logs `BootParamStatus` only via `defmt::warn!`; `ark_h7.rs:1725-1733` exposes `params()` and `param_generation()` but not `boot_state`. `firmware/bbpilot/src/bsp/lucid_h7.rs:29-58,197-215` holds stub `ParamBlock::ark_fpv_default()` with no `BootParamState`.
- `firmware/bbpilot/src/main.rs:169-170,231,240-253`: constructs `CommandMux::with_rc_policy(decode_vehicle_domain(board.params().vehicle_domain), board.params().rc_policy)` and publishes `McuTelemetry { domain, .. }` at 250 Hz without param status. Physical outputs currently stay disarmed (`board.enforce_disarmed()` at `:231`).
- `crates/bbwire/src/lib.rs:64,108-213`: `WIRE_PROTOCOL_VERSION = 3`; `McuTelemetry` has `domain: VehicleDomain` and no `param_status`. `crates/bbwire/build_support.rs:170-284` hashes `// BEGIN_WIRE_SCHEMA .. // END_WIRE_SCHEMA`. `openspec/specs/wire-link/spec.md:66` pins stale Wire v3 hash `0xc35071fb` (#81 F9).
- `crates/bbcore/src/mux.rs:502-511,861-966,1154-1337,1406-1620`: `CommandMux` unconditionally stores `domain: VehicleDomain` and `rc_policy: RcPolicy`; neither `update_crsf` nor `request_network_arm` checks param load health. Only 7 test lines (`mux.rs:2998-3148`) call `CommandMux::domain()`.
- `crates/bbnav/src/trunk.rs:272-302,946-1013` and `crates/bbnav/src/main.rs:160-189` surface `McuTelemetry` in `TrunkHealthSnapshot` and CLI output; `crates/bbnav/src/mcap_log.rs:95-160,478-622` flattens `McuTelemetry` into JSON/MCAP and records `vehicle.domain`; `crates/bbnav/src/mavlink.rs:2352-2448,2911-2919` consumes `input.telemetry.domain` under the `0xB1` nibble contract (`openspec/specs/mavlink-edge/spec.md:7`); `crates/bbnav/src/sitl.rs:613-649` reads `telemetry.domain` for `ground_contact`.
- `git log -S save_params_if_changed`: added in `f411c26` and updated in `f00c8d1` (`ark_h7.rs:1794`, `lucid_h7.rs:109`), with zero production callers in `main.rs` (#81 F7). `docs/hardware/bench-wiring.md:409-413` documents `probe-rs` flashing (`--chip STM32H743IIKx`) and `docs/BOOTSTRAP.md:28,36` describes Bank 2 and `DEBUG` SWD, with no recovery steps. `probe-rs 0.32.0` provides `probe-rs erase --chip STM32H743IIKx`.

## Goals / Non-Goals

- **Goals:** Distinguish every `BootParamStatus` failure state from `Loaded` in `McuTelemetry` (with a `WIRE_PROTOCOL_VERSION` bump to `4`), report unknown domain (`None`) on load failure, refuse RC and network arming and hold `McuFailsafe(Disarm)` in every failure state, and document Bank 2 SWD recovery in bench docs.
- **Non-Goals:** Changing the cross-repo `0xB1` MAVLink custom-mode nibble (`boxbotix/bbops`), adding companion-trunk param writes (forbidden by `#31`), wiring `save_params_if_changed` into firmware, or lifting `board.enforce_disarmed()` (`main.rs:231`).

## Decisions

### Decision 1: Carry boot param status via a 4-variant unit enum in `McuTelemetry` and bump `WIRE_PROTOCOL_VERSION` to `4`

- **Option A (Recommended): Add `pub enum ParamLoadStatus { Loaded, UnsupportedNewerVersion, CorruptUnrecovered, FlashReadFailed }` and `pub param_status: ParamLoadStatus` to `McuTelemetry`, bump `WIRE_PROTOCOL_VERSION` from `3` to `4`, and refresh `openspec/specs/wire-link/spec.md` to Wire v4 + its computed `WIRE_SCHEMA_HASH` (#81 F9).**
  - *Cost:* +1 byte on each 250 Hz `McuTelemetry` frame (~97 B worst-case vs `MAX_RAW_PAYLOAD_LEN = 244` B); updates `McuTelemetry` literals across `bbwire`, `bbcore`, `bbnav`, `bbsim`, `bbpilot`, plus `McuTelemetryRecord` (`mcap_log.rs`) and `TrunkHealthSnapshot` / `bbnav trunk` CLI (`trunk.rs`, `main.rs`).
  - *Blast radius:* Wire-breaking bump so mixed v3/v4 peers fail pre-deserialize as `UnsupportedVersion(3)` rather than `SchemaMismatch`.
  - *Forecloses:* Streaming static-per-boot storage metadata (`version`, `generation`, `formatted_fresh`, `corrupt_slots_skipped`) at 250 Hz (already logged in boot `defmt`).
- **Option B: Mirror full `BootParamStatus` payload fields (`version: u16`, `generation: u32`, `formatted_fresh: bool`, `corrupt_slots_skipped: u32`) in `McuTelemetry`.**
  - *Cost:* Up to +12 bytes per 250 Hz frame and 5 extra flattened fields in `McuTelemetryRecord` / `TrunkHealthSnapshot`.
  - *Blast radius:* Couples `bbwire` and MCAP schemas to `bbcore::param` Flash cursor internals.
  - *Forecloses:* Keeping `bbwire` telemetry minimal and storage-layout independent.
- **Adopter seam:** Every `McuTelemetry` producer must pass `param_status` and `domain`; `main.rs` derives both from `CommandMux::from_boot_params(board.boot_param_state())` so firmware cannot hardcode `Loaded`. If a companion binary is not rebuilt alongside firmware, `bbwire` rejects it with `UnsupportedVersion(3)`.

### Decision 2: Report unknown vehicle domain as `McuTelemetry.domain: Option<VehicleDomain>`

- **Option A (Recommended): Change `McuTelemetry.domain` from `VehicleDomain` to `Option<VehicleDomain>` (`Some(domain)` when `Loaded`, `None` in every failure state), leaving `VehicleDomain` as a 3-variant enum of known physical domains.**
  - *Cost:* +1 byte when `Some`, 0 extra when `None`; compiler checks every `McuTelemetry.domain` reader (`mcap_log.rs` -> `Option<DomainRecord>` and omits `vehicle.domain` metadata until `Some`; `trunk.rs`/`main.rs` -> `mcu_domain` + `mcu_param_status`; `sitl.rs` -> `GroundContact::Unknown` on `None`; `mavlink.rs` -> updates `self.domain` only on `Some(d)` and emits `MAV_STATE_CRITICAL` plus a `#253 STATUSTEXT` warning on `param_status != Loaded`).
  - *Blast radius:* Zero dead `Unknown` match arms in `bbcore::mixer`, `bbsim::physics`, or the cross-repo `0xB1` MAVLink custom-mode nibble (`openspec/specs/mavlink-edge/spec.md:7`).
  - *Forecloses:* Encoding `Unknown` inside the `0xB1` MAVLink `HEARTBEAT` domain nibble without a coordinated `bbops` update.
- **Option B: Add `VehicleDomain::Unknown` to `bbwire::VehicleDomain`.**
  - *Cost:* Invasive match-arm churn across `mixer.rs`, `mux.rs`, `physics.rs`, `reflex_node.rs`, `sitl.rs`, `mcap_log.rs`, and `mavlink.rs`, plus a cross-repo `0xB1` nibble/`MAV_TYPE_GENERIC` change in `boxbotix/bbops`.
  - *Blast radius:* Weakens `VehicleDomain` everywhere from a valid physical domain to a fallible type.
  - *Forecloses:* Type-level domain validity in mixers, physics, and SITL configuration.
- **Adopter seam:** Consumers of `McuTelemetry.domain` must handle `None` explicitly and never substitute `Quadcopter`. A MAVLink GCS reading only `HEARTBEAT.type` without checking `system_status` (`MAV_STATE_CRITICAL`), `STATUSTEXT`, or trunk telemetry still sees the adapter's startup domain while the vehicle stays disarmed.

### Decision 3: Make unloaded parameter state explicit inside `CommandMux`, inhibiting arming and locking `McuFailsafe(Disarm)`

- **Option A (Recommended): Replace separate `domain`/`rc_policy` fields in `CommandMux` with internal `MuxParamState::{Loaded { domain, rc_policy }, Unloaded(ParamLoadFailure)}` (a 3-variant non-`Loaded` enum so `Unloaded(Loaded)` is unrepresentable), add `CommandMux::from_boot_params(&BootParamState)`, `CommandMux::apply_boot_params(&mut self, &BootParamState)`, `param_status(&self) -> ParamLoadStatus`, and return `Option<VehicleDomain>` from `domain(&self)`. `reset` preserves `MuxParamState`, and `set_domain`/`set_rc_policy` never clear `Unloaded`. When `Unloaded`: `update_crsf` refuses arming and keeps `seen_clean_disarm = false`; `request_network_arm` returns `Err(NetworkArmReject::ParamsNotLoaded(status))` first (before `rc_policy` or sequence mutation); `update_companion_command` sets neither `seen_companion_disarm` nor launch demand; `step` unconditionally returns `MuxOutput { armed: false, has_launched: false, command: MuxCommand::McuFailsafe(FailsafeAction::Disarm) }`.**
  - *Cost:* Localized to `mux.rs`, `param.rs` (`BootParamStatus::to_wire`), `bsp/{ark_h7,lucid_h7}.rs` (`boot_param_state()`), `main.rs`, and 7 `mux.domain()` test assertions.
  - *Blast radius:* Structurally eliminates any fallback `Quadcopter` domain inside `CommandMux` and makes the `BootParamState -> CommandMux` firmware wiring host-testable in `bbcore`. Existing `new`/`for_domain`/`with_rc_policy` construct `Loaded`.
  - *Forecloses:* Observing disarmed `DirectCrsfOverride`/`CompanionAutonomous` authority on a board whose param store failed to load.
- **Option B: Keep `domain: VehicleDomain` (Quadcopter fallback) plus an arming-inhibit flag that blocks only `self.armed = true` while allowing disarmed P1/P2/P3 authority.**
  - *Cost:* Keeps `mux.domain() -> VehicleDomain` unchanged.
  - *Blast radius:* Retains a fabricated `Quadcopter` inside `CommandMux`, runs quad stick idle checks on unknown airframes, reports non-failsafe authorities while faulted, and splits domain truth between `CommandMux` and `main.rs`.
  - *Forecloses:* Compile-time guarantee that `CommandMux` never uses a fallback domain on load failure.
- **Adopter seam:** `firmware/bbpilot/src/main.rs` constructs `CommandMux` solely via `CommandMux::from_boot_params(board.boot_param_state())` and reads `mux.domain()` / `mux.param_status()` for telemetry. Future param-save callers must call `mux.apply_boot_params(board.boot_param_state())` after recovery; doing nothing keeps arming inhibited.

### Decision 4: Document SWD erase + reflash recovery for corrupt Bank 2 storage in bench docs (#81 F7)

- **Option A (Recommended): Add a Bank 2 parameter-store recovery procedure to `docs/hardware/bench-wiring.md` (and link it from `docs/BOOTSTRAP.md`) explaining how to read `mcu_param_status` / boot `defmt`, recover `CorruptUnrecovered` (or permanent Bank 2 ECC `FlashReadFailed`) via `probe-rs erase --chip STM32H743IIKx` (erasing Bank 1 and Bank 2 Sectors 6–7 `0x081C_0000..0x0820_0000`) + reflashing `bbpilot` so first-boot formats blank Bank 2 cleanly, and never erase `UnsupportedNewerVersion` unless discarding newer calibration.**
  - *Cost:* Docs-only (`docs/hardware/bench-wiring.md`, `docs/BOOTSTRAP.md`); zero firmware changes.
  - *Blast radius:* Closes `#81` F7 without violating `param-store` preservation rules or `#31`'s no-trunk-writes ruling.
  - *Forecloses:* Field recovery without an SWD debug probe (acceptable for M1).
- **Option B: Auto-format Bank 2 on `CorruptUnrecovered` at boot or add a companion-trunk param-erase command.**
  - *Cost:* Firmware + wire command changes.
  - *Blast radius:* Contradicts `openspec/specs/param-store/spec.md` (silently resets a corrupt rover/boat to Quadcopter defaults) and violates `#31` (no trunk parameter writes).
  - *Forecloses:* Safe forensic preservation of torn Flash and provisioning-only parameter security.
- **Adopter seam:** Bench operators seeing `mcu_param_status=CorruptUnrecovered` follow `docs/hardware/bench-wiring.md`; doing nothing leaves the board safely disarmed at `0 V` LOW.

## Risks / Trade-offs

- **Standing rulings:** Compatible with `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` §5 (never allows arming without valid params, never writes params over trunk, preserves disarmed zero-output invariant).
- **Evidence level:** All validation in this change will be `modelled` (host unit/round-trip/SITL tests and `cargo-mutants`) and `compile-checked` (both `bsp-ark-h7` and `bsp-lucid-h7` ELFs); live STM32H743 Bank 2 corruption/SWD erase is not hardware-`measured` in CI.
- **Mismatched bench peers:** Bumping `WIRE_PROTOCOL_VERSION` to `4` requires reflashing `bbpilot` and rebuilding `bbnav` together (explicitly enforced by `UnsupportedVersion(3)`).

## Migration Plan

1. Obtain approval on `proposal.md` + `design.md` + spec deltas (`ateam state spec-queue` digest), clearing Task 1's hold.
2. Implement `bbwire` v4 schema (`ParamLoadStatus`, `Option<VehicleDomain>`), `bbcore` `CommandMux` unloaded state & arming inhibit, `bbpilot` BSP/main wiring, `bbnav`/`bbsim` caller updates, independent-oracle tests + `cargo-mutants` checks, and bench recovery docs.
3. Pass `task verify`, cross-provider review (`Verdict: APPROVE`), archive `param-load-status-89`, and merge. Rollback: `git revert` the squash commit.

## Open Questions

- **Decision 1 (wire status enum & Wire v4 bump):** Approve Option A (4-variant unit `ParamLoadStatus` + `WIRE_PROTOCOL_VERSION = 4` + #81 F9 spec hash refresh)? **Recommended answer:** Yes.
- **Decision 2 (unknown domain on wire):** Approve Option A (`McuTelemetry.domain: Option<VehicleDomain>`, keeping `VehicleDomain` 3-variant and `0xB1` nibble unchanged with `MAV_STATE_CRITICAL` + `STATUSTEXT` on fault)? **Recommended answer:** Yes.
- **Decision 3 (`CommandMux` unloaded state & arming inhibit):** Approve Option A (`MuxParamState::Unloaded(ParamLoadStatus)` refusing RC and network arming and holding `McuFailsafe(Disarm)`)? **Recommended answer:** Yes.
- **Decision 4 (corrupt-store bench recovery):** Approve Option A (document SWD `probe-rs erase --chip STM32H743IIKx` + reflash in `docs/hardware/bench-wiring.md` and `docs/BOOTSTRAP.md`, warning not to erase `UnsupportedNewerVersion`)? **Recommended answer:** Yes.
