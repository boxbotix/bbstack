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
- **Non-Goals:** Changing the cross-repo `0xB1` MAVLink custom-mode nibble (`boxbotix/bbops`), adding in-place live recovery APIs (`apply_boot_params`) or companion-trunk param writes (`#31`), wiring `save_params_if_changed`, auto-formatting corrupt data, or lifting `board.enforce_disarmed()` (`main.rs:231`).

## Decisions

### Decision 1: Carry boot param status via a 4-variant unit enum in `McuTelemetry` and bump `WIRE_PROTOCOL_VERSION` to `4`

- **Option A (Recommended, ruled Yes): Add `pub enum ParamLoadStatus { Loaded, UnsupportedNewerVersion, CorruptUnrecovered, FlashReadFailed }` and `pub param_status: ParamLoadStatus` to `McuTelemetry`, bump `WIRE_PROTOCOL_VERSION` from `3` to `4`, and refresh `openspec/specs/wire-link/spec.md` to Wire v4 + its computed `WIRE_SCHEMA_HASH` (#81 F9).**
  - *Cost:* +1 byte on each 250 Hz `McuTelemetry` frame (~97 B worst-case vs `MAX_RAW_PAYLOAD_LEN = 244` B); updates `McuTelemetry` literals across `bbwire`, `bbcore`, `bbnav`, `bbsim`, `bbpilot`, plus `McuTelemetryRecord` (`mcap_log.rs`) and `TrunkHealthSnapshot` / `bbnav trunk` CLI (`trunk.rs`, `main.rs`).
  - *Blast radius:* Wire-breaking bump so mixed v3/v4 peers fail pre-deserialize as `UnsupportedVersion(3)` rather than `SchemaMismatch`.
  - *Forecloses:* Streaming static-per-boot storage metadata (`version`, `generation`, `formatted_fresh`, `corrupt_slots_skipped`) at 250 Hz (kept in boot `defmt` diagnostics).
- **Option B: Mirror full `BootParamStatus` payload fields (`version`, `generation`, `formatted_fresh`, `corrupt_slots_skipped`) in `McuTelemetry`.**
  - *Cost:* Up to +12 bytes per 250 Hz frame and 5 extra flattened fields in `McuTelemetryRecord` / `TrunkHealthSnapshot`.
  - *Blast radius:* Couples `bbwire` and MCAP schemas to `bbcore::param` Flash cursor internals.
  - *Forecloses:* Keeping `bbwire` telemetry minimal and storage-layout independent.
- **Adopter seam:** Every `McuTelemetry` producer supplies `param_status` and `domain`; `main.rs` derives `param_status` once at boot from `board.boot_param_state().status.to_wire()`. Older v3 peers fail pre-deserialize with `UnsupportedVersion(3)`.

### Decision 2: Report unknown vehicle domain as `McuTelemetry.domain: Option<VehicleDomain>`

- **Option A (Recommended, ruled Yes): Change `McuTelemetry.domain` from `VehicleDomain` to `Option<VehicleDomain>` (`Some(domain)` only for `Loaded`, `None` for all three faults), leaving `VehicleDomain` as a 3-variant enum of physical domains.**
  - *Cost:* +1 byte when `Some`, 0 extra when `None`; compiler checks every `McuTelemetry.domain` reader (`mcap_log.rs` -> `Option<DomainRecord>` and never records an observed `vehicle.domain` during a fault; `trunk.rs`/`main.rs` -> `mcu_domain` + `mcu_param_status`; `sitl.rs` -> `GroundContact::Unknown` on `None`; `mavlink.rs` -> updates `self.domain` only on `Some(d)` and emits `MAV_STATE_CRITICAL` plus a `#253 STATUSTEXT` fault-edge warning on `param_status != Loaded`).
  - *Blast radius:* Zero dead `Unknown` match arms in `bbcore::mixer`, `bbsim::physics`, or the cross-repo `0xB1` MAVLink custom-mode nibble (`openspec/specs/mavlink-edge/spec.md:7`).
  - *Forecloses:* Encoding `Unknown` inside the `0xB1` MAVLink `HEARTBEAT` domain nibble without a coordinated `bbops` update.
- **Option B: Add `VehicleDomain::Unknown` to `bbwire::VehicleDomain`.**
  - *Cost:* Invasive match-arm churn across `mixer.rs`, `mux.rs`, `physics.rs`, `reflex_node.rs`, `sitl.rs`, `mcap_log.rs`, and `mavlink.rs`, plus a cross-repo `0xB1` nibble/`MAV_TYPE_GENERIC` change in `boxbotix/bbops`.
  - *Blast radius:* Weakens `VehicleDomain` everywhere from a valid physical domain to a fallible type.
  - *Forecloses:* Type-level domain validity in mixers, physics, and SITL configuration.
- **Adopter seam:** Consumers of `McuTelemetry.domain` must handle `None` explicitly and never record a fallback/legacy domain as observed during a fault. A MAVLink GCS still sees `MAV_STATE_CRITICAL` and the fault-edge `#253 STATUSTEXT` even though legacy `HEARTBEAT.type` holds the configured/stale domain.

### Decision 3: Boot-only `Option<(VehicleDomain, RcPolicy)>` in `CommandMux` inhibiting arming and locking `McuFailsafe(Disarm)`

- **Option A (Recommended, per judge ruling): Derive `param_status` once at boot from `board.boot_param_state().status.to_wire()` and store `config: Option<(VehicleDomain, RcPolicy)>` in `CommandMux` via `CommandMux::from_boot_params(&BootParamState)` (`Some((domain, rc_policy))` only for `Loaded`, `None` for all three faults; existing `new`/`for_domain`/`with_rc_policy` construct `Some(...)`). Return `Option<VehicleDomain>` from `domain(&self)` and reject network arming with unit `NetworkArmReject::ParamsNotLoaded` before policy or sequence changes. While `None`: `reset` and setters (`set_domain`, `set_rc_policy`) cannot unlock the mux; neither `update_crsf` nor `update_companion_command` can latch disarm (`seen_clean_disarm`, `seen_companion_disarm`) or launch demand; and every `step` returns unarmed, unlaunched `MuxCommand::McuFailsafe(FailsafeAction::Disarm)` with zero physical output. Recovery constructs a fresh mux on a valid reboot requiring fresh disarm evidence before arming.**
  - *Cost:* Minimal: no duplicate failure enum, no `mux.param_status()` accessor, and no dead `apply_boot_params` API; updates `mux.rs`, `param.rs` (`BootParamStatus::to_wire`), `bsp/{ark_h7,lucid_h7}.rs` (`boot_param_state()`), `main.rs`, and 7 `mux.domain()` test assertions.
  - *Blast radius:* Eliminates any fallback `Quadcopter` domain inside `CommandMux` and keeps `BootParamState -> CommandMux` host-testable in `bbcore`.
  - *Forecloses:* In-place live unlocking without reboot (unneeded with zero production save callers) and disarmed P1/P2/P3 authority while unloaded.
- **Option B: Keep `domain: VehicleDomain` (Quadcopter fallback) plus an arming-inhibit flag that blocks only `self.armed = true` while allowing disarmed P1/P2/P3 authority.**
  - *Cost:* Keeps `mux.domain() -> VehicleDomain` unchanged.
  - *Blast radius:* Retains a fabricated `Quadcopter` inside `CommandMux`, runs quad idle checks on unknown airframes, and splits domain truth between `CommandMux` and `main.rs`.
  - *Forecloses:* Type-level exclusion of a fallback domain inside `CommandMux` on load failure.
- **Adopter seam:** `firmware/bbpilot/src/main.rs` derives `param_status` once at boot, constructs `CommandMux::from_boot_params(board.boot_param_state())`, and publishes `param_status` alongside `mux.domain()`. Future runtime param recovery (when a save caller exists) will reboot or explicitly construct a fresh mux requiring fresh disarm evidence.

### Decision 4: Document destructive SWD recovery for `CorruptUnrecovered` once in bench docs, diagnosing `FlashReadFailed` separately (#81 F7)

- **Option A (Recommended, per judge ruling): Document destructive erase and reflash once in `docs/hardware/bench-wiring.md` and link it from `docs/BOOTSTRAP.md`: distinguish the Bank 2 parameter address range (`0x081C_0000..0x0820_0000`, Sectors 6–7) from the full-chip erase scope of `probe-rs erase --chip STM32H743IIKx`, warn about firmware and calibration/settings loss before the command, require verifying `Loaded` and the intended domain and restoring required settings before use, preserve `UnsupportedNewerVersion` (upgrade firmware instead of erasing), and diagnose `FlashReadFailed` separately (the status alone establishes neither permanent ECC damage nor that erase will fix it).**
  - *Cost:* Docs-only (`docs/hardware/bench-wiring.md`, `docs/BOOTSTRAP.md`); zero firmware changes.
  - *Blast radius:* Closes `#81` F7 accurately without over-promising erase as a fix for `FlashReadFailed` or violating `param-store` preservation / `#31`.
  - *Forecloses:* Field recovery without an SWD probe (acceptable for M1).
- **Option B: Auto-format Bank 2 on `CorruptUnrecovered` at boot or add a companion-trunk param-erase command.**
  - *Cost:* Firmware + wire changes.
  - *Blast radius:* Contradicts `openspec/specs/param-store/spec.md` (silently resets a corrupt rover/boat to Quadcopter defaults) and violates `#31` (no trunk parameter writes).
  - *Forecloses:* Safe forensic preservation of torn Flash and provisioning-only parameter security.
- **Adopter seam:** Bench operators seeing `CorruptUnrecovered` follow the single linked procedure in `docs/hardware/bench-wiring.md`; doing nothing leaves the board safely disarmed at `0 V` LOW.

## Risks / Trade-offs

- **Standing rulings:** Compatible with `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` §5.
- **Evidence level:** All validation will be `modelled` (host unit/round-trip/SITL tests and `cargo-mutants`) and `compile-checked` (`bsp-ark-h7` and `bsp-lucid-h7` ELFs); live STM32H743 Bank 2 corruption/SWD erase is not hardware-`measured` in CI.
- **Mismatched peers & destructive erase:** Wire v4 rejects v3 peers by design; legacy MAVLink `HEARTBEAT.type` can show a configured/stale domain during fault (mitigated by `MAV_STATE_CRITICAL` + `#253 STATUSTEXT`); `probe-rs erase` wipes firmware and calibration unless backed up/re-provisioned.

## Migration Plan

1. Obtain proposal approval on the revised `proposal.md` + `design.md` + spec deltas (`ateam state spec-queue` digest), clearing Task 1's hold.
2. Implement `bbwire` v4 schema (`ParamLoadStatus`, `Option<VehicleDomain>`), `bbcore` boot-only `Option<(VehicleDomain, RcPolicy)>` `CommandMux` arming inhibit, `bbpilot` BSP/main wiring, `bbnav`/`bbsim` caller updates, independent-oracle tests + `cargo-mutants`, and bench recovery docs.
3. Pass `task verify`, cross-provider review (`Verdict: APPROVE`), archive `param-load-status-89`, and merge. Rollback: `git revert` the squash commit.

## Open Questions

All four design questions were resolved by the hold-my-beer judge ruling (`PR #144#issuecomment-7714982120`, `codex` `gpt-6.3-astra` `medium`): Decisions 1 and 2 approved as Option A; Decision 3 narrowed to boot-only `Option<(VehicleDomain, RcPolicy)>` + unit `NetworkArmReject::ParamsNotLoaded` (no duplicate failure enum, mux status accessor, or `apply_boot_params`); Decision 4 narrowed to destructive SWD recovery for `CorruptUnrecovered` with upfront loss warning, post-recovery verification, `UnsupportedNewerVersion` preservation, and separate `FlashReadFailed` diagnosis. No open design questions remain; proposal approval (`Hold: OPEN-Q proposal awaits owner approval`) stays open at the updated digest.
