# Design: `command-mux-types-33`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

- `crates/bbcore/src/mux.rs:3,188-259,314-326,448-563` imports `bbwire::{CompanionCommand, CompanionMode, ControlAuthority, VehicleDomain}`, caches `last_companion_cmd: Option<CompanionCommand>` (`mux.rs:319`), and emits `MuxOutput { authority, mode, crsf, armed, teleop_deadman_active }` (`mux.rs:188-196`). `McuFailsafe` (`P4`) must synthesize `CompanionMode::HoldPosition` (`mux.rs:505,513`), so adding `P4` actions for `#32` (`LevelDescent`, `SurfaceBrake`, `ZeroThrust`, `Disarm`) would leak MCU-internal failsafe variants into `crates/bbwire/src/lib.rs:37-52` unless decoupled.
- `MuxOutput` (`mux.rs:188-196`) and `SafeEnvelope` (`mux.rs:120-131`) carry orthogonal struct fields, relying on runtime branches (`mux.rs:201-258`) and soak checks (`crates/bbsim/src/fault_soak.rs:692-720`) to guard against invalid combinations (`DirectCrsfOverride` + velocity axes, `CompanionTeleop` + `HoldPosition`, or `teleop_deadman_active` outside `CompanionTeleop`).
- `crates/bbcore/src/mux.rs:268-296` (`pub fn arbitrate_authority`, re-exported at `crates/bbcore/src/lib.rs:36` and cited in `openspec/specs/crsf-mux/spec.md:37`) has zero production callers across `crates/` and `firmware/` (only `crates/bbcore/src/lib.rs:54-114` and `mux.rs` unit tests) and expires `TeleopVelocity` to `McuFailsafe` at `200_000 us` (`mux.rs:287`), diverging from `CommandMux`'s `300_000 us` (`TELEOP_DEADMAN_US`) zero-velocity clamp (`mux.rs:490`).
- Manual RC stick-to-domain mapping is split between `crates/bbcore/src/mux.rs:23-31` (`is_propulsion_idle`, tested at `mux.rs:1491-1665` including negative quad throttle `-0.001` at `mux.rs:1513` and cancelling boat sticks `(0.5, 0.0, -0.5)` at `mux.rs:1604`) and `crates/bbcore/src/mixer.rs:283-288,414-423,485-491` (`mix_quadcopter`, `mix_rover`, `mix_surface_boat`). Note `mixer.rs:488` also omits an explicit `.clamp(-1.0, 1.0)` on `safe.rc_pitch_norm` before differential allocation.
- Downstream callers outside `bbcore`: `firmware/bbpilot/src/main.rs:41,126-127,145,157,175`, `crates/bbsim/src/fault_soak.rs:235,245-246,260-261,689-805`, `crates/bbsim/src/physics.rs:394-420,792-820`, `crates/bbnav/src/soak.rs:216,262-285`, `crates/bbnav/src/trunk.rs:387,693,2003-2048,2670-2685`, and `crates/bbnav/src/mavlink.rs:1987,5133,5239`.

## Goals / Non-Goals

**Goals:**
- Convert `bbwire::CompanionCommand` at `CommandMux::update_companion_command` into internal `bbcore` types so `CommandMux` stores zero `bbwire` command/mode enums and new `P4` `FailsafeAction` variants require zero `bbwire` edits.
- Make invalid `(authority, action/setpoint)` combinations compile-checked and unrepresentable on `MuxOutput` (and `SafeEnvelope` if selected in `OPEN-Q-1`), preserving `ControlAuthority` projection for `McuTelemetry.active_authority`.
- Eliminate public divergence from `arbitrate_authority` and unify manual RC stick-to-propulsion mapping across `mux` and `mixer` with zero physical output regression.

**Non-Goals:**
- Implementing `#31` (`RcReceiverMode::Optional`, one-shot `ArmRequest`, RC-loss preservation), `#32` (`P4` quad attitude-only descent / surface stop-timeout / airborne disarm latch), `#34` (`bbwire` wire version header), or `#35` (`bbnav::trunk` timestamp restamping).

## Decisions

### Decision 1: Authority-Indexed Sum Types on Both `MuxOutput` and `SafeEnvelope` vs. `MuxOutput` Only (`OPEN-Q-1`)
- **Option A: Make both `MuxOutput` and `SafeEnvelope` authority-indexed sum types (`MuxCommand` and `SafeDemand`).** `MuxOutput { armed: bool, command: MuxCommand }` defines `MuxCommand::{DirectCrsfOverride(CrsfInput), CompanionTeleop { velocity: VelocitySetpoint, deadman_active: bool }, CompanionAutonomous(AutonomousAction), McuFailsafe(FailsafeAction)}` (`AutonomousAction::{Disarm, HoldPosition, Velocity(VelocitySetpoint)}`, `FailsafeAction::{HoldPosition}`). `SafeEnvelope { authority: ControlAuthority, demand: SafeDemand }` defines `SafeDemand::{Disarmed, DirectCrsf(SanitizedRcSticks), CompanionTeleop(VelocitySetpoint), CompanionAutonomous(SafeAutonomousDemand), McuFailsafe(FailsafeAction)}` with `.authority()`, `.is_armed()`, `.is_all_finite()`, and `.is_zero_motion()`.
  - *Cost:* ~160 LOC across `mux.rs`, `mixer.rs`, and test helpers in `bbsim`/`bbnav`.
  - *Blast radius:* `crates/bbcore/src/{lib.rs,mux.rs,mixer.rs}`, `firmware/bbpilot/src/main.rs`, `crates/bbsim/src/{fault_soak.rs,physics.rs}`, `crates/bbnav/src/{soak.rs,trunk.rs,mavlink.rs}`.
  - *Forecloses:* Constructing flat `SafeEnvelope` struct literals with mixed `rc_*` and `vx_m_s` fields in tests.
  - *Adopter seam:* `mixer.rs` matches exhaustively on `SafeDemand` (giving `#32` a direct `SafeDemand::McuFailsafe(FailsafeAction)` arm for attitude-only quad descent without faking velocity); callers reading `out.authority` / `safe.armed` switch to `out.authority()` / `safe.is_armed()`, and callers doing nothing fail to compile cleanly at field-access sites rather than silently mis-routing.
- **Option B: Make `MuxOutput` an authority-indexed sum type (`MuxCommand`), but keep `SafeEnvelope` as the existing 10-field flat struct.**
  - *Cost:* ~110 LOC mostly in `mux.rs` and `MuxOutput` test assertions.
  - *Blast radius:* `crates/bbcore/src/{lib.rs,mux.rs}`, `firmware/bbpilot/src/main.rs`, `crates/bbsim/src/fault_soak.rs`, `crates/bbnav/src/{soak.rs,trunk.rs,mavlink.rs}` (`mixer.rs` and `bbsim::physics` tests mostly untouched).
  - *Forecloses:* Compile-checking `SafeEnvelope` against mixed RC/velocity fields or routing non-velocity `FailsafeAction` variants (`#32` quad attitude-only level descent) into `mixer.rs` without later refactoring `SafeEnvelope` anyway.
  - *Adopter seam:* `mixer.rs` callers need no immediate edits, but `#32` will have to add extra fields or a second refactor to `SafeEnvelope` so `mix_quadcopter` can distinguish velocity-hold from EKF-free level descent.

### Decision 2: Fate of Stateless `arbitrate_authority` & Wire Boundary Helpers (`OPEN-Q-2`)
- **Option A: Delete `pub fn arbitrate_authority` from `bbcore`'s public API (`mux.rs:268`, `lib.rs:36`, `crsf-mux` spec), migrate `crates/bbcore/src/lib.rs:54-114` and `mux.rs` tests onto `CommandMux`, and keep `pub const fn mode_is_finite(&CompanionMode) -> bool` as the explicit wire-boundary validator for `bbwire::CompanionCommand` callers (`bbnav::{trunk,mavlink,soak}`).**
  - *Cost:* ~35 LOC net deletion + test migration.
  - *Blast radius:* `crates/bbcore/src/{lib.rs,mux.rs}` and `openspec/specs/crsf-mux/spec.md:37` (`0` external callers).
  - *Forecloses:* Calling a stateless one-shot helper that lacks companion heartbeat vs teleop command timestamp separation.
  - *Adopter seam:* All callers already use `CommandMux` (and `bbnav` continues calling `mode_is_finite` on inbound/outbound `bbwire` modes); if a caller does nothing, all production crates compile unchanged.
- **Option B: Retain `arbitrate_authority` as a private `#[cfg(test)]` helper inside `crates/bbcore/src/mux.rs` delegating to a fresh `CommandMux` instance.**
  - *Cost:* ~20 LOC wrapper in test module.
  - *Blast radius:* `crates/bbcore/src/{lib.rs,mux.rs}` and `openspec/specs/crsf-mux/spec.md:37`.
  - *Forecloses:* Carrying dead wrapper semantics that still cannot model decoupled heartbeat vs `300 ms` teleop ages in one call.
  - *Adopter seam:* External crates still cannot call it, while `mux.rs` keeps duplicate test scaffolding alongside `CommandMux` tests.

### Decision 3: Shared Manual RC Stick-to-Propulsion Mapping Across `mux` and `mixer` (`OPEN-Q-3`)
- **Option A: Define one shared `DomainManualControl` mapping (`Quadcopter { throttle_norm, roll_norm, pitch_norm, yaw_norm }`, `Rover { drive_norm, steer_norm }`, `SurfaceBoat { surge_norm, yaw_norm }`) plus `DomainManualControl::is_raw_propulsion_idle(domain, &CrsfInput) -> bool` in `bbcore`, consumed by both `CommandMux::update_crsf` and `mixer::{mix_quadcopter, mix_rover, mix_surface_boat}` (including clamping `SurfaceBoat` `surge_norm` to `[-1.0, 1.0]`).**
  - *Cost:* ~55 LOC shared type/methods replacing duplicated stick decoding in `mux.rs` and `mixer.rs`.
  - *Blast radius:* `crates/bbcore/src/{lib.rs,mux.rs,mixer.rs}`.
  - *Forecloses:* Changing a domain's manual RC stick assignment in `mixer.rs` without updating its pre-arm propulsion-idle definition in the same type.
  - *Adopter seam:* `CommandMux::update_crsf` and `mix_safe_envelope` call the same mapping; existing callers pass `CrsfInput` and `SafeEnvelope` unchanged while preserving negative-quad-throttle (`-0.001`) and cancelling-boat-stick (`(0.5, 0.0, -0.5)`) pre-arm rejection.
- **Option B: Keep `mix_quadcopter` / `mix_rover` / `mix_surface_boat` stick formulas inline in `mixer.rs` and extract only a shared `pub fn is_propulsion_idle(domain, &CrsfInput) -> bool` helper tested against `mix_safe_envelope`.**
  - *Cost:* ~20 LOC visibility + cross-check unit test.
  - *Blast radius:* `crates/bbcore/src/{mux.rs,mixer.rs}`.
  - *Forecloses:* Compile-time co-location of stick-to-channel formulas; drift is caught only by tests rather than one shared mapping constructor.
  - *Adopter seam:* Zero API change for callers, but `mux` and `mixer` still decode `CrsfInput` axes in two separate places.

## Risks / Trade-offs

- **[Risk] Non-finite `CompanionCommand` must still overwrite any prior valid command and refresh `last_companion_heartbeat_us` (`mux.rs:448-452,488`)** -> Mitigation: Convert `bbwire::CompanionCommand` inside `update_companion_command` into `StampedCompanionCmd { timestamp_us: cmd.timestamp_us.min(rx_us), intent: CompanionIntent::from_wire(cmd.mode) }` where non-finite floats map to `Err(NonFiniteSetpoint)`, causing `step()` to route immediately to `McuFailsafe(FailsafeAction::HoldPosition)` while preserving heartbeat freshness.
- **[Risk] `CompanionMode::Disarmed` authority transition parity (`mux.rs:501-503,551-554`)** -> Mitigation: Represent fresh wire `Disarmed` as `MuxCommand::CompanionAutonomous(AutonomousAction::Disarm)` so `active_authority` (`CompanionAutonomous`), `to_companion_autonomous` counter, latch clearing (`armed = false`, `seen_clean_disarm = false`), and `SafeDemand::Disarmed` stay bit-identical until `#31`/`#32` refine disarm rules.

## Migration Plan

1. Record owner rulings on `OPEN-Q-1..3` and the `Approved-by:` `sha256` digest in `proposal.md` and `design.md`.
2. Implement internal `bbcore` mux command/action/envelope types, boundary conversion from `bbwire::CompanionCommand`, `arbitrate_authority` retirement, and unified `DomainManualControl` mapping across `bbcore`, `bbpilot`, `bbsim`, and `bbnav`.
3. Add `// spec:`-cited parity + boundary tests, run scoped `cargo mutants` (`0` survivors), archive `command-mux-types-33`, and pass `task verify`.

## Open Questions

- **OPEN-Q-1 (Needs Owner Ruling — Decision 1 `SafeEnvelope` Scope):** Choose **Option A** (make **both** `MuxOutput` and `SafeEnvelope` authority-indexed sum types now so `mixer.rs` already has a typed `FailsafeAction` seam for `#32`) or **Option B** (make `MuxOutput` a sum type now and leave `SafeEnvelope` as a flat 10-field struct until `#32`)?
- **OPEN-Q-2 (Needs Owner Ruling — Decision 2 `arbitrate_authority`):** Choose **Option A** (delete `pub fn arbitrate_authority` and migrate its 2 `lib.rs` tests onto `CommandMux`, keeping `mode_is_finite` as the wire-boundary helper) or **Option B** (keep a private `#[cfg(test)]` wrapper)?
- **OPEN-Q-3 (Needs Owner Ruling — Decision 3 Shared RC Mapping):** Choose **Option A** (single `DomainManualControl` mapping consumed by both `CommandMux` idle gating and `mixer::mix_*`) or **Option B** (shared `is_propulsion_idle` function + cross-check test while keeping `mixer` formulas inline)?
