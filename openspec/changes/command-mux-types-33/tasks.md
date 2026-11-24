## 1. Governance & Design Sign-off

- [ ] 1.1 Hold: OPEN-Q proposal awaits owner approval — Record owner ruling on `OPEN-Q-1..3` and the `Approved-by:` `sha256` digest in `openspec/changes/command-mux-types-33/{proposal.md,design.md}` before writing implementation code. Premise: `.agents/rules/safety-path.md:7-13` and `.agents/protocol.md:19` require owner sign-off on `design`-track changes touching `crates/bbcore/src/{mux.rs,mixer.rs}`. Check: `ateam state spec-check` exits `0` and `ateam state spec-queue` lists `0` holds for `command-mux-types-33`.

## 2. Internal `CommandMux` Sum Types & `arbitrate_authority` Retirement

- [ ] 2.1 Replace `bbwire::CompanionCommand` / `bbwire::CompanionMode` inside `CommandMux` and `MuxOutput` (plus `SafeEnvelope` per `OPEN-Q-1`) with `bbcore`-owned authority-indexed sum types (`VelocitySetpoint`, `AutonomousAction`, `FailsafeAction`, `MuxCommand`, `SafeDemand`) converted at `CommandMux::update_companion_command`, and retire `arbitrate_authority` (`OPEN-Q-2`) in `crates/bbcore/src/{lib.rs:34-115,mux.rs:3-564}` — Premise: `crates/bbcore/src/mux.rs:188-296,314-326,448-563` couples `P4` failsafe to `bbwire::CompanionMode::HoldPosition` and exposes unused `arbitrate_authority` (`200 ms` teleop timeout vs `300 ms` deadman). Check: `cargo test -p bbcore` passes all migrated `// spec:`-cited priority, timeout, deadman, non-finite, and disarmed tests without modifying `crates/bbwire`.

## 3. Unified Domain RC Propulsion Mapping & Downstream Caller Migration

- [ ] 3.1 Introduce shared `DomainManualControl` manual RC stick-to-propulsion mapping and idle-propulsion (`<= 0.05`) check (`OPEN-Q-3`) across `crates/bbcore/src/{mux.rs:23-31,mixer.rs:265-540}`, and migrate downstream callers in `firmware/bbpilot/src/main.rs:41,126-176`, `crates/bbsim/src/{fault_soak.rs:235-274,689-805,physics.rs:394-426,792-1775}`, and `crates/bbnav/src/{soak.rs:216-289,trunk.rs:2003-2048,2670-2685,mavlink.rs:5133,5239}` — Premise: `mux.rs:23-31,1491-1665` and `mixer.rs:283-288,414-423,485-491` currently duplicate `Quadcopter`, `Rover`, and `SurfaceBoat` stick mappings (and `mixer.rs:488` omits clamping `rc_pitch_norm` directly). Check: `cargo test --workspace` and both `thumbv7em-none-eabihf` firmware/no_std checks pass with bit-identical domain pre-arm and mixer outputs.

## 4. Mutation Verification, Spec Archive & Full Gate

- [ ] 4.1 Run scoped `cargo mutants` on `crates/bbcore/src/{mux.rs,mixer.rs}` (`0` survivors on changed functions), archive `command-mux-types-33` into `openspec/changes/archive/` + canonical `openspec/specs/{crsf-mux,sitl-physics,fault-soak}/spec.md`, and run `task verify` — Premise: `AGENTS.md` Verification Gates 1–4, `Taskfile.yml`, and `.agents/protocol.md` § 2–3 require independent-oracle mutation evidence, boundary ratchet, spec checks, and `ateam doctor --check`. Check: `cargo mutants` reports `0` missed mutants on changed code and `task verify` exits `0`.
