# Proposal: `command-mux-types-33` — Decouple `CommandMux` Internal Types from `bbwire` Wire Enums

Track: `design` (modifies `bbcore` authority, failsafe, pre-arm propulsion-idle, and mixer envelope types on the safety path)
Addresses: #33 (Parent epic: #30 — Pre-bench safety & architecture hardening; unblocks #31 and #32)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-11-24) sha256:e856e8a2909e

## Why

`crates/bbcore/src/mux.rs:3,188-296,314-326` currently stores `bbwire::CompanionCommand` directly inside `CommandMux` and exposes `bbwire::CompanionMode` on `MuxOutput`, forcing `McuFailsafe` (`P4`) to reuse `CompanionMode::HoldPosition` and permitting invalid `(authority, mode, crsf, teleop_deadman_active)` combinations. Meanwhile, `pub fn arbitrate_authority` (`mux.rs:268-296`) has zero production callers and contradicts `CommandMux`'s `300 ms` teleop deadman (`200 ms` cutoff), and manual RC stick-to-propulsion mapping is duplicated across `mux.rs:23-31` and `mixer.rs:283-288,415-423,485-490`. Decoupling `CommandMux` onto internal authority-indexed sum types lets `#31` and `#32` add `P4` failsafe actions (`LevelDescent`, `SurfaceBrake`, `ZeroThrust`, `Disarm`) without touching `bbwire`.

## What Changes

- Convert `bbwire::CompanionCommand` at the `CommandMux::update_companion_command` boundary (`crates/bbcore/src/mux.rs:448-452`) into internal `bbcore` command types, and replace `MuxOutput`'s flat `(authority, mode, crsf, teleop_deadman_active)` fields (plus optionally `SafeEnvelope` per `OPEN-Q-1`) with compile-checked authority-indexed sum types carrying a dedicated `FailsafeAction` enum for `P4`.
- Remove or test-gate the unused stateless `arbitrate_authority` function (`crates/bbcore/src/mux.rs:268-296`, `crates/bbcore/src/lib.rs:36`, `OPEN-Q-2`) so the `1 kHz` stateful multiplexer is the single authority/timeout oracle (`150 ms` RC, `200 ms` companion heartbeat/autonomous, `300 ms` teleop zero-velocity deadman).
- Consolidate manual RC stick-to-propulsion channel assignment and neutral-propulsion (`<= 5%`) pre-arm gating per domain onto one shared mapping between `crates/bbcore/src/mux.rs` and `crates/bbcore/src/mixer.rs` (`OPEN-Q-3`).

## Decisions you are making by approving

- **Physical vehicle behavior during normal manual RC override, companion velocity control, 300 ms teleop deadman, 200 ms companion blackout failsafe, and disarmed interlock:** Unchanged in this slice; a disarmed vehicle still commands zero motor or thruster output, a stale teleop stick still clamps commanded velocity to zero after 300 ms while keeping the link alive, and a companion blackout still enters position-hold braking after 200 ms until `#32` adds domain-specific failsafe actions (`level descent` on quadcopters, `brake then disarm` on rovers, `thrusters off then disarm` on boats).
- **Stateless `200 ms` teleop timeout helper (`OPEN-Q-2`):** Removing the unused stateless helper leaves only the stateful `1 kHz` multiplexer rule where teleop commands hold velocity through `300 ms`, clamp to zero velocity after `300 ms` while heartbeats continue, and enter failsafe only when companion heartbeats stop for more than `200 ms`.
- **Manual RC stick-to-propulsion idle check before arming (`OPEN-Q-3`):** Under the shared domain stick mapping, a quadcopter still requires collective throttle between `0%` and `5%`, a rover still requires forward/reverse pitch stick within `±5%`, and a surface boat still rejects arming whenever total surge plus roll/yaw stick deflection exceeds `5%` (including opposite roll and yaw deflections that would otherwise cancel at the thrusters).

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `crsf-mux`: Replace `bbwire::CompanionMode` on `MuxOutput` and internal `CommandMux` state with internal authority-indexed command and `FailsafeAction` sum types, retire public `arbitrate_authority`, and share one domain RC propulsion-idle mapping.
- `sitl-physics`: Align `SafeEnvelope` consumption in `bbcore::mixer` and `bbsim::physics` with the chosen envelope representation (`OPEN-Q-1`) and shared manual RC stick mapping (`OPEN-Q-3`).
- `fault-soak`: Update `bbsim::fault_soak` and `bbnav::soak` `MuxOutput` / `SafeEnvelope` assertions to inspect the typed authority/failsafe output rather than `CompanionMode::HoldPosition`.

## Impact

- `crates/bbcore/src/{lib.rs,mux.rs,mixer.rs}`, `firmware/bbpilot/src/main.rs`, `crates/bbsim/src/{fault_soak.rs,physics.rs}`, and `crates/bbnav/src/{soak.rs,trunk.rs,mavlink.rs}` (`crates/bbwire` wire encoding and schema untouched). Closes `#33` and unblocks `#31` and `#32`.
