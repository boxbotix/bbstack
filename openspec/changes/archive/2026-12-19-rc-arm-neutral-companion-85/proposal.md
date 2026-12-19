# Proposal: Require neutral companion setpoint on RC-switch arming without override

Track: `design` (alters arming and actuator-output gating in safety-path file `crates/bbcore/src/mux.rs` per `.agents/rules/safety-path.md`)
Addresses: #85
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:3c4faf4f9f1e

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the pilot flips the radio arm switch up with direct manual override turned off while the onboard computer is commanding any non-zero velocity (even a slow creep):** the vehicle refuses to arm and all motors, wheels, and thrusters stay completely off, rather than immediately spinning up or launching on that step. The alternative would allow arming into small slow-speed commands below the launch threshold, differing from how network arming already works.
- **When the pilot flips the radio arm switch up with direct manual override turned off while the onboard computer's zero-speed manual-relay command is older than a fifth of a second, or after an arm attempt is rejected for a non-zero command:** arming is refused and the pilot must flip the arm switch back down and up again once the onboard computer is sending a fresh neutral command, so the vehicle cannot unexpectedly arm later if the command drops to zero while the switch is still up. The alternative would accept older zero-speed relay commands up to three tenths of a second or allow delayed arming without cycling the switch.

## Why

Audit finding F2 (`#81`, `#85`) identified an arming-path asymmetry in `crates/bbcore/src/mux.rs`: `request_network_arm` (`:1333-1347`) requires a fresh neutral companion setpoint (`HoldPosition` or all-zero velocity within `200_000 us`), whereas `update_crsf` (`:1425-1438`) accepts any fresh active companion command via `has_fresh_active_companion_command` (`:1226-1244`) whenever `override_switch_active == false`. Raising the RC arm switch with override OFF while the companion streams `AutonomousVelocity { vx: 3.0, vy: 0.0, vz: -2.0, yaw_rate: 0.0 }` arms straight into `0.86` quad collective (two motors at `1.0`), full rover throttle (`1.0`), or full thrust (`1.0`) on both boat thrusters on the arming step. On `2026-12-17` (`#85#issuecomment-7822202619`), the owner ruled to require a neutral active companion setpoint on the RC-switch arming path whenever `override_switch_active == false`, matching network-arm safety across all domains. Today `firmware/bbpilot/src/main.rs:251` forces outputs disarmed, so all evidence here is `modelled` or `compile-checked` (not hardware-`measured`).

## What Changes

- `crates/bbcore/src/mux.rs`: replace `has_fresh_active_companion_command` (`:1226-1244`) with a shared private helper enforcing fresh heartbeat (`<= 200_000 us`), fresh command source age (`<= 200_000 us`), and neutral intent (`HoldPosition` or `VelocitySetpoint::is_zero()`), used by both `update_crsf` (`override_switch_active == false`) and `request_network_arm` (preserving `request_network_arm`'s error precedence) while keeping `seen_clean_disarm = false` on rejection.
- Tests (`crates/bbcore/src/mux.rs`, `crates/bbcore/src/mixer.rs`): add a failing-first per-domain probe with literal expected outputs on the arming step across `Quadcopter`, `Rover`, and `SurfaceBoat` (plus boundary, `override_switch_active == true`, and switch-cycle recovery tests), and update the six existing tests that previously armed with `override_switch_active == false` into a non-zero velocity.
- Docs & spec: record the `#85` owner ruling in `docs/ARCHITECTURE.md` §5 and apply the `crsf-mux` spec delta to `openspec/specs/crsf-mux/spec.md`.

Out of scope: lifting `board.enforce_disarmed()` (`firmware/bbpilot/src/main.rs:251`), legged `JointBus` arming (`#163`), and companion wire `ArmRequest` framing (`#90`).

## Capabilities

- Modified capability: `crsf-mux` (adds neutral companion setpoint gate on RC-switch arming when `override_switch_active == false`).

## Impact

- Modified files: `crates/bbcore/src/mux.rs`, `crates/bbcore/src/mixer.rs` (test setup only), `docs/ARCHITECTURE.md`, `openspec/specs/crsf-mux/spec.md`.
- Gate files touched: none.
