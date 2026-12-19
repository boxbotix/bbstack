# Design: Require neutral companion setpoint on RC-switch arming without override

## Context

Inventory opened this session (`origin/main` at `2c50865`; owner ruling `#85#issuecomment-7822202619`, 2026-12-17):

- `crates/bbcore/src/mux.rs:1226-1244`: private `has_fresh_active_companion_command(&self, now_us)` checks heartbeat `<= COMPANION_TIMEOUT_US` (`200_000 us`), `Teleop` source age `<= TELEOP_DEADMAN_US` (`300_000 us`), and `Autonomous(HoldPosition | Velocity)` age `<= COMPANION_TIMEOUT_US`, without checking velocity neutrality. `git log -S has_fresh_active_companion_command` shows it was introduced in `#61` / `#65` and has only one caller (`mux.rs:1426`).
- `crates/bbcore/src/mux.rs:1325-1347`: `request_network_arm` enforces heartbeat `<= COMPANION_TIMEOUT_US`, `seen_companion_disarm`, and `neutral_cmd_fresh` (`cmd.is_source_fresh(eval_now_us, COMPANION_TIMEOUT_US)` plus `HoldPosition` or `vel.is_zero()`).
- `crates/bbcore/src/mux.rs:1418-1443`: `update_crsf` sets `can_command_at_arm = rc.override_switch_active || self.has_fresh_active_companion_command(eval_now_us)`. On rejection it clears `self.seen_clean_disarm = false` so the pilot must cycle `arm_switch_active` low before retrying.
- `crates/bbcore/src/mux.rs:480-520,1418` & `crates/bbcore/src/mixer.rs:442-490,620-780`: with `override_switch_active == false` and `AutonomousVelocity { vx: 3.0, vy: 0.0, vz: -2.0, yaw_rate: 0.0 }` at `BodyFeedback::level_at_rest()`, arming emits `0.86` quad collective (`m2 = m4 = 1.0`), rover `actuators[1] = 1.0`, and boat `actuators[0..2] = [1.0, 1.0]`.
- Existing workspace tests that arm via RC switch with `override_switch_active == false` while a non-zero velocity is staged: `crates/bbcore/src/mux.rs:2678-2694`, `:2777-2796`, `:4574-4607`, `:5018-5036`, `:5159-5176`, and `crates/bbcore/src/mixer.rs:1256-1315`.
- `firmware/bbpilot/src/main.rs:250-251`: `board.enforce_disarmed()` forces physical outputs disarmed today; all evidence is `modelled` or `compile-checked`.
- `docs/ARCHITECTURE.md:100-111` & standing rulings `#31`, `#32`, `#41`: no contradiction; §5 does not yet record the `#85` ruling.

## Goals / Non-Goals

- **Goals:** Enforce the `#85` owner ruling so RC-switch arming with `override_switch_active == false` requires a fresh neutral companion setpoint across all domains; eliminate divergence between RC-switch and network-arm neutrality checks; add per-domain failing-first literal output tests; record the ruling in `docs/ARCHITECTURE.md` §5 and `openspec/specs/crsf-mux/spec.md`.
- **Non-Goals:** Changing `override_switch_active == true` arming (RC sticks already gated by `is_raw_propulsion_idle`); changing post-arm P1-to-P2/P3 handover; lifting `board.enforce_disarmed()`; adding public `CommandMux` APIs or wire changes.

## Decisions

### Decision 1: Neutrality predicate for companion setpoints at RC-switch arm (`override_switch_active == false`)

- **Option A (Recommended) — Exact-zero neutrality (`HoldPosition` or `VelocitySetpoint::is_zero()`), identical to `request_network_arm`.**
  - *Mechanism:* Accept only `Autonomous(HoldPosition)`, `Teleop(vel)` with `vel.is_zero()`, or `Autonomous(Velocity(vel))` with `vel.is_zero()`. Reject any non-zero component (including sub-launch velocities like `(0.03, 0.04, 0.0, 0.05)` and positive `vz_m_s`).
  - *Cost:* Minimal (`~15` lines in `mux.rs`) plus updating the six existing tests listed in Context to arm cleanly on a neutral setpoint before commanding velocity.
  - *Blast radius:* `crates/bbcore/src/mux.rs` and test fixtures in `mux.rs` / `mixer.rs`; zero public signature changes.
  - *Forecloses:* Arming with `override == false` while a companion streams any non-zero trim/creep setpoint.
  - *Adopter seam:* Any caller or test arming `CommandMux` via `update_crsf` with `override_switch_active == false` must first deliver a fresh `HoldPosition` or all-zero `TeleopVelocity`/`AutonomousVelocity`; doing nothing leaves `is_armed() == false` and `seen_clean_disarm() == false`.
- **Option B — Sub-launch-threshold tolerance (`!velocity_has_launch_demand(domain, &vel)`).**
  - *Mechanism:* Allow non-zero velocities below `COMPANION_LAUNCH_MIN_M_S` (`0.05 m/s` / `rad/s`, or quad `vz_m_s >= -0.05`).
  - *Cost:* Avoids updating `mux.rs:5159` and `mixer.rs:1256` (still requires updating the other four tests).
  - *Blast radius:* Diverges from `request_network_arm` (`vel.is_zero()`), contradicts `#85`'s "matching network-arm safety across all domains" ruling, and admits arbitrary downward `vz_m_s > 0` or quad `yaw_rate_rad_s` at arm time.
  - *Forecloses:* Single shared neutrality predicate across RC-switch and network arming.
  - *Adopter seam:* Callers face domain-specific tolerance rules that differ between RC-switch and network arming.

### Decision 2: Teleop freshness window and latch-clear behavior at RC-switch arm (`override_switch_active == false`)

- **Option A (Recommended) — Unified `COMPANION_TIMEOUT_US` (`200_000 us`) shared helper + fail-closed `seen_clean_disarm = false` on rejection.**
  - *Mechanism:* Extract private `is_companion_heartbeat_fresh(now_us)` and `has_fresh_neutral_companion_cmd(now_us)` (checking `cmd.is_source_fresh(now_us, COMPANION_TIMEOUT_US)` and Decision 1 neutrality). Use both in `update_crsf` (`override == false`) and in `request_network_arm` (keeping `CompanionUnhealthyOrUnlocked` -> `MissingPriorDisarmCommand` -> `SetpointNotNeutral` reject precedence intact). Keep `update_crsf`'s existing `else { self.seen_clean_disarm = false; }` so rejected arming requires a fresh disarm-to-arm switch cycle once neutral. Leave `companion_launch_since_us` handling for `override_switch_active == true` untouched (`q_ovr_hold` at `mux.rs:4705`).
  - *Cost:* Deletes duplicated logic; updates `mux_teleop_edge` (`mux.rs:4574`) to arm cleanly before testing the post-arm `300_000`/`300_001 us` deadman boundary, and adds an explicit `200_000`/`200_001 us` neutral-teleop arming boundary test.
  - *Blast radius:* Tightens pre-arm `TeleopVelocity(ZERO)` source age from `300 ms` to `200 ms` (matching `request_network_arm`); post-arm `300 ms` teleop deadman behavior in `step()` is unchanged.
  - *Forecloses:* Arming via RC switch on a `201–300 ms`-old relayed zero-velocity teleop stick.
  - *Adopter seam:* Relayed teleop pilots arming without RC override must deliver a zero-velocity stick sample within `200 ms` (or switch to `HoldPosition`); if a pilot flips the arm switch up against a non-neutral command, they must cycle the switch back down before re-arming.
- **Option B — Retain `TELEOP_DEADMAN_US` (`300_000 us`) for `Teleop(ZERO)` on RC-switch arming, or keep `seen_clean_disarm = true` on rejection.**
  - *Mechanism:* Keep `300_000 us` only for `Teleop(ZERO)` inside `update_crsf` (diverging from `request_network_arm`'s `200_000 us`), or preserve `seen_clean_disarm = true` so arming triggers automatically when the companion later stops moving.
  - *Cost:* Two separate freshness helpers and extra branch state.
  - *Blast radius:* Reintroduces RC-vs-network arming divergence (`300 ms` vs `200 ms`), and preserving `seen_clean_disarm` creates a delayed surprise-arm hazard if the arm switch stays raised.
  - *Forecloses:* Single source of truth for companion arming preconditions.
  - *Adopter seam:* Pilots could experience delayed arming after leaving the switch up, or different teleop freshness cutoffs between RC and network arming.

## Risks / Trade-offs

- **No hardware execution yet:** `firmware/bbpilot/src/main.rs:251` keeps physical outputs disarmed; all verification is `modelled` (unit tests + `mix_safe_envelope`) and `compile-checked`.
- **Override-on handover unchanged:** Arming with `override_switch_active == true` and then releasing override onto a live companion setpoint remains intentional P1-to-P2/P3 handover, outside `#85`'s arming-path scope.

## Migration Plan

1. Obtain proposal/design approval (`Approved-by:` or `Judged-by:` under `"hold_my_beer": true`) and clear Task 1.1.
2. Add the failing-first per-domain probe, implement Decisions 1 & 2, update affected tests, `docs/ARCHITECTURE.md` §5, and `openspec/specs/crsf-mux/spec.md`, pass `task verify` + mutation checks + cross-provider review, archive, and squash-merge. Rollback: `git revert`.

## Open Questions

1. **(Needs approval — Recommended: Option A for Decisions 1 and 2)** Confirm exact-zero neutrality (`HoldPosition` or `VelocitySetpoint::is_zero()`), unified `200_000 us` source freshness shared with `request_network_arm`, and fail-closed `seen_clean_disarm` clearing on rejected RC-switch arming, and approve this design-track proposal digest so implementation can proceed.
