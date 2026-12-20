# Design: Rover velocity mixer >=90-degree Ackermann standstill deadlock (#98)

Author: `gemini` (`gemini-4-neon`, `high`).

## Context

Inventory opened this session (`main` = `2c50865`):

- `crates/bbcore/src/mixer.rs:10-11,27`: `VehicleDomain::Rover` doc covers "Ackermann / skid-steer surface vehicle (`Ch 1` steering, `Ch 2` throttle)"; `:27` carries the existing shortcut noting memoryless proportional outer-loop gains pending M2.3 Pure Pursuit (`#12`).
- `crates/bbcore/src/mixer.rs:61-73,91`: `ROVER_MAX_SPEED_M_S = 6.0`, `ROVER_MAX_YAW_RATE_RAD_S = 2.0`, `ROVER_SPEED_KP = 0.45`, `ROVER_YAW_RATE_KP = 0.35`, `ROVER_COURSE_KP = 2.0`, `ROVER_COURSE_MIN_SPEED_M_S = 0.031_25` (`2^-5 m/s`).
- `crates/bbcore/src/mixer.rs:442-510`: `mix_safe_envelope(domain, safe, feedback)` is a stateless pure function. Pre-launch sub-threshold suppression (`:487-495`) returns `armed_idle()` before `mix_velocity`; `HoldPosition` (`:497-499`) and `FailsafeAction::SurfaceBrake` (`:501-505`) pass `VelocitySetpoint::ZERO`.
- `crates/bbcore/src/mixer.rs:747-791`: `mix_rover` sets `v_fwd_sp = v_fwd_proj.clamp(0.0, max_spd)` when `vx_sp.hypot(vy_sp) > ROVER_COURSE_MIN_SPEED_M_S` (`:771-778`) and adds `vel.yaw_rate_rad_s` to `course_yr` (`:784`). Any course `>= 90°` off heading has `v_fwd_proj <= 0`, yielding `v_fwd_sp = 0.0` and `thr = 0.0` at rest while steering saturates.
- `crates/bbcore/src/mixer.rs:1991-2085`: `surface_vel_table` (`:1991-2023`, all `v_fwd_proj >= 0.633 m/s`) and boundary tests (`:2048-2085`, where `:2058-2075` explicitly assert `thr == 0.0` at `90°` and `166°`, pinning the deadlock).
- `crates/bbcore/src/param.rs:157-177,250-308`: `ParamBlock` v2 stores `DomainGains` (`80 B` at `48..128`) and `112` zeroed reserved bytes (`128..240`); no steering-type field exists.
- `crates/bbsim/src/physics.rs:63-68,559-581`: `step_rover` models a kinematic bicycle with `ROVER_MAX_CURVATURE_1_M = 2.0 / 6.0 = 1/3 m^-1` (`3 m` minimum radius), `r_target = u_fwd * steer_cmd * ROVER_MAX_CURVATURE_1_M`, so `u_fwd == 0` gives `r_target == 0`. `:1024-1026` notes `#98` on the `45°` NE test.
- `firmware/bbpilot/src/main.rs:250`: `mix_safe_envelope` is not yet wired on MCU; only `bbsim::physics` (`physics.rs:420,441`) and unit tests call it today.
- `docs/ARCHITECTURE.md` §5 and `openspec/specs/sitl-physics/spec.md:6,38-43`: `#31`/`#32` set rover P4 to `FailsafeAction::SurfaceBrake`; `sitl-physics` specifies a kinematic-bicycle rover.

## Goals / Non-Goals

- **Goals:** For an active course above `1/32 m/s`, raise `v_fwd_sp` to `min(course_speed, 0.5 m/s)` whenever `v_fwd_proj` falls below that floor (keeping existing projection and `ROVER_MAX_SPEED_M_S` limit whenever `v_fwd_proj >= floor`), so a stopped Ackermann rover with zero yaw demand at attainable speed commanded `90°..=180°` off heading reaches the NED course in `bbsim` (independent oracle); preserve manual RC, hold, surface brake, pre-launch idle, and disarmed behavior; explicitly accept the same forward turn-in drive on skid-steer in all affected velocity cases.
- **Non-Goals:** Adding a persisted steering-type config or public API before a skid-steer caller exists, stateful 3-point turn planning, angle-cutoff switching, changing `bbsim` bicycle kinematics, or replacing the proportional seed with Pure Pursuit (`#12`).

## Decisions

### Decision 1 (`OPEN-Q-1`, needs ruling): How `mix_rover` breaks the `>= 90°` standstill deadlock

- **Option A (Recommended): Stateless bounded forward floor (`const ROVER_TURN_CREEP_SPEED_M_S: f32 = 0.5`, local to `mixer.rs`).** When `course_speed = vx_sp.hypot(vy_sp) > ROVER_COURSE_MIN_SPEED_M_S`, set `v_creep = course_speed.min(0.5)` and `v_fwd_sp = v_fwd_proj.clamp(v_creep, max_spd)`. No `lib.rs` re-export (no external consumer; independent oracles assert the specified `0.5 m/s` bound).
  - *Physical outcome (modelled):* Raises `v_fwd_sp` to `min(course_speed, 0.5 m/s)` whenever `v_fwd_proj < min(course_speed, 0.5 m/s)` — this increases drive not only at `>= 90°` (`v_fwd_proj <= 0`) but also for forward-cone shallow turns at low/moderate speed (e.g., `0.4 m/s` at `60°` raises `0.2 -> 0.4 m/s`; `1.0 m/s` at `70°` raises `0.342 -> 0.5 m/s`). Whenever `v_fwd_proj >= v_creep` (including all `surface_vel_table` rows), existing projection and `max_spd` limit are unchanged. A rover moving faster than `v_fwd_sp` still brakes toward the target. With `yaw_rate_rad_s == 0` and attainable speed, a stopped Ackermann rover commanded `90°`, `135°`, or `180°` drives forward into a turn (`R_min = 3 m`, needing clear space ahead) at a bounded turn-in target, then accelerates once `v_fwd_proj` exceeds the floor. Simultaneous `yaw_rate_rad_s` still adds to `course_yr` (`:784`) and can reduce, cancel, or reverse steering while forward drive is active (e.g. due East from North with `-pi rad/s` nearly cancels steering). Manual sticks retain drive/steering authority; `HoldPosition`, `SurfaceBrake`, `course_speed <= 1/32 m/s`, pre-launch idle, and disarmed states target zero speed.
  - *Cost & blast radius:* ~5 lines in `crates/bbcore/src/mixer.rs` only; stateless, continuous (`C^0`), zero new public symbols.
  - *Forecloses:* Tight zero-forward-clearance dead-end reversals (`R_min = 3 m` forward arc) and pure-projection drive below `0.5 m/s` on low-speed shallow turns.
- **Option B: Reverse-and-turn (K-turn) manoeuvre when `|course_err| > 90°`.** Reverse with inverted steering until `< 90° - hyst`, then drive forward.
  - *Physical outcome (modelled):* Uses less forward clearance, but backs into unchecked rear space without rear obstacle sensing.
  - *Cost & blast radius:* Requires hysteresis state across ticks to avoid a `90°`-boundary chattering limit cycle when `u_fwd` crosses zero while steering flips sign, breaking `mix_safe_envelope`'s pure-function signature across all callers.
  - *Forecloses:* Stateless `mix_safe_envelope`.
- **Option C: Stateless direct reverse (`v_fwd_sp = v_fwd_proj.clamp(-max_spd, max_spd)` with negated steering when `v_fwd_proj < 0`).**
  - *Physical outcome (modelled):* Drives backwards up to `-6 m/s` blind to forward sensors, never turning the nose onto the course, and still deadlocks at exact `90°` (`v_fwd_proj == 0`) unless paired with a creep floor anyway.
  - *Cost & blast radius:* Medium; flips velocity-mode semantics from forward-aligned tracking to tail-first driving.
  - *Forecloses:* Forward-facing sensor alignment on `> 90°` course commands.
- **Adopter seam:** `mix_safe_envelope` signature and public `bbcore` exports are unchanged. Callers commanding `VehicleDomain::Rover` velocity with `v_fwd_proj < min(course_speed, 0.5 m/s)` (including `>= 90°` and low-speed shallow forward turns) must expect forward drive up to that floor and turning clearance ahead, and must not assume full-lock convergence when simultaneously sending opposing `yaw_rate_rad_s`.

### Decision 2 (`OPEN-Q-2`, needs ruling): Skid-steer compatibility vs. per-vehicle steering-type parameter

- **Option A (Recommended): Single Ackermann-safe velocity mixer with `// shortcut:` tag (no steering-type parameter today).**
  - *Physical outcome (modelled):* Explicitly accepts the same forward turn-in drive on skid-steer in all affected velocity cases (wherever `v_fwd_proj < min(course_speed, 0.5 m/s)`), losing the stationary pivot under velocity commands; manual RC (`DirectCrsfOverride`) still pivots in place, and `HoldPosition`/`SurfaceBrake` still target zero speed.
  - *Cost & blast radius:* Zero `ParamBlock`, `bbwire`, `SitlConfig`, or `mix_safe_envelope` API changes; aligns with `sitl-physics` (kinematic-bicycle only) and Ponytail step 1 (no skid-steer caller exists today).
  - *Forecloses:* Zero-radius in-place velocity pivoting on skid-steer rovers until a steering-type parameter is added (backwards-compatible in reserved `ParamBlock` bytes `128..240`).
- **Option B: Add `RoverSteeringType::{Ackermann, SkidSteer}` to `bbcore`, `ParamBlock` byte `128`, and mixer/SITL APIs.**
  - *Physical outcome (modelled):* Preserves zero-speed velocity pivot for `SkidSteer` while `Ackermann` (`0x00`) uses the floor.
  - *Cost & blast radius:* Touches `mixer.rs`, `param.rs`, `lib.rs`, `bbsim/src/physics.rs`, and `param-store` spec for an uncalled vehicle mode before `#12` defines full rover kinematics params.
  - *Forecloses:* Deferring rover kinematics schema until `#12`.
- **Adopter seam:** No config, wire, or API changes; a future skid-steer caller requiring zero-radius velocity pivots must add the steering-type selector flagged by `// shortcut:` in `mix_rover`.

## Risks / Trade-offs

- Forward drive sweeps a `3 m` minimum turning arc (`bbsim` modelled) before aligning onto a `180°` course and raises forward target on low-speed shallow turns (`v_fwd_proj < min(course_speed, 0.5 m/s)`); planners must account for forward clearance.
- Simultaneous opposing `yaw_rate_rad_s` still adds to `course_yr` and can cancel or reverse the turn while forward drive is commanded.
- Evidence is `modelled` (unit tests, `bbsim` simulation, scoped `cargo-mutants`) and `compile-checked` (`no_std`, `bbpilot`), not hardware-`measured`. Standing `#31`/`#32`/`#41` and `docs/ARCHITECTURE.md` §5 rules hold unchanged (`SurfaceBrake` and `HoldPosition` target exact `0.0`).

## Migration Plan

Approve `proposal.md` + `design.md` + spec delta at the `ateam state spec-queue` digest, implement with failing-first independent-oracle tests and scoped mutation checks, pass `task verify`, obtain cross-provider review, archive in one docs-only commit, and wait on coordinator merge release. Rollback: plain `git revert`.

## Open Questions

- **OPEN-Q-1 (needs ruling):** Adopt Option A (stateless mixer-local `0.5 m/s` forward floor whenever `v_fwd_proj < min(course_speed, 0.5 m/s)`), Option B (stateful reverse-and-turn), or Option C (direct reverse)? **Recommended: Option A.**
- **OPEN-Q-2 (needs ruling):** Adopt Option A (single Ackermann-safe mixer accepting forward turn-in drive across all affected skid-steer velocity cases with `// shortcut:` deferral) or Option B (add `RoverSteeringType` to `ParamBlock` and mixer API now)? **Recommended: Option A.**
