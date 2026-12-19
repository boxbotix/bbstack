# Design: Rover velocity mixer >=90-degree Ackermann standstill deadlock (#98)

Author: `gemini` (`gemini-4-neon`, `high`).

## Context

Inventory opened this session (`main` = `2c50865`):

- `crates/bbcore/src/mixer.rs:10-11,27`: `VehicleDomain::Rover` doc covers "Ackermann / skid-steer surface vehicle (`Ch 1` steering, `Ch 2` throttle)"; `:27` carries the existing shortcut noting memoryless proportional outer-loop gains pending M2.3 Pure Pursuit (`#12`).
- `crates/bbcore/src/mixer.rs:61-73,91`: `ROVER_MAX_SPEED_M_S = 6.0`, `ROVER_MAX_YAW_RATE_RAD_S = 2.0`, `ROVER_SPEED_KP = 0.45`, `ROVER_YAW_RATE_KP = 0.35`, `ROVER_COURSE_KP = 2.0`, `ROVER_COURSE_MIN_SPEED_M_S = 0.031_25` (`2^-5 m/s`).
- `crates/bbcore/src/mixer.rs:442-510`: `mix_safe_envelope(domain, safe, feedback)` is a stateless pure function. Pre-launch sub-threshold suppression (`:487-495`) returns `armed_idle()` before `mix_velocity`; `HoldPosition` (`:497-499`) and `FailsafeAction::SurfaceBrake` (`:501-505`) pass `VelocitySetpoint::ZERO`.
- `crates/bbcore/src/mixer.rs:747-791`: `mix_rover` sets `v_fwd_sp = v_fwd_proj.clamp(0.0, max_spd)` when `vx_sp.hypot(vy_sp) > ROVER_COURSE_MIN_SPEED_M_S` (`:771-778`). Any course `>= 90°` off heading has `v_fwd_proj <= 0`, yielding `v_fwd_sp = 0.0` and `thr = 0.0` at rest while steering saturates.
- `crates/bbcore/src/mixer.rs:1991-2085`: `surface_vel_table` (`:1991-2023`, all `v_fwd_proj >= 0.633 m/s`) and boundary tests (`:2048-2085`, where `:2058-2075` explicitly assert `thr == 0.0` at `90°` and `166°`, pinning the deadlock).
- `crates/bbcore/src/param.rs:157-177,250-308`: `ParamBlock` v2 stores `DomainGains` (`80 B` at `48..128`) and `112` zeroed reserved bytes (`128..240`); no steering-type field exists.
- `crates/bbsim/src/physics.rs:63-68,559-581`: `step_rover` models a kinematic bicycle with `ROVER_MAX_CURVATURE_1_M = 2.0 / 6.0 = 1/3 m^-1` (`3 m` minimum radius), `r_target = u_fwd * steer_cmd * ROVER_MAX_CURVATURE_1_M`, so `u_fwd == 0` gives `r_target == 0`. `:1024-1026` notes `#98` on the `45°` NE test.
- `firmware/bbpilot/src/main.rs:250`: `mix_safe_envelope` is not yet wired on MCU; only `bbsim::physics` (`physics.rs:420,441`) and unit tests call it today.
- `docs/ARCHITECTURE.md` §5 and `openspec/specs/sitl-physics/spec.md:6,38-43`: `#31`/`#32` set rover P4 to `FailsafeAction::SurfaceBrake`; `sitl-physics` specifies a kinematic-bicycle rover.

## Goals / Non-Goals

- **Goals:** Break the `>= 90°` standstill deadlock so a stopped Ackermann rover commanded `90°..=180°` off heading reaches the commanded NED course in `bbsim` with an independent oracle; preserve braking, hold, pre-launch idle, manual RC, disarmed, and `< 75°` forward tracking behavior; explicitly rule skid-steer handling.
- **Non-Goals:** Adding a persisted steering-type config before a skid-steer caller exists, stateful 3-point turn planning, changing `bbsim` bicycle kinematics, or replacing the proportional seed with Pure Pursuit (`#12`).

## Decisions

### Decision 1 (`OPEN-Q-1`, needs ruling): How `mix_rover` breaks the `>= 90°` standstill deadlock

- **Option A (Recommended): Bounded forward turn-in creep speed (`ROVER_TURN_CREEP_SPEED_M_S = 0.5_f32`).** When `course_speed = vx_sp.hypot(vy_sp) > ROVER_COURSE_MIN_SPEED_M_S`, set `v_creep = course_speed.min(0.5)` and `v_fwd_sp = v_fwd_proj.clamp(v_creep, max_spd)`.
  - *Physical outcome (modelled):* Stopped Ackermann rover commanded `90°`, `135°`, or `180°` off heading steers full lock (`atan2` breaks exact `180°` cleanly to `±pi`) and creeps forward at `<= 0.5 m/s` (never above `course_speed`) along the `3 m` minimum turning arc (`~9.4 s` for `90°`, `~18.8 s` for `180°`), then accelerates smoothly to `course_speed`. Moving fast forward when commanded rearward brakes down to `0.5 m/s` while turning. `HoldPosition`, `SurfaceBrake`, pre-launch idle, manual RC, and `course_speed <= 1/32 m/s` stay unchanged.
  - *Cost & blast radius:* ~5 lines in `crates/bbcore/src/mixer.rs` + `pub const` re-export; continuous (`C^0`) across `90°`; keeps `mix_safe_envelope` stateless and leaves `surface_vel_table` untouched.
  - *Forecloses:* Tight zero-forward-clearance dead-end reversals (requires a forward turning arc of radius `R_min = 3 m`).
- **Option B: Reverse-and-turn (K-turn) manoeuvre when `|course_err| > 90°`.** Reverse at bounded speed with inverted steering to swing the nose toward the course until `< 90° - hyst`, then drive forward.
  - *Physical outcome (modelled):* Uses less forward clearance, but backs into unchecked rear space without rear obstacle sensing.
  - *Cost & blast radius:* Without hysteresis state across ticks, switching throttle and steering sign at `90°` while `u_fwd` crosses zero causes a chattering limit cycle; adding state breaks `mix_safe_envelope`'s pure-function signature across every caller.
  - *Forecloses:* Stateless `mix_safe_envelope`.
- **Option C: Stateless direct reverse (`v_fwd_sp = v_fwd_proj.clamp(-max_spd, max_spd)` with negated steering when `v_fwd_proj < 0`).**
  - *Physical outcome (modelled):* Drives backwards up to `-6 m/s` blind to forward sensors, never turning the nose onto the course, and still deadlocks at exact `90°` (`v_fwd_proj == 0`) unless paired with a creep floor anyway.
  - *Cost & blast radius:* Medium; flips velocity-mode semantics from forward-aligned tracking to tail-first driving.
  - *Forecloses:* Forward-facing sensor alignment on `> 90°` course commands.
- **Adopter seam:** `mix_safe_envelope` signature is unchanged. Callers commanding `VehicleDomain::Rover` velocity `>= 90°` off heading must expect up to `0.5 m/s` forward motion along the vehicle's turning arc rather than standstill; doing nothing automatically resolves the deadlock.

### Decision 2 (`OPEN-Q-2`, needs ruling): Skid-steer compatibility vs. per-vehicle steering-type parameter

- **Option A (Recommended): Single Ackermann-safe velocity mixer with `// shortcut:` tag (no steering-type parameter today).**
  - *Physical outcome (modelled):* On a skid-steer rover, velocity commands `>= 90°` off heading execute a gentle forward arc at `<= 0.5 m/s` (capped at `course_speed`) instead of pivoting strictly at zero forward speed; manual RC (`DirectCrsfOverride`) still pivots in place, and `HoldPosition`/`SurfaceBrake` still command zero throttle.
  - *Cost & blast radius:* Zero `ParamBlock`, `bbwire`, `SitlConfig`, or `mix_safe_envelope` API changes; aligns with `sitl-physics` (kinematic-bicycle only) and Ponytail step 1 (no skid-steer caller exists today).
  - *Forecloses:* Zero-radius in-place velocity pivoting on skid-steer rovers until a steering-type parameter is added (which remains backwards-compatible in reserved `ParamBlock` bytes `128..240`).
- **Option B: Add `RoverSteeringType::{Ackermann, SkidSteer}` to `bbcore`, `ParamBlock` byte `128`, and mixer/SITL APIs.**
  - *Physical outcome (modelled):* Preserves zero-speed velocity pivot for `SkidSteer` while `Ackermann` (default `0x00`) uses creep.
  - *Cost & blast radius:* Touches `mixer.rs`, `param.rs`, `lib.rs`, `bbsim/src/physics.rs`, and `param-store` spec for an uncalled vehicle mode before `#12` defines full rover kinematics params.
  - *Forecloses:* Deferring rover kinematics schema until `#12`.
- **Adopter seam:** No config or wire changes; a future skid-steer caller requiring zero-radius velocity pivots must add the steering-type selector flagged by `// shortcut:` in `mix_rover`.

## Risks / Trade-offs

- Forward creep sweeps a `3 m` minimum turning arc (`bbsim` modelled) before aligning onto a `180°` course; higher-level planners must respect turning clearance.
- Evidence is `modelled` (unit tests, `bbsim` simulation, scoped `cargo-mutants`) and `compile-checked` (`no_std`, `bbpilot`), not hardware-`measured`.
- Standing rulings `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` §5 hold unchanged (`SurfaceBrake` and `HoldPosition` command exact `0.0` speed setpoint).

## Migration Plan

Approve `proposal.md` + `design.md` + spec delta at the `ateam state spec-queue` digest, implement with failing-first independent-oracle tests and scoped mutation checks, pass `task verify`, obtain cross-provider review, archive in one docs-only commit, and wait on coordinator merge release. Rollback: plain `git revert`.

## Open Questions

- **OPEN-Q-1 (needs ruling):** Adopt Option A (bounded `0.5 m/s` forward turn-in creep), Option B (stateful reverse-and-turn), or Option C (direct reverse)? **Recommended: Option A.**
- **OPEN-Q-2 (needs ruling):** Adopt Option A (single Ackermann-safe mixer with `// shortcut:` deferral) or Option B (add `RoverSteeringType` to `ParamBlock` and mixer API now)? **Recommended: Option A.**
