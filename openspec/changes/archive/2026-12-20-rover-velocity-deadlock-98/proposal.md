# Proposal: Fix rover velocity mixer >=90-degree Ackermann standstill deadlock

Track: `design` (alters behavior on safety-path file `crates/bbcore/src/mixer.rs` per `.agents/rules/safety-path.md`, and adds a requirement to `openspec/specs/sitl-physics/spec.md`)
Addresses: #98
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:c47d574baad1

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an armed rover receives an active velocity command whose forward component is below the turn-in floor (the lesser of requested speed and a gentle walking pace):** the mixer raises the forward speed target to that floor while keeping the existing forward projection whenever it is already above the floor and keeping the maximum speed limit. This can increase forward drive even for a course ahead, including shallow turns at low speed, while a rover already moving faster than the target may still brake toward it. With zero yaw demand, a stopped rover commanded sideways or behind drives forward into a turn and needs clear space ahead before accelerating once aligned; simultaneous yaw demand still adds to course steering and can reduce, cancel, or reverse the turn. Manual radio sticks keep their drive and steering authority, while holding position, surface braking, sub-threshold commands, pre-launch neutral commands, and disarmed states still target zero forward speed.
- **When a skid-steer rover receives an active velocity command affected by that forward floor:** the mixer applies the same forward turn-in drive across all affected velocity cases instead of adding a per-vehicle steering-type setting today, losing the stationary pivot under velocity commands while keeping manual radio control unchanged (still able to pivot in place) and keeping holding position and surface braking targeting zero speed until a caller needs separate behavior.

## Why

In velocity mode (`crates/bbcore/src/mixer.rs:771-778`), `mix_rover` clamps the forward-speed setpoint to `[0.0, max_spd]`. When the commanded NED course lies `>= 90°` off the rover's current heading, `v_fwd_proj <= 0`, so `v_fwd_sp == 0.0`. At rest, throttle feed-forward and speed feedback are both `0.0`; only steering saturates. Because a car-like (Ackermann) rover cannot yaw at zero forward speed (as `bbsim` models via the kinematic bicycle added in `#55`, `crates/bbsim/src/physics.rs:570`), the vehicle deadlocks indefinitely on commands such as "go due East from North" or "turn around".

## What Changes

- Add a mixer-local `const ROVER_TURN_CREEP_SPEED_M_S: f32 = 0.5;` (`2^-1 m/s`) in `crates/bbcore/src/mixer.rs` (no `lib.rs` re-export) and clamp `v_fwd_sp` to `[course_speed.min(ROVER_TURN_CREEP_SPEED_M_S), max_spd]` whenever `course_speed > ROVER_COURSE_MIN_SPEED_M_S`, tagging the single-steering-mode deferral with `// shortcut:`.
- Keep additive `yaw_rate_rad_s` steering, `HoldPosition`, `FailsafeAction::SurfaceBrake`, sub-threshold (`<= 1/32 m/s`) commands, pre-launch idle suppression, `DirectCrsfOverride` manual sticks, disarmed outputs, and `ParamBlock` / `mix_safe_envelope` signatures unchanged.
- Add independent-oracle unit tests in `crates/bbcore/src/mixer.rs` (covering both sides of the projection threshold, low-speed shallow forward turns, opposing yaw demand, and zero-creep invariants) and closed-loop kinematic-bicycle tests (`90°`, `135°`, `180°`, zero yaw demand, attainable speed) in `crates/bbsim/src/physics.rs`; add the requirement to `openspec/specs/sitl-physics/spec.md`.

Out of scope: adding a persisted `ParamBlock` steering-type field before a skid-steer caller exists, stateful 3-point K-turn path planning, or replacing the seed proportional mixer with M2.3/M6 Pure Pursuit (`#12`).

## Impact

- `crates/bbcore/src/mixer.rs`, `crates/bbsim/src/physics.rs`, `openspec/specs/sitl-physics/spec.md`. No gate files touched.
