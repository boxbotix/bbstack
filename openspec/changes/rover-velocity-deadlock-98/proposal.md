# Proposal: Fix rover velocity mixer >=90-degree Ackermann standstill deadlock

Track: `design` (alters behavior on safety-path file `crates/bbcore/src/mixer.rs` per `.agents/rules/safety-path.md`, and adds a requirement to `openspec/specs/sitl-physics/spec.md`)
Addresses: #98
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an armed rover receives a velocity command pointing sideways or behind its current heading:** instead of steering to full lock with zero drive and sitting deadlocked, the rover steers at full lock toward the requested direction while creeping forward gently (never faster than the commanded speed) along its turning arc until its nose points within the forward cone, then accelerates onto the requested course; braking, holding position, manual radio control, disarmed states, and sub-threshold commands still command zero forward drive.
- **When a skid-steer rover receives a velocity command pointing sideways or behind its current heading:** the mixer applies the same gentle forward turn-in creep rather than adding a per-vehicle steering-type configuration today, so a skid-steer rover turns in a tight forward arc instead of pivoting strictly in place under velocity commands, while manual radio control still pivots in place and braking or holding position still stops cleanly.

## Why

In velocity mode (`crates/bbcore/src/mixer.rs:771-778`), `mix_rover` clamps the forward-speed setpoint to `[0.0, max_spd]`. When the commanded NED course lies `>= 90°` off the rover's current heading, `v_fwd_proj <= 0`, so `v_fwd_sp == 0.0`. At rest, throttle feed-forward and speed feedback are both `0.0`; only steering saturates. Because a car-like (Ackermann) rover cannot yaw at zero forward speed (as `bbsim` models via the kinematic bicycle added in `#55`, `crates/bbsim/src/physics.rs:570`), the vehicle deadlocks indefinitely on commands such as "turn around" or "go due East from North".

## What Changes

- Add `ROVER_TURN_CREEP_SPEED_M_S = 0.5_f32` (`2^-1 m/s`) in `crates/bbcore/src/mixer.rs` (re-exported from `crates/bbcore/src/lib.rs`) and raise the active-course forward-speed floor in `mix_rover` from `0.0` to `course_speed.min(ROVER_TURN_CREEP_SPEED_M_S)` whenever `course_speed > ROVER_COURSE_MIN_SPEED_M_S`, tagging the single-steering-mode deferral with `// shortcut:`.
- Keep `HoldPosition`, `FailsafeAction::SurfaceBrake`, sub-threshold (`<= 1/32 m/s`) commands, pre-launch idle suppression, `DirectCrsfOverride` manual sticks, disarmed outputs, and `ParamBlock` / `mix_safe_envelope` signatures unchanged.
- Add independent-oracle unit tests in `crates/bbcore/src/mixer.rs` and closed-loop kinematic-bicycle tests (`90°`, `135°`, `180°`) in `crates/bbsim/src/physics.rs`; add the corresponding requirement to `openspec/specs/sitl-physics/spec.md`.

Out of scope: adding a persisted `ParamBlock` steering-type field before a skid-steer caller exists, stateful 3-point K-turn path planning, or replacing the seed proportional mixer with M2.3/M6 Pure Pursuit (`#12`).

## Impact

- `crates/bbcore/src/{mixer.rs,lib.rs}`, `crates/bbsim/src/physics.rs`, `openspec/specs/sitl-physics/spec.md`. No gate files touched.
