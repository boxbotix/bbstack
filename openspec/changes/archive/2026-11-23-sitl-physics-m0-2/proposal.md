# Proposal: `sitl-physics-m0-2` — Deterministic Multi-Domain 6-DOF SITL Physics & Mixer Seed

Track: `design` (introduces canonical `openspec/specs/sitl-physics/spec.md` capability, adds multi-domain control-allocation/outer-loop surface across `bbcore`/`bbsim`, and couples `VirtualReflexNode` telemetry for downstream `#24` MAVLink SITL & `#25` `.mcap`/Foxglove)
Addresses: #22 (Parent epic: #21 — Milestone `M0.2` / `M0.3` seed)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-11-23) sha256:e62b4e50e6df

## Why

`crates/bbcore/src/mux.rs:114-253` produces a sanitized `SafeEnvelope` (`DirectCrsfOverride` RC sticks, `CompanionTeleop` / `CompanionAutonomous` `vx_m_s..yaw_rate_rad_s`, and `HoldPosition` / `McuFailsafe` zeroing), and `crates/bbcore/src/actuator.rs:38-255` maps normalized `[f32; 9]` commands to PWM duties, yet no multi-domain outer-loop/mixer maps `SafeEnvelope` onto vehicle actuation (`crates/bbcore/src/lib.rs:5-36`) and `crates/bbsim` (`src/lib.rs:3-5`, `src/fault_soak.rs:224-239`) still emits hardcoded identity `quat_wxyz = [1, 0, 0, 0]`, zero body rates, and `[0, 0, -9.806_65]` accel (`git log -S 'SitlPhysics'`, `'Wgs84Origin'`, and `'current_ned_m_s'` are all empty). While bench hardware is still unavailable (`#9` `M1.4b` deferred), `#22` (`M0.2`/`M0.3` seed, Slice 1 of `#21`) delivers deterministic laptop-only 6-DOF Quadcopter, Rover, and USV SurfaceBoat (Fossen crab-angle current drift) SITL physics plus WGS84 local-tangent projection, directly unblocking `#24` (`M1.5b` live `:14550` multi-vehicle SITL runner) and `#25` (`M0.4` `.mcap` & Foxglove telemetry).

## What Changes

- Add deterministic multi-domain outer-loop / control-allocation seed (`bbcore::mixer` or `bbsim::physics` per `OPEN-Q-1`) mapping `SafeEnvelope` + body feedback onto bounded actuation across `VehicleDomain::{Quadcopter, Rover, SurfaceBoat}` (`#![no_std]`, `#![forbid(unsafe_code)]`, zero heap where shared in `bbcore`) with disarmed zero-motion interlock and roll/pitch/steering desaturation priority over throttle.
- Add `crates/bbsim/src/physics.rs` (`SitlConfig`, `Wgs84Origin`, `Wgs84Pose`, `VehicleState`, `SitlVehicle`) providing fixed-timestep (`dt_us`) deterministic integration for `Quadcopter` (thrust, linear drag, tilt/rate tracking, ground clamp), `Rover` (planar steer/yaw-rate kinematics, lateral/longitudinal tire damping, `z = 0` constraint), and `SurfaceBoat` (first-principles Fossen surge/sway/yaw hydrodynamic damping + configurable `current_ned_m_s: [f32; 2]` crab-angle drift), plus `f64` WGS84 ellipsoidal (`M(phi)`, `N(phi)`) local-tangent projection (`lat_deg_e7`, `lon_deg_e7`, `alt_mm`, `relative_alt_mm`, `hdg_cdeg`).
- Couple `VirtualReflexNode` (`crates/bbsim/src/fault_soak.rs:48-249`) to `SitlVehicle` so `McuTelemetry` streams live simulated `quat_wxyz`, `body_rates_rad_s`, and `accel_body_m_s2` without regressing existing `M1.4a` `100,000`-tick fault-soak invariants.

## Capabilities

### New Capabilities
- `sitl-physics`: Deterministic multi-domain `SafeEnvelope` outer-loop/mixer seed, fixed-timestep 6-DOF `Quadcopter`/`Rover`/`SurfaceBoat` (Fossen current-drift crab angle) physics, `f64` WGS84 local-tangent projection, and `VirtualReflexNode` live `McuTelemetry` coupling.

### Modified Capabilities
- None under `OPEN-Q-2` Option A (`firmware-bsp` modified only if `OPEN-Q-2` selects Option B).

## Impact

- `crates/bbcore/src/{lib.rs,mixer.rs}` (if `OPEN-Q-1` Option A) and `crates/bbsim/src/{lib.rs,physics.rs,fault_soak.rs}` (`0` new external Cargo dependencies; reuses workspace `nalgebra`/`num-traits` `libm`).
- Clean-room first-principles rigid-body kinematics, Fossen USV hydrodynamics, WGS84 geodesy, and Tier-1 BSD-3 `PX4` / MIT `QUICKSILVER` lineage (`PROVENANCE.md`); zero GPLv3 sources. Closes `#22` and unblocks `#24` and `#25`.
