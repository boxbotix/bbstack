# Proposal: Trunk CTS-Stall Bound and Simulator Fidelity Limits (#55 remainder)

Track: `design` (touches `crates/bbnav/src/trunk.rs`, a safety-path file, and two capabilities: `wire-link`, `sitl-physics`)
Addresses: #55 (the four items under "Remaining" in its audit #81 status)
Author: `claude` (`opus`, `high`)
Approved-by: coby (2026-11-27) sha256:e43371abbb55

## Decisions you are making by approving

- When the flight controller stops accepting bytes from the companion computer but keeps sending its own telemetry back (a one-way flow-control stall), nothing new is built: the flight controller stops hearing commands, falls into its own failsafe within a fifth of a second (rover brakes, boat cuts thrust, quad descends level), and the companion stops producing commands about one second later when its clock lock lapses. When the stall clears, the backlog of old bytes goes out in a short burst and the flight controller throws the old commands away by their age, so the vehicle stays in failsafe until a fresh command arrives. The limit is written down in the code and pinned by a test. (OPEN-Q-1)
- When the simulated ground rover is told to turn while it is standing still, it no longer spins on the spot: it turns only while rolling, tightest at about a 3 m circle, and reversing with the wheels turned swings the nose the opposite way from driving forward, like a car. Simulated turns at a given steering input become gentler at low speed. This only changes the simulator; no real vehicle moves differently. (OPEN-Q-2)
- With the car-like rover, the simulator exposes a real gap in the shared rover controller: told to drive in a direction more than a quarter-turn away from where it points, a stopped car-like rover turns its wheels but never pulls away. This change does not fix the controller; it opens a separate safety-path issue for it and moves the one simulator test that relied on spinning in place to a reachable direction. A real skid-steer rover is unaffected; a real car-like rover with today's controller would sit still in that case. (OPEN-Q-3)
- When one simulator step is handed more than a tenth of a second at once, the simulator still integrates only the first tenth, but it now counts the time it skipped so a test or soak run can see it rather than silently running slow. (OPEN-Q-4)
- The simulator's description in the architecture document and in its own code stops calling it a full six-degree-of-freedom model and lists what it leaves out: no inertia or gyroscopic coupling, no motor lag, linear drag only, flat ground and water, and controllers fed perfect state with no sensor noise.

## Why

#55's audit status (2026-11-26) leaves four items open after #76 and #62: the CTS-only stall has no explicit bound (`crates/bbnav/src/trunk.rs:437-455` purges only on RX silence), the rover yaws at zero speed (`crates/bbsim/src/physics.rs:546-547`, DoD 2 unchecked), `step()` drops time past 100 ms silently (`physics.rs:394-396`) while the mux clock advances (`crates/bbsim/src/fault_soak.rs:245-261`), and the "6-DOF" label overstates the model (`docs/ARCHITECTURE.md:32`, `physics.rs:3`).

## What Changes

- `bbnav::trunk`: a `// shortcut:` at the sync-age lock expiry naming the CTS-only stall bound, and a core-level test that RX-alive / Pong-silent traffic clears the lock and stops command encoding past `DEFAULT_MAX_SYNC_AGE_US`. No behaviour change (OPEN-Q-1 Option B).
- `bbsim::physics`: rover yaw-rate target becomes forward speed × steering × fixed max curvature (`ROVER_MAX_YAW_RATE_RAD_S / ROVER_MAX_SPEED_M_S`) (OPEN-Q-2 Option A); `SitlVehicle` gains a cumulative `dropped_time_us()` accessor (OPEN-Q-4 Option A); module doc lists fidelity limits.
- `docs/ARCHITECTURE.md` bbsim row and the `sitl-physics` spec Purpose name the limits.
- A new GitHub issue for the rover mixer's beyond-90° standstill deadlock (OPEN-Q-3 Option A).

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `wire-link`: adds the CTS-only stall bound requirement.
- `sitl-physics`: adds rover curvature-limited yaw and step dropped-time reporting requirements.

## Impact

- `crates/bbnav/src/trunk.rs` (comment + test only), `crates/bbsim/src/physics.rs`, `docs/ARCHITECTURE.md`, `openspec/specs/{wire-link,sitl-physics}/spec.md`. `crates/bbcore` is not edited; `crates/bbsim/src/fault_soak.rs` (in flight in #96) is not expected to be.
