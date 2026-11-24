# Proposal: `failsafe-policy-31-32` — RC-Loss Policy, Pre-Arm Command Gate, Airborne Latch & Domain `P4` Failsafe Actions

Track: `design` (alters arming, RC-loss authority retention, airborne remote disarm, and `P4` failsafe actuation on the safety path)
Addresses: #31, #32 (Parent epic: #30 — Pre-bench safety & architecture hardening)
Author: `gemini` (`gemini-4-carbon`, `low`)
Approved-by: coby (2026-11-24) sha256:cf2deea7c01f

## Why

`crates/bbcore/src/mux.rs:778-793,845-849` disarms immediately whenever the 2.4 GHz RC link drops for more than `150 ms` or reports zero link quality, cutting motors in mid-air even while a healthy companion controls the vehicle (`#31`). Conversely, `mux.rs:795-807` lets an operator arm at idle with RC override off and no companion connected, landing in armed `P4` where `crates/bbcore/src/mixer.rs:297-300,350-351` commands `50%` hover throttle on a quadcopter (`#32`). Now that `#33` decoupled `CommandMux` onto internal `bbcore` sum types, `#31` and `#32` can encode the owner-ruled RC-loss, pre-arm, airborne-latch, and domain `P4` failsafe policies before bench actuators are wired and without adding `bbwire` variants ahead of `#34`.

## What Changes

- Add a provisioning-only RC requirement parameter in `crates/bbcore/src/param.rs` (wired into `CommandMux` in `firmware/bbpilot/src/main.rs`, never writable over the companion trunk) and update `CommandMux` so RC loss while armed never disarms directly (`OPEN-Q-1`).
- Gate arming on an active command source (RC override on or a healthy companion), track a pre-estimator launch/airborne latch from sustained propulsion demand, auto-disarm after `10 s` if left armed on the ground without launching, and route airborne remote companion disarm into `P4` failsafe instead of a mid-air motor cut (`OPEN-Q-2`).
- Replace `P4` quad hover-hold with domain failsafe actions in `crates/bbcore/src/{mux.rs,mixer.rs}`: attitude-only quadcopter level descent, rover zero-throttle braking, surface boat zero thrust, and immediate disarm when on the ground or when each failsafe timer completes (`OPEN-Q-3`).

## Decisions you are making by approving

- **2.4 GHz RC link lost for more than 150 ms (or link quality drops to zero) while armed:** Instead of cutting motors immediately, a default RC-required vehicle drops control to MCU standalone failsafe (`P4`) even if the companion is still talking; a vehicle provisioned as RC-optional keeps flying/driving under its healthy companion and enters `P4` only if the companion is also lost.
- **2.4 GHz RC link returns while the vehicle is still armed:** Flipping or holding the RC override switch on retakes manual pilot control immediately without cycling the arm switch; flipping or holding the physical RC arm switch off cuts motors and disarms immediately on all vehicles (including RC-optional vehicles).
- **Arming on the ground with RC override off and no healthy companion:** The vehicle refuses to arm and motors stay off; once a valid control source is present, the pilot must cycle the arm switch off and back on at idle to arm.
- **Armed on the ground without taking off or driving away (`OPEN-Q-2`):** Motors stay at ground idle (never jumping to hover thrust under position-hold on the ground) and automatically disarm after 10 seconds of inactivity; if `P4` failsafe triggers before launch, the vehicle disarms immediately instead of descending or braking.
- **Entering `P4` failsafe (or receiving a remote companion disarm) after launch (`OPEN-Q-3`):** A remote companion disarm on the ground cuts motors immediately, whereas in flight or underway it triggers `P4`: a quadcopter levels roll/pitch with zero yaw rate at fixed sub-hover descent thrust until touchdown or timeout and then disarms; a rover brakes to a stop and disarms after its stop timeout; a boat sets thrusters to neutral zero thrust and disarms after its settle timeout.

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `crsf-mux`: Enforce RC-required vs RC-optional RC-loss transitions, immediate armed `P1` override recovery, physical RC arm-low veto, active-command-source arm gate, launch latch, `10 s` ground auto-disarm, airborne remote-disarm `P4` routing, and timed `P4` disarm (`OPEN-Q-1..3`).
- `param-store`: Persist the provisioning-only RC requirement flag in `ParamBlock` payload byte `41` (`0x00` default = RC required, binary-compatible with existing `BBPM` v1 Flash slots).
- `sitl-physics`: Implement attitude-only quadcopter level descent, rover failsafe braking, and boat zero-thrust failsafe in `bbcore::mixer` with `SitlVehicle` coverage (`OPEN-Q-2..3`).
- `fault-soak`: Update `bbsim::fault_soak` and `bbnav::soak` harnesses for the active-command-source pre-arm gate and domain `P4` failsafe actions.

## Impact

- `crates/bbcore/src/{lib.rs,param.rs,mux.rs,mixer.rs}`, `firmware/bbpilot/src/main.rs`, `crates/bbcrsf/src/{ghst.rs,rc_link.rs}`, `crates/bbsim/src/{fault_soak.rs,physics.rs}`, and `crates/bbnav/src/{soak.rs,mavlink.rs}` (`crates/bbwire` wire frames untouched; the one-shot `bbwire` `ArmRequest` frame lands with/after `#34` per `#30` and `#31`).
