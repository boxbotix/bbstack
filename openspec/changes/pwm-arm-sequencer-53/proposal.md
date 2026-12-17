# Proposal: Delete unused PWM arm sequencer and identity boot-counter helper

Track: `design` (removes unused arming code and boot-counter helper across safety-path and boot-path files `crates/bbcore/src/{actuator.rs,param.rs,lib.rs}` and `firmware/bbpilot/src/{main.rs,rc.rs,bsp/ark_h7.rs,bsp/lucid_h7.rs}`, and updates `openspec/specs/firmware-bsp/spec.md`)
Addresses: #53
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by: coby (2026-12-17) sha256:261099de3f37

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the flight controller boots, runs its main control loop, or saves parameters while disarmed:** the unused pulse-width arming sequencer and uncalled arming routines are deleted completely rather than kept in a reduced form, so the hardware arming line remains released and disarmed before disarmed actuator duties are staged and every actuator output stays in its safe disarmed state just as today, with no uncalled arming code remaining in the firmware; physical arming will be added together with its caller and test when live actuator control is wired in a later phase.
- **When the flight controller initializes or reconfigures its output timers at boot or after a disarmed parameter change:** the one-line identity helper that returned the counter park value unchanged is removed and the timer counter is still parked at the same inactive position before outputs are enabled, so the physical outputs stay low until the first clean pulse with zero change in vehicle behavior.

## Why

Unused arming machinery and a trivial wrapper remain on the safety path:
- `PreloadArmSequencer` (`crates/bbcore/src/actuator.rs:285-439`) and its BSP methods `apply_actuators(true, ...)` / `poll_arm_latch()` (`firmware/bbpilot/src/bsp/ark_h7.rs:1898-1946`, `lucid_h7.rs:170-182`) have zero production callers; `main.rs:231-232` intentionally locks the board disarmed until bench hardware and attitude fusion arrive. Moreover, `stage_command` (`actuator.rs:374-402`) resets per-bank latches on any duty change, so a live controller updating duties faster than the timer period can starve arming indefinitely.
- `inactive_boot_counter` (`crates/bbcore/src/actuator.rs:161-175`) is a one-line identity function (`max_compare`) under an 11-line doc comment with one production call site (`ark_h7.rs:293`).
- The third item noted in `#53` (stale-writer fingerprinting in `param.rs`) was already deleted in `#38` (`f00c8d1`).

## What Changes

- Delete `ACTUATOR_TIMER_BANKS`, `ArmLatchState`, `StageDirective`, `PreloadArmSequencer`, and `inactive_boot_counter` from `crates/bbcore/src/{actuator.rs,lib.rs}` (plus the sequencer test, while keeping the timer-parking and duty-mapping tests with direct `arr` parking).
- Simplify `bbcore::param` disarmed guards (`ensure_disarmed_for_param_save`, `DisarmedActuatorGuard`, `BootParamState::disarmed_reconfigure_target`) to check `armed: bool` directly without a separate latch state.
- Remove `Board::sequencer`, `arm_latch_state`, `apply_actuators`, `poll_arm_latch`, timer UIF polling helpers, and the uncalled `ArmInterlock` drive-low branch from `ark_h7.rs` and `lucid_h7.rs`, keeping `PE6` floating high-Z before staging all 9 disarmed PWM duties; update `main.rs`, `rc.rs` comments, and `openspec/specs/firmware-bsp/spec.md` (replacing the obsolete re-arm scenario with a disarmed boot and reconfiguration scenario).

Out of scope: unlocking physical `PE6` arming before `M2.1`/`M2.3`, adding DShot (`M3.2`), or modifying `param.rs` (fingerprinting already removed in `#38`).

## Impact

- `crates/bbcore/src/{actuator.rs,param.rs,lib.rs}`, `firmware/bbpilot/src/{main.rs,rc.rs,bsp/ark_h7.rs,bsp/lucid_h7.rs}`, `openspec/specs/firmware-bsp/spec.md`. No gate files touched.
