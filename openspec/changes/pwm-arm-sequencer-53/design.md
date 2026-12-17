# Design: Delete unused PWM arm sequencer and identity boot-counter helper

## Context

- `crates/bbcore/src/actuator.rs:16,285-439,1002-1344`, `crates/bbcore/src/lib.rs:13-20`: `ACTUATOR_TIMER_BANKS`, `ArmLatchState`, `StageDirective`, and `PreloadArmSequencer` (added in `361b341`, touched in `a34e0ba`/`5ff165a` per `git log -S`). `stage_command` (`:374-402`) resets `bank_latched` and sets `clear_timer_uif_after_stage = true` whenever `pending_duties != *duties`, so a live `1 kHz` controller updating duties faster than the `400 Hz` (`2.5 ms`) or `50 Hz` (`20 ms`) PWM period starves arming indefinitely.
- `crates/bbcore/src/actuator.rs:161-175,958,1414,1450,1736`: `inactive_boot_counter(max_compare: u32) -> u32` (added in `361b341`, touched in `5ff165a` per `git log -S`) returns `max_compare` unchanged; sole production caller is `firmware/bbpilot/src/bsp/ark_h7.rs:293`.
- `firmware/bbpilot/src/bsp/ark_h7.rs:156-193,291-294,366-369,505-534,1690-1723,1781-1816,1870-1961,2086-2092,2142` and `firmware/bbpilot/src/bsp/lucid_h7.rs:8-10,26-48,107-131,151-192,225-233`: `apply_actuators(true, ...)`, `poll_arm_latch()`, and `ArmInterlock::set_drive_low(true)` have zero callers anywhere in the tree (`git grep` + `git log -S`). Every production caller (`main.rs:128,211,232`, `ark_h7.rs:1853,1883,1957`, `lucid_h7.rs:142,160,190`) calls `enforce_disarmed()` / `armed = false`.
- `crates/bbcore/src/param.rs:17,461-482,2693-2763,3843-3961,4330-4344,5067-5096,6743-6896`: `ensure_disarmed_for_param_save`, `DisarmedActuatorGuard`, and `disarmed_reconfigure_target` take `ArmLatchState` / `latch_disarmed` alongside `armed: bool`. `git log -S "fingerprint" crates/bbcore/src/param.rs` confirms `f00c8d1` (`#37`/`#38`, PR `#77`) already deleted `StaleWriter` and `read_slot_fingerprint`.
- `firmware/bbpilot/src/main.rs:12,102-105,231-233`, `firmware/bbpilot/src/rc.rs:14,70`, `openspec/specs/firmware-bsp/spec.md:31-36,53-58,68,72-76`: `main.rs:231` tracks the intentional Phase 1 shortcut keeping `PE6` high-Z until bench bring-up and `M2.1` EKF arrive; `firmware-bsp/spec.md` still requires the uncalled `apply_actuators(true, ...)` / `poll_arm_latch()` preload sequencer and names `inactive_boot_counter`.

## Goals / Non-Goals

- **Goals:** Leave zero arming code paths without a caller and a test (`#53` DoD); delete `PreloadArmSequencer` and its uncalled BSP arming surface; delete `inactive_boot_counter` while preserving exact `CNT = ARR` timer parking before `CCxE`/`MOE`/`CEN`; simplify `param.rs` disarmed guards and align `firmware-bsp/spec.md` with actual Phase 1 hardware behavior (replacing the obsolete re-arm scenario title with `"Boot and disarmed PWM reconfiguration prevent pre-start pulse stretch"`).
- **Non-Goals:** Unlocking physical `PE6` (`nARMED`) actuation before `M2.1`/`M2.3`, implementing DShot (`M3.2`), altering `CommandMux` or `#31`/`#32`/`#41` policy, or touching `param.rs` fingerprinting (already deleted in `#38`).

## Decisions

### Decision 1: Delete the unused PWM arm sequencer and uncalled arming API vs. reduce it to one UEV per bank

- **Option A (Recommended; ruled by design-question judge `PR #155#issuecomment-7807293493`):** Delete `ACTUATOR_TIMER_BANKS`, `ArmLatchState`, `StageDirective`, `PreloadArmSequencer`, and its unit test (`actuator.rs:16,285-439,1002-1344`; `lib.rs:13-20`). Simplify `ensure_disarmed_for_param_save(armed: bool)`, `DisarmedActuatorGuard { armed, current_config }`, and `BootParamState::disarmed_reconfigure_target(current, armed)` (`param.rs:463-482,2697-2763`). In `ark_h7.rs` and `lucid_h7.rs`, delete `Board.sequencer`, `arm_latch_state`, `apply_actuators_split`, `apply_actuators`, `poll_arm_latch`, `ActuatorOutputs::{clear_all_uif, take_bank_uifs}`, `PwmBank::clear_uif`, and `lucid_h7::STUB_MAX_DUTIES`; replace `ArmInterlock::set_drive_low(bool)` with `ArmInterlock::ensure_disarmed(&mut self)` (holding `PE6` floating high-Z `Pull::None` with no dead drive-low branch); on ARK keep `arm.ensure_disarmed()` **before** `actuators.stage_disarmed()` in `Board::enforce_disarmed()` and `step_imu_1khz_servicing_rc`, retaining armed checks for parameter writes and RC switching. Update `main.rs:102-105,231`, `rc.rs:14,70`, and `specs/firmware-bsp/spec.md` (replacing the obsolete re-arm requirement/scenario via `REMOVED` + `ADDED` with scenario `"Boot and disarmed PWM reconfiguration prevent pre-start pulse stretch"` and updating `actuator.rs:943`'s `// spec:` shorthand).
  - *Cost:* Net deletion of ~520 lines across `bbcore` and `bbpilot`; updates ~15 guard call sites in `param.rs`/`actuator.rs`/`ark_h7.rs`/`lucid_h7.rs`/`main.rs`.
  - *Blast radius:* Zero change to live Phase 1 hardware behavior (`PE6` stays high-Z, all 9 PWM pins stay at zero pulses during parameter load or on load failure and at disarmed pulse widths once loaded, and `emergency_safe_actuators` is unchanged); removes unused public `bbcore` symbols and simplifies `param.rs` disarmed guards.
  - *Forecloses:* Keeping a pre-built PWM arm sequencer in tree before `M2.3` surface actuation is wired; `M2.3` (50 Hz PWM) or `M3.2` (DShot) will introduce a tested arming transition alongside its first real caller.
- **Option B:** Reduce `PreloadArmSequencer` to "one update event per bank after the disarm-to-arm edge" (drop `pending_duties` so duty changes while pending still write `CCRx` without resetting `bank_latched` or clearing `UIF`) and keep `apply_actuators` / `poll_arm_latch` in `ark_h7.rs` and `lucid_h7.rs`.
  - *Cost:* Keeps ~150 lines of sequencer/BSP code plus ~250 lines of tests.
  - *Blast radius:* Fixes the live-controller starvation bug, but leaves `apply_actuators(true, ...)` and `poll_arm_latch()` with zero production callers while `main.rs:231` stays disarmed, missing `#53`'s DoD ("No arming code path without a caller and a test").
  - *Forecloses:* Satisfying `#53`'s zero-uncalled-arming-path DoD without prematurely unlocking `PE6` in Phase 1.
- **Adopter seam:** `bbcore` no longer exports `PreloadArmSequencer`, `ArmLatchState`, `StageDirective`, or `ACTUATOR_TIMER_BANKS`; `ensure_disarmed_for_param_save(armed)` and `disarmed_reconfigure_target(current, armed)` take `armed: bool` only and `DisarmedActuatorGuard` drops `latch_state`. Future `M2.3`/`M3.2` actuation work must wire arming alongside its caller and tests (and gate `save_params_if_changed` and `poll_rc_bus_switch` on any multi-state arming latch it introduces); doing nothing leaves Phase 1 firmware safely disarmed.

### Decision 2: Delete `inactive_boot_counter` and pass `max_compare` directly vs. keep a private helper

- **Option A (Recommended; ruled by design-question judge `PR #155#issuecomment-7807293493`):** Delete `inactive_boot_counter` from `crates/bbcore/src/actuator.rs:161-175` and `crates/bbcore/src/lib.rs:19`. Call `T::park_counter_at(timer, max_compare)` directly at `firmware/bbpilot/src/bsp/ark_h7.rs:293` after `UG = 1` and before enabling `CCxE`, `MOE`, or `CEN` (keeping the ordering comment explaining why stopped `CNT = ARR >= CCR` holds PWM Mode 1 inactive until rollover). Update the 4 test lines in `actuator.rs:958,1414,1450,1736` to assign `arr` directly (preserving all `Rm0433UpcountPwmModel` tests), and remove the `inactive_boot_counter` parenthetical from `ark_h7.rs:196,232,291` and `specs/firmware-bsp/spec.md`.
  - *Cost:* Deletes ~18 lines; 1-line edit at 5 call sites.
  - *Blast radius:* Zero behavioral or binary change (`max_compare` compiles identically); removes a public identity wrapper from `bbcore`.
  - *Forecloses:* Nothing; boot counter parking stays identical.
- **Option B:** Move `inactive_boot_counter` to a private helper inside `firmware/bbpilot/src/bsp/ark_h7.rs`.
  - *Cost:* Retains an identity function instead of removing it.
  - *Blast radius:* Leaves indirection contrary to `#53` Scope ("Delete `inactive_boot_counter`").
  - *Forecloses:* Deleting the wrapper cleanly.
- **Adopter seam:** `bbcore::inactive_boot_counter` is removed; `PwmBank::configure_disarmed_locked` continues to park `CNT = ARR` (`max_compare`) directly, so callers need no changes.

## Risks / Trade-offs

- **Standing rulings:** Preserves `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` § 5 with zero runtime behavior change on Phase 1 hardware.
- **Evidence level:** Verification is `modelled` (host unit tests and non-destructive scoped mutation checks on `param.rs` disarmed guards / `actuator.rs`) and `compile-checked` (`bsp-ark-h7` and `bsp-lucid-h7` debug + release ELFs via `task check:firmware`); physical `PE6` and PWM waveform checks remain `measured` on bench (`#56`).
- **Future actuation wiring:** Because `PreloadArmSequencer` is removed, `M2.3` (Rover/Boat 50 Hz PWM) must explicitly design and verify stale-compare exclusion and progress under changing duties when adding the first live PWM arming caller.

## Migration Plan

1. Obtain proposal approval on `proposal.md`, `design.md`, and `specs/firmware-bsp/spec.md` at the new `ateam state spec-queue` digest, clearing Task 1's hold.
2. Execute Tasks 2–4 across `bbcore` and `firmware/bbpilot` with independent-oracle tests and scoped mutation checks, keeping the spec delta in `openspec/changes/pwm-arm-sequencer-53/specs/firmware-bsp/spec.md` until archive.
3. Pass `task verify`, complete cross-provider review, archive `openspec/changes/pwm-arm-sequencer-53/` (applying the `firmware-bsp` delta into `openspec/specs/firmware-bsp/spec.md` in one docs-only commit), and wait on coordinator merge release. Rollback: `git revert` the squash commit.

## Open Questions

None remaining. Both design questions were ruled by design-question judge `codex` (`gpt-6.3-astra`, `medium`) at [PR #155 comment 7807293493](https://github.com/boxbotix/bbstack/pull/155#issuecomment-7807293493) (head `687de9dac0efceac75c7b61b7f35940b2117c03b`):
- **Decision 1 — Ruled Option A:** Delete `PreloadArmSequencer` and uncalled arming paths completely, keep `PE6` floating high-Z before staging all nine disarmed duties on ARK, retain armed checks for parameter writes and RC switching, and replace the re-arm scenario title with `"Boot and disarmed PWM reconfiguration prevent pre-start pulse stretch"`.
- **Decision 2 — Ruled Option A:** Delete `inactive_boot_counter` and pass `max_compare` directly to `T::park_counter_at(timer, max_compare)` after `UG = 1` and before enabling `CCxE`/`MOE`/`CEN`, keeping the ordering comment and timer-model tests.

`Hold: OPEN-Q proposal awaits owner approval` remains open for proposal approval at the updated `ateam state spec-queue` digest.
