## ADDED Requirements

### Requirement: Shared MCU per-tick input ordering for firmware and SITL
The MCU's per-tick mux input step SHALL be one host-testable `no_std` function, called by `firmware/bbpilot` at every site that steps `CommandMux` and by `bbsim::VirtualReflexNode`, that applies every pending RC snapshot in arrival order (including intermediate `link_quality == 0` disconnects), then at most one companion command, the newest received since the previous step, then calls `CommandMux::step(now_us)` once; and RC snapshots SHALL be converted to `CrsfInput` by one shared mapping.

#### Scenario: RC applies in arrival order before the command, and only the newer of two commands applies
- **WHEN** an airborne RC-required quadcopter receives, in one tick, an RC disconnect then a recovered override-on frame (and, separately, the same two in reverse order); and an RC-optional rover receives `Disarmed` then `HoldPosition` before one tick
- **THEN** the in-order pair returns `DirectCrsfOverride` and the reversed pair runs `McuFailsafe(LevelDescent)`; a fresh teleop command gives companion authority on the tick it arrives; and the rover's network arm is refused for a missing prior `Disarmed` until the two commands arrive on separate ticks
