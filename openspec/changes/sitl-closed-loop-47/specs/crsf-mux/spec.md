## ADDED Requirements

### Requirement: Shared MCU per-tick input ordering for firmware and SITL
The MCU's per-tick mux input step SHALL be one host-testable `no_std` function, called by `firmware/bbpilot` at every site that steps `CommandMux` and by `bbsim::VirtualReflexNode`, that applies every pending RC snapshot in arrival order (including intermediate `link_quality == 0` disconnects), then at most one companion command, the newest received since the previous step, then calls `CommandMux::step(now_us)` once; and RC snapshots SHALL be converted to `CrsfInput` by one shared mapping.

#### Scenario: Two companion commands between ticks apply only the newer one, after RC
- **WHEN** within one tick an RC disconnect snapshot then a recovered override-on snapshot are pending, and two valid advancing `CompanionCommand`s (first `TeleopVelocity` with north `1.0 m/s`, then `Disarmed`) were received
- **THEN** the shared step feeds both RC snapshots in that order, feeds only the `Disarmed` command, steps the mux once, and the resulting authority and setpoint equal those of a reference mux fed the same RC snapshots and only the `Disarmed` command
