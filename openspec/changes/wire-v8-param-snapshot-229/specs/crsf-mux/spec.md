## ADDED Requirements

### Requirement: Drift-free CommandMux arm_blockers bitmask equivalent to pre-arm gates
`bbcore::CommandMux` SHALL expose `arm_blockers(&self, now_us: u64, vehicle_stationary: bool) -> u16` derived directly from its own `config`, `fresh_rc`, neutral companion setpoint, `seen_clean_disarm`, `seen_companion_disarm`, and `vehicle_stationary` checks with zero arming or failsafe behavior change, returning `0` when armed and keeping `ARM_BLOCKER_RC_ARM_SWITCH_LOW` distinct; `bbcore::param` SHALL convert `BootParamState` and `ParamBlock` to/from `bbwire::ParamSnapshot`.

#### Scenario: Arm-gate equivalence across both RcPolicy modes and all five domains plus ParamSnapshot conversion
- **WHEN** `CommandMux::arm_blockers(now_us, vehicle_stationary)` runs across all five domains for unloaded params, `RcPolicy::Required` (lost RC, stale link stats, non-idle propulsion, hot switch, pending clean disarm, non-neutral companion, override-on ready, companion-neutral ready, moving vs stationary), `RcPolicy::Optional` (missing disarm, low-switch veto, absent RC, override veto, non-neutral, moving, ready), and armed states
- **AND** `BootParamState::to_wire_snapshot` and `ParamBlock::from_wire_snapshot` run on valid `Loaded` blocks, all non-`Loaded` statuses, and invalid field mutations
- **THEN** armed states return `0`; under `RcPolicy::Optional` (valid fresh request, locked clock), `arm_blockers == 0` iff `request_network_arm_at` returns `Ok(())`; under `RcPolicy::Required`, `arm_blockers & !ARM_BLOCKER_RC_ARM_SWITCH_LOW == 0` (stationary; also masking `VEHICLE_NOT_STATIONARY` when moving) iff raising `arm_switch_active` arms `update_crsf`
- **AND** `to_wire_snapshot` emits `values: Some(...)` iff `Loaded`, and `from_wire_snapshot` round-trips valid blocks losslessly while rejecting invalid enums, rates, scales, or gains
