## ADDED Requirements

### Requirement: VirtualReflexNode active ParamBlock snapshot and arm_blockers emission
`bbsim::VirtualReflexNode` SHALL hold a real `BootParamState` matching its active `VehicleDomain`, `RcPolicy`, `RcReceiverMode::CrsfFullDuplex`, `BoardRotation::Identity`, `domain_actuator_config(domain).pwm_hz()`, and `DomainGains::SEED_DEFAULTS` (plus `with_boot_params` for custom or non-`Loaded` states), emit `CommandMux::arm_blockers` on `McuTelemetry`, and emit `McuFrame::ParamSnapshot` after `Hello`, at `1 Hz`, and on change.

#### Scenario: VirtualReflexNode emits active ParamBlock gains and live arm_blockers across Loaded and failure states
- **WHEN** `VirtualReflexNode` runs across all five domains (`RcPolicy::Required` and `Optional`, stationary vs moving, disarmed vs armed) and via `VirtualReflexNode::with_boot_params` in a non-`Loaded` failure state (`CorruptUnrecovered`)
- **THEN** outbound Wire v8 bytes emit `Hello` followed by `ParamSnapshot` carrying the real `ParamBlock` / `DomainGains` (`Some` when `Loaded`, `None` when non-`Loaded`) and repeat at `1 Hz`
- **AND** `McuTelemetry.arm_blockers` matches `CommandMux::arm_blockers`, reports `ARM_BLOCKER_PARAMS_NOT_LOADED` on non-`Loaded` boots, and clears to `0` when armed
