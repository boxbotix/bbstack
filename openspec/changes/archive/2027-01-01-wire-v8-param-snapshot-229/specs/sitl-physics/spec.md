## ADDED Requirements

### Requirement: VirtualReflexNode active ParamBlock snapshot and arm_blockers emission
`bbsim::VirtualReflexNode` SHALL derive one active `BootParamState` from `(VehicleDomain, RcPolicy)` (`CrsfFullDuplex`, `Identity` IMU, `domain_actuator_config(domain).pwm_hz()`, `DomainGains::SEED_DEFAULTS`) for both `CommandMux::from_boot_params` execution and Wire v8 reporting, emit `CommandMux::arm_blockers` on `McuTelemetry`, and queue `McuFrame::ParamSnapshot` via the existing `1 Hz` `Hello` (keeping failure-state injection in `#[cfg(test)]` fixtures).

#### Scenario: VirtualReflexNode emits active ParamBlock gains and live arm_blockers across Loaded and test failure fixtures
- **WHEN** `VirtualReflexNode` runs across all five domains (`RcPolicy::Required` and `Optional`, stationary vs moving, disarmed vs armed) and a `#[cfg(test)]` failure fixture exercises a non-`Loaded` boot state (`CorruptUnrecovered`)
- **THEN** outbound Wire v8 bytes emit `Hello` followed by one `ParamSnapshot` carrying the node's real active `ParamBlock` / `DomainGains` (`Some` when `Loaded`, `None` when non-`Loaded`) and repeat with the existing `1 Hz` `Hello`
- **AND** `McuTelemetry.arm_blockers` matches `CommandMux::arm_blockers`, reports `ARM_BLOCKER_PARAMS_NOT_LOADED` on the non-`Loaded` fixture, and clears to `0` when armed
