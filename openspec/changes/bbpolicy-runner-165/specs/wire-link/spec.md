## ADDED Requirements

### Requirement: Atomic joint telemetry timestamp observation and non-blocking policy tap publication
`bbnav::trunk::CompanionTrunkCore` SHALL stamp `latest_joint_telemetry_rx_companion_us` on `McuFrame::JointTelemetry`, clear it with `latest_joint_telemetry` in `invalidate_boot_session()`, and expose `joint_telemetry: Option<(JointTelemetry, u64)>` in `TrunkStateObservation`. `TrunkCommandHandle` SHALL publish `TrunkTapEvent::{PolicyObservation, PolicyAction}` non-blockingly with monotonic `log_time` while keeping `tap_capacity: None` silent.

#### Scenario: Boot invalidation clears joint telemetry timestamp atomically and tap stays monotonic
- **WHEN** `CompanionTrunkCore` receives `McuFrame::Telemetry` and `McuFrame::JointTelemetry` at `rx_companion_us = 100_000`, then undergoes a boot session invalidation (regressed uptime or changed MCU `Hello`), and subsequently publishes policy observation and action tap events
- **THEN** `observe_state()` exposes `Some((jt, 100_000))` before invalidation and `None` atomically alongside incremented `boot_session_epoch` after invalidation, and published tap events never block or move `log_time` backwards
