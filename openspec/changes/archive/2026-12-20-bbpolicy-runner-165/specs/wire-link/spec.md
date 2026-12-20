## ADDED Requirements

### Requirement: Atomic joint telemetry timestamp observation and non-blocking policy tap publication
`bbnav::trunk::CompanionTrunkCore` SHALL stamp `latest_joint_telemetry_rx_companion_us` on `McuFrame::JointTelemetry`, clear it with `latest_joint_telemetry` in `invalidate_boot_session()`, and expose `joint_telemetry: Option<(JointTelemetry, u64)>` in `TrunkStateObservation`. `TrunkCommandHandle` SHALL publish policy observation and action records through the existing non-blocking tap with monotonic `log_time`, doing zero work when the tap is disabled.

#### Scenario: Boot invalidation clears joint telemetry timestamp atomically and tap stays monotonic with zero disabled work
- **WHEN** `CompanionTrunkCore` receives `McuFrame::Telemetry` and `McuFrame::JointTelemetry` at `rx_companion_us = 100_000`, then undergoes a boot session invalidation (regressed uptime or changed MCU `Hello`), and subsequently publishes policy observation and action tap events with the tap enabled vs disabled
- **THEN** `observe_state()` exposes `Some((jt, 100_000))` before invalidation and `None` atomically alongside incremented `boot_session_epoch` after invalidation, published tap events never block or move `log_time` backwards, and a disabled tap (`tap_capacity: None`) performs zero tap payload construction or publication
