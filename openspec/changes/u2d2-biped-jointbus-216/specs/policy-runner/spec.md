## ADDED Requirements

### Requirement: Companion-clock local `U2D2` `JointTelemetry` fusion into `50 Hz` `PolicySupervisor` and `U2D2` `Biped` deadman crouch
`bbnav::policy` SHALL tag `JointTelemetry` with `JointClockDomain::{Mcu, Companion}` so `Mcu` frames keep `ClockSyncBounds` validation while local `Companion` frames validate directly against `now_companion_us` within the `50 ms` (`50_000 us`) budget. With `--dxl-serial` + `--bblink-ipc` on `Biped`, `>= 300 ms` `Walk` deadman or `LinkState::Unavailable` SHALL trigger `CrouchSafe` (`700 ms` -> `0 W`), keeping `Stand` and non-`U2D2` `#168` behavior intact.

#### Scenario: Local `U2D2` `Companion`-clock `JointTelemetry` fuses with `ARK FPV` IMU inside the `50 ms` budget and `U2D2` `Biped` deadman crouches to `0 W`
- **WHEN** `PolicySupervisor` runs at `50 Hz` fusing `ARK FPV` `McuTelemetry` (with large MCU clock offset) and local `Companion`-clock `JointTelemetry` across healthy ticks, `50_000` vs `50_001 us` age, future timestamps, and active faults
- **AND** `U2D2` `Biped` `Walk` experiences `>= 300 ms` velocity silence or `LinkState::Unavailable`
- **THEN** healthy ticks emit exact golden-oracle `LeggedJointTargets` while stale, future, or faulted local joints fail closed and zero `prev_action`
- **AND** `U2D2` `Biped` `>= 300 ms` deadman or link loss transitions immediately to `CrouchSafe` (`700 ms` -> `0 W`) without altering non-`U2D2` `#168` `bblink` behavior
