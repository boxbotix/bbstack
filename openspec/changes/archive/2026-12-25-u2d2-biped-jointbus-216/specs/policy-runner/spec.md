## ADDED Requirements

### Requirement: Companion-clock local `U2D2` `JointTelemetry` fusion into `50 Hz` `PolicySupervisor` and `U2D2` `Biped` deadman crouch
`bbnav::policy` SHALL tag `JointTelemetry` with `JointClockDomain::{Mcu, Companion}` so `Mcu` keeps `ClockSyncBounds` while local `Companion` validates directly at entry and staging (`50_000 us` bounded passes, `50_001 us` fails; `49_995` vs `49_996 us` raw at `100 ppm`). With `--dxl-serial` + `--bblink-ipc` on `Biped`, `>= 300 ms` `Walk` silence or `LinkState::Unavailable` SHALL trigger `CrouchSafe` (`700 ms` -> `Torque Enable = 0`), keeping `Stand` and non-`U2D2` intact.

#### Scenario: Local `U2D2` `Companion`-clock `JointTelemetry` enforces bounded `50_000` vs `50_001 us` age at entry and staging and `U2D2` `Biped` deadman crouches
- **WHEN** `PolicySupervisor` runs at `50 Hz` fusing `ARK FPV` `McuTelemetry` (with large MCU clock offset) and original local `Companion`-clock `JointTelemetry` across healthy ticks, `49_995 us` (`50_000 us` bounded) vs `49_996 us` (`50_001 us` bounded) raw age at entry and staging, future timestamps, and active faults
- **AND** `U2D2` `Biped` `Walk` experiences `>= 300 ms` silence or `LinkState::Unavailable`
- **THEN** healthy and `49_995 us` (`50_000 us` bounded) ticks emit exact golden-oracle `LeggedJointTargets` while `49_996 us` (`50_001 us` bounded), future, missing, or faulted local joints fail closed and zero `prev_action`
- **AND** `U2D2` `Biped` `>= 300 ms` `Walk` silence or link loss transitions immediately to `CrouchSafe` (`700 ms` -> `Torque Enable = 0`) while preserving `Stand` without a `Walk` stream and non-`U2D2` `#168` `bblink` behavior
