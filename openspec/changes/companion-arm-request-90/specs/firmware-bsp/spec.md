## ADDED Requirements

### Requirement: `ARK FPV` one-shot `ArmRequest` trunk delivery and `ImuSession` stationary gating
`firmware/bbpilot` SHALL pass session-checked `ArmRequestFrame` packets from `UART7` via consume-once `ARM_REQUEST_SIGNAL` into `bbcore::reflex::step_inputs` with `trunk::is_arm_clock_sync_confirmed` and an `ImuSession`-fed `StationaryDetector`, while keeping `PE6` high-Z (`board.enforce_disarmed()`, `McuTelemetry.armed == false`) and `bsp-lucid-h7` compile parity.

#### Scenario: Dual-BSP firmware builds link cleanly with one-shot `ArmRequest`, `ImuSession` stationary gate, and disarmed `PE6` invariant
- **WHEN** `task check:firmware` builds dev and release ELFs for `bsp-ark-h7` and `bsp-lucid-h7` on `thumbv7em-none-eabihf`
- **THEN** `firmware/bbpilot` wires `ARM_REQUEST_SIGNAL`, `trunk::is_arm_clock_sync_confirmed`, and `ImuSession`-fed `StationaryDetector` through `bbcore::reflex::step_inputs` with zero warnings, both ELFs link within Bank 1 (`< 0x0810_0000`), and `PE6` (`nARMED`) + all 9 PWM pins remain locked disarmed
