## ADDED Requirements

### Requirement: ARK FPV Wire v8 arm_blockers and ParamSnapshot emission (bsp-ark-h7)
On `bsp-ark-h7` (sole supported board feature after `b2d1211` removed `bsp-lucid-h7`), `firmware/bbpilot` SHALL install `boot_params.to_wire_snapshot()` into the `UART7` trunk endpoint at boot, emit `CommandMux::arm_blockers(now_mcu_us, vehicle_stationary)` computed under `RC_STATE` on `250 Hz` `McuTelemetry`, and emit `McuFrame::ParamSnapshot` queued via the existing `1 Hz` `Hello` while keeping `board.enforce_disarmed()` (`PE6` high-Z, all 9 PWM pins disarmed) unchanged.

#### Scenario: bsp-ark-h7 dev and release ELFs link cleanly with Wire v8 arm_blockers and ParamSnapshot emission
- **WHEN** `task check:firmware` builds and verifies dev and release `bsp-ark-h7` ELFs on `thumbv7em-none-eabihf`
- **THEN** `firmware/bbpilot` compiles and links cleanly within Bank 1 (`< 0x0810_0000`) with zero warnings, installs `boot_params` into `trunk` before spawning `UART7` tasks, publishes `arm_blockers` from `rc::step_mux` on `McuTelemetry`, and keeps `PE6` (`nARMED`) and all 9 PWM outputs locked disarmed
