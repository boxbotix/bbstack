## REMOVED Requirements

### Requirement: ARK FPV `PE6` (`nARMED`) high-Z disarm interlock and 9-channel disarmed PWM boot initialization
**Reason**: Removes the uncalled `apply_actuators(true, ...)` / `poll_arm_latch()` preload arm sequencer and `inactive_boot_counter` helper per `#53` and design-question ruling `PR #155#issuecomment-7807293493`, replacing the obsolete re-arm scenario with a disarmed-only boot and reconfiguration scenario.
**Migration**: Replaced by the updated `ARK FPV PE6 (nARMED) high-Z disarm interlock and 9-channel disarmed PWM initialization` requirement below; live PWM/DShot arming will be specified alongside its first real caller.

## ADDED Requirements

### Requirement: ARK FPV `PE6` (`nARMED`) high-Z disarm interlock and 9-channel disarmed PWM initialization
On `bsp-ark-h7`, `firmware/bbpilot/src/bsp/ark_h7.rs` SHALL initialize active-low RGB LEDs (`PE3`–`PE5`), hold `PE6` (`nARMED`) privately as floating high-Z (`Pull::None`) with no uncalled arming path, initialize all 9 PWM outputs (`TIM5` Ch 1–4, `TIM8` Ch 5–8, `TIM4` Ch 9) with `ActuatorConfig::all_zero_safe()` before `Bank2` `ParamBlock` load, and reconfigure domain rates/profiles only on valid load or changed disarmed save while parking stopped `CNT` directly at `ARR` before enabling outputs.

#### Scenario: Boot and disarmed PWM reconfiguration prevent pre-start pulse stretch
- **WHEN** `bsp::init()` runs on `bsp-ark-h7` for a `Quadcopter`, `Rover`, or `SurfaceBoat` `ParamBlock` (including under `Bank2` read failure or unchanged parameter saves), or `enforce_disarmed()` stages disarmed duties
- **THEN** all 9 PWM pins (`TIM5` `PI0`/`PH12`/`PH11`/`PH10`, `TIM8` `PI5`/`PI6`/`PI7`/`PI2`, `TIM4` `PD12`) stay at `0 V` LOW (`0 us`) through Flash load and on `FlashReadFailed` or `CorruptUnrecovered`, never pulsing surface servos at `400 Hz` or `900 us`
- **AND** valid post-param reconfiguration (`400 Hz` `2_500 us` Quad, `50 Hz` `20_000 us` Rover/Boat) latches `UG = 1` and parks `CNT == ARR >= CCR` before enabling `CCxE`/`MOE`/`CEN`, skips timer restart on unchanged saves, and holds `PE6` (`nARMED`) floating high-Z (`Pull::None`) before staging disarmed duties with no uncalled arming path

## MODIFIED Requirements

### Requirement: `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and `< 2 ms` `1 kHz` `CommandMux` bridge
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure `USART6` (`420,000` baud: 1-wire `GHST` `PC6`/`PC7` or 2-wire `CRSF` `PC6`/`PC7`) with `32`-byte `DMA1_CH4`/`DMA1_CH5` `RingBufferedUartRx` in `D1 AXISRAM`, hold `CommandMux` and `McuRcEndpoint` in `ThreadModeRawMutex`-locked `RcSharedState` installed before spawn, apply decoded RC snapshots directly to `CommandMux::update_crsf` with `RC_MUX_WAKE`, inhibit `Auto` switching while armed, and keep `bsp-lucid-h7` parity.

#### Scenario: Dual-BSP firmware builds link cleanly with `USART6` DMA buffers in `AXI SRAM` and `< 2 ms` RC override bridge
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings and place `USART6` DMA RX ring buffers in `D1 AXISRAM` (`0x2401_8000..0x2408_0000`)
- **AND** `usart6_rc_rx_task` applies decoded RC snapshots directly to `CommandMux::update_crsf` under `ThreadModeRawMutex`, `main` steps `CommandMux` on `RC_MUX_WAKE` and `1 kHz` ticks while publishing board arm state before every yield, and `Auto` reconfiguration stays inhibited whenever armed

### Requirement: Safe-pins-first `panic` / `HardFault` reset handlers, control-loop-only `IWDG1` supervision, and `RCC.RSR` reset-reason reporting
`firmware/bbpilot` SHALL provide a custom `#[panic_handler]` and stackless `HardFault` handler (pivoting `MSP` onto `BBPILOT_FAULT_STACK`) that disable interrupts, release `PE6` high-Z, disable `TIM5`/`TIM8`/`TIM4` outputs, drive all 9 actuator pins LOW (`0 V`), emit at most one non-blocking `defmt` record, and call `SCB::sys_reset()`, while reporting/clearing `RCC.RSR` at boot and feeding `IWDG1` (`25 ms`, frozen only on debugger halt) exclusively once per completed `1 kHz` control-loop step.

#### Scenario: Panic or `HardFault` cuts `PE6` and all 9 actuator pins to `0 V` LOW before issuing `SCB::sys_reset()`
- **WHEN** `firmware/bbpilot` executes `panic!(...)` (even with `MODE_BLOCK_IF_FULL` set on a full RTT ring before `IWDG1` is armed) or enters the Cortex-M `HardFault` exception (including on stack overflow into the `32 KB` mapped `MPU` guard)
- **THEN** `HardFault` switches `MSP` onto `BBPILOT_FAULT_STACK` without touching the faulted stack, disables interrupts, sets `PE6` high-Z, and disables `TIM8` (`MOE=0`) and `TIM5`/`TIM8`/`TIM4` (`CCER=0`, `CEN=0`)
- **AND** drives all 9 actuator pins (`PI0`, `PH12`, `PH11`, `PH10`, `PI5`, `PI6`, `PI7`, `PI2`, `PD12`) push-pull LOW (`0 V`) before any bounded non-blocking `defmt` write and executes `SCB::sys_reset()`, logging `SFTRSTF` from `RCC.RSR` on reboot

#### Scenario: Hung control loop starves `IWDG1` even if background tasks or hardware timers remain active
- **WHEN** `main`'s `1 kHz` `CommandMux` + `enforce_disarmed` actuator-output loop stops completing iterations for longer than the `IWDG1` timeout (`~25 ms` modelled at `32 kHz` `LSI`)
- **THEN** no other task or ISR feeds `IWDG1` (leaving `TIM4`/`TIM5`/`TIM8` free-running on debugger halt), `IWDG1` resets the MCU into disarmed boot (`PE6` high-Z, all 9 actuator pins `0 V` LOW), and the next boot logs `IWDG1RSTF` from `RCC.RSR`

### Requirement: Strict `1024 KB` Bank 1 firmware `FLASH` isolation and disarmed-only Bank 2 parameter saves
`firmware/bbpilot` SHALL constrain `FLASH` (`text`, `rodata`, and `.data` load regions) strictly to `STM32H743` Bank 1 (`0x0800_0000..0x0810_0000`, `1024 KB`) so code never spills into Bank 2 (`0x0810_0000..0x0820_0000`), reject any parameter save attempt with `ParamStoreError::BusyArmed` unless hardware `nARMED` is disarmed, and execute Bank 2 sector erases without stalling armed loops or starving `IWDG1`.

#### Scenario: Linker rejects Bank 2 spillover and `save_params_if_changed` refuses armed calls
- **WHEN** `firmware/bbpilot` is linked with `bbpilot_link_overflow_probe` exceeding `1024 KB`, or `save_params_if_changed` is invoked while armed
- **THEN** linking fails at the `0x0810_0000` Bank 1 boundary (`tools/check_firmware_elf.sh` confirms all Flash load segments sit `< 0x0810_0000`), and armed `save_params_if_changed` returns `Err(ParamStoreError::BusyArmed)` with zero Flash writes or erases
