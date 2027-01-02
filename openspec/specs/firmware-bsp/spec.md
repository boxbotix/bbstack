# firmware-bsp Specification

## Purpose
Defines the supported STM32H7 board-support feature set (`bsp-ark-h7`), verification gate coverage (`Taskfile.yml`), and hardware bootstrap pin/connector contracts (`docs/BOOTSTRAP.md`) for `firmware/bbpilot`.

## Requirements

### Requirement: ARK FPV connector map and Just A Pi crossover trunk specification
`docs/BOOTSTRAP.md` SHALL document vendor-documented `ARK FPV` (`STM32H743IIK6`) connector maps (ARK docs & BSD-3 `PX4/PX4-Autopilot` `boards/ark/fpv/`) — distinguishing 8-pin JST-GH `PWM UART4` (`TIM5` Ch 1–4) from 6-pin JST-SH `PWM EXTRA` (`TIM8` Ch 5–8, `TIM4` Ch 9) — and the 5-wire `TELEM` (`UART7`) <-> `ARK Just A Pi` `UART3` (`/dev/ttyAMA3`) null-modem crossover (`2<->3`, `4<->5`, `6->6` `GND`) with Pin 1 (`5V`) unpopulated.

#### Scenario: Actuator and companion trunk pinouts match vendor hardware tables
- **WHEN** an implementer or bench builder consults `docs/BOOTSTRAP.md` for `ARK FPV` and `ARK Just A Pi`
- **THEN** channels 1–4 map to 8-pin JST-GH `PWM UART4` (Pins 4–7 `TIM5`, Pin 1 `VBAT IN`, Pin 2 `CURR_IN_EXT`, Pin 3 `UART4_RX_EXT`, Pin 8 `GND`), channels 5–9 map to 6-pin JST-SH `PWM EXTRA` (Pins 1–4 `TIM8`, Pin 5 `TIM4`, Pin 6 `GND`), and the `TELEM` <-> `UART3` (`/dev/ttyAMA3`) null-modem trunk crosses `TX`/`RX` and `CTS`/`RTS` without connecting Pin 1 (`5V`)

### Requirement: Bootable Cortex-M7 480 MHz runtime and explicit `TIM15` time driver
`firmware/bbpilot` SHALL target `cortex-m7` (`thumbv7em-none-eabihf`, root + crate `.cargo/config.toml`, `-Tlink.x`/`-Tdefmt.x`, `DEFMT_LOG=info`, explicit dev/release profiles), enable `I-Cache` (`D-Cache` off), enforce `96 KB` stack / `32 KB` `MPU` guard + stackless `HardFault` (`defmt-rtt/disable-blocking-mode`, no `panic-probe`), reserve `TIM15`, set `480/240/120 MHz` (`240 MHz` timers, `VOS0`) from nominal `HSE`, and log live typed `pac::RCC` fields, nominal `HSE`, and `board.is_armed()`.

#### Scenario: Full ELF build links vector table cleanly with `-C target-cpu=cortex-m7` from both root and crate directories
- **WHEN** `cargo build --release --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` runs from repository root or inside `firmware/bbpilot` without `DEFMT_LOG` pre-set in the caller shell
- **THEN** `rustc` receives `-C target-cpu=cortex-m7`, `-Tlink.x`, `-Tdefmt.x`, `DEFMT_LOG = "info"` (`force = false`), and explicit `[profile.dev]` / `[profile.release]` (`overflow-checks = false`, `codegen-units = 1`, `lto = "fat"` in release, `debug = 2`), `panic-probe` is absent, and `defmt-rtt` resolves `disable-blocking-mode`
- **AND** Cargo links `embassy-executor`, `defmt` and `defmt-rtt` into the complete ELF containing `Reset` / `_start` and custom safe-pins-first `#[panic_handler]` / `HardFault` symbols with zero warnings
- **AND** startup enables `SCB::enable_icache()` (keeping `D-Cache` disabled for `0x2401_8000..0x2408_0000` `AXISRAM` DMA coherence), enforces the `96 KB` `STACK` (`32 KB` `MPU` Region 0 `No Access` guard `0x2400_0000..0x2400_8000` + `64 KB` usable stack `0x2400_8000..0x2401_8000` + `HardFault` `MSP` pivot onto `BBPILOT_FAULT_STACK`), and `TIM15` is reserved for `embassy-time` (`time-driver-tim15`), leaving `TIM2`, `TIM4`, `TIM5`, and `TIM8` uncontested
- **AND** clock init configures nominal `16 MHz` `HSE` on `bsp-ark-h7` into `480 MHz` `SYSCLK` / `240 MHz` `HCLK` / `120 MHz` `APB1..APB4` (`240 MHz` timer kernel clock) under `VoltageScale::Scale0`
- **AND** the boot banner logs live typed `pac::RCC` fields (readiness, `SWS` source, `PLLSRC`, dividers, output enables, fractional settings, prescalers), nominal `HSE_FREQ_HZ` (`16 MHz`), and `board.is_armed()`, without hardcoded `480MHz`/`160MHz`/`SAFE_DISARMED` literals or measured-frequency claims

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

### Requirement: ARK FPV `PE6` (`nARMED`) high-Z disarm interlock and 9-channel disarmed PWM initialization
On `bsp-ark-h7`, `firmware/bbpilot/src/bsp/ark_h7.rs` SHALL initialize active-low RGB LEDs (`PE3`–`PE5`), hold `PE6` (`nARMED`) privately as floating high-Z (`Pull::None`) with no uncalled arming path, initialize all 9 PWM outputs (`TIM5` Ch 1–4, `TIM8` Ch 5–8, `TIM4` Ch 9) with `ActuatorConfig::all_zero_safe()` before `Bank2` `ParamBlock` load, and reconfigure domain rates/profiles only on valid load or changed disarmed save while parking stopped `CNT` directly at `ARR` before enabling outputs.

#### Scenario: Boot and disarmed PWM reconfiguration prevent pre-start pulse stretch
- **WHEN** `bsp::init()` runs on `bsp-ark-h7` for a `Quadcopter`, `Rover`, or `SurfaceBoat` `ParamBlock` (including under `Bank2` read failure or unchanged parameter saves), or `enforce_disarmed()` stages disarmed duties
- **THEN** all 9 PWM pins (`TIM5` `PI0`/`PH12`/`PH11`/`PH10`, `TIM8` `PI5`/`PI6`/`PI7`/`PI2`, `TIM4` `PD12`) stay at `0 V` LOW (`0 us`) through Flash load and on `FlashReadFailed` or `CorruptUnrecovered`, never pulsing surface servos at `400 Hz` or `900 us`
- **AND** valid post-param reconfiguration (`400 Hz` `2_500 us` Quad, `50 Hz` `20_000 us` Rover/Boat) latches `UG = 1` and parks `CNT == ARR >= CCR` before enabling `CCxE`/`MOE`/`CEN`, skips timer restart on unchanged saves, and holds `PE6` (`nARMED`) floating high-Z (`Pull::None`) before staging disarmed duties with no uncalled arming path

### Requirement: Single-board ARK FPV H7 feature selection and verification gate
The `firmware/bbpilot` crate SHALL default to `bsp-ark-h7` (`embassy-stm32/stm32h743ii`) as its sole supported board feature (without legacy `STM32F427` or placeholder `bsp-lucid-h7` features), reject builds with zero board features enabled (`--no-default-features`), and pass `task check:firmware` (including both `dev` and `release` ELF linking and disassembly verification) for `bsp-ark-h7` on `thumbv7em-none-eabihf`.

#### Scenario: Default ARK FPV H7 target passes firmware verification
- **WHEN** `task check:firmware` (or `task verify`) runs on the repository
- **THEN** `cargo check`, `cargo build`, and `cargo build --release` for `--features bsp-ark-h7` on `thumbv7em-none-eabihf` exit `0` with zero compiler or linker warnings and link `Reset`, stackless `HardFault` (`msr msp` onto `BBPILOT_FAULT_STACK` prior to any stack push), `_stack_start` (`0x24018000`), and `_stack_end` (`0x24008000`)

#### Scenario: Missing or removed board features fail compilation
- **WHEN** `firmware/bbpilot` is checked with `--no-default-features` alone, with chip-only `--no-default-features --features embassy-stm32/stm32h743ii`, or with `--no-default-features --features bsp-lucid-h7`
- **THEN** compilation fails deterministically (`stm32-metapac` missing chip feature, `src/bsp/mod.rs` `compile_error!` guard, or Cargo unknown feature) rather than silently selecting an ambiguous or stubbed MCU pinout

### Requirement: `ARK FPV` `SPI1` DMA `1 kHz` IMU auto-probe and `Bank2Region` Flash parameter boot initialization (`bsp-ark-h7`)
On `bsp-ark-h7`, `firmware/bbpilot` SHALL derive `PLL1_Q = 160 MHz` from shared `bbdrv::stm32h7` `PLL1` inputs (checking `ARK FPV` `HSE`/predivider/multiplier), assert `PI11`, probe `SPI1` Mode 3 via `bbdrv::imu::ImuSession` using derived `/256`, `/8`, `/16` targets (rejecting unsupported requests, keeping clock validation), pace `1 kHz` DMA by `PF2` `DRDY`, and load `ParamStore` on `Bank2Region` (`bbdrv::stm32h7` ECC/erase) while keeping `PE6` disarmed.

#### Scenario: `bsp-ark-h7` links complete ELFs with DMA-reachable `SPI1` buffers and `Bank2Region` Flash store
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` run
- **THEN** the target compiles and links cleanly with zero warnings, `SPI1` (`PA5` `SCK`, `PG9` `MISO`, `PB5` `MOSI`, `PI9` `CS`, `PF2` `DRDY` `EXTI`) DMA buffers reside in AXI SRAM (`0x2401_8000..0x2408_0000`), and `PE6` (`nARMED`) + all 9 PWM outputs remain locked disarmed through sensor/Flash bring-up
- **AND** `PLL1_Q = 160 MHz` derives from shared `bbdrv::stm32h7` `PLL1` inputs verified against `ARK FPV` `HSE`/predivider/multiplier, and `ArkSpi1Bus` uses `PLL1_Q / 256` (`625 kHz`) at construction and rail reset, mapping the three supported chip ceilings (`1 MHz`, `24 MHz`, `10 MHz`) to `/256`, `/8` (`20 MHz`), `/16` (`10 MHz`) while rejecting unsupported requests and retaining actual-clock validation
- **AND** `1 kHz` sampling retains bounded `DRDY` timeout fallback, and `ParamStore` uses `Bank2Region` (`0x000C_0000`/`0x000E_0000`) with `bbdrv::stm32h7` ECC-probe and non-masking erase helpers

### Requirement: `ARK FPV` `UART7` `RTS`/`CTS` ring-buffered DMA companion trunk and non-blocking reflex bridge (`bsp-ark-h7`)
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure `UART7` (`PE8`/`PF6`/`PF8`/`PE10`, `921_600..=3_000_000` bps) with hardware `RTS`/`CTS`, `DMA1_CH2` TX, and `DMA1_CH3` `RingBufferedUartRx` in `D1 AXISRAM`, run decoupled RX/TX COBS tasks replying to `Ping` with `Instant::now()`-timestamped `Pong`, publish fresh commands and transport heartbeats into `CommandMux` without blocking `1 kHz` on `CTS`, stream `250 Hz` telemetry, and keep `PE6` disarmed until valid RC pre-arm.

#### Scenario: `bsp-ark-h7` firmware builds link cleanly with `UART7` DMA buffers in `AXI SRAM` and disarmed boot safety preserved
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` run
- **THEN** the target compiles and links cleanly with zero warnings, configures hardware `RTS`/`CTS` flow control (`Uart::new_with_rtscts` on `PE8` `TX`, `PF6` `RX`, `PF8` `RTS`, `PE10` `CTS`, configurable `921_600..=3_000_000` bps, default `921_600`), and places `UART7` RX/TX DMA buffers in `D1 AXISRAM` (`0x2401_8000..0x2408_0000`)
- **AND** decoupled async RX/TX trunk tasks decode `bbwire` COBS frames, sample `Instant::now()` at RX ingest and TX serialization for immediate hardware-timestamped `Pong` replies, and stream `250 Hz` (`4_000 us`) `McuTelemetry` without blocking the `1 kHz` loop on `CTS` backpressure
- **AND** fresh `CompanionCommand` frames and companion transport heartbeats publish via `embassy-sync` watch/shared state into the `1 kHz` `CommandMux` reflex loop (keeping transport heartbeats distinct from command freshness per `wire-link`), keeping `PE6` (`nARMED`) disarmed until valid RC pre-arm
- **AND** `PE6` (`nARMED`) and all 9 PWM outputs remain locked in their disarmed safe state across boot and companion link stalls (including stalls overlapping or following logical RC pre-arm)

### Requirement: `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and modelled `< 2 ms` `1 kHz` `CommandMux` bridge (`bsp-ark-h7`)
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure `USART6` (`420,000` baud: 1-wire `GHST` or 2-wire `CRSF` on `PC6`/`PC7`) with `32`-byte `DMA1_CH4`/`DMA1_CH5` `RingBufferedUartRx` in `D1 AXISRAM`, hold `CommandMux` and `McuRcEndpoint` in `ThreadModeRawMutex`-locked `RcSharedState` installed before spawn, apply decoded RC snapshots to `CommandMux::update_crsf` with `RC_MUX_WAKE` (modelled `< 2 ms` budget; unmeasured on hardware), and inhibit `Auto` while armed.

#### Scenario: `bsp-ark-h7` firmware builds link cleanly with `USART6` DMA buffers in `AXI SRAM` and modelled `< 2 ms` RC override bridge
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` run
- **THEN** the target compiles and links cleanly with zero warnings and places `USART6` DMA RX ring buffers in `D1 AXISRAM` (`0x2401_8000..0x2408_0000`)
- **AND** `main` installs provisioned `CommandMux` into `ThreadModeRawMutex`-locked `RcSharedState` before spawning `usart6_rc_rx_task`, which applies decoded RC snapshots directly to `CommandMux::update_crsf` with `RC_MUX_WAKE` (targeting the modelled `< 2 ms` preemption budget; unmeasured on hardware)
- **AND** `main` steps `CommandMux` on `RC_MUX_WAKE` and on `1 kHz` ticks, publishes board arm state before every yield, and inhibits `Auto` reconfiguration whenever armed

### Requirement: Provisioned `UART7` trunk baud selection from `ParamBlock` on `ARK FPV` (`bsp-ark-h7`)
`firmware/bbpilot` SHALL pass `boot_params.active_params.trunk_baud.as_bps()` (`921_600` bps default or `3_000_000` bps legged profile, validated within `921_600..=3_000_000`) to `board.spawn_companion_trunk` and report the effective baud rate in its boot banner, keeping `PE6` (`nARMED`) disarmed.

#### Scenario: `bsp-ark-h7` links cleanly with `ParamBlock`-driven `UART7` trunk baud selection
- **WHEN** `task check:firmware` builds dev and release ELFs for `bsp-ark-h7` on `thumbv7em-none-eabihf`
- **THEN** `firmware/bbpilot/src/main.rs` passes `boot_params.active_params.trunk_baud.as_bps()` into `spawn_companion_trunk` and the boot banner, the target compiles and links cleanly within Bank 1 (`< 0x0810_0000`) with zero warnings, and `PE6` (`nARMED`) + all 9 PWM pins remain locked disarmed

### Requirement: `ARK FPV` one-shot `ArmRequest` trunk delivery and `ImuSession` stationary gating
`firmware/bbpilot` SHALL pass session-checked `ArmRequestFrame` packets from `UART7` via consume-once `ARM_REQUEST_SIGNAL` into `bbcore::reflex::step_inputs` with `trunk::matches_recent_sent_pong` and an `ImuSession`-fed `StationaryDetector`, while keeping `PE6` high-Z (`board.enforce_disarmed()`, `McuTelemetry.armed == false`).

#### Scenario: `bsp-ark-h7` firmware builds link cleanly with one-shot `ArmRequest`, `ImuSession` stationary gate, and disarmed `PE6` invariant
- **WHEN** `task check:firmware` builds dev and release ELFs for `bsp-ark-h7` on `thumbv7em-none-eabihf`
- **THEN** `firmware/bbpilot` wires `ARM_REQUEST_SIGNAL`, `trunk::matches_recent_sent_pong`, and `ImuSession`-fed `StationaryDetector` through `bbcore::reflex::step_inputs` with zero warnings, the ELFs link within Bank 1 (`< 0x0810_0000`), and `PE6` (`nARMED`) + all 9 PWM pins remain locked disarmed

### Requirement: `ARK FPV` `GPS` header (`USART1`/`I2C1`, `PB6`–`PB9`) free across all domains (`bsp-ark-h7`)
On `bsp-ark-h7`, `firmware/bbpilot` SHALL omit `DxlUartBus`, `USART1`/`DMA1_CH6`/`DMA1_CH7` bindings, emergency `PB8`/`PB9` pin writes, and the `bbdxl` crate dependency, leaving `GPS` (`USART1`/`I2C1`, `PB6`–`PB9`) unconfigured across all domains and keeping `Biped` fail-closed disarmed (`PE6` high-Z, all 9 PWM pins `0 V` LOW) until companion `U2D2` ownership lands in `#216`.

#### Scenario: `bsp-ark-h7` links cleanly with `GPS` (`PB6`–`PB9`) untouched and `Biped` disarmed fail-closed
- **WHEN** `task check:firmware` builds and verifies dev and release `bsp-ark-h7` ELFs on `thumbv7em-none-eabihf` and `task check:nostd` + `cargo test -p bbdxl -p bbcore -p bbsim` run
- **THEN** `firmware/bbpilot` compiles and links cleanly within Bank 1 (`< 0x0810_0000`) with zero warnings, no `DxlUartBus` symbols and no dedicated `USART1`/`DMA1_STREAM6`/`DMA1_STREAM7` handler or driver (preserving only vector-table `DefaultHandler` aliases), `PB6`–`PB9` untouched across all domains, and `PE6` (`nARMED`) locked disarmed
- **AND** `crates/bbdxl`, `crates/bbcore::legged`, Wire v7 `bbwire` joint frames, and `bbsim::VirtualReflexNode` continue passing without modification

### Requirement: ARK FPV Wire v8 arm_blockers and ParamSnapshot emission (bsp-ark-h7)
On `bsp-ark-h7` (sole supported board feature after `b2d1211` removed `bsp-lucid-h7`), `firmware/bbpilot` SHALL install `boot_params.to_wire_snapshot()` into the `UART7` trunk endpoint at boot, emit `CommandMux::arm_blockers(now_mcu_us, vehicle_stationary)` computed under `RC_STATE` on `250 Hz` `McuTelemetry`, and emit `McuFrame::ParamSnapshot` queued via the existing `1 Hz` `Hello` while keeping `board.enforce_disarmed()` (`PE6` high-Z, all 9 PWM pins disarmed) unchanged.

#### Scenario: bsp-ark-h7 dev and release ELFs link cleanly with Wire v8 arm_blockers and ParamSnapshot emission
- **WHEN** `task check:firmware` builds and verifies dev and release `bsp-ark-h7` ELFs on `thumbv7em-none-eabihf`
- **THEN** `firmware/bbpilot` compiles and links cleanly within Bank 1 (`< 0x0810_0000`) with zero warnings, installs `boot_params` into `trunk` before spawning `UART7` tasks, publishes `arm_blockers` from `rc::step_mux` on `McuTelemetry`, and keeps `PE6` (`nARMED`) and all 9 PWM outputs locked disarmed
