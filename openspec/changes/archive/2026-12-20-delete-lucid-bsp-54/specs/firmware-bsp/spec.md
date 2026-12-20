## REMOVED Requirements

### Requirement: Single-board STM32H7 feature selection and dual-BSP verification gate
**Reason**: Deletes the placeholder `bsp-lucid-h7` target (`firmware/bbpilot/src/bsp/lucid_h7.rs`) and its `Taskfile.yml` / `tools/check_firmware_elf.sh` verification steps per `#54` and the 2026-11-24 owner ruling so every BSP target in `task verify` corresponds to a board with a real pin map.
**Migration**: Replaced by `Single-board ARK FPV H7 feature selection and verification gate` below; a second board feature will be added only when real second-board hardware exists.

### Requirement: `ARK FPV` `SPI1` DMA `1 kHz` IMU auto-probe and `Bank2Region` Flash parameter boot initialization
**Reason**: Removes obsolete `bsp-lucid-h7` compile-parity requirement and scenario title per `#54` and the 2026-11-24 owner ruling while preserving `#44`'s `bbdrv::stm32h7` and `bbdrv::imu::ImuSession` requirements.
**Migration**: Replaced by `ARK FPV SPI1 DMA 1 kHz IMU auto-probe and Bank2Region Flash parameter boot initialization (bsp-ark-h7)` below; update the five `// spec:` citations in `crates/bbdrv/src/imu.rs` (4) and `crates/bbdrv/src/stm32h7.rs` (1).

### Requirement: `ARK FPV` `UART7` `RTS`/`CTS` ring-buffered DMA companion trunk and non-blocking reflex bridge
**Reason**: Removes obsolete `bsp-lucid-h7` compile-parity requirement and `Dual-BSP` scenario title per `#54` and the 2026-11-24 owner ruling.
**Migration**: Replaced by `ARK FPV UART7 RTS/CTS ring-buffered DMA companion trunk and non-blocking reflex bridge (bsp-ark-h7)` below (zero `// spec:` citations reference this heading).

### Requirement: `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and modelled `< 2 ms` `1 kHz` `CommandMux` bridge
**Reason**: Removes obsolete `bsp-lucid-h7` parity requirement and `Dual-BSP` scenario title per `#54` and the 2026-11-24 owner ruling.
**Migration**: Replaced by `ARK FPV USART6 420,000-baud GHST/CRSF DMA RC link and modelled < 2 ms 1 kHz CommandMux bridge (bsp-ark-h7)` below; update the two `// spec:` citations in `crates/bbdrv/src/imu.rs` and `crates/bbcore/src/param.rs`.

### Requirement: Provisioned `UART7` trunk baud selection from `ParamBlock` on `ARK FPV`
**Reason**: Removes obsolete `bsp-lucid-h7` compile-parity wording and dual-target scenario from `#163`'s `ParamBlock`-driven `UART7` trunk baud requirement while preserving every `ARK FPV` obligation verbatim per `#54`.
**Migration**: Replaced by `Provisioned UART7 trunk baud selection from ParamBlock on ARK FPV (bsp-ark-h7)` below (zero `// spec:` citations reference this heading).

## ADDED Requirements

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

## MODIFIED Requirements

### Requirement: Bootable Cortex-M7 480 MHz runtime and explicit `TIM15` time driver
`firmware/bbpilot` SHALL target `cortex-m7` (`thumbv7em-none-eabihf`, root + crate `.cargo/config.toml`, `-Tlink.x`/`-Tdefmt.x`, `DEFMT_LOG=info`, explicit dev/release profiles), enable `I-Cache` (`D-Cache` off), enforce `96 KB` stack / `32 KB` `MPU` guard + stackless `HardFault` (`defmt-rtt/disable-blocking-mode`, no `panic-probe`), reserve `TIM15`, set `480/240/120 MHz` (`240 MHz` timers, `VOS0`) from nominal `HSE`, and log live typed `pac::RCC` fields, nominal `HSE`, and `board.is_armed()`.

#### Scenario: Full ELF build links vector table cleanly with `-C target-cpu=cortex-m7` from both root and crate directories
- **WHEN** `cargo build --release --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` runs from repository root or inside `firmware/bbpilot` without `DEFMT_LOG` pre-set in the caller shell
- **THEN** `rustc` receives `-C target-cpu=cortex-m7`, `-Tlink.x`, `-Tdefmt.x`, `DEFMT_LOG = "info"` (`force = false`), and explicit `[profile.dev]` / `[profile.release]` (`overflow-checks = false`, `codegen-units = 1`, `lto = "fat"` in release, `debug = 2`), `panic-probe` is absent, and `defmt-rtt` resolves `disable-blocking-mode`
- **AND** Cargo links `embassy-executor`, `defmt` and `defmt-rtt` into the complete ELF containing `Reset` / `_start` and custom safe-pins-first `#[panic_handler]` / `HardFault` symbols with zero warnings
- **AND** startup enables `SCB::enable_icache()` (keeping `D-Cache` disabled for `0x2401_8000..0x2408_0000` `AXISRAM` DMA coherence), enforces the `96 KB` `STACK` (`32 KB` `MPU` Region 0 `No Access` guard `0x2400_0000..0x2400_8000` + `64 KB` usable stack `0x2400_8000..0x2401_8000` + `HardFault` `MSP` pivot onto `BBPILOT_FAULT_STACK`), and `TIM15` is reserved for `embassy-time` (`time-driver-tim15`), leaving `TIM2`, `TIM4`, `TIM5`, and `TIM8` uncontested
- **AND** clock init configures nominal `16 MHz` `HSE` on `bsp-ark-h7` into `480 MHz` `SYSCLK` / `240 MHz` `HCLK` / `120 MHz` `APB1..APB4` (`240 MHz` timer kernel clock) under `VoltageScale::Scale0`
- **AND** the boot banner logs live typed `pac::RCC` fields (readiness, `SWS` source, `PLLSRC`, dividers, output enables, fractional settings, prescalers), nominal `HSE_FREQ_HZ` (`16 MHz`), and `board.is_armed()`, without hardcoded `480MHz`/`160MHz`/`SAFE_DISARMED` literals or measured-frequency claims
