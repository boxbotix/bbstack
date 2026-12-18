## REMOVED Requirements

### Requirement: Verified ARK FPV connector map and Just A Pi crossover trunk specification
**Reason**: Replaces unqualified `"Verified"` wording in the connector map heading with vendor-documented wording per `#48` and `.agents/rules/safety-path.md` §4.
**Migration**: Replaced by `ARK FPV connector map and Just A Pi crossover trunk specification` below (zero `// spec:` test citations reference the old heading).

### Requirement: `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and `< 2 ms` `1 kHz` `CommandMux` bridge
**Reason**: Qualifies the `< 2 ms` RC override latency claim as modelled (physical end-to-end override latency remains unmeasured on hardware) per `#48`.
**Migration**: Replaced by `ARK FPV USART6 420,000-baud GHST/CRSF DMA RC link and modelled < 2 ms 1 kHz CommandMux bridge` below; update the single `// spec:` citation in `crates/bbcore/src/param.rs:3666`.

## ADDED Requirements

### Requirement: ARK FPV connector map and Just A Pi crossover trunk specification
`docs/BOOTSTRAP.md` SHALL document the vendor-documented `ARK FPV` (`STM32H743IIK6`) peripheral and connector assignments (from ARK Electronics docs and BSD-3 `PX4/PX4-Autopilot` `boards/ark/fpv/`) — distinguishing 8-pin JST-GH `PWM UART4` (`TIM5` Ch 1–4) from 6-pin JST-SH `PWM EXTRA` (`TIM8` Ch 5–8, `TIM4` Ch 9) — and the 5-wire `TELEM` (`UART7`) <-> `ARK Just A Pi` `UART3` crossover (`2<->3`, `4<->5`, `6->6` `GND`) with Pin 1 (`5V`) unpopulated.

#### Scenario: Actuator and companion trunk pinouts match vendor hardware tables
- **WHEN** an implementer or bench builder consults `docs/BOOTSTRAP.md` for `ARK FPV` and `ARK Just A Pi`
- **THEN** channels 1–4 map to 8-pin JST-GH `PWM UART4` (Pins 4–7 `TIM5`, Pin 1 `VBAT IN`, Pin 2 `CURR_IN_EXT`, Pin 3 `UART4_RX_EXT`, Pin 8 `GND`), channels 5–9 map to 6-pin JST-SH `PWM EXTRA` (Pins 1–4 `TIM8`, Pin 5 `TIM4`, Pin 6 `GND`), and the `TELEM` <-> `UART3` trunk crosses `TX`/`RX` and `CTS`/`RTS` without connecting the `5V` pins

### Requirement: `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and modelled `< 2 ms` `1 kHz` `CommandMux` bridge
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure `USART6` (`420,000` baud: 1-wire `GHST` or 2-wire `CRSF` on `PC6`/`PC7`) with `32`-byte `DMA1_CH4`/`DMA1_CH5` `RingBufferedUartRx` in `D1 AXISRAM`, hold `CommandMux` and `McuRcEndpoint` in `ThreadModeRawMutex` `RcSharedState`, apply RC snapshots to `CommandMux::update_crsf` with `RC_MUX_WAKE` (modelled `< 2 ms` budget; physical latency unmeasured), inhibit `Auto` while armed, and keep `bsp-lucid-h7` parity.

#### Scenario: Dual-BSP firmware builds link cleanly with `USART6` DMA buffers in `AXI SRAM` and modelled `< 2 ms` RC override bridge
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings and place `USART6` DMA RX ring buffers in `D1 AXISRAM` (`0x2401_8000..0x2408_0000`)
- **AND** `usart6_rc_rx_task` applies decoded RC snapshots directly to `CommandMux::update_crsf` under `ThreadModeRawMutex`, `main` steps `CommandMux` on `RC_MUX_WAKE` and `1 kHz` ticks while publishing board arm state before every yield, and `Auto` reconfiguration stays inhibited whenever armed

## MODIFIED Requirements

### Requirement: Bootable Cortex-M7 480 MHz runtime and explicit `TIM15` time driver
`firmware/bbpilot` SHALL target `cortex-m7` (`thumbv7em-none-eabihf`, `DEFMT_LOG=info`, `I-Cache` enabled, `D-Cache` disabled, `32 KB` `MPU` stack guard + stackless `HardFault` `MSP` pivot, `defmt-rtt/disable-blocking-mode`, no `panic-probe`, `TIM15` time driver), configure `480 MHz` `SYSCLK` / `240 MHz` `HCLK` / `120 MHz` `APB1..APB4` (`VOS0`) from `HSE`, and log live `STM32H743` `RCC` register-derived clocks and `board.is_armed()` instead of hardcoded literals.

#### Scenario: Full ELF build links vector table cleanly with `-C target-cpu=cortex-m7` from both root and crate directories
- **WHEN** `cargo build --release --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` (and `--no-default-features --features bsp-lucid-h7`) runs from repository root or inside `firmware/bbpilot` without `DEFMT_LOG` pre-set in the caller shell
- **THEN** `rustc` receives `-C target-cpu=cortex-m7` and `DEFMT_LOG=info`, `panic-probe` is absent from the dependency graph, `defmt-rtt` resolves `disable-blocking-mode`, and Cargo links `Reset` / `_start` and custom `HardFault` symbols with stack-overflow protection and zero warnings
- **AND** boot logging reads live `RCC` hardware registers (`CFGR.SWS`, `CR`, `PLLCKSELR`, `PLLCFGR`, `PLL1DIVR`, `PLL1FRACR`, `D1CFGR`) and `board.is_armed()`, with compile-time `const` assertions checking `ARK FPV`, `Lucid H7`, `HSI`/`CSI`/`HSE`, prescaler, fractional, and disabled-PLL inputs
