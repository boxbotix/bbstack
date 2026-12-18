## REMOVED Requirements

### Requirement: Verified ARK FPV connector map and Just A Pi crossover trunk specification
**Reason**: Replaces unqualified `"Verified"` wording in the connector map heading with vendor-documented wording per `#48` and `.agents/rules/safety-path.md` §4.
**Migration**: Replaced by `ARK FPV connector map and Just A Pi crossover trunk specification` below (zero `// spec:` test citations reference the old heading).

### Requirement: `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and `< 2 ms` `1 kHz` `CommandMux` bridge
**Reason**: Qualifies the `< 2 ms` RC override latency claim as modelled (physical end-to-end override latency remains unmeasured on hardware) per `#48`.
**Migration**: Replaced by `ARK FPV USART6 420,000-baud GHST/CRSF DMA RC link and modelled < 2 ms 1 kHz CommandMux bridge` below; update the single `// spec:` citation in `crates/bbcore/src/param.rs:3666`.

## ADDED Requirements

### Requirement: ARK FPV connector map and Just A Pi crossover trunk specification
`docs/BOOTSTRAP.md` SHALL document vendor-documented `ARK FPV` (`STM32H743IIK6`) connector maps (ARK docs & BSD-3 `PX4/PX4-Autopilot` `boards/ark/fpv/`) — distinguishing 8-pin JST-GH `PWM UART4` (`TIM5` Ch 1–4) from 6-pin JST-SH `PWM EXTRA` (`TIM8` Ch 5–8, `TIM4` Ch 9) — and the 5-wire `TELEM` (`UART7`) <-> `ARK Just A Pi` `UART3` (`/dev/ttyAMA3`) null-modem crossover (`2<->3`, `4<->5`, `6->6` `GND`) with Pin 1 (`5V`) unpopulated.

#### Scenario: Actuator and companion trunk pinouts match vendor hardware tables
- **WHEN** an implementer or bench builder consults `docs/BOOTSTRAP.md` for `ARK FPV` and `ARK Just A Pi`
- **THEN** channels 1–4 map to 8-pin JST-GH `PWM UART4` (Pins 4–7 `TIM5`, Pin 1 `VBAT IN`, Pin 2 `CURR_IN_EXT`, Pin 3 `UART4_RX_EXT`, Pin 8 `GND`), channels 5–9 map to 6-pin JST-SH `PWM EXTRA` (Pins 1–4 `TIM8`, Pin 5 `TIM4`, Pin 6 `GND`), and the `TELEM` <-> `UART3` (`/dev/ttyAMA3`) null-modem trunk crosses `TX`/`RX` and `CTS`/`RTS` without connecting Pin 1 (`5V`)

### Requirement: `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and modelled `< 2 ms` `1 kHz` `CommandMux` bridge
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure `USART6` (`420,000` baud: 1-wire `GHST` or 2-wire `CRSF` on `PC6`/`PC7`) with `32`-byte `DMA1_CH4`/`DMA1_CH5` `RingBufferedUartRx` in `D1 AXISRAM`, hold `CommandMux` and `McuRcEndpoint` in `ThreadModeRawMutex`-locked `RcSharedState` installed before spawn, apply decoded RC snapshots to `CommandMux::update_crsf` with `RC_MUX_WAKE` (modelled `< 2 ms` budget; unmeasured on hardware), inhibit `Auto` while armed, and keep `bsp-lucid-h7` parity.

#### Scenario: Dual-BSP firmware builds link cleanly with `USART6` DMA buffers in `AXI SRAM` and modelled `< 2 ms` RC override bridge
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings and place `USART6` DMA RX ring buffers in `D1 AXISRAM` (`0x2401_8000..0x2408_0000`)
- **AND** `main` installs provisioned `CommandMux` into `ThreadModeRawMutex`-locked `RcSharedState` before spawning `usart6_rc_rx_task`, which applies decoded RC snapshots directly to `CommandMux::update_crsf` with `RC_MUX_WAKE` (targeting the modelled `< 2 ms` preemption budget; unmeasured on hardware)
- **AND** `main` steps `CommandMux` on `RC_MUX_WAKE` and on `1 kHz` ticks, publishes board arm state before every yield, and inhibits `Auto` reconfiguration whenever armed

## MODIFIED Requirements

### Requirement: Bootable Cortex-M7 480 MHz runtime and explicit `TIM15` time driver
`firmware/bbpilot` SHALL target `cortex-m7` (`thumbv7em-none-eabihf`, root + crate `.cargo/config.toml`, `-Tlink.x`/`-Tdefmt.x`, `DEFMT_LOG=info`, explicit dev/release profiles), enable `I-Cache` (`D-Cache` off), enforce `96 KB` stack / `32 KB` `MPU` guard + stackless `HardFault` (`defmt-rtt/disable-blocking-mode`, no `panic-probe`), reserve `TIM15`, set `480/240/120 MHz` (`240 MHz` timers, `VOS0`) from nominal `HSE`, and log live typed `pac::RCC` fields, nominal `HSE`, and `board.is_armed()`.

#### Scenario: Full ELF build links vector table cleanly with `-C target-cpu=cortex-m7` from both root and crate directories
- **WHEN** `cargo build --release --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` (and `--no-default-features --features bsp-lucid-h7`) runs from repository root or inside `firmware/bbpilot` without `DEFMT_LOG` pre-set in the caller shell
- **THEN** `rustc` receives `-C target-cpu=cortex-m7`, `-Tlink.x`, `-Tdefmt.x`, `DEFMT_LOG = "info"` (`force = false`), and explicit `[profile.dev]` / `[profile.release]` (`overflow-checks = false`, `codegen-units = 1`, `lto = "fat"` in release, `debug = 2`), `panic-probe` is absent, and `defmt-rtt` resolves `disable-blocking-mode`
- **AND** Cargo links `embassy-executor`, `defmt` and `defmt-rtt` into the complete ELF containing `Reset` / `_start` and custom safe-pins-first `#[panic_handler]` / `HardFault` symbols with zero warnings
- **AND** startup enables `SCB::enable_icache()` (keeping `D-Cache` disabled for `0x2401_8000..0x2408_0000` `AXISRAM` DMA coherence), enforces the `96 KB` `STACK` (`32 KB` `MPU` Region 0 `No Access` guard `0x2400_0000..0x2400_8000` + `64 KB` usable stack `0x2400_8000..0x2401_8000` + `HardFault` `MSP` pivot onto `BBPILOT_FAULT_STACK`), and `TIM15` is reserved for `embassy-time` (`time-driver-tim15`), leaving `TIM2`, `TIM4`, `TIM5`, and `TIM8` uncontested
- **AND** clock init configures board-specific nominal `HSE` (`16 MHz` on `bsp-ark-h7`, `8 MHz` on `bsp-lucid-h7`) into `480 MHz` `SYSCLK` / `240 MHz` `HCLK` / `120 MHz` `APB1..APB4` (`240 MHz` timer kernel clock) under `VoltageScale::Scale0`
- **AND** the common boot banner on both BSPs logs live typed `pac::RCC` fields (readiness, `SWS` source, `PLLSRC`, dividers, output enables, fractional settings, prescalers), board-specific nominal `HSE_FREQ_HZ` separately (`16 MHz` ARK / `8 MHz` Lucid), and `board.is_armed()`, without hardcoded `480MHz`/`160MHz`/`SAFE_DISARMED` literals, redundant Lucid clock literals, or measured-frequency claims
