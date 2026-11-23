# firmware-bsp Specification

## Purpose
Defines the supported STM32H7 board-support feature set (`bsp-ark-h7` default, `bsp-lucid-h7` alternate), verification gate coverage (`Taskfile.yml`), and hardware bootstrap pin/connector contracts (`docs/BOOTSTRAP.md`) for `firmware/bbpilot`.
## Requirements
### Requirement: Single-board STM32H7 feature selection and dual-BSP verification gate
The `firmware/bbpilot` crate SHALL default to `bsp-ark-h7` (`embassy-stm32/stm32h743ii`), provide `bsp-lucid-h7` (`embassy-stm32/stm32h743vi`) as an explicit `--no-default-features` target without legacy `STM32F427` features, reject builds with zero or multiple board features enabled, and pass `task check:firmware` across both `bsp-ark-h7` and `bsp-lucid-h7` on `thumbv7em-none-eabihf`.

#### Scenario: Default ARK FPV H7 and alternate Lucid H7 targets pass firmware verification
- **WHEN** `task check:firmware` (or `task verify`) runs on the repository
- **THEN** `cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` and `cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --no-default-features --features bsp-lucid-h7` both exit `0`

#### Scenario: Missing or simultaneous board features fail compilation
- **WHEN** `firmware/bbpilot` is checked with `--no-default-features` alone or `--all-features`
- **THEN** compilation fails deterministically rather than silently selecting an ambiguous MCU pinout

### Requirement: Verified ARK FPV connector map and Just A Pi crossover trunk specification
`docs/BOOTSTRAP.md` SHALL document the verified `ARK FPV` (`STM32H743IIK6`) peripheral and connector assignments — distinguishing the **8-pin JST-GH `PWM UART4`** connector (Pins 4–7 `TIM5` Ch 1–4, Pin 1 `VBAT IN`, Pin 2 `CURR_IN_EXT`, Pin 3 `UART4_RX_EXT`, Pin 8 `GND`) from the **6-pin JST-SH `PWM EXTRA`** connector (Pins 1–4 `TIM8` Ch 5–8, Pin 5 `TIM4` Ch 9, Pin 6 `GND`) — alongside the 5-wire `TELEM` (`UART7`) <-> `ARK Just A Pi` `UART3` (`/dev/ttyAMA3`) null-modem crossover (`2<->3`, `4<->5`, `6->6` `GND`) with Pin 1 (`5V`) unpopulated.

#### Scenario: Actuator and companion trunk pinouts match vendor hardware tables
- **WHEN** an implementer or bench builder consults `docs/BOOTSTRAP.md` for `ARK FPV` and `ARK Just A Pi`
- **THEN** channels 1–4 map to 8-pin JST-GH `PWM UART4`, channels 5–9 map to 6-pin JST-SH `PWM EXTRA`, and the `TELEM` <-> `UART3` trunk crosses `TX`/`RX` and `CTS`/`RTS` without connecting the `5V` pins

### Requirement: Bootable Cortex-M7 480 MHz runtime and explicit `TIM15` time driver
`firmware/bbpilot` SHALL target `cortex-m7` (`thumbv7em-none-eabihf`, enforced from both repository-root `.cargo/config.toml` and crate-local `firmware/bbpilot/.cargo/config.toml`) with `-Tlink.x` and `-Tdefmt.x` linker scripts, link `embassy-executor`, `defmt`, `defmt-rtt`, and `panic-probe` into a complete ELF exposing vector-table entry symbols (`_start` / `Reset`) with zero linker warnings, reserve `TIM15` (`time-driver-tim15`) for `embassy-time` so `TIM2`, `TIM4`, `TIM5`, and `TIM8` remain uncontested, and configure the `16 MHz` HSE oscillator into a `480 MHz` `SYSCLK` / `240 MHz` `HCLK` / `120 MHz` `APB1..APB4` (`240 MHz` timer kernel clock) tree under `VoltageScale::Scale0`.

#### Scenario: Full ELF build links vector table cleanly with `-C target-cpu=cortex-m7` from both root and crate directories
- **WHEN** `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` (and `--no-default-features --features bsp-lucid-h7`) runs from repository root or inside `firmware/bbpilot`
- **THEN** `rustc` receives `-C target-cpu=cortex-m7` and Cargo links a complete ELF binary containing `Reset` / `_start` vector symbols with zero compiler or linker warnings

### Requirement: ARK FPV `PE6` (`nARMED`) high-Z disarm interlock and 9-channel disarmed PWM boot initialization
On `bsp-ark-h7`, `firmware/bbpilot/src/bsp/ark_h7.rs` SHALL initialize active-low RGB status LEDs (`PE3` Red, `PE4` Green, `PE5` Blue), encapsulate `PE6` (`nARMED`) privately as a high-impedance floating input (`Pull::None`, pulled high externally = SAFE/DISARMED) that only drives LOW after `TIM5`, `TIM8`, and `TIM4` have each confirmed a post-staging Update Event (`UEV`) latching newly armed `CCRx` preload values into active shadow registers (preserving collected confirmations across identical pending duty refreshes while resetting the barrier when pending duties change), and initialize all 9 hardware timer PWM outputs — Ch 1–4 on `TIM5` (`PI0`=`TIM5_CH4`, `PH12`=`TIM5_CH3`, `PH11`=`TIM5_CH2`, `PH10`=`TIM5_CH1` on 8-pin JST-GH `PWM UART4` Pins 4–7), Ch 5–8 on `TIM8` (`PI5`=`TIM8_CH1`, `PI6`=`TIM8_CH2`, `PI7`=`TIM8_CH3`, `PI2`=`TIM8_CH4` on 6-pin JST-SH `PWM EXTRA` Pins 1–4), and Ch 9 on `TIM4` (`PD12`=`TIM4_CH1` on `PWM EXTRA` Pin 5) — with disarmed compare duty transferred into active shadow registers (`UG = 1`) and stopped `CNT` parked at `ARR` (`inactive_boot_counter`) BEFORE enabling any timer channel output (`CCxE`), `MOE`, or counter (`CEN`).

#### Scenario: Boot initialization and re-arm latch prevent pre-start pulse stretch and stale compare exposure while progressing under 1 kHz refreshes
- **WHEN** `bsp::init()` completes at MCU boot on `bsp-ark-h7`, or `apply_actuators(true, ...)` refreshes armed duties over `400 Hz` (`2_500 us` period) timers
- **THEN** all 9 PWM pins remain inactive LOW (`CNT == ARR >= CCR`) until `CEN = 1` rolls `ARR -> 0` for an exact `900 us` first pulse, `PE6` (`nARMED`) stays high-Z on arm/re-arm or changed pending duty until `poll_arm_latch()` observes a post-staging `UEV` across all three timer banks, and identical `1 kHz` idle refreshes preserve rollover confirmations so hardware shadow registers finish latching within `<= 2_500 us` (one PWM period) and `PE6` asserts LOW on the first subsequent `poll_arm_latch()` (`<= 2_500 us` plus one poll interval, e.g. `3_000 us` under `1_000 us` polling)

### Requirement: `ARK FPV` `SPI1` DMA `1 kHz` IMU auto-probe and `Bank2Region` Flash parameter boot initialization
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure `PLL1_Q = 160 MHz` (`SPI1` kernel clock), assert `PI11` (`VDD_3V3_SENSORS1_EN`) high prior to probing `SPI1` (`PA5` `SCK`, `PG9` `MISO`, `PB5` `MOSI`, `PI9` `CS`, `PF2` `DRDY` `EXTI`) in SPI Mode 3, probe `WHO_AM_I` at `<= 1 MHz` before stepping `SPI1` to `<= 24 MHz` (`20 MHz`) for `IIM-42653` or `<= 10 MHz` (`10 MHz`) for `LSM6DSV32X`, execute a deterministic `1 kHz` async DMA burst-read loop paced by `PF2` `DRDY` (with bounded timeout fallback), and load/initialize `bbcore::param::ParamStore` against `STM32H743` internal Flash `Bank2Region` (`0x000C_0000` / `0x000E_0000`) while keeping `PE6` (`nARMED`) disarmed and preserving `bsp-lucid-h7` compile parity.

#### Scenario: Both `bsp-ark-h7` and `bsp-lucid-h7` link complete ELFs with DMA-reachable `SPI1` buffers and `Bank2Region` Flash store
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings, `SPI1` DMA buffers reside in DMA-accessible AXI SRAM (`0x2400_0000`), and `PE6` (`nARMED`) + all 9 PWM outputs remain locked in their disarmed safe state throughout sensor/Flash bring-up

### Requirement: `ARK FPV` `UART7` `RTS`/`CTS` ring-buffered DMA companion trunk and non-blocking reflex bridge
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure `UART7` (`PE8` `TX`, `PF6` `RX`, `PF8` `RTS`, `PE10` `CTS`) with hardware `RTS`/`CTS` flow control, configurable baud rate (`921_600..=3_000_000` bps, default `921_600`), `DMA1_CH2` async TX, and `DMA1_CH3` `RingBufferedUartRx` backed by DMA-reachable `D1 AXISRAM` (`0x2400_0000`), running decoupled async RX/TX trunk tasks that decode `bbwire` COBS frames, reply immediately to `Ping` with hardware-timestamped `Pong`, publish fresh `CompanionCommand` frames and companion heartbeats via `embassy-sync` watch/shared state into the `1 kHz` `CommandMux` reflex loop without blocking the `1 kHz` loop on `CTS` backpressure, and stream `250 Hz` (`4_000 us`) `McuTelemetry` frames while keeping `PE6` (`nARMED`) disarmed until valid RC pre-arm and preserving `bsp-lucid-h7` compile parity.

#### Scenario: Dual-BSP firmware builds link cleanly with `UART7` DMA buffers in `AXI SRAM` and disarmed boot safety preserved
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings, `UART7` RX/TX DMA buffers reside in `D1 AXISRAM` (`0x2400_0000..0x2408_0000`), and `PE6` (`nARMED`) + all 9 PWM outputs remain locked in their disarmed safe state across boot and companion link stalls

### Requirement: `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and `< 2 ms` `1 kHz` `CommandMux` bridge
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure the dedicated 4-pin JST-GH `RC` port (`USART6` at `420,000` baud uninverted: 1-wire half-duplex `GHST` on Pin 3 `PC6` `USART6_TX` via `Uart::new_half_duplex` with `OutputConfig::OpenDrainPullUp` — plus `PC7` `new_half_duplex_on_rx` pin-swap support — and 2-wire `CRSF` on `PC6` `TX` / `PC7` `RX` via `Uart::new` with `rx_pull = Pull::Up`) backed by `DMA1_CH4`/`DMA1_CH5` `RingBufferedUartRx` (`32`-byte circular ring = `16`-byte `381 us` DMA wakeup stride, bounding modeled wire-plus-DMA wakeup across `10..=18`-byte `GHST` and `26..=64`-byte `CRSF` frames to `<= 1,881 us < 2,000 us`) in DMA-reachable `D1 AXISRAM` (`0x2400_0000`), decode incoming RC bytes asynchronously via `bbcrsf::rc_link::McuRcEndpoint`, publish ordered disconnect/channel updates via non-blocking `embassy-sync` shared/watch state (`RcPendingBridge`) + `RC_MUX_WAKE` into `main`'s `CommandMux::update_crsf` loop for `< 2 ms` hardware-isolated `DirectCrsfOverride` preemption (serviced concurrently even during delayed `SPI1` `DRDY` waits without cancelling in-flight IMU sampling), and preserve `BBPM` v1 `ParamBlock` compatibility (`RcReceiverMode`) and `bsp-lucid-h7` compile parity.

#### Scenario: Dual-BSP firmware builds link cleanly with `USART6` DMA buffers in `AXI SRAM` and `< 2 ms` RC override bridge
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings, `USART6` DMA RX ring buffers reside in `D1 AXISRAM` (`0x2400_0000..0x2408_0000`), and `main` drains ordered `USART6` RC updates into `CommandMux::update_crsf` on both `RC_MUX_WAKE` and `1 kHz` ticks while preserving disarmed boot safety
