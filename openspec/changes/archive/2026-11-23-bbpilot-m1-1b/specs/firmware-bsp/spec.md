## ADDED Requirements

### Requirement: `ARK FPV` `SPI1` DMA `1 kHz` IMU auto-probe and `Bank2Region` Flash parameter boot initialization
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure `PLL1_Q = 160 MHz` (`SPI1` kernel clock), assert `PI11` (`VDD_3V3_SENSORS1_EN`) high prior to probing `SPI1` (`PA5` `SCK`, `PG9` `MISO`, `PB5` `MOSI`, `PI9` `CS`, `PF2` `DRDY` `EXTI`) in SPI Mode 3, probe `WHO_AM_I` at `<= 1 MHz` before stepping `SPI1` to `<= 24 MHz` (`20 MHz`) for `IIM-42653` or `<= 10 MHz` (`10 MHz`) for `LSM6DSV32X`, execute a deterministic `1 kHz` async DMA burst-read loop paced by `PF2` `DRDY` (with bounded timeout fallback), and load/initialize `bbcore::param::ParamStore` against `STM32H743` internal Flash `Bank2Region` (`0x000C_0000` / `0x000E_0000`) while keeping `PE6` (`nARMED`) disarmed and preserving `bsp-lucid-h7` compile parity.

#### Scenario: Both `bsp-ark-h7` and `bsp-lucid-h7` link complete ELFs with DMA-reachable `SPI1` buffers and `Bank2Region` Flash store
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings, `SPI1` DMA buffers reside in DMA-accessible AXI SRAM (`0x2400_0000`), and `PE6` (`nARMED`) + all 9 PWM outputs remain locked in their disarmed safe state throughout sensor/Flash bring-up
