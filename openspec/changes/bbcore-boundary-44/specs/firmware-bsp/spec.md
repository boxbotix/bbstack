## MODIFIED Requirements

### Requirement: `ARK FPV` `SPI1` DMA `1 kHz` IMU auto-probe and `Bank2Region` Flash parameter boot initialization
On `bsp-ark-h7`, `firmware/bbpilot` SHALL derive `PLL1_Q = 160 MHz` (`SPI1` kernel clock) from one shared `bbdrv::stm32h7` definition, assert `PI11` (`VDD_3V3_SENSORS1_EN`), probe `SPI1` Mode 3 via `bbdrv::imu::ImuSession` (`<= 1 MHz` probe, `20 MHz` `IIM-42653` / `10 MHz` `LSM6DSV32X` run), pace `1 kHz` DMA bursts by `PF2` `DRDY`, and load `bbcore::param::ParamStore` on `Bank2Region` (`bbdrv::stm32h7` ECC/erase helpers) while keeping `PE6` disarmed and `bsp-lucid-h7` compiling.

#### Scenario: Both `bsp-ark-h7` and `bsp-lucid-h7` link complete ELFs with DMA-reachable `SPI1` buffers and `Bank2Region` Flash store
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings, `SPI1` (`PA5` `SCK`, `PG9` `MISO`, `PB5` `MOSI`, `PI9` `CS`, `PF2` `DRDY` `EXTI`) DMA buffers reside in AXI SRAM (`0x2401_8000..0x2408_0000`), and `PE6` (`nARMED`) + all 9 PWM outputs remain locked disarmed through sensor/Flash bring-up
- **AND** `PLL1_Q = 160 MHz` (`STM32H7_PLL1_VCO_HZ / STM32H7_PLL1_Q_DIV`) is defined once in `bbdrv::stm32h7` for both clock init and `ArkSpi1Bus` prescaler selection (`<= 24 MHz` -> `20 MHz` `IIM-42653`, `<= 10 MHz` -> `10 MHz` `LSM6DSV32X`, bounded `DRDY` timeout fallback), and `ParamStore` uses `Bank2Region` (`0x000C_0000` / `0x000E_0000`) with `bbdrv::stm32h7` ECC-probe and non-masking erase helpers
