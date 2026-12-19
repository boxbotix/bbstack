## MODIFIED Requirements

### Requirement: `ARK FPV` `SPI1` DMA `1 kHz` IMU auto-probe and `Bank2Region` Flash parameter boot initialization
On `bsp-ark-h7`, `firmware/bbpilot` SHALL derive `PLL1_Q = 160 MHz` from shared `bbdrv::stm32h7` `PLL1` inputs (checking each BSP's `HSE`/predivider/multiplier), assert `PI11`, probe `SPI1` Mode 3 via `bbdrv::imu::ImuSession` using derived `/256`, `/8`, `/16` targets (rejecting unsupported requests, keeping clock validation), pace `1 kHz` DMA by `PF2` `DRDY`, and load `ParamStore` on `Bank2Region` (`bbdrv::stm32h7` ECC/erase) while keeping `PE6` disarmed and `bsp-lucid-h7` compiling.

#### Scenario: Both `bsp-ark-h7` and `bsp-lucid-h7` link complete ELFs with DMA-reachable `SPI1` buffers and `Bank2Region` Flash store
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings, `SPI1` (`PA5` `SCK`, `PG9` `MISO`, `PB5` `MOSI`, `PI9` `CS`, `PF2` `DRDY` `EXTI`) DMA buffers reside in AXI SRAM (`0x2401_8000..0x2408_0000`), and `PE6` (`nARMED`) + all 9 PWM outputs remain locked disarmed through sensor/Flash bring-up
- **AND** `PLL1_Q = 160 MHz` derives from shared `bbdrv::stm32h7` `PLL1` inputs verified against each BSP's `HSE`/predivider/multiplier, and `ArkSpi1Bus` uses `PLL1_Q / 256` (`625 kHz`) at construction and rail reset, mapping the three supported chip ceilings (`1 MHz`, `24 MHz`, `10 MHz`) to `/256`, `/8` (`20 MHz`), `/16` (`10 MHz`) while rejecting unsupported requests and retaining actual-clock validation
- **AND** `1 kHz` sampling retains bounded `DRDY` timeout fallback, and `ParamStore` uses `Bank2Region` (`0x000C_0000`/`0x000E_0000`) with `bbdrv::stm32h7` ECC-probe and non-masking erase helpers
