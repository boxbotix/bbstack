# Bootstrapping `boxbotix/bbstack`

## 1. Host & Embedded Toolchain Prerequisites

```bash
rustup target add thumbv7em-none-eabihf
cargo install probe-rs-tools --locked
```

> Stack-overflow protection is built directly into `firmware/bbpilot/build.rs` + `src/bsp/mod.rs` + `src/main.rs`
> (`96 KB` bottom-of-`AXISRAM` `STACK` region below `.data`/`.bss` — `32 KB` Cortex-M7 `MPU` Region 0
> `No Access` mapped guard + `64 KB` usable stack — and a stackless `HardFault` assembly `MSP` pivot onto
> `BBPILOT_FAULT_STACK`) using stock `rust-lld`; no external linker wrapper binary is required.

## 2. ARK FPV (`STM32H743IIK6`) & ARK Just A Pi (`CM5`) Reference

> For complete bench power isolation rules, zero-squint tactile connector maps, stock 64-bit Raspberry Pi OS Lite `/boot/firmware/config.txt` carrier setup, and CM5 eMMC `rpiboot` flashing steps, see [`docs/hardware/bench-wiring.md`](hardware/bench-wiring.md).

Use these vendor-documented pin mappings (from ARK Electronics documentation & BSD-3 `PX4/PX4-Autopilot` `boards/ark/fpv/`) in `firmware/bbpilot/src/bsp/ark_h7.rs`:
* **Clocks:** `16 MHz` HSE crystal (`PH0`/`PH1`), `32.768 kHz` LSE -> `480 MHz` SYSCLK (`VOS0`), `240 MHz` HCLK.
* **`TELEM` (`UART7` -> `ARK Just A Pi` `UART3` `/dev/ttyAMA3` Companion Trunk):** `PE8` (`TX`), `PF6` (`RX`), `PF8` (`RTS`), `PE10` (`CTS`).
  * **Null-Modem & 5V Isolation Rule:** Both `ARK FPV` `TELEM` and `ARK Just A Pi` `UART3` (`GPIO8`–`GPIO11`, `dtoverlay=uart3,ctsrts`) use Pixhawk DTE pinout (`Pin 2 = TX`, `Pin 3 = RX`, `Pin 4 = CTS`, `Pin 5 = RTS`, `Pin 1 = 5V`). Wire a **5-conductor crossover JST-GH cable** (`2 <-> 3`, `4 <-> 5`, `6 -> 6` `GND`) and **leave Pin 1 (`5V`) unpopulated** so independent USB-C / `ARK PAB Power` 5V rails never back-feed.
* **`RC` (`USART6` -> 2.4 GHz `GHST` / `CRSF` RX, 420,000 baud uninverted):** Dedicated 4-pin JST-GH `RC` port (`Pin 1 = 5V`, `Pin 2 = PC7 USART6_RX`, `Pin 3 = PC6 USART6_TX`, `Pin 4 = GND`):
  * **1-Wire Half-Duplex `GHST` (`Orqa Ghost Atto 2.4 GHz`):** Wire receiver `S` to **Pin 3 (`PC6` `USART6_TX`)** and **leave Pin 2 (`PC7`) empty** (`embassy_stm32::usart::Uart::new_half_duplex` on `USART6`/`PC6`, `0x82` RC uplink + `0x89` telemetry downlink). If a bench harness lands `S` on Pin 2 (`PC7`), STM32H7 `USART_CR2.SWAP` can remap single-wire half-duplex onto `PC7` in software without repinning.
  * **2-Wire Full-Duplex `CRSF` (`ELRS 2.4` / `TBS Tracer`):** Wire receiver `RX -> Pin 3` (`PC6` `USART6_TX`) and receiver `TX -> Pin 2` (`PC7` `USART6_RX`).
* **Primary IMU (`SPI1`):** `PA5` (`SCK`), `PG9` (`MISO`), `PB5` (`MOSI`), `PI9` (`CS`), `PF2` (`DRDY`), `PI11` (`VDD_3V3_SENSORS1_EN`), `PB10` (`HEATER` / `TIM2_CH3`) — InvenSense `IIM-42653` (`WHO_AM_I = 0x56`, `ARK-FPV` up to 24 MHz SPI) or ST `LSM6DSV32X` (`WHO_AM_I = 0x70`, `ARK-FPV-32X` up to 10 MHz SPI).
* **Onboard Baro & Mag:** Bosch `BMP388`/`BMP390` on `I2C2` (`PF1` `SCL`, `PF0` `SDA`); ST `IIS2MDC` on `I2C4` (`PF14` `SCL`, `PF15` `SDA`, `PF13` `DRDY`).
* **Non-Volatile Parameter Store:** Internal `STM32H743II` dual-bank Flash (2 MB; Bank 2 Sectors 6–7 `0x081C_0000..0x0820_0000`) + `SDMMC2` MicroSD (`PD6` `CK`, `PD7` `CMD`, `PB14` `D0`, `PB15` `D1`, `PG11` `D2`, `PB4` `D3`); no external SPI FRAM chip. For corrupt Bank 2 store diagnosis and SWD recovery, see [`docs/hardware/bench-wiring.md` §6](hardware/bench-wiring.md#6-recovering-a-corrupt-bank-2-parameter-store-swd).
* **Actuator Timer Outputs 1–9 (`PWM UART4` + `PWM EXTRA`):**
  * Outputs 1–4 (`TIM5`, DMA1 BDShot/PWM on **8-pin JST-GH `PWM UART4`**, Pins 4–7; Pin 1 `VBAT IN`, Pin 2 `CURR_IN_EXT`, Pin 3 `UART4_RX_EXT` ESC telemetry, Pin 8 `GND`): `PI0` (`TIM5_CH4` = Ch 1), `PH12` (`TIM5_CH3` = Ch 2), `PH11` (`TIM5_CH2` = Ch 3), `PH10` (`TIM5_CH1` = Ch 4)
  * Outputs 5–8 (`TIM8`, DMA1 BDShot/PWM on **6-pin JST-SH `PWM EXTRA`**, Pins 1–4; Pin 6 `GND`): `PI5` (`TIM8_CH1` = Ch 5), `PI6` (`TIM8_CH2` = Ch 6), `PI7` (`TIM8_CH3` = Ch 7), `PI2` (`TIM8_CH4` = Ch 8)
  * Output 9 (`TIM4`, PWM on **6-pin JST-SH `PWM EXTRA`**, Pin 5; Pin 6 `GND`): `PD12` (`TIM4_CH1` = Ch 9)
  * Arming & RGB status GPIOs: `PE6` (`nARMED`, high-Z input when disarmed via external pull-up, driven LOW when armed); `PE3` (`nLED_RED`), `PE4` (`nLED_GREEN`), `PE5` (`nLED_BLUE`).
* **`CAN` (`FDCAN1` 1 Mbps DroneCAN):** `PD0` (`RX`), `PD1` (`TX`).
* **`GPS` (`USART1` + `I2C1`):** `PB6` (`TX`), `PB7` (`RX`), `PB8` (`SCL`), `PB9` (`SDA`).
* **`DEBUG` (6-pin JST-SH -> `ARK Pixhawk Debug Adapter`):** `PA13` (`SWDIO`), `PA14` (`SWCLK`), `PD8` (`USART3_TX`), `PD9` (`USART3_RX`), `Pin 1` (`3V3_FMU` -> high-impedance `VTref` sense input on `STLINK-V3MINIE` / J-Link; keep all 6 wires intact and power `ARK FPV` via `USB-C` or `VBAT`).

## 3. Core Verification Commands

```bash
# Run host + no_std unit & golden-vector tests
cargo test --workspace

# Check strict Cortex-M7F compatibility on shared no_std crates
cargo check -p bbcore -p bbwire -p bbcrsf --target thumbv7em-none-eabihf

# Cross-check & link ARK FPV H7 (default) and Lucid H7 MCU firmware ELFs (dev + release LTO)
cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7
cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --no-default-features --features bsp-lucid-h7
cargo build --release --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7
cargo build --release --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --no-default-features --features bsp-lucid-h7
```
