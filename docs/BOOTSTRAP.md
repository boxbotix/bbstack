# Bootstrapping `boxbotix/bbstack`

## 1. Host & Embedded Toolchain Prerequisites

```bash
rustup target add thumbv7em-none-eabihf
cargo install probe-rs-tools --locked
cargo install flip-link --locked
```

## 2. Pixracer R12/R15 (`STM32F427VIT6`) Bench Pin Reference

Use these pin mappings in `firmware/bbpilot/src/bsp/pixracer_f4.rs`:
* **`TELEM1` (USART2 -> Pi 4 Companion Link):** `PD5` (`TX`), `PD6` (`RX`), `PD4` (`RTS`), `PD3` (`CTS`)
* **`TELEM2` (USART3 -> Alt Companion / Debug):** `PD8` (`TX`), `PD9` (`RX`), `PD12` (`RTS`), `PD11` (`CTS`)
* **2.4GHz CRSF RX (420,000 baud uninverted):** Wire to **`UART4` (`PA0` TX / `PA1` RX, GPS/Serial4 port)** to bypass the legacy SBUS XOR inverter on `RCIN`.
* **SPI1 (IMUs — MPU9250 & ICM-20608):** `PA5` (`SCK`), `PA6` (`MISO`), `PA7` (`MOSI`), `PC2` (`MPU9250_CS`), `PC15` (`ICM20608_CS`)
* **SPI2 (FRAM 256KB):** `PB10` (`SCK`), `PB14` (`MISO`), `PB15` (`MOSI`), `PD10` (`FRAM_CS`)
* **Direct Timer Outputs 1-6:** `PE14` (`TIM1_CH4`), `PE13` (`TIM1_CH3`), `PE11` (`TIM1_CH2`), `PE9` (`TIM1_CH1`), `PD13` (`TIM4_CH2`), `PD14` (`TIM4_CH3`)
* **CAN1 (`bxCAN` 1 Mbps DroneCAN):** `PD0` (`RX`), `PD1` (`TX`), `PB6` (`CAN_SILENT` — drive LOW to enable transceiver)

## 3. Core Verification Commands

```bash
# Run host + no_std unit & golden-vector tests
cargo test --workspace

# Check strict Cortex-M4F/M7F compatibility on shared no_std crates
cargo check -p bbcore -p bbwire -p bbcrsf --target thumbv7em-none-eabihf

# Cross-check Pixracer F4 and ARK H7 MCU firmware targets
cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-pixracer-f4
cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --no-default-features --features bsp-ark-h7
```
