## ADDED Requirements

### Requirement: `ARK FPV` `USART1` `2 Mbps` `DxlUartBus` break-before-make DMA driver (`bsp-ark-h7`)
On `bsp-ark-h7`, `firmware/bbpilot/src/bsp/ark_h7.rs` SHALL implement `DxlUartBus` on `USART1` (`2 Mbps` `8N1`, `PB6` TX `DMA1_CH6`, `PB7` RX `DMA1_CH7` `Pull::Up`, `PB8` `nTX_EN` & `PB9` `nRX_EN` break-before-make with `ISR.TC` wait, `D1 AXISRAM` buffers, `PB8=HIGH` in `emergency_safe_actuators()`), spawning its `200 Hz` `IDs 1..=13` task (`trq = 0`, `vbus_mv = [0, 0]`) only on `Biped` while keeping `board.enforce_disarmed()`.

#### Scenario: `bsp-ark-h7` links dev and release ELFs cleanly with `USART1` `DxlUartBus` in `D1 AXISRAM` and disarmed safety preserved
- **WHEN** `task check:firmware` builds and inspects dev and release ELFs for `bsp-ark-h7` on `thumbv7em-none-eabihf`
- **THEN** `firmware/bbpilot` compiles and links cleanly within Bank 1 (`< 0x0810_0000`) with zero warnings, binds `USART1`/`DMA1_STREAM6`/`DMA1_STREAM7`, places `USART1` DMA buffers in `D1 AXISRAM`, and tri-states `PB8=HIGH` in `emergency_safe_actuators()`
- **AND** `DxlUartBus` enforces `idle RX` (`PB8=HIGH, PB9=LOW`) and `TX` (`PB9=HIGH -> PB8=LOW -> DMA TX + ISR.TC -> PB8=HIGH -> PB9=LOW`), spawns only on `Biped` (`PB6`–`PB9` untouched on other domains), and keeps `PE6` high-Z and DXL torque off while `board.enforce_disarmed()` remains active
