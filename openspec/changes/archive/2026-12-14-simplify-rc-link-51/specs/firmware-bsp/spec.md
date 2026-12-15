## MODIFIED Requirements

### Requirement: `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and `< 2 ms` `1 kHz` `CommandMux` bridge
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure `USART6` (`420,000` baud: 1-wire `GHST` `PC6`/`PC7` or 2-wire `CRSF` `PC6`/`PC7`) with `32`-byte `DMA1_CH4`/`DMA1_CH5` `RingBufferedUartRx` in `D1 AXISRAM`, hold `CommandMux` and `McuRcEndpoint` in `ThreadModeRawMutex`-locked `RcSharedState` installed before spawn, apply decoded RC snapshots directly to `CommandMux::update_crsf` with `RC_MUX_WAKE`, inhibit `Auto` switching while armed/arm-staged, and keep `bsp-lucid-h7` parity.

#### Scenario: Dual-BSP firmware builds link cleanly with `USART6` DMA buffers in `AXI SRAM` and `< 2 ms` RC override bridge
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings and place `USART6` DMA RX ring buffers in `D1 AXISRAM` (`0x2401_8000..0x2408_0000`)
- **AND** `usart6_rc_rx_task` applies decoded RC snapshots directly to `CommandMux::update_crsf` under `ThreadModeRawMutex`, `main` steps `CommandMux` on `RC_MUX_WAKE` and `1 kHz` ticks while publishing board arm-latch state before every yield, and `Auto` reconfiguration stays inhibited whenever armed or arm-staged
