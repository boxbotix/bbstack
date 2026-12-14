## MODIFIED Requirements

### Requirement: `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and `< 2 ms` `1 kHz` `CommandMux` bridge
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure `USART6` (`420,000` baud: 1-wire `GHST` on `PC6` / `PC7` or 2-wire `CRSF` on `PC6`/`PC7`) with `32`-byte `DMA1_CH4`/`DMA1_CH5` `RingBufferedUartRx` in `D1 AXISRAM`, decode via `McuRcEndpoint`, publish O(1) coalesced updates via `RcPendingBridge` + `RC_MUX_WAKE` for `< 2 ms` preemption, inhibit `Auto` `USART6` reconfiguration whenever armed or arm-staged, and preserve `BBPM` v1 compatibility and `bsp-lucid-h7` compile parity.

#### Scenario: Dual-BSP firmware builds link cleanly with `USART6` DMA buffers in `AXI SRAM` and `< 2 ms` RC override bridge
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings and place `USART6` DMA RX ring buffers in `D1 AXISRAM` (`0x2401_8000..0x2408_0000`)
- **AND** `main` drains O(1) coalesced `USART6` updates into `CommandMux::update_crsf` on `RC_MUX_WAKE` and `1 kHz` ticks while publishing live armed/arm-staging state to inhibit `USART6` reconfiguration whenever armed
