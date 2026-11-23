## ADDED Requirements

### Requirement: `ARK FPV` `UART7` `RTS`/`CTS` ring-buffered DMA companion trunk and non-blocking reflex bridge
On `bsp-ark-h7`, `firmware/bbpilot` SHALL configure `UART7` (`PE8` `TX`, `PF6` `RX`, `PF8` `RTS`, `PE10` `CTS`) with hardware `RTS`/`CTS` flow control, configurable baud rate (`921_600..=3_000_000` bps, default `921_600`), `DMA1_CH2` async TX, and `DMA1_CH3` `RingBufferedUartRx` backed by DMA-reachable `D1 AXISRAM` (`0x2400_0000`), running decoupled async RX/TX trunk tasks that decode `bbwire` COBS frames, reply immediately to `Ping` with hardware-timestamped `Pong`, publish fresh `CompanionCommand` frames and companion heartbeats via `embassy-sync` watch/shared state into the `1 kHz` `CommandMux` reflex loop without blocking the `1 kHz` loop on `CTS` backpressure, and stream `250 Hz` (`4_000 us`) `McuTelemetry` frames while keeping `PE6` (`nARMED`) disarmed until valid RC pre-arm and preserving `bsp-lucid-h7` compile parity.

#### Scenario: Dual-BSP firmware builds link cleanly with `UART7` DMA buffers in `AXI SRAM` and disarmed boot safety preserved
- **WHEN** `task verify` and `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` run for `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`
- **THEN** both targets compile and link cleanly with zero warnings, `UART7` RX/TX DMA buffers reside in `D1 AXISRAM` (`0x2400_0000..0x2408_0000`), and `PE6` (`nARMED`) + all 9 PWM outputs remain locked in their disarmed safe state across boot and companion link stalls
