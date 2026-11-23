# Proposal: `uart7-link-m1-2b` — ARK FPV `UART7` `RTS`/`CTS` DMA Trunk & Tokio Companion Link

Track: `design` (touches `wire-link` and `firmware-bsp` specs, adds `#![no_std]` MCU trunk responder surface in `crates/bbwire` and async Tokio trunk API in `crates/bbnav`, and wires `UART7` DMA boot/runtime tasks in `firmware/bbpilot`)
Addresses: #7 (Parent epic: #3 — Milestone `M1.2b`)
Author: `gemini` (`gemini-4-carbon`, `low`)
Approved-by: coby (2026-11-23) sha256:f9b66db96abe

## Why

`crates/bbwire` (`src/lib.rs:17-122`, `src/frame.rs:40-171`, `src/clock_sync.rs:38-161`) implements zero-allocation `postcard` + `CRC-32C` + COBS framing and four-timestamp `ClockSync`, and `crates/bbnav/src/soak.rs:21-27` exercises `CommandMux` over a synchronous in-process `SoakTransport` stub, while `firmware/bbpilot` (`src/main.rs:19-70`, `src/bsp/ark_h7.rs:1038-1220`) has not yet claimed `ARK FPV` `TELEM` (`UART7`: `PE8` `TX`, `PF6` `RX`, `PF8` `RTS`, `PE10` `CTS`) and `crates/bbnav` (`Cargo.toml:9-12`, `src/lib.rs:1-9`) has no `tokio` + `tokio-serial` hardware trunk (`git log -S 'tokio_serial'` is empty; `UART7` and `ttyAMA3` appear only in docs). Milestone `M1.2b` (#7) connects the bare-metal STM32H7 reflex controller and Linux companion (`ARK Just A Pi` CM5 `UART3` `/dev/ttyAMA3`, portable to `ARK Just A Jetson` `/dev/ttyTHS*`) across the 5-wire `RTS`/`CTS` null-modem crossover without allowing companion serial stalls to perturb the `1 kHz` MCU reflex loop.

## What Changes

- Add pure `#![no_std]`, `#![forbid(unsafe_code)]`, zero-alloc `bbwire::trunk` (`crates/bbwire/src/trunk.rs`) providing deterministic MCU-side byte-stream ingest, UART transport-error frame poisoning and `crc_error_count` tracking, `PendingPong` (`t2_mcu_rx_us` / `t3_mcu_tx_us`) priority encoding ahead of `McuTelemetry`, and trunk baud-rate validation (`921_600..=3_000_000` bps).
- Wire `ARK FPV` `TELEM` (`UART7`: `PE8` `TX`, `PF6` `RX`, `PF8` `RTS`, `PE10` `CTS`, `DMA1_CH2` TX, `DMA1_CH3` ring-buffered DMA RX in AXI SRAM) in `firmware/bbpilot` (`Cargo.toml`, `src/main.rs`, `src/bsp/{mod.rs,ark_h7.rs,lucid_h7.rs}`) with non-blocking `embassy-sync` command watch + `250 Hz` `McuTelemetry` publication, immediate hardware-timestamped `Pong` replies, `1 kHz` `CommandMux` integration, and `bsp-lucid-h7` compile parity.
- Add `tokio` + `tokio-serial` (`FlowControl::Hardware` `RTS`/`CTS`, zero `libudev`) to `Cargo.toml` / `crates/bbnav` (`src/trunk.rs`, `src/lib.rs`, `src/main.rs`), implementing split async COBS reader/writer tasks, periodic `Ping` `ClockSync` scheduling with `(ping_seq, t1)` correlation, `50 Hz` `CompanionCommand` streaming, `LinkHealthState` reporting, `bbnav trunk` CLI (`--serial-port /dev/ttyAMA3 --baud 921600` defaults), and deterministic `tokio::io::duplex` full-duplex loopback integration tests.

## Capabilities

### New Capabilities
- None (extends canonical `wire-link` and `firmware-bsp` specifications).

### Modified Capabilities
- `wire-link`: Adds pure `#![no_std]` `bbwire::trunk` MCU responder state machine and `bbnav::trunk` async Tokio + `tokio-serial` `RTS`/`CTS` companion link with `ClockSync` convergence, link-health state machine, and full-duplex `tokio::io::duplex` verification.
- `firmware-bsp`: Adds `ARK FPV` `UART7` (`PE8`/`PF6`/`PF8`/`PE10`) hardware `RTS`/`CTS` + `DMA1_CH2`/`DMA1_CH3` ring-buffered trunk tasks, lock-free `CompanionCommand` watch / `250 Hz` `McuTelemetry` bridge, and `bsp-lucid-h7` parity.

## Impact

- `Cargo.toml`, `Cargo.lock`, `crates/bbwire/src/{lib.rs,trunk.rs}`, `crates/bbnav/{Cargo.toml,src/lib.rs,src/main.rs,src/trunk.rs,src/soak.rs}`, and `firmware/bbpilot/{Cargo.toml,Cargo.lock,src/main.rs,src/bsp/mod.rs,src/bsp/ark_h7.rs,src/bsp/lucid_h7.rs}`.
- First-principles MIT/Apache-2.0 `tokio`, `tokio-serial`, `embassy-stm32`, and `embassy-sync`; zero GPLv3 sources. Unblocks `#8` (`M1.3b` `USART6` `CRSF`/`GHST`), `#9`/`M1.4b` 24h HITL burn-in, and `#24` (`M1.5` MAVLink edge gateway).
