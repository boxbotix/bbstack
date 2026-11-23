# Proposal: `usart6-rc-m1-3b` — ARK FPV `USART6` `CRSF`/`GHST` RC Link & `< 2 ms` `CommandMux` Bridge

Track: `design` (touches `crsf-mux` and `firmware-bsp` specs, adds `#![no_std]` MCU RC endpoint surface in `crates/bbcrsf` + `RcReceiverMode` in `crates/bbcore`, and wires `USART6` DMA boot/runtime tasks in `firmware/bbpilot`)
Addresses: #8 (Parent epic: #3 — Milestone `M1.3b`)
Author: `gemini` (`gemini-3.1-pro`, `low`)
Approved-by: coby (2026-11-23) sha256:e805b31ab1e0

## Why

`crates/bbcrsf` (`src/lib.rs:5-92`, `src/parser.rs:219-260`, `src/ghst.rs:574-947`) implements zero-allocation `420_000`-baud `CRSF` and single-wire `GHST` parsers plus `GhstLinkTracker`, and `crates/bbcore/src/mux.rs:306-460` implements the `1 kHz` 4-state `CommandMux`, while `firmware/bbpilot` (`src/main.rs:13,80-96`, `src/bsp/ark_h7.rs:46-53,1211-1219`) still leaves `bbcrsf` unused (`use {bbcrsf as _}`) and leaves `ARK FPV` `RC` (`USART6`: `PC6` `TX`, `PC7` `RX` per `docs/BOOTSTRAP.md:17-19`) unclaimed (`git log -S 'CrsfLinkTracker'` is empty; `USART6` appears only in docs). Milestone `M1.3b` (#8) wires `ARK FPV` `USART6` (`1`-wire half-duplex `GHST` on Pin 3 `PC6` for Orqa Ghost Atto and `2`-wire `CRSF` on `PC6`/`PC7` for ELRS/Tracer) directly into the `1 kHz` `CommandMux` loop for `< 2 ms` hardware-isolated safety pilot override, completing `#8` and unblocking `#9` (`M1.4b` 24-hour HITL burn-in).

## What Changes

- Add pure `#![no_std]`, `#![forbid(unsafe_code)]`, zero-alloc `bbcrsf::rc_link` (`crates/bbcrsf/src/rc_link.rs`) providing `CrsfLinkTracker` (`0x14` `LINK_STATISTICS` `1..=100` validation, `300_000 us` stats freshness, `150_000 us` `0x16` channel freshness, immediate `lq == 0` disconnect) and unified `McuRcEndpoint` (`CRSF` + `GHST` byte-stream ingest, UART hardware-error recovery, and normalized `RcMuxSnapshot` output without coupling `bbcrsf` to `bbcore`).
- Add backwards-compatible `RcReceiverMode` (`Auto = 0`, `GhstHalfDuplexPc6 = 1`, `CrsfFullDuplexPc6Pc7 = 2`, `GhstHalfDuplexPc7 = 3`) in `ParamBlock` (`crates/bbcore/src/param.rs:40-53,113-141` reserved byte `40`, preserving existing `BBPM` v1 Flash records).
- Wire `ARK FPV` `RC` (`USART6` at `420_000` baud uninverted: `Uart::new_half_duplex` `OpenDrainPullUp` on `PC6` + `Uart::new` `rx_pull = Pull::Up` on `PC6`/`PC7`, `DMA1_CH4`/`DMA1_CH5` `RingBufferedUartRx` in `D1 AXISRAM`) via non-blocking `firmware/bbpilot/src/rc.rs` (`embassy-sync` `Watch`) into `main.rs`'s `1 kHz` `CommandMux` loop (`< 2 ms` override), preserving `bsp-lucid-h7` compile parity.

## Capabilities

### New Capabilities
- None (extends canonical `crsf-mux` and `firmware-bsp` specifications).

### Modified Capabilities
- `crsf-mux`: Adds `#![no_std]` `bbcrsf::rc_link` (`CrsfLinkTracker` + `McuRcEndpoint`) enforcing `CRSF` `0x14`/`0x16` pre-arm link-quality freshness parity alongside `GhstLinkTracker` and deterministic UART hardware-error recovery.
- `firmware-bsp`: Adds `ARK FPV` `USART6` (`PC6` 1-wire half-duplex `GHST` + `PC6`/`PC7` 2-wire `CRSF`) `420_000`-baud DMA/interrupt RC task, non-blocking `1 kHz` `CommandMux` bridge (`< 2 ms` override), and `bsp-lucid-h7` parity.

## Impact

- `crates/bbcrsf/src/{lib.rs,rc_link.rs}`, `crates/bbcore/src/{lib.rs,param.rs}`, and `firmware/bbpilot/src/{main.rs,rc.rs,bsp/mod.rs,bsp/ark_h7.rs,bsp/lucid_h7.rs}` (`0` new external Cargo dependencies).
- Clean-room first-principles + Tier-1 MIT `BossHobby/QUICKSILVER` / BSD-3 `PX4/PX4-Autopilot` (`PROVENANCE.md`); zero GPLv3 sources. Closes `#8` and unblocks `#9` (`M1.4b`).
