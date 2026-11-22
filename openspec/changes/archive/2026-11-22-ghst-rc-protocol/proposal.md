# Proposal: `ghst-rc-protocol` — Native 420k 1-Wire `GHST` RC Codec, Pre-Arm-Safe Link Tracker & `ARK FPV` Pin 3 (`PC6`) Docs

Track: `design` (adds exported `#![no_std]` surface in `crates/bbcrsf` and adds a Requirement to `openspec/specs/crsf-mux/spec.md`)
Addresses: #8 (Parent epic: #3 — Milestone `M1.3c`, Orqa Ghost Atto 2.4 GHz Receiver)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: Coby (2026-11-22) sha256:a932477ecf82

## Why

Phase 1 bench hardware now uses an **Orqa / ImmersionRC Ghost Atto 2.4 GHz Receiver** paired with an Orqa / Ghost transmitter. Stock Ghost Atto receivers do not output 2-wire `CRSF` (`0xC8`, currently the sole protocol in `crates/bbcrsf/src/lib.rs:5-64` and `docs/BOOTSTRAP.md:17`); they speak **420,000-baud single-wire half-duplex `GHST`** (`0x82` `GHST_ADDR_FC` uplink + `0x89` `GHST_ADDR_RX` downlink) wired to **`ARK FPV` `RC` Pin 3 (`USART6_TX` / `PC6`)** with **Pin 2 (`USART6_RX` / `PC7`) left empty**. Furthermore, because `GHST` time-multiplexes auxiliary switch banks (`0x10` Ch 5–8, `0x11` Ch 9–12, `0x12` Ch 13–16) and link quality (`0x13`) across consecutive packets, feeding partial frames directly into `bbcore::CommandMux` (`crates/bbcore/src/mux.rs:369-407`) could synthesize a false `arm_switch_active == false` sample before `0x10` arrives and bypass the pre-arm hot-switch latch.

## What Changes

- Add `#![no_std]`, `#![forbid(unsafe_code)]`, zero-allocation `pub mod ghst` in `crates/bbcrsf/src/ghst.rs` (ported clean-room from Tier-1 BSD-3-Clause `PX4/PX4-Autopilot` `src/lib/rc/ghst.{hpp,cpp}` and `src/drivers/rc/ghst_rc/ghst_telemetry.{hpp,cpp}` at commit `ba31054992b00a5e59b73d1a1ce22b5b02efe312`):
  - Single-packet (`decode_ghst_packet`) and sliding-window streaming (`GhstParser`) decoders for `0x82` (`GHST_ADDR_FC`) uplink frames (`0x10..=0x12` 12-bit Ch 1–4 `>> 1` + 8-bit Aux `<< 3`, `0x13` Ch 1–4 + `GhstLinkStatistics`, `0x14..=0x1F` Ch 1–4 primary-only) and `0x89` (`GHST_ADDR_RX`) downlink telemetry frames (`0x23` `BatteryPack`, `0x25` `GpsPrimary`, `0x26` `GpsSecondary`) using `CRC-8 DVB-S2` (`0xD5`).
  - Caller-slice telemetry encoders (`encode_ghst_battery_pack`, `encode_ghst_gps_primary`, `encode_ghst_gps_secondary`) for `0x89` single-wire half-duplex return slots.
  - Pre-arm-safe stateful `GhstLinkTracker` that assembles multiplexed Ghost frames into `172..=1811` channel snapshots and withholds `CommandMux`-ready output until both `Ch 5–8` (`0x10`) and `GhstLinkStatistics` (`0x13`) have been received (resetting across `> 150_000 us` RF gaps).
- Update `docs/{BOOTSTRAP,ARCHITECTURE,ROADMAP}.md` to document `ARK FPV` `RC` (`USART6`) 1-wire half-duplex `GHST` wiring on **Pin 3 (`PC6` `USART6_TX`, Pin 2 `PC7` empty)** alongside 2-wire `CRSF` (`PC6`/`PC7`).

## Capabilities

### New Capabilities

### Modified Capabilities
- `crsf-mux`: Adds zero-allocation 420,000-baud single-wire `GHST` streaming decode, `0x89` telemetry encode/decode, and pre-arm-safe `GhstLinkTracker` multiplexed channel assembly in `bbcrsf::ghst`.

## Impact

- `crates/bbcrsf/src/{lib,ghst}.rs` and `docs/{BOOTSTRAP,ARCHITECTURE,ROADMAP}.md`.
- Zero new Cargo dependencies, zero overlap with in-flight PR #15 (`bbcore`, `firmware/bbpilot`, `openspec/specs/firmware-bsp`), and `PROVENANCE.md` / `THIRD_PARTY_NOTICES` already authorize BSD-3 `PX4/PX4-Autopilot`.
