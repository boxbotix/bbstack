# Proposal: `bbwire-m1-2a` — `postcard` + COBS Wire Codec, CRC32 & Ping-Pong `ClockSync`

Track: `design` (new `wire-link` spec capability and shared companion/MCU contract)
Addresses: #6 (Parent epic: #3, Roadmap milestone `M1.2a`)
Author: `gemini` (`gemini-3.1-pro`, `high`)
Approved-by: Coby (2026-11-22) sha256:b06f6b4a716c

## Why

`bbwire` currently defines raw Rust enums and structs (`crates/bbwire/src/lib.rs:1-47`) with no framing, CRC32 integrity check, stream resynchronization, or companion-to-MCU clock offset estimation, blocking the 3 Mbps UART companion trunk (`M1.2b` / #7) and deterministic 200 ms failsafe enforcement (`M1.4` / #9). Implementing the complete wire codec and 4-timestamp ping-pong clock sync in `#![no_std]` Rust now provides a 100% laptop-verifiable foundation before bench hardware is connected.

## What Changes

- Define `WireEnvelope` (`version`, `seq`, `timestamp_us`, `payload: WireFrame`) and `WireFrame` variants (`CompanionCommand`, `McuTelemetry`, `Ping`, `Pong`, `LinkStatus`) in `crates/bbwire`.
- Add zero-allocation, caller-slice `encode_frame` and byte-streaming `FrameDecoder<const MAX_RAW: usize>` combining `postcard` (`use-crc` Castagnoli CRC32) with `0x00`-delimited `cobs` framing and automatic mid-stream resynchronization.
- Add deterministic `ClockSync` 4-timestamp ping-pong RTT and clock-offset estimator (`((t2 - t1) + (t3 - t4)) / 2` in integer microseconds) with high-RTT outlier rejection and bounded per-sample slew limiting.
- Enable `task fmt:check` inside `Taskfile.yml` `verify` now that formatting drift on `main` is resolved.

## Capabilities

### New Capabilities
- `wire-link`: Deterministic `#![no_std]` `postcard` + CRC32 + COBS wire framing, stream resynchronization, version gating, and 4-timestamp ping-pong microsecond clock synchronization between `bbnav` and `bbpilot`.

### Modified Capabilities

## Impact

- `crates/bbwire/Cargo.toml` and `crates/bbwire/src/lib.rs` (plus focused submodules `frame.rs` / `clock_sync.rs`); existing `CompanionCommand`, `CompanionMode`, `ControlAuthority`, and `VehicleDomain` types remain source-compatible with `crates/bbcore/src/lib.rs:6-60`.
- Adds `crc` (already transitively locked via `postcard`'s `use-crc` feature) as a direct `no_std` dependency in `crates/bbwire/Cargo.toml` to construct `crc::Crc::<u32>::new(&crc::CRC_32_ISCSI)` Digest instances for `postcard::to_slice_crc32` / `from_bytes_crc32`.
- Zero new third-party crates outside `Cargo.lock` and zero GPLv3 contamination risk.
