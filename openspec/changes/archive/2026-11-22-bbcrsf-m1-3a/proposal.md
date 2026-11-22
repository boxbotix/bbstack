# Proposal: `bbcrsf-m1-3a` — Zero-Alloc 420k CRSF Codec & Stateful 4-State `CommandMux`

Track: `design` (new `crsf-mux` spec capability and exported `#![no_std]` surface in `bbcrsf` + `bbcore`)
Addresses: #8 (Parent epic: #3, Roadmap milestone `M1.3` — laptop-verifiable codec & mux slice)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: Coby (2026-11-22) sha256:cf6dca8396bd

## Why

`crates/bbcrsf/src/lib.rs:1-5` is currently a two-constant stub (`CRSF_BAUDRATE`, `CRSF_MAX_PACKET_LEN`), while `crates/bbcore/src/lib.rs:23-60` exposes only a stateless `arbitrate_authority` helper with no pre-arm switch/throttle latch, no transition counters, and an unreachable `TELEOP_DEADMAN_US` (`300 ms`) branch masked behind `COMPANION_TIMEOUT_US` (`200 ms`). Implementing the complete `#![no_std]` CRSF parser/telemetry packer and stateful 1 kHz `CommandMux` now delivers 100% laptop-verifiable safety arbitration before wiring Pixracer `UART4` (`PA0`/`PA1`) on physical bench hardware.

## What Changes

- Implement zero-allocation `#![no_std]` CRSF framing in `crates/bbcrsf` using `crc::CRC_8_DVB_S2` (`0xD5`):
  - Sliding-window streaming byte parser (`CrsfParser`) with single-byte resynchronization on bad length or CRC-8 mismatch.
  - Decoders for `RC_CHANNELS_PACKED` (`0x16`, 16x 11-bit ticks `172..=1811` + bipolar `[-1.0, 1.0]` / unipolar `[0.0, 1.0]` helpers) and `LINK_STATISTICS` (`0x14`).
  - Caller-slice return telemetry encoders for `BATTERY_SENSOR` (`0x08`), `GPS` (`0x02`), and `FLIGHT_MODE` (`0x21`).
- Implement stateful 1 kHz `CommandMux` in `crates/bbcore/src/mux.rs` (keeping `arbitrate_authority` compatible) enforcing pre-arm disarmed+idle-throttle safety latch, `150_000 us` CRSF override freshness, decoupled `200_000 us` companion link heartbeat vs `300_000 us` `TeleopVelocity` zero-velocity deadman, and authority transition counters.

## Capabilities

### New Capabilities
- `crsf-mux`: Deterministic `#![no_std]` 420k CRSF streaming parser, telemetry frame encoders, and 4-state `CommandMux` safety arbitration (`DirectCrsfOverride`, `CompanionTeleop`, `CompanionAutonomous`, `McuFailsafe`).

### Modified Capabilities

## Impact

- `crates/bbcrsf/Cargo.toml` (adds `crc.workspace = true`, already locked in `Cargo.toml:28`) and `crates/bbcrsf/src/{lib,parser,telemetry}.rs`.
- `crates/bbcore/src/{lib,mux}.rs` (promotes 4-state mux to stateful `CommandMux` while preserving root `CrsfInput` and `arbitrate_authority` exports).
- Zero new third-party dependencies, zero lookup tables ported from Tier-2/Tier-3 repos, and `#8` remains open for the physical `bbpilot` `UART4` (`PA0`/`PA1`) bench-hardware slice.
