## MODIFIED Requirements

### Requirement: Zero-allocation CRSF streaming decode, channel unpacking, and telemetry encoding
`bbcrsf` SHALL decode standard CRSF frames (`0x00`, `0xC8`, `0xEA`, `0xEC`, `0xEE`) for `RC_CHANNELS_PACKED` (`0x16`) and `LINK_STATISTICS` (`0x14`) with DVB-S2 CRC-8 (`0xD5`), accept in-frame extension bytes while rejecting truncated payloads, resynchronize by sliding one byte on error, unpack 16x 11-bit channels (`172..=1811`, center `992`) with clamped `f32` helpers, and encode `BATTERY_SENSOR` (`0x08`), `GPS` (`0x02`), and `FLIGHT_MODE` (`0x21`) with zero heap allocation.

#### Scenario: Golden-vector 11-bit RC channel decode and normalization
- **WHEN** captured hardware `RC_CHANNELS_PACKED` (`0x16`) UART frames from Tier-1 `PX4/PX4-Autopilot` `test_data/crsf_rc_channels.txt` (single-read and split-read) and boundary packets addressed to `0xC8` or broadcast `0x00` (with or without extension bytes inside declared CRC-valid length) carrying `172`, `992`, and `1811` are decoded via `decode_packet` or `CrsfParser`
- **THEN** exact 11-bit raw channel ticks match the independent captures and boundary literals, linear PWM scaling matches PX4 `DECODED` µs values within `10 us`, and clamped normalization maps `172 -> -1.0` (`0.0` unipolar), `992 -> 0.0` (`0.5` unipolar), and `1811 -> +1.0` (`1.0` unipolar) within `1e-5`

#### Scenario: Corrupted CRC-8 rejection and sliding mid-stream resynchronization
- **WHEN** corrupted bytes (including a false `0xC8` sync byte) immediately precede a valid CRSF packet in the byte stream
- **THEN** the parser rejects the corrupted candidate via DVB-S2 CRC-8 (`0xD5`) and recovers the immediately following valid packet without dropping it

#### Scenario: Return telemetry frame encoding matches wire layout and CRC-8
- **WHEN** `BATTERY_SENSOR` (`0x08`), `GPS` (`0x02`), or `FLIGHT_MODE` (`0x21`) telemetry structs are encoded into caller-supplied slices
- **THEN** each encoded packet carries the exact big-endian / NUL-terminated CRSF payload layout and valid trailing DVB-S2 CRC-8 checksum

### Requirement: Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
`bbcrsf::rc_link` SHALL compile `#![no_std]` / `#![forbid(unsafe_code)]` aliasing `bbcore` timeouts, provide `CrsfLinkTracker` on the 3-state `LinkState` enum emitting real `last_frame_us`/`last_link_stats_us` (deriving `RcLinkStatsTimeout` from `protocol` in `to_crsf_input`), deliver every decoded snapshot in arrival order via `McuRcEndpoint::ingest_rx_bytes`'s caller-supplied sink with no pending queue or overflow disconnect, and inhibit `Auto` unlock/switching while `inhibited`.

#### Scenario: CrsfLinkTracker and McuRcEndpoint enforce pre-arm link readiness, ordered batching parity, link-stats expiry, immediate LQ=0 disconnect, and UART error recovery
- **WHEN** `McuRcEndpoint` ingests `CRSF`/`GHST` streams into a `CommandMux::update_crsf` sink across pre-health sticks, `lq > 100`, gapless `>= 17`-frame bursts, `[clean_low, arm_raised, arm_idle]`, reverse `[clean_low, arm_idle, arm_raised]`, 13 alternating Ch 6 overrides, and `Required` pre-launch `idle arm -> disconnect -> fresh low`
- **AND** ingests launch interruptions, `< 150 ms` stalls vs `> 150 ms` gaps, expired `0x14`, rollbacks, inhibited `Auto` polling past `1 s`, UART errors, and `16`-byte half-ring chunk-split or idle-delimited override frames (`26..=64`-byte `CRSF` and `14..=18`-byte `GHST`)
- **THEN** every decoded snapshot reaches `CommandMux::update_crsf` in arrival order with zero overflow disconnect, `< 150 ms` continuous stalls never change authority, and `poll_bus_switch(now_us, true)` stays pinned and restarts scan timing on disarm without inventing an uplink
- **AND** `lq > 100` never updates liveness or lock, real `last_frame_us`/`last_link_stats_us` expire `0x14` at `300_001 us`, UART errors reset partial parser bytes and count `rx_error_count`, and override engages on the chunk delivering the override frame's final byte across `32`-byte ring phases
