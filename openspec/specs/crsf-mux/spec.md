# crsf-mux Specification

## Purpose
Defines the deterministic, zero-allocation 420,000-baud CRSF streaming packet parser, 16-channel 11-bit RC unpacking, return telemetry packing (`bbcrsf`), and stateful 1 kHz 4-state `CommandMux` safety arbitration (`bbcore`).
## Requirements
### Requirement: Zero-allocation CRSF streaming decode, channel unpacking, and telemetry encoding
The `bbcrsf` crate SHALL parse arbitrary byte streams addressed to standard CRSF destinations (`0x00` broadcast, `0xC8`, `0xEA`, `0xEC`, `0xEE`) into validated CRSF packets (`RC_CHANNELS_PACKED` `0x16` and `LINK_STATISTICS` `0x14`) using DVB-S2 CRC-8 (`0xD5`) over the full declared frame length, decode the known payload prefix when future extension bytes follow inside a CRC-valid frame while rejecting truncated payloads, recover via single-byte sliding resynchronization on framing or checksum errors, unpack 16x 11-bit channel ticks (`172..=1811`, center `992`) with clamped normalized `f32` helpers, and encode return telemetry frames (`BATTERY_SENSOR` `0x08`, `GPS` `0x02`, `FLIGHT_MODE` `0x21`) into caller-owned buffers with zero heap allocation.

#### Scenario: Golden-vector 11-bit RC channel decode and normalization
- **WHEN** a valid `RC_CHANNELS_PACKED` (`0x16`) packet addressed to `0xC8` or broadcast `0x00` (with or without trailing extension bytes inside its declared CRC-valid length) carrying boundary ticks `172`, `992`, and `1811` is decoded via `decode_packet` or fed byte-by-byte into `CrsfParser`
- **THEN** the parser emits all 16 channel ticks intact and maps `172 -> -1.0` (`0.0` unipolar), `992 -> 0.0` (`0.5` unipolar), and `1811 -> +1.0` (`1.0` unipolar) within `1e-5`

#### Scenario: Corrupted CRC-8 rejection and sliding mid-stream resynchronization
- **WHEN** corrupted bytes (including a false `0xC8` sync byte) immediately precede a valid CRSF packet in the byte stream
- **THEN** the parser rejects the corrupted candidate via DVB-S2 CRC-8 (`0xD5`) and recovers the immediately following valid packet without dropping it

#### Scenario: Return telemetry frame encoding matches wire layout and CRC-8
- **WHEN** `BATTERY_SENSOR` (`0x08`), `GPS` (`0x02`), or `FLIGHT_MODE` (`0x21`) telemetry structs are encoded into caller-supplied slices
- **THEN** each encoded packet carries the exact big-endian / NUL-terminated CRSF payload layout and valid trailing DVB-S2 CRC-8 checksum

### Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
The `bbcore` `CommandMux` SHALL arbitrate control authority deterministically at 1 kHz in strict priority order (`DirectCrsfOverride` > `CompanionTeleop` > `CompanionAutonomous` > `McuFailsafe`), enforce a pre-arm disarmed + idle-throttle (`<= 0.05`) safety latch before arming, clear both the arm and pre-arm latches whenever an effective `CompanionMode::Disarmed` takes effect, enforce a `150_000 us` CRSF freshness timeout, enforce a `200_000 us` companion heartbeat failsafe timeout, and clamp `TeleopVelocity` commands older than `300_000 us` to zero velocity while the companion heartbeat remains fresh.

#### Scenario: Hardware CRSF override preempts companion and expires after 150 ms
- **WHEN** a CRSF frame with `link_quality > 0` and `override_switch_active == true` is `<= 150_000 us` old alongside a fresh companion command, and subsequently ages to `150_001 us`
- **THEN** `CommandMux` selects `DirectCrsfOverride` at `150_000 us` and drops out of `DirectCrsfOverride` at `150_001 us`

#### Scenario: Companion heartbeat 200 ms failsafe and 300 ms teleop zero-velocity deadman
- **WHEN** companion heartbeat age is `<= 200_000 us` while a `TeleopVelocity` command ages from `300_000 us` to `300_001 us`, and subsequently the companion heartbeat ages to `200_001 us`
- **THEN** `CommandMux` passes the commanded velocity at `300_000 us`, clamps `TeleopVelocity` to zero velocity under `CompanionTeleop` at `300_001 us`, and transitions to `McuFailsafe` (`HoldPosition`) once companion heartbeat age reaches `200_001 us`

#### Scenario: Pre-arm latch blocks hot-switch, raised-throttle, or post-companion-disarm re-arming
- **WHEN** `CommandMux` boots, reconnects, or exits an effective `CompanionMode::Disarmed` (including via companion heartbeat expiry) with `arm_switch_active == true` or `throttle_norm > 0.05`
- **THEN** `armed` remains `false` until at least one fresh CRSF update is observed with `arm_switch_active == false` and `throttle_norm <= 0.05` followed by `arm_switch_active == true` at idle throttle

### Requirement: Non-finite setpoint rejection and disarmed zero-output safety invariant
`CommandMux` and `arbitrate_authority` SHALL reject any `CrsfInput` or `CompanionCommand` carrying non-finite (`NaN` or `±Inf`) floating-point setpoints, treating non-finite `CrsfInput` axes as an invalid RC frame (disarming and clearing the pre-arm latch) and routing non-finite `CompanionMode` velocity/yaw-rate commands to `ControlAuthority::McuFailsafe` (`CompanionMode::HoldPosition`), and `MuxOutput` SHALL expose a sanitized actuator/velocity envelope whose outputs are strictly finite and identically `0.0` whenever `armed == false` or `mode == CompanionMode::Disarmed`.

#### Scenario: Non-finite companion velocity command trips immediate McuFailsafe
- **WHEN** `CommandMux` receives a fresh `CompanionCommand` whose `TeleopVelocity` or `AutonomousVelocity` carries `NaN`, `+Inf`, or `-Inf` on any axis while no CRSF override is active
- **THEN** `CommandMux::step` rejects the command into `ControlAuthority::McuFailsafe` (`CompanionMode::HoldPosition`), increments `to_mcu_failsafe`, and emits zero non-finite values in its safe output envelope

#### Scenario: Disarmed state and authority transitions emit strictly finite zeroed outputs
- **WHEN** `CommandMux` steps across any authority transition (`DirectCrsfOverride`, `CompanionTeleop`, `CompanionAutonomous`, `McuFailsafe`) while `armed == false` or `mode == CompanionMode::Disarmed`
- **THEN** every axis of the sanitized output envelope is finite and equal to `0.0` with no uncommanded stick or velocity pulse

### Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
The `bbcrsf::ghst` module SHALL parse arbitrary 420,000-baud single-wire `GHST` byte streams addressed to `0x82` (`GHST_ADDR_FC`) or `0x89` (`GHST_ADDR_RX`) with declared `frame_length` in `2..=16` (`total_len` `4..=18`) using DVB-S2 CRC-8 (`0xD5`) over `[type, payload..]`, decode the known payload prefix when extension bytes follow inside a CRC-valid frame while rejecting truncated or out-of-range payloads (including `0x13` `link_quality > 100`), recover via single-byte sliding resynchronization on framing or checksum errors, unpack `0x82` uplink RC frames (`0x10` Ch 5–8, `0x11` Ch 9–12, `0x12` Ch 13–16, `0x13` `GhstLinkStatistics` with `link_quality` in `0..=100`, and `0x14..=0x1F` primary-only) by scaling 12-bit primary sticks (`>> 1`) and 8-bit auxiliary channels (`<< 3`) into the `172..=1811` (center `992`) tick domain, encode and decode `0x89` little-endian 14-byte return telemetry frames (`0x23` `BatteryPack`, `0x25` `GpsPrimary`, `0x26` `GpsSecondary`) with zero heap allocation, and provide a stateful `GhstLinkTracker` that requires `Ch 5–8` (`0x10`) to be sampled after healthy `GhstLinkStatistics` (`0x13` with `link_quality` in `1..=100`) is established on each connection window, rejects `link_quality > 100` on typed inputs, stamps emitted snapshots with `min(last_ch5_to_8_us, last_link_stats_us)`, tracks `Ch 5–8` and `GhstLinkStatistics` ages independently so readiness invalidates whenever either exceeds `150_000 us` even if other uplink frames continue, and emits a one-shot `link_quality == 0` disconnect snapshot on `lq == 0` or backward-clock rollback so `CommandMux` disarms immediately.

#### Scenario: Hardware-captured GHST uplink frames decode primary 12-bit sticks, multiplexed aux banks, and link statistics
- **WHEN** captured `0x82` Ghost UART frames (`0x11` Ch 9–12, `0x13` RSSI/LQ with `link_quality` in `0..=100`, `0x10` Ch 5–8, including split multi-chunk UART reads and frames carrying trailing extension bytes inside a CRC-valid length `<= 16`) are fed into `decode_ghst_packet` or byte-by-byte into `GhstParser`
- **THEN** `Ch 1–4` (`>> 1`) and `Ch 5–16` (`<< 3`) match the expected `172..=1811` (center `992`) ticks, valid `0x13` frames yield exact `link_quality`, `rssi_neg_dbm`, `rf_mode`, and `tx_power_dbm`, and `0x13` payloads with `link_quality > 100` are rejected

#### Scenario: Corrupted bytes and half-duplex 0x89 telemetry echoes resynchronize without dropping following 0x82 RC frames
- **WHEN** corrupted bytes (including false `0x82`/`0x89` sync bytes) or echoed 14-byte `0x89` downlink telemetry frames (`0x23`, `0x25`, `0x26`) precede a valid `0x82` RC frame on the single-wire half-duplex bus
- **THEN** `GhstParser` rejects corrupted candidates via single-byte sliding resync, decodes valid `0x89` telemetry echoes without interior false syncs, and emits the immediately following `0x82` RC packet intact

#### Scenario: GhstLinkTracker prevents multiplexed boot, pre-lock failsafe, selective dropout, clock rollback, or reconnect frames from bypassing CommandMux pre-arm latch
- **WHEN** a Ghost receiver boots, reconnects after a `> 150_000 us` RF gap, experiences a backward-clock timestamp discontinuity, or recovers after either `0x10` (`Ch 5–8`) or `0x13` (`GhstLinkStatistics`) independently exceeds `150_000 us` while other uplinks continue, with the physical arm switch on `Ch 5` held high (`>= 1500` ticks) at idle throttle (including when receiver-failsafe `Ch 5 < 1500` frames arrive before `0x13` establishes `1..=100` link quality)
- **THEN** `GhstLinkTracker` ignores pre-health `Ch 5–8` samples and out-of-range `link_quality > 100` inputs, emits a `link_quality == 0` disconnect snapshot if an active connection experiences `lq == 0` or backward-clock rollback, withholds healthy snapshots until healthy `0x13` (`1..=100`) followed by a post-health `0x10` (`Ch 5–8`) arrive within `150_000 us`, expires `CommandMux` input at `150_001 us` when either `0x10` or `0x13` stops arriving, and keeps `bbcore::CommandMux` `armed == false` until a live post-health `Ch 5` low (`< 1500`) to high (`>= 1500`) cycle at idle throttle

### Requirement: Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
The `bbcrsf::rc_link` module SHALL compile under `#![no_std]`, `#![forbid(unsafe_code)]`, and zero heap allocation without adding a `bbcore` dependency to `bbcrsf`, providing a stateful `CrsfLinkTracker` that rejects out-of-range `LINK_STATISTICS` (`0x14`) `uplink_link_quality > 100` before updating uplink liveness or protocol lock, withholds healthy `CommandMux`-ready snapshots until a healthy `0x14` (`uplink_link_quality` in `1..=100`) and post-health `0x16` (`RC_CHANNELS_PACKED`) arrive within their freshness windows (`300_000 us` for `10 Hz` `0x14` link statistics and `150_000 us` for `0x16` RC channels), emits an immediate `link_quality == 0` disconnect snapshot upon `uplink_link_quality == 0` or backward-clock rollback, and resets readiness across `> 150_000 us` overall uplink gaps, alongside a unified `McuRcEndpoint` + `RcPendingBridge` ingesting arbitrary `420_000`-baud `GHST` or `CRSF` byte chunks stamped with `rx_mcu_us`, preserving intermediate `link_quality == 0` disconnects ahead of recovered channels across both single DMA reads and multiple inter-tick publications, tracking protocol lock / auto-scan window timeouts, and resetting parser buffers while counting cumulative errors upon hardware UART RX transport errors (`Overrun`, `Framing`, `Noise`).

#### Scenario: CrsfLinkTracker and McuRcEndpoint enforce pre-arm link readiness, link-stats expiry, immediate LQ=0 disconnect, and UART error recovery
- **WHEN** `McuRcEndpoint` and `RcPendingBridge` ingest fragmented or multi-frame `CRSF` (`0x14`/`0x16`) or `GHST` (`0x82` `0x10..=0x13` + `0x89` telemetry echoes) byte streams interleaved with pre-health arm-high sticks, `uplink_link_quality > 100`, rapid `[lq == 0, healthy lq, arm_high]` bursts, expired `0x14` link statistics (`> 300_000 us`), backward timestamps, and simulated hardware UART RX overrun errors
- **THEN** pre-health `Ch 5` samples and `uplink_link_quality > 100` frames never establish link readiness, protocol lock, or uplink liveness, intermediate `lq == 0` or backward-timestamp disconnects disarm `CommandMux` even when followed by recovered `arm_high` frames in the same read or before the next mux drain, expired `0x14` statistics invalidate readiness even if `0x16` continues, hardware UART RX errors reset partial parser bytes and increment the error counter without dropping the next complete frame, and valid post-health frames surface normalized AETR + arm/override snapshots within `< 2 ms`

