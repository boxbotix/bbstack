## ADDED Requirements

### Requirement: Configurable board-neutral RC channel mapping and wiring topology API
`bbcrsf` SHALL provide a `#![no_std]` validated `RcChannelMap` (`AETR_DEFAULT`), project once via `RcMuxSnapshot::to_crsf_input(&RcChannelMap)` (`RcMuxSnapshot::from_ghst` for GHST; no fixed `GhstMuxSnapshot` accessors) failing closed on missing/expired mapped GHST `Ch 9–16` banks, name `RcPhysicalBus` strictly by wiring (`GhstHalfDuplex`, `CrsfFullDuplex`, `GhstHalfDuplexSwapped`), and export zero pin, peripheral, or DMA ring names.

#### Scenario: Non-AETR channel map, custom thresholds, and GHST upper-bank safety work without modifying `bbcrsf`
- **WHEN** a caller constructs a non-AETR `RcChannelMap` (e.g. TAER with moved arm/override channels and thresholds in `993..=1811`) and projects CRSF and GHST (`RcMuxSnapshot::from_ghst`) snapshots through `RcMuxSnapshot::to_crsf_input(&map)`
- **AND** tests GHST auxiliary highs of `1808` against `1808` and `1811`, CRSF `1811` against `1811`, and invalid maps (index `>= 16`, duplicate channel, or threshold `<= 992` or `> 1811`)
- **THEN** valid custom maps decode sticks and switches inclusively without changing `bbcrsf` (`1808 >= 1808` active, `1808 < 1811` inactive, `1811 >= 1811` active), while invalid maps fail construction
- **AND** on GHST when a mapped role uses `Ch 9–12` or `Ch 13–16`, snapshots emitted before that bank arrives or after it expires (`> 150_000 us`) fail closed to `link_quality == 0` with inactive switches (preventing boot hot-arming and mid-air hard-disarm) and healthy snapshots carry the oldest required bank timestamp in `last_frame_us`

## MODIFIED Requirements

### Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
`bbcrsf::ghst` SHALL decode `0x82`/`0x89` single-wire `GHST` streams via the shared sliding-window CRC-8 engine, encode `0x89` telemetry with zero heap allocation, and provide `GhstLinkTracker` on `LinkState` and `bbcore::CRSF_TIMEOUT_US` (`150_000 us`), rejecting `link_quality > 100` before `last_uplink_us`, exposing real channel, link-stats, and aux-bank timestamps on raw `GhstMuxSnapshot`, and emitting one rollback disconnect when owed.

#### Scenario: Hardware-captured GHST uplink frames decode primary 12-bit sticks, multiplexed aux banks, and link statistics
- **WHEN** captured `0x82` Ghost UART frames (`0x10`, `0x11`, `0x13` with `link_quality` in `0..=100`, including split reads and trailing extension bytes `<= 16`) are decoded
- **THEN** `Ch 1–4` (`>> 1`) and `Ch 5–16` (`<< 3`) match `172..=1811` ticks, `0x13` yields exact link statistics, and `link_quality > 100` payloads are rejected

#### Scenario: Corrupted bytes and half-duplex 0x89 telemetry echoes resynchronize without dropping following 0x82 RC frames
- **WHEN** corrupted bytes (including false `0x82`/`0x89` sync bytes) or echoed 14-byte `0x89` downlink telemetry frames (`0x23`, `0x25`, `0x26`) precede a valid `0x82` RC frame
- **THEN** `GhstParser` rejects corrupted candidates via single-byte sliding resync, consumes valid `0x89` telemetry echoes without false syncs, and emits the following `0x82` RC packet intact

#### Scenario: GhstLinkTracker prevents multiplexed boot, pre-lock failsafe, selective dropout, clock rollback, or reconnect frames from bypassing CommandMux pre-arm latch
- **WHEN** a Ghost receiver boots, reconnects after `> 150_000 us`, receives typed `link_quality > 100` across a `> 150_000 us` gap, rolls back its clock, or lets `0x10` or `0x13` independently exceed `150_000 us` with `Ch 5` held high
- **THEN** `GhstLinkTracker` rejects `link_quality > 100` before updating `last_uplink_us`, ignores pre-health `Ch 5–8`, emits one neutral disconnect on rollback when owed (and disconnect on `lq == 0`), and reports real `last_frame_us`, `last_link_stats_us`, `last_ch9_to_12_us`, and `last_ch13_to_16_us`
- **AND** `CommandMux` expires at `150_001 us` past either `0x10` or `0x13` and stays disarmed until a live post-health `Ch 5` low-to-high cycle at idle throttle

### Requirement: Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
`bbcrsf::rc_link` SHALL compile `#![no_std]` / `#![forbid(unsafe_code)]` with wiring-only `RcPhysicalBus` variants (`GhstHalfDuplex`, `CrsfFullDuplex`, `GhstHalfDuplexSwapped`) and aliased `bbcore` timeouts, emit raw `RcMuxSnapshot` values with real timestamps projected via `to_crsf_input(&RcChannelMap)`, deliver snapshots in arrival order to `ingest_rx_bytes`'s sink with no overflow queue, and inhibit `Auto` switching while `inhibited`.

#### Scenario: CrsfLinkTracker and McuRcEndpoint enforce pre-arm link readiness, ordered batching parity, link-stats expiry, immediate LQ=0 disconnect, and UART error recovery
- **WHEN** `McuRcEndpoint` ingests `CRSF`/`GHST` streams into a `CommandMux::update_crsf` sink across pre-health sticks, `lq > 100`, gapless `>= 17`-frame bursts, `[clean_low, arm_raised, arm_idle]`, reverse `[clean_low, arm_idle, arm_raised]`, 13 alternating Ch 6 overrides, and `Required` pre-launch `idle arm -> disconnect -> fresh low`
- **AND** ingests launch interruptions, `< 150 ms` stalls vs `> 150 ms` gaps, expired `0x14`, rollbacks, inhibited `Auto` polling past `1 s`, UART errors, and `16`-byte half-ring chunk-split or idle-delimited override frames (`26..=64`-byte `CRSF` and `14..=18`-byte `GHST`)
- **THEN** every decoded snapshot reaches `CommandMux::update_crsf` in arrival order with zero overflow disconnect, `< 150 ms` continuous stalls never change authority, and `poll_bus_switch(now_us, true)` stays pinned and restarts scan timing on disarm without inventing an uplink
- **AND** `lq > 100` never updates liveness or lock, real `last_frame_us`/`last_link_stats_us` expire `0x14` at `300_001 us`, UART errors reset partial parser bytes and count `rx_error_count`, and override engages on the chunk delivering the override frame's final byte across `32`-byte ring phases

### Requirement: Shared MCU per-tick input ordering for firmware and SITL
`firmware/bbpilot` and `bbsim::VirtualReflexNode` SHALL convert every decoded RC snapshot through `RcMuxSnapshot::to_crsf_input(&RcChannelMap)` and apply it directly to `CommandMux::update_crsf` in wire arrival order via `McuRcEndpoint::ingest_rx_bytes`'s sink, and SHALL step `CommandMux` at every tick through `bbcore::reflex::step_inputs` applying any caller-supplied RC inputs, then at most one newest companion command, then `CommandMux::step(now_us)` once.

#### Scenario: RC applies in arrival order before the command, and only the newer of two commands applies
- **WHEN** an airborne RC-required quadcopter receives, in one tick, an RC disconnect then a recovered override-on frame (and, separately, the same two in reverse order); and an RC-optional rover receives `Disarmed` then `HoldPosition` before one tick
- **THEN** the in-order pair returns `DirectCrsfOverride` and the reversed pair runs `McuFailsafe(LevelDescent)`; a fresh teleop command gives companion authority on the tick it arrives; and the rover's network arm is refused for a missing prior `Disarmed` until the two commands arrive on separate ticks
