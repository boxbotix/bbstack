## MODIFIED Requirements

### Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
`bbcore::CommandMux` SHALL arbitrate authority at 1 kHz (`DirectCrsfOverride` > `CompanionTeleop` > `CompanionAutonomous` > `McuFailsafe`) using internal command types, enforce the domain-aware pre-arm and active-command-source gates, define single-source RC timeouts (`CRSF_TIMEOUT_US = 150_000`, `CRSF_LINK_STATS_TIMEOUT_US = 300_000`), and enforce real-timestamp channel and link-stats freshness, companion liveness/deadman timeouts, launch latch, and `#31`/`#32` failsafe actions.

#### Scenario: Hardware CRSF override preempts companion and expires after 150 ms
- **WHEN** a `CrsfInput` with `link_quality > 0` and `override_switch_active == true` ages from `150_000 us` to `150_001 us` on real `last_frame_us`
- **AND** separately its real `last_link_stats_us` ages past `RcLinkStatsTimeout::Standard150Ms` (`150_001 us`) or `RcLinkStatsTimeout::Crsf300Ms` (`300_001 us`) while `last_frame_us` stays fresh
- **THEN** `CommandMux` emits `DirectCrsfOverride` through both inclusive boundaries and drops out of `DirectCrsfOverride` at the first microsecond past either timeout without fabricating `last_frame_us`

#### Scenario: Companion producer 200 ms failsafe and 300 ms teleop zero-velocity deadman across normal and post-reset uptimes
- **WHEN** a companion teleop relay delivers advancing `CompanionCommand` frames within `<= 200_000 us` producer age whose stick sample ages from `300_000 us` to `300_001 us` (including across warm reboot)
- **AND** separately delivers a delayed `TeleopVelocity` whose producer age reaches `200_001 us` while `Ping`/`Hello` frames continue
- **THEN** `CommandMux` clamps velocity to zero with `deadman_active == true` at `300_001 us` stick age while producer age stays `<= 200_000 us`
- **AND** transitions to `McuFailsafe` with the domain failsafe action (`Disarm` before launch; domain action after launch) at `200_001 us` producer age

#### Scenario: RC loss while armed drops to domain P4 under RcPolicy::Required, preserves healthy companion under RcPolicy::Optional, and recovers P1 immediately on RC return
- **WHEN** an armed post-launch `CommandMux` experiences `link_quality == 0` or RC channel/link-stats timeout, followed by a returning fresh RC frame with `arm_switch_active == true` and `override_switch_active == true` (or `arm_switch_active == false`)
- **THEN** `CommandMux` stays armed on post-launch RC loss, routes to domain `McuFailsafe` under `RcPolicy::Required` (`FailsafeAction::Disarm` before launch), and preserves healthy companion authority under `RcPolicy::Optional`
- **AND** retakes `DirectCrsfOverride` immediately on healthy `arm && override` without a switch cycle, while any fresh `arm_switch_active == false` hard-disarms immediately

#### Scenario: Pre-arm gate rejects arming without an active command source, blocks hot-switch or non-neutral propulsion, auto-disarms after 10 s on ground, and routes airborne remote disarm to P4
- **WHEN** `CommandMux` boots, reconnects, switches domain or `RcPolicy`, sees non-neutral propulsion or no active command source at arm, receives a replayed `request_network_arm` sequence, sits unlaunched past `10_000_000 us`, or receives `AutonomousAction::Disarm` before vs after launch
- **THEN** `CommandMux` refuses to arm and clears `seen_clean_disarm` until a clean neutral-propulsion cycle with an active command source (and strictly advancing network-arm sequence)
- **AND** auto-disarms past `10_000_000 us` on ground, disarms immediately on pre-launch `McuFailsafe` or `AutonomousAction::Disarm`, and runs timed domain `McuFailsafe` on post-launch `AutonomousAction::Disarm`

### Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
`bbcrsf::ghst` SHALL decode `0x82`/`0x89` single-wire `GHST` streams via the shared sliding-window CRC-8 framing engine, encode `0x89` telemetry with zero heap allocation, and provide `GhstLinkTracker` built on the shared explicit `LinkState` enum and `bbcore::CRSF_TIMEOUT_US` (`150_000 us`), rejecting `link_quality > 100` before updating `last_uplink_us`, emitting real `last_frame_us` (`Ch 5–8`) and `last_link_stats_us` (`0x13`), and emitting one `lq == 0` disconnect on `lq == 0` or rollback.

#### Scenario: Hardware-captured GHST uplink frames decode primary 12-bit sticks, multiplexed aux banks, and link statistics
- **WHEN** captured `0x82` Ghost UART frames (`0x10`, `0x11`, `0x13` with `link_quality` in `0..=100`, including split reads and trailing extension bytes `<= 16`) are decoded
- **THEN** `Ch 1–4` (`>> 1`) and `Ch 5–16` (`<< 3`) match `172..=1811` ticks, `0x13` yields exact link statistics, and `link_quality > 100` payloads are rejected

#### Scenario: Corrupted bytes and half-duplex 0x89 telemetry echoes resynchronize without dropping following 0x82 RC frames
- **WHEN** corrupted bytes (including false `0x82`/`0x89` sync bytes) or echoed 14-byte `0x89` downlink telemetry frames (`0x23`, `0x25`, `0x26`) precede a valid `0x82` RC frame
- **THEN** `GhstParser` rejects corrupted candidates via single-byte sliding resync, consumes valid `0x89` telemetry echoes without false syncs, and emits the following `0x82` RC packet intact

#### Scenario: GhstLinkTracker prevents multiplexed boot, pre-lock failsafe, selective dropout, clock rollback, or reconnect frames from bypassing CommandMux pre-arm latch
- **WHEN** a Ghost receiver boots, reconnects after `> 150_000 us`, receives typed `link_quality > 100` across a `> 150_000 us` gap, rolls back its clock, or lets `0x10` or `0x13` independently exceed `150_000 us` with `Ch 5` held high
- **THEN** `GhstLinkTracker` rejects `link_quality > 100` before updating `last_uplink_us`, ignores pre-health `Ch 5–8`, emits `lq == 0` disconnect on `lq == 0` or rollback when the consumer held a healthy snapshot, and reports real `last_frame_us` and `last_link_stats_us`
- **AND** `CommandMux` expires at `150_001 us` past either `0x10` or `0x13` and stays disarmed until a live post-health `Ch 5` low-to-high cycle at idle throttle

### Requirement: Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
`bbcrsf::rc_link` SHALL compile `#![no_std]` / `#![forbid(unsafe_code)]` sharing `bbcore` timeouts, provide `CrsfLinkTracker` on the shared explicit `LinkState` enum emitting real `last_frame_us` and `last_link_stats_us`, replace 16-slot overflow queues with an O(1) `RcPendingBridge` (`<= 3` ordered disconnect/disarm/latest snapshots, zero overflow), size `RC_USART6_DMA_RING_BYTES` (`32` B) for `< 2_000 us` wakeup, and inhibit `Auto` bus-switching whenever `armed == true`.

#### Scenario: CrsfLinkTracker and McuRcEndpoint enforce pre-arm link readiness, ordered batching parity, link-stats expiry, immediate LQ=0 disconnect, and UART error recovery
- **WHEN** `McuRcEndpoint` and `RcPendingBridge` ingest fragmented `CRSF`/`GHST` streams with pre-health sticks, `lq > 100`, `[lq == 0, healthy]`, `[healthy, lq == 0]`, `[disarm, lq == 0]`, `[disarm_idle, arm_idle]`, `> 16`-frame stalls `< 150_000 us` while armed, expired `0x14` (`> 300_000 us`), rollbacks, `Auto` polling with `armed == true` past `1_000_000 us`, and UART errors
- **THEN** `lq > 100` never updates liveness or lock, stalls `< 150_000 us` coalesce with zero overflow and zero authority change, latched disconnect/disarm edges reach `CommandMux` in arrival order, and `poll_bus_switch(now_us, true)` returns `None` without unlocking
- **AND** real `last_frame_us` and `last_link_stats_us` expire `0x14` at `300_001 us`, UART errors reset partial parser bytes and increment `rx_error_count`, and modeled wire-plus-DMA wakeup stays `< 2 ms`
