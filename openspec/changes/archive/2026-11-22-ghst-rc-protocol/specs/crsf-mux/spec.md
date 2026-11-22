## ADDED Requirements

### Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
The `bbcrsf::ghst` module SHALL parse arbitrary 420,000-baud single-wire `GHST` byte streams addressed to `0x82` (`GHST_ADDR_FC`) or `0x89` (`GHST_ADDR_RX`) with declared `frame_length` in `2..=16` (`total_len` `4..=18`) using DVB-S2 CRC-8 (`0xD5`) over `[type, payload..]`, decode the known payload prefix when extension bytes follow inside a CRC-valid frame while rejecting truncated payloads, recover via single-byte sliding resynchronization on framing or checksum errors, unpack `0x82` uplink RC frames (`0x10` Ch 5–8, `0x11` Ch 9–12, `0x12` Ch 13–16, `0x13` `GhstLinkStatistics`, and `0x14..=0x1F` primary-only) by scaling 12-bit primary sticks (`>> 1`) and 8-bit auxiliary channels (`<< 3`) into the `172..=1811` (center `992`) tick domain, encode and decode `0x89` little-endian 14-byte return telemetry frames (`0x23` `BatteryPack`, `0x25` `GpsPrimary`, `0x26` `GpsSecondary`) with zero heap allocation, and provide a stateful `GhstLinkTracker` that withholds `CommandMux`-ready snapshots until both `Ch 5–8` (`0x10`) and `GhstLinkStatistics` (`0x13`) have been observed and invalidates cached aux/link readiness across inter-frame gaps exceeding `150_000 us`.

#### Scenario: Hardware-captured GHST uplink frames decode primary 12-bit sticks, multiplexed aux banks, and link statistics
- **WHEN** captured `0x82` Ghost UART frames (`0x11` Ch 9–12, `0x13` RSSI/LQ, `0x10` Ch 5–8, including split multi-chunk UART reads and frames carrying trailing extension bytes inside a CRC-valid length `<= 16`) are fed into `decode_ghst_packet` or byte-by-byte into `GhstParser`
- **THEN** `Ch 1–4` (`>> 1`) and `Ch 5–16` (`<< 3`) match the expected `172..=1811` (center `992`) ticks and `0x13` yields exact `link_quality`, `rssi_neg_dbm`, `rf_mode`, and `tx_power_dbm`

#### Scenario: Corrupted bytes and half-duplex 0x89 telemetry echoes resynchronize without dropping following 0x82 RC frames
- **WHEN** corrupted bytes (including false `0x82`/`0x89` sync bytes) or echoed 14-byte `0x89` downlink telemetry frames (`0x23`, `0x25`, `0x26`) precede a valid `0x82` RC frame on the single-wire half-duplex bus
- **THEN** `GhstParser` rejects corrupted candidates via single-byte sliding resync, decodes valid `0x89` telemetry echoes without interior false syncs, and emits the immediately following `0x82` RC packet intact

#### Scenario: GhstLinkTracker prevents multiplexed boot or reconnect frames from bypassing CommandMux pre-arm latch
- **WHEN** a Ghost receiver boots or reconnects after a `> 150_000 us` RF gap with the physical arm switch on `Ch 5` held high (`>= 1500` ticks) at idle throttle and emits `0x11` (`Ch 9–12`) + `0x13` (`lq > 0`) before `0x10` (`Ch 5–8`) arrives
- **THEN** `GhstLinkTracker` returns `None` until both `0x10` and `0x13` have arrived in the current connection window, and feeding emitted snapshots into `bbcore::CommandMux` keeps `armed == false` until `Ch 5` is cycled low (`< 1500`) at idle throttle and back high
