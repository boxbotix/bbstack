## ADDED Requirements

### Requirement: Wire v7 one-shot ArmRequest frame, Pong-delivery proof, and Hello arm-sequence floor
Under Wire v7 (`WIRE_PROTOCOL_VERSION = 7`), `bbwire` SHALL add `ArmRequestFrame { seq, mcu_session_nonce, timestamp_us, sync_ping_seq, sync_t3_mcu_us }` (`<= 36 B` raw) and `HelloFrame::last_arm_seq: Option<u32>`. `McuTrunkEndpoint` SHALL drop nonce mismatches and replays silently, advertise boot-monotonic `last_arm_seq` in `Hello`, never refresh `latest_command`, and verify `(sync_ping_seq, sync_t3_mcu_us)` in a 48-slot current-session sent-`Pong` ring (`<= 1 s`).

#### Scenario: Wire v7 golden parity, nonce and replay rejection, Pong-delivery proof, and Hello arm-seq floor
- **WHEN** `ArmRequestFrame` and `HelloFrame::last_arm_seq` are checked against a bitwise `CRC-32C` + COBS oracle, Wire v6 is decoded, and `McuTrunkEndpoint` ingests wrong-nonce, replayed, and valid requests across dropped `Pong`s, unmatched or expired (`1_000_001 us`) `Pong` proofs, `reset`, `reseed_session_nonce`, and changed companion `Hello`
- **THEN** frames match golden bytes (`<= 48 B` COBS), Wire v6 fails with `UnsupportedVersion(6)`, wrong-nonce and replayed requests never update liveness or `latest_arm_request`, accepted requests never set `latest_command`, `last_arm_seq` stays boot-monotonic in `McuFrame::Hello`, and `is_arm_clock_sync_confirmed` passes only for a current-session sent `Pong` within `<= 1_000_000 us`

### Requirement: Intent-preserving companion one-shot ArmRequest encoding and restart recovery
`bbnav::trunk` SHALL provide `encode_arm_request` and `request_network_arm[_for_boot]` capturing `requested_at_companion_us` at submission, stamping `timestamp_us` from that original intent time (`<= 200 ms` age) and `(sync_ping_seq, sync_t3_mcu_us)` from the latest `ClockSync`-accepted `Pong`, advancing `next_arm_seq` from `Hello.last_arm_seq` without rolling backward, and discarding unlocked, stale, aged, or wrong-epoch requests without deferred retry.

#### Scenario: Intent timestamp preservation, dropped or over-RTT Pong rejection, and companion restart recovery
- **WHEN** `bbnav::trunk` receives `request_network_arm[_for_boot]` while unlocked, stale, queued past `200_000 us`, after dropped or over-RTT `Pong`s, across a mid-write MCU reboot, and after a companion restart when the MCU has `last_arm_request_seq = 16` or `u32::MAX`
- **THEN** unlocked, stale, aged, dropped/over-RTT-`Pong`, and wrong-epoch requests emit zero frames without firing later, a queued fresh intent preserves its original submission timestamp rather than encode time, and the restarted companion reads `Hello.last_arm_seq` to send `17` (or `0` after `u32::MAX`) on its first try while replays `1..=16` remain rejected
