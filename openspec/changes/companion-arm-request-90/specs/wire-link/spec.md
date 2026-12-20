## ADDED Requirements

### Requirement: Wire v7 one-shot ArmRequest frame, MCU Pong echo check, and wrapping Hello arm-seq floor
Under Wire v7 (`WIRE_PROTOCOL_VERSION = 7`), `bbwire` SHALL add `ArmRequestFrame { seq, mcu_session_nonce, timestamp_us, sync_ping_seq, sync_t3_mcu_us }` (`<= 36 B` raw) and `HelloFrame::last_arm_seq: Option<u32>`. `McuTrunkEndpoint` SHALL drop nonce mismatches and stale `seq_is_newer` frames, advertise `last_arm_seq` in `Hello`, never refresh `latest_command`, and check sent-`Pong` echo membership and `<= 1 s` age across the `40 Hz` window (fail-closed on eviction).

#### Scenario: Wire v7 golden parity, wrapping floor, old-frame replay, and MCU sent-Pong echo membership and age
- **WHEN** `ArmRequestFrame` and `HelloFrame::last_arm_seq` are checked against a bitwise `CRC-32C` + COBS oracle, Wire v6 is decoded, and `McuTrunkEndpoint` ingests wrong-nonce, stale-sequence, wrap (`u32::MAX -> 0 -> 1`), old-frame replay (stale nonce, timestamp, or sync), and valid requests across unmatched, evicted, or expired (`1_000_001 us`) `Pong` echoes, `reset`, `reseed_session_nonce`, and changed companion `Hello`
- **THEN** frames match golden bytes (`<= 48 B` COBS), Wire v6 fails with `UnsupportedVersion(6)`, wrong-nonce and stale-sequence requests never update liveness or `latest_arm_request`, accepted requests never set `latest_command`, `last_arm_seq` uses wrapping `seq_is_newer` in `Hello`, and `matches_recent_sent_pong` checks current-session membership and `<= 1_000_000 us` age while failing closed on eviction

### Requirement: Intent-preserving companion one-shot ArmRequest encoding and restart recovery
`bbnav::trunk` SHALL provide `encode_arm_request` and `request_network_arm[_for_boot]` capturing `requested_at_companion_us` and `clock_lock_epoch` at submission. Only a matched, accepted `Pong` updates companion sync evidence; intents without fresh accepted evidence at submission or after submitting lock-epoch loss, aged `> 200 ms`, or mismatched on boot epoch SHALL be discarded. `next_arm_seq` SHALL advance from `Hello.last_arm_seq` via `seq_is_newer`.

#### Scenario: Intent timestamp preservation, Pong loss/RTT with and without valid prior Pong, and wrapping restart recovery
- **WHEN** `bbnav::trunk` receives `request_network_arm[_for_boot]` queued past `200_000 us`, on lock-epoch loss, after a dropped or excessive-RTT `Pong` both with and without a still-valid prior `Pong` A, across a mid-write MCU reboot, and after companion restart at MCU `last_arm_request_seq = 16` and `u32::MAX`
- **THEN** only matched, accepted `Pong`s refresh evidence (dropped/over-RTT `Pong`s never refresh it; valid A stays usable until `1 s` expiry or lock loss, while missing A or lock-epoch loss discards the intent) and original submission timestamps are preserved
- **AND** floor `16` rejects `1..=16` and sends `17`, while `u32::MAX` sends `0`, rejects duplicate `0` and `u32::MAX`, then accepts fresh `1` subject to all gates (old-frame replay tested via nonce, timestamp, and sync freshness)
