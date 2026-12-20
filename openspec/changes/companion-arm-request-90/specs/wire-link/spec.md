## ADDED Requirements

### Requirement: Wire v7 one-shot ArmRequest frame and MCU clock-sync recency
Under Wire v7 (`WIRE_PROTOCOL_VERSION = 7`), `bbwire` SHALL add `ArmRequestFrame { seq: u32, mcu_session_nonce: u32, timestamp_us: u64 }` as `CompanionFrame::ArmRequest` (`<= 21 B` raw, no wire booleans). `McuTrunkEndpoint` SHALL drop nonce mismatches silently, surface `latest_arm_request` without refreshing `latest_command`, and expose `is_clock_sync_recent(now_mcu_us)` (`<= 1_000_000 us` since `encode_next_pong`).

#### Scenario: Wire v7 ArmRequestFrame golden parity, nonce binding, and MCU Pong recency
- **WHEN** `CompanionFrame::ArmRequest` is encoded against a bitwise `CRC-32C` + COBS oracle, a Wire v6 frame is decoded, and `McuTrunkEndpoint` ingests wrong-nonce, out-of-order, and valid requests across pre-`Pong`, `<= 1_000_000` vs `1_000_001 us` post-`Pong`, `reset`, `reseed_session_nonce`, and changed companion `Hello`
- **THEN** `ArmRequestFrame` matches golden wire bytes (`<= 33 B` COBS), Wire v6 fails with `UnsupportedVersion(6)`, wrong-nonce frames never update liveness or `latest_arm_request`, accepted requests never set `latest_command`, and `is_clock_sync_recent` holds only within `<= 1_000_000 us` of a current-session `Pong`

### Requirement: Companion one-shot ArmRequest trunk encoding without deferred arming
`bbnav::trunk` SHALL expose one-shot `CompanionTrunkCore::encode_arm_request` and `TrunkCommandHandle::request_network_arm[_for_boot]` gated on `peer_hello`, fresh locked `ClockSync`, and `boot_session_epoch`, discarding any request queued while unlocked, stale, or mismatched rather than holding it to arm after reconnect or reboot.

#### Scenario: Companion trunk sends one-shot ArmRequest when locked and discards unlocked or stale requests
- **WHEN** `bbnav::trunk` receives `request_network_arm[_for_boot]` while unlocked, stale, mismatched on `boot_session_epoch`, across a mid-write MCU reboot, and while healthy-locked
- **THEN** unlocked, stale, and mismatched-epoch requests emit zero frames and never fire after a later reconnect or reboot, while a healthy-locked call emits exactly one Wire v7 `ArmRequestFrame` stamped with the current `session_nonce` and lower-bound MCU time
