## ADDED Requirements

### Requirement: Wire v8 read-only ParamSnapshot frame and McuTelemetry arm_blockers
Under Wire v8 (`WIRE_PROTOCOL_VERSION = 8`), `bbwire` SHALL add strictly read-only MCU-to-companion frames (zero new companion frames): `McuTelemetry.arm_blockers: u16` (`ARM_BLOCKER_*` bits `0..=8`, rejecting `9..=15`) and `McuFrame::ParamSnapshot` (`<= 244 B` raw / `<= 256 B` COBS) carrying `session_nonce`, `param_status`, `generation`, and `Option<ParamSnapshotValues>` (35 `BBPM` v2 fields), scheduled `Pong > Hello > ParamSnapshot > Telemetry`.

#### Scenario: Wire v8 golden parity, invalid-frame rejection, and Wire v7 refusal
- **WHEN** Wire v8 `McuTelemetry` (with `arm_blockers`) and `McuFrame::ParamSnapshot` (`Loaded` worst-case varints and non-`Loaded` `values: None`) are compared against a bitwise `CRC-32C` + COBS oracle
- **AND** Wire v7 frames, reserved `arm_blockers` bits (`9..=15`), and invalid/status-mismatched `ParamSnapshot` frames (`session_nonce == 0`, mismatched `Loaded`/`values`, bad generation/enum/rate/float/gain bounds) are encoded and decoded
- **THEN** valid frames match golden bytes (`ParamSnapshot <= 137 B` raw / `<= 150 B` COBS; `McuTelemetry <= 244 B` raw / `<= 256 B` COBS) and Wire v7 fails with `DecodeError::UnsupportedVersion(7)`
- **AND** reserved `arm_blockers` bits and invalid or inconsistent `ParamSnapshot` frames fail encode (`SerializeFailure`) and decode (`IntegrityOrDeserializeFailure`)

#### Scenario: McuTrunkEndpoint ParamSnapshot priority and 1 Hz / on-change scheduling
- **WHEN** `McuTrunkEndpoint` schedules interleaved `Ping`, `Hello`, `ParamSnapshot`, and `McuTelemetry` across boot, `1 Hz` (`DEFAULT_PARAM_SNAPSHOT_INTERVAL_US`), `set_param_snapshot` changes, and `reseed_session_nonce`
- **THEN** outbound frames drain strictly as `Pong > due Hello > due ParamSnapshot > Telemetry` without delaying `Pong`
- **AND** `ParamSnapshot` always follows `Hello` stamped with the active `session_nonce`, repeats at `1 Hz` and on change, and stays silent when unconfigured

### Requirement: Companion boot-session ParamSnapshot caching and arm_blockers exposure
`bbnav::trunk::CompanionTrunkCore` SHALL accept and cache `McuFrame::ParamSnapshot` only when `peer_hello` is present with matching `session_nonce`, clear `latest_param_snapshot` atomically in `invalidate_boot_session()`, and expose `param_snapshot: Option<(ParamSnapshot, u64)>` on `TrunkStateObservation`, `mcu_arm_blockers: Option<u16>` and `rx_param_snapshot_frames: u64` on `TrunkHealthSnapshot`, and `latest_param_snapshot()` on trunk handles.

#### Scenario: Companion trunk session-validates ParamSnapshot and clears atomically on reboot
- **WHEN** `CompanionTrunkCore` ingests `ParamSnapshot` before `Hello`, then `Hello(nonce A)`, a mismatched `ParamSnapshot(nonce B)`, a matching `ParamSnapshot(nonce A)` and `McuTelemetry` with `arm_blockers`, and then a reboot (`Hello(nonce C)` or uptime regression)
- **THEN** pre-`Hello` and wrong-nonce snapshots are ignored without caching or incrementing `rx_param_snapshot_frames`
- **AND** the matching snapshot and `arm_blockers` appear on `observe_state()` and `TrunkHealthSnapshot`, and reboot clears `param_snapshot` to `None` atomically with incremented `boot_session_epoch`
