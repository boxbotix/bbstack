## ADDED Requirements

### Requirement: Wire v8 read-only ParamSnapshot frame and McuTelemetry arm_blockers
Under Wire v8 (`WIRE_PROTOCOL_VERSION = 8`), `bbwire` SHALL add strictly read-only MCU frames (zero companion writes): `McuTelemetry.arm_blockers: u16` (`ARM_BLOCKER_*` bits `0..=8`, rejecting `9..=15`) and `McuFrame::ParamSnapshot` (`<= 244 B` raw / `<= 256 B` COBS) projecting all 35 `BBPM` v2 fields (gains pinned to § 3 indices `15..=34`), queued via existing `1 Hz` `Hello` (`Pong > Hello > ParamSnapshot > Telemetry`) with coalesced changes and nonce stamped once at TX.

#### Scenario: Wire v8 golden parity, invalid-frame rejection, and Wire v7 refusal
- **WHEN** Wire v8 `McuTelemetry` (with `arm_blockers`) and `McuFrame::ParamSnapshot` (`Loaded` worst-case varints and every non-`Loaded` status with `values: None`) are compared against a bitwise `CRC-32C` + COBS oracle
- **AND** Wire v7 frames, reserved `arm_blockers` bits (`9..=15`), and invalid or status-mismatched `ParamSnapshot` frames (`session_nonce == 0`, mismatched `Loaded`/`values`, bad generation/enum/rate/float/gain bounds) are encoded and decoded
- **THEN** valid frames match golden bytes (`ParamSnapshot <= 137 B` raw / `<= 150 B` COBS; `McuTelemetry <= 244 B` raw / `<= 256 B` COBS) and Wire v7 fails with `DecodeError::UnsupportedVersion(7)`
- **AND** reserved `arm_blockers` bits and invalid or inconsistent `ParamSnapshot` frames fail encode (`SerializeFailure`) and decode (`IntegrityOrDeserializeFailure`)

#### Scenario: McuTrunkEndpoint queues ParamSnapshot via existing 1 Hz Hello and coalesces changes
- **WHEN** `McuTrunkEndpoint` schedules interleaved `Ping`, `Hello`, `ParamSnapshot`, and `McuTelemetry` across boot, a delayed `1 Hz` `Hello` with a coincident `set_param_snapshot` change, and `reseed_session_nonce`
- **THEN** outbound frames drain strictly as `Pong > due Hello > pending ParamSnapshot > Telemetry` without delaying `Pong`
- **AND** a delayed `Hello` plus coincident change emit one follow-up `ParamSnapshot` stamped once with the active `session_nonce` (carrying the latest values), and unconfigured endpoints emit zero snapshots

### Requirement: Companion boot-session ParamSnapshot caching and arm_blockers exposure
`bbnav::trunk::CompanionTrunkCore` SHALL accept and cache `McuFrame::ParamSnapshot` only when `peer_hello` is present with matching `session_nonce`, clear `latest_param_snapshot` and `latest_telemetry` atomically in `invalidate_boot_session()`, and expose the validated snapshot alongside existing telemetry through `observe_state()` without adding a separate handle getter, duplicate health blocker field, or health frame counter.

#### Scenario: Companion trunk session-validates ParamSnapshot and clears atomically on reboot
- **WHEN** `CompanionTrunkCore` ingests `ParamSnapshot` before `Hello`, then `Hello(nonce A)`, a mismatched `ParamSnapshot(nonce B)`, a matching `ParamSnapshot(nonce A)` and `McuTelemetry` with `arm_blockers`, and then a reboot (`Hello(nonce C)` or uptime regression)
- **THEN** pre-`Hello` and wrong-nonce snapshots are ignored without populating `observe_state().param_snapshot`
- **AND** the matching snapshot and telemetry (`arm_blockers`) appear together on `observe_state()`, and reboot clears both atomically with incremented `boot_session_epoch`
