# wire-link Specification

## Purpose
Defines the deterministic, zero-allocation board-to-board wire framing, CRC32 integrity verification, COBS stream resynchronization, and ping-pong microsecond clock synchronization contract between the Linux companion (`bbnav`) and STM32 reflex MCU (`bbpilot`).
## Requirements
### Requirement: COBS-delimited CRC32 wire framing
The wire codec SHALL prepend a 6-byte raw pre-deserialize wire header (`[version: u8, direction: u8, schema_hash_le: [u8; 4]]`) ahead of the `postcard`-serialized directional frame (`CompanionFrame` vs `McuFrame`), append a 32-bit Castagnoli (`CRC-32C`) checksum covering header + payload, encode the resulting unstuffed bytes with Consistent Overhead Byte Stuffing (COBS), and terminate each frame on the wire with a single `0x00` delimiter byte using caller-provided buffers, zero heap allocation, and aligned encoder/decoder size limits (`MAX_RAW_PAYLOAD_LEN = 244`, `MAX_UNSTUFFED_LEN = 254`, `MAX_COBS_BODY_LEN = 255`) such that every frame accepted by the encoder decodes within `MAX_WIRE_FRAME_LEN` (`256` bytes).

#### Scenario: Round-trip encode, aligned max-size decode, and golden-byte parity across every enum variant
- **WHEN** every variant of `VehicleDomain`, `CompanionMode`, `ControlAuthority`, `CompanionFrame` (`Command`, `Ping`, `Hello`), and `McuFrame` (`Telemetry`, `Pong`, `Hello`), plus worst-case `244`-byte raw payloads up to `MAX_RAW_PAYLOAD_LEN`, is encoded into a caller slice and fed to the matching directional decoder
- **THEN** every encoded slice fits within `MAX_WIRE_FRAME_LEN` (`256` bytes), contains no interior `0x00` bytes prior to the final `0x00` terminator, matches pinned golden wire bytes so reordering any enum variant fails deterministically, and decodes to an identical typed frame

#### Scenario: Single-bit or multi-byte payload corruption rejected by CRC32
- **WHEN** any encoded non-delimiter byte of a valid frame is mutated before the `0x00` terminator
- **THEN** decoding fails with an integrity or COBS framing error (`crc_error_count`) and yields no decoded frame

#### Scenario: Version mismatch, schema mismatch, and wrong-direction frames rejected before postcard deserialization
- **WHEN** a CRC-valid frame carries `version != WIRE_PROTOCOL_VERSION`, a mismatched `schema_hash` (`!= WIRE_SCHEMA_HASH`), or the opposite link direction (such as an echoed `McuFrame` fed into `decode_companion_frame` or an echoed `CompanionFrame` fed into `decode_mcu_frame`)
- **THEN** the decoder rejects the frame **before** `postcard` payload deserialization with a typed `UnsupportedVersion`, `SchemaMismatch`, or `WrongDirection` error rather than `IntegrityOrDeserializeFailure`

### Requirement: Self-healing byte-stream resynchronization
The streaming frame decoder SHALL accept arbitrary byte chunks (from 1 byte at a time to multi-frame bursts) and recover cleanly on the next `0x00` delimiter after truncation, mid-frame startup, or buffer overflow without panicking.

#### Scenario: Recovery after truncated frame or mid-stream garbage
- **WHEN** truncated or corrupted non-zero bytes followed by a `0x00` delimiter precede a valid encoded frame in the byte stream
- **THEN** the decoder reports an error for the corrupted segment and decodes the immediately following valid frame intact

#### Scenario: Recovery after oversized burst exceeding buffer capacity
- **WHEN** a burst of non-zero bytes exceeds the decoder buffer capacity before a `0x00` delimiter arrives, followed by a valid encoded frame
- **THEN** the decoder discards the oversized burst until its terminating `0x00`, reports `FrameOverflow` once, and decodes the subsequent valid frame intact

### Requirement: Four-timestamp ping-pong microsecond clock synchronization
The clock synchronizer SHALL compute round-trip delay `rtt_us = (t4 - t1) - (t3 - t2)` and companion-to-MCU offset `offset_us = ((t2 - t1) + (t3 - t4)) / 2` using exact integer microsecond arithmetic, reject samples with negative turnaround/RTT or `rtt_us > max_rtt_us`, and bound per-update offset changes after initial lock to `max_slew_us`.

#### Scenario: Convergence to true clock offset under bounded jitter
- **WHEN** valid four-timestamp ping-pong samples `(t1, t2, t3, t4)` with directional propagation-delay difference `|d_fwd - d_rev| <= 100 us` and `rtt_us <= max_rtt_us` are observed
- **THEN** the synchronizer locks on the first valid sample and converges within `50 us` of the true MCU-minus-companion clock offset without `f32` precision loss across multi-hour microsecond timestamps

#### Scenario: High-RTT scheduling spike rejected without corrupting offset
- **WHEN** an already-locked synchronizer receives a sample whose `rtt_us` exceeds `max_rtt_us` or has `t4 < t1` or `t3 < t2`
- **THEN** the sample is rejected and the previously locked clock offset remains unchanged

### Requirement: MCU health and watchdog telemetry diagnostics
Every outbound `McuTelemetry` payload SHALL carry `max_loop_dt_us: u16` (monotonic peak reflex-loop period since MCU boot/reset), `failsafe_count: u32` (cumulative transitions into `ControlAuthority::McuFailsafe`), `crc_error_count: u32` (cumulative wire/RC checksum, COBS, overflow, or UART hardware RX errors), and `schema_mismatch_count: u32` (cumulative pre-deserialize version/schema/direction rejections, tracked distinctly from `crc_error_count`) alongside `uptime_us`, `domain`, `active_authority`, `armed`, IMU state arrays, and instantaneous `loop_dt_us`, encoding within `MAX_WIRE_FRAME_LEN` (`256` bytes) with zero heap allocation.

#### Scenario: Round-trip serialization of MCU health, CRC error, and schema mismatch counters
- **WHEN** an `McuTelemetry` frame with non-zero `max_loop_dt_us`, `failsafe_count`, `crc_error_count`, and `schema_mismatch_count` is COBS+CRC32 encoded into a `MAX_WIRE_FRAME_LEN` slice and decoded by `decode_mcu_frame`
- **THEN** the encoded frame fits within `256` bytes, contains no interior `0x00` bytes before the trailing `0x00` delimiter, and decodes to an identical `McuTelemetry` struct preserving separate `crc_error_count` and `schema_mismatch_count` values

#### Scenario: Peak loop jitter persists across downsampled telemetry intervals
- **WHEN** the 1 kHz MCU reflex loop experiences a transient `loop_dt_us` spike on a non-telemetry tick followed by nominal `1_000 us` ticks before the next `McuTelemetry` emission
- **THEN** the emitted `McuTelemetry` reports instantaneous `loop_dt_us == 1_000` while preserving the spike magnitude in `max_loop_dt_us`

### Requirement: Pure `#![no_std]` MCU wire trunk endpoint state machine
The `bbwire::trunk` module SHALL compile under `#![no_std]`, `#![forbid(unsafe_code)]`, and zero heap allocation, validating trunk baud rates (`921_600..=3_000_000` bps), ingesting arbitrary COBS byte chunks stamped with `rx_mcu_us` (`t2_mcu_rx_us`), poisoning in-progress frames until the next `0x00` delimiter when a hardware UART RX error (`Overrun`, `Framing`, `Noise`) occurs so torn pre-error and post-error bytes never splice, counting wire/hardware corruption in `crc_error_count` separately from version/schema/direction rejections (`schema_mismatch_count`), tracking companion transport RX liveness (`Ping`, `Hello`, and fresh advancing `CompanionCommand`) separately from `CommandMux` command-producer liveness (`OPEN-Q-1`: refreshed exclusively on fresh advancing `CompanionCommand` arrivals rather than bare `Ping`/`Hello` frames) so neither replayed/out-of-order commands, echoed MCU-originated `Pong`/`McuTelemetry`/`Hello` frames, nor orphan `Ping`/`Hello` frames from a companion with a dead command producer ever sustain `CommandMux` companion authority, exchanging `HelloFrame` build/schema/session metadata (seeded with a per-boot `session_nonce` conditioned via deadline-bounded hardware entropy acquisition), enforcing advancing `CompanionCommand.seq` (`seq_is_newer`, resetting on `reset()`, `> 200_000 us` silence, or a changed `HelloFrame.session_nonce`), and queueing `PingFrame` observations for priority `PongFrame` encoding stamped with `t3_mcu_tx_us` at actual TX serialization time.

#### Scenario: Priority `Pong` encoding, echo-loopback rejection, and mismatch accounting on MCU RX
- **WHEN** `McuTrunkEndpoint` ingests fragmented `Ping`, `Hello`, and `CompanionCommand` frames interleaved with replayed/out-of-order `CompanionCommand` frames, CRC-corrupted frames, simulated hardware UART RX overrun events, mismatched-version/schema frames, and echoed MCU-originated `Pong` / `McuTelemetry` frames
- **THEN** hardware RX and CRC errors increment `crc_error_count`, version/schema/echoed-MCU frames increment `schema_mismatch_count` / `wrong_direction_count` without incrementing `crc_error_count` and **never** refresh transport or command liveness, replayed/out-of-order commands increment `replayed_commands` without surfacing `latest_command`, `Ping` and `Hello` update transport/session state without surfacing `CommandMux` command liveness (`OPEN-Q-1`), valid advancing `CompanionCommand` frames surface `latest_command` stamped at `rx_mcu_us`, and `encode_next_pong(t3_mcu_tx_us, ...)` emits an `McuFrame::Pong` preserving exact `(ping_seq, t1_companion_tx_us, t2_mcu_rx_us, t3_mcu_tx_us)` ahead of lower-priority telemetry

### Requirement: Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
`crates/bbnav` SHALL provide an async companion trunk (`bbnav::trunk`) built on `tokio` and `tokio-serial` configuring `8N1` with hardware `RTS`/`CTS` flow control (`FlowControl::Hardware`), defaulting to `/dev/ttyAMA3` (`ARK Just A Pi` CM5 `UART3`) at `921_600` bps and portable via `--serial-port` (e.g. `/dev/ttyTHS*` on `ARK Just A Jetson`) and `--baud` (`921_600..=3_000_000`), alongside a generic `AsyncRead + AsyncWrite` split reader/writer engine that initializes staged command state to `None` so zero `CompanionCommand` frames are emitted when no producer stages commands, exchanges `HelloFrame` build/schema/session identification on startup and `1 Hz` (resetting `ClockSync` when MCU `HelloFrame.session_nonce` changes), correlates `PongFrame` replies against in-flight `(ping_seq, t1_companion_tx_us)` records before updating `ClockSync`, rejects echoed companion-originated frames and version/schema mismatches with dedicated `TrunkHealthSnapshot` counters without refreshing `last_rx_companion_us` per the approved `OPEN-Q-1` wire rollout contract, gates `CompanionCommand` transmission until `ClockSync::is_locked()`, preserves producer staging expiry and `300_000 us` teleop stick deadman expiry across MCU warm resets without substituting a misleading boot-zero timestamp (`OPEN-Q-2`), rejects any command whose `staged_at_companion_us` or non-teleop `source_companion_us` precedes the current MCU boot epoch via `checked_sub`, ceases emitting `CompanionCommand` frames when the producer stops refreshing or clears its command, decodes `250 Hz` `McuTelemetry`, and publishes `LinkHealthState` (`Connecting`, `Syncing`, `Healthy`, `Stale`) snapshots.

#### Scenario: Full-duplex `tokio::io::duplex` loopback converges `ClockSync`, rejects echoed companion frames and version skew, and sustains `250 Hz` telemetry + `50 Hz` commands
- **WHEN** `bbnav::trunk` runs over a `tokio::io::duplex` full-duplex byte stream against an async MCU trunk peer (and against a pure RX<-TX serial echo loopback or mismatched-version/schema peer) with fragmented byte chunks, injected CRC-corrupted wire segments, non-zero MCU-to-companion clock offset, `250 Hz` (`4 ms`) `McuTelemetry`, and an active producer refreshing `CompanionCommand` updates
- **THEN** against a matching MCU peer `ClockSync` locks within `50 us` of the true MCU clock offset and `LinkHealthState` reaches `Healthy` before transitioning to `Stale` once MCU traffic ceases past `COMPANION_TIMEOUT_US` (`200_000 us`), while against a pure serial echo loopback or mismatched-version/schema peer `LinkHealthState` never reaches `Healthy`, `ClockSync` remains unlocked, zero `CompanionCommand` frames are streamed, and mismatch/direction counters increment separately from CRC decode errors

#### Scenario: Uncommanded trunk startup, delayed lock/re-lock delivery, pre-boot setpoints, pre-reboot teleop sticks, and dead command producer preserve `200 ms` failsafe and `300 ms` stick deadman while `40 Hz` `Ping`s continue
- **WHEN** `bbnav::trunk` starts with no producer staging commands, locks or re-locks `ClockSync` against a delayed or pre-boot staged command (`producer_age > mcu_uptime`), forwards a `TeleopVelocity` update whose stick sample was captured `< 300_000 us` before an MCU warm reset with no subsequent packet across the `300_000 us` -> `300_001 us` stick-age boundary, or observes an active producer refreshing `HoldPosition`, `AutonomousVelocity`, or `TeleopVelocity` stop updating while `bbnav::trunk` reader/writer tasks continue exchanging `40 Hz` `Ping`/`Pong` and `1 Hz` `Hello` frames with an MCU peer
- **THEN** an uncommanded trunk emits zero `CompanionCommand` frames so the MCU remains in `McuFailsafe`, pre-boot staged commands (`staged_at_companion_us` or non-teleop `source_companion_us` preceding the current MCU epoch) are rejected rather than clamped to `0`, a single retained pre-reboot `TeleopVelocity` frame never commands non-zero velocity past `300_000 us` true stick age (`deadman_active == true` at `300_001 us` stick age), delayed lock/re-lock transmissions still enter `McuFailsafe` past `200_000 us` from staging, and when an active producer stops updating `bbnav::trunk` stops emitting `CompanionCommand` frames so the MCU transitions to `ControlAuthority::McuFailsafe` within `COMPANION_TIMEOUT_US` (`200_000 us` + loop step) while `LinkHealthState` remains `Healthy`
