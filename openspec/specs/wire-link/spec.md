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
`ClockSync` SHALL compute integer `rtt_us`, midpoint `offset_us`, causal bounds `[t3 - t4, t2 - t1]`, and latest accepted `t4_companion_rx_us`, reject `rtt_us > max_rtt_us` or non-monotonic timestamps, clamp post-lock steps to `max_slew_us`, and expose lower-bound translation (`min(offset_us, t3 - t4) - (25 + skew_bound_us(|c - t4|))`, `t3`-floored for `c >= t4`) and `scale_interval_upper_bound_us` (`100 ppm`); under the default trunk lock model, modelled early expiry is `<= 5.285 ms`.

#### Scenario: Convergence to true clock offset under bounded jitter
- **WHEN** valid four-timestamp ping-pong samples `(t1, t2, t3, t4)` with `|d_fwd - d_rev| <= 100 us` and `rtt_us <= max_rtt_us` are observed
- **THEN** the synchronizer locks on the first valid sample and converges within `50 us` of the true offset without float precision loss across multi-hour timestamps

#### Scenario: High-RTT scheduling spike rejected without refreshing accepted-sample age
- **WHEN** an already-locked synchronizer receives a sample whose `rtt_us > max_rtt_us` or has `t4 < t1` or `t3 < t2`
- **THEN** the sample is rejected and the locked offset, causal bounds, and latest accepted `t4_companion_rx_us` remain unchanged

#### Scenario: Causal lower bound and interval skew scaling hold under asymmetry and both skew signs
- **WHEN** `ClockSync` translates timestamps and intervals across asymmetric delays (`d_fwd >> d_rev` or `d_rev == 1 us` at `t4`), `max_slew_us` lag, and `±MAX_CLOCK_SKEW_PPM` crystal skew
- **THEN** lower-bound translation never exceeds true MCU time, scaled interval age never undercounts true MCU stick age, and negative lower-bound MCU timestamps return `None`

#### Scenario: Modelled single-packet early-expiry bound accounts for return delay, slew lag, deductions, and relative oscillator gain
- **WHEN** the trunk clears `ClockSync` lock on `> 1_000_000 us` gaps before the next `Pong` and stages at `c >= t4` within `1_000_000 us` (`rtt_us <= 5_000 us`, `max_slew_us = 500 us`, turnaround `<= 1_000 us`, no unreset clock step, `±100 ppm` skew)
- **THEN** staging shortfall is `<= d_rev_mcu + max(0, (t3 - t4) - offset_us) + 25 + skew_bound_us(sync_age) + delta_sync` (reduced by the `t3` floor; lag zero when `sample_min` controls), and adding `source_age_us` scaling plus hold gain over the remaining freshness window keeps modelled early expiry `<= 5_285 us` alongside the `200_001 us` / `300_001 us` late bounds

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
`bbnav::trunk` SHALL configure `8N1` `RTS`/`CTS` (`/dev/ttyAMA3` at `921_600..=3_000_000` bps) and a generic `AsyncRead + AsyncWrite` engine starting staged commands at `None`, exchanging `HelloFrame` and `40 Hz` `Ping`/`Pong` under Wire v5 (`0xc61c8db9`), expiring `ClockSync` lock back to `LinkHealthState::Syncing` past `DEFAULT_MAX_SYNC_AGE_US` (`1_000_000 us` = `1 s`) without an accepted `Pong` (auto-recovering on the next valid `Pong`), gating commands until `ClockSync` is fresh, scaling `source_age_us` and `producer_mcu_us` for `MAX_CLOCK_SKEW_PPM` (`100 ppm`) crystal skew, and publishing `McuTelemetry` and `LinkHealthState`.

#### Scenario: Full-duplex loopback converges ClockSync, bounds rejected-Pong drift, and rejects version or echo skew
- **WHEN** `bbnav::trunk` runs over `tokio::io::duplex` against an MCU peer (including sustained over-RTT `Pong` bursts past `1 s` followed by valid `Pong` recovery), serial echo loopback, or mismatched Wire v2/v3/v4 peer
- **THEN** a matching peer locks `ClockSync`, expires to `LinkHealthState::Syncing` with zero commands sent past `1 s` of rejected `Pong`s before recovering and re-delivering fresh commands on the next valid `Pong`, and keeps echo/version-skew peers unlocked

#### Scenario: Startup silence, asymmetric delay, crystal skew, pre-reboot sticks, and dead producer preserve deadlines
- **WHEN** `bbnav::trunk` starts uncommanded, experiences asymmetric `Ping`/`Pong` delay, `±MAX_CLOCK_SKEW_PPM` crystal skew, sustained rejected `Pong`s, near-boot staging, a pre-reboot stick (including `staged_at == t4` with `1 us` return delay), or a dead producer
- **THEN** uncommanded startup emits zero commands, negative lower-bound staging fails closed (`Ok(None)`), velocity clamps by `300_001 us` true stick age, and every dead producer enters `McuFailsafe` by `200_001 us` physical silence

### Requirement: Explicit IMU measurement availability, sample age, and fault count in McuTelemetry
`bbwire::McuTelemetry` SHALL represent inertial sensor observations with explicit availability and sample-time metadata (`Unavailable` before the first valid read vs a timestamped `Sample` carrying `sample_mcu_us` and latest-poll status) plus cumulative `imu_fault_count: u32`, never substituting fabricated stationary defaults as live readings, while encoding within `MAX_WIRE_FRAME_LEN` (`256` bytes).

#### Scenario: Wire round-trip distinguishes unavailable, live, disconnected, and recovered IMU telemetry
- **WHEN** `McuTelemetry` frames for pre-boot `Unavailable`, live `1 kHz` sampling (`latest_read_ok == true`, `sample_mcu_us == uptime_us`), post-disconnect caching (`latest_read_ok == false`, `uptime_us > sample_mcu_us`, non-zero `imu_fault_count`), and recovery are COBS+CRC32 encoded and decoded
- **THEN** every frame encodes in `<= 256` bytes without interior `0x00` bytes and decodes losslessly, and `bbnav::mavlink` withholds `#31 ATTITUDE_QUATERNION` whenever IMU telemetry is `Unavailable` or stale

### Requirement: Companion trunk exclusive port lock, Stale TX buffer purge, and opt-in Gate-3 bench producer
`bbnav::trunk` SHALL treat `SerialStream::set_exclusive(true)` failure as a hard open error, purge OS TX bytes (`ClearBuffer::Output`) on `LinkHealthState::Stale` or write timeout and prepend `MAX_COBS_BODY_LEN + 1` (`256`) `0xFF` bytes then `0x00` so any partial body in the MCU decoder overflows and discards instead of completing, and keep default startup uncommanded (`tx_cmds == 0`) while supporting opt-in `--bench-hold` `50 Hz` `HoldPosition` once `ClockSync` locks.

#### Scenario: Exclusive lock contention, Stale TX purge, and opt-in `--bench-hold` `P3 -> P4` failsafe
- **WHEN** a second `open_serial_trunk` opens a locked Unix tty/pty, a stalled link enters `LinkHealthState::Stale` before reconnecting, or `bbnav trunk` runs uncommanded vs with `--bench-hold` across a `> 200 ms` blackout
- **THEN** the second open returns `Err(TrunkError::...)`, `Stale` purges queued OS TX bytes and resynchronizes cleanly on reconnect, uncommanded `bbnav trunk` sends `tx_cmds == 0`, and `--bench-hold` enters disarmed `CompanionAutonomous` (`HoldPosition`) and increments `failsafe_count` across the blackout

### Requirement: CTS-only trunk stall is bounded by clock-sync lock expiry
`bbnav::trunk` SHALL stop encoding `CompanionCommand` frames once no `Pong` has been accepted for more than `DEFAULT_MAX_SYNC_AGE_US` (`1_000_000 us`), even while valid MCU frames keep arriving (a CTS-only outbound stall with RX alive), so the outbound backlog holds only command frames staged before the lock lapsed (the writer keeps encoding `Ping` frames after lock expiry). Lock loss stops new command frames only. When the stall clears, the endpoint decodes advancing command frames. On each control tick, the mux receives at most the newest command since the previous tick and applies its existing freshness and authority rules. A queued command still within `COMPANION_TIMEOUT_US` (`200_000 us`) of its producer stamp remains eligible under `CommandMux`'s existing mode, source-freshness, deadman and RC/authority rules: an autonomous `HoldPosition` whose source stamp is already too old is rejected, while other modes follow their own mux rules (for example, a producer-fresh `TeleopVelocity` with an expired stick sample selects `CompanionTeleop` with the deadman active and zero velocity demand). A queued command past its producer window is ineligible to supply the active companion setpoint. In the no-override `HoldPosition` scenario below, a mux with no eligible command stays in `McuFailsafe` until a fresh command is encoded after `ClockSync` re-locks.

#### Scenario: RX alive, Pongs absent past the sync age
- **WHEN** a locked trunk core keeps ingesting valid `McuTelemetry` within `stale_timeout_us` but accepts no `Pong` for more than `1_000_000 us`
- **THEN** link health reports `Syncing` rather than `Healthy` or `Stale`, encoding a fresh `CompanionCommand` yields no frame, and, for a fresh-source `HoldPosition` (source age `0`) encoded at the last locked instant on an RC-optional mux with no RC override, releasing it to the MCU with no further `Pong` selects `CompanionAutonomous` when released `10 ms` after staging and leaves `McuFailsafe` selected when released more than `200 ms` after staging

### Requirement: Companion trunk opens Linux and macOS pseudo-terminals
`open_serial_trunk` SHALL open a Linux pseudo-terminal by path with the configured baud, `8N1`, RTS/CTS and the exclusive lock. On macOS only, when the first open fails with `ENOTTY` and the path is `/dev/ttys` followed by one or more digits, it SHALL reopen once with the line speed left unset and the same `8N1`, RTS/CTS and exclusive lock; every other path and error SHALL be returned unchanged.

#### Scenario: Pseudo-terminal open keeps the exclusive lock
- **WHEN** a test creates a pty pair, keeps both ends open, and calls `open_serial_trunk` on the slave path at `921_600` baud, then calls it a second time on the same path
- **THEN** the first call succeeds (on Linux directly, on macOS through the retry), the second returns `Err(TrunkError::SerialOpen(_))` because of the lock rather than `ENOTTY`, and bytes written to the opened stream are read from the master

#### Scenario: The macOS retry is limited to pseudo-terminal paths
- **WHEN** the retry predicate is evaluated for `/dev/ttys005`, `/dev/ttys`, `/dev/ttysa1`, `/dev/tty.usbserial-A1`, `/dev/cu.usbserial-A1` and `/dev/ttyAMA3`, each with an `ENOTTY` error, and for `/dev/ttys005` with a non-`ENOTTY` error
- **THEN** only `/dev/ttys005` with `ENOTTY` retries

### Requirement: Boot parameter load status and explicit unknown vehicle domain in McuTelemetry (Wire v4)
Introduced in Wire v4 (`WIRE_PROTOCOL_VERSION >= 4`), `bbwire` SHALL carry `param_status: ParamLoadStatus` (`Loaded`, `UnsupportedNewerVersion`, `CorruptUnrecovered`, `FlashReadFailed`) in `McuTelemetry` and type `McuTelemetry.domain` as `Option<VehicleDomain>` (`Some(domain)` when `Loaded`, `None` on failure) within `MAX_WIRE_FRAME_LEN` (`256` bytes).

#### Scenario: Round-trip distinguishes every param load failure state from Loaded and reports unknown domain
- **WHEN** `McuTelemetry` frames for `ParamLoadStatus::Loaded` (with `Some(VehicleDomain::{Quadcopter, Rover, SurfaceBoat})`) and each failure state (`UnsupportedNewerVersion`, `CorruptUnrecovered`, `FlashReadFailed` with `domain: None`) are COBS+CRC32 encoded into `MAX_WIRE_FRAME_LEN` buffers and decoded, and a Wire v3 frame is fed to the current wire decoder
- **THEN** every frame fits within `256` bytes with no interior `0x00`, decodes losslessly preserving the exact `ParamLoadStatus` variant and `Option<VehicleDomain>`, and the Wire v3 frame fails pre-deserialize with `DecodeError::UnsupportedVersion(3)`

### Requirement: Current-MCU-session command binding across boot, reset, and reseed
Under Wire v5 (`WIRE_PROTOCOL_VERSION = 5`), `CompanionCommand` SHALL echo `mcu_session_nonce: u32` from the MCU's `HelloFrame`. `McuTrunkEndpoint` SHALL accept `CompanionFrame::Command` only when `cmd.mcu_session_nonce == self.session_nonce`, rejecting mismatches without advancing `last_cmd_seq`, refreshing liveness, or incrementing `rx_frames_ok`. `CompanionTrunkCore::invalidate_clock_session` SHALL clear `peer_hello` and withhold commands until a new MCU `HelloFrame` arrives.

#### Scenario: Old periodic Hello followed by an otherwise-fresh pre-reset command is rejected
- **WHEN** a freshly reset `McuTrunkEndpoint` (with a new `session_nonce`) and `CommandMux` receive a queued pre-reset `CompanionFrame::Hello` followed by a pre-reset `CompanionCommand` stamped `149_000 us` (with the old `mcu_session_nonce`) at `rx_us = 150_000 us`
- **THEN** the endpoint rejects the command without advancing `last_cmd_seq` or refreshing liveness, `CommandMux` stays in `McuFailsafe`, and a subsequent command carrying the new `session_nonce` and valid timestamp recovers cleanly

#### Scenario: Pre-reset command with old clock offset cannot hold CompanionAutonomous across MCU reset
- **WHEN** a command staged and encoded under a pre-reset clock offset (`producer_mcu_us = 601_059_724`, old `mcu_session_nonce`) arrives at post-reset `rx_us = 150_000` on a reset `McuTrunkEndpoint` and `CommandMux`
- **THEN** both session-nonce validation and the `2_000 us` future-timestamp check reject it, `CommandMux` stays in `McuFailsafe`, and recovery succeeds once the companion ingests the new MCU `Hello`, locks `ClockSync`, and sends a new-session command

### Requirement: Wire v6 16-axis fixed-LE JointBus framing and high-speed trunk support
Under Wire v6 (`WIRE_PROTOCOL_VERSION = 6`), `bbwire` SHALL define `MAX_JOINTS = 16`, append `VehicleDomain::{Biped, Quadruped}`, add `CompanionMode::{LeggedJointTargets, BellyFlopPerch}` and `McuFrame::JointTelemetry` (both carrying `active_mask`, three `96 B` fixed LE slabs, and both `16 B` gain arrays; max `180 B` raw `<= 244 B`), reject invalid physical inputs, and `bbnav::trunk` SHALL decode `JointTelemetry` and clear `chunk_telemetry` on uptime regression.

#### Scenario: Worst-case 16-axis LeggedJointTargets and JointTelemetry match the independent oracle and endpoint bounds
- **WHEN** `LeggedJointTargets` (max `163 B` raw), `BellyFlopPerch`, `JointTelemetry` (max `180 B` raw, carrying distinct `kp_scale`/`kd_scale` gain bytes alongside `uptime_us`, `vbus_mv`, `temp_c`, and `fault`), and all five `VehicleDomain` variants are encoded at `i16::MIN`/`i16::MAX` and max varints, and quantizers/decoders are evaluated at `0`, `±32767`, `-32768`, non-finite/out-of-range inputs, and a Wire v5 frame
- **THEN** the three joint slabs remain invariant at `96 B` (while metadata varints may vary total length), every raw payload is `<= 244 B` and wire frame `<= 256 B` matching the independent bitwise `CRC-32C` + COBS oracle (including distinct gain bytes) byte-for-byte
- **AND** valid endpoints encode as `±32767` (`0`/`255` gains), `-32768` decodes to negative full scale (never below `-2π` or `-60.0`), non-finite and out-of-range inputs return `None`, and Wire v5 fails with `DecodeError::UnsupportedVersion(5)`

#### Scenario: Companion trunk exchanges Wire v6 JointTelemetry, invalidates regressed chunks, and tests existing CLI/builder at 3 Mbps
- **WHEN** `bbnav::trunk` runs over `tokio::io::duplex` against an `McuTrunkEndpoint` emitting `McuFrame::JointTelemetry` while staging `LeggedJointTargets` and `BellyFlopPerch`, receives coalesced and split `[Telemetry(prior boot), JointTelemetry(regressed uptime)]` followed by new-boot `Telemetry`, and evaluates `parse_trunk_args` and `build_serial_port_builder` for `/dev/ttyAMA3` and `/dev/ttyAMA2` at `3_000_000` bps
- **THEN** the latest decoded `JointTelemetry` equals the injected sample, the endpoint receives both staged modes after clock lock, regressed `JointTelemetry` clears `chunk_telemetry`, watch, and health while preserving the new joint sample, and both named paths configure at `3_000_000` bps with `8N1` hardware `RTS`/`CTS` while preserving existing CLI behavior

### Requirement: Atomic joint telemetry timestamp observation and non-blocking policy tap publication
`bbnav::trunk::CompanionTrunkCore` SHALL stamp `latest_joint_telemetry_rx_companion_us` on `McuFrame::JointTelemetry`, clear it with `latest_joint_telemetry` in `invalidate_boot_session()`, and expose `joint_telemetry: Option<(JointTelemetry, u64)>` in `TrunkStateObservation`. `TrunkCommandHandle` SHALL publish policy observation and action records through the existing non-blocking tap with monotonic `log_time`, doing zero work when the tap is disabled.

#### Scenario: Boot invalidation clears joint telemetry timestamp atomically and tap stays monotonic with zero disabled work
- **WHEN** `CompanionTrunkCore` receives `McuFrame::Telemetry` and `McuFrame::JointTelemetry` at `rx_companion_us = 100_000`, then undergoes a boot session invalidation (regressed uptime or changed MCU `Hello`), and subsequently publishes policy observation and action tap events with the tap enabled vs disabled
- **THEN** `observe_state()` exposes `Some((jt, 100_000))` before invalidation and `None` atomically alongside incremented `boot_session_epoch` after invalidation, published tap events never block or move `log_time` backwards, and a disabled tap (`tap_capacity: None`) performs zero tap payload construction or publication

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

### Requirement: Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
`bbnav::trunk` SHALL accept opt-in paired `--bblink-ipc <path>`, `--bblink-client-key <path>`, and `--bblink-server-pubkey <hex>` flags exclusive with `--bench-hold` and `--mavlink-udp`, combinable with `--policy-onnx` + `--policy-config`, requiring `--sysid` in `1..=254`, validating `0600` key files before serial open or `--mcap-out`, keeping default startup passive (`tx_cmds == 0`), and discarding any pending network `Arm` at trunk dispatch if its absolute expiry passed or boot epoch changed.

#### Scenario: Invalid or conflicting `--bblink-ipc` CLI flags fail before serial open or `.mcap` creation, and expired pending Arm discards at dispatch
- **WHEN** `parse_trunk_args`, `TrunkConfig::validate`, and `run_trunk_session` run with default flags, orphan `--bblink-ipc` / key / pubkey flags, `--bblink-ipc` combined with `--bench-hold` or `--mavlink-udp`, `--sysid 255`, bad key file permissions (`0644`), or `--bblink-ipc` with `--policy-onnx` + `--policy-config` alongside `--mcap-out`
- **AND** a pending network `Arm` carrying an absolute expiry is enqueued just before expiry and reaches trunk dispatch at or after expiry (or after a boot epoch change)
- **THEN** default startup stays passive (`tx_cmds == 0`), invalid or conflicting flags and bad key files fail before serial open or `.mcap` creation, and the expired or stale-boot pending `Arm` is discarded at trunk dispatch with zero `ArmRequest` frame emitted

### Requirement: Companion-side `ARK 12S PAB` (`INA238`) power telemetry on trunk health and SITL
`crates/bbdrv::ina238` (`#![no_std]`, `#![forbid(unsafe_code)]`) SHALL decode TI `INA238` (`0x45`, `0.1 mΩ` shunt) into `PowerTelemetry::{Unavailable, Sample { voltage_mv: u32, current_ma: Option<i32> }}`. `bbnav` SHALL read `/dev/i2c-1` non-blockingly (degrading to `Unavailable` when absent or off-Linux without altering Wire v7 or `CommandMux`), carry `power: PowerTelemetry` directly on `TrunkHealthSnapshot`, derive CLI fields, and emit deterministic domain defaults from `bbsim` in SITL.

#### Scenario: INA238 literal-oracle decoding, absent-bus degradation, trunk health carry, and deterministic SITL defaults
- **WHEN** `bbdrv::ina238` decodes `MANFID`/`DIEID`, `0.1 mΩ` `SHUNT_CAL`/`CONFIG`/`ADCCONFIG`, `VBUS` (`3.125 mV/LSB` from `0` to `75_000 mV` and negative clamp), and signed `CURRENT` (`6.25 mA/LSB` across positive, zero, and negative currents), and `bbnav` polls mock `Ina238Bus` fixtures (healthy, `success -> one NACK -> success`, sustained NACKs, configuration-loss recalibration + fresh conversion, absent `/dev/i2c-1`) alongside `bbsim` domain defaults in SITL
- **THEN** every decoded `voltage_mv` and `current_ma` matches independent hand-derived literal oracles, failed or absent polls publish `PowerTelemetry::Unavailable` on the first failure without failing startup or altering `CommandMux` or Wire v7, and retries follow the normal poll schedule
- **AND** configuration loss publishes again only after restoring calibration and obtaining a fresh conversion, `TrunkHealthSnapshot` carries `power: PowerTelemetry` directly with derived CLI values, and SITL emits deterministic per-domain power defaults while test fixtures cover `Unavailable`, voltage-only, and full samples

### Requirement: Opt-in `bbnav trunk --dxl-serial` CLI validation, exclusivity, and companion-clock `JointTelemetry` observation
`bbnav::trunk` SHALL accept opt-in `--dxl-serial <path>` (default `None`), reject empty paths or combinations with `--bench-hold` or `--mavlink-udp`, allow combinations with `--policy-onnx`/`--policy-config`, `--bblink-ipc`, `--mcap-out`, and `--foxglove-listen` (or standalone torque-off soak), fail before `.mcap` creation on invalid config or unconfirmed `latency_timer = 1 ms`, and expose `JointClockDomain::{Mcu, Companion}` in `TrunkStateObservation` without changing Wire v7.

#### Scenario: Invalid or conflicting `--dxl-serial` flags fail before serial open or `.mcap` creation and local `Companion` `JointTelemetry` publishes cleanly
- **WHEN** `parse_trunk_args`, `TrunkConfig::validate`, and `run_trunk_session` run with default flags, empty `--dxl-serial`, `--dxl-serial` with `--bench-hold` or `--mavlink-udp`, or a failing `--dxl-serial` alongside `--mcap-out`
- **AND** local `Companion` `JointTelemetry` is injected alongside `McuFrame::JointTelemetry`
- **THEN** default startup stays passive (`tx_cmds == 0`), invalid or conflicting `--dxl-serial` flags and failed FTDI checks exit non-zero without creating or truncating `.mcap` files
- **AND** `observe_state()` preserves exact `JointClockDomain` attribution without changing Wire v7 framing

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
