# wire-link Specification

## Purpose
Defines the deterministic, zero-allocation board-to-board wire framing, CRC32 integrity verification, COBS stream resynchronization, and ping-pong microsecond clock synchronization contract between the Linux companion (`bbnav`) and STM32 reflex MCU (`bbpilot`).
## Requirements
### Requirement: COBS-delimited CRC32 wire framing
The wire codec SHALL serialize every `WireEnvelope` with `postcard` and a 32-bit Castagnoli (`CRC-32C`) checksum, encode the resulting payload with Consistent Overhead Byte Stuffing (COBS), and terminate each frame on the wire with a single `0x00` delimiter byte using caller-provided buffers and zero heap allocation.

#### Scenario: Round-trip encode and decode of wire frames
- **WHEN** a valid `WireEnvelope` (`CompanionCommand`, `McuTelemetry`, `Ping`, `Pong`, or `LinkStatus`) with `version == WIRE_PROTOCOL_VERSION` is encoded into a caller slice and fed to the decoder
- **THEN** the encoded slice contains no interior `0x00` bytes prior to the final `0x00` terminator and decodes to an identical `WireEnvelope`

#### Scenario: Single-bit or multi-byte payload corruption rejected by CRC32
- **WHEN** any encoded non-delimiter byte of a valid frame is mutated before the `0x00` terminator
- **THEN** decoding fails with an integrity or COBS framing error and yields no `WireEnvelope`

#### Scenario: Unsupported wire protocol version rejected
- **WHEN** a CRC-valid frame carries `version != WIRE_PROTOCOL_VERSION`
- **THEN** the decoder rejects the frame with `UnsupportedVersion` before exposing its payload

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
Every `WireFrame::McuTelemetry` payload SHALL carry `max_loop_dt_us: u16` (monotonic peak reflex-loop period since MCU boot/reset), `failsafe_count: u32` (cumulative transitions into `ControlAuthority::McuFailsafe`), and `crc_error_count: u32` (cumulative wire/RC frame decode or checksum errors) alongside `uptime_us`, `domain`, `active_authority`, `armed`, IMU state arrays, and instantaneous `loop_dt_us`, encoding within `MAX_WIRE_FRAME_LEN` (`256` bytes) with zero heap allocation.

#### Scenario: Round-trip serialization of MCU health and peak loop-jitter counters
- **WHEN** a `WireEnvelope` carrying `McuTelemetry` with non-zero `max_loop_dt_us`, `failsafe_count`, and `crc_error_count` is COBS+CRC32 encoded into a `MAX_WIRE_FRAME_LEN` slice and decoded
- **THEN** the encoded frame fits within `256` bytes, contains no interior `0x00` bytes before the trailing `0x00` delimiter, and decodes to an identical `McuTelemetry` struct

#### Scenario: Peak loop jitter persists across downsampled telemetry intervals
- **WHEN** the 1 kHz MCU reflex loop experiences a transient `loop_dt_us` spike on a non-telemetry tick followed by nominal `1_000 us` ticks before the next `McuTelemetry` emission
- **THEN** the emitted `McuTelemetry` reports instantaneous `loop_dt_us == 1_000` while preserving the spike magnitude in `max_loop_dt_us`
