## ADDED Requirements

### Requirement: MCU health and watchdog telemetry diagnostics
Every `WireFrame::McuTelemetry` payload SHALL carry `max_loop_dt_us: u16` (monotonic peak reflex-loop period since MCU boot/reset), `failsafe_count: u32` (cumulative transitions into `ControlAuthority::McuFailsafe`), and `crc_error_count: u32` (cumulative wire/RC frame decode or checksum errors) alongside `uptime_us`, `domain`, `active_authority`, `armed`, IMU state arrays, and instantaneous `loop_dt_us`, encoding within `MAX_WIRE_FRAME_LEN` (`256` bytes) with zero heap allocation.

#### Scenario: Round-trip serialization of MCU health and peak loop-jitter counters
- **WHEN** a `WireEnvelope` carrying `McuTelemetry` with non-zero `max_loop_dt_us`, `failsafe_count`, and `crc_error_count` is COBS+CRC32 encoded into a `MAX_WIRE_FRAME_LEN` slice and decoded
- **THEN** the encoded frame fits within `256` bytes, contains no interior `0x00` bytes before the trailing `0x00` delimiter, and decodes to an identical `McuTelemetry` struct

#### Scenario: Peak loop jitter persists across downsampled telemetry intervals
- **WHEN** the 1 kHz MCU reflex loop experiences a transient `loop_dt_us` spike on a non-telemetry tick followed by nominal `1_000 us` ticks before the next `McuTelemetry` emission
- **THEN** the emitted `McuTelemetry` reports instantaneous `loop_dt_us == 1_000` while preserving the spike magnitude in `max_loop_dt_us`
