## ADDED Requirements

### Requirement: Explicit IMU measurement availability, sample age, and fault count in McuTelemetry
`bbwire::McuTelemetry` SHALL represent inertial sensor observations with explicit availability and sample-time metadata (`Unavailable` before the first valid read vs a timestamped `Sample` carrying `sample_mcu_us` and latest-poll status) plus cumulative `imu_fault_count: u32`, never substituting fabricated stationary defaults as live readings, while encoding within `MAX_WIRE_FRAME_LEN` (`256` bytes).

#### Scenario: Wire round-trip distinguishes unavailable, live, disconnected, and recovered IMU telemetry
- **WHEN** `McuTelemetry` frames for pre-boot `Unavailable`, live `1 kHz` sampling (`latest_read_ok == true`, `sample_mcu_us == uptime_us`), post-disconnect caching (`latest_read_ok == false`, `uptime_us > sample_mcu_us`, non-zero `imu_fault_count`), and recovery are COBS+CRC32 encoded and decoded
- **THEN** every frame encodes in `<= 256` bytes without interior `0x00` bytes and decodes losslessly, and `bbnav::mavlink` withholds `#31 ATTITUDE_QUATERNION` whenever IMU telemetry is `Unavailable` or stale

### Requirement: Companion trunk exclusive port lock, Stale TX buffer purge, and opt-in Gate-3 bench producer
`bbnav::trunk` SHALL treat `SerialStream::set_exclusive(true)` failure as a hard open error, purge queued OS serial TX bytes (`ClearBuffer::Output`) with a leading `0x00` COBS resync delimiter on `LinkHealthState::Stale` or write timeout, and keep default startup uncommanded (`tx_cmds == 0`) while supporting an opt-in `--bench-hold` `50 Hz` `HoldPosition` producer once `ClockSync` locks.

#### Scenario: Exclusive lock contention, Stale TX purge, and opt-in `--bench-hold` `P3 -> P4` failsafe
- **WHEN** a second `open_serial_trunk` opens a locked Unix tty/pty, a stalled link enters `LinkHealthState::Stale` before reconnecting, or `bbnav trunk` runs uncommanded vs with `--bench-hold` across a `> 200 ms` blackout
- **THEN** the second open returns `Err(TrunkError::...)`, `Stale` purges queued OS TX bytes and resynchronizes cleanly on reconnect, uncommanded `bbnav trunk` sends `tx_cmds == 0`, and `--bench-hold` enters disarmed `CompanionAutonomous` (`HoldPosition`) and increments `failsafe_count` across the blackout
