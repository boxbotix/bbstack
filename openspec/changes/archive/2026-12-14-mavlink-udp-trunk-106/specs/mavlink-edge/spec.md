## ADDED Requirements

### Requirement: Live DirectBench MAVLink v2 UDP edge and initial peer on bbnav trunk
`bbnav trunk` SHALL run the shared MAVLink v2 UDP edge loop at `LinkTier::DirectBench` via `--mavlink-udp <ip:port>`, `--mavlink-allow-network-bind`, and `--mavlink-peer <ip:port>`, enforcing the `#41` keyless bind policy and stderr warning. An explicit `--mavlink-peer` SHALL receive outbound telemetry without waiting for inbound traffic and SHALL stay pinned against unauthenticated LAN redirection on `UntrustedNetworkTelemetryOnly` (replies still go to each sender).

#### Scenario: Unsigned LAN DirectBench streams telemetry to `--mavlink-peer`, denies commands without hijacking telemetry, and bursts transitions
- **WHEN** `bbnav trunk` runs over `tokio::io::duplex` against `McuTrunkEndpoint` on a non-loopback `--mavlink-udp` with `--mavlink-allow-network-bind` and a passive `--mavlink-peer`, another socket sends `#76` and `#84`, and the MCU switches to `DirectCrsfOverride` then goes silent past `200_000 us`
- **THEN** `--mavlink-peer` receives `0xB1` `#0 HEARTBEAT` (`DirectBench`) and `#1 SYS_STATUS` with `#31`/`#32`/`#33` withheld, the second socket receives `MAV_RESULT_DENIED` with zero commands reaching the MCU while telemetry stays pinned, and both transitions burst `#0` + `#253`

### Requirement: Trunk MAVLink CLI validation and pre-EKF DirectBench inputs
Before opening serial or creating `--mcap-out`, `bbnav trunk` SHALL reject invalid bind/peer flags, `--bench-hold` with `--mavlink-udp`, and `--sysid 255` with `--mavlink-udp`. Pre-EKF `DirectBench` SHALL pass unavailable attitude, load, and ground contact, no poses, and `crsf_link_healthy` only when `active_authority == DirectCrsfOverride`.

#### Scenario: Trunk MAVLink CLI validation and bind-failure safety before recording
- **WHEN** `parse_trunk_args` / `TrunkConfig::validate` receives an unallowed network bind, orphan `--mavlink-peer`/`--mavlink-allow-network-bind`, invalid `--mavlink-peer` (port `0`, unspecified, multicast, broadcast, family mismatch, or non-loopback on loopback bind), `--bench-hold` with `--mavlink-udp`, or `--sysid 255` with `--mavlink-udp`, and `run_trunk_session` hits an occupied UDP port with `--mcap-out`
- **THEN** every invalid configuration fails validation before opening any serial port, and the occupied UDP bind fails `run_trunk_session` without creating a partial `.mcap` file so the path can be retried

### Requirement: DirectBench current-boot domain and guarded-write epoch gating
`DirectBench` SHALL accept and refresh commands only from a current-boot `Loaded` known-domain observation, tagging each staged command with `boot_session_epoch`. The trunk writer SHALL check that epoch under the core lock before encoding and at each nonblocking guarded write poll (never across an `await`), abandoning remaining bytes and resynchronizing framing after a partial write while continuing the trunk and preserving same-boot recovery; OS-submitted bytes cannot be recalled.

#### Scenario: Loopback DirectBench gates commands to current-boot Loaded domain and enforces teleop deadman
- **WHEN** loopback `bbnav trunk` runs over `tokio::io::duplex` against `McuTrunkEndpoint` + `CommandMux`, receives `DO_SET_MODE` before `Loaded` telemetry, then after `Loaded` `Rover` telemetry receives `MAV_CMD_USER_1`, `ARM_DISARM`, `BODY_NED` `#84`, `DO_SET_MODE` Hold, and `LOCAL_NED` `#84` velocity setpoints stopping past `300_000 us`
- **THEN** pre-telemetry `DO_SET_MODE`, `MAV_CMD_USER_1`, `ARM_DISARM`, and `BODY_NED` `#84` are denied/dropped with zero staged change, and post-`Loaded` Hold and `LOCAL_NED` `#84` drive `CommandMux` into `CompanionAutonomous` and `CompanionTeleop` and clamp velocity to zero by `300 ms`

#### Scenario: Pre-tick MCU reboot and clock relock never replays an old staged Hold while same-boot recovery works
- **WHEN** loopback `DirectBench` has a staged `HoldPosition` on a `Loaded` boot, survives a same-boot clock loss and relock, and then the MCU reboots (`HelloFrame.session_nonce` change) and relocks `ClockSync` before the next edge tick with old telemetry still queued
- **THEN** same-boot clock recovery preserves `CompanionAutonomous`, while across the pre-tick reboot and relock the mismatched `boot_session_epoch` is rejected under the trunk lock so zero old commands reach the new `McuTrunkEndpoint` or retake authority until a fresh command arrives after current-boot confirmation

#### Scenario: Encoded boot-tagged Hold blocked in TX is abandoned on reboot without stalling the trunk
- **WHEN** a boot-tagged `HoldPosition` passes the pre-encode check and blocks in guarded TX before its first byte, the reader observes a changed `HelloFrame.session_nonce` while TX stays blocked, TX is then released before write timeout, and a fresh current-boot command is later issued after confirmation
- **THEN** the guarded write detects the `boot_session_epoch` mismatch under the core lock on write poll, abandons the old `HoldPosition` (resynchronizing framing if partially written), delivers zero old `HoldPosition` frames to the new `McuTrunkEndpoint`, keeps the trunk running, and delivers the subsequent fresh command
