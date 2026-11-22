# crsf-mux Specification

## Purpose
Defines the deterministic, zero-allocation 420,000-baud CRSF streaming packet parser, 16-channel 11-bit RC unpacking, return telemetry packing (`bbcrsf`), and stateful 1 kHz 4-state `CommandMux` safety arbitration (`bbcore`).
## Requirements
### Requirement: Zero-allocation CRSF streaming decode, channel unpacking, and telemetry encoding
The `bbcrsf` crate SHALL parse arbitrary byte streams addressed to standard CRSF destinations (`0x00` broadcast, `0xC8`, `0xEA`, `0xEC`, `0xEE`) into validated CRSF packets (`RC_CHANNELS_PACKED` `0x16` and `LINK_STATISTICS` `0x14`) using DVB-S2 CRC-8 (`0xD5`) over the full declared frame length, decode the known payload prefix when future extension bytes follow inside a CRC-valid frame while rejecting truncated payloads, recover via single-byte sliding resynchronization on framing or checksum errors, unpack 16x 11-bit channel ticks (`172..=1811`, center `992`) with clamped normalized `f32` helpers, and encode return telemetry frames (`BATTERY_SENSOR` `0x08`, `GPS` `0x02`, `FLIGHT_MODE` `0x21`) into caller-owned buffers with zero heap allocation.

#### Scenario: Golden-vector 11-bit RC channel decode and normalization
- **WHEN** a valid `RC_CHANNELS_PACKED` (`0x16`) packet addressed to `0xC8` or broadcast `0x00` (with or without trailing extension bytes inside its declared CRC-valid length) carrying boundary ticks `172`, `992`, and `1811` is decoded via `decode_packet` or fed byte-by-byte into `CrsfParser`
- **THEN** the parser emits all 16 channel ticks intact and maps `172 -> -1.0` (`0.0` unipolar), `992 -> 0.0` (`0.5` unipolar), and `1811 -> +1.0` (`1.0` unipolar) within `1e-5`

#### Scenario: Corrupted CRC-8 rejection and sliding mid-stream resynchronization
- **WHEN** corrupted bytes (including a false `0xC8` sync byte) immediately precede a valid CRSF packet in the byte stream
- **THEN** the parser rejects the corrupted candidate via DVB-S2 CRC-8 (`0xD5`) and recovers the immediately following valid packet without dropping it

#### Scenario: Return telemetry frame encoding matches wire layout and CRC-8
- **WHEN** `BATTERY_SENSOR` (`0x08`), `GPS` (`0x02`), or `FLIGHT_MODE` (`0x21`) telemetry structs are encoded into caller-supplied slices
- **THEN** each encoded packet carries the exact big-endian / NUL-terminated CRSF payload layout and valid trailing DVB-S2 CRC-8 checksum

### Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
The `bbcore` `CommandMux` SHALL arbitrate control authority deterministically at 1 kHz in strict priority order (`DirectCrsfOverride` > `CompanionTeleop` > `CompanionAutonomous` > `McuFailsafe`), enforce a pre-arm disarmed + idle-throttle (`<= 0.05`) safety latch before arming, clear both the arm and pre-arm latches whenever an effective `CompanionMode::Disarmed` takes effect, enforce a `150_000 us` CRSF freshness timeout, enforce a `200_000 us` companion heartbeat failsafe timeout, and clamp `TeleopVelocity` commands older than `300_000 us` to zero velocity while the companion heartbeat remains fresh.

#### Scenario: Hardware CRSF override preempts companion and expires after 150 ms
- **WHEN** a CRSF frame with `link_quality > 0` and `override_switch_active == true` is `<= 150_000 us` old alongside a fresh companion command, and subsequently ages to `150_001 us`
- **THEN** `CommandMux` selects `DirectCrsfOverride` at `150_000 us` and drops out of `DirectCrsfOverride` at `150_001 us`

#### Scenario: Companion heartbeat 200 ms failsafe and 300 ms teleop zero-velocity deadman
- **WHEN** companion heartbeat age is `<= 200_000 us` while a `TeleopVelocity` command ages from `300_000 us` to `300_001 us`, and subsequently the companion heartbeat ages to `200_001 us`
- **THEN** `CommandMux` passes the commanded velocity at `300_000 us`, clamps `TeleopVelocity` to zero velocity under `CompanionTeleop` at `300_001 us`, and transitions to `McuFailsafe` (`HoldPosition`) once companion heartbeat age reaches `200_001 us`

#### Scenario: Pre-arm latch blocks hot-switch, raised-throttle, or post-companion-disarm re-arming
- **WHEN** `CommandMux` boots, reconnects, or exits an effective `CompanionMode::Disarmed` (including via companion heartbeat expiry) with `arm_switch_active == true` or `throttle_norm > 0.05`
- **THEN** `armed` remains `false` until at least one fresh CRSF update is observed with `arm_switch_active == false` and `throttle_norm <= 0.05` followed by `arm_switch_active == true` at idle throttle

### Requirement: Non-finite setpoint rejection and disarmed zero-output safety invariant
`CommandMux` and `arbitrate_authority` SHALL reject any `CrsfInput` or `CompanionCommand` carrying non-finite (`NaN` or `±Inf`) floating-point setpoints, treating non-finite `CrsfInput` axes as an invalid RC frame (disarming and clearing the pre-arm latch) and routing non-finite `CompanionMode` velocity/yaw-rate commands to `ControlAuthority::McuFailsafe` (`CompanionMode::HoldPosition`), and `MuxOutput` SHALL expose a sanitized actuator/velocity envelope whose outputs are strictly finite and identically `0.0` whenever `armed == false` or `mode == CompanionMode::Disarmed`.

#### Scenario: Non-finite companion velocity command trips immediate McuFailsafe
- **WHEN** `CommandMux` receives a fresh `CompanionCommand` whose `TeleopVelocity` or `AutonomousVelocity` carries `NaN`, `+Inf`, or `-Inf` on any axis while no CRSF override is active
- **THEN** `CommandMux::step` rejects the command into `ControlAuthority::McuFailsafe` (`CompanionMode::HoldPosition`), increments `to_mcu_failsafe`, and emits zero non-finite values in its safe output envelope

#### Scenario: Disarmed state and authority transitions emit strictly finite zeroed outputs
- **WHEN** `CommandMux` steps across any authority transition (`DirectCrsfOverride`, `CompanionTeleop`, `CompanionAutonomous`, `McuFailsafe`) while `armed == false` or `mode == CompanionMode::Disarmed`
- **THEN** every axis of the sanitized output envelope is finite and equal to `0.0` with no uncommanded stick or velocity pulse
