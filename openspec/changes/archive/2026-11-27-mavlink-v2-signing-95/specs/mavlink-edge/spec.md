## ADDED Requirements

### Requirement: Signed MAVLink v2 frame verification
`bbnav::mavlink` SHALL decode frames whose `incompat_flags` equal `MAVLINK_IFLAG_SIGNED` (`0x01`) with their 13-byte trailer (`link_id`, 48-bit little-endian timestamp in 10 µs units since 2015-01-01 UTC, 6-byte signature) and SHALL reject any other non-zero flags. A signature SHALL verify only when it equals the first 6 bytes of SHA-256 over `key || header || payload || CRC || link_id || timestamp` as received.

#### Scenario: Golden signature and single-bit tamper
- **WHEN** a signed frame built from a fixed key, header, payload, CRC, link ID and timestamp is checked against a signature computed by an independent SHA-256 implementation, and then any one covered bit or the key is changed
- **THEN** the golden frame verifies and every changed variant fails

### Requirement: Signed-frame replay stream table
A fixed table of 64 streams keyed by `(system_id, component_id, link_id)` SHALL accept a verified frame only when its timestamp exceeds its stream's last accepted one, or, for a new stream, is not more than 60 s behind the caller-supplied local signing time. A new stream SHALL be refused when the table is full. Only a verified, accepted frame SHALL change the table, and incoming timestamps SHALL never move local signing time.

#### Scenario: Replay rejection and forgeries that change no replay state
- **WHEN** a verified frame is replayed, a wrong-key frame with a far-future timestamp precedes a genuine frame timestamped between the last genuine frame and the forgery, a new stream's first frame is 61 s behind local time, and a 65th stream arrives at a full table
- **THEN** the replay is dropped, the forgery is dropped and the genuine frame is accepted, the 61 s-old first frame is dropped, and the 65th stream is refused while stream 1 still accepts its next frame

### Requirement: Signed network ingress
`EdgeIngress` SHALL include `NetworkSigned`, selectable only at construction for a network bind with a loaded key; a network bind without a key SHALL remain `UntrustedNetworkTelemetryOnly`. On `NetworkSigned`, a frame that is unsigned or fails verification, replay or table checks SHALL produce no outbound frame, no companion command and no state change. A verified frame SHALL be evaluated by the `LoopbackTrusted` rules, subject to the start-command clock bound.

#### Scenario: Unsigned and forged commands have no effect; signed commands match loopback
- **WHEN** a `NetworkSigned` adapter receives unsigned and wrong-key `ARM_DISARM` `1.0` and `0.0` and `DO_SET_MODE` Hold, then the same commands correctly signed
- **THEN** unsigned and wrong-key frames yield no frames and no command, and each signed command yields the ack result and staged mode a `LoopbackTrusted` adapter yields for it

### Requirement: Signed start-command clock bound
On `NetworkSigned`, a verified start command (`DO_SET_MODE` resolving to `TeleopVelocity` or `AutonomousVelocity`, any `#84 SET_POSITION_TARGET_LOCAL_NED`, `ARM_DISARM` `param1 = 1.0`) SHALL be dropped when its timestamp differs from local signing time by more than 5 s. Stop commands (`NAV_LOITER_UNLIM`, `DO_SET_MODE` resolving to `HoldPosition`, `ARM_DISARM` `param1 = 0.0`) and `#0 HEARTBEAT` SHALL NOT be subject to that bound.

#### Scenario: Start dropped and stop honoured at a 6 s clock offset
- **WHEN** correctly signed `DO_SET_MODE` Teleop, `#84` setpoint and `NAV_LOITER_UNLIM` frames arrive 6 s from local signing time, then a `DO_SET_MODE` Teleop arrives 4 s from it
- **THEN** the 6 s-off start commands are dropped with no reply, the 6 s-off `NAV_LOITER_UNLIM` stages `HoldPosition`, and the 4 s-off `DO_SET_MODE` is accepted

### Requirement: Signed outbound frames on NetworkSigned
On `NetworkSigned` every outbound frame SHALL carry `MAVLINK_IFLAG_SIGNED` and a trailer with the socket's link ID and a timestamp that is at least local signing time and greater than the previous outbound timestamp. Outbound frames on `LoopbackTrusted` and `UntrustedNetworkTelemetryOnly` SHALL stay unsigned.

#### Scenario: Outbound telemetry verifies with increasing timestamps
- **WHEN** a `NetworkSigned` adapter emits telemetry and command acks across repeated polls at a constant local signing time
- **THEN** every frame verifies with the key and the socket's link ID, and timestamps strictly increase

### Requirement: Local-only signing key provisioning
`bbnav::mavlink` SHALL load the 32-byte signing key only from a local file supplied at startup, SHALL refuse a file of any other length or whose Unix permissions grant group or other access, SHALL never accept a key over MAVLink (`SETUP_SIGNING` stays outside the allowlist), and SHALL never expose key bytes through `Debug`, `Display`, serialization, logs, the flight recorder, parameters or the `bbwire` trunk.

#### Scenario: Key file validation and redaction
- **WHEN** key files of 31, 32 and 33 bytes with modes `0o600` and `0o644` are loaded, the loaded key is formatted with `Debug`, and a `SETUP_SIGNING` frame is pushed into the parser
- **THEN** only the 32-byte `0o600` file loads, the `Debug` output contains no key byte, and the `SETUP_SIGNING` frame is rejected as unsupported

## MODIFIED Requirements

### Requirement: Bounded MavlinkStreamParser input, retained buffer, outcomes, and resynchronization work
`MavlinkStreamParser::push_bytes` SHALL accept at most `MAVLINK_STREAM_MAX_BATCH_BYTES` (`4096`) bytes per call, rejecting a larger input whole with one `Err(MavlinkError::BatchTooLarge { len, max })` and unchanged state; retain fewer than `280` bytes (one signed frame) between calls without growing its buffer; return at most one outcome per byte consumed; and resynchronize in linear work, decoding the same frames however a stream is split into accepted calls (error counts may differ).

#### Scenario: Magic-byte runs, fragmented frames, and oversized batches stay bounded and resynchronize
- **WHEN** a run of `N` `0xFD` bytes followed by a valid `#0 HEARTBEAT`, and separately a signed `#0 HEARTBEAT`, are pushed in chunks of 1 to `4096` bytes, and a `4097`-byte batch arrives between the halves of a split heartbeat
- **THEN** outcomes are `N − 1` `UnsupportedIncompatFlags(0xFD)`, one `UnsupportedIncompatFlags(9)`, then `Ok(heartbeat)` at every chunking, the signed heartbeat decodes with its trailer, the oversized batch yields only `BatchTooLarge { len: 4097, max: 4096 }` and the split heartbeat still decodes, and after every call the retained length is below `280`, capacity is unchanged, and compaction moves fewer than `280` bytes

#### Scenario: Exact-limit and noise batches stay bounded
- **WHEN** a full `4096`-byte batch is pushed alone, an exactly `4096`-byte zero-filled batch is pushed, and `[0x00, 0x00]` is pushed in one call vs two 1-byte calls
- **THEN** the zero-filled batch yields one `NonV2Magic(0)`, and `[0x00, 0x00]` yields one `NonV2Magic(0)` in one call and two across two calls
