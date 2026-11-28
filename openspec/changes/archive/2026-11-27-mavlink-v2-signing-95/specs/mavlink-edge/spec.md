## ADDED Requirements

### Requirement: Signed MAVLink v2 frame verification
`bbnav::mavlink` SHALL decode frames whose `incompat_flags` equal `MAVLINK_IFLAG_SIGNED` (`0x01`) with their 13-byte trailer (`link_id`, 48-bit LE timestamp in 10 µs since 2015-01-01 UTC, 6-byte signature) and SHALL reject any other non-zero flags. A signature SHALL verify only when it equals the first 6 bytes of SHA-256 over `key || header || payload || CRC || link_id || timestamp` as received. Only the decoder SHALL build a `ReceivedFrame`, and its message and trailer SHALL be read-only.

#### Scenario: Golden signature and single-bit tamper
- **WHEN** a signed frame built from a fixed key, header, payload, CRC, link ID and timestamp is checked against a signature computed by an independent SHA-256 implementation, and then any one covered bit or the key is changed
- **THEN** the golden frame verifies and every changed variant fails

### Requirement: Signed-frame replay stream table
A fixed table of 64 streams keyed by `(system_id, component_id, link_id)` SHALL accept a verified frame only when its timestamp exceeds its stream's last accepted one, or, for a new stream, is not more than 60 s behind the caller-supplied local signing time. A new stream SHALL be refused when the table is full. Only a frame that passes every check, including the start-command clock bound, SHALL change the table, and incoming timestamps SHALL never move local signing time.

#### Scenario: Replay rejection and forgeries that change no replay state
- **WHEN** a verified frame is replayed, a wrong-key frame with a far-future timestamp precedes a genuine frame timestamped between the last genuine frame and the forgery, a new stream's first frame is 61 s behind local time, and a 65th stream arrives at a full table
- **THEN** the replay is dropped, the forgery is dropped and the genuine frame is accepted, the 61 s-old first frame is dropped, and the 65th stream is refused while stream 1 still accepts its next frame

#### Scenario: A refused start changes no replay state
- **WHEN** a signed start 6 s ahead of local time is followed on the same stream by a signed hold timestamped below it, and with 63 streams in use a refused start on a 64th stream is followed by a hold on another new stream
- **THEN** both holds are accepted, and the table is full only after the second

### Requirement: Signed network ingress
`EdgeIngress` SHALL include `NetworkSigned`, set only at construction for a keyed network bind; a network bind without a key SHALL remain `UntrustedNetworkTelemetryOnly`. On `NetworkSigned`, a frame that is unsigned or fails verification, replay or table checks SHALL produce no outbound frame, no companion command and no state change. A verified frame SHALL be evaluated by the `LoopbackTrusted` rules, subject to the start-command clock bound, except that `MAV_CMD_USER_1` SHALL be denied.

#### Scenario: Unsigned and forged commands have no effect; signed commands match loopback
- **WHEN** a `NetworkSigned` adapter receives unsigned and wrong-key `ARM_DISARM` `1.0` and `0.0` and `DO_SET_MODE` Hold, then the same commands correctly signed
- **THEN** unsigned and wrong-key frames yield no frames and no command, and each signed command yields the ack result and staged mode a `LoopbackTrusted` adapter yields for it

#### Scenario: Signed fault injection is denied on the network
- **WHEN** a correctly signed `MAV_CMD_USER_1` reaches `NetworkSigned` and keyed `LoopbackTrusted` adapters on `LinkTier::SitlLocal`, and the same command reaches an unkeyed `LoopbackTrusted` adapter unsigned
- **THEN** only the loopback adapters yield a fault directive; `NetworkSigned` answers `MAV_RESULT_DENIED`

### Requirement: Keyed loopback verification
A `LoopbackTrusted` adapter MAY hold a verification key. With a key, unsigned frames SHALL take the `LoopbackTrusted` rules unchanged, a signed frame SHALL be accepted only when its signature and replay checks pass, and outbound frames SHALL stay unsigned. Without a key, a signed frame on loopback SHALL be dropped.

#### Scenario: Keyed loopback input and output
- **WHEN** a keyed loopback adapter receives an unsigned command, a correctly signed command, its replay and a wrong-key command, and encodes an outbound frame
- **THEN** the unsigned and correctly signed commands are accepted, the replay and the wrong-key command have no effect, and the outbound frame is unsigned

### Requirement: Signed start-command clock bound
On `NetworkSigned`, a verified start command (`DO_SET_MODE` resolving to `TeleopVelocity` or `AutonomousVelocity`, any `#84 SET_POSITION_TARGET_LOCAL_NED`, `ARM_DISARM` `param1 = 1.0`, and any other command not listed as a stop) SHALL be dropped when local signing time is unset (`0`) or differs from its timestamp by more than 5 s. Stop commands (`NAV_LOITER_UNLIM`, `DO_SET_MODE` resolving to `HoldPosition`, `ARM_DISARM` `param1 = 0.0`) and `#0 HEARTBEAT` SHALL NOT be subject to that bound.

#### Scenario: Start dropped and stop honoured at a 6 s clock offset
- **WHEN** correctly signed `DO_SET_MODE` Teleop, `#84` setpoint and `NAV_LOITER_UNLIM` frames arrive 6 s from local signing time, then a `DO_SET_MODE` Teleop arrives 4 s from it
- **THEN** the 6 s-off start commands are dropped with no reply, the 6 s-off `NAV_LOITER_UNLIM` stages `HoldPosition`, and the 4 s-off `DO_SET_MODE` is accepted

#### Scenario: Unset local clock allows holds only
- **WHEN** local signing time is unset and correctly signed `DO_SET_MODE` Teleop and `#84` frames timestamped `0` and `100`, then a signed `NAV_LOITER_UNLIM`, arrive
- **THEN** both start commands are dropped and the `NAV_LOITER_UNLIM` stages `HoldPosition`

### Requirement: Signed start watermark across companion restarts
On `NetworkSigned`, the adapter SHALL record the first local signing time in `1..=0xFFFF_FFFF_FFFF` that an inbound call (before any packet check) or outbound call supplies as its start watermark `W`, and SHALL drop a verified start timestamped at or before `W + 5 s`, or seen while no `W` is set, without changing replay state. Stops and `#0 HEARTBEAT` SHALL be honoured from the first frame. `W` SHALL be held in memory only.

#### Scenario: Restart boundary across sender clock skew
- **WHEN** a fresh adapter first reads `W`, then receives a signed start, `#84` setpoint and hold sent one tick before `W` by senders whose clocks run 5 s behind, in step with, and 5 s ahead of the companion, and later a fresh start from each stamped `W + 5 s + 1 tick`
- **THEN** every captured start and setpoint is dropped with no reply, every hold is accepted at once, and every fresh start is accepted

#### Scenario: Startup gate boundary
- **WHEN** after the watermark `W` a signed start stamped exactly `W + 5 s` arrives, then one stamped `W + 5 s + 1 tick`
- **THEN** the first is dropped with no reply and the second is accepted

#### Scenario: Watermark sampling
- **WHEN** an adapter's first inbound call carries an unsigned or forged frame, a later valid start past the startup gate is timestamped before its own call's local time, and another adapter first sees an out-of-range local time and then a corrected one
- **THEN** the valid start is accepted, the out-of-range time sets no watermark, and signed starts work after the corrected sample once past the startup gate

### Requirement: Signed outbound frames on NetworkSigned
On `NetworkSigned` every outbound frame SHALL carry `MAVLINK_IFLAG_SIGNED` and a trailer with the socket's link ID and a timestamp that is at least local signing time and greater than the previous outbound timestamp. When no such timestamp fits in 48 bits, encoding SHALL fail without emitting a frame or changing the previous timestamp. Outbound frames on `LoopbackTrusted` and `UntrustedNetworkTelemetryOnly` SHALL stay unsigned.

#### Scenario: Outbound telemetry verifies with increasing timestamps
- **WHEN** a `NetworkSigned` adapter emits telemetry and command acks across repeated polls at a constant local signing time
- **THEN** every frame verifies with the key and the socket's link ID, and timestamps strictly increase

#### Scenario: Outbound timestamp exhaustion
- **WHEN** a `NetworkSigned` adapter encodes at local signing time `0xFFFF_FFFF_FFFF`, encodes again, and a fresh adapter first encodes at `0x1_0000_0000_0000`
- **THEN** the first frame carries `0xFFFF_FFFF_FFFF`, the second and the out-of-range first encode fail, and the last timestamp stays `0xFFFF_FFFF_FFFF` and unset respectively

### Requirement: Local-only signing key provisioning
`bbnav::mavlink` SHALL load the 32-byte signing key only from a local file supplied at startup, SHALL refuse a file of any other length or whose Unix permissions grant group or other access, SHALL never accept a key over MAVLink (`SETUP_SIGNING` stays outside the allowlist), and SHALL never expose key bytes through `Debug`, `Display`, serialization, logs, the flight recorder, parameters or the `bbwire` trunk.

#### Scenario: Key file validation and redaction
- **WHEN** key files of 31, 32 and 33 bytes with modes `0o600` and `0o644` are loaded, the loaded key is formatted with `Debug`, and a `SETUP_SIGNING` frame is pushed into the parser
- **THEN** only the 32-byte `0o600` file loads, the `Debug` output contains no key byte, and the `SETUP_SIGNING` frame is rejected as unsupported

## MODIFIED Requirements

### Requirement: Bounded MavlinkStreamParser input, retained buffer, outcomes, and resynchronization work
`MavlinkStreamParser::push_bytes` and `push_received` SHALL accept at most `MAVLINK_STREAM_MAX_BATCH_BYTES` (`4096`) bytes per call, rejecting a larger input whole with one `Err(MavlinkError::BatchTooLarge { len, max })` and unchanged state; retain fewer than `280` bytes between calls without growing the buffer; return at most one outcome per byte consumed; and resynchronize in linear work, decoding the same frames however a stream is split (error counts may differ).

#### Scenario: Magic-byte runs, fragmented frames, and oversized batches stay bounded and resynchronize
- **WHEN** a run of `N` `0xFD` bytes followed by a valid `#0 HEARTBEAT`, and separately a signed `#0 HEARTBEAT` via `push_received`, are pushed in chunks of 1 to `4096` bytes, and a `4097`-byte batch arrives between the halves of a split heartbeat
- **THEN** outcomes are `N − 1` `UnsupportedIncompatFlags(0xFD)`, one `UnsupportedIncompatFlags(9)`, then `Ok(heartbeat)` at every chunking, the signed heartbeat decodes with its trailer, the oversized batch yields only `BatchTooLarge`, the split heartbeat decodes, and retained bytes, capacity and compaction stay within bounds

#### Scenario: Exact-limit and noise batches stay bounded
- **WHEN** a full `4096`-byte batch is pushed alone, an exactly `4096`-byte zero-filled batch is pushed, and `[0x00, 0x00]` is pushed in one call vs two 1-byte calls
- **THEN** the zero-filled batch yields one `NonV2Magic(0)`, and `[0x00, 0x00]` yields one `NonV2Magic(0)` in one call and two across two calls

### Requirement: Loopback-default MAVLink UDP bind policy
`bbnav::mavlink` SHALL resolve the MAVLink UDP bind from a literal IP socket address and a network override, never resolving hostnames. Only `127.0.0.0/8` and `::1` resolve to `EdgeIngress::LoopbackTrusted`. Every other address is a network bind. A network bind SHALL fail with a typed error without the override. With the override, keyless `resolve` SHALL yield `EdgeIngress::UntrustedNetworkTelemetryOnly` and keyed `resolve_signed` `EdgeIngress::NetworkSigned`, each with a startup warning.

#### Scenario: Address classification and off-host reachability of the default bind
- **WHEN** the keyless and keyed resolvers are given loopback, unspecified, LAN, IPv4-mapped and hostname addresses with and without the override, and a default-policy socket is sent a datagram at a non-loopback host address that a positive control shows delivering
- **THEN** only `127.0.0.0/8` and `::1` resolve trusted without a warning, other addresses fail without the override and resolve untrusted (keyless) or `NetworkSigned` (keyed) with a warning when it is given, hostnames fail as non-literal, and the default-policy socket receives nothing

### Requirement: Bind-derived EdgeIngress fixed at construction
`MavlinkEdgeAdapter` SHALL take its `EdgeIngress` only at construction, with no implicit default and no runtime setter. The bind helper SHALL re-check the bound socket's local address against the resolved trust, so that trust follows the bound address and no peer can claim it.

#### Scenario: Commands from a resolved network bind are denied end to end
- **WHEN** an adapter built from a keyless resolved network bind receives `MAV_CMD_COMPONENT_ARM_DISARM` with `param1` `1.0` and `0.0`, mode-switch commands and `#84` setpoints
- **THEN** every command is answered `MAV_RESULT_DENIED`, no companion command is staged, and no setpoint is applied
