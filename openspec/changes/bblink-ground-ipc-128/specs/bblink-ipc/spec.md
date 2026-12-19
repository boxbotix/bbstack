## ADDED Requirements

### Requirement: Single-sourced permissive Reticulum ownership in bblink
`crates/bblink` SHALL own all Reticulum (`RNS`) framing, `Ed25519`/`X25519` identities, link/ratchet state, and radio drivers (`UDPInterface` on `:4242` Wi-Fi/`925 MHz` HaLow; `RNodeInterface` on `/dev/ttyACM*` US915 LoRa) using only `PROVENANCE.md`-permitted Apache-2.0/MIT sources (`Reticulum-rs` MIT + clean-room `RNodeInterface`). `bbops`, `bbnav`, and `#![no_std]` crates SHALL NOT depend on RNS; `bblink` SHALL NOT host `semengine`, NATS, CoT XML, `ardupilotmega`, or RTP/H.265 video (`:5600`).

#### Scenario: Ground node shares one RNode serial handle while standalone bbops stays RNS-free
- **WHEN** `bblink` owns `/dev/ttyACM*` RNode and `:4242` HaLow alongside `bbops`, and separately `bbops` runs on bench, `bbsim` SITL, or IP-only TOC without `bblink`
- **THEN** only `bblink` opens `/dev/ttyACM*` and holds RNS keys, `bbops` consumes UXS and peer COP frames solely via optional local IPC, and standalone `bbops` runs with zero build or runtime dependency on `bblink`

### Requirement: Disabled-by-default loopback ground IPC transport
The `bblink <-> bbops` local IPC server SHALL remain disabled by default unless explicitly configured via `--ground-ipc <unix_socket_path>` (`AF_UNIX` `SOCK_STREAM`, mode `0600`) or `--ground-ipc-tcp <ip:port>` restricted strictly to literal loopback addresses (`127.0.0.0/8` or `::1`). Non-loopback TCP binds and hostnames SHALL fail closed at startup without listening, and standalone `bbops` SHALL require zero dependency on `bblink`.

#### Scenario: Unconfigured default opens no socket and non-loopback TCP fails closed
- **WHEN** `bblink` starts without a ground-IPC flag, starts with `--ground-ipc-tcp 0.0.0.0:4243` or a hostname, or starts with `--ground-ipc /run/user/1000/bblink.sock`
- **THEN** unconfigured startup opens no ground socket, non-loopback or hostname TCP binds exit with a typed bind error before listening, and the configured Unix socket is created with `0600` permissions

### Requirement: Bounded binary ground IPC envelope framing
Every IPC frame SHALL use a fixed little-endian binary envelope: `[magic: 0xBB, 0x4C][version: u8 = 1][channel: u8][msg_type: u8][flags: u8][payload_len: u16 LE][payload][crc32c: u32 LE]` (Castagnoli `CRC-32C` over header + payload), bounded to `payload_len <= 4096` bytes (`4108 B` total ceiling). Frames failing magic, version, length ceiling, channel, or `CRC-32C` checks SHALL be rejected and tear down the session without panicking or unbounded allocation.

#### Scenario: Valid binary frames round-trip and malformed or oversized frames tear down safely
- **WHEN** valid Channel 0, Channel 1, and Control envelopes up to `4096 B` payload are exchanged, and then frames with bad magic, unsupported version, corrupted `CRC-32C`, unknown channel, or `payload_len > 4096` arrive
- **THEN** valid frames decode bit-exact across Rust and Go codecs while every malformed or oversized frame returns a typed framing error and closes the socket without mutating queues

### Requirement: Mandatory mutual Ed25519 identity handshake and peer table
Before any Channel 0 or Channel 1 frame flows, `bblink` and `bbops` SHALL complete a 4-step mutual `Ed25519` challenge-response (`Hello -> Challenge -> Auth -> Ready`) with 32-byte nonces within `2_000 ms`, pinning the client pubkey to a `0600` allowlist and emitting `PeerTableUpdate` (`destination_hash: [u8; 16] <-> (sysid: u8, VehicleDomain, LinkTier)`) plus `LinkStateUpdate`. Premature C2 frames, bad signatures, unknown keys, or timeout SHALL close the connection fail-closed.

#### Scenario: Mutual Ed25519 authentication gates session activation and blocks unauthenticated C2
- **WHEN** an allowlisted client signs `b"bblink-ipc-v1-cli" || server_nonce || client_nonce || server_pubkey` after verifying `b"bblink-ipc-v1-srv" || client_nonce || server_nonce || client_pubkey`, versus an unallowlisted key, forged signature, pre-`Ready` Channel 0 command, or `> 2_000 ms` stall
- **THEN** only the authenticated session receives `Ready`, `PeerTableUpdate`, and `LinkStateUpdate`, while every unallowlisted, forged, premature, or timed-out peer closes immediately with zero commands forwarded

### Requirement: Channel 0 (uxs) vs Channel 1 (cop-sync) starvation firewall
The IPC seam SHALL multiplex Channel 0 (`0x00`, `uxs`, P0 highest priority: vehicle telemetry, `10-30 Hz` HaLow `TeleopVelocity` with depth-1 latest-wins overwrite and `300 ms` deadman, and `1 Hz` discrete supervisory C2 with depth-8 FIFO per vehicle) ahead of Channel 1 (`0x01`, `cop-sync`, opaque `P1` chat/pins/watermarks and `P2` responder PLI). The TX scheduler SHALL drain all ready Channel 0 frames before any Channel 1 frame and never bypass `bbnav`/`CommandMux` arming or failsafe gates.

#### Scenario: Channel 0 C2 and teleop strictly preempt saturated Channel 1 queues
- **WHEN** Channel 1 is continuously flooded with `P1` and `P2` envelopes while `20 Hz` HaLow `TeleopVelocity` and `1 Hz` discrete supervisory commands (`Arm`, `Disarm`, `Hold`, `RTL`, `NudgeHeading`, `SetCruiseSpeed`, `Stand`, `Walk`, `CrouchSafe` / `BellyFlopPerch`) arrive on Channel 0
- **THEN** every TX opportunity drains Channel 0 first, stale `TeleopVelocity` frames overwrite in place (depth 1) preserving the `300 ms` deadman, discrete C2 drains in FIFO order (depth 8), and vehicle safety gates remain enforced in `bbnav`/`CommandMux`

### Requirement: Link-tier backpressure state machine and LoRa PLI suppression
`bblink` SHALL track per-interface link state (`Normal`, `Degraded`, `SupervisoryOnly`, `Disconnected`) and emit `LinkStateUpdate` (`link_tier`, `state`, `ch1_budget_bps`, `ch1_queue_pct`, `ch1_pli_suppressed`, `ch1_dropped_p1`, `ch1_dropped_p2`, `active_tx_mdu`) on every transition and at `1 Hz`. On `LinkTier::MeshSupervisory` (US915 LoRa) cutover, `bblink` SHALL set `ch1_pli_suppressed = true`, drop queued/inbound `P2` PLI, reject `TeleopVelocity`, and reserve `>= 75%` airtime for Channel 0.

#### Scenario: LoRa cutover suppresses bulk PLI unilaterally and preserves 1 Hz supervisory C2
- **WHEN** the active radio cuts over from `MeshHighRate` (Wi-Fi/HaLow) to `MeshSupervisory` (US915 LoRa) while `bbops` continues emitting `P2` responder PLI, `P1` `cop-sync`, `TeleopVelocity`, and `1 Hz` supervisory C2
- **THEN** `bblink` immediately emits `LinkStateUpdate` with `SupervisoryOnly` and `ch1_pli_suppressed = true`, drops queued and inbound `P2` PLI with incremented `ch1_dropped_p2`, rejects `TeleopVelocity`, caps `P1` to `<= 25%` airtime, and delivers `1 Hz` Channel 0 C2/health without starvation

### Requirement: 500 B RNS MTU-aware fragmentation and bounded drop rules
Outbound RNS packets SHALL obey the `500 B` MTU (`383 B` `ENCRYPTED_MDU`, `431 B` `LINK_MDU`). Channel 0 (`uxs`) SHALL NEVER fragment and SHALL reject payloads `> 383 B`. On `MeshHighRate`, Channel 1 payloads `<= 4096 B` MAY split into `<= 368 B` chunks with a `15 B` header (`<= 383 B` total), capped at `4` concurrent reassemblies (`<= 64 KiB` RAM, `10_000 ms` expiry). On `MeshSupervisory`, fragmentation SHALL stay off (`> 368 B` dropped), dropping `P2` before oldest `P1`.

#### Scenario: Oversized Channel 0 rejected and HaLow Channel 1 fragments within 383 B
- **WHEN** an IPC client sends a `384 B` Channel 0 frame, a `1500 B` Channel 1 `P1` envelope on `MeshHighRate`, and `5` simultaneous incomplete `cop-sync` fragment streams
- **THEN** the `384 B` Channel 0 frame is rejected unfragmented, the `1500 B` `P1` envelope splits into `5` fragments each `<= 383 B` (`15 B` header: `frag_msg_id`, `frag_idx`, `frag_total`, `sub_prio`, `total_len`, `crc32c`, `reserved`) and reassembles bit-exact or expires at `10_000 ms`, and the `5th` incomplete stream is rejected by the `4`-slot cap

#### Scenario: LoRa blocks multi-packet bursts and drops P2 before P1
- **WHEN** `bblink` runs on `LinkTier::MeshSupervisory` (US915 LoRa) and receives a `500 B` Channel 1 `P1` envelope alongside queued `P2` and `P1` frames under queue pressure
- **THEN** the `500 B` `P1` envelope is dropped without fragmenting, `P2` frames always drop before oldest `P1`, and Channel 0 remains unaffected
