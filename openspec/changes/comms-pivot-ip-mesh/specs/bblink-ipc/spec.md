## REMOVED Requirements

### Requirement: Single-sourced permissive Reticulum ownership in bblink
**Reason**: Owner decision 2026-12-21 (PR `#207` `#issuecomment-7917019374`): MVP comms is an IP mesh on the node router; Reticulum (`RNS`) and the LoRa `RNodeInterface` leave `bbstack`.
**Migration**: Replaced by `Authenticated IP/UDP C2 transport ownership in bblink` below.

### Requirement: Normative IPC wire table — Channel 1 CopEnvelope (ch=0x01, type=0x01)
**Reason**: Channel 1 existed because one process had to own the RNode serial handle and the single `RNS` stack. On an IP mesh `bbops` peers reach each other directly.
**Migration**: `bbops` carries peer COP sync over the mesh IP network itself; `bblink` rejects `ch=0x01` as an unknown channel.

### Requirement: Individually unique static vehicle routes and explicit COP peers
**Reason**: COP peer allowlists and the `[0;16]` COP key leave with Channel 1.
**Migration**: Replaced by `Individually unique static vehicle routes` below.

### Requirement: Writer bulk backlog bound and non-blocking UDS bulk drain
**Reason**: No bulk class remains on the IPC stream once Channel 1 is removed.
**Migration**: None; `bbops` writes only `ch=0x00` and `ch=0xFF` frames.

### Requirement: Bounded P1/P2 queues with silent COP eviction
**Reason**: `P1`/`P2` COP queues leave with Channel 1.
**Migration**: None.

### Requirement: Reserved P0 service admission across shared radios
**Reason**: `bblink` no longer admits bulk traffic, and the `1 Hz` LoRa reservation has no radio. Video and peer sync on the mesh were never governed by `bblink`.
**Migration**: Protecting C2 latency from other mesh traffic is router queueing configuration, to be measured in the `#168` bench record.

### Requirement: Full per-key initial LinkState snapshot and two-sided COP suppression
**Reason**: The `[0;16]` COP key, `pli_suppressed`, and LoRa cutover suppression leave with Channel 1 and LoRa.
**Migration**: Replaced by `Full per-vehicle initial LinkState snapshot` below.

### Requirement: Distinct RF kind bytes and HaLow 370 B restart-safe fragmentation
**Reason**: Fragmentation existed to carry `4096 B` COP objects inside the `500 B` `RNS` MTU.
**Migration**: The `383 B` inner-frame cap moves into `Authenticated IP/UDP C2 transport ownership in bblink` (one datagram per inner frame, envelope overhead excluded); nothing is fragmented.

### Requirement: Restart-safe sender+ID reassembly, session invalidation, and cutover discard
**Reason**: Nothing is fragmented, so nothing is reassembled.
**Migration**: None.

## MODIFIED Requirements

### Requirement: Optional 0600 Unix stream socket and 6-byte LE header
The `bblink <-> bbops` IPC server SHALL stay off by default unless `--ground-ipc <path>` is set, opening one `0600` `AF_UNIX` `SOCK_STREAM` socket with no TCP listener, magic, or CRC. Frames SHALL use a 6-byte LE header `[version:u8=1][channel:u8][msg_type:u8][flags:u8=0x00][payload_len:u16<=281]` (`ch`: `0x00=uxs`, `0xFF=control`). IPC metadata is excluded from RF limits; structural errors close the stream.

#### Scenario: Unconfigured socket stays closed and structural framing errors tear down the stream
- **WHEN** `bblink` starts without `--ground-ipc`, or an active stream receives an unknown version, channel (including the retired `0x01`), message type, nonzero flag bit, wrong direction, length mismatch, or `payload_len > 281`
- **THEN** unconfigured `bblink` opens no socket, and every structural framing error closes the stream immediately without mutating queues

### Requirement: Normative IPC wire table — Control status and CmdReject (ch=0xFF, 0x05..0x06)
Control status payloads (`flags=0x00`, `bblink->bbops`, LE) SHALL match:
- `0x05 LinkState` (`17 B`): `dest_hash[16]` (nonzero vehicle route), `link_tier:u8` (`2=MeshHighRate`, `0xFF=Unavail`; no other value is emitted)
- `0x06 CmdReject` (`4 B`): `sysid:u8` (raw incoming `0..=255`), `rejected_type:u8` (`0x02|0x03`), `rejected_cmd:u8` (`0x00` for `0x02`; raw incoming `cmd` `0..=255` for `0x03`, including unknown tags), `reason:u8` (`1..=6`)

#### Scenario: LinkState and CmdReject layouts round-trip identically across Rust and Go
- **WHEN** Rust `bblink` and Go `bbops` encode and decode `LinkState (17 B)` with `link_tier` `2` and `0xFF`, and `CmdReject (4 B)`, with `flags = 0x00`
- **THEN** both frames round-trip bit-exact across Rust and Go, `bblink` never emits `link_tier = 3` or a zero `dest_hash`, and any length or direction mismatch closes the stream

#### Scenario: Literal CmdReject payloads cover unknown supervisory tags, bad params, velocity, and subsequent valid frames
- **WHEN** mapped `sysid=1` receives `SupervisoryCmd` with `cmd` `0`, `7`, `255` (`param=0.0`), `Arm` (`cmd=1`, `param=1.0`), `TeleopVelocity` with `vx=NaN`, and unmapped `sysid=0` `cmd=7`, followed by a valid `Hold` on the same stream
- **THEN** `bblink` emits literal 4-byte `CmdReject` payloads `01 03 00 03`, `01 03 07 03`, `01 03 ff 03`, `01 03 01 03`, `01 02 00 03`, and `00 03 07 06` keeping the stream open, and accepts the next valid `Hold`

### Requirement: Two-sided Ed25519 identity handshake
Before any `ch=0x00` frame flows, `bbops` SHALL check `Challenge.server_pubkey` against its configured `bblink` key and verify `server_sig` over `b"bblink-ipc-v1-srv"||c_nonce||s_nonce||c_pub`, and `bblink` SHALL check `Hello.client_pubkey` against its authorized `bbops` key and verify `client_sig` over `b"bblink-ipc-v1-cli"||s_nonce||c_nonce||s_pub` within `2_000 ms`. Unknown keys, bad proofs, timeouts, and premature data SHALL close the stream.

#### Scenario: Mutual key verification gates Ready and rejects unknown keys or premature data
- **WHEN** configured `bbops` and `bblink` keys complete `Hello -> Challenge -> Auth -> Ready` versus either unknown key, bad signature, premature Channel 0 frame, or `> 2_000 ms` stall
- **THEN** only the mutually verified session enters `Ready`, while every unknown key, bad proof, timeout, or premature frame closes the stream with zero state mutation

### Requirement: Creation-time monotonic deadlines and total RF lifetime conversion
Expiry for `TeleopVelocity` (`<=300_000 us`) and `SupervisoryCmd` (`<=2_000_000 us`) SHALL start at creation on host `CLOCK_MONOTONIC` (`0 < deadline - created`). `bblink` SHALL reject `created_mono_us > read_mono_us`; at RF dispatch drop expired commands, set `remaining_ttl_ms = floor((deadline_mono_us - tx_now_us) / 1000)`, and drop zero without transmitting. Velocity SHALL be rejected while the vehicle link is `Unavailable` and dropped if `created_mono_us < last_high_rate_entry_mono_us`.

#### Scenario: Total deadline flooring, future creation rejection, and delayed pre-recovery discard
- **WHEN** either command carries `created_mono_us > read_mono_us`, dispatches with `999 us` vs `1000 us` remaining, or a `TeleopVelocity` sits behind `350 ms` delay or unread across `MeshHighRate -> Unavailable -> MeshHighRate`
- **THEN** future creation timestamps emit `CmdReject(reason=4)` keeping the stream open, `999 us` floors to `0` and drops without transmitting, `1000 us` encodes `remaining_ttl_ms = 1`, and expired or pre-recovery velocity is discarded before RF dispatch

### Requirement: Single-slot stop cancellation and observable CmdReject refusal
Per vehicle, `TeleopVelocity` (latest-wins) and `SupervisoryCmd` SHALL each have depth `1`. `Disarm`/`Hold` cancels pending non-stop cmds (including `Arm`), `Disarm` replaces `Hold`, and identical stops refresh in place. `Hold` behind `Disarm`, non-stop behind stop (`reason=2`), full non-stop overflow (`1`), invalid fields (`3`), expired/future (`4`), velocity while `Unavailable` (`5`), and unmapped `sysid` (`6`) SHALL keep the stream open and emit `0x06 CmdReject`.

#### Scenario: Observable CmdReject for slot collisions while preserving Disarm-replaces-Arm
- **WHEN** `Disarm` arrives behind `Arm` or `Hold`, `Hold` arrives behind `Disarm`, `NudgeHeading` arrives behind `Hold` or `RTL`, valid `TeleopVelocity` overwrites a full velocity slot, or `TeleopVelocity` arrives while the vehicle link is `Unavailable`
- **THEN** `Disarm` replaces `Arm`/`Hold` with no displaced `Arm`, `Hold` behind `Disarm` and non-stop behind `Hold`/`RTL` leave the slot intact and emit `0x06 CmdReject` on the open stream, valid velocity overwrites cleanly, and velocity while `Unavailable` emits `CmdReject(reason=5)`

## ADDED Requirements

### Requirement: Authenticated IP/UDP C2 transport ownership in bblink
`crates/bblink` SHALL carry cross-node vehicle C2 and `UxsTelemetry` as authenticated plain UDP over the node mesh router's IP interface: one datagram per inner RF frame of at most `383 B` (envelope bytes excluded), never fragmented. `bblink` SHALL NOT implement Reticulum (`RNS`), an `RNodeInterface`, or a LoRa driver, nor host `semengine`, NATS, CoT XML, `ardupilotmega`, RTP video, or peer COP sync. `bbops`, `bbnav`, and `#![no_std]` crates SHALL NOT implement the RF framing or hold its keys.

#### Scenario: Ground node runs bblink over the router's IP interface while standalone bbops stays independent
- **WHEN** `bblink` runs beside `bbops` on a ground node whose only cross-node link is the mesh router's IP interface and is offered a `383 B` and a `384 B` inner RF frame, and separately `bbops` runs on bench, `bbsim` SITL, or an IP-only TOC without `bblink`
- **THEN** `bblink` opens only UDP sockets and the optional local IPC socket (no serial radio device), sends the `383 B` inner frame in exactly one datagram (its envelope bytes added on top), rejects the `384 B` inner frame before sending anything, and standalone `bbops` runs with zero dependency on `bblink`

### Requirement: Individually unique static vehicle routes
Startup SHALL configure static vehicle routes where each nonzero `dest_hash[16]` and each `sysid` (`1..=254`) is individually unique (`VehicleDomain` is route metadata), with no dynamic discovery protocol. Duplicate `dest_hash`, duplicate `sysid` (even across domains), a zero `dest_hash`, or unmapped routes SHALL fail closed; link tier changes independently of identity.

#### Scenario: Duplicate sysid across domains, zero vehicle hash, or unknown routes fail closed
- **WHEN** startup configures duplicate `sysid` in two domains, duplicate `dest_hash`, or `[0;16]` as a vehicle route, or runtime sends an unmapped `sysid`
- **THEN** invalid startup configs fail closed before listening, unmapped `ch=0x00` `sysid` emits `CmdReject(reason=6)` keeping the stream open, and `LinkState` updates tier without altering identity

### Requirement: Full per-vehicle initial LinkState snapshot
After every `Ready` (including unchanged reconnects), `bblink` SHALL emit one `LinkState` per configured vehicle in ascending `sysid` order, then only changed vehicles. Until the initial `LinkState` for a vehicle arrives, `bbops` SHALL withhold `TeleopVelocity` for that vehicle.

#### Scenario: Per-vehicle release across the initial snapshot, unchanged reconnect, and single-vehicle update
- **WHEN** a host configures two `MeshHighRate` vehicles (`sysid=1`, `sysid=2`) at `Ready`, the `sysid=1` record arrives before the `sysid=2` record, the host reconnects with unchanged tiers, and later only `sysid=1` becomes `Unavailable`
- **THEN** `bbops` may send velocity for `sysid=1` once its record arrives while still withholding `sysid=2` until its own record, reconnect withholds both again until `bblink` re-emits each record, and the single-vehicle change emits only `sysid=1`'s record
