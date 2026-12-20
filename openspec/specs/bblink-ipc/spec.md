# bblink-ipc Specification

## Purpose
Defines the single-sourced permissive Reticulum (`RNS`) ownership boundary in `crates/bblink` and the optional, disabled-by-default `0600` Unix stream local IPC contract between `bblink` (Rust) and `bbops` (Go), including the fixed little-endian binary wire table, two-sided `Ed25519` handshake, individually unique static vehicle routes, creation-time monotonic deadlines and total RF lifetime conversion, single-slot stop cancellation with observable `CmdReject` replies, reserved-P0 deadline-aware admission, full per-key initial `LinkState` snapshots with two-sided LoRa/unavailable PLI suppression, and `500 B` RNS MTU (`383 B` `ENCRYPTED_MDU`) restart-safe HaLow fragmentation and cutover discard rules (`#128`).

## Requirements

### Requirement: Single-sourced permissive Reticulum ownership in bblink
`crates/bblink` SHALL own all Reticulum (`RNS`) framing, identities, links, `UDPInterface` (`:4242`), and clean-room `RNodeInterface` (`/dev/ttyACM*`), using only `PROVENANCE.md`-permitted Apache-2.0/MIT sources (pinned MIT `Reticulum-rs` candidate recorded; provenance notices applied on code import). `bbops`, `bbnav`, and `#![no_std]` crates SHALL NOT depend on RNS; `bblink` SHALL NOT host `semengine`, NATS, CoT XML, `ardupilotmega`, or RTP video.

#### Scenario: Ground node shares one RNode serial handle while standalone bbops stays RNS-free
- **WHEN** `bblink` owns `/dev/ttyACM*` RNode and `:4242` HaLow alongside `bbops`, and separately `bbops` runs on bench, `bbsim` SITL, or IP-only TOC without `bblink`
- **THEN** only `bblink` opens `/dev/ttyACM*` and holds RNS keys, `bbops` uses optional local IPC when configured, and standalone `bbops` runs with zero dependency on `bblink`

### Requirement: Optional 0600 Unix stream socket and 6-byte LE header
The `bblink <-> bbops` IPC server SHALL stay off by default unless `--ground-ipc <path>` is set, opening one `0600` `AF_UNIX` `SOCK_STREAM` socket with no TCP listener, magic, or CRC. Frames SHALL use a 6-byte LE header `[version:u8=1][channel:u8][msg_type:u8][flags:u8][payload_len:u16<=4112]` (`ch`: `0x00=uxs`, `0x01=cop-sync`, `0xFF=control`; `flags`: `0x00` on `0x00`/`0xFF`, `0x01=P1|0x02=P2` on `0x01`). IPC metadata is excluded from RF limits; structural errors close the stream.

#### Scenario: Unconfigured socket stays closed and structural framing errors tear down the stream
- **WHEN** `bblink` starts without `--ground-ipc`, or an active stream receives an unknown version, channel, message type, flag bit, wrong direction, length mismatch, or `payload_len > 4112`
- **THEN** unconfigured `bblink` opens no socket, and every structural framing error closes the stream immediately without mutating queues

### Requirement: Normative IPC wire table — Control handshake (ch=0xFF, 0x01..0x04)
Control handshake payloads (`flags=0x00`, LE) SHALL match:
- `0x01 Hello` (`bbops->bblink`, `64 B`): `client_pubkey[32]`, `client_nonce[32]`
- `0x02 Challenge` (`bblink->bbops`, `128 B`): `server_pubkey[32]`, `server_nonce[32]`, `server_sig[64]`
- `0x03 Auth` (`bbops->bblink`, `64 B`): `client_sig[64]`
- `0x04 Ready` (`bblink->bbops`, `0 B`)

#### Scenario: Control handshake widths and byte offsets match identically across Rust and Go
- **WHEN** Rust `bblink` and Go `bbops` encode and decode `Hello (64 B)`, `Challenge (128 B)`, `Auth (64 B)`, and `Ready (0 B)` with `flags = 0x00`
- **THEN** all four handshake frames round-trip bit-exact and any length or direction mismatch closes the stream

### Requirement: Normative IPC wire table — Control status and CmdReject (ch=0xFF, 0x05..0x06)
Control status payloads (`flags=0x00`, `bblink->bbops`, LE) SHALL match:
- `0x05 LinkState` (`24 B`): `dest_hash[16]`, `link_tier:u8` (`2=HaLow,3=LoRa,0xFF=Unavail`), `pli_suppressed:u8` (`0|1`), `max_cop_payload:u16`, `cop_budget_bps:u32`
- `0x06 CmdReject` (`4 B`): `sysid:u8` (raw incoming `0..=255`), `rejected_type:u8` (`0x02|0x03`), `rejected_cmd:u8` (`0x00` for `0x02`; raw incoming `cmd` `0..=255` for `0x03`, including unknown tags), `reason:u8` (`1..=6`)

#### Scenario: LinkState and CmdReject layouts round-trip identically across Rust and Go
- **WHEN** Rust `bblink` and Go `bbops` encode and decode `LinkState (24 B)` and `CmdReject (4 B)` with `flags = 0x00`
- **THEN** both frames round-trip bit-exact across Rust and Go and any length or direction mismatch closes the stream

#### Scenario: Literal CmdReject payloads cover unknown supervisory tags, bad params, velocity, and subsequent valid frames
- **WHEN** mapped `sysid=1` receives `SupervisoryCmd` with `cmd` `0`, `7`, `255` (`param=0.0`), `Arm` (`cmd=1`, `param=1.0`), `TeleopVelocity` with `vx=NaN`, and unmapped `sysid=0` `cmd=7`, followed by a valid `Hold` on the same stream
- **THEN** `bblink` emits literal 4-byte `CmdReject` payloads `01 03 00 03`, `01 03 07 03`, `01 03 ff 03`, `01 03 01 03`, `01 02 00 03`, and `00 03 07 06` keeping the stream open, and accepts the next valid `Hold`

### Requirement: Normative IPC wire table — UxsTelemetry and TeleopVelocity (ch=0x00)
`ch=0x00` (`flags=0x00`, LE; `sysid:u8` in `1..=254` and timestamps are IPC-only) SHALL carry:
- `0x01 UxsTelemetry` (`bblink->bbops`, `1+N B`, `12<=N<=280`): `sysid:u8` + one valid `0xB1` MAVLink v2 frame (`mavlink-edge`) matching sender `dest_hash` and `sysid`.
- `0x02 TeleopVelocity` (`bbops->bblink`, `34 B` IPC, `20 B` RF): `sysid:u8`, `created_mono_us:u64`, `deadline_mono_us:u64`, `frame:u8` (`1=LOCAL_NED,8=BODY_NED`), finite `vx/vy/vz:3xf32` (`m/s`), finite `yaw_rate:f32` (`rad/s`).

#### Scenario: UxsTelemetry route verification and finite TeleopVelocity validation
- **WHEN** `bblink` receives route-matched vs mismatched/`> 280 B` MAVLink frames, or `TeleopVelocity` with `NaN`, `+Inf`, or `-Inf` in any of `vx`/`vy`/`vz`/`yaw_rate` for frames `1` and `8` while a valid velocity is queued
- **THEN** only route-matched `12..=280 B` MAVLink frames emit on IPC, every non-finite velocity is rejected with `CmdReject(reason=3)` keeping the stream open without replacing the queued velocity or sending RF, and valid velocity encodes `20 B` RF (`rf_op=0x02`, `remaining_ttl_ms`, `frame`, `4xf32`)

### Requirement: Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03)
`0x03 SupervisoryCmd` (`bbops->bblink`, `flags=0x00`, `22 B` IPC, `8 B` RF, LE) SHALL carry `sysid:u8`, `created_mono_us:u64`, `deadline_mono_us:u64`, `cmd:u8`, `param:f32` (finite) for only the six `#128` commands: `1=Arm`, `2=Disarm` (stop), `3=Hold` (stop), `4=RTL` (`param == 0.0` required for `1..=4`), `5=NudgeHeading` (`[-pi, pi]` `rad` CW), `6=SetCruiseSpeed` (`> 0.0` `m/s`). RF SHALL carry `8 B`: `rf_op:u8(0x03)`, `remaining_ttl_ms:u16` (`1..=2000`), `cmd:u8`, `param:f32`.

#### Scenario: Only the six commands with exact units and zero unused params are accepted
- **WHEN** `bbops` sends valid commands `1..=6` versus unknown `cmd` (`0`, `7`, `255`), non-zero `param` on `1..=4`, non-finite/out-of-range `NudgeHeading`, or `<= 0.0` `SetCruiseSpeed`
- **THEN** only valid commands `1..=6` enter the supervisory slot and encode `8 B` RF payloads, while invalid commands emit `CmdReject(reason=3)` echoing the raw `cmd` byte, keeping the stream open without mutating the slot

### Requirement: Normative IPC wire table — Channel 1 CopEnvelope (ch=0x01, type=0x01)
`0x01 CopEnvelope` (bidirectional, `flags = 0x01` `P1` chat/pins/watermark or `0x02` `P2` responder PLI, `16+N B` IPC, `1<=N<=4096`) SHALL carry `peer_dest_hash[16]` (IPC-only, excluded from RF byte count; MUST be a nonzero configured peer hash; inbound carries the authenticated RNS sender hash) followed by `N` opaque `semengine#847`/watermark bytes. Zero-address (`[0;16]`) `CopEnvelope` sends and unconfigured peers SHALL be dropped without closing the stream or emitting `CmdReject`.

#### Scenario: Explicit peer addressing and P1/P2 flags byte parity across Rust and Go
- **WHEN** peers exchange `CopEnvelope` with `flags = 0x01` (`P1`) or `0x02` (`P2`) and a configured nonzero `peer_dest_hash` versus `[0;16]` or an unknown peer hash
- **THEN** configured nonzero peer frames decode with byte `3` (`flags`) marking `P1`/`P2` and inbound frames carrying the authenticated sender hash, while zero-address or unknown-peer frames drop silently keeping the stream open

### Requirement: Two-sided Ed25519 identity handshake
Before any `ch=0x00` or `ch=0x01` frame flows, `bbops` SHALL check `Challenge.server_pubkey` against its configured `bblink` key and verify `server_sig` over `b"bblink-ipc-v1-srv"||c_nonce||s_nonce||c_pub`, and `bblink` SHALL check `Hello.client_pubkey` against its authorized `bbops` key and verify `client_sig` over `b"bblink-ipc-v1-cli"||s_nonce||c_nonce||s_pub` within `2_000 ms`. Unknown keys, bad proofs, timeouts, and premature data SHALL close the stream.

#### Scenario: Mutual key verification gates Ready and rejects unknown keys or premature data
- **WHEN** configured `bbops` and `bblink` keys complete `Hello -> Challenge -> Auth -> Ready` versus either unknown key, bad signature, premature Channel 0/1 frame, or `> 2_000 ms` stall
- **THEN** only the mutually verified session enters `Ready`, while every unknown key, bad proof, timeout, or premature frame closes the stream with zero state mutation

### Requirement: Individually unique static vehicle routes and explicit COP peers
Startup SHALL configure static vehicle routes where each nonzero `dest_hash[16]` and each `sysid` (`1..=254`) is individually unique (`VehicleDomain` is route metadata; `[0;16]` is reserved strictly for COP `LinkState`), and static nonzero COP peer `dest_hash[16]` allowlists with no dynamic discovery protocol. Duplicate `dest_hash`, duplicate `sysid` (even across domains), zero vehicle addresses, or unmapped routes SHALL fail closed; link tier changes independently of identity.

#### Scenario: Duplicate sysid across domains, zero vehicle hash, or unknown routes fail closed
- **WHEN** startup configures duplicate `sysid` in two domains, duplicate `dest_hash`, or `[0;16]` as a vehicle route, or runtime sends an unmapped `sysid` or peer hash
- **THEN** invalid startup configs fail closed before listening, unmapped `ch=0x00` `sysid` emits `CmdReject(reason=6)` keeping the stream open, unmapped `ch=0x01` peers drop silently, and `LinkState` updates tier without altering identity

### Requirement: Creation-time monotonic deadlines and total RF lifetime conversion
Expiry for `TeleopVelocity` (`<=300_000 us`) and `SupervisoryCmd` (`<=2_000_000 us`) SHALL start at creation on host `CLOCK_MONOTONIC` (`0 < deadline - created`). `bblink` SHALL reject `created_mono_us > read_mono_us`; at RF dispatch drop expired commands, set `remaining_ttl_ms = floor((deadline_mono_us - tx_now_us) / 1000)`, and drop zero without transmitting. Velocity SHALL be rejected on LoRa/`Unavailable` and dropped if `created_mono_us < last_high_rate_entry_mono_us`.

#### Scenario: Total deadline flooring, future creation rejection, and delayed pre-recovery discard
- **WHEN** either command carries `created_mono_us > read_mono_us`, dispatches with `999 us` vs `1000 us` remaining, or a `TeleopVelocity` sits behind `350 ms` delay or unread across `MeshHighRate -> MeshSupervisory -> MeshHighRate`
- **THEN** future creation timestamps emit `CmdReject(reason=4)` keeping the stream open, `999 us` floors to `0` and drops without transmitting, `1000 us` encodes `remaining_ttl_ms = 1`, and expired or pre-recovery velocity is discarded before RF dispatch

### Requirement: Writer bulk backlog bound and non-blocking UDS bulk drain
Before writing any `ch=0x01` `CopEnvelope`, `bbops` SHALL flush all pending `ch=0x00` P0 frames and bound outstanding buffered `ch=0x01` bytes in the Unix stream to `<= 8 KiB` (`< 1 ms` local write against the `33 ms` `30 Hz` P0 service interval). `bblink`'s UDS reader SHALL continuously drain and drop excess or suppressed `ch=0x01` frames immediately on read without waiting for RF capacity so bulk backlog never stalls P0 reads.

#### Scenario: Bulk COP burst stays bounded at writer and never stalls P0 service
- **WHEN** `bbops` has bulk `P1`/`P2` COP updates alongside a new P0 `TeleopVelocity` or `SupervisoryCmd` while RF capacity is saturated
- **THEN** `bbops` writes P0 first and holds outstanding UDS bulk `<= 8 KiB`, and `bblink` drains and drops overflow/suppressed bulk immediately without delaying P0 dispatch

### Requirement: Single-slot stop cancellation and observable CmdReject refusal
Per vehicle, `TeleopVelocity` (latest-wins) and `SupervisoryCmd` SHALL each have depth `1`. `Disarm`/`Hold` cancels pending non-stop cmds (including `Arm`), `Disarm` replaces `Hold`, and identical stops refresh in place. `Hold` behind `Disarm`, non-stop behind stop (`reason=2`), full non-stop overflow (`1`), invalid fields (`3`), expired/future (`4`), LoRa/unavailable velocity (`5`), and unmapped `sysid` (`6`) SHALL keep the stream open and emit `0x06 CmdReject`.

#### Scenario: Observable CmdReject for slot collisions while preserving Disarm-replaces-Arm
- **WHEN** `Disarm` arrives behind `Arm` or `Hold`, `Hold` arrives behind `Disarm`, `NudgeHeading` arrives behind `Hold` or `RTL`, or valid `TeleopVelocity` overwrites a full velocity slot
- **THEN** `Disarm` replaces `Arm`/`Hold` with no displaced `Arm`, `Hold` behind `Disarm` and non-stop behind `Hold`/`RTL` leave the slot intact and emit `0x06 CmdReject` on the open stream, and valid velocity overwrites cleanly

### Requirement: Bounded P1/P2 queues with silent COP eviction
`bblink` SHALL bound `P1` to `4` objects/peer (`16` global, `10 s` TTL, drop oldest on overflow) and `P2` to `1` object/peer latest-wins (`16` global, evict oldest-arrived peer at cap, `1 s` TTL). `P1`/`P2` queue evictions, TTL expiry, and LoRa/`Unavailable` drops SHALL remain silent on IPC (keeping the stream open and never emitting `0x06 CmdReject`).

#### Scenario: P1/P2 overflow and eviction stay bounded and separate from CmdReject
- **WHEN** `P1` overflows past `4`/peer or `16` global, or `P2` overflows past `16` peers while a vehicle session is active
- **THEN** `P1` drops oldest, `P2` overwrites per peer or evicts the oldest-arrived peer at cap, the stream stays open, and zero `0x06 CmdReject` frames are emitted

### Requirement: Reserved P0 service admission across shared radios
On each shared radio, `t_next_p0` SHALL be the earliest reserved C2 or health service time, including when P0 is currently empty, reserving service at the active `10-30 Hz` HaLow cadence and at `1 Hz` on LoRa. At each packet or fragment, `bblink` SHALL serve ready P0 first and SHALL defer or drop bulk (`P1`/`P2`) if the reservation or full occupied time (`t_air`) is unknown (`cop_budget_bps = 0`), or if transmission would finish after `t_next_p0`.

#### Scenario: Empty-P0 900 ms LoRa reservation defers P1 so a 950 ms command runs at 1000 ms
- **WHEN** the last LoRa P0 service ran at `0 ms` (reserving `t_next_p0 = 1000 ms` with P0 empty), a `P1` packet occupying `900-1100 ms` seeks admission at `900 ms`, and a P0 command arrives at `950 ms`
- **THEN** `bblink` defers (or drops on expiry) the `P1` packet at `900 ms` because `900 + 200 > 1000`, and serves the `950 ms` P0 command at the `1000 ms` slot

#### Scenario: P0 arrival during admitted P1 and unknown reservation protect P0 deadlines
- **WHEN** a P0 command arrives during an admitted `P1` packet whose transmission finishes at or before `t_next_p0`, or the reservation or `t_air` is unknown
- **THEN** the admitted `P1` finishes before `t_next_p0`, P0 preempts all remaining queued `P1` packets/fragments, and unknown reservation or occupied time grants `cop_budget_bps = 0`

### Requirement: Full per-key initial LinkState snapshot and two-sided COP suppression
`LinkState` keys SHALL be `[0;16]` (sole COP control: `link_tier`, `pli_suppressed=1` on LoRa `3`/Unavail `0xFF`, `max_cop_payload` in `{0,382,4096}`, `cop_budget_bps`) plus each vehicle `dest_hash` (COP fields `0`). After every `Ready` (including unchanged reconnects), `bblink` SHALL emit `[0;16]` then vehicles by `sysid`, then only changed keys. Until initial `LinkState` arrives, `bbops` SHALL withhold COP and velocity; on `[0;16]` `pli_suppressed=1`, both sides suppress `P2`.

#### Scenario: Multi-route initial snapshot, unchanged reconnect, single-key update, and fail-closed startup
- **WHEN** a host configures a `MeshHighRate` vehicle (`sysid=1`), a `MeshSupervisory` vehicle (`sysid=2`), and COP (`[0;16]`) already on LoRa at `Ready`, reconnects with unchanged tiers, and later only `sysid=1` drops to LoRa
- **THEN** `bbops` withholds COP and velocity until the 3-record snapshot (`[0;16]`, `sysid=1`, `sysid=2`) arrives and suppresses `P2` immediately on `[0;16]`, reconnect re-emits all 3 records, and the single-vehicle change emits only `sysid=1`'s record

### Requirement: Distinct RF kind bytes and HaLow 370 B restart-safe fragmentation
RF payloads SHALL fit `383 B` (`RNS ENCRYPTED_MDU` within `500 B` MTU; LE). P0 and LoRa `P1` stay single-packet (`rf_kind`: `0x01`=single `P1` `<=382 B`, `0x02`=single `P2` `<=382 B` HaLow-only; no assembly). On `MeshHighRate`, `CopEnvelope` `382 < N <= 4096` SHALL split with `13 B` header (`rf_kind:u8` `0x11|0x12`, fresh non-zero CSPRNG `msg_id:u64`, 0-based `frag_idx:u8`, `frag_total:u8` `2..=12`, `total_len:u16`), nonfinal chunks `== 370 B`, final `== total_len - 370*(frag_total-1)`.

#### Scenario: Exact 370 B nonfinal chunks on HaLow and single-packet caps on P0 and LoRa
- **WHEN** peers send a `4096 B` HaLow `P1` object, a `383 B` HaLow `P1`/`P2` object, a `384 B` P0 frame, a `500 B` LoRa `P1` frame, or a nonfinal fragment `!= 370 B` or `msg_id == 0`
- **THEN** `4096 B` splits into `12` fragments (`11x370 + 26`, `frag_idx 0..=11`), `383 B` splits into `2` (`370 + 13`), and oversized P0/LoRa, non-`370 B` nonfinal chunks, and `msg_id == 0` are rejected

### Requirement: Restart-safe sender+ID reassembly, session invalidation, and cutover discard
Reassembly SHALL key by `(authenticated_sender_dest_hash[16], msg_id: u64)` (`1` active/sender, global cap `8` = `32 KiB`, `10_000 ms` expiry), invalidating prior assembly on link session teardown so a sender/ID pair identifies one object across restart, cutover, and wrap. Competing `msg_id` from the same sender SHALL drop until completion/expiry; conflicting `rf_kind`/`frag_total`/`total_len` SHALL reject. Cutover to LoRa/`Unavailable` SHALL discard unsent outbound fragments.

#### Scenario: Restart after cutover never stitches fragments of two 383 B objects for 0x11 or 0x12
- **WHEN** for both `0x11` (`P1`) and `0x12` (`P2`) a sender sends `A[0]` of a `383 B` object A, cuts over (discarding `A[1]`), restarts and sends a distinct `383 B` object B with `B[0]` lost and `B[1]` arriving within `10 s`, and later sends an intact object C (plus competing IDs, bad metadata, `9th` sender, and `10 s` expiry)
- **THEN** fresh CSPRNG `msg_id_B != msg_id_A` (and session invalidation on link reset) drops `B[1]` with zero cross-object stitching, intact object C reassembles bit-exact, conflicting metadata and the `9th` sender drop, and stalled assemblies expire at `10_000 ms`
