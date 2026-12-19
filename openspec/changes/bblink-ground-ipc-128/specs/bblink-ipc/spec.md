## ADDED Requirements

### Requirement: Single-sourced permissive Reticulum ownership in bblink
`crates/bblink` SHALL own all Reticulum (`RNS`) framing, identities, links, `UDPInterface` (`:4242`), and clean-room `RNodeInterface` (`/dev/ttyACM*`), using only `PROVENANCE.md`-permitted Apache-2.0/MIT sources (pinned MIT `Reticulum-rs` candidate recorded; provenance notices applied on code import). `bbops`, `bbnav`, and `#![no_std]` crates SHALL NOT depend on RNS; `bblink` SHALL NOT host `semengine`, NATS, CoT XML, `ardupilotmega`, or RTP video.

#### Scenario: Ground node shares one RNode serial handle while standalone bbops stays RNS-free
- **WHEN** `bblink` owns `/dev/ttyACM*` RNode and `:4242` HaLow alongside `bbops`, and separately `bbops` runs on bench, `bbsim` SITL, or IP-only TOC without `bblink`
- **THEN** only `bblink` opens `/dev/ttyACM*` and holds RNS keys, `bbops` uses optional local IPC when configured, and standalone `bbops` runs with zero dependency on `bblink`

### Requirement: Optional 0600 Unix stream socket and 6-byte LE header
The `bblink <-> bbops` IPC server SHALL stay off by default unless `--ground-ipc <path>` is set, opening one `0600` `AF_UNIX` `SOCK_STREAM` socket with no TCP listener, magic, or CRC. Frames SHALL use a 6-byte LE header `[version:u8=1][channel:u8][msg_type:u8][flags:u8][payload_len:u16<=4112]` (`ch`: `0x00=uxs`, `0x01=cop-sync`, `0xFF=control`; `flags`: `0x00` on `0x00`/`0xFF`, `0x01=P1|0x02=P2` on `0x01`). IPC headers/metadata are excluded from RF limits; invalid frames close the stream.

#### Scenario: Unconfigured socket stays closed and invalid headers tear down the stream
- **WHEN** `bblink` starts without `--ground-ipc`, or an active stream receives an unknown version, channel, message type, flag bit, wrong direction, length mismatch, or `payload_len > 4112`
- **THEN** unconfigured `bblink` opens no socket, and every malformed or out-of-range frame closes the stream immediately without mutating queues

### Requirement: Normative IPC wire table — Control channel (ch=0xFF, flags=0x00)
Control payloads (all integers LE) SHALL match:
- `0x01 Hello` (`bbops->bblink`, `64 B`): `client_pubkey[32]`, `client_nonce[32]`
- `0x02 Challenge` (`bblink->bbops`, `128 B`): `server_pubkey[32]`, `server_nonce[32]`, `server_sig[64]`
- `0x03 Auth` (`bbops->bblink`, `64 B`): `client_sig[64]`
- `0x04 Ready` (`bblink->bbops`, `0 B`)
- `0x05 LinkState` (`bblink->bbops`, `24 B`): `dest_hash[16]`, `link_tier:u8`, `pli_suppressed:u8`, `max_cop_payload:u16`, `cop_budget_bps:u32`

#### Scenario: Control frame widths and byte offsets match identically across Rust and Go
- **WHEN** Rust `bblink` and Go `bbops` encode and decode `Hello (64 B)`, `Challenge (128 B)`, `Auth (64 B)`, `Ready (0 B)`, and `LinkState (24 B)` with `flags = 0x00`
- **THEN** all five control frames round-trip bit-exact and any length or direction mismatch closes the stream

### Requirement: Normative IPC wire table — UxsTelemetry and TeleopVelocity (ch=0x00)
`ch=0x00` (`flags=0x00`, LE; `sysid:u8` in `1..=254` and monotonic timestamps are IPC-only) SHALL carry:
- `0x01 UxsTelemetry` (`bblink->bbops`, `1+N B`, `12<=N<=280`): `sysid:u8` + one valid `0xB1` MAVLink v2 frame (`mavlink-edge`) matching the sender `dest_hash` and `sysid` route.
- `0x02 TeleopVelocity` (`bbops->bblink`, `34 B` IPC, `20 B` RF): `sysid:u8`, `created_mono_us:u64`, `deadline_mono_us:u64`, `frame:u8` (`1=LOCAL_NED,8=BODY_NED`), `vx/vy/vz:3xf32` (`m/s`), `yaw_rate:f32` (`rad/s`).

#### Scenario: UxsTelemetry route verification and TeleopVelocity units and RF encoding
- **WHEN** `bblink` receives a valid `0xB1` MAVLink v2 frame matching a configured `(dest_hash, sysid)` vs a mismatched sender/`sysid` or `> 280 B` frame, and `bbops` sends `TeleopVelocity` with finite `m/s` and `rad/s`
- **THEN** only route-matched `12..=280 B` MAVLink frames emit on IPC, and valid `TeleopVelocity` forwards over RF as `20 B`: `rf_op:u8(0x02)`, `remaining_ttl_ms:u16` (`1..=300`), `frame:u8`, `vx/vy/vz/yaw_rate:4xf32`

### Requirement: Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03)
`0x03 SupervisoryCmd` (`bbops->bblink`, `flags=0x00`, `22 B` IPC, `8 B` RF, LE) SHALL carry `sysid:u8`, `created_mono_us:u64`, `deadline_mono_us:u64`, `cmd:u8`, `param:f32` (finite) for only the six `#128` commands: `1=Arm`, `2=Disarm` (stop), `3=Hold` (stop), `4=RTL` (`param == 0.0` required for `1..=4`), `5=NudgeHeading` (`[-pi, pi]` `rad` CW), `6=SetCruiseSpeed` (`> 0.0` `m/s`). RF SHALL carry `8 B`: `rf_op:u8(0x03)`, `remaining_ttl_ms:u16` (`1..=2000`), `cmd:u8`, `param:f32`.

#### Scenario: Only the six commands with exact units and zero unused params are accepted
- **WHEN** `bbops` sends valid commands `1..=6` versus unknown `cmd` (e.g. `0` or `7`), non-zero `param` on `Arm`/`Disarm`/`Hold`/`RTL`, non-finite/out-of-range `NudgeHeading`, or `<= 0.0` `SetCruiseSpeed`
- **THEN** only valid commands `1..=6` are accepted and encoded into `8 B` RF payloads carrying remaining lifetime, while all invalid commands or unused parameters fail closed

### Requirement: Normative IPC wire table — Channel 1 CopEnvelope (ch=0x01, type=0x01)
`0x01 CopEnvelope` (bidirectional, `flags = 0x01` `P1` chat/pins/watermark or `0x02` `P2` responder PLI, `16+N B` IPC, `1<=N<=4096`) SHALL carry `peer_dest_hash[16]` (IPC-only, excluded from RF byte count; MUST be a nonzero configured peer hash; inbound carries the authenticated RNS sender hash) followed by `N` opaque `semengine#847`/watermark bytes. Zero-address (`[0;16]`) `CopEnvelope` sends and unconfigured peers SHALL be rejected.

#### Scenario: Explicit peer addressing and P1/P2 flags byte parity across Rust and Go
- **WHEN** peers exchange `CopEnvelope` with `flags = 0x01` (`P1`) or `0x02` (`P2`) and a configured nonzero `peer_dest_hash` versus `[0;16]` or an unknown peer hash
- **THEN** configured nonzero peer frames decode with byte `3` (`flags`) marking `P1`/`P2` and inbound frames carrying the authenticated sender hash, while zero-address or unknown-peer frames are rejected

### Requirement: Two-sided Ed25519 identity handshake
Before any `ch=0x00` or `ch=0x01` frame flows, `bbops` SHALL check `Challenge.server_pubkey` against its configured `bblink` key and verify `server_sig` over `b"bblink-ipc-v1-srv"||c_nonce||s_nonce||c_pub`, and `bblink` SHALL check `Hello.client_pubkey` against its authorized `bbops` key and verify `client_sig` over `b"bblink-ipc-v1-cli"||s_nonce||c_nonce||s_pub` within `2_000 ms`. Unknown keys, bad proofs, timeouts, and premature data SHALL close the stream.

#### Scenario: Mutual key verification gates Ready and rejects unknown keys or premature data
- **WHEN** configured `bbops` and `bblink` keys complete `Hello -> Challenge -> Auth -> Ready` versus either unknown key, bad signature, premature Channel 0/1 frame, or `> 2_000 ms` stall
- **THEN** only the mutually verified session enters `Ready`, while every unknown key, bad proof, timeout, or premature frame closes the stream with zero state mutation

### Requirement: Individually unique static vehicle routes and explicit COP peers
Startup SHALL configure static vehicle routes where each nonzero `dest_hash[16]` and each `sysid` (`1..=254`) is individually unique (`VehicleDomain` is route metadata; `[0;16]` is reserved strictly for COP `LinkState`), and static nonzero COP peer `dest_hash[16]` allowlists with no dynamic discovery protocol. Duplicate `dest_hash`, duplicate `sysid` (even across domains), zero vehicle addresses, or unmapped routes SHALL fail closed; link tier changes independently of identity.

#### Scenario: Duplicate sysid across domains, zero vehicle hash, or unknown routes fail closed
- **WHEN** startup configures duplicate `sysid` in two domains, duplicate `dest_hash`, or `[0;16]` as a vehicle route, or runtime sends an unmapped `sysid` or peer hash
- **THEN** invalid startup configs fail closed before listening, unmapped runtime frames are rejected without forwarding, and `LinkState` updates tier without altering route identity

### Requirement: Creation-time monotonic deadlines and pre-recovery velocity discard
Command expiry SHALL start at creation on the shared host `CLOCK_MONOTONIC` (`0 < deadline - created <= 300_000 us` for velocity, `<= 2_000_000 us` for supervisory); `bblink` SHALL discard expired commands before dispatch and forward only remaining lifetime. `bblink` SHALL reject velocity throughout LoRa/`Unavailable`, record `last_high_rate_entry_mono_us`, and discard any `TeleopVelocity` with `created_mono_us < last_high_rate_entry_mono_us` even across delayed UDS reads.

#### Scenario: Delayed socket reads across cutover and recovery never emit stale velocity
- **WHEN** a `TeleopVelocity` sits behind `350 ms` of delay or sits unread in the Unix stream across `MeshHighRate -> MeshSupervisory -> MeshHighRate`
- **THEN** both the `350 ms`-old velocity and any pre-recovery velocity (`created < last_high_rate_entry`) are discarded before dispatch and never sent over RF

### Requirement: Writer bulk backlog bound and non-blocking UDS bulk drain
Before writing any `ch=0x01` `CopEnvelope`, `bbops` SHALL flush all pending `ch=0x00` P0 frames and bound outstanding buffered `ch=0x01` bytes in the Unix stream to `<= 8 KiB` (`< 1 ms` local write against the `33 ms` `30 Hz` P0 service interval). `bblink`'s UDS reader SHALL continuously drain and drop excess or suppressed `ch=0x01` frames immediately on read without waiting for RF capacity so bulk backlog never stalls P0 reads.

#### Scenario: Bulk COP burst stays bounded at writer and never stalls P0 service
- **WHEN** `bbops` has bulk `P1`/`P2` COP updates alongside a new P0 `TeleopVelocity` or `SupervisoryCmd` while RF capacity is saturated
- **THEN** `bbops` writes P0 first and holds outstanding UDS bulk `<= 8 KiB`, and `bblink` drains and drops overflow/suppressed bulk immediately without delaying P0 dispatch

### Requirement: Single-slot stop cancellation and bounded P1/P2 queues
Per vehicle, `TeleopVelocity` and `SupervisoryCmd` SHALL each have depth `1`. A stop (`Disarm`/`Hold`) SHALL cancel any pending non-stop command (including `Arm`; never send a displaced `Arm` after `Disarm`), a non-stop SHALL never evict a pending stop, and overflow SHALL reject explicitly. `P1` caps at `4`/peer (`16` global, `10 s` TTL, drop oldest); `P2` caps at `1`/peer latest-wins (`16` global, evict oldest-arrived peer at cap, `1 s` TTL).

#### Scenario: Stop cancels pending Arm, overflow rejects, and P2 overflow resolves deterministically
- **WHEN** `Disarm` arrives behind pending `Arm`, `NudgeHeading` arrives behind pending `Hold` or `RTL`, or `P2` overflows past `16` peers
- **THEN** `Disarm` cancels `Arm` so `Arm` never sends, non-stop behind `Hold` or a full slot rejects explicitly, and `P2` overwrites per peer or evicts the oldest-arrived peer at cap

### Requirement: Deadline-aware TX admission and event-driven two-sided PLI suppression
`bblink` SHALL serve ready P0 first and admit a `P1`/`P2` RF packet ONLY if `now + t_air <= t_next_p0` (granting `cop_budget_bps = 0` when spare time is unknown or link `Unavailable`). `bblink` SHALL emit `LinkState` (`link_tier` in `{2=HaLow, 3=LoRa, 0xFF=Unavail}`, `max_cop_payload` in `{0, 382, 4096}`, `pli_suppressed = 1` on LoRa and `Unavailable`) once after `Ready` and on change only; `bbops` SHALL halt `P2` immediately on `pli_suppressed = 1` and `bblink` enforces unilaterally.

#### Scenario: P0 arrival during P1, unknown spare time, and LoRa/Unavailable suppression
- **WHEN** P0 arrives during an admitted `P1` send, spare airtime is unknown or link becomes `Unavailable`, or LoRa cutover hits while a lagging `bbops` still emits `P2`
- **THEN** the in-flight `P1` finishes before `t_next_p0`, P0 preempts remaining `P1`, unknown/unavailable links hold `cop_budget_bps = 0`, `LinkState` fires only after `Ready` and on change, and both sides suppress `P2`

### Requirement: Distinct RF kind bytes and HaLow 374 B fragmentation
RF payloads SHALL fit `383 B` (`RNS ENCRYPTED_MDU` within `500 B` MTU; all fields LE). P0 and LoRa `P1` stay single-packet (`rf_kind`: `0x01`=single `P1` `<=382 B`, `0x02`=single `P2` `<=382 B` HaLow-only). On `MeshHighRate`, `CopEnvelope` `382 < N <= 4096` SHALL split with a `9 B` header (`rf_kind:u8` `0x11=frag P1|0x12=frag P2`, `msg_id:u32`, 0-based `frag_idx:u8`, `frag_total:u8` `2..=11`, `total_len:u16`), nonfinal chunks `== 374 B`, and final chunk `== total_len - 374*(frag_total-1)`.

#### Scenario: Exact 374 B nonfinal chunks on HaLow and single-packet caps on P0 and LoRa
- **WHEN** peers send a `4096 B` HaLow `P1` object, a `384 B` P0 frame, a `500 B` LoRa `P1` frame, or a nonfinal fragment of length `373 B`
- **THEN** `4096 B` splits into `11` fragments (`10x374 + 356`, `frag_idx 0..=10`), and oversized P0, oversized LoRa `P1`, and non-`374 B` nonfinal chunks are rejected

### Requirement: Sender+ID reassembly bounds, competing-ID drop, and cutover discard
Reassembly SHALL key by `(authenticated_sender_dest_hash[16], msg_id: u32)`, holding at most `1` active object per sender within a global cap of `8` senders (`32 KiB`, `10_000 ms` expiry). Competing `msg_id` fragments from the same sender SHALL drop until the active assembly completes or expires; conflicting `rf_kind`, `frag_total`, or `total_len` SHALL be rejected. Cutover to `MeshSupervisory` or `Unavailable` SHALL discard all unsent queued outbound fragments.

#### Scenario: Competing msg_id drop, conflicting metadata rejection, 9th sender cap, and cutover discard
- **WHEN** an active sender transmits a competing `msg_id`, conflicting `rf_kind`/`total_len`, a `9th` concurrent sender starts, an assembly stalls past `10_000 ms`, or HaLow cuts over to LoRa/`Unavailable` mid-object
- **THEN** competing IDs, conflicting metadata, and the `9th` sender drop, stalled assemblies expire at `10_000 ms`, and cutover immediately discards all unsent queued fragments
