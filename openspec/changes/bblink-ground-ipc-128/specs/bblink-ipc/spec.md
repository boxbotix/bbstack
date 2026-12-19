## ADDED Requirements

### Requirement: Single-sourced permissive Reticulum ownership in bblink
`crates/bblink` SHALL own all Reticulum (`RNS`) framing, identities, links, `UDPInterface` (`:4242`), and clean-room `RNodeInterface` (`/dev/ttyACM*`), using only `PROVENANCE.md`-permitted Apache-2.0/MIT sources (`Reticulum-rs` MIT candidate; provenance notices applied on code import). `bbops`, `bbnav`, and `#![no_std]` crates SHALL NOT depend on RNS; `bblink` SHALL NOT host `semengine`, NATS, CoT XML, `ardupilotmega`, or RTP video.

#### Scenario: Ground node shares one RNode serial handle while standalone bbops stays RNS-free
- **WHEN** `bblink` owns `/dev/ttyACM*` RNode and `:4242` HaLow alongside `bbops`, and separately `bbops` runs on bench, `bbsim` SITL, or IP-only TOC without `bblink`
- **THEN** only `bblink` opens `/dev/ttyACM*` and holds RNS keys, `bbops` uses optional local IPC when configured, and standalone `bbops` runs with zero dependency on `bblink`

### Requirement: Optional 0600 Unix stream socket and fixed LE wire table
The `bblink <-> bbops` IPC server SHALL stay off by default unless `--ground-ipc <path>` is set, opening one `0600` `AF_UNIX` `SOCK_STREAM` socket with no TCP listener, magic, or CRC. Frames SHALL use a 6-byte LE header `[version:u8=1][channel:u8][msg_type:u8][flags:u8][payload_len:u16<=4112]` plus exact message payload. IPC headers and routing prefixes (`sysid`, `peer_dest_hash`) SHALL NOT count toward RF limits; invalid frames SHALL close the stream.

#### Scenario: Wire table fields round-trip across Rust and Go and malformed frames close the stream
- **WHEN** peers exchange `Control` (`ch=0xFF`, `flags=0`: `0x01 Hello 64B`, `0x02 Challenge 128B`, `0x03 Auth 64B`, `0x04 Ready 0B`, `0x05 LinkState 24B`), `uxs` (`ch=0x00`, `flags=0`: `0x01 UxsTelemetry`, `0x02 TeleopVelocity 25B`, `0x03 SupervisoryCmd 13B`), and `cop-sync` (`ch=0x01`, `flags=0x01 P1|0x02 P2`: `0x01 CopEnvelope 16+N B`) vs bad version, flag, length, or `>4112`
- **THEN** valid frames decode identically in Rust and Go with `flags` byte `3` marking `P1`/`P2` PLI and routing prefixes excluded from RF limits, while invalid frames close the stream

### Requirement: Two-sided Ed25519 handshake and configured unique route binding
Before Channel 0 or Channel 1 data flows, `bbops` SHALL verify `Challenge.server_pubkey` against its configured `bblink` key and `bblink` SHALL verify `Hello.client_pubkey` against its authorized `bbops` key before accepting nonce-bound `Ed25519` proofs (`2_000 ms` timeout). Vehicle routing SHALL use a startup-configured unique bijective `destination_hash[16] <-> (sysid:1..=254, VehicleDomain)` map with no dynamic peer discovery; duplicates, unknown routes, and premature data SHALL fail closed.

#### Scenario: Mutual key checks gate Ready and duplicate or unknown routes fail closed
- **WHEN** configured `bbops` and `bblink` keys complete `Hello -> Challenge -> Auth -> Ready` versus an unknown client or server key, bad signature, premature Channel 0 frame, `> 2_000 ms` stall, duplicate `sysid`/`destination_hash` config, or unmapped `sysid`
- **THEN** only the mutually verified session enters `Ready`, duplicate route configs fail at startup, and every unknown key, bad proof, premature frame, timeout, or unmapped route is rejected without forwarding

### Requirement: Bounded queues, velocity expiry, and no-replay cutover purge
`bblink` SHALL bound per-vehicle `TeleopVelocity` to depth `1` (`ttl_ms<=300`), `SupervisoryCmd` to depth `2` (`ttl_ms<=2000`; `Disarm`/`Hold`/`CrouchSafe` preempt non-stop cmds), per-peer `P1` to `4` (global `16`, `10 s` TTL), and `P2` to `1` (global `16`, `1 s` TTL). Every send SHALL check live tier, destination, and freshness: discard expired velocity without replacement, purge it on LoRa/`Unavailable` cutover, and never replay on recovery.

#### Scenario: Expired velocity drops and LoRa cutover purges velocity without recovery replay
- **WHEN** `TeleopVelocity` expires without replacement, a `SupervisoryCmd` exceeds `ttl_ms` or faces an urgent `Disarm`/`Hold`/`CrouchSafe`, or the link transitions `MeshHighRate` -> `MeshSupervisory` -> `MeshHighRate`
- **THEN** expired velocity and expired commands never transmit, stop commands preempt queued non-stop commands, and velocity queued before LoRa cutover is purged immediately and never replayed after HaLow returns

### Requirement: Deadline-aware P0/P1/P2 TX admission and zero-unknown COP budget
`bblink` SHALL serve ready P0 (`uxs`) frames before any Channel 1 (`cop-sync`) packet. A queued `P1`/`P2` RF packet SHALL be admitted ONLY when `now + t_air(packet) <= t_next_p0`, where `t_next_p0` is the next reserved P0 service instant; otherwise it SHALL defer within its TTL or drop on expiry/overflow. When spare time is unknown or the link is `Unavailable`, `bblink` SHALL grant `cop_budget_bps = 0` and admit zero Channel 1 packets.

#### Scenario: P0 arrival during P1, bulk IPC backlog, and unknown spare time protect P0 deadlines
- **WHEN** a P0 command arrives during an admitted `P1` send, `bbops` floods `> 16` bulk `P1`/`P2` frames on the Unix socket ahead of a P0 command, or a link is `Unavailable` / has unknown spare time
- **THEN** the in-flight `P1` completes before `t_next_p0`, overflow/suppressed `P1`/`P2` frames drop at ingress without stalling P0 reads, P0 preempts remaining `P1`, and unknown/unavailable links grant `cop_budget_bps = 0`

### Requirement: Event-driven LinkState and two-sided PLI suppression
`bblink` SHALL emit `Control::LinkState` (`dest_hash[16]`, `link_tier: u8` in `{2=MeshHighRate, 3=MeshSupervisory, 0xFF=Unavailable}`, `pli_suppressed: u8`, `max_cop_payload: u16` in `{0, 382, 4096}`, `cop_budget_bps: u32`) once immediately after `Ready` and whenever any field changes, with no periodic refresh, duplicate state enum, or unused counters. On `pli_suppressed = 1`, `bbops` SHALL halt `P2` PLI immediately and `bblink` SHALL unilaterally drop queued and inbound `P2`.

#### Scenario: Both bbops and bblink enforce PLI suppression on cutover and update only on change
- **WHEN** the active link stays steady on `MeshHighRate`, cuts over to `MeshSupervisory` (LoRa), and later returns to `MeshHighRate` while a lagging `bbops` client still emits `P2` PLI
- **THEN** `LinkState` fires once after `Ready` and once per transition, `bbops` halts `P2` on `pli_suppressed = 1`, and `bblink` unilaterally drops any lagging `P2` frames while preserving `1 Hz` Channel 0 C2

### Requirement: Exact 500 B RNS MTU single-packet and HaLow fragmentation rules
RF payloads SHALL fit `383 B` (`RNS ENCRYPTED_MDU` within `500 B` MTU). P0 (`uxs`) and `MeshSupervisory` `P1` (`1 B` `ch1_kind` + `<= 382 B` payload) SHALL stay single-packet. On `MeshHighRate`, `CopEnvelope` `382 < N <= 4096` SHALL split into `2..=11` fragments: `9 B` header (`ch1_kind:u8 {0x11,0x12}`, `msg_id:u32`, `frag_idx:u8`, `frag_total:u8`, `total_len:u16`) + `<= 374 B` chunk (`<= 383 B`). Oversized P0 (`>383 B`) and LoRa `P1` (`>382 B`) SHALL be rejected.

#### Scenario: HaLow 4096 B catch-up fragments cleanly while P0 and LoRa enforce single-packet caps
- **WHEN** a peer sends a `384 B` P0 frame, a `4096 B` HaLow `P1` object, and a `500 B` LoRa `P1` object
- **THEN** the `384 B` P0 and `500 B` LoRa `P1` frames are rejected without fragmenting, and the `4096 B` HaLow object splits into `11` fragments (`10x374 + 356`, each `<= 383 B`)

### Requirement: Bounded per-peer reassembly and cutover fragment discard
`bblink` SHALL hold at most `1` in-progress fragmented object per sending `peer_dest_hash` (newer `msg_id` replaces older incomplete state) within a global cap of `8` peers (`32 KiB` ceiling), validating exact `frag_total == ceil(total_len / 374)`, `frag_idx < frag_total`, chunk lengths, and `10_000 ms` expiry. On cutover to `MeshSupervisory` or `Unavailable`, `bblink` SHALL immediately discard all unsent queued fragments of any in-progress outbound object.

#### Scenario: Malformed counts, 9th peer overflow, expiry, and cutover discard stay bounded
- **WHEN** fragments arrive with mismatched `frag_total`/chunk lengths, from a `9th` simultaneous peer, stall past `10_000 ms`, or hit a mid-object HaLow-to-LoRa cutover
- **THEN** malformed fragments and the `9th` peer are dropped, stalled assemblies expire at `10_000 ms`, and LoRa/`Unavailable` cutover immediately discards all remaining unsent outbound fragments
