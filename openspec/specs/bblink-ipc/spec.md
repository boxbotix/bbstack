# bblink-ipc Specification

## Purpose
Defines the plain IP/UDP C2 transport ownership boundary in `crates/bblink` and the optional, disabled-by-default `0600` Unix stream local IPC contract between `bblink` (Rust) and `bbops` (Go), including the fixed little-endian binary wire table, two-sided `Ed25519` handshake, individually unique static vehicle routes, creation-time monotonic deadlines and total RF lifetime conversion, single-slot stop cancellation with observable `CmdReject` replies, per-vehicle initial `LinkState` snapshots, and one datagram per inner RF frame of at most `383 B` (`#128`, amended by `comms-pivot-ip-mesh`).

## Requirements

### Requirement: Optional 0600 Unix stream socket and 6-byte LE header
The `bblink <-> bbops` IPC server SHALL stay off by default unless `--ground-ipc <path>` is set, opening one `0600` `AF_UNIX` `SOCK_STREAM` socket with no TCP listener, magic, or CRC. Frames SHALL use a 6-byte LE header `[version:u8=1][channel:u8][msg_type:u8][flags:u8=0x00][payload_len:u16<=281]` (`ch`: `0x00=uxs`, `0xFF=control`). IPC metadata is excluded from RF limits; structural errors close the stream.

#### Scenario: Unconfigured socket stays closed and structural framing errors tear down the stream
- **WHEN** `bblink` starts without `--ground-ipc`, or an active stream receives an unknown version, channel (including the retired `0x01`), message type, nonzero flag bit, wrong direction, length mismatch, or `payload_len > 281`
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
Control status payloads (`flags=0x00`, LE; ground `bblink->bbops`, vehicle `bblink->bbnav` for `LinkState` and `bbnav->bblink` for `CmdReject`) SHALL match:
- `0x05 LinkState` (`17 B`): `dest_hash[16]` (nonzero vehicle route), `link_tier:u8` (`2=MeshHighRate`, `0xFF=Unavail`; no other value is emitted)
- `0x06 CmdReject` (`4 B`): `sysid:u8` (raw `0..=255`), `rejected_type:u8` (`0x02|0x03`), `rejected_cmd:u8` (`0x00` for `0x02`; raw `cmd` for `0x03`), `reason:u8` (`1..=6`)

#### Scenario: LinkState and CmdReject layouts round-trip identically across Rust and Go
- **WHEN** Rust `bblink`, Rust `bbnav`, and Go `bbops` encode and decode `LinkState (17 B)` with `link_tier` `2` and `0xFF` (ground `bblink->bbops` and vehicle `bblink->bbnav`) and `CmdReject (4 B)` (ground `bblink->bbops` and vehicle `bbnav->bblink`) with `flags = 0x00`
- **THEN** both frames round-trip bit-exact, `bblink` never emits `link_tier = 3` or a zero `dest_hash`, and any length, `payload_len > 281`, or direction mismatch closes the stream

#### Scenario: Literal CmdReject payloads cover unknown supervisory tags, bad params, velocity, and subsequent valid frames
- **WHEN** mapped `sysid=1` (`Rover`) receives `SupervisoryCmd` with `cmd` `0`, `10`, `255` (`param=0.0`), legged `Stand` (`cmd=7`, `param=0.0`), `Arm` (`cmd=1`, `param=1.0`), `TeleopVelocity` with `vx=NaN`, and unmapped `sysid=0` `cmd=10`, followed by a valid `Hold` on the same stream
- **THEN** `bblink` emits literal 4-byte `CmdReject` payloads `01 03 00 03`, `01 03 0a 03`, `01 03 ff 03`, `01 03 07 03`, `01 03 01 03`, `01 02 00 03`, and `00 03 0a 06` keeping the stream open, and accepts the next valid `Hold`

### Requirement: Normative IPC wire table — UxsTelemetry and TeleopVelocity (ch=0x00)
`ch=0x00` (`flags=0x00`, LE; `sysid:u8` in `1..=254` and timestamps are IPC-only) SHALL carry:
- `0x01 UxsTelemetry` (`bblink->bbops`, `1+N B`, `12<=N<=280`): `sysid:u8` + one valid `0xB1` MAVLink v2 frame (`mavlink-edge`) matching sender `dest_hash` and `sysid`.
- `0x02 TeleopVelocity` (`bbops->bblink`, `34 B` IPC, `20 B` RF): `sysid:u8`, `created_mono_us:u64`, `deadline_mono_us:u64`, `frame:u8` (`1=LOCAL_NED,8=BODY_NED`), finite `vx/vy/vz:3xf32` (`m/s`), finite `yaw_rate:f32` (`rad/s`).

#### Scenario: UxsTelemetry route verification and finite TeleopVelocity validation
- **WHEN** `bblink` receives route-matched vs mismatched/`> 280 B` MAVLink frames, or `TeleopVelocity` with `NaN`, `+Inf`, or `-Inf` in any of `vx`/`vy`/`vz`/`yaw_rate` for frames `1` and `8` while a valid velocity is queued
- **THEN** only route-matched `12..=280 B` MAVLink frames emit on IPC, every non-finite velocity is rejected with `CmdReject(reason=3)` keeping the stream open without replacing the queued velocity or sending RF, and valid velocity encodes `20 B` RF (`rf_op=0x02`, `remaining_ttl_ms`, `frame`, `4xf32`)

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
Per vehicle, `TeleopVelocity` (latest-wins) and `SupervisoryCmd` SHALL each have depth `1`. `Disarm` replaces any pending command; `Hold` and `CrouchSafe` cancel pending non-stops (`Arm`/`Stand`/`Walk`/rigid), `CrouchSafe` replaces `Hold` on legged routes, and identical stops refresh in place. Collisions (`reason=2`, overflow `1`), invalid/domain fields (`3`), bad times (`4`), vel while `Unavailable` (`5`), and unmapped `sysid` (`6`) emit `0x06 CmdReject` on the open stream.

#### Scenario: Observable CmdReject for slot collisions while preserving Disarm-replaces-Arm
- **WHEN** `Disarm` arrives behind `Arm`, `Walk`, `Stand`, `Hold`, or `CrouchSafe`; `CrouchSafe` arrives behind `Arm`, `Walk`, `Stand`, or `Hold`; `Hold`/`CrouchSafe` arrives behind `Disarm`; `Walk`/`NudgeHeading` arrives behind `CrouchSafe`/`Hold`/`RTL`; valid `TeleopVelocity` overwrites a full velocity slot; or `TeleopVelocity` arrives while `Unavailable`
- **THEN** `Disarm` replaces all pending commands and `CrouchSafe` replaces pending non-stops and `Hold` with no displaced `Arm`/`Walk`, refused collisions leave the slot intact and emit `0x06 CmdReject` on the open stream, valid velocity overwrites cleanly, and velocity while `Unavailable` emits `CmdReject(reason=5)`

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

### Requirement: Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03, rigid and legged commands)
`0x03 SupervisoryCmd` (22 B IPC, 8 B RF, `flags=0x00`, LE) SHALL carry `sysid:u8`, `created_mono_us:u64`, `deadline_mono_us:u64`, `cmd:u8`, finite `param:f32` in that order: 1=Arm, 2=Disarm (stop), 3=Hold (stop), 4=RTL, 5=NudgeHeading (`[-pi,pi]` rad, positive clockwise), 6=SetCruiseSpeed (`>0 m/s`, rigid), 7=Stand, 8=Walk, 9=CrouchSafe (`BellyFlopPerch`, legged stop); `param==0.0` on 1..=4,7..=9; domain mismatch emits `CmdReject(reason=3)`. RF: `[0x03, ttl_ms:u16(1..=2000), cmd, param]`.

#### Scenario: Nine supervisory commands enforce exact units, zero unused params, and rigid vs legged domain gating
- **WHEN** rigid (`Rover`) and legged (`Biped`) routes receive valid `1..=9` commands versus unknown `cmd` (`0`, `10`, `255`), non-zero `param` on `1..=4`/`7..=9`, out-of-range `NudgeHeading`/`SetCruiseSpeed`, legged `7..=9` on `Rover`, or rigid `4..=6` on `Biped`
- **THEN** only domain-valid commands with exact units enter the supervisory slot and encode `8 B` RF payloads, while invalid or domain-mismatched commands emit `CmdReject(reason=3)` echoing the raw `cmd` byte, keeping the stream open without mutating the slot

### Requirement: Authenticated session-bound UDP RF envelope and peer ClockSync lifetime bound
`crates/bblink` SHALL bind route, `traffic_class` (`0x00=uxs_c2`, `0xFF=link_ctrl` only), nonzero responder-nonce `session_id` (committed once; no duplicate-confirm reset), `seq`, `tx_mono_us`, and unfragmented `<= 383 B` inner frame under `Ed25519`. Vehicle `bblink` SHALL bound ground time at receipt from the causal upper sample plus guard and skew from `t1` through receipt, down-round positive remaining time at max relative rate, and preserve that absolute vehicle deadline into IPC.

#### Scenario: Signed IP/UDP envelope, stale-session and duplicate-confirm guards, and causal ClockSync expiry bounds
- **WHEN** ground and vehicle `bblink` run over plain IP/UDP with independent clock origins across `traffic_class` `0x00=uxs_c2` and `0xFF=link_ctrl` versus retired `0x01` or `> 383 B` inner frames, and across peer restart (stale `session_id`, replayed `SessionHello`, duplicate `SessionConfirm`)
- **AND** commands face tight-sample fast-ground (`100 ppm`) `Arm` expiry, nonzero RTT, post-signing RF delay past expiry (velocity and `Arm`), or unlocked `ClockSync`, plus queued pre-entry velocity across `Walk -> Stand -> Walk`
- **THEN** `0x00` and `0xFF` authenticate and dispatch cleanly while retired `0x01`, `> 383 B` inner frames, stale sessions, and replayed `Hello` drop without replacing active sessions, and duplicate `Confirm` never resets sequence or clock state
- **AND** vehicle `bblink` rejects expired or unbounded commands (including tight-sample fast-ground `Arm` at true expiry), preserves down-rounded absolute vehicle deadlines to `bbnav` (`17 B` `LinkState`/commands `bblink->bbnav`; telemetry/`CmdReject` `bbnav->bblink`, `payload_len <= 281`), and ground invalidates queued pre-entry velocity on `Walk` transitions
