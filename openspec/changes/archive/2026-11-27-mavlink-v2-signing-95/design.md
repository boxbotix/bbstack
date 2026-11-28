# Design: `mavlink-v2-signing-95`

Architect: `claude` (`opus`, `high`)

## Context

Inventory at `c1ba7d9`, every file opened in this session:
- #41 rulings: a network bind is telemetry-only until signing; "a peer can never claim a tier"; no allowlist. #41 reference comment lists the MAVLink-M signing rules #95 adopts. #31: keys and provisioning-only settings are set over a local channel, never over the trunk.
- `crates/bbnav/src/mavlink.rs:30`: `MAVLINK_V2_MAX_FRAME_LEN = 267`; `:1245` parser capacity derives from it. `:1020-1023` (`decode_frame`) and `:1274-1278` (`MavlinkStreamParser`) reject any non-zero `incompat_flags`. `:966-967` encode writes zero flags.
- `:1349-1358`: `EdgeIngress { LoopbackTrusted, UntrustedNetworkTelemetryOnly }`; shortcut markers `:130`, `:1356` name #95. `:1428-1438` startup warning. `:1650-1680` `new()` takes `ingress`, fixed for life.
- `:2009-2033`: on the untrusted variant an addressed `#76` gets `MAV_RESULT_DENIED`; everything else is dropped. `:2159-2161`: `ARM_DISARM` denied on every ingress until #90. `:2163-2168` `NAV_LOITER_UNLIM` -> `HoldPosition`; `:2169-2187` `DO_SET_MODE` -> Hold / zeroed Teleop / zeroed Autonomous. `:1780-1789` `next_frame` stamps outbound frames.
- `SETUP_SIGNING` (#256) is not in the 9-message allowlist, so the decoder already rejects it.
- Algorithm source: MAVLink developer guide `en/guide/message_signing.md` at `mavlink/mavlink-devguide@398db5d` (CC BY 4.0): flag `0x01`; trailer `link_id` (1) + timestamp (6, 10 µs since 2015-01-01) + signature (6); `signature = first 48 bits of SHA-256(key[32] + header + payload + CRC + link_id + timestamp)`; streams keyed by `(sysid, compid, link_id)`; reject older-than-stream, bad signature, or more than 60 s behind local; never update timestamps from a badly signed frame; keys never in parameters or logs; strip signatures before telemetry logging. `SETUP_SIGNING` fields from `mavlink/mavlink@ecb6b2c` `common.xml:6891-6897` (MIT).
- `PROVENANCE.md:14` lists `mavlink/mavlink` only. `Cargo.lock`: `sha2 0.10.9` already built, pulled by `foxglove`. `crates/bbnav/Cargo.toml:9-20` has no direct hash dependency.

## Goals / Non-Goals

- **Goals:** verified signed frames on a keyed network bind are judged by loopback rules; everything else on that bind is silently dropped; replay protection whose state only a verified frame can change; start/stop clock discipline; local-only key; #95's DoD tests.
- **Non-Goals:** encryption; trunk authentication; CLI flags (#24); arming (#90); `SETUP_SIGNING` support; persisting timestamps; key rotation without restart; accepting badly signed frames for any purpose.

## Decisions

### Decision 1 (`OPEN-Q-1`): how a verified frame gains trust
- **A (recommended):** add `EdgeIngress::NetworkSigned`, chosen at construction only when a network bind is given a loaded key. A sans-I/O `SigningVerifier` sits between parser and adapter and returns `FrameAuth::{Unsigned, Verified { link_id, timestamp }}`. On `NetworkSigned` only `Verified` frames enter the existing loopback-rule path; others return an empty `InboundOutcome` (no ACK). `LoopbackTrusted` is unchanged for unsigned frames; a signed frame on loopback is verified when a key is loaded and dropped otherwise. *Cost:* about 250 LoC plus tests. *Blast radius:* `bbnav::mavlink`. *Forecloses:* mixing signed and unsigned command sources on one network socket.
- **B:** keep two variants and pass a per-frame auth flag that upgrades `UntrustedNetworkTelemetryOnly` frames. *Cost:* slightly less. *Forecloses:* nothing, but the startup warning and `ingress()` can no longer say whether a socket accepts commands.
- **Adopter seam:** #24 loads the key, calls `MavlinkUdpBind::resolve_signed(addr, allow_network)` and `MavlinkEdgeAdapter::new_signed`; a loopback process that holds the key uses `new_keyed_loopback`. Without a key it gets today's telemetry-only bind. Doing nothing keeps today's behaviour. As built (review round 1): `ReceivedFrame` is decoder-built and read-only, and `MAV_CMD_USER_1` needs `LoopbackTrusted`.

### Decision 2 (`OPEN-Q-2`): key provisioning
- **A (recommended):** `MavlinkSigningKey::load(path)` reads exactly 32 raw bytes, refuses a file readable by group or other (Unix mode `& 0o077 != 0`) or of the wrong length, and has a redacted `Debug` and no `Display`/`Serialize`. `SETUP_SIGNING` stays rejected on every ingress. Rotation is replace-file-and-restart. *Cost:* about 40 LoC. *Forecloses:* setting a key from a GCS.
- **B:** also accept `SETUP_SIGNING` on loopback and write the key file. *Cost:* durability code plus a write path for the secret. *Forecloses:* nothing, but any loopback process (including SITL) could replace the key.
- **Adopter seam:** a load error is fatal at startup, never a silent fall-back to unsigned.

### Decision 3 (`OPEN-Q-3`): replay stream table
- **A (recommended):** fixed 64 entries of `(sysid, compid, link_id) -> last timestamp`. Only a frame whose signature verifies may create or advance an entry. A frame is accepted only if its timestamp is greater than its stream's last; a new stream's first frame only if not more than 60 s behind local time. When full, a new stream's frames are dropped and existing streams continue. Not persisted. *Cost:* fixed array, linear scan. *Forecloses:* more than 64 signed senders per socket.
- **B:** LRU eviction. *Forecloses:* nothing, but an evicted stream's last 60 s of frames become replayable.
- **C:** unbounded map. *Forecloses:* a memory bound against a key holder.
- **Adopter seam:** none; the table is internal.

### Decision 4 (`OPEN-Q-4`): clock discipline, start versus stop
- **A (recommended):** the caller supplies local signing time (`now_signing_ts`, 10 µs units since 2015-01-01, from the system clock). Incoming timestamps never move local time, a deliberate departure from the guide's "should", so a key holder with a bad clock cannot push others out of the window. Start commands (`DO_SET_MODE` to Teleop or Autonomous, every `#84`, and `ARM` once #90 lands) also require `|frame_ts - now_signing_ts| <= 5 s`. Stop commands (`NAV_LOITER_UNLIM`, `DO_SET_MODE` to Hold, and `DISARM` once #90 lands) need only signature and replay checks. A signed GCS `HEARTBEAT` counts as liveness on the same terms as a stop. *Forecloses:* driving a vehicle whose clock is unset.
- **B:** one 60 s window for every command. *Forecloses:* nothing, but a captured start is replayable after a reboot clears the table.
- **C:** a 5 s window for every command. *Forecloses:* remote hold when clocks disagree.
- **Adopter seam:** #24 passes `SystemTime::now()` converted with the 1_420_070_400 s epoch offset; a clock before 2015 yields 0 and every start is refused.

### Decision 5 (`OPEN-Q-5`): outbound frames
- **A (recommended):** on `NetworkSigned`, every outbound frame sets flag `0x01` and carries a trailer with the socket's link ID (a constructor parameter) and timestamp `max(now_signing_ts, last_sent + 1)`. Loopback output stays unsigned. *Forecloses:* nothing.
- **B:** leave outbound unsigned. *Forecloses:* GCSs that drop unsigned traffic.

### Decision 6 (`OPEN-Q-6`): provenance
- **A (recommended):** add a `PROVENANCE.md` row and a `THIRD_PARTY_NOTICES` attribution for the developer guide (documentation, CC BY 4.0, `398db5d`); depend on `sha2 = "0.10"` (RustCrypto, MIT OR Apache-2.0, already in `Cargo.lock`). Golden vectors come from Python `hashlib`, not from any MAVLink library.
- **B:** hand-write SHA-256. *Forecloses:* nothing, and adds an unreviewed crypto primitive.

### Decision 7 (`OPEN-Q-7`, review round 1): replay across a companion restart
The table lives in memory. After a restart, a frame captured shortly before it passes the new-stream check once per stream: a stop within 60 s, and a start within 5 s of its own timestamp (the clock bound). A replayed `#84` drives for at most 300 ms before the deadman clamps it; a replayed mode switch restores that mode with zero velocity.
- **A:** accept and document this; `// shortcut:` on `ReplayTable`; a restart-boundary test showing a replayed start is accepted by a fresh adapter. *Cost:* a test. *Forecloses:* nothing.
- **B (ruled, `sha256:800b00a6f47c`):** the adapter records the first set local signing time it sees as its start watermark and drops any signed start timestamped at or before it; stops and heartbeats are honoured from the first frame. A capture made before the restart predates the watermark only if the sender's clock was not ahead of the companion's (see Decision 8). A genuine sender whose clock lags the companion's is refused for at most that lag (under 5 s) after a restart. *Cost:* one field, about 10 LoC, a restart-boundary test. *Forecloses:* nothing; stop replay (worst effect a hold) remains.
- **C:** persist a high-water timestamp per stream to the companion's disk. *Cost:* a durability path (write cadence, torn writes) and a design-track review of its own. *Forecloses:* nothing; closes stop replay too.
- **Adopter seam:** none for A or B; C adds a state-file path #24 must supply. As built (review round 2): `handle_inbound_received` samples the local clock before any packet check, and only a set 48-bit time (`1..=0xFFFF_FFFF_FFFF`) becomes the watermark; with none set, signed starts are refused.

### Decision 8 (`OPEN-Q-8`, review round 2): a sender clock ahead of the companion's
The clock bound admits a sender up to 5 s ahead. A start such a sender sent at real time `r` carries `r + d` (`d <= 5 s`). If the companion restarts and first reads its clock before `r + d`, the captured start is later than the watermark and passes once per stream, so Decision 7's guarantee holds only for `d <= 0`.
- **A (recommended):** refuse a signed start unless its timestamp is more than 5 s past the watermark (the full admitted skew). Every capture sent before the restart is then refused, provided the companion's clock does not step backward across it. *Cost:* one comparison, tests at skew −5 s, 0 and +5 s and at the boundary. *Forecloses:* signed motion for the first 5 s after each companion restart (10 s for a sender 5 s behind, about 0 for one 5 s ahead); holds still work at once.
- **B:** keep the watermark as built and narrow the guarantee: a start accepted before a restart from a sender ahead by `d` stays replayable once per stream when the restart completes within `d`. *Cost:* spec wording, `// shortcut:`, a test showing it. *Forecloses:* nothing.
- **C:** persist per-stream high-water timestamps (Decision 7 C). *Cost:* a durability path. *Forecloses:* nothing; closes stop replay too.
- **Adopter seam:** none for A or B; under A an operator sees remote motion commands ignored for about 5 s after a companion restart.

## Physical outcomes (`.agents/rules/safety-path.md`)

| Case | Edge | Vehicle |
| --- | --- | --- |
| Loopback, or network bind without a key | unchanged | unchanged from today (#41 rows) |
| Keyed bind, signed fresh `NAV_LOITER_UNLIM` or `DO_SET_MODE` Hold, sender clock not over 60 s behind | ACCEPTED, Hold staged | with companion authority: quad holds position, rover and boat stop and hold; RC P1 still overrides |
| Keyed bind, signed fresh Teleop/Autonomous mode or `#84`, clocks within 5 s | accepted as on loopback | follows the velocity command; 300 ms deadman clamps to zero |
| Same, clocks more than 5 s apart, or companion clock unset | dropped, no reply, replay state unchanged | keeps its current command; a lapsed teleop stream clamps to zero within 300 ms |
| Companion restarted; a signed start recorded before it is resent, sender clock not ahead (as built, 7B) | dropped | no effect |
| Same, sender clock ahead by `d <= 5 s` and restart within `d` (`OPEN-Q-8`) | 8A, 8C: dropped; 8B: accepted once per stream | 8A, 8C: no effect; 8B: restores that mode with zero velocity, or drives up to 300 ms on a replayed setpoint |
| First 5 s after a companion restart, fresh signed start from a synchronised ground station | 8A: dropped; 8B, 8C: accepted | 8A: keeps its current command until the operator resends; holds work |
| Companion restarted; a signed hold recorded under 60 s earlier is resent | A and B: accepted once per stream; C: dropped | A and B: holds as above; C: no effect |
| Keyed bind, signed `MAV_CMD_USER_1` | DENIED | no fault injected |
| Keyed bind, signed `ARM_DISARM` 0 or 1 | DENIED (loopback rule until #90) | no arm or disarm |
| Keyed bind, unsigned, wrong-key, replayed or table-full frame, including stops | dropped, no reply, replay state unchanged | no effect; continues current behaviour |
| Network bind with a key file that is missing, short or world-readable | companion exits before the trunk opens | as #41 "network address, no override": RC keeps P1; if armed and handed over, P4 runs the #32 action |

Evidence for every row is `modelled` by host tests. Nothing is `measured` on hardware.

## Test plan (independent oracles)

- Signature golden vector: fixed key, header, payload, CRC, link ID and timestamp; expected 6 bytes are literals from `python3 -c 'import hashlib; ...'`, command recorded in the test. Wrong design it catches: hashing the trailer's signature bytes or omitting the CRC.
- Parser: a signed heartbeat at every chunk size decodes with its trailer; retained bytes stay below 280; a truncated trailer waits; flags other than `0x01` still resync.
- #95 DoD: on `NetworkSigned`, unsigned and wrong-key `ARM_DISARM` produce no frames and no command; the correctly signed one gets the same DENIED ack loopback gives, and a signed `DO_SET_MODE` Hold gets the same ACCEPTED and staged mode as loopback.
- #95 DoD: replaying a verified frame is dropped; a forged frame with a far-future timestamp is dropped and a genuine frame timestamped between the last genuine one and the forgery is then accepted.
- Clock: a start 6 s off is dropped and a stop 6 s off is accepted; table full drops stream 65 and keeps stream 1. Key loader: 31 and 33 bytes and mode `0o644` fail; `Debug` contains no key byte.
- `cargo mutants -p bbnav -f crates/bbnav/src/mavlink.rs` scoped to the verifier, parser trailer path and ingress gate.

## Risks / Trade-offs

- **Shared secret:** any key holder can sign as any system ID. Keys are per deployment and replaced when a holder is lost (MAVLink-M, #41 comment).
- **Restart replay:** with the table cleared, a stop captured in the last 60 s can be replayed once per stream (worst effect a hold). Starts are closed by the watermark for senders not ahead of the companion's clock; `OPEN-Q-8` decides the ahead case. Options A and B of Decision 8 assume the companion's clock never steps backward across a restart.
- **#101 overlap:** textual only in `DO_SET_MODE`.

## Migration Plan

1. Parser trailer, raised bound, verifier and replay table with tests.
2. `NetworkSigned`, outbound signing, key loader, re-exports, provenance and dependency.
3. Update the `:130` and `:1356` shortcuts, archive the delta and run `task verify`.

## Open Questions

`OPEN-Q-1` to `OPEN-Q-6`: ruled A (coby, 2026-11-27, `sha256:c9804342aaeb`). `OPEN-Q-7`: ruled B (coby, 2026-11-27, `sha256:800b00a6f47c`). `OPEN-Q-8` needs an owner ruling; the recommendation is A.
