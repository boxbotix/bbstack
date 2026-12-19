# Design: Ground-node local IPC contract multiplexing UXS C2 and peer COP sync (#128)

Author: `gemini` (`gemini-4-neon`, `high`).

## Context

Inventory opened this session (`main` = `2c50865`):

- `crates/bblink/Cargo.toml:1-11`, `crates/bblink/src/main.rs:1-3`: stub binary depending only on `bbcore` and `bbwire`; `git log -- crates/bblink` confirms no prior RNS or IPC code existed.
- `Cargo.toml:21-32`, `crates/bbnav/Cargo.toml:19-20`: workspace carries `serde`, `postcard`, `crc`, `cobs`, `sha2`, `tokio`, `tokio-serial`.
- `PROVENANCE.md:7-20,31-36`: `Apache-2.0 OR MIT`; Tier 1 lists permitted upstreams, Tier 3 bans GPLv3 (`ArduPilot`, `betaflight`, `iNavFlight`, `cleanflight`); SPDX headers and `THIRD_PARTY_NOTICES` apply when code is imported.
- `docs/ARCHITECTURE.md:19,35,106-111`, `docs/ROADMAP.md:19`: `bblink` owns Wi-Fi / `925 MHz` HaLow (`25-50 Hz` teleop, `300 ms` deadman) and `1 Hz` US915 LoRa supervisory C2; `#90` adds Wire v6 `ArmRequest`; `#168` consumes `#128` in `M2.4`.
- `crates/bbcore/src/mux.rs:10-11`, `docs/architecture/control-mux-and-protocols.md:12,73-76`: `COMPANION_TIMEOUT_US = 200_000`, `TELEOP_DEADMAN_US = 300_000`.
- `crates/bbnav/src/mavlink.rs:94-96,158-174`, `openspec/specs/mavlink-edge/spec.md:6,16-33`: `0xB1` MAVLink v2 (`<= 280 B`), `MAV_FRAME_LOCAL_NED = 1`, `MAV_FRAME_BODY_NED = 8`, `LinkTier::{MeshHighRate = 2, MeshSupervisory = 3}` (`#84` locked out on LoRa).

License check of candidate Reticulum sources (verified 2026-12-19; license metadata only, not a security audit or API fitness sign-off):
- `BeechatNetworkSystemsLtd/Reticulum-rs` (`reticulum` + `reticulum-core`, **MIT**, Copyright (c) 2024 Beechat Network Systems Ltd., `LICENSE` @ `bd885f42f34d9c8f4fc132fed91e9dca4e211fe4`): `ed25519-dalek`/`x25519-dalek`/`aes`/`cbc`/`hkdf`/`hmac`/`sha2`, `UDPInterface`, `Packet`/`Link`/`Destination`; no `RNodeInterface`.
- `KenAKAFrosty/Prns` (**Apache-2.0**, @ `04ecaef60a90e9a12aea252a76ba329935828c6c`): permissive alternative.
- **Rejected under `PROVENANCE.md`:** `markqvist/Reticulum` (non-OSI bespoke Reticulum License, SPDX `NOASSERTION`), `Offline-Protocol/offline-protocol-sdk` (`AGPL-3.0`), `FreeTAKTeam/Reticulum-Community-Hub` (`EPL-2.0`), `ratspeak/rsReticulum` (`NOASSERTION`).

## Goals / Non-Goals

- **Goals:** Keep all RNS crypto/framing/radios in `bblink`; define an interoperable Rust (`bblink`) <-> Go (`bbops`) local IPC wire table, two-sided `Ed25519` handshake with configured unique `destination_hash <-> sysid` routes, deadline-aware P0/P1/P2 admission, and exact `500 B` MTU (`383 B` `ENCRYPTED_MDU`) HaLow fragmentation/cutover rules.
- **Non-Goals:** `semengine`, NATS, CoT XML, or `ardupilotmega` in `bblink`/`bbnav`/`bbpilot`; RTP/H.265 video (`:5600`); Rust implementation or `THIRD_PARTY_NOTICES` edits in `#128` (deferred to `#168` / Phase 4).

## Decisions

### Decision 1 (`OPEN-Q-1`, needs ruling): Ownership and provenance (`PROVENANCE.md`)
- **Option A (Recommended):** Record the pinned MIT candidate (`BeechatNetworkSystemsLtd/Reticulum-rs` @ `bd885f42f34d9c8f4fc132fed91e9dca4e211fe4`) and license evidence for core/UDP reuse in `PROVENANCE.md`. Keep clean-room `RNodeInterface` (`tokio-serial`) and all RNS ownership in `bblink`; apply `THIRD_PARTY_NOTICES` and file SPDX obligations when `#168`/Phase 4 imports code.
  - *Cost & blast radius:* Docs-only `PROVENANCE.md` Tier-1 row in `#128`; leaves `#![no_std]` crates, `bbnav`, and `bbops` RNS-free. *Forecloses:* Zero-external-RNS-dependency footprint in `bblink`.
- **Option B:** 100% clean-room RNS framing/links in `bblink` directly over RustCrypto crates (`ed25519-dalek`, `x25519-dalek`, `aes`, `cbc`, `hmac`, `hkdf`, `sha2`).
  - *Cost & blast radius:* No external RNS crate, but requires implementing and interop-testing RNS announce/link/path-table logic before `#168`. *Forecloses:* Reusing an existing MIT Rust RNS stack in `M2.4`.
- **Adopter seam:** Only `bblink` owns RNS and `/dev/ttyACM*`; doing nothing keeps `bblink` a stub and blocks `#168`.

### Decision 2 (`OPEN-Q-2`, needs ruling): Local wire (`bblink` Rust <-> `bbops` Go)
- **Option A (Recommended):** Use one optional `0600` Unix stream socket (`--ground-ipc <path>`), off by default, carrying bounded fixed little-endian frames with no TCP listener, no stream magic, and no redundant CRC. Header (`6 B`, IPC-only, not counted in RF limits): `version: u8 (1)`, `channel: u8`, `msg_type: u8`, `flags: u8`, `payload_len: u16 LE` (`<= 4112`). Any unknown version/channel/type/flag, length mismatch, or `payload_len > 4112` closes the stream.

| `ch` | `type` | Dir | `flags` | IPC payload layout (LE; IPC routing prefix excluded from RF `383 B` limit) |
| :--- | :--- | :--- | :--- | :--- |
| `0xFF` | `0x01` `Hello` | `bbops->bblink` | `0x00` | `64 B`: `client_pubkey[32]`, `client_nonce[32]` |
| `0xFF` | `0x02` `Challenge` | `bblink->bbops` | `0x00` | `128 B`: `server_pubkey[32]`, `server_nonce[32]`, `server_sig[64]` |
| `0xFF` | `0x03` `Auth` | `bbops->bblink` | `0x00` | `64 B`: `client_sig[64]` |
| `0xFF` | `0x04` `Ready` | `bblink->bbops` | `0x00` | `0 B` |
| `0xFF` | `0x05` `LinkState` | `bblink->bbops` | `0x00` | `24 B`: `dest_hash[16]` (`[0;16]`=COP), `link_tier:u8` (`2=HaLow,3=LoRa,0xFF=Unavail`), `pli_suppressed:u8` (`0/1`), `max_cop_payload:u16` (`{0,382,4096}`), `cop_budget_bps:u32` |
| `0x00` | `0x01` `UxsTelemetry` | `bblink->bbops` | `0x00` | `1+N B` (`1<=N<=383`): `sysid:u8` (`1..=254`, IPC) + raw `0xB1` MAVLink v2 bytes (`<=280 B`, `mavlink-edge` spec) |
| `0x00` | `0x02` `TeleopVelocity` | `bbops->bblink` | `0x00` | `25 B` (`24 B` RF): `sysid:u8` (IPC) + `op:u8(2)`, `seq:u32`, `frame:u8` (`1=LOCAL_NED,8=BODY_NED`), `ttl_ms:u16` (`1..=300`), `vx/vy/vz/yaw_rate:4xf32` (finite) |
| `0x00` | `0x03` `SupervisoryCmd` | `bbops->bblink` | `0x00` | `13 B` (`12 B` RF): `sysid:u8` (IPC) + `op:u8(3)`, `seq:u32`, `cmd:u8` (`1=Arm,2=Disarm,3=Hold,4=RTL,5=NudgeHeading,6=SetCruiseSpeed,7=Stand,8=Walk,9=CrouchSafe,10=BellyFlopPerch`), `ttl_ms:u16` (`1..=2000`), `param:f32` (finite) |
| `0x01` | `0x01` `CopEnvelope` | `both` | `0x01=P1,0x02=P2` | `16+N B` (`1<=N<=4096`): `peer_dest_hash[16]` (`[0;16]`=COP group, IPC) + opaque `semengine#847`/watermark bytes (`N` counted against RF) |

  - *Cost & blast radius:* Single UDS listener, bit-exact Rust/Go framing (`flags` byte `3` unambiguously marks `P1`/`P2` PLI), zero open socket by default. *Forecloses:* Remote/TCP IPC without a future proposal.
- **Option B:** `127.0.0.1` TCP + `postcard` structs with stream magic and `CRC-32C`.
  - *Cost & blast radius:* Requires a Go `postcard` codec, adds redundant stream framing, and exposes a host-local TCP port. *Forecloses:* UDS `0600` isolation and minimal fixed-LE parity.
- **Adopter seam:** Unconfigured `bblink` opens no IPC socket and standalone `bbops` runs unchanged; configured peers must follow the exact wire table above.

### Decision 3 (`OPEN-Q-3`, needs ruling): Identity and route binding
- **Option A (Recommended):** `bbops` checks the configured `bblink` `Ed25519` public key and `bblink` checks the authorized `bbops` `Ed25519` public key before accepting nonce-bound proofs (`b"bblink-ipc-v1-srv"||c_nonce||s_nonce||c_pub`, `b"bblink-ipc-v1-cli"||s_nonce||c_nonce||s_pub`; `2_000 ms` timeout), rejecting unknown keys and any premature data. Bind each vehicle via a startup-configured unique bijective `destination_hash[16] <-> (sysid: 1..=254, VehicleDomain)` table (fail closed on duplicate or unknown route; no dynamic peer-table protocol); `LinkState` updates tier independently of identity.
  - *Cost & blast radius:* Two-sided trust prevents local spoofing; static unique table eliminates collision/eviction ambiguity. *Forecloses:* Dynamic runtime vehicle discovery until a caller specifies ownership/collision rules.
- **Option B:** UDS `0600` trust only with unsigned `Hello` and dynamic peer-table updates.
  - *Cost & blast radius:* Drops cryptographic mutual identity and adds unspecified discovery collision semantics. *Forecloses:* Mutual key verification.
- **Adopter seam:** Operators provision both public keys and the unique route map; unauthenticated or unmapped peers are rejected.

### Decision 4 (`OPEN-Q-4`, needs ruling): Scheduling, admission, and `500 B` MTU fragmentation
- **Option A (Recommended):** Bound all queued work: per-vehicle `TeleopVelocity` depth `1` (latest-wins, `ttl_ms <= 300`), `SupervisoryCmd` depth `2` (`ttl_ms <= 2000`; `Disarm`/`Hold`/`CrouchSafe` preempt non-stop queued cmds), per-peer `P1` depth `4` (global `16`, `10 s` TTL, drop oldest on overflow) and `P2` depth `1` (global `16`, `1 s` TTL; dropped immediately at IPC ingress on `pli_suppressed = 1` or `cop_budget_bps = 0` so bulk IPC backlogs never stall P0 reads). At each send, check live tier, destination, and freshness: discard expired velocity even without a replacement, purge it on LoRa/`Unavailable` cutover, and never replay on recovery. Serve ready P0 first; admit a `P1`/`P2` RF packet only if `now + t_air(pkt) <= t_next_p0` (if spare time is unknown or link `Unavailable`, grant `cop_budget_bps = 0`). Emit `LinkState` once after `Ready` and on change; `bbops` suppresses `P2` immediately on `pli_suppressed = 1` and `bblink` enforces unilaterally. Keep P0 and LoRa single-packet (`<= 383 B` `ENCRYPTED_MDU`; LoRa `P1` `<= 382 B` after `1 B` `ch1_kind`). On `MeshHighRate`, `CopEnvelope` `382 < N <= 4096` MUST split into `<= 11` fragments of `9 B` header (`ch1_kind:u8 {0x11,0x12}`, `msg_id:u32`, `frag_idx:u8`, `frag_total:u8`, `total_len:u16`) + `<= 374 B` chunk (`<= 383 B`); reassemble `1` in-progress object per sending peer (global cap `8` peers = `32 KiB`, `10 s` expiry, exact length/count checks) and discard queued outbound fragments on LoRa/`Unavailable` cutover.
  - *Cost & blast radius:* Prevents P1 airtime overrun into P0 deadlines, stops stale command replay, and bounds memory cleanly. *Forecloses:* Objects `> 4096 B` or per-peer fragment interleaving.
- **Option B:** Unfragmented `<= 382 B` on both channels with fixed `75%/25%` airtime split.
  - *Cost & blast radius:* Leaks chunking into `bbops` and allows an in-flight P1 packet to miss a P0 deadline. *Forecloses:* Transparent `4096 B` HaLow catch-up and deadline-based admission.
- **Adopter seam:** `bbops` must immediately suppress `P2` on `pli_suppressed = 1` and respect `max_cop_payload`/`cop_budget_bps`; if `bbops` lags, `bblink` drops `P2` and gates `P1` unilaterally so P0 deadlines hold.

## Risks / Trade-offs

- License verification of `Reticulum-rs` (`0.1.0`) is not a security audit or API fitness proof; `#168` must evaluate its actual crypto/API behavior and pin exact versions when importing code.
- Airtime estimates (`t_air`, `t_next_p0`) and `4096 B` HaLow fragmentation throughput are `modelled` from `500 B` MTU (`383 B` `ENCRYPTED_MDU`) arithmetic and remain unverified on hardware until `#168` and Phase 4.
- Standing `#31`/`#32`/`#41`/`#90` safety rules hold unchanged (`bblink` never bypasses `bbnav`/`CommandMux` arming preconditions or `300 ms` deadman).

## Migration Plan

Once `proposal.md`, `design.md`, and `specs/bblink-ipc/spec.md` are approved at the `ateam state spec-queue` digest, `#128` records the approved `PROVENANCE.md` entry, cross-links `docs/architecture/control-mux-and-protocols.md`, and archives `openspec/changes/bblink-ground-ipc-128/` into `openspec/specs/bblink-ipc/spec.md`. Implementation and code-import provenance notices proceed in `#168` and Phase 4. Rollback: plain `git revert`.

## Open Questions

- **OPEN-Q-1 (needs ruling):** Adopt Option A (record MIT `Reticulum-rs` candidate for core/UDP + clean-room `RNodeInterface`) or Option B (100% clean-room RNS over RustCrypto)? **Recommended: Option A.**
- **OPEN-Q-2 (needs ruling):** Adopt Option A (one optional `0600` UDS stream socket + fixed-LE wire table without magic/CRC) or Option B (`127.0.0.1` TCP + `postcard`)? **Recommended: Option A.**
- **OPEN-Q-3 (needs ruling):** Adopt Option A (two-sided `Ed25519` trust anchors + configured unique `destination_hash <-> sysid` binding) or Option B (UDS-only trust + dynamic peer table)? **Recommended: Option A.**
- **OPEN-Q-4 (needs ruling):** Adopt Option A (deadline-aware admission, velocity purge/no-replay, `9 B` header / `374 B` HaLow fragmentation `<= 4096 B`, cutover discard) or Option B (unfragmented `<= 382 B` + fixed percentage split)? **Recommended: Option A.**
