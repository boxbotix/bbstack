# Design: Ground-node local IPC contract multiplexing UXS C2 and peer COP sync (#128)

Author: `gemini` (`gemini-4-neon`, `high`).

## Context

Inventory opened this session (`main` = `2c50865`):

- `crates/bblink/Cargo.toml:1-11`, `crates/bblink/src/main.rs:1-3`: stub binary depending only on `bbcore` and `bbwire`; `git log -- crates/bblink` confirms no prior RNS or IPC code existed.
- `Cargo.toml:21-32`, `crates/bbnav/Cargo.toml:19-20`: workspace carries `serde`, `postcard`, `crc`, `cobs`, `sha2`, `tokio`, `tokio-serial`.
- `PROVENANCE.md:7-20,31-36`: `Apache-2.0 OR MIT`; Tier 1 lists permitted upstreams, Tier 3 bans GPLv3 (`ArduPilot`, `betaflight`, `iNavFlight`, `cleanflight`); SPDX headers and `THIRD_PARTY_NOTICES` apply when code is imported.
- `docs/ARCHITECTURE.md:19,35,106-111`, `docs/ROADMAP.md:19`: `bblink` owns Wi-Fi / `925 MHz` HaLow (`300 ms` deadman teleop) and `1 Hz` US915 LoRa supervisory C2; `#90` adds Wire v6 `ArmRequest`; `#168` consumes `#128` in `M2.4`.
- `crates/bbcore/src/mux.rs:10-11`, `docs/architecture/control-mux-and-protocols.md:12,73-76`: `COMPANION_TIMEOUT_US = 200_000`, `TELEOP_DEADMAN_US = 300_000`.
- `crates/bbnav/src/mavlink.rs:34-40,94-96,158-174`, `openspec/specs/mavlink-edge/spec.md:6,16-33`: `0xB1` MAVLink v2 (`12..=280 B`), `MAV_FRAME_LOCAL_NED = 1`, `MAV_FRAME_BODY_NED = 8`, `LinkTier::{MeshHighRate = 2, MeshSupervisory = 3}` (`#84` locked out on LoRa).

License check of candidate Reticulum sources (verified 2026-12-19; license metadata only, not a security audit or API fitness sign-off):
- `BeechatNetworkSystemsLtd/Reticulum-rs` (`reticulum` + `reticulum-core`, **MIT**, Copyright (c) 2024 Beechat Network Systems Ltd., `LICENSE` @ `bd885f42f34d9c8f4fc132fed91e9dca4e211fe4`): `ed25519-dalek`/`x25519-dalek`/`aes`/`cbc`/`hkdf`/`hmac`/`sha2`, `UDPInterface`, `Packet`/`Link`/`Destination`; no `RNodeInterface`.
- `KenAKAFrosty/Prns` (**Apache-2.0**, @ `04ecaef60a90e9a12aea252a76ba329935828c6c`): permissive alternative.
- **Rejected under `PROVENANCE.md`:** `markqvist/Reticulum` (non-OSI bespoke Reticulum License, SPDX `NOASSERTION`), `Offline-Protocol/offline-protocol-sdk` (`AGPL-3.0`), `FreeTAKTeam/Reticulum-Community-Hub` (`EPL-2.0`), `ratspeak/rsReticulum` (`NOASSERTION`).

## Goals / Non-Goals

- **Goals:** Keep all RNS crypto/framing/radios in `bblink`; publish one normative wire table in `specs/bblink-ipc/spec.md` for Rust (`bblink`) <-> Go (`bbops`) interop, two-sided `Ed25519` authentication with individually unique nonzero `dest_hash` and `sysid` routes, creation-time monotonic deadlines with pre-recovery stream discard and single-slot stop cancellation, deadline-aware P0/P1/P2 admission, and exact `500 B` MTU (`383 B` `ENCRYPTED_MDU`) HaLow fragmentation and cutover rules.
- **Non-Goals:** `semengine`, NATS, CoT XML, or `ardupilotmega` in `bblink`/`bbnav`/`bbpilot`; RTP/H.265 video (`:5600`); zero-address COP group broadcast; legged posture tags outside `#128`'s six commands; Rust code or `THIRD_PARTY_NOTICES` edits in `#128`.

## Decisions

### Decision 1 (`OPEN-Q-1`, needs ruling): Ownership and provenance (`PROVENANCE.md`)
- **Option A (Recommended):** Record pinned MIT `BeechatNetworkSystemsLtd/Reticulum-rs` (`bd885f42f34d9c8f4fc132fed91e9dca4e211fe4`) as the single Tier-1 candidate in `PROVENANCE.md` (recording a candidate does not commit `#168` to importing it). Keep clean-room `RNodeInterface` (`tokio-serial`) and all RNS ownership in `bblink`; apply `THIRD_PARTY_NOTICES` and SPDX headers when `#168`/Phase 4 imports code.
  - *Cost & blast radius:* Docs-only `PROVENANCE.md` Tier-1 row in `#128`; leaves `#![no_std]` crates, `bbnav`, and `bbops` RNS-free. *Forecloses:* Zero-external-RNS-dependency footprint if `#168` imports it.
- **Option B:** 100% clean-room RNS framing/links in `bblink` directly over RustCrypto crates (`ed25519-dalek`, `x25519-dalek`, `aes`, `cbc`, `hmac`, `hkdf`, `sha2`).
  - *Cost & blast radius:* No external RNS crate, but requires implementing and interop-testing RNS announce/link/path-table logic before `#168`. *Forecloses:* Reusing an existing MIT Rust RNS stack in `M2.4`.
- **Adopter seam:** Only `bblink` owns RNS and `/dev/ttyACM*`; doing nothing keeps `bblink` a stub and blocks `#168`.

### Decision 2 (`OPEN-Q-2`, needs ruling): Local wire (`bblink` Rust <-> `bbops` Go)
- **Option A (Recommended):** Use one optional `0600` Unix stream socket (`--ground-ipc <path>`), off by default, with no TCP listener, magic, or CRC, governed by the **single normative wire table in `specs/bblink-ipc/spec.md`** (`6 B` LE header `[version:u8=1][channel:u8][msg_type:u8][flags:u8][payload_len:u16<=4112]`; IPC headers, `sysid`, monotonic timestamps, and `peer_dest_hash` excluded from RF `383 B` limits; `flags` byte `3` marks `0x01=P1`/`0x02=P2` on `ch=0x01`; `UxsTelemetry` carries one valid `12..=280 B` `0xB1` MAVLink v2 frame matching the configured route; `TeleopVelocity` and the six `#128` `SupervisoryCmd` values carry exact SI units, `0.0` unused params, and no unused sequence fields).
  - *Cost & blast radius:* One normative source of truth surviving OpenSpec archive; bit-exact Rust/Go framing; zero open socket by default. *Forecloses:* Remote/TCP IPC or extra command tags without a follow-up spec delta.
- **Option B:** `127.0.0.1` TCP + `postcard` structs with stream magic and `CRC-32C`.
  - *Cost & blast radius:* Requires a Go `postcard` codec, adds redundant stream framing, and exposes a host-local TCP port. *Forecloses:* UDS `0600` isolation and minimal fixed-LE parity.
- **Adopter seam:** Unconfigured `bblink` opens no IPC socket and standalone `bbops` runs unchanged; configured peers implement the normative table in `specs/bblink-ipc/spec.md`.

### Decision 3 (`OPEN-Q-3`, needs ruling): Identity and route binding
- **Option A (Recommended):** `bbops` checks the configured `bblink` `Ed25519` key and `bblink` checks the authorized `bbops` `Ed25519` key before accepting nonce-bound proofs (`2_000 ms` timeout; transcripts normative in `specs/bblink-ipc/spec.md`), rejecting unknown keys and premature data. Startup configures vehicle routes where **each nonzero `dest_hash[16]` and each `sysid` (`1..=254`) is individually unique** and `VehicleDomain` is route metadata; `[0;16]` is reserved strictly for COP `LinkState`. `CopEnvelope` uses explicit configured nonzero peer `dest_hash` (no zero-address group send) and authenticates inbound sender `dest_hash`. No dynamic peer-table discovery; `LinkState` updates tier independently of identity.
  - *Cost & blast radius:* Prevents same-`sysid` cross-domain ambiguity and local spoofing; removes unspecified group fan-out and discovery rules. *Forecloses:* Runtime discovery or group broadcast until a caller specifies them.
- **Option B:** UDS `0600` trust only with unsigned `Hello` and dynamic peer-table updates.
  - *Cost & blast radius:* Drops mutual cryptographic identity and adds unspecified discovery collision semantics. *Forecloses:* Two-sided key verification.
- **Adopter seam:** Operators configure both public keys, unique vehicle routes, and explicit COP peers; duplicates, zero-address sends, or unknown peers fail closed.

### Decision 4 (`OPEN-Q-4`, needs ruling): Deadlines, scheduling, stop cancellation, and `500 B` MTU fragmentation
- **Option A (Recommended):** Start command expiry at creation on the shared host `CLOCK_MONOTONIC` (`created_mono_us`, `deadline_mono_us` carried across IPC); reject `created_mono_us` later than host monotonic read time; at RF dispatch drop expired commands, compute `remaining_ttl_ms = floor((deadline_mono_us - tx_now_us) / 1000)` for both commands, and drop zero without transmitting. Reject velocity throughout LoRa/`Unavailable`, record `last_high_rate_entry_mono_us`, and discard pre-recovery velocity (`created_mono_us < last_high_rate_entry_mono_us`) even across delayed UDS reads. `bbops` flushes P0 before every new bulk write and bounds outstanding `ch=0x01` UDS bytes to `<= 8 KiB` (`< 1 ms` local write vs `33 ms` P0 slot); `bblink` drains/drops excess or suppressed bulk on read without waiting for RF capacity. Use a **single `SupervisoryCmd` slot (`depth 1`)** per vehicle: a stop (`Disarm`/`Hold`) cancels pending non-stop commands including `Arm` (never send displaced `Arm` after `Disarm`), non-stop never evicts a stop, and overflow rejects explicitly. Per-peer `P1` depth `4` (global `16`, `10 s` TTL, drop oldest); `P2` depth `1` latest-wins per peer (global `16`, evict oldest-arrived peer at cap, `1 s` TTL; `pli_suppressed = 1` on LoRa and `Unavailable`). On each shared radio, `t_next_p0` is the earliest reserved C2 or health service time, including when P0 is currently empty (reserved at active `10-30 Hz` HaLow cadence and `1 Hz` on LoRa); at each packet or fragment serve ready P0 first, and defer or drop bulk if the reservation or full occupied time is unknown (`cop_budget_bps = 0`) or if transmission would finish after `t_next_p0`. Emit `LinkState` after `Ready` and on change; both sides enforce PLI suppression. On RF (`<= 383 B` `ENCRYPTED_MDU`), use distinct LE kind bytes (`0x01`/`0x02` single `P1`/`P2` `<= 382 B`; `0x11`/`0x12` HaLow-only fragmented `P1`/`P2` for `382 < N <= 4096` with `9 B` header, 0-based `frag_idx`, exact `374 B` nonfinal chunks and exact final remainder). Key reassembly by `(authenticated_sender, msg_id)`, `1` object per sender (global cap `8` = `32 KiB`, `10 s` expiry), dropping competing `msg_id` until completion/expiry, rejecting conflicting kind/length, and discarding queued outbound fragments on LoRa/`Unavailable` cutover.
  - *Cost & blast radius:* Eliminates stale socket-backlog leases, displaced-`Arm` races, and ambiguous reassembly ordering. *Forecloses:* Objects `> 4096 B`, queued command pairs, or per-sender fragment interleaving.
- **Option B:** Daemon-arrival TTLs, depth-2 command queues, and fixed `75%/25%` airtime split with unfragmented `<= 382 B` IPC.
  - *Cost & blast radius:* Permits stale queued velocity leases, post-stop `Arm` sends, and P1 overrun into P0 deadlines. *Forecloses:* Creation-time deadline enforcement and transparent `4096 B` HaLow catch-up.
- **Adopter seam:** `bbops` stamps host monotonic deadlines, bounds bulk UDS writes `<= 8 KiB` behind P0, and suppresses `P2` on `pli_suppressed = 1`; `bblink` enforces deadlines, pre-recovery discard, stop cancellation, and admission unilaterally.

## Risks / Trade-offs

- License verification of `Reticulum-rs` (`0.1.0`) is not a security audit or API fitness proof; `#168` must evaluate its actual crypto/API behavior and pin exact versions if importing code.
- Airtime estimates (`t_air`, `t_next_p0`), `8 KiB` writer UDS drain latency, and `4096 B` HaLow throughput are `modelled` from wire arithmetic and remain unverified on hardware until `#168` and Phase 4.
- Standing `#31`/`#32`/`#41`/`#90` safety rules hold unchanged (`bblink` never bypasses `bbnav`/`CommandMux` arming preconditions or `300 ms` deadman).

## Migration Plan

Once `proposal.md`, `design.md`, and `specs/bblink-ipc/spec.md` are approved at the `ateam state spec-queue` digest, `#128` records the approved `PROVENANCE.md` entry, cross-links `docs/architecture/control-mux-and-protocols.md`, and archives `openspec/changes/bblink-ground-ipc-128/` into `openspec/specs/bblink-ipc/spec.md`. Implementation and code-import provenance notices proceed in `#168` and Phase 4. Rollback: plain `git revert`.

## Open Questions

- **OPEN-Q-1 (needs ruling):** Adopt Option A (record pinned MIT `Reticulum-rs` candidate in `PROVENANCE.md` + clean-room `RNodeInterface`) or Option B (100% clean-room RNS over RustCrypto)? **Recommended: Option A.**
- **OPEN-Q-2 (needs ruling):** Adopt Option A (one optional `0600` UDS stream + single normative fixed-LE wire table in `specs/bblink-ipc/spec.md`) or Option B (`127.0.0.1` TCP + `postcard`)? **Recommended: Option A.**
- **OPEN-Q-3 (needs ruling):** Adopt Option A (two-sided `Ed25519` trust anchors + individually unique nonzero `dest_hash`/`sysid` routes + explicit COP peers) or Option B (UDS-only trust + dynamic peer table)? **Recommended: Option A.**
- **OPEN-Q-4 (needs ruling):** Adopt Option A (creation-time monotonic deadlines, pre-recovery discard, single-slot stop cancellation, `<= 8 KiB` writer bulk cap, deadline admission, distinct single/frag RF kinds with `374 B` chunks and sender+`msg_id` assembly) or Option B (arrival TTLs, depth-2 commands, fixed split)? **Recommended: Option A.**
