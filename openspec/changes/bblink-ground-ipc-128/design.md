# Design: Ground-node local IPC contract multiplexing UXS C2 and peer COP sync (#128)

Author: `gemini` (`gemini-4-neon`, `high`).

## Context

Inventory opened this session (`main` = `2c50865`):

- `crates/bblink/Cargo.toml:1-11`, `crates/bblink/src/main.rs:1-3`: stub binary depending only on `bbcore` and `bbwire`; `git log -- crates/bblink` confirms no prior RNS or IPC code existed.
- `Cargo.toml:21-32`, `crates/bbnav/Cargo.toml:19-20`: workspace already carries `serde`, `postcard`, `crc` (`CRC-32C`), `cobs`, `sha2`, `tokio`, `tokio-serial`.
- `PROVENANCE.md:7-20,31-36`: `bbstack` is `Apache-2.0 OR MIT`; Tier 1 lists permitted upstreams, Tier 3 bans GPLv3 (`ArduPilot`, `betaflight`, `iNavFlight`, `cleanflight`); file-level SPDX + golden-vector parity required.
- `docs/ARCHITECTURE.md:19,35,106-111`, `docs/ROADMAP.md:19`: `bblink` owns Wi-Fi / `925 MHz` HaLow (`25-50 Hz` velocity/posture teleop, `300 ms` deadman) and `1 Hz` US915 LoRa supervisory C2 (`Stand`, `BellyFlopPerch`, `Hold`, `RTL`, `Arm`, `Disarm`); `#90` adds companion `ArmRequest` in Wire v6; `#168` consumes `#128` in `M2.4`.
- `crates/bbcore/src/mux.rs:10-11`, `docs/architecture/control-mux-and-protocols.md:12,73-76`: `COMPANION_TIMEOUT_US = 200_000`, `TELEOP_DEADMAN_US = 300_000`.
- `crates/bbwire/src/lib.rs:56-135`, `crates/bbwire/src/frame.rs:10-27`: `CRC-32C` + pre-deserialize header precedent; `CompanionMode` variants.
- `crates/bbnav/src/mavlink.rs:21,158-174`, `openspec/specs/mavlink-edge/spec.md:16-33,47-51`: `LinkTier::{SitlLocal, DirectBench, MeshHighRate, MeshSupervisory}` (`#84` locked out on `MeshSupervisory`), loopback-default bind policy (`#41`).

Provenance audit of candidate Reticulum sources (verified 2026-12-19):
- `BeechatNetworkSystemsLtd/Reticulum-rs` (`reticulum` + `reticulum-core`, **MIT**, Copyright (c) 2024 Beechat Network Systems Ltd., verified `LICENSE` @ `bd885f42f34d9c8f4fc132fed91e9dca4e211fe4`): RustCrypto `ed25519-dalek`/`x25519-dalek`/`aes`/`cbc`/`hkdf`/`hmac`/`sha2`, `UDPInterface`, TCP/HDLC, `Packet`/`Link`/`Destination`; no `RNodeInterface` yet.
- `KenAKAFrosty/Prns` (**Apache-2.0**, @ `04ecaef60a90e9a12aea252a76ba329935828c6c`): permissive alternative, younger ecosystem.
- **Rejected under `PROVENANCE.md`:** `markqvist/Reticulum` (switched from MIT to non-OSI bespoke Reticulum License with use & AI/ML dataset restrictions, SPDX `NOASSERTION`), `Offline-Protocol/offline-protocol-sdk` (`AGPL-3.0`), `FreeTAKTeam/Reticulum-Community-Hub` (`EPL-2.0`), `ratspeak/rsReticulum` (`NOASSERTION`).

## Goals / Non-Goals

- **Goals:** Single-source RNS crypto/framing/radios in `bblink`; define a bounded, disabled-by-default local IPC wire contract (`bblink <-> bbops`) with `Ed25519` handshake, strict Channel 0 (`uxs`) > Channel 1 (`cop-sync`) starvation firewall, `LinkTier`/backpressure signaling, and `500 B` RNS MTU (`383 B` Encrypted / `431 B` Link MDU) rules; stop at owner approval.
- **Non-Goals:** Running `semengine`, NATS, CoT XML, or `ardupilotmega` in `bblink`/`bbnav`/`bbpilot`; RTP/H.265 video (`:5600`); shipping Rust code in `#128` (owned by `#168` / Phase 4).

## Decisions

### Decision 1 (`OPEN-Q-1`, needs ruling): Reticulum stack provenance & crate adoption (`PROVENANCE.md`)
- **Option A (Recommended): Hybrid MIT `BeechatNetworkSystemsLtd/Reticulum-rs` (`reticulum-core` + `UDPInterface`) plus clean-room `RNodeInterface` (KISS over `tokio-serial`) in `crates/bblink`.**
  - *Cost & blast radius:* Adds one Tier-1 row to `PROVENANCE.md` (`bd885f42f34d9c8f4fc132fed91e9dca4e211fe4`) and `THIRD_PARTY_NOTICES`; reuses audited MIT RNS crypto/links/UDP while keeping LoRa serial driver clean-room in `std`-only `bblink` (`#![no_std]` crates untouched).
  - *Forecloses:* Zero-external-RNS-dependency footprint inside `bblink`.
- **Option B: 100% clean-room RNS framing & links in `bblink` directly over RustCrypto crates (`ed25519-dalek`, `x25519-dalek`, `aes`, `cbc`, `hmac`, `hkdf`, `sha2`).**
  - *Cost & blast radius:* Avoids upstream API churn, but requires building and interop-testing RNS announce/link/path-table state machines before `#168`.
  - *Forecloses:* Reusing an existing MIT Rust RNS stack for M2.4/Gate-1 HaLow bring-up.
- **Adopter seam:** Only `crates/bblink` touches RNS or `/dev/ttyACM*`; `bbops` and `bbnav` remain RNS-free. Doing nothing leaves `bblink` a stub and blocks `#168`.

### Decision 2 (`OPEN-Q-2`, needs ruling): Local loopback IPC transport & cross-language framing (`bblink` Rust <-> `bbops` Go)
- **Option A (Recommended): Disabled-by-default Unix domain socket (`--ground-ipc <path>`, `0600`) plus opt-in loopback-only TCP fallback (`--ground-ipc-tcp 127.0.0.1:<port>` or `[::1]:<port>`, rejecting non-loopback binds like `#41`), carrying length-prefixed fixed binary envelopes (`magic 0xBB4C`, `ver: u8`, `ch: u8`, `type: u8`, `flags: u8`, `len: u16 LE`, payload, `CRC-32C`).**
  - *Cost & blast radius:* OS user isolation on UDS, identical fixed-LE struct decoding in Rust and Go (no Go `postcard` varint port needed), and zero open sockets when unconfigured so standalone `bbops` stays independent.
  - *Forecloses:* Using `postcard` varints directly on the Go-facing wire.
- **Option B: `127.0.0.1` TCP only with `postcard`-serialized Rust structs.**
  - *Cost & blast radius:* Forces `bbops` (Go) to maintain a custom `postcard` codec and exposes a local TCP port to all same-host users.
  - *Forecloses:* UDS `0600` filesystem isolation and fixed-layout cross-language simplicity.
- **Adopter seam:** IPC stays off unless explicitly configured; `bbops` treats the socket as optional transport feeding its Transport Arbitrator. Doing nothing preserves 100% standalone `bbops`.

### Decision 3 (`OPEN-Q-3`, needs ruling): `Ed25519` identity handshake & `destination_hash <-> sysid` binding
- **Option A (Recommended): Mandatory mutual `Ed25519` challenge-response (`Hello` -> `Challenge` -> `Auth` -> `Ready`, `32 B` random nonces, `2 s` timeout) pinning `bbops`'s local pubkey against a `0600` allowlist and publishing authoritative `destination_hash (16 B) <-> (sysid: u8, domain)` updates (`PeerTableUpdate`); fail-closed before `Ready`.**
  - *Cost & blast radius:* Small 4-message control flow reusing `ed25519-dalek`; secures both UDS and loopback TCP and prevents spoofed local C2 or `sysid` collisions.
  - *Forecloses:* Anonymous unauthenticated local socket attachment.
- **Option B: UDS `0600` trust only with unsigned `Hello` and static config-file `destination_hash <-> sysid` table.**
  - *Cost & blast radius:* Smaller handshake, but leaves loopback TCP unauthenticated and requires manual table restarts on new vehicles.
  - *Forecloses:* Cryptographic local peer identity and dynamic vehicle discovery.
- **Adopter seam:** Any IPC client must complete `Ed25519` auth before sending Channel 0/1 frames; doing nothing causes `bblink` to reject and close the connection.

### Decision 4 (`OPEN-Q-4`, needs ruling): Channel 0 vs. Channel 1 starvation firewall, backpressure & `500 B` MTU/MDU rules
- **Option A (Recommended): Strict priority (`Ch0 uxs` always preempts `Ch1 cop-sync`), zero fragmentation on `Ch0` (`<= 383 B` hard cap; depth-1 latest-wins `TeleopVelocity`, depth-8 FIFO supervisory C2), and `LinkStateUpdate` state machine (`Normal`/`Degraded`/`SupervisoryOnly`/`Disconnected`). On `MeshSupervisory` LoRa cutover, `bblink` sets `ch1_pli_suppressed = true`, drops P2 PLI locally, reserves `>= 75%` airtime for `1 Hz` `Ch0` C2/health, and restricts `Ch1` P1 to single-packet `<= 368 B` (multi-packet `<= 4 KiB` bounded fragmentation with `15 B` header, max `4` reassemblies, `10 s` timeout allowed only on `MeshHighRate`).**
  - *Cost & blast radius:* Bounds `bblink` RAM (`<= 64 KiB`), prevents head-of-line blocking of `300 ms` HaLow teleop or `1 Hz` LoRa C2, and keeps RNS MTU/MDU fragmentation inside `bblink` rather than leaking into `bbops`.
  - *Forecloses:* Objects `> 4 KiB` or multi-packet LoRa bulk sync over ground IPC (explicit non-goal).
- **Option B: Strictly unfragmented IPC (`<= 368 B` on both channels), pushing all `cop-sync` chunking into `bbops`.**
  - *Cost & blast radius:* Simpler `bblink` scheduler, but leaks RNS MTU math into `bbops` and duplicates fragmentation for `semengine#847` envelopes over HaLow.
  - *Forecloses:* Transparent multi-packet `cop-sync` over HaLow.
- **Adopter seam:** `bbops` must suppress bulk PLI on `ch1_pli_suppressed = true` and respect `ch1_budget_bps`; if `bbops` ignores it, `bblink` unilaterally drops P2 first then throttles P1 so `Ch0` never starves.

## Risks / Trade-offs

- Upstream `BeechatNetworkSystemsLtd/Reticulum-rs` (`0.1.0`) may evolve APIs; wrapping it behind a `bblink::rns` trait boundary isolates `#128`'s IPC contract and `#168` from upstream churn.
- All timings and airtime splits are `modelled` from RNS `500 B` MTU (`383 B`/`431 B` MDU) arithmetic and `bbcore`/`mavlink-edge` deadlines; hardware RF measurements happen in `#168` and Phase 4.
- Standing `#31`/`#32`/`#41`/`#90` safety rules hold: `bblink` never bypasses `bbnav`/`CommandMux` arming preconditions or `300 ms` velocity deadman, and `MeshSupervisory` rejects velocity teleop.

## Migration Plan

Approve `proposal.md` + `design.md` + `specs/bblink-ipc/spec.md` at the `ateam state spec-queue` digest; publish `PROVENANCE.md` Tier-1 row, cross-link docs, archive `openspec/changes/bblink-ground-ipc-128/` into `openspec/specs/bblink-ipc/spec.md`, and close `#128`. Implementation proceeds in `#168` and Phase 4. Rollback: plain `git revert`.

## Open Questions

- **OPEN-Q-1 (needs ruling):** Adopt Option A (MIT `Reticulum-rs` + clean-room `RNodeInterface`) or Option B (100% clean-room RNS over RustCrypto)? **Recommended: Option A.**
- **OPEN-Q-2 (needs ruling):** Adopt Option A (disabled-by-default UDS `0600` + loopback-only TCP fallback with fixed binary + `CRC-32C` framing) or Option B (`127.0.0.1` TCP + `postcard`)? **Recommended: Option A.**
- **OPEN-Q-3 (needs ruling):** Adopt Option A (mutual `Ed25519` challenge-response + dynamic `PeerTableUpdate`) or Option B (UDS `0600` + unsigned `Hello` + static mapping)? **Recommended: Option A.**
- **OPEN-Q-4 (needs ruling):** Adopt Option A (unfragmented `Ch0 <= 383 B`, bounded `Ch1 <= 4 KiB` HaLow-only fragmentation, unilateral P2 drop & `>= 75%` LoRa `Ch0` reserve) or Option B (unfragmented `<= 368 B` on both channels)? **Recommended: Option A.**
