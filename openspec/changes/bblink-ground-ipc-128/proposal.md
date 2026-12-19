# Proposal: Ground-node local IPC contract multiplexing UXS C2 and peer COP sync

Track: `design` (adds new capability spec `openspec/specs/bblink-ipc/spec.md`, defines cross-repo `bbops` adopter seam, and records Reticulum crate provenance under `PROVENANCE.md` per `#128`)
Addresses: #128
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When choosing how the radio mesh software is built:** instead of writing the entire mesh stack from scratch or adopting a restrictively licensed reference library, the project records a permissively licensed Rust mesh candidate for core networking and keeps serial radio support written cleanly in-house while deferring code import notices until implementation begins.
- **When the ground station connects locally to the radio daemon:** the local link stays off by default so standalone ground-station runs need no radio daemon; when enabled, it uses one private local Unix socket carrying compact fixed binary frames with strict validation and no extra network port or redundant framing overhead.
- **When a local ground station attaches to the radio daemon:** both sides check each other's preconfigured cryptographic public keys through a bounded challenge-response handshake before any traffic flows, and vehicle radio addresses bind statically and uniquely to vehicle numbers without dynamic discovery.
- **When peer map updates compete with vehicle control over constrained radio links:** every send checks live link tier, destination, and freshness; expired velocity commands drop and purge on low-bandwidth cutover without replaying on recovery; map traffic transmits only when its full airtime fits before the next reserved vehicle slot (granting zero budget when spare time is unknown), suppresses bulk position sharing on both sides during cutover, and splits large map objects only on high-rate links while discarding queued fragments on cutover.

## Why

A field laptop or TOC ground node runs both `bblink` (owning physical Reticulum interfaces: USB `/dev/ttyACM*` RNode LoRa serial, `:4242` Wi-Fi / `925 MHz` HaLow UDP) and `bbops` (Go GCS and `semengine` COP). Two processes cannot share an exclusive RNode serial device, and duplicating Reticulum cryptography in Go doubles security surface, while standalone `bbops` (bench, `bbsim`, IP-only TOC) must run with zero dependency on `bblink`.

## What Changes

- Record the `PROVENANCE.md` license audit for `BeechatNetworkSystemsLtd/Reticulum-rs` (MIT) and `KenAKAFrosty/Prns` (Apache-2.0), rejecting non-OSI `markqvist/Reticulum` and AGPL/EPL forks, while keeping clean-room `RNodeInterface` and all RNS ownership in `crates/bblink`.
- Define `openspec/specs/bblink-ipc/spec.md`: one optional `0600` Unix stream socket with a complete fixed-LE wire table, two-sided `Ed25519` authentication with configured unique `destination_hash <-> sysid` routes, deadline-aware P0/P1/P2 admission and two-sided LoRa PLI suppression, and exact `500 B` MTU (`383 B` `ENCRYPTED_MDU`) HaLow fragmentation and cutover discard rules.
- Stop at proposal approval; `#128` publishes the approved spec and `PROVENANCE.md` entry only, leaving Rust implementation and code-import notices to `#168` and Phase 4.

Out of scope: running `semengine`, NATS, CoT XML, or `ardupilotmega` inside `bblink`/`bbnav`/`bbpilot`; RTP/H.265 video (`:5600`); shipping Rust code in `#128`.

## Impact

- `openspec/changes/bblink-ground-ipc-128/` (post-approval: `openspec/specs/bblink-ipc/spec.md`, `PROVENANCE.md`, `docs/architecture/control-mux-and-protocols.md`). Zero Rust code or gate files touched.
