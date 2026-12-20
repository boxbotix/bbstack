# Proposal: Ground-node local IPC contract multiplexing UXS C2 and peer COP sync

Track: `design` (adds new capability spec `openspec/specs/bblink-ipc/spec.md`, defines cross-repo `bbops` adopter seam, and records Reticulum crate provenance under `PROVENANCE.md` per `#128`)
Addresses: #128
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by: coby (2026-12-20) sha256:8e4700837b15

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When choosing how the radio mesh software is built:** instead of writing the entire mesh stack from scratch or adopting a restrictively licensed reference library, the project records one permissively licensed Rust mesh candidate for core networking and keeps serial radio support written cleanly in-house while deferring code import notices until implementation begins.
- **When the ground station connects locally to the radio daemon:** the local link stays off by default so standalone ground-station runs need no radio daemon; when enabled, it uses one private local Unix socket carrying compact fixed binary frames defined in one normative wire table with strict validation, explicit local command-rejection replies that keep the session open, and no extra network port or redundant framing overhead.
- **When a local ground station attaches to the radio daemon:** both sides check each other's preconfigured cryptographic public keys through a bounded challenge-response handshake before any traffic flows, vehicle radio addresses and vehicle numbers are each individually unique without dynamic discovery, peer map messages target explicit configured peers rather than broadcast zero addresses, and every session starts with a full link-state snapshot covering shared map state and every configured vehicle.
- **When peer map updates compete with vehicle control over constrained radio links:** command expiry starts at creation on the shared host clock, rejects future timestamps and non-finite velocity values without overwriting valid queued commands, and rounds remaining lifetime down so sub-millisecond remainders drop without sending; stale or pre-recovery velocity commands drop even across delayed socket reads; stop commands cancel pending non-stop commands including arming without a second command slot; bulk writes stay bounded at the sender and drain without waiting for radio capacity; map packets transmit only when their full airtime fits before the next reserved vehicle service slot (reserved even when the vehicle queue is empty); both sides suppress bulk position sharing on cutover; and high-rate multi-packet map catch-up uses restart-safe unique object identifiers so fragments from different objects can never stitch together while discarding queued fragments on cutover.

## Why

A field laptop or TOC ground node runs both `bblink` (owning physical Reticulum interfaces: USB `/dev/ttyACM*` RNode LoRa serial, `:4242` Wi-Fi / `925 MHz` HaLow UDP) and `bbops` (Go GCS and `semengine` COP). Two processes cannot share an exclusive RNode serial device, and duplicating Reticulum cryptography in Go doubles security surface, while standalone `bbops` (bench, `bbsim`, IP-only TOC) must run with zero dependency on `bblink`.

## What Changes

- Record the license check for `BeechatNetworkSystemsLtd/Reticulum-rs` (MIT) and `KenAKAFrosty/Prns` (Apache-2.0), rejecting non-OSI `markqvist/Reticulum` and AGPL/EPL forks, and add a `PROVENANCE.md` Tier-1 candidate entry for pinned MIT `BeechatNetworkSystemsLtd/Reticulum-rs` only (without committing `#168` to importing it), while keeping clean-room `RNodeInterface` and all RNS ownership in `crates/bblink`.
- Publish the single normative `openspec/specs/bblink-ipc/spec.md` contract: one optional `0600` Unix stream socket and normative fixed-LE wire table (including bounded `CmdReject` replies and finite velocity validation), two-sided `Ed25519` authentication with individually unique nonzero `dest_hash` and `sysid` routes (`VehicleDomain` metadata) and explicit COP peer destinations, full per-key initial `LinkState` snapshot, creation-time monotonic deadlines and pre-recovery velocity discard, single-slot stop cancellation, writer bulk bounds, deadline-aware P0/P1/P2 admission, two-sided LoRa/unavailable PLI suppression, and exact `500 B` MTU (`383 B` `ENCRYPTED_MDU`) HaLow fragmentation with restart-safe 64-bit random IDs and cutover discard rules.
- Stop at proposal approval; `#128` publishes the approved spec and `PROVENANCE.md` entry only, leaving Rust implementation and code-import notices to `#168` and Phase 4.

Out of scope: running `semengine`, NATS, CoT XML, or `ardupilotmega` inside `bblink`/`bbnav`/`bbpilot`; RTP/H.265 video (`:5600`); shipping Rust code in `#128`.

## Impact

- `openspec/changes/bblink-ground-ipc-128/` (post-approval: `openspec/specs/bblink-ipc/spec.md`, `PROVENANCE.md`, `docs/architecture/control-mux-and-protocols.md`). Zero Rust code or gate files touched.
