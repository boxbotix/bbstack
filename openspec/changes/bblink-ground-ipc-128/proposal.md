# Proposal: Ground-node local IPC contract multiplexing UXS C2 and peer COP sync

Track: `design` (adds new capability spec `openspec/specs/bblink-ipc/spec.md`, defines cross-repo `bbops` adopter seam, and records Reticulum crate provenance under `PROVENANCE.md` per `#128`)
Addresses: #128
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When choosing how the radio mesh software is built:** instead of writing the entire cryptographic mesh protocol from scratch or adopting a restrictively licensed reference library, the radio daemon reuses an audited permissively licensed Rust mesh core for network transport while keeping the serial radio driver written cleanly in-house, preserving clean licensing and unblocking field bring-up.
- **When the ground station connects locally to the radio daemon:** the local link stays disabled by default so standalone ground-station runs need no radio daemon; when enabled, it uses a private local socket (with an optional loopback-only fallback) carrying a fixed binary envelope so Rust and Go programs share one simple framing contract without custom serialization drift.
- **When a local ground station attaches to the radio daemon:** before any vehicle control or map data flows, both sides authenticate with a mutual cryptographic challenge-response handshake and exchange the live mapping from radio destinations to vehicle numbers, blocking unauthenticated local processes from injecting commands.
- **When peer map updates compete with vehicle control over constrained radio links:** vehicle control and health packets always transmit first in single unfragmented radio packets while peer map updates yield to a link-aware budget; when the radio falls back to low-bandwidth supervisory mode, bulk position sharing is suppressed immediately and multi-packet map transfers halt so manual velocity leases and supervisory vehicle commands are never starved.

## Why

A field laptop or TOC ground node runs both `bblink` (owning physical Reticulum interfaces: USB `/dev/ttyACM*` RNode LoRa serial, `:4242` Wi-Fi / `925 MHz` HaLow UDP) and `bbops` (Go GCS and `semengine` COP). Two processes cannot share an exclusive RNode serial device, and duplicating Reticulum cryptography in Go doubles security surface, while standalone `bbops` (bench, `bbsim`, IP-only TOC) must keep zero dependency on `bblink`.

## What Changes

- Record the `PROVENANCE.md` audit of candidate Rust Reticulum crates (`BeechatNetworkSystemsLtd/Reticulum-rs` MIT, `KenAKAFrosty/Prns` Apache-2.0, rejecting non-OSI `markqvist/Reticulum` and AGPL/EPL forks) and recommend hybrid adoption of MIT `reticulum-core`/UDP plus clean-room `RNodeInterface`.
- Define the `openspec/specs/bblink-ipc/spec.md` capability contract: disabled-by-default UDS (`0600`) + loopback-only TCP fallback binary framing, mutual `Ed25519` challenge-response handshake and `destination_hash <-> sysid` mapping, Channel 0 (`uxs` P0) vs Channel 1 (`cop-sync` P1/P2) priority/backpressure state machine, and `500 B` RNS MTU (`383 B` Encrypted / `431 B` Link MDU) fragmentation/drop rules.
- Stop at owner proposal approval; `#128` publishes the approved spec and `PROVENANCE.md` entry only, leaving Rust implementation to `#168` and Phase 4.

Out of scope: running `semengine`, NATS, CoT XML, or `ardupilotmega` inside `bblink`/`bbnav`/`bbpilot`; carrying RTP/H.265 video (`:5600`) over Reticulum or this IPC; implementing `crates/bblink` runtime code in `#128`.

## Impact

- `openspec/changes/bblink-ground-ipc-128/` (and after approval: `openspec/specs/bblink-ipc/spec.md`, `PROVENANCE.md`, `docs/architecture/control-mux-and-protocols.md`). Zero Rust code or gate files touched.
