# Proposal: MVP comms pivot — plain IP/UDP `bblink` behind a HaLow mesh router; retire Reticulum and LoRa

Track: `design` (removes and modifies `bblink-ipc` Requirements, changes the cross-repo `bbops` adopter seam, edits `PROVENANCE.md` and `AGENTS.md`)
Addresses: #168 (amends the `#128` contract that `#168` implements)
Author: `claude` (`claude-fable-5-2`, `high`)
Approved-by: coby (2026-12-21) sha256:6fc2ce233c9e

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When choosing what carries vehicle commands between nodes:** the radio daemon becomes an ordinary network program that sends signed commands over whatever network the node's mesh router provides. It no longer owns a mesh stack or a serial radio, and forming and encrypting the mesh becomes router setup outside this codebase.
- **When ground stations share map data with each other:** that traffic stops passing through the radio daemon and travels between ground stations directly over the mesh network. The daemon's bulk queues, airtime scheduling, and packet splitting are deleted from the contract, and the ground-station software must carry its own peer sync.
- **When a link is slow or missing:** the long-range low-rate fallback radio disappears from the contract, so a vehicle link is either usable for live driving or unavailable. The link-status message shrinks to match, and the companion's existing low-rate telemetry schedule stays in the code, unused.
- **When the documents describe the new network:** they state the decided design now, label the router hardware and mesh software as planned and unproven until a three-node bench check, name the lower-power radio card from the kit under consideration, and mark the parked-endurance figures as not including the router.
- **When this amendment meets the teleop daemon that was written this morning:** this amendment lands first, and the teleop pull request deletes its map-sync, airtime-scheduling and packet-splitting code before anyone reviews it. Reviewers never read code that is about to be removed, and the teleop work waits on this approval.
- **When recording software provenance:** the Rust mesh library candidate is removed from the approved-source list, the rejected-licence list stays, and one sentence records that router operating-system packages are deployed unmodified and never copied into this codebase.

## Why

On 2026-12-21 the owner decided (PR `#207` `#issuecomment-7917019374`) that MVP comms is a batman-adv mesh on OpenWrt over HaLow, with Reticulum left for another project and LoRa dropped for now. Reticulum carries only traffic routed through it in roughly `500 B` packets, so video, Foxglove and `bbops` sync would need an IP mesh anyway; its reference implementation is already rejected in `PROVENANCE.md` and the Rust ports are young and unaudited.

The repository still says the opposite. `openspec/specs/bblink-ipc/spec.md` requires `bblink` to own a Reticulum stack and a LoRa serial radio, and derives its COP channel, airtime scheduler and fragmentation from Reticulum's packet size. PR `#207` (`#168`) was judged approved and implemented at head `963ccf4` on 2026-12-21, before the decision reached it: it is open for review and builds the COP channel, airtime scheduler and fragmentation against that contract. `AGENTS.md`, the architecture and roadmap documents, and `PROVENANCE.md` all describe a Reticulum and LoRa stack.

## What Changes

- Amend `bblink-ipc`: remove 9 Requirements (Reticulum ownership, the COP channel and its queues, the shared-radio airtime reservation, fragmentation and reassembly), modify 5 (drop the COP channel and LoRa tier from the header, link status, handshake, deadline and rejection rules), and add 3 (plain IP/UDP transport ownership with one datagram per inner frame of at most `383 B`, envelope excluded, vehicle-only static routes, per-vehicle link-status snapshot). The handshake table, telemetry and velocity frames, and the supervisory command table are untouched.
- Docs sweep after approval: `AGENTS.md`, `docs/ARCHITECTURE.md`, `docs/ROADMAP.md`, `docs/architecture/control-mux-and-protocols.md`, `docs/hardware/bench-wiring.md`, `docs/architecture/ras-a-iop-v1.2-assessment.md`, `PROVENANCE.md`, and two doc comments in `crates/bbnav/src/mavlink.rs`.
- Leave `LinkTier::MeshSupervisory`, its constants and tests, and the `mavlink-edge` spec as they are.

Out of scope: implementing `bblink` (that stays `#168`); router images, mesh configuration, 5G, GPS or VPN setup; router wiring in `docs/hardware/bench-wiring.md` before hardware is on the bench; renaming or removing any Rust identifier; any change to `bbcore`, `bbwire`, `bbcrsf`, `bbdxl` or `firmware/bbpilot`.

## Impact

- `openspec/changes/comms-pivot-ip-mesh/`; after approval the files listed above. No arming, authority, failsafe or actuator-output path changes: the `300 ms` teleop deadman and its zero-velocity clamp are untouched.
- PR `#207` cites seven Requirements this change removes and restates two it modifies. Under the recommended order it rebases onto this change, deletes that code and those citations, and re-approves its own change before review.
- `bbops` (separate repository) loses the COP channel on this IPC and must sync peers over IP itself.
- Gate files changed by `tasks.md`: none.
