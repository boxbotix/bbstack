# Design: MVP comms pivot — plain IP/UDP `bblink` behind a HaLow mesh router (amends `#128`, unblocks `#168`)

Author: `claude` (`claude-fable-5-2`, `high`). All `file:line` claims were opened at `origin/main` `1940b2a` in this run.

## Context

Owner decision, 2026-12-21 (PR `#207` `#issuecomment-7917019374`): MVP comms is a batman-adv mesh on OpenWrt over HaLow; Reticulum is out of `bbstack`; LoRa is dropped for now. A Gateworks `GW11048-7` kit (`GW7200` SBC + `GW16167` HaLow card) as the per-node router is under consideration, not ordered.

What `origin/main` holds today:
- `crates/bblink/src/main.rs:1-3` and `crates/bblink/Cargo.toml:9-11`: a stub that prints its version. No Reticulum code exists; `git log -S'RNodeInterface' -- crates firmware` is empty, and no test cites `bblink-ipc` (`grep -rn "spec: bblink-ipc" crates firmware` is empty).
- `openspec/specs/bblink-ipc/spec.md:8-13`: `bblink` SHALL own `RNS` framing, `UDPInterface` and a clean-room `RNodeInterface`.
- `openspec/specs/bblink-ipc/spec.md:16`: header channels include `0x01=cop-sync`; `payload_len <= 4112` exists for the COP envelope (`:62-67`).
- `openspec/specs/bblink-ipc/spec.md:35`: `LinkState` is `24 B` with `link_tier` `3=LoRa` and three COP fields; `:122-127` keys COP control on `[0;16]`.
- `openspec/specs/bblink-ipc/spec.md:84,87,98`: velocity rejection, the pre-recovery discard and reject reason `5` are worded around LoRa and `MeshSupervisory`.
- `openspec/specs/bblink-ipc/spec.md:90-95,104-120`: bulk backlog, `P1`/`P2` queues and the shared-radio P0 reservation (`1 Hz` on LoRa).
- `openspec/specs/bblink-ipc/spec.md:129-141`: `383 B` payload cap from the `500 B` `RNS` MTU, `370 B` fragmentation, reassembly.
- `crates/bbnav/src/mavlink.rs:152-156,166-168,2512-2514`: `LORA_*` intervals and `LinkTier::MeshSupervisory`. Outside tests (`:3995`, `:4436-4468`) nothing constructs that tier: runtime sites use `SitlLocal` or `DirectBench` (`crates/bbnav/src/sitl.rs:545,651`, `crates/bbnav/src/mavlink_udp.rs:316,484`). `openspec/specs/mavlink-edge/spec.md:19,21-22,28` specify it as US915 LoRa.
- Docs naming Reticulum, LoRa or `GW16170`: `AGENTS.md:3,13`; `docs/ARCHITECTURE.md:19,36,46-47,107`; `docs/ROADMAP.md:3,15,19`; `docs/architecture/control-mux-and-protocols.md:5,12`; `docs/hardware/bench-wiring.md:427`; `docs/architecture/ras-a-iop-v1.2-assessment.md:83,90,98,194,256`; `PROVENANCE.md:20,32`. Endurance figures: `docs/ARCHITECTURE.md:110`, `docs/ROADMAP.md:41`.
- In flight: PR `#207` at head `963ccf4` (`origin/agy/gate1-teleop-bench-168`, not a draft, judged approved at `sha256:0a339b40f90d`, awaiting review behind `#205`) implements `crates/bblink`: `daemon.rs` 1029 lines, `ipc.rs` 937, `rf.rs` 886, `scheduler.rs` 799, `fragment.rs` 361. It encodes `CopEnvelope` and the `24 B` `LinkState` (`crates/bblink/src/ipc.rs:248-251,280,426-435`), and `crates/bblink/tests/bblink_ipc_rf.rs:54,264,266,536-539` cite seven Requirements this change removes. Its spec delta (`openspec/changes/gate1-teleop-bench-168/specs/bblink-ipc/spec.md:9,22`) restates the two Requirements at `openspec/specs/bblink-ipc/spec.md:33,97` that this change modifies. Its `crates/bblink/src/daemon.rs:6` shortcut already excludes `RNodeInterface` and Reticulum interop.

External facts, fetched 2026-12-21 and not reproduced on a bench: the Gateworks `GW16167` wiki documents 802.11s mesh with WPA3-SAE and does not mention batman-adv; Morse Micro's release notes report multi-hop throughput drops that self-heal in about 2 s; batman-adv on Morse radios is shown only by community OpenWrt builds. `gh search code bblink --repo boxbotix/bbops` returned no matches, which does not prove `bbops` has no IPC client.

## Goals / Non-Goals

- **Goals:** make `bblink-ipc` true for an IP mesh before `#168`'s implementation is reviewed and merged; remove every requirement whose only reason was Reticulum or LoRa; bring the docs and `PROVENANCE.md` in line with the decision without claiming anything unmeasured.
- **Non-Goals:** implementing `bblink`; specifying the signed UDP envelope (that is `#168`'s ADDED Requirement); router images, mesh, 5G, GPS or VPN configuration; router bench wiring; renaming or deleting Rust identifiers; any `bbcore`, `bbwire`, `bbcrsf`, `bbdxl` or `firmware/bbpilot` change.

## Decisions

### Decision 1 (`OPEN-Q-1`, needs ruling): What `bblink` owns
- **Option 1A (Recommended):** Replace the Reticulum ownership Requirement with one stating that `bblink` carries vehicle C2 and telemetry as authenticated plain UDP over the router's IP interface, never implements `RNS`, `RNodeInterface` or LoRa, and sends one datagram per inner RF frame of at most `383 B`, with the authentication envelope's bytes excluded from that count.
  - *Cost / blast radius:* one Requirement swapped; `#168` keeps its envelope design. The `383 B` figure is kept as the inner-frame cap, which is what `#168`'s envelope already bounds (`<= 383 B` inner frame, plus its 60 B header and 64 B signature, 507 B in UDP), so inner frames would still fit a Reticulum-sized packet if another project carries them later. *Forecloses:* nothing in code; a later Reticulum transport needs a new spec change.
- **Option 1B:** Keep the Reticulum Requirement and mark it deferred.
  - *Cost / blast radius:* a normative SHALL nobody will implement stays in the spec `#168` builds against. *Forecloses:* a clean `ateam test-spec` story for `#168`.
- **Adopter seam:** a `bblink` developer needs only an IP interface and UDP sockets; the mesh is router configuration. If they do nothing, `#168` implements against a contract that contradicts the owner decision.

### Decision 2 (`OPEN-Q-2`, needs ruling): The COP channel between `bbops` peers
- **Option 2A (Recommended):** Remove Channel 1 and everything that served it (`CopEnvelope`, bulk backlog bound, `P1`/`P2` queues, P0 airtime reservation, fragmentation, reassembly). `bbops` peers sync over the mesh IP network directly.
  - *Cost / blast radius:* six Requirements removed; header and handshake reworded; `payload_len` bound drops to `281` (largest remaining frame, `UxsTelemetry`). `bbops` must own its peer sync. PR `#207` has already built this path. *Forecloses:* `bblink`-enforced priority of C2 over COP; priority becomes router queueing, which `bblink` never provided against video in any case.
- **Option 2B:** Keep Channel 1 and re-derive its constants for an IP path MTU.
  - *Cost / blast radius:* `#168` builds queues, a scheduler and fragmentation whose only caller could use a plain socket. *Forecloses:* a small Gate-1 `bblink`.
- **Option 2C:** Leave the Requirements in place as dormant.
  - *Cost / blast radius:* Reticulum-derived constants stay normative. *Forecloses:* nothing, but every reader must learn which SHALLs are dead.
- **Adopter seam:** a `bbops` developer must know `ch=0x01` is now a structural error that closes the stream. If they do nothing and already send COP frames, their IPC stream drops on the first one.

### Decision 3 (`OPEN-Q-3`, needs ruling): The LoRa tier
- **Option 3A (Recommended):** Remove tier `3` from `bblink-ipc` and shrink `LinkState` to `17 B` (`dest_hash[16]`, `link_tier` in `{2, 0xFF}`). Leave `LinkTier::MeshSupervisory`, its constants, tests and the `mavlink-edge` spec untouched; reword only the two doc comments at `crates/bbnav/src/mavlink.rs:166,168`.
  - *Cost / blast radius:* no `LinkState` code exists on `origin/main`; PR `#207`'s encoder and decoder (`crates/bblink/src/ipc.rs:426-435,628-643`) change. `mavlink-edge` keeps saying "US915 LoRa" for a tier no runtime path selects. *Forecloses:* nothing; the tier can be re-pointed at any low-rate link later.
- **Option 3B:** Keep `LinkState` at `24 B` with the three COP fields reserved as zero and tier `3` reserved.
  - *Cost / blast radius:* seven dead bytes on every status frame forever; PR `#207`'s `LinkState` code and restated `24 B` line need no edit. *Forecloses:* nothing.
- **Option 3C:** Also delete `MeshSupervisory` from `bbnav` and `mavlink-edge`.
  - *Cost / blast radius:* removes merged, tested code and two cited tests (`mavlink.rs:3892,4233`) for no caller benefit, and touches a second capability. *Forecloses:* cheap reuse of the step-down scheduler.
- **Adopter seam:** velocity is now either accepted (`MeshHighRate`) or rejected with reason `5` (`Unavailable`). If a developer does nothing, the `300 ms` deadman behaviour is unchanged: the vehicle clamps to zero velocity exactly as today.

### Decision 4 (`OPEN-Q-4`, needs ruling): How the docs state an unbenched network
- **Option 4A (Recommended):** Rewrite the listed lines to the decided design now. Label the router and batman-adv `planned`, unverified until a three-node bench check. Name `GW16167` (the card in the kit under consideration) in place of `GW16170`. Keep the NDAA statement scoped to the BrainBox boards, not the router or any modem. Mark the `12–17 W` and `9.5–15 hr` figures as excluding the router. Mention 5G and GPS only as planned router options outside the workspace.
  - *Cost / blast radius:* eight documents edited; no measured claim added. *Forecloses:* nothing.
- **Option 4B:** Hold the docs until the bench check passes.
  - *Cost / blast radius:* `AGENTS.md` keeps telling every agent that `bblink` is a Reticulum and LoRa daemon. *Forecloses:* consistent instructions during `#168`.
- **Adopter seam:** readers see `planned` wherever hardware is unproven. If the kit choice changes, only the card name and the labels move.

### Decision 5 (`OPEN-Q-5`, needs ruling): `PROVENANCE.md`
- **Option 5A (Recommended):** Delete the `Reticulum-rs` candidate row (`PROVENANCE.md:20`), keep the rejected-licence entry (`:32`), and add one sentence: router operating-system packages (including GPL-2.0 batman-adv) are deployed unmodified on the router and never read into, copied into or linked with this workspace.
  - *Cost / blast radius:* two lines changed in an authoritative file. *Forecloses:* importing `Reticulum-rs` without a fresh provenance change.
- **Option 5B:** Delete the candidate row only.
  - *Cost / blast radius:* a reader may take a GPL mesh module as conflicting with the permissive-only rule. *Forecloses:* nothing.
- **Adopter seam:** contributors may configure router packages but must not open their source in a `bbstack` session; if they do nothing, the existing Tier 3 rules already apply.

### Decision 6 (`OPEN-Q-6`, needs ruling): Order against PR `#207`
- **Option 6A (Recommended):** This change lands first. PR `#207` rebases, deletes Channel 1, fragmentation, reassembly, bulk scheduling and tier-`3` paths with their seven citations, and re-approves its own change before review.
  - *Cost / blast radius:* the Gate-1 critical path waits on this approval, and `#207`'s judged digest reopens. `fragment.rs` (361 lines) and the bulk paths of `scheduler.rs` (799 lines) are never reviewed. *Forecloses:* merging `#207` as judged.
- **Option 6B:** PR `#207` merges as judged; this change then also deletes that code and its tests.
  - *Cost / blast radius:* a reviewer reads code that is deleted next, and this change becomes a Rust change needing its own review. *Forecloses:* a docs-and-spec-only amendment.
- **Option 6C:** Defer the amendment until after the Gate-1 bench.
  - *Cost / blast radius:* `main` ships a COP channel sized for a `500 B` Reticulum packet, and `bbops` may adopt it. *Forecloses:* nothing, but removal gets more expensive with each adopter.
- **Adopter seam:** `ateam test-spec` fails on a dangling citation, so the two PRs cannot both merge unless one of them edits the seven citations at `crates/bblink/tests/bblink_ipc_rf.rs:54,264,266,536-539`. If nobody chooses an order, whichever merges second breaks `task verify`.

## Risks / Trade-offs

- **C2 starvation:** with the P0 reservation gone, nothing in `bblink` protects C2 from video or peer sync on a shared HaLow link. The outcome is safe (the `300 ms` deadman clamps to zero velocity) but the `#168` bench record should measure C2 latency under video load and set router queueing.
- **Reroute gaps:** a roughly 2 s mesh reroute exceeds the deadman, so the vehicle stops during reroutes. Bench acceptance should expect it.
- **Security model:** batman-adv has no cryptography. Link confidentiality rests on a shared mesh passphrase, so a captured node exposes it; command authenticity rests on `#168`'s signed envelope.
- **Unverified premise:** batman-adv on the `MM8108` is not vendor-documented. If the bench check fails, plain 802.11s is the fallback and nothing in this change moves, because the workspace sees only IP.
- **Stale wording left on purpose:** `mavlink-edge` and the `LORA_*` identifiers still say LoRa.

## Migration Plan

1. Owner approves; the docs sweep and spec delta land in one PR.
2. Under Option 6A, PR `#207` rebases: its delta takes this change's `LinkState` and reason-`5` text, its Channel 1, fragmentation, bulk-scheduling and tier-`3` code and citations are deleted, and its change is re-approved at a new digest.
3. `bbops` is told (issue in `boxbotix/bbops`) that Channel 1 is retired.

## Open Questions

- **OPEN-Q-1 (needs ruling):** Option 1A or 1B? **Recommended: 1A.**
- **OPEN-Q-2 (needs ruling):** Option 2A, 2B or 2C? **Recommended: 2A.**
- **OPEN-Q-3 (needs ruling):** Option 3A, 3B or 3C? **Recommended: 3A.**
- **OPEN-Q-4 (needs ruling):** Option 4A or 4B, and which card name (`GW16167` or `GW16170`)? **Recommended: 4A with `GW16167`.**
- **OPEN-Q-5 (needs ruling):** Option 5A or 5B? **Recommended: 5A.**
- **OPEN-Q-6 (needs ruling):** Option 6A, 6B or 6C? **Recommended: 6A.**
