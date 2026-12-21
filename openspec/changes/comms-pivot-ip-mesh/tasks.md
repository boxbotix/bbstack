## Approval

- [ ] 1. Proposal and design approval for `proposal.md`, `design.md` (`OPEN-Q-1`..`OPEN-Q-6`), and the `bblink-ipc` spec delta.
  - Hold: OPEN-Q proposal awaits owner approval
  - Premise: `.agents/protocol.md:19`, `openspec/config.yaml:3-13`, `openspec/changes/comms-pivot-ip-mesh/design.md:28-77`. Acceptance: `Approved-by:` carries the owner's approval at the current `ateam state spec-queue` digest, this hold is removed in the same edit, and `ateam state spec-check` passes. Gate files this change will touch: none.

## Docs sweep (post-approval; wording follows the ruled options)

- [x] 2. Reword the agent contract: `AGENTS.md:3` (drop "Reticulum mesh telemetry stack") and `AGENTS.md:13` (`bblink` as the authenticated IP/UDP C2 transport daemon behind the node's mesh router).
  - Premise: `AGENTS.md:3,13`, `design.md` Decision 1. Acceptance: `grep -n -i -E "reticulum|lora" AGENTS.md` is empty, `wc -c AGENTS.md` stays under `24000`, and `ateam doctor --check` passes.

- [x] 3. Reword the architecture and roadmap: `docs/ARCHITECTURE.md:19,36,46-47,107` and `docs/ROADMAP.md:3,15,19` to the IP mesh design with the router and batman-adv labelled `planned`, the ruled card name in place of `GW16170`, and no LoRa fallback; mark the endurance figures at `docs/ARCHITECTURE.md:110` and `docs/ROADMAP.md:41` as excluding the router.
  - Premise: the lines named, `design.md` Decision 4. Acceptance: `grep -n -i -E "reticulum|lora|GW16170" docs/ARCHITECTURE.md docs/ROADMAP.md` is empty, the §3 topology block keeps its column alignment, no new `measured` claim appears, and the NDAA wording at `docs/ROADMAP.md:3` covers only the BrainBox boards.

- [x] 4. Reword the protocol, bench and assessment docs: `docs/architecture/control-mux-and-protocols.md:5,12`; `docs/hardware/bench-wiring.md:427`; `docs/architecture/ras-a-iop-v1.2-assessment.md:83` (N12), `:90` (T2), `:98` (T10), `:194`, `:256`.
  - Premise: the lines named, `design.md` Decisions 1–3. Acceptance: `grep -n -i -E "reticulum|rnode" docs/` is empty; the T2 row still reports the `MeshSupervisory` cadence the code implements (`crates/bbnav/src/mavlink.rs:2512-2514`) without attributing it to LoRa.

- [x] 5. Update provenance per the `OPEN-Q-5` ruling: delete the candidate row at `PROVENANCE.md:20`, keep the rejected-licence entry at `PROVENANCE.md:32`, and add the router-OS sentence if Option 5A is approved.
  - Premise: `PROVENANCE.md:20,32`, `.agents/rules/ip-cleanroom.md:1-9`, `design.md` Decision 5. Acceptance: `grep -n "Reticulum-rs" PROVENANCE.md` is empty, the `markqvist/Reticulum` rejection remains, and no Tier 1 or Tier 2 source is added.

- [x] 6. Reword two doc comments only: `crates/bbnav/src/mavlink.rs:166` (drop "Reticulum") and `:168` (low-rate supervisory tier no MVP link selects). No identifier, constant, test or `mavlink-edge` spec line changes.
  - Premise: `crates/bbnav/src/mavlink.rs:152-168,3892,4233`, `design.md` Decision 3. Acceptance: `git diff --stat` for `crates/` shows only comment lines in `mavlink.rs`, and `cargo test -p bbnav` passes unchanged.

## Coordination

- [x] 7. Tell the two adopters: comment on PR `#207` with the `OPEN-Q-6` ruling, the Requirements its delta must restate on top of this change (`Control status and CmdReject`, `Single-slot stop cancellation`), and the seven citations and the Channel 1, fragmentation, bulk-scheduling and tier-`3` code to delete; open an issue in `boxbotix/bbops` stating that Channel 1 is retired and peer COP sync moves to IP.
  - Premise: `origin/agy/gate1-teleop-bench-168:openspec/changes/gate1-teleop-bench-168/specs/bblink-ipc/spec.md:9,22`, `origin/agy/gate1-teleop-bench-168:crates/bblink/tests/bblink_ipc_rf.rs:54,264,266,536-539`, `design.md` Decision 6 and Migration Plan. Acceptance: both links are recorded in this PR's description.

## Verify and archive

- [ ] 8. Address Round-1 review findings (PR `#208` record at `ad46a0f`): (1) state that the `383 B` cap counts inner RF frame bytes with the authentication envelope excluded, in the Requirement, its scenario, the fragmentation Migration note, `design.md` Decision 1 and `proposal.md`; (2) make task 9's absence check achievable by exempting the prohibition clause; plus the two non-blocking items (per-vehicle release trace in the snapshot scenario; "to be measured" for the bench record).
  - Premise: PR `#208` review record of 2026-12-21, `openspec/changes/comms-pivot-ip-mesh/specs/bblink-ipc/spec.md:25,33,85-89,99-103`, `origin/agy/gate1-teleop-bench-168:crates/bblink/src/rf.rs:28-40` (`RF_OUTER_OVERHEAD = 124`, `RF_MAX_DATAGRAM_LEN = 507`). Acceptance: `Approved-by:` is cleared and the task 1 hold restored until the owner approves the refreshed `ateam state spec-queue` digest; a disposable-copy `openspec archive` yields 11 Requirements passing task 9's checks; the invariant-audit comment is posted on PR `#208`; `ateam state spec-check` passes.

- [ ] 9. Run `task verify`, confirm the gate-files check prints `none`, then after the approving review archive this change in one docs-only commit: promote the delta into `openspec/specs/bblink-ipc/spec.md`, rewrite its Purpose paragraph (`openspec/specs/bblink-ipc/spec.md:4`) to match, and tick every task.
  - Premise: `.agents/protocol.md:23-24`, `Taskfile.yml`, `openspec/specs/bblink-ipc/spec.md:4`. Acceptance: `task verify` exits `0`, `gate-files at <sha>: none`, the promoted spec holds 11 Requirements, `grep -n -E "RNS|RNode|LoRa|Reticulum"` on it matches only the prohibition sentence of `Authenticated IP/UDP C2 transport ownership in bblink`, `grep -n -E "cop-sync|CopEnvelope|MeshSupervisory"` on it is empty, and `ateam state spec-check` and `ateam test-spec` pass on the archived change.
