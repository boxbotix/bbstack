## Approval

- [ ] 1. Proposal approval — `Hold: OPEN-Q proposal awaits owner approval` on `proposal.md`, `design.md` (`OPEN-Q-1`..`OPEN-Q-4`), and `specs/bblink-ipc/spec.md`.
  - Premise: `.agents/protocol.md:19`, `openspec/config.yaml:3-13`, `openspec/changes/bblink-ground-ipc-128/design.md:27-80`. Acceptance: `Approved-by:` carries owner approval at the current `ateam state spec-queue` digest (or judge `Judged-by:` under `hold_my_beer` if eligible), this hold is removed, and `ateam state spec-check` passes.

## Design deliverable publication (post-approval; implementation deferred to #168 / Phase 4)

- [ ] 2. Record the approved Reticulum provenance decision in `PROVENANCE.md` (Tier-1 entry for MIT `BeechatNetworkSystemsLtd/Reticulum-rs` @ `bd885f42f34d9c8f4fc132fed91e9dca4e211fe4` and explicit rejection note for non-OSI `markqvist/Reticulum` if Option A is approved, or clean-room RustCrypto scope if Option B is chosen) and cross-link the `bblink-ipc` contract from `docs/architecture/control-mux-and-protocols.md`.
  - Premise: `PROVENANCE.md:7-20,31-36`, `docs/architecture/control-mux-and-protocols.md:12`, `openspec/changes/bblink-ground-ipc-128/design.md:17-37`. Acceptance: `PROVENANCE.md` and `docs/architecture/control-mux-and-protocols.md` match the approved `OPEN-Q-1`..`OPEN-Q-4` rulings, zero Rust source files are modified in `#128`, and `ateam state spec-check` passes.

- [ ] 3. Run verification (`task verify` / `ateam state spec-check`, `ateam test-spec`, `ateam doctor --check`), confirm no gate files are touched, archive `openspec/changes/bblink-ground-ipc-128/` (promoting `specs/bblink-ipc/spec.md` into `openspec/specs/bblink-ipc/spec.md` and ticking all tasks) in one docs-only commit, and hold for coordinator merge release.
  - Premise: `.agents/protocol.md:23-24,49`, `Taskfile.yml`, `openspec/changes/bblink-ground-ipc-128/specs/bblink-ipc/spec.md`. Acceptance: `task verify` exits `0`, rename-inclusive gate-files check prints `gate-files at <sha>: none`, archived change passes `ateam state spec-check` and `ateam test-spec`, and `#128` stops prior to Phase 4 / `#168` implementation.
