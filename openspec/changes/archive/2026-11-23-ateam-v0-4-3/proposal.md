# Proposal: `ateam-v0-4-3` — Pin `ateam v0.4.3`, Validate Rust Gates, and Report `#382` Dogfood Feedback

Track: `design` (touches gate files `.agents/{ateam.json,protocol.md,rules-index.md,hosts/*.toml}`, `AGENTS.md`, `Taskfile.yml`, and adds `ekf` spec capability)
Addresses: #18 (Upstream closeout: `C360Studio/ateam#382` — Milestone #19 `v0.4.3 Rust adopter support`)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: Coby (2026-11-23) sha256:844a200b263b

## Why

`C360Studio/ateam` shipped `v0.4.3` (`797759e`) with Rust adopter support (`#382`: `.rs`/`.py` shortcut scanning in `#383`, Rust `#[test]` attribution in `#384`, `cargo-mutants` recipe in `#385`, and Rust guidance in `#386`) plus `v0.4.2` review-launch attestation (`#379`), `<capability> / <exact title>` shorthand + `--base` scoping (`#380`), and worktree cache sync (`#381`). `boxbotix/bbstack` is the designated Rust test bed needed to close Milestone #19, and `.agents/ateam.json:1` still pins `v0.4.1`, causing `ateam doctor --check` (`task verify`) to fail against the host's `v0.4.3` binary while `ateam test-spec` flags the pre-OpenSpec M0 test at `crates/bbcore/src/ekf/mod.rs:12-13` and `ateam state debt` surfaces two shortcut-comment formatting quirks (`crates/bbnav/src/soak.rs:22`, `crates/bbcrsf/src/ghst.rs:377`).

## What Changes

- Bump `.agents/ateam.json` to `"v0.4.3"`, add `mutants.out*/` to `.gitignore`, and update `AGENTS.md`, `.agents/rules-index.md`, `.agents/protocol.md`, `Taskfile.yml`, and `.agents/skills/ponytail/SKILL.md` to reflect live Rust `test-spec` + `state debt` enforcement and the `cargo-mutants` outcome vocabulary while keeping `PROVENANCE.md`, `THIRD_PARTY_NOTICES`, and `.agents/rules/ip-cleanroom.md` byte-identical.
- Merge `v0.4.2`/`v0.4.3` host launch-settings prompt attestation and `ATEAM_HOST=enjoy` into `.agents/hosts/{enjoy,herdr,t3code}.toml` while preserving PR #11's `omit permissionMode` ceiling and `high` reasoning-effort floor.
- Add the `ekf` OpenSpec capability for the SymForce 24-state heading innovation kernel (`crates/bbcore/src/ekf/mod.rs:12-44`) so repo-wide `ateam test-spec` gates all 46/46 Rust tests without `--base`, and normalize the non-functional shortcut comments at `crates/bbnav/src/soak.rs:22` and `crates/bbcrsf/src/ghst.rs:377` so `ateam state debt` parses all 4 repository shortcuts cleanly.
- Execute the end-to-end Rust dogfood matrix (`test-spec` positive/negative probes, `state debt`, scoped `cargo-mutants` on `crates/bbwire/src/clock_sync.rs`, nested-worktree `task verify` across `bsp-ark-h7` and `bsp-lucid-h7`, and `state pickup`/`prune`) and post the closeout report on `C360Studio/ateam#382`.

## Capabilities

### New Capabilities
- `ekf`: Deterministic `#![no_std]` SymForce 24-state heading innovation, innovation variance, and observation Jacobian golden-vector parity (`<= 1e-5` `f32`, `bbcore::ekf`).

### Modified Capabilities
- None (harness/gate configuration lives in `.agents/`, `AGENTS.md`, and `Taskfile.yml`).

## Impact

- `.agents/{ateam.json,protocol.md,rules-index.md,hosts/enjoy.toml,hosts/herdr.toml,hosts/t3code.toml,skills/ponytail/SKILL.md}`, `AGENTS.md`, `Taskfile.yml`, `.gitignore`, `openspec/specs/ekf/spec.md`, and comment-only edits in `crates/bbcore/src/ekf/mod.rs`, `crates/bbnav/src/soak.rs`, and `crates/bbcrsf/src/ghst.rs`.
- Zero functional/runtime code changes and zero changes to `PROVENANCE.md`, `THIRD_PARTY_NOTICES`, or `.agents/rules/ip-cleanroom.md`.
