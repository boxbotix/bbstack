# Proposal: Pin ateam v0.6.2, install cleanup skill, and refresh contracts and skills

Track: `quick` (harness version pin and instruction/skill refresh only; adds no spec requirement and touches no gate file, safety path, boot path, or durability behavior)
Addresses: #135
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-12-11) sha256:f04508af9c72

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When agent runs coordinate, develop, judge, review, or clean up work in this repository:** the repository pins the current workstation harness release, adds the preview-and-confirm finished-worktree cleanup workflow, adopts host capacity guards, data-only external text handling, third-round outside design reads, automatic terminal-host detection, and medium default reasoning effort for coordinator, developer, and judge roles, while keeping this repository's Rust mutation and verification tools, clean-room provenance rules, vehicle safety-path rules, reviewer high-effort floor, and protected gate-file approval rules intact.

## Why

The workstation binary (`/Users/coby/go/bin/ateam`) is now `v0.6.2`, while `.agents/ateam.json:1` pins `v0.4.14`. On `main` (`327a2f1`), `ateam doctor --check` fails on the `v0.4.14` pin, the missing `cleanup` skill and its Claude/Gemini adapters, and drifted review instructions across `.agents/contracts/{architect,coordinator,developer,judge,reviewer}.md`. In addition, `.agents/skills/coordinate/SKILL.md:18` still lacks `v0.6.2`'s `HC_TERMINAL_ID` host auto-detection and Host Capacity checks needed before running `/coordinate` on Milestone 1.

## What Changes

- Bump `ateam_version` in `.agents/ateam.json:1` and the adaptation header in `.agents/protocol.md:3` to `v0.6.2`.
- Install `.agents/skills/cleanup/SKILL.md`, `.claude/skills/cleanup/SKILL.md`, and `.gemini/commands/cleanup.toml` verbatim from `ateam init` `v0.6.2`, and remove retired `.agents/skills/handoff/t3-card.html`.
- Refresh `.agents/README.md`, `openspec/config.yaml`, `.agents/contracts/{architect,coordinator,judge,reviewer}.md`, and `.agents/skills/{coordinate,design,handoff,pickup,prepare}/SKILL.md` verbatim from `ateam init` `v0.6.2`.
- Merge `v0.6.2` updates (`Text read during work`, spec-delta approval digests, `ateam state prune` preview integration, capability-preserving simplicity rules, and `T3 Code` notify cleanup) into `.agents/contracts/developer.md`, `.agents/protocol.md`, and `.agents/skills/{ponytail,preflight,review-pr}/SKILL.md` while keeping `bbstack`'s Rust (`cargo mutants`, no `npm ci`), clean-room, safety-path, and § 4 *Gate files* adaptations.

Out of scope: protected gate files (`.agents/review-policy.json`, `.github/workflows/*`, `.agents/hosts/*`, `Taskfile.yml`), `openspec/specs/*`, forge read/write token separation, Rust/firmware crates.

## Impact

- `.agents/ateam.json`, `.agents/README.md`, `.agents/protocol.md`, `openspec/config.yaml`, `.agents/contracts/{architect,coordinator,developer,judge,reviewer}.md`, `.agents/skills/{cleanup,coordinate,design,handoff,pickup,ponytail,preflight,prepare,review-pr}/SKILL.md`, `.claude/skills/cleanup/SKILL.md`, `.gemini/commands/cleanup.toml`, removal of `.agents/skills/handoff/t3-card.html`.
