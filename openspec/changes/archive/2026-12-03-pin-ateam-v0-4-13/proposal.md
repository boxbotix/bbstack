# Proposal: Pin ateam v0.4.13 and retire superseded host-manifest shortcuts

Track: `design` (modifies gate files `.agents/hosts/*.toml` and updates `review-workflow` spec)
Addresses: #131
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-12-03) sha256:f78ee15cab76

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a host launches an automated code reviewer:** the two temporary workarounds for hook-trust verification and reviewer simplicity guidance are removed from the host launch files now that the upgraded harness enforces both directly, while this repository's high-effort floor, unattended Gemini reviewer stop rule, and owner-only startup consent rule remain in place.

## Why

The workstation binary (`/Users/coby/go/bin/ateam`) is now `v0.4.13` (`17fb68e`), while `.agents/ateam.json:1` pins `v0.4.12`. On `main` (`87d79ab`), `ateam doctor --check` fails on the `v0.4.12` pin, the new `prepare` skill and its Claude/Gemini adapters, and updated review instructions in `.agents/contracts/{developer,reviewer}.md`. `v0.4.13` closes C360Studio/ateam#538 (moving Ponytail reviewer proportionality into `.agents/contracts/reviewer.md`), C360Studio/ateam#552 (building `codex app-server` `hooks/list` checks into `ateam review request`), and C360Studio/ateam#542 (running hold-my-beer proposal judges in the developer's worktree with `ATEAM_ROLE=review`), allowing `bbstack` to retire both `shortcut:` interims from `.agents/hosts/{herdr,enjoy,t3code}.toml`.

## What Changes

- Bump `ateam_version` in `.agents/ateam.json` and the label in `.agents/protocol.md:3` to `v0.4.13`.
- Install `v0.4.13`'s `prepare` skill (`.agents/skills/prepare/SKILL.md`) and thin adapters (`.claude/skills/prepare/SKILL.md`, `.gemini/commands/prepare.toml`).
- Refresh `.agents/contracts/{coordinator,judge,reviewer}.md` and `.agents/skills/{coordinate,handoff}/SKILL.md` verbatim from `v0.4.13`.
- Three-way merge `v0.4.13` into `.agents/contracts/developer.md` and `.agents/protocol.md`, keeping `bbstack`'s Rust, safety-path, clean-room, and § 4 *Gate files* adaptations.
- Retire the `#538` and `#552` `shortcut:` interims from `.agents/hosts/{herdr,enjoy,t3code}.toml`, keeping `bbstack`'s `high` effort floor, Gemini guard, and `herdr.toml`'s owner-only startup consent recovery.
- Update `openspec/specs/review-workflow/spec.md` so Ponytail reviewer guidance points to canonical `.agents/contracts/reviewer.md` rather than duplicate host-manifest text.

Out of scope: forge read/write token separation, `.agents/review-policy.json`, `.github/workflows/`, Rust/firmware crates.

## Capabilities

### Modified Capabilities
- `review-workflow`: updates "Host review-launch manifests keep the bbstack effort floor and Gemini guard" to retire the duplicate host-manifest Ponytail requirement in favor of `.agents/contracts/reviewer.md`.

## Impact

- `.agents/ateam.json`, `.agents/contracts/{coordinator,developer,judge,reviewer}.md`, `.agents/protocol.md`, `.agents/skills/{coordinate,handoff,prepare}/SKILL.md`, `.claude/skills/prepare/SKILL.md`, `.gemini/commands/prepare.toml`, `.agents/hosts/{herdr,enjoy,t3code}.toml`, `openspec/specs/review-workflow/spec.md`.
