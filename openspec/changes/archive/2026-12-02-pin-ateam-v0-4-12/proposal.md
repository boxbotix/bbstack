# Proposal: Pin ateam v0.4.12 and add reviewer Ponytail guidance

Track: `design` (modifies gate files `.agents/hosts/*.toml` and updates `review-workflow` spec)
Addresses: #129, #127
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-12-02) sha256:4e506cbb0981

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an agent requests a code review inside the terminal application:** review requests run directly from linked worktrees without extra environment overrides, still enforce at least high reasoning effort, still check live project hook approval before starting an unattended OpenAI reviewer, still stop before launching an unattended Gemini reviewer there, and still omit support for the older terminal multiplexer.
- **When any supported host starts an automated code reviewer:** the launch prompt instructs the reviewer to apply this repository's simplicity ladder, report the complete family of any finding in the first round, keep security, safety, trust-boundary, data-loss, and test defects blocking, and treat completeness or hardening asks on documented temporary workarounds as non-blocking unless they name a concrete failure and how it occurs.

## Why

The workstation binary (`/Users/coby/go/bin/ateam`) is now `v0.4.12`, while `.agents/ateam.json:1` pins `v0.4.11`. On `main` (`1c72247`), `ateam doctor --check` fails on the `v0.4.11` binary/hook pin and drifted review instructions in `.agents/contracts/developer.md`. `v0.4.12` ships native herdr-app (`hc`) detection (#537), `agy` session/branch identity (#540), MCP `dir` worktree targeting (#534), linked-worktree Codex trust inheritance (#529), Herdr Gemini reviewer refusal (#539), and `hc` coordinator/judge recipes with `ATEAM_AGY_UNATTENDED=1` (#541). Separately, #127 requests temporary reviewer Ponytail guidance in `.agents/hosts/{herdr,enjoy,t3code}.toml` until C360Studio/ateam#538 lands so review rounds do not spiral on marked `shortcut:` interims.

## What Changes

- Bump `ateam_version` in `.agents/ateam.json` and the label in `.agents/protocol.md:3` to `v0.4.12`.
- Refresh `.agents/contracts/{coordinator,judge}.md` and `.agents/skills/{coordinate,preflight,review-pr}/SKILL.md` verbatim from `v0.4.12` (replacing PR #126's `coordinate` shortcut).
- Three-way merge `v0.4.12` into `.agents/contracts/developer.md`, `.agents/protocol.md`, and `.agents/skills/ponytail/SKILL.md`, preserving `bbstack`'s Rust/gate-file/clean-room adaptations.
- Update `.agents/hosts/herdr.toml` to `v0.4.12` (dropping `#537`/`#529` CLI flags/dry-run workarounds), keeping `bbstack`'s effort floor, Gemini guard, and `codex app-server` `hooks/list` trust check (`shortcut:` C360Studio/ateam#552), while omitting `herdr-cli.toml`.
- Fold #127's reviewer Ponytail proportionality guidance (`shortcut:` C360Studio/ateam#538) into `.agents/hosts/{herdr,enjoy,t3code}.toml`.
- Update `openspec/specs/review-workflow/spec.md` for `v0.4.12` Herdr Gemini refusal and the reviewer Ponytail clause.

Out of scope: separating forge read/write tokens, `.agents/review-policy.json`, `.github/workflows/`, Rust/firmware crates.

## Capabilities

### Modified Capabilities
- `review-workflow`: updates "Host review-launch manifests keep the bbstack effort floor and Gemini guard" to cover `v0.4.12` Herdr behavior and the reviewer Ponytail proportionality clause (#127).

## Impact

- `.agents/ateam.json`, `.agents/contracts/{coordinator,developer,judge}.md`, `.agents/protocol.md`, `.agents/skills/{coordinate,ponytail,preflight,review-pr}/SKILL.md`, `.agents/hosts/{herdr,enjoy,t3code}.toml`, `openspec/specs/review-workflow/spec.md`.
