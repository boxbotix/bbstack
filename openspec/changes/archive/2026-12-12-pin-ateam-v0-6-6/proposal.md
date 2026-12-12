# Proposal: Pin ateam v0.6.6, update review-policy model tiers, and refresh contracts and skills

Track: `design` (modifies protected gate file `.agents/review-policy.json`)
Addresses: #137
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-12-12) sha256:f2ecc647bca0

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the merge gate ranks developer and reviewer models or picks the default cross-provider reviewer:** the protected review policy adds the three newest OpenAI and Anthropic model releases ahead of their older family members while keeping every existing model entry and this repository's OpenAI-first reviewer preference intact, and requires your final commit-bound merge confirmation before landing.
- **When coordinated runs hit a third review rejection, place unplaced issues, or run any repository workflow skill:** the contracts and skills adopt the latest harness release's third-rejection judge model separation, single judged-continuation cap, and clarified skill instructions, drop the temporary workaround for the upstream backlog milestone rule now removed upstream, and keep this repository's Rust mutation tools, T3 Code routing, roadmap milestone evidence, and protected gate-file rules intact.

## Why

The workstation binary (`/Users/coby/go/bin/ateam`) is now `v0.6.6`, while `.agents/ateam.json:1` pins `v0.6.2`. On `main` (`2e9a87d`), `ateam doctor --check` fails on the `v0.6.2` pin and drifted instructions in `.agents/contracts/{coordinator,judge}.md`, and warns that `.agents/review-policy.json` lacks three entries from `ateam`'s `v0.6.6` reference table (`claude:claude-fable-5-2`, `codex:gpt-6.3-astra`, `claude:claude-haiku-5-5`, #797). Upstream `v0.6.3`–`v0.6.5` also remove `ateam`'s `Under consideration` feature-freeze rule from `judge.md` (#782), clarify all nine canonical skills (#781), and harden third-rejection judge model separation and continuation caps (#783).

## What Changes

- Bump `ateam_version` in `.agents/ateam.json:1` and the adaptation header in `.agents/protocol.md:3` to `v0.6.6`.
- Add `codex:gpt-6.3-astra` and `claude:claude-fable-5-2` to `frontier` and `claude:claude-haiku-5-5` to `light` in `.agents/review-policy.json:4-42` ahead of their older family members, preserving all existing entries.
- Refresh `.agents/contracts/coordinator.md` and `.agents/skills/{cleanup,design,pickup,prepare}/SKILL.md` verbatim from `ateam init` `v0.6.6`.
- Merge `v0.6.3`–`v0.6.5` updates (#781, #782, #783) into `.agents/contracts/judge.md` and `.agents/skills/{coordinate,handoff,ponytail,preflight,review-pr}/SKILL.md`, retiring the superseded `Under consideration` clause in `judge.md:19` while keeping `bbstack`'s Rust (`cargo mutants`, no `npm ci`), T3 Code, `docs/ROADMAP.md`, and § 4 *Gate files* adaptations.

Out of scope: `.agents/hosts/*`, `.github/workflows/*`, `Taskfile.yml`, `openspec/specs/*`, forge read/write token separation, Rust/firmware crates.

## Impact

- `.agents/ateam.json`, `.agents/review-policy.json` (gate file), `.agents/protocol.md`, `.agents/contracts/{coordinator,judge}.md`, `.agents/skills/{cleanup,coordinate,design,handoff,pickup,ponytail,preflight,prepare,review-pr}/SKILL.md`.
