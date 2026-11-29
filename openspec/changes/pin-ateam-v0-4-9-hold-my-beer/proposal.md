# Proposal: Pin ateam v0.4.9 and enable hold-my-beer mode

Track: `design` (modifies gate file `.agents/review-policy.json`)
Addresses: #121
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-11-29) sha256:68c3c719e9c3

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a coordinated milestone pauses at a routine question, proposal, third review rejection, or resolved blocker:** instead of stopping for your reply on every item, the coordinator asks a separate high-effort model from a different provider to rule from the written evidence and comment on the issue or pull request; if the evidence is inconclusive, it still hands the question back to you, while gate-file changes, safety-path vehicle outcomes without sufficient evidence, and releases always stay yours.
- **When local verification or pull request checks validate agent contracts and workflow rules:** every check uses the updated harness release and refreshed role instructions, including archiving finished specifications after an approving review rather than before, while keeping this project's clean-room, safety-path, and Rust build rules intact and leaving workflow gate-file jobs unchanged.

## Why

The workstation binary (`/Users/coby/.local/bin/ateam`) runs `ateam v0.4.9` (`39a5302`), while `.agents/ateam.json:1` still pins `v0.4.6` (#82 / #83). Against `main` (`e485d44`), `ateam doctor --check` reports four violations: drifted review instructions in `.agents/contracts/developer.md` and `.agents/contracts/reviewer.md`, plus the `v0.4.6` vs. `v0.4.9` binary/hook pin mismatch. The owner also requested enabling `"hold_my_beer": true` in `.agents/review-policy.json` so `/coordinate` runs can delegate eligible non-gate rulings to an independent cross-provider judge.

## What Changes

- Bump `ateam_version` in `.agents/ateam.json` from `v0.4.6` to `v0.4.9`.
- Set `"hold_my_beer": true` in `.agents/review-policy.json`.
- Refresh `v0.4.7`–`v0.4.9` role contracts (`.agents/contracts/{coordinator,developer,judge,reviewer}.md`), canonical skills (`.agents/skills/{coordinate,design}/SKILL.md`), `openspec/config.yaml`, and `.agents/protocol.md` / `AGENTS.md` / `.agents/rules-index.md` Close archive-after-approval wording while preserving `bbstack`'s clean-room, safety-path, and Rust adaptations.
- Add a `review-workflow` requirement documenting judge delegation and owner-only gate approvals.

Out of scope: `.github/workflows/gate-files.yml`, `scripts/gate-files.sh`, `.github/workflows/merge-check.yml` (`#120`), and milestone `Order:` lines.

## Capabilities

### Modified Capabilities
- `review-workflow`: adds the requirement "Hold-my-beer judge delegation preserves owner-only gate approvals".

## Impact

- `.agents/ateam.json`, `.agents/review-policy.json`, `.agents/contracts/{coordinator,developer,judge,reviewer}.md`, `.agents/skills/{coordinate,design}/SKILL.md`, `.agents/protocol.md`, `AGENTS.md`, `.agents/rules-index.md`, `openspec/config.yaml`, `openspec/specs/review-workflow/spec.md`.
