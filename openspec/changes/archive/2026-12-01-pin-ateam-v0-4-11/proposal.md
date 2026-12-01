# Proposal: Pin ateam v0.4.11 (herdr review launch fixes)

Track: `design` (modifies gate files `.agents/hosts/` and `.agents/review-policy.json`)
Addresses: #125
Author: `claude` (`claude-opus-5-5`, `low`)
Approved-by: coby (2026-12-01) sha256:2ab61c9aba26

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an agent asks for a code review inside the herdr app:** it starts the reviewer in a new herdr-app terminal (the new `hc` CLI, not the old `herdr` one, which this repository stops supporting), the reviewer's "review landed" message is typed into your terminal, and a Codex reviewer runs without approval prompts. Reviews there keep the same high-effort floor and Gemini rule as the other hosts. Until ateam itself learns the herdr app, the agent sets two extra options on the request.
- **When an agent asks for a code review inside Enjoy or T3 Code:** the launch instructions take the small upstream fixes, reviews still launch at high effort or above, and a Gemini review is still sent to a host that can pin its effort instead of running at the Gemini CLI's default.
- **When the harness checks which models count as strong enough to review:** three Gemini models drop to the tiers the harness's own reference table gives them, so a review by one of them no longer satisfies the "not weaker than the implementer" rule for work written by a top-tier model; you would pick a stronger reviewer for that work.

## Why

`/Users/coby/go/bin/ateam` now runs `v0.4.11`, while `.agents/ateam.json:1` pins `v0.4.9`. On `main` (`60388bb`), `ateam doctor --check` reports two violations (running and hook binary vs. pin) and warns that `.agents/review-policy.json:16-18` ranks `gemini-4-hydrogen`, `gemini-4-neon` and `gemini-4-argon` as `frontier` where ateam's reference table ranks them `light`, `workhorse` and `workhorse`. `v0.4.11` closes the "Codex reviewer launch under herdr" milestone, but it still targets the `herdr` 0.9.5 CLI; this repository now runs in the herdr app (herdr-core `hc` 0.1.23), which has no `herdr` binary and sets `HC_TERMINAL_ID` instead of `HERDR_ENV`/`HERDR_PANE_ID`. The owner ruled (2026-12-01) to support only the herdr app; upstream: C360Studio/ateam#537. Hold-my-beer stays on (`.agents/review-policy.json`, `"hold_my_beer": true`, from #122).

## What Changes

- Bump `ateam_version` in `.agents/ateam.json` to `v0.4.11` (CI and the merge check install from this pin).
- Take `v0.4.11`'s `.agents/contracts/judge.md` and `.agents/skills/review-pr/SKILL.md` verbatim; both are unmodified `v0.4.9` copies today.
- Rewrite `.agents/hosts/herdr.toml` for the herdr app (`hc run --bg` with the first task, `hc send` notify), carrying `v0.4.11`'s Codex unattended flags, `{notify}` and `--from`, as a marked shortcut until C360Studio/ateam#537.
- Merge `v0.4.11`'s host-manifest changes into `.agents/hosts/{enjoy,t3code}.toml`.
- Keep bbstack's effort floor and Gemini guard in all three.
- Re-tier the three Gemini models in `model_tiers` to match ateam's reference table.
- Add a `review-workflow` requirement that host manifests keep the effort floor and Gemini guard across ateam upgrades.

Out of scope: the separate read/write forge token warning (workstation setup), `.github/workflows/`, `effort_bands`, `cross_provider`, `review_launch`, `hold_my_beer`.

## Capabilities

### Modified Capabilities
- `review-workflow`: adds "Host review-launch manifests keep the bbstack effort floor and Gemini guard".

## Impact

- `.agents/ateam.json`, `.agents/review-policy.json`, `.agents/hosts/{herdr,enjoy,t3code}.toml`, `.agents/contracts/judge.md`, `.agents/skills/review-pr/SKILL.md`, `.agents/protocol.md:3` (version label), `openspec/specs/review-workflow/spec.md`.
