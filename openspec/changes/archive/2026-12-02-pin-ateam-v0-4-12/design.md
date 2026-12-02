# Design: Pin ateam v0.4.12 and add reviewer Ponytail guidance

## Context

- `.agents/ateam.json:1` pins `"v0.4.11"`; `.github/workflows/ci.yml:43` and `.github/workflows/merge-check.yml:49,87` `go install` ateam from that pin, and `Taskfile.yml:79,92` runs `ateam doctor --check` inside `task verify`.
- On `main` (`1c72247`) with workstation `ateam v0.4.12` (`9a9d871`), `ateam doctor --check` fails with three violations: `.agents/contracts/developer.md: missing or drifted review instructions` and the two `v0.4.11` binary/hook pin mismatches.
- Diffing a pristine `ateam init` `v0.4.12` tree against `1c72247` shows changes in:
  - Verbatim upstream files: `.agents/contracts/coordinator.md:7`, `.agents/contracts/judge.md:3,7`, `.agents/skills/coordinate/SKILL.md:14,18,28,34` (replaces `bbstack`'s `v0.4.11` `hc` shortcut with upstream `hc` developer/judge recipes and `ATEAM_AGY_UNATTENDED=1`), `.agents/skills/preflight/SKILL.md:14`, `.agents/skills/review-pr/SKILL.md:26,35`.
  - Adapted files: `.agents/contracts/developer.md:7-19,21` (adds `gh pr checks <n> --watch --required` and wake-up/refusal rules; line 21 holds `bbstack`'s gate-file adaptation), `.agents/protocol.md:3,11,20,23,42` (adds `agy/<topic>` branches, Cargo `target/` rule, and § 2.5 wording alongside `bbstack`'s Rust/safety-path/gate-file sections), `.agents/skills/ponytail/SKILL.md:19,24` (adds caller/scenario rule and defensive-code rule; line 24 uses `cargo mutants`).
- Host manifests (`.agents/hosts/{herdr.toml:1-54,enjoy.toml:1-24,t3code.toml:1-27}`, governed by `openspec/specs/review-workflow/spec.md:41-50`):
  - Upstream `v0.4.12` splits old `herdr` 0.9.5 into `herdr-cli.toml` (not flagged by `doctor` when omitted), detects `HC_TERMINAL_ID` natively for `herdr.toml` (#537), inherits `main`'s Codex trust keys in linked worktrees (#529), and refuses `gemini` reviewers under `herdr` (#539; `--dry-run` warns).
  - `ateam` `v0.4.12` still checks `~/.codex/config.toml` key presence rather than live hook hashes (C360Studio/ateam#552); `bbstack`'s `herdr.toml:10-22,50` carries the `codex app-server` `hooks/list` trust gate from #126.
  - Issue #127 asks to add temporary reviewer Ponytail guidance to `.agents/hosts/{herdr,enjoy,t3code}.toml` until C360Studio/ateam#538 lands.

## Goals / Non-Goals

- **Goals:** `task verify` (`ateam doctor --check`) exits 0 with `violations: null` on `v0.4.12`; native `hc` review requests and `agy` worktree/state flows work without `v0.4.11` CLI workarounds; `bbstack`'s effort floor, Gemini guard, Codex `hooks/list` gate, and #127's Ponytail guidance render in host manifests.
- **Non-Goals:** supporting `herdr` 0.9.5 (`herdr-cli.toml`); changing `.agents/review-policy.json`, `.github/workflows/`, forge tokens, or any Rust/firmware crate.

## Decisions

### Decision 1: Merge `v0.4.12` `herdr.toml` keeping effort floor, Gemini guard, and `codex` `hooks/list` trust gate; omit `herdr-cli.toml`

- **Option A (Recommended): Merge `v0.4.12` `herdr.toml` with `bbstack`'s three guards (`shortcut:` C360Studio/ateam#552) and omit `herdr-cli.toml`.** Drop PR #126's `ATEAM_HOST=herdr --return-to $HC_TERMINAL_ID` and `--dry-run` workarounds (closed by #537 and #529), align launch prompt phrasing with `v0.4.12`, keep the `high` effort floor, Gemini guard (for `--dry-run` and parity with `review-workflow/spec.md:41-50`), and `codex app-server` `hooks/list` (`trustStatus == "trusted"`) check (`shortcut:` C360Studio/ateam#552), and continue omitting `herdr-cli.toml` per the 2026-12-01 owner ruling.
  - *Cost:* One merged manifest (`herdr.toml`) with one marked `shortcut:`.
  - *Blast radius:* `herdr` review launches only; `herdr` 0.9.5 CLI stays unsupported.
  - *Forecloses:* Byte-identity with upstream `herdr.toml` until #552/#538 and adopter policy alignment.
- **Option B: Take upstream `v0.4.12` `herdr.toml` plus effort floor/Gemini guard only, dropping the `hooks/list` check.**
  - *Cost:* Slightly shorter `herdr.toml`.
  - *Blast radius:* An edited `.codex/hooks.json` whose key already exists in `~/.codex/config.toml` passes `ateam review request` and stalls the unattended Codex pane on a trust prompt (#552).
  - *Forecloses:* Hash-verified unattended Codex launches before #552 lands.
- **Adopter seam:** Agents inside the herdr app now run plain `ateam review request <n>` (no `ATEAM_HOST` or `--return-to` needed); if `.codex/hooks.json` changes, open `codex` interactively once to re-trust hooks, or the `hooks/list` gate stops before `hc run`. Doing nothing on an untrusted edit stops cleanly instead of hanging a background terminal.

### Decision 2: Add temporary reviewer Ponytail guidance (#127) to `.agents/hosts/{herdr,enjoy,t3code}.toml`

- **Option A (Recommended): Append #127's Ponytail proportionality clause (`shortcut:` C360Studio/ateam#538) to the launch prompt in all three manifests.** Instructs launched reviewers to apply `AGENTS.md`'s Ponytail ladder: `shortcut:`-marked, issue-linked interims block only on a concrete hazard the shortcut introduces; name a finding's full family in round one with the minimal complete fix; hardening asks block only when naming the concrete failure and how it occurs; security, safety-path, trust-boundary, data-loss, and test rules remain blocking.
  - *Cost:* One shared sentence block + `shortcut:` comment across `.agents/hosts/{herdr,enjoy,t3code}.toml`.
  - *Blast radius:* Reviewer prompt guidance on agent-launched reviews; `.agents/contracts/reviewer.md` and `review-pr/SKILL.md` stay untouched for `doctor` parity.
  - *Forecloses:* Nothing; removed when C360Studio/ateam#538 ships.
- **Option B: Defer #127 until upstream C360Studio/ateam#538.**
  - *Cost:* Zero manifest text added now.
  - *Blast radius:* Gate-file and interim PRs remain exposed to multi-round sibling-finding spirals like #126 (5 rounds).
  - *Forecloses:* Immediate relief on this PR's own review and subsequent M1.5 PRs.
- **Adopter seam:** Authors marking intentional deferrals must write `// shortcut: <limit>, <when to upgrade>` (or `# shortcut:` in `.toml`/scripts) citing the tracking issue; omitting the issue or introducing a concrete hazard still blocks review.

## Risks / Trade-offs

- **Prompt-length growth in `.agents/hosts/*.toml`:** Adds ~70 words to launch prompts. Mitigation: concise single clause verified via `ateam review request --dry-run` across all three hosts and one live `hc` review on this PR.
- **Interactive `agy` sandbox friction:** Plain `agy` sessions sandbox `ateam`, `gh`, and `hc`. Mitigation: run harness/forge/host commands unsandboxed in interactive `agy`; coordinated unattended `agy` runs require `ATEAM_AGY_UNATTENDED=1`.

## Migration Plan

1. Owner approves `proposal.md` + `design.md` digest in `proposal.md` and clears Task 1's `Hold: OPEN-Q`.
2. Apply `v0.4.12` updates, host-manifest merges, and `review-workflow` spec delta; run `task verify` and live `agy` + `hc` checks.
3. Obtain cross-provider `Verdict: APPROVE`, archive `pin-ateam-v0-4-12` in one docs-only commit, record owner head-bound `gate-change-approved: <sha>`, and squash-merge.
4. Rollback: `git revert` the squash commit (and downgrade workstation `ateam` if reverting pin).

## Open Questions

- **Owner ruling required (gate files `.agents/hosts/*.toml`):** Approve Option A on Decision 1 and Decision 2? **Recommended answer:** Yes.
