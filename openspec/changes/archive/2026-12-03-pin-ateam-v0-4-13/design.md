# Design: Pin ateam v0.4.13 and retire superseded host-manifest shortcuts

## Context

- `.agents/ateam.json:1` pins `"v0.4.12"`; `.github/workflows/ci.yml:43` and `.github/workflows/merge-check.yml:49,87` install ateam from that pin, and `Taskfile.yml:79,92` runs `ateam doctor --check` inside `task verify`.
- On `main` (`87d79ab`) with workstation `ateam v0.4.13` (`17fb68e`), `ateam doctor --check` fails with seven violations: missing `.agents/skills/prepare/SKILL.md`, `.claude/skills/prepare/SKILL.md`, and `.gemini/commands/prepare.toml`; drifted review instructions in `.agents/contracts/developer.md` and `.agents/contracts/reviewer.md`; and the two `v0.4.12` binary/hook pin mismatches.
- Diffing a pristine `ateam init` `v0.4.13` tree against `87d79ab` shows:
  - New files: `.agents/skills/prepare/SKILL.md` (45 lines), `.claude/skills/prepare/SKILL.md` (4 lines), `.gemini/commands/prepare.toml` (2 lines).
  - Verbatim upstream updates: `.agents/contracts/coordinator.md:9` (gate-file change stops only its unit), `.agents/contracts/judge.md:7-9` (proposal judge leaves `Judged-by:` uncommitted in developer worktree; Ponytail simplicity ruling), `.agents/contracts/reviewer.md:9-13` (Ponytail proportionality on findings, #538; blocking-bar scoping, #523; invariant-note check, #522), `.agents/skills/coordinate/SKILL.md:10,22,24,34` (`--cwd` + `ATEAM_ROLE=review` for judges, #542), `.agents/skills/handoff/SKILL.md:22` (superseding handoff comments, #547).
  - Adapted files: `.agents/contracts/developer.md:5-23` (post-`REQUEST CHANGES` invariant comment, committing judge's `Judged-by:` edit, `gh pr checks` exit-8 note, handoff correction; line 21 holds `bbstack`'s gate-file adaptation) and `.agents/protocol.md:3,20-24,52-60` (`--no-track` worktree claim, archived-task tick check #570; lines 54-60 hold `bbstack`'s *Gate files* rule enforcing `openspec/specs/review-workflow/spec.md:26-28`). `.agents/skills/ponytail/SKILL.md:24` differs only in `cargo mutants` vs `task mutate:check` and stays as-is.
- Host manifests (`.agents/hosts/{herdr.toml:6-15,40,enjoy.toml:5-6,24,t3code.toml:5-6,26}`, governed by `openspec/specs/review-workflow/spec.md:41-54`):
  - `herdr.toml:6-11,40` carries the `codex app-server` `hooks/list` shell gate (`shortcut:` C360Studio/ateam#552); `v0.4.13` closed #552 in `ateam review request` (`hooks/list` refusal when hooks are modified/untrusted/missing, falling back to `config.toml` only when `codex` cannot answer).
  - All three manifests carry #127's reviewer Ponytail clause (`shortcut:` C360Studio/ateam#538); `v0.4.13` closed #538 in `.agents/contracts/reviewer.md:9-11`.
  - Upstream `v0.4.13`'s `herdr.toml:31` still says `answer the dialog with hc keys`; `bbstack`'s `herdr.toml:40` carries the owner-only startup consent recovery from #130.

## Goals / Non-Goals

- **Goals:** `task verify` (`ateam doctor --check`) exits 0 with `violations: null` on `v0.4.13`; `prepare` skill and adapters are installed; `#538` and `#552` `shortcut:` interims are retired from `.agents/hosts/*.toml` while preserving `bbstack`'s effort floor, Gemini guard, owner-only consent recovery, and § 4 *Gate files* policy.
- **Non-Goals:** supporting `herdr` 0.9.5 (`herdr-cli.toml`); changing `.agents/review-policy.json`, `.github/workflows/`, forge tokens, or Rust/firmware crates.

## Decisions

### Decision 1: Retire the `#538` and `#552` `shortcut:` interims from `.agents/hosts/{herdr,enjoy,t3code}.toml` while keeping effort floor, Gemini guard, and owner-only consent recovery

- **Option A (Recommended): Remove both `shortcut:` blocks and inline prompt clauses from `.agents/hosts/{herdr,enjoy,t3code}.toml`, update `review-workflow/spec.md` to cite `.agents/contracts/reviewer.md` for Ponytail guidance, and retain `bbstack`'s effort floor, Gemini guard, and `herdr.toml`'s owner-only consent recovery.**
  - *Cost:* Trims ~15 lines across the three manifests and one clause in `openspec/specs/review-workflow/spec.md`.
  - *Blast radius:* Agent-launched review prompts drop duplicate Ponytail instructions (now read from `reviewer.md:9-11`) and `herdr.toml` relies on `ateam review request`'s native `codex app-server` `hooks/list` check (#552); if `codex app-server` fails to respond, `v0.4.13` falls back to `~/.codex/config.toml` key presence.
  - *Forecloses:* Fail-closed shell interception when `codex app-server` is broken/unresponsive on the workstation.
- **Option B: Keep either or both `shortcut:` clauses in `.agents/hosts/*.toml` alongside `v0.4.13`.**
  - *Cost:* Retains closed-issue `shortcut:` debt and runs `codex app-server` `hooks/list` twice on every Herdr Codex review launch (~3s extra latency).
  - *Blast radius:* Prompt duplication between host manifests and `reviewer.md:9-11` that can drift on future `ateam` upgrades.
  - *Forecloses:* Zero-`shortcut:` host manifests after #538 and #552 landed.
- **Adopter seam:** Agents requesting reviews under `hc` still run plain `ateam review request <n>`, which natively queries `codex app-server` `hooks/list` and refuses modified or untrusted hooks (exit 2); reviewers still apply Ponytail proportionality via `.agents/contracts/reviewer.md`. Doing nothing requires no extra flags.

## Risks / Trade-offs

- **`v0.4.13` `#552` fallback when `codex app-server` cannot answer:** Falls back to `config.toml` key read instead of hard-failing; acceptable because `herdr.toml`'s owner-only consent recovery still forbids answering any startup trust dialog with `hc keys`.
- **Stricter `v0.4.13` `spec:check` gates (#556, #570):** Delta requirements >500 chars and unticked archived tasks now fail `spec:check`; verified before push and archive.

## Migration Plan

1. Owner approves `proposal.md` + `design.md` digest in `proposal.md` and clears Task 1's `Hold: OPEN-Q`.
2. Apply `v0.4.13` pin, `prepare` skill/adapters, contract/skill/protocol merges, and host-manifest updates; verify `task verify` exits 0 (`violations: null`).
3. Obtain cross-provider `Verdict: APPROVE`, tick all tasks and archive `pin-ateam-v0-4-13` in one docs-only commit, record owner head-bound `gate-change-approved: <sha>`, and squash-merge.
4. Rollback: `git revert` the squash commit.

## Open Questions

- **Owner ruling required (gate files `.agents/hosts/*.toml`):** Approve Option A on Decision 1? **Recommended answer:** Yes.
