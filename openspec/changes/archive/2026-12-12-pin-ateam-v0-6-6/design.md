# Design: Pin ateam v0.6.6, update review-policy model tiers, and refresh contracts and skills

## Context

- `.agents/ateam.json:1` pins `"v0.6.2"`; `.github/workflows/ci.yml:43` and `.github/workflows/merge-check.yml:49,87` install `ateam` from that pin, and `Taskfile.yml:79,92` runs `ateam doctor --check` inside `task verify`.
- On `main` (`2e9a87d`) with workstation `ateam v0.6.6`, `ateam doctor --check` exits 1 with four violations (`.agents/contracts/coordinator.md`, `.agents/contracts/judge.md`, and the two `v0.6.2` vs `v0.6.6` pin checks) and warns that `.agents/review-policy.json:4-42` lacks `claude:claude-fable-5-2`, `codex:gpt-6.3-astra`, and `claude:claude-haiku-5-5` (#797).
- `.agents/review-policy.json:4-17` lists `codex` entries ahead of `claude` in `frontier` (`codex:gpt-6.2-astra`, `codex:gpt-6-astra`, `claude:opus`, …, `claude:fable`, `claude:claude-fable-5-1`, `claude:claude-fable-5`, `gemini:gemini-4-carbon`), and `.agents/review-policy.json:19` already includes `codex:gpt-6.2-sol` in `workhorse`. `.agents/protocol.md:58-61` classifies `.agents/review-policy.json` as a protected gate file requiring owner proposal approval and final head-bound `gate-change-approved: <sha>`.
- Diffing pristine `ateam init` `v0.6.2` against `v0.6.6` shows upstream changes only in `.agents/contracts/{coordinator,judge}.md` (#782, #783) and `.agents/skills/{cleanup,coordinate,design,handoff,pickup,ponytail,preflight,prepare,review-pr}/SKILL.md` (#781, #783); `.agents/contracts/{architect,developer,reviewer}.md`, `.agents/README.md`, `openspec/config.yaml`, and all adapters are byte-identical to `v0.6.2`.
- `.agents/contracts/judge.md:19` currently carries a `bbstack` adaptation scoping `v0.6.2`'s `Under consideration` milestone sentence (`judge.md:7`), which upstream `v0.6.3` (#782) removed from `judge.md:7`.

## Goals / Non-Goals

- **Goals:** `task verify` (`ateam doctor --check`) exits 0 on `v0.6.6` with `violations: []` and zero `review-policy.json` model-tier warnings; `review-policy.json` ranks `codex:gpt-6.3-astra`, `claude:claude-fable-5-2`, and `claude:claude-haiku-5-5` in their reference tiers while preserving existing entries; `coordinator.md`, `judge.md`, and all nine skills adopt `#781`–`#783` without losing `bbstack`'s Rust, T3 Code, roadmap, or § 4 gate-file rules.
- **Non-Goals:** modifying `.agents/hosts/*`, `.github/workflows/*`, `Taskfile.yml`, `openspec/specs/*`, or Rust/firmware crates; splitting forge read/write tokens.

## Decisions

### Decision 1: Insert `v0.6.6`'s three new reference model IDs into `.agents/review-policy.json` ahead of their older family members while keeping `bbstack`'s `codex`-first `frontier` order

- **Option A (Recommended): Add `"codex:gpt-6.3-astra"` at `.agents/review-policy.json:5` (ahead of `"codex:gpt-6.2-astra"`), `"claude:claude-fable-5-2"` after `"claude:fable"` (ahead of `"claude:claude-fable-5-1"`), and `"claude:claude-haiku-5-5"` after `"claude:haiku"` in `light` (ahead of `"claude:claude-haiku-4-5"`), keeping every existing entry untouched.**
  - *Cost:* 3 lines in `.agents/review-policy.json` plus one final owner `gate-change-approved: <sha>` confirmation before merge.
  - *Blast radius:* Clears `ateam doctor`'s `#797` warning, allows `ateam review gate` and `ateam review compare` (post-merge) to rank `gpt-6.3-astra`, `claude-fable-5-2`, and `claude-haiku-5-5` instead of treating them as unmapped, and promotes `codex:gpt-6.3-astra` to first default cross-provider reviewer for non-Codex PRs once merged to `main`.
  - *Forecloses:* Leaving `gpt-6.3-astra` or `claude-fable-5-2` unranked in `task merge:check`, or keeping `gpt-6.2-astra` ahead of `gpt-6.3-astra` in default offer order.
- **Option B: Keep `.agents/review-policy.json` untouched and leave `v0.6.6`'s three new models unmapped.**
  - *Cost:* Zero gate-file edits (stays on `quick` track with no `gate-change-approved` step).
  - *Blast radius:* `ateam doctor` emits a permanent `model_tiers lacks 3 entries` warning, and any developer or reviewer run using `gpt-6.3-astra`, `claude-fable-5-2`, or `claude-haiku-5-5` is ranked as unmapped by `ateam review gate`.
  - *Forecloses:* Warning-free `ateam doctor` parity with `v0.6.6` and native tier ranking for current Codex/Claude models.
- **Adopter seam:** Until this PR merges to `main`, `ateam review request` and `ateam review gate` read `origin/main`'s policy, so this PR's own review still defaults to `codex:gpt-6.2-astra`; after merge, `ateam review request` offers `codex:gpt-6.3-astra` first (with `--reviewer codex:gpt-6.2-astra:high` still eligible). Doing nothing on callers works unchanged.

### Decision 2: Refresh `coordinator.md` and four unmodified skills verbatim from `v0.6.6`, merge `#781`–`#783` into `judge.md` and five adapted skills, and retire the superseded `#782` `Under consideration` workaround

- **Option A (Recommended): Take `.agents/contracts/coordinator.md` and `.agents/skills/{cleanup,design,pickup,prepare}/SKILL.md` verbatim from `ateam init` `v0.6.6`, update `.agents/contracts/judge.md` to `v0.6.6` while keeping `bbstack`'s `docs/ROADMAP.md` placement and § 4 gate-file adaptation (dropping the retired `Under consideration` sentence note), and merge `v0.6.6` wording/convergence updates into `.agents/skills/{coordinate,handoff,ponytail,preflight,review-pr}/SKILL.md` preserving `cargo mutants`, no `npm ci`, T3 Code flags, and `docs/ROADMAP.md` judge evidence.**
  - *Cost:* Updates across 2 contracts, 9 skills, `.agents/ateam.json:1`, and `.agents/protocol.md:3`.
  - *Blast radius:* Aligns all contracts and skills with `v0.6.6` (#781, #782, #783) while preserving every `bbstack` invariant tested in PR #136.
  - *Forecloses:* Unlimited hold-my-beer continuation loops past a third review rejection (#783) or third-rejection judges sharing the reviewer's model when another model/provider is available.
- **Option B: Update only `.agents/ateam.json` and `.agents/contracts/{coordinator,judge}.md` to satisfy `ateam doctor --check`, leaving all nine skills at `v0.6.2`.**
  - *Cost:* 9 fewer skill files touched.
  - *Blast radius:* Leaves `.agents/skills/coordinate/SKILL.md:48` out of sync with `.agents/contracts/{coordinator,judge}.md` on `#783`'s third-rejection judge selection, `review-rounds-continue: 3` outside-read rule, and fourth-rejection owner stop.
  - *Forecloses:* Consistent contract-to-skill behavior during `/coordinate` runs on Milestone 1.
- **Adopter seam:** Coordinators and judges follow `v0.6.6`'s third-rejection convergence rules automatically; T3 Code, herdr, Enjoy, and Rust `cargo mutants` callers keep their exact existing commands. Doing nothing requires no workflow changes.

## Risks / Trade-offs

- **`ateam review request` reads `origin/main` policy before merge:** This PR's cross-provider review will run on `codex:gpt-6.2-astra` (`high`), which is valid under both `origin/main` and the candidate policy.
- **Protected gate-file touch (`.agents/review-policy.json`):** Requires direct owner approval at both proposal stop boundary and final post-archive head SHA (`gate-change-approved: <sha>`).

## Migration Plan

1. Owner approves `proposal.md` + `design.md` digest from `ateam state spec-queue`, clearing Task 1's `Hold: OPEN-Q`.
2. Apply `v0.6.6` pin, `review-policy.json` tier additions, and contract/skill refreshes; run `task verify` (`ateam doctor --check` `passed: true`, `violations: []`, zero tier warnings).
3. Obtain cross-provider `Verdict: APPROVE` via herdr, archive `pin-ateam-v0-6-6` in one docs-only commit, record owner `gate-change-approved: <sha>` at the final live head SHA, squash-merge to `main`, and prune the worktree.
4. Rollback: `git revert` the squash commit on `main`.

## Open Questions

- **Owner ruling required (gate file `.agents/review-policy.json`):** Approve Option A on Decision 1? **Recommended answer:** Yes.
- **Owner ruling required (contracts and skills refresh scope):** Approve Option A on Decision 2? **Recommended answer:** Yes.
