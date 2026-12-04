# Design: Pin ateam v0.4.14 and adopt gate-integrity updates

## Context

- `.agents/ateam.json:1` pins `"v0.4.13"`; `.github/workflows/ci.yml:43` and `.github/workflows/merge-check.yml:49,87` install `ateam` from that pin, and `Taskfile.yml:79,92` runs `ateam doctor --check` inside `task verify`.
- On `main` (`e454d10`) with workstation `ateam v0.4.14` (`4816b3a`), `ateam doctor --check` exits 1 with three violations (`.agents/contracts/developer.md` review/ready drift plus the two `v0.4.13` vs `v0.4.14` pin checks) and warns that `.agents/hosts/enjoy.toml:21` does not instruct the reviewer to read `review-pr` from `origin/HEAD` (#600).
- `.github/workflows/merge-check.yml:12-15` runs on all `pull_request` base branches rather than `branches: [main]` (#604), allowing a `Merge check` status earned on a non-`main` base branch to sit on the PR head across a retarget to `main` until an `edited` rerun completes.
- `Taskfile.yml:56-92` defines `task merge:check` and `task verify` (executed by `.github/workflows/ci.yml:47`), yet `.agents/protocol.md:58-61`, `.agents/contracts/developer.md:23`, and `openspec/specs/review-workflow/spec.md:26-28` omit `Taskfile.yml` from `bbstack`'s gate-file list (#607).
- Diffing pristine `ateam init` `v0.4.14` against `e454d10` shows updates only in `.agents/contracts/coordinator.md:9` (#608), `.agents/contracts/judge.md:7` (#608), `.agents/contracts/developer.md:13,21` (#599, #607/#608), and `.agents/protocol.md` (#599, #606, #607); all skills and `.agents/contracts/reviewer.md` are byte-identical to `v0.4.13`.

## Goals / Non-Goals

- **Goals:** `task verify` (`ateam doctor --check`) exits 0 with `violations: null` and zero host-manifest warnings on `v0.4.14`; `merge-check.yml` filters on `branches: [main]`; `Taskfile.yml` and gate-file proposals stay owner-only under `hold_my_beer`; `enjoy.toml` carries `#600` alongside `bbstack`'s effort floor.
- **Non-Goals:** adding `.github/workflows/gate-files.yml` or `scripts/gate-files.sh`; splitting forge tokens; modifying `.agents/hosts/{herdr,t3code}.toml`, `.agents/review-policy.json`, or Rust/firmware crates.

## Decisions

### Decision 1: Scope `merge-check.yml` to `branches: [main]`, add `Taskfile.yml` to `bbstack`'s gate-file pathspecs, and keep gate-file proposals owner-only under `hold_my_beer`

- **Option A (Recommended): Add `branches: [main]` to `.github/workflows/merge-check.yml:13-15`, add `':(top,literal)Taskfile.yml'` to `.agents/protocol.md:58`, and adopt `#608` across `.agents/contracts/{coordinator,developer,judge}.md`, `.agents/protocol.md`, and `openspec/specs/review-workflow/spec.md`.**
  - *Cost:* 3 lines in `merge-check.yml`, 1 pathspec in `protocol.md:58`, and matching contract/spec clauses.
  - *Blast radius:* Side-branch PRs no longer run `Merge check` (`ateam review gate` `v0.4.14` also refuses non-default bases), and any future PR or proposal touching `Taskfile.yml` stops for owner proposal approval and head-bound `gate-change-approved: <sha>`.
  - *Forecloses:* Delegating a `Taskfile.yml` or workflow proposal to a `hold_my_beer` judge, or reusing a side-branch `Merge check` status after retargeting to `main`.
- **Option B: Bump `.agents/ateam.json` and `.agents/contracts/developer.md` only, leaving `merge-check.yml` unfiltered and `Taskfile.yml` outside `bbstack`'s gate-file check.**
  - *Cost:* Saves ~10 lines across `merge-check.yml`, `protocol.md`, and `review-workflow/spec.md`.
  - *Blast radius:* Leaves `merge-check.yml` out of step with `v0.4.14`'s default-branch rule (#604) and allows `hold_my_beer` judges to approve proposals modifying `Taskfile.yml` (`task verify` / `task merge:check`).
  - *Forecloses:* Parity with `v0.4.14`'s `#604`, `#607`, and `#608` gate-integrity guarantees.
- **Adopter seam:** Developers run the updated one-liner in `.agents/protocol.md` § 4 *Gate files* and list planned gate-file edits from `tasks.md` (or `none`) in proposal handoffs; coordinators skip starting a judge whenever a proposal names a gate file or omits that declaration. Doing nothing on normal Rust/docs PRs changes nothing.

### Decision 2: Add `v0.4.14`'s `origin/HEAD` review-skill fallback to `.agents/hosts/enjoy.toml` while preserving `bbstack`'s `high` effort floor and permission ceiling

- **Option A (Recommended): Insert `#600`'s `git show origin/HEAD:<path>` fallback and detached-worktree reminder into `.agents/hosts/enjoy.toml:21`, keeping `bbstack`'s `high` effort floor, `antigravity` provider mapping, and omitted `permissionMode`.**
  - *Cost:* 4 comment lines and 1 sentence in `.agents/hosts/enjoy.toml`.
  - *Blast radius:* Clears `ateam doctor`'s `#600` warning and prevents Enjoy reviewers started on a stale or harness-editing branch from reading missing or PR-modified review instructions.
  - *Forecloses:* Having an Enjoy reviewer silently evaluate a PR using that PR's own edited `reviewer.md` or `review-pr/SKILL.md`.
- **Option B: Keep `.agents/hosts/enjoy.toml` unchanged and tolerate `ateam doctor`'s `#600` warning.**
  - *Cost:* Zero edits to `enjoy.toml`.
  - *Blast radius:* Permanent warning in `ateam doctor` and unsafe review bootstrap when Enjoy's main checkout sits on an older or PR-modified branch.
  - *Forecloses:* Warning-free `ateam doctor` host-manifest checks.
- **Adopter seam:** Callers still run `ateam review request <pr>` under Enjoy; the rendered prompt tells the reviewer how to read `origin/HEAD` if needed. Doing nothing requires no new CLI flags.

## Risks / Trade-offs

- **Touch to `.github/workflows/merge-check.yml` runs from PR head on `pull_request`:** Mitigated by keeping `merge-check.yml`'s `ref: ${{ github.event.pull_request.base.sha }}` checkouts intact, cross-provider review, and owner `gate-change-approved: <sha>` at the final head.
- **`v0.4.14` `#606` treats agent instruction files as code for review:** Any future PR touching `AGENTS.md`, `CLAUDE.md`, `.agents/protocol.md`, `.agents/rules-index.md`, `.agents/contracts/`, or `.agents/skills/` requires `implemented-by:` + `reviewed-by:`; documented in `.agents/protocol.md` § 4.

## Migration Plan

1. Owner approves `proposal.md` + `design.md` digest in `proposal.md` and removes Task 1's `Hold: OPEN-Q`.
2. Apply `v0.4.14` pin, `merge-check.yml` branch filter, `enjoy.toml` `#600` update, contract/protocol merges, and verify `task verify` exits 0 (`violations: null`).
3. Obtain cross-provider `Verdict: APPROVE` via live `hc` review, archive `pin-ateam-v0-4-14` in one docs-only commit, record owner `gate-change-approved: <sha>` at final head, and squash-merge.
4. Rollback: `git revert` the squash commit.

## Open Questions

- **Owner ruling required (gate files `.github/workflows/merge-check.yml`, `Taskfile.yml` rule):** Approve Option A on Decision 1? **Recommended answer:** Yes.
- **Owner ruling required (gate file `.agents/hosts/enjoy.toml`):** Approve Option A on Decision 2? **Recommended answer:** Yes.
