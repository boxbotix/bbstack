# Design: Have the merge gate verify both required checks in the main ruleset

## Context

- `.github/workflows/ci.yml:1-3,18-20` defines the `CI` workflow and job `Required`.
- `.github/workflows/merge-check.yml:10,62-66,89-94` defines the `Merge check` workflow and runs `ateam review gate "$PR_NUMBER"` at line `94` with `GH_TOKEN`, `GH_REPO`, and `PR_NUMBER` (`lines 90-93`), leaving `ATEAM_REQUIRED_CHECKS` unset.
- `Taskfile.yml:56-60` defines `merge:check` as bare `ateam review gate {{.CLI_ARGS}}`, also leaving `ATEAM_REQUIRED_CHECKS` unset (`git log -S 'ATEAM_REQUIRED_CHECKS'` matches only commit `4bdd0e4`'s historical OpenSpec prose reference in `openspec/changes/archive/2026-11-29-pin-ateam-v0-4-9-hold-my-beer/design.md:14`).
- Active GitHub branch ruleset `27981071` (`main`, `enforcement: "active"`, `strict_required_status_checks_policy: true`) requires two status check contexts: `Required` and `Merge check` (GitHub Actions integration `15368`).
- In pinned `ateam v0.4.9` (`.agents/ateam.json:1`), `gatecmd.go:58,64-72` splits `ATEAM_REQUIRED_CHECKS` on commas and `gate_github.go:177-179` falls back to `[]string{"Required"}` when unset, checking only `Required` and silently ignoring whether `Merge check` remains required on `main`.
- `.agents/protocol.md:3,54-60` classifies `.github/workflows/` as a gate-file tree requiring the `design` track, cross-provider review, and owner `gate-change-approved: <sha>` confirmation on the final head SHA even while `"hold_my_beer": true` is active.

## Goals / Non-Goals

- **Goals:** Ensure both GitHub Actions `Merge check` and local `task merge:check` fail closed if either `Required` or `Merge check` is missing or non-strict in `main`'s branch ruleset; codify this guarantee in `openspec/specs/review-workflow/spec.md`.
- **Non-Goals:** Installing `.github/workflows/gate-files.yml` or `scripts/gate-files.sh`; altering GitHub ruleset `27981071`; modifying `awaiting` probe logic (`merge-check.yml:24-61`); touching any Rust or firmware crate.

## Decisions

### Decision 1: Set `ATEAM_REQUIRED_CHECKS: Required,Merge check` on `.github/workflows/merge-check.yml:90-94`

- **Option A (Recommended): Configure `ATEAM_REQUIRED_CHECKS: Required,Merge check` on the `ateam review gate` step in `.github/workflows/merge-check.yml:90-94`.**
  - *Cost:* Two lines (comment + env entry) in `.github/workflows/merge-check.yml`.
  - *Blast radius:* `Merge check` job only; matches the exact two contexts already active in ruleset `27981071`.
  - *Forecloses:* Catching drift of a `Gate files` status context unless and until `gate-files.yml` is adopted.
- **Option B: Configure `ATEAM_REQUIRED_CHECKS: Required,Merge check,Gate files` (upstream's 3-context list) and install `gate-files.yml` + ruleset update.**
  - *Cost:* New workflow, shell script, and repository ruleset mutation.
  - *Blast radius:* Adds a third required CI job across every PR in `bbstack` beyond `#120`'s scope.
  - *Forecloses:* Landing `#120` without mutating repository branch-protection rulesets.
- **Adopter seam:** Contributors renaming `Required` (`.github/workflows/ci.yml:19`) or `Merge check` (`.github/workflows/merge-check.yml:65`), or editing `main` ruleset `27981071`, must update `ATEAM_REQUIRED_CHECKS` in lockstep. If a contributor does nothing during normal PR work, `Merge check` passes and logs both contexts.

### Decision 2: Default `ATEAM_REQUIRED_CHECKS` to `Required,Merge check` in `Taskfile.yml:56-60`

- **Option A (Recommended): Set `ATEAM_REQUIRED_CHECKS="${ATEAM_REQUIRED_CHECKS:-Required,Merge check}"` in `Taskfile.yml:56-60` (`merge:check`).**
  - *Cost:* One line in `Taskfile.yml:59`.
  - *Blast radius:* Local `task merge:check -- <pr>` runs only (`task verify` does not invoke `merge:check`).
  - *Forecloses:* Running `task merge:check` against only `Required` unless the caller explicitly overrides `ATEAM_REQUIRED_CHECKS=Required`.
- **Option B: Leave `Taskfile.yml:56-60` unchanged as bare `ateam review gate {{.CLI_ARGS}}`.**
  - *Cost:* Zero lines in `Taskfile.yml`.
  - *Blast radius:* Local developer/reviewer `task merge:check -- <pr>` (`protocol.md:22`) diverges from CI and continues checking only `Required`.
  - *Forecloses:* Detecting a dropped `Merge check` ruleset requirement during local pre-merge verification.
- **Adopter seam:** Developers and reviewers running `task merge:check -- <pr>` get identical two-context ruleset verification locally and in CI, while diagnostic callers can still pass `ATEAM_REQUIRED_CHECKS=... task merge:check -- <pr>`. If they do nothing special, `task merge:check -- <pr>` checks both contexts automatically.

## Risks / Trade-offs

- **Self-hosted `pull_request` workflow evaluation:** As noted in `.github/workflows/merge-check.yml:5-9`, GitHub loads `merge-check.yml` from the PR branch on `pull_request` events, which lets this PR prove the two-context log live on GitHub Actions while cross-provider review + owner `gate-change-approved: <sha>` guard the workflow edit itself.
- **Whitespace around comma-separated names:** `gatecmd.go:66-70` trims whitespace around each comma-separated token (`Required,Merge check` -> `["Required", "Merge check"]`), matching the exact `Merge check` context name with its internal space preserved.

## Migration Plan

1. Obtain owner `Approved-by:` digest on `proposal.md` + `design.md` (gate-file change does not route to a judge).
2. Update `.github/workflows/merge-check.yml:90-94`, `Taskfile.yml:56-60`, and `openspec/specs/review-workflow/spec.md`; validate with `actionlint`, `task verify`, upstream `ateam` ruleset fixtures, and live/negative `task merge:check` checks.
3. Obtain cross-provider `Verdict: APPROVE`, archive this OpenSpec change in one docs-only commit, record owner `gate-change-approved: <sha>` on the final head SHA, and squash-merge.
4. Rollback: revert the squash commit to restore default single-context (`Required`) checking.

## Open Questions

- **Owner ruling required (gate file `.github/workflows/merge-check.yml`):** Approve Option A on Decision 1 (`ATEAM_REQUIRED_CHECKS: Required,Merge check` in `merge-check.yml`) and Option A on Decision 2 (matching default in `Taskfile.yml` `merge:check`)? **Recommended answer:** Yes — approve both recommended options via `Approved-by:` on `proposal.md`, then confirm head-bound `gate-change-approved` after cross-provider review.
