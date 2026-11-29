# Proposal: Have the merge gate verify both required checks in the main ruleset
Approved-by: coby (2026-11-29) sha256:32a8937dd073

## Track

`design`: modifies gate file `.github/workflows/merge-check.yml` and adds a Requirement under `openspec/specs/review-workflow/spec.md`.

## Decisions you are making by approving
Approving accepts the recommended option of each decision unless you name another.
- Every pull request merge check on the forge will verify that branch protection on the default branch still requires both the build check and the review gate check, failing if either requirement is removed, without adding a separate gate workflow.
- Running the local merge check task from a terminal will verify those same two branch protection checks by default while still letting a caller override the list for testing.

## Why

GitHub ruleset `27981071` on `main` actively requires both `Required` and `Merge check` (with strict up-to-date enforcement), but `.github/workflows/merge-check.yml:89-94` and `Taskfile.yml:56-60` invoke `ateam review gate` without `ATEAM_REQUIRED_CHECKS`, causing `ateam` to verify only `Required` (`#120`). If `Merge check` were accidentally removed from the `main` ruleset, the gate would continue reporting `merge-check: ok` without detecting the configuration drift.

## What Changes

1. Set `ATEAM_REQUIRED_CHECKS: Required,Merge check` on the `ateam review gate` step in `.github/workflows/merge-check.yml:89-94`.
2. Default `ATEAM_REQUIRED_CHECKS` to `Required,Merge check` in `Taskfile.yml:56-60` (`merge:check`) while preserving caller overrides.
3. Add the `Merge gate verifies both required branch-protection checks` requirement to `openspec/specs/review-workflow/spec.md`.

## Scope & Non-Goals

- **In-bounds:** `.github/workflows/merge-check.yml`, `Taskfile.yml`, `openspec/specs/review-workflow/spec.md`, and this OpenSpec change (`#120`).
- **Non-goals:** Adding `.github/workflows/gate-files.yml` or `scripts/gate-files.sh`, mutating GitHub ruleset `27981071`, or changing Rust crates/firmware.

## Definition of Done

- `actionlint .github/workflows/merge-check.yml .github/workflows/ci.yml` exits 0 with no diagnostics, and `task verify` exits 0 introducing no new warnings beyond the `main` baseline (`Cargo.toml:30` unused workspace dependency `heapless`, `crates/bblink/Cargo.toml:10` unused dependency `bbcore`, and `ateam doctor --check` host/token advisories).
- Normal `task merge:check` and GitHub `Merge check` runs evaluate and log both `context=Required` and `context=Merge check`, and a negative fixture/probe missing a required context fails closed.
- Cross-provider `Verdict: APPROVE` recorded, OpenSpec change archived after approval, and owner `gate-change-approved: <sha>` recorded on the final head SHA before squash auto-merge.
