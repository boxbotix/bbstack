# Proposal: Pin ateam v0.4.14 and adopt gate-integrity updates

Track: `design` (modifies gate files `.github/workflows/merge-check.yml` and `.agents/hosts/enjoy.toml`, and updates `review-workflow` spec)
Addresses: #133
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-12-04) sha256:1cca2fbaead3

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a pull request targets a side branch or modifies the repository verification task list:** the merge-check workflow runs only on pull requests targeting the default branch, and any change to the verification task list is treated as a protected gate change whose proposal and final merge both wait for your direct approval.
- **When an automated code review is started from the Enjoy desktop host:** the reviewer reads the review instructions from the default branch if the local folder branch lacks or edits them, while keeping this repository's high reasoning-effort floor and unattended reviewer safety rules intact.

## Why

The workstation binary (`/Users/coby/go/bin/ateam`) is now `v0.4.14` (`4816b3a`), while `.agents/ateam.json:1` pins `v0.4.13`. On `main` (`e454d10`), `ateam doctor --check` fails on drifted review/ready instructions in `.agents/contracts/developer.md` and the `v0.4.13` pin mismatch, and warns that `.agents/hosts/enjoy.toml` lacks the `origin/HEAD` fallback (#600). `v0.4.14` also closes gate-integrity gaps that apply directly to `bbstack`: scoping `Merge check` to default-branch PRs (#604), treating `Taskfile.yml` as a gate file (#607) whose proposal stays owner-approved under `hold_my_beer` (#608), confirming pushed PR heads before `gh pr ready` (#599), and counting agent instruction files as code for review (#606).

## What Changes

- Bump `ateam_version` in `.agents/ateam.json` and the adaptation header in `.agents/protocol.md:3` to `v0.4.14`.
- Scope `.github/workflows/merge-check.yml` `pull_request` trigger to `branches: [main]` (#604).
- Add `':(top,literal)Taskfile.yml'` to `.agents/protocol.md` § 4 *Gate files* (#607) and require proposal handoffs to declare planned gate-file edits so gate-file proposals remain owner-only under `"hold_my_beer": true` (#608).
- Refresh `.agents/contracts/{coordinator,judge}.md` verbatim from `v0.4.14`, and merge `#599`, `#606`, `#607`, and `#608` into `.agents/contracts/developer.md` and `.agents/protocol.md`.
- Update `.agents/hosts/enjoy.toml` with the `origin/HEAD` review-skill fallback (#600) while preserving `bbstack`'s `high` effort floor and permission ceiling.
- Update `openspec/specs/review-workflow/spec.md` for default-branch `Merge check` scoping, `Taskfile.yml` + proposal gate protection, and Enjoy `origin/HEAD` review launch.

Out of scope: installing `.github/workflows/gate-files.yml`, forge read/write token separation, `.agents/review-policy.json`, Rust/firmware crates.

## Capabilities

### Modified Capabilities
- `review-workflow`: scopes `Merge check` to `main`, adds `Taskfile.yml` and gate-file proposals to owner-only gate protection under `hold_my_beer`, and records Enjoy's `origin/HEAD` review-skill fallback.

## Impact

- `.agents/ateam.json`, `.github/workflows/merge-check.yml`, `.agents/hosts/enjoy.toml`, `.agents/contracts/{coordinator,developer,judge}.md`, `.agents/protocol.md`, `openspec/specs/review-workflow/spec.md`.
