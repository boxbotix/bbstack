# Awaiting review in the GitHub merge workflow

## Context

- `.github/workflows/merge-check.yml:14` subscribes to readiness, description edits and new commits. At line 26 every non-draft runs the full gate.
- `.github/workflows/merge-check.yml:36` checks out the PR base. Line 47 installs the version from `.agents/ateam.json:1`, currently v0.4.6.
- `.agents/skills/review-pr/SKILL.md:39` describes the awaiting probe and the reviewer's description edit. GitHub's active main rules require both `Required` and `Merge check` from GitHub Actions.
- Upstream v0.4.6 defines the probe, job dependency and dynamic check name. [Pinned workflow](https://github.com/C360Studio/ateam/blob/v0.4.6/.github/workflows/merge-check.yml#L24-L76)

## Goals / Non-Goals

Reduce false failure notifications while retaining a required review decision for the current head. Scope is the merge workflow. Build CI, branch rules, the tool pin and vehicle code are outside the change.

## Decisions

Use upstream's two jobs. The first uses read-only PR, issue, content and check access to run the base-pinned tool's `review gate --awaiting`. Validate its output. An explicit true skips the full job under a distinct name. Drafts also skip under a distinct name. For a ready PR, false or a failed probe runs the existing full gate. A previous pass followed by removal of the review line triggers full evaluation. Documentation-only PRs go through the tool's existing classification.

The alternative is to defer marking PRs ready until the description carries the reviewer line. That saves one small job per ready event but requires changing every developer/reviewer handoff and leaves reopened or edited PRs with the same notification race. The probe adds one runner startup and makes the decision from current forge state on each event.

Developers keep opening drafts and reviewers keep updating the PR description. Without that edit a code PR awaiting its first review stays blocked by the missing required context. A skipped job must never publish a passing context named exactly `Merge check`.

## Risks / Trade-offs

A token without check-read permission cannot determine whether the current head already passed. In that case run the full gate. Preserve the current base checkout, read-only credentials, event types and serialization so the probe uses the same policy and repository as the gate.

## Migration Plan

Add the probe alongside the existing gate and adapt its installation to bbstack. Validate the workflow syntax and exercise draft, awaiting, docs-only, review-ready, removed-review and failed-probe outcomes. Verify the actual GitHub check names on the PR. Reverting the workflow commit restores immediate evaluation.

## Open Questions

Owner approval of this design is required for the gate file under the repository's Clarify rule.
