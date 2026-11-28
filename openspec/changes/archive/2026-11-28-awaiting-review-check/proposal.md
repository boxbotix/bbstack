# Wait for review before running the merge check

Track: design (merge-gate workflow)
Approved-by: coby (2026-11-28) sha256:97a91c37ac37

## Decisions you are making by approving

- While a code pull request waits for its first review, keep the merge blocked quietly. Run the full check when the reviewer updates the description, when a previous pass needs rechecking, or when the review state cannot be read.

## Why

The merge check ran twice on the final commit of PR #103 before its review information was complete. Both runs failed and a subsequent edit passed on the same commit. [Failed check](https://github.com/boxbotix/bbstack/actions/runs/46136944411)

## What changes

Adopt the awaiting-review probe from the pinned ateam release in the existing GitHub Actions merge workflow. Use the repository's base-commit checkout and installation procedure for both jobs. The implementation only changes review-check scheduling and skipped-job naming.
