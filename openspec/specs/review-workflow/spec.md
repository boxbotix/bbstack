# review-workflow Specification

## Purpose
Define when GitHub evaluates the required merge check as a pull request moves through review.

## Requirements
### Requirement: Awaiting a review keeps the required merge check pending
The GitHub workflow SHALL reserve the exact required check name for a full review-gate evaluation. On a non-draft PR it SHALL use the base-pinned ateam awaiting probe and run the full gate unless the probe explicitly reports that review is pending.

#### Scenario: Ready code PR awaits its first review
- **WHEN** a ready code PR lacks the reviewer line and has no successful merge check at its current head
- **THEN** the full job is skipped under a different name and the required check remains outstanding

#### Scenario: PR state needs a decision
- **WHEN** the reviewer adds the description line, removes it after a pass at the same head, or the probe cannot determine the state of a ready PR
- **THEN** the workflow runs the full merge check with its required name and reports its actual result
