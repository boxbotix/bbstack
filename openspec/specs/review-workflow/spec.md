# review-workflow Specification

## Purpose
Define when GitHub evaluates the required merge check as a pull request moves through review, which branch-protection checks the merge gate verifies on `main`, and how judge delegation preserves owner-only gate approvals.

## Requirements

### Requirement: Awaiting a review keeps the required merge check pending
The GitHub workflow SHALL reserve the exact required check name for a full review-gate evaluation. On a non-draft PR it SHALL use the base-pinned ateam awaiting probe and run the full gate unless the probe explicitly reports that review is pending.

#### Scenario: Ready code PR awaits its first review
- **WHEN** a ready code PR lacks the reviewer line and has no successful merge check at its current head
- **THEN** the full job is skipped under a different name and the required check remains outstanding

#### Scenario: PR state needs a decision
- **WHEN** the reviewer adds the description line, removes it after a pass at the same head, or the probe cannot determine the state of a ready PR
- **THEN** the workflow runs the full merge check with its required name and reports its actual result

### Requirement: Hold-my-beer judge delegation preserves owner-only gate approvals
When `.agents/review-policy.json` sets `"hold_my_beer": true`, `ateam state spec-check` SHALL accept an OpenSpec proposal whose `Judged-by:` line carries the current `proposal.md` and `design.md` digest while `Approved-by:` is empty, and coordinated runs MAY route eligible non-gate rulings to an independent cross-provider judge. Pull requests modifying gate files and releases SHALL continue to require the owner's direct approval.

#### Scenario: Proposal judged under hold-my-beer mode
- **WHEN** `.agents/review-policy.json` sets `"hold_my_beer": true` and a proposal carries `Judged-by:` with the current `ateam state spec-queue` digest and no open approval task block
- **THEN** `ateam state spec-check` accepts the change without requiring `Approved-by:` to be filled

#### Scenario: Gate-file edit still stops for the owner
- **WHEN** a pull request modifies `.agents/review-policy.json`, `.github/workflows/`, or `.agents/hosts/` while `"hold_my_beer": true` is active
- **THEN** neither a coordinator nor a judge approves the gate-file change and merge waits for cross-provider review plus the owner's head-bound approval

### Requirement: Merge gate verifies both required branch-protection checks
When the full merge gate evaluates a pull request in GitHub Actions or through the default local `task merge:check` entrypoint, it SHALL verify that active strict branch-protection rules on `main` require both `Required` and `Merge check`, and SHALL fail if either required status check context is absent or non-strict.

#### Scenario: Both required contexts are active on main
- **WHEN** the full merge gate runs with `Required,Merge check` configured and active strict branch rules on `main` require both `Required` and `Merge check`
- **THEN** the ruleset check logs both contexts and passes

#### Scenario: A required context is missing from main rules
- **WHEN** the full merge gate runs and active strict branch rules on `main` omit either `Required` or `Merge check`
- **THEN** the merge gate fails naming the missing required context

### Requirement: Host review-launch manifests keep the bbstack effort floor and Gemini guard
Each `.agents/hosts/*.toml` launch instruction SHALL resolve a reviewer's effort to `high` whenever the requested effort is none, minimal, low, medium or default, SHALL stop before launching a Gemini reviewer on a host that cannot pin Gemini's reasoning effort unattended, and SHALL instruct launched reviewers to apply `AGENTS.md`'s Ponytail proportionality rules to findings. Upgrading ateam SHALL NOT remove these rules until upstream supersedes them.

#### Scenario: Low-effort reviewer requested
- **WHEN** `ateam review request` resolves a reviewer with effort `medium` on herdr, Enjoy or T3 Code
- **THEN** the launch instruction starts the reviewer at effort `high`, reports `high` as the launch setting, and includes the Ponytail proportionality guidance

#### Scenario: Gemini reviewer requested on herdr
- **WHEN** `ateam review request` resolves a `gemini` reviewer under herdr (including `--dry-run`) or T3 Code
- **THEN** `ateam review request` refuses the launch under herdr (or on `--dry-run` and T3 Code, the launch instruction stops before opening a terminal or worktree) and directs the review to an eligible cross-provider reviewer or a host that pins Gemini effort

#### Scenario: Reviewer launch includes Ponytail proportionality guidance
- **WHEN** `ateam review request --dry-run` renders a launch instruction on herdr, Enjoy or T3 Code
- **THEN** the rendered prompt instructs the reviewer to apply `AGENTS.md`'s Ponytail ladder, name a finding's whole family in round one, keep security/safety/trust-boundary/data-loss/test rules blocking, and treat non-hazardous asks on `shortcut:`-marked, issue-linked interims as non-blocking
