## MODIFIED Requirements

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
