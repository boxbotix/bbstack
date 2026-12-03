## MODIFIED Requirements

### Requirement: Host review-launch manifests keep the bbstack effort floor and Gemini guard
Each `.agents/hosts/*.toml` launch instruction SHALL resolve a reviewer's effort to `high` whenever the requested effort is none, minimal, low, medium or default, and SHALL stop before launching a Gemini reviewer on a host that cannot pin Gemini's reasoning effort unattended. Upgrading ateam SHALL NOT remove either rule.

#### Scenario: Low-effort reviewer requested
- **WHEN** `ateam review request` resolves a reviewer with effort `medium` on herdr, Enjoy or T3 Code
- **THEN** the launch instruction starts the reviewer at effort `high` and reports `high` as the launch setting

#### Scenario: Gemini reviewer requested on herdr
- **WHEN** `ateam review request` resolves a `gemini` reviewer under herdr (including `--dry-run`) or T3 Code
- **THEN** `ateam review request` refuses the launch under herdr (or on `--dry-run` and T3 Code, the launch instruction stops before opening a terminal or worktree) and directs the review to an eligible cross-provider reviewer or a host that pins Gemini effort

#### Scenario: Reviewer launch includes Ponytail proportionality guidance
- **WHEN** `$review-pr` runs for a pull request in this repository
- **THEN** `.agents/contracts/reviewer.md` instructs the reviewer to apply `AGENTS.md`'s Ponytail ladder to findings without duplicating that guidance in `.agents/hosts/*.toml`
