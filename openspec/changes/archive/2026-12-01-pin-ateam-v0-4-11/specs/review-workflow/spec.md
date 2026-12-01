## ADDED Requirements

### Requirement: Host review-launch manifests keep the bbstack effort floor and Gemini guard
Each `.agents/hosts/*.toml` launch instruction SHALL resolve a reviewer's effort to `high` whenever the requested effort is none, minimal, low, medium or default, and SHALL stop before launching a Gemini reviewer on a host that cannot pin Gemini's reasoning effort. Upgrading ateam SHALL NOT remove either rule.

#### Scenario: Low-effort reviewer requested
- **WHEN** `ateam review request` resolves a reviewer with effort `medium` on herdr, Enjoy or T3 Code
- **THEN** the launch instruction starts the reviewer at effort `high` and reports `high` as the launch setting

#### Scenario: Gemini reviewer requested on herdr
- **WHEN** `ateam review request` resolves a `gemini` reviewer under herdr or T3 Code
- **THEN** the launch instruction stops before opening a pane or worktree and directs the review to a host that pins Gemini effort
