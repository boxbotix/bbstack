# Proposal: Pin coordinated developer, judge/reviewer, and architect consult role routes

Track: `quick` (coordinator contract and skill role-routing instructions only; adds no spec requirement and touches no gate file, safety path, boot path, or durability behavior)
Addresses: #140
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-12-13) sha256:0a13b68cdf76

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a coordinator session routes milestone work in this repository:** the coordinator runs on the top Gemini model at medium reasoning effort, starts developer runs on the faster workhorse Gemini model at high reasoning effort, starts pull request reviews and automated approval rulings on the top OpenAI model, and starts outside design and round-limit consultations on the top Anthropic model at high reasoning effort so each role uses a dedicated model family without exhausting coordinator quota.

## Why

On `main`, `.agents/skills/coordinate/SKILL.md:38` instructs the coordinator to start developer runs on its own provider at the upstream `frontier` / `medium` default, which causes an Antigravity coordinator session on `gemini-4-carbon` (`medium`) to launch developer runs on `gemini-4-carbon` (`medium`) instead of `gemini-4-neon` (`high`), and leaves Hold-my-beer judge (`.agents/skills/coordinate/SKILL.md:72`) and round-limit architect consult (`.agents/skills/coordinate/SKILL.md:50`) model choices unpinned across providers.

## What Changes

- Append a `**bbstack adaptation.**` paragraph to `.agents/contracts/coordinator.md:11` recording `bbstack`'s coordinated role assignments: coordinator on `gemini` (`gemini-4-carbon`, `medium`), developer runs on `gemini` (`gemini-4-neon`, `high`, recording the ADR 0003 § 3 below-default note in the PR body), reviewer and Hold-my-beer judge runs on `codex` (`gpt-6.3-astra`, `high` for review and `medium` default for judge rulings, falling back to `gpt-6.2-astra` only if unavailable on the host), and architect / round-limit consult runs on `claude` (`fable`, `high`).
- Update `.agents/skills/coordinate/SKILL.md:38,46,50,72` to apply those four `bbstack` defaults when launching developer (`agy --dangerously-skip-permissions --model gemini-4-neon --effort high` under herdr), reviewer (`--reviewer codex:gpt-6.3-astra:high`), Hold-my-beer judge (`codex` `gpt-6.3-astra` at `medium` effort), and architect consult (`claude --model fable --effort high`) runs unless the owner explicitly names another route.

Out of scope: protected gate files (no gate files changed; `.agents/review-policy.json` already ranks all four models), `openspec/specs/*`, Rust and firmware crates.

## Impact

- `.agents/contracts/coordinator.md`, `.agents/skills/coordinate/SKILL.md`.
