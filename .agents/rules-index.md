# Rules Enforcement Index

Mirror of the rule table in `AGENTS.md`; `ateam doctor --check` fails when the two disagree.

## 1. Verification, workflow, and provenance

| Gate | Rule | Enforcement & Test |
| --- | --- | --- |
| `review` | `PROVENANCE.md` and `.agents/rules/ip-cleanroom.md` are authoritative; the agent harness adds nothing to them and overrides nothing in them | `PROVENANCE.md`; `.agents/rules/ip-cleanroom.md` |
| `verify` | `task verify` passes: `cargo fmt --all -- --check` (plus `firmware/bbpilot`), `cargo clippy --workspace -- -D warnings`, `cargo test --workspace`, the `no_std` check, the firmware check for both BSP features, the crate-boundary ratchet (`tools/check_boundary.sh`), `ateam state spec-check`, `ateam test-spec`, and `ateam doctor --check` | `Taskfile.yml` |
| `verify` | `AGENTS.md` stays under 24,000 bytes, `CLAUDE.md` only imports `@AGENTS.md`, and this table matches `.agents/rules-index.md` | `ateam doctor --check` |
| `review` | Work happens in a worktree at `.worktrees/<agent>-<topic>` on an agent-prefixed branch with a draft PR; non-trivial work carries an owner-approved OpenSpec change | `.agents/protocol.md` |
| `review` | Follow the 6-step Ponytail decision ladder (smallest complete change; no unrequested abstractions, bespoke harness wrappers, or dependencies); mark each intentional deferral `// shortcut: <the limit>, <when to upgrade>`; end task conclusions and handoffs with what was skipped and any residual risk | `.agents/skills/ponytail/SKILL.md` |
| `review` | Non-trivial logic ships with a test using an independent oracle, shown able to fail with `cargo mutants` or a `cp` + SHA-256 copy, never `git checkout`/`restore`/`stash`/`reset` | `.agents/protocol.md` § 3 |
| `review` | A change to the arming, authority, failsafe or actuator-output path takes the `design` track and states what the vehicle physically does in each new or changed case | `.agents/rules/safety-path.md` |
