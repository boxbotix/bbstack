## Approval

- [ ] 1. Approve the proposal and design (`proposal.md` + `design.md` digest from `task spec:queue`). Hold: OPEN-Q proposal awaits owner approval. Premise: `.agents/protocol.md:19`. Acceptance: `Approved-by:` carries the 12-hex digest, this hold is removed in the same commit, and `task spec:check` passes.

## Implementation and verification

- [ ] 2. Bump `.agents/ateam.json:1` to `"v0.4.11"` and the version label in `.agents/protocol.md:3`. Premise: `.agents/ateam.json:1`, `.agents/protocol.md:3`. Acceptance: `jq -r .ateam_version .agents/ateam.json` prints `v0.4.11`.
- [ ] 3. Copy `v0.4.11` `judge.md` and `review-pr/SKILL.md` verbatim. Premise: `.agents/contracts/judge.md:3`, `.agents/skills/review-pr/SKILL.md:35`. Acceptance: `cmp` against a fresh `ateam init` `v0.4.11` tree exits 0 for both.
- [ ] 4. Merge `v0.4.11` host manifests with the effort floor and Gemini guard. Premise: `.agents/hosts/herdr.toml:12-18`, `.agents/hosts/enjoy.toml`, `.agents/hosts/t3code.toml`. Acceptance: each `tool` line contains `{notify}`, the effort floor and the Gemini guard; herdr's contains `-a never` and `--from <new pane id>`; `ateam review request --dry-run` output recorded for claude, codex and gemini reviewers.
- [ ] 5. Re-tier Gemini models (Decision 2). Premise: `.agents/review-policy.json:16-18`. Acceptance: `ateam doctor --check` prints no `model_tiers` warning.
- [ ] 6. Add the `review-workflow` requirement to `openspec/specs/review-workflow/spec.md`. Acceptance: `task spec:check` passes.
- [ ] 7. `task verify`, cross-provider `Verdict: APPROVE`, archive in one docs-only commit, owner head-bound gate approval. Premise: `Taskfile.yml`, `.agents/protocol.md:22-23`. Acceptance: `task verify` exits 0 with `doctor` `violations: null`; `task merge:check -- <pr>` passes.
