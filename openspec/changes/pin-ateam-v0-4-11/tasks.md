## Approval

- [ ] 1. Approve the proposal and design (`proposal.md` + `design.md` digest from `task spec:queue`). Hold: OPEN-Q proposal awaits owner approval. Premise: `.agents/protocol.md:19`. Acceptance: `Approved-by:` carries the 12-hex digest, this hold is removed in the same commit, and `task spec:check` passes.

## Implementation and verification

- [x] 2. Bump `.agents/ateam.json:1` to `"v0.4.11"` and the version label in `.agents/protocol.md:3`. Premise: `.agents/ateam.json:1`, `.agents/protocol.md:3`. Acceptance: `jq -r .ateam_version .agents/ateam.json` prints `v0.4.11`.
- [x] 3. Copy `v0.4.11` `judge.md` and `review-pr/SKILL.md` verbatim. Premise: `.agents/contracts/judge.md:3`, `.agents/skills/review-pr/SKILL.md:35`. Acceptance: `cmp` against a fresh `ateam init` `v0.4.11` tree exits 0 for both.
- [x] 4. Merge `v0.4.11` Enjoy and T3 Code manifests with the effort floor and Gemini guard. Premise: `.agents/hosts/enjoy.toml`, `.agents/hosts/t3code.toml`. Acceptance: each `tool` line contains `{notify}` and the effort floor; T3's contains the Gemini guard.
- [ ] 4a. Rewrite `.agents/hosts/herdr.toml` for the herdr app (Decision 1, amended). Premise: `cmd/ateam/reviewlaunch.go:65,76,90` @ v0.4.11, `hc --skill`. Acceptance: `ATEAM_HOST=herdr ateam review request --dry-run --return-to $HC_TERMINAL_ID` prints `hc run --bg`, `-a never`, `--from review-pr-126` and the Gemini guard; one live launch reaches `first_message.sent: true` and its notify arrives in the requester terminal.
- [x] 5. Re-tier Gemini models (Decision 2). Premise: `.agents/review-policy.json:16-18`. Acceptance: `ateam doctor --check` prints no `model_tiers` warning.
- [ ] 6. Add the `review-workflow` requirement to `openspec/specs/review-workflow/spec.md`. Acceptance: `task spec:check` passes.
- [ ] 7. `task verify`, cross-provider `Verdict: APPROVE`, archive in one docs-only commit, owner head-bound gate approval. Premise: `Taskfile.yml`, `.agents/protocol.md:22-23`. Acceptance: `task verify` exits 0 with `doctor` `violations: null`; `task merge:check -- <pr>` passes.

Evidence (tasks 2–5, at the commit that checks them): `ateam doctor --check` (v0.4.11) `passed: true`, `violations: null`, no `model_tiers` warning. Fresh `ateam init` v0.4.11 tree `cmp` equal for `judge.md` and `review-pr/SKILL.md`. All three manifests parse as TOML. `ATEAM_HOST=herdr ateam review request --dry-run --return-to t2 --reviewer <r> 126`: `claude:opus` refused (cross_provider, same agent as implementer); `codex:gpt-6.2-astra` prints the launch with `-a never -s workspace-write`, effort floor `E`, and `ATEAM_HOST=herdr ateam review notify --record <record file> --from <new pane id> --return-to t2 126`, and warns that codex has not trusted this checkout's hooks; `gemini:gemini-4-carbon` hits the Gemini guard before any pane. Task 6's delta is applied to `openspec/specs/review-workflow/spec.md` when the change is archived.
