## Approval

- [x] 1. Approve the proposal and design (`proposal.md` + `design.md` digest from `task spec:queue`). Premise: `.agents/protocol.md:19`, `.agents/review-policy.json:62`. Acceptance: `Approved-by:` carries the 12-hex digest, this block is cleared in the same commit, and `task spec:check` passes.

## Implementation and verification

- [x] 2. Bump `.agents/ateam.json:1` to `"v0.4.9"` and set `"hold_my_beer": true` in `.agents/review-policy.json:62`. Premise: `.agents/ateam.json:1`, `.agents/review-policy.json:61-63`. Acceptance: `jq -r '.ateam_version' .agents/ateam.json` prints `v0.4.9` and `jq -e '.hold_my_beer == true' .agents/review-policy.json` exits 0.
- [x] 3. Reconcile `v0.4.7`–`v0.4.9` role contracts, canonical skills, `openspec/config.yaml`, `.agents/protocol.md`, and `openspec/specs/review-workflow/spec.md` while keeping `AGENTS.md` and `.agents/rules-index.md` clean-room, safety-path, and Rust gates intact. Premise: `.agents/contracts/developer.md:1-8`, `.agents/contracts/reviewer.md:19`, `.agents/contracts/coordinator.md:5-9`, `.agents/contracts/judge.md:5-11`, `.agents/skills/coordinate/SKILL.md:18-34`, `.agents/skills/design/SKILL.md:21-24`, `openspec/config.yaml:5-11`, `.agents/protocol.md:3,19,23`. Acceptance: `ateam doctor --check` reports `passed: true` and `violations: null`.
- [ ] 4. Run full `task verify`, mark the PR ready for cross-provider review, archive the change in one docs-only commit after `Verdict: APPROVE`, and record the owner's head-bound gate approval on the final head SHA before arming squash auto-merge. Premise: `Taskfile.yml:81-93`, `.agents/protocol.md:22-23`. Acceptance: `task verify` exits 0, `task merge:check -- <pr>` passes after review, and `gate-change-approved: <head-sha>` is recorded on the owner's yes.
