## Approval

- [x] 1. Approve the proposal and design (`proposal.md` + `design.md` digest from `task spec:queue`). Premise: `.agents/protocol.md:19`. Acceptance: `Approved-by:` carries the 12-hex digest, this hold is removed in the same commit, and `task spec:check` passes.

## Implementation and verification

- [x] 2. Bump `.agents/ateam.json:1` to `"v0.4.11"` and the version label in `.agents/protocol.md:3`. Premise: `.agents/ateam.json:1`, `.agents/protocol.md:3`. Acceptance: `jq -r .ateam_version .agents/ateam.json` prints `v0.4.11`.
- [x] 3. Copy `v0.4.11` `judge.md` and `review-pr/SKILL.md` verbatim. Premise: `.agents/contracts/judge.md:3`, `.agents/skills/review-pr/SKILL.md:35`. Acceptance: `cmp` against a fresh `ateam init` `v0.4.11` tree exits 0 for both.
- [x] 4. Merge `v0.4.11` Enjoy and T3 Code manifests with the effort floor and Gemini guard. Premise: `.agents/hosts/enjoy.toml`, `.agents/hosts/t3code.toml`. Acceptance: each `tool` line contains `{notify}` and the effort floor; T3's contains the Gemini guard.
- [x] 4a. Rewrite `.agents/hosts/herdr.toml` for the herdr app (Decision 1, amended). Premise: `cmd/ateam/reviewlaunch.go:65,76,90` @ v0.4.11, `hc --skill`. Acceptance: `ATEAM_HOST=herdr ateam review request --dry-run --return-to $HC_TERMINAL_ID` prints `hc run --bg`, `-a never`, one resolved name `N` for both `--name` and `--from`, and the Gemini guard; one live launch posts a review record at the requested SHA and its notify arrives in the requester terminal (hc 0.1.23 gives argv tasks no `first_message` receipt).
- [x] 4b. Point `.agents/skills/coordinate/SKILL.md:18`'s herdr launch at `hc run --bg` so coordinator-launched developer runs and judges work in the herdr app with hold-my-beer on or off (owner condition, 2026-12-01). Acceptance: `ateam doctor --check` `passed: true`, `violations: null`; review launch via `.agents/hosts/herdr.toml` reads nothing from `hold_my_beer`.
- [x] 5. Re-tier Gemini models (Decision 2). Premise: `.agents/review-policy.json:16-18`. Acceptance: `ateam doctor --check` prints no `model_tiers` warning.
- [x] 6. Add the `review-workflow` requirement to `openspec/specs/review-workflow/spec.md`. Acceptance: `task spec:check` passes.
- [x] 7. `task verify`, cross-provider `Verdict: APPROVE`, archive in one docs-only commit, owner head-bound gate approval. Premise: `Taskfile.yml`, `.agents/protocol.md:22-23`. Acceptance: `task verify` exits 0 with `doctor` `violations: null`; `task merge:check -- <pr>` passes.

Evidence (tasks 2–5, at the commit that checks them): `ateam doctor --check` (v0.4.11) `passed: true`, `violations: null`, no `model_tiers` warning. Fresh `ateam init` v0.4.11 tree `cmp` equal for `judge.md` and `review-pr/SKILL.md`. All three manifests parse as TOML. `ATEAM_HOST=herdr ateam review request --dry-run --return-to t2 --reviewer <r> 126`: `claude:opus` refused (cross_provider, same agent as implementer); `codex:gpt-6.2-astra` prints the launch with `-a never -s workspace-write`, effort floor `E`, and `ATEAM_HOST=herdr ateam review notify --record <record file> --from <new pane id> --return-to t2 126`, and warns that codex has not trusted this checkout's hooks; `gemini:gemini-4-carbon` hits the Gemini guard before any pane. Task 6's delta is applied to `openspec/specs/review-workflow/spec.md` when the change is archived.

Evidence (verify, 2026-12-01, Mac mini, rust 1.100.0): `task verify` exit 0 at the parent of the commit that adds this line (fmt, clippy, test, no_std, firmware ark-h7 and lucid-h7, boundary, spec:check, test:spec, doctor `passed: true`, `violations: null`). Remaining doctor warnings: shared forge token (workstation setup) and the codex worktree hook-trust false negative (C360Studio/ateam#529).

## Round 1 (codex gpt-6.2-astra high, REQUEST CHANGES at 9337e59)

- [x] 8. Document the v0.4.11 linked-worktree invocation (`--dry-run`, then follow the launch) in `.agents/hosts/herdr.toml`, since the non-dry request exits 2 on ateam#529's false negative. Round 2: proceed only when the checkout is a linked worktree, `ateam doctor --check` in the main checkout prints `"codex_hook_trust": "trusted"`, and `.codex/hooks.json` is byte-identical to main's; otherwise stop before `hc run` and use the interactive trust flow. Premise: `cmd/ateam/reviewlaunch.go:287` @ v0.4.11, `internal/bootstrap/codextrust.go:13-16`. Acceptance: the shortcut comment names the dry-run path and forbids hand-added trust keys; a non-dry exit 0 from a worktree waits on C360Studio/ateam#529.
- [x] 9. Unique terminal name per launch, used for `--name` and `--from`. Premise: `.agents/hosts/herdr.toml:33`. Acceptance: with a live `review-pr-126`, `hc run --name review-pr-126` fails `name_taken` and `hc run --name review-pr-126-<epoch>` starts.
- [x] 10. Replace the `first_message.sent` recovery with a screen check, and add `codex --no-daemon`. Premise: `hc --skill` (`Codex must run with --no-daemon`), hc 0.1.23 argv launch output. Acceptance: dry run shows `--no-daemon`, `--name N`, `--from N` and the `hc read` delivery check.

Evidence (task 4a, live): `t4` (`review-pr-126`) started codex gpt-6.2-astra high with no trust dialog, posted its record at `9337e598005f`, and its `ATEAM_HOST=herdr ateam review notify` reached `t2` through `hc send` from the workspace-write sandbox.

## Round 2 (codex gpt-6.2-astra high, REQUEST CHANGES at c1b925c)

- [x] 11. Gate the #529 workaround on recorded trust (task 8, round 2) inside the launch text. Premise: `.agents/hosts/herdr.toml:10-20,41`, `internal/bootstrap/codextrust.go:17-66` @ v0.4.11. Acceptance: main checkout doctor `codex_hook_trust` = `trusted` and hooks.json identical → proceeds (t4 reached review and notify); same doctor with an empty `CODEX_HOME` prints `not checked: …` → stops; a differing hooks.json → stops.
- [x] 12. Retry on `name_taken` with a suffixed name used in both places; fix task 4a's literal. Acceptance: launch text names the retry; task 4a describes `N`.

## Round 3 (codex gpt-6.2-astra high, REQUEST CHANGES at 139e4c0; owner ruling 2026-12-01: Codex hooks/list gate, `review-rounds-continue: 3`)

- [x] 13. Replace the round-2 doctor/cmp checks with a Codex `app-server` `hooks/list` gate before every unattended codex launch: proceed only when every project hook for the checkout is `enabled` with `trustStatus` `trusted`. Premise: `.agents/hosts/herdr.toml:10-22,48`; codex-cli 0.172.0 app-server `hooks/list` (`cwds` → per-hook `enabled`, `currentHash`, `trustStatus`). Acceptance: the exact gate string parsed from the manifest prints `true`/exit 0 with current approvals, `false`/exit 1 with an empty `CODEX_HOME`, and `false`/exit 1 with a `config.toml` copy whose `trusted_hash` values no longer match (hooks report `modified`); the dry run carries the gate verbatim and no round-2 doctor check.

## Round 4 (fresh codex gpt-6.2-astra high, REQUEST CHANGES at 8a905c5)

- [x] 14. Build the gate's `hooks/list` request with `jq -nc --arg cwd "$(git rev-parse --show-toplevel)"` instead of splicing the path into JSON. Premise: `.agents/hosts/herdr.toml:50`. Acceptance: the emitted `params.cwds[0]` equals `git rev-parse --show-toplevel` for checkouts named `with space`, `Flight "A"` and a literal backslash-t; the gate string parsed from the manifest still prints `true`/0 (current approvals), `false`/1 (empty `CODEX_HOME`), `false`/1 (stale `trusted_hash`).

Evidence (close): fresh reviewer `codex (gpt-6.2-astra, high)` recorded `Verdict: APPROVE` at `accf5f24dd91` on PR #126 after rounds 1–4 (`review-rounds-continue: 3` and `4` posted on the owner's instruction). Archived with `openspec archive`, which applies the `review-workflow` delta (task 6).
