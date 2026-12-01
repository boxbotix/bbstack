# Design: Pin ateam v0.4.11 (herdr review launch fixes)

## Context

- `.agents/ateam.json:1` pins `"ateam_version": "v0.4.9"`; `.github/workflows/ci.yml:43` and `.github/workflows/merge-check.yml:49,87` `go install` ateam from that pin. The workstation binary is `v0.4.11`.
- `ateam doctor --check` (`v0.4.11`, on `60388bb`) reports violations only for the binary/hook pin, and warnings for `.agents/review-policy.json:16-18` (Gemini tiers) and a shared forge token.
- Generating pristine trees with `ateam init` at `v0.4.9` and `v0.4.11` and diffing them shows exactly two changed templates: `.agents/contracts/judge.md:3` (rerun compare when the quoted output names another policy) and `.agents/skills/review-pr/SKILL.md:35` (herdr's launch prompt names the reviewer pane as `--from`). Both files in this repository are byte-identical to the `v0.4.9` pristine copies.
- `ateam init` does not write `.agents/hosts/`. This repository's `.agents/hosts/{herdr,enjoy,t3code}.toml` were adapted from `v0.4.3` (`894ab3e`, #19) and add two bbstack rules to each launch `tool` line (`herdr.toml:12-18`): an effort floor (`high` whenever `{effort}` is none, minimal, low, medium or default) and a Gemini guard (stop before launch and send Gemini to a host that pins its effort). Upstream `v0.4.11` (`$GOMODCACHE/github.com/c360studio/ateam@v0.4.11/.agents/hosts/*.toml`) has neither, and adds: `{notify}` in place of `ateam review notify` (#516), `--from <new pane id>` on herdr notify, and unattended Codex flags on herdr (`-a never -s workspace-write`, network on, `--add-dir` for the git common dir, `.worktrees`, `.ateam`, and Go caches when `go` is on PATH) (#515).

- The herdr app on the workstation is herdr-core (`hc --version`: `hc 0.1.23`); `hc --skill` says it "is not `herdr`, the older terminal multiplexer". No `herdr` binary is installed; the session's environment has `HC_TERMINAL_ID=t2`, `HC_TERMINAL_SOCKET`, `HC_SCOPE` and no `HERDR_*`. ateam `v0.4.11` detects herdr only via `HERDR_ENV` (`cmd/ateam/reviewlaunch.go:65`) and reads return_to from `HERDR_PANE_ID` (`:76`); it loads `.agents/hosts/<ATEAM_HOST>.toml` for any host name (`:90`). Upstream issue: C360Studio/ateam#537.

## Goals / Non-Goals

- **Goals:** `ateam doctor --check` passes with `violations: null` on `v0.4.11`; reviews requested in the herdr app launch in a new `hc` terminal and notify the requester terminal; bbstack's effort floor and Gemini guard survive.
- **Non-Goals:** separating forge read/write tokens; changing `effort_bands`, `cross_provider`, `review_launch` or `hold_my_beer`; any Rust or firmware change.

## Decisions

### Decision 1: Retarget the herdr manifest at the herdr app; merge Enjoy and T3 Code

- **Option A (Recommended): `hc`-based `herdr.toml` plus three-way merge for Enjoy and T3 Code.** `herdr.toml` launches with one `hc run --bg --json --name review-pr-{pr} --cwd <toplevel> env ATEAM_ROLE=review <agent CLI> '<first task>'`, notifies with `hc send {return_to}`, keeps `v0.4.11`'s Codex flags, `{notify}` and `--from` (the terminal name, since a Codex shell may not inherit `HC_*`), the effort floor and the Gemini guard. Requests use `ATEAM_HOST=herdr ... --return-to $HC_TERMINAL_ID` until #537.
  - *Cost:* One rewritten manifest (marked `shortcut:`), two small merges.
  - *Blast radius:* Review launch instructions only. Old-`herdr` users of this repo lose support (owner ruling).
  - *Forecloses:* Byte identity with upstream until #537 lands.
- **Option B: Merge upstream's herdr 0.9.5 manifest (as first approved).**
  - *Cost:* Three-way merge.
  - *Blast radius:* None on this workstation, because the manifest cannot run: there is no `herdr` binary.
  - *Forecloses:* Agent-launched review from the herdr app.
- **Option C: No herdr manifest; launch reviewers by hand.**
  - *Cost:* None now; manual launches.
  - *Forecloses:* `review_launch: agent` inside the herdr app.
- **Adopter seam:** An agent in the herdr app must run `ATEAM_HOST=herdr ateam review request --return-to $HC_TERMINAL_ID <n>`; without those, ateam resolves host `cli` and prints the eligible runs without launch text. A Codex reviewer still needs `codex` opened once in the checkout to trust its hooks.

### Decision 2: Re-tier the three Gemini models to ateam's reference table

- **Option A (Recommended): Move `gemini-4-argon` and `gemini-4-neon` to `workhorse` and `gemini-4-hydrogen` to `light`.**
  - *Cost:* Three lines in `.agents/review-policy.json`.
  - *Blast radius:* `ateam review gate` and `review compare` rank those runs lower, so they no longer satisfy a not-weaker review of `frontier` work. `gemini-4-carbon` stays `frontier`.
  - *Forecloses:* Using those three models as frontier reviewers or judges.
- **Option B: Keep current tiers.**
  - *Cost:* None; `doctor` keeps warning (warnings do not fail `task verify`).
  - *Blast radius:* Reviews ranked above what the reference table supports.
  - *Forecloses:* A clean `doctor` report.
- **Adopter seam:** An agent choosing a Gemini reviewer for frontier work must use `gemini-4-carbon` or another provider; doing nothing means `task merge:check` rejects the weaker record.

## Risks / Trade-offs

- **Hand-written manifest strings:** no test executes them. Mitigation: `--dry-run` for Codex and Gemini reviewers, plus one live `hc` review launch on this PR, recorded in the PR.
- **`hc` notify from a Codex sandbox:** `hc send` reaches the core over `HC_TERMINAL_SOCKET`; whether `workspace-write` permits that socket is unverified until the live launch.
- **Untested hosts:** upstream notes no live T3 Code launch for `v0.4.11`; this change inherits that.

## Migration Plan

1. Owner fills `Approved-by:` with the `ateam state spec-queue` digest.
2. Apply the changes; `task verify` green; `--dry-run` launches recorded.
3. Cross-provider `Verdict: APPROVE`, archive in one docs-only commit, owner head-bound gate approval, squash-merge.
4. Rollback: revert the squash commit.

## Open Questions

- **Owner ruling required (gate files):** Approve Option A on both decisions? **Recommended answer:** Yes.
