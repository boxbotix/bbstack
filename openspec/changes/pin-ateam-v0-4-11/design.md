# Design: Pin ateam v0.4.11 (herdr review launch fixes)

## Context

- `.agents/ateam.json:1` pins `"ateam_version": "v0.4.9"`; `.github/workflows/ci.yml:43` and `.github/workflows/merge-check.yml:49,87` `go install` ateam from that pin. The workstation binary is `v0.4.11`.
- `ateam doctor --check` (`v0.4.11`, on `60388bb`) reports violations only for the binary/hook pin, and warnings for `.agents/review-policy.json:16-18` (Gemini tiers) and a shared forge token.
- Generating pristine trees with `ateam init` at `v0.4.9` and `v0.4.11` and diffing them shows exactly two changed templates: `.agents/contracts/judge.md:3` (rerun compare when the quoted output names another policy) and `.agents/skills/review-pr/SKILL.md:35` (herdr's launch prompt names the reviewer pane as `--from`). Both files in this repository are byte-identical to the `v0.4.9` pristine copies.
- `ateam init` does not write `.agents/hosts/`. This repository's `.agents/hosts/{herdr,enjoy,t3code}.toml` were adapted from `v0.4.3` (`894ab3e`, #19) and add two bbstack rules to each launch `tool` line (`herdr.toml:12-18`): an effort floor (`high` whenever `{effort}` is none, minimal, low, medium or default) and a Gemini guard (stop before launch and send Gemini to a host that pins its effort). Upstream `v0.4.11` (`$GOMODCACHE/github.com/c360studio/ateam@v0.4.11/.agents/hosts/*.toml`) has neither, and adds: `{notify}` in place of `ateam review notify` (#516), `--from <new pane id>` on herdr notify, and unattended Codex flags on herdr (`-a never -s workspace-write`, network on, `--add-dir` for the git common dir, `.worktrees`, `.ateam`, and Go caches when `go` is on PATH) (#515).

## Goals / Non-Goals

- **Goals:** `ateam doctor --check` passes with `violations: null` on `v0.4.11`; herdr Codex reviews launch unattended and notify the requester pane; bbstack's effort floor and Gemini guard survive.
- **Non-Goals:** separating forge read/write tokens; changing `effort_bands`, `cross_provider`, `review_launch` or `hold_my_beer`; any Rust or firmware change.

## Decisions

### Decision 1: Merge upstream host-manifest changes into bbstack's adapted manifests

- **Option A (Recommended): Three-way merge.** Start from each upstream `v0.4.11` manifest, then re-apply the effort floor and Gemini guard text from the current bbstack manifest.
  - *Cost:* Three TOML files, one long `tool` string each; hand-merged, reviewed line by line.
  - *Blast radius:* How `ateam review request` instructs the requesting agent to launch a reviewer on each host. No code path.
  - *Forecloses:* Byte identity with upstream manifests; the next upgrade repeats this merge.
- **Option B: Take upstream verbatim.**
  - *Cost:* Copy three files.
  - *Blast radius:* Drops the effort floor (a reviewer could launch at the policy's lower effort) and the Gemini guard (a Gemini review under herdr runs at the CLI default effort, which the record may misreport as `{effort}`).
  - *Forecloses:* bbstack's high-effort review guarantee.
- **Option C: Leave manifests at `v0.4.3`.**
  - *Cost:* None now.
  - *Blast radius:* A Codex reviewer under herdr keeps stopping at approval prompts, and herdr notify lacks `--from`, so the record may not reach the requester pane.
  - *Forecloses:* The reason for this upgrade.
- **Adopter seam:** A developer requesting review sees a different launch line from `ateam review request`; nothing to do unless they pick a Codex reviewer under herdr, which now needs `codex` opened once in the checkout to trust its project hooks (otherwise `review request` exits 2 before opening a pane).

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

- **Hand-merged manifest strings:** no test executes them. Mitigation: `ateam review request --dry-run` on this PR's head for a Claude, a Codex and a Gemini reviewer under herdr, recorded in the PR.
- **Untested hosts:** upstream notes no live T3 Code launch for `v0.4.11`; this change inherits that.

## Migration Plan

1. Owner fills `Approved-by:` with the `ateam state spec-queue` digest.
2. Apply the changes; `task verify` green; `--dry-run` launches recorded.
3. Cross-provider `Verdict: APPROVE`, archive in one docs-only commit, owner head-bound gate approval, squash-merge.
4. Rollback: revert the squash commit.

## Open Questions

- **Owner ruling required (gate files):** Approve Option A on both decisions? **Recommended answer:** Yes.
