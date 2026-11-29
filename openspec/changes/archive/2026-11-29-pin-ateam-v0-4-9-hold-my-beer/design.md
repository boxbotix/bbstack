# Design: Pin ateam v0.4.9 and enable hold-my-beer mode

## Context

- `.agents/ateam.json:1` pins `"ateam_version": "v0.4.6"`. `.github/workflows/ci.yml:43` and `.github/workflows/merge-check.yml:48,86` install `ateam` from that pin, while `/Users/coby/.local/bin/ateam` runs `v0.4.9` (`39a5302`).
- `.agents/review-policy.json:1-63` configures `model_tiers`, `effort_bands`, `"cross_provider": true` (`line 61`), and `"review_launch": "agent"` (`line 62`), with `"hold_my_beer"` unset (`git log -S 'hold_my_beer'` matches only `0a3f73a` `#83`, which added inert judge contract files).
- Against `main` (`e485d44`), `ateam doctor --check` (`v0.4.9`) reports four violations: `.agents/contracts/developer.md:1-8` and `.agents/contracts/reviewer.md:19` drift, plus running/hook `v0.4.9` vs. pin `v0.4.6`.
- Upstream `v0.4.6..v0.4.9` also updated `.agents/contracts/coordinator.md:5-9`, `.agents/contracts/judge.md:5-11`, `.agents/skills/coordinate/SKILL.md:18-34`, `.agents/skills/design/SKILL.md:21-24`, `openspec/config.yaml:5-11`, and `.agents/protocol.md:3,19,23,52-58`.
- `AGENTS.md:29,35`, `.agents/rules-index.md:9,15`, and `.agents/protocol.md:3` preserve `PROVENANCE.md`, `.agents/rules/ip-cleanroom.md`, and `.agents/rules/safety-path.md` as authoritative over harness defaults. `Taskfile.yml:81-93` defines a concrete `verify` target, satisfying `v0.4.7`'s `CheckVerifyTarget` doctor gate.

## Goals / Non-Goals

- **Goals:** Pin `ateam v0.4.9` in `.agents/ateam.json`; bring `bbstack`'s contracts, skills, `openspec/config.yaml`, and protocol into `v0.4.9` parity without dropping clean-room, safety-path, or Rust gates; enable `"hold_my_beer": true` in `.agents/review-policy.json`.
- **Non-Goals:** Adopting `.github/workflows/gate-files.yml` or `scripts/gate-files.sh`; modifying `ATEAM_REQUIRED_CHECKS` in `.github/workflows/merge-check.yml` (`#120`); altering `model_tiers`, `effort_bands`, or milestone `Order:` lines.

## Decisions

### Decision 1: Enable `"hold_my_beer": true` without adding `gate-files.yml`

- **Option A (Recommended): Set `"hold_my_beer": true` in `.agents/review-policy.json` and leave CI workflows unchanged.**
  - *Cost:* One policy line plus one `review-workflow` spec requirement.
  - *Blast radius:* Changes only `/coordinate` judge routing (`coordinator.md:9`) and allows `Judged-by:` digests in `ateam state spec-check`; standalone developer and reviewer runs behave identically.
  - *Forecloses:* Automated GitHub Actions `Gate files` status blocking on unlabelled gate-file PRs until adopted separately.
- **Option B: Adopt `.github/workflows/gate-files.yml`, `scripts/gate-files.sh`, and add `Gate files` to the `main` ruleset (`27981071`).**
  - *Cost:* New workflow, shell script, and repository ruleset mutation.
  - *Blast radius:* Adds a required CI job on every PR and overlaps `#120`'s ruleset-check work.
  - *Forecloses:* Landing the `v0.4.9` upgrade without mutating GitHub branch rulesets.
- **Adopter seam:** Contributors and `/coordinate` sessions must know that `"hold_my_beer": true` lets a cross-provider `frontier`/`high` judge sign `Judged-by:` on proposals and rule on `status:needs-decision`, resolved `status:blocked`, 3rd-rejection (`review-rounds-continue: <n>`), developer/design questions, and milestone order, while gate-file changes (`.agents/review-policy.json`, `.github/workflows/`, `.agents/hosts/`) and releases still stop for the owner. If a standalone developer does nothing different, `Approved-by:` and cross-provider review work unchanged.

### Decision 2: Reconcile `v0.4.7`–`v0.4.9` templates surgically rather than `ateam init --force`

- **Option A (Recommended): Refresh unadapted contracts/skills verbatim from `v0.4.9` and merge protocol/`openspec/config.yaml` updates while preserving `bbstack` adaptations.**
  - *Cost:* Targeted updates to `.agents/contracts/{coordinator,developer,judge,reviewer}.md`, `.agents/skills/{coordinate,design}/SKILL.md`, `openspec/config.yaml`, and `.agents/protocol.md` (`AGENTS.md` and `.agents/rules-index.md` remain in sync).
  - *Blast radius:* Markdown harness guidance and `ateam doctor --check` parity only; zero vehicle or host Rust code touched.
  - *Forecloses:* Byte-for-byte identity with upstream's Go-specific `AGENTS.md`, `ponytail`, and `preflight` templates.
- **Option B: Run `ateam init --force` and re-layer `bbstack` rules afterward.**
  - *Cost:* Overwrites `AGENTS.md`, `Taskfile.yml`, `.agents/protocol.md`, and adapted skills, requiring manual restoration of clean-room, safety-path, and `cargo mutants` rules.
  - *Blast radius:* High risk of silently regressing `PROVENANCE.md` or STM32 `no_std`/BSP verification gates.
  - *Forecloses:* Small, auditable diff.
- **Adopter seam:** Developers landing an OpenSpec change on GitHub now mark the PR ready **before** archiving `openspec/changes/<id>/`, then move it to `openspec/changes/archive/<date>-<id>/` in one docs-only commit after `Verdict: APPROVE` and before arming auto-merge (`.agents/protocol.md:23`). If a developer archives before marking ready out of habit, `Merge check` still passes; leaving a completed change unarchived at merge remains a Close-gate failure.

## Risks / Trade-offs

- **Safety-path proposals under judge delegation:** An `area:safety-path` proposal could be routed to a judge during `/coordinate`. `.agents/protocol.md:3` keeps `.agents/rules/safety-path.md` authoritative, and `.agents/contracts/judge.md:5` requires `"cannot decide"` (returning the gate to the owner) whenever evidence does not settle physical vehicle outcomes.
- **Absent `scripts/gate-files.sh`:** `developer.md` mentions quoting `scripts/gate-files.sh <pr>` when present; `.agents/protocol.md:3` documents that `bbstack` omits `gate-files.yml`/`scripts/gate-files.sh` and enforces gate-file approval through cross-provider review and the owner's head-bound yes.
- **Stricter `v0.4.9` merge check:** Once merged to `main`, `ateam review gate` checks every group on multi-agent `implemented-by:` lines, ignores `>`-quoted records, and requires the record's run to match the PR description's `reviewed-by:` run. Existing `bbstack` review templates already follow this format.

## Migration Plan

1. Obtain owner `Approved-by:` digest on `proposal.md` + `design.md`.
2. Update `.agents/ateam.json`, `.agents/review-policy.json`, role contracts, skills, `openspec/config.yaml`, `.agents/protocol.md`, and `openspec/specs/review-workflow/spec.md`; run `task verify`.
3. Obtain cross-provider `Verdict: APPROVE`, archive this OpenSpec change in one docs-only commit, record owner head-bound gate approval on the final head SHA, and squash-merge.
4. Rollback: revert the squash commit to restore `"ateam_version": "v0.4.6"` and unset `"hold_my_beer"`.

## Open Questions

- **Owner ruling required (gate file `.agents/review-policy.json`):** Approve Option A on Decision 1 (`"hold_my_beer": true` without `gate-files.yml`) and Option A on Decision 2 (surgical `v0.4.9` contract/skill/protocol reconciliation)? **Recommended answer:** Yes — approve both recommended options via `Approved-by:` on `proposal.md`, then confirm head-bound gate approval after cross-provider review.
