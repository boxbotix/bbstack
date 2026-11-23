# Design: `ateam-v0-4-3`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

- `.agents/ateam.json:1` pins `"ateam_version": "v0.4.1"` (`git log -S 'ateam_version'` -> `82f821d`), while `/Users/coby/.local/bin/ateam` is `v0.4.3 (797759e)`, causing `ateam doctor --check` (`Taskfile.yml:56-60`) to fail on the version mismatch alone (`hook_latency_us: 1263`, rule parity passing).
- `.agents/protocol.md:3,32` and `Taskfile.yml:51-54` still document `v0.4.1` Rust gaps (`C360Studio/ateam#383`, `#384`, `#385`); `AGENTS.md:30` and `.agents/rules-index.md:10` list `task verify` sub-gates without `cargo fmt --all -- --check` or `ateam test-spec`, and `.agents/skills/ponytail/SKILL.md:24` still says `testing.F / PBT`.
- `.agents/hosts/enjoy.toml:1-23`, `.agents/hosts/herdr.toml:1-23`, and `.agents/hosts/t3code.toml:1-24` carry PR #11's `bbstack` customizations (`omit permissionMode` on Enjoy; `high` effort floor across low/mid bands; Gemini CLI/T3 guards) on top of `v0.4.1` templates, lacking `v0.4.2`/`v0.4.3`'s reviewer launch-settings prompt attestation (`#379`) and `ATEAM_HOST=enjoy` on `ateam review notify`.
- `.agents/review-policy.json:16-19` intentionally keeps both `gemini-4-argon` and `gemini-4-carbon` in `frontier` with `codex:gpt-6.2-astra` first (PR #11).
- `crates/bbcore/src/ekf/mod.rs:12-44` (`git log -S 'heading_innov_var_and_h_golden_vector'` -> `8b2b50f`) is the sole uncited `#[test]` out of 46 Rust tests across the repo; `crates/bbcore/src/ekf/generated/compute_heading_innov_var_and_h.rs:1-45` and `tools/ekf_codegen/generate_ekf_rust.py:37-52` define the 24-state SymForce heading innovation kernel (`PROVENANCE.md` Tier-1 BSD-3/Apache-2.0, `<= 1e-5` `f32` parity).
- `crates/bbnav/src/soak.rs:22` writes `/// // shortcut: ...` inside a `///` doc comment (skipped by `ateam v0.4.3`'s `^\s*(?://|#|--)\s*shortcut:` regex), and `crates/bbcrsf/src/ghst.rs:377` writes `(0x30..=0x3F, 0x800 stick center)` before its revisit clause (split early by `strings.SplitN(body, ",", 2)`), whereas `crates/bbwire/src/clock_sync.rs:36` and `firmware/bbpilot/src/bsp/lucid_h7.rs:20` parse cleanly.
- `.gitignore:1-11` does not yet ignore `mutants.out*/`, and `firmware/bbpilot/Cargo.toml:28` already carries the empty `[workspace]` table for nested `.worktrees/` builds.

## Goals / Non-Goals

**Goals:**
- Pin `.agents/ateam.json` to `v0.4.3` and bring `.agents/protocol.md`, `Taskfile.yml`, `AGENTS.md`, `.agents/rules-index.md`, `.agents/skills/ponytail/SKILL.md`, `.agents/hosts/*.toml`, and `.gitignore` into parity with `ateam v0.4.3` while preserving `bbstack`'s clean-room rules and PR #11 review policy.
- Achieve 100% repo-wide Rust `ateam test-spec` coverage (46/46 `#[test]` functions) and 4/4 structured `ateam state debt` items with zero runtime behavior changes.
- Exercise every `C360Studio/ateam#382` Rust adopter capability (`#380`, `#381`, `#383`, `#384`, `#385`, `#386`) on `bbstack` and post actionable closeout feedback on `C360Studio/ateam#382` for Milestone #19.

**Non-Goals:**
- Any byte change to `PROVENANCE.md`, `THIRD_PARTY_NOTICES`, or `.agents/rules/ip-cleanroom.md`.
- Any functional logic change in `crates/*`, `firmware/bbpilot`, or `tools/ekf_codegen`.
- GitHub Actions `merge-check.yml` or `main` branch ruleset enforcement (tracked separately).

## Decisions

### Decision 1: Clearing `ateam test-spec` on `crates/bbcore/src/ekf/mod.rs:12-13`
- **Option A (Recommended): Add `openspec/specs/ekf/spec.md` defining the 24-state SymForce heading innovation `<= 1e-5` golden-vector requirement and cite it on `crates/bbcore/src/ekf/mod.rs:12` via `<capability> / <exact title>` shorthand; keep `Taskfile.yml:54` running full repo-wide `ateam test-spec` (no `--base`).**
  - *Cost:* One 18-line delta spec (`specs/ekf/spec.md`) and one `// spec: ekf / ...` comment line in `crates/bbcore/src/ekf/mod.rs:12`.
  - *Blast radius:* Comment-only in `bbcore`; simultaneously dogfoods `v0.4.2`/`v0.4.3`'s `<capability> / <exact title>` shorthand (`#380`) + Rust `#[test]` lexer (`#384`) in production.
  - *Forecloses:* Leaving any uncited legacy Rust test in `bbstack` or hiding missing citations behind `--base`.
  - *Adopter seam:* Every Rust `#[test]` in `bbstack` (46/46) is uniformly gated by `task test:spec`; a developer who adds a new `#[test]` without `// spec:` gets an immediate deterministic failure from `task verify`.
- **Option B: Change `Taskfile.yml:54` to `ateam test-spec --base origin/main` and leave `crates/bbcore/src/ekf/mod.rs:12` uncited.**
  - *Cost:* 1-line edit in `Taskfile.yml`, zero spec files.
  - *Blast radius:* Requires `origin/main` ref availability in every checkout/shallow clone (exits `2` on shallow clones) and leaves 1 of 46 tests permanently unattributed.
  - *Forecloses:* Zero-exception repo-wide spec attribution on a greenfield 46-test workspace (we can still test `--base` explicitly during the dogfood probe matrix).

### Decision 2: Merging `v0.4.2`/`v0.4.3` Host Manifest Updates into `.agents/hosts/{enjoy,herdr,t3code}.toml`
- **Option A (Recommended): Hybrid merge — keep PR #11's `bbstack` security/quality invariants (`omit permissionMode` on Enjoy, `high` effort floor across low/mid bands, `'antigravity'` provider mapping on Enjoy, Gemini CLI/T3 guards) and add `v0.4.3`'s launch-settings attestation block (`provider {agent}, model {model}, reasoning effort ...`) plus `ATEAM_HOST=enjoy` on `enjoy.toml`'s `ateam review notify` command; keep `.agents/review-policy.json` unchanged.**
  - *Cost:* ~6 lines updated across `.agents/hosts/{enjoy,herdr,t3code}.toml`.
  - *Blast radius:* Gate-file edit requiring owner approval (covered by this design's sign-off); reviewers launched via Enjoy/herdr/T3 now receive explicit host-reported `{agent}/{model}/high` identity text for their `reviewed-by:` header while retaining permission-ceiling inheritance.
  - *Forecloses:* Byte-for-byte identity with upstream `ateam`'s stock `.agents/hosts/*.toml` (already diverged intentionally in PR #11).
  - *Adopter seam:* Agents running `ateam review request` get launch prompts that both enforce `high` effort without elevating permissions AND tell the spawned reviewer its exact `{agent}/{model}/{effort}` identity; doing nothing in reviewer sessions works out of the box.
- **Option B: Overwrite `.agents/hosts/*.toml` and `.agents/review-policy.json` verbatim with upstream `ateam v0.4.3` templates.**
  - *Cost:* Zero merge effort.
  - *Blast radius:* Regresses PR #11 (`high` effort floor, Enjoy `antigravity` provider mapping, `omit permissionMode` inheritance, and `codex:gpt-6.2-astra` priority).
  - *Forecloses:* PR #11's owner-approved cross-provider Codex Astra High review setup.

### Decision 3: Normalizing `bbstack` Shortcut Comments & Posting Upstream `#382` Feedback
- **Option A (Recommended): Normalize both `crates/bbnav/src/soak.rs:22` (move `// shortcut:` below the `///` doc block onto line 23 above `pub trait SoakTransport`) and `crates/bbcrsf/src/ghst.rs:377` (remove the parenthetical comma before the revisit clause and separate `<limit>, <when to upgrade>` with one comma), and document both parser observations (`/// // shortcut:` doc-comment prefix and comma-inside-parentheses splitting) in the `C360Studio/ateam#382` feedback comment — posting to `C360Studio/ateam#382` once `task verify` + `cargo-mutants` + dogfood probes pass.**
  - *Cost:* 2 comment-only lines in `soak.rs` and `ghst.rs`, plus one structured GitHub comment on `C360Studio/ateam#382`.
  - *Blast radius:* Zero code/doc-render regression; `ateam state debt` immediately reports all 4 `bbstack` shortcuts cleanly while `ateam` gets concrete field feedback from real Rust code.
  - *Forecloses:* Waiting for an `ateam v0.4.4` regex tweak before `bbstack` tracks all 4 shortcuts.
  - *Adopter seam:* Contributors write `// shortcut: <limit>, <when to upgrade>` as a plain `//` comment with the first comma separating the revisit trigger; if they use `///`, review catches it until upstream `ateam` decides whether to support `///`.
- **Option B: Leave `soak.rs:22` and `ghst.rs:377` untouched as permanent reproductions and hold posting on `C360Studio/ateam#382` for a separate manual step.**
  - *Cost:* Zero Rust file edits, extra manual round-trip to close Milestone #19.
  - *Blast radius:* Leaves `bbstack`'s `soak.rs` M1.4b serial-port debt invisible to `ateam state pickup` / `state debt`.
  - *Forecloses:* Clean 4/4 debt visibility in `bbstack` today.

## Risks / Trade-offs

- **[Risk] Temporary negative probes (`test-spec` detachment/dangling/macro, `.py` `# shortcut:`) leaving stray edits** -> Mitigation: Run negative probes in scratch files or unstage/delete probe artifacts with `rm` / `cp` + SHA-256 verification (never `git checkout`/`restore`/`reset`), and assert `git status` + `task verify` clean afterward.
- **[Risk] `cargo-mutants` not yet installed on host** -> Mitigation: Install `cargo-mutants` (`cargo install --locked cargo-mutants` or `brew`/prebuilt if faster) during execution, add `mutants.out*/` to `.gitignore`, and scope the dogfood run to `crates/bbwire/src/clock_sync.rs` (`~162` lines, `<5s` unit tests).

## Migration Plan

1. Obtain owner `Approved-by:` digest on `ateam-v0-4-3` (`proposal.md` + `design.md`) and clear the `Hold:` in `tasks.md`.
2. Land the `v0.4.3` pin, harness/host updates, `ekf` spec + citation, and shortcut comment normalizations.
3. Run the Rust dogfood probe matrix + scoped `cargo-mutants` + nested-worktree `task verify`, archive `ateam-v0-4-3`, pass Codex Astra High review, and post the dogfood report on `C360Studio/ateam#382`.

## Open Questions

- **OPEN-Q-1 (Owner Ruling Requested — Decisions 1, 2 & 3):** Confirm **Option A** across all three decisions:
  1. Add `openspec/specs/ekf/spec.md` + `// spec: ekf / ...` on `crates/bbcore/src/ekf/mod.rs:12` and keep repo-wide `ateam test-spec` (no `--base`) in `Taskfile.yml`;
  2. Hybrid-merge `v0.4.3` launch-settings attestation + `ATEAM_HOST=enjoy` into `.agents/hosts/{enjoy,herdr,t3code}.toml` while keeping PR #11's policy (`review-policy.json`, `omit permissionMode`, `high` effort floor);
  3. Normalize the 2 shortcut comments (`soak.rs:22`, `ghst.rs:377`), install/run scoped `cargo-mutants`, and post the dogfood verification + parser-edge-case report directly to `C360Studio/ateam#382` once `bbstack` verification passes.
