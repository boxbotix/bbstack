## Approval

- [ ] 1. Proposal and design approval — Hold: OPEN-Q proposal awaits owner approval
  - Premise: `.agents/protocol.md:19`, `.agents/rules/safety-path.md:10-13`, `.agents/skills/design/SKILL.md:28-30`. Acceptance: `OPEN-Q-1..3` in `design.md` are ruled, `Approved-by:` (or hold-my-beer judge `Judged-by:`) records the current `ateam state spec-queue` digest covering `proposal.md`, `design.md`, and `specs/fault-soak/spec.md`, this hold is removed, and `ateam state spec-check` passes. Planned gate files touched by this change: `none`.

## Implementation and host verification

- [ ] 2. Implement `crates/bbnav/src/soak/hitl.rs` (`HitlSoakConfig`, `HitlSoakSummary`, `parse_hitl_soak_args`, `run_hitl_soak`) on top of `CompanionTrunkHandle` + `TrunkTapEvent`, export it from `crates/bbnav/src/{soak.rs,lib.rs}`, and replace the resolved `M1.4b` `// shortcut:` at `crates/bbnav/src/soak.rs:32`.
  - Premise: `crates/bbnav/src/soak.rs:20,30-38,88-109,450-560`, `crates/bbnav/src/trunk.rs:98-126,420-439,1375-1529`, `crates/bbnav/src/lib.rs:28-40`. Acceptance: `HitlSoakConfig::validate` enforces serial/baud/duration/blackout/loop-dt bounds; `run_hitl_soak` drives `50 Hz` `HoldPosition` and scheduled dead-producer blackouts via `CompanionTrunkHandle`, verifies tight `#110` MCU-clock bracketing in `(200_000, 200_000 + 4 * max_loop_dt_us]` relative to post-warmup baselines, detects reboots/lag/override/error deltas/early stops, and compiles cleanly with `cargo clippy --workspace -- -D warnings`.

- [ ] 3. Wire `bbnav hitl-soak` into `crates/bbnav/src/main.rs` with periodic checkpoint logging, `SIGINT`/`SIGTERM` clean shutdown, optional non-truncating `--mcap-out` recording (reusing `create_recording` and `spawn_mcap_recorder`), and exit-code mapping (`0` iff `summary.passed() && recording_ok`, `2` on argument error, `1` on soak/runtime/recording failure).
  - Premise: `crates/bbnav/src/main.rs:17-41,75-231,273-348`. Acceptance: unit tests cover argument parsing failures, failed serial open leaving existing/fresh `--mcap-out` untouched, and clean finalization on duplex runs.

- [ ] 4. Add independent-oracle host integration tests in `crates/bbnav/tests/hitl_soak.rs` over `tokio::io::duplex` against `McuTrunkEndpoint` + `CommandMux` covering every scenario in `specs/fault-soak/spec.md`, merge the spec delta into `openspec/specs/fault-soak/spec.md`, and run `cargo mutants -p bbnav` scoped to `crates/bbnav/src/soak/hitl.rs`.
  - Premise: `openspec/specs/fault-soak/spec.md:1-34`, `crates/bbwire/src/trunk.rs:258-517`, `crates/bbcore/src/mux.rs:10,1488-1635`. Acceptance: `cargo test --workspace`, `ateam test-spec`, `cargo mutants` (`0` unexplained survivors), and `task verify` all exit `0`.

## Live bench deployment and qualification

- [ ] 5. Flash `HEAD` `bbpilot` (`bsp-ark-h7` `--release`, `Wire v5`) to bench `ARK FPV` via `STLink V3`, cross-build (`cargo zigbuild --release --target aarch64-unknown-linux-gnu`) and deploy `bbnav` to bench CM5 (`bbnav@bbnav.local`), verify bench Gates 1–3 (`docs/hardware/bench-wiring.md:412-422`), run live `bbnav hitl-soak` qualification (`>= 5 min`, `60 s` blackout interval, `--mcap-out`) plus explicit `kill -9` + reconnect check, and record measured results in `docs/hardware/bench-hitl-soak-m1b.md` (linked from `docs/hardware/bench-wiring.md`). *(If `OPEN-Q-3` selects Option B instead, execute the full 24-hour burn-in here before review.)*
  - Premise: `docs/hardware/bench-wiring.md:408-427`, `docs/hardware/bench-verification-m1b.md:6-10,88-106`, `firmware/bbpilot/src/main.rs:168-286`. Acceptance: `docs/hardware/bench-hitl-soak-m1b.md` records measured firmware/companion commits, Gate 1–3 evidence, measured bracketed `McuFailsafe` latencies (`<= 200 ms` + `4 * max_dt`), `0` reboots/error deltas, and exact bench command lines; PR body updated to `Addresses #9` (Option A) or kept `Closes #9` (Option B).

## Review and archive

- [ ] 6. Mark PR ready after push reaches GitHub and required CI passes, complete independent cross-provider review (`Verdict: APPROVE`), and archive `openspec/changes/hitl-soak-m1-4b-9/` to `openspec/changes/archive/<date>-hitl-soak-m1-4b-9/` in one docs-only commit before waiting on coordinator instruction to arm auto-merge.
  - Premise: `.agents/protocol.md:23-24`, `.agents/contracts/developer.md:13-19`. Acceptance: `task verify` exits `0`, `ateam review gate` passes, archived change has every task checked and passes `ateam state spec-check`.
