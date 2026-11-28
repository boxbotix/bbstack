## 1. Approval

- [x] 1.1 Owner rules `OPEN-Q-1` and `OPEN-Q-2` and fills `Approved-by:` (rulings recorded: `OPEN-Q-1` A, `OPEN-Q-2` A; relay https://github.com/boxbotix/bbstack/pull/102#issuecomment-7226465110) — Premise: `openspec/changes/mavlink-set-mode-101/design.md` § Open Questions. Check: `ateam state spec-check` passes with the digest printed by `ateam state spec-queue`.

## 2. Cross-repo sender (Decision 2)

- [x] 2.1 File a bbops issue (boxbotix/bbops#60): send `DO_SET_MODE` `param2` as the `f32`-exact `0xB1` word (tier, flags and authority zero, domain from the target's last `HEARTBEAT`, with a round-trip assertion), and teach `e2eharness` to decode it — Premise: bbops `internal/control/service.go:405-414`, `internal/mavcodec/custom_mode.go:202-212`, `internal/e2eharness/harness.go:975-1000`. Check: the issue is linked from #101. Under Decision 2 A, this PR stays draft until it merges.

## 3. Decoder (Decision 1)

- [x] 3.1 Remove the bare-index branch from `decode_set_mode_param2` and update its doc comment; move bare-index test call sites to `0xB1` words — Premise: `crates/bbnav/src/mavlink.rs:2216-2236`, test sites `:3798,3841,4106,4139,4249,4256,5588,5719,6471`. Check: `cargo test -p bbnav`.
- [x] 3.2 Add the exhaustive grid test and the positive and negative word literals from design § Test plan, citing `// spec: mavlink-edge / DO_SET_MODE accepts only the bbstack 0xB1 custom-mode word` — Premise: `crates/bbnav/src/mavlink.rs:2169-2186`. Check: the grid test fails on `origin/main`'s decoder (a `cp` + `shasum -a 256` copy of the old branch, or `cargo mutants -p bbnav -f crates/bbnav/src/mavlink.rs` scoped to `decode_set_mode_param2`), with outcomes reported as detection / survivor.

## 4. Archive and verify

- [x] 4.1 Archive into `openspec/specs/mavlink-edge/spec.md`, and update the C7 and T-MODE-1 status in the assessment — Premise: `openspec/specs/mavlink-edge/spec.md:23-31`, `docs/architecture/ras-a-iop-v1.2-assessment.md:113,192`. Check: `task verify` exits `0` with pinned `ateam v0.4.6`.
