## 1. Design Approval Gate

- [ ] 1.1 Hold: OPEN-Q proposal awaits owner approval — Premise: `openspec/changes/mavlink-parser-bounds-71/proposal.md:6` and `openspec/changes/mavlink-parser-bounds-71/design.md` Open Questions (`OPEN-Q-1`, `OPEN-Q-2`, `OPEN-Q-3`). Check: owner fills `Approved-by: <name> (<YYYY-MM-DD>) sha256:<12 hex>` in `proposal.md` and removes this hold in the same edit.

## 2. Bounded Stream Parser (`#71`)

- [ ] 2.1 Replace per-candidate `remove(0)` shifting with a cursor scan and one compaction per call, add `MAVLINK_STREAM_MAX_BATCH_BYTES` + `MavlinkError::BatchTooLarge` per the `OPEN-Q-1`/`OPEN-Q-2`/`OPEN-Q-3` rulings, reserve the retained-buffer bound in `new()`/`Default`, and re-export the constant (implemented ahead of approval at `def3a57` for Option A; amend if a ruling differs) — Premise: `main:crates/bbnav/src/mavlink.rs:653-686,1205-1271` and `crates/bbnav/src/lib.rs:16`. Check: `cargo test -p bbnav` passes, including `stream_parser_bounds_work_and_memory_on_magic_runs_fragments_and_oversized_batches`, and `cargo mutants -p bbnav --in-diff` reports 0 missed.
- [x] 2.2 Cite `mavlink-edge / Bounded MavlinkStreamParser input, retained buffer, outcomes, and resynchronization work` on the bounds test — Premise: `crates/bbnav/src/mavlink.rs:4585`. Check: `ateam test-spec` passes.

## 3. Land

- [ ] 3.1 Archive `mavlink-parser-bounds-71` after approval, run `task verify`, and request re-review on PR #91 — Premise: `.agents/protocol.md` § 2 step 5. Check: `task verify` exit `0`; `ateam state spec-check` clean with the hold removed.
