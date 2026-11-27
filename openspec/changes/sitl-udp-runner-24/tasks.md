## 1. Design Approval Gate

- [ ] Hold: OPEN-Q proposal awaits owner approval — Premise: `openspec/changes/sitl-udp-runner-24/proposal.md:6` (`Approved-by:` empty) and `design.md` D1–D5. Check: owner fills `Approved-by: <name> (<YYYY-MM-DD>) sha256:<12 hex>` with rulings on OPEN-Q-1..5 and removes this hold in the same edit; `ateam state spec-check` passes. If a ruling is not A, tasks 2–5 are revised before work starts.

## 2. `MAV_CMD_USER_1` arm switch (`mavlink-edge`, `OPEN-Q-3`)

- [ ] 2.1 Add `arm_switch_high: Option<bool>` to `SitlFaultDirective` decoded from `param5` — Premise: `crates/bbnav/src/mavlink.rs:1595-1606`, `:2188-2210`. Check: a test cited `mavlink-edge / SitlLocal MAV_CMD_USER_1 synthetic arm switch parameter` with literal expected outcomes; `cargo mutants -p bbnav -f crates/bbnav/src/mavlink.rs --in-diff` reports no `survivor` on the changed lines.

## 3. Runner (`sitl-runner`)

- [ ] 3.1 Add `crates/bbnav/src/sitl.rs`: per-vehicle `VirtualReflexNode` 1 ms task, duplex fault shim, synthetic CRSF receiver, drift application, and the shared edge loop per design D1, D2, D6–D8 — Premise: `crates/bbsim/src/reflex_node.rs:95-262`, `crates/bbnav/src/trunk.rs:1127-1146`, `:1228`, `crates/bbnav/src/mavlink.rs:1653`, `:1804`, `:2009`. Check: unit tests for blackout replace/keep semantics and drift routing per domain with literal oracles.
- [ ] 3.2 Add `bbnav sitl` argument parsing and dispatch (`--vehicles`, `--sysid-base`, `--mavlink-udp`, `--mavlink-allow-network-bind`, `--duration-ms`), rejecting empty lists, unknown domains and sysids past 254 — Premise: `crates/bbnav/src/main.rs:195-262`, `crates/bbnav/src/mavlink.rs:1361-1364`, `:1430`. Check: parser tests for each rejection; `cargo run -p bbnav -- sitl --vehicles rover --duration-ms 500` exits 0.

## 4. Integration test

- [ ] 4.1 Add `crates/bbnav/tests/sitl_udp.rs`: 3-vehicle `127.0.0.1:0` run covering both `sitl-runner` requirements' scenarios with the literal MCU-clock bounds in the spec — Premise: DoD in #24. Check: passes 10/10 locally; one `cp` + SHA-256 mutant of the fault shim (blackout never applied) and one of the setpoint source time (stamped now) are each caught (`detection`), file restored by `cp`.

## 5. Land

- [ ] 5.1 Re-point the `crates/bbnav/src/mcap_log.rs:12` shortcut to a new SITL-recording issue; file the `bbnav trunk --mavlink-udp` / `--mavlink-peer` Gate 4 issue — Check: both issue links in the PR body.
- [ ] 5.2 Archive the change, `task verify` green with pinned `ateam v0.4.6`, mark the PR ready and request review — Premise: `.agents/protocol.md` § 2 step 5. Check: `reviewed-by` record not weaker than `claude (opus, high)`.
