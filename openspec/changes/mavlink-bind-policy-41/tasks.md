## 1. Approval

- [ ] Hold: OPEN-Q proposal awaits owner approval
- [ ] 1.1 Owner fills `Approved-by:` (rulings recorded: `OPEN-Q-1` A, `OPEN-Q-2` A, `OPEN-Q-3` A, `OPEN-Q-4` → #95) — Premise: `openspec/changes/mavlink-bind-policy-41/design.md` § Open Questions. Check: `task spec:check` passes with the digest printed by `ateam state spec-queue`.

## 2. Bind resolver and helper (Decisions 1, 3)

- [ ] 2.1 Add `MavlinkUdpBind::resolve`, `BindPolicyError`, `startup_warning`, `bind_mavlink_udp` and the `lib.rs` re-exports — Premise: `crates/bbnav/src/mavlink.rs:1297-1308`, `crates/bbnav/src/lib.rs:7`, `crates/bbnav/Cargo.toml:9-13` (add tokio `net`). Check: a resolver table test with literal expectations (design § Test plan) and a LAN-address reachability test with a positive control, both citing `// spec: mavlink-edge / Loopback-default MAVLink UDP bind policy`; `cargo test -p bbnav`.

## 3. Constructor trust (Decision 2, audit F12)

- [ ] 3.1 Make `MavlinkEdgeAdapter::new` require `EdgeIngress`; remove `new_with_ingress` and `set_ingress`; update test call sites; add an address-to-adapter test that denies `ARM_DISARM` `0.0`/`1.0`, mode switches and `#84`, citing `// spec: mavlink-edge / Bind-derived EdgeIngress fixed at construction` — Premise: `crates/bbnav/src/mavlink.rs:1480-1535,1557-1559,1860-1883,5317-5515`. Check: `cargo test -p bbnav`; `cargo mutants -p bbnav -f crates/bbnav/src/mavlink.rs` scoped to the new functions and the ingress gate, with outcomes reported as detection / survivor.

## 4. Markers, archive, verify

- [ ] 4.1 Restate the `:129` shortcut as the ruling (network binds are telemetry-only until signing) point the `:2009` shortcut at #90, and point the `:1306` signing shortcut at #95 — Premise: `crates/bbnav/src/mavlink.rs:129,1306,2009`. Check: `ateam state debt` lists both with current text.
- [ ] 4.2 Archive into `openspec/specs/mavlink-edge/spec.md` and run full verification — Premise: `openspec/specs/mavlink-edge/spec.md:5-33`. Check: `task verify` exits `0` with pinned `ateam v0.4.6`.
