## 1. Design Approval Gate

- [ ] Hold: OPEN-Q proposal awaits owner approval — Premise: `openspec/changes/mavlink-v2-signing-95/proposal.md:6` (`Approved-by:` empty) and `design.md` Decisions 1–6. Check: owner fills `Approved-by: <name> (<YYYY-MM-DD>) sha256:<12 hex>` with rulings on `OPEN-Q-1`..`OPEN-Q-6` and removes this hold in the same edit; `ateam state spec-check` passes.

## 2. Signed framing and verifier (Decisions 3, 4, 6)

- [ ] 2.1 Decode the `0x01` trailer in `decode_frame` and `MavlinkStreamParser`, keep rejecting other flags, raise the bound to 280 — Premise: `crates/bbnav/src/mavlink.rs:30,1020-1023,1245,1274-1278`. Check: the modified parser-bounds scenario, citing `// spec: mavlink-edge / Bounded MavlinkStreamParser input, retained buffer, outcomes, and resynchronization work`; `cargo test -p bbnav`.
- [ ] 2.2 Add `sha2 = "0.10"` and the `SigningVerifier` with its 64-stream replay table and clock windows — Premise: `crates/bbnav/Cargo.toml:9-20`, `Cargo.lock` (`sha2 0.10.9` via `foxglove`). Check: golden vector from Python `hashlib` with the command in the test, replay, forgery-does-not-advance, 61 s-old new stream and full-table tests, citing `// spec: mavlink-edge / Signed MAVLink v2 frame verification` and `// spec: mavlink-edge / Signed-frame replay stream table`.

## 3. Signed ingress, outbound signing, key (Decisions 1, 2, 5)

- [ ] 3.1 Add `EdgeIngress::NetworkSigned`, `MavlinkUdpBind::resolve_signed`, the start/stop clock gate and outbound signing — Premise: `crates/bbnav/src/mavlink.rs:1349-1358,1428-1438,1650-1680,1780-1789,2009-2033,2159-2187`. Check: the signed-ingress, clock-bound and outbound scenarios (#95 DoD tests), citing `// spec: mavlink-edge / Signed network ingress`, `/ Signed start-command clock bound` and `/ Signed outbound frames on NetworkSigned`.
- [ ] 3.2 Add `MavlinkSigningKey::load` with the length and permission checks and redacted `Debug`; re-export from `lib.rs` — Premise: `crates/bbnav/src/lib.rs:8-20`. Check: key-file scenario, citing `// spec: mavlink-edge / Local-only signing key provisioning`.

## 4. Provenance, markers, mutation, archive

- [ ] 4.1 Add the developer-guide row to `PROVENANCE.md` and the attribution to `THIRD_PARTY_NOTICES` — Premise: `PROVENANCE.md:14`, `THIRD_PARTY_NOTICES:60-63`. Check: review.
- [ ] 4.2 Replace the `:130` and `:1356` shortcuts; add `// shortcut:` for the unpersisted replay table and timestamps — Premise: `crates/bbnav/src/mavlink.rs:130,1356`. Check: `ateam state debt` lists the new text and no #95 marker that signing resolved.
- [ ] 4.3 `cargo mutants -p bbnav -f crates/bbnav/src/mavlink.rs` scoped to the verifier, trailer parsing and ingress gate; report detection / survivor — Check: no unexplained survivor.
- [ ] 4.4 Archive into `openspec/specs/mavlink-edge/spec.md` and run full verification — Check: `task verify` exits `0` with pinned `ateam v0.4.6`.
