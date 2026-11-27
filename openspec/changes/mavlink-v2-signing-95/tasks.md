## 1. Design Approval Gate

- [ ] Hold: OPEN-Q proposal awaits owner approval — re-approval after PR #104 review round 2 (https://github.com/boxbotix/bbstack/pull/104#issuecomment-7229372190). Premise: `proposal.md:6` (`Approved-by:` cleared; earlier approvals `sha256:c9804342aaeb` ruled `OPEN-Q-1`..`OPEN-Q-6` A and `sha256:800b00a6f47c` ruled `OPEN-Q-7` B, relay https://github.com/boxbotix/bbstack/pull/104#issuecomment-7229193489) and `design.md` Decision 8. Check: owner rules `OPEN-Q-8`, fills `Approved-by: <name> (<YYYY-MM-DD>) sha256:<12 hex>` with the digest `ateam state spec-queue` prints and removes this hold in the same edit; `ateam state spec-check` passes.

## 2. Signed framing and verifier (Decisions 3, 4, 6)

- [x] 2.1 Decode the `0x01` trailer in `decode_frame` and `MavlinkStreamParser`, keep rejecting other flags, raise the bound to 280 — Premise: `crates/bbnav/src/mavlink.rs:30,1020-1023,1245,1274-1278`. Check: the modified parser-bounds scenario, citing `// spec: mavlink-edge / Bounded MavlinkStreamParser input, retained buffer, outcomes, and resynchronization work`; `cargo test -p bbnav`.
- [x] 2.2 Add `sha2 = "0.10"` and the `SigningVerifier` with its 64-stream replay table and clock windows — Premise: `crates/bbnav/Cargo.toml:9-20`, `Cargo.lock` (`sha2 0.10.9` via `foxglove`). Check: golden vector from Python `hashlib` with the command in the test, replay, forgery-does-not-advance, 61 s-old new stream and full-table tests, citing `// spec: mavlink-edge / Signed MAVLink v2 frame verification` and `// spec: mavlink-edge / Signed-frame replay stream table`.

## 3. Signed ingress, outbound signing, key (Decisions 1, 2, 5)

- [x] 3.1 Add `EdgeIngress::NetworkSigned`, `MavlinkUdpBind::resolve_signed`, the start/stop clock gate and outbound signing — Premise: `crates/bbnav/src/mavlink.rs:1349-1358,1428-1438,1650-1680,1780-1789,2009-2033,2159-2187`. Check: the signed-ingress, clock-bound and outbound scenarios (#95 DoD tests), citing `// spec: mavlink-edge / Signed network ingress`, `/ Signed start-command clock bound` and `/ Signed outbound frames on NetworkSigned`.
- [x] 3.2 Add `MavlinkSigningKey::load` with the length and permission checks and redacted `Debug`; re-export from `lib.rs` — Premise: `crates/bbnav/src/lib.rs:8-20`. Check: key-file scenario, citing `// spec: mavlink-edge / Local-only signing key provisioning`.

## 4. Provenance, markers, mutation, archive

- [x] 4.1 Add the developer-guide row to `PROVENANCE.md` and the attribution to `THIRD_PARTY_NOTICES` — Premise: `PROVENANCE.md:14`, `THIRD_PARTY_NOTICES:60-63`. Check: review.
- [x] 4.2 Replace the `:130` and `:1356` shortcuts; add `// shortcut:` for the unpersisted replay table and timestamps — Premise: `crates/bbnav/src/mavlink.rs:130,1356`. Check: `ateam state debt` lists the new text and no #95 marker that signing resolved.
- [x] 4.3 `cargo mutants -p bbnav -f crates/bbnav/src/mavlink.rs` scoped to the verifier, trailer parsing and ingress gate; report detection / survivor — Check: no unexplained survivor.
- [ ] 4.4 Archive into `openspec/specs/mavlink-edge/spec.md` and run full verification — Check: `task verify` exits `0` with pinned `ateam v0.4.6`.

## 5. Review round 1 fixes (Findings 1–6 and the spec note)

- [x] 5.1 Decoder-built, read-only `ReceivedFrame` / `SignedPart` / `SignatureTrailer` — Premise: `crates/bbnav/src/mavlink.rs` (`ReceivedFrame`). Check: `compile_fail` doctests on field writes; golden test reads the 48-bit trailer through accessors.
- [x] 5.2 `SIGNING_CLOCK_UNSET` refuses signed starts; replay `check` before the clock gate, `commit` after; `MAV_CMD_USER_1` needs `LoopbackTrusted`; `new_keyed_loopback`; `SigningTimestampExhausted` — Check: unset-clock, refused-start-replay-state, fault-gate, keyed-loopback and exhaustion tests, citing their requirements.
- [x] 5.3 Qualify the bind scenarios as keyless/keyed and name `push_received` in the parser scenario — Check: `ateam state spec-check`.

## 6. Restart replay (`OPEN-Q-7`, after the ruling)

- [x] 6.1 Implement the ruled option (Option B: in-memory start watermark, `EdgeSigning::observe_clock`) and a restart-boundary test (a fresh adapter given a signed start and a signed hold captured before the restart), update the `ReplayTable` `// shortcut:` — Premise: `design.md` Decision 7. Check: the test, citing `// spec: mavlink-edge / Signed start watermark across companion restarts`; scoped `cargo mutants`.

## 7. Review round 2 (Findings 2–3 fixed; Finding 1 is `OPEN-Q-8`)

- [x] 7.1 Sample the local clock in `handle_inbound_received` before any packet check; accept only `1..=0xFFFF_FFFF_FFFF` as the watermark; refuse signed starts while none is set — Premise: `crates/bbnav/src/mavlink.rs` (`EdgeSigning::observe_clock`, `handle_inbound_received`). Check: `the_first_inbound_clock_sample_sets_the_watermark_even_for_an_unsigned_or_forged_frame` and the extended exhaustion test, citing their requirements.
- [ ] 7.2 Implement the ruled `OPEN-Q-8` option with tests at sender skew −5 s, 0 and +5 s and at the boundary, keeping signed holds immediate — Premise: `design.md` Decision 8. Check: the tests, citing `// spec: mavlink-edge / Signed start watermark across companion restarts`; scoped `cargo mutants` with no survivor.
