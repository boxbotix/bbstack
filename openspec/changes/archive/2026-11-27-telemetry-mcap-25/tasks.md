## 1. Design Approval Gate

- [x] 1.1 Owner approved `OPEN-Q-1` Option A (JSON + JSON Schema), `OPEN-Q-2` Option A (`foxglove` SDK, default features off), `OPEN-Q-3` Option A (never-awaiting `broadcast` tap), `OPEN-Q-4` Option A, `OPEN-Q-5` Option A, `OPEN-Q-6` Option A, and the `250 Hz` telemetry rate (`sha256:938a13acbe8a`, 2026-11-27, owner instruction in the Enjoy developer conversation for #25) — Premise: `openspec/changes/telemetry-mcap-25/proposal.md:6` and `design.md` Decisions 1-6. Check: `task spec:check` passes with the stamp.

## 2. Non-Blocking Trunk Tap (`OPEN-Q-3`, safety path)

- [x] 2.1 Add the optional bounded tap to `spawn_companion_trunk_io` / `spawn_companion_trunk_io_with_tx_discard`, publishing decoded `McuTelemetry` and health from the reader and each sent `CompanionCommand` from the writer with a never-awaiting send — Premise: `crates/bbnav/src/trunk.rs:1074-1124,1146-1188` (reader `watch` publish at `:1181`) and the writer command path at `:568-630`. Check: existing `wire-link` tests pass unchanged with no tap; a new test with a never-read tap shows `Ping`/`Command` ticks on schedule; `cargo mutants -p bbnav -f crates/bbnav/src/trunk.rs` scoped to the tap reports `detection`.

Implementation note (Decision 2): the `foxglove` SDK's MCAP sink always writes `publish_time = log_time` (`foxglove-0.31.0/src/mcap_writer/mcap_sink.rs:83-84`), which cannot meet Decision 4. The file is therefore written with the `mcap` crate directly (already in the SDK's dependency tree, same `0.26` version, `zstd` chunks); the SDK serves only the live WebSocket view. Same dependency set, no new library.

## 3. MCAP Recorder (`OPEN-Q-1`, `OPEN-Q-2`, `OPEN-Q-4`, `OPEN-Q-5`)

- [x] 3.1 Add `crates/bbnav/src/mcap_log.rs`: `bbnav`-owned record types with JSON Schema, the four channels, `log_time`/`publish_time` mapping, drop counting from `Lagged(n)`, `clock` and `vehicle` metadata, and finalize on shutdown; file I/O off the trunk tasks — Premise: `crates/bbwire/src/lib.rs:108-215`, `crates/bbnav/src/trunk.rs:218-250,1067,1146`, `crates/bbnav/Cargo.toml:9-13`. Check: unit tests with hand-derived `publish_time` literals for locked and unlocked clocks.

## 4. Foxglove Live Server (`OPEN-Q-2`)

- [x] 4.1 Serve the same channels read-only on `--foxglove-listen` from a consumer of the tap — Premise: `crates/bbnav/src/main.rs:9-70`. Check: a test client on `127.0.0.1:0` sees advertised schemas and messages and no client-publish capability; a non-reading client does not delay trunk ticks.

## 5. CLI (`OPEN-Q-5`, `OPEN-Q-6`)

- [x] 5.1 Add `--mcap-out`, `--foxglove-listen`, `--sysid` to `parse_trunk_args`, all off by default — Premise: `crates/bbnav/src/trunk.rs:88-196`, `crates/bbnav/src/main.rs:109-115`. Check: argument tests for absent, valid, and out-of-range values (`--sysid 0`, `256` rejected).

## 6. Integration Oracle, Provenance & Close

- [x] 6.1 Add `crates/bbnav/tests/telemetry_mcap.rs`: `duplex` trunk against `McuTrunkEndpoint` across `Quadcopter`/`Rover`/`SurfaceBoat` with a blackout, read back with the `mcap` crate's reader and a JSON Schema validator as the independent oracle (counts from the simulated peer's own tally) — Premise: `crates/bbnav/src/trunk.rs:2270-2297`. Check: test fails when a mutant drops a channel or reorders `log_time`.
- [x] 6.2 Add new MIT dependencies to `THIRD_PARTY_NOTICES`, leave `// shortcut:` for the deferred SITL ground-truth channel (#24), archive `telemetry-mcap-25` into `openspec/specs/telemetry-mcap/spec.md`, and run `task verify` — Premise: `THIRD_PARTY_NOTICES:1-3`. Check: `task verify` exit `0`.
  Outcome: `THIRD_PARTY_NOTICES` is unchanged because it lists ported or derived upstream source, and this change ports none; `foxglove` 0.31, `mcap` 0.26, `serde_json` and `schemars` (MIT / MIT OR Apache-2.0) are linked dependencies like `tokio`. A `cargo metadata` licence scan of the new tree finds no GPL-only crate (`unescaper`, a dev-only `jsonschema` dependency, is `MIT OR GPL-3.0-only` and used under MIT). Scoped `cargo mutants -p bbnav` over the tap (`trunk.rs` `set_tap`, `publish_tap`, `locked_clock_offset_us`, `note_command_sent`, `tap_receiver`, `TrunkConfig::validate`, `parse_trunk_args`) and all of `mcap_log.rs`: 48 `detection`, 15 `invalid`, 0 `survivor` (a first pass had 6 survivors in the live forwarder's drop accounting and the clock-offset value; the tests were strengthened).

## 7. Review round 1 (codex `gpt-6.2-astra` `high`, REQUEST CHANGES at `c07298a`)

- [x] 7.1 Fixed all six findings — Premise: PR #93 review record. Check: each has a test that failed on `c07298a` behaviour.
  - A failed start never truncates or leaves a recording: `--mcap-out` creates the file exclusively and removes it if startup fails (`main.rs` `failed_start_never_truncates_an_existing_recording_or_leaves_a_new_one`).
  - `SIGINT`/`SIGTERM` shut the trunk down through `drive_trunk_until_exit_or`, so the recorder finalizes (`stop_request_on_an_unlimited_run_finalizes_the_recording` checks summary, chunking and `vehicle` metadata). The real signal path is not exercised end to end.
  - Non-finite wire floats are recorded as `null`, which the schema admits, including array elements (wire-decoded NaN/infinity frame validated in the multi-domain test).
  - The terminal closed-link health snapshot reaches the tap on reader EOF and writer failure, and `/trunk/health` carries every `TrunkHealthSnapshot` field (`recording_ends_with_the_closed_link_snapshot_on_eof_and_writer_failure`).
  - A recorder write failure is reported from the recorder thread as it happens, the trunk keeps running and the exit status is failing; chunks are 64 KiB so a fault surfaces within about 0.5 s (`disk_fault_is_reported_mid_run_while_the_trunk_keeps_pinging`).
  - Tick deadlines are measured at the MCU: with the recorder stalled, Ping and command arrival times equal the no-tap run's, with gaps of at most 25 ms and 20 ms (paused clock). The live test keeps commands in flight with a never-read 4 KiB-buffer client and requires zero forwarder drops on a 64-slot tap, plus real-time gap guards of 3 intervals.
  - Scoped `cargo mutants -p bbnav` over the tap, `mcap_log.rs` and the CLI: 61 `detection`, 21 `invalid`, 0 `survivor` (the one first-pass survivor, the chunk-size constant, is now caught).

## 8. Review round 2 (codex `gpt-6.2-astra` `high`, REQUEST CHANGES at `7dee2f6`)

- [x] 8.1 Fixed the two new failures and closed finding 6 — Premise: PR #93 round-2 review record. Check: each has a test.
  - Startup order: the live listener binds, then the recording file is created, then its header written, and only then does the recorder thread start. A failed start leaves no file, and the same path can be retried (`main.rs` `occupied_live_port_fails_before_recording_and_the_path_can_be_retried`, which also checks that an existing recording is refused byte-for-byte).
  - Health stamps: reader-EOF, writer-tick and writer-failure health are stamped while holding the core lock they are published under, and `publish_tap_health` never moves the stamp backwards (`tap_health_stamps_never_move_backwards_across_producers` replays the reported 1,620 µs then 1,455 µs interleaving; the closure test checks `/trunk/health` ordering through EOF and writer failure).
  - Live congestion: the forwarder now runs on its own OS thread. `stalled_recorder_and_blocked_live_output_change_nothing_on_the_wire` adds a live output that blocks inside its first message for the whole run (observable: one call, still blocked). MCU-side Ping and command arrival schedules equal the no-tap run, and after release, forwarded items plus counted drops equal everything published. The real-socket test no longer claims backpressure.
  - Scoped `cargo mutants -p bbnav`: 62 `detection`, 26 `invalid`, 0 `survivor`.

## 9. Review round 3 (codex `gpt-6.2-astra` `high`, REQUEST CHANGES at `35dc09a`, test fixture only)

- [x] 9.1 The blocked-output fixture now establishes congestion before the run. It waits for the writer's first health at t = 0, then a bounded real-time wait until the forwarder is held inside the sink. After the run it asserts the same call is still held and that every Ping and command arrival came after the hold began. Check: the delayed-dispatch negative control (forwarder dispatched 8 s late, via a `cp` + SHA-256 copy) fails with "live output never entered"; the ordinary blocked run passes.
