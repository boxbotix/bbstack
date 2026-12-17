# Proposal: Live serial-trunk HITL soak runner and M1.4b bench burn-in (#9)

Track: `design` (adds a new `fault-soak` spec Requirement and exported `bbnav hitl-soak` CLI/library surface driving real companion traffic over `bbnav::trunk`)
Addresses: #9
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an operator runs the live bench soak harness over the flight-controller serial link:** the harness drives steady autonomous commands through the real companion link driver and pauses the command producer without clearing its staged command while keeping pings and return telemetry alive, verifies that stale input stops emitting fresh commands, checks each consecutive active-to-failsafe telemetry bracket and recovery against the owner-accepted existing timeout rule and four-tick observation window past two hundred milliseconds without changing firmware, reports the observed bracket, and fails closed on any missing evidence, error, reboot, override, or early stop; physical motors and the arming enable line stay held disarmed by firmware.
- **When a stale link purge or transmit timeout sends a framing resync byte on the serial wire:** healthy soak runs require zero post-warmup wire and decode error deltas across steady operation and blackouts without changing wire or flight-controller code, while manual cable-pull and forced-kill reconnect checks record raw error counts separately and note possible empty-frame resync events without subtracting a presumed extra count.
- **When closing the twenty-four-hour bench burn-in milestone:** this pull request lands the reviewed live soak harness, host tests, firmware and companion bench deployment, bench gates one through three, a short live qualification, and a forced-kill reconnect check while keeping the issue open; the continuous twenty-four-hour burn-in then runs on the merged main build and closes the issue in a documentation closeout pull request once passing measured evidence lands, leaving ground-station gate four separate.

## Why

Issue `#9` (`M1.4b`) still requires (1) a live HITL soak runner over the real `ARK Just A Pi` (`/dev/ttyAMA3`) ↔ `ARK FPV` (`UART7` `RTS`/`CTS`) trunk exercising the `#35` dead-producer path and checking bounded `McuFailsafe` latency (unlike in-process `bbnav soak` or count-only `bbnav trunk --bench-hold`), and (2) the 24-hour bench burn-in after bench Gates 1–3. On 2026-12-17 the owner ruled verbatim: `"For #9, accept the existing flight-controller timeout rule and four-tick telemetry observation window past 200 ms without changing firmware"`.

## What Changes

- Add `crates/bbnav/src/soak/hitl.rs` (`HitlSoakConfig`, `HitlSoakSummary`, `parse_hitl_soak_args`, async `run_hitl_soak`) on `CompanionTrunkHandle` + `TrunkTapEvent`, pausing the `50 Hz` producer without calling `clear_command_mode()`, verifying stale input stops producing fresh commands, anchoring each blackout to the last transmitted `CommandSent.command.producer_mcu_us`, verifying consecutive `P3`/`P4` bracketing (`<= 4 * max_loop_dt_us`), exact `+1` `failsafe_count`, first `P4` observation in `(200_000, 200_000 + 4 * max_loop_dt_us]` µs, and recovery, reporting the observed bracket, with zero edits to `bbcore`, `bbwire`, `firmware/bbpilot`, or `crates/bbnav/src/trunk.rs`.
- Wire `bbnav hitl-soak` into `crates/bbnav/src/main.rs` (optional non-truncating `--mcap-out`, `SIGINT`/`SIGTERM` shutdown) and export it from `crates/bbnav/src/{soak.rs,lib.rs}`, resolving the `M1.4b` `// shortcut:` at `crates/bbnav/src/soak.rs:32`.
- Add `Live serial-trunk HITL soak runner and bracketed failsafe deadline verification` to `openspec/specs/fault-soak/spec.md` with independent-oracle duplex tests against `McuTrunkEndpoint` + `CommandMux` and non-destructive mutation checks (`cargo-mutants` if installed, else `cp` + `shasum -a 256` per `.agents/protocol.md` §3).
- Flash `HEAD` `bbpilot` (`Wire v5` `--release`) to `ARK FPV`, deploy `bbnav` to bench CM5 (`bbnav@bbnav.local`), run Gates 1–3, short live `bbnav hitl-soak` qualification, and forced-kill/reconnect checks recorded in `docs/hardware/bench-hitl-soak-m1b.md` (PR #159 uses `Addresses #9`; 24-hour burn-in runs on merged `main` before the docs closeout PR).

Out of scope: modifying `bbcore`, `bbwire` (`F8`), `firmware/bbpilot`, or `crates/bbnav/src/trunk.rs`; lifting `board.enforce_disarmed()`; Gate 4 (`bbops` M4.5); or gate files.

## Impact

- `crates/bbnav/src/{soak/hitl.rs,soak.rs,main.rs,lib.rs}`, `crates/bbnav/tests/hitl_soak.rs`, `openspec/specs/fault-soak/spec.md`, `docs/hardware/{bench-hitl-soak-m1b.md,bench-wiring.md}`.
- Gate files touched: none.
