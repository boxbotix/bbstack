# Proposal: Live serial-trunk HITL soak runner and M1.4b bench burn-in (#9)

Track: `design` (adds a new `fault-soak` spec Requirement and exported `bbnav hitl-soak` CLI/library surface driving real companion traffic over `bbnav::trunk`)
Addresses: #9
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an operator runs the live bench soak harness over the flight-controller serial link:** the harness uses the real companion link driver to hold steady autonomous commands and inject periodic command-producer blackouts while keeping return telemetry alive, measuring each failsafe transition directly on the flight controller's clock and failing the run if telemetry drops across the transition, the failsafe arrives early or late, the link or controller reboots or logs errors, or the run stops early; physical motors and the arming enable line stay held disarmed by firmware.
- **When a stale link purge or transmit timeout sends a framing resync byte on the serial wire:** this change leaves the wire protocol and flight-controller firmware untouched so healthy soak runs expect zero wire errors, while physical cable-pull and forced-kill checks continue to document the known extra empty-frame error count rather than changing wire-level error accounting inside this task.
- **When closing the twenty-four-hour bench burn-in milestone:** this pull request first lands the reviewed live soak harness, host tests, firmware and companion bench deployment, and a short live bench qualification plus forced-kill check while keeping the issue open, and then runs the continuous twenty-four-hour burn-in on the merged main build before closing the issue in a small documentation closeout pull request once the twenty-four-hour run completes.

## Why

Issue `#9` (`M1.4b`) still requires (1) a live HITL soak runner over the real `ARK Just A Pi` (`/dev/ttyAMA3`) ↔ `ARK FPV` (`UART7` `RTS`/`CTS`) trunk that exercises the production `#35` producer-liveness path and asserts bounded `<= 200 ms` `McuFailsafe` latency (unlike in-process `bbnav soak` or count-only `bbnav trunk --bench-hold`), and (2) the 24-hour bench burn-in after bench Gates 1–3.

## What Changes

- Add `crates/bbnav/src/soak/hitl.rs` implementing `HitlSoakConfig`, `HitlSoakSummary`, `parse_hitl_soak_args`, and async `run_hitl_soak(handle, cfg, stop)` built directly on `CompanionTrunkHandle` + `TrunkTapEvent` (`CommandSent`, `Telemetry`, `Health`) with zero edits to `bbcore`, `bbwire`, `firmware/bbpilot`, or `crates/bbnav/src/trunk.rs`.
- Wire `bbnav hitl-soak` into `crates/bbnav/src/main.rs` (including optional non-truncating `--mcap-out` recording and `SIGINT`/`SIGTERM` clean finalization) and export the public API from `crates/bbnav/src/{soak.rs,lib.rs}`, resolving the `M1.4b` `// shortcut:` at `crates/bbnav/src/soak.rs:32`.
- Add `Live serial-trunk HITL soak runner and bracketed failsafe deadline verification` to `openspec/specs/fault-soak/spec.md` with independent-oracle host duplex tests against `McuTrunkEndpoint` + `CommandMux` / `VirtualReflexNode` and `cargo-mutants` coverage.
- Flash current `main` `bbpilot` (`Wire v5` `--release`) to `ARK FPV`, deploy current `bbnav` (`aarch64-unknown-linux-gnu`) to bench CM5 (`bbnav@bbnav.local`), verify Gates 1–3 and a short live `bbnav hitl-soak` + `kill -9` qualification (recorded in `docs/hardware/bench-hitl-soak-m1b.md`), and then execute the 24-hour burn-in on merged `main` per Decision 3.

Out of scope: modifying `bbcore`, `bbwire` (`F8`), `firmware/bbpilot`, lifting `board.enforce_disarmed()`, `bbnav trunk --mavlink-udp` / Gate 4 (`bbops` M4.5) unless separately requested, or changing gate files.

## Impact

- `crates/bbnav/src/{soak/hitl.rs,soak.rs,main.rs,lib.rs}`, `crates/bbnav/tests/hitl_soak.rs`, `openspec/specs/fault-soak/spec.md`, `docs/hardware/{bench-hitl-soak-m1b.md,bench-wiring.md}`.
- Gate files touched: none.
