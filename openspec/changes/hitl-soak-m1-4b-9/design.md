# Design: Live serial-trunk HITL soak runner and M1.4b bench burn-in (#9)

## Context

Inventory opened on `origin/main` at `d7e17ba`:
- `crates/bbnav/src/soak.rs:20,30-38,88-109,450-560`: `MCU_TELEMETRY_TICKS = 4`; `SoakTransport` is virtual-clock only with `// shortcut:` at `:32` deferring live `/dev/ttyAMA3` orchestration to `M1.4b`; `SoakSummary::passed()` asserts `(200_000, 200_000 + 4 * max_loop_dt_us]` with tight `#110` transition bracketing.
- `crates/bbnav/src/trunk.rs:98-126,420-439,829-908,973-1000,1375-1529,1920-1951,2335-2432`: `CompanionTrunkHandle` deduplicates unrefreshed `StagedCommand` by `(revision, lock_epoch)` (`:1935`), rejects stale staging `> 200_000 us` (`:845-849`), and emits lock-serialized `TrunkTapEvent::{CommandSent, Telemetry, Health}` carrying `command.producer_mcu_us` and `telemetry.uptime_us` on the same MCU clock.
- `crates/bbnav/src/main.rs:17-41,75-231,273-348`: `create_recording` (`create_new(true)`), `shutdown_signal` (`SIGINT`/`SIGTERM`), `spawn_mcap_recorder`, and CLI dispatch (`fault-soak`, `soak`, `sitl`, `trunk`).
- `crates/bbcore/src/mux.rs:10,1488-1635`, `firmware/bbpilot/src/main.rs:218-256`, `firmware/bbpilot/src/trunk.rs:60-64,100-112`: `CommandMux` keeps companion authority for `<= 200_000 us` (`COMPANION_TIMEOUT_US`) from `producer_mcu_us` and enters `McuFailsafe` on the first `1 kHz` tick past `200_000 us`; `board.enforce_disarmed()` (`:231`) holds `PE6` high-Z and PWM disarmed; `McuTelemetry` publishes every 4th tick (`250 Hz`) via `TELEMETRY_WATCH`.
- `crates/bbwire/src/frame.rs:284-286`, `crates/bbwire/src/trunk.rs:509`, `crates/bbnav/src/trunk.rs:1036,2228`: consecutive `0x00` delimiters yield `DecodeError::EmptyFrame`, counted in `crc_error_count` / `rx_decode_errors` after `Stale` purge or TX timeout (`#81` `F8`).
- `docs/hardware/bench-verification-m1b.md:6-10,88-106`, `docs/hardware/bench-wiring.md:408-427`: live bench is `ARK FPV` (`Rev V`, `STLink V3`, `1 kHz` `max_loop_dt_us = 992–1,021 us`, `RTT = 530–1,219 us`) + CM5 `bbnav@bbnav.local` (`/dev/ttyAMA3`, `24 GB` free), currently on `3ee60e4` (pre-Wire v5).

## Goals / Non-Goals

- **Goals:** Real-trunk `bbnav hitl-soak` CLI and generic async `run_hitl_soak` on `CompanionTrunkHandle` exercising the `#35` stale-producer path without calling `clear_command_mode()`; `#110`-grade bracketed MCU-clock failsafe latency verification against the owner-accepted deadline rule; host duplex integration tests + non-destructive mutation checks; bench deployment (`Wire v5` `HEAD`), Gates 1–3, short live qualification, forced-kill/reconnect check, and subsequent 24-hour burn-in on merged `main`.
- **Non-Goals:** Changing `bbcore`, `bbwire`, `firmware/bbpilot`, or `crates/bbnav/src/trunk.rs`; lifting `board.enforce_disarmed()`; companion wall-clock latency calculations or Wire v6 timestamps; fixing `#115`/`#116`/`#48`; adding `--mavlink-udp` to `hitl-soak` or running Gate 4 (`bbops` M4.5).

## Decisions

### Decision 1 (`OPEN-Q-1`): Live HITL soak architecture, paused-producer stimulus, and bracketed MCU-clock oracle
- **Option A (Recommended, revised per judge ruling #7814418791 and 2026-12-17 owner deadline ruling):** Implement `crates/bbnav/src/soak/hitl.rs` (`run_hitl_soak`, `HitlSoakConfig`, `HitlSoakSummary`, `parse_hitl_soak_args`) strictly on `CompanionTrunkHandle` + `TrunkTapEvent` (`tap_capacity = Some(4096)`), touching zero safety-path files. Warm up until `ClockSync` locks, `ParamLoadStatus::Loaded` + known domain arrive, and `50 Hz` `set_command_mode(HoldPosition)` establishes `P3` (`CompanionAutonomous`), recording post-warmup baselines. Periodically induce dead-producer blackouts (default every `600 s` for `500 ms` across `86_400 s`) by **pausing the `50 Hz` producer without clearing its staged command** while keeping `Ping`/`Pong` and `250 Hz` `McuTelemetry` live. Verify that stale input stops producing fresh commands (zero `CommandSent` frames beyond the staged count during the pause; no companion wall-clock latency calculation). Anchor each cycle to the last transmitted command's `producer_mcu_us`. Require consecutive `P3` and `P4` (`McuFailsafe`) telemetry samples at most `4 * max_loop_dt_us` apart (`max_loop_dt_us <= cfg.max_loop_dt_us`, default `2_500 us`), exact `+1` `failsafe_count`, first `P4` observation in `(200_000, 200_000 + 4 * max_loop_dt_us]` µs (per the 2026-12-17 owner ruling accepting the existing MCU timeout rule and four-tick observation window without changing firmware), and post-blackout recovery to `P3` within `500 ms`. Report the observed bracket (`min`/`max` pre-failsafe `P3` age, `min`/`max` first-`P4` age, and `4 * max_loop_dt_us` bound) and fail closed on missing evidence, stale-command emission, `tap_lagged_events > 0`, `mcu_reboots > 0`, `clock_sync_losses > 0`, `DirectCrsfOverride`, unexpected failsafe, non-finite telemetry, error deltas, or early stop. Keep `--mcap-out` optional (`create_new(true)`).
  - *Cost:* ~320 LoC in `soak/hitl.rs` + ~40 LoC in `main.rs`; zero wire/firmware/trunk edits. *Blast radius:* `crates/bbnav` only. *Forecloses:* Observing sub-4 ms intra-tick instants during blackouts or millisecond latency during physical cable-pull/`SIGKILL` outages (covered separately by Gate 3 count-delta checks).
- **Option B:** Explicitly call `clear_command_mode()` during blackouts and/or bump `McuTelemetry` to Wire v6 with an MCU failsafe timestamp.
  - *Cost:* Calling `clear_command_mode()` bypasses the `#35` stale-producer path; Wire v6 breaks schema across `bbwire`, `bbpilot`, `bbnav`, `bbsim`, and MCAP. *Blast radius:* Fails to test stale staged commands or touches every wire crate. *Forecloses:* Exercising the production stale-producer path without firmware edits.
- **Adopter seam:** `bbnav soak` and `bbnav trunk --bench-hold` stay unchanged; operators run `bbnav hitl-soak [--serial-port ...] [--duration-s ...] [--blackout-interval-s ...] [--blackout-ms ...] [--mcap-out ...]`.

### Decision 2 (`OPEN-Q-2`): Handling `#81` `F8` (`EmptyFrame` counted in `crc_error_count`)
- **Option A (Recommended, ruled Option A for soak accounting):** Leave `bbwire` (`frame.rs:284-286`, `trunk.rs:509`) and `firmware/bbpilot` unchanged in `#9`. Require zero post-warmup CRC, schema, IMU, decode, and TX-timeout deltas throughout the healthy soak, including blackouts (`Ping`/`Pong` and `McuTelemetry` remain live so zero `Stale` purges occur). For manual Gate 3 cable-pull and forced-kill reconnect checks, record raw reconnect error deltas separately and identify possible `F8` resync events without ever subtracting a presumed `+1`, leaving any `F8` fix-or-disclose decision to the owner.
  - *Cost:* Zero code outside `bbnav`. *Blast radius:* None on wire or firmware. *Forecloses:* Changing `bbwire` `EmptyFrame` accounting inside `#9`.
- **Option B:** Exclude `DecodeError::EmptyFrame` from `crc_error_count` / `rx_decode_errors` inside `#9`.
  - *Cost:* Edits safety-path `bbwire::trunk` + `bbnav::trunk`, modifies `wire-link` spec and unit tests. *Blast radius:* Two specs + MCU firmware. *Forecloses:* Clean separation of `#9` from `bbwire` changes.
- **Adopter seam:** Healthy `bbnav hitl-soak` asserts `delta_crc_errors == 0` and `delta_rx_decode_errors == 0`; Gate 3 reconnect reports show raw deltas with `F8` noted.

### Decision 3 (`OPEN-Q-3`): 24-hour burn-in execution and PR closeout lifecycle
- **Option A (Recommended, ruled Option A):** Use `Addresses #9` on PR #159 to land the reviewed `bbnav hitl-soak` harness, host duplex tests, `Wire v5` bench deployment, Gates 1–3, short live qualification (`>= 5 min`), and forced-kill/reconnect evidence. Once merged, run the continuous 24-hour (`86_400 s`) burn-in on the identified merged `main` build and close `#9` only with passing measured evidence in a docs-only closeout PR against the resolved deadline. Keep Gate 4 (`bbops` M4.5) separate.
  - *Cost:* One small docs-only closeout PR after 24h. *Blast radius:* Avoids wasting a 24h run on an unreviewed branch binary or holding PR #159 open for 24+ hours. *Forecloses:* Closing `#9` in a single PR.
- **Option B:** Hold PR #159 open across the 24-hour burn-in on the branch binary and close `#9` in one PR.
  - *Cost:* 24+ hours PR lockup and risk of repeating the 24h run after review edits. *Blast radius:* Blocks merging `hitl-soak`. *Forecloses:* Running the 24h burn-in on merged `main`.
- **Adopter seam:** Reviewers inspect and merge the harness cleanly before the 24h bench run; `#9` closes only on passing 24h measured evidence.

## Physical outcomes (`.agents/rules/safety-path.md`)

Compatible with `#31`, `#32`, `#41`, `docs/ARCHITECTURE.md` §5, and the 2026-12-17 owner deadline ruling. `firmware/bbpilot/src/main.rs:231` (`board.enforce_disarmed()`) stays untouched, holding `PE6` high-Z and all 9 PWM channels at `0 V` LOW throughout every bench run. Host tests are `modelled`; bench runs are `measured` (naming exact command and artifact).

| Case | Companion `hitl-soak` & trunk | Board `CommandMux` & physical actuators |
| --- | --- | --- |
| Warmup / Steady (`HoldPosition` `50 Hz`) | Locks `ClockSync`, confirms `Loaded` + `P3`, monitors `250 Hz` tap | Holds disarmed `P3 CompanionAutonomous`; motors & `PE6` held disarmed |
| Paused-producer blackout (`500 ms`, staged command not cleared) | Stops calling `set_command_mode`; verifies zero fresh `CommandSent` emitted while `Ping`/`Pong` & telemetry stay live; asserts bracketed `P3 -> P4` in `(200_000, 200_000 + 4 * max_loop_dt_us]` µs | Enters disarmed `P4 McuFailsafe` (`failsafe_count += 1`) on first `1 kHz` tick past `200 ms`; motors & `PE6` disarmed |
| Recovery / `RC Override ON` / Fault / `SIGINT` | Resumes `50 Hz` `HoldPosition` (`<= 500 ms` to `P3`); fails closed on stale command emit, `P1` override, reboot, error delta, lag, or early stop | Re-enters `P3` on resume, or holds `P1`/`P4` safely on override/stop; motors & `PE6` disarmed |

## Risks / Trade-offs

- **Unobserved intra-sample transition instant:** `250 Hz` telemetry brackets the switch to `<= 4 * max_loop_dt_us` (~4 ms) rather than the exact sub-ms tick; explicitly accepted by the 2026-12-17 owner ruling.
- **Linux scheduling jitter over 24h (`3.45M` pings):** Single `> 5 ms` RTT spikes increment `rejected_clock_samples` without losing lock (`1 s` expiry); `passed()` fails on `clock_sync_losses > 0` while reporting `rejected_clock_samples` and `max_rtt_us`. Any `RecvError::Lagged` invalidates the bracket and fails `passed()`.

## Migration Plan

1. Obtain proposal approval on the revised `proposal.md`, `design.md`, and `specs/fault-soak/spec.md`, clearing Task 1's hold.
2. Implement `crates/bbnav/src/soak/hitl.rs`, wire `main.rs`/`soak.rs`/`lib.rs`, add host duplex tests + non-destructive mutation checks, and merge `fault-soak` spec delta.
3. Deploy `HEAD` `bbpilot` + `bbnav` to bench, run Gates 1–3 + short live `bbnav hitl-soak` qualification + forced-kill/reconnect check, record measured results in `docs/hardware/bench-hitl-soak-m1b.md`, pass `task verify` + cross-provider review, and archive. Rollback: `git revert` the squash commit.

## Open Questions

All design and deadline questions are resolved:
- **Judge ruling (`PR #159#issuecomment-7814418791`, `codex` `gpt-6.3-astra` `medium`):** `OPEN-Q-1` revised Option A (pause `50 Hz` producer without clearing staged command, verify stale input stops fresh commands, anchor to last transmitted `producer_mcu_us`, bracket consecutive `P3`/`P4` within `<= 4 * max_loop_dt_us`, exact `+1` `failsafe_count`, first `P4` in `(200_000, 200_000 + 4 * max_loop_dt_us]` µs, recovery, report bracket, drop wall-clock calculation and Wire v6); `OPEN-Q-2` Option A for soak accounting (zero post-warmup CRC/decode deltas; raw Gate 3 reconnect deltas recorded separately without subtracting a presumed `+1`); `OPEN-Q-3` Option A (`Addresses #9` for harness + Gates 1–3 + short qualification + forced-kill/reconnect, 24h burn-in on merged `main`, close `#9` in docs closeout PR, keep Gate 4 separate).
- **Owner deadline ruling (2026-12-17, verbatim from coordinator session `t19f`):** *"For #9, accept the existing flight-controller timeout rule and four-tick telemetry observation window past 200 ms without changing firmware"*.

No open design questions remain; proposal approval (`Hold: OPEN-Q proposal awaits owner approval`) remains open at the updated digest.
