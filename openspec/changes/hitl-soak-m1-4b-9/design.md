# Design: Live serial-trunk HITL soak runner and M1.4b bench burn-in (#9)

## Context

Inventory opened on `origin/main` at `d7e17ba`:
- `crates/bbnav/src/soak.rs:20,30-38,88-109,450-560`: `MCU_TELEMETRY_TICKS = 4`; `SoakTransport` is virtual-clock only with `// shortcut:` at `:32` deferring live `/dev/ttyAMA3` orchestration to `M1.4b`; `SoakSummary::passed()` asserts `(200_000, 200_000 + 4 * max_loop_dt_us]` with tight `#110` transition bracketing.
- `crates/bbnav/src/trunk.rs:98-126,420-439,829-908,973-1000,1375-1529,2335-2432`: `CompanionTrunkHandle` already provides `set_command_mode`, `clear_command_mode`, `observe_state`, and `tap_receiver` emitting lock-serialized `TrunkTapEvent::{CommandSent, Telemetry, Health}` carrying `command.producer_mcu_us` and `telemetry.uptime_us` on the same MCU clock.
- `crates/bbnav/src/main.rs:17-41,75-231,273-348`: `create_recording` (`create_new(true)`), `shutdown_signal` (`SIGINT`/`SIGTERM`), `spawn_mcap_recorder`, and subcommand dispatch (`fault-soak`, `soak`, `sitl`, `trunk`).
- `crates/bbcore/src/mux.rs:10,1488-1635`, `firmware/bbpilot/src/main.rs:218-256`, `firmware/bbpilot/src/trunk.rs:60-64,100-112`: `CommandMux` keeps companion authority for `<= 200_000 us` (`COMPANION_TIMEOUT_US`) from `producer_mcu_us` and transitions on the first `1 kHz` tick past `200_000 us`; `board.enforce_disarmed()` (`:231`) holds `PE6` high-Z and PWM disarmed; `McuTelemetry` publishes every 4th tick (`250 Hz`) via `TELEMETRY_WATCH`.
- `crates/bbwire/src/frame.rs:284-286`, `crates/bbwire/src/trunk.rs:509`, `crates/bbnav/src/trunk.rs:1036,2228`: consecutive `0x00` delimiters produce `DecodeError::EmptyFrame`, counted in `crc_error_count` / `rx_decode_errors` after `Stale` purge or TX timeout (`#81` `F8`).
- `docs/hardware/bench-verification-m1b.md:6-10,88-106`, `docs/hardware/bench-wiring.md:408-427`: live bench is `ARK FPV` (`Rev V`, `STLink V3`, `1 kHz` `max_loop_dt_us = 992–1,021 us`, `RTT = 530–1,219 us`) + CM5 `bbnav@bbnav.local` (`/dev/ttyAMA3`, `24 GB` free), currently on `3ee60e4` (pre-Wire v5).

## Goals / Non-Goals

- **Goals:** Real-trunk `bbnav hitl-soak` CLI and generic async `run_hitl_soak` engine on `CompanionTrunkHandle` exercising the `#35` producer-liveness path; `#110`-grade bracketed MCU-clock latency verification across periodic dead-producer blackouts; host duplex integration tests + `cargo-mutants`; bench deployment (`Wire v5` `HEAD`), Gate 1–3 + live qualification + 24-hour burn-in.
- **Non-Goals:** Changing `bbcore`, `bbwire`, `firmware/bbpilot`, or `crates/bbnav/src/trunk.rs`; lifting `board.enforce_disarmed()`; fixing `#115`/`#116`/`#48`; adding `--mavlink-udp` to `hitl-soak` or running Gate 4 (`bbops` M4.5) unless requested.

## Decisions

### Decision 1 (`OPEN-Q-1`): Live HITL soak architecture, blackout stimulus, and pass/fail oracle
- **Option A (Recommended):** Implement `crates/bbnav/src/soak/hitl.rs` (`run_hitl_soak` + `HitlSoakConfig`/`HitlSoakSummary` + `bbnav hitl-soak`) strictly on top of existing `CompanionTrunkHandle` + `TrunkTapEvent` (`tap_capacity = Some(4096)`), touching zero safety-path files. Warm up until `ClockSync` locks, `ParamLoadStatus::Loaded` + known domain arrive, and `50 Hz` `set_command_mode(HoldPosition)` establishes `CompanionAutonomous` (recording post-warmup counter baselines). Periodically induce dead-producer blackouts via `clear_command_mode()` (default every `600 s` for `500 ms` across `86_400 s` = 24h) while keeping `Ping`/`Pong` and `250 Hz` `McuTelemetry` alive. Capture `last_cmd_anchor` from every delivered `CommandSent` (`producer_mcu_us`, `tx_companion_us`), verify tight bracketing (`t.uptime_us - prev_us <= 4 * max_loop_dt_us`, `max_loop_dt_us <= cfg.max_loop_dt_us` default `2_500 us`, exact `+1` `failsafe_count`), assert `t.uptime_us - producer_mcu_us` in `(200_000, 200_000 + 4 * max_loop_dt_us]`, also log companion wall-clock delta, verify recovery within `500 ms`, and fail closed on any unbracketed/missed/early/late transition, `tap_lagged_events > 0`, `mcu_reboots > 0`, `clock_sync_losses > 0`, `DirectCrsfOverride` interference, unexpected failsafe, non-finite telemetry, `delta_crc/schema/imu_fault/rx_decode/tx_timeout > 0`, or early stop (`SIGINT`/`SIGTERM`/`transport_closed`). Keep `--mcap-out` optional (non-truncating `create_new(true)`).
  - *Cost:* ~320 LoC in `soak/hitl.rs` + ~40 LoC in `main.rs`; zero `bbwire`/firmware/trunk edits. *Blast radius:* `crates/bbnav` only. *Forecloses:* Measuring millisecond latency during physical cable-pull / `SIGKILL` outages (covered separately by Gate 3 count-delta checks).
- **Option B:** Add a new `last_failsafe_mcu_us` field to `McuTelemetry` (Wire v6) so `kill -9` / wire-pull reconnects can also read back exact failsafe timestamps without continuous RX.
  - *Cost:* Breaking `Wire v6` schema bump across `bbwire`, `bbpilot`, `bbnav`, `bbsim`, golden vectors, and MCAP. *Blast radius:* All wire/firmware crates. *Forecloses:* Keeping `#9` wire-compatible and free of firmware changes.
- **Adopter seam:** `bbnav soak` (in-process simulation) and `bbnav trunk --bench-hold` stay unchanged; operators run `bbnav hitl-soak [--serial-port ...] [--duration-s ...] [--blackout-interval-s ...] [--blackout-ms ...] [--mcap-out ...]` on the companion.

### Decision 2 (`OPEN-Q-2`): Handling `#81` `F8` (`EmptyFrame` counted in `crc_error_count`)
- **Option A (Recommended):** Leave `bbwire` (`frame.rs:284-286`, `trunk.rs:509`) and `firmware/bbpilot` unchanged in `#9`. Because `bbnav hitl-soak` keeps `Ping`/`Pong` and `McuTelemetry` alive during scheduled blackouts, zero `Stale` purges or `0x00` resync delimiters occur during a healthy burn-in (`delta_crc_errors == 0`). Document `F8`'s `+1` increment during physical wire-pull / `SIGKILL` Gate 3 checks and track any `bbwire` `EmptyFrame` fix separately.
  - *Cost:* Zero code outside `bbnav`. *Blast radius:* None on wire or firmware. *Forecloses:* Eliminating `F8` during manual Gate 3 cable pulls within `#9`.
- **Option B:** Exclude `DecodeError::EmptyFrame` from `crc_error_count` / `rx_decode_errors` inside `#9`.
  - *Cost:* Edits safety-path `bbwire::trunk` + `bbnav::trunk`, modifies `wire-link` spec and existing unit tests, and requires re-verifying wire framing semantics. *Blast radius:* Two specs + MCU firmware. *Forecloses:* Clean separation of `#9` from `bbwire` changes.
- **Adopter seam:** Healthy `bbnav hitl-soak` runs assert `delta_crc_errors == 0`; manual wire-pull recovery docs note `F8`.

### Decision 3 (`OPEN-Q-3`): 24-hour burn-in execution and PR closeout lifecycle
- **Option A (Recommended):** Land `bbnav hitl-soak`, host duplex tests, `cargo-mutants`, `Wire v5` bench deployment, Gate 1–3 checks, and a short live bench `hitl-soak` (`5 min`, `60 s` blackout interval, optional `.mcap`) + `kill -9` check in this PR (switching PR body from `Closes #9` to `Addresses #9` once approved so `#9` stays open). Immediately after this PR merges to `main`, run the 24-hour (`86_400 s`) burn-in on CM5 using the reviewed, merged `main` binary, and close `#9` in a small docs-only closeout PR recording the 24-hour measured evidence.
  - *Cost:* One tiny follow-up docs PR after 24h. *Blast radius:* Avoids holding a code PR open 24+ hours or wasting a 24h burn-in if review requests code edits. *Forecloses:* Closing `#9` in a single PR.
- **Option B:** Hold this code PR open for 24+ wall-clock hours while running the 24-hour burn-in on the unreviewed branch binary, then commit the 24-hour report here and merge `Closes #9`.
  - *Cost:* 24+ hours of PR lockup and risk of repeating the 24-hour run after review feedback. *Blast radius:* Delays merging `hitl-soak` and blocks downstream M1b checks. *Forecloses:* Running the 24h burn-in on merged `main`.
- **Adopter seam:** Reviewers inspect and merge the harness cleanly before the 24-hour bench commitment; `#9` closes only when 24-hour measured evidence lands.

## Physical outcomes (`.agents/rules/safety-path.md`)

Compatible with `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` §5. `firmware/bbpilot/src/main.rs:231` (`board.enforce_disarmed()`) remains untouched, keeping `PE6` high-Z and all 9 PWM channels at `0 V` LOW throughout every bench run. Host tests are `modelled`; bench runs are `measured` (naming the command and log/MCAP artifact).

| Case | Companion `hitl-soak` & trunk | Board `CommandMux` & physical actuators |
| --- | --- | --- |
| Warmup / Steady (`HoldPosition` `50 Hz`) | Locks `ClockSync`, confirms `Loaded` + `CompanionAutonomous`, monitors `250 Hz` tap | Holds disarmed `P3 CompanionAutonomous`; motors & `PE6` held disarmed |
| Scheduled blackout (`clear_command_mode()`, `500 ms`) | Stops `CompanionCommand` TX while `Ping`/`Pong` & `McuTelemetry` stay live; asserts bracketed MCU transition in `(200 ms, 200 ms + 4 * max_dt]` | Enters disarmed `P4 McuFailsafe` (`failsafe_count += 1`) on first `1 kHz` tick past `200 ms`; motors & `PE6` disarmed |
| Recovery / `RC Override ON` / Fault / `SIGINT` | Resumes `50 Hz` `HoldPosition` (`<= 500 ms` to `P3`); fails closed on `P1` override, reboot, error delta, lag, or early stop | Re-enters `P3` on resume, or holds `P1`/`P4` safely on override/stop; motors & `PE6` disarmed |

## Risks / Trade-offs

- **Linux scheduling jitter over 24h (`3.45M` pings):** Single `> 5 ms` `Ping` RTT spikes increment `rejected_clock_samples` without losing lock (`DEFAULT_MAX_SYNC_AGE_US = 1 s`); `passed()` fails on `clock_sync_losses > 0` while reporting `rejected_clock_samples` and `max_rtt_us`.
- **Tap backpressure (`4096` events ≈ `10 s`):** Any `RecvError::Lagged` invalidates the transition bracket and fails `passed()`.

## Migration Plan

1. Resolve `OPEN-Q-1..3` and clear Task 1's proposal hold.
2. Implement `crates/bbnav/src/soak/hitl.rs`, wire `main.rs`/`soak.rs`/`lib.rs`, add host duplex tests + `cargo-mutants`, and merge `fault-soak` spec delta.
3. Deploy `HEAD` `bbpilot` + `bbnav` to bench, run Gate 1–3 + live qualification (or 24h burn-in if Option B is chosen), record measured report in `docs/hardware/bench-hitl-soak-m1b.md`, verify `task verify`, review, and archive. Rollback: `git revert` the squash commit.

## Open Questions

- **`OPEN-Q-1` (needs ruling):** Adopt Option A (`bbnav hitl-soak` on `CompanionTrunkHandle` + `TrunkTapEvent` with dead-producer blackouts and tight MCU-clock bracketing, zero wire/firmware changes)? **Recommended: Option A.**
- **`OPEN-Q-2` (needs ruling):** Adopt Option A (leave `bbwire` `F8` untouched in `#9`, assert `delta_crc_errors == 0` in healthy `hitl-soak`, document `F8` for manual wire-pull/SIGKILL Gate 3 checks)? **Recommended: Option A.**
- **`OPEN-Q-3` (needs ruling):** Adopt Option A (merge reviewed harness + short live bench qualification as `Addresses #9`, then run the 24-hour burn-in on merged `main` and close `#9` in a docs-only closeout PR) vs Option B (hold this PR open across the 24-hour burn-in)? **Recommended: Option A.** *(Side note: let us know if you also want a live Gate 4 `bbops` M4.5 check bundled with Gates 1–3 or kept separate.)*
