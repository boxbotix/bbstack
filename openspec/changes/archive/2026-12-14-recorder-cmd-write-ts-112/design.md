# Design: Timestamp accepted trunk commands after the bounded write

## Context

- `crates/bbnav/src/trunk.rs:323-342,381-383`: `TrunkTapEvent::CommandSent { tx_companion_us, clock_offset_us, command }` is buffered in `CompanionTrunkCore::pending_tap_command: Option<(u64, CompanionCommand)>` (`:382`) when `tap.is_some()`.
- `crates/bbnav/src/trunk.rs:591-594`: `note_hello_sent(&mut self, sent_companion_us: u64)` already takes a completion timestamp parameter.
- `crates/bbnav/src/trunk.rs:704-776`: `encode_command_staged` computes conservative `producer_mcu_us` from `staged_at_companion_us` (`:725-730`, requiring locked `ClockSync`), encodes `CompanionCommand`, and stores `(now_companion_us, cmd)` in `pending_tap_command` (`:762`). `note_command_sent(&mut self)` (`:767-776`) publishes `CommandSent` with that earlier `tx_companion_us` and `self.locked_clock_offset_us()` (`:772`).
- `crates/bbnav/src/trunk.rs:1633-1735`: the single writer task captures `now_us = elapsed_us(boot)` (`:1640`), encodes via `encode_command_staged` (`:1650`), awaits `write_frame_bounded` (`:1663-1673`, default `50 ms` timeout), and on `WriteOutcome::Delivered` calls `note_command_sent()` (`:1675-1681`) without re-sampling `elapsed_us(boot)`; non-delivered outcomes (`StalePurge`, `TimedOut`, `FatalIo`, `Shutdown`, `:1682-1719`) skip `note_command_sent()`. Post-tick `Health` is stamped afterwards (`:1731-1733`).
- `crates/bbnav/src/mcap_log.rs:8-13,413-422,453-469`: `encode_tap_event` converts `tx_companion_us` to `/companion/command` `log_time_ns` (`:458`) and maps `command.producer_mcu_us` via `mcu_us_to_companion_ns` (`:413-422`), falling back to `log_time_ns` when `clock_offset_us` is `None` or the mapped value does not fit unsigned nanoseconds (`< 0` for pre-epoch startup commands or overflow), while keeping raw `producer_mcu_us` and `clock_offset_us` in the JSON record.
- Workspace callers of `note_command_sent()`: `crates/bbnav/src/trunk.rs:1680,2559,4436,4517`, `crates/bbnav/src/soak.rs:416`, `crates/bbnav/src/soak/fault.rs:263,392,412,436,461`, `crates/bbnav/src/mavlink.rs:6404`, and `crates/bbnav/tests/closed_loop.rs:112`.
- `firmware/bbpilot/src/main.rs:231`: MCU reflex loop holds physical outputs disarmed (`board.enforce_disarmed()`).
- `git log -S`: `note_command_sent` was introduced in `8547b08` (#7/#26); `pending_tap_command` was added in `507ed95` (#25/#93). Neither symbol is dead; only the pre-write `u64` inside `pending_tap_command` is replaced.

## Goals / Non-Goals

- **Goals:** Stamp `TrunkTapEvent::CommandSent.tx_companion_us` at local write completion in `WriteOutcome::Delivered`; preserve the wire `CompanionCommand.producer_mcu_us` and its encode-time `ClockSync` offset mapping in `publish_time`; keep failed/timed-out writes excluded; prove completion-window accuracy with an independent delayed-writer oracle.
- **Non-Goals:** Changing `CompanionCommand` wire encoding or freshness bounds, adding `tcdrain`/OS-buffer flush waiting to `write_frame_bounded`, altering `Health`/`Telemetry` tap stamping, or touching `bbpilot` firmware.

## Decisions

### Decision 1: Accept `sent_companion_us: u64` in `note_command_sent` and stamp in `WriteOutcome::Delivered`

- **Option A (Adopted, per judge ruling `PR #149#issuecomment-7716841272`):** Use the single `note_command_sent(&mut self, sent_companion_us: u64)` API (symmetric with `note_hello_sent` at `trunk.rs:591`). Sample `elapsed_us(boot)` immediately on `WriteOutcome::Delivered` (`trunk.rs:1675-1681`), before reacquiring the core lock. Pass that value as the command's `tx_companion_us`. Keep the existing pending-slot lifecycle and wire fields (`producer_mcu_us`, `source_age_us`) unchanged (no entry-time `pending_tap_command = None` clear, because the single writer must successfully encode again before any delivery can call `note_command_sent`). Because only the single writer task emits `CommandSent` using monotonic `Instant`, `/companion/command` `log_time` stays non-decreasing and `<=` the subsequent post-tick `Health` stamp (`trunk.rs:1731`).
  - *Cost:* Small (~15 lines in `trunk.rs`, plus 10 in-workspace test/soak call sites updated to pass their existing companion timestamp).
  - *Blast radius:* Breaking signature change on `pub fn CompanionTrunkCore::note_command_sent` (all callers are inside `crates/bbnav`); prevents any caller from silently logging a pre-write timestamp.
  - *Forecloses:* Calling `note_command_sent()` without supplying a completion timestamp.
- **Option B:** Keep `pub fn note_command_sent(&mut self)` stamping the pre-write `now_companion_us` and add a new `pub fn note_command_sent_at(&mut self, sent_companion_us: u64)` used by the async writer.
  - *Cost:* Zero call-site edits in soak/tests; duplicates delivery-accounting API surface.
  - *Blast radius:* Leaves a public trap method that records pre-write timestamps whenever a caller uses it after a delayed write, breaking symmetry with `note_hello_sent`.
  - *Forecloses:* Compile-time enforcement that every command-delivery notification supplies its write-completion timestamp.
- **Adopter seam:** Every direct caller of `CompanionTrunkCore::note_command_sent(sent_companion_us)` must pass the companion monotonic microsecond timestamp observed when the wire write completed; callers that do nothing fail to compile instead of silently recording stale send timestamps.

### Decision 2: Capture the encode-time `ClockSync` offset in `pending_tap_command`

- **Option A (Adopted, per judge ruling `PR #149#issuecomment-7716841272`):** Store `pending_tap_command: Option<(CompanionCommand, Option<i64>)>` capturing `self.locked_clock_offset_us()` at `encode_command_staged` (`trunk.rs:762`, always `Some(_)` when encoding succeeds because `:725-730` requires locked `ClockSync`) and publish that offset in `TrunkTapEvent::CommandSent` (`trunk.rs:770-774`). Update `crates/bbnav/src/mcap_log.rs:8-10` doc comment accordingly.
  - *Cost:* Zero extra lines (replaces the pre-write `u64` slot with `Option<i64>`).
  - *Blast radius:* Keeps `publish_time` anchored to the original producer timestamp from the exact clock session that produced `command.producer_mcu_us`, even if `ClockSync` expires (`> DEFAULT_MAX_SYNC_AGE_US`) or resets during a delayed write.
  - *Forecloses:* Reporting a post-write `None` or post-reboot clock offset on a command encoded under an earlier lock.
- **Option B:** Keep reading `self.locked_clock_offset_us()` inside `note_command_sent` (`trunk.rs:772`).
  - *Cost:* Zero change to `clock_offset_us` path or `mcap_log.rs` comment.
  - *Blast radius:* If `ClockSync` expires or resets during a ≤50 ms delayed write, `clock_offset_us` becomes `None` (making `publish_time` fall back to `log_time` and erasing the recorded send delay) or maps the old `producer_mcu_us` through a new boot session's offset.
  - *Forecloses:* Guaranteed same-session `publish_time` mapping across lock-lapse boundaries.
- **Adopter seam:** `TrunkTapEvent::CommandSent` fields are unchanged; consumers (`mcap_log::encode_tap_event`, shared by MCAP recording and Foxglove live forwarding) continue deriving `log_time` from `tx_companion_us` and `publish_time` from `(command.producer_mcu_us, clock_offset_us)` via `mcu_us_to_companion_ns`, falling back to `log_time` when the mapped value does not fit unsigned nanoseconds while retaining raw `producer_mcu_us` and `clock_offset_us`.

## Risks / Trade-offs

- **Standing rulings:** Preserves `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` §5; wire command bytes, freshness bounds, authority selection, and physical outputs are untouched.
- **Evidence level:** Verification is `modelled` (unit tests, paused-time Tokio delayed-writer MCAP oracle, `cargo-mutants`) and `compile-checked` (`bsp-ark-h7`, `bsp-lucid-h7`). Live hardware CTS-stall latency remains `measured` bench follow-up.
- **Local write boundary and pre-epoch startup fallback:** `write_frame_bounded` completes when `AsyncWrite::write_all` hands bytes to the OS serial driver, not after hardware UART shift-out (`tcdrain`); this matches issue #112's acceptance ("local write completion") without blocking the async writer on hardware TX drain. For a valid pre-lock startup command whose backdated `producer_mcu_us` maps below zero on the companion clock, `publish_time` falls back to `log_time`, so `log_time - publish_time` is zero even though the payload retains raw `producer_mcu_us` and `clock_offset_us`.

## Migration Plan

1. Obtain approval at the `ateam state spec-queue` digest, clearing Task 1's hold.
2. Implement Decisions 1–2 in `crates/bbnav/src/trunk.rs`, update workspace callers and `mcap_log.rs` comment, add unit + delayed-writer integration tests and `cargo-mutants` checks, and merge the `telemetry-mcap` spec delta.
3. Pass `task verify`, complete cross-provider review, archive `recorder-cmd-write-ts-112`, and merge on coordinator release. Rollback: `git revert` the squash commit.

## Open Questions

Both open design questions were resolved by hold-my-beer judge ruling `PR #149#issuecomment-7716841272` (`codex` `gpt-6.3-astra` `medium`): Decision 1 adopted Option A with the entry-time `pending_tap_command = None` clear and its rejection-only test removed (sampling `elapsed_us(boot)` immediately on `WriteOutcome::Delivered` before reacquiring the core lock and keeping the existing pending-slot lifecycle and wire fields unchanged), and Decision 2 adopted Option A unchanged. Round-1 review (`PR #149#issuecomment-7719765210`) refined the `telemetry-mcap` spec delta, recorder clock comment, and delayed-writer test to document and cover the existing unsigned-nanosecond representability fallback for valid pre-lock startup commands. No open design questions remain; `Hold: OPEN-Q proposal awaits owner approval` is restored at the updated digest pending re-approval.
