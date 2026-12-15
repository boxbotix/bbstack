# Proposal: Timestamp accepted trunk commands after the bounded write

Track: `design` (alters command tap timestamping in safety-path file `crates/bbnav/src/trunk.rs` per `.agents/rules/safety-path.md` and changes the `pub fn CompanionTrunkCore::note_command_sent` signature)
Addresses: #112
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:10f1d2893bd1

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an outbound command waits for serial flow control or buffer space before the local writer accepts it:** the flight recorder stamps the command's send time when the write completes rather than before encoding, while keeping the original command timestamp on the wire unchanged, so bench recordings reflect actual send delay; failed or timed-out writes remain excluded, and wire freshness, authority selection, and physical vehicle behavior do not change (firmware keeps outputs disarmed).
- **When clock synchronization lapses or resets between encoding a command and local write completion (or a startup command maps before the companion clock epoch):** the flight recorder maps the command's recorded production time using the clock offset in force when the command was encoded whenever the mapped timestamp fits unsigned nanoseconds, and otherwise falls back to the write-completion time while still retaining the raw producer timestamp and clock offset in the payload; wire freshness and physical vehicle behavior do not change.

## Why

In `crates/bbnav/src/trunk.rs:1640-1681`, the writer captures `now_us = elapsed_us(boot)` before encoding, stores `(now_companion_us, cmd)` in `pending_tap_command` (`trunk.rs:762`), awaits the bounded serial write (`write_frame_bounded`, default timeout `50 ms`), and in `WriteOutcome::Delivered` calls `note_command_sent()` (`trunk.rs:767-776`), which publishes `TrunkTapEvent::CommandSent` with that pre-write timestamp. `mcap_log.rs:424` writes `tx_companion_us` as `/companion/command` `log_time`.

A successful write delayed by CTS or kernel buffer space can therefore be logged tens of milliseconds before the local writer accepted the frame, understating send latency in bench `.mcap` recordings even though `openspec/specs/telemetry-mcap/spec.md:22` defines `log_time` at send. In addition, reading `self.locked_clock_offset_us()` at `note_command_sent` (`trunk.rs:772`) instead of capturing the encode-time lock offset can lose the producer timestamp mapping (`publish_time` falling back to `log_time`) if clock sync expires during a delayed write.

## What Changes

- Change `CompanionTrunkCore::note_command_sent(&mut self)` to `note_command_sent(&mut self, sent_companion_us: u64)` (matching `note_hello_sent`), replace `pending_tap_command`'s stored pre-write timestamp with the encode-time `ClockSync` offset (`Option<(CompanionCommand, Option<i64>)>`), and keep the existing pending-slot lifecycle unchanged.
- In `spawn_companion_trunk_io_with_tx_discard`'s `WriteOutcome::Delivered` branch (`trunk.rs:1675-1681`), sample `let sent_us = elapsed_us(boot);` immediately on `WriteOutcome::Delivered`, before reacquiring the core lock, and pass `sent_us` to `note_command_sent(sent_us)`. Keep `encode_command_staged` wire fields (`producer_mcu_us`, `source_age_us`) untouched.
- Update in-workspace `note_command_sent` callers (`soak.rs`, `soak/fault.rs`, `mavlink.rs`, `trunk.rs` tests, `tests/closed_loop.rs`) and `mcap_log.rs:8-10` doc comment.
- Add unit tests in `crates/bbnav/src/trunk.rs` and an independent-oracle delayed-writer integration test in `crates/bbnav/tests/telemetry_mcap.rs` verifying `log_time` falls within the observed completion window, `producer_mcu_us` and `clock_offset_us` stay intact, `publish_time` maps representable commands to the original producer timestamp and falls back to `log_time` for pre-epoch startup commands, and timed-out writes are excluded.
- Clarify `/companion/command` `log_time`/`publish_time` semantics (including the unsigned-nanosecond representability condition) and add the delayed-write scenario in `openspec/specs/telemetry-mcap/spec.md`.

Out of scope: modifying `CompanionCommand` wire framing, MCU freshness/failsafe thresholds, `write_frame_bounded` timeout or `tcdrain` behavior, or `bbpilot` firmware.

## Impact

- `crates/bbnav/src/{trunk.rs,mcap_log.rs,soak.rs,soak/fault.rs,mavlink.rs}`, `crates/bbnav/tests/{telemetry_mcap.rs,closed_loop.rs}`, `openspec/specs/telemetry-mcap/spec.md`. No gate files touched.
