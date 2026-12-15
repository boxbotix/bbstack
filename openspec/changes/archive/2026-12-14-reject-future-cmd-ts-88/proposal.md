# Proposal: Reject future-stamped and prior-session companion commands on MCU

Track: `design` (alters authority, liveness, and arming-gate behaviour in safety-path files `crates/bbcore/src/mux.rs`, `crates/bbwire/src/trunk.rs`, and `crates/bbnav/src/trunk.rs`, and modifies two capabilities: `crsf-mux`, `wire-link`)
Addresses: #88
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:bbe47f0db823

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the flight controller reboots and a stale command left over from before the reset arrives, even if preceded by an old periodic handshake or carrying a timestamp earlier than the new receive clock:** the wire protocol upgrades so every command echoes the flight controller's current boot-session identifier, and the flight controller drops any command from an older boot session without advancing sequence state or refreshing companion liveness. A reset vehicle stays in standalone failsafe (disarmed, all actuators off) until the companion receives the new boot session and sends a fresh command. The alternative keeps the current wire protocol and discloses—with a milestone-placed follow-up issue—that a pre-reset command whose timestamp happens to fall within two milliseconds of the new receive clock is not blocked until the next wire upgrade.
- **When a companion command or remote arming request carries a timestamp slightly ahead of the flight controller's receive clock:** timestamps up to two milliseconds ahead are clamped to receive time so minor clock skew and simulator tick rounding do not interrupt control, while anything more than two milliseconds ahead is rejected (remote arming refused; vehicle stays disarmed or falls back to failsafe if valid commands stop).
- **When an already-running vehicle receives a single command stamped past the allowed future margin:** the flight controller ignores that frame and lets the previous valid command age out over a fifth of a second rather than tripping an immediate mid-flight failsafe, so a transient clock hiccup does not cut off companion control while a persistent clock error still triggers failsafe (level descent on a quadcopter, braking on a rover, zero thrust on a boat, or disarm on the ground) within a fifth of a second unless direct radio override is active.

## Why

Audit finding F5 (#81, #88) showed that `CommandMux::update_companion_command` (`crates/bbcore/src/mux.rs:1358-1370`) and `CommandMux::request_network_arm` (`crates/bbcore/src/mux.rs:1174-1181`) unconditionally compute `.min(rx_us)`, clamping arbitrarily future timestamps (such as pre-reset MCU uptime after a warm reset) to fresh receive time. The design-question judge ruling (`PR #143#issuecomment-7714677041`) approved the `2_000 us` local mux bound (Decision 2 B) and mid-session drop/ignore behavior (Decision 3 A), and rejected a `Hello`-presence gate (Decision 1 C) because pre-#88 wire schemas (`crates/bbwire/src/lib.rs:117-212`) carry no MCU session token: a queued old periodic `Hello` followed by a pre-reset command with `producer_mcu_us <= rx_us + 2_000` (e.g., `149_000 us` at `rx_us = 150_000 us`) passes both checks. The owner approved Option A (echo the flight-controller session token on the wire) at `sha256:9262daf7b9a4`; because `#89` (`PR #144`, `0740b69`) merged Wire v4 (`WIRE_PROTOCOL_VERSION = 4`) to `main` first, `#88` now bumps `WIRE_PROTOCOL_VERSION` from `4 -> 5` (Wire v5). Today `firmware/bbpilot/src/main.rs:228-231` forces disarmed outputs, so all evidence here is `modelled` or `compile-checked`.

## What Changes

- `crates/bbcore/src/mux.rs` (ruled): define module-local `const COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US: u64 = 2_000` (no public re-export). Clamp only within `[rx_us, rx_us.saturating_add(2_000)]`; reject `> rx_us.saturating_add(2_000)` in `update_companion_command` (dropping without updating heartbeat, command, `seen_companion_disarm`, or launch demand) and in `request_network_arm` (returning `Err(NetworkArmReject::ReplayOrStaleRequest)`).
- `crates/bbwire/src/{lib.rs,trunk.rs}` & `crates/bbnav/src/trunk.rs` (Owner-chosen Option A, reconciled onto merged `#89` Wire v4): bump `WIRE_PROTOCOL_VERSION` (`4 -> 5`), add `mcu_session_nonce: u32` to `CompanionCommand`, clear `peer_hello` on `CompanionTrunkCore::invalidate_clock_session` (retaining `last_boot_hello` so `#89`'s cross-`Stale` boot-change detection still fires on a changed MCU `Hello`), gate command encoding on `peer_hello` to stamp `mcu_session_nonce`, and require `cmd.mcu_session_nonce == self.session_nonce` in `McuTrunkEndpoint::ingest_rx_bytes` (rejecting mismatches without advancing `last_cmd_seq`, refreshing liveness, or counting valid frames; dropping the rejected `Hello`-presence gate and counters).
- Tests & specs: add the failing-first `#88` probe (`601_059_724` vs `150_000`), the old-`Hello` + `149_000 us`-at-`150_000 us` rejection test, post-reset recovery, literal-time `mux.rs` tests, and update `openspec/specs/{crsf-mux,wire-link}/spec.md`.

Out of scope: companion arm-request wire framing (`#90`) and physical UART7 CTS-during-reset hardware capture (`#56`).

## Capabilities

- Modified capabilities: `crsf-mux` (bounded `2_000 us` future-timestamp rejection on `CommandMux`), `wire-link` (current-MCU-session command binding via Wire v5 `mcu_session_nonce`).

## Impact

- Modified files (Option A): `crates/bbcore/src/mux.rs`, `crates/bbwire/src/{lib.rs,trunk.rs}`, `crates/bbnav/src/trunk.rs`, `crates/bbsim/src/reflex_node.rs` (plus workspace test fixtures initializing `CompanionCommand`), `openspec/specs/{crsf-mux,wire-link}/spec.md`.
- Gate files touched: none.
