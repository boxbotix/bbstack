# Proposal: Reject future-stamped and pre-handshake companion commands on MCU

Track: `design` (alters authority, liveness, and arming-gate behaviour in safety-path files `crates/bbcore/src/mux.rs`, `crates/bbwire/src/trunk.rs`, and `crates/bbnav/src/trunk.rs`, and modifies two capabilities: `crsf-mux`, `wire-link`)
Addresses: #88
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the flight controller reboots and a stale command left over from before the reset arrives before the companion completes a new startup handshake, or arrives stamped further ahead of receive time than the allowed margin:** the flight controller drops the command instead of treating it as fresh. A reset vehicle stays in standalone failsafe (disarmed, all actuators off) rather than entering companion-guided control; an already-running vehicle does not refresh companion liveness, and if valid commands do not arrive within a fifth of a second it enters its domain failsafe (level descent on a quadcopter, braking on a rover, zero thrust on a boat, or immediate disarm on the ground) unless direct radio override is active.
- **When a companion command or remote arming request carries a timestamp slightly ahead of the flight controller's receive clock:** timestamps up to two milliseconds ahead are clamped to receive time so minor clock skew and simulator tick quantization do not interrupt control, while anything more than two milliseconds ahead is rejected (remote arming refused; vehicle stays disarmed or falls back to failsafe if valid commands stop).
- **When an already-running vehicle receives a single command stamped past the allowed future margin:** the flight controller ignores that frame and lets the previous valid command age out over a fifth of a second rather than tripping an immediate mid-flight failsafe, so a transient clock hiccup does not cut off companion control while a persistent clock error still triggers failsafe within a fifth of a second.

## Why

Audit finding F5 (#81, #88) showed that `CommandMux::update_companion_command` (`crates/bbcore/src/mux.rs:1358-1370`) and `CommandMux::request_network_arm` (`crates/bbcore/src/mux.rs:1174-1181`) unconditionally compute `.min(rx_us)`. Any arbitrarily large future timestamp—such as a pre-reset command stamped with pre-reboot MCU uptime arriving after a warm reset—is silently clamped to `rx_us` and treated as freshly produced. Separately, `McuTrunkEndpoint::ingest_rx_bytes` (`crates/bbwire/src/trunk.rs:460-474`) accepts `CompanionFrame::Command` before any companion `HelloFrame` arrives on the current MCU session, leaving even low-uptime pre-reset commands open to acceptance. Today `firmware/bbpilot/src/main.rs:228-231` enforces disarmed outputs, so all evidence in this change is `modelled` or `compile-checked`.

## What Changes

- `crates/bbcore/src/mux.rs` & `crates/bbcore/src/lib.rs`: define and re-export `COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US = 2_000` (`2 ms`). Reject `update_companion_command` inputs with `producer_mcu_us > rx_us.saturating_add(COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US)` without mutating companion liveness, command state, `seen_companion_disarm`, or launch demand (clamping only within `[rx_us, rx_us + 2_000]`). Apply the same bound in `request_network_arm`, returning `Err(NetworkArmReject::ReplayOrStaleRequest)` beyond tolerance.
- `crates/bbwire/src/trunk.rs`: gate `CompanionFrame::Command` in `McuTrunkEndpoint::ingest_rx_bytes` until `peer_hello.is_some()`, clear `peer_hello` in `reseed_session_nonce`, and track dropped pre-`Hello` commands (`pre_hello_commands` on `McuTrunkEndpoint` and `TrunkRxStep`).
- `crates/bbnav/src/trunk.rs`: clear `last_hello_tx_companion_us` in `CompanionTrunkCore::invalidate_clock_session` so uptime-regression and stale recoveries immediately re-send companion `Hello`.
- Tests & specs: add the failing-first #88 reset probe (`producer_mcu_us = 601_059_724` vs `rx_us = 150_000`), literal-time tolerance boundary tests for `update_companion_command` and `request_network_arm`, pre-`Hello` endpoint tests, and update `openspec/specs/{crsf-mux,wire-link}/spec.md` and direct-`McuTrunkEndpoint` host tests that omit `Hello`.

Out of scope: wire v3 schema changes (no `WIRE_PROTOCOL_VERSION` bump), companion arm-request wire framing (`#90`), and physical UART7 CTS-during-reset hardware capture (`#56`).

## Capabilities

- Modified capabilities: `crsf-mux` (bounded future-timestamp tolerance and rejection on `CommandMux`), `wire-link` (MCU pre-`Hello` command gate and companion session-invalidation `Hello` re-send).

## Impact

- Modified files: `crates/bbcore/src/mux.rs`, `crates/bbcore/src/lib.rs`, `crates/bbwire/src/trunk.rs`, `crates/bbnav/src/trunk.rs`, `crates/bbsim/src/reflex_node.rs`, `openspec/specs/crsf-mux/spec.md`, `openspec/specs/wire-link/spec.md`.
- Gate files touched: none.
