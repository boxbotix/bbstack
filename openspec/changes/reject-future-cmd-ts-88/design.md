# Design: Reject future-stamped and pre-handshake companion commands on MCU

## Context

Inventory opened this session (`origin/main` at `c49efd1`):

- `crates/bbcore/src/mux.rs:27-29,840-843`: `is_fresh` and `StampedCompanionCmd::is_source_fresh` require `now_us >= stamp_us` (`checked_sub`), so a timestamp slightly above `rx_us` needs clamping if accepted.
- `crates/bbcore/src/mux.rs:1358-1403`: `CommandMux::update_companion_command(rx_us, cmd)` computes `let producer_ts = cmd.producer_mcu_us.min(rx_us)` (`:1361`) and stores `last_companion_rx_us`, `last_companion_heartbeat_us`, `seen_companion_disarm`, `companion_launch_since_us`, and `last_companion_cmd`. `:1851-1868` tests the old clamp (`producer_mcu_us: u64::MAX` at `rx_us = 3_000_000` enters `CompanionAutonomous`).
- `crates/bbcore/src/mux.rs:1154-1181`: `CommandMux::request_network_arm(rx_us, req)` evaluates `is_fresh(eval_now_us, req.timestamp_us.min(rx_us), COMPANION_TIMEOUT_US)` (`:1177`), clamping arbitrarily future `timestamp_us` to `rx_us`. (Wire frame deferred to `#90`, M4.)
- `crates/bbwire/src/clock_sync.rs:11,16,20,235-249`: `ClockSync::companion_to_mcu_lower_bound_us` uses `CLOCK_DRIFT_GUARD_US = 25`, `MAX_CLOCK_SKEW_PPM = 100`, `DEFAULT_MAX_SYNC_AGE_US = 1_000_000`; under monotonic clocks within `±100 ppm`, `producer_mcu_us <= rx_us` always holds (`raw_translated <= T_mcu(staged) - d_rev - 25 < rx_us` and `t3 <= T_mcu(t4) <= rx_us`).
- `crates/bbnav/src/sitl.rs:407-425`: SITL `tick(t)` delivers chunks arriving in `[t, t + 999]` stamped with `rx_us = t` (up to `999 us` discrete tick quantization).
- `crates/bbnav/src/trunk.rs:3403`: existing reboot test uses `cmd.producer_mcu_us > cmd_rx_us.saturating_add(10_000)` as its bad-command oracle.
- `crates/bbwire/src/trunk.rs:254,289-293,305-316,460-488`: `McuTrunkEndpoint` initializes `peer_hello: None` and `last_cmd_seq: None` at boot and `reset()` (`:305-308`), accepts `CompanionFrame::Command` at `:460-474` without requiring `peer_hello.is_some()`, and `reseed_session_nonce` (`:312-316`) clears `last_cmd_seq` but leaves `peer_hello` set.
- `crates/bbnav/src/trunk.rs:496-516,799-801,832-834,844-854,1489-1491,1546-1560`: `CompanionTrunkCore` clears `last_hello_tx_companion_us = None` on changed `McuFrame::Hello.session_nonce` (`:851`), triggering immediate `Hello` TX on the next ping tick (`:1489-1491`), but `invalidate_clock_session()` (`:505-516`, called on uptime regression `:800,:833` and stale `:560`) does not clear `last_hello_tx_companion_us`.
- `crates/bbsim/src/reflex_node.rs:170-176`, `firmware/bbpilot/src/trunk.rs:148-166`, `firmware/bbpilot/src/bsp/ark_h7.rs:1425-1427`, `firmware/bbpilot/src/main.rs:228-231`: MCU UART7 RX stamps `rx_mcu_us = Instant::now().as_micros()`, feeds `McuTrunkEndpoint`, forwards `step.latest_command` to `CommandMux::update_companion_command`; firmware forces `board.enforce_disarmed()` today.
- Standing rulings (`#31`, `#32`, `#41`, `docs/ARCHITECTURE.md:99-106`): none contradicted; strengthens `#31` network-arm preconditions.

## Goals / Non-Goals

- **Goals:** Reject commands and network-arm requests stamped beyond tolerance past `rx_us`; reject pre-`Hello` `CompanionFrame::Command` frames on a fresh MCU session; re-send companion `Hello` promptly after session invalidation; check in the failing-first `#88` reset probe and literal-time tests; specify tolerance and rejection in `crsf-mux` and `wire-link`.
- **Non-Goals:** Bumping `WIRE_PROTOCOL_VERSION` (e.g., echoing MCU `session_nonce` inside `HelloFrame`/`CompanionCommand`); implementing `#90` arm-request wire framing; measuring STM32H743 UART7 CTS line behavior during reset on bench hardware (`#56`).

## Decisions

### Decision 1: Defense layers against wrong-clock and pre-reset commands (`#88` Options 1–3)

- **Option A — Bounded future-timestamp tolerance in `CommandMux` only (`#88` Option 1).**
  - *Cost:* Small (`crates/bbcore/src/mux.rs` + tests + `crsf-mux` spec). Zero edits to `McuTrunkEndpoint` callers/tests.
  - *Blast radius:* Closes `update_companion_command` and `request_network_arm` for any future timestamp `> rx_us + tolerance`.
  - *Forecloses:* Catching pre-reset commands from a short-lived MCU session whose pre-reset `producer_mcu_us <= rx_us + tolerance`.
- **Option B — Gate `CompanionFrame::Command` on companion `Hello` in `McuTrunkEndpoint` only (`#88` Option 2).**
  - *Cost:* Medium (`bbwire/src/trunk.rs`, `bbnav/src/trunk.rs`, plus host tests feeding `Command` without `Hello`).
  - *Blast radius:* Drops pre-handshake commands after boot/reset; leaves `CommandMux` `.min(rx_us)` clamps intact.
  - *Forecloses:* Rejecting mid-session wrong-clock timestamps, `request_network_arm` future timestamps, or a pre-reset `Command` queued behind a periodic `1 Hz` companion `Hello`; fails `#88` acceptance criterion 1.
- **Option C (Recommended) — Both: bounded tolerance in `CommandMux` and companion-`Hello` gate in `McuTrunkEndpoint` (`#88` Option 3).**
  - *Cost:* Moderate (`mux.rs`, `bbwire/src/trunk.rs`, `bbnav/src/trunk.rs`, host test updates, two specs); no wire schema bump.
  - *Blast radius:* `CommandMux` rejects future timestamps past tolerance in both `update_companion_command` and `request_network_arm`; `McuTrunkEndpoint` drops `CompanionFrame::Command` while `peer_hello.is_none()` (counting `pre_hello_commands` without touching `last_cmd_seq`, `latest_command`, `latest_transport_rx_mcu_us`, or `rx_frames_ok`, while still accepting `Ping` and `Hello`), and clears `peer_hello` in `reseed_session_nonce`; `CompanionTrunkCore::invalidate_clock_session` clears `last_hello_tx_companion_us = None` so uptime-regression/stale recoveries re-handshake within one ping interval (`25 ms`).
  - *Forecloses:* Accepting command-only wire streams without a companion `Hello` handshake.
- **Adopter seam:** Every direct caller of `McuTrunkEndpoint::ingest_rx_bytes` or `VirtualReflexNode::feed_companion_bytes` (including host tests/harnesses) must send one `CompanionFrame::Hello` after boot/`reset()`/`reseed_session_nonce()` before commands surface to `CommandMux`; doing nothing causes commands to drop silently (`pre_hello_commands` increments) and `CommandMux` stays in `McuFailsafe`. Production `bbnav` (`spawn_companion_trunk_io`, `soak`, `soak::fault`, `sitl`) already sends `Hello` at startup and on session reset.

### Decision 2: Value of `COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US`

- **Option A — `0 us` (strict causality, no clamp).**
  - *Cost:* Requires refactoring `bbnav::sitl` (`sitl.rs:407-425`) `1 ms` tick-slot receive timestamping.
  - *Blast radius:* Leaves zero margin for oscillator drift exceeding `100 ppm` or tick quantization, risking spurious failsafes.
  - *Forecloses:* Tolerating benign sub-millisecond quantization/skew without failsafe disruption.
- **Option B (Recommended) — `2_000 us` (`2 ms`).**
  - *Cost:* One `pub const COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US: u64 = 2_000` in `bbcore::mux`.
  - *Blast radius:* Covers `bbnav::sitl`'s `999 us` discrete tick quantization with `> 1 ms` headroom and `20x` crystal-spec overshoot (`2_000 ppm` over `1 s` sync age) while remaining `2.5x` tighter than `DEFAULT_MAX_RTT_US` (`5_000 us`), `5x` tighter than `bbnav/src/trunk.rs:3403` (`10_000 us`), and `1%` of `COMPANION_TIMEOUT_US` (`200_000 us`).
  - *Forecloses:* Accepting midpoint-only (non-lower-bound) clock translation under `5 ms` asymmetric RTT (`+2_500 us`).
- **Option C — `10_000 us` (`10 ms`, matching `bbnav/src/trunk.rs:3403`).**
  - *Cost:* Same as Option B.
  - *Blast radius:* `5x` wider clamp window (`5%` of `COMPANION_TIMEOUT_US`); silently clamps wrong offsets up to `+10 ms` fast.
  - *Forecloses:* Tight `2 ms` rejection of clock-offset drift.
- **Adopter seam:** Callers passing `producer_mcu_us` / `NetworkArmRequest.timestamp_us` from `ClockSync::companion_to_mcu_lower_bound_us` stay `<= rx_us` on hardware and `<= rx_us + 999 us` in SITL; doing nothing works seamlessly. Direct test callers passing arbitrary `producer_mcu_us > rx_us + 2_000` (e.g., `mux.rs:1856`) now see rejection instead of clamping.

### Decision 3: `CommandMux::update_companion_command` handling on rejected future timestamp

- **Option A (Recommended) — Drop/ignore the rejected frame (leave prior valid companion state untouched).**
  - *Cost:* Minimal: expire stale launch sources at `eval_now_us`, reconcile launch state, and return early without mutating `last_companion_rx_us`, `last_companion_heartbeat_us`, `last_companion_cmd`, `seen_companion_disarm`, or `companion_launch_since_us`.
  - *Blast radius:* On reset (no prior command), stays in `McuFailsafe` immediately. Mid-session, a single bad frame does not refresh liveness; sustained bad frames age out the prior command by `200 ms` into domain failsafe (`Disarm` on ground; `LevelDescent`/`SurfaceBrake`/`ZeroThrust` after launch) unless RC override is active. Matches replayed/corrupted frame handling and avoids turning a transient fault into an immediate safety action.
  - *Forecloses:* Zero-latency mid-flight abort on a single future-stamped frame.
- **Option B — Clear companion state and force immediate `McuFailsafe` on the next `step`.**
  - *Cost:* Small (`mux.rs` clears `last_companion_*` on rejection).
  - *Blast radius:* Turns any single transient skew spike exceeding tolerance into an immediate mid-flight failsafe.
  - *Forecloses:* Graceful `200 ms` ride-through of a one-frame clock hiccup.
- **Adopter seam:** Callers see no new return type on `update_companion_command`; `request_network_arm` continues returning `Err(NetworkArmReject::ReplayOrStaleRequest)`.

## Risks / Trade-offs

- **Joint buffered periodic `Hello` + low-uptime pre-reset `Command`:** If a `1 Hz` companion `Hello` is queued in the OS tty buffer ahead of a pre-reset `Command` *and* the MCU ran `<= rx_us + 2_000 us` before resetting, the `Hello` opens the endpoint gate and the low-uptime stamp lies within tolerance. Closing that joint case requires echoing the MCU's `session_nonce` on the wire (a wire schema bump; out of scope here, note `#89` plans a schema bump next).
- **Hardware CTS unverified:** UART7 CTS state during STM32H743 reset is unmeasured (`#56`); all outcomes here are `modelled` or `compile-checked`.

## Migration Plan

1. Obtain approval on this proposal/design digest (`ateam state spec-queue`) and clear Task 1's hold.
2. Add the failing-first `#88` reset probe, implement Decisions 1–3, update host tests omitting `Hello` and `mux.rs:1851-1868`, run `cargo mutants` on changed functions and full `task verify`.
3. Complete cross-provider review, archive `reject-future-cmd-ts-88`, and squash-merge. Rollback: plain `git revert` (wire v3 unchanged).

## Open Questions

- **Owner ruling required (Decision 1 — defense layers):** Approve Option C (both bounded `CommandMux` tolerance and `McuTrunkEndpoint` companion-`Hello` gate)? **Recommended answer:** Yes (Option C).
- **Owner ruling required (Decision 2 — future-timestamp tolerance):** Approve Option B (`COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US = 2_000 us`)? **Recommended answer:** Yes (`2_000 us`).
- **Owner ruling required (Decision 3 — mid-session rejection behavior):** Approve Option A (drop/ignore rejected future-stamped frame, letting prior valid state age out naturally)? **Recommended answer:** Yes (Option A).
