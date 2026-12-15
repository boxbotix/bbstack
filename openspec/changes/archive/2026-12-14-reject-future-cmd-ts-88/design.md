# Design: Reject future-stamped and prior-session companion commands on MCU

## Context

Inventory opened this session (`origin/main` reconciled through `#89` at `0740b69`; judge ruling at `PR #143#issuecomment-7714677041`; owner approved Option A at `sha256:9262daf7b9a4`):

- `crates/bbcore/src/mux.rs:27-29,840-843`: `is_fresh` and `StampedCompanionCmd::is_source_fresh` require `now_us >= stamp_us` (`checked_sub`), so timestamps within tolerance above `rx_us` still clamp to `rx_us`.
- `crates/bbcore/src/mux.rs:1358-1403` & `:1154-1181`: `update_companion_command` (`:1361`) and `request_network_arm` (`:1177`) unconditionally clamp `.min(rx_us)`; `:1851-1868` tests the old `u64::MAX` clamp.
- `crates/bbwire/src/clock_sync.rs:11,16,20,235-249`: `companion_to_mcu_lower_bound_us` uses `CLOCK_DRIFT_GUARD_US = 25`, `MAX_CLOCK_SKEW_PPM = 100`, `DEFAULT_MAX_SYNC_AGE_US = 1_000_000`; under monotonic clocks within `±100 ppm`, `producer_mcu_us <= rx_us` holds on hardware. `crates/bbnav/src/sitl.rs:407-425` stamps chunks in `[t, t + 999]` with `rx_us = t` (`999 us` quantization).
- `crates/bbwire/src/lib.rs:64,117-212`: Wire v4 (`WIRE_PROTOCOL_VERSION = 4`, `0x1895_2364`, merged in `#89`) `CompanionFrame` has only `Command(CompanionCommand { seq, producer_mcu_us, source_age_us, mode })`, `Ping(PingFrame { ping_seq, t1_companion_tx_us })`, and `Hello(HelloFrame { wire_version, schema_hash, build_id, session_nonce })`. `HelloFrame.session_nonce` carries the **sender's** own nonce (`crates/bbnav/src/trunk.rs`), never the peer's. Wire v4 therefore has **no field** by which a companion frame can prove current-MCU-session membership.
- `firmware/bbpilot/src/bsp/ark_h7.rs:1754-1764`, `firmware/bbpilot/src/bsp/lucid_h7.rs:74-84`, `firmware/bbpilot/src/main.rs:153-166`, `crates/bbwire/src/trunk.rs:197-206,305-316`: on every MCU boot, firmware draws two hardware TRNG words (keeping UART7 trunk offline if RNG fails), mixes them with the 96-bit factory UID, timer ticks, and `param_generation` via `derive_boot_session_nonce` into a fresh non-zero `u32` `session_nonce` (and `McuTrunkEndpoint::reset()` increments monotonically skipping `0`), advertised in `McuFrame::Hello`. `CompanionTrunkCore` already caches it in `self.peer_hello` (`crates/bbnav/src/trunk.rs:853`).
- `crates/bbwire/src/trunk.rs:460-488` & `crates/bbnav/src/trunk.rs:505-516,844-854`: `McuTrunkEndpoint` tracks companion `Hello.session_nonce` changes (`:481`) to reset `last_cmd_seq`, and `CompanionTrunkCore` invalidates `ClockSync` on changed MCU `session_nonce` (`:848-852`), uptime regression (`:800,:833`), and stale (`:560`), but `invalidate_clock_session()` (`:505-516`) does not clear `peer_hello`.
- `firmware/bbpilot/src/main.rs:228-231`: firmware forces `board.enforce_disarmed()` today. Standing rulings `#31`, `#32`, `#41`, `docs/ARCHITECTURE.md:99-106`: none contradicted.

## Goals / Non-Goals

- **Goals:** Enforce the ruled `2_000 us` local future-timestamp bound and drop/ignore behavior in `CommandMux` (`update_companion_command` and `request_network_arm`); implement owner-chosen Option A for current-MCU-session reset protection via Wire v5 (`WIRE_PROTOCOL_VERSION = 5`, `mcu_session_nonce: u32` echo on `CompanionCommand`) on top of `#89`'s Wire v4.
- **Non-Goals:** Companion arm-request wire framing (`#90`, M4); bench UART7 CTS-during-reset hardware capture (`#56`); the rejected `Hello`-presence gate, `pre_hello_commands` counters, or blanket `Hello` pacing resets.

## Decisions

### Decision 1 (Owner-chosen: Option A — Wire v5 `mcu_session_nonce` echo): Current-MCU-session reset protection

Judge ruling (`#issuecomment-7714677041`) rejected the `Hello`-presence gate because pre-#88 wire schemas carry no MCU session token: a queued old periodic `Hello` followed by a pre-reset command with `producer_mcu_us <= rx_us + 2_000` (e.g., `149_000 us` at `rx_us = 150_000 us` after a short-lived MCU boot or buffered delay) passes both a `Hello`-presence check and the `2_000 us` bound. The owner chose Option A at `sha256:9262daf7b9a4`, and `#89` subsequently merged Wire v4 (`0x1895_2364`) to `main`, so `#88` upgrades Wire `4 -> 5`.

- **Option A (Chosen & Implemented) — Fix with Wire v5: echo `mcu_session_nonce: u32` in `CompanionCommand`.**
  - *Mechanism:* Bump `WIRE_PROTOCOL_VERSION` (`4 -> 5`, rejecting legacy v2/v3/v4 frames with `DecodeError::UnsupportedVersion(2|3|4)`) and add `mcu_session_nonce: u32` to `CompanionCommand` (`crates/bbwire/src/lib.rs`). Clear `self.peer_hello = None` inside `CompanionTrunkCore::invalidate_clock_session()` (`crates/bbnav/src/trunk.rs`) while retaining `self.last_boot_hello` so `#89`'s boot-session invalidation still triggers if a rebooted MCU sends a changed `Hello` after `Stale` or regressing telemetry; gate `encode_command_staged` on `self.peer_hello` being `Some(h)` and stamp `mcu_session_nonce = h.session_nonce`. In `McuTrunkEndpoint::ingest_rx_bytes` (`crates/bbwire/src/trunk.rs`), accept `CompanionFrame::Command` only when `cmd.mcu_session_nonce == self.session_nonce`, rejecting mismatches without advancing `last_cmd_seq`, refreshing liveness, or incrementing `rx_frames_ok` (keeping existing companion `Hello.session_nonce` change handling; no `Hello`-presence gate or extra counters).
  - *Cost:* Already implemented and reconciled with `#89` (`WIRE_PROTOCOL_VERSION = 5`, `WIRE_SCHEMA_HASH = 0xc61c_8db9`).
  - *Blast radius:* Wire-breaking change between `bbnav` and `bbpilot` (already enforced pre-deserialize by `WIRE_PROTOCOL_VERSION` + `WIRE_SCHEMA_HASH`; bench flashes both together). Fully satisfies `#88`'s reset criterion, rejecting old `Hello` + `149_000 us`-at-`150_000 us` and the `#88` probe.
  - *Forecloses:* Staying on Wire v4 for `#88`.
  - *Adopter seam:* Direct callers constructing `CompanionCommand` must supply `mcu_session_nonce` matching `McuTrunkEndpoint::session_nonce()` (default `1` on `McuTrunkEndpoint::new()`, fresh TRNG nonce after `reseed_session_nonce` / `reset()`); doing nothing fails to compile (`CompanionCommand` struct field) or drops mismatched commands silently into `McuFailsafe`.
- **Option B (Rejected by owner) — Disclose narrower Wire v4 guarantee + open milestone-placed follow-up issue.**
  - *Mechanism:* Keep Wire v4 unchanged; implement only Decisions 2 & 3 (`2_000 us` future-timestamp rejection in `CommandMux::update_companion_command` and `request_network_arm`, plus the `#88` probe test), narrow `#88`'s spec/guarantee to rejecting pre-reset commands with `producer_mcu_us > rx_us + 2_000 us`, and file an open follow-up issue placed in a milestone disclosing the `producer_mcu_us <= rx_us + 2_000 us` pre-reset window.
  - *Cost:* Smaller diff in `#88` (`crates/bbcore/src/mux.rs`, tests, and `crsf-mux` spec only), deferring session-nonce echo to a later wire bump.
  - *Blast radius:* Zero wire breakage in `#88`; leaves low-uptime / buffered pre-reset commands (`producer_mcu_us <= rx_us + 2_000 us`) able to hold `CompanionAutonomous` for up to `200 ms` on a disarmed reset MCU until the follow-up lands.
  - *Forecloses:* Closing the low-uptime pre-reset loophole inside `#88`.
  - *Adopter seam:* No wire or `McuTrunkEndpoint` caller changes; callers remain exposed to the disclosed `<= rx_us + 2_000 us` post-reset window until the follow-up lands.

### Decision 2 (Ruled: Option B — `2_000 us` local constant in `bbcore::mux`, `#issuecomment-7714677041`)

- Use one module-local `const COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US: u64 = 2_000` in `crates/bbcore/src/mux.rs` (no public re-export from `crates/bbcore/src/lib.rs`). Clamp only within `[rx_us, rx_us.saturating_add(2_000)]`; reject `>= rx_us + 2_001` with overflow-safe arithmetic while retaining normal freshness checks; `request_network_arm` returns `Err(NetworkArmReject::ReplayOrStaleRequest)` beyond bound. Covers `bbnav::sitl`'s `999 us` tick quantization without refactoring SITL timing; the remaining headroom is a policy margin, not measured hardware skew.

### Decision 3 (Ruled: Option A — drop/ignore rejected future-stamped frame, `#issuecomment-7714677041`)

- `update_companion_command` ignores rejected inputs (no heartbeat, command, `seen_companion_disarm`, or launch demand mutation). Normal `200_000 us` time-based expiry stands: a previously fresh command expires at `200_001 us` from its accepted stamp (ground disarms; post-launch quad descends level, rover brakes, boat cuts thrust unless RC overrides); a reset mux without valid input stays in failsafe.

## Risks / Trade-offs

- **Nonce uniqueness across boots (Option A):** Hardware `ark_h7`/`lucid_h7` boot entropy is TRNG-seeded (`2^32 - 1` space, fail-closed on RNG fault), but real-silicon uniqueness across warm resets is unmeasured on hardware (`#56`); host `reset()` increments monotonically.
- **Hardware CTS unverified:** UART7 CTS state during STM32H743 reset is unmeasured (`#56`); all evidence here is `modelled` or `compile-checked`.

## Migration Plan

1. Owner selected Option A at `sha256:9262daf7b9a4`; `#89` subsequently merged Wire v4 (`0740b69`), so re-approve the updated Wire v5 digest (via judge under Hold-my-beer) and clear Task 1.2.
2. Complete independent cross-provider review at the final head, archive `reject-future-cmd-ts-88`, and squash-merge. Rollback: `git revert`.

## Open Questions

None. Decisions 2 B and 3 A were ruled at `PR #143#issuecomment-7714677041`, and Decision 1 Option A was approved by the owner at `sha256:9262daf7b9a4`; this revision only reconciles the wire version number (`4 -> 5`, Wire v5) with `#89` on `main`.
