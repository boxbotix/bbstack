# Design: `bbnav-trunk-liveness-35`

Architect: gemini (gemini-4-carbon, low)

## Context
Live codebase inventory at `5ff165a` (plus `git log -S` confirming `encode_command_with_source` and `clear_command_mode` landed in `8547b08` with zero non-test callers of `clear_command_mode`):
- **Uncommanded startup `HoldPosition`**: `spawn_companion_trunk_io` initializes `watch::channel(Some(StagedCommand { mode: CompanionMode::HoldPosition, source_companion_us: 0 }))` (`crates/bbnav/src/trunk.rs:899-902`). Bare `bbnav trunk` (`crates/bbnav/src/main.rs:23-35`) immediately claims `CompanionAutonomous` (`crates/bbcore/src/mux.rs:1448-1452`) and satisfies `has_fresh_active_companion_command` (`crates/bbcore/src/mux.rs:1102-1121`) once `ClockSync` locks. By contrast, `MavlinkEdgeAdapter` already initializes `current_companion_mode: None` (`crates/bbnav/src/mavlink.rs:1608` per `#41`).
- **Stale setpoint re-stamping**: `writer_task` (`crates/bbnav/src/trunk.rs:1123-1180`) ticks every `20 ms` (`50 Hz`), reads `*writer_mode_rx.borrow()`, and calls `encode_command_with_source` (`crates/bbnav/src/trunk.rs:476-498`), which translates `source_companion_us` only for `TeleopVelocity` (`trunk.rs:477-494`) and stamps `estimated_mcu_us = now_mcu_us` for `AutonomousVelocity`, `HoldPosition`, and `Disarmed` (`trunk.rs:495-497`).
- **`Ping`/`Hello` sustaining dead teleop**: `CommandMux::step` checks `is_fresh(now_us, cmd.timestamp_us, COMPANION_TIMEOUT_US)` for `Autonomous` (`crates/bbcore/src/mux.rs:1448-1458`), so aged autonomous `timestamp_us` trips `McuFailsafe` even when `heartbeat_fresh == true`. However, for `Teleop` (`crates/bbcore/src/mux.rs:1423-1436`), aged `cmd.timestamp_us` (`> 300_000 us`) clamps velocity to zero (`deadman_active = true`) while staying in `CompanionTeleop` whenever `heartbeat_fresh == true`. Because `McuTrunkEndpoint` sets `latest_heartbeat_mcu_us` on `Ping` and `Hello` (`crates/bbwire/src/trunk.rs:447,473`) and `firmware/bbpilot/src/main.rs:121-123` feeds that to `mux.note_companion_heartbeat`, a dead teleop producer never reaches `McuFailsafe` while `bbnav::trunk` keeps sending `40 Hz` `Ping`s.
- **Standing rulings respected**: `#31` (`MuxCommand` authority sum + launch latch), `#32` (`RcPolicy` + pre-arm source gate), `#34` (`Hello` + `seq_is_newer`), `#36` (`bbpilot` fault/IWDG1), `#41` (`mavlink` starts `None`).

## Goals / Non-Goals
- **Goals**: (1) Emit zero `CompanionCommand` frames when no producer stages commands; (2) never re-stamp stale producer setpoints with `now_mcu_us`; (3) guarantee a hung/dead producer in *any* mode reaches `McuFailsafe` within `200_000 us` (`+ 1` loop tick) even while `40 Hz` `Ping`s continue; (4) preserve the `300_000 us` zero-velocity teleop deadman when an alive relay forwards an aged stick timestamp.
- **Non-Goals**: Changing `CRSF_TIMEOUT_US` (`150 ms`), `COMPANION_TIMEOUT_US` (`200 ms`), `TELEOP_DEADMAN_US` (`300 ms`), or domain `FailsafeAction` laws.

## Decisions

### Decision 1 (`OPEN-Q-1`): MCU `CommandMux` Authority Heartbeat — Command-Stream Liveness vs Transport `Ping`/`Hello`
- **Option A (Recommended) — Only valid advancing `CompanionCommand` frames refresh `CommandMux` `200 ms` authority liveness (`Ping`/`Hello` keep `ClockSync` & link diagnostics only):**
  - Split `McuTrunkRxStep.latest_heartbeat_mcu_us` (`crates/bbwire/src/trunk.rs:215,447,463,473`) into transport link RX (`latest_transport_rx_mcu_us` on `Ping`/`Hello`/`Command` for link diagnostics) vs command RX (`latest_command` already updates `mux.update_companion_command(rx_us, &cmd)`, which refreshes `last_companion_heartbeat_us` at `crates/bbcore/src/mux.rs:1349`). Remove `note_companion_heartbeat` feeding from `Ping`/`Hello` in `firmware/bbpilot/src/main.rs:121-123`, `crates/bbnav/src/soak.rs:212-214`, and `crates/bbsim/src/fault_soak.rs:212-214`.
  - When an alive teleop relay (`MavlinkEdgeAdapter` / `bblink`) sees RF stick silence, it keeps refreshing the trunk every `20–50 ms` via `set_command_mode_at(stick_source_us, mode)`: `CompanionCommand` arrivals stay `<= 200 ms` fresh while `estimated_mcu_us` ages past `300 ms`, engaging zero-velocity `CompanionTeleop` deadman. If the relay task itself dies, `CompanionCommand` stops and `CommandMux` hits `McuFailsafe` within `200 ms`.
  - *Cost / blast radius*: Zero `WIRE_PROTOCOL_VERSION` break; updates `bbwire::trunk`, `bbpilot/src/main.rs`, `bbnav::{trunk,soak,mavlink}`, and `bbsim::fault_soak` callers.
  - *Forecloses*: Holding `CompanionTeleop` authority via bare `Ping`s without `CompanionCommand` traffic.
- **Option B — Keep `Ping`/`Hello` refreshing `note_companion_heartbeat` and add dual timestamps (`producer_mcu_us` + `source_mcu_us`) to `bbwire::CompanionCommand`:**
  - Bump `WIRE_PROTOCOL_VERSION` (`2 -> 3`) so `CommandMux` checks `is_fresh(now_us, cmd.producer_mcu_us, COMPANION_TIMEOUT_US)` and `is_fresh(now_us, cmd.source_mcu_us, TELEOP_DEADMAN_US)` independently while `writer_task` stops sending on stale `producer_companion_us`.
  - *Cost / blast radius*: Breaks wire compatibility across `bbwire`, `bbcore`, `bbpilot`, `bbnav`, and `bbsim` golden bytes for information already carried by `CompanionCommand` arrival timing.
  - *Forecloses*: Wire-compatible rollout with `#34` frames.
- **Adopter seam**: `McuTrunkRxStep` in `crates/bbwire/src/trunk.rs:211-225` and `CommandMux::update_companion_command` in `crates/bbcore/src/mux.rs:1339-1359` (`note_companion_heartbeat` deprecated or narrowed to test-only command-liveness helper).

### Decision 2 (`OPEN-Q-2`): Companion Trunk Producer Stamping & Transmission Policy
- **Option A (Recommended) — `None` startup default + `source_companion_us` stamped across all modes + transmit once per producer update (plus `ClockSync` lock/re-lock edge):**
  - Initialize `mode_tx` to `None` (`crates/bbnav/src/trunk.rs:899`). Give each `set_command_mode(&self, mode)` / `set_command_mode_at(&self, source_companion_us, mode)` call a monotonic `revision: u64` and `staged_at_companion_us: u64` (`now`).
  - Translate `source_companion_us` via `ClockSync::estimate_mcu_time_us` across **all** `CompanionMode` variants (`Disarmed`, `HoldPosition`, `AutonomousVelocity`, `TeleopVelocity`) — never substituting `now_mcu_us` (`trunk.rs:476-498`) — and suppress encoding if `now_companion_us.saturating_sub(staged_at_companion_us) > COMPANION_TIMEOUT_US`.
  - `writer_task` transmits a `CompanionCommand` only when `revision != last_tx_revision` (woken immediately or on `20 ms` cadence) **or** once on `ClockSync` `unlocked -> locked` transition while `staged_at` is still `<= COMPANION_TIMEOUT_US` (preserving sub-`200 ms` MCU reboot recovery in `trunk.rs:2391-2513`). Thus the instant a producer stops calling `set_command_mode*`, zero extra `CompanionCommand` frames leave `bbnav::trunk` and the MCU enters `McuFailsafe` within `<= 200 ms + 1 tick` of the producer's last update.
  - *Cost / blast radius*: `crates/bbnav/src/{trunk.rs,mavlink.rs,soak.rs}` (~60 LOC); alive producers refresh on their `20–50 Hz` loop tick (`MavlinkEdgeAdapter::step` re-stages its active teleop/hold mode while running).
  - *Forecloses*: Fire-and-forget one-shot `set_command_mode` calls expecting infinite `50 Hz` background retransmission.
- **Option B — `None` startup default + `source_companion_us` across all modes + periodic `50 Hz` retransmission during a `producer_lease_us` window (e.g. `100 ms`):**
  - Retransmits the last staged command every `20 ms` until `staged_age > producer_lease_us`.
  - *Cost / blast radius*: On `AutonomousVelocity`/`HoldPosition`, `estimated_mcu_us` still expires on MCU at `t_produce + 200 ms`; however under `OPEN-Q-1` Option A, `TeleopVelocity` failsafe after relay death stretches to `producer_lease_us + 200 ms` (`300 ms` > `200 ms` DoD) unless paired with `OPEN-Q-1` Option B.
  - *Forecloses*: Strict `<= 200 ms` dead-producer failsafe on `TeleopVelocity` without changing `bbwire`.
- **Adopter seam**: `StagedCommand`, `CompanionTrunkHandle::{set_command_mode, set_command_mode_at, clear_command_mode}`, and `CompanionTrunkCore::encode_command_with_source` in `crates/bbnav/src/trunk.rs`.

### Decision 3 (`OPEN-Q-3`): Supervisory `HoldPosition` Refresh Contract
- **Option A (Recommended) — Uniform continuous producer refresh across all active modes (`HoldPosition`, `AutonomousVelocity`, `TeleopVelocity`):**
  - Any supervisor or edge adapter commanding `HoldPosition` refreshes `set_command_mode(HoldPosition)` on its periodic tick (`>= 10 Hz`, e.g. `20–50 Hz`). If that supervisor crashes or clears its mode, `HoldPosition` expires in `<= 200 ms` into `McuFailsafe` (`Disarm` on ground; `LevelDescent`/`SurfaceBrake`/`ZeroThrust` post-launch). (`CompanionMode::Disarmed` already latches `disarm_now()` on first MCU receipt at `mux.rs:1350-1357`.)
  - *Cost / blast radius*: Uniform state law with zero per-mode liveness exceptions; `MavlinkEdgeAdapter` refreshes `HoldPosition` in its `step` loop while active.
  - *Forecloses*: Unsupervised immortal loiter if `bbnav`'s mission/edge task crashes mid-flight.
- **Option B — Exempt `HoldPosition` from producer-refresh expiry until `clear_command_mode()`:**
  - Allows one-shot `set_command_mode(HoldPosition)` callers, at the cost of leaving an airborne quad hovering indefinitely on a crashed mission supervisor instead of executing `LevelDescent`.
  - *Forecloses*: Detecting a hung companion mission supervisor while parked in `HoldPosition`.
- **Adopter seam**: `CompanionTrunkCore::encode_command_with_source` (`crates/bbnav/src/trunk.rs:476-498`) and `MavlinkEdgeAdapter::step` (`crates/bbnav/src/mavlink.rs:1630-1715`).

## Risks / Trade-offs
- **Existing tests staging commands once**: Loopback tests in `crates/bbnav/src/trunk.rs` (`2119`, `2803`) that previously called `set_command_mode` once and relied on immortal `50 Hz` re-stamping must be updated to distinguish a live periodic relay (`set_command_mode_at` every `20 ms`) from a dead producer (single call -> `McuFailsafe` in `<= 200 ms`). All timing claims remain `compile-checked` on MCU targets and `modelled` in deterministic host/`tokio::io::duplex` harnesses until bench UART captures run.
- **Clock skew / clamping**: Preserving `source_companion_us` across all modes reuses existing `estimate_mcu_time_us` (`trunk.rs:482-493`), clamping pre-boot negative estimates to `0` and future skew above `now_mcu_us` to `now_mcu_us`.

## Migration Plan
1. Update `bbwire::trunk`, `bbcore::mux`, and `firmware/bbpilot/src/main.rs` per `OPEN-Q-1` so `CommandMux` `200 ms` authority liveness tracks `CompanionCommand` stream arrivals while `Ping`/`Hello` serve `ClockSync` and link diagnostics.
2. Update `bbnav::trunk` (`None` initial mode, revision-gated `StagedCommand` with `source_companion_us` across all modes) and `bbnav::{mavlink,soak}` + `bbsim::fault_soak` per `OPEN-Q-2` and `OPEN-Q-3`.
3. Add deterministic dead-producer, uncommanded-startup, and alive-relay-vs-dead-relay tests, then prove test sensitivity with `cargo mutants` and run `task verify`.

## Open Questions
- **`OPEN-Q-1` (Needs Owner Ruling)**: Adopt Option A (`CompanionCommand`-only `CommandMux` `200 ms` authority heartbeat; `Ping`/`Hello` maintain `ClockSync` and link health without sustaining `CompanionTeleop`/`CompanionAutonomous`, zero wire break) or Option B (`WIRE_PROTOCOL_VERSION` bump adding `producer_mcu_us` alongside `source_mcu_us`)?
- **`OPEN-Q-2` (Needs Owner Ruling)**: Adopt Option A (`None` startup default + `source_companion_us` across all modes + transmit once per producer update and on `ClockSync` lock edge, giving `<= 200 ms` failsafe across all modes) or Option B (periodic `50 Hz` retransmit during a `producer_lease_us` window)?
- **`OPEN-Q-3` (Needs Owner Ruling)**: Adopt Option A (uniform continuous refresh required for `HoldPosition`, `AutonomousVelocity`, and `TeleopVelocity`) or Option B (exempt `HoldPosition` from producer-refresh expiry)?
