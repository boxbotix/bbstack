# Proposal: `bbnav-trunk-liveness-35`

Track: design
Addresses: #35 (Parent epic: #30)
Author: gemini (gemini-4-carbon, low)
Approved-by: coby (2026-11-25) sha256:9e44854b0db6

## Why
Three coupled liveness bugs currently hide a hung or absent companion command producer from the STM32 `CommandMux` `200 ms` timeout:
1. `spawn_companion_trunk_io` seeds `mode_tx` with `Some(HoldPosition)` (`crates/bbnav/src/trunk.rs:899-902`), so bare `bbnav trunk` (`crates/bbnav/src/main.rs:23-35`) claims `CompanionAutonomous` and satisfies pre-arm command freshness (`crates/bbcore/src/mux.rs:1102-1121`) with no mission or teleop task running.
2. `encode_command_with_source` ignores `source_companion_us` on `Disarmed`, `HoldPosition`, and `AutonomousVelocity` and stamps `estimated_mcu_us = now_mcu_us` every `20 ms` (`crates/bbnav/src/trunk.rs:476-498,1123-1141`), so a crashed planner's last velocity is re-stamped fresh forever.
3. `McuTrunkEndpoint` populates `latest_heartbeat_mcu_us` on `40 Hz` `Ping` and `1 Hz` `Hello` (`crates/bbwire/src/trunk.rs:447,473`), which `firmware/bbpilot/src/main.rs:121-123` feeds to `mux.note_companion_heartbeat`, keeping `CompanionTeleop` alive indefinitely (`crates/bbcore/src/mux.rs:1423-1436`) if a teleop producer dies while `bbnav::trunk` keeps pinging.

## What Changes
- Default `bbnav::trunk` staged command state to empty (`None`) so a companion running without an active producer exchanges `Hello` and `Ping`/`Pong` clock-sync traffic only and emits zero `CompanionCommand` frames.
- Propagate producer-origin timestamps (`source_companion_us`) across every `CompanionMode` variant without re-stamping `now_mcu_us`, and stop emitting `CompanionCommand` frames once a producer stops refreshing (`OPEN-Q-2`, `OPEN-Q-3`).
- Separate transport clock-sync liveness (`Ping`/`Hello`) from `CommandMux` `200 ms` command-producer liveness so a dead producer in any mode reaches `McuFailsafe` within `200 ms` while preserving the `300 ms` zero-velocity teleop deadman for an alive relay experiencing RF stick silence (`OPEN-Q-1`).

## Decisions you are making by approving
- **Companion link starts with no planner or teleop relay running:** When the Linux serial trunk connects without an active mission supervisor or remote-control relay staging commands, it synchronizes clocks and link health only and sends zero motion or position-hold commands; the vehicle stays in MCU failsafe (or handheld radio manual override if engaged) and refuses companion-backed arming.
- **Planner, loiter supervisor, or teleop relay freezes or crashes while serial trunk stays up (`OPEN-Q-1`, `OPEN-Q-2`, `OPEN-Q-3`):** Every active companion control mode requires periodic refresh by its producer task. If that task stops refreshing while serial clock-sync pings continue, the companion stops sending fresh commands and within 0.2 seconds of the producer's last update an unlaunched vehicle disarms immediately, while a launched vehicle enters its bounded MCU failsafe maneuver (level-attitude descent on a quadcopter, active braking to a stop on a rover, zero thrust on a boat) unless direct handheld radio override is active.
- **Operator network sticks go silent while the companion teleop relay stays alive (`OPEN-Q-1`, `OPEN-Q-2`):** While the local teleop relay remains healthy and refreshes the trunk with the last received stick timestamp, stick silence past 0.3 seconds clamps commanded linear and yaw velocities to zero in companion teleop mode without triggering a failsafe descent/disarm; only if the relay task itself stops refreshing for 0.2 seconds does the vehicle escalate to MCU failsafe.

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `wire-link`: Separate transport `Ping`/`Hello` clock-sync liveness from `CompanionCommand` producer liveness, default `bbnav::trunk` to `None` staged command at startup, and gate `CompanionCommand` emission on fresh producer updates carrying source timestamps across all modes.
- `crsf-mux`: Clarify `CommandMux` `200_000 us` companion authority timeout as command-stream liveness (refreshed by valid advancing `CompanionCommand` arrivals rather than bare `Ping`/`Hello` transport frames) alongside `300_000 us` teleop stick-source deadman clamping.
- `fault-soak`: Model alive-relay teleop stick silence (`Command` stream continuing with frozen stick timestamp -> `300 ms` zero-velocity deadman) distinctly from dead-producer blackout (`Ping`/`Hello` continuing without `Command` updates -> `200 ms` `McuFailsafe`).

## Impact
- **Modified files**: `crates/bbnav/src/trunk.rs`, `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/soak.rs`, `crates/bbwire/src/trunk.rs`, `crates/bbcore/src/mux.rs`, `firmware/bbpilot/src/main.rs`, `crates/bbsim/src/fault_soak.rs`.
- **Safety & Determinism**: `#![no_std]`, `#![forbid(unsafe_code)]`, and zero `alloc` preserved across `bbcore`, `bbwire`, `bbcrsf`, and `bbpilot`. Wire framing stays wire-compatible (`WIRE_PROTOCOL_VERSION` unchanged under `OPEN-Q-1` Option A).
