# Proposal: `bbwire-schema-34` — Pre-Deserialize Wire Schema Header, Direction-Typed Frames, Hello Handshake & Echo-Safe Heartbeat

Track: `design` (alters companion-to-MCU wire framing, direction checks, liveness heartbeats, and sequence/timestamp validation on the safety path)
Addresses: #34 (Parent epic: #30 — Pre-bench safety, wire-contract & firmware fault-path hardening)
Author: `gemini` (`gemini-4-carbon`, `low`)
Approved-by: coby (2026-11-25) sha256:b0cdfa4a9255

## Why

`crates/bbwire/src/lib.rs:22,102-116` and `crates/bbwire/src/frame.rs:44-95` serialize a single bidirectional `WireEnvelope` with `postcard`, checking `WIRE_PROTOCOL_VERSION` only after full deserialization (`frame.rs:85-94`). Adding or reordering a positional `postcard` variant without bumping `WIRE_PROTOCOL_VERSION` either swaps identically shaped `TeleopVelocity` (`P2`) and `AutonomousVelocity` (`P3`) silently (`lib.rs:41-52`) or fails as `IntegrityOrDeserializeFailure` and increments `crc_error_count` (`trunk.rs:214`), masking bench version mismatches as line noise. Furthermore, `crates/bbwire/src/trunk.rs:188,205-207` refreshes `latest_heartbeat_mcu_us` on every decoded `WireFrame`—including MCU-originated `McuTelemetry` and `Pong`—so a serial loopback or tty echo keeps the companion heartbeat alive indefinitely; `frame.rs:44,77,161` lets `255..=256`-byte raw payloads encode and fail decode; and `WireEnvelope` / `CompanionCommand` carry unverified sequence numbers and mixed-clock timestamps (`lib.rs:32-36,111-116`).

## What Changes

- Prepend an explicit raw wire header (`version` + schema tag, `OPEN-Q-1`) inside the CRC-32C-protected unstuffed frame **before** `postcard` deserialization, track version/schema mismatches separately from `crc_error_count`, align encoder/decoder raw vs COBS buffer bounds (`frame.rs:10,44,77,161`), and pin golden bytes across every wire enum variant (`lib.rs:24-108`).
- Split `WireFrame` by link direction (`CompanionToMcu` vs `McuToCompanion`, `OPEN-Q-2`) and add a build/schema `Hello` handshake frame (`OPEN-Q-3`) so MCU-originated frames echoed back to `UART7` can never refresh the companion heartbeat or command the vehicle, and companion-originated frames echoed back to `bbnav` can never keep `LinkHealthState` fresh.
- Define one explicit timestamp clock-domain contract, clean up duplicate/unchecked sequence numbers (`OPEN-Q-2`), and decide whether the `#31` one-shot `ArmRequest` variant lands in `CompanionToMcu` now or in a follow-up slice (`OPEN-Q-4`).

## Decisions you are making by approving

- **Companion and MCU run mismatched firmware/companion builds (`OPEN-Q-1`, `OPEN-Q-3`):** Neither side accepts commands or telemetry from the mismatched peer; both sides increment a dedicated version/schema mismatch counter (not the line-noise CRC counter), and the MCU keeps the vehicle disarmed on the ground—or enters `P4` failsafe (`LevelDescent` / `SurfaceBrake` / `ZeroThrust` ending in disarm) if already launched—rather than misinterpreting shifted enum variants such as `P2` vs `P3`.
- **Serial cable loopback, `getty`, or terminal echo feeds the MCU's own `McuTelemetry` or `Pong` bytes back into MCU RX (`OPEN-Q-2`):** The MCU rejects echoed MCU-to-companion frames on its RX port without refreshing the `200 ms` companion heartbeat, so an unplugged or dead companion still trips `P4` failsafe within `200 ms` instead of holding its last motion command indefinitely.
- **Serial loopback feeds the companion's own `Ping` or `CompanionCommand` bytes back into companion RX (`OPEN-Q-2`):** `bbnav` rejects echoed companion-to-MCU frames on its RX port without refreshing link liveness, keeping `LinkHealthState` out of `Healthy` and refusing to stream commands when no real MCU is answering.
- **Replayed or out-of-order `CompanionCommand` packets arrive (`OPEN-Q-2`):** Under Option A, replayed or older command sequence numbers are ignored instead of overwriting a newer setpoint, while fresh companion `Ping`/`Hello` frames continue maintaining link liveness; under Option B, the unused command sequence number is removed and every freshly decoded command applies in wire arrival order.
- **Headless RC-optional network arming over the companion trunk (`OPEN-Q-4`):** Under Option A, this wire break remains focused on `#34` framing/direction/handshake and headless vehicles stay disarmed over the trunk until a follow-up slice adds `ArmRequest`; under Option B, the one-shot `ArmRequest` wire frame is included in `CompanionToMcu` and wired to `CommandMux::request_network_arm` (still requiring `RcPolicy::Optional` and all `#31` neutral/stationary/clock-locked checks before arming).

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `wire-link`: Require pre-deserialize version/schema header validation with dedicated mismatch counters, aligned raw/COBS frame bounds, golden-byte coverage for every enum variant, direction-typed `CompanionToMcu` / `McuToCompanion` framing, `Hello` build/schema identification, and explicit envelope/payload timestamp and sequence semantics.
- `fault-soak`: Exercise direction-typed frames, version/schema mismatch accounting, and echo-loopback non-liveness in `bbsim::fault_soak` and `bbnav::soak`.

## Impact

- `crates/bbwire/src/{lib.rs,frame.rs,trunk.rs}`, `crates/bbcore/src/{lib.rs,mux.rs}`, `crates/bbnav/src/{trunk.rs,soak.rs,mavlink.rs}`, `crates/bbsim/src/fault_soak.rs`, `crates/bbcrsf/src/rc_link.rs`, and `firmware/bbpilot/src/{main.rs,trunk.rs,bsp/ark_h7.rs}`.
