# Design: `fault-soak-m1-4a`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

- `crates/bbwire/src/lib.rs:60-69` defines `McuTelemetry` with `uptime_us`, `domain`, `active_authority`, `armed`, IMU arrays, and instantaneous `loop_dt_us: u16`, but omits `max_loop_dt_us`, `failsafe_count`, and `crc_error_count` required by #9 (`git log -S 'McuTelemetry'` -> `7eeee40`). `MAX_WIRE_FRAME_LEN` is `256` (`crates/bbwire/src/frame.rs:10`), and `firmware/bbpilot/src/main.rs:1-14` has zero deployed field nodes yet.
- `crates/bbcore/src/mux.rs:175-336` implements `CommandMux` with transition counters (`MuxTransitions.to_mcu_failsafe`, `lines 42-49`), `150_000 us` CRSF timeout (`line 5`), `200_000 us` companion timeout (`line 6`), and `300_000 us` teleop deadman (`line 7`), but `lines 262-277` forward `CompanionMode::{TeleopVelocity, AutonomousVelocity}` floats without checking `.is_finite()`.
- `crates/bbsim/Cargo.toml:9-12` and `crates/bbnav/Cargo.toml:9-12` already depend on `bbcore` and `bbwire`, while `crates/bbsim/src/main.rs:1-4` and `crates/bbnav/src/main.rs:1-4` are `println!` stubs.
- `docs/ROADMAP.md:21` (`M1.4`) requires proving deterministic `200 ms` `McuFailsafe` transitions under UART wire pulls and `kill -9` `bbnav` blackouts, culminating in a 24-hour HITL burn-in; canonical `openspec/specs/crsf-mux/spec.md:21-31` defines inclusive freshness (`<= 200_000 us` / `<= 300_000 us` fresh, expiring at `200_001 us` / `300_001 us`).
- PR #13 review (`7364b5a`) identified three harness gaps: `crates/bbsim/src/fault_soak.rs:676-705` subtracted `dt_us` from transition ages, `crates/bbnav/src/soak.rs:58-69,390-398` passed when the MCU was already in `McuFailsafe` before blackout onset, and `crates/bbnav/src/soak.rs:13-17,368-375` synthesized `t4_us = companion_now_us + 390` instead of delivering transport-scheduled receive timestamps.

## Goals / Non-Goals

**Goals:**
- Expose `max_loop_dt_us: u16`, `failsafe_count: u32`, and `crc_error_count: u32` atomically inside `McuTelemetry` within `MAX_WIRE_FRAME_LEN`.
- Guarantee zero `NaN`/`Inf` propagation and zero uncommanded outputs while disarmed or across any `P1..P4` authority transition.
- Exercise `bbwire` + `bbcrsf` + `bbcore::CommandMux` together in a deterministic, seeded `100,000+`-tick 1 kHz fault campaign (`bbsim`) and a `bbnav soak` CLI runner with timestamped byte-stream transport delivery, pre-blackout authority confirmation, and discrete-tick timeout bounds reconciled with `crsf-mux`.

**Non-Goals:**
- Physical 24-hour Raspberry Pi 4 <-> Pixracer F4 UART HITL execution (remains open on #9 until #7/#8 hardware bring-up lands).
- 6-DOF vehicle rigid-body dynamics (`M0.2`) or attitude/surface PID mixers (`M0.3`).

## Decisions

### Decision 1: MCU Health & Watchdog Diagnostics Placement (`bbwire::McuTelemetry`)
- **Option A (Chosen): Add `max_loop_dt_us: u16`, `failsafe_count: u32`, and `crc_error_count: u32` directly to `McuTelemetry` (`WIRE_PROTOCOL_VERSION = 1` retained pre-bring-up).**
  - *Cost:* Up to 13 varint bytes per `McuTelemetry` frame (~69 bytes raw vs `256`-byte `MAX_WIRE_FRAME_LEN`).
  - *Blast radius:* `crates/bbwire/src/lib.rs:60-69` and `sample_envelopes()` (`lines 144-154`); `Ping` golden vector (`lines 209-220`) stays untouched.
  - *Forecloses:* Decoding pre-M1.4 `McuTelemetry` captures (none exist).
  - *Adopter seam:* `bbnav` receives `active_authority`, `armed`, `uptime_us`, `loop_dt_us`, `max_loop_dt_us`, `failsafe_count`, and `crc_error_count` in one atomic timestamped `McuTelemetry` sample so single-tick jitter spikes between 50-100 Hz telemetry frames are never missed.
- **Option B: Emit a separate low-rate `WireFrame::McuHealth` variant.**
  - *Cost:* Extra enum variant, scheduler timer on MCU, and split-frame timestamp skew on `bbnav`.
  - *Blast radius:* `WireFrame` exhaustive matches across `bbwire`, `bbpilot`, and `bbnav`.
  - *Forecloses:* Single-frame atomic correlation between `active_authority` transitions and `failsafe_count`.

### Decision 2: Virtual Reflex Loop & Seeded Fault-Injection Split (`bbsim` vs `bbnav`)
- **Option A (Chosen): Host the 3-crate (`bbwire` + `bbcrsf` + `bbcore`) `VirtualReflexNode` and seeded `FaultCampaign` (`SplitMix64`) in `crates/bbsim`, and keep `crates/bbnav` pure (`bbcore` + `bbwire` only) with `SoakTransport` + `bbnav soak` CLI.**
  - *Cost:* One workspace path dependency (`bbcrsf = { path = "../bbcrsf" }`) added to `crates/bbsim/Cargo.toml`; zero new crates.
  - *Blast radius:* Contained in `crates/bbsim` and `crates/bbnav`.
  - *Forecloses:* Calling `bbcrsf` directly from `bbnav` (which never terminates 2.4 GHz CRSF in architecture).
  - *Adopter seam:* `cargo test -p bbsim` runs deterministic `100,000+`-tick multi-seed campaigns in milliseconds; `M0.2` SITL reuses `VirtualReflexNode` directly; `bbnav soak` drives any `SoakTransport` byte link (built-in deterministic fault/blackout MCU endpoint now; `/dev/ttyAMA*` serial stream in `M1.4b`).
- **Option B: Embed CRSF + MCU simulation privately inside `crates/bbnav` or add `clap`/`rand`/`tokio-serial` now.**
  - *Cost:* Violates crate boundaries (`AGENTS.md`) and Ponytail's dependency rule before #7 locks async serial framing.
  - *Blast radius:* Bloats `Cargo.lock` and couples mission daemon code to simulator internals.
  - *Forecloses:* Clean reuse of the virtual MCU loop inside `bbsim` SITL.

### Decision 3: Non-Finite (`NaN`/`Inf`) Setpoint & Safe-Output Envelope Guard (`bbcore::mux`)
- **Option A (Chosen): Reject non-finite `CrsfInput` axes as invalid RC frames (disarm + clear `seen_clean_disarm`) and reject non-finite `CompanionMode` velocity/yaw-rate axes into `ControlAuthority::McuFailsafe` (`HoldPosition`), paired with a `#![no_std]` `MuxOutput::safe_envelope()` helper enforcing exact zero setpoints whenever `!armed` or `Disarmed`.**
  - *Cost:* ~30 lines of `.is_finite()` predicates in `crates/bbcore/src/mux.rs` (`arbitrate_authority` + `CommandMux` + `MuxOutput`).
  - *Blast radius:* `crates/bbcore/src/mux.rs`; valid finite commands behave identically.
  - *Forecloses:* Continuing partial velocity tracking when one companion axis goes `NaN`.
  - *Adopter seam:* Any corrupted/diverged companion planner emitting `NaN` or `±Inf` immediately trips `McuFailsafe` (incrementing `to_mcu_failsafe` / `failsafe_count`) instead of poisoning downstream `M0.3` PID integrators, and disarmed states strictly emit zeroed setpoints.
- **Option B: Clamp individual non-finite axes to `0.0` in-place while keeping `CompanionTeleop` / `CompanionAutonomous` active.**
  - *Cost:* ~20 lines, but masks a crashed/NaN-diverged companion controller behind apparent nominal authority.
  - *Blast radius:* Silent degraded trajectory tracking instead of explicit failsafe.
  - *Forecloses:* Immediate `failsafe_count` visibility when companion math produces `NaN`.

### Decision 4: Discrete-Tick Deadline Accounting, Pre-Blackout Authority Gate & Timestamped `SoakTransport` Delivery
- **Option A (Recommended): Record exact transition elapsed ages without `dt_us` subtraction and bound discrete-tick transitions to `(200_000, 200_000 + step_dt_us]` (`<= 200_000 + max_loop_dt_us`) and `(300_000, 300_000 + step_dt_us]` (`<= 300_000 + max_loop_dt_us`) matching `crsf-mux` inclusive freshness; require confirmed pre-blackout companion authority + fresh `failsafe_count` increment in `run_soak`; and return timestamped `SoakRxChunk { rx_companion_us, bytes }` scheduled by actual link delay.**
  - *Cost:* ~60 lines across `crates/bbsim/src/fault_soak.rs` and `crates/bbnav/src/soak.rs` (in-flight frame queues on `SimulatedMcuEndpoint`).
  - *Blast radius:* `crates/bbsim/src/fault_soak.rs` and `crates/bbnav/src/soak.rs`; `bbcore` and `bbwire` contracts remain untouched.
  - *Forecloses:* Masking off-by-one-tick deadline regressions via `saturating_sub(dt_us)` or passing `bbnav soak` with pre-existing failsafes or synthetic `t4_us` timestamps.
  - *Adopter seam:* Real `/dev/ttyAMA*` `SoakTransport` adapters in `M1.4b` stamp `rx_companion_us` with `Instant`-derived monotonic read timestamps when OS serial bytes arrive, so `ClockSync` measures real wire RTT/offset without changing `run_soak`.
- **Option B: Flip `bbcore::CommandMux` timeouts from inclusive (`<= 200_000 us`) to exclusive (`< 200_000 us`) and keep byte-only `SoakTransport`.**
  - *Cost:* Breaks canonical `openspec/specs/crsf-mux/spec.md:29-30` (`200_000` / `300_000 us` fresh), still fails under `+750 us` jitter crossings, and leaves `ClockSync` blind to real transport delay.
  - *Blast radius:* Invalidates `M1.3a` `bbcore` boundary vectors and `crsf-mux` spec.
  - *Forecloses:* Consistent inclusive timeout semantics across `bbcore` and `bbsim`.

## Risks / Trade-offs

- **[Risk] Wall-clock flakiness in CI soak tests** -> Mitigation: Both `bbsim` campaigns and `bbnav soak` advance an explicit monotonic `u64` microsecond virtual clock in deterministic steps (`1_000 us` nominal + injected jitter), running `100,000+` ticks (< 50 ms host CPU) with zero `thread::sleep` timing races.
- **[Risk] Physical UART driver not yet merged (#7/#8)** -> Mitigation: Isolate `bbnav soak` I/O behind `SoakTransport` (`tx_bytes` -> `Vec<SoakRxChunk>`) with an explicit `// shortcut:` marker for the OS serial port adapter in `M1.4b`.

## Migration Plan

1. Update `McuTelemetry` in `crates/bbwire/src/lib.rs` and add non-finite/safe-envelope guards in `crates/bbcore/src/mux.rs`.
2. Implement `VirtualReflexNode` + `100,000+`-tick seeded `FaultCampaign` in `crates/bbsim` (true transition timestamps, aligned + jittered deadline tests) and `SoakTransport` (`SoakRxChunk`) + `run_soak` (pre-blackout authority + fresh failsafe gate) in `crates/bbnav`.
3. Prove independent-oracle tests (with spec-literal bounds) fail under mutation (`cp` + SHA-256 restore) and pass `task verify`.

## Open Questions

- **`OPEN-Q-1` (Resolved — Coby, 2026-11-22):** Confirmed **Decision 3 Option A** (non-finite `NaN`/`Inf` companion velocity setpoints immediately trip `McuFailsafe` + increment `failsafe_count`).
- **`OPEN-Q-2` (Owner — Coby):** Confirm **Decision 4 Option A** for the PR #13 review revision (reconcile discrete-tick transition bounds `(200_000, 200_000 + step_dt_us]` / `(300_000, 300_000 + step_dt_us]` with `crsf-mux` without subtracting `dt_us`, require pre-blackout companion authority + fresh `failsafe_count` increment in `bbnav soak`, and deliver scheduled `SoakRxChunk` timestamps)?
