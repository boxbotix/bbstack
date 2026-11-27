# Design: One Protocol Implementation and a Closed SITL Loop (#47)

## Context

Every claim below was opened on `main` at `3528036` in this session. #47's line references predate #69/#76; current lines are used.

- **Firmware tick.** `step_mux_with_inputs` (`firmware/bbpilot/src/main.rs:102-123`): drain RC in order (`:114`), apply `cmd_rx.try_changed()`, the newest command only (`:118-120`), then `mux.step` (`:122`). It is called from the RC-wake closure while the IMU future is pending (`:198`), the no-IMU 1 ms path (`:206`) and the main tick (`:223`). Actuators are held disarmed by a shortcut (`:225-226`). Telemetry goes out every 4th tick (`:232-248`).
- **Firmware IPC.** `COMPANION_CMD_WATCH` holds the newest stamped command (`firmware/bbpilot/src/trunk.rs:52-56`); `ingest_uart_rx_chunk` publishes only `step.latest_command` (`:148-166`). The TX task encodes via `encode_next_outbound` at `Instant::now()` (`firmware/bbpilot/src/bsp/ark_h7.rs:1467-1472`), so Pong `t3` is the TX time. RC: `snapshot_to_crsf_input` (`firmware/bbpilot/src/rc.rs:62-74`), `apply_drain_to_mux` (`:77-83`), `drain_and_apply_rc_to_mux` over `McuRcEndpoint` + `RcPendingBridge` (`:86-97`).
- **Shared no_std endpoints.** `McuTrunkEndpoint::ingest_rx_bytes` returns `TrunkRxStep.latest_command` (`crates/bbwire/src/trunk.rs:210-214`, `:421`); `encode_next_outbound` (`:588`). `McuRcEndpoint` (`crates/bbcrsf/src/rc_link.rs:601`, `ingest_rx_bytes` `:750`), `RcPendingBridge::drain` (`:573`). `CrsfInput` lives in `bbcore` (`crates/bbcore/src/mux.rs:44`).
- **Simulated MCU #1.** `VirtualReflexNode` (`crates/bbsim/src/fault_soak.rs:52-65`) uses `CrsfParser` and its own channel mapping (`:160-176`), not `McuRcEndpoint`; applies every command byte by byte (`:179-187`) and stamps Pongs at `rx_us + 25` (`:191`). `step_1khz` steps the mux, then physics (`:245-299`).
- **Simulated MCU #2.** `SimulatedMcuEndpoint` (`crates/bbnav/src/soak.rs:99-135`) applies every command (`:201`), Pongs at `+30` (`:204`), and has a test-only heartbeat-hold knob (`:147-150`, `:236-243`).
- **Inline companions.** `run_fault_campaign` (`fault_soak.rs:393`) and `run_soak` (`soak.rs:308`) each run their own `ClockSync` and frame encoding. `CompanionTrunkCore` (`crates/bbnav/src/trunk.rs:266-302`, `new` `:306`) is sync, fixed-size state; `spawn_companion_trunk_io` is generic over `AsyncRead`/`AsyncWrite` (`:1074-1084`).
- **PRNG.** `SplitMix64` struct (`fault_soak.rs:21-47`) and an inline copy (`soak.rs:312-318`). Test-local copies in `no_std` crates (`bbcore/src/mux.rs:3618`, `bbcrsf/src/lib.rs:438`) cannot take a `bbsim` dependency and stay.
- **Crate graph.** `bbsim` → `bbcore`, `bbcrsf`, `bbwire` (`crates/bbsim/Cargo.toml:9-12`); `bbnav` → `bbcore`, `bbwire`, tokio (`crates/bbnav/Cargo.toml:9-13`); `bbcrsf` → `crc` only, `bbcore` as dev-dependency (`crates/bbcrsf/Cargo.toml`); `bbcore` → `bbwire`. `SitlVehicle::step` takes a `SafeEnvelope` and calls `mix_safe_envelope` (`crates/bbsim/src/physics.rs:394-398`).
- **Arming.** `NetworkArmRequest` exists only in `CommandMux` (`crates/bbcore/src/mux.rs:493`, `:1157`); `bbwire` carries no arm frame yet. The e2e test arms through synthetic CRSF (`fault_soak.rs:361-378`).

## Goals / Non-Goals

- Goals: one MCU-side and one companion-side implementation; the simulator runs the firmware's tick ordering; a deterministic end-to-end test to vehicle motion; a seam #24 adopts without a second loop.
- Non-goals: wire changes; edits to `crates/bbnav/src/trunk.rs` (#93 in flight); MAVLink/UDP runner (#24); driving actuators on hardware (`main.rs:225` shortcut stays); the pty mode unless `OPEN-Q-3` rules it in.

## Decisions

### D1. Where the shared tick and RC mapping live (`OPEN-Q-1`)

- **A (recommended):** `bbcore::reflex::step_inputs(mux, rc: impl IntoIterator<Item = CrsfInput>, latest_cmd: Option<(u64, CompanionCommand)>, now_us) -> MuxOutput`; the mapping becomes `RcMuxSnapshot::to_crsf_input()` in `bbcrsf`, so `bbcrsf`'s dev-dependency on `bbcore` becomes a normal one (`bbcrsf` → `bbcore` → `bbwire`, no cycle). Cost: ~40 lines moved, `bbcrsf` builds pull `nalgebra`. Forecloses `bbcore` ever depending on `bbcrsf`.
- **B:** new `no_std` crate `bbreflex` (→ `bbcore`, `bbwire`, `bbcrsf`). Cleanest layering; cost: workspace member, Taskfile `no_std` list, boundary `DIRS`, `AGENTS.md` crate table. Forecloses nothing.
- **C:** `bbcore` → `bbcrsf`. Creates a dev-dependency cycle with `bbcrsf`'s tests (`rc_link.rs:866`, `ghst.rs:961`): two copies of `bbcrsf` in its test build. Not recommended.
- Firmware keeps its statics; `rc::drain_and_apply_rc_to_mux` and `step_mux_with_inputs` become thin calls. Adopter seam: anyone changing per-tick ordering edits the shared function; firmware and SITL change together. Doing nothing leaves the sims on per-frame semantics.

### D2. Crate direction and where the soaks live (`OPEN-Q-2`)

- **A (recommended):** `bbnav` → `bbsim`. `bbsim` keeps physics, `VirtualReflexNode` and synthetic RC with no tokio. `run_fault_campaign` moves to `bbnav::soak` beside `run_soak`, both driving `CompanionTrunkCore`; `bbsim fault-soak` becomes `bbnav fault-soak`. #24's `bbnav sitl` imports `bbsim` directly. Cost: ~2,200 lines moved (mostly tests).
- **B:** `bbsim` → `bbnav`; soaks stay in `bbsim`, `bbnav soak` becomes `bbsim soak`, and #24's runner lives in `bbsim` with tokio, contradicting #24's `bbnav sitl` scope.
- **C:** move `CompanionTrunkCore` into `no_std` `bbwire`, no edge between `bbsim` and `bbnav`. Cost: ~800 lines out of a safety-path file under edit in #93; conflict risk.

### D3. Simulated command semantics (latest wins)

- **A (recommended):** `VirtualReflexNode` keeps `Option<(u64, CompanionCommand)>`, overwritten by each `latest_command` and taken once per tick, mirroring `Watch::try_changed`. Soak outcomes may shift where two commands land in one ms.
- **B:** keep per-frame application. Simpler, but the soak keeps testing a semantics the board does not have.

### D4. Pong and TX timing

- **A (recommended):** `VirtualReflexNode::poll_companion_tx(tx_mcu_us, out)` calls `encode_next_outbound` with the harness's TX time; telemetry is queued every 4th tick as at `main.rs:232`. The harness models wire delay explicitly.
- **B:** keep a fixed offset (`+25`), one constant instead of two. Still fake.

### D5. Pty mode (`OPEN-Q-3`)

- **A (recommended):** defer `bbsim mcu --pty` to a follow-up issue. The DoD does not require it; it needs `openpty` (a `nix`/`libc` dependency) and wall-clock pacing; whether `open_serial_trunk`'s RTS/CTS and exclusive lock succeed on macOS/Linux ptys is unknown to me. `spawn_companion_trunk_io` over `tokio::io::duplex` (#24) already runs the real trunk tasks.
- **B:** deliver it here: one more binary mode and dependency, plus a manual smoke test.

### Adopter seam for #24

`bbsim::VirtualReflexNode::{with_physics_and_rc_policy, feed_companion_bytes(rx_mcu_us, &[u8]), feed_rc_bytes(rx_mcu_us, &[u8]), step_1khz(now_mcu_us) -> (MuxOutput, SafeEnvelope), poll_companion_tx(tx_mcu_us, &mut Vec<u8>)}` plus `bbsim::rc_frames` for synthetic CRSF arm/override. #24 runs it in a 1 ms tokio task joined to `spawn_companion_trunk_io` by `tokio::io::duplex`, with MCU time = companion time + a fixed offset. If #24 builds on today's `VirtualReflexNode`, its runner gets per-frame semantics and fake Pongs and breaks when this lands; #24 should start after this merges.

### Physical outcome per case (`.agents/rules/safety-path.md`)

- Board, any RC or companion input in any order, any authority: same mux inputs in the same order as today; motors and `PE6` stay disarmed (`main.rs:225-226`). Evidence: compile-checked (both BSPs) and modelled (host test of the shared step).
- Simulation, two commands within 1 ms: the simulated vehicle follows the newer one. Modelled.
- Simulation, companion commands stop while Pings continue: the vehicle enters the domain failsafe (rover brakes) on the first tick past 200 ms. Modelled.

## Risks / Trade-offs

- Latest-wins drops an earlier command in the same ms; the future one-shot arm frame (#31) must not be carried as a `CompanionCommand` or it can be lost. Not a regression: the board already behaves this way.
- Moving `run_fault_campaign` re-homes its tests and spec citations; `ateam test-spec` catches dangling ones.
- Seeds and summary numbers in soak output change; thresholds do not.

## Migration Plan

One PR: shared step → firmware calls it → `VirtualReflexNode` rebuilt → soaks rebased and moved → duplicates deleted → e2e test. No wire or parameter migration.

## Open Questions

Ruled by the owner in conversation on 2026-11-27 (recorded on #47):

- **OPEN-Q-1 (ruled A):** `bbcore::reflex` step; RC mapping in `bbcrsf`, which takes a normal dependency on `bbcore`.
- **OPEN-Q-2 (ruled A):** `bbnav` → `bbsim`; both soaks in `bbnav`; `bbsim fault-soak` becomes `bbnav fault-soak`.
- **OPEN-Q-3 (ruled A):** pty mode deferred to a follow-up issue.
