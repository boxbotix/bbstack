# Design: Companion one-shot ArmRequest frame and MCU stationary/clock-sync gating

## Context

Inventory opened this session (`origin/main` at `4fdb17a`; `#31`, `#85`, `#88`, `#90`, `#163`, `docs/ARCHITECTURE.md` §5):

- `crates/bbwire/src/lib.rs:58,251-255`, `frame.rs:11-28`, `build_support.rs:171-257`: `WIRE_PROTOCOL_VERSION = 6` (`#163` merged); `CompanionFrame` has only `Command`, `Ping`, `Hello`; `MAX_RAW_PAYLOAD_LEN = 244`; `build.rs` hashes `// BEGIN_WIRE_SCHEMA .. // END_WIRE_SCHEMA`.
- `crates/bbwire/src/trunk.rs:212-230,438-496,527-543,564-580`: `McuTrunkEndpoint` validates `cmd.mcu_session_nonce == self.session_nonce`, surfaces `latest_command` only for `CompanionFrame::Command`, and encodes `Pong` with `t3_mcu_tx_us`, but tracks no `last_pong_tx_mcu_us` and handles no arm-request frame.
- `crates/bbcore/src/mux.rs:563-586,1156-1168,1260-1275,1300-1384`: `CommandMux::request_network_arm(rx_us, NetworkArmRequest)` already checks params loaded, non-legged domain, `RcPolicy::Optional`, monotonic `last_arm_request_seq`, `!armed` (with `disarm_now` clearing `has_launched`), `#88` `<= rx_us + 2_000` future bound and `<= 200_000 us` freshness, fresh RC veto/override idle, `clock_locked && heartbeat_fresh`, `seen_companion_disarm`, fresh neutral setpoint, and `vehicle_stationary`.
- `crates/bbcore/src/imu.rs:41,74-141` & `crates/bbdrv/src/imu.rs:824-860`: `ImuSample` (`gyro_rad_s`, `accel_m_s2`, `temp_c`), `STANDARD_GRAVITY_M_S2 = 9.806_65`, `ImuTelemetryTracker`, and `ImuSession` exist with zero stationary detector (`bbcore` has no `libm`).
- `crates/bbcore/src/reflex.rs:16-30`, `firmware/bbpilot/src/{main.rs:107-120,225-285,trunk.rs:148-167,rc.rs:82-104}`, `bsp/{ark_h7.rs:714-795,1398-1410,lucid_h7.rs:124-156}`, `crates/bbsim/src/reflex_node.rs:46-66,162-240`: firmware and `VirtualReflexNode` share `bbcore::reflex::step_inputs` (`RC -> Command -> step`); neither invokes `request_network_arm`; `main.rs:252` keeps `board.enforce_disarmed()`.
- `crates/bbnav/src/trunk.rs:772-920,1315-1392,1957-2020`, `mavlink.rs:2856-2859`, `docs/ARCHITECTURE.md:112`, `docs/architecture/{control-mux-and-protocols.md:72-102,ras-a-iop-v1.2-assessment.md:112}`: `CompanionTrunkCore` gates commands on `peer_hello` + `ClockSync` and guarded `boot_session_epoch` writes; `mavlink.rs:2857` denies `MAV_CMD_COMPONENT_ARM_DISARM` under `#90`.

## Goals / Non-Goals

- **Goals:** Deliver Wire v7 `ArmRequestFrame` and companion one-shot encoding (`bbwire`, `bbnav::trunk`), MCU-side `Pong`-recency clock-sync verification (`McuTrunkEndpoint`), MCU-side `StationaryDetector` fed by `ImuSession` (`bbcore::imu`), shared 4-step tick ordering in `bbcore::reflex::step_inputs` wired into `firmware/bbpilot` and `bbsim::VirtualReflexNode`, precondition-rejection tests (including `#88` future-timestamp and session-nonce cases), and doc alignment.
- **Non-Goals:** Lifting `board.enforce_disarmed()` (`PE6` stays high-Z), `JointBus` / legged arming (`#164`), MAVLink `ARM_DISARM` translation (`OPEN-Q-4` / `#168`), or hardware-measured flight arming.

## Decisions

### Decision 1: Wire v7 `ArmRequestFrame` schema and MCU `Pong`-recency clock check (`crates/bbwire`, `crates/bbnav/src/trunk.rs`)
- **Option A (Recommended) — Bump `WIRE_PROTOCOL_VERSION` `6 -> 7`, add `ArmRequestFrame { seq: u32, mcu_session_nonce: u32, timestamp_us: u64 }` as `CompanionFrame::ArmRequest`, and verify `Pong` recency on the MCU.**
  - *Mechanism:* Reconciles the 2026-12-17 "Wire v6" ruling onto `#163` (which shipped Wire v6 at `4fdb17a`, matching `#88`'s v4 -> v5 bump onto `#89`). Payload max is `21 B <= 244 B` (`<= 33 B` COBS). Wire carries no `clock_locked`/`vehicle_stationary` booleans: `CompanionTrunkCore::encode_arm_request` emits a frame only when `!stream_closed`, `peer_hello` is present, and `ClockSync` is locked and fresh (`<= 1_000_000 us`), advancing its own `next_arm_seq` and stamping `companion_to_mcu_lower_bound_us(now)`; one-shot requests queued via `TrunkCommandHandle::request_network_arm[_for_boot]` while unlocked, stale, or for an old `boot_session_epoch` are discarded rather than retried later. `McuTrunkEndpoint` drops `ArmRequest` with `mcu_session_nonce != self.session_nonce` silently, keeps the newest advancing `seq` within a chunk in `TrunkRxStep::latest_arm_request` without refreshing `latest_command`, and tracks `last_pong_tx_mcu_us` (set on `encode_next_pong`, cleared on `reset`/`reseed_session_nonce`/new companion `Hello`) so `is_clock_sync_recent(now_mcu_us)` (`<= 1_000_000 us`) supplies `NetworkArmRequest::clock_locked`.
  - *Cost / Blast radius:* Low; bumps `WIRE_PROTOCOL_VERSION = 7`, updates `bbwire` golden tests and `CompanionFrame` matches.
  - *Forecloses:* Interoperating a Wire v6 companion with a Wire v7 MCU (`UnsupportedVersion(6)` pre-deserialize).
  - *Adopter seam:* Companion callers send one-shot `request_network_arm[_for_boot]` after streaming `Disarmed` then neutral setpoint; doing nothing leaves RC-optional vehicles safely disarmed and rejects Wire v6 peers pre-deserialize.
- **Option B — Keep `WIRE_PROTOCOL_VERSION = 6` (schema hash only) or carry `clock_locked: bool` on the wire.**
  - *Cost / Blast radius:* Violates `#90` acceptance ("version bump") and repo v4/v5/v6 precedent, or trusts an unverified wire boolean instead of MCU `Pong` recency. Forecloses clean `UnsupportedVersion(6)` diagnostics.

### Decision 2: MCU `StationaryDetector` from `ImuSession` quietness & `#164` `JointBus` seam (`crates/bbcore/src/imu.rs`)
- **Option A (Recommended) — Pure `#![no_std]` `StationaryDetector` (zero `libm`) requiring `500 ms` continuous quietness, `<= 20 ms` sample freshness, and deferring active-joint velocity conjunction to `#164`.**
  - *Mechanism:* Fed every `1 kHz` `(now_mcu_us, Option<ImuSample>)` poll in `bbpilot` (`ImuSession`) and `VirtualReflexNode` (`SitlVehicle`). Quiet iff: finite sample, `max(|gx|,|gy|,|gz|) <= 0.08 rad/s`, squared norm `||a||²` within `[(g-0.5)², (g+0.5)²]` (`g = 9.806_65 m/s²`, slope-agnostic), per-axis `[min, max]` spread `<= 0.5 m/s²` across the dwell, and `now_mcu_us - quiet_since_us >= 500_000 us` with `now_mcu_us - last_valid_us <= 20_000 us`. Any `None`, non-finite sample, timestamp rollback, gap `> 20_000 us`, or excess gyro/accel resets `quiet_since_us = None` (missing IMU on `bsp-lucid-h7` or physics-less `VirtualReflexNode` always returns `false` -> `VehicleNotStationary`). Because `#163` Option R1 moved `JointBus` to `#164` and `CommandMux` rejects legged domains (`UnsupportedDomain`), `#90` adds no dead `JointBus` parameter; `#164` MUST conjunct `|vel_i| <= 0.05 rad/s` across active joints over the same `500 ms` dwell before lifting `UnsupportedDomain`.
  - *Cost / Blast radius:* Minimal (`~70` lines in `bbcore/src/imu.rs`, `24 B` accel bounds + timestamps, zero `libm`).
  - *Forecloses:* Instantaneous `< 500 ms` arming right after setting a vehicle down or arming without a working IMU.
  - *Adopter seam:* Any caller invoking `request_network_arm` feeds `StationaryDetector` at `1 kHz`; `#164` adds the joint-velocity conjunction when enabling legged domains. Doing nothing keeps `is_stationary == false` (fail-closed).
- **Option B — Single-sample gyro/accel threshold (no dwell/spread) or unused `JointBus` parameter in `#90`.**
  - *Cost / Blast radius:* Single-sample checks pass at oscillation zero-crossings; an unused `JointBus` seam repeats the dead-abstraction pattern rejected by `#163`'s Round-limit read.

### Decision 3: Shared 4-step tick ordering in `bbcore::reflex::step_inputs` and `firmware/bbpilot` wiring
- **Option A (Recommended) — Extend `bbcore::reflex::step_inputs` (`RC -> Command -> ArmRequest -> step(now_us)`) and wire `bbpilot` (`Signal` one-shot slot) + `bbsim::VirtualReflexNode` identically.**
  - *Mechanism:* `step_inputs` applies RC snapshots in arrival order, then newest `CompanionCommand`, then at most one `Option<(u64, NetworkArmRequest)>` (returning `(MuxOutput, Option<Result<(), NetworkArmReject>>)`), then `mux.step(now_us)`. `firmware/bbpilot/src/trunk.rs` stores pending `StampedArmRequest` in `ARM_REQUEST_SIGNAL` (`try_take()` consumes once); `main.rs` feeds `StationaryDetector` at `1 kHz`, supplies `trunk::is_clock_sync_recent(now_mcu_us)` + `stationary.is_stationary(now_mcu_us)`, logs reject/accept via `defmt`, keeps `board.enforce_disarmed()` (`PE6` high-Z, `McuTelemetry.armed = board.is_armed() == false`), and keeps `bsp-lucid-h7` parity.
  - *Physical outcome (`.agents/rules/safety-path.md`):* On bench firmware today actuators remain hardware-disarmed (`board.enforce_disarmed()`). In `CommandMux`/`VirtualReflexNode` (and once hardware arming is lifted): an `RcPolicy::Optional` rigid vehicle with loaded params, recent `Pong`, prior `Disarmed`, fresh neutral setpoint, `>= 500 ms` quiet IMU, and no RC arm-low veto arms into idle (`0.0` actuators; `10 s` unlaunched auto-disarm); any failed check keeps actuators off (`0.0`).
  - *Cost / Blast radius:* Small (`reflex.rs`, `bbpilot/{main,rc,trunk}.rs`, `bbsim/reflex_node.rs`); exact firmware/SITL parity.
  - *Forecloses:* Asynchronous out-of-tick arming from UART RX ISR/task context.
  - *Adopter seam:* Callers of `step_inputs` pass `None` when no arm request is pending; doing nothing fails compilation at the 3 workspace call sites (`reflex.rs`, `bbpilot/rc.rs`, `bbsim/reflex_node.rs`).
- **Option B — Call `request_network_arm` directly from `uart7_trunk_rx_task`.**
  - *Cost / Blast radius:* Races against same-tick `CompanionCommand` (risking arming into non-neutral velocity) and `RC` veto, diverges from `bbsim`, and puts `StationaryDetector` behind a cross-task mutex.

### Decision 4: Keep `MAV_CMD_COMPONENT_ARM_DISARM` denied in `bbnav::mavlink` and align docs
- **Option A (Recommended) — Keep `MAV_CMD_COMPONENT_ARM_DISARM (400)` returning `MAV_RESULT_DENIED` (`OPEN-Q-4` Option A), update the `mavlink.rs:2857` `// shortcut:` to name the remaining GCS ack/`param2 = 21196` scope (`#168`), and align `docs/ARCHITECTURE.md` §5 and `docs/architecture/control-mux-and-protocols.md`.**
  - *Cost / Blast radius:* Zero breakage to `OPEN-Q-4` tests and RAS-A `T-ARM-1`; documents Wire v7 `ArmRequest`, `StationaryDetector`, and `board.enforce_disarmed()` accurately.
  - *Forecloses:* Arming directly from a MAVLink GCS before async ack / forced-disarm rules are designed.
  - *Adopter seam:* GCS clients continue receiving `MAV_RESULT_DENIED` on `ARM_DISARM`; companion apps use `TrunkCommandHandle::request_network_arm[_for_boot]`.
- **Option B — Translate `MAV_CMD_COMPONENT_ARM_DISARM` inside `#90`.**
  - *Cost / Blast radius:* High; reopens `OPEN-Q-4`, needs MCU-to-companion arm-reject ack framing, and requires a new ruling on RAS-A `param2 = 21196` forced in-air disarm.

## Risks / Trade-offs

- **No hardware execution yet:** `firmware/bbpilot/src/main.rs:252` holds `PE6` high-Z; evidence is `modelled` / `compile-checked`.
- **Wire v6 -> v7 bump:** Companion and MCU must deploy matching Wire v7 builds (v6 rejected cleanly via `UnsupportedVersion(6)`).
- **Restarted companion `arm_seq`:** Because `CommandMux::last_arm_request_seq` persists across a single MCU boot, a restarted companion starting at `seq = 1` needs one retry (`seq = 2`) if the MCU did not reboot; safe (fail-closed) and bounded.

## Migration Plan

1. Stop at proposal/design approval (`Hold: OPEN-Q proposal awaits owner approval`) and wait for approval on the digest.
2. Implement Wire v7 + `McuTrunkEndpoint` (`bbwire`), `StationaryDetector` + `step_inputs` (`bbcore`), `bbnav::trunk` one-shot sender + `mavlink.rs` shortcut update, `bbpilot` + `bbsim` wiring, independent-oracle & precondition tests, doc/spec updates, scoped `cargo mutants`, and `task verify`; pass cross-provider review; archive and merge. Rollback: `git revert`.

## Open Questions

1. **OPEN-Q-1 (Needs approval — Recommended: Decision 1 Option A):** Confirm bumping `WIRE_PROTOCOL_VERSION` `6 -> 7` (reconciling onto merged `#163` Wire v6), adding `ArmRequestFrame { seq, mcu_session_nonce, timestamp_us }` (no wire `clock_locked`/`stationary` bools), discarding unlocked/stale/wrong-epoch one-shot requests rather than deferring, and verifying MCU `Pong` recency (`<= 1_000_000 us`) in `McuTrunkEndpoint`.
2. **OPEN-Q-2 (Needs approval — Recommended: Decision 2 Option A):** Confirm `StationaryDetector` thresholds (`500 ms` dwell, `<= 20 ms` sample age, `<= 0.08 rad/s` gyro, `||a||` within `±0.5 m/s²` of `g`, per-axis accel span `<= 0.5 m/s²`, fail-closed on missing/non-finite IMU) and placing the active-joint velocity conjunction (`|vel_i| <= 0.05 rad/s`) at the `#164` `JointBus` seam.
3. **OPEN-Q-3 (Needs approval — Recommended: Decision 3 Option A):** Confirm extending `bbcore::reflex::step_inputs` (`RC -> Command -> ArmRequest -> step(now_us)`) and wiring `firmware/bbpilot` (`ARM_REQUEST_SIGNAL`, `PE6` kept disarmed, `bsp-lucid-h7` parity) and `bbsim::VirtualReflexNode` identically.
4. **OPEN-Q-4 (Needs approval — Recommended: Decision 4 Option A):** Confirm keeping `MAV_CMD_COMPONENT_ARM_DISARM` denied in `bbnav::mavlink` (`OPEN-Q-4` Option A), updating its `// shortcut:` for remaining GCS/RAS-A scope (`#168`), and aligning `docs/ARCHITECTURE.md` §5 and `docs/architecture/control-mux-and-protocols.md`.
