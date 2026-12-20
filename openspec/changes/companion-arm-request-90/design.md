# Design: Companion one-shot ArmRequest frame and MCU stationary/clock-sync gating

## Context

Inventory opened this session (`origin/main` at `4fdb17a`; `#31`, `#85`, `#88`, `#90`, `#163`, `docs/ARCHITECTURE.md` §5):

- `crates/bbwire/src/lib.rs:58,243-255`, `frame.rs:11-28`, `build_support.rs:171-257`: `WIRE_PROTOCOL_VERSION = 6` (`#163` merged); `HelloFrame` carries `(wire_version, schema_hash, build_id, session_nonce)`; `CompanionFrame` has only `Command`, `Ping`, `Hello`; `MAX_RAW_PAYLOAD_LEN = 244`.
- `crates/bbwire/src/trunk.rs:212-263,305-316,423-506,529-559`: `McuTrunkEndpoint` checks `cmd.mcu_session_nonce == self.session_nonce`, surfaces `latest_command` only for `CompanionFrame::Command`, and encodes `Pong` (`t3_mcu_tx_us`) and `Hello`, but retains no sent-`Pong` history and handles no arm-request frame.
- `crates/bbcore/src/mux.rs:563-586,1156-1168,1260-1275,1300-1384`: `CommandMux::request_network_arm(rx_us, NetworkArmRequest)` checks loaded params, rigid domain, `RcPolicy::Optional`, monotonic `last_arm_request_seq`, `!armed` (returning `AlreadyArmed` without altering state or propulsion; `disarm_now` clears `has_launched`), `#88` `<= rx_us + 2_000` and `<= 200_000 us` freshness, fresh RC veto/override idle, `clock_locked && heartbeat_fresh`, `seen_companion_disarm`, neutral setpoint, and `vehicle_stationary`.
- `crates/bbcore/src/imu.rs:41,74-141` & `crates/bbdrv/src/imu.rs:824-860`: `ImuSample`, `STANDARD_GRAVITY_M_S2 = 9.806_65`, `ImuTelemetryTracker`, and `ImuSession` exist with zero stationary detector (`bbcore` has no `libm`).
- `crates/bbcore/src/reflex.rs:16-30`, `firmware/bbpilot/src/{main.rs:107-120,225-285,trunk.rs:148-167,rc.rs:82-104}`, `bsp/{ark_h7.rs:714-795,1398-1410,lucid_h7.rs:124-156}`, `crates/bbsim/src/reflex_node.rs:46-66,162-240`: firmware and `VirtualReflexNode` share `bbcore::reflex::step_inputs` (`RC -> Command -> step`); neither invokes `request_network_arm`; `main.rs:252` keeps `board.enforce_disarmed()`.
- `crates/bbnav/src/trunk.rs:772-920,1011-1035,1315-1392,1957-2020`, `mavlink.rs:2856-2859`, `docs/ARCHITECTURE.md:112`, `docs/architecture/{control-mux-and-protocols.md:72-102,ras-a-iop-v1.2-assessment.md:112}`: `CompanionTrunkCore` preserves `staged_at_companion_us` across queueing and gates writes on `boot_session_epoch`; `mavlink.rs:2857` denies `MAV_CMD_COMPONENT_ARM_DISARM` under `#90`.

## Goals / Non-Goals

- **Goals:** Deliver Wire v7 `ArmRequestFrame` and `HelloFrame::last_arm_seq` restart recovery (`bbwire`, `bbnav::trunk`), MCU sent-`Pong` delivery/recency verification (`McuTrunkEndpoint`), intent-timestamp-preserving one-shot companion encoding, MCU-side `StationaryDetector` fed by `ImuSession` (`bbcore::imu`), shared 4-step tick ordering in `bbcore::reflex::step_inputs` wired into `firmware/bbpilot` and `bbsim::VirtualReflexNode`, precondition-rejection tests (including dropped/over-RTT `Pong`, `#88` future-timestamp, restart recovery, and `AlreadyArmed` in-flight preservation), and doc alignment.
- **Non-Goals:** Lifting `board.enforce_disarmed()` (`PE6` high-Z), `JointBus` / legged arming and joint-velocity tolerance (`#164`), MAVLink `ARM_DISARM` translation (`OPEN-Q-4` / `#168`), or hardware-measured flight arming.

## Decisions

### Decision 1: Wire v7 `ArmRequestFrame`, MCU Pong-delivery evidence, intent timestamp, and restart recovery (`bbwire`, `bbnav::trunk`)
- **Option A (Recommended) — Bump `WIRE_PROTOCOL_VERSION` `6 -> 7`, add `ArmRequestFrame { seq, mcu_session_nonce, timestamp_us, sync_ping_seq, sync_t3_mcu_us }` and `HelloFrame::last_arm_seq: Option<u32>`, and preserve original request intent time across queueing.**
  - *Mechanism:* Reconciles the 2026-12-17 ruling onto merged `#163` Wire v6 (`4fdb17a`). Max payload is `36 B <= 244 B` (`<= 48 B` COBS). Wire carries no `clock_locked`/`vehicle_stationary` booleans.
  - *Clock-sync evidence boundary:* On `CompanionTrunkCore`, `ClockSync::observe` updates `last_accepted_pong = Some((ping_seq, t3_mcu_tx_us))` **only** when a `Pong` is received and passes RTT/monotonic checks (dropped or over-RTT `Pong`s never update it, and lock expiry `> 1_000_000 us` clears it). `McuTrunkEndpoint` retains a 48-slot current-session sent-`Pong` ring (`> 1 s` at `40 Hz`, cleared in-place on `reset`, `reseed_session_nonce`, and changed companion `Hello.session_nonce`) and verifies exact `(sync_ping_seq, sync_t3_mcu_us)` presence plus `sync_t3_mcu_us <= now_mcu_us` and `now_mcu_us - sync_t3_mcu_us <= DEFAULT_MAX_SYNC_AGE_US`. This proves to the MCU that a current-session `Pong` actually crossed the wire within `1 s` (so a dropped `Pong` or stale sync cannot pass local Pong recency), while RTT filtering remains enforced by `CompanionTrunkCore::ClockSync` (explicitly tested for both dropped and excessive-RTT `Pong`s).
  - *Intent timestamp preservation:* `TrunkCommandHandle::request_network_arm[_for_boot]` captures `requested_at_companion_us = now_companion_us()` at submission; `CompanionTrunkCore::encode_arm_request(now_companion_us, requested_at_companion_us, out)` enforces `requested_at_companion_us <= now_companion_us` and `scale_interval_upper_bound_us(now - requested_at) <= 200_000 us`, translates `timestamp_us = companion_to_mcu_lower_bound_us(requested_at_companion_us)` (never re-stamping to encode time), and discards unlocked, stale, aged, or wrong-epoch requests without deferred retry.
  - *Restart recovery without weakening replay rejection:* `McuTrunkEndpoint` drops `ArmRequest` with `mcu_session_nonce != self.session_nonce` silently, tracks monotonic `last_arm_seq: Option<u32>` per MCU boot (never reset on `200 ms` silence or companion `Hello`, rejecting replays before `CommandMux` while `CommandMux::last_arm_request_seq` stays strictly monotonic), surfaces `latest_arm_request` without refreshing `latest_command`, and advertises `last_arm_seq` in `McuFrame::Hello` (`HelloFrame::last_arm_seq`; `None` from companion). A restarted companion ingests `McuFrame::Hello` (required before encoding any arm request), advances its `next_arm_seq` floor to `hello.last_arm_seq` (never rolling backward on older in-flight `Hello`s), and sends `floor.wrapping_add(1)` on its first attempt whether the prior count was `1`, `16`, or `u32::MAX`, while every earlier sequence stays permanently rejected.
  - *Cost / Blast radius:* Low; bumps `WIRE_PROTOCOL_VERSION = 7`, adds one optional field to `HelloFrame` and one variant to `CompanionFrame`.
  - *Forecloses:* Wire v6/v7 interop (`UnsupportedVersion(6)` pre-deserialize).
  - *Adopter seam:* Companion callers invoke `request_network_arm[_for_boot]` after `Disarmed` then neutral setpoint; doing nothing leaves RC-optional vehicles safely disarmed and rejects Wire v6 peers.
- **Option B — Local MCU Pong-encode timer only, encode-time re-stamping, or resetting `last_arm_request_seq` on companion `Hello`.**
  - *Cost / Blast radius:* Local Pong-encode timer passes even when every `Pong` was dropped; re-stamping makes a queued old arm intent look fresh; resetting `last_arm_request_seq` on `Hello` weakens replay protection, whereas not advertising `last_arm_seq` breaks restart recovery for any `last_arm_request_seq > 1`.

### Decision 2: MCU `StationaryDetector` from `ImuSession` quietness & `#164` `JointBus` seam (`crates/bbcore/src/imu.rs`)
- **Option A (Recommended) — Pure `#![no_std]` `StationaryDetector` (zero `libm`) requiring `500 ms` continuous quietness and `<= 20 ms` freshness; defer zero-joint-velocity tolerance to `#164`.**
  - *Mechanism:* Fed every `1 kHz` `(now_mcu_us, Option<ImuSample>)` poll in `bbpilot` (`ImuSession`) and `VirtualReflexNode` (`SitlVehicle`). Quiet iff: finite sample, `max(|gx|,|gy|,|gz|) <= 0.08 rad/s`, squared norm `||a||²` within `[(g-0.5)², (g+0.5)²]` (`g = 9.806_65 m/s²`, slope-agnostic), per-axis `[min, max]` spread `<= 0.5 m/s²` across the dwell, and `now_mcu_us - quiet_since_us >= 500_000 us` with `now_mcu_us - last_valid_us <= 20_000 us`. Any `None`, non-finite sample, rollback, gap `> 20_000 us`, or excess motion resets `quiet_since_us = None` (missing IMU on `bsp-lucid-h7` or physics-less `VirtualReflexNode` always returns `false` -> `VehicleNotStationary`). Because `#163` Option R1 moved `JointBus` to `#164` and `CommandMux` rejects legged domains (`UnsupportedDomain`), `#90` adds no dead `JointBus` parameter or joint-velocity constant; `#164` MUST require zero joint velocity when `JointBus` becomes active (selecting its hardware-calibrated tolerance there) before lifting `UnsupportedDomain`.
  - *Cost / Blast radius:* Minimal (`~70` lines in `bbcore/src/imu.rs`, `24 B` accel bounds + timestamps, zero `libm`).
  - *Forecloses:* Arming `< 500 ms` after handling or arming without a working IMU.
  - *Adopter seam:* Callers feed `StationaryDetector` at `1 kHz`; `#164` adds zero-joint-velocity gating when `JointBus` becomes active. Doing nothing keeps `is_stationary == false` (fail-closed).
- **Option B — Single-sample gyro/accel check (no dwell/spread) or pre-choosing a joint-velocity threshold in `#90`.**
  - *Cost / Blast radius:* Single-sample checks pass at oscillation zero-crossings; fixing a joint-velocity constant before `DxlUartBus` exists risks uncalibrated churn in `#164`.

### Decision 3: Shared 4-step tick ordering in `bbcore::reflex::step_inputs` and `firmware/bbpilot` wiring
- **Option A (Recommended) — Extend `bbcore::reflex::step_inputs` (`RC -> Command -> ArmRequest -> step(now_us)`) and wire `bbpilot` (`ARM_REQUEST_SIGNAL`) + `bbsim::VirtualReflexNode` identically.**
  - *Mechanism:* `step_inputs` applies pending RC snapshots in arrival order, then newest `CompanionCommand`, then at most one `Option<(u64, NetworkArmRequest)>` (returning `(MuxOutput, Option<Result<(), NetworkArmReject>>)`), then `mux.step(now_us)`. `firmware/bbpilot/src/trunk.rs` stores pending `StampedArmRequest` in `ARM_REQUEST_SIGNAL` (`try_take()` consumes once); `main.rs` feeds `StationaryDetector` at `1 kHz`, verifies `(sync_ping_seq, sync_t3_mcu_us)` via `trunk::is_arm_clock_sync_confirmed`, logs reject/accept via `defmt`, keeps `board.enforce_disarmed()` (`PE6` high-Z, `McuTelemetry.armed = board.is_armed() == false`), and keeps `bsp-lucid-h7` parity.
  - *Physical outcome (`.agents/rules/safety-path.md`):* On bench firmware today actuators remain hardware-disarmed (`board.enforce_disarmed()`). In `CommandMux`/`VirtualReflexNode` (and once hardware arming is lifted): an `RcPolicy::Optional` rigid vehicle meeting all `#31` preconditions arms into idle (`0.0` actuators; `10 s` unlaunched auto-disarm). A rejected request does not change arming state. A disarmed vehicle remains off absent independent RC arming. `AlreadyArmed` does not cut propulsion.
  - *Cost / Blast radius:* Small (`reflex.rs`, `bbpilot/{main,rc,trunk}.rs`, `bbsim/reflex_node.rs`); exact firmware/SITL parity.
  - *Forecloses:* Out-of-tick arming from UART RX task context.
  - *Adopter seam:* Callers of `step_inputs` pass `None` when no arm request is pending; doing nothing fails compilation at the 3 call sites (`reflex.rs`, `bbpilot/rc.rs`, `bbsim/reflex_node.rs`).
- **Option B — Call `request_network_arm` directly from `uart7_trunk_rx_task`.**
  - *Cost / Blast radius:* Races against same-tick `CompanionCommand` and `RC` veto, diverges from `bbsim`, and puts `StationaryDetector` behind a cross-task mutex.

### Decision 4: Keep `MAV_CMD_COMPONENT_ARM_DISARM` denied in `bbnav::mavlink` and align docs
- **Option A (Recommended) — Keep `MAV_CMD_COMPONENT_ARM_DISARM (400)` returning `MAV_RESULT_DENIED` (`OPEN-Q-4` Option A), update `mavlink.rs:2857` `// shortcut:` (`#168`), and align `docs/ARCHITECTURE.md` §5 and `docs/architecture/control-mux-and-protocols.md`.**
  - *Cost / Blast radius:* Zero breakage to `OPEN-Q-4` tests and RAS-A `T-ARM-1`; documents Wire v7 `ArmRequest`, `StationaryDetector`, and `board.enforce_disarmed()`.
  - *Forecloses:* Arming from a MAVLink GCS before async ack / forced-disarm rules are designed.
  - *Adopter seam:* GCS clients keep getting `MAV_RESULT_DENIED`; companion apps use `TrunkCommandHandle::request_network_arm[_for_boot]`.
- **Option B — Translate `MAV_CMD_COMPONENT_ARM_DISARM` inside `#90`.**
  - *Cost / Blast radius:* High; reopens `OPEN-Q-4`, requires MCU arm-reject wire ack framing, and requires a new ruling on RAS-A `param2 = 21196` forced in-air disarm.

## Risks / Trade-offs

- **No hardware execution yet:** `firmware/bbpilot/src/main.rs:252` holds `PE6` high-Z; evidence is `modelled` / `compile-checked`.
- **Wire v6 -> v7 bump:** Companion and MCU must deploy matching Wire v7 builds (v6 rejected cleanly via `UnsupportedVersion(6)`).
- **Clock-sync trust boundary:** Echoing `(sync_ping_seq, sync_t3_mcu_us)` proves MCU `Pong` delivery and `< 1 s` recency to the MCU; RTT rejection (`rtt <= max_rtt_us`) remains enforced by `CompanionTrunkCore::ClockSync` because the MCU cannot observe companion `t4 - t1`.

## Migration Plan

1. Stop at proposal/design approval (`Hold: OPEN-Q proposal awaits owner approval`) and wait for approval on the refreshed digest.
2. Implement Wire v7 + `HelloFrame::last_arm_seq` + `McuTrunkEndpoint` sent-`Pong` ring (`bbwire`), `StationaryDetector` + `step_inputs` (`bbcore`), `bbnav::trunk` intent-preserving one-shot sender + restart recovery + `mavlink.rs` shortcut update, `bbpilot` + `bbsim` wiring, independent-oracle & precondition tests, doc/spec updates, scoped `cargo mutants`, and `task verify`; pass cross-provider review; archive and merge. Rollback: `git revert`.

## Open Questions

1. **OPEN-Q-1 (Needs approval — Recommended: Decision 1 Option A):** Confirm Wire v7 (`6 -> 7`), `ArmRequestFrame` echoing accepted `(sync_ping_seq, sync_t3_mcu_us)` against `McuTrunkEndpoint`'s 48-slot sent-`Pong` ring, preserving `requested_at_companion_us` across queueing (discarding aged/unlocked/stale/wrong-epoch requests), and advertising `HelloFrame::last_arm_seq` for zero-retry restart recovery without resetting `last_arm_request_seq`.
2. **OPEN-Q-2 (Needs approval — Recommended: Decision 2 Option A):** Confirm `StationaryDetector` thresholds (`500 ms` dwell, `<= 20 ms` sample age, `<= 0.08 rad/s` gyro, `||a||` within `±0.5 m/s²` of `g`, per-axis accel span `<= 0.5 m/s²`, fail-closed on missing/non-finite IMU) while leaving the zero-joint-velocity tolerance to `#164` when `JointBus` becomes active.
3. **OPEN-Q-3 (Needs approval — Recommended: Decision 3 Option A):** Confirm extending `bbcore::reflex::step_inputs` (`RC -> Command -> ArmRequest -> step(now_us)`) with the explicit invariant that a rejected request never changes arming state and `AlreadyArmed` never cuts propulsion, keeping `board.enforce_disarmed()` and `bsp-lucid-h7` parity.
4. **OPEN-Q-4 (Needs approval — Recommended: Decision 4 Option A):** Confirm keeping `MAV_CMD_COMPONENT_ARM_DISARM` denied in `bbnav::mavlink` (`OPEN-Q-4` Option A), updating its `// shortcut:` (`#168`), and aligning `docs/ARCHITECTURE.md` §5 and `docs/architecture/control-mux-and-protocols.md`.
