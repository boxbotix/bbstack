# `bbstack` Internal Architecture: Radio Abstraction & 1 kHz Command Mux

## 1. Crate Boundaries (`bbstack` Workspace)

To keep the STM32H743 firmware small, deterministic, and completely decoupled from IP networking, MAVLink v2, or transport cryptography, `bbstack` splits responsibilities across strict `#![no_std]` bare-metal and Linux `std` crate boundaries:

* **`crates/bbcore` (`#![no_std]`, `#![forbid(unsafe_code)]`, zero heap):** Pure math & deterministic state machines shared identically between Cortex-M7 (`bbpilot`) and host SITL (`bbsim`): 24-state SymForce EKF (`M2.1`), cascaded Attitude/Rate PIDs & surface controllers, 4-state `CommandMux` (`P1..P4`), and multi-domain `SafeEnvelope` control-allocation mixers.
* **`crates/bbwire` (`#![no_std]`, `#![forbid(unsafe_code)]`):** Shared `serde` + `postcard` + COBS board-to-board framing (`WireEnvelope`, `CompanionCommand`, `CompanionMode`, `McuTelemetry`, `LinkStatus`, `Ping`/`Pong`), `CRC-32C` integrity, and four-timestamp `ClockSync` compiled into both the STM32H743 and the CM5 Linux companion.
* **`crates/bbcrsf` (`#![no_std]`, `#![forbid(unsafe_code)]`):** Unified `420,000` baud serial RC parser, link-quality tracker (`McuRcEndpoint`), and telemetry packer supporting both **ImmersionRC / Orqa `GHST`** (12-bit primary flight channels + multiplexed aux banks, single-wire half-duplex) and **ExpressLRS / TBS `CRSF`** (11-bit `0x16` packed channels + `0x14` `LinkStatistics`, full-duplex). Both normalize into an identical `RcMuxSnapshot` / `bbcore::CrsfInput` struct before reaching `CommandMux`.
* **`firmware/bbpilot` (`#![no_std]`, `embassy-stm32`):** Bare-metal MCU flight/helm binary on the ARK FPV (`STM32H743IIK6`, `bsp-ark-h7`). Houses `SPI1` DMA IMU sampling, `UART7` DMA companion trunk, `USART6` DMA RC ingest, `TIM5`/`TIM8`/`TIM4` actuator timers, Bank 2 Flash parameter storage, and `FDCAN1` (`M2.2`). *(Watchdog/fault-handler hardening tracked in `#36`.)*
* **`crates/bbnav` (`std`, `tokio` on CM5 8GB/32GB):** Companion mission & trajectory orchestrator, async `/dev/ttyAMA3` `bbwire` trunk, `.mcap` flight logger + Foxglove WebSocket server (`M0.4`), and clean-room zero-dependency **MAVLink v2 (`0xB1`)** edge codec (`bbnav::mavlink`).
* **`crates/bblink` (`std`, `tokio` on CM5 & ground nodes):** Authenticated IP/UDP C2 transport daemon behind the node's mesh router (ground-node IPC contract approved in `#128`, amended by `comms-pivot-ip-mesh` → `openspec/specs/bblink-ipc/spec.md`, implemented in `#168`) owning the cross-node RF framing and its keys, the optional `0600` Unix stream IPC to `bbops` (Channel 0 `uxs` C2/telemetry only; peer COP sync travels over the mesh IP network outside `bblink`), and adaptive `TeleopVelocity` (`300 ms` deadman). Mesh formation and link encryption are router configuration outside the workspace.
* **`crates/bbsim` (`std` on host):** Deterministic 6-DOF Quad/Rover/USV SITL physics engine (`SitlVehicle`) and the workspace's one simulated MCU (`VirtualReflexNode`): the firmware's `McuTrunkEndpoint`, `McuRcEndpoint` and shared `bbcore::reflex::step_inputs` tick behind raw byte streams. `bbnav` depends on it: `bbnav soak` and `bbnav fault-soak` drive `CompanionTrunkCore` against it (#47).

---

## 2. Pluggable Safety Radio Layer (`GHST` vs. `ELRS / CRSF`)

```mermaid
flowchart LR
    subgraph Hardware ["ARK FPV RC Port (USART6 @ 420k 8N1)"]
        GHST_HW["Ghost Átto RX (Pin 3 PC6 Half-Duplex)"]
        ELRS_HW["ELRS / CRSF 2.4GHz RX (Pin 2 PC7 RX + Pin 3 PC6 TX Full-Duplex)"]
    end

    subgraph Driver ["crates/bbcrsf (Fixed ParamBlock Default or Opt-In Disarmed Auto-Scan)"]
        GHST_DEC["GhstParser + GhstLinkTracker: 12-bit CH1-4 + Aux, CRC-8 (0xD5), 0x23/0x25-0x26 TX"]
        CRSF_DEC["CrsfParser + CrsfLinkTracker: 11-bit 0x16 16-ch, 0x14 LQ/RSSI, 0x08/0x02/0x21 TX"]
    end

    NORM["RcMuxSnapshot -> bbcore::CrsfInput (roll/pitch/yaw [-1..1], throttle [0..1], arm_sw, override_sw, lq 0..100, real last_frame_us & last_link_stats_us)"]

    GHST_HW <--> GHST_DEC
    ELRS_HW <--> CRSF_DEC
    GHST_DEC --> NORM
    CRSF_DEC --> NORM
```

* **Zero GNC Impact on Radio Swap & Direct Decode-to-Mux Delivery:** Switching a vehicle build between Orqa/Ghost and 2.4 GHz ELRS/Tracer requires zero GNC changes. `RcReceiverMode` (`ParamBlock` byte `40`) defaults to fixed `GhstHalfDuplex` (`raw = 1`); modes `2` (`CrsfFullDuplex`) and `3` (`GhstHalfDuplexSwapped`) pin the alternate wiring topologies, while legacy/opt-in `Auto` (`raw = 0`, preserved for `BBPM` v1/v2 compatibility and Gate 2 bench swaps) passively scans 1-wire half-duplex `GHST` and 2-wire full-duplex `CRSF` (`250 ms` dwell, `> 1,000 ms` silence unlock) **only while disarmed**. `McuRcEndpoint::ingest_rx_bytes` delivers every decoded raw `RcMuxSnapshot` directly to `CommandMux::update_crsf` via `RcMuxSnapshot::to_crsf_input(&RcChannelMap)` (`RcChannelMap::AETR_DEFAULT` in firmware and `bbsim::VirtualReflexNode`) in wire arrival order via a caller-supplied sink—with zero intermediate pending queue or overflow ceiling. Single-source freshness constants live in `bbcore::mux` (`150 ms` channel timeout, `150 ms` GHST / `300 ms` CRSF link-stats timeout, immediate `link_quality == 0` disconnect), evaluated inclusively on real `last_frame_us` and `last_link_stats_us` timestamps. *(Note: `bbcrsf` includes the telemetry encoders today; `USART6` TX injection on `bbpilot` stays passive RX-only until `M2.2` battery/GNSS sources are active.)*

---

## 3. Deterministic 1 kHz Priority Command Multiplexer (`CommandMux`)

Evaluated on every `1 kHz` reflex tick inside `bbcore::CommandMux` (plus immediate wake on `USART6` RC edges in `bbpilot`). Inbound `bbwire::CompanionCommand` frames convert at `CommandMux::update_companion_command` into `bbcore`-owned authority-indexed sum types (`MuxCommand`, `SafeDemand`), and `CommandMux::step` computes **two independent, orthogonal states** on every tick:

* **`MuxOutput::authority()` (`MuxCommand::authority()` `P1 > P2 > P3 > P4`, exported as `McuTelemetry.active_authority`):** Selected purely from input freshness and override-switch state, **whether `armed` is `true` or `false`**. For example, a fresh RC frame (`<= 150 ms`, `link_quality > 0`) with `override_switch_active == true` and `arm_switch_active == false` selects `DirectCrsfOverride` (`P1`) while `armed` remains `false`; at current `HEAD`, if RC later expires (`> 150 ms`), `armed` clears to `false` while a fresh companion command still selects `CompanionTeleop` (`P2`) or `CompanionAutonomous` (`P3`).
* **`MuxOutput.armed` (`bool` safety latch, gating `MuxOutput::safe_envelope()`):** Whenever `!armed` (or `MuxCommand::CompanionAutonomous(AutonomousAction::Disarm)`), `SafeEnvelope` selects `SafeDemand::Disarmed` (zero motion across all domains) while preserving `SafeEnvelope::authority()` for telemetry diagnostics. *(Bench note: on `firmware/bbpilot`, `McuTelemetry.armed` reports hardware `board.is_armed()`, which stays `false` while `PE6` `nARMED` is held high-Z pre-`M2.1`/`#31`–`#36`; `SafeEnvelope::is_armed()` is logged at `1 Hz` in `defmt::debug!` as `mux_armed`.)*

### A. `ControlAuthority` Arbitration (`P1 > P2 > P3 > P4` — Independent of `armed`)

```mermaid
stateDiagram-v2
    state "P1 — DirectCrsfOverride (GHST / CRSF — Override SW ON, LQ > 0, age <= 150ms)" as P1
    state "P2 — CompanionTeleop (Override OFF/stale, HB <= 200ms, TeleopVelocity)" as P2
    state "P3 — CompanionAutonomous (Override OFF/stale, HB <= 200ms, Non-Teleop age <= 200ms)" as P3
    state "P4 — McuFailsafe ([HEAD] FailsafeAction HoldPosition | [#32 Proposed] Quad descent / Rover brake / Boat zero-thrust)" as P4

    [*] --> P4
    P4 --> P1 : Override SW ON + RC Fresh (<= 150ms, LQ > 0, arm_sw true or false)
    P3 --> P1 : Override SW ON + RC Fresh (<= 150ms, LQ > 0)
    P2 --> P1 : Override SW ON + RC Fresh (<= 150ms, LQ > 0)

    P4 --> P3 : P1 Inactive + CM5 HB & Non-Teleop Cmd <= 200ms
    P4 --> P2 : P1 Inactive + CM5 HB <= 200ms + TeleopVelocity
    P3 --> P2 : P1 Inactive + CM5 sends TeleopVelocity (HB <= 200ms)
    P2 --> P2 : TeleopVelocity age > 300ms (HB <= 200ms) -> Clamp 0.0 m/s Deadman
    P2 --> P3 : P1 Inactive + CM5 sends Non-Teleop Mode (age <= 200ms, HB <= 200ms)

    P3 --> P4 : P1 Inactive + CM5 HB or Cmd > 200ms (or NaN/Inf)
    P2 --> P4 : P1 Inactive + CM5 HB > 200ms (or NaN/Inf)

    P1 --> P2 : Override SW OFF (or [HEAD] / [#31 RC-Optional] RC > 150ms) + CM5 Teleop (HB <= 200ms)
    P1 --> P3 : Override SW OFF (or [HEAD] / [#31 RC-Optional] RC > 150ms) + CM5 Cmd & HB <= 200ms
    P1 --> P4 : [HEAD] Override OFF or RC > 150ms w/o Fresh CM5 | [#31 Proposed] Armed RC > 150ms (RC-Required)
```

### B. `armed` Safety Latch Lifecycle (`MuxOutput.armed` — Zero-Motion Gate)

```mermaid
stateDiagram-v2
    state "DISARMED — SafeDemand Disarmed = 0.0 (authority P1..P4 still reported)" as DISARMED
    state "ARMED — SafeEnvelope passes active P1..P4 SafeDemand" as ARMED

    [*] --> DISARMED
    DISARMED --> ARMED : Clean RC Cycle (arm_sw false -> true at neutral domain propulsion, RC <= 150ms, LQ > 0)
    DISARMED --> ARMED : [RC-Optional Rigid Only, #31 / #90] Wire v7 one-shot ArmRequest (current boot nonce, preserved intent timestamp, recent sent-Pong echo, HB <= 200ms, prior companion Disarmed, fresh neutral setpoint, 500ms IMU stillness proxy, no RC arm-low veto or active RC override)

    ARMED --> DISARMED : RC arm_sw == false (or non-P1 AutonomousAction Disarm [HEAD] / on-ground Disarm [#31])
    ARMED --> DISARMED : [HEAD] RC > 150ms or LQ == 0 (clears latch immediately even if authority is P2/P3)
    ARMED --> ARMED : [#31 Proposed] RC > 150ms keeps armed = true (runs P4 on RC-Required, or keeps P2/P3 on RC-Optional)
    ARMED --> DISARMED : [#31/#32 Proposed] P4 Touchdown / Rover Stop / Boat Zero-Thrust (or ~10s armed-on-ground idle)
```

### Key Arbitration & Safety Laws ([`ARCHITECTURE.md §5`](../ARCHITECTURE.md#5-rf-spectrum--adaptive-mesh-teleop))

1. **Decoupled `300 ms` Teleop Deadman vs. `200 ms` Companion Trunk Timeout:**
   * When `DirectCrsfOverride` (`P1`) is inactive and `CompanionMode::TeleopVelocity` goes stale (`> 300 ms`) while `bbnav`'s `40 Hz` `Ping` heartbeats remain fresh (`<= 200 ms`), `CommandMux` stays in **`CompanionTeleop` (`P2`)** (`MuxCommand::CompanionTeleop { velocity: VelocitySetpoint::ZERO, deadman_active: true }`) and clamps velocity setpoints to exact `0.0 m/s` (`0.0 rad/s`).
   * When `DirectCrsfOverride` (`P1`) is **inactive** (Override switch OFF or RC stale/unlinked), if the companion UART trunk goes silent for **`> 200 ms`** (`> 200,000 us`; `<= 200 ms` remains fresh) or sends a non-finite (`NaN`/`±Inf`) mode, authority drops immediately to **`McuFailsafe` (`P4`)** and increments `to_mcu_failsafe`. While `P1` is **active** (`<= 150 ms` fresh RC, `link_quality > 0`, `override_switch_active == true`), `P1` preempts companion trunk loss continuously without entering `P4` or incrementing `to_mcu_failsafe`.
2. **Implemented Safety Architecture (`#31` / `#32` / `#85` / `#88` / `#90`):**
   * **RC Loss While Armed & RC-Optional Arming (`#31` / `#90`):** Losing the `2.4 GHz` link while armed **never cuts motors directly**—by default (RC-required vehicle) authority drops to **`P4` (`McuFailsafe`)** to execute a controlled domain failsafe, while on a provisioned **RC-optional vehicle** a healthy companion retains `P2`/`P3` authority and can arm rigid domains via Wire v7 one-shot `CompanionFrame::ArmRequest` (verified on the MCU against `mcu_session_nonce`, wrapping half-range `seq_is_newer` with `HelloFrame::last_arm_seq` restart floor, bounded `<= 2 ms` future-timestamp tolerance, current-session sent-`Pong` echo membership/age, prior companion `Disarmed`, fresh neutral setpoint, `500 ms` `ImuSession`-fed `StationaryDetector` stillness proxy, and absence of an RC arm-low veto or fresh active RC override `override_switch_active == true`, even with centered sticks at level rest; rejected requests never alter arming state and `AlreadyArmed` never cuts propulsion, while independent RC arming and already-armed `P1` takeover remain intact). When RC returns with the Override switch ON, `P1` resumes immediately without re-cycling the arm switch.
   * **`P4` Domain Failsafe Actions (`#32`):** Implemented `P4` actions are **Quad** attitude-only level descent → touchdown/timeout disarm, **Rover** zero-throttle brake → timeout disarm, and **Boat** zero thrust → timeout disarm (with pre-launch `P4` disarming immediately). On hardware bench builds, `firmware/bbpilot` keeps physical `PE6` `nARMED` floating high-Z (`board.enforce_disarmed()`) until hardware arming is lifted; `#164` adds legged `JointBus` and zero-joint-velocity stationary gating.
