# `bbstack` Gate-1 Hardware Bench Verification Runbook & Evidence Record (#168)

Records the reproducible Gate-1 Unified BrainBox (`ARK Just A Pi` CM5 + `ARK FPV` `STM32H743IIK6`) bench verification procedure, pass/fail bounds, host `modelled` / `compile-checked` baselines, firmware prerequisites, and pending physical `measured` evidence slots for issue [#168](https://github.com/boxbotix/bbstack/issues/168) (`M2: Gate 1`). Planned per-node router: GW7200 with GW16167, running batman-adv on OpenWrt, unverified pending a three-node bench check.

Evidence labels strictly follow [`.agents/rules/safety-path.md`](../../.agents/rules/safety-path.md):
- **`measured`**: executed on physical bench hardware with exact commit SHA, binary SHA-256, and captured log/oscilloscope artifact recorded below.
- **`modelled`**: host simulation (`bbsim::VirtualReflexNode`, `tokio::io::duplex`, paused Tokio time) or wire/bus arithmetic.
- **`compile-checked`**: verified to build, link, and pass ELF/boundary gates without physical hardware execution.

> [!IMPORTANT]
> **Hardware Capture Status (`PR #207` `Addresses #168`):** PR `#207` lands the verified `crates/bblink` + `crates/bbnav` software integration, end-to-end host tests, and this labelled runbook independently while **keeping `#168` open** until all four physical `measured` captures below are run and recorded on the attached Gate-1 bench rig. No entry below claims hardware measurement for unrun tests.

---

## 1. Gate-1 Bench Hardware & Firmware Prerequisites

- **FMU (`bbpilot`):** `ARK Electronics FPV` (`STM32H743IIK6`, Rev V, `IIM-42653` `SPI1` IMU, `UART7` `RTS`/`CTS`, `USART1` `2,000,000` bps `PB6`/`PB7` DMA + `PB8`/`PB9` tri-state turnaround via `TI SN74LV125AN` on `GPS` header, `USART6` `420,000` bps `GHST` 1-wire RC).
- **Companion (`bbnav` + `bblink`):** `ARK Just A Pi` + Raspberry Pi CM5 (`aarch64` Linux, `/dev/ttyAMA3` `8N1` `RTS`/`CTS`, plain IP/UDP over the node mesh router). Planned per-node router: GW7200 with GW16167, running batman-adv on OpenWrt, unverified pending a three-node bench check.
- **Actuators:** `13x ROBOTIS DYNAMIXEL XL430-W250-T` (`IDs 1..=13`, `Return Delay Time = 5` / `10 us`, `11.1 V` 3S rail) for `PhoneBot` Biped; Indoor Rover chassis for rigid-body parity.
- **Bench Power Isolation:** Keep board-side `TELEM` Pin 1 (`+5 V`) unpopulated (5-wire crossover `TX`/`RX`/`CTS`/`RTS`/`GND` only per [`docs/hardware/bench-wiring.md`](bench-wiring.md)).

### Mandatory Stock-Firmware Prerequisites Before Physical Checks
Stock `main` firmware (`firmware/bbpilot`) is deliberately kept in safe bench-bringup mode and does **not** satisfy Checks 1, 3, or 4 out of the box. Confirm each prerequisite against FMU startup logs and captured frames before executing the corresponding check:

1. **`HighSpeed3M` UART7 Baud Provisioning (gates Check 1, 3, 4 at `3,000,000` bps):**
   - `bbcore::param` defaults to `921,600` bps (`crates/bbcore/src/param.rs:233-246`).
   - Provision `TrunkBaudProfile::HighSpeed3M` (`3,000,000` bps) into FMU flash parameters before running `bbnav hitl-soak --baud 3000000` or `bbnav trunk --baud 3000000`, and verify the FMU startup `Hello` + `McuTelemetry` confirm `ParamLoadStatus::Loaded` at `3,000,000` bps.
2. **Firmware `JointTelemetry` Emission & Valid Rail VBUS Telemetry (gates Check 3 and Check 4):**
   - Stock `firmware/bbpilot/src/trunk.rs:206-216` calls `bbwire::McuTrunkEndpoint::encode_next_outbound` (`crates/bbwire/src/trunk.rs:717-735`), which emits `Pong`, `Hello`, and `McuTelemetry` only; without `JointTelemetry` frames emitted from the `USART1` DXL loop, `bbnav`'s `PolicySupervisor` fails closed with `MissingJointTelemetry`.
   - Stock `firmware/bbpilot/src/bsp/ark_h7.rs:1863` currently reports `vbus_mv = 0` (placeholder rail reading).
   - Before running Check 3 (`50 Hz` ONNX cadence on physical hardware) or Check 4 (tethered live walk), verify captured FMU frames include live `JointTelemetry` (`active_mask == 0x1fff` for 13-DoF Biped, finite joint positions/velocities, zero fault codes) and calibrated rail `vbus_mv` readings from separately approved firmware support.
3. **Physical `PE6` / Torque-Enable Arming Gate (gates Check 4 live tethered walk):**
   - On stock firmware, `board.enforce_disarmed()` (`firmware/bbpilot/src/main.rs:346`) keeps physical `PE6` (`nARMED`) high-Z and DXL `Torque Enable = 0` (`0 W`).
   - Check 4 requires separately approved firmware arming/actuator-output support (`PROVENANCE.md` + `.agents/rules/safety-path.md` `design` track) verified on a tethered bench harness with an independent physical power kill switch before enabling motor torque.

---

## 2. Summary Matrix

| # | Gate-1 Verification Item | Current Evidence Type | Status | Pass Criterion |
| :---: | :--- | :--- | :--- | :--- |
| 1 | `3,000,000` bps `UART7` ↔ `/dev/ttyAMA3` `RTS`/`CTS` trunk soak | `modelled` + `compile-checked` | **Pending physical hardware capture (#168; requires `HighSpeed3M` flash provisioning)** | `bbnav hitl-soak --baud 3000000` exits `0` (`passed=true`), `0` CRC/schema/IMU faults, `4/4` blackout cycles inside `(200_000, 200_000 + 4 * max_dt_us]` |
| 2 | `2,000,000` bps `SN74LV125AN` `PB8` (`nTX_EN`) / `PB9` (`nRX_EN`) turnaround waveform on `13x XL430-W250-T` | `modelled` + `compile-checked` | **Pending physical hardware capture (#168)** | Oscilloscope/logic trace confirms break-before-make (`PB8=LOW` never overlaps `PB9=LOW`), `ISR.TC` completes before `PB8` rises, full `Sync Write + Sync Read` (`IDs 1..=13`) completes `< 2.5 ms` inside `5.0 ms` (`200 Hz`) with `0` CRC/bus contention errors |
| 3 | CM5 `50 Hz` (`20 ms`) `tract-onnx` `bbpolicy` + `bblink` IPC loop cadence | `modelled` + `compile-checked` | **Pending physical hardware capture (#168; gated on `HighSpeed3M` + firmware `JointTelemetry` & VBUS telemetry)** | On-target CM5 `bbnav trunk --baud 3000000 --bblink-ipc ... --policy-onnx ... --policy-config ... --mcap-out ...` sustains `50 Hz` (`p99` inference `< 10 ms`, `max` combined feedback age `<= 50 ms`, `0` budget rejections in steady state, `>= 300 ms` deadman clamps to zero twist) |
| 4 | Mid-walk `kill -9 bbnav` → `700 ms` `P1_CROUCH_SAFE` → `0 W` transition | `modelled` (`VirtualReflexNode`) | **Pending physical hardware capture (#168; gated on Check 3 prerequisites + separately approved `PE6`/torque arming firmware)** | Tethered `PhoneBot` `kill -9 bbnav` triggers `P4 McuFailsafe` within `200 ms + 4 * max_dt_us`, executes smooth `700 ms` damped cosine crouch to `Q_BELLY_REST`, disables DXL torque (`0 W`), and disarms `CommandMux` until fresh arm cycle |

---

## 3. Reproducible Daemon Launches & Bench Commands

### `bblink` Ground & Vehicle Daemon Launches (Plain IP/UDP + `0600` UDS IPC)
Unconfigured `bblink` (zero arguments) stays passive, opens zero sockets, and exits `0`. Both opt-in modes fail closed if the IPC socket path already exists and unlink only their own socket inode on `SIGINT`/`SIGTERM`:

- **Ground node (`bbops` ↔ ground `bblink`):**
  ```sh
  /home/bbops/bin/bblink \
    --ground-ipc /run/bblink-ground.sock \
    --local-dest-hash <32-hex-ground-dest-hash> \
    --local-key /etc/bbstack/bblink-ground.key \
    --udp-bind 0.0.0.0:4242 \
    --authorized-client-pubkey <64-hex-bbops-pubkey> \
    --vehicle 1:<32-hex-vehicle-dest-hash>:biped:<64-hex-vehicle-bblink-pubkey>:<vehicle-mesh-ip>:4242
  ```
- **Vehicle CM5 node (vehicle `bblink` ↔ `bbnav`):**
  ```sh
  /home/bbnav/bin/bblink \
    --vehicle-ipc /run/bblink-vehicle.sock \
    --sysid 1 \
    --domain biped \
    --local-dest-hash <32-hex-vehicle-dest-hash> \
    --local-key /etc/bbstack/bblink-vehicle.key \
    --udp-bind 0.0.0.0:4242 \
    --authorized-client-pubkey <64-hex-bbnav-pubkey> \
    --ground-dest-hash <32-hex-ground-dest-hash> \
    --ground-pubkey <64-hex-ground-bblink-pubkey> \
    --ground-udp <ground-mesh-ip>:4242
  ```

### Check 1 — `3,000,000` bps `UART7` Trunk Soak
- **Prerequisite:** Provision `TrunkBaudProfile::HighSpeed3M` into FMU flash parameters (stock default is `921,600` bps per `crates/bbcore/src/param.rs:233-246`) and confirm `ParamLoadStatus::Loaded` at `3,000,000` bps in the startup frame capture.
- **Host baseline (`modelled` / `compile-checked`):** `firmware/bbpilot/src/bsp/ark_h7.rs:1350-1385` validates `921_600..=3_000_000` bps with `Pull::Up` on `PF6`/`PE10` and `RTS`/`CTS`; `crates/bbnav/src/trunk.rs:169` and `crates/bbnav/tests/bblink_teleop.rs` exercise `--baud 3000000` configuration and duplex wire traffic.
- **Physical bench command (CM5 `bbnav@bbnav.local` with `ARK FPV` provisioned for `HighSpeed3M`):**
  ```sh
  /home/bbnav/bin/bbnav hitl-soak \
    --serial-port /dev/ttyAMA3 \
    --baud 3000000 \
    --duration-s 300 \
    --blackout-interval-s 60 \
    --blackout-ms 500 \
    --report-interval-s 60 2>&1 | tee /home/bbnav/hitl-soak-gate1-3mbps.log
  ```
- **Measured hardware record:** *Pending physical bench capture (`#168`). Record commit SHA, FMU ELF SHA-256, CM5 binary SHA-256, confirmed `HighSpeed3M` flash preset, and verbatim `bbnav hitl-soak:` summary line here.*

### Check 2 — `2,000,000` bps `SN74LV125AN` `PB8`/`PB9` Turnaround Waveform (`13x XL430-W250-T`)
- **Host baseline (`modelled` / `compile-checked`):** `crates/bbdxl` encodes/decodes Protocol 2.0 `Sync Write (0x83)` + `Sync Read (0x82)` across `IDs 1..=13` (`~1.90 ms` modelled wire occupancy at `2,000,000` bps with `Return Delay Time = 5` / `10 us`); `firmware/bbpilot/src/bsp/ark_h7.rs:1780-1850` enforces `PB9=HIGH` before `PB8=LOW` on TX, waits `ISR.TC` before releasing `PB8=HIGH`, drains stale RX echo, and opens the `3 ms` timer-first response window.
- **Physical bench procedure (4-channel scope / logic analyzer on `GPS` header + `SN74LV125AN`):**
  1. Probe `CH1 = PB6 (USART1_TX)`, `CH2 = PB7 (USART1_RX / DATA)`, `CH3 = PB8 (nTX_EN, active-low)`, `CH4 = PB9 (nRX_EN, active-low)`.
  2. Boot `bbpilot` provisioned as `VehicleDomain::Biped` (`13x XL430-W250-T` powered at `11.1 V` 3S, `Torque Enable = 0` safe bench mode).
  3. Capture at `>= 20 MS/s` across one full `200 Hz` (`5.0 ms`) cycle and zoom into both `PB8`/`PB9` turnaround edges (`TX start` and `TX -> RX release`).
- **Measured hardware record:** *Pending physical bench capture (`#168`). Record dead-time margin (`ns`/`us`), `Sync Write + Sync Read` total cycle duration (`ms`), `0` CRC/timeout count over `>= 10,000` cycles, and capture artifact reference here.*

### Check 3 — CM5 `50 Hz` (`20 ms`) ONNX Loop Cadence & `bblink` HaLow Teleop
- **Prerequisites (must be verified in captured startup frames before running):**
  1. FMU provisioned for `HighSpeed3M` (`3,000,000` bps) and `VehicleDomain::Biped` (`ParamLoadStatus::Loaded`).
  2. Separately approved firmware emits live `JointTelemetry` over `UART7` (stock `firmware/bbpilot/src/trunk.rs:206-216` calls `bbwire::McuTrunkEndpoint::encode_next_outbound` at `crates/bbwire/src/trunk.rs:717-735`, which does not emit `JointTelemetry`, causing `PolicySupervisor` to fail closed with `MissingJointTelemetry`) and calibrated rail `vbus_mv` (stock `firmware/bbpilot/src/bsp/ark_h7.rs:1863` reports `0`).
- **Host baseline (`modelled` / `compile-checked`):** `crates/bbpolicy` golden-tensor `tract-onnx` parity (`<= 1e-5`), `crates/bbnav/tests/policy_supervisor.rs` paused-time `50 Hz` (`20 ms`) cadence and `50 ms` budget boundary tests, `crates/bblink/tests/bblink_ipc_rf.rs` mutual `Ed25519` UDS/UDP + causal `ClockSync` lifetime bounds, and `crates/bbnav/tests/bblink_teleop.rs` Rover + Biped `>= 300 ms` zero-velocity/twist (including 4-output `mlp_4dof.onnx` independent-oracle verification vs 13-axis `JointTelemetry` / `LeggedPostureSupervisor` coverage) and `Walk` exit twist-clearing tests all pass on host.
- **Physical bench command (CM5 with local vehicle `bblink --vehicle-ipc /run/bblink-vehicle.sock` running):**
  ```sh
  /home/bbnav/bin/bbnav trunk \
    --serial-port /dev/ttyAMA3 \
    --baud 3000000 \
    --sysid 1 \
    --bblink-ipc /run/bblink-vehicle.sock \
    --bblink-client-key /etc/bbstack/bbnav.key \
    --bblink-server-pubkey <64-hex-vehicle-bblink-pubkey> \
    --policy-onnx /etc/bbstack/phonebot_13dof.onnx \
    --policy-config /etc/bbstack/phonebot_13dof.json \
    --mcap-out /home/bbnav/gate1-walk-cadence.mcap
  ```
- **Measured hardware record:** *Pending physical bench capture (`#168`). Record confirmed `JointTelemetry`/`vbus_mv` capture, CM5 `/policy/action` `inference_us` (`p50`/`p99`/`max`), loop tick period jitter (`ms`), `300 ms` deadman stop latency from `.mcap`, and Indoor Rover parity capture here.*

### Check 4 — Mid-Walk `kill -9 bbnav` → `700 ms` `P1_CROUCH_SAFE` → `0 W`
- **Prerequisites (must be verified before enabling torque):**
  1. All Check 3 prerequisites (`HighSpeed3M`, live `JointTelemetry`, valid calibrated `vbus_mv`).
  2. Separately approved firmware arming support lifting the stock `board.enforce_disarmed()` inhibition (`firmware/bbpilot/src/main.rs:346`) on `PE6` (`nARMED`) and DXL `Torque Enable`, with a tethered safety harness and hardware E-stop kill switch.
- **Host baseline (`modelled`):** `crates/bbnav/tests/bblink_teleop.rs::biped_13dof_posture_walk_exit_hygiene_300ms_zero_twist_crouch_and_mid_walk_kill` drives `BblinkTeleopArbiter` + `PolicySupervisor` + `CompanionTrunkHandle` over `tokio::io::duplex` into `VirtualReflexNode` (`VehicleDomain::Biped`, `LeggedPostureSupervisor`), then terminates the companion trunk mid-walk and asserts `P4 McuFailsafe` entry -> locked `700 ms` `P1_CROUCH_SAFE` crouch -> `TorqueOff (0 W)` + `CommandMux` disarmed.
- **Physical bench procedure (tethered `PhoneBot` harness):**
  1. Start vehicle `bblink --vehicle-ipc` and `bbnav trunk` with `--bblink-ipc`, `--policy-onnx`, `--policy-config`, and `--mcap-out`; confirm `JointTelemetry`, `vbus_mv > 0`, and `ParamLoadStatus::Loaded` in captured frames before commanding `Disarm -> CrouchSafe -> Arm -> Stand -> Walk` over `bblink`.
  2. While actively stepping in `Walk`, run `kill -9 $(pidof bbnav)` on the CM5 while recording `ARK FPV` RTT (`probe-rs`) and `11.1 V` current draw.
  3. Confirm smooth `~0.7 s` crouch to `Q_BELLY_REST`, `Torque Enable = 0` (`0 W` motor draw), `mcu_failsafes` `+1`, and `CommandMux` disarmed requiring a fresh arm cycle.
- **Measured hardware record:** *Pending physical bench capture (`#168`). Record RTT transition log timestamps, measured crouch duration, post-crouch rail current, and verify `mux_armed=false` here.*
