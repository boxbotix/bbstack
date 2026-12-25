# BoxBotix (`bbstack`) Architecture Blueprint

**Domain:** `boxbotix.com`
**Repository:** `boxbotix/bbstack`
**License Target:** Apache-2.0 OR MIT (Clean-room Rust implementation; permissive MIT / Apache-2.0 / BSD-3 lineage only)
**Primary Target Vehicles:** Legged QDD Quadruped (`12-DoF GIM8108-9 + moteus-r5` + up to 4 top-deck axes) & Gate-1 Legged Biped (`13-DoF PhoneBot XL430-W250-T`)
**Modular Multi-Domain Targets:** Ground Rover (Ackermann / Skid-Steer), Surface Vessel (USV + `moteus-c1` Smart Winch), Multirotor (Quadcopter)

---

## 1. Executive Summary & Core Philosophy

Legacy robotics and autopilot stacks carry 15+ years of architectural debt: POSIX RTOS bloat on microcontrollers, DDS/ROS 2 multicast middleware, tangled single-domain state machines, and closed or GPL-encumbered motor-control wrappers.

**`bbstack`** eliminates this baggage across legged, surface, and aerial domains through four strict architectural boundaries:
1. **Lobotomize the Microcontroller (Unified BrainBox):** Standardize every vehicle around the **`ARK Just A Pi` (Raspberry Pi CM5) + `ARK FPV` (`STM32H743II`)** BrainBox. The STM32H7 MCU is a deterministic **Reflex, Safety & Joint/Actuator Bus Engine** (`#![no_std]` Rust via `embassy-executor`: single `executor-thread` today, with Embassy `InterruptExecutor` planned for the 4 kHz rate loop per `#50`; RTIC is not adopted). The Linux Companion is the **Policy, Mission & Network Brain** (`std` Rust via Tokio + `50 Hz` `tract-onnx`).
2. **Zero ROS 2:** Replace DDS multicast, `colcon`, and CMake wrappers with native Rust workspaces, `3,000,000`-bps `postcard` + COBS board-to-board framing (`bbwire`), `.mcap` blackbox logging, and Foxglove Studio WebSocket telemetry.
3. **Permissive IP Only:** Zero GPLv3 code (no ArduPilot, Betaflight, INAV, or LGPL `qpOASES`). Legged kinematics and proprioceptive estimation draw from MIT `Cheetah-Software` and Apache-2.0 `mjbots/moteus` / `mjbots/quad`; policy inference runs on Apache-2.0/MIT `tract-onnx`; surface/aerial GNC draws from BSD-3 `PX4` / `SymForce` and MIT `QUICKSILVER`.
4. **Modular Multi-Domain Actuation:** Legged robots, rovers, surface boats, and quadcopters share 100% of IMU ingestion, `bbwire` clock sync, `bbcrsf` 2.4 GHz safety radio override, `CommandMux` arbitration, and `bblink` IP mesh C2—diverging below `SafeEnvelope` into two clean output families: **`JointBus`** (`MoteusCanBus` on `ARK FPV` `FDCAN1` / Gate-1 CM5 Linux `U2D2` `JointBus` up to `16` smart axes) and **`RigidBodyWrench`** (`TIM5`/`TIM8`/`TIM4` PWM/BDShot).

---

## 2. The `bb*` Naming & Crate Taxonomy

| Crate / Binary | Environment | Responsibility |
| :--- | :--- | :--- |
| **`bbcore`** | `#![no_std]` | Pure math & deterministic state machines (`#![forbid(unsafe_code)]`, `alloc` banned): 4-state `CommandMux`, legged posture/crouch reflex & closed-form `1.55:1` 4-bar knee kinematics (`bbcore::legged`), DeWalt 20V regen/VBUS guardrails, EKF + modular contact/GNSS updaters, generic NOR-flash `ParamStore`, and quad/rover/boat mixers. |
| **`bbdrv`** | `#![no_std]` | Host-testable sans-IO chip drivers & MCU hardware helpers (`#![forbid(unsafe_code)]`, `alloc` banned): `IIM-42653` / `LSM6DSV32X` SPI IMU codecs & `ImuSession`, `TI INA238` (`ARK 12S PAB` `0x45`, `0.1 mΩ` shunt) register/math helpers, shared `STM32H7` `PLL1` / `SPI1` clock derivation, Bank 2 erase & ECC flashword classifiers, and Cortex-M7 stack-guard / RTT panic models. |
| **`bbwire`** | `#![no_std]` | Shared wire schemas serialized via `postcard` + COBS (`<= 256` B frames, `CRC-32C`, 4-timestamp `ClockSync`), including `MAX_JOINTS = 16` fixed-LE `i16` true-joint-space command and `200 Hz` telemetry frames. |
| **`bbcrsf`** | `#![no_std]` | Zero-allocation `420,000`-baud `GHST` (1-wire) & `CRSF` (2-wire) safety-radio parser, pre-arm-safe link tracker, `aux_posture_stand` switch decode, and return telemetry packer. |
| **`bbmoteus`** *(Gate 2+)* | `#![no_std]` | Zero-allocation `moteus` CAN-FD multiplex codec (`1 Mbps` arbitration / `5 Mbps` BRS): compact `16–24 B` `i16` cyclic register queries (`IDs 1..16`) and `f32` flux-brake / regen safety writes. |
| **`bbdxl`** *(Gate 1)* | `#![no_std]` | Zero-allocation DYNAMIXEL Protocol 2.0 codec (`CRC-16` `0x8005`, `Sync Write 0x83`, `Sync Read 0x82` including `19 B` `Addr 128..=146` velocity/position/voltage/temperature) for `2,000,000`-baud `XL430-W250-T` joint buses. |
| **`bbpilot`** | `#![no_std]` | MCU reflex binary (`firmware/bbpilot`, `embassy-stm32` + `embassy-executor` `executor-thread` today; Embassy `InterruptExecutor` planned for 4 kHz per `#50`, on `ARK FPV` `STM32H743II`). Drives `SPI1` DMA IMU, `UART7` `3 Mbps` companion trunk, `USART6` RC, `FDCAN1` `5 Mbps` `MoteusCanBus`, `TIM5`/`TIM8`/`TIM4` PWM, and Bank 2 Flash `ParamStore`, leaving `GPS` (`USART1`/`I2C1`, `PB6`–`PB9`) free across all domains (`#215`). |
| **`bbpolicy`** *(Gate 1+)* | Linux `std` | Deterministic `50 Hz` (`20 ms`) `tract-onnx` RL locomotion policy runner consuming true-joint-space proprioceptive observations exported from `MuJoCo MJX`. |
| **`bbnav`** | Linux `std` | Companion orchestrator (`tokio`). Supervises `bbpolicy` / surface guidance, opt-in single-process Linux `U2D2` `100 Hz` `Biped` `JointBus` (`--dxl-serial`), `ARK 12S PAB` `INA238` (`/dev/i2c-1`) board power monitor, `.mcap` recorder, Foxglove WebSocket server, and `0xB1` MAVLink v2 edge for `bbops`. |
| **`bblink`** | Linux `std` | Authenticated IP/UDP C2 transport daemon managing adaptive velocity-twist teleop (`300 ms` deadman) and supervisory posture/mission C2 over the node router's IP mesh (`planned`: batman-adv on OpenWrt over `925 MHz` HaLow `GW16167`, unverified until a three-node bench check). |
| **`bbsim`** | Host `std` | Host rigid-body Quad/Rover/Boat physics (no inertia-tensor coupling, motor lag, or sensor noise) + `VirtualReflexNode` simulated MCU, extended with an external lockstep `MuJoCo` multibody `JointBus` stepper bridge for 12/13-DoF sim-to-real testing. |

---

## 3. Unified BrainBox System Topology

```text
                     [ Operator Orqa / EdgeTX Radio / bbops COP ]
                           /                          \
     Dedicated 2.4GHz GHST/CRSF RF               925 MHz HaLow IP Mesh Router
      (Hardware-Isolated Safety Pilot)               [bblink: IP/UDP C2]
             |                                                |
             v                                                v
+-----------------------+                      +-------------------------------+
| 2.4GHz GHST / CRSF RX |                      | ARK JUST A PI (RPi CM5 8GB)   |
| (Arm + Override +     |                      |  - [bbpolicy] 50 Hz tract-onnx|
|  Aux Posture Switch)  |                      |  - [bbnav] Gait/Helm, MCAP,   |
+-----------------------+                      |    Foxglove WS, 0xB1 MAVLink  |
             | 420k USART6                     |  - [INA238] /dev/i2c-1 12S PAB|
             |                                 |  - [U2D2 USB] 2 Mbps @ 100 Hz |
             |                                 |    13x XL430 (11.1V Hub, G1)  |
             |                                 +-------------------------------+
             +-----------------------+      3.0 Mbps UART7 <-> UART3/UART2 (CTS/RTS)
                                     |      [bbwire: <=256B COBS, 16-Axis Fixed-LE i16]
                                     v                        v
+------------------------------------------------------------------------------+
| ARK FPV STM32H743II [bbpilot: Embassy (thread -> InterruptExecutor #50)]     |
|                                                                              |
|  +------------------------------------------------------------------------+  |
|  | [bbcore] 4-State Deterministic Command Multiplexer (1 kHz)             |  |
|  |  P1: Direct RC Override  -> Legged: P1_CROUCH_SAFE | P1_KINEMATIC_STAND|  |
|  |                             Rigid:  Acro / Angle / Steer / Surge       |  |
|  |  P2: Companion Teleop    -> Twist / Posture + 300ms Zero-Vel Deadman   |  |
|  |  P3: Companion Auto      -> 50 Hz JointTargets / BellyFlopPerch / Vel  |  |
|  |  P4: MCU Failsafe        -> Legged: P1_CROUCH_SAFE (~0.7s) -> TorqueOff|  |
|  |                             Rigid:  Descent / Brake / Zero-Thrust      |  |
|  +------------------------------------------------------------------------+  |
|          |                             |                             |       |
|          v                             v                             v       |
|  [MoteusCanBus: FDCAN1]       [GPS Header: Free]          [RigidBodyWrench]  |
|  1M/5M BRS @ 200-250 Hz       USART1/I2C1 PB6-PB9         TIM5 / TIM8 / TIM4 |
|  - IDs 1..12 QDD Legs         Unconfigured across all     - Quad / Rover /   |
|    (1.55:1 4-Bar J / J^2)     domains (#215)                SurfaceBoat PWM  |
|  - IDs 13..16 Turret/Arm                                    (& M6b BDShot)   |
|  - 20.7V/12W/<5C Regen &                                                     |
|    15.3V Split-Rail Squat                                                    |
+------------------------------------------------------------------------------+
```

---

## 4. Modular Multi-Domain Control & Actuation Seams

### A. `JointBus` (`MAX_JOINTS = 16`, True-Joint-Space Contract — Priority Track)
1. **True Joint Space Over `bbwire` (`3,000,000` bps):**
   * `bbpolicy` (`50 Hz` downward) and `McuFrame::JointTelemetry` (`200 Hz` upward, `< 10%` link load) represent up to `16` axes (`active_mask: u16`) strictly in **true joint coordinates** (`theta_knee` on quadruped knees).
   * Quantized ranges (`pos`: `±2π rad` @ `0.192 mrad/LSB`; `vel`: `±60 rad/s`; `trq`: `±60 N·m`; `kp_scale`/`kd_scale`: `u8` `0.0..=2.0×`) serialize as **fixed 2-byte little-endian slabs** (`96 B` fixed for `pos + vel + trq`), avoiding `postcard` 3-byte `i16` ZigZag varint expansion past `±90°` and keeping every frame strictly `<= 244 B` unstuffed (`<= 256 B` COBS).
2. **`MoteusCanBus` (`FDCAN1` Pure 5 Mbps BRS @ `200–250 Hz`, Gates 2–4):**
   * `ARK FPV`'s single `FDCAN1` (`PD0`/`PD1`) polls leg `IDs 1..12` with compact `16–24 B` `i16` frames in `~2.0–2.65 ms` (`51–66%` bus load at `250 Hz`), feeding `moteus-r5`'s internal `30 kHz` FOC PD loop while leaving headroom in the `4.0 ms` tick for top-deck pass-through **`IDs 13..16`** (EO/IR turret or micro-arm) and supervisory safety writes. Optional GNSS/compass connects strictly to `GPS` (`USART1`/`I2C1`) so classic CAN 2.0B devices never fault the 5 Mbps FD bus.
   * **Closed-Form 4-Bar Knee Linkage (`r1 = 32.0 mm`, `r2 = 49.6 mm`, `~1.55:1` non-parallelogram):** `bbcore::legged` enforces `30° <= gamma <= 150°` and applies linkage Jacobian $J(q_m) = \partial \theta_{\text{knee}} / \partial q_m$ inside the MCU driver (`dq_knee = J * dq_m`, `tau_m = J * tau_knee`, and motor-space PD stiffness/damping scaled by **$J(q_m)^2$** so physical knee impedance matches true-joint `MuJoCo MJX` training).
   * **DeWalt 20V Dual-Rail & Regen Guardrails:** Enforces `servo.max_regen_power_W = 12.0`, `servo.flux_brake_min_voltage = 20.7`, and `servo.flux_brake_resistance_ohm = 0.05` on startup/periodically; dynamically clamps `max_regen_power_W = 0.0` whenever `IIM-42653` or `moteus` temperature `< 5.0 °C`; and monitors split Front (`1..6`) and Rear (`7..12`) `mjpower-ss` DeWalt rails to trigger a coordinated 4-leg `P1_CROUCH_SAFE` squat whenever either rail sags `<= 15.3 V`.
3. **CM5 Linux `U2D2` `JointBus` (`--dxl-serial /dev/ttyUSB*`, `2,000,000` Baud `8N1` @ `100 Hz`, Gate-1 `PhoneBot` — `#215`/`#216`):**
   * `DxlUartBus` on `ARK FPV` `USART1` (`PB6`–`PB9` / `SN74LV125AN`) was retired in `#215`, leaving `ARK FPV` `GPS` (`USART1`/`I2C1`) unconfigured across all domains.
   * Gate-1 `PhoneBot` drives `13x DYNAMIXEL XL430-W250-T` (`IDs 1..13`, `Return Delay Time = 5` / `10 µs`) from `ARK Just A Pi` (CM5) in a single `bbnav` process over USB via a ROBOTIS `U2D2` (`FT232H`, Linux FTDI `latency_timer = 1 ms` enforced fail-closed before loop or `.mcap` start) + passive `11.1 V` Power Hub, executing `100 Hz` `Sync Write (0x83)` + single-transaction `19 B` `Sync Read (0x82)` (`Addr 128..=146`: velocity, position, input voltage `0.1 V/LSB`, temperature `°C`) paired with unmodified `bbcore::step_legged_reflex` (`LeggedPostureSupervisor`).
   * Fuses `ARK FPV` `UART7` `McuTelemetry` (`1 kHz` IMU, RC override/arm, `CommandMux` authority) and `ARK Just A Pi` `/dev/i2c-1` `ARK 12S PAB` (`TI INA238` `0x45`) board power telemetry with companion-clock local `JointTelemetry` into `50 Hz` `PolicySupervisor` and `.mcap` (`/trunk/health` + `/joint/telemetry`). Active-stop triggers (`>= 300 ms` `U2D2` `Walk` silence, `bblink` unavailable/disconnect, `Disarm`, `CrouchSafe`/`Hold`, `ARK FPV` RC override or remote armed-to-disarmed, `UART7` timeout/reboot, `<= 10.2 V` servo-rail sag, and bounded `SIGINT`/`SIGTERM`) command the `700 ms` `P1_CROUCH_SAFE` cosine descent followed by `Torque Enable = 0` and local disarm (disabling torque does not establish measured zero electrical draw); an unhandled `kill -9 bbnav`, CM5 kernel freeze, or USB disconnect is assumed to leave `XL430` servos holding their last `Goal Position` until the physical `11.1 V` hub switch is cut.

### B. `RigidBodyWrench` & Modular State Estimation (Rover, Boat, Quadcopter)
* **Actuation:** `Quadcopter`, `Rover`, and `SurfaceBoat` preserve `bbcore::mixer` (`BodyRateSetpoint` / speed-heading control -> priority-desaturated `[f32; 9]` outputs on `TIM5`/`TIM8`/`TIM4`), while `SurfaceBoat` can compose with a 1-axis `MoteusCanBus` `JointBus` for **Gate-2 `BlueBoat` `moteus-c1` Smart CTD Winch** torque control.
* **Estimation (`bbcore::ekf`):** Shares the core IMU orientation/strapdown filter across all domains, pairing legged builds with a proprioceptive leg-kinematic + torque-residual foot-contact velocity estimator (zero fragile foot switches) and outdoor surface/aerial builds with SymForce GNSS/Baro/Mag updaters.

---

## 5. RF Spectrum, Legged `P1` Safety Override & Failsafe Laws

* **902–928 MHz ISM (Node Router IP Mesh, `planned`):** A per-node OpenWrt router (`Gateworks GW7200` + `GW16167` `925 MHz` Wi-Fi HaLow under consideration, not ordered) forms a batman-adv mesh carrying NLOS stairwell video/COP telemetry, `25–50 Hz` `bblink` IP/UDP velocity/posture teleop (`300 ms` zero-velocity deadman), and supervisory commands (`Stand`, `BellyFlopPerch`, `Hold`, `RTL`, `Arm`, `Disarm`). Mesh formation, WPA3-SAE link encryption, and optional 5G / GPS are router configuration outside the workspace; batman-adv on this radio is unverified until a three-node bench check, and there is no low-rate fallback radio.
* **2.4 GHz ISM (`USART6` Hardware-Isolated Safety Pilot):** 1-wire `GHST` (`PC6`, Orqa / ImmersionRC Ghost Átto) at `420,000` baud is the sole hardware-`measured` vehicle safety radio (modelled `< 2 ms` DMA-to-mux latency); 2-wire `CRSF` (`PC6`/`PC7`, ELRS) remains `modelled` and `compile-checked` on host only (`#156` closed as not planned unless reopened with physical ELRS hardware).
* **Legged `P1 DirectCrsfOverride` Two-Substate Law (Zero MCU Walking) & `BellyFlopPerch`:**
  1. **`P1_CROUCH_SAFE` (Default & Unconditional Fault Entry — `Biped` & `Quadruped`):** Triggered immediately on `P4 McuFailsafe` (`CM5` command producer `> 200 ms`), split-rail `VBUS <= 15.3 V`, `Disarm`, or `P1` override when `Aux Posture != STAND`. Smoothly cosine-ramps from measured `q_meas` to `Q_BELLY_REST` over `~0.7 s` with high `kd`, then commands motor torque disable (`moteus Mode::kStopped` / DXL `Torque Enable = 0`; disabling torque does not establish measured zero electrical draw without direct ammeter measurement, matching §4). `CompanionMode::BellyFlopPerch` uses the same controlled lay-down to achieve `9.5–15 hr` parked EO/IR overwatch (`12–17 W` avionics draw, excluding the `planned` node router).
  2. **`P1_KINEMATIC_STAND` (`Quadruped` Only; Disabled on `Biped`):** When `Armed + P1 Override + Aux Posture == STAND` (gated on sticks centered before rising from rest), `bbpilot` runs a standalone `~1.0 s` cosine stand-up ramp to `Q_STAND_NEUTRAL` with optional stick roll/pitch/height trim and zero walking—enabling Linux-free Gate-3/Gate-4 mechanical zeroing and drop testing.
* **RC Loss While Armed & RC-Optional Operation (#31 / #32 / #90):** Losing 2.4 GHz RC while armed never cuts active propulsion mid-air or mid-stride; RC-required vehicles enter domain `P4` (`P1_CROUCH_SAFE` on legged, level descent on quad, brake on rover, zero thrust on boat), while provisioned RC-optional rigid vehicles retain healthy companion `P2`/`P3` authority and can arm via Wire v7 one-shot `CompanionFrame::ArmRequest` (`#90`, echoing current boot `mcu_session_nonce`, preserved submission intent timestamp, and accepted `Pong` sync tuple verified against the MCU's sent-`Pong` history, gated by `ImuSession`-fed `StationaryDetector` quietness, prior companion `Disarmed`, fresh neutral setpoint, and any RC arm-low veto; physical `PE6` outputs remain hardware-disarmed on bench firmware until hardware arming is enabled, and `#164` adds zero-joint-velocity gating when `JointBus` becomes active).
* **RC-Switch Arming Under Companion Authority (#85):** Whenever direct RC override is OFF (`override_switch_active == false`), raising the RC arm switch requires a fresh neutral active companion setpoint (`HoldPosition` or all-zero velocity within `200 ms`, matching network-arm preconditions across all domains). Non-neutral or stale companion commands reject arming fail-closed and clear the pre-arm latch, keeping actuators disarmed until a fresh disarm-to-arm RC switch cycle occurs while neutral.
