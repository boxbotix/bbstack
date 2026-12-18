# BoxBotix (`bbstack`) Architecture Blueprint

**Domain:** `boxbotix.com`
**Repository:** `boxbotix/bbstack`
**License Target:** Apache-2.0 OR MIT (Clean-room Rust implementation; permissive BSD-3 / MIT math lineage only)
**Target Vehicles:** Multirotor (Quadcopter), Ground Rover (Ackermann / Skid-Steer), Surface Vessel (USV / Differential / Vectored)

---

## 1. Executive Summary & Core Philosophy

Legacy open-source autopilots carry 15+ years of architectural debt: POSIX RTOS abstractions on microcontrollers, secondary IO co-processors, dynamic string-matched pub/sub buses, hundreds of obsolete sensor drivers, and tangled fixed-wing/VTOL state machines.

**`bbstack`** eliminates this baggage through four strict architectural boundaries:
1. **Lobotomize the Microcontroller:** Split hard real-time physics from high-level mission logic. The MCU is a deterministic **Reflex & Stabilization Engine** (`#![no_std]` Rust via `embassy-executor`: single `executor-thread` today, with Embassy `InterruptExecutor` planned for the 4 kHz rate loop per #50; RTIC is not adopted). The Linux Companion is the **Mission & Network Brain** (`std` Rust via Tokio).
2. **Zero ROS 2:** Replace DDS multicast bloat, `colcon`, and CMake wrappers with native Rust workspaces, `postcard` + COBS board-to-board framing, `.mcap` blackbox logging, and Foxglove Studio WebSocket telemetry.
3. **Permissive IP Only:** Zero GPLv3 code (no ArduPilot, Betaflight, or INAV code). Inner-loop DSP draws from open control theory and MIT-licensed bare-metal designs (BossHobby `QUICKSILVER`); state estimation and outer-loop control draw from BSD-3-Clause math (`PX4` / `SymForce`) implemented natively in `nalgebra`.
4. **Unified Multi-Domain GNC:** Quadcopters, rovers, and surface boats share 100% of sensor fusion, comms, and safety muxing, diverging only at the vehicle controller trait and static actuator mixing matrix.

---

## 2. The `bb*` Naming & Crate Taxonomy

| Crate / Binary | Environment | Responsibility |
| :--- | :--- | :--- |
| **`bbcore`** | `#![no_std]` | Pure math & deterministic state machines: 24-state EKF, cascaded PIDs, dynamic biquad notch filters, quad/rover/boat mixers, 4-state Command Mux. Compiles on host (SITL) and Cortex-M. |
| **`bbwire`** | `#![no_std]` | Shared wire schemas serialized via `postcard` + COBS framing with CRC32 integrity and ping-pong microsecond clock sync. |
| **`bbcrsf`** | `#![no_std]` | Zero-allocation 420,000-baud CRSF (2-wire) & Orqa/ImmersionRC Ghost `GHST` (1-wire half-duplex) parser, pre-arm-safe link tracker, and telemetry injector (RC channels, Link Quality, RSSI, battery/GPS return packets). |
| **`bbpilot`** | `#![no_std]` | MCU flight/helm binary (`firmware/bbpilot`, `embassy-stm32` + `embassy-executor` `executor-thread` today; Embassy `InterruptExecutor` planned for 4 kHz per #50). Houses board support modules (`bsp_ark_h7`, `bsp_lucid_h7`), SPI DMA gyro loops, DShot/PWM timers, and DroneCAN (`FDCAN`). |
| **`bbnav`** | Linux `std` | Companion orchestrator (`tokio`). Runs trajectory planners, Pure Pursuit / L1 surface guidance, `.mcap` flight recorder, Foxglove live server, and optional MAVLink GCS bridge. |
| **`bblink`** | Linux `std` | Reticulum mesh transport daemon. Manages adaptive manual teleop rate-limiting and telemetry compression across Wi-Fi, 900 MHz HaLow, and LoRa. |
| **`bbsim`** | Host `std` | Lightweight rigid-body multi-domain SITL physics harness (Quad aerodynamics, kinematic-bicycle Rover with tire slip damping, USV hydrodynamic drag + current drift) feeding `bbcore`. Limits: no inertia tensor or gyroscopic coupling, no motor lag, linear drag, flat ground/water, and perfect noise-free state fed to controllers. |

---

## 3. System Topology

```text
                     [ Operator Orqa / EdgeTX Radio / GCS ]
                           /                       \
     Dedicated 2.4GHz GHST/CRSF RF            JR-Bay / USB RC Ingest
      (Zero-Latency Safety Pilot)                      |
             |                                         v
             |                            +-------------------------+
             |                            | Reticulum Ground Node   |
             |                            | (Wi-Fi / HaLow / LoRa)  |
             |                            +-------------------------+
             |                                         | Encrypted Mesh
             v                                         v
+-----------------------+                +-------------------------+
| 2.4GHz GHST / CRSF RX |                | LINUX COMPANION         |
+-----------------------+                | (CM5 Just A Pi->Jetson) |
             |                            |                         |
             | 420k 1-Wire/2-Wire UART    |  [bblink: Reticulum]    |
             | (Hardware Isolated)        |          |              |
             |                            |  [bbnav: Tokio Brain]   |
             |                            |  - Waypoint / Splines   |
             |                            |  - MCAP + Foxglove WS   |
             +-----------------------+    +-------------------------+
                                    |                 |
                                    |      UART Trunk (RTS/CTS)
                                    |      [bbwire: postcard+COBS]
                                    v                 v
+------------------------------------------------------------------+
| STM32H7 MCU [bbpilot: Embassy (thread -> InterruptExecutor #50)]   |
| (Primary: ARK FPV STM32H743II  /  Alt: Lucid STM32H743VI)        |
|                                                                  |
|  +------------------------------------------------------------+  |
|  | [bbcore] 4-State Deterministic Command Multiplexer (1 kHz) |  |
|  |  P1: Direct CRSF Override   (Acro / Angle / Loiter)        |  |
|  |  P2: Companion Mesh Teleop  (Velocity Target + 300ms Dead) |  |
|  |  P3: Companion Autonomous   (Trajectory Velocity + Yaw)    |  |
|  |  P4: MCU Standalone Failsafe(Brake / Hold / Land / Disarm) |  |
|  +------------------------------------------------------------+  |
|               |                                  ^               |
|               v                                  |               |
|  [Domain Controller & Mixer]          [State Estimator (EKF)]    |
|  - Quad: Cascaded Att/Rate + 4x4      - 2-4 kHz SPI Gyro + Notch |
|  - Rover/Boat: Speed/Yaw + 2D Mix     - Baro / Mag / RTK GNSS    |
+---------------|----------------------------------|---------------+
                |                                  |
      DShot / Bi-Dir DShot / PWM             CAN Bus (FDCAN)
                v                                  v
       [ ESCs / Servos / Thrusters ]     [ Smart BMS / Dual-F9P GPS ]
```

---

## 4. Multi-Domain GNC Seam (`bbcore`)

1. **Unified Estimation:** All domains estimate a 24-element 3D state vector (quaternion attitude, NED velocity, NED position, IMU biases, mag, horizontal drift/wind). Boats decouple course-over-ground from heading via dual-antenna RTK yaw (`u-blox F9P`) or external CAN compass.
2. **Outer-to-Inner Seam (`BodyRateSetpoint`):**
   * **Above Body Rates (PX4 BSD-3 lineage):** Position/Velocity control, SO(3) tilt-prioritized attitude control (`QuadMode`), and Pure Pursuit + closed-loop speed control (`SurfaceMode`).
   * **Below Body Rates (QUICKSILVER MIT lineage):** 1-4 kHz PT1/PT2/Biquad gyro filtering, Sliding DFT dynamic notch, RPM harmonic filter bank, Rate PID with Throttle D-term Attenuation (TDA), and Bidirectional DShot GCR telemetry.
3. **Control Allocation:** Static mixing matrix mapping desired wrench to actuators with desaturation priority (roll/pitch/steering prioritized over collective throttle).

---

## 5. RF Spectrum & Adaptive Mesh Teleop

* **902-928 MHz ISM (`bblink` Reticulum Vertical):** Wi-Fi HaLow (802.11ah) for medium-range high-rate telemetry + 25-50 Hz velocity teleop, paired with US915 LoRa (`RNode`) for NLOS survivability fallback.
* **2.4 GHz ISM (Safety Pilot & Local Ops):** Hardware-isolated 2.4 GHz `GHST` (Orqa Ghost Atto, 1-wire half-duplex `PC6`) or `CRSF` (TBS Tracer / ELRS 2.4, 2-wire `PC6`/`PC7`) receiver wired directly to STM32 `USART6` to avoid 900 MHz LNA desense. The safety-pilot receiver is required by default; a vehicle can be provisioned to operate without one (see RC-Optional Operation).
* **Mesh Safety Law:** Never transmit Acro/Rate commands over Reticulum. Mesh sticks map strictly to `TeleopVelocity` with a hard 300 ms zero-velocity deadman timer; on LoRa failover, continuous stick streaming drops to discrete 1 Hz supervisory commands (`NudgeHeading`, `SetCruiseSpeed`, `Hold`, `RTL`, `Arm`, `Disarm`). `Arm` and `Disarm` are supervisory commands on every link tier; link-specific policy such as an operator confirmation step lives in the ground node and companion, not the MCU.
* **RC Loss While Armed (owner ruling, #31):** Losing the 2.4 GHz link never disarms directly. By default authority drops to P4 and the MCU runs its domain failsafe action (#32: quad level descent, rover brake, boat zero thrust, each ending in disarm). When RC returns, a healthy frame with the override switch on takes P1 immediately; the clean arm-switch cycle gates only the disarmed-to-armed transition.
* **RC-Optional Operation (owner ruling, #31):** A flash parameter set at provisioning only, never writable over the companion trunk, marks a vehicle as not requiring RC. On such a vehicle a healthy companion keeps authority through RC loss, and the companion may arm it with an explicit one-shot arm request frame; no mode command arms implicitly. The MCU accepts the request only with a healthy companion heartbeat and locked clock, a `Disarmed` command seen since boot or the last disarm, a neutral setpoint, and a stationary vehicle that is not airborne. If an RC receiver is present, its arm switch held low is a veto and disarms.
* **Remote Disarm:** A `Disarm` received while airborne runs the P4 failsafe action, not a motor cut; a hard disarm is honoured only on the ground. A vehicle left armed on the ground without taking off disarms after about 10 seconds.
