# BoxBotix (`bbstack`) Execution Roadmap

Proves **85-90% of the architecture** on existing bench hardware (**Pixracer F4 + Raspberry Pi 4**) before purchasing NDAA production flight controllers (**ARK Electronics / Triumph Lucid H7**).

---

## Phase 0: Workspace Bootstrap & Pure-Rust SITL (Weeks 1-4)
**Hardware Required:** Laptop only
* **M0.1 — Monorepo & CI Gates:** Initialize Cargo workspace (`bbcore`, `bbwire`, `bbcrsf`, `bbsim`, `bbnav`, `bblink`, `firmware/bbpilot`). Enforce `#![no_std]` and `#![forbid(unsafe_code)]` in `bbcore`.
* **M0.2 — `bbsim` Multi-Domain Physics:** Deterministic 6-DOF simulator supporting Quad aerodynamics, Rover kinematics, and Boat hydrodynamic drag + cross-current drift.
* **M0.3 — Controllers & Mixers (`bbcore`):** Cascaded SO(3) attitude + rate PIDs (`QuadMode`), closed-loop speed + heading controller (`SurfaceMode`), and static actuator mixers.
* **M0.4 — Foxglove & `.mcap` Pipeline (`bbnav`):** Stream live vehicle pose and PID telemetry to Foxglove Studio over WebSocket while recording `.mcap` logs.

---

## Phase 1: Bench Link & Pixracer F4 Bring-Up (Weeks 5-8)
**Hardware Required:** Existing Pixracer v1 (STM32F427) + Raspberry Pi 4 + ST-LINK + 2.4 GHz CRSF RX
* **M1.1 — `bbpilot` F4 BSP:** Bring up `embassy-stm32` (`stm32f427vi`) on Pixracer: `defmt-rtt` over SWD, SPI DMA IMU + FRAM drivers, and 6 direct hardware timer outputs.
* **M1.2 — `bbwire` Companion Trunk:** Wire Pi 4 UART to Pixracer `TELEM1`/`TELEM2` (with RTS/CTS flow control) using `postcard` + COBS framing and ping-pong microsecond clock sync.
* **M1.3 — `bbcrsf` & 4-State Command Mux:** Connect 2.4 GHz CRSF RX at 420k baud; verify < 2 ms hardware-isolated override.
* **M1.4 — Fault-Injection Campaign:** Pull UART wires and `kill -9` `bbnav` under load; verify deterministic `MCU_FAILSAFE` transition within 200 ms over a 24-hour HITL burn-in.

---

## Phase 2: State Estimation & Cheap Surface Rig (Weeks 9-14)
**Hardware Required:** Pixracer F4 + Pi 4 + Low-cost Rover or Twin-Thruster Hull + u-blox M10/F9P GPS
* **M2.1 — SymForce-Generated EKF (`bbcore`):** Generate `#![no_std]` Rust 24-state covariance prediction and GNSS/Mag/Heading fusion kernels via SymForce with golden-vector parity tests.
* **M2.2 — DroneCAN (`bxCAN`) Integration:** 1 Mbps DroneCAN driver on Pixracer CAN1 for external GNSS + compass pucks and smart BMS telemetry.
* **M2.3 — Rover / Boat Field Trials:** Validate Pure Pursuit waypoint following, velocity PID, and heading stability while stationary/drifting outdoors.

---

## Phase 3: NDAA H7 Migration & Airborne Trials (Weeks 15-20)
**Hardware Required:** ARK FPV / ARKV6X + Pi6X *or* Triumph Lucid H7 Wing
* **M3.1 — H7 BSP Swap:** Enable `bsp-ark-h7` / `bsp-lucid-h7` (`stm32h743ii` / `stm32h743vi`), 4 kHz `ICM-42688-P` / `IIM-42653` SPI DMA, dual `FDCAN`, and UART7 RTS/CTS.
* **M3.2 — Bidirectional DShot & RPM Harmonics:** Per-motor eRPM telemetry driving dynamic biquad harmonic notch filters.
* **M3.3 — Free-Flight Quad Trials:** Tethered hover -> CRSF rate/angle -> `bbnav` autonomous velocity trajectories -> mid-flight companion reboot survival test.

---

## Phase 4: `bblink` Reticulum Vertical Integration (Weeks 21-26)
**Hardware Required:** Wi-Fi + 915 MHz HaLow + US915 LoRa Reticulum Nodes
* **M4.1 — Ground CRSF Ingest:** Read 420k CRSF out of EdgeTX JR-bay / USB into ground Reticulum node.
* **M4.2 — Adaptive Rate-Limiter:** 30 Hz velocity teleop over Wi-Fi/HaLow (300 ms deadman) stepping down automatically to 1 Hz discrete supervisory commands over LoRa.
