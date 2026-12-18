# BoxBotix (`bbstack`) Execution Roadmap

Standardizes bench bring-up and field deployment directly on NDAA-compliant connectorized hardware (**`ARK FPV` `STM32H743II` + `ARK Just A Pi` Raspberry Pi CM5**), preserving zero-debt compute scaling to **`ARK Just A Jetson` (Orin)** over identical JST-GH / Molex CLIK-Mate / Hadron harnesses.

---

## Phase 0: Workspace Bootstrap & Pure-Rust SITL (Weeks 1-4)
**Hardware Required:** Laptop only
* **M0.1 — Monorepo & CI Gates:** Initialize Cargo workspace (`bbcore`, `bbwire`, `bbcrsf`, `bbsim`, `bbnav`, `bblink`, `firmware/bbpilot`). Enforce `#![no_std]` and `#![forbid(unsafe_code)]` in `bbcore`.
* **M0.2 — `bbsim` Multi-Domain Physics:** Deterministic 6-DOF simulator supporting Quad aerodynamics, Rover kinematics, and Boat hydrodynamic drag + cross-current drift.
* **M0.3 — Controllers & Mixers (`bbcore`):** Cascaded SO(3) attitude + rate PIDs (`QuadMode`), closed-loop speed + heading controller (`SurfaceMode`), and static actuator mixers.
* **M0.4 — Foxglove & `.mcap` Pipeline (`bbnav`):** Stream live vehicle pose and PID telemetry to Foxglove Studio over WebSocket while recording `.mcap` logs.

---

## Phase 1: Bench Link & ARK FPV H7 Bring-Up (Weeks 5-8)
**Hardware Required:** `ARK FPV` (`STM32H743IIK6`) + `ARK Just A Pi` (CM5 eMMC or Lite) + `ARK PAB Power` + `STLINK-V3MINIE` / `ARK Pixhawk Debug Adapter` + 2.4 GHz `GHST` / `CRSF` RX (Orqa Ghost Atto / ELRS 2.4)
* **M1.1 — `bbpilot` ARK H7 BSP:** Bring up `embassy-stm32` (`stm32h743ii`) on `ARK FPV` at 480 MHz: `defmt-rtt` over SWD, `SPI1` DMA `IIM-42653` / `LSM6DSV32X` IMU driver, CRC32 internal Flash parameter store, and 9 direct hardware timer outputs (`TIM5` / `TIM8` / `TIM4`).
* **M1.2 — `bbwire` Companion Trunk:** Wire `ARK Just A Pi` `UART3` (`/dev/ttyAMA3`) via 5-conductor null-modem JST-GH crossover (Pin 1 `5V` omitted) to `ARK FPV` `TELEM` (`UART7`, hardware `RTS`/`CTS` flow control) using `postcard` + COBS framing and ping-pong microsecond clock sync.
* **M1.3 — `bbcrsf` (`CRSF` + `GHST`) & 4-State Command Mux:** Connect 2.4 GHz `GHST` (Orqa Ghost Atto 1-wire half-duplex on `ARK FPV` `RC` Pin 3 `PC6`) or 2-wire `CRSF` (`PC6`/`PC7`) RX to `USART6` at 420k baud; measure `< 2 ms` hardware-isolated override (currently modelled only).
* **M1.4 — Fault-Injection Campaign:** Pull UART wires and `kill -9` `bbnav` under load; measure deterministic `MCU_FAILSAFE` transition within 200 ms over a 24-hour HITL burn-in.

---

## Phase 2: State Estimation & Surface Rig (Weeks 9-14)
**Hardware Required:** `ARK FPV` + `ARK Just A Pi` (CM5) + `ARK PAB Power` + Rover or Twin-Thruster Hull + GNSS / Compass
* **M2.1 — SymForce-Generated EKF (`bbcore`):** Generate `#![no_std]` Rust 24-state covariance prediction and GNSS/Mag/Heading fusion kernels via SymForce with golden-vector parity tests.
* **M2.2 — DroneCAN (`FDCAN1`) & Onboard Baro/Mag:** 1 Mbps DroneCAN driver on `ARK FPV` `CAN` (`PD0`/`PD1`) plus `I2C2` `BMP388`/`BMP390` and `I2C4` `IIS2MDC` sensor fusion for external GNSS + compass pucks and smart BMS telemetry.
* **M2.3 — Rover / Boat Field Trials:** Validate Pure Pursuit waypoint following, velocity PID, and heading stability while stationary/drifting outdoors.

---

## Phase 3: 4 kHz DSP, Bidirectional DShot & Airborne Trials (Weeks 15-20)
**Hardware Required:** `ARK FPV` + `ARK 4IN1 ESC CONS` + `ARK Just A Pi` (CM5) *(optional EO/IR & compute flex: `ARK Hadron Adapter` + `ARK Just A Jetson`)*
* **M3.1 — 4 kHz Gyro & Dynamic Notch Pipeline:** Scale `SPI1` DMA IMU loop from 1 kHz to 4 kHz with QUICKSILVER-derived PT1/PT2/biquad + Sliding DFT dynamic notch filters (and optional `bsp-lucid-h7` target parity).
* **M3.2 — Bidirectional DShot & RPM Harmonics:** Per-motor eRPM telemetry on `TIM5`/`TIM8` DMA driving dynamic biquad harmonic notch filters.
* **M3.3 — Free-Flight Quad Trials:** Tethered hover -> CRSF rate/angle -> `bbnav` autonomous velocity trajectories -> mid-flight companion reboot survival test.

---

## Phase 4: `bblink` Reticulum Vertical Integration (Weeks 21-26)
**Hardware Required:** Wi-Fi + 915 MHz HaLow + US915 LoRa Reticulum Nodes
* **M4.1 — Ground CRSF / GHST Ingest:** Read 420k CRSF or GHST out of EdgeTX / Orqa JR-bay or USB into ground Reticulum node.
* **M4.2 — Adaptive Rate-Limiter:** 30 Hz velocity teleop over Wi-Fi/HaLow (300 ms deadman) stepping down automatically to 1 Hz discrete supervisory commands over LoRa.
