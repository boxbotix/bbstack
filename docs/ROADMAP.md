# BoxBotix (`bbstack`) Execution Roadmap

Standardizes bench bring-up, legged QDD locomotion, and multi-domain field deployment on the NDAA-compliant **Unified BrainBox** (**`ARK FPV` `STM32H743II` + `ARK Just A Pi` Raspberry Pi CM5**) paired with a `planned` per-node IP mesh router (`Gateworks GW7200` + `GW16167` 925 MHz HaLow under consideration; not covered by the NDAA statement), scaling cleanly across legged (`PhoneBot` Biped & 12-DoF DeWalt 20V QDD Quadruped), marine (`BlueBoat` + `moteus-c1` Smart Winch), ground rover, and multirotor rigs.

---

## Phase 0 & Phase 1: Workspace Bootstrap, SITL & BrainBox Trunk Foundation (`Completed`: `M0` / `M1` / `M1b` / `M1.5`)
**Hardware:** `ARK FPV` (`STM32H743IIK6`) + `ARK Just A Pi` (CM5) + `ARK PAB Power` + `STLINK-V3MINIE` + 2.4 GHz `GHST` RX (Orqa Ghost Átto)
* **M0 / M1.5 — Workspace, Multi-Domain SITL & `0xB1` MAVLink Edge (`Done`):** `#![no_std]` / `#![forbid(unsafe_code)]` Cargo workspace (`bbcore`, `bbwire`, `bbcrsf`, `bbsim`, `bbnav`, `bblink`, `firmware/bbpilot`), `.mcap` + Foxglove telemetry, and signed/loopback `0xB1` MAVLink UDP edge for `bbops`.
* **M1 / M1b — ARK FPV H7 BSP, `bbwire` Trunk & `bbcrsf` Safety Mux (`Done`):** `SPI1` DMA `IIM-42653`/`LSM6DSV32X` IMU, Bank 2 A/B ECC Flash `ParamStore`, `UART7` ↔ `UART3` `RTS`/`CTS` COBS+`CRC-32C` trunk with `100 ppm` `ClockSync`, `420k` 1-wire `GHST` hardware qualification (modelled `< 2 ms` DMA-to-mux latency; 2-wire `CRSF` host-tested only, `#156` closed not planned), and live serial-trunk `bbnav hitl-soak` 5-minute blackout qualification (`#9` / PR `#159`; 24-hour continuous burn-in deferred to `#185` in `M6`).

---

## Gate 1 (`M2`): `PhoneBot` 13-DoF Biped, Indoor Rover, `50 Hz bbpolicy` & HaLow UX (Dec '26 – Feb '27)
**Hardware:** Unified BrainBox (`ARK Just A Pi` CM5 + `ARK FPV`) + `ARK 12S PAB Power Module` (`INA238` `/dev/i2c-1`) + `planned` node mesh router (`GW7200` + `GW16167` 925 MHz HaLow) + `13x ROBOTIS DYNAMIXEL XL430-W250-T` (`ROBOTIS U2D2` `FT232H` USB on CM5 + passive `11.1 V` 3S Power Hub; `ARK FPV` `GPS` header free) + Indoor Rover
* **M2.1 — `bbwire` v6 `16`-Axis `JointBus` Framing, `3 Mbps` Trunk & `aux_posture_stand` (`bbwire`, `bbcore`, `bbcrsf`):** Upgrade companion trunk provisioning to `3,000,000` bps (`CTS`/`RTS`), add `MAX_JOINTS = 16` fixed-LE `i16` true-joint-space command and `200 Hz` telemetry frames (`<= 244 B` payload), add legged domain IDs (kept disarmed until `M2.2`) and `aux_posture_stand` (`#52`), and add `#31` companion `ArmRequest` (`#90`).
* **M2.2 — `bbdxl`, CM5 `U2D2` `100 Hz` `Biped` `JointBus`, `ARK 12S PAB` Power & Legged `P1_CROUCH_SAFE` (`bbdxl`, `bbcore`, `bbdrv`, `bbnav`, `#164`/`#215`/`#216`):** `#![no_std]` DYNAMIXEL Protocol 2.0 `Sync Write (0x83)` / `19 B` `Sync Read (0x82)` (velocity, position, input voltage, temperature) codec, `JointBus` trait + `~0.7 s` cosine-damped `P1_CROUCH_SAFE` → `Torque Enable = 0` posture supervisor (`bbcore::legged`), retired `ARK FPV` `USART1` `DxlUartBus` freeing `GPS` (`PB6`–`PB9`) across all domains (`#215`), CM5 `/dev/i2c-1` `ARK 12S PAB` (`INA238` `0x45`) board power telemetry (`#215`), and single-process Linux `U2D2` `100 Hz` runner (`--dxl-serial`, FTDI `latency_timer = 1 ms`) + `/joint/telemetry` recording (`#216`).
* **M2.3 — `50 Hz` `bbpolicy` (`tract-onnx`) & `MuJoCo` SITL Bridge (`bbpolicy`, `bbnav`, `bbsim`):** Pure-Rust `50 Hz` true-joint-space ONNX policy runner + lockstep `MuJoCo` multibody `JointBus` bridge onto `VirtualReflexNode`.
* **M2.4 — Wi-Fi / 925 MHz HaLow COP & Indoor Rover Parity (`bblink`, `bbnav`):** Ground-node IPC (`#128`), `300 ms` deadman twist/posture teleop, Rover `>90°` course fix (`#98`), and live `PhoneBot` + Indoor Rover demo.

---

## Gate 2 (`M3`): `#![no_std]` 5 Mbps `FDCAN1`, `MoteusCanBus` & Marine CTD Winch (Mar – May '27)
**Hardware:** Unified BrainBox + `mjbots moteus-c1` + `BlueBoat` Smart CTD Winch
* **M3.1 — `bbmoteus` & `ARK FPV` 5 Mbps `FDCAN1` BRS Driver (`bbmoteus`, `bbpilot`):** `#![no_std]` `moteus` CAN-FD multiplex codec (compact `16–24 B` `i16` cyclic queries + `f32` safety writes) and `embassy-stm32` `FDCAN1` (`PD0`/`PD1`) `1 Mbps` arbitration / `5 Mbps` BRS pure CAN-FD scheduler (`200–250 Hz`).
* **M3.2 — `SurfaceBoat` + 1-Axis `JointBus` Q-Axis Winch Loop (`bbcore`, `bbnav`):** Compose `SurfaceBoat` helm with 1-axis `MoteusCanBus` Q-axis torque/payout control, retiring `ARK FPV` 5 Mbps CAN-FD risk on customer marine hardware.

---

## Gate 3 (`M4`): 3-DoF IP65 QDD Bench Leg, 4-Bar Jacobian & DeWalt 20V Guardrails (Spring '27)
**Hardware:** `ARK FPV` + `Orqa Ghost` + `3x SteadyWin GIM8108-9 (24V Delta)` + `3x moteus-r5` + CNC IP65 Heatsink Caps + `225 mm` `1.55:1` 4-Bar Leg + `1x mjbots mjpower-ss` + DeWalt `DCBP520` 20V Pack
* **M4.1 — Closed-Form 4-Bar Knee Jacobian (`bbcore::legged`, `bbmoteus`):** True-joint `theta_knee` ↔ motor mapping (`r1 = 32.0 mm`, `r2 = 49.6 mm`, `dq_knee = J * dq_m`, `tau_m = J * tau_knee`, $J(q_m)^2$ `kp`/`kd` scaling) and hard `30° <= gamma <= 150°` linkage clamp.
* **M4.2 — Quadruped `P1_KINEMATIC_STAND` (`bbcore`, `bbpilot`):** Linux-free `ARK FPV` + `Orqa Ghost` `~1.0 s` cosine stand-up and roll/pitch/height trim interpolator (`Quadruped` only; centered-stick gate).
* **M4.3 — DeWalt 20V Regen & Squat Scope Verification:** Pre-arm + periodic `moteus-r5` enforcement (`max_regen_power_W = 12.0`, `flux_brake_min_voltage = 20.7`, `0.05 Ω`), `< 5.0 °C` zero-regen cold-weather clamp, and `15.3 V` auto-squat cutoff scope-tested on a `21 V` `DCBP520` drop rig.

---

## Gate 4 (`M5`): Full 12-DoF QDD Quadruped Sim-to-Real, US Stairs & Overwatch (Mid 2027)
**Hardware:** Complete 12-DoF QDD Chassis (`12x GIM8108-9` + `moteus-r5` + `2x mjpower-ss` + `2x DeWalt DCBP520` + Unified BrainBox + optional `IDs 13..16` EO/Seek Thermal Turret or Micro-Arm)
* **M5.1 — 12+4 Axis `250 Hz` `FDCAN1` Scheduler & Dual-Bank Squat (`bbpilot`, `bbcore`):** `~2.0–2.65 ms` 12-leg cycle (`IDs 1..12`) + top-deck pass-through (`IDs 13..16`) inside `4.0 ms`, with coordinated 4-leg `P1_CROUCH_SAFE` whenever Front (`1..6`) or Rear (`7..12`) `VBUS <= 15.3 V`.
* **M5.2 — Proprioceptive Contact Estimator & `BellyFlopPerch` (`bbcore`, `bbnav`):** Torque-residual foot-contact + leg-kinematic velocity estimator (zero foot sensors) and `0 W`-motor `BellyFlopPerch` (`9.5–15 hr` EO/IR overwatch at `12–17 W`, excluding the `planned` node router).
* **M5.3 — Sim-to-Real Gait, `194 mm` US Stairs & Fault Sign-Off (`bbpolicy`, `bbsim`):** `MuJoCo MJX` -> `50 Hz` `bbpolicy` walk, `7.0–7.75 in` (`194 mm`) US IBC stair climb, and mid-stride `kill -9 bbnav` → `P1_CROUCH_SAFE` survivability sign-off.

---

## Modular Multi-Domain Tracks (`M6` — Preserved On Demand)
* **M6a — Outdoor GNSS & 24-State SymForce EKF (`bbcore`, `bbnav`):** Reproducible SymForce covariance/GNSS/Baro/Mag fusion kernels (`#45`), `BodyRateSetpoint` controller refactor (`#46`), and optional generic-GCS read-only MAVLink telemetry (`#108`) for outdoor `SurfaceBoat`, `Rover`, and `Quadcopter` missions.
* **M6b — 4 kHz Gyro DSP, BDShot Airborne Quad & 24-Hour Burn-In (`bbpilot`, `bbcore`, `bbnav`):** `InterruptExecutor` 4 kHz `SPI1` DMA rate loop (`#50`), QUICKSILVER dynamic notch + BDShot eRPM harmonics, pre-launch/touchdown quad latches (`#84, #86, #87`), free-flight multirotor trials, and the 24-hour continuous live serial-trunk HITL burn-in (`#185`).
