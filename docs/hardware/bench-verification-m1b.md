# `bbstack` M1b Hardware-Dependent Verification Record (#56)

Tracks the ten suspected hardware-dependent items raised in the 2026-11-24 whole-repo review (`fc87269`, Issue [#56](https://github.com/boxbotix/bbstack/issues/56)).
Evidence labels follow `.agents/rules/safety-path.md`: `measured` (on hardware, naming the artifact/observation), `modelled` (arithmetic or simulation), or `compile-checked`.

**Bench Hardware Tested:**
- **FMU:** `ARK Electronics FPV` (`STM32H743IIK6`, `DBGMCU_IDCODE = 0x2003_6450`, `REV_ID = 0x2003` Rev V, `IIM-42653` IMU on `SPI1`) via `STLink V3` (`probe-rs`)
- **Companion:** `ARK Just A Pi` + Raspberry Pi CM5 (`Linux 6.18.65+rpt-rpi-2712 aarch64`, `/dev/ttyAMA3` @ `921,600` bps RTS/CTS running existing `/usr/local/bin/bbnav` from `3ee60e4`)
- **RC (2026-12-12 bring-up):** ImmersionRC Ghost Átto (`GHST` 1-wire on `PC6`) + Orqa `FPV.Ctrl` (`55.5 Hz`)

---

## Summary Matrix

| # | Checklist Item | Evidence Type | Status | Disposition / Link |
| :--- | :--- | :--- | :--- | :--- |
| 1 | RC link-stats freshness & RF-loss (`GHST` `150 ms` / `CRSF` `300 ms`) | `measured` (`GHST`) | **Settled (`GHST`); `ELRS` moved to backlog** | `GHST` `55.5 Hz` pass recorded separately below; physical 2-wire `ELRS` split to post-MVP backlog #156 per 2026-12-17 owner ruling |
| 2 | `USART6` `32 B` RC DMA ring at `420,000` baud | `measured` (`GHST`) | **Settled (`GHST` `55.5 Hz`); `ELRS` moved to backlog** | `>50,000` `GHST` frames, `0` overruns; `250`/`500 Hz` `ELRS` DMA stress split to post-MVP backlog #156 |
| 3 | Full-duplex `USART6` `CRSF` TX `OpenDrainPullUp` pull-up margin (`ark_h7.rs:1589-1602`) | `modelled` | **Confirmed defect before M2.2 TX** | Filed focused fix issue #157 |
| 4 | `ARK FPV` `PE6` (`nARMED`) external hardware gating schematic trace | `measured` (register) + vendor datasheet | **Open (schematic unpublished)** | Public datasheet (`ARK-DS-ARK-FPV v1.1`) and PX4 `boards/ark/fpv` recorded below; `ARK FPV Production schematic Rev 4.2` is not public, so schematic sheet/circuit trace remains open |
| 5 | `480 MHz` / `VOS0` silicon revision (`DBGMCU_IDCODE` `REV_ID`) | `measured` | **Settled (decision recorded)** | Bench unit confirmed Rev V (`0x2003_6450`); keep unconditional `480 MHz`/`VOS0` for M1b, revisit if non-Rev-V silicon (`< 0x2003`) is ever sourced |
| 6 | Bank 2 ECC flash probe (`ark_h7.rs:980-1118`) deliberate torn-write validation | `measured` | **Pass** | Live STM32H743IIK6 `DBECCERR2` (`0x0400_0000`) caught without `HardFault`; gen 1 fallback & `CorruptUnrecovered` verified |
| 7 | Bank 2 `128 KB` sector erase duration vs `TIM15` time driver & `25 ms` `IWDG1` (#37) | `measured` | **Pass** | Live `825.8 ms` Sector 7 erase during `1 kHz` IMU + `IWDG1` + `40 Hz` `ClockSync`; `erase_max_dt_us = 992 us`, `0` resets, `-11.0 us` bracketing span diff (`±305 us` median RTT/2 uncertainty) |
| 8 | D-cache / MPU non-cacheable DMA region & `UART7` `align(32)` (`ark_h7.rs:1343`, `bsp/mod.rs:94-125`) | `measured` (headroom) + code audit | **Settled (decision recorded)** | Keep D-cache off through Phase 1/2 (`1 kHz` median `loop_dt_us = 991 us`); require full MPU non-cacheable DMA pool + `align(32)` across `SPI1`/`UART7`/`USART6`/BDShot in Phase 3 (`M3.1`) |
| 9 | Clock-sync RTT & offset jitter (`UART7` `921,600` bps) | `measured` | **Pass (M1 deadman)** | `258 us` span (2026-12-12, 142 samples) and `274–298 us` span (2026-12-17, 340 samples), `~10x` tighter than `2.5 ms` bound |
| 10 | Cross-platform `bbsim` float determinism (`x86_64` vs `aarch64`) | `measured` | **Settled (non-bitwise; tolerance required)** | 5,000-tick fixed-input deltas across `x86_64` Linux and `aarch64` Linux CM5 measured for all three domains below |

---

## Detailed Verification Results

### 1–2. RC Freshness, RF-Loss & `32 B` `USART6` DMA Ring (`GHST` Evidence Recorded Separately; `ELRS` Deferred Post-MVP)

- **Measured `GHST` evidence (`3ee60e4`, 2026-12-12, [#56 comment 7659941508](https://github.com/boxbotix/bbstack/issues/56#issuecomment-7659941508)):**
  - `Ghost Átto` + `Orqa FPV.Ctrl` (`55.5 Hz`, `~18 ms` period) over 1-wire `PC6` at `420,000` baud delivered both `0x13` (`LinkStatistics`, `LQ = 100%`) and `0x10` (`Ch 5–8`) inside the `150 ms` freshness windows, maintaining continuous `DirectCrsfOverride` (`P1`) across `250 Hz` telemetry captures (`+0` `McuFailsafe` delta across `SIGKILL` companion outages).
  - Powering off the Orqa handset while keeping Ghost Átto powered stopped UART transmission completely (zero hold-last frames, zero `LQ = 0` frames over a `15 s` SRAM ring read). `CommandMux` withdrew `P1 -> P4` at `150 ms`, `McuRcEndpoint` unlocked (`rc_lock = false`) after `1,000 ms` of silence, and handset power-on cleanly re-locked `P1`.
  - `>50,000` consecutive `14 B` CRC-8 `GHST` frames decoded concurrently with `1 kHz` `SPI1` IMU and `921,600` bps `UART7` traffic with zero DMA overrun, framing, noise, or CRC errors.
- **Physical 2-wire `ELRS` / `CRSF` disposition:** Per the 2026-12-17 binding owner ruling (recorded in [PR #152 comment 7806640962](https://github.com/boxbotix/bbstack/pull/152#issuecomment-7806640962): *"i do not have an elrs radio so we need to move anything elrs related to backlog - it is not a priority for mvp"*), physical 2-wire `ELRS` swap, `300 ms`/`150 ms` freshness and RF-loss observations, and `250`/`500 Hz` DMA stress with idle-line wakeup and latency measurements are tracked in post-MVP backlog issue **#156**.

### 3. Full-Duplex `USART6` `CRSF` TX `OpenDrainPullUp` Pull-Up Margin (`ark_h7.rs:1589-1602`)

- **Finding (`modelled` — confirmed electrical defect before M2.2 TX, filed as #157):**
  - `firmware/bbpilot/src/bsp/ark_h7.rs:1590` sets `cfg.tx_config = OutputConfig::OpenDrainPullUp` for `RcPhysicalBus::CrsfFullDuplexPc6Pc7`.
  - Per ST `STM32H743` datasheet `DS12110`, internal GPIO pull-up resistance is `R_PU = 30–50 kΩ` (`40 kΩ` typ). Into `20–30 pF` combined pin, JST-GH pigtail, and receiver input capacitance, the passive `10–90%` rise time is `t_r ≈ 2.2 × R × C ≈ 1.8–3.3 us`, which approaches or exceeds a single `2.38 us` bit period at `420,000` baud.
  - Because `USART6` TX is passive RX-only in Phase 1, this does not affect current bench reception. Before enabling `M2.2` downlink telemetry TX, **#157** tracks switching fixed/locked `CrsfFullDuplexPc6Pc7` to `OutputConfig::PushPull` while preserving `OpenDrainPullUp` during `RcReceiverMode::Auto` scanning (so an active 1-wire `GHST` receiver wired to `PC6` cannot short against a `PushPull` idle-HIGH `PC6` during the `250 ms` scan dwell).

### 4. `ARK FPV` `PE6` (`nARMED`) External Hardware Gating — **OPEN**

- **What was inspected:**
  - Official vendor datasheet `ARK-DS-ARK-FPV` v1.1 (`ARK-Electronics/ark-hardware`, `ARK_FPV/datasheet/ARK_FPV_Datasheet.pdf`, HW Rev 4.2, compiled from *ARK FPV Production schematic Rev 4.2*):
    - Page 1 (`ELECTRICAL`): `PWM outputs: 3.3 V logic, 220 Ω series, signal only`; `9 PWM outputs, DShot and bidirectional DShot capable`.
    - Page 2 (`NOTES`): `PX4 runs DShot and bidirectional DShot on outputs 1–8; output 9 is PWM only.`
    - Page 3 (`CONNECTOR PINOUTS`): Enumerates all ten external connectors (`ESC`, `SPI`, `PWM EXTRA`, `GPS`, `TELEM`, `VTX`, `DEBUG`, `RC`, `CAN`, `POWER AUX`); no external connector pin carries `nARMED` or `PE6`.
  - Tier 1 upstream `PX4/PX4-Autopilot` (`boards/ark/fpv/src/{board_config.h,init.c,timer_config.cpp}`, BSD-3-Clause): defines `DIRECT_PWM_OUTPUT_CHANNELS 9`, maps `PE6` to `BOARD_INDICATE_EXTERNAL_LOCKOUT_STATE`, and drives all 9 PWM GPIOs LOW directly in `board_on_reset`.
  - Live `ARK FPV` register readout (`probe-rs read --chip STM32H743IIKx b32 0x58021000 6` on 2026-12-17): `GPIOE_MODER = 0xffeec57f` (`PE6 = 0b00 INPUT`), `GPIOE_PUPDR = 0x00100000` (`PE6 = 0b00 FLOATING`), `GPIOE_IDR = 0x00000578` (`PE6 = 1 HIGH`).
- **Why this item remains OPEN:** `ARK FPV Production schematic Rev 4.2` is not publicly published in `ARK-Electronics/ark-hardware` (only the 3-page datasheet, 3D STEP/U3D PDF, and case files are public). Without the schematic sheet, we cannot cite the exact sheet and connected circuitry on `PE6` (for example whether `PE6` connects only to an external pull-up/test pad or to any internal lockout circuit). Keep this item open on **#56** until the Rev 4.2 schematic or vendor confirmation is obtained.

### 5. `480 MHz` / `VOS0` Silicon Revision (`DBGMCU_IDCODE` `REV_ID`)

- **Measured (`2026-12-12` and re-read `2026-12-17`):**
  - `probe-rs read --chip STM32H743IIKx b32 0x5C001000 1` returned `0x20036450` (`DEV_ID = 0x450`, `REV_ID = 0x2003` = Revision V).
  - Release `bbpilot` (`480 MHz` `SYSCLK`, `VOS0`, `25 ms` `IWDG1`) ran `>95 min` (`>5,700,000` `1 kHz` IMU ticks) with zero faults or watchdog resets (`#56` comment `7659941508`).
- **Decision recorded with evidence:** `firmware/bbpilot/src/bsp/mod.rs:208-244` keeps unconditional `480 MHz` / `VOS0` configuration for M1b without adding runtime clock-scaling branches, because the target `ARK FPV` hardware ships Revision V `STM32H743IIK6` silicon and `STM32H743` Rev Y (`0x1003`, `400 MHz` / `VOS1` max per `DS12110` / `ES0392`) is obsolete. Revisit a boot-time `REV_ID >= 0x2003` guard/fallback only if non-Rev-V hardware is ever introduced.

### 6. Bank 2 ECC Flash Probe (`ark_h7.rs:980-1118`) Deliberate Torn-Write Validation — **PASS**

- **Measured (`2026-12-17`, temporary uncommitted probe built from `HEAD` `63440ee` `ark_h7.rs` on live `ARK FPV` `STM32H743IIK6`, `PE6` high-Z, actuators `0 V` LOW):**
  - **Initial condition:** Bank 2 Sector 6 (`0x081C_0000`) held untouched factory PX4 firmware bytes (`25004604...`), cleanly triggering `CorruptUnrecovered` at boot.
  - **Over-program note:** Programming `[0xAAAA_AAAA; 8]` followed by `[0x5555_5555; 8]` produces all-zeros (`0x0000_0000`), which has a valid all-zero ECC syndrome on STM32H7 (`FLASH_SR2 = 0x0000_0000`). Over-programming a non-zero conflicting pattern (`w1 = [0xFFFF_5555; 8]`, then `w2 = [0xFFFF_AAAA; 8]` without erasing, `sr_w1 = sr_w2 = 0x0001_0000` `EOP2`) at Bank 2 offset `0x000C_0100` (physical `0x081C_0100`, slot 1 immediately after valid gen 1 at `0x081C_0000`) produced a genuine hardware double-bit ECC fault after flushing the Flash read buffer:
    - Captured raw fault registers inside the `FAULTMASK=1` + `SCB->CCR.BFHFNMIGN=1` probe window:
      - `FLASH_SR2 = 0x0400_0000` (`DBECCERR2` bit 26 asserted)
      - `FLASH_ECC_FA2R = 0x0000_6008` (exact match to `0x000C_0100 >> 5 = 0x6008`)
      - `SCB->CFSR = 0x0000_8200` (`BFARVALID | PRECISERR`)
      - `SCB->BFAR = 0x081C_0100` (exact flashword address)
      - `SCB->SHCSR = 0x0000_0000`
  - **Production `Bank2EccFlash::read_flashword_guarded` (`ark_h7.rs:980-1118`):**
    - Returned `Err(Bank2FlashError::UncorrectableEcc)` with zero `HardFault` or `BusFault` reset, and cleanly cleared `FLASH_SR2`, `SCB->CFSR`, and `SCB->SHCSR` back to `0x0000_0000`.
  - **Production `BootParamState::load_ecc` (`ark_h7.rs:1254`):**
    - Valid gen 1 (`0x081C_0000`) + hardware `DBECCERR2` slot 1 (`0x081C_0100`): returned `Loaded { generation: 1, formatted_fresh: false, corrupt_slots_skipped: 1 }` with `active_params == ParamBlock::ark_fpv_default()`.
    - Corrupt-only hardware `DBECCERR2` at slot 0 (`0x081C_0000`, Sector 7 erased): returned `BootParamStatus::CorruptUnrecovered` with `disarmed_reconfigure_target == None` (actuators held at `0 V` LOW), zero `HardFault` resets.

### 7. Bank 2 `128 KB` Sector Erase Duration vs `TIM15` Time Driver & `25 ms` `IWDG1` (#37) — **PASS**

- **Measured (`2026-12-17`, live `ARK FPV` + existing healthy CM5 `/usr/local/bin/bbnav` over `UART7` `921,600` bps):**
  - **Pre-watchdog Sector 6 & 7 erase baseline (Probe A, `HEAD` `ark_h7.rs` non-masking `FLASH_CR2`):**
    - Sector 6 (`0x081C_0000`, `128 KB`): `842,990 us`, `854,019 us`, `845,169 us` (`843.0–854.0 ms`)
    - Sector 7 (`0x081E_0000`, `128 KB`): `824,699 us` (`824.7 ms`)
  - **Live concurrent erase under `1 kHz` `SPI1` IMU + `25 ms` `IWDG1` + `TIM15` + `40 Hz` CM5 `ClockSync` (Probe B, `3ee60e4` `Bank2EccFlash` identical to `HEAD`, `8.5 s` CM5 MCAP capture `2,923` messages, `0` drops):**
    - Sector 7 (`0x081E_0000`, `128 KB`) erase started at `tick = 4,000` (`t_mcu_us = 4,039,913`) and completed at `tick = 4,833` (`t_mcu_us = 4,865,719`): **`dt_us = 825,806 us` (`825.8 ms`)** across **`833` consecutive `1 kHz` control-loop iterations**.
    - Control loop & watchdog: `pre_max_dt_us = 1,021 us`, **`erase_max_dt_us = 992 us`** (`250 Hz` telemetry `loop_dt_us` median `991 us`, max `992 us` across pre/during/post), **`imu_fault_delta = 0`**, **`0` `IWDG1` (`25 ms`) resets**, `0` `bbwire` CRC/schema errors, `0` rejected/unmatched `Pong` frames.
    - **`TIM15` timing difference and uncertainty vs CM5 monotonic clock (`340` locked `40 Hz` `Ping`/`Pong` updates across PRE `n=143`, DURING `n=33`, POST `n=164`):**
      - `TIM15` overflows every `65,536 us` (`>= 12` hardware period rollovers during the `825.8 ms` erase); zero `65.536 ms` overflow jumps occurred.
      - Bracketing `250 Hz` telemetry span (`t_mcu_us` `4,039,913..4,865,719`): `d_mcu_us = 824,793 us`, `d_cm5_us = 824,782.0 us`, measured difference **`-11.0 us`**.
      - `ClockSync` `offset_us` median: PRE `470,224.0 us` (`span = 298 us`, `rtt_us` `530..1,219`, med `586 us`), DURING `470,219.0 us` (`span = 274 us`, `rtt_us` `605..968`, med `609 us`), POST `470,208.0 us` (`span = 280 us`, `rtt_us` `605..1,158`, med `616 us`).
      - `POST - PRE` median shift: **`-16.0 us`** (`mean: -21.4 us`), consistent with the steady **`-4.42 ppm`** (`-4.42 us/s`) linear crystal frequency drift between the `ARK FPV` `16 MHz` HSE and the CM5 clock (`max` linear-fit residual `217.5 us` overall, `207.8 us` during erase).
      - **Measurement uncertainty:** single-sample `ClockSync` RTT half-width `±305 us` median (`±610 us` max) and `274–298 us` steady-state `ClockSync` offset jitter span (`|Δoffset_us| <= 274 us`).
  - **Bench restoration:** Flashed clean unmodified `3ee60e4` `bbpilot` ELF back to `ARK FPV` Bank 1, verified valid `BBPM` v2 gen 1 record at `0x081C_0000` (`4d504242 00f00002 00000001 00000000`), and confirmed passive `2 s` CM5 `bbnav trunk` returned `state=Healthy clock_locked=true rtt_us=562 rx_mismatch=0 mcu_crc_err=0 mcu_imu_ok=true mcu_imu_faults=0`.

### 8. D-Cache / MPU Non-Cacheable DMA Region & `UART7` `align(32)`

- **Code audit + live CPU headroom (`firmware/bbpilot/src/bsp/mod.rs:94-125`, `ark_h7.rs:683,696,710,1343,1443,1513`):**
  - `SCB::enable_icache()` is active while `D-Cache` is kept disabled per `openspec/specs/firmware-bsp/spec.md:25` so all `D1 AXISRAM` DMA buffers remain hardware-coherent.
  - On live `ARK FPV` hardware (Item 7 above), the `1 kHz` `SPI1` IMU + `921,600` bps `UART7` + `420,000` bps `USART6` + Bank 2 erase loop held `loop_dt_us` median `991 us`, max `992–1,021 us` with zero overruns or watchdog pressure.
  - `AlignedDmaRxRing` (`UART7_RX_DMA_RING`, `ark_h7.rs:1343`) lacks `#[repr(align(32))]` (unlike `AlignedUsart6DmaRxRing` at `ark_h7.rs:1513`), and `SPI1` (`ark_h7.rs:683,696,710`) and `UART7` TX (`ark_h7.rs:1443`) also use stack-allocated buffers — so aligning `UART7_RX_DMA_RING` alone is insufficient for D-cache safety.
- **Decision recorded with evidence:** Keep `D-Cache` disabled through Phase 1 and Phase 2 (`1 kHz` has wide CPU margin at `480 MHz` with `I-Cache`). Before enabling `D-Cache` for `4 kHz` DSP in Phase 3 (`M3.1`), allocate a dedicated MPU non-cacheable DMA pool (`D2 SRAM` or MPU-marked `D1 AXISRAM` section, `align(32)`-aligned) covering `SPI1`, `UART7` TX/RX, `USART6` TX/RX, and `TIM5`/`TIM8` BDShot DMA buffers.

### 9. Clock-Sync RTT & Offset Jitter

- **Measured (`2026-12-12` [#56 comment 7659941508](https://github.com/boxbotix/bbstack/issues/56#issuecomment-7659941508) and corroborated `2026-12-17` in Item 7 above):**
  - `2026-12-12` (`142` updates): `rtt_us` `583` min / `631` med / `1,061` max; `|Δoffset_us|` `1` min / `93` med / `246` max (`258 us` peak-to-peak span).
  - `2026-12-17` (`340` updates): `rtt_us` `530` min / `609` med / `1,219` max; `|Δoffset_us|` `<= 274 us` (`274–298 us` span).
  - Roughly `10x` tighter than the `2.5 ms` single-sample review bound, providing wide margin for the `200 ms` companion deadman. If future `M2+` sensor-timestamp alignment needs sub-100 us stability, add a minimum-RTT sliding window filter then.

### 10. Cross-Platform `bbsim` Float Determinism (`x86_64` vs `aarch64`)

- **Measured (`2026-12-17`, identical `release` binary logic from `HEAD` `63440ee` `bbsim::physics::SitlVehicle` executed on `x86_64` Linux `Ubuntu 24.04` and `aarch64` Linux bench CM5 `6.18.65+rpt-rpi-2712`):**
  - **Fixed inputs (5,000 ticks @ `dt_us = 1_000`, `5.0 s` total per domain):** `SitlConfig { origin: Wgs84Origin::default(), current_ned_m_s: [0.35, 1.25], wind_ned_m_s: [-0.8, 0.6, 0.15] }`; ticks `0..2,500` armed `DirectCrsfOverride` (`roll=0.35, pitch=0.45, yaw=-0.25, throttle=0.65`); ticks `2,500..5,000` armed `CompanionAutonomous` velocity (`vx=2.25, vy=-1.15, vz=-0.4, yaw_rate=0.35`).
  - **Measured max absolute deltas & max ULP (`x86_64-unknown-linux-gnu` vs `aarch64-unknown-linux-gnu`):**

| Field | `Quadcopter` max `\|Δ\|` (max ULP) | `Rover` max `\|Δ\|` (max ULP) | `SurfaceBoat` max `\|Δ\|` (max ULP) |
| :--- | :--- | :--- | :--- |
| `pos_ned_f64` (`m`) | `7.01e-6` | `4.16e-6` | `4.87e-6` |
| `pos_ned_m` (`f32`, `m`) | `7.63e-6` (`8` ULP) | `3.81e-6` (`43` ULP) | `4.77e-6` (`10` ULP) |
| `vel_ned_m_s` (`m/s`) | `2.38e-7` (`2` ULP) | `1.67e-6` (`7` ULP) | `6.74e-6` (`226` ULP) |
| `quat_wxyz` | `9.69e-7` (`75` ULP) | `1.49e-7` (`10` ULP) | `1.19e-6` (`20` ULP) |
| `body_rates_rad_s` (`rad/s`) | `4.02e-7` (`36` ULP) | `3.84e-7` (`103` ULP) | `0.0` (`0` ULP) |
| `accel_body_m_s2` (`m/s²`) | `2.19e-6` (`147` ULP) | `1.15e-4` (`16,841` ULP near zero) | `4.57e-5` (`1,184` ULP) |
| `yaw` / `cog` / `crab` (`rad`) | `2.00e-6` (`252` ULP) | `2.98e-7` (`10` ULP) | `6.79e-6` (`66` ULP) |
| `wgs84` (`lat_e7`, `lon_e7`, `alt_mm`, `hdg_cdeg`) | **Exact match (`0` delta)** | **Exact match (`0` delta)** | **Exact match (`0` delta)** |

- **Finding:** `bbsim` is **not** bitwise identical across `x86_64` and `aarch64` due to platform `libm` transcendental (`sin`, `cos`, `atan2`, `hypot`) and FMA rounding differences accumulated across 5,000 substeps (macOS `aarch64` Apple `libm` also diverges by `~1e-6–6e-6 m` from Linux `aarch64` glibc `libm`). Any future `bbsim` golden traces must assert bounded numeric tolerances (e.g. `<= 1e-4` on pose/velocity/attitude, `<= 1e-3` on derived accelerations) rather than bitwise equality or file hashes unless `bbsim` switches transcendentals to a pure-Rust deterministic `libm`.
