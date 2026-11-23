# Design: `bbpilot-m1-1b`

Architect: `gemini` (`gemini-4-carbon`, `low`)

## Context

- `Cargo.toml:28` pins `crc = { version = "3.4", default-features = false }`; `firmware/bbpilot/Cargo.lock:268-308` already resolves `crc 3.4.0` and `embedded-storage 0.3.2` via `embassy-stm32 0.6.0`, while `crates/bbcore/Cargo.toml:9-13` depends only on `bbwire`, `nalgebra`, and `num-traits`.
- `crates/bbcore/src/lib.rs:1-20` exports `actuator`, `ekf`, and `mux` (`git log -S 'IIM42653'`, `git log -S 'LSM6DSV32X'`, `git log -S 'NorFlash'` confirm zero IMU or Flash parameter modules exist). `crates/bbcore/src/ekf/mod.rs:14-18` and `crates/bbwire/src/lib.rs:60-72` (`McuTelemetry.{body_rates_rad_s, accel_body_m_s2}`) establish right-handed NED/FRD (`+X` Forward, `+Y` Right, `+Z` Down) SI units.
- `firmware/bbpilot/Cargo.toml:16` enables `embassy-stm32` `["rt", "time-driver-tim15", "exti", "memory-x", "defmt"]`. `firmware/bbpilot/src/bsp/mod.rs:47-50` configures `960 MHz` `PLL1` VCO with `divq: Some(PllDiv::DIV4)` (`240 MHz` `PLL1_Q`, the default `SPI123` kernel clock).
- `firmware/bbpilot/src/bsp/ark_h7.rs:394-513` and `src/main.rs:11-25` initialize `PE6` (`nARMED`), RGB LEDs, and 9 PWM channels without claiming `SPI1` (`PA5`/`PG9`/`PB5`/`PI9`), `PF2` (`DRDY`), `PI11` (`VDD_3V3_SENSORS1_EN`), or `FLASH` (`docs/BOOTSTRAP.md:20,22`). `firmware/bbpilot/src/bsp/lucid_h7.rs:20-72` provides the `480 MHz` `bsp-lucid-h7` parity stub.
- Tier-1 BSD-3 `PX4/PX4-Autopilot` (`boards/ark/fpv/{src/spi.cpp,init/rc.board_sensors}`, `src/drivers/imu/invensense/iim42653/*`, `src/drivers/imu/st/lsm6dsv/*`, `src/lib/conversion/rotation.h` at `3d743529c52fed29cb0ab46644d10338647d2c0f`) confirms:
  1. Both `ARKFPV000` (`IIM-42653`) and `ARKFPV001` (`LSM6DSV32X`) share `SPI1` (`CS=PI9`, `DRDY=PF2`, `PowerEn=PI11`) and board rotation `-R 14` (`ROTATION_ROLL_180_YAW_270`: chip FLU -> sensor FRD `(x, -y, -z)` -> body FRD `(+y_chip, -x_chip, +z_chip)`).
  2. `IIM-42653` Bank 0 `0x1D..=0x2A` outputs big-endian `[Temp, Accel, Gyro]` (`±4000`/`±2000 dps` = `FS/32768`, `±32`/`±16 g` = `FS*g/32768`, `0x8000` = reset invalid-sample sentinel); `LSM6DSV32X` `0x20..=0x2D` outputs little-endian `[Temp, Gyro, Accel]` with ST gyro sensitivity `140 mdps/LSB` (`±4000 dps`) / `70 mdps/LSB` (`±2000 dps`) — *not* `FS/32768`.

## Goals / Non-Goals

**Goals:**
- Provide `#![no_std]`, `#![forbid(unsafe_code)]`, zero-alloc `bbcore::imu` and `bbcore::param` verified on host with golden-vector + `cargo-mutants` checks (`<= 1e-5` `f32` parity).
- Drive `ARK FPV` `SPI1` via DMA + `PF2` `DRDY` `EXTI` at `1 kHz` (`PLL1_Q = 160 MHz`: `20 MHz` `IIM-42653` / exact `10 MHz` `LSM6DSV32X` after `<= 1 MHz` boot probe) and verify Bank 2 internal Flash parameters without wearing Flash on normal reboots.

**Non-Goals:**
- 24-state EKF + `I2C2` `BMP388`/`BMP390` + `I2C4` `IIS2MDC` fusion (`M2.1`/`M2.2`), `PB10` (`TIM2_CH3`) IMU heater PID, `SDMMC2` MicroSD filesystem, and `4 kHz` dynamic notch DSP (`M3.1`).

## Decisions

### Decision 1: `SPI1` Sample Read Path — Direct 14-Byte UI Register Burst (`DRDY`-Paced) vs Chip FIFO Framing
- **Option A (Recommended): Direct 14-byte contiguous UI register burst (`1 + 14 = 15`-byte `SPI1` DMA frame: `0x1D | 0x80` on `IIM-42653`, `0x20 | 0x80` with `BDU | IF_INC` on `LSM6DSV32X`) paced at `1 kHz` by `PF2` `DRDY` `EXTI` (with `2 ms` timeout fallback).**
  - *Cost:* Single-sample synchronous register read (`< 12 us` on wire at `10–20 MHz`) rather than multi-sample FIFO batching.
  - *Blast radius:* Self-contained in `crates/bbcore/src/imu.rs` and `firmware/bbpilot/src/bsp/ark_h7.rs`; directly matches Issue #5's 14-byte SPI burst DoD.
  - *Forecloses:* Sub-millisecond multi-sample batching until Phase 3 `M3.1` (`4 kHz` gyro loop), marked with `// shortcut:` if FIFO is later needed.
  - *Adopter seam:* Callers pass raw `[u8; 14]` payload slices to `Iim42653Config::parse_burst14` or `Lsm6dsv32xConfig::parse_burst14`, receiving rotated FRD `ImuSample { gyro_rad_s, accel_m_s2, temp_c }`; on `IIM-42653`, power-on `0x8000` (`i16::MIN`) sentinel words return `Err(ImuError::InvalidSample)` instead of injecting full-scale spikes, while `LSM6DSV32X` converts full `i16::MIN..=i16::MAX` via `i32`/`f32` without negation overflow.
- **Option B: Implement 20-byte `IIM-42653` `Packet 4` FIFO + 7-byte tagged `LSM6DSV32X` FIFO framing now.**
  - *Cost:* Doubles register state machines (watermark/count/flush/tag-resync) in `M1.1b` and diverges from Issue #5's 14-byte burst spec.
  - *Blast radius:* Larger `bbcore::imu` surface and `SPI1` DMA variable-length transfer logic before EKF (`M2.1`) or `4 kHz` DSP (`M3.1`) exist.
  - *Forecloses:* Minimal fixed-size 15-byte DMA transaction in Phase 1.

### Decision 2: NOR-Flash Trait & STM32H7 Dual-Bank ECC/Wear Discipline (`embedded-storage` Bank 2 Append Store vs Custom Single-Sector Store)
- **Option A (Recommended): Add `crc` and `embedded-storage` (`0.3`, `no_std`) to `bbcore`, implementing an A/B 2-sector append-log `ParamStore` with `64`-byte (`2 × 32`-byte STM32H7 ECC flashword) `CRC-32C` records on `Bank2Region` (`0x000C_0000` & `0x000E_0000`), performing zero Flash writes at boot when a valid record already exists (formatting/writing + readback-verifying only on blank `0xFF` Flash or explicit parameter updates).**
  - *Cost:* Adds `crc.workspace = true` and `embedded-storage.workspace = true` (`0` new transitive crates beyond `firmware/bbpilot/Cargo.lock`) and reserves the top `256 KB` (`2 × 128 KB`) of `1 MB` Bank 2.
  - *Blast radius:* `Cargo.toml`, `crates/bbcore/{Cargo.toml,src/param.rs}`, and `firmware/bbpilot/src/bsp/ark_h7.rs`.
  - *Forecloses:* Firmware images exceeding `1 MB` spilling into the top `256 KB` of Bank 2 (`bbpilot` ELF is `< 64 KB`).
  - *Adopter seam:* `embassy_stm32::flash::Flash::new_blocking(p.FLASH).into_blocking_regions().bank2_region` plugs directly into `ParamStore` with zero wrapper traits, Bank 2 Read-While-Write (`RWW`) avoids stalling Bank 1 CPU instruction fetches, `32`-byte-aligned append-only slots never rewrite an un-erased STM32H7 ECC flashword, and reboot/watchdog loops incur zero Flash wear.
- **Option B: Custom `ParamFlash` trait in `bbcore` + single-sector erase-and-write self-test on every boot.**
  - *Cost:* Duplicate trait glue in `bbpilot` and `1` erase cycle per boot/reset (`10,000`-cycle STM32H7 endurance limit).
  - *Blast radius:* Risks losing all parameters if power drops mid-erase on a single sector and accelerates Flash wear during `M1.4` reset campaigns.
  - *Forecloses:* Tear-safe A/B fallback and zero-wear normal boots.

### Decision 3: `ARK FPV` IMU Variant Selection & Clocking (`Runtime SPI1 Auto-Probe + PLL1_Q = 160 MHz` vs Compile-Time SKU Features)
- **Option A (Recommended): Set `PLL1_Q = 160 MHz` (`PllDiv::DIV6`) and auto-probe `SPI1` at `<= 1 MHz` after asserting `PI11` (`VDD_3V3_SENSORS1_EN`), selecting `IIM-42653` (`Bank 0` `0x75 == 0x56` -> `20 MHz` SPI) or `LSM6DSV32X` (`0x0F == 0x70` + post-reset `CTRL8` `0x17` `bit2 == 1` -> exact `10 MHz` SPI), while logging a non-fatal sensor fault and holding disarmed if neither responds.**
  - *Cost:* ~40 LOC boot probe state machine in `ark_h7.rs` and `divq: DIV4 -> DIV6` in `bsp/mod.rs:48`.
  - *Blast radius:* One `bsp-ark-h7` binary supports both `ARK-FPV` and `ARK-FPV-32X` boards (`Taskfile.yml` unchanged); `160 MHz` `PLL1_Q` divides by `/8` -> `20 MHz` (`<= 24 MHz`) and `/16` -> exact `10.0 MHz` (`<= 10 MHz`) within STM32H7 `SPI123` `VOS0` limits.
  - *Forecloses:* Assuming `PLL1_Q == 240 MHz` in future `FDCAN1` (`M2.2`, which uses `HSE` or `PLL1_Q` `/2..16` cleanly).
  - *Adopter seam:* Operators flash the same `bsp-ark-h7` ELF onto either `ARK FPV` SKU; if `SPI1` is disconnected or `LSM6DSV16X` (`CTRL8 bit2 == 0`, `±16 g` ceiling) is detected, `ImuHealth` reports faulted and `Board` remains disarmed rather than scaling `±16 g` data as `±32 g`.
- **Option B: Split `bsp-ark-h7` into `bsp-ark-h7-iim42653` and `bsp-ark-h7-32x` Cargo features.**
  - *Cost:* Multiplies `Taskfile.yml` `check:firmware` targets and risks flashing the wrong gyro scale (`140 mdps/LSB` vs `122.07 mdps/LSB`) onto hardware.
  - *Blast radius:* Touches `Taskfile.yml` gate file and `AGENTS.md`.
  - *Forecloses:* Single-binary fleet deployment across `ARK FPV` batches.

## Risks / Trade-offs

- **[Risk] `SPI1` DMA buffers in `DTCM` (`0x2000_0000`) are inaccessible to STM32H7 `DMA1`/`DMA2`** -> Mitigation: Check `embassy-stm32` `memory-x` SRAM placement (`AXI SRAM` `0x2400_0000` default on `stm32h743ii`) during ELF symbol inspection so `SPI1` DMA buffers reside in DMA-reachable RAM.
- **[Risk] `PF2` `DRDY` polarity mismatch (`IIM-42653` configurable vs `LSM6DSV32X` default active-high push-pull)** -> Mitigation: Configure both chips' `INT1` as **active-high push-pull pulsed `DRDY`** (`INT_CONFIG = 0x03` `INT1_DRIVE_CIRCUIT | INT1_POLARITY` on `IIM-42653`; default `H_LACTIVE=0, PP_OD=0` + `DRDY_PULSED` on `LSM6DSV32X`) and wait on rising-edge `ExtiInput` with a `2 ms` timeout guard.

## Migration Plan

1. Obtain owner `Approved-by:` digest on `bbpilot-m1-1b` (`proposal.md` + `design.md`) and clear the `tasks.md` hold.
2. Implement `crates/bbcore/src/{imu,param}.rs` (+ `THIRD_PARTY_NOTICES`), run golden-vector & `cargo-mutants` / `cp`+SHA-256 checks.
3. Wire `SPI1` DMA + `PF2` `DRDY` + `PI11` + `Bank2Region` `ParamStore` in `firmware/bbpilot`, verify `bsp-ark-h7` and `bsp-lucid-h7` ELFs, archive `bbpilot-m1-1b`, pass `task verify`, and request Codex review.

## Open Questions

- **OPEN-Q-1 (Owner Ruling Requested — Decisions 1, 2 & 3):** Confirm **Option A** across all three decisions: (1) `DRDY`-paced 14-byte contiguous UI register burst in `M1.1b`, (2) `embedded-storage` `32`-byte-aligned `CRC-32C` A/B append store in `STM32H743` `Bank2Region` with zero-write clean boot load, and (3) single-binary `SPI1` runtime auto-probe (`IIM-42653` vs `LSM6DSV32X`) with `PLL1_Q = 160 MHz`.
