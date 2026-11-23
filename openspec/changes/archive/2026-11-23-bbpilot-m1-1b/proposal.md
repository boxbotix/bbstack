# Proposal: `bbpilot-m1-1b` — ARK FPV `SPI1` DMA IMU (`IIM-42653` / `LSM6DSV32X`) & CRC-32C Flash Parameter Store

Track: `design` (adds `#![no_std]` `imu-spi` and `param-store` capabilities in `crates/bbcore`, modifies `firmware-bsp`, and touches MCU boot & Flash durability paths in `firmware/bbpilot`)
Addresses: #5 (Parent epic: #3 — Milestone `M1.1b`)
Author: `gemini` (`gemini-4-carbon`, `low`)
Approved-by: coby (2026-11-23) sha256:4612f71638a0

## Why

`firmware/bbpilot` (`src/main.rs:11-25`, `src/bsp/ark_h7.rs:394-513`) currently boots `ARK FPV` (`STM32H743IIK6`) at `480 MHz` with `PE6` (`nARMED`) and all 9 PWM outputs locked disarmed, while `crates/bbcore` (`src/lib.rs:1-20`) has no IMU burst codec or non-volatile parameter store (`git log -S 'IIM42653'` / `git log -S 'LSM6DSV32X'` show doc-only mentions). Furthermore, `ARK FPV` ships in two factory IMU SKUs (`ARK-FPV` with big-endian InvenSense `IIM-42653` up to `24 MHz` SPI and `ARK-FPV-32X` with little-endian ST `LSM6DSV32X` up to `10 MHz` SPI, whose `140`/`70 mdps/LSB` gyro scale differs from `FS / 32768`) and stores parameters in internal dual-bank `STM32H743II` Flash (`32`-byte ECC flashwords) rather than external SPI FRAM.

## What Changes

- Add `#![no_std]`, `#![forbid(unsafe_code)]`, zero-alloc `bbcore::imu` (`crates/bbcore/src/imu.rs`) implementing register init sequences, `WHO_AM_I` / variant validation, and 14-byte contiguous burst parsers into SI `rad/s`, `m/s^2`, and `°C` with configurable `BoardRotation` (`Roll180Yaw270` = PX4 `-R 14` default on `ARK FPV`) for both `IIM-42653` (`WHO_AM_I = 0x56` at Bank 0 `0x75`, big-endian `0x1D..=0x2A`, `0x8000` invalid-sample rejection) and `LSM6DSV32X` (`WHO_AM_I = 0x70` at `0x0F` + post-reset `CTRL8` `0x17` `bit2 == 1`, little-endian `0x20..=0x2D`).
- Add `#![no_std]`, `#![forbid(unsafe_code)]`, zero-alloc `bbcore::param` (`crates/bbcore/src/param.rs`) implementing a `32`-byte-flashword-aligned, Castagnoli `CRC-32C`-guarded (`crc::CRC_32_ISCSI`) A/B dual-sector append-log parameter store generic over `embedded_storage::nor_flash::NorFlash`.
- Update `firmware/bbpilot` (`Cargo.toml`, `src/main.rs`, `src/bsp/{mod.rs,ark_h7.rs,lucid_h7.rs}`) to set `PLL1_Q = 160 MHz` (`SPI1` `20 MHz` on `IIM-42653`, exact `10 MHz` on `LSM6DSV32X`), power `PI11` (`VDD_3V3_SENSORS1_EN`), auto-probe `SPI1` (`PA5`/`PG9`/`PB5`/`PI9`) + `PF2` (`DRDY` `EXTI`) for a deterministic `1 kHz` DMA sample loop, and run a wear-safe `STM32H743` `Bank2Region` parameter load/init self-test while preserving `bsp-lucid-h7` parity.
- Mirror Tier-1 BSD-3-Clause `PX4/PX4-Autopilot` register/rotation provenance (`3d743529c52fed29cb0ab46644d10338647d2c0f`) in `crates/bbcore/src/imu.rs` and `THIRD_PARTY_NOTICES`.

## Capabilities

### New Capabilities
- `imu-spi`: Pure `#![no_std]` `IIM-42653` and `LSM6DSV32X` SPI register codecs, `WHO_AM_I`/variant checks, 14-byte burst parsers, SI scaling (`rad/s`, `m/s^2`, `°C`), and `BoardRotation` FRD frame mapping (`bbcore::imu`).
- `param-store`: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B dual-sector append-log parameter store over `embedded_storage::nor_flash::NorFlash` with corruption/torn-write fallback and zero-write clean boot load (`bbcore::param`).

### Modified Capabilities
- `firmware-bsp`: Adds `PLL1_Q = 160 MHz` SPI kernel clocking, `ARK FPV` `PI11` sensor rail enable, `SPI1` DMA + `PF2` `DRDY` `EXTI` runtime IMU auto-probe and `1 kHz` sampling, and `Bank2Region` internal Flash parameter boot verification while preserving `PE6` `nARMED` safe disarm and `bsp-lucid-h7` compile parity.

## Impact

- `Cargo.toml`, `Cargo.lock`, `crates/bbcore/{Cargo.toml,src/lib.rs,src/imu.rs,src/param.rs}`, `firmware/bbpilot/{Cargo.toml,Cargo.lock,src/main.rs,src/bsp/mod.rs,src/bsp/ark_h7.rs,src/bsp/lucid_h7.rs}`, and `THIRD_PARTY_NOTICES`.
- Zero overlap with `#7` (`M1.2b` `UART7` + `crates/bbnav` Tokio trunk); unblocks Phase 2 `M2.1` EKF sensor feed and `M1.4b` bench burn-in.
