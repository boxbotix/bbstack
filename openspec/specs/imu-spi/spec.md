# imu-spi Specification

## Purpose
Defines the pure `#![no_std]` SPI register codecs, 14-byte burst parsers, variant identity validators (`bbdrv::imu`), and right-handed FRD board-frame rotations and telemetry freshness tracking (`bbcore::imu`) for `ARK FPV` factory IMU variants (`IIM-42653` and `LSM6DSV32X`).

## Requirements
### Requirement: Pure `#![no_std]` `IIM-42653` and `LSM6DSV32X` register codecs, 14-byte burst parsers, and FRD board rotation
`bbdrv::imu` (SPI register codecs, `WHO_AM_I` / variant validators, 14-byte burst parsers, `ImuBus`, `ImuSession`) and `bbcore::imu` (`STANDARD_GRAVITY_M_S2`, `BoardRotation`, `ImuSample`, `ImuTelemetryTracker`) SHALL compile `#![no_std]`, `#![forbid(unsafe_code)]`, zero-alloc, decoding `IIM-42653` and `LSM6DSV32X` 14-byte bursts into body-FRD SI units while keeping `bbcore` free of chip registers, STM32 clocks, and board probes.

#### Scenario: Big-endian `IIM-42653` and little-endian `LSM6DSV32X` 14-byte bursts match independent `f64` SI oracle within `1e-5`
- **WHEN** `Iim42653Config::parse_burst14` (`0x1D..=0x2A` `[TEMP, ACCEL_X..Z, GYRO_X..Z]`, big-endian, `±4000`/`±2000 dps` `(FS_dps/32768).to_radians()`, `±32`/`±16 g` `FS_g*9.80665/32768`, `temp = raw/132.48 + 25.0 °C`) decodes `±32767` extremes
- **AND** `Lsm6dsv32xConfig::parse_burst14` (`0x20..=0x2D` `[OUT_TEMP, OUT_G_X..Z, OUT_A_X..Z]`, little-endian, `140`/`70 mdps/LSB` `CTRL6=0x0C`/`0x04`, `±32`/`±16 g` `CTRL8=0x07`/`0x06`, `temp = raw/256.0 + 25.0 °C`) decodes `i16::MIN..=i16::MAX` without overflow under chip-FLU -> sensor-FRD `(x,-y,-z)` + `BoardRotation` (`Identity` or `Roll180Yaw270` `-R 14` yielding `(+y_chip,-x_chip,+z_chip)`)
- **THEN** every output axis (`gyro_rad_s`, `accel_m_s2`) and `temp_c` matches an independent `f64` oracle within `<= 1e-5`, with stationary level `ARK FPV` (`raw_z = -1 g`) mapping to `(0.0, 0.0, -9.80665) m/s^2` in FRD

#### Scenario: Invalid `WHO_AM_I`, `LSM6DSV16X` `CTRL8` mismatch, and `IIM-42653` `0x8000` reset sentinels are rejected
- **WHEN** `IIM-42653` Bank 0 `0x75` `WHO_AM_I != 0x56`, `LSM6DSV32X` `0x0F` `WHO_AM_I != 0x70`, post-reset `LSM6DSV` `CTRL8` (`0x17`) has `bit2 == 0` (`LSM6DSV16X`), or an `IIM-42653` 14-byte burst contains `0x8000` (`i16::MIN`) in temperature, accel, or gyro
- **THEN** validation/parsing returns a deterministic `Err(ImuError::...)` rather than emitting corrupt or wrongly scaled inertial samples
