# imu-spi Specification

## Purpose
Defines the pure `#![no_std]` SPI register codecs, 14-byte burst parsers, variant identity validators, and right-handed FRD board-frame rotations (`bbcore::imu`) for `ARK FPV` factory IMU variants (`IIM-42653` and `LSM6DSV32X`).

## Requirements
### Requirement: Pure `#![no_std]` `IIM-42653` and `LSM6DSV32X` register codecs, 14-byte burst parsers, and FRD board rotation
The `bbcore::imu` module SHALL compile under `#![no_std]`, `#![forbid(unsafe_code)]`, and zero heap allocation, providing SPI register configuration tables, `WHO_AM_I` / variant validators, and deterministic 14-byte contiguous burst parsers into right-handed FRD body-frame SI units (`gyro_rad_s: [f32; 3]`, `accel_m_s2: [f32; 3]`, `temp_c: f32`) for both `ARK FPV` factory IMU variants:
- **InvenSense `IIM-42653`**: `WHO_AM_I == 0x56` at Bank 0 `0x75`, big-endian 14-byte UI burst (`0x1D..=0x2A`: `[TEMP, ACCEL_X..Z, GYRO_X..Z]`), supporting `±4000 dps` / `±2000 dps` (`(FS_dps / 32768.0).to_radians()`) and `±32 g` / `±16 g` (`FS_g * 9.80665 / 32768.0`), temperature `raw / 132.48 + 25.0 °C`, and rejecting `0x8000` (`i16::MIN`) power-on invalid-sample sentinels on any temperature, accel, or gyro word.
- **ST `LSM6DSV32X`**: `WHO_AM_I == 0x70` at `0x0F` AND post-reset `CTRL8` (`0x17`) `bit2 == 1` (rejecting `LSM6DSV16X` `bit2 == 0` and unknown IDs), little-endian 14-byte UI burst (`0x20..=0x2D`: `[OUT_TEMP, OUT_G_X..Z, OUT_A_X..Z]`), supporting ST exact gyro sensitivities `140 mdps/LSB` (`±4000 dps`, `CTRL6 = 0x0C`) and `70 mdps/LSB` (`±2000 dps`, `CTRL6 = 0x04`), accel `±32 g` (`CTRL8 = 0x07`) and `±16 g` (`CTRL8 = 0x06`) at `FS_g * 9.80665 / 32768.0`, temperature `raw / 256.0 + 25.0 °C`, and full `i16::MIN..=i16::MAX` two's-complement conversion without negation overflow.
- **Board-Frame Rotation**: Converts chip native FLU axes (`+X` forward, `+Y` left, `+Z` up) to sensor FRD (`(x, -y, -z)`) and applies configurable `BoardRotation` (`Identity` or `Roll180Yaw270` = PX4 `ROTATION_ROLL_180_YAW_270` `-R 14`, yielding `(+y_chip, -x_chip, +z_chip)` on `ARK FPV`).

#### Scenario: Big-endian `IIM-42653` and little-endian `LSM6DSV32X` 14-byte bursts match independent `f64` SI oracle within `1e-5`
- **WHEN** `Iim42653Config::parse_burst14` and `Lsm6dsv32xConfig::parse_burst14` decode raw 14-byte SPI buffers across `±4000 dps` / `±2000 dps` and `±32 g` / `±16 g` full-scale extremes (`-32767` / `+32767` on `IIM-42653`; `i16::MIN` / `i16::MAX` on `LSM6DSV32X`), negative sign extension, temperature offsets, and `Roll180Yaw270` (`ARK FPV`) rotation
- **THEN** every output axis (`rad/s`, `m/s^2`) and temperature (`°C`) matches an independent `f64` reference calculation within `<= 1e-5`, with stationary level `ARK FPV` (`raw_z = -1 g`) mapping to `(0.0, 0.0, -9.80665) m/s^2` in FRD

#### Scenario: Invalid `WHO_AM_I`, `LSM6DSV16X` `CTRL8` mismatch, and `IIM-42653` `0x8000` reset sentinels are rejected
- **WHEN** `WHO_AM_I` does not match `0x56` (`IIM-42653`) or `0x70` (`LSM6DSV32X`), post-reset `LSM6DSV` `CTRL8` has `bit2 == 0` (`LSM6DSV16X`), or an `IIM-42653` 14-byte burst contains `0x8000` (`i16::MIN`) in temperature, accel, or gyro
- **THEN** validation/parsing returns a deterministic `Err(ImuError::...)` rather than emitting corrupt or wrongly scaled inertial samples
