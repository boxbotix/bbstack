// SPDX-License-Identifier: Apache-2.0 OR MIT
//
// Provenance: Clean-room Rust port derived from Tier-1 permissive PX4-Autopilot (BSD-3-Clause)
// and vendor datasheets (TDK InvenSense DS-000529 Rev 1.1; STMicroelectronics DS13511 / AN6016).
// Upstream Repository: PX4/PX4-Autopilot
// Upstream Paths:
//   - boards/ark/fpv/src/spi.cpp
//   - boards/ark/fpv/init/rc.board_sensors
//   - src/drivers/imu/invensense/iim42653/InvenSense_IIM42653_registers.hpp
//   - src/drivers/imu/invensense/iim42653/IIM42653.cpp
//   - src/drivers/imu/st/lsm6dsv/ST_LSM6DSV_Registers.hpp
//   - src/drivers/imu/st/lsm6dsv/LSM6DSV.cpp
//   - src/lib/conversion/rotation.h
// Upstream Commit: 3d743529c52fed29cb0ab46644d10338647d2c0f
//
// Copyright (c) 2023-2026 PX4 Development Team. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name PX4 nor the names of its contributors may be used to
//    endorse or promote products derived from this software without specific
//    prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

//! Pure `#![no_std]` SPI register codecs, `WHO_AM_I` / variant validators, 14-byte contiguous UI
//! burst parsers, and FRD board-frame rotation for both `ARK FPV` factory IMU SKUs:
//! - InvenSense `IIM-42653` (`ARKFPV000`): big-endian Bank 0 `0x1D..=0x2A`, `WHO_AM_I == 0x56`
//! - ST `LSM6DSV32X` (`ARKFPV001`): little-endian `0x20..=0x2D`, `WHO_AM_I == 0x70` + `CTRL8 bit2 == 1`

/// Standard gravity in `m/s^2` (`PX4 CONSTANTS_ONE_G`).
pub const STANDARD_GRAVITY_M_S2: f32 = 9.806_65;

/// SPI read direction bit (`MSB = 1`) shared by `IIM-42653` and `LSM6DSV32X`.
pub const SPI_DIR_READ: u8 = 0x80;

/// Contiguous UI data burst payload length (`14` bytes: `2` temp + `6` axis + `6` axis).
pub const IMU_BURST14_LEN: usize = 14;

/// Full SPI DMA transaction length (`1` register-address byte + `14` data bytes).
pub const IMU_DMA_FRAME_LEN: usize = 1 + IMU_BURST14_LEN;

/// Safe boot probe SPI clock (`1 MHz`) prior to identifying the populated IMU variant.
pub const IMU_PROBE_SPI_HZ: u32 = 1_000_000;

/// Maximum `IIM-42653` SPI clock (`24 MHz` datasheet limit; `ARK FPV` runs `20 MHz` at `PLL1_Q / 8`).
pub const IIM42653_MAX_SPI_HZ: u32 = 24_000_000;

/// Target `IIM-42653` operational SPI clock on `STM32H743` (`160 MHz PLL1_Q / 8 = 20 MHz`).
pub const IIM42653_RUN_SPI_HZ: u32 = 20_000_000;

/// Maximum and target `LSM6DSV32X` operational SPI clock (`10 MHz` datasheet max; `160 MHz PLL1_Q / 16 = 10 MHz`).
pub const LSM6DSV32X_MAX_SPI_HZ: u32 = 10_000_000;

/// Runtime-detected `ARK FPV` `SPI1` IMU hardware variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuVariant {
    Iim42653,
    Lsm6dsv32x,
}

/// Gyroscope full-scale range selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GyroFullScale {
    /// `±2000 deg/s`
    Dps2000,
    /// `±4000 deg/s` (`ARK FPV` default on both `IIM-42653` and `LSM6DSV32X`)
    Dps4000,
}

/// Accelerometer full-scale range selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccelFullScale {
    /// `±16 g`
    G16,
    /// `±32 g` (`ARK FPV` default on both `IIM-42653` and `LSM6DSV32X`)
    G32,
}

/// Right-handed sensor-FRD to body-FRD board mounting rotation.
///
/// Both `IIM-42653` and `LSM6DSV32X` have native FLU chip axes (`+X` forward, `+Y` left, `+Z` up),
/// which first map into right-handed sensor FRD via `(x_frd, y_frd, z_frd) = (x_chip, -y_chip, -z_chip)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoardRotation {
    /// Sensor FRD aligns directly with vehicle body FRD (`(x_chip, -y_chip, -z_chip)`).
    Identity,
    /// PX4 `ROTATION_ROLL_180_YAW_270` (`-R 14` in `boards/ark/fpv/init/rc.board_sensors`):
    /// maps sensor FRD `(x, y, z)` to `(-y, -x, -z)`, yielding composite chip-FLU -> body-FRD
    /// `(+y_chip, -x_chip, +z_chip)` (`det = +1`).
    Roll180Yaw270,
}

impl BoardRotation {
    /// Converts a vector from chip-native FLU (`+X` forward, `+Y` left, `+Z` up) into vehicle
    /// body-frame FRD (`+X` forward, `+Y` right, `+Z` down).
    #[must_use]
    #[inline]
    pub const fn chip_flu_to_body_frd(self, chip_flu: [f32; 3]) -> [f32; 3] {
        // Step 1: Chip FLU -> Sensor FRD: (x, -y, -z)
        let sx = chip_flu[0];
        let sy = -chip_flu[1];
        let sz = -chip_flu[2];

        // Step 2: Sensor FRD -> Body FRD
        match self {
            Self::Identity => [sx, sy, sz],
            Self::Roll180Yaw270 => [-sy, -sx, -sz],
        }
    }
}

/// Decoded inertial measurement in right-handed vehicle body-frame FRD SI units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    /// Body angular rates `[p, q, r]` in `rad/s` (`+X` Forward, `+Y` Right, `+Z` Down).
    pub gyro_rad_s: [f32; 3],
    /// Body specific force `[ax, ay, az]` in `m/s^2` (`(0, 0, -9.80665)` when stationary & level).
    pub accel_m_s2: [f32; 3],
    /// Die temperature in degrees Celsius (`°C`).
    pub temp_c: f32,
}

/// Single `(register_addr, value)` SPI write entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RegWrite {
    pub reg: u8,
    pub value: u8,
}

/// Deterministic IMU validation and burst-decoding errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuError {
    /// `WHO_AM_I` readback did not match expected device ID.
    UnexpectedWhoAmI { expected: u8, got: u8 },
    /// `LSM6DSV` `WHO_AM_I == 0x70` part had `CTRL8 bit2 == 0` (`LSM6DSV16X` `±16 g` variant, not `32X`).
    UnsupportedLsm6dsvVariant { ctrl8: u8 },
    /// `IIM-42653` burst contained power-on / reset invalid-sample sentinel `0x8000` (`i16::MIN`).
    InvalidSample,
}

/// Encodes a 2-byte `[reg | 0x80, 0x00]` SPI single-register read command.
#[must_use]
#[inline]
pub const fn encode_reg_read(reg: u8) -> [u8; 2] {
    [reg | SPI_DIR_READ, 0x00]
}

/// Encodes a 2-byte `[reg & 0x7F, value]` SPI single-register write command.
#[must_use]
#[inline]
pub const fn encode_reg_write(reg: u8, value: u8) -> [u8; 2] {
    [reg & !SPI_DIR_READ, value]
}

/// Encodes a 15-byte `[start_reg | 0x80, 0, ..]` SPI DMA burst-read TX frame.
#[must_use]
#[inline]
pub const fn encode_burst14_tx(start_reg: u8) -> [u8; IMU_DMA_FRAME_LEN] {
    let mut tx = [0u8; IMU_DMA_FRAME_LEN];
    tx[0] = start_reg | SPI_DIR_READ;
    tx
}

// ============================================================================
// InvenSense IIM-42653 (ARKFPV000)
// ============================================================================

/// `IIM-42653` Bank 0 register addresses and bitfields (`DS-000529 Rev 1.1`).
pub mod iim42653_regs {
    pub const DEVICE_CONFIG: u8 = 0x11;
    pub const INT_CONFIG: u8 = 0x14;
    pub const TEMP_DATA1: u8 = 0x1D;
    pub const INT_STATUS: u8 = 0x2D;
    pub const INTF_CONFIG0: u8 = 0x4C;
    pub const INTF_CONFIG1: u8 = 0x4D;
    pub const PWR_MGMT0: u8 = 0x4E;
    pub const GYRO_CONFIG0: u8 = 0x4F;
    pub const ACCEL_CONFIG0: u8 = 0x50;
    pub const GYRO_CONFIG1: u8 = 0x51;
    pub const GYRO_ACCEL_CONFIG0: u8 = 0x52;
    pub const ACCEL_CONFIG1: u8 = 0x53;
    pub const INT_CONFIG0: u8 = 0x63;
    pub const INT_CONFIG1: u8 = 0x64;
    pub const INT_SOURCE0: u8 = 0x65;
    pub const WHO_AM_I: u8 = 0x75;
    pub const REG_BANK_SEL: u8 = 0x76;

    pub const WHO_AM_I_VALUE: u8 = 0x56;
    pub const BANK_SEL_0: u8 = 0x00;

    /// `DEVICE_CONFIG`: `SOFT_RESET_CONFIG` (`bit 0`).
    pub const SOFT_RESET_CONFIG: u8 = 1 << 0;
    /// `INT_CONFIG`: pulsed (`bit2=0`), push-pull (`bit1=1`), active-high (`bit0=1`) on `INT1`.
    pub const INT1_ACTIVE_HIGH_PUSH_PULL_PULSED: u8 = (1 << 1) | (1 << 0);
    /// `INT_STATUS`: `RESET_DONE_INT` (`bit 4`) and `DATA_RDY_INT` (`bit 3`).
    pub const RESET_DONE_INT: u8 = 1 << 4;
    pub const DATA_RDY_INT: u8 = 1 << 3;
    /// `INTF_CONFIG0`: big-endian sensor data (`SENSOR_DATA_ENDIAN = 1` at `bit 4`, chip default).
    pub const SENSOR_DATA_BIG_ENDIAN: u8 = 1 << 4;
    /// `INTF_CONFIG1`: disable adaptive full-scale range (`AFSR = 01` at `bits 7:6`) + PLL clock (`CLKSEL = 01`).
    pub const AFSR_DISABLE_PLL_CLK: u8 = (1 << 6) | (1 << 0);
    /// `PWR_MGMT0`: Gyro Low-Noise (`11` at `3:2`) + Accel Low-Noise (`11` at `1:0`).
    pub const GYRO_ACCEL_LOW_NOISE: u8 = 0x0F;
    /// `ODR = 1 kHz` (`0110b`) in `GYRO_CONFIG0[3:0]` and `ACCEL_CONFIG0[3:0]`.
    pub const ODR_1KHZ: u8 = 0x06;
    /// `INT_CONFIG1`: `INT_ASYNC_RESET` (`bit 4`) MUST be cleared (`0`) for proper `INT1` operation.
    pub const INT_CONFIG1_ASYNC_RESET_CLEAR: u8 = 0x00;
    /// `INT_SOURCE0`: route `UI_DRDY_INT1_EN` (`bit 3`) to `INT1` (`PF2`).
    pub const UI_DRDY_INT1_EN: u8 = 1 << 3;

    pub const TEMP_SENSITIVITY_LSB_PER_C: f32 = 132.48;
    pub const TEMP_OFFSET_C: f32 = 25.0;
}

/// Configuration and pure 14-byte burst parser for InvenSense `IIM-42653`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Iim42653Config {
    pub gyro_fs: GyroFullScale,
    pub accel_fs: AccelFullScale,
    pub rotation: BoardRotation,
}

impl Iim42653Config {
    /// Default `ARK FPV` `IIM-42653` configuration (`±4000 dps`, `±32 g`, `1 kHz` ODR, PX4 `-R 14`).
    #[must_use]
    pub const fn ark_fpv_default() -> Self {
        Self {
            gyro_fs: GyroFullScale::Dps4000,
            accel_fs: AccelFullScale::G32,
            rotation: BoardRotation::Roll180Yaw270,
        }
    }

    /// Validates `IIM-42653` Bank 0 `WHO_AM_I` (`0x75 == 0x56`).
    pub const fn validate_who_am_i(who_am_i: u8) -> Result<(), ImuError> {
        if who_am_i == iim42653_regs::WHO_AM_I_VALUE {
            Ok(())
        } else {
            Err(ImuError::UnexpectedWhoAmI {
                expected: iim42653_regs::WHO_AM_I_VALUE,
                got: who_am_i,
            })
        }
    }

    /// Gyroscope scale factor in `(rad/s) / LSB` (`FS_dps / 32768 * pi / 180`).
    #[must_use]
    #[inline]
    pub const fn gyro_scale_rad_s_per_lsb(&self) -> f32 {
        let fs_dps = match self.gyro_fs {
            GyroFullScale::Dps4000 => 4000.0_f32,
            GyroFullScale::Dps2000 => 2000.0_f32,
        };
        (fs_dps / 32_768.0_f32).to_radians()
    }

    /// Accelerometer scale factor in `(m/s^2) / LSB` (`FS_g * 9.80665 / 32768`).
    #[must_use]
    #[inline]
    pub const fn accel_scale_m_s2_per_lsb(&self) -> f32 {
        let fs_g = match self.accel_fs {
            AccelFullScale::G32 => 32.0_f32,
            AccelFullScale::G16 => 16.0_f32,
        };
        fs_g * STANDARD_GRAVITY_M_S2 / 32_768.0_f32
    }

    /// `GYRO_CONFIG0` (`0x4F`) byte for `1 kHz` ODR + configured `GYRO_FS_SEL`.
    #[must_use]
    pub const fn gyro_config0_byte(&self) -> u8 {
        let fs_bits = match self.gyro_fs {
            GyroFullScale::Dps4000 => 0x00,
            GyroFullScale::Dps2000 => 1 << 5,
        };
        fs_bits | iim42653_regs::ODR_1KHZ
    }

    /// `ACCEL_CONFIG0` (`0x50`) byte for `1 kHz` ODR + configured `ACCEL_FS_SEL`.
    #[must_use]
    pub const fn accel_config0_byte(&self) -> u8 {
        let fs_bits = match self.accel_fs {
            AccelFullScale::G32 => 0x00,
            AccelFullScale::G16 => 1 << 5,
        };
        fs_bits | iim42653_regs::ODR_1KHZ
    }

    /// Post-reset Bank 0 register initialization sequence for `1 kHz` UI `DRDY` mode.
    #[must_use]
    pub const fn init_register_writes(&self) -> [RegWrite; 9] {
        [
            RegWrite {
                reg: iim42653_regs::REG_BANK_SEL,
                value: iim42653_regs::BANK_SEL_0,
            },
            RegWrite {
                reg: iim42653_regs::INTF_CONFIG0,
                value: iim42653_regs::SENSOR_DATA_BIG_ENDIAN,
            },
            RegWrite {
                reg: iim42653_regs::INTF_CONFIG1,
                value: iim42653_regs::AFSR_DISABLE_PLL_CLK,
            },
            RegWrite {
                reg: iim42653_regs::INT_CONFIG,
                value: iim42653_regs::INT1_ACTIVE_HIGH_PUSH_PULL_PULSED,
            },
            RegWrite {
                reg: iim42653_regs::INT_CONFIG1,
                value: iim42653_regs::INT_CONFIG1_ASYNC_RESET_CLEAR,
            },
            RegWrite {
                reg: iim42653_regs::GYRO_CONFIG0,
                value: self.gyro_config0_byte(),
            },
            RegWrite {
                reg: iim42653_regs::ACCEL_CONFIG0,
                value: self.accel_config0_byte(),
            },
            RegWrite {
                reg: iim42653_regs::INT_SOURCE0,
                value: iim42653_regs::UI_DRDY_INT1_EN,
            },
            RegWrite {
                reg: iim42653_regs::PWR_MGMT0,
                value: iim42653_regs::GYRO_ACCEL_LOW_NOISE,
            },
        ]
    }

    /// Decodes a 14-byte big-endian Bank 0 burst (`0x1D..=0x2A`:
    /// `[TEMP_DATA1..0, ACCEL_DATA_X1..Z0, GYRO_DATA_X1..Z0]`) into vehicle body-FRD SI units.
    ///
    /// Rejects `0x8000` (`i16::MIN`) on any word because `IIM-42653` outputs `-32768` as its
    /// power-on / reset invalid-sample marker prior to first filter settling.
    pub fn parse_burst14(&self, raw: &[u8; IMU_BURST14_LEN]) -> Result<ImuSample, ImuError> {
        let temp_raw = i16::from_be_bytes([raw[0], raw[1]]);
        let ax_raw = i16::from_be_bytes([raw[2], raw[3]]);
        let ay_raw = i16::from_be_bytes([raw[4], raw[5]]);
        let az_raw = i16::from_be_bytes([raw[6], raw[7]]);
        let gx_raw = i16::from_be_bytes([raw[8], raw[9]]);
        let gy_raw = i16::from_be_bytes([raw[10], raw[11]]);
        let gz_raw = i16::from_be_bytes([raw[12], raw[13]]);

        if temp_raw == i16::MIN
            || ax_raw == i16::MIN
            || ay_raw == i16::MIN
            || az_raw == i16::MIN
            || gx_raw == i16::MIN
            || gy_raw == i16::MIN
            || gz_raw == i16::MIN
        {
            return Err(ImuError::InvalidSample);
        }

        let gyro_scale = self.gyro_scale_rad_s_per_lsb();
        let accel_scale = self.accel_scale_m_s2_per_lsb();

        let gyro_chip_flu = [
            f32::from(gx_raw) * gyro_scale,
            f32::from(gy_raw) * gyro_scale,
            f32::from(gz_raw) * gyro_scale,
        ];
        let accel_chip_flu = [
            f32::from(ax_raw) * accel_scale,
            f32::from(ay_raw) * accel_scale,
            f32::from(az_raw) * accel_scale,
        ];
        let temp_c = (f32::from(temp_raw) / iim42653_regs::TEMP_SENSITIVITY_LSB_PER_C)
            + iim42653_regs::TEMP_OFFSET_C;

        Ok(ImuSample {
            gyro_rad_s: self.rotation.chip_flu_to_body_frd(gyro_chip_flu),
            accel_m_s2: self.rotation.chip_flu_to_body_frd(accel_chip_flu),
            temp_c,
        })
    }
}

// ============================================================================
// STMicroelectronics LSM6DSV32X (ARKFPV001)
// ============================================================================

/// `LSM6DSV32X` register addresses and bitfields (`DS13511` / `AN6016` / `ST_LSM6DSV_Registers.hpp`).
pub mod lsm6dsv32x_regs {
    pub const IF_CFG: u8 = 0x03;
    pub const INT1_CTRL: u8 = 0x0D;
    pub const WHO_AM_I: u8 = 0x0F;
    pub const CTRL1: u8 = 0x10;
    pub const CTRL2: u8 = 0x11;
    pub const CTRL3: u8 = 0x12;
    pub const CTRL4: u8 = 0x13;
    pub const CTRL6: u8 = 0x15;
    pub const CTRL8: u8 = 0x17;
    pub const CTRL9: u8 = 0x18;
    pub const STATUS_REG: u8 = 0x1E;
    pub const OUT_TEMP_L: u8 = 0x20;
    pub const HAODR_CFG: u8 = 0x62;

    /// Shared `WHO_AM_I` (`0x70`) between `LSM6DSV16X` and `LSM6DSV32X`.
    pub const WHO_AM_I_VALUE: u8 = 0x70;

    /// Post-reset `CTRL8` `bit 2`: `1` on `LSM6DSV32X`, `0` on `LSM6DSV16X`.
    pub const CTRL8_32X_ID_BIT: u8 = 1 << 2;

    /// `IF_CFG`: active-high (`H_LACTIVE=0`), push-pull (`PP_OD=0`) on `INT1`.
    pub const IF_CFG_ACTIVE_HIGH_PUSH_PULL: u8 = 0x00;
    /// `INT1_CTRL`: route `INT1_DRDY_G` (`bit 1`) to `INT1` (`PF2`).
    pub const INT1_DRDY_G: u8 = 1 << 1;
    /// `CTRL3`: `SW_RESET` (`bit 0`), `IF_INC` (`bit 2`), `BDU` (`bit 6`).
    pub const CTRL3_SW_RESET: u8 = 1 << 0;
    pub const CTRL3_BDU_IF_INC: u8 = (1 << 6) | (1 << 2);
    /// `CTRL4`: `DRDY_PULSED` (`bit 1`, ~65 us pulse; `DRDY_MASK` bit 3 left `0` per HAODR rule).
    pub const CTRL4_DRDY_PULSED: u8 = 1 << 1;
    /// `CTRL6` (`FS_G[3:0]`): `±2000 dps = 0x04`, `±4000 dps = 0x0C` (`140 mdps/LSB` on `32X`).
    pub const CTRL6_FS_2000DPS: u8 = 0x04;
    pub const CTRL6_FS_4000DPS_32X: u8 = 0x0C;
    /// `CTRL8` (`32X` `bit2=1`, `XL_DualC_EN=0`, `LPF2_BW = ODR/10 = 0x20`): `±16 g = 0x26`, `±32 g = 0x27`.
    pub const CTRL8_LPF2_DIV10_16G_32X: u8 = 0x20 | 0x06;
    pub const CTRL8_LPF2_DIV10_32G_32X: u8 = 0x20 | 0x07;
    /// `CTRL9`: `LPF2_XL_EN` (`bit 3 = 1`, `HP_SLOPE_XL_EN = 0`).
    pub const CTRL9_LPF2_XL_EN: u8 = 1 << 3;
    /// `HAODR_CFG`: `HAODR_SEL = 01` (exact decimal `1000 Hz` / `2000 Hz` ODR table).
    pub const HAODR_MODE1_1KHZ_SET: u8 = 0x01;
    /// `CTRL1` / `CTRL2`: `OP_MODE = 001` (`HAODR`, `bit 4`) | `ODR = 1001` (`1000 Hz` in Set 1) = `0x19`.
    pub const HAODR_OP_1000HZ: u8 = (1 << 4) | 0x09;

    pub const TEMP_SENSITIVITY_LSB_PER_C: f32 = 256.0;
    pub const TEMP_OFFSET_C: f32 = 25.0;
}

/// Configuration and pure 14-byte burst parser for ST `LSM6DSV32X`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Lsm6dsv32xConfig {
    pub gyro_fs: GyroFullScale,
    pub accel_fs: AccelFullScale,
    pub rotation: BoardRotation,
}

impl Lsm6dsv32xConfig {
    /// Default `ARK FPV` `LSM6DSV32X` configuration (`±4000 dps` at `140 mdps/LSB`, `±32 g`, `1 kHz` HAODR, PX4 `-R 14`).
    #[must_use]
    pub const fn ark_fpv_default() -> Self {
        Self {
            gyro_fs: GyroFullScale::Dps4000,
            accel_fs: AccelFullScale::G32,
            rotation: BoardRotation::Roll180Yaw270,
        }
    }

    /// Validates both `WHO_AM_I == 0x70` AND post-software-reset `CTRL8` `bit 2 == 1` (`LSM6DSV32X`),
    /// rejecting `LSM6DSV16X` (`CTRL8 bit 2 == 0`) so a `±16 g` part is never scaled as `±32 g`.
    pub const fn validate_identity(who_am_i: u8, reset_ctrl8: u8) -> Result<(), ImuError> {
        if who_am_i != lsm6dsv32x_regs::WHO_AM_I_VALUE {
            return Err(ImuError::UnexpectedWhoAmI {
                expected: lsm6dsv32x_regs::WHO_AM_I_VALUE,
                got: who_am_i,
            });
        }
        if (reset_ctrl8 & lsm6dsv32x_regs::CTRL8_32X_ID_BIT) == 0 {
            return Err(ImuError::UnsupportedLsm6dsvVariant { ctrl8: reset_ctrl8 });
        }
        Ok(())
    }

    /// Gyroscope scale factor in `(rad/s) / LSB`.
    ///
    /// Per ST `DS13511` and `PX4` `LSM6DSV.cpp:554-556`, ST specifies exact linear sensitivity
    /// (`140 mdps/LSB` at `±4000 dps`, `70 mdps/LSB` at `±2000 dps`) rather than `FS / 32768`.
    #[must_use]
    #[inline]
    pub const fn gyro_scale_rad_s_per_lsb(&self) -> f32 {
        let deg_per_lsb = match self.gyro_fs {
            GyroFullScale::Dps4000 => 0.140_f32,
            GyroFullScale::Dps2000 => 0.070_f32,
        };
        deg_per_lsb.to_radians()
    }

    /// Accelerometer scale factor in `(m/s^2) / LSB` (`FS_g * 9.80665 / 32768`).
    #[must_use]
    #[inline]
    pub const fn accel_scale_m_s2_per_lsb(&self) -> f32 {
        let fs_g = match self.accel_fs {
            AccelFullScale::G32 => 32.0_f32,
            AccelFullScale::G16 => 16.0_f32,
        };
        fs_g * STANDARD_GRAVITY_M_S2 / 32_768.0_f32
    }

    /// `CTRL6` (`0x15`) gyroscope full-scale byte.
    #[must_use]
    pub const fn ctrl6_byte(&self) -> u8 {
        match self.gyro_fs {
            GyroFullScale::Dps4000 => lsm6dsv32x_regs::CTRL6_FS_4000DPS_32X,
            GyroFullScale::Dps2000 => lsm6dsv32x_regs::CTRL6_FS_2000DPS,
        }
    }

    /// `CTRL8` (`0x17`) accelerometer full-scale + `ODR/10` `LPF2` byte (`bit 2 == 1` preserved).
    #[must_use]
    pub const fn ctrl8_byte(&self) -> u8 {
        match self.accel_fs {
            AccelFullScale::G32 => lsm6dsv32x_regs::CTRL8_LPF2_DIV10_32G_32X,
            AccelFullScale::G16 => lsm6dsv32x_regs::CTRL8_LPF2_DIV10_16G_32X,
        }
    }

    /// Ordered post-reset register initialization sequence.
    ///
    /// Per `DS13511` / `AN6016` and `PX4` `LSM6DSV.hpp:193-198`, `CTRL1`/`CTRL2` remain in
    /// power-down (`0x00`) while `HAODR_CFG`, `CTRL6` (`FS_G`), and `CTRL8` (`FS_XL`) are written,
    /// then `CTRL1` and `CTRL2` enable exact `1000 Hz` `HAODR` last.
    #[must_use]
    pub const fn init_register_writes(&self) -> [RegWrite; 11] {
        [
            RegWrite {
                reg: lsm6dsv32x_regs::CTRL1,
                value: 0x00,
            },
            RegWrite {
                reg: lsm6dsv32x_regs::CTRL2,
                value: 0x00,
            },
            RegWrite {
                reg: lsm6dsv32x_regs::IF_CFG,
                value: lsm6dsv32x_regs::IF_CFG_ACTIVE_HIGH_PUSH_PULL,
            },
            RegWrite {
                reg: lsm6dsv32x_regs::CTRL3,
                value: lsm6dsv32x_regs::CTRL3_BDU_IF_INC,
            },
            RegWrite {
                reg: lsm6dsv32x_regs::HAODR_CFG,
                value: lsm6dsv32x_regs::HAODR_MODE1_1KHZ_SET,
            },
            RegWrite {
                reg: lsm6dsv32x_regs::CTRL6,
                value: self.ctrl6_byte(),
            },
            RegWrite {
                reg: lsm6dsv32x_regs::CTRL8,
                value: self.ctrl8_byte(),
            },
            RegWrite {
                reg: lsm6dsv32x_regs::CTRL9,
                value: lsm6dsv32x_regs::CTRL9_LPF2_XL_EN,
            },
            RegWrite {
                reg: lsm6dsv32x_regs::CTRL4,
                value: lsm6dsv32x_regs::CTRL4_DRDY_PULSED,
            },
            RegWrite {
                reg: lsm6dsv32x_regs::INT1_CTRL,
                value: lsm6dsv32x_regs::INT1_DRDY_G,
            },
            RegWrite {
                reg: lsm6dsv32x_regs::CTRL1,
                value: lsm6dsv32x_regs::HAODR_OP_1000HZ,
            },
        ]
    }

    /// Final `CTRL2` (`0x11`) write enabling `1000 Hz` `HAODR` gyroscope (`0x19`) once `CTRL1` is set.
    #[must_use]
    pub const fn start_gyro_write(&self) -> RegWrite {
        RegWrite {
            reg: lsm6dsv32x_regs::CTRL2,
            value: lsm6dsv32x_regs::HAODR_OP_1000HZ,
        }
    }

    /// Decodes a 14-byte little-endian UI burst (`0x20..=0x2D`:
    /// `[OUT_TEMP_L..H, OUTX_L_G..OUTZ_H_G, OUTX_L_A..OUTZ_H_A]`) into vehicle body-FRD SI units.
    ///
    /// Note that on `LSM6DSV32X`, gyroscope words (`0x22..=0x27`) precede accelerometer words
    /// (`0x28..=0x2D`), and all `i16::MIN..=i16::MAX` two's-complement readings are valid (`f32::from(i16)`
    /// avoids integer negation overflow at `-32768`).
    pub fn parse_burst14(&self, raw: &[u8; IMU_BURST14_LEN]) -> Result<ImuSample, ImuError> {
        let temp_raw = i16::from_le_bytes([raw[0], raw[1]]);
        let gx_raw = i16::from_le_bytes([raw[2], raw[3]]);
        let gy_raw = i16::from_le_bytes([raw[4], raw[5]]);
        let gz_raw = i16::from_le_bytes([raw[6], raw[7]]);
        let ax_raw = i16::from_le_bytes([raw[8], raw[9]]);
        let ay_raw = i16::from_le_bytes([raw[10], raw[11]]);
        let az_raw = i16::from_le_bytes([raw[12], raw[13]]);

        let gyro_scale = self.gyro_scale_rad_s_per_lsb();
        let accel_scale = self.accel_scale_m_s2_per_lsb();

        let gyro_chip_flu = [
            f32::from(gx_raw) * gyro_scale,
            f32::from(gy_raw) * gyro_scale,
            f32::from(gz_raw) * gyro_scale,
        ];
        let accel_chip_flu = [
            f32::from(ax_raw) * accel_scale,
            f32::from(ay_raw) * accel_scale,
            f32::from(az_raw) * accel_scale,
        ];
        let temp_c = (f32::from(temp_raw) / lsm6dsv32x_regs::TEMP_SENSITIVITY_LSB_PER_C)
            + lsm6dsv32x_regs::TEMP_OFFSET_C;

        Ok(ImuSample {
            gyro_rad_s: self.rotation.chip_flu_to_body_frd(gyro_chip_flu),
            accel_m_s2: self.rotation.chip_flu_to_body_frd(accel_chip_flu),
            temp_c,
        })
    }
}

/// Variant-erased `ARK FPV` IMU codec wrapping either [`Iim42653Config`] or [`Lsm6dsv32xConfig`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArkImuCodec {
    Iim42653(Iim42653Config),
    Lsm6dsv32x(Lsm6dsv32xConfig),
}

impl ArkImuCodec {
    #[must_use]
    pub const fn variant(&self) -> ImuVariant {
        match self {
            Self::Iim42653(_) => ImuVariant::Iim42653,
            Self::Lsm6dsv32x(_) => ImuVariant::Lsm6dsv32x,
        }
    }

    #[must_use]
    pub const fn run_spi_hz(&self) -> u32 {
        match self {
            Self::Iim42653(_) => IIM42653_RUN_SPI_HZ,
            Self::Lsm6dsv32x(_) => LSM6DSV32X_MAX_SPI_HZ,
        }
    }

    #[must_use]
    pub const fn burst14_tx_frame(&self) -> [u8; IMU_DMA_FRAME_LEN] {
        match self {
            Self::Iim42653(_) => encode_burst14_tx(iim42653_regs::TEMP_DATA1),
            Self::Lsm6dsv32x(_) => encode_burst14_tx(lsm6dsv32x_regs::OUT_TEMP_L),
        }
    }

    pub fn parse_burst14(&self, raw: &[u8; IMU_BURST14_LEN]) -> Result<ImuSample, ImuError> {
        match self {
            Self::Iim42653(cfg) => cfg.parse_burst14(raw),
            Self::Lsm6dsv32x(cfg) => cfg.parse_burst14(raw),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EPS: f32 = 1e-5;

    fn pack_be_burst(temp: i16, accel: [i16; 3], gyro: [i16; 3]) -> [u8; IMU_BURST14_LEN] {
        let mut out = [0u8; IMU_BURST14_LEN];
        out[0..2].copy_from_slice(&temp.to_be_bytes());
        out[2..4].copy_from_slice(&accel[0].to_be_bytes());
        out[4..6].copy_from_slice(&accel[1].to_be_bytes());
        out[6..8].copy_from_slice(&accel[2].to_be_bytes());
        out[8..10].copy_from_slice(&gyro[0].to_be_bytes());
        out[10..12].copy_from_slice(&gyro[1].to_be_bytes());
        out[12..14].copy_from_slice(&gyro[2].to_be_bytes());
        out
    }

    fn pack_le_burst(temp: i16, gyro: [i16; 3], accel: [i16; 3]) -> [u8; IMU_BURST14_LEN] {
        let mut out = [0u8; IMU_BURST14_LEN];
        out[0..2].copy_from_slice(&temp.to_le_bytes());
        out[2..4].copy_from_slice(&gyro[0].to_le_bytes());
        out[4..6].copy_from_slice(&gyro[1].to_le_bytes());
        out[6..8].copy_from_slice(&gyro[2].to_le_bytes());
        out[8..10].copy_from_slice(&accel[0].to_le_bytes());
        out[10..12].copy_from_slice(&accel[1].to_le_bytes());
        out[12..14].copy_from_slice(&accel[2].to_le_bytes());
        out
    }

    fn assert_vec3_approx(actual: [f32; 3], expected_f64: [f64; 3]) {
        for i in 0..3 {
            let diff = (f64::from(actual[i]) - expected_f64[i]).abs();
            assert!(
                diff <= f64::from(EPS),
                "axis {i}: actual={} expected={} diff={diff}",
                actual[i],
                expected_f64[i]
            );
        }
    }

    // spec: openspec/specs/imu-spi/spec.md#Requirement: Pure `#![no_std]` `IIM-42653` and `LSM6DSV32X` register codecs, 14-byte burst parsers, and FRD board rotation
    #[test]
    fn iim42653_golden_vectors_match_f64_oracle_and_level_ark_fpv_gravity() {
        let cfg_4000_32g = Iim42653Config::ark_fpv_default();

        // 1. Level ARK FPV board (Roll180Yaw270): chip is mounted inverted (`+Z_chip` points Down),
        // so upward normal reaction of 1 g projects onto `-Z_chip` (`raw_z = -1024` at ±32 g = 1024 LSB/g).
        // Body FRD specific force on a level stationary vehicle must be `(0, 0, -9.80665) m/s^2`.
        let level_raw = pack_be_burst(0, [0, 0, -1024], [0, 0, 0]);
        let level = cfg_4000_32g.parse_burst14(&level_raw).unwrap();
        assert_vec3_approx(level.accel_m_s2, [0.0, 0.0, -9.806_65]);
        assert_vec3_approx(level.gyro_rad_s, [0.0, 0.0, 0.0]);
        assert!((level.temp_c - 25.0).abs() <= EPS);

        // 2. Full-scale & asymmetric sign-extension check (`±4000 dps`, `±32 g`, `Roll180Yaw270`):
        // Roll180Yaw270 maps chip FLU `(x, y, z)` -> `(+y, -x, +z)`.
        let raw_ext = pack_be_burst(1325, [32_767, -32_767, -16_384], [-32_767, 16_384, 32_767]);
        let sample = cfg_4000_32g.parse_burst14(&raw_ext).unwrap();

        let g_scale_4000 = (4000.0_f64 / 32_768.0_f64) * (core::f64::consts::PI / 180.0_f64);
        let a_scale_32 = 32.0_f64 * 9.806_65_f64 / 32_768.0_f64;
        assert_vec3_approx(
            sample.gyro_rad_s,
            [
                16_384.0 * g_scale_4000,
                32_767.0 * g_scale_4000,
                32_767.0 * g_scale_4000,
            ],
        );
        assert_vec3_approx(
            sample.accel_m_s2,
            [
                -32_767.0 * a_scale_32,
                -32_767.0 * a_scale_32,
                -16_384.0 * a_scale_32,
            ],
        );
        let expected_temp = (1325.0_f64 / 132.48_f64) + 25.0_f64;
        assert!((f64::from(sample.temp_c) - expected_temp).abs() <= f64::from(EPS));

        // 3. `±2000 dps` / `±16 g` + `Identity` rotation (`(x, -y, -z)`) check:
        let cfg_2000_16g = Iim42653Config {
            gyro_fs: GyroFullScale::Dps2000,
            accel_fs: AccelFullScale::G16,
            rotation: BoardRotation::Identity,
        };
        assert_eq!(cfg_2000_16g.gyro_config0_byte(), 0x26);
        assert_eq!(cfg_2000_16g.accel_config0_byte(), 0x26);
        let raw_id = pack_be_burst(-662, [2048, -1024, 2048], [4096, -2048, 1024]);
        let sample_id = cfg_2000_16g.parse_burst14(&raw_id).unwrap();
        let g_scale_2000 = (2000.0_f64 / 32_768.0_f64) * (core::f64::consts::PI / 180.0_f64);
        let a_scale_16 = 16.0_f64 * 9.806_65_f64 / 32_768.0_f64;
        assert_vec3_approx(
            sample_id.gyro_rad_s,
            [
                4096.0 * g_scale_2000,
                2048.0 * g_scale_2000,
                -1024.0 * g_scale_2000,
            ],
        );
        assert_vec3_approx(
            sample_id.accel_m_s2,
            [
                2048.0 * a_scale_16,
                1024.0 * a_scale_16,
                -2048.0 * a_scale_16,
            ],
        );
        let expected_temp_neg = (-662.0_f64 / 132.48_f64) + 25.0_f64;
        assert!((f64::from(sample_id.temp_c) - expected_temp_neg).abs() <= f64::from(EPS));
    }

    // spec: openspec/specs/imu-spi/spec.md#Requirement: Pure `#![no_std]` `IIM-42653` and `LSM6DSV32X` register codecs, 14-byte burst parsers, and FRD board rotation
    #[test]
    fn lsm6dsv32x_golden_vectors_enforce_140_and_70_mdps_lsb_and_i16_min_safety() {
        let cfg_4000_32g = Lsm6dsv32xConfig::ark_fpv_default();
        assert_eq!(cfg_4000_32g.ctrl6_byte(), 0x0C);
        assert_eq!(cfg_4000_32g.ctrl8_byte(), 0x27);

        // 1. Level ARK FPV board (`raw_z = -1024` at ±32 g -> `(0, 0, -9.80665) m/s^2` FRD):
        let level_raw = pack_le_burst(0, [0, 0, 0], [0, 0, -1024]);
        let level = ArkImuCodec::Lsm6dsv32x(cfg_4000_32g)
            .parse_burst14(&level_raw)
            .unwrap();
        assert_vec3_approx(level.accel_m_s2, [0.0, 0.0, -9.806_65]);
        assert_vec3_approx(level.gyro_rad_s, [0.0, 0.0, 0.0]);
        assert!((level.temp_c - 25.0).abs() <= EPS);

        // 2. Full-scale `i16::MIN` (`-32768`) and `i16::MAX` (`+32767`) without overflow,
        // asserting ST's exact `140 mdps/LSB` (`4587.52 dps` at 32768 LSB, NOT `4000 dps`):
        let raw_ext = pack_le_burst(
            -2560,
            [i16::MIN, i16::MAX, -10_000],
            [i16::MAX, i16::MIN, 16_384],
        );
        let sample = cfg_4000_32g.parse_burst14(&raw_ext).unwrap();
        let g_scale_140mdps = 0.140_f64 * (core::f64::consts::PI / 180.0_f64);
        let a_scale_32 = 32.0_f64 * 9.806_65_f64 / 32_768.0_f64;

        // Roll180Yaw270: (+y_chip, -x_chip, +z_chip)
        assert_vec3_approx(
            sample.gyro_rad_s,
            [
                32_767.0 * g_scale_140mdps,
                32_768.0 * g_scale_140mdps,
                -10_000.0 * g_scale_140mdps,
            ],
        );
        assert_vec3_approx(
            sample.accel_m_s2,
            [
                -32_768.0 * a_scale_32,
                -32_767.0 * a_scale_32,
                16_384.0 * a_scale_32,
            ],
        );
        assert!((sample.temp_c - 15.0).abs() <= EPS);

        // 3. `±2000 dps` (`70 mdps/LSB`) and `±16 g` with `Identity` rotation:
        let cfg_2000_16g = Lsm6dsv32xConfig {
            gyro_fs: GyroFullScale::Dps2000,
            accel_fs: AccelFullScale::G16,
            rotation: BoardRotation::Identity,
        };
        assert_eq!(cfg_2000_16g.ctrl6_byte(), 0x04);
        assert_eq!(cfg_2000_16g.ctrl8_byte(), 0x26);
        let raw_id = pack_le_burst(1280, [1000, i16::MIN, -500], [-2048, i16::MIN, 2048]);
        let sample_id = cfg_2000_16g.parse_burst14(&raw_id).unwrap();
        let g_scale_70mdps = 0.070_f64 * (core::f64::consts::PI / 180.0_f64);
        let a_scale_16 = 16.0_f64 * 9.806_65_f64 / 32_768.0_f64;
        assert_vec3_approx(
            sample_id.gyro_rad_s,
            [
                1000.0 * g_scale_70mdps,
                32_768.0 * g_scale_70mdps,
                500.0 * g_scale_70mdps,
            ],
        );
        assert_vec3_approx(
            sample_id.accel_m_s2,
            [
                -2048.0 * a_scale_16,
                32_768.0 * a_scale_16,
                -2048.0 * a_scale_16,
            ],
        );
        assert!((sample_id.temp_c - 30.0).abs() <= EPS);
    }

    // spec: openspec/specs/imu-spi/spec.md#Requirement: Pure `#![no_std]` `IIM-42653` and `LSM6DSV32X` register codecs, 14-byte burst parsers, and FRD board rotation
    #[test]
    fn who_am_i_variant_ctrl8_and_iim42653_sentinel_rejections() {
        assert_eq!(Iim42653Config::validate_who_am_i(0x56), Ok(()));
        for bad in [0x00, 0x70, 0xFF] {
            assert_eq!(
                Iim42653Config::validate_who_am_i(bad),
                Err(ImuError::UnexpectedWhoAmI {
                    expected: 0x56,
                    got: bad,
                })
            );
        }

        // LSM6DSV32X requires BOTH WHO_AM_I == 0x70 AND post-reset CTRL8 bit2 == 1
        assert_eq!(Lsm6dsv32xConfig::validate_identity(0x70, 0x04), Ok(()));
        assert_eq!(Lsm6dsv32xConfig::validate_identity(0x70, 0x27), Ok(()));
        assert_eq!(
            Lsm6dsv32xConfig::validate_identity(0x70, 0x00),
            Err(ImuError::UnsupportedLsm6dsvVariant { ctrl8: 0x00 })
        );
        assert_eq!(
            Lsm6dsv32xConfig::validate_identity(0x70, 0x03),
            Err(ImuError::UnsupportedLsm6dsvVariant { ctrl8: 0x03 })
        );
        assert_eq!(
            Lsm6dsv32xConfig::validate_identity(0x56, 0x04),
            Err(ImuError::UnexpectedWhoAmI {
                expected: 0x70,
                got: 0x56,
            })
        );

        // Every one of the 7 big-endian words on IIM-42653 rejects 0x8000 (`i16::MIN`)
        let cfg = Iim42653Config::ark_fpv_default();
        for word_idx in 0..7 {
            let mut words = [0i16; 7];
            words[word_idx] = i16::MIN;
            let raw = pack_be_burst(
                words[0],
                [words[1], words[2], words[3]],
                [words[4], words[5], words[6]],
            );
            assert_eq!(
                cfg.parse_burst14(&raw),
                Err(ImuError::InvalidSample),
                "word {word_idx} with 0x8000 must fail"
            );
        }

        // Verify SPI framing helpers (including idempotent read-bit when bit 7 is already set)
        assert_eq!(IMU_DMA_FRAME_LEN, 15);
        assert_eq!(encode_reg_read(0x75), [0xF5, 0x00]);
        assert_eq!(encode_reg_read(0xF5), [0xF5, 0x00]);
        assert_eq!(encode_reg_write(0xF5, 0x12), [0x75, 0x12]);
        assert_eq!(encode_burst14_tx(0x9D)[0], 0x9D);
        assert_eq!(encode_burst14_tx(0x9D).len(), 15);

        let codec_iim = ArkImuCodec::Iim42653(cfg);
        assert_eq!(codec_iim.variant(), ImuVariant::Iim42653);
        assert_eq!(codec_iim.run_spi_hz(), 20_000_000);
        assert_eq!(codec_iim.burst14_tx_frame()[0], 0x1D | 0x80);

        // Verify exact IIM-42653 Bank 0 init register table and reset/status bit masks
        assert_eq!(iim42653_regs::SOFT_RESET_CONFIG, 0x01);
        assert_eq!(iim42653_regs::RESET_DONE_INT, 0x10);
        assert_eq!(iim42653_regs::DATA_RDY_INT, 0x08);
        assert_eq!(
            cfg.init_register_writes(),
            [
                RegWrite {
                    reg: 0x76,
                    value: 0x00
                },
                RegWrite {
                    reg: 0x4C,
                    value: 0x10
                },
                RegWrite {
                    reg: 0x4D,
                    value: 0x41
                },
                RegWrite {
                    reg: 0x14,
                    value: 0x03
                },
                RegWrite {
                    reg: 0x64,
                    value: 0x00
                },
                RegWrite {
                    reg: 0x4F,
                    value: 0x06
                },
                RegWrite {
                    reg: 0x50,
                    value: 0x06
                },
                RegWrite {
                    reg: 0x65,
                    value: 0x08
                },
                RegWrite {
                    reg: 0x4E,
                    value: 0x0F
                },
            ]
        );

        let lsm_cfg = Lsm6dsv32xConfig::ark_fpv_default();
        let codec_lsm = ArkImuCodec::Lsm6dsv32x(lsm_cfg);
        assert_eq!(codec_lsm.variant(), ImuVariant::Lsm6dsv32x);
        assert_eq!(codec_lsm.run_spi_hz(), 10_000_000);
        assert_eq!(codec_lsm.burst14_tx_frame()[0], 0x20 | 0x80);

        // Verify exact LSM6DSV32X init register table and power-down-before-FS ordering
        assert_eq!(lsm6dsv32x_regs::CTRL3_SW_RESET, 0x01);
        assert_eq!(
            lsm_cfg.init_register_writes(),
            [
                RegWrite {
                    reg: 0x10,
                    value: 0x00
                },
                RegWrite {
                    reg: 0x11,
                    value: 0x00
                },
                RegWrite {
                    reg: 0x03,
                    value: 0x00
                },
                RegWrite {
                    reg: 0x12,
                    value: 0x44
                },
                RegWrite {
                    reg: 0x62,
                    value: 0x01
                },
                RegWrite {
                    reg: 0x15,
                    value: 0x0C
                },
                RegWrite {
                    reg: 0x17,
                    value: 0x27
                },
                RegWrite {
                    reg: 0x18,
                    value: 0x08
                },
                RegWrite {
                    reg: 0x13,
                    value: 0x02
                },
                RegWrite {
                    reg: 0x0D,
                    value: 0x02
                },
                RegWrite {
                    reg: 0x10,
                    value: 0x19
                },
            ]
        );
        assert_eq!(
            lsm_cfg.start_gyro_write(),
            RegWrite {
                reg: 0x11,
                value: 0x19
            }
        );
    }
}
