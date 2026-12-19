// SPDX-License-Identifier: Apache-2.0 OR MIT
//
// Provenance: Clean-room Rust port derived from Tier-1 permissive PX4-Autopilot (BSD-3-Clause)
// and vendor datasheets (TDK InvenSense DS-000529 Rev 1.1; STMicroelectronics DS13511 / AN6016).
// Upstream Repository: PX4/PX4-Autopilot
// Upstream Paths:
//   - boards/ark/fpv/src/init.c
//   - boards/ark/fpv/src/spi.cpp
//   - boards/ark/fpv/init/rc.board_sensors
//   - platforms/nuttx/src/px4/stm/stm32_common/spi/spi.cpp
//   - src/drivers/imu/invensense/iim42653/InvenSense_IIM42653_registers.hpp
//   - src/drivers/imu/invensense/iim42653/IIM42653.cpp
//   - src/drivers/imu/st/lsm6dsv/ST_LSM6DSV_Registers.hpp
//   - src/drivers/imu/st/lsm6dsv/LSM6DSV.cpp
//   - src/lib/conversion/rotation.h
// Upstream Commit: 3d743529c52fed29cb0ab46644d10338647d2c0f
//
// Copyright (c) 2012-2022 PX4 Development Team. All rights reserved.
// Copyright (C) 2013-2021 PX4 Development Team. All rights reserved.
// Copyright (c) 2020 PX4 Development Team. All rights reserved.
// Copyright (c) 2023 PX4 Development Team. All rights reserved.
// Copyright (C) 2024 PX4 Development Team. All rights reserved.
// Copyright (c) 2024-2026 PX4 Development Team. All rights reserved.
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
//! burst parsers, FRD board-frame rotation, and hardware-agnostic async probe/sample session logic
//! for both `ARK FPV` factory IMU SKUs:
//! - InvenSense `IIM-42653` (`ARKFPV000`): big-endian Bank 0 `0x1D..=0x2A`, `WHO_AM_I == 0x56`
//! - ST `LSM6DSV32X` (`ARKFPV001`): little-endian `0x20..=0x2D`, `WHO_AM_I == 0x70` + `CTRL8 bit2 == 1`

use bbcore::imu::{BoardRotation, ImuSample, STANDARD_GRAVITY_M_S2};
use bbcore::param::ParamBlock;

/// SPI read direction bit (`MSB = 1`) shared by `IIM-42653` and `LSM6DSV32X`.
pub const SPI_DIR_READ: u8 = 0x80;

/// Contiguous UI data burst payload length (`14` bytes: `2` temp + `6` axis + `6` axis).
pub const IMU_BURST14_LEN: usize = 14;

/// Full SPI DMA transaction length (`1` register-address byte + `14` data bytes).
pub const IMU_DMA_FRAME_LEN: usize = 1 + IMU_BURST14_LEN;

/// Maximum permissible `WHO_AM_I` probe SPI clock (`1 MHz` ceiling).
pub const IMU_PROBE_MAX_SPI_HZ: u32 = 1_000_000;

/// Maximum `IIM-42653` SPI clock (`24 MHz` datasheet limit).
pub const IIM42653_MAX_SPI_HZ: u32 = 24_000_000;

/// Maximum `LSM6DSV32X` operational SPI clock (`10 MHz` datasheet limit).
pub const LSM6DSV32X_MAX_SPI_HZ: u32 = 10_000_000;

/// Switched `3.3 V` sensor-rail power-off discharge duration (`10 ms`, matching PX4
/// `board_spi_reset(10, 0xffff)` on `ARK FPV` `PI11` `VDD_3V3_SENSORS1_EN`) before re-enabling
/// power so both `IIM-42653` and `LSM6DSV32X` cross `V_POR` into silicon Bank 0 / default state.
pub const IMU_RAIL_DISCHARGE_MS: u32 = 10;

/// Initial rail-enable power-on-reset settle delay (`10 ms`).
pub const IMU_POR_SETTLE_MS: u32 = 10;

/// Inter-poll delay (`2 ms`) during the bounded post-POR `WHO_AM_I` probe window.
pub const IMU_PROBE_POLL_INTERVAL_MS: u32 = 2;

/// Number of alternating `IIM-42653` / `LSM6DSV32X` `WHO_AM_I` poll rounds (`18`), covering
/// `10 ms + 17 * 2 ms = 44 ms >= 30 ms` worst-case `LSM6DSV32X` boot time after a short power
/// interruption (`ST AN6016 §5.7`).
pub const IMU_PROBE_MAX_POLLS: u32 = 18;

/// Bounded `PF2` `DRDY` `EXTI` wait timeout (`2 ms`) before checking fresh-data status registers.
pub const IMU_DRDY_TIMEOUT_MS: u32 = 2;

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

/// Single `(register_addr, value, mask)` SPI configuration entry with readback verification mask.
///
/// When `mask == 0xFF`, `value` is written directly and verified exact (`readback == value`).
/// When `mask != 0xFF`, unmasked factory/reserved bits in the register are preserved via
/// read-modify-write `((orig & !mask) | (value & mask))` and `(readback & mask) == (value & mask)`
/// is verified over SPI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RegWrite {
    pub reg: u8,
    pub value: u8,
    pub mask: u8,
}

impl RegWrite {
    #[must_use]
    pub const fn exact(reg: u8, value: u8) -> Self {
        Self {
            reg,
            value,
            mask: 0xFF,
        }
    }

    #[must_use]
    pub const fn masked(reg: u8, value: u8, mask: u8) -> Self {
        Self { reg, value, mask }
    }
}

/// Deterministic IMU validation, SPI configuration, and burst-decoding errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuError {
    /// `WHO_AM_I` readback did not match expected device ID.
    UnexpectedWhoAmI { expected: u8, got: u8 },
    /// `LSM6DSV` `WHO_AM_I == 0x70` part had `CTRL8 bit2 == 0` (`LSM6DSV16X` `±16 g` variant, not `32X`).
    UnsupportedLsm6dsvVariant { ctrl8: u8 },
    /// `IIM-42653` burst contained power-on / reset invalid-sample sentinel `0x8000` (`i16::MIN`).
    InvalidSample,
    /// Effective SPI clock was `0 Hz` or exceeded the phase/device datasheet ceiling.
    SpiClockOutOfRange { actual_hz: u32, max_hz: u32 },
    /// Post-write SPI register readback disagreed with the expected masked configuration bits.
    RegisterReadbackMismatch {
        reg: u8,
        expected: u8,
        got: u8,
        mask: u8,
    },
    /// Both `0x0F == 0x70` and `0x75 == 0x56` matched simultaneously (impossible after a valid POR).
    AmbiguousWhoAmI,
    /// Software reset (`RESET_DONE_INT` or `SW_RESET`) did not complete within the bounded timeout.
    ResetTimeout,
    /// Underlying SPI bus transaction failed.
    BusTransfer,
}

/// Validates that an effective SPI clock is non-zero and within `<= max_hz`.
pub const fn validate_spi_clock_hz(actual_hz: u32, max_hz: u32) -> Result<(), ImuError> {
    if actual_hz == 0 || actual_hz > max_hz {
        Err(ImuError::SpiClockOutOfRange { actual_hz, max_hz })
    } else {
        Ok(())
    }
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
    /// `INT_STATUS` `bit 7` is reserved `0` (`DS-000529 §14.23`), and `RESET_DONE_INT` (`bit 4`) is
    /// `0` after bring-up unless an unexpected reset wiped runtime configuration; stuck-high `0xFF`
    /// MISO reads from a disconnected bus set both bits (`0x90`).
    pub const INT_STATUS_RESERVED_BIT7: u8 = 1 << 7;
    pub const INT_STATUS_INVALID_RUNTIME_MASK: u8 = INT_STATUS_RESERVED_BIT7 | RESET_DONE_INT;
    /// `INTF_CONFIG0` (`0x4C`, reset `0x30`, `DS-000529` Bank 0):
    /// - `bit 7` `FIFO_HOLD_LAST_DATA_EN = 0` (preserves `-32768` / `0x8000` invalid-sample sentinel)
    /// - `bit 6` `FIFO_COUNT_REC = 0` (byte count)
    /// - `bit 5` `FIFO_COUNT_ENDIAN = 1` (big-endian)
    /// - `bit 4` `SENSOR_DATA_ENDIAN = 1` (big-endian UI sensor registers `0x1D..=0x2A`)
    /// - `bits 1:0` `UI_SIFS_CFG = 11` (`0x03`, Disable I2C for SPI-only operation; `00` is reserved)
    pub const FIFO_HOLD_LAST_DATA_EN: u8 = 1 << 7;
    pub const FIFO_COUNT_BIG_ENDIAN: u8 = 1 << 5;
    pub const SENSOR_DATA_BIG_ENDIAN: u8 = 1 << 4;
    pub const UI_SIFS_CFG_DISABLE_I2C: u8 = 0x03;
    pub const INTF_CONFIG0_SPI_BIG_ENDIAN: u8 =
        FIFO_COUNT_BIG_ENDIAN | SENSOR_DATA_BIG_ENDIAN | UI_SIFS_CFG_DISABLE_I2C;
    pub const INTF_CONFIG0_MASK: u8 = 0xF3;
    /// `INTF_CONFIG1` (`0x4D`, reset `0x91`): disable adaptive full-scale range (`AFSR = 01` at
    /// `bits 7:6`), `ACCEL_LP_CLK_SEL = 0`, `RTC_MODE = 0`, and PLL clock (`CLKSEL = 01`), while
    /// preserving factory/reserved `bits 5:4`.
    pub const AFSR_DISABLE_PLL_CLK: u8 = (1 << 6) | (1 << 0);
    pub const INTF_CONFIG1_MASK: u8 = 0xCF;
    /// `PWR_MGMT0`: `TEMP_DIS = 0`, `IDLE = 0`, Gyro Low-Noise (`11` at `3:2`) + Accel Low-Noise (`11` at `1:0`).
    pub const GYRO_ACCEL_LOW_NOISE: u8 = 0x0F;
    pub const PWR_MGMT0_MASK: u8 = 0x3F;
    /// `ODR = 1 kHz` (`0110b`) in `GYRO_CONFIG0[3:0]` and `ACCEL_CONFIG0[3:0]`.
    pub const ODR_1KHZ: u8 = 0x06;
    pub const FS_ODR_CONFIG0_MASK: u8 = 0xEF;
    /// `INT_CONFIG0`: `UI_DRDY_INT_CLEAR = 11` (`bits 5:4`, clear `DATA_RDY_INT` on `INT_STATUS` read AND UI register read).
    pub const INT_CONFIG0_DRDY_CLEAR_STATUS_AND_REG: u8 = 0x30;
    pub const INT_CONFIG0_DRDY_CLEAR_MASK: u8 = 0x30;
    /// `INT_CONFIG1`: `INT_ASYNC_RESET` (`bit 4`) MUST be cleared (`0`) and `100 us` pulse kept (`bits 6:5 = 00`).
    pub const INT_CONFIG1_ASYNC_RESET_CLEAR: u8 = 0x00;
    pub const INT_CONFIG1_MASK: u8 = 0x70;
    /// `INT_SOURCE0`: route `UI_DRDY_INT1_EN` (`bit 3`) exclusively to `INT1` (`PF2`).
    pub const UI_DRDY_INT1_EN: u8 = 1 << 3;
    pub const INT_SOURCE0_MASK: u8 = 0x7F;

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
    pub const fn init_register_writes(&self) -> [RegWrite; 10] {
        [
            RegWrite::masked(iim42653_regs::REG_BANK_SEL, iim42653_regs::BANK_SEL_0, 0x07),
            RegWrite::masked(
                iim42653_regs::INTF_CONFIG0,
                iim42653_regs::INTF_CONFIG0_SPI_BIG_ENDIAN,
                iim42653_regs::INTF_CONFIG0_MASK,
            ),
            RegWrite::masked(
                iim42653_regs::INTF_CONFIG1,
                iim42653_regs::AFSR_DISABLE_PLL_CLK,
                iim42653_regs::INTF_CONFIG1_MASK,
            ),
            RegWrite::masked(
                iim42653_regs::INT_CONFIG,
                iim42653_regs::INT1_ACTIVE_HIGH_PUSH_PULL_PULSED,
                0x07,
            ),
            RegWrite::masked(
                iim42653_regs::INT_CONFIG0,
                iim42653_regs::INT_CONFIG0_DRDY_CLEAR_STATUS_AND_REG,
                iim42653_regs::INT_CONFIG0_DRDY_CLEAR_MASK,
            ),
            RegWrite::masked(
                iim42653_regs::INT_CONFIG1,
                iim42653_regs::INT_CONFIG1_ASYNC_RESET_CLEAR,
                iim42653_regs::INT_CONFIG1_MASK,
            ),
            RegWrite::masked(
                iim42653_regs::GYRO_CONFIG0,
                self.gyro_config0_byte(),
                iim42653_regs::FS_ODR_CONFIG0_MASK,
            ),
            RegWrite::masked(
                iim42653_regs::ACCEL_CONFIG0,
                self.accel_config0_byte(),
                iim42653_regs::FS_ODR_CONFIG0_MASK,
            ),
            RegWrite::masked(
                iim42653_regs::INT_SOURCE0,
                iim42653_regs::UI_DRDY_INT1_EN,
                iim42653_regs::INT_SOURCE0_MASK,
            ),
            RegWrite::masked(
                iim42653_regs::PWR_MGMT0,
                iim42653_regs::GYRO_ACCEL_LOW_NOISE,
                iim42653_regs::PWR_MGMT0_MASK,
            ),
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

    /// `IF_CFG`: active-high (`H_LACTIVE=0` bit 4), push-pull (`PP_OD=0` bit 3) on `INT1`.
    pub const IF_CFG_ACTIVE_HIGH_PUSH_PULL: u8 = 0x00;
    pub const IF_CFG_INT_MODE_MASK: u8 = (1 << 4) | (1 << 3);
    /// `INT1_CTRL`: route `INT1_DRDY_G` (`bit 1`) exclusively to `INT1` (`PF2`).
    pub const INT1_DRDY_G: u8 = 1 << 1;
    /// `CTRL3`: `SW_RESET` (`bit 0`), `IF_INC` (`bit 2`), `BDU` (`bit 6`).
    pub const CTRL3_SW_RESET: u8 = 1 << 0;
    pub const CTRL3_BDU_IF_INC: u8 = (1 << 6) | (1 << 2);
    pub const CTRL3_MASK: u8 = CTRL3_BDU_IF_INC | CTRL3_SW_RESET;
    /// `CTRL4`: `DRDY_PULSED` (`bit 1`, ~65 us pulse; `DRDY_MASK` bit 3 left `0` per HAODR rule).
    pub const CTRL4_DRDY_PULSED: u8 = 1 << 1;
    pub const CTRL4_MASK: u8 = (1 << 3) | CTRL4_DRDY_PULSED;
    /// `CTRL6` (`FS_G[3:0]`): `±2000 dps = 0x04`, `±4000 dps = 0x0C` (`140 mdps/LSB` on `32X`).
    pub const CTRL6_FS_2000DPS: u8 = 0x04;
    pub const CTRL6_FS_4000DPS_32X: u8 = 0x0C;
    pub const CTRL6_FS_MASK: u8 = 0x0F;
    /// `CTRL8` (`32X` `bit2=1`, `XL_DualC_EN=0`, `LPF2_BW = ODR/10 = 0x20`): `±16 g = 0x26`, `±32 g = 0x27`.
    pub const CTRL8_LPF2_DIV10_16G_32X: u8 = 0x20 | 0x06;
    pub const CTRL8_LPF2_DIV10_32G_32X: u8 = 0x20 | 0x07;
    pub const CTRL8_MASK: u8 = 0xEF;
    /// `CTRL9`: `LPF2_XL_EN` (`bit 3 = 1`, `HP_SLOPE_XL_EN = 0` at `bit 4`).
    pub const CTRL9_LPF2_XL_EN: u8 = 1 << 3;
    pub const CTRL9_MASK: u8 = (1 << 4) | CTRL9_LPF2_XL_EN;
    /// `HAODR_CFG`: `HAODR_SEL = 01` (exact decimal `1000 Hz` / `2000 Hz` ODR table).
    pub const HAODR_MODE1_1KHZ_SET: u8 = 0x01;
    pub const HAODR_CFG_MASK: u8 = 0x03;
    /// `CTRL1` / `CTRL2`: `OP_MODE = 001` (`HAODR`, `bit 4`) | `ODR = 1001` (`1000 Hz` in Set 1) = `0x19`.
    pub const HAODR_OP_1000HZ: u8 = (1 << 4) | 0x09;
    pub const CTRL_OP_ODR_MASK: u8 = 0x7F;
    /// `STATUS_REG` (`0x1E`): `XLDA` (`bit 0`) and `GDA` (`bit 1`) fresh sample ready flags.
    pub const STATUS_XLDA: u8 = 1 << 0;
    pub const STATUS_GDA: u8 = 1 << 1;
    pub const STATUS_GDA_XLDA: u8 = STATUS_GDA | STATUS_XLDA;
    /// `STATUS_REG` (`0x1E`, `ST DS13511` Table 82): `bit 6` is reserved `0`, and `bits 5:3`
    /// (`OIS_DRDY`, `GDA_EIS`, `AH_QVARDA`) are `0` in standard UI mode (`TDA` `bit 2` may be `1`);
    /// stuck-high `0xFF` MISO reads from a disconnected bus set all four bits (`0x78`).
    pub const STATUS_RESERVED_BIT6: u8 = 1 << 6;
    pub const STATUS_INVALID_UI_MASK: u8 = STATUS_RESERVED_BIT6 | 0x38;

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
            RegWrite::masked(
                lsm6dsv32x_regs::CTRL1,
                0x00,
                lsm6dsv32x_regs::CTRL_OP_ODR_MASK,
            ),
            RegWrite::masked(
                lsm6dsv32x_regs::CTRL2,
                0x00,
                lsm6dsv32x_regs::CTRL_OP_ODR_MASK,
            ),
            RegWrite::masked(
                lsm6dsv32x_regs::IF_CFG,
                lsm6dsv32x_regs::IF_CFG_ACTIVE_HIGH_PUSH_PULL,
                lsm6dsv32x_regs::IF_CFG_INT_MODE_MASK,
            ),
            RegWrite::masked(
                lsm6dsv32x_regs::CTRL3,
                lsm6dsv32x_regs::CTRL3_BDU_IF_INC,
                lsm6dsv32x_regs::CTRL3_MASK,
            ),
            RegWrite::masked(
                lsm6dsv32x_regs::HAODR_CFG,
                lsm6dsv32x_regs::HAODR_MODE1_1KHZ_SET,
                lsm6dsv32x_regs::HAODR_CFG_MASK,
            ),
            RegWrite::masked(
                lsm6dsv32x_regs::CTRL6,
                self.ctrl6_byte(),
                lsm6dsv32x_regs::CTRL6_FS_MASK,
            ),
            RegWrite::masked(
                lsm6dsv32x_regs::CTRL8,
                self.ctrl8_byte(),
                lsm6dsv32x_regs::CTRL8_MASK,
            ),
            RegWrite::masked(
                lsm6dsv32x_regs::CTRL9,
                lsm6dsv32x_regs::CTRL9_LPF2_XL_EN,
                lsm6dsv32x_regs::CTRL9_MASK,
            ),
            RegWrite::masked(
                lsm6dsv32x_regs::CTRL4,
                lsm6dsv32x_regs::CTRL4_DRDY_PULSED,
                lsm6dsv32x_regs::CTRL4_MASK,
            ),
            RegWrite::exact(lsm6dsv32x_regs::INT1_CTRL, lsm6dsv32x_regs::INT1_DRDY_G),
            RegWrite::masked(
                lsm6dsv32x_regs::CTRL1,
                lsm6dsv32x_regs::HAODR_OP_1000HZ,
                lsm6dsv32x_regs::CTRL_OP_ODR_MASK,
            ),
        ]
    }

    /// Final `CTRL2` (`0x11`) write enabling `1000 Hz` `HAODR` gyroscope (`0x19`) once `CTRL1` is set.
    #[must_use]
    pub const fn start_gyro_write(&self) -> RegWrite {
        RegWrite::masked(
            lsm6dsv32x_regs::CTRL2,
            lsm6dsv32x_regs::HAODR_OP_1000HZ,
            lsm6dsv32x_regs::CTRL_OP_ODR_MASK,
        )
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
    pub const fn max_spi_hz(&self) -> u32 {
        match self {
            Self::Iim42653(_) => IIM42653_MAX_SPI_HZ,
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

/// Live `SPI1` IMU telemetry & fault counters for health reporting and bench diagnostics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ImuHealth {
    pub variant: Option<ImuVariant>,
    pub valid_samples: u32,
    pub invalid_samples: u32,
    pub spi_errors: u32,
    pub drdy_timeouts: u32,
}

impl ImuHealth {
    /// Returns the saturating sum of runtime inertial fault counters
    /// (`invalid_samples + spi_errors + drdy_timeouts`).
    #[must_use]
    #[inline]
    pub const fn total_faults(&self) -> u32 {
        self.invalid_samples
            .saturating_add(self.spi_errors)
            .saturating_add(self.drdy_timeouts)
    }
}

/// Outcome of waiting for a `DRDY` rising edge vs the bounded fallback timer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DrdyWaitOutcome {
    RisingEdge,
    TimedOut,
}

/// Hardware-abstracted `#![no_std]` SPI + `DRDY` + sensor-rail + millisecond timer interface for [`ImuSession`].
#[allow(async_fn_in_trait)]
pub trait ImuBus {
    type Error;

    /// Controls the switched `3.3 V` sensor rail (`PI11` `VDD_3V3_SENSORS1_EN` on `ARK FPV`):
    /// - `powered == false`: disables SPI peripheral outputs and parks `CS`, `SCK`, `MISO`, and
    ///   `MOSI` (alongside `DRDY`) in GPIO `Input` + `Pull::Down` BEFORE driving the rail enable
    ///   pin LOW so no push-pull SPI signal (such as `PB5` `MOSI`) can back-power sensor `VDDIO`
    ///   through I/O protection diodes during the `10 ms` discharge interval.
    /// - `powered == true`: enables the `3.3 V` rail, allows load-switch ramp settle, drives `CS`
    ///   idle-HIGH, and restores `SPI Mode 3` (`CPOL = 1, CPHA = 1`) peripheral functions on
    ///   `SCK`, `MISO`, and `MOSI`.
    async fn set_sensor_rail(&mut self, powered: bool) -> Result<(), Self::Error>;

    /// Configures the SPI master frequency for chip ceiling `max_spi_hz` and returns the
    /// **effective** hardware bus clock in `Hz` (after MCU prescaler selection).
    fn set_spi_frequency_hz(&mut self, max_spi_hz: u32) -> Result<u32, Self::Error>;

    /// Reads a single 8-bit register (`[reg | 0x80, 0x00]`).
    async fn read_reg(&mut self, reg: u8) -> Result<u8, Self::Error>;

    /// Writes a single 8-bit register (`[reg & 0x7F, value]`).
    async fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), Self::Error>;

    /// Executes a `15`-byte full-duplex DMA burst transfer (`tx[0] = start_reg | 0x80`).
    async fn transfer_burst14(
        &mut self,
        tx: &[u8; IMU_DMA_FRAME_LEN],
    ) -> Result<[u8; IMU_DMA_FRAME_LEN], Self::Error>;

    /// Suspends for `ms` milliseconds.
    async fn delay_ms(&mut self, ms: u32);

    /// Waits for either a `DRDY` rising edge or `timeout_ms` timeout.
    async fn wait_drdy_or_timeout(&mut self, timeout_ms: u32) -> DrdyWaitOutcome;
}

/// Hardware-agnostic `#![no_std]` zero-allocation `SPI1` IMU auto-probe, verified register
/// bring-up, and `1 kHz` `DRDY`-gated sampling state machine.
#[derive(Debug, Clone, Copy, Default)]
pub struct ImuSession {
    codec: Option<ArkImuCodec>,
    health: ImuHealth,
    last_sample: Option<ImuSample>,
    last_init_error: Option<ImuError>,
}

impl ImuSession {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            codec: None,
            health: ImuHealth {
                variant: None,
                valid_samples: 0,
                invalid_samples: 0,
                spi_errors: 0,
                drdy_timeouts: 0,
            },
            last_sample: None,
            last_init_error: None,
        }
    }

    #[must_use]
    pub const fn codec(&self) -> Option<ArkImuCodec> {
        self.codec
    }

    #[must_use]
    pub const fn health(&self) -> ImuHealth {
        self.health
    }

    #[must_use]
    pub const fn last_sample(&self) -> Option<ImuSample> {
        self.last_sample
    }

    #[must_use]
    pub const fn last_init_error(&self) -> Option<ImuError> {
        self.last_init_error
    }

    async fn apply_reg_write<B: ImuBus>(bus: &mut B, w: RegWrite) -> Result<(), ImuError> {
        let to_write = if w.mask == 0xFF {
            w.value
        } else {
            let orig = bus
                .read_reg(w.reg)
                .await
                .map_err(|_| ImuError::BusTransfer)?;
            (orig & !w.mask) | (w.value & w.mask)
        };
        bus.write_reg(w.reg, to_write)
            .await
            .map_err(|_| ImuError::BusTransfer)?;
        let rb = bus
            .read_reg(w.reg)
            .await
            .map_err(|_| ImuError::BusTransfer)?;
        let expected = w.value & w.mask;
        if (rb & w.mask) != expected {
            return Err(ImuError::RegisterReadbackMismatch {
                reg: w.reg,
                expected,
                got: rb,
                mask: w.mask,
            });
        }
        Ok(())
    }

    /// Brings the `3.3 V` sensor rail through a documented `10 ms` power-on reset
    /// ([`IMU_RAIL_DISCHARGE_MS`]), probes `SPI1` read-only at `<= 1 MHz` (`625 kHz` on `STM32H743`
    /// `160 MHz` `PLL1_Q`) across a bounded `44 ms` post-rail-enable window (`>= 30 ms` `ST AN6016
    /// §5.7`), verifies every configuration register via SPI readback, and steps `SPI1` up to
    /// `<= 24 MHz` (`20 MHz`) for `IIM-42653` or `<= 10 MHz` (`10 MHz`) for `LSM6DSV32X`.
    pub async fn probe_and_init<B: ImuBus>(
        &mut self,
        bus: &mut B,
        rotation: BoardRotation,
    ) -> Option<ImuVariant> {
        self.codec = None;
        self.health.variant = None;
        self.last_init_error = None;

        // Cycle the switched 3.3V sensor rail (`IMU_RAIL_DISCHARGE_MS = 10 ms` off with `CS`,
        // `SCK`, `MISO`, `MOSI`, and `DRDY` parked in `Input` + `Pull::Down`, matching PX4
        // `board_spi_reset(10, 0xffff)` on `ARK FPV` `PI11`) so a warm `IIM-42653` in Bank 1
        // (`GYRO_CONFIG_STATIC6` at `0x0F` == `0x70`, `DS-000529 §15.6`) resets `REG_BANK_SEL`
        // (`0x76`) to Bank 0 (`0x0F` -> `0x00`, `0x75` -> `0x56`) and a warm `LSM6DSV32X` with
        // `Z_OFS_USR` (`0x75`) == `0x56` resets `Z_OFS_USR` -> `0x00` (`0x0F` -> `0x70`),
        // establishing an unambiguous identity before any chip-specific SPI write.
        if bus.set_sensor_rail(false).await.is_err() {
            self.health.spi_errors = self.health.spi_errors.saturating_add(1);
            self.last_init_error = Some(ImuError::BusTransfer);
            return None;
        }
        bus.delay_ms(IMU_RAIL_DISCHARGE_MS).await;
        if bus.set_sensor_rail(true).await.is_err() {
            self.health.spi_errors = self.health.spi_errors.saturating_add(1);
            self.last_init_error = Some(ImuError::BusTransfer);
            return None;
        }

        let actual_probe_hz = match bus.set_spi_frequency_hz(IMU_PROBE_MAX_SPI_HZ) {
            Ok(hz) => hz,
            Err(_) => {
                self.health.spi_errors = self.health.spi_errors.saturating_add(1);
                self.last_init_error = Some(ImuError::BusTransfer);
                return None;
            }
        };
        if let Err(err) = validate_spi_clock_hz(actual_probe_hz, IMU_PROBE_MAX_SPI_HZ) {
            self.health.spi_errors = self.health.spi_errors.saturating_add(1);
            self.last_init_error = Some(err);
            return None;
        }

        bus.delay_ms(IMU_POR_SETTLE_MS).await;

        let mut last_poll_failed = false;
        for attempt in 0..IMU_PROBE_MAX_POLLS {
            let st_res = bus.read_reg(lsm6dsv32x_regs::WHO_AM_I).await;
            let iim_res = bus.read_reg(iim42653_regs::WHO_AM_I).await;

            match (st_res, iim_res) {
                (Ok(st_who), Ok(iim_who)) => {
                    last_poll_failed = false;
                    let st_match = st_who == lsm6dsv32x_regs::WHO_AM_I_VALUE;
                    let iim_match = iim_who == iim42653_regs::WHO_AM_I_VALUE;
                    match (st_match, iim_match) {
                        (true, false) => {
                            return self.finish_lsm6dsv32x_probe(bus, st_who, rotation).await;
                        }
                        (false, true) => {
                            return self.finish_iim42653_probe(bus, rotation).await;
                        }
                        (true, true) => {
                            self.health.spi_errors = self.health.spi_errors.saturating_add(1);
                            self.last_init_error = Some(ImuError::AmbiguousWhoAmI);
                            return None;
                        }
                        (false, false) => {}
                    }
                }
                (st_err, iim_err) => {
                    last_poll_failed = true;
                    let failed_reads = u32::from(st_err.is_err()) + u32::from(iim_err.is_err());
                    self.health.spi_errors = self.health.spi_errors.saturating_add(failed_reads);
                }
            }

            if attempt + 1 < IMU_PROBE_MAX_POLLS {
                bus.delay_ms(IMU_PROBE_POLL_INTERVAL_MS).await;
            }
        }

        if last_poll_failed {
            self.last_init_error = Some(ImuError::BusTransfer);
        }
        None
    }

    async fn finish_iim42653_probe<B: ImuBus>(
        &mut self,
        bus: &mut B,
        rotation: BoardRotation,
    ) -> Option<ImuVariant> {
        match self.init_iim42653(bus, rotation).await {
            Ok(()) => Some(ImuVariant::Iim42653),
            Err(err) => {
                self.health.spi_errors = self.health.spi_errors.saturating_add(1);
                self.last_init_error = Some(err);
                None
            }
        }
    }

    async fn finish_lsm6dsv32x_probe<B: ImuBus>(
        &mut self,
        bus: &mut B,
        who_am_i: u8,
        rotation: BoardRotation,
    ) -> Option<ImuVariant> {
        match self.init_lsm6dsv32x(bus, who_am_i, rotation).await {
            Ok(()) => Some(ImuVariant::Lsm6dsv32x),
            Err(err) => {
                self.health.spi_errors = self.health.spi_errors.saturating_add(1);
                self.last_init_error = Some(err);
                None
            }
        }
    }

    async fn init_iim42653<B: ImuBus>(
        &mut self,
        bus: &mut B,
        rotation: BoardRotation,
    ) -> Result<(), ImuError> {
        let mut cfg = Iim42653Config::ark_fpv_default();
        cfg.rotation = rotation;

        bus.write_reg(iim42653_regs::REG_BANK_SEL, iim42653_regs::BANK_SEL_0)
            .await
            .map_err(|_| ImuError::BusTransfer)?;
        bus.write_reg(
            iim42653_regs::DEVICE_CONFIG,
            iim42653_regs::SOFT_RESET_CONFIG,
        )
        .await
        .map_err(|_| ImuError::BusTransfer)?;
        bus.delay_ms(2).await;

        let mut reset_ready = false;
        for _ in 0..20 {
            let status = bus
                .read_reg(iim42653_regs::INT_STATUS)
                .await
                .map_err(|_| ImuError::BusTransfer)?;
            if (status & iim42653_regs::RESET_DONE_INT) != 0 {
                reset_ready = true;
                break;
            }
            bus.delay_ms(1).await;
        }
        if !reset_ready {
            return Err(ImuError::ResetTimeout);
        }

        for w in cfg.init_register_writes() {
            Self::apply_reg_write(bus, w).await?;
        }
        // Gyro startup from sleep to Low-Noise valid output requires ~30 ms (`DS-000529`).
        bus.delay_ms(30).await;

        let codec = ArkImuCodec::Iim42653(cfg);
        let actual_run_hz = bus
            .set_spi_frequency_hz(codec.max_spi_hz())
            .map_err(|_| ImuError::BusTransfer)?;
        validate_spi_clock_hz(actual_run_hz, codec.max_spi_hz())?;

        self.codec = Some(codec);
        self.health.variant = Some(ImuVariant::Iim42653);
        Ok(())
    }

    async fn init_lsm6dsv32x<B: ImuBus>(
        &mut self,
        bus: &mut B,
        who_am_i: u8,
        rotation: BoardRotation,
    ) -> Result<(), ImuError> {
        // Power down ODRs before issuing SW_RESET per ST DS13511 / PX4 LSM6DSV.cpp:224-238.
        bus.write_reg(lsm6dsv32x_regs::CTRL1, 0x00)
            .await
            .map_err(|_| ImuError::BusTransfer)?;
        bus.write_reg(lsm6dsv32x_regs::CTRL2, 0x00)
            .await
            .map_err(|_| ImuError::BusTransfer)?;
        bus.write_reg(lsm6dsv32x_regs::CTRL3, lsm6dsv32x_regs::CTRL3_SW_RESET)
            .await
            .map_err(|_| ImuError::BusTransfer)?;

        let mut reset_done = false;
        for _ in 0..15 {
            bus.delay_ms(1).await;
            let ctrl3 = bus
                .read_reg(lsm6dsv32x_regs::CTRL3)
                .await
                .map_err(|_| ImuError::BusTransfer)?;
            if (ctrl3 & lsm6dsv32x_regs::CTRL3_SW_RESET) == 0 {
                reset_done = true;
                break;
            }
        }
        if !reset_done {
            return Err(ImuError::ResetTimeout);
        }

        let reset_ctrl8 = bus
            .read_reg(lsm6dsv32x_regs::CTRL8)
            .await
            .map_err(|_| ImuError::BusTransfer)?;
        Lsm6dsv32xConfig::validate_identity(who_am_i, reset_ctrl8)?;

        let mut cfg = Lsm6dsv32xConfig::ark_fpv_default();
        cfg.rotation = rotation;
        for w in cfg.init_register_writes() {
            Self::apply_reg_write(bus, w).await?;
        }
        Self::apply_reg_write(bus, cfg.start_gyro_write()).await?;
        bus.delay_ms(30).await;

        let codec = ArkImuCodec::Lsm6dsv32x(cfg);
        let actual_run_hz = bus
            .set_spi_frequency_hz(codec.max_spi_hz())
            .map_err(|_| ImuError::BusTransfer)?;
        validate_spi_clock_hz(actual_run_hz, codec.max_spi_hz())?;

        self.codec = Some(codec);
        self.health.variant = Some(ImuVariant::Lsm6dsv32x);
        Ok(())
    }

    async fn verify_connected_identity<B: ImuBus>(
        &mut self,
        bus: &mut B,
        variant: ImuVariant,
    ) -> bool {
        let (reg, expected) = match variant {
            ImuVariant::Iim42653 => (iim42653_regs::WHO_AM_I, iim42653_regs::WHO_AM_I_VALUE),
            ImuVariant::Lsm6dsv32x => (lsm6dsv32x_regs::WHO_AM_I, lsm6dsv32x_regs::WHO_AM_I_VALUE),
        };
        match bus.read_reg(reg).await {
            Ok(who) if who == expected => true,
            _ => {
                self.health.spi_errors = self.health.spi_errors.saturating_add(1);
                false
            }
        }
    }

    async fn has_fresh_sample_on_timeout<B: ImuBus>(
        &mut self,
        bus: &mut B,
        variant: ImuVariant,
    ) -> bool {
        if !self.verify_connected_identity(bus, variant).await {
            return false;
        }
        match variant {
            ImuVariant::Iim42653 => match bus.read_reg(iim42653_regs::INT_STATUS).await {
                Ok(status) if (status & iim42653_regs::INT_STATUS_INVALID_RUNTIME_MASK) == 0 => {
                    (status & iim42653_regs::DATA_RDY_INT) != 0
                }
                _ => {
                    self.health.spi_errors = self.health.spi_errors.saturating_add(1);
                    false
                }
            },
            ImuVariant::Lsm6dsv32x => match bus.read_reg(lsm6dsv32x_regs::STATUS_REG).await {
                Ok(status) if (status & lsm6dsv32x_regs::STATUS_INVALID_UI_MASK) == 0 => {
                    (status & lsm6dsv32x_regs::STATUS_GDA_XLDA) == lsm6dsv32x_regs::STATUS_GDA_XLDA
                }
                _ => {
                    self.health.spi_errors = self.health.spi_errors.saturating_add(1);
                    false
                }
            },
        }
    }

    /// Waits for a `PF2` `DRDY` rising edge (up to `2 ms` bounded fallback) and executes a `15`-byte
    /// `SPI1` DMA burst read.
    ///
    /// - On `DRDY` timeout, confirms expected `WHO_AM_I` identity AND valid fresh hardware data-ready
    ///   status (`INT_STATUS.DATA_RDY_INT` on `IIM-42653` or `STATUS_REG.(GDA | XLDA)` on
    ///   `LSM6DSV32X`) before bursting.
    /// - Whenever the 14-byte burst payload consists uniformly of `0x00` or `0xFF` (e.g. a stuck-low
    ///   or stuck-high `MISO` line while `DRDY` continues toggling on a separate pin), confirms
    ///   expected `WHO_AM_I` (`0x56` / `0x70`) before accepting the sample — keeping the common
    ///   non-uniform edge path zero-overhead while allowing a connected sensor to legitimately report
    ///   all-`0` (`0` motion, `25 °C`) or all-`-1` LSB (`0xFFFF`).
    /// - Rejects any calibrated sample whose transformed `gyro_rad_s`, `accel_m_s2`, or `temp_c` is
    ///   non-finite (for example extreme `f32` scale/bias overflow), incrementing `invalid_samples`
    ///   and returning `None` without replacing `last_sample` or incrementing `valid_samples`.
    pub async fn sample_1khz<B: ImuBus>(
        &mut self,
        bus: &mut B,
        cal: &ParamBlock,
    ) -> Option<ImuSample> {
        let codec = self.codec?;

        let wait_outcome = bus.wait_drdy_or_timeout(IMU_DRDY_TIMEOUT_MS).await;
        if wait_outcome == DrdyWaitOutcome::TimedOut {
            self.health.drdy_timeouts = self.health.drdy_timeouts.saturating_add(1);
            if !self.has_fresh_sample_on_timeout(bus, codec.variant()).await {
                return None;
            }
        }

        let tx = codec.burst14_tx_frame();
        let rx = match bus.transfer_burst14(&tx).await {
            Ok(frame) => frame,
            Err(_) => {
                self.health.spi_errors = self.health.spi_errors.saturating_add(1);
                return None;
            }
        };

        let mut payload = [0u8; IMU_BURST14_LEN];
        payload.copy_from_slice(&rx[1..IMU_DMA_FRAME_LEN]);

        if (payload == [0x00; IMU_BURST14_LEN] || payload == [0xFF; IMU_BURST14_LEN])
            && !self.verify_connected_identity(bus, codec.variant()).await
        {
            return None;
        }

        if wait_outcome == DrdyWaitOutcome::RisingEdge && codec.variant() == ImuVariant::Iim42653 {
            // Ensure `INT_STATUS.DATA_RDY_INT` (`R/C`) is cleared alongside `UI_DRDY_INT_CLEAR`
            // so any subsequent `DRDY` timeout only sees `DATA_RDY_INT == 1` on genuinely fresh data,
            // and reject impossible `INT_STATUS` bytes (`0xFF` / unexpected reset).
            match bus.read_reg(iim42653_regs::INT_STATUS).await {
                Ok(status) if (status & iim42653_regs::INT_STATUS_INVALID_RUNTIME_MASK) == 0 => {}
                _ => {
                    self.health.spi_errors = self.health.spi_errors.saturating_add(1);
                    return None;
                }
            }
        }

        match codec.parse_burst14(&payload) {
            Ok(mut sample) => {
                for axis in 0..3 {
                    sample.gyro_rad_s[axis] -= cal.gyro_bias_rad_s[axis];
                    sample.accel_m_s2[axis] = (sample.accel_m_s2[axis] - cal.accel_bias_m_s2[axis])
                        * cal.accel_scale[axis];
                }
                if !sample.is_finite() {
                    self.health.invalid_samples = self.health.invalid_samples.saturating_add(1);
                    return None;
                }
                self.health.valid_samples = self.health.valid_samples.saturating_add(1);
                self.last_sample = Some(sample);
                Some(sample)
            }
            Err(_) => {
                self.health.invalid_samples = self.health.invalid_samples.saturating_add(1);
                None
            }
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::stm32h7::{
        STM32H7_PLL1_Q_HZ, STM32H7_SPI1_IIM42653_RUN_HZ, STM32H7_SPI1_LSM6DSV32X_RUN_HZ,
        STM32H7_SPI1_PROBE_HZ, stm32h7_spi_effective_hz, stm32h7_spi1_target_hz_for_ceiling,
    };
    use bbcore::ImuTelemetryTracker;
    use core::future::Future;
    use core::pin::pin;
    use core::task::{Context, Poll, Waker};
    use std::vec::Vec;

    const EPS: f32 = 1e-5;

    fn block_on_ready<F: Future>(fut: F) -> F::Output {
        let mut fut = pin!(fut);
        let mut cx = Context::from_waker(Waker::noop());
        match fut.as_mut().poll(&mut cx) {
            Poll::Ready(out) => out,
            Poll::Pending => panic!("mock ImuBus future unexpectedly yielded Pending"),
        }
    }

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
        assert_eq!(codec_iim.max_spi_hz(), 24_000_000);
        assert_eq!(
            stm32h7_spi1_target_hz_for_ceiling(codec_iim.max_spi_hz()),
            Some(20_000_000)
        );
        assert_eq!(codec_iim.burst14_tx_frame()[0], 0x1D | 0x80);

        // Verify exact IIM-42653 Bank 0 init register table (INTF_CONFIG0 = 0x33 with UI_SIFS_CFG = 11,
        // SENSOR_DATA_ENDIAN = 1, FIFO_HOLD_LAST_DATA_EN = 0, and INT_CONFIG0 = 0x30)
        assert_eq!(iim42653_regs::SOFT_RESET_CONFIG, 0x01);
        assert_eq!(iim42653_regs::RESET_DONE_INT, 0x10);
        assert_eq!(iim42653_regs::DATA_RDY_INT, 0x08);
        assert_eq!(iim42653_regs::INTF_CONFIG0_SPI_BIG_ENDIAN, 0x33);
        assert_eq!(
            iim42653_regs::INTF_CONFIG0_SPI_BIG_ENDIAN & iim42653_regs::FIFO_HOLD_LAST_DATA_EN,
            0
        );
        assert_eq!(
            cfg.init_register_writes(),
            [
                RegWrite::masked(0x76, 0x00, 0x07),
                RegWrite::masked(0x4C, 0x33, 0xF3),
                RegWrite::masked(0x4D, 0x41, 0xCF),
                RegWrite::masked(0x14, 0x03, 0x07),
                RegWrite::masked(0x63, 0x30, 0x30),
                RegWrite::masked(0x64, 0x00, 0x70),
                RegWrite::masked(0x4F, 0x06, 0xEF),
                RegWrite::masked(0x50, 0x06, 0xEF),
                RegWrite::masked(0x65, 0x08, 0x7F),
                RegWrite::masked(0x4E, 0x0F, 0x3F),
            ]
        );

        let lsm_cfg = Lsm6dsv32xConfig::ark_fpv_default();
        let codec_lsm = ArkImuCodec::Lsm6dsv32x(lsm_cfg);
        assert_eq!(codec_lsm.variant(), ImuVariant::Lsm6dsv32x);
        assert_eq!(codec_lsm.max_spi_hz(), 10_000_000);
        assert_eq!(
            stm32h7_spi1_target_hz_for_ceiling(codec_lsm.max_spi_hz()),
            Some(10_000_000)
        );
        assert_eq!(codec_lsm.burst14_tx_frame()[0], 0x20 | 0x80);

        // Verify exact LSM6DSV32X init register table and power-down-before-FS ordering
        assert_eq!(lsm6dsv32x_regs::CTRL3_SW_RESET, 0x01);
        assert_eq!(
            lsm_cfg.init_register_writes(),
            [
                RegWrite::masked(0x10, 0x00, 0x7F),
                RegWrite::masked(0x11, 0x00, 0x7F),
                RegWrite::masked(0x03, 0x00, 0x18),
                RegWrite::masked(0x12, 0x44, 0x45),
                RegWrite::masked(0x62, 0x01, 0x03),
                RegWrite::masked(0x15, 0x0C, 0x0F),
                RegWrite::masked(0x17, 0x27, 0xEF),
                RegWrite::masked(0x18, 0x08, 0x18),
                RegWrite::masked(0x13, 0x02, 0x0A),
                RegWrite::exact(0x0D, 0x02),
                RegWrite::masked(0x10, 0x19, 0x7F),
            ]
        );
        assert_eq!(
            lsm_cfg.start_gyro_write(),
            RegWrite::masked(0x11, 0x19, 0x7F)
        );
    }

    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: `ARK FPV` `SPI1` DMA `1 kHz` IMU auto-probe and `Bank2Region` Flash parameter boot initialization
    #[test]
    fn stm32h7_spi_prescaler_rounding_keeps_probe_at_or_below_1mhz_and_validates_ceilings() {
        // Exhaustively verify every STM32H7 MBR prescaler boundary at 160 MHz PLL1_Q:
        assert_eq!(stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 0), 0);
        assert_eq!(stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 200_000_000), 0);
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 160_000_000),
            80_000_000
        ); // ratio 1 -> /2
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 80_000_000),
            80_000_000
        ); // ratio 2 -> /2
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 53_333_333),
            40_000_000
        ); // ratio 3 -> /4
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 32_000_000),
            40_000_000
        ); // ratio 5 -> /4
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 26_666_666),
            20_000_000
        ); // ratio 6 -> /8
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 14_545_454),
            20_000_000
        ); // ratio 11 -> /8
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 13_333_333),
            10_000_000
        ); // ratio 12 -> /16
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 6_956_521),
            10_000_000
        ); // ratio 23 -> /16
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 6_666_666),
            5_000_000
        ); // ratio 24 -> /32
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 4_102_564),
            5_000_000
        ); // ratio 39 -> /32
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 4_000_000),
            2_500_000
        ); // ratio 40 -> /64
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 1_684_210),
            2_500_000
        ); // ratio 95 -> /64
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 1_666_666),
            1_250_000
        ); // ratio 96 -> /128

        // Regression proof for Finding 4: requesting 1_000_000 Hz at 160 MHz (ratio = 160 in 96..=191)
        // rounds UP to 1_250_000 Hz (> 1 MHz), whereas `STM32H7_SPI1_PROBE_HZ` (`PLL1_Q / 256` = 625 kHz,
        // ratio = 256 >= 192) selects DIV256 = 625 kHz <= 1 MHz!
        let bad_1mhz_actual = stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 1_000_000);
        assert_eq!(bad_1mhz_actual, 1_250_000);
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 837_696),
            1_250_000
        ); // ratio 191 -> /128
        assert_eq!(
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, 833_333),
            625_000
        ); // ratio 192 -> /256
        assert_eq!(
            validate_spi_clock_hz(bad_1mhz_actual, IMU_PROBE_MAX_SPI_HZ),
            Err(ImuError::SpiClockOutOfRange {
                actual_hz: 1_250_000,
                max_hz: 1_000_000,
            })
        );
        assert_eq!(
            validate_spi_clock_hz(0, IMU_PROBE_MAX_SPI_HZ),
            Err(ImuError::SpiClockOutOfRange {
                actual_hz: 0,
                max_hz: 1_000_000,
            })
        );

        let probe_actual = stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, STM32H7_SPI1_PROBE_HZ);
        assert_eq!(probe_actual, 625_000);
        assert_eq!(
            validate_spi_clock_hz(probe_actual, IMU_PROBE_MAX_SPI_HZ),
            Ok(())
        );
        assert_eq!(
            validate_spi_clock_hz(1_000_000, IMU_PROBE_MAX_SPI_HZ),
            Ok(())
        );

        let iim_actual = stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, STM32H7_SPI1_IIM42653_RUN_HZ);
        assert_eq!(iim_actual, 20_000_000);
        assert_eq!(
            validate_spi_clock_hz(iim_actual, IIM42653_MAX_SPI_HZ),
            Ok(())
        );

        let lsm_actual =
            stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, STM32H7_SPI1_LSM6DSV32X_RUN_HZ);
        assert_eq!(lsm_actual, 10_000_000);
        assert_eq!(
            validate_spi_clock_hz(lsm_actual, LSM6DSV32X_MAX_SPI_HZ),
            Ok(())
        );
    }

    #[derive(Clone, Copy)]
    enum MockChip {
        None,
        Iim42653,
        Lsm6dsv32x { is_32x: bool },
    }

    struct MockImuBus {
        chip: MockChip,
        boot_ready_at_ms: u32,
        boot_ready_at_read_count: Option<u32>,
        elapsed_ms: u32,
        rail_powered: bool,
        spi_pins_parked_pulldown: bool,
        rail_off_ms: u32,
        ms_since_rail_on: u32,
        rail_history: Vec<bool>,
        suppress_rail_por: bool,
        fail_rail_op: Option<bool>,
        fail_set_spi_freq: bool,
        iim_factory_gyro_static6: u8,
        aux_banks: [[u8; 256]; 4],
        kernel_hz: u32,
        force_probe_overclock: bool,
        corrupt_readback_reg: Option<u8>,
        disconnected_miso_byte: Option<u8>,
        regs: [u8; 256],
        burst_payload: [u8; IMU_BURST14_LEN],
        drdy_outcome: DrdyWaitOutcome,
        spi_freq_history: Vec<u32>,
        write_history: Vec<(u8, u8)>,
        fail_next_burst: bool,
        fail_next_reg_read: bool,
        fail_reg_read_indices: Vec<u32>,
        fail_all_reg_reads: bool,
        suppress_iim_reset_done: bool,
        reg_reads: u32,
    }

    impl MockImuBus {
        fn new(chip: MockChip, boot_ready_at_ms: u32) -> Self {
            let mut bus = Self {
                chip,
                boot_ready_at_ms,
                boot_ready_at_read_count: None,
                elapsed_ms: 0,
                rail_powered: true,
                spi_pins_parked_pulldown: false,
                rail_off_ms: 0,
                ms_since_rail_on: 0,
                rail_history: Vec::new(),
                suppress_rail_por: false,
                fail_rail_op: None,
                fail_set_spi_freq: false,
                iim_factory_gyro_static6: 0x00,
                aux_banks: [[0u8; 256]; 4],
                kernel_hz: STM32H7_PLL1_Q_HZ,
                force_probe_overclock: false,
                corrupt_readback_reg: None,
                disconnected_miso_byte: None,
                regs: [0u8; 256],
                burst_payload: [0u8; IMU_BURST14_LEN],
                drdy_outcome: DrdyWaitOutcome::RisingEdge,
                spi_freq_history: Vec::new(),
                write_history: Vec::new(),
                fail_next_burst: false,
                fail_next_reg_read: false,
                fail_reg_read_indices: Vec::new(),
                fail_all_reg_reads: false,
                suppress_iim_reset_done: false,
                reg_reads: 0,
            };
            bus.apply_por_reset();
            bus
        }

        fn apply_por_reset(&mut self) {
            self.regs = [0u8; 256];
            self.aux_banks = [[0u8; 256]; 4];
            match self.chip {
                MockChip::None => {}
                MockChip::Iim42653 => {
                    self.regs[iim42653_regs::WHO_AM_I as usize] = iim42653_regs::WHO_AM_I_VALUE;
                    self.regs[iim42653_regs::INTF_CONFIG0 as usize] = 0x30; // silicon reset
                    self.regs[iim42653_regs::INTF_CONFIG1 as usize] = 0x91; // silicon reset (bit4 reserved = 1)
                    self.regs[iim42653_regs::INT_CONFIG1 as usize] = 0x10; // silicon reset (INT_ASYNC_RESET = 1)
                    // DS-000529 §15.6: User Bank 1 `0x0F` is factory-trimmed `GYRO_CONFIG_STATIC6`
                    // reloaded from OTP on POR and `SOFT_RESET_CONFIG`.
                    self.aux_banks[0][lsm6dsv32x_regs::WHO_AM_I as usize] =
                        self.iim_factory_gyro_static6;
                }
                MockChip::Lsm6dsv32x { is_32x } => {
                    self.regs[lsm6dsv32x_regs::WHO_AM_I as usize] = lsm6dsv32x_regs::WHO_AM_I_VALUE;
                    self.regs[lsm6dsv32x_regs::IF_CFG as usize] = 0x40; // factory SHUB_PU_EN bit6 = 1 preserved
                    self.regs[lsm6dsv32x_regs::CTRL8 as usize] = if is_32x { 0x04 } else { 0x00 };
                }
            }
        }

        fn set_iim_factory_gyro_static6(&mut self, value: u8) {
            self.iim_factory_gyro_static6 = value;
            self.aux_banks[0][lsm6dsv32x_regs::WHO_AM_I as usize] = value;
        }
    }

    impl ImuBus for MockImuBus {
        type Error = ();

        async fn set_sensor_rail(&mut self, powered: bool) -> Result<(), Self::Error> {
            if self.fail_rail_op == Some(powered) {
                return Err(());
            }
            self.rail_history.push(powered);
            if powered {
                if !self.rail_powered {
                    self.rail_powered = true;
                    self.ms_since_rail_on = 0;
                    // True POR requires all SPI signal pins (`CS`, `SCK`, `MISO`, `MOSI`) to have
                    // been parked in `Input` + `Pull::Down` (no ESD back-powering) across the full
                    // `10 ms` discharge interval.
                    if self.spi_pins_parked_pulldown
                        && !self.suppress_rail_por
                        && self.rail_off_ms >= IMU_RAIL_DISCHARGE_MS
                    {
                        self.apply_por_reset();
                    }
                }
                self.spi_pins_parked_pulldown = false;
            } else {
                self.spi_pins_parked_pulldown = true;
                self.rail_powered = false;
                self.rail_off_ms = 0;
            }
            Ok(())
        }

        fn set_spi_frequency_hz(&mut self, max_spi_hz: u32) -> Result<u32, Self::Error> {
            if self.fail_set_spi_freq || !self.rail_powered || self.spi_pins_parked_pulldown {
                return Err(());
            }
            let target_hz = stm32h7_spi1_target_hz_for_ceiling(max_spi_hz).ok_or(())?;
            let actual = if self.force_probe_overclock && max_spi_hz <= IMU_PROBE_MAX_SPI_HZ {
                1_250_000
            } else {
                stm32h7_spi_effective_hz(self.kernel_hz, target_hz)
            };
            self.spi_freq_history.push(actual);
            Ok(actual)
        }

        async fn read_reg(&mut self, reg: u8) -> Result<u8, Self::Error> {
            if self.spi_pins_parked_pulldown {
                return Err(());
            }
            self.reg_reads = self.reg_reads.saturating_add(1);
            if self.fail_next_reg_read {
                self.fail_next_reg_read = false;
                return Err(());
            }
            if self.fail_all_reg_reads || self.fail_reg_read_indices.contains(&self.reg_reads) {
                return Err(());
            }
            if !self.rail_powered {
                return Ok(0x00);
            }
            if let Some(miso) = self.disconnected_miso_byte {
                return Ok(miso);
            }
            if self.ms_since_rail_on < self.boot_ready_at_ms {
                return Ok(0xFF);
            }
            if let Some(ready_read) = self.boot_ready_at_read_count
                && self.reg_reads < ready_read
            {
                return Ok(0xFF);
            }
            if matches!(self.chip, MockChip::None) {
                return Ok(0xFF);
            }
            if matches!(self.chip, MockChip::Iim42653) && reg != iim42653_regs::REG_BANK_SEL {
                let bank = self.regs[iim42653_regs::REG_BANK_SEL as usize];
                if bank != iim42653_regs::BANK_SEL_0 {
                    let mut aux_val = if (1..=4).contains(&bank) {
                        self.aux_banks[(bank - 1) as usize][reg as usize]
                    } else {
                        0x00
                    };
                    if self.corrupt_readback_reg == Some(reg) {
                        aux_val ^= 0xFF;
                    }
                    return Ok(aux_val);
                }
            }
            let mut val = self.regs[reg as usize];
            if self.corrupt_readback_reg == Some(reg) {
                val ^= 0xFF;
            }
            // IIM-42653 INT_STATUS (`0x2D`) is Read-to-Clear (`R/C`):
            if matches!(self.chip, MockChip::Iim42653) && reg == iim42653_regs::INT_STATUS {
                self.regs[reg as usize] = 0;
            }
            Ok(val)
        }

        async fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), Self::Error> {
            if self.spi_pins_parked_pulldown {
                return Err(());
            }
            self.write_history.push((reg, value));
            if !self.rail_powered
                || self.disconnected_miso_byte.is_some()
                || self.ms_since_rail_on < self.boot_ready_at_ms
                || self
                    .boot_ready_at_read_count
                    .is_some_and(|ready_read| self.reg_reads < ready_read)
                || matches!(self.chip, MockChip::None)
            {
                return Ok(());
            }
            if matches!(self.chip, MockChip::Iim42653) && reg != iim42653_regs::REG_BANK_SEL {
                let bank = self.regs[iim42653_regs::REG_BANK_SEL as usize];
                if bank != iim42653_regs::BANK_SEL_0 {
                    if (1..=4).contains(&bank) {
                        self.aux_banks[(bank - 1) as usize][reg as usize] = value;
                    }
                    return Ok(());
                }
            }
            self.regs[reg as usize] = value;
            match self.chip {
                MockChip::Iim42653 => {
                    if reg == iim42653_regs::DEVICE_CONFIG
                        && (value & iim42653_regs::SOFT_RESET_CONFIG) != 0
                    {
                        self.apply_por_reset();
                        self.regs[iim42653_regs::INT_STATUS as usize] =
                            if self.suppress_iim_reset_done {
                                iim42653_regs::DATA_RDY_INT
                            } else {
                                iim42653_regs::RESET_DONE_INT
                            };
                    }
                }
                MockChip::Lsm6dsv32x { is_32x } => {
                    if reg == lsm6dsv32x_regs::CTRL3
                        && (value & lsm6dsv32x_regs::CTRL3_SW_RESET) != 0
                    {
                        self.regs[lsm6dsv32x_regs::CTRL3 as usize] = 0x04;
                        self.regs[lsm6dsv32x_regs::CTRL8 as usize] =
                            if is_32x { 0x04 } else { 0x00 };
                    }
                }
                MockChip::None => {}
            }
            Ok(())
        }

        async fn transfer_burst14(
            &mut self,
            _tx: &[u8; IMU_DMA_FRAME_LEN],
        ) -> Result<[u8; IMU_DMA_FRAME_LEN], Self::Error> {
            if self.fail_next_burst {
                self.fail_next_burst = false;
                return Err(());
            }
            if !self.rail_powered {
                return Ok([0x00; IMU_DMA_FRAME_LEN]);
            }
            if let Some(miso) = self.disconnected_miso_byte {
                return Ok([miso; IMU_DMA_FRAME_LEN]);
            }
            // On LSM6DSV32X, reading gyro+accel output registers clears STATUS_REG.GDA | XLDA:
            if matches!(self.chip, MockChip::Lsm6dsv32x { .. }) {
                self.regs[lsm6dsv32x_regs::STATUS_REG as usize] &=
                    !lsm6dsv32x_regs::STATUS_GDA_XLDA;
            }
            let mut rx = [0u8; IMU_DMA_FRAME_LEN];
            rx[1..IMU_DMA_FRAME_LEN].copy_from_slice(&self.burst_payload);
            Ok(rx)
        }

        async fn delay_ms(&mut self, ms: u32) {
            self.elapsed_ms = self.elapsed_ms.saturating_add(ms);
            if self.rail_powered {
                self.ms_since_rail_on = self.ms_since_rail_on.saturating_add(ms);
            } else {
                self.rail_off_ms = self.rail_off_ms.saturating_add(ms);
            }
        }

        async fn wait_drdy_or_timeout(&mut self, _timeout_ms: u32) -> DrdyWaitOutcome {
            self.drdy_outcome
        }
    }

    // spec: openspec/specs/imu-spi/spec.md#Requirement: Pure `#![no_std]` `IIM-42653` and `LSM6DSV32X` register codecs, 14-byte burst parsers, and FRD board rotation
    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: `ARK FPV` `SPI1` DMA `1 kHz` IMU auto-probe and `Bank2Region` Flash parameter boot initialization
    #[test]
    fn imu_session_verifies_readback_handles_30ms_boot_and_rejects_frozen_drdy_timeouts() {
        // 1. Late 30 ms post-rail-enable LSM6DSV32X startup (`ST AN6016 §5.7`):
        let mut lsm_bus = MockImuBus::new(MockChip::Lsm6dsv32x { is_32x: true }, 30);
        let mut lsm_session = ImuSession::new();
        let variant =
            block_on_ready(lsm_session.probe_and_init(&mut lsm_bus, BoardRotation::Roll180Yaw270));
        assert_eq!(variant, Some(ImuVariant::Lsm6dsv32x));
        assert_eq!(
            lsm_session.codec().map(|c| c.variant()),
            Some(ImuVariant::Lsm6dsv32x)
        );
        assert_eq!(lsm_bus.rail_history.as_slice(), &[false, true]);
        assert_eq!(lsm_bus.rail_off_ms, IMU_RAIL_DISCHARGE_MS);
        assert_eq!(lsm_bus.spi_freq_history.as_slice(), &[625_000, 10_000_000]);
        // Factory IF_CFG bit 6 (`0x40`) preserved via masked RMW while H_LACTIVE/PP_OD cleared:
        assert_eq!(lsm_bus.regs[lsm6dsv32x_regs::IF_CFG as usize], 0x40);
        assert_eq!(lsm_bus.regs[lsm6dsv32x_regs::CTRL6 as usize], 0x0C);
        assert_eq!(lsm_bus.regs[lsm6dsv32x_regs::CTRL8 as usize], 0x27);
        assert_eq!(lsm_bus.regs[lsm6dsv32x_regs::CTRL1 as usize], 0x19);
        assert_eq!(lsm_bus.regs[lsm6dsv32x_regs::CTRL2 as usize], 0x19);

        // Verify LSM6DSV32X non-uniform RisingEdge sample + calibration bias/scale + zero extra reg reads:
        let mut cal = ParamBlock::ark_fpv_default();
        cal.gyro_bias_rad_s = [0.01, -0.02, 0.03];
        cal.accel_bias_m_s2 = [0.1, -0.1, 0.2];
        cal.accel_scale = [1.0, 2.0, 0.5];
        lsm_bus.burst_payload = pack_le_burst(0, [0, 0, 0], [0, 0, -1024]);
        lsm_bus.regs[lsm6dsv32x_regs::STATUS_REG as usize] = lsm6dsv32x_regs::STATUS_GDA_XLDA;
        let reads_before_lsm_burst = lsm_bus.reg_reads;
        let s1 = block_on_ready(lsm_session.sample_1khz(&mut lsm_bus, &cal)).unwrap();
        assert_eq!(lsm_bus.reg_reads, reads_before_lsm_burst);
        assert_eq!(lsm_session.last_sample(), Some(s1));
        assert_vec3_approx(s1.gyro_rad_s, [-0.01, 0.02, -0.03]);
        assert_vec3_approx(s1.accel_m_s2, [-0.1, 0.2, (-9.806_65 - 0.2) * 0.5]);
        assert_eq!(lsm_session.health().valid_samples, 1);

        // Missed EXTI edge (`TimedOut`) WITH fresh `GDA | XLDA == 0x03` publishes once and clears status:
        lsm_bus.drdy_outcome = DrdyWaitOutcome::TimedOut;
        lsm_bus.regs[lsm6dsv32x_regs::STATUS_REG as usize] = lsm6dsv32x_regs::STATUS_GDA_XLDA;
        let s2 = block_on_ready(lsm_session.sample_1khz(&mut lsm_bus, &cal));
        assert!(s2.is_some());
        assert_eq!(lsm_session.health().valid_samples, 2);
        assert_eq!(lsm_session.health().drdy_timeouts, 1);

        // Frozen LSM6DSV32X (`STATUS_REG == 0x00`, `XLDA`-only `0x01`, `GDA`-only `0x02`) on subsequent
        // timeouts MUST return `None` and leave `valid_samples` unchanged!
        for frozen_status in [
            0x00,
            lsm6dsv32x_regs::STATUS_XLDA,
            lsm6dsv32x_regs::STATUS_GDA,
        ] {
            lsm_bus.regs[lsm6dsv32x_regs::STATUS_REG as usize] = frozen_status;
            assert_eq!(
                block_on_ready(lsm_session.sample_1khz(&mut lsm_bus, &cal)),
                None
            );
            assert_eq!(lsm_session.health().valid_samples, 2);
        }
        assert_eq!(lsm_session.health().drdy_timeouts, 4);

        // 2. Late 30 ms IIM-42653 startup, INTF_CONFIG0 = 0x33, reserved INTF_CONFIG1 bit4 preservation,
        // and frozen DRDY timeout rejection:
        let mut iim_bus = MockImuBus::new(MockChip::Iim42653, 30);
        let mut iim_session = ImuSession::new();
        let iim_var =
            block_on_ready(iim_session.probe_and_init(&mut iim_bus, BoardRotation::Roll180Yaw270));
        assert_eq!(iim_var, Some(ImuVariant::Iim42653));
        assert_eq!(iim_bus.rail_history.as_slice(), &[false, true]);
        assert_eq!(iim_bus.rail_off_ms, IMU_RAIL_DISCHARGE_MS);
        assert_eq!(iim_bus.spi_freq_history.as_slice(), &[625_000, 20_000_000]);
        assert_eq!(iim_bus.regs[iim42653_regs::INTF_CONFIG0 as usize], 0x33);
        // Reserved bit 4 from silicon reset `0x91` preserved (`0x51` = `0x41 | 0x10`):
        assert_eq!(iim_bus.regs[iim42653_regs::INTF_CONFIG1 as usize], 0x51);
        assert_eq!(iim_bus.regs[iim42653_regs::INT_CONFIG0 as usize], 0x30);
        assert_eq!(iim_bus.regs[iim42653_regs::INT_CONFIG1 as usize], 0x00);

        let default_cal = ParamBlock::ark_fpv_default();
        iim_bus.burst_payload = pack_be_burst(0, [0, 0, -1024], [0, 0, 0]);
        iim_bus.regs[iim42653_regs::INT_STATUS as usize] = iim42653_regs::DATA_RDY_INT;
        let reads_before_iim_burst = iim_bus.reg_reads;
        assert!(block_on_ready(iim_session.sample_1khz(&mut iim_bus, &default_cal)).is_some());
        // Non-uniform IIM-42653 RisingEdge reads ONLY `INT_STATUS` (`+1`), zero extra WHO_AM_I reads:
        assert_eq!(iim_bus.reg_reads, reads_before_iim_burst + 1);
        assert_eq!(iim_session.health().valid_samples, 1);
        // RisingEdge cleared INT_STATUS (`R/C`), so an immediate timeout with frozen sensor returns `None`:
        iim_bus.drdy_outcome = DrdyWaitOutcome::TimedOut;
        assert_eq!(
            block_on_ready(iim_session.sample_1khz(&mut iim_bus, &default_cal)),
            None
        );
        assert_eq!(iim_session.health().valid_samples, 1);
        assert_eq!(iim_session.health().drdy_timeouts, 1);
        // Missed edge where sensor DID assert DATA_RDY_INT publishes once, then clears R/C INT_STATUS:
        iim_bus.regs[iim42653_regs::INT_STATUS as usize] = iim42653_regs::DATA_RDY_INT;
        assert!(block_on_ready(iim_session.sample_1khz(&mut iim_bus, &default_cal)).is_some());
        assert_eq!(iim_session.health().valid_samples, 2);
        assert_eq!(
            block_on_ready(iim_session.sample_1khz(&mut iim_bus, &default_cal)),
            None
        );
        assert_eq!(iim_session.health().valid_samples, 2);

        // 3. Register readback mismatch and IIM-42653 RESET_DONE_INT timeout abort init deterministically:
        let mut bad_rb_bus = MockImuBus::new(MockChip::Iim42653, 0);
        bad_rb_bus.corrupt_readback_reg = Some(iim42653_regs::INTF_CONFIG0);
        let mut bad_rb_session = ImuSession::new();
        assert_eq!(
            block_on_ready(
                bad_rb_session.probe_and_init(&mut bad_rb_bus, BoardRotation::Roll180Yaw270)
            ),
            None
        );
        assert!(matches!(
            bad_rb_session.last_init_error(),
            Some(ImuError::RegisterReadbackMismatch { reg: 0x4C, .. })
        ));

        let mut no_reset_bus = MockImuBus::new(MockChip::Iim42653, 0);
        no_reset_bus.suppress_iim_reset_done = true;
        let mut no_reset_session = ImuSession::new();
        assert_eq!(
            block_on_ready(
                no_reset_session.probe_and_init(&mut no_reset_bus, BoardRotation::Roll180Yaw270)
            ),
            None
        );
        assert_eq!(
            no_reset_session.last_init_error(),
            Some(ImuError::ResetTimeout)
        );

        // 4. Probe SPI overclock (`1.25 MHz > 1 MHz`) and SPI freq error abort before any SPI transfer:
        let mut overclock_bus = MockImuBus::new(MockChip::Iim42653, 0);
        overclock_bus.force_probe_overclock = true;
        let mut overclock_session = ImuSession::new();
        assert_eq!(
            block_on_ready(
                overclock_session.probe_and_init(&mut overclock_bus, BoardRotation::Roll180Yaw270)
            ),
            None
        );
        assert_eq!(overclock_session.health().spi_errors, 1);
        assert_eq!(overclock_bus.rail_history.as_slice(), &[false, true]);
        assert!(!overclock_bus.spi_pins_parked_pulldown);
        assert_eq!(overclock_bus.reg_reads, 0);
        assert!(overclock_bus.write_history.is_empty());
        assert_eq!(
            overclock_session.last_init_error(),
            Some(ImuError::SpiClockOutOfRange {
                actual_hz: 1_250_000,
                max_hz: 1_000_000,
            })
        );

        let mut freq_err_bus = MockImuBus::new(MockChip::Iim42653, 0);
        freq_err_bus.fail_set_spi_freq = true;
        let mut freq_err_session = ImuSession::new();
        assert_eq!(
            block_on_ready(
                freq_err_session.probe_and_init(&mut freq_err_bus, BoardRotation::Roll180Yaw270)
            ),
            None
        );
        assert_eq!(freq_err_session.health().spi_errors, 1);
        assert_eq!(freq_err_bus.reg_reads, 0);
        assert!(freq_err_bus.write_history.is_empty());
        assert_eq!(
            freq_err_session.last_init_error(),
            Some(ImuError::BusTransfer)
        );

        // 5. Missing IMU terminates after `10 ms` rail discharge + bounded `44 ms` post-rail window
        // (`54 ms` total) with ZERO bus writes, and a transient Poll-0 SPI read error followed by
        // clean empty reads clears `last_init_error` to `None`:
        let mut empty_bus = MockImuBus::new(MockChip::None, 0);
        let mut empty_session = ImuSession::new();
        assert_eq!(
            block_on_ready(
                empty_session.probe_and_init(&mut empty_bus, BoardRotation::Roll180Yaw270)
            ),
            None
        );
        assert_eq!(empty_bus.rail_history.as_slice(), &[false, true]);
        assert_eq!(empty_bus.rail_off_ms, 10);
        assert_eq!(empty_bus.ms_since_rail_on, 44);
        assert_eq!(empty_bus.elapsed_ms, 54);
        assert_eq!(empty_session.last_init_error(), None);
        assert!(empty_bus.write_history.is_empty());

        let mut transient_empty_bus = MockImuBus::new(MockChip::None, 0);
        transient_empty_bus.fail_next_reg_read = true;
        let mut transient_empty_session = ImuSession::new();
        assert_eq!(
            block_on_ready(
                transient_empty_session
                    .probe_and_init(&mut transient_empty_bus, BoardRotation::Roll180Yaw270)
            ),
            None
        );
        assert_eq!(transient_empty_session.health().spi_errors, 1);
        assert_eq!(transient_empty_session.last_init_error(), None);
        assert!(transient_empty_bus.write_history.is_empty());
    }

    // spec: openspec/specs/imu-spi/spec.md#Requirement: Pure `#![no_std]` `IIM-42653` and `LSM6DSV32X` register codecs, 14-byte burst parsers, and FRD board rotation
    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: `ARK FPV` `SPI1` DMA `1 kHz` IMU auto-probe and `Bank2Region` Flash parameter boot initialization
    #[test]
    fn post_init_disconnection_covers_rising_edge_and_timeout_matrix_for_both_variants() {
        let cal = ParamBlock::ark_fpv_default();

        // =========================================================================================
        // 1. IIM-42653: full `{RisingEdge, TimedOut} × {stuck 0x00, stuck 0xFF, connected 0x00, connected 0xFF}`
        // =========================================================================================
        let mut iim_bus = MockImuBus::new(MockChip::Iim42653, 0);
        let mut iim_session = ImuSession::new();
        assert_eq!(
            block_on_ready(iim_session.probe_and_init(&mut iim_bus, BoardRotation::Roll180Yaw270)),
            Some(ImuVariant::Iim42653)
        );

        // Seed a non-uniform sample so we can verify `last_sample` AND `valid_samples` stay untouched
        // across every stuck-MISO / invalid-status failure:
        iim_bus.drdy_outcome = DrdyWaitOutcome::RisingEdge;
        iim_bus.burst_payload = pack_be_burst(132, [10, -20, -1024], [30, -40, 50]);
        iim_bus.regs[iim42653_regs::INT_STATUS as usize] = iim42653_regs::DATA_RDY_INT;
        let iim_seed = block_on_ready(iim_session.sample_1khz(&mut iim_bus, &cal)).unwrap();
        assert_eq!(iim_session.health().valid_samples, 1);
        assert_eq!(iim_session.last_sample(), Some(iim_seed));

        let mut expected_iim_err = 0u32;
        for outcome in [DrdyWaitOutcome::RisingEdge, DrdyWaitOutcome::TimedOut] {
            iim_bus.drdy_outcome = outcome;
            for stuck_miso in [0x00_u8, 0xFF_u8] {
                iim_bus.disconnected_miso_byte = Some(stuck_miso);
                iim_bus.regs[iim42653_regs::INT_STATUS as usize] = iim42653_regs::DATA_RDY_INT;
                assert_eq!(
                    block_on_ready(iim_session.sample_1khz(&mut iim_bus, &cal)),
                    None,
                    "IIM-42653 stuck MISO {stuck_miso:#04x} on {outcome:?} must be rejected"
                );
                expected_iim_err += 1;
                assert_eq!(iim_session.health().spi_errors, expected_iim_err);
                assert_eq!(iim_session.health().valid_samples, 1);
                assert_eq!(iim_session.last_sample(), Some(iim_seed));
            }
        }

        // Invalid runtime `INT_STATUS` bits (`0x88` reserved bit 7, `0x18` unexpected `RESET_DONE_INT`)
        // on both `RisingEdge` and `TimedOut`, plus register/burst bus errors:
        iim_bus.disconnected_miso_byte = None;
        iim_bus.burst_payload = pack_be_burst(132, [10, -20, -1024], [30, -40, 50]);
        for outcome in [DrdyWaitOutcome::RisingEdge, DrdyWaitOutcome::TimedOut] {
            iim_bus.drdy_outcome = outcome;
            for bad_status in [
                iim42653_regs::INT_STATUS_RESERVED_BIT7 | iim42653_regs::DATA_RDY_INT,
                iim42653_regs::RESET_DONE_INT | iim42653_regs::DATA_RDY_INT,
            ] {
                iim_bus.regs[iim42653_regs::INT_STATUS as usize] = bad_status;
                assert_eq!(
                    block_on_ready(iim_session.sample_1khz(&mut iim_bus, &cal)),
                    None
                );
                expected_iim_err += 1;
                assert_eq!(iim_session.health().spi_errors, expected_iim_err);
                assert_eq!(iim_session.health().valid_samples, 1);
                assert_eq!(iim_session.last_sample(), Some(iim_seed));
            }
        }

        iim_bus.drdy_outcome = DrdyWaitOutcome::TimedOut;
        iim_bus.fail_next_reg_read = true;
        iim_bus.regs[iim42653_regs::INT_STATUS as usize] = iim42653_regs::DATA_RDY_INT;
        assert_eq!(
            block_on_ready(iim_session.sample_1khz(&mut iim_bus, &cal)),
            None
        );
        expected_iim_err += 1;
        assert_eq!(iim_session.health().spi_errors, expected_iim_err);
        assert_eq!(iim_session.last_sample(), Some(iim_seed));

        iim_bus.drdy_outcome = DrdyWaitOutcome::RisingEdge;
        iim_bus.fail_next_burst = true;
        assert_eq!(
            block_on_ready(iim_session.sample_1khz(&mut iim_bus, &cal)),
            None
        );
        expected_iim_err += 1;
        assert_eq!(iim_session.health().spi_errors, expected_iim_err);
        assert_eq!(iim_session.last_sample(), Some(iim_seed));

        // Connected IIM-42653 reporting uniform `[0x00; 14]` (`0` motion, `25 °C`) and `[0xFF; 14]`
        // (`-1` LSB) MUST succeed across BOTH `RisingEdge` and `TimedOut`!
        let mut expected_iim_valid = 1u32;
        for outcome in [DrdyWaitOutcome::RisingEdge, DrdyWaitOutcome::TimedOut] {
            iim_bus.drdy_outcome = outcome;

            iim_bus.burst_payload = [0x00; IMU_BURST14_LEN];
            iim_bus.regs[iim42653_regs::INT_STATUS as usize] = 0x20 | iim42653_regs::DATA_RDY_INT;
            let s_zero = block_on_ready(iim_session.sample_1khz(&mut iim_bus, &cal)).unwrap();
            expected_iim_valid += 1;
            assert_eq!(iim_session.health().valid_samples, expected_iim_valid);
            assert_eq!(iim_session.health().spi_errors, expected_iim_err);
            assert_eq!(iim_session.last_sample(), Some(s_zero));
            assert!((s_zero.temp_c - 25.0).abs() <= EPS);
            assert_vec3_approx(s_zero.gyro_rad_s, [0.0, 0.0, 0.0]);
            assert_vec3_approx(s_zero.accel_m_s2, [0.0, 0.0, 0.0]);

            iim_bus.burst_payload = [0xFF; IMU_BURST14_LEN];
            iim_bus.regs[iim42653_regs::INT_STATUS as usize] = 0x20 | iim42653_regs::DATA_RDY_INT;
            let s_ff = block_on_ready(iim_session.sample_1khz(&mut iim_bus, &cal)).unwrap();
            expected_iim_valid += 1;
            assert_eq!(iim_session.health().valid_samples, expected_iim_valid);
            assert_eq!(iim_session.health().spi_errors, expected_iim_err);
            assert_eq!(iim_session.last_sample(), Some(s_ff));
            assert!((s_ff.temp_c - (25.0 - 1.0 / 132.48)).abs() <= EPS);
        }

        // =========================================================================================
        // 2. LSM6DSV32X: full `{RisingEdge, TimedOut} × {stuck 0x00, stuck 0xFF, connected 0x00, connected 0xFF}`
        // =========================================================================================
        let mut lsm_bus = MockImuBus::new(MockChip::Lsm6dsv32x { is_32x: true }, 0);
        let mut lsm_session = ImuSession::new();
        assert_eq!(
            block_on_ready(lsm_session.probe_and_init(&mut lsm_bus, BoardRotation::Roll180Yaw270)),
            Some(ImuVariant::Lsm6dsv32x)
        );

        lsm_bus.drdy_outcome = DrdyWaitOutcome::RisingEdge;
        lsm_bus.burst_payload = pack_le_burst(256, [15, -25, 35], [10, -20, -1024]);
        lsm_bus.regs[lsm6dsv32x_regs::STATUS_REG as usize] = lsm6dsv32x_regs::STATUS_GDA_XLDA;
        let lsm_seed = block_on_ready(lsm_session.sample_1khz(&mut lsm_bus, &cal)).unwrap();
        assert_eq!(lsm_session.health().valid_samples, 1);
        assert_eq!(lsm_session.last_sample(), Some(lsm_seed));

        let mut expected_lsm_err = 0u32;
        for outcome in [DrdyWaitOutcome::RisingEdge, DrdyWaitOutcome::TimedOut] {
            lsm_bus.drdy_outcome = outcome;
            for stuck_miso in [0x00_u8, 0xFF_u8] {
                lsm_bus.disconnected_miso_byte = Some(stuck_miso);
                lsm_bus.regs[lsm6dsv32x_regs::STATUS_REG as usize] =
                    lsm6dsv32x_regs::STATUS_GDA_XLDA;
                assert_eq!(
                    block_on_ready(lsm_session.sample_1khz(&mut lsm_bus, &cal)),
                    None,
                    "LSM6DSV32X stuck MISO {stuck_miso:#04x} on {outcome:?} must be rejected"
                );
                expected_lsm_err += 1;
                assert_eq!(lsm_session.health().spi_errors, expected_lsm_err);
                assert_eq!(lsm_session.health().valid_samples, 1);
                assert_eq!(lsm_session.last_sample(), Some(lsm_seed));
            }
        }

        lsm_bus.disconnected_miso_byte = None;
        lsm_bus.drdy_outcome = DrdyWaitOutcome::TimedOut;
        for bad_ui_status in [0x43_u8, 0x23_u8, 0x13_u8, 0x0B_u8] {
            lsm_bus.regs[lsm6dsv32x_regs::STATUS_REG as usize] = bad_ui_status;
            assert_eq!(
                block_on_ready(lsm_session.sample_1khz(&mut lsm_bus, &cal)),
                None
            );
            expected_lsm_err += 1;
            assert_eq!(lsm_session.health().spi_errors, expected_lsm_err);
            assert_eq!(lsm_session.health().valid_samples, 1);
            assert_eq!(lsm_session.last_sample(), Some(lsm_seed));
        }

        lsm_bus.fail_next_reg_read = true;
        lsm_bus.regs[lsm6dsv32x_regs::STATUS_REG as usize] = lsm6dsv32x_regs::STATUS_GDA_XLDA;
        assert_eq!(
            block_on_ready(lsm_session.sample_1khz(&mut lsm_bus, &cal)),
            None
        );
        expected_lsm_err += 1;
        assert_eq!(lsm_session.health().spi_errors, expected_lsm_err);
        assert_eq!(lsm_session.last_sample(), Some(lsm_seed));

        // Connected LSM6DSV32X reporting uniform `[0x00; 14]` and `[0xFF; 14]` MUST succeed across
        // BOTH `RisingEdge` and `TimedOut`!
        let mut expected_lsm_valid = 1u32;
        for outcome in [DrdyWaitOutcome::RisingEdge, DrdyWaitOutcome::TimedOut] {
            lsm_bus.drdy_outcome = outcome;

            lsm_bus.burst_payload = [0x00; IMU_BURST14_LEN];
            lsm_bus.regs[lsm6dsv32x_regs::STATUS_REG as usize] =
                0x04 | lsm6dsv32x_regs::STATUS_GDA_XLDA;
            let s_zero = block_on_ready(lsm_session.sample_1khz(&mut lsm_bus, &cal)).unwrap();
            expected_lsm_valid += 1;
            assert_eq!(lsm_session.health().valid_samples, expected_lsm_valid);
            assert_eq!(lsm_session.health().spi_errors, expected_lsm_err);
            assert_eq!(lsm_session.last_sample(), Some(s_zero));
            assert!((s_zero.temp_c - 25.0).abs() <= EPS);
            assert_vec3_approx(s_zero.gyro_rad_s, [0.0, 0.0, 0.0]);
            assert_vec3_approx(s_zero.accel_m_s2, [0.0, 0.0, 0.0]);

            lsm_bus.burst_payload = [0xFF; IMU_BURST14_LEN];
            lsm_bus.regs[lsm6dsv32x_regs::STATUS_REG as usize] =
                0x04 | lsm6dsv32x_regs::STATUS_GDA_XLDA;
            let s_ff = block_on_ready(lsm_session.sample_1khz(&mut lsm_bus, &cal)).unwrap();
            expected_lsm_valid += 1;
            assert_eq!(lsm_session.health().valid_samples, expected_lsm_valid);
            assert_eq!(lsm_session.health().spi_errors, expected_lsm_err);
            assert_eq!(lsm_session.last_sample(), Some(s_ff));
            assert!((s_ff.temp_c - (25.0 - 1.0 / 256.0)).abs() <= EPS);
        }
    }

    // spec: openspec/specs/imu-spi/spec.md#Requirement: Pure `#![no_std]` `IIM-42653` and `LSM6DSV32X` register codecs, 14-byte burst parsers, and FRD board rotation
    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: `ARK FPV` `SPI1` DMA `1 kHz` IMU auto-probe and `Bank2Region` Flash parameter boot initialization
    #[test]
    fn sensor_rail_por_resolves_warm_bank1_iim42653_0x0f_0x70_and_warm_lsm6dsv32x_0x75_0x56_collisions()
     {
        let valid_st_regs = [
            lsm6dsv32x_regs::CTRL1,
            lsm6dsv32x_regs::CTRL2,
            lsm6dsv32x_regs::CTRL3,
            lsm6dsv32x_regs::IF_CFG,
            lsm6dsv32x_regs::HAODR_CFG,
            lsm6dsv32x_regs::CTRL6,
            lsm6dsv32x_regs::CTRL8,
            lsm6dsv32x_regs::CTRL9,
            lsm6dsv32x_regs::CTRL4,
            lsm6dsv32x_regs::INT1_CTRL,
        ];

        // 1. Warm `IIM-42653` left in User Bank 1 (`REG_BANK_SEL == 1`) whose Bank-1 `0x0F`
        // (`GYRO_CONFIG_STATIC6`, `DS-000529 §15.6`) equals `0x70` (`LSM6DSV32X`'s `WHO_AM_I`):
        // Sensor-rail POR (`set_sensor_rail(false)` -> `10 ms` -> `set_sensor_rail(true)`) resets
        // `REG_BANK_SEL` -> Bank 0 BEFORE probing, selects `Iim42653`, issues `[(0x76, 0x00), (0x11, 0x01)]`
        // as its first writes (ZERO ST `0x10`/`0x12` writes), and preserves factory Bank-1 `0x0F == 0x70`!
        let mut warm_bank1_iim = MockImuBus::new(MockChip::Iim42653, 0);
        warm_bank1_iim.regs[iim42653_regs::REG_BANK_SEL as usize] = 1;
        warm_bank1_iim.set_iim_factory_gyro_static6(lsm6dsv32x_regs::WHO_AM_I_VALUE); // Bank 1 `0x0F` = `0x70`
        // Sanity check: prior to `probe_and_init`, raw read of `0x0F` in Bank 1 returns `0x70`!
        assert_eq!(
            block_on_ready(warm_bank1_iim.read_reg(lsm6dsv32x_regs::WHO_AM_I)),
            Ok(lsm6dsv32x_regs::WHO_AM_I_VALUE)
        );
        let mut warm_bank1_iim_session = ImuSession::new();
        assert_eq!(
            block_on_ready(
                warm_bank1_iim_session
                    .probe_and_init(&mut warm_bank1_iim, BoardRotation::Roll180Yaw270)
            ),
            Some(ImuVariant::Iim42653)
        );
        assert_eq!(warm_bank1_iim.rail_history.as_slice(), &[false, true]);
        assert!(!warm_bank1_iim.spi_pins_parked_pulldown);
        assert_eq!(warm_bank1_iim.rail_off_ms, IMU_RAIL_DISCHARGE_MS);
        assert_eq!(
            &warm_bank1_iim.write_history[..2],
            &[
                (iim42653_regs::REG_BANK_SEL, iim42653_regs::BANK_SEL_0),
                (
                    iim42653_regs::DEVICE_CONFIG,
                    iim42653_regs::SOFT_RESET_CONFIG
                ),
            ]
        );
        assert!(
            !warm_bank1_iim
                .write_history
                .iter()
                .any(|&(reg, _)| reg == lsm6dsv32x_regs::CTRL1 || reg == lsm6dsv32x_regs::CTRL3),
            "unexpected ST CTRL1/CTRL3 writes sent to IIM-42653: {:?}",
            warm_bank1_iim.write_history
        );
        assert_eq!(
            warm_bank1_iim.aux_banks[0][lsm6dsv32x_regs::WHO_AM_I as usize],
            lsm6dsv32x_regs::WHO_AM_I_VALUE
        );

        // 2. Warm ST `LSM6DSV32X` with `Z_OFS_USR` (`0x75`) == `0x56` (`IIM-42653`'s `WHO_AM_I`) AND
        // `0x76 == 0x02`: sensor-rail POR clears `Z_OFS_USR` -> `0x00` before probing, selects
        // `Lsm6dsv32x`, and issues `[(0x10, 0x00), (0x11, 0x00), (0x12, 0x01)]` as its first writes
        // with ZERO `IIM-42653` writes!
        let mut warm_st_bus = MockImuBus::new(MockChip::Lsm6dsv32x { is_32x: true }, 0);
        warm_st_bus.regs[iim42653_regs::WHO_AM_I as usize] = iim42653_regs::WHO_AM_I_VALUE; // 0x75 = 0x56
        warm_st_bus.regs[iim42653_regs::REG_BANK_SEL as usize] = 0x02;
        let mut warm_st_session = ImuSession::new();
        assert_eq!(
            block_on_ready(
                warm_st_session.probe_and_init(&mut warm_st_bus, BoardRotation::Roll180Yaw270)
            ),
            Some(ImuVariant::Lsm6dsv32x)
        );
        assert_eq!(warm_st_bus.rail_history.as_slice(), &[false, true]);
        assert!(!warm_st_bus.spi_pins_parked_pulldown);
        assert_eq!(warm_st_bus.rail_off_ms, IMU_RAIL_DISCHARGE_MS);
        assert_eq!(
            &warm_st_bus.write_history[..3],
            &[
                (lsm6dsv32x_regs::CTRL1, 0x00),
                (lsm6dsv32x_regs::CTRL2, 0x00),
                (lsm6dsv32x_regs::CTRL3, lsm6dsv32x_regs::CTRL3_SW_RESET),
            ]
        );
        assert!(
            warm_st_bus
                .write_history
                .iter()
                .all(|&(reg, _)| valid_st_regs.contains(&reg)),
            "unexpected non-LSM6DSV32X register writes sent to ST LSM6DSV32X: {:?}",
            warm_st_bus.write_history
        );

        // 3. Broken/shorted rail switch (`suppress_rail_por = true`) leaving both `0x0F == 0x70` AND
        // `0x75 == 0x56` simultaneously MUST fail closed (`ImuError::AmbiguousWhoAmI`) with ZERO writes,
        // INCLUDING when Poll 0 encounters a transient SPI error on `0x0F`, `0x75`, or both reads!
        for (fail_indices, expected_spi_errors) in [
            (&[][..], 1_u32),  // Poll 0: `(Ok(0x70), Ok(0x56))` -> immediate `AmbiguousWhoAmI`
            (&[1][..], 2_u32), // Poll 0: `0x0F` `Err(())` + `0x75` `Ok(0x56)` discarded; Poll 1 -> `AmbiguousWhoAmI`
            (&[2][..], 2_u32), // Poll 0: `0x0F` `Ok(0x70)` + `0x75` `Err(())` discarded; Poll 1 -> `AmbiguousWhoAmI`
            (&[1, 2][..], 3_u32), // Poll 0: both reads `Err(())` discarded; Poll 1 -> `AmbiguousWhoAmI`
        ] {
            let mut ambig_bus = MockImuBus::new(MockChip::Lsm6dsv32x { is_32x: true }, 0);
            ambig_bus.suppress_rail_por = true;
            ambig_bus.regs[iim42653_regs::WHO_AM_I as usize] = iim42653_regs::WHO_AM_I_VALUE;
            ambig_bus.fail_reg_read_indices = fail_indices.to_vec();
            let mut ambig_session = ImuSession::new();
            assert_eq!(
                block_on_ready(
                    ambig_session.probe_and_init(&mut ambig_bus, BoardRotation::Roll180Yaw270)
                ),
                None,
                "failed read indices {fail_indices:?} must not select either driver on ambiguous WHO_AM_I"
            );
            assert_eq!(ambig_session.health().spi_errors, expected_spi_errors);
            assert_eq!(
                ambig_session.last_init_error(),
                Some(ImuError::AmbiguousWhoAmI)
            );
            assert!(
                ambig_bus.write_history.is_empty(),
                "unexpected register writes after failed poll {fail_indices:?}: {:?}",
                ambig_bus.write_history
            );
        }

        // Also explicitly exercise `fail_next_reg_read = true` on the warm ST (`0x75 == 0x56`,
        // `suppress_rail_por = true`) fixture so `0x0F -> Err(())` + `0x75 -> Ok(0x56)` never enters
        // `init_iim42653` (`76h <- 00`, `11h <- 01`):
        let mut transient_ambig_st = MockImuBus::new(MockChip::Lsm6dsv32x { is_32x: true }, 0);
        transient_ambig_st.suppress_rail_por = true;
        transient_ambig_st.regs[iim42653_regs::WHO_AM_I as usize] = iim42653_regs::WHO_AM_I_VALUE;
        transient_ambig_st.fail_next_reg_read = true;
        let mut transient_ambig_session = ImuSession::new();
        assert_eq!(
            block_on_ready(
                transient_ambig_session
                    .probe_and_init(&mut transient_ambig_st, BoardRotation::Roll180Yaw270)
            ),
            None
        );
        assert_eq!(transient_ambig_session.health().spi_errors, 2);
        assert_eq!(
            transient_ambig_session.last_init_error(),
            Some(ImuError::AmbiguousWhoAmI)
        );
        assert!(transient_ambig_st.write_history.is_empty());

        // 4. Persistent SPI read errors across all 18 probe polls fail closed with
        // `ImuError::BusTransfer` and ZERO register writes:
        let mut dead_spi_bus = MockImuBus::new(MockChip::Iim42653, 0);
        dead_spi_bus.fail_all_reg_reads = true;
        let mut dead_spi_session = ImuSession::new();
        assert_eq!(
            block_on_ready(
                dead_spi_session.probe_and_init(&mut dead_spi_bus, BoardRotation::Roll180Yaw270)
            ),
            None
        );
        assert_eq!(
            dead_spi_session.health().spi_errors,
            IMU_PROBE_MAX_POLLS * 2
        );
        assert_eq!(
            dead_spi_session.last_init_error(),
            Some(ImuError::BusTransfer)
        );
        assert_eq!(dead_spi_bus.ms_since_rail_on, 44);
        assert!(dead_spi_bus.write_history.is_empty());

        // 5. Rail-disable and rail-enable hardware failures fail closed (`ImuError::BusTransfer`) with
        // ZERO SPI register writes:
        for fail_state in [false, true] {
            let mut rail_err_bus = MockImuBus::new(MockChip::Iim42653, 0);
            rail_err_bus.fail_rail_op = Some(fail_state);
            let mut rail_err_session = ImuSession::new();
            assert_eq!(
                block_on_ready(
                    rail_err_session
                        .probe_and_init(&mut rail_err_bus, BoardRotation::Roll180Yaw270)
                ),
                None
            );
            assert_eq!(rail_err_session.health().spi_errors, 1);
            assert_eq!(
                rail_err_session.last_init_error(),
                Some(ImuError::BusTransfer)
            );
            assert!(rail_err_bus.write_history.is_empty());
        }
    }

    // spec: openspec/specs/imu-spi/spec.md#Requirement: Pure `#![no_std]` `IIM-42653` and `LSM6DSV32X` register codecs, 14-byte burst parsers, and FRD board rotation
    // spec: openspec/specs/param-store/spec.md#Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
    #[test]
    fn calibrated_sample_rejects_nonfinite_overflow_and_nan_without_corrupting_last_sample() {
        // Direct unit check on `ImuSample::is_finite` across all 7 scalar fields:
        let baseline_finite = ImuSample {
            gyro_rad_s: [0.0, -0.5, 1.25],
            accel_m_s2: [0.0, 0.0, -9.806_65],
            temp_c: 25.0,
        };
        assert!(baseline_finite.is_finite());
        for bad in [f32::INFINITY, f32::NEG_INFINITY, f32::NAN] {
            for axis in 0..3 {
                let mut g = baseline_finite;
                g.gyro_rad_s[axis] = bad;
                assert!(!g.is_finite());

                let mut a = baseline_finite;
                a.accel_m_s2[axis] = bad;
                assert!(!a.is_finite());
            }
            let mut t = baseline_finite;
            t.temp_c = bad;
            assert!(!t.is_finite());
        }

        // Initialize `IIM-42653` under `Identity` rotation (`chip_flu (x, y, z) -> body_frd (x, -y, -z)`):
        // At `±32 g` (`IIM-42653` default), `1024 LSB = 1024 / 32768 * 32 g = 1 g = 9.80665 m/s^2`.
        // At `±4000 dps` (`IIM-42653` default), `32767 LSB = 32767 / 32768 * (4000 * pi / 180) rad/s = 69.811035 rad/s`.
        let mut bus = MockImuBus::new(MockChip::Iim42653, 0);
        let mut session = ImuSession::new();
        assert_eq!(
            block_on_ready(session.probe_and_init(&mut bus, BoardRotation::Identity)),
            Some(ImuVariant::Iim42653)
        );

        // 1. Pre-first-sample CRC-valid `ParamBlock` roundtrip with `accel_scale = [f32::MAX; 3]` (#68 F2 reproducer):
        let mut overflow_scale_params = ParamBlock::default();
        overflow_scale_params.accel_scale = [f32::MAX; 3];
        assert!(overflow_scale_params.is_valid());
        let encoded_scale = bbcore::param::encode_record(1, &overflow_scale_params);
        let (_, restored_scale) = bbcore::param::decode_record(&encoded_scale).unwrap();

        bus.burst_payload = pack_be_burst(0, [4096, 0, 0], [0, 0, 0]);
        assert_eq!(
            block_on_ready(session.sample_1khz(&mut bus, &restored_scale)),
            None
        );
        assert_eq!(session.last_sample(), None);
        assert_eq!(session.health().valid_samples, 0);
        assert_eq!(session.health().invalid_samples, 1);

        // 2. Ordinary valid calibration roundtrip succeeds with literal SI expected values:
        // `accel_flu = [1024, 0, 1024]` -> `accel_frd = [9.80665, -0.0, -9.80665]`;
        // with `accel_bias = [0.80665, 0.0, -0.80665]` and `accel_scale = [1.5, 1.0, 2.0]`:
        // `accel_cal = [(9.80665 - 0.80665) * 1.5, 0.0, (-9.80665 - (-0.80665)) * 2.0] = [13.5, 0.0, -18.0]`.
        // `gyro_flu = [0, 0, 0]` with `gyro_bias = [0.25, -0.5, 1.0]` -> `gyro_cal = [-0.25, 0.5, -1.0]`.
        let mut good_params = ParamBlock::default();
        good_params.gyro_bias_rad_s = [0.25, -0.5, 1.0];
        good_params.accel_bias_m_s2 = [0.806_65, 0.0, -0.806_65];
        good_params.accel_scale = [1.5, 1.0, 2.0];
        assert!(good_params.is_valid());
        let encoded_good = bbcore::param::encode_record(2, &good_params);
        let (_, restored_good) = bbcore::param::decode_record(&encoded_good).unwrap();

        bus.burst_payload = pack_be_burst(0, [1024, 0, 1024], [0, 0, 0]);
        let good_sample = block_on_ready(session.sample_1khz(&mut bus, &restored_good))
            .expect("ordinary finite calibration must succeed");
        assert_vec3_approx(good_sample.gyro_rad_s, [-0.25, 0.5, -1.0]);
        assert_vec3_approx(good_sample.accel_m_s2, [13.5, 0.0, -18.0]);
        assert!((good_sample.temp_c - 25.0).abs() <= EPS);
        assert_eq!(session.last_sample(), Some(good_sample));
        assert_eq!(session.health().valid_samples, 1);
        assert_eq!(session.health().invalid_samples, 1);

        // 3. Subsequent extreme calibration failures across every axis MUST return `None`, increment
        // `invalid_samples`, and leave `valid_samples == 1` + `last_sample == Some(good_sample)` intact:
        for axis in 0..3 {
            // 3a. Accel scale overflow on `axis`:
            let mut scale_axis = ParamBlock::default();
            scale_axis.accel_scale[axis] = f32::MAX;
            let raw_accel = match axis {
                0 => [1024, 0, 0],
                1 => [0, 1024, 0],
                _ => [0, 0, 1024],
            };
            bus.burst_payload = pack_be_burst(0, raw_accel, [0, 0, 0]);
            assert_eq!(
                block_on_ready(session.sample_1khz(&mut bus, &scale_axis)),
                None
            );

            // 3b. Accel bias subtraction overflow (`-9.80665 - f32::MAX` or `+9.80665 - (-f32::MAX)`):
            // Note `f32::MAX` has ULP `2^(127 - 23) = 2^104 >> 9.80665`, so use `-f32::MAX` subtracted
            // from `+f32::MAX` isn't needed if `accel_bias = [-f32::MAX]` with `accel_scale = [2.0]`:
            // `(0.0 - (-f32::MAX)) * 2.0 == +inf` via CRC-valid `ParamBlock` roundtrip!
            let mut bias_scale_axis = ParamBlock::default();
            bias_scale_axis.accel_bias_m_s2[axis] = -f32::MAX;
            bias_scale_axis.accel_scale[axis] = 2.0;
            assert!(bias_scale_axis.is_valid());
            let enc_bs = bbcore::param::encode_record(3 + axis as u32, &bias_scale_axis);
            let (_, dec_bs) = bbcore::param::decode_record(&enc_bs).unwrap();
            bus.burst_payload = pack_be_burst(0, [1024, 0, 0], [0, 0, 0]);
            assert_eq!(block_on_ready(session.sample_1khz(&mut bus, &dec_bs)), None);

            // 3c. Direct `NaN` / `±inf` caller-constructed `ParamBlock` on gyro bias:
            let mut nan_gyro = ParamBlock::default();
            nan_gyro.gyro_bias_rad_s[axis] = f32::NAN;
            assert_eq!(
                block_on_ready(session.sample_1khz(&mut bus, &nan_gyro)),
                None
            );
        }

        assert_eq!(session.health().valid_samples, 1);
        assert_eq!(session.health().invalid_samples, 1 + 9);
        assert_eq!(session.last_sample(), Some(good_sample));
    }

    // spec: wire-link / Explicit IMU measurement availability, sample age, and fault count in McuTelemetry
    #[test]
    fn imu_telemetry_tracker_and_fault_count_wire_round_trip() {
        use bbwire::{
            ControlAuthority, ImuTelemetry, MAX_WIRE_FRAME_LEN, McuFrame, McuTelemetry,
            ParamLoadStatus, VehicleDomain, decode_mcu_frame, encode_mcu_frame,
        };

        let mut bus = MockImuBus::new(MockChip::Iim42653, 0);
        let cal = ParamBlock::default();
        let mut session = ImuSession::new();
        assert_eq!(
            block_on_ready(session.probe_and_init(&mut bus, BoardRotation::Identity)),
            Some(ImuVariant::Iim42653)
        );

        let mut tracker = ImuTelemetryTracker::new();
        assert_eq!(tracker.snapshot(), ImuTelemetry::Unavailable);
        assert_eq!(session.health().total_faults(), 0);

        let encode_and_decode = |uptime_us: u64, imu: ImuTelemetry, imu_fault_count: u32| {
            let frame = McuFrame::Telemetry(McuTelemetry {
                uptime_us,
                domain: Some(VehicleDomain::Quadcopter),
                param_status: ParamLoadStatus::Loaded,
                active_authority: ControlAuthority::McuFailsafe,
                armed: false,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu,
                imu_fault_count,
                loop_dt_us: 1_000,
                max_loop_dt_us: 1_000,
                failsafe_count: 0,
                crc_error_count: 0,
                schema_mismatch_count: 0,
            });
            let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
            let wire = encode_mcu_frame(&frame, &mut buf).expect("encode McuTelemetry");
            assert!(wire.len() <= MAX_WIRE_FRAME_LEN);
            assert!(!wire[..wire.len() - 1].contains(&0x00));
            match decode_mcu_frame(wire).expect("decode McuTelemetry") {
                McuFrame::Telemetry(t) => t,
                other => panic!("expected Telemetry, got {other:?}"),
            }
        };

        // 1. Pre-boot / pre-first-sample missed poll: stays Unavailable (never [0, 0, -9.806_65]).
        bus.fail_next_burst = true;
        let p0 = block_on_ready(session.sample_1khz(&mut bus, &cal));
        assert_eq!(p0, None);
        let imu0 = tracker.record_poll(4_000, p0);
        let t0 = encode_and_decode(4_000, imu0, session.health().total_faults());
        assert_eq!(t0.imu, ImuTelemetry::Unavailable);
        assert_eq!(t0.imu_fault_count, 1);
        assert_eq!(t0.fresh_body_rates(50_000), None);

        // 2. Live 1 kHz sample at 8_000 us: Sample with latest_read_ok == true and age == 0.
        bus.burst_payload = pack_be_burst(132, [2048, -1024, 512], [256, -128, 64]);
        let p1 = block_on_ready(session.sample_1khz(&mut bus, &cal));
        assert!(p1.is_some());
        let first_sample = p1.unwrap();
        let imu1 = tracker.record_poll(8_000, p1);
        let t1 = encode_and_decode(8_000, imu1, session.health().total_faults());
        assert_eq!(
            t1.imu,
            ImuTelemetry::Sample {
                sample_mcu_us: 8_000,
                latest_read_ok: true,
                body_rates_rad_s: first_sample.gyro_rad_s,
                accel_body_m_s2: first_sample.accel_m_s2,
                temp_c: first_sample.temp_c,
            }
        );
        assert_eq!(t1.imu_fault_count, 1);
        assert_eq!(
            t1.fresh_body_rates(50_000),
            Some((0, first_sample.gyro_rad_s))
        );

        // 3. Non-finite sample injection: rejected by tracker without clobbering last_valid, flips latest_read_ok -> false.
        let mut bad_sample = first_sample;
        bad_sample.temp_c = f32::NAN;
        let imu_bad = tracker.record_poll(9_000, Some(bad_sample));
        assert_eq!(
            imu_bad,
            ImuTelemetry::Sample {
                sample_mcu_us: 8_000,
                latest_read_ok: false,
                body_rates_rad_s: first_sample.gyro_rad_s,
                accel_body_m_s2: first_sample.accel_m_s2,
                temp_c: first_sample.temp_c,
            }
        );

        // 4. Disconnect at 60_000 us (age = 52_000 us > 50_000 us): sample_mcu_us stays 8_000, latest_read_ok == false, stale!
        bus.fail_next_burst = true;
        let p2 = block_on_ready(session.sample_1khz(&mut bus, &cal));
        assert_eq!(p2, None);
        let imu2 = tracker.record_poll(60_000, p2);
        let t2 = encode_and_decode(60_000, imu2, session.health().total_faults());
        assert_eq!(
            t2.imu,
            ImuTelemetry::Sample {
                sample_mcu_us: 8_000,
                latest_read_ok: false,
                body_rates_rad_s: first_sample.gyro_rad_s,
                accel_body_m_s2: first_sample.accel_m_s2,
                temp_c: first_sample.temp_c,
            }
        );
        assert_eq!(t2.imu_fault_count, 2);
        assert_eq!(t2.fresh_body_rates(50_000), None);

        // 5. Recovery at 64_000 us: sample_mcu_us advances to 64_000, latest_read_ok == true, cumulative faults preserved.
        bus.burst_payload = pack_be_burst(264, [1024, 0, -2048], [-64, 32, 128]);
        let p3 = block_on_ready(session.sample_1khz(&mut bus, &cal));
        let recovered_sample = p3.expect("recovered sample");
        let imu3 = tracker.record_poll(64_000, p3);
        let t3 = encode_and_decode(64_000, imu3, session.health().total_faults());
        assert_eq!(
            t3.imu,
            ImuTelemetry::Sample {
                sample_mcu_us: 64_000,
                latest_read_ok: true,
                body_rates_rad_s: recovered_sample.gyro_rad_s,
                accel_body_m_s2: recovered_sample.accel_m_s2,
                temp_c: recovered_sample.temp_c,
            }
        );
        assert_eq!(t3.imu_fault_count, 2);
        assert_eq!(
            t3.fresh_body_rates(50_000),
            Some((0, recovered_sample.gyro_rad_s))
        );

        // 6. Saturating fault-counter sum across all 3 fault categories:
        let sat = ImuHealth {
            variant: Some(ImuVariant::Iim42653),
            valid_samples: 10,
            invalid_samples: u32::MAX - 5,
            spi_errors: 3,
            drdy_timeouts: 10,
        };
        assert_eq!(sat.total_faults(), u32::MAX);
        let exact = ImuHealth {
            variant: Some(ImuVariant::Iim42653),
            valid_samples: 99,
            invalid_samples: 2,
            spi_errors: 5,
            drdy_timeouts: 11,
        };
        assert_eq!(exact.total_faults(), 18);
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: `ARK FPV` `USART6` `420,000`-baud `GHST`/`CRSF` DMA RC link and modelled `< 2 ms` `1 kHz` `CommandMux` bridge
    #[test]
    fn await_step_servicing_rc_preempts_under_2ms_during_missing_imu_drdy_timeout_without_cancelling_imu()
     {
        use bbcore::{CommandMux, CrsfInput, RcLinkStatsTimeout, await_step_servicing_rc};
        use bbwire::{CompanionCommand, CompanionMode, ControlAuthority};
        use core::cell::{Cell, RefCell};
        use core::future::poll_fn;

        let rc_frame = |ts_us: u64, lq: u8, arm: bool, ovr: bool, throttle: f32| CrsfInput {
            rx_us: ts_us,
            last_frame_us: ts_us,
            last_link_stats_us: ts_us,
            pre_arm_sample_us: ts_us,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: lq,
            arm_switch_active: arm,
            override_switch_active: ovr,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: throttle,
        };

        struct VirtualClockImuBus<'a> {
            clock_us: &'a Cell<u64>,
            regs: [u8; 256],
            drdy_wait_deadline_us: Option<u64>,
            reg_read_deadline_us: Option<u64>,
            initializing: bool,
        }

        impl ImuBus for VirtualClockImuBus<'_> {
            type Error = ();

            async fn set_sensor_rail(&mut self, powered: bool) -> Result<(), ()> {
                if powered {
                    self.regs[iim42653_regs::WHO_AM_I as usize] = iim42653_regs::WHO_AM_I_VALUE;
                }
                Ok(())
            }

            fn set_spi_frequency_hz(&mut self, max_spi_hz: u32) -> Result<u32, ()> {
                let target_hz = stm32h7_spi1_target_hz_for_ceiling(max_spi_hz).ok_or(())?;
                Ok(stm32h7_spi_effective_hz(STM32H7_PLL1_Q_HZ, target_hz))
            }

            async fn read_reg(&mut self, reg: u8) -> Result<u8, ()> {
                if !self.initializing {
                    poll_fn(|_| {
                        let now = self.clock_us.get();
                        let deadline = *self.reg_read_deadline_us.get_or_insert(now + 25);
                        if now >= deadline {
                            self.reg_read_deadline_us = None;
                            Poll::Ready(())
                        } else {
                            Poll::Pending
                        }
                    })
                    .await;
                }
                Ok(self.regs[reg as usize])
            }

            async fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), ()> {
                self.regs[reg as usize] = value;
                if reg == iim42653_regs::DEVICE_CONFIG
                    && (value & iim42653_regs::SOFT_RESET_CONFIG) != 0
                {
                    self.regs[iim42653_regs::INT_STATUS as usize] = iim42653_regs::RESET_DONE_INT;
                }
                Ok(())
            }

            async fn transfer_burst14(
                &mut self,
                _tx: &[u8; IMU_DMA_FRAME_LEN],
            ) -> Result<[u8; IMU_DMA_FRAME_LEN], ()> {
                Ok([0u8; IMU_DMA_FRAME_LEN])
            }

            async fn delay_ms(&mut self, _ms: u32) {}

            async fn wait_drdy_or_timeout(&mut self, timeout_ms: u32) -> DrdyWaitOutcome {
                let wait_us = u64::from(timeout_ms) * 1_000;
                poll_fn(|_| {
                    let now = self.clock_us.get();
                    let deadline = *self.drdy_wait_deadline_us.get_or_insert(now + wait_us);
                    if now >= deadline {
                        self.drdy_wait_deadline_us = None;
                        Poll::Ready(DrdyWaitOutcome::TimedOut)
                    } else {
                        Poll::Pending
                    }
                })
                .await
            }
        }

        let clock_us = Cell::new(0_u64);
        let rc_wake_signalled = Cell::new(false);
        let pending_rc: Cell<Option<CrsfInput>> = Cell::new(None);
        let mut cx = Context::from_waker(Waker::noop());

        let mut bus = VirtualClockImuBus {
            clock_us: &clock_us,
            regs: [0u8; 256],
            drdy_wait_deadline_us: None,
            reg_read_deadline_us: None,
            initializing: true,
        };
        let mut session = ImuSession::new();
        {
            let mut init_fut = pin!(session.probe_and_init(&mut bus, BoardRotation::Identity));
            assert_eq!(
                init_fut.as_mut().poll(&mut cx),
                Poll::Ready(Some(ImuVariant::Iim42653))
            );
        }
        bus.initializing = false;
        bus.regs[iim42653_regs::INT_STATUS as usize] = 0x00;

        let cal = ParamBlock::ark_fpv_default();
        let mux = RefCell::new(CommandMux::new());
        clock_us.set(10_000);
        mux.borrow_mut()
            .update_crsf(rc_frame(9_500, 99, false, false, 0.0));
        mux.borrow_mut().update_companion_command(
            10_000,
            CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 2.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert_eq!(
            mux.borrow_mut().step(10_000).authority(),
            ControlAuthority::CompanionAutonomous
        );

        let override_applied_at_us: Cell<Option<u64>> = Cell::new(None);
        let imu_completed_at_us: Cell<Option<u64>> = Cell::new(None);
        {
            let mut tick_fut = pin!(await_step_servicing_rc(
                session.sample_1khz(&mut bus, &cal),
                || poll_fn(|_| {
                    if rc_wake_signalled.replace(false) {
                        Poll::Ready(())
                    } else {
                        Poll::Pending
                    }
                }),
                || {
                    let now = clock_us.get();
                    let mut m = mux.borrow_mut();
                    if let Some(rc) = pending_rc.take() {
                        m.update_crsf(rc);
                    }
                    let out = m.step(now);
                    if out.authority() == ControlAuthority::DirectCrsfOverride
                        && override_applied_at_us.get().is_none()
                    {
                        override_applied_at_us.set(Some(now));
                    }
                },
            ));

            assert_eq!(tick_fut.as_mut().poll(&mut cx), Poll::Pending);

            clock_us.set(10_762);
            pending_rc.set(Some(rc_frame(10_762, 99, true, true, 0.0)));
            rc_wake_signalled.set(true);

            assert_eq!(tick_fut.as_mut().poll(&mut cx), Poll::Pending);
            assert_eq!(override_applied_at_us.get(), Some(10_762));
            assert!(override_applied_at_us.get().unwrap() - 10_000 < 2_000);
            assert_eq!(
                mux.borrow().active_authority(),
                ControlAuthority::DirectCrsfOverride
            );
            assert!(mux.borrow().is_armed());

            clock_us.set(12_000);
            assert_eq!(tick_fut.as_mut().poll(&mut cx), Poll::Pending);
            clock_us.set(12_025);
            assert_eq!(tick_fut.as_mut().poll(&mut cx), Poll::Pending);
            clock_us.set(12_050);
            let res = tick_fut.as_mut().poll(&mut cx);
            assert_eq!(res, Poll::Ready(None));
            imu_completed_at_us.set(Some(clock_us.get()));
        }

        assert_eq!(imu_completed_at_us.get(), Some(12_050));
        assert_eq!(session.health().drdy_timeouts, 1);
        assert_eq!(session.health().spi_errors, 0);
    }
}
