// SPDX-License-Identifier: Apache-2.0 OR MIT
//
// Clean-room `#![no_std]` TI INA238 digital power monitor register map, identity verification,
// and fixed-point calibration helpers for the `ARK 12S PAB Power Module` (`0x45`, `0.1 mOhm`
// shunt).
//
// Upstream Tier-1 BSD-3-Clause reference (mirrored in `THIRD_PARTY_NOTICES`):
//   Repository: `PX4/PX4-Autopilot`
//   Paths: `src/drivers/power_monitor/ina238/ina238.h`, `src/drivers/power_monitor/ina238/ina238.cpp`
//   Commit: `8fe762a4514b410efb20b5c9d3b86a7601638aaf`
//   Copyright (c) 2026 PX4 Development Team. All rights reserved.
// Hardware datasheet reference:
//   ARK Electronics `ARK 12S PAB Power Module` Datasheet Rev 3.1 (`0x45`, `0.1 mOhm` shunt,
//   `10-75 V`, `100 A` continuous) and TI INA238 datasheet register specification.

//! Pure `#![no_std]` TI `INA238` register codec and `PowerTelemetry` representation for the
//! `ARK 12S PAB Power Module` (`0x45`, `0.1 mΩ` shunt).

/// 7-bit I²C address of the TI `INA238` on the `ARK 12S PAB Power Module`.
pub const ARK_12S_PAB_INA238_ADDR: u8 = 0x45;

/// Expected TI `MANUFACTURER_ID` (`0x3E`) register value (`"TI"`).
pub const INA238_MANFID: u16 = 0x5449;

/// Expected TI `DEVICE_ID` (`0x3F`) upper 12-bit die identifier (`bits [15:4]`).
pub const INA238_DIEID: u16 = 0x0238;

/// Mask isolating the 12-bit die identifier in `DEVICE_ID` (`0x3F`), ignoring the 4-bit rev field.
pub const INA238_DEVICE_ID_MASK: u16 = 0xFFF0;

/// `CONFIG` (`0x00`) value for `ARK 12S PAB`: `ADCRANGE = 1` (`±40.96 mV` full-scale shunt sense,
/// covering `±204.8 A` across `0.1 mΩ` = `±20.48 mV <= ±40.96 mV`).
pub const ARK_12S_PAB_CONFIG: u16 = 1 << 4;

/// `ADCCONFIG` (`0x01`) value for `ARK 12S PAB`: continuous shunt + bus voltage mode (`0xB`),
/// `VBUSCT = 540 us` (`4`), `VSHCT = 1052 us` (`5`), `AVG = 4` (`1`).
/// Total cycle time = `(540 + 1052) * 4 = 6_368 us`.
pub const ARK_12S_PAB_ADCCONFIG: u16 = (0xB << 12) | (4 << 9) | (5 << 6) | 1;

/// Exact `SHUNT_CAL` (`0x02`) register value for `ARK 12S PAB` (`R_SHUNT = 0.0001 Ω`,
/// `ADCRANGE = 1`, `CURRENT_LSB = 6.25 mA`, `I_MAX = 204.8 A`):
/// `4 * 819.2e6 * 0.00625 * 0.0001 = 2048` (exact integer, zero truncation error).
pub const ARK_12S_PAB_SHUNT_CAL: u16 = 2_048;

/// TI `INA238` register subset used by the `ARK 12S PAB` driver.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ina238Reg {
    Config = 0x00,
    AdcConfig = 0x01,
    ShuntCal = 0x02,
    Vbus = 0x05,
    Current = 0x07,
    ManufacturerId = 0x3E,
    DeviceId = 0x3F,
}

impl Ina238Reg {
    #[inline]
    #[must_use]
    pub const fn addr(self) -> u8 {
        self as u8
    }
}

/// Calibrated board-level power-module telemetry carrying explicit availability without a
/// separately mutable boolean that could disagree with voltage presence.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum PowerTelemetry {
    /// Power monitor absent, not yet configured, off-Linux host, or latest poll failed.
    #[default]
    Unavailable,
    /// Valid calibrated battery voltage (`mV`) and optional signed current (`mA`; `None` when
    /// only voltage is available, `Some(mA)` with discharge positive and regen/charge negative).
    Sample {
        voltage_mv: u32,
        current_ma: Option<i32>,
    },
}

impl PowerTelemetry {
    #[inline]
    #[must_use]
    pub const fn is_available(self) -> bool {
        matches!(self, Self::Sample { .. })
    }

    #[inline]
    #[must_use]
    pub const fn voltage_mv(self) -> Option<u32> {
        match self {
            Self::Unavailable => None,
            Self::Sample { voltage_mv, .. } => Some(voltage_mv),
        }
    }

    #[inline]
    #[must_use]
    pub const fn current_ma(self) -> Option<i32> {
        match self {
            Self::Unavailable => None,
            Self::Sample { current_ma, .. } => current_ma,
        }
    }
}

/// Encodes a 16-bit big-endian TI `INA238` register write `[reg_addr, hi, lo]`.
#[inline]
#[must_use]
pub const fn encode_reg_write_be(reg: Ina238Reg, value: u16) -> [u8; 3] {
    let [hi, lo] = value.to_be_bytes();
    [reg.addr(), hi, lo]
}

/// Decodes a 16-bit big-endian TI `INA238` register read `[hi, lo]`.
#[inline]
#[must_use]
pub const fn decode_reg_u16_be(bytes: [u8; 2]) -> u16 {
    u16::from_be_bytes(bytes)
}

/// Verifies `MANUFACTURER_ID` (`0x5449`) and upper 12-bit `DEVICE_ID` (`0x238`).
#[inline]
#[must_use]
pub const fn is_valid_ina238_identity(manfid: u16, device_id: u16) -> bool {
    manfid == INA238_MANFID && ((device_id & INA238_DEVICE_ID_MASK) >> 4) == INA238_DIEID
}

/// Verifies that live `CONFIG`, `SHUNT_CAL`, and `ADCCONFIG` registers match the programmed
/// `ARK 12S PAB` calibration (detecting brown-out or power-cycle register resets).
#[inline]
#[must_use]
pub const fn is_expected_ark_12s_pab_config(config: u16, shunt_cal: u16, adc_config: u16) -> bool {
    config == ARK_12S_PAB_CONFIG
        && shunt_cal == ARK_12S_PAB_SHUNT_CAL
        && adc_config == ARK_12S_PAB_ADCCONFIG
}

/// Decodes signed 16-bit `VBUS` (`0x05`, `3.125 mV/LSB` = `25 / 8 mV`) into rounded millivolts,
/// clamping negative zero-rail noise to `0 mV`.
#[inline]
#[must_use]
pub const fn decode_vbus_mv(raw: i16) -> u32 {
    if raw <= 0 {
        return 0;
    }
    ((raw as u32) * 25 + 4) / 8
}

/// Decodes signed 16-bit `CURRENT` (`0x07`) for `ARK 12S PAB` (`CURRENT_LSB = 6.25 mA/LSB` =
/// `25 / 4 mA`) into signed milliamps with symmetric half-away-from-zero rounding.
#[inline]
#[must_use]
pub const fn decode_ark_12s_pab_current_ma(raw: i16) -> i32 {
    let scaled = (raw as i64) * 25;
    let rounded = if scaled >= 0 {
        (scaled + 2) / 4
    } else {
        (scaled - 2) / 4
    };
    rounded as i32
}

/// Converts raw `VBUS` (`0x05`) and `CURRENT` (`0x07`) registers from an `ARK 12S PAB` `INA238`
/// into a calibrated [`PowerTelemetry::Sample`].
#[inline]
#[must_use]
pub const fn decode_ark_12s_pab_sample(vbus_raw: i16, current_raw: i16) -> PowerTelemetry {
    PowerTelemetry::Sample {
        voltage_mv: decode_vbus_mv(vbus_raw),
        current_ma: Some(decode_ark_12s_pab_current_ma(current_raw)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // spec: wire-link / Companion-side `ARK 12S PAB` (`INA238`) power telemetry on trunk health and SITL
    #[test]
    fn ina238_register_addresses_identity_and_ark_12s_pab_calibration_oracles() {
        // Hand-derived TI INA238 register map (7 registers only; DIETEMP omitted).
        assert_eq!(ARK_12S_PAB_INA238_ADDR, 0x45);
        assert_eq!(Ina238Reg::Config.addr(), 0x00);
        assert_eq!(Ina238Reg::AdcConfig.addr(), 0x01);
        assert_eq!(Ina238Reg::ShuntCal.addr(), 0x02);
        assert_eq!(Ina238Reg::Vbus.addr(), 0x05);
        assert_eq!(Ina238Reg::Current.addr(), 0x07);
        assert_eq!(Ina238Reg::ManufacturerId.addr(), 0x3E);
        assert_eq!(Ina238Reg::DeviceId.addr(), 0x3F);

        // Hand-derived ARK 12S PAB calibration literals:
        // CONFIG = ADCRANGE(bit 4) = 0x0010; SHUNT_CAL = 4 * 819.2e6 * 0.00625 * 0.0001 = 2048 (0x0800);
        // ADCCONFIG = MODE(0xB<<12) | VBUSCT(4<<9) | VSHCT(5<<6) | AVG(1) = 0xB941.
        assert_eq!(ARK_12S_PAB_CONFIG, 0x0010);
        assert_eq!(ARK_12S_PAB_SHUNT_CAL, 0x0800);
        assert_eq!(ARK_12S_PAB_ADCCONFIG, 0xB941);
        assert_eq!(
            encode_reg_write_be(Ina238Reg::ShuntCal, ARK_12S_PAB_SHUNT_CAL),
            [0x02, 0x08, 0x00]
        );
        assert_eq!(
            encode_reg_write_be(Ina238Reg::AdcConfig, ARK_12S_PAB_ADCCONFIG),
            [0x01, 0xB9, 0x41]
        );
        assert_eq!(decode_reg_u16_be([0x54, 0x49]), 0x5449);

        // Identity accepts any 4-bit silicon revision on die 0x238 with TI MANFID 0x5449.
        assert!(is_valid_ina238_identity(0x5449, 0x2380));
        assert!(is_valid_ina238_identity(0x5449, 0x238F));
        assert!(!is_valid_ina238_identity(0x5448, 0x2380));
        assert!(!is_valid_ina238_identity(0x5449, 0x2260));
        assert!(!is_valid_ina238_identity(0x0000, 0x0000));

        // Config drift verification checks all three registers.
        assert!(is_expected_ark_12s_pab_config(0x0010, 2048, 0xB941));
        assert!(!is_expected_ark_12s_pab_config(0x0000, 2048, 0xB941));
        assert!(!is_expected_ark_12s_pab_config(0x0010, 0x1000, 0xB941));
        assert!(!is_expected_ark_12s_pab_config(0x0010, 2048, 0xFB68));
    }

    // spec: wire-link / Companion-side `ARK 12S PAB` (`INA238`) power telemetry on trunk health and SITL
    #[test]
    fn ina238_vbus_and_signed_current_literal_oracles() {
        // VBUS = raw * 3.125 mV (negative clamps to 0 mV):
        assert_eq!(decode_vbus_mv(i16::MIN), 0);
        assert_eq!(decode_vbus_mv(-1), 0);
        assert_eq!(decode_vbus_mv(0), 0);
        assert_eq!(decode_vbus_mv(1), 3); // 3.125 mV -> 3 mV
        assert_eq!(decode_vbus_mv(4), 13); // 12.5 mV -> 13 mV
        assert_eq!(decode_vbus_mv(3_552), 11_100); // 3S 11.100 V exact
        assert_eq!(decode_vbus_mv(16_128), 50_400); // 12S 50.400 V exact
        assert_eq!(decode_vbus_mv(24_000), 75_000); // 75.000 V max rated exact
        assert_eq!(decode_vbus_mv(i16::MAX), 102_397); // 32767 * 3.125 = 102396.875 mV

        // CURRENT = raw * 6.25 mA (symmetric half-away-from-zero):
        assert_eq!(decode_ark_12s_pab_current_ma(0), 0);
        assert_eq!(decode_ark_12s_pab_current_ma(1), 6); // +6.25 mA -> +6 mA
        assert_eq!(decode_ark_12s_pab_current_ma(-1), -6); // -6.25 mA -> -6 mA
        assert_eq!(decode_ark_12s_pab_current_ma(2), 13); // +12.5 mA -> +13 mA
        assert_eq!(decode_ark_12s_pab_current_ma(-2), -13); // -12.5 mA -> -13 mA
        assert_eq!(decode_ark_12s_pab_current_ma(160), 1_000); // +1.000 A exact
        assert_eq!(decode_ark_12s_pab_current_ma(16_000), 100_000); // +100.000 A exact
        assert_eq!(decode_ark_12s_pab_current_ma(-2_000), -12_500); // -12.500 A exact
        assert_eq!(decode_ark_12s_pab_current_ma(i16::MAX), 204_794); // +204793.75 mA
        assert_eq!(decode_ark_12s_pab_current_ma(i16::MIN), -204_800); // -204800.00 mA exact

        // PowerTelemetry accessors maintain strict availability/voltage agreement.
        assert!(!PowerTelemetry::Unavailable.is_available());
        assert_eq!(PowerTelemetry::Unavailable.voltage_mv(), None);
        assert_eq!(PowerTelemetry::Unavailable.current_ma(), None);

        let v_only = PowerTelemetry::Sample {
            voltage_mv: 11_100,
            current_ma: None,
        };
        assert!(v_only.is_available());
        assert_eq!(v_only.voltage_mv(), Some(11_100));
        assert_eq!(v_only.current_ma(), None);

        let full = decode_ark_12s_pab_sample(16_128, -2_000);
        assert_eq!(
            full,
            PowerTelemetry::Sample {
                voltage_mv: 50_400,
                current_ma: Some(-12_500),
            }
        );
        assert!(full.is_available());
        assert_eq!(full.voltage_mv(), Some(50_400));
        assert_eq!(full.current_ma(), Some(-12_500));
    }
}
