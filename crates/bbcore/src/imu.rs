// SPDX-License-Identifier: Apache-2.0 OR MIT
//
// Provenance: Clean-room Rust port of `ROTATION_ROLL_180_YAW_270` derived from Tier-1 permissive
// PX4-Autopilot (BSD-3-Clause).
// Upstream Repository: PX4/PX4-Autopilot
// Upstream Path: src/lib/conversion/rotation.h
// Upstream Commit: 3d743529c52fed29cb0ab46644d10338647d2c0f
//
// Copyright (C) 2013-2021 PX4 Development Team. All rights reserved.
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

//! Pure `#![no_std]` inertial SI sample types, right-handed FRD board-frame rotation math, and
//! deterministic wire-telemetry freshness tracking.
//!
//! Chip register maps, SPI codecs, and bus probe sessions live in `bbdrv::imu`.

/// Standard gravity in `m/s^2` (`PX4 CONSTANTS_ONE_G`).
pub const STANDARD_GRAVITY_M_S2: f32 = 9.806_65;

/// Continuous quiet IMU dwell duration (`500 ms`) required by [`StationaryDetector`].
pub const STATIONARY_DWELL_US: u64 = 500_000;

/// Maximum permitted IMU sample age / inter-sample gap (`20 ms`) for [`StationaryDetector`].
pub const STATIONARY_IMU_MAX_AGE_US: u64 = 20_000;

/// Maximum per-axis gyroscope rate magnitude (`0.08 rad/s`) considered quiet by [`StationaryDetector`].
pub const STATIONARY_MAX_GYRO_RAD_S: f32 = 0.08;

/// Maximum permitted deviation (`±0.5 m/s^2`) of specific-force magnitude from `1 g`.
pub const STATIONARY_MAX_ACCEL_GRAVITY_ERR_M_S2: f32 = 0.5;

/// Maximum permitted per-axis peak-to-peak accelerometer spread (`0.5 m/s^2`) over the quiet dwell.
pub const STATIONARY_MAX_ACCEL_SPREAD_M_S2: f32 = 0.5;

/// Right-handed sensor-FRD to body-FRD board mounting rotation.
///
/// Sensor-native FLU axes (`+X` forward, `+Y` left, `+Z` up) first map into right-handed sensor
/// FRD via `(x_frd, y_frd, z_frd) = (x_chip, -y_chip, -z_chip)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoardRotation {
    /// Sensor FRD aligns directly with vehicle body FRD (`(x_chip, -y_chip, -z_chip)`).
    Identity,
    /// PX4 `ROTATION_ROLL_180_YAW_270` (`-R 14`): maps sensor FRD `(x, y, z)` to `(-y, -x, -z)`,
    /// yielding composite chip-FLU -> body-FRD `(+y_chip, -x_chip, +z_chip)` (`det = +1`).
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

impl ImuSample {
    /// Returns `true` iff all gyroscope, accelerometer, and die-temperature fields are finite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.gyro_rad_s.iter().all(|v| v.is_finite())
            && self.accel_m_s2.iter().all(|v| v.is_finite())
            && self.temp_c.is_finite()
    }
}

/// Pure `#![no_std]` state machine tracking the latest valid [`ImuSample`] timestamp and poll
/// outcome to compose [`bbwire::ImuTelemetry`] without substituting stationary placeholders before
/// the first sample or disguising cached readings as live after a missed poll.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ImuTelemetryTracker {
    last_valid: Option<(u64, ImuSample)>,
    latest_read_ok: bool,
}

impl ImuTelemetryTracker {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            last_valid: None,
            latest_read_ok: false,
        }
    }

    /// Records one inertial poll result at `now_mcu_us` and returns the current wire
    /// [`bbwire::ImuTelemetry`] observation.
    pub fn record_poll(
        &mut self,
        now_mcu_us: u64,
        poll: Option<ImuSample>,
    ) -> bbwire::ImuTelemetry {
        match poll {
            Some(sample) if sample.is_finite() => {
                self.last_valid = Some((now_mcu_us, sample));
                self.latest_read_ok = true;
            }
            _ => {
                self.latest_read_ok = false;
            }
        }
        self.snapshot()
    }

    /// Returns the current [`bbwire::ImuTelemetry`] observation without advancing poll state.
    #[must_use]
    pub const fn snapshot(&self) -> bbwire::ImuTelemetry {
        match self.last_valid {
            None => bbwire::ImuTelemetry::Unavailable,
            Some((sample_mcu_us, sample)) => bbwire::ImuTelemetry::Sample {
                sample_mcu_us,
                latest_read_ok: self.latest_read_ok,
                body_rates_rad_s: sample.gyro_rad_s,
                accel_body_m_s2: sample.accel_m_s2,
                temp_c: sample.temp_c,
            },
        }
    }
}

/// Pure `#![no_std]`, zero-`libm` IMU stillness proxy for network-arm stationary gating.
///
/// Fed every `1 kHz` `(now_mcu_us, Option<ImuSample>)` poll from `ImuSession` (or `SitlVehicle`).
/// Returns `true` only after `>= 500 ms` of continuous finite samples (`<= 20 ms` old, per-axis
/// gyro `<= 0.08 rad/s`, slope-agnostic specific-force magnitude within `±0.5 m/s^2` of `1 g`,
/// and per-axis acceleration peak-to-peak spread `<= 0.5 m/s^2`), resetting immediately on any
/// missed/non-finite sample, timestamp rollback, gap `> 20 ms`, or threshold exceedance.
///
/// Note: as an inertial proxy, smooth constant-velocity motion without rotation or vibration can
/// produce the same readings as rest.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StationaryDetector {
    last_valid_us: Option<u64>,
    quiet_since_us: Option<u64>,
    accel_min_m_s2: [f32; 3],
    accel_max_m_s2: [f32; 3],
}

impl StationaryDetector {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            last_valid_us: None,
            quiet_since_us: None,
            accel_min_m_s2: [0.0; 3],
            accel_max_m_s2: [0.0; 3],
        }
    }

    fn sample_within_quiet_bounds(sample: &ImuSample) -> bool {
        if !sample.is_finite() {
            return false;
        }
        if sample.gyro_rad_s[0].abs() > STATIONARY_MAX_GYRO_RAD_S
            || sample.gyro_rad_s[1].abs() > STATIONARY_MAX_GYRO_RAD_S
            || sample.gyro_rad_s[2].abs() > STATIONARY_MAX_GYRO_RAD_S
        {
            return false;
        }
        let ax = f64::from(sample.accel_m_s2[0]);
        let ay = f64::from(sample.accel_m_s2[1]);
        let az = f64::from(sample.accel_m_s2[2]);
        let norm_sq = ax * ax + ay * ay + az * az;
        let lo =
            f64::from(STANDARD_GRAVITY_M_S2) - f64::from(STATIONARY_MAX_ACCEL_GRAVITY_ERR_M_S2);
        let hi =
            f64::from(STANDARD_GRAVITY_M_S2) + f64::from(STATIONARY_MAX_ACCEL_GRAVITY_ERR_M_S2);
        norm_sq >= lo * lo && norm_sq <= hi * hi
    }

    /// Records one `1 kHz` inertial poll result at monotonic MCU timestamp `now_mcu_us`.
    pub fn record_poll(&mut self, now_mcu_us: u64, poll: Option<ImuSample>) {
        let Some(sample) = poll.filter(ImuSample::is_finite) else {
            self.last_valid_us = None;
            self.quiet_since_us = None;
            return;
        };

        if let Some(prev_us) = self.last_valid_us
            && (now_mcu_us < prev_us || now_mcu_us - prev_us > STATIONARY_IMU_MAX_AGE_US)
        {
            self.quiet_since_us = None;
        }
        self.last_valid_us = Some(now_mcu_us);

        if !Self::sample_within_quiet_bounds(&sample) {
            self.quiet_since_us = None;
            return;
        }

        if self.quiet_since_us.is_none() {
            self.quiet_since_us = Some(now_mcu_us);
            self.accel_min_m_s2 = sample.accel_m_s2;
            self.accel_max_m_s2 = sample.accel_m_s2;
            return;
        }

        let mut next_min = self.accel_min_m_s2;
        let mut next_max = self.accel_max_m_s2;
        for i in 0..3 {
            next_min[i] = next_min[i].min(sample.accel_m_s2[i]);
            next_max[i] = next_max[i].max(sample.accel_m_s2[i]);
            if f64::from(next_max[i]) - f64::from(next_min[i])
                > f64::from(STATIONARY_MAX_ACCEL_SPREAD_M_S2)
            {
                self.quiet_since_us = None;
                return;
            }
        }
        self.accel_min_m_s2 = next_min;
        self.accel_max_m_s2 = next_max;
    }

    /// Returns `true` iff the IMU has been continuously quiet for `>= 500 ms` and the latest valid
    /// sample is `<= 20 ms` old at `now_mcu_us` (failing closed on absent IMU or rollback).
    #[must_use]
    pub const fn is_stationary(&self, now_mcu_us: u64) -> bool {
        let (Some(last_us), Some(since_us)) = (self.last_valid_us, self.quiet_since_us) else {
            return false;
        };
        let (Some(age_us), Some(dwell_us)) = (
            now_mcu_us.checked_sub(last_us),
            now_mcu_us.checked_sub(since_us),
        ) else {
            return false;
        };
        age_us <= STATIONARY_IMU_MAX_AGE_US && dwell_us >= STATIONARY_DWELL_US
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // spec: openspec/specs/imu-spi/spec.md#Requirement: Pure `#![no_std]` `IIM-42653` and `LSM6DSV32X` register codecs, 14-byte burst parsers, and FRD board rotation
    #[test]
    fn board_rotation_maps_chip_flu_to_right_handed_body_frd() {
        assert_eq!(
            BoardRotation::Identity.chip_flu_to_body_frd([1.0, 2.0, 3.0]),
            [1.0, -2.0, -3.0]
        );
        assert_eq!(
            BoardRotation::Roll180Yaw270.chip_flu_to_body_frd([1.0, 2.0, 3.0]),
            [2.0, -1.0, 3.0]
        );
        assert_eq!(
            BoardRotation::Roll180Yaw270.chip_flu_to_body_frd([0.0, 0.0, -STANDARD_GRAVITY_M_S2]),
            [0.0, 0.0, -STANDARD_GRAVITY_M_S2]
        );
    }

    // spec: wire-link / Explicit IMU measurement availability, sample age, and fault count in McuTelemetry
    #[test]
    fn imu_telemetry_tracker_preserves_unavailability_and_rejects_non_finite_samples() {
        let mut tracker = ImuTelemetryTracker::new();
        assert_eq!(tracker.snapshot(), bbwire::ImuTelemetry::Unavailable);
        assert_eq!(
            tracker.record_poll(1_000, None),
            bbwire::ImuTelemetry::Unavailable
        );

        let sample = ImuSample {
            gyro_rad_s: [0.1, -0.2, 0.3],
            accel_m_s2: [0.0, 0.0, -STANDARD_GRAVITY_M_S2],
            temp_c: 27.5,
        };
        assert_eq!(
            tracker.record_poll(2_000, Some(sample)),
            bbwire::ImuTelemetry::Sample {
                sample_mcu_us: 2_000,
                latest_read_ok: true,
                body_rates_rad_s: sample.gyro_rad_s,
                accel_body_m_s2: sample.accel_m_s2,
                temp_c: sample.temp_c,
            }
        );

        let mut bad = sample;
        bad.accel_m_s2[1] = f32::NAN;
        assert_eq!(
            tracker.record_poll(3_000, Some(bad)),
            bbwire::ImuTelemetry::Sample {
                sample_mcu_us: 2_000,
                latest_read_ok: false,
                body_rates_rad_s: sample.gyro_rad_s,
                accel_body_m_s2: sample.accel_m_s2,
                temp_c: sample.temp_c,
            }
        );
    }

    fn quiet_level_sample() -> ImuSample {
        ImuSample {
            gyro_rad_s: [0.0, 0.0, 0.0],
            accel_m_s2: [0.0, 0.0, -STANDARD_GRAVITY_M_S2],
            temp_c: 25.0,
        }
    }

    fn feed_quiet_dwell(det: &mut StationaryDetector, start_us: u64, sample: ImuSample) -> u64 {
        let mut t = start_us;
        for _ in 0..=500 {
            det.record_poll(t, Some(sample));
            if t == start_us + 499_000 {
                assert!(!det.is_stationary(start_us + 499_999));
            }
            t += 1_000;
        }
        start_us + 500_000
    }

    // spec: crsf-mux / MCU-side IMU stationary proxy for network arming
    #[test]
    fn stationary_detector_enforces_exact_dwell_age_gyro_gravity_slope_spread_and_fault_resets() {
        // 1. Absent IMU always fails closed.
        let mut det = StationaryDetector::new();
        assert!(!det.is_stationary(0));
        assert!(!det.is_stationary(1_000_000));
        det.record_poll(1_000, None);
        assert!(!det.is_stationary(1_000));

        // 2. Exact 499_999 vs 500_000 us dwell and 20_000 vs 20_001 us age boundaries, plus rollback.
        let ready_us = feed_quiet_dwell(&mut det, 100_000, quiet_level_sample());
        assert_eq!(ready_us, 600_000);
        assert!(det.is_stationary(600_000));
        assert!(det.is_stationary(620_000));
        assert!(!det.is_stationary(620_001));
        assert!(!det.is_stationary(599_999)); // query rollback

        // 3. Inter-sample gap > 20_000 us resets dwell even when sample is quiet.
        let mut gap_det = StationaryDetector::new();
        let ready_us = feed_quiet_dwell(&mut gap_det, 100_000, quiet_level_sample());
        // Exact 20_000 us gap preserves dwell.
        gap_det.record_poll(ready_us + 20_000, Some(quiet_level_sample()));
        assert!(gap_det.is_stationary(ready_us + 20_000));
        // 20_001 us gap resets dwell.
        gap_det.record_poll(ready_us + 40_001, Some(quiet_level_sample()));
        assert!(!gap_det.is_stationary(ready_us + 40_001));

        // 4. Same-timestamp poll preserves dwell; timestamp rollback during record_poll resets dwell.
        let mut rb_det = StationaryDetector::new();
        let ready_us = feed_quiet_dwell(&mut rb_det, 100_000, quiet_level_sample());
        rb_det.record_poll(ready_us, Some(quiet_level_sample()));
        assert!(rb_det.is_stationary(ready_us));
        rb_det.record_poll(ready_us - 1, Some(quiet_level_sample()));
        assert!(!rb_det.is_stationary(ready_us - 1));

        // 5. Gyro boundary: ±0.08 rad/s accepted on each axis; ±0.081 rad/s resets dwell.
        for axis in 0..3 {
            for sign in [-1.0f32, 1.0f32] {
                let mut g_ok = quiet_level_sample();
                g_ok.gyro_rad_s[axis] = sign * 0.08;
                let mut d = StationaryDetector::new();
                let t = feed_quiet_dwell(&mut d, 10_000, g_ok);
                assert!(d.is_stationary(t), "axis {axis} sign {sign} at 0.08 rad/s");

                let mut g_bad = quiet_level_sample();
                g_bad.gyro_rad_s[axis] = sign * 0.081;
                d.record_poll(t + 1_000, Some(g_bad));
                assert!(
                    !d.is_stationary(t + 1_000),
                    "axis {axis} sign {sign} at 0.081 rad/s"
                );
            }
        }

        // 6. Slope-agnostic gravity norm: 30 deg tilted rest on both X-Z and Y-Z has ||a|| == g and passes!
        //    g * sin(30°) = 4.903325, -g * cos(30°) = -8.492808.
        for tilted in [
            ImuSample {
                gyro_rad_s: [0.0, 0.0, 0.0],
                accel_m_s2: [4.903_325, 0.0, -8.492_808],
                temp_c: 25.0,
            },
            ImuSample {
                gyro_rad_s: [0.0, 0.0, 0.0],
                accel_m_s2: [0.0, 4.903_325, -8.492_808],
                temp_c: 25.0,
            },
        ] {
            let mut tilt_det = StationaryDetector::new();
            let t_tilt = feed_quiet_dwell(&mut tilt_det, 50_000, tilted);
            assert!(tilt_det.is_stationary(t_tilt));
        }

        // Gravity norm bounds: exact ±0.49 m/s^2 passes, freefall (0 g) and launch (> g + 0.5) fail.
        for (accel_z, expect_ok) in [
            (-(STANDARD_GRAVITY_M_S2 - 0.49), true),
            (-(STANDARD_GRAVITY_M_S2 + 0.49), true),
            (-(STANDARD_GRAVITY_M_S2 - 0.51), false),
            (-(STANDARD_GRAVITY_M_S2 + 0.51), false),
            (0.0, false),
            (-15.0, false),
        ] {
            let s = ImuSample {
                gyro_rad_s: [0.0; 3],
                accel_m_s2: [0.0, 0.0, accel_z],
                temp_c: 25.0,
            };
            let mut d = StationaryDetector::new();
            let mut t = 10_000;
            for _ in 0..=500 {
                d.record_poll(t, Some(s));
                t += 1_000;
            }
            assert_eq!(
                d.is_stationary(510_000),
                expect_ok,
                "accel_z={accel_z} expected {expect_ok}"
            );
        }

        // 7. Vibration / slow tilt exceeding 0.5 m/s^2 per-axis spread resets dwell even while
        //    every individual sample stays at ||a|| == g and |gyro| == 0.
        //    At 0°: [0.0, 0.0, -9.80665]; at ~3.1°: [0.53, 0.0, -9.79232] -> norm == g, dx = 0.53 > 0.5.
        let mut vib_det = StationaryDetector::new();
        let t_ready = feed_quiet_dwell(&mut vib_det, 10_000, quiet_level_sample());
        assert!(vib_det.is_stationary(t_ready));
        // Exact inclusive spread boundary (0.5 m/s^2 on X, norm == g: sqrt(9.80665^2 - 0.5^2) = 9.793895): stays stationary.
        let exact_shift = ImuSample {
            gyro_rad_s: [0.0; 3],
            accel_m_s2: [0.5, 0.0, -9.793_895],
            temp_c: 25.0,
        };
        vib_det.record_poll(t_ready + 1_000, Some(exact_shift));
        assert!(vib_det.is_stationary(t_ready + 1_000));
        // Exceeding spread (0.51 m/s^2 on X, norm == g: sqrt(9.80665^2 - 0.51^2) = 9.79338): resets!
        let big_shift = ImuSample {
            gyro_rad_s: [0.0; 3],
            accel_m_s2: [0.51, 0.0, -9.793_38],
            temp_c: 25.0,
        };
        vib_det.record_poll(t_ready + 2_000, Some(big_shift));
        assert!(!vib_det.is_stationary(t_ready + 2_000));

        // 8. None poll or non-finite sample (NaN/Inf in gyro, accel, or temp) resets immediately.
        for bad_poll in [
            None,
            Some(ImuSample {
                gyro_rad_s: [f32::NAN, 0.0, 0.0],
                ..quiet_level_sample()
            }),
            Some(ImuSample {
                accel_m_s2: [0.0, f32::INFINITY, -STANDARD_GRAVITY_M_S2],
                ..quiet_level_sample()
            }),
            Some(ImuSample {
                temp_c: f32::NEG_INFINITY,
                ..quiet_level_sample()
            }),
        ] {
            let mut d = StationaryDetector::new();
            let t = feed_quiet_dwell(&mut d, 10_000, quiet_level_sample());
            assert!(d.is_stationary(t));
            d.record_poll(t + 1_000, bad_poll);
            assert!(!d.is_stationary(t + 1_000));
        }
    }
}
