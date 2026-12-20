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
}
