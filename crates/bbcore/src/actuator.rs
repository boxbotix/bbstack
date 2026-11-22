// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]` actuator pulse-width and timer compare-duty mapper.
//!
//! Converts normalized actuator commands into microsecond pulse widths and
//! hardware timer compare counts while enforcing a hard disarmed-safe
//! interlock and rejecting non-finite (`NaN`, `±Inf`) setpoints.

/// Hardware PWM output channel count on the primary Phase 1 target (`ARK FPV` Ch 1–9).
pub const ACTUATOR_CHANNELS: usize = 9;

/// Default hardware timer PWM refresh rate (`400 Hz`).
pub const DEFAULT_PWM_HZ: u32 = 400;

/// Default hardware timer PWM period in microseconds (`1_000_000 / 400 = 2_500 us`).
pub const DEFAULT_PERIOD_US: u16 = 2_500;

/// Sub-idle disarmed pulse width (`us`) for unipolar PWM ESCs.
pub const DEFAULT_DISARMED_MOTOR_US: u16 = 900;

/// Standard minimum active PWM pulse width (`us`).
pub const DEFAULT_MIN_PULSE_US: u16 = 1_000;

/// Standard neutral/center PWM pulse width (`us`) for servos and reversible ESCs.
pub const DEFAULT_CENTER_PULSE_US: u16 = 1_500;

/// Standard maximum active PWM pulse width (`us`).
pub const DEFAULT_MAX_PULSE_US: u16 = 2_000;

/// Polarity, travel limits, and disarmed-safe pulse configuration for one PWM output channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChannelProfile {
    /// Unipolar motor throttle channel mapping `[0.0, 1.0] -> [min_us, max_us]`.
    UnipolarMotor {
        disarmed_us: u16,
        min_us: u16,
        max_us: u16,
    },
    /// Bipolar surface/servo/reversible-thruster channel mapping `[-1.0, 1.0] -> [min_us, max_us]`
    /// around `center_us`.
    BipolarServo {
        disarmed_us: u16,
        min_us: u16,
        center_us: u16,
        max_us: u16,
    },
    /// Explicit zero-pulse channel (`0 us` / `0%` compare duty in all states).
    ZeroOutput,
}

impl ChannelProfile {
    /// Default unipolar motor ESC profile (`900 us` disarmed, `1_000..=2_000 us` armed).
    #[must_use]
    pub const fn unipolar_motor_default() -> Self {
        Self::UnipolarMotor {
            disarmed_us: DEFAULT_DISARMED_MOTOR_US,
            min_us: DEFAULT_MIN_PULSE_US,
            max_us: DEFAULT_MAX_PULSE_US,
        }
    }

    /// Default bipolar servo / reversible surface thruster profile (`1_500 us` neutral/disarmed,
    /// `1_000..=2_000 us` armed).
    #[must_use]
    pub const fn bipolar_servo_default() -> Self {
        Self::BipolarServo {
            disarmed_us: DEFAULT_CENTER_PULSE_US,
            min_us: DEFAULT_MIN_PULSE_US,
            center_us: DEFAULT_CENTER_PULSE_US,
            max_us: DEFAULT_MAX_PULSE_US,
        }
    }

    /// Safe pulse width (`us`) emitted whenever `armed == false` or the input is non-finite.
    #[must_use]
    pub const fn disarmed_us(self) -> u16 {
        match self {
            Self::UnipolarMotor { disarmed_us, .. } | Self::BipolarServo { disarmed_us, .. } => {
                disarmed_us
            }
            Self::ZeroOutput => 0,
        }
    }
}

/// Maps a single normalized channel command into a microsecond pulse width.
///
/// Whenever `!armed` or `!cmd_norm.is_finite()`, the command magnitude is ignored and
/// [`ChannelProfile::disarmed_us`] is returned.
#[must_use]
pub fn pulse_width_us(profile: ChannelProfile, armed: bool, cmd_norm: f32) -> u16 {
    if !armed || !cmd_norm.is_finite() {
        return profile.disarmed_us();
    }

    match profile {
        ChannelProfile::ZeroOutput => 0,
        ChannelProfile::UnipolarMotor { min_us, max_us, .. } => {
            let (lo, hi) = ordered_bounds(min_us, max_us);
            let span = hi - lo;
            let u = cmd_norm.clamp(0.0, 1.0);
            let offset = ((u * f32::from(span)) + 0.5) as u16;
            lo + offset
        }
        ChannelProfile::BipolarServo {
            min_us,
            center_us,
            max_us,
            ..
        } => {
            let (lo, hi) = ordered_bounds(min_us, max_us);
            let center = center_us.clamp(lo, hi);
            let b = cmd_norm.clamp(-1.0, 1.0);
            if b >= 0.0 {
                let span_pos = hi - center;
                let offset = ((b * f32::from(span_pos)) + 0.5) as u16;
                center + offset
            } else {
                let span_neg = center - lo;
                let offset = (((-b) * f32::from(span_neg)) + 0.5) as u16;
                center - offset
            }
        }
    }
}

/// Converts a microsecond pulse width into hardware timer compare ticks saturated to `[0, max_duty]`.
///
/// Returns `0` whenever `pulse_us == 0`, `period_us == 0`, or `max_duty == 0`.
#[must_use]
pub const fn pulse_us_to_duty(pulse_us: u16, period_us: u16, max_duty: u32) -> u32 {
    if pulse_us == 0 || period_us == 0 || max_duty == 0 {
        return 0;
    }
    let num = (pulse_us as u64) * (max_duty as u64) + (period_us as u64) / 2;
    let ticks = num / (period_us as u64);
    if ticks >= max_duty as u64 {
        max_duty
    } else {
        ticks as u32
    }
}

/// Maps a single normalized channel command directly to hardware timer compare ticks.
#[must_use]
pub fn channel_duty(
    profile: ChannelProfile,
    armed: bool,
    cmd_norm: f32,
    period_us: u16,
    max_duty: u32,
) -> u32 {
    let pulse_us = pulse_width_us(profile, armed, cmd_norm);
    pulse_us_to_duty(pulse_us, period_us, max_duty)
}

/// 9-channel actuator bank configuration shared between `bbcore` and `bbpilot` BSPs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActuatorConfig {
    pub period_us: u16,
    pub profiles: [ChannelProfile; ACTUATOR_CHANNELS],
}

impl ActuatorConfig {
    /// Default 9-channel `ARK FPV` `400 Hz` (`2_500 us`) bank with unipolar motor profiles
    /// (`900 us` disarmed, `1_000..=2_000 us` armed).
    #[must_use]
    pub const fn ark_fpv_default() -> Self {
        Self {
            period_us: DEFAULT_PERIOD_US,
            profiles: [ChannelProfile::unipolar_motor_default(); ACTUATOR_CHANNELS],
        }
    }

    /// Computes microsecond pulse widths across all 9 channels.
    #[must_use]
    pub fn map_pulses_us(
        &self,
        armed: bool,
        cmds_norm: &[f32; ACTUATOR_CHANNELS],
    ) -> [u16; ACTUATOR_CHANNELS] {
        let mut out = [0u16; ACTUATOR_CHANNELS];
        let mut i = 0;
        while i < ACTUATOR_CHANNELS {
            out[i] = pulse_width_us(self.profiles[i], armed, cmds_norm[i]);
            i += 1;
        }
        out
    }

    /// Computes hardware timer compare duties across all 9 channels.
    #[must_use]
    pub fn map_duties(
        &self,
        armed: bool,
        cmds_norm: &[f32; ACTUATOR_CHANNELS],
        max_duties: &[u32; ACTUATOR_CHANNELS],
    ) -> [u32; ACTUATOR_CHANNELS] {
        let mut out = [0u32; ACTUATOR_CHANNELS];
        let mut i = 0;
        while i < ACTUATOR_CHANNELS {
            out[i] = channel_duty(
                self.profiles[i],
                armed,
                cmds_norm[i],
                self.period_us,
                max_duties[i],
            );
            i += 1;
        }
        out
    }

    /// Computes disarmed-safe compare duties across all 9 channels for MCU boot initialization.
    #[must_use]
    pub fn disarmed_duties(
        &self,
        max_duties: &[u32; ACTUATOR_CHANNELS],
    ) -> [u32; ACTUATOR_CHANNELS] {
        self.map_duties(false, &[0.0; ACTUATOR_CHANNELS], max_duties)
    }
}

impl Default for ActuatorConfig {
    fn default() -> Self {
        Self::ark_fpv_default()
    }
}

#[inline]
const fn ordered_bounds(a: u16, b: u16) -> (u16, u16) {
    if a <= b { (a, b) } else { (b, a) }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Independent `f64` reference oracle for normalized-to-microsecond mapping and duty conversion.
    fn oracle_pulse_and_duty(
        profile: ChannelProfile,
        armed: bool,
        cmd: f32,
        period_us: u16,
        max_duty: u32,
    ) -> (u16, u32) {
        let pulse = if !armed || cmd.is_nan() || cmd.is_infinite() {
            match profile {
                ChannelProfile::UnipolarMotor { disarmed_us, .. } => disarmed_us,
                ChannelProfile::BipolarServo { disarmed_us, .. } => disarmed_us,
                ChannelProfile::ZeroOutput => 0,
            }
        } else {
            match profile {
                ChannelProfile::ZeroOutput => 0,
                ChannelProfile::UnipolarMotor { min_us, max_us, .. } => {
                    let lo = f64::from(min_us.min(max_us));
                    let hi = f64::from(min_us.max(max_us));
                    let clamped = f64::from(cmd).clamp(0.0, 1.0);
                    (lo + (clamped * (hi - lo)).round()) as u16
                }
                ChannelProfile::BipolarServo {
                    min_us,
                    center_us,
                    max_us,
                    ..
                } => {
                    let lo = f64::from(min_us.min(max_us));
                    let hi = f64::from(min_us.max(max_us));
                    let center = f64::from(center_us).clamp(lo, hi);
                    let clamped = f64::from(cmd).clamp(-1.0, 1.0);
                    if clamped >= 0.0 {
                        (center + (clamped * (hi - center)).round()) as u16
                    } else {
                        (center - ((-clamped) * (center - lo)).round()) as u16
                    }
                }
            }
        };

        let duty = if pulse == 0 || period_us == 0 || max_duty == 0 {
            0
        } else if pulse >= period_us {
            max_duty
        } else {
            let exact = (f64::from(pulse) * f64::from(max_duty)) / f64::from(period_us);
            (exact.round() as u64).min(u64::from(max_duty)) as u32
        };

        (pulse, duty)
    }

    // spec: openspec/specs/actuator-pwm/spec.md#Requirement: Pure `#![no_std]` actuator pulse-width and timer duty mapping
    #[test]
    fn unipolar_motor_maps_linearly_and_clamps_against_f64_oracle() {
        let profile = ChannelProfile::unipolar_motor_default();
        // 32-bit TIM5 @ 240 MHz / 400 Hz -> 600_000 max_duty; 16-bit TIM8/TIM4 -> 60_000 max_duty.
        for max_duty in [600_000_u32, 60_000_u32] {
            for (cmd, expected_us) in [
                (-1.0_f32, 1_000_u16),
                (-0.25, 1_000),
                (-0.0, 1_000),
                (0.0, 1_000),
                (0.25, 1_250),
                (0.3336, 1_334),
                (0.5, 1_500),
                (0.6664, 1_666),
                (0.75, 1_750),
                (1.0, 2_000),
                (1.5, 2_000),
            ] {
                let (oracle_us, oracle_duty) =
                    oracle_pulse_and_duty(profile, true, cmd, DEFAULT_PERIOD_US, max_duty);
                assert_eq!(oracle_us, expected_us);
                assert_eq!(pulse_width_us(profile, true, cmd), oracle_us);
                assert_eq!(
                    channel_duty(profile, true, cmd, DEFAULT_PERIOD_US, max_duty),
                    oracle_duty
                );
            }
        }
    }

    // spec: openspec/specs/actuator-pwm/spec.md#Requirement: Pure `#![no_std]` actuator pulse-width and timer duty mapping
    #[test]
    fn bipolar_servo_maps_symmetrically_and_asymmetric_profiles_clamp_safely() {
        let sym = ChannelProfile::bipolar_servo_default();
        for (cmd, expected_us) in [
            (-2.0_f32, 1_000_u16),
            (-1.0, 1_000),
            (-0.5, 1_250),
            (-0.0, 1_500),
            (0.0, 1_500),
            (0.5, 1_750),
            (1.0, 2_000),
            (2.0, 2_000),
        ] {
            let (oracle_us, oracle_duty) =
                oracle_pulse_and_duty(sym, true, cmd, DEFAULT_PERIOD_US, 60_000);
            assert_eq!(oracle_us, expected_us);
            assert_eq!(pulse_width_us(sym, true, cmd), oracle_us);
            assert_eq!(
                channel_duty(sym, true, cmd, DEFAULT_PERIOD_US, 60_000),
                oracle_duty
            );
        }

        // Asymmetric trim + reversed min/max bounds must never panic and must match the oracle.
        let asym = ChannelProfile::BipolarServo {
            disarmed_us: 1_450,
            min_us: 1_900,
            center_us: 1_400,
            max_us: 1_100,
        };
        for cmd in [-1.5_f32, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5] {
            let (oracle_us, oracle_duty) =
                oracle_pulse_and_duty(asym, true, cmd, DEFAULT_PERIOD_US, 60_000);
            assert_eq!(pulse_width_us(asym, true, cmd), oracle_us);
            assert_eq!(
                channel_duty(asym, true, cmd, DEFAULT_PERIOD_US, 60_000),
                oracle_duty
            );
        }
    }

    // spec: openspec/specs/actuator-pwm/spec.md#Requirement: Hard disarmed-safe interlock and non-finite setpoint rejection
    #[test]
    fn disarmed_interlock_and_non_finite_inputs_emit_disarmed_pulse() {
        let motor = ChannelProfile::unipolar_motor_default();
        let servo = ChannelProfile::bipolar_servo_default();
        let zero = ChannelProfile::ZeroOutput;

        // Disarmed state overrides full-scale commands across all profiles.
        for cmd in [
            -1.0_f32,
            0.0,
            0.5,
            1.0,
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
        ] {
            assert_eq!(pulse_width_us(motor, false, cmd), 900);
            assert_eq!(
                channel_duty(motor, false, cmd, DEFAULT_PERIOD_US, 600_000),
                216_000
            );
            assert_eq!(pulse_width_us(servo, false, cmd), 1_500);
            assert_eq!(
                channel_duty(servo, false, cmd, DEFAULT_PERIOD_US, 60_000),
                36_000
            );
            assert_eq!(pulse_width_us(zero, false, cmd), 0);
            assert_eq!(channel_duty(zero, false, cmd, DEFAULT_PERIOD_US, 60_000), 0);
        }

        // Non-finite inputs while armed MUST fall back to disarmed_us rather than saturating high.
        for non_finite in [
            f32::NAN,
            f32::from_bits(0x7fc0_0001),
            f32::INFINITY,
            f32::NEG_INFINITY,
        ] {
            assert_eq!(pulse_width_us(motor, true, non_finite), 900);
            assert_eq!(
                channel_duty(motor, true, non_finite, DEFAULT_PERIOD_US, 600_000),
                216_000
            );
            assert_eq!(pulse_width_us(servo, true, non_finite), 1_500);
            assert_eq!(
                channel_duty(servo, true, non_finite, DEFAULT_PERIOD_US, 60_000),
                36_000
            );
            assert_eq!(pulse_width_us(zero, true, non_finite), 0);
        }
    }

    // spec: openspec/specs/actuator-pwm/spec.md#Requirement: Hard disarmed-safe interlock and non-finite setpoint rejection
    // spec: openspec/specs/actuator-pwm/spec.md#Requirement: Pure `#![no_std]` actuator pulse-width and timer duty mapping
    #[test]
    fn duty_conversion_guards_zero_divisors_saturation_and_ark_fpv_bank() {
        assert_eq!(pulse_us_to_duty(0, 2_500, 60_000), 0);
        assert_eq!(pulse_us_to_duty(1_500, 0, 60_000), 0);
        assert_eq!(pulse_us_to_duty(1_500, 2_500, 0), 0);
        assert_eq!(pulse_us_to_duty(2_500, 2_500, 60_000), 60_000);
        assert_eq!(pulse_us_to_duty(3_000, 2_500, 60_000), 60_000);
        assert_eq!(pulse_us_to_duty(3_000, 2_500, u32::MAX), u32::MAX);
        assert_eq!(pulse_us_to_duty(2_499, 2_500, u32::MAX), 4_293_249_308);

        let mut cfg = ActuatorConfig::ark_fpv_default();
        cfg.profiles[8] = ChannelProfile::bipolar_servo_default();
        let max_duties = [
            600_000, 600_000, 600_000, 600_000, // TIM5 Ch 1-4 (32-bit @ 240 MHz)
            60_000, 60_000, 60_000, 60_000, // TIM8 Ch 5-8 (16-bit @ 240 MHz / 10)
            60_000, // TIM4 Ch 9 (16-bit @ 240 MHz / 10)
        ];

        let disarmed = cfg.disarmed_duties(&max_duties);
        assert_eq!(
            disarmed,
            [
                216_000, 216_000, 216_000, 216_000, 21_600, 21_600, 21_600, 21_600, 36_000
            ]
        );

        let cmds = [0.0, 0.25, 0.5, 1.0, 0.0, 0.5, 1.0, f32::NAN, -0.5];
        assert_eq!(
            cfg.map_pulses_us(true, &cmds),
            [1_000, 1_250, 1_500, 2_000, 1_000, 1_500, 2_000, 900, 1_250]
        );
        assert_eq!(
            cfg.map_duties(true, &cmds, &max_duties),
            [
                240_000, 300_000, 360_000, 480_000, 24_000, 36_000, 48_000, 21_600, 30_000
            ]
        );
        assert_eq!(cfg.map_duties(false, &cmds, &max_duties), disarmed);
    }
}
