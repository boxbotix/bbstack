// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]` actuator pulse-width and hardware timer compare-duty mapping.
//!
//! Converts normalized actuator commands into microsecond pulse widths and
//! hardware timer compare counts while enforcing a hard disarmed-safe
//! interlock and rejecting non-finite (`NaN`, `±Inf`) setpoints.

/// Fixed PWM actuator bank capacity shared across `bbcore`, `bbsim`, and board drivers.
pub const ACTUATOR_CHANNELS: usize = 9;

/// Default hardware timer PWM refresh rate (`400 Hz`).
pub const DEFAULT_PWM_HZ: u32 = 400;

/// Default hardware timer PWM period in microseconds (`1_000_000 / 400 = 2_500 us`).
pub const DEFAULT_PERIOD_US: u16 = 2_500;

/// Surface servo and reversible-thruster PWM refresh rate (`50 Hz`).
pub const SURFACE_PWM_HZ: u32 = 50;

/// Surface servo and reversible-thruster PWM period in microseconds (`1_000_000 / 50 = 20_000 us`).
pub const SURFACE_PERIOD_US: u16 = 20_000;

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

/// Maps a single normalized channel command into a microsecond pulse width using exact
/// double-precision (`f64`) half-away-from-zero rounding on the exact `f32` value.
///
/// Using `f64` for `(cmd * span) + 0.5` avoids double-rounding near half-microsecond boundaries
/// (e.g. `f32::from_bits(0x3b23d70a) ≈ 0.00249999994 * 1_000 = 2.499999944 us -> 1_002 us`,
/// never prematurely rounded to `2.5` in `f32` and then to `1_003 us`).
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
            let u = f64::from(cmd_norm.clamp(0.0, 1.0));
            let offset = ((u * f64::from(span)) + 0.5) as u16;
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
            let b = f64::from(cmd_norm.clamp(-1.0, 1.0));
            if b >= 0.0 {
                let span_pos = hi - center;
                let offset = ((b * f64::from(span_pos)) + 0.5) as u16;
                center + offset
            } else {
                let span_neg = center - lo;
                let offset = (((-b) * f64::from(span_neg)) + 0.5) as u16;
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

/// Fixed-capacity actuator bank configuration shared across `bbcore`, `bbsim`, and board drivers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActuatorConfig {
    pub period_us: u16,
    pub profiles: [ChannelProfile; ACTUATOR_CHANNELS],
}

impl ActuatorConfig {
    /// Universal pre-parameter safe 9-channel bank emitting `0 us` (`0` compare ticks, constant
    /// LOW) on every channel regardless of `armed` state until vehicle parameters load.
    #[must_use]
    pub const fn all_zero_safe() -> Self {
        Self {
            period_us: DEFAULT_PERIOD_US,
            profiles: [ChannelProfile::ZeroOutput; ACTUATOR_CHANNELS],
        }
    }

    /// Default `400 Hz` (`2_500 us`) actuator bank with unipolar motor profiles
    /// (`900 us` disarmed, `1_000..=2_000 us` armed) across all slots.
    #[must_use]
    pub const fn unipolar_default() -> Self {
        Self {
            period_us: DEFAULT_PERIOD_US,
            profiles: [ChannelProfile::unipolar_motor_default(); ACTUATOR_CHANNELS],
        }
    }

    /// Target hardware timer frequency in `Hz` derived from `self.period_us` (`1_000_000 / period_us`),
    /// falling back to [`DEFAULT_PWM_HZ`] when `period_us == 0` and clamping to `>= 1 Hz`.
    #[must_use]
    pub const fn pwm_hz(&self) -> u32 {
        if self.period_us == 0 {
            DEFAULT_PWM_HZ
        } else {
            let hz = 1_000_000_u32 / (self.period_us as u32);
            if hz == 0 { 1 } else { hz }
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
        Self::unipolar_default()
    }
}

#[inline]
const fn ordered_bounds(a: u16, b: u16) -> (u16, u16) {
    if a <= b { (a, b) } else { (b, a) }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Independent integer rational oracle (zero floating-point arithmetic after decoding the exact
    /// IEEE-754 `f32` sign/exponent/mantissa, handling all subnormal `shift == 149` and tiny normal
    /// `shift >= 64` exponents without shift overflow) verifying exact half-away-from-zero rounding.
    fn exact_rational_pulse_us(profile: ChannelProfile, armed: bool, cmd: f32) -> u16 {
        let bits = cmd.to_bits();
        let exp_bits = (bits >> 23) & 0xff;
        if !armed || exp_bits == 0xff {
            return match profile {
                ChannelProfile::UnipolarMotor { disarmed_us, .. } => disarmed_us,
                ChannelProfile::BipolarServo { disarmed_us, .. } => disarmed_us,
                ChannelProfile::ZeroOutput => 0,
            };
        }

        fn clamped_unit_rational(cmd: f32, allow_neg: bool) -> (bool, u128, u32) {
            if !allow_neg && cmd <= 0.0 {
                return (false, 0, 0);
            }
            if allow_neg && cmd <= -1.0 {
                return (true, 1, 0);
            }
            if cmd >= 1.0 {
                return (false, 1, 0);
            }
            if cmd == 0.0 {
                return (false, 0, 0);
            }
            let bits = cmd.to_bits();
            let neg = (bits >> 31) != 0;
            let exp = ((bits >> 23) & 0xff) as i32;
            let frac = bits & 0x007f_ffff;
            let (sig, shift) = if exp == 0 {
                (u128::from(frac), 149_u32)
            } else {
                // |cmd| < 1.0 implies exp <= 126, so 150 - exp is in 24..=149.
                (u128::from((1 << 23) | frac), (150 - exp) as u32)
            };
            (neg, sig, shift)
        }

        fn round_half_up_scaled(sig: u128, shift: u32, span: u16) -> u16 {
            if sig == 0 || span == 0 {
                return 0;
            }
            if shift == 0 {
                return span;
            }
            let prod = sig * u128::from(span);
            // `sig < 2^24` and `span <= 65_535 < 2^16`, so `prod < 2^40`.
            // Whenever `shift > 41`, `2^(shift - 1) >= 2^40 > prod`, so `prod / 2^shift < 0.5`
            // and exact half-away-from-zero rounding is identically `0` without shifting >= 128!
            if shift > 41 {
                return 0;
            }
            let half = 1_u128 << (shift - 1);
            ((prod + half) >> shift) as u16
        }

        match profile {
            ChannelProfile::ZeroOutput => 0,
            ChannelProfile::UnipolarMotor { min_us, max_us, .. } => {
                let lo = min_us.min(max_us);
                let hi = min_us.max(max_us);
                let (_, sig, shift) = clamped_unit_rational(cmd, false);
                lo + round_half_up_scaled(sig, shift, hi - lo)
            }
            ChannelProfile::BipolarServo {
                min_us,
                center_us,
                max_us,
                ..
            } => {
                let lo = min_us.min(max_us);
                let hi = min_us.max(max_us);
                let center = center_us.clamp(lo, hi);
                let (neg, sig, shift) = clamped_unit_rational(cmd, true);
                if !neg {
                    center + round_half_up_scaled(sig, shift, hi - center)
                } else {
                    center - round_half_up_scaled(sig, shift, center - lo)
                }
            }
        }
    }

    fn oracle_pulse_and_duty(
        profile: ChannelProfile,
        armed: bool,
        cmd: f32,
        period_us: u16,
        max_duty: u32,
    ) -> (u16, u32) {
        let pulse = exact_rational_pulse_us(profile, armed, cmd);
        let duty = if pulse == 0 || period_us == 0 || max_duty == 0 {
            0
        } else if pulse >= period_us {
            max_duty
        } else {
            let num = u128::from(pulse) * u128::from(max_duty) + u128::from(period_us) / 2;
            let ticks = num / u128::from(period_us);
            ticks.min(u128::from(max_duty)) as u32
        };
        (pulse, duty)
    }

    // spec: openspec/specs/actuator-pwm/spec.md#Requirement: Pure `#![no_std]` actuator pulse-width and timer duty mapping
    #[test]
    fn unipolar_motor_maps_linearly_subnormals_and_avoids_f32_half_microsecond_double_rounding() {
        let profile = ChannelProfile::unipolar_motor_default();

        // Subnormal (`0x0000_0001`), max subnormal (`0x007f_ffff`), and smallest positive normal
        // (`f32::MIN_POSITIVE = 0x0080_0000`) regression pins (Codex Low finding).
        let min_subnormal = f32::from_bits(1);
        let max_subnormal = f32::from_bits(0x007f_ffff);
        let min_normal = f32::MIN_POSITIVE;
        for tiny in [min_subnormal, max_subnormal, min_normal] {
            assert_eq!(exact_rational_pulse_us(profile, true, tiny), 1_000);
            assert_eq!(pulse_width_us(profile, true, tiny), 1_000);
        }

        // Half-microsecond ULP pair: `0x3b23d70a` (`0.00249999994412 < 0.0025`) -> `1_002 us`,
        // `0x3b23d70b` (`0.00250000017695 > 0.0025`) -> `1_003 us`.
        let below_half_us = f32::from_bits(0x3b23_d70a);
        let above_half_us = f32::from_bits(0x3b23_d70b);
        assert_eq!(exact_rational_pulse_us(profile, true, below_half_us), 1_002);
        assert_eq!(pulse_width_us(profile, true, below_half_us), 1_002);
        assert_eq!(exact_rational_pulse_us(profile, true, above_half_us), 1_003);
        assert_eq!(pulse_width_us(profile, true, above_half_us), 1_003);

        for max_duty in [600_000_u32, 60_000_u32] {
            for (cmd, expected_us) in [
                (-1.0_f32, 1_000_u16),
                (-0.25, 1_000),
                (-min_subnormal, 1_000),
                (-0.0, 1_000),
                (0.0, 1_000),
                (min_subnormal, 1_000),
                (min_normal, 1_000),
                (below_half_us, 1_002),
                (above_half_us, 1_003),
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
    fn bipolar_servo_maps_symmetrically_subnormals_and_asymmetric_profiles_clamp_safely() {
        let sym = ChannelProfile::bipolar_servo_default();
        let neg_subnormal = -f32::from_bits(1);
        let pos_subnormal = f32::from_bits(1);
        let neg_below_half = -f32::from_bits(0x3b23_d70a) * 2.0; // -2.499999944 us -> 1_498 us
        let neg_above_half = -f32::from_bits(0x3b23_d70b) * 2.0; // -2.500000176 us -> 1_497 us

        for (cmd, expected_us) in [
            (-2.0_f32, 1_000_u16),
            (-1.0, 1_000),
            (-0.5, 1_250),
            (neg_above_half, 1_497),
            (neg_below_half, 1_498),
            (neg_subnormal, 1_500),
            (-0.0, 1_500),
            (0.0, 1_500),
            (pos_subnormal, 1_500),
            (f32::MIN_POSITIVE, 1_500),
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

        let asym = ChannelProfile::BipolarServo {
            disarmed_us: 1_450,
            min_us: 1_900,
            center_us: 1_400,
            max_us: 1_100,
        };
        for cmd in [
            -1.5_f32,
            -1.0,
            -0.5,
            neg_subnormal,
            0.0,
            pos_subnormal,
            0.5,
            1.0,
            1.5,
        ] {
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
    fn duty_conversion_guards_zero_divisors_saturation_and_actuator_bank() {
        assert_eq!(pulse_us_to_duty(0, 2_500, 60_000), 0);
        assert_eq!(pulse_us_to_duty(1_500, 0, 60_000), 0);
        assert_eq!(pulse_us_to_duty(1_500, 2_500, 0), 0);
        assert_eq!(pulse_us_to_duty(2_500, 2_500, 60_000), 60_000);
        assert_eq!(pulse_us_to_duty(3_000, 2_500, 60_000), 60_000);
        assert_eq!(pulse_us_to_duty(3_000, 2_500, u32::MAX), u32::MAX);
        assert_eq!(pulse_us_to_duty(2_499, 2_500, u32::MAX), 4_293_249_308);

        let mut cfg = ActuatorConfig::unipolar_default();
        cfg.profiles[8] = ChannelProfile::bipolar_servo_default();
        let max_duties = [
            600_000, 600_000, 600_000, 600_000, // 32-bit timer bank (4 slots)
            60_000, 60_000, 60_000, 60_000, // 16-bit timer bank (4 slots)
            60_000, // auxiliary 16-bit timer slot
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

    // spec: actuator-pwm / Pre-parameter universal zero-pulse configuration and per-domain PWM rate selection
    #[test]
    fn all_zero_safe_and_pwm_hz_pin_zero_ticks_and_boundary_rates() {
        let safe = ActuatorConfig::all_zero_safe();
        assert_eq!(safe.period_us, DEFAULT_PERIOD_US);
        assert_eq!(safe.pwm_hz(), DEFAULT_PWM_HZ);
        assert_eq!(
            safe.profiles,
            [ChannelProfile::ZeroOutput; ACTUATOR_CHANNELS]
        );

        let max_duties = [
            600_000, 600_000, 600_000, 600_000, 60_000, 60_000, 60_000, 60_000, 60_000,
        ];
        assert_eq!(safe.disarmed_duties(&max_duties), [0; ACTUATOR_CHANNELS]);

        for armed in [false, true] {
            for cmds in [
                [-1.0_f32; ACTUATOR_CHANNELS],
                [0.0; ACTUATOR_CHANNELS],
                [1.0; ACTUATOR_CHANNELS],
                [f32::NAN; ACTUATOR_CHANNELS],
            ] {
                assert_eq!(safe.map_pulses_us(armed, &cmds), [0; ACTUATOR_CHANNELS]);
                assert_eq!(
                    safe.map_duties(armed, &cmds, &max_duties),
                    [0; ACTUATOR_CHANNELS]
                );
            }
        }

        let zero_period = ActuatorConfig {
            period_us: 0,
            profiles: safe.profiles,
        };
        assert_eq!(zero_period.pwm_hz(), DEFAULT_PWM_HZ);

        let surface = ActuatorConfig {
            period_us: SURFACE_PERIOD_US,
            profiles: safe.profiles,
        };
        assert_eq!(surface.pwm_hz(), SURFACE_PWM_HZ);

        let sub_hz = ActuatorConfig {
            period_us: u16::MAX,
            profiles: safe.profiles,
        };
        assert_eq!(sub_hz.pwm_hz(), 1_000_000 / u32::from(u16::MAX));
    }
}
