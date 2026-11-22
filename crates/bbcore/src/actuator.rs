// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]` actuator pulse-width, timer compare-duty, and preload-latch sequencer.
//!
//! Converts normalized actuator commands into microsecond pulse widths and
//! hardware timer compare counts while enforcing a hard disarmed-safe
//! interlock, rejecting non-finite (`NaN`, `±Inf`) setpoints, and holding hardware
//! `nARMED` released until every hardware timer bank has latched the armed compare values
//! on a post-staging update event (UEV).

/// Hardware PWM output channel count on the primary Phase 1 target (`ARK FPV` Ch 1–9).
pub const ACTUATOR_CHANNELS: usize = 9;

/// Independent hardware timer bank count driving the 9 `ARK FPV` channels (`TIM5`, `TIM8`, `TIM4`).
pub const ACTUATOR_TIMER_BANKS: usize = 3;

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

/// Pure `#![no_std]` state machine gating the hardware `nARMED` output-enable line across `N`
/// independent preloaded PWM timers (`OCxPE = 1`).
///
/// Why this exists:
/// When PWM compare preload (`OCxPE = 1`) is enabled, writing a new compare value into `CCRx`
/// stages it in the preload register until that timer's next Update Event (`UEV`). If a board
/// disarms from high throttle (`2_000 us`) and re-arms with idle throttle (`1_000 us`) before
/// all timers roll over, driving `PE6` (`nARMED`) LOW immediately would expose the stale active
/// `2_000 us` compare register to the output stage for the remainder of that PWM period!
///
/// State transitions:
/// - `Disarmed`: `nARMED` stays released (high-Z).
/// - `Disarmed -> Armed`: clears all per-bank `UEV` flags on hardware (`clear_uev_before_arm_stage == true`),
///   stages the newly armed compare duties, and enters `ArmingPendingLatch([false; N])` with
///   `nARMED` still released!
/// - `ArmingPendingLatch`: `poll_timer_updates` records each timer bank's post-staging `UEV`;
///   `nARMED` asserts LOW ONLY once all `N` banks have rolled over (`all == true`). If a new
///   `stage_command(true)` arrives while still in `ArmingPendingLatch`, the latch barrier resets
///   (`clear_uev_before_stage = true`) so `nARMED` waits for a `UEV` *after* the latest staged command.
/// - `Any -> Disarmed`: immediately releases `nARMED` high-Z BEFORE staging disarmed duties.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArmLatchState<const BANKS: usize> {
    Disarmed,
    ArmingPendingLatch { bank_latched: [bool; BANKS] },
    ArmedLatched,
}

/// Hardware sequencing directive returned by [`PreloadArmSequencer::stage_command`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StageDirective {
    /// Whether the hardware `nARMED` line may be driven LOW (`true`) or MUST be held high-Z (`false`).
    pub drive_narmed_low: bool,
    /// When `true`, the caller MUST clear stale `UIF` flags on all timer banks AFTER writing `CCRx`
    /// preload registers so only a post-staging `UEV` can satisfy the arming barrier.
    pub clear_timer_uif_after_stage: bool,
}

/// Tracks multi-timer `CCRx` preload latching to guarantee `nARMED` never asserts while a pre-disarm
/// active compare value is still live in any timer shadow register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PreloadArmSequencer<const BANKS: usize = ACTUATOR_TIMER_BANKS> {
    state: ArmLatchState<BANKS>,
}

impl<const BANKS: usize> PreloadArmSequencer<BANKS> {
    /// Starts strictly in [`ArmLatchState::Disarmed`] (`nARMED` high-Z).
    #[must_use]
    pub const fn new_disarmed() -> Self {
        Self {
            state: ArmLatchState::Disarmed,
        }
    }

    #[must_use]
    pub const fn state(&self) -> ArmLatchState<BANKS> {
        self.state
    }

    /// Returns `true` ONLY when armed AND every timer bank has latched its post-arm compare register.
    #[must_use]
    pub const fn is_pin_armed(&self) -> bool {
        matches!(self.state, ArmLatchState::ArmedLatched)
    }

    /// Evaluates a desired `armed` request when staging a new set of `CCRx` preload duties.
    pub fn stage_command(&mut self, request_armed: bool) -> StageDirective {
        if !request_armed {
            self.state = ArmLatchState::Disarmed;
            return StageDirective {
                drive_narmed_low: false,
                clear_timer_uif_after_stage: false,
            };
        }

        match self.state {
            ArmLatchState::ArmedLatched => StageDirective {
                drive_narmed_low: true,
                clear_timer_uif_after_stage: false,
            },
            ArmLatchState::Disarmed | ArmLatchState::ArmingPendingLatch { .. } => {
                if BANKS == 0 {
                    self.state = ArmLatchState::ArmedLatched;
                    StageDirective {
                        drive_narmed_low: true,
                        clear_timer_uif_after_stage: false,
                    }
                } else {
                    self.state = ArmLatchState::ArmingPendingLatch {
                        bank_latched: [false; BANKS],
                    };
                    StageDirective {
                        drive_narmed_low: false,
                        clear_timer_uif_after_stage: true,
                    }
                }
            }
        }
    }

    /// Records per-bank hardware timer update flags (`UIF`) observed since the last staging barrier
    /// and returns whether `nARMED` may now be driven LOW.
    pub fn poll_timer_updates(&mut self, uev_observed: [bool; BANKS]) -> bool {
        match &mut self.state {
            ArmLatchState::Disarmed => false,
            ArmLatchState::ArmedLatched => true,
            ArmLatchState::ArmingPendingLatch { bank_latched } => {
                let mut all_latched = true;
                let mut i = 0;
                while i < BANKS {
                    if uev_observed[i] {
                        bank_latched[i] = true;
                    }
                    if !bank_latched[i] {
                        all_latched = false;
                    }
                    i += 1;
                }
                if all_latched {
                    self.state = ArmLatchState::ArmedLatched;
                    true
                } else {
                    false
                }
            }
        }
    }
}

impl<const BANKS: usize> Default for PreloadArmSequencer<BANKS> {
    fn default() -> Self {
        Self::new_disarmed()
    }
}

#[inline]
const fn ordered_bounds(a: u16, b: u16) -> (u16, u16) {
    if a <= b { (a, b) } else { (b, a) }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Independent `128-bit` integer rational oracle (zero floating-point arithmetic after decoding
    /// the exact IEEE-754 `f32` sign/exponent/mantissa) verifying exact half-away-from-zero rounding.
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

        // Exact rational value of finite `cmd`: (-1)^sign * sig / 2^shift, with shift >= 0 for |cmd| <= 1.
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
                // |cmd| < 1.0 implies exp <= 126, so 150 - exp >= 24 > 0.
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
            // Round `(sig * span) / 2^shift` with ties (`0.5`) rounded away from zero:
            // floor((sig * span + 2^(shift - 1)) / 2^shift)
            let half = 1_u128 << (shift - 1);
            let num = sig * u128::from(span) + half;
            (num >> shift) as u16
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
    fn unipolar_motor_maps_linearly_and_avoids_f32_half_microsecond_double_rounding() {
        let profile = ChannelProfile::unipolar_motor_default();

        // Regression pin for Codex review finding: `0x3b23d70a` is `0.0024999999441206455 < 0.0025`,
        // so `cmd * 1000` is `2.49999994412 < 2.5` and MUST round to `1_002 us` (not `1_003 us` from
        // premature `f32` rounding to `2.5`), while the next ULP `0x3b23d70b` (`0.00250000017695 > 0.0025`)
        // rounds to `1_003 us`.
        let below_half_us = f32::from_bits(0x3b23_d70a);
        let above_half_us = f32::from_bits(0x3b23_d70b);
        assert_eq!(exact_rational_pulse_us(profile, true, below_half_us), 1_002);
        assert_eq!(pulse_width_us(profile, true, below_half_us), 1_002);
        assert_eq!(exact_rational_pulse_us(profile, true, above_half_us), 1_003);
        assert_eq!(pulse_width_us(profile, true, above_half_us), 1_003);

        // 32-bit TIM5 @ 240 MHz / 400 Hz -> 600_000 max_duty; 16-bit TIM8/TIM4 -> 60_000 max_duty.
        for max_duty in [600_000_u32, 60_000_u32] {
            for (cmd, expected_us) in [
                (-1.0_f32, 1_000_u16),
                (-0.25, 1_000),
                (-0.0, 1_000),
                (0.0, 1_000),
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
    fn bipolar_servo_maps_symmetrically_and_asymmetric_profiles_clamp_safely() {
        let sym = ChannelProfile::bipolar_servo_default();
        let neg_below_half = -f32::from_bits(0x3b23_d70a) * 2.0; // -0.004999999888 * 500 = -2.499999944 -> 1_498 us
        let neg_above_half = -f32::from_bits(0x3b23_d70b) * 2.0; // -0.005000000353 * 500 = -2.500000176 -> 1_497 us
        assert_eq!(pulse_width_us(sym, true, neg_below_half), 1_498);
        assert_eq!(pulse_width_us(sym, true, neg_above_half), 1_497);

        for (cmd, expected_us) in [
            (-2.0_f32, 1_000_u16),
            (-1.0, 1_000),
            (-0.5, 1_250),
            (neg_above_half, 1_497),
            (neg_below_half, 1_498),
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

        // Asymmetric trim + reversed min/max bounds must never panic and must match the rational oracle.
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

    /// Reference STM32 timer bank model with separate `preload` (`CCRx` written by software) and
    /// `active` (shadow compare register transferred only on `UEV` / `UG = 1`) plus `UIF` latch.
    #[derive(Clone, Copy)]
    struct SimulatedPreloadBank<const CH: usize> {
        preload: [u32; CH],
        active: [u32; CH],
        uif: bool,
        enabled: bool,
    }

    impl<const CH: usize> SimulatedPreloadBank<CH> {
        fn new_boot_latched(disarmed: [u32; CH]) -> Self {
            // Mirrors `new_disarmed` on STM32: write CCRx while disabled -> UG=1 transfers preload
            // into active shadow -> clear UIF -> enable channels -> start counter.
            let mut bank = Self {
                preload: [0; CH],
                active: [0; CH],
                uif: false,
                enabled: false,
            };
            bank.preload = disarmed;
            bank.software_ug_and_clear_uif();
            bank.enabled = true;
            // Safety check at first enabled clock tick: active shadow ALREADY holds disarmed!
            assert_eq!(bank.active, disarmed);
            bank
        }

        fn stage_preload(&mut self, duties: [u32; CH]) {
            self.preload = duties;
        }

        fn software_ug_and_clear_uif(&mut self) {
            self.active = self.preload;
            self.uif = false;
        }

        fn clear_uif(&mut self) {
            self.uif = false;
        }

        fn hardware_rollover_uev(&mut self) {
            self.active = self.preload;
            self.uif = true;
        }

        fn take_uif(&mut self) -> bool {
            let fired = self.uif;
            self.uif = false;
            fired
        }
    }

    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: ARK FPV `PE6` (`nARMED`) high-Z disarm interlock and 9-channel disarmed PWM boot initialization
    // spec: openspec/specs/actuator-pwm/spec.md#Requirement: Hard disarmed-safe interlock and non-finite setpoint rejection
    #[test]
    fn preload_arm_sequencer_prevents_stale_high_throttle_exposure_across_same_period_rearm_and_staggered_uevs()
     {
        let cfg = ActuatorConfig::ark_fpv_default();
        let max_duties = [
            600_000, 600_000, 600_000, 600_000, 60_000, 60_000, 60_000, 60_000, 60_000,
        ];
        let disarmed = cfg.disarmed_duties(&max_duties);

        // 1. Boot model: TIM5 (4ch), TIM8 (4ch), TIM4 (1ch) load disarmed into active shadow BEFORE enable.
        let mut tim5 = SimulatedPreloadBank::new_boot_latched([
            disarmed[0],
            disarmed[1],
            disarmed[2],
            disarmed[3],
        ]);
        let mut tim8 = SimulatedPreloadBank::new_boot_latched([
            disarmed[4],
            disarmed[5],
            disarmed[6],
            disarmed[7],
        ]);
        let mut tim4 = SimulatedPreloadBank::new_boot_latched([disarmed[8]]);
        let mut seq = PreloadArmSequencer::<3>::new_disarmed();
        let mut pe6_low = false;

        let apply_cmd = |seq: &mut PreloadArmSequencer<3>,
                         pe6_low: &mut bool,
                         tim5: &mut SimulatedPreloadBank<4>,
                         tim8: &mut SimulatedPreloadBank<4>,
                         tim4: &mut SimulatedPreloadBank<1>,
                         armed: bool,
                         cmds: &[f32; 9]| {
            let duties = cfg.map_duties(armed, cmds, &max_duties);
            let dir = seq.stage_command(armed);
            if !dir.drive_narmed_low {
                // Release PE6 BEFORE staging disarmed/pending duties.
                *pe6_low = false;
            }
            tim5.stage_preload([duties[0], duties[1], duties[2], duties[3]]);
            tim8.stage_preload([duties[4], duties[5], duties[6], duties[7]]);
            tim4.stage_preload([duties[8]]);
            if dir.clear_timer_uif_after_stage {
                tim5.clear_uif();
                tim8.clear_uif();
                tim4.clear_uif();
            }
            *pe6_low = dir.drive_narmed_low;
        };

        // 2. Arm at full throttle (`1.0` -> `480_000` / `48_000` ticks), roll over all 3 banks so
        //    full throttle is genuinely live in `active` shadow registers and `PE6` is LOW.
        //    First inject a stale pre-arm UIF=true to prove `clear_timer_uif_after_stage` scrubs it!
        tim5.hardware_rollover_uev();
        tim8.hardware_rollover_uev();
        tim4.hardware_rollover_uev();
        apply_cmd(
            &mut seq,
            &mut pe6_low,
            &mut tim5,
            &mut tim8,
            &mut tim4,
            true,
            &[1.0; 9],
        );
        assert!(
            !pe6_low,
            "PE6 must stay high-Z while initial arm awaits UEV"
        );
        // Polling immediately without a new rollover MUST stay false because stale UIFs were cleared!
        pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
        assert!(!pe6_low);

        // Staggered rollovers: TIM5 -> TIM8 -> TIM4.
        tim5.hardware_rollover_uev();
        pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
        assert!(!pe6_low);
        tim8.hardware_rollover_uev();
        pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
        assert!(!pe6_low);
        tim4.hardware_rollover_uev();
        pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
        assert!(pe6_low);
        assert_eq!(tim5.active, [480_000; 4]);
        assert_eq!(tim8.active, [48_000; 4]);
        assert_eq!(tim4.active, [48_000]);

        // 3. CRITICAL HAZARD SCENARIO (Codex High finding):
        //    Mid-period (NO timer UEV yet!): disarm from full throttle (`1.0`), then immediately
        //    re-arm with idle throttle (`0.0` -> `240_000` / `24_000`) before the 400 Hz rollover!
        apply_cmd(
            &mut seq,
            &mut pe6_low,
            &mut tim5,
            &mut tim8,
            &mut tim4,
            false,
            &[0.0; 9],
        );
        assert!(!pe6_low, "Disarm immediately releases PE6 high-Z");
        // Notice hardware reality: `active` shadow STILL holds `480_000` / `48_000` full throttle!
        assert_eq!(tim5.active, [480_000; 4]);

        // Re-arm with idle (`0.0`) inside the SAME 2.5 ms period:
        apply_cmd(
            &mut seq,
            &mut pe6_low,
            &mut tim5,
            &mut tim8,
            &mut tim4,
            true,
            &[0.0; 9],
        );
        assert!(
            !pe6_low,
            "PE6 MUST remain high-Z while TIM5/TIM8/TIM4 active shadows still hold pre-disarm full throttle!"
        );

        // TIM5 and TIM8 roll over (`active` becomes idle `240_000`/`24_000`), but TIM4 has NOT rolled
        // over yet (`tim4.active` is STILL `48_000` full throttle!): `PE6` MUST stay high-Z!
        tim5.hardware_rollover_uev();
        tim8.hardware_rollover_uev();
        pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
        assert!(!pe6_low);
        assert_eq!(tim4.active, [48_000]);

        // If caller updates the command AGAIN (`0.25` -> `300_000`/`30_000`) while still waiting on
        // TIM4, the barrier resets so all 3 banks must latch the new command before PE6 goes low.
        apply_cmd(
            &mut seq,
            &mut pe6_low,
            &mut tim5,
            &mut tim8,
            &mut tim4,
            true,
            &[0.25; 9],
        );
        assert!(!pe6_low);
        tim4.hardware_rollover_uev();
        pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
        assert!(
            !pe6_low,
            "TIM5 and TIM8 have not latched the 0.25 update yet"
        );

        tim5.hardware_rollover_uev();
        tim8.hardware_rollover_uev();
        pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
        assert!(
            pe6_low,
            "All 3 banks now hold 0.25 in active shadow -> safe to assert PE6 LOW"
        );
        assert_eq!(tim5.active, [300_000; 4]);
        assert_eq!(tim8.active, [30_000; 4]);
        assert_eq!(tim4.active, [30_000]);

        // 4. Subsequent armed setpoint updates while already ArmedLatched keep PE6 LOW cleanly.
        apply_cmd(
            &mut seq,
            &mut pe6_low,
            &mut tim5,
            &mut tim8,
            &mut tim4,
            true,
            &[0.5; 9],
        );
        assert!(pe6_low);
    }
}
