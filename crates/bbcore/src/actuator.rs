// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]` actuator pulse-width, timer compare-duty, and preload-latch sequencer.
//!
//! Converts normalized actuator commands into microsecond pulse widths and
//! hardware timer compare counts while enforcing a hard disarmed-safe
//! interlock, rejecting non-finite (`NaN`, `±Inf`) setpoints, and holding hardware
//! `nARMED` released until every hardware timer bank has latched the armed compare values
//! on a post-staging update event (`UEV`) — without starving arming when a high-rate control
//! loop refreshes an unchanged duty set faster than the PWM period.

/// Hardware PWM output channel count on the primary Phase 1 target (`ARK FPV` Ch 1–9).
pub const ACTUATOR_CHANNELS: usize = 9;

/// Independent hardware timer bank count driving the 9 `ARK FPV` channels (`TIM5`, `TIM8`, `TIM4`).
pub const ACTUATOR_TIMER_BANKS: usize = 3;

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

/// Returns the initial stopped counter value (`arr`) placing an edge-aligned upcounting PWM timer
/// (`PWM Mode 1`, active while `CNT < CCR`) strictly inside its inactive region prior to channel
/// enable (`CCxE = 1`) and counter start (`CEN = 1`).
///
/// Why this exists:
/// When `CNT = 0`, any channel with `0 < CCR <= ARR` evaluates `CNT < CCR == true` immediately on
/// `CCxE = 1`, driving the pin HIGH for any software/interrupt latency before `CEN = 1` PLUS the
/// full `CCR` ticks! Setting `CNT = ARR` (`max_compare`) while `CEN = 0` ensures:
/// - For every normal pulse width (`CCR < max_duty = ARR + 1`, i.e. `CCR <= ARR`), `CNT < CCR` is
///   `ARR < CCR == false`, so every enabled pin stays strictly LOW until `CEN = 1` rolls `ARR -> 0`
///   after 1 timer clock tick (`4.17 ns` at `240 MHz`), starting a clean, deterministic first pulse.
#[must_use]
pub const fn inactive_boot_counter(max_compare: u32) -> u32 {
    max_compare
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
    /// Universal pre-parameter safe 9-channel bank emitting `0 us` (`0` compare ticks, constant
    /// LOW) on every channel regardless of `armed` state until vehicle parameters load.
    #[must_use]
    pub const fn all_zero_safe() -> Self {
        Self {
            period_us: DEFAULT_PERIOD_US,
            profiles: [ChannelProfile::ZeroOutput; ACTUATOR_CHANNELS],
        }
    }

    /// Default 9-channel `ARK FPV` `400 Hz` (`2_500 us`) bank with unipolar motor profiles
    /// (`900 us` disarmed, `1_000..=2_000 us` armed).
    #[must_use]
    pub const fn ark_fpv_default() -> Self {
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
        Self::ark_fpv_default()
    }
}

/// Pure `#![no_std]` state machine gating the hardware `nARMED` output-enable line across `BANKS`
/// independent preloaded PWM timers (`OCxPE = 1`) driving `CH` channels.
///
/// Key invariants:
/// 1. **No stale high-throttle exposure on same-period re-arm or superseded pending duty:**
///    Entering `ArmingPendingLatch` from `Disarmed` — or changing `duties` while still in
///    `ArmingPendingLatch` — writes `CCRx` preload registers, clears stale `SR.UIF` flags across
///    all banks, and holds `nARMED` high-Z until every bank reports a post-staging `UEV`.
/// 2. **Forward progress under `1 kHz+` identical idle refreshes (`400 Hz` PWM):** Repeating an
///    arm request whose `duties` equal `pending_duties` is idempotent — it leaves `CCRx` preload
///    registers, hardware `SR.UIF` flags, and collected `bank_latched` confirmations untouched.
///    All hardware shadow registers finish latching within one `2_500 us` (`400 Hz`) PWM period,
///    and `nARMED` asserts LOW on the first subsequent [`PreloadArmSequencer::poll_timer_updates`]
///    call after the final bank's rollover (`<= 2_500 us + poll_period_us`, e.g. `<= 3_500 us`
///    worst-case or `3_000 us` for `700/1_600/2_300 us` phases polled at `0, 1_000, 2_000, 3_000 us`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArmLatchState<
    const BANKS: usize = ACTUATOR_TIMER_BANKS,
    const CH: usize = ACTUATOR_CHANNELS,
> {
    Disarmed,
    ArmingPendingLatch {
        bank_latched: [bool; BANKS],
        pending_duties: [u32; CH],
    },
    ArmedLatched,
}

/// Hardware sequencing directive returned by [`PreloadArmSequencer::stage_command`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StageDirective {
    /// Whether the hardware `nARMED` line may be driven LOW (`true`) or MUST be held high-Z (`false`).
    pub drive_narmed_low: bool,
    /// Whether the caller should write `duties` into hardware `CCRx` preload registers (`false` on
    /// an identical pending refresh so hardware preload & `UIF` progress remain undisturbed).
    pub write_ccr_preload: bool,
    /// When `true`, the caller MUST clear stale `UIF` flags on all timer banks AFTER writing `CCRx`
    /// preload registers so only a post-staging `UEV` can satisfy the arming barrier.
    pub clear_timer_uif_after_stage: bool,
}

/// Tracks multi-timer `CCRx` preload latching to guarantee `nARMED` never asserts while a pre-disarm
/// or superseded high compare value is still live in any timer shadow register, while preserving
/// forward progress when a faster control loop (`1 kHz+`) refreshes identical idle duties.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PreloadArmSequencer<
    const BANKS: usize = ACTUATOR_TIMER_BANKS,
    const CH: usize = ACTUATOR_CHANNELS,
> {
    state: ArmLatchState<BANKS, CH>,
}

impl<const BANKS: usize, const CH: usize> PreloadArmSequencer<BANKS, CH> {
    /// Starts strictly in [`ArmLatchState::Disarmed`] (`nARMED` high-Z).
    #[must_use]
    pub const fn new_disarmed() -> Self {
        Self {
            state: ArmLatchState::Disarmed,
        }
    }

    #[must_use]
    pub const fn state(&self) -> ArmLatchState<BANKS, CH> {
        self.state
    }

    /// Returns `true` ONLY when armed AND every timer bank has latched its staged compare register.
    #[must_use]
    pub const fn is_pin_armed(&self) -> bool {
        matches!(self.state, ArmLatchState::ArmedLatched)
    }

    /// Evaluates a desired `armed` request and mapped `duties` when staging `CCRx` preload values.
    pub fn stage_command(&mut self, request_armed: bool, duties: &[u32; CH]) -> StageDirective {
        if !request_armed {
            self.state = ArmLatchState::Disarmed;
            return StageDirective {
                drive_narmed_low: false,
                write_ccr_preload: true,
                clear_timer_uif_after_stage: false,
            };
        }

        match self.state {
            ArmLatchState::ArmedLatched => StageDirective {
                drive_narmed_low: true,
                write_ccr_preload: true,
                clear_timer_uif_after_stage: false,
            },
            ArmLatchState::ArmingPendingLatch { pending_duties, .. }
                if pending_duties == *duties =>
            {
                StageDirective {
                    drive_narmed_low: false,
                    write_ccr_preload: false,
                    clear_timer_uif_after_stage: false,
                }
            }
            ArmLatchState::Disarmed | ArmLatchState::ArmingPendingLatch { .. } => {
                if BANKS == 0 {
                    self.state = ArmLatchState::ArmedLatched;
                    StageDirective {
                        drive_narmed_low: true,
                        write_ccr_preload: true,
                        clear_timer_uif_after_stage: false,
                    }
                } else {
                    self.state = ArmLatchState::ArmingPendingLatch {
                        bank_latched: [false; BANKS],
                        pending_duties: *duties,
                    };
                    StageDirective {
                        drive_narmed_low: false,
                        write_ccr_preload: true,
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
            ArmLatchState::ArmingPendingLatch { bank_latched, .. } => {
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

impl<const BANKS: usize, const CH: usize> Default for PreloadArmSequencer<BANKS, CH> {
    fn default() -> Self {
        Self::new_disarmed()
    }
}

/// Size of the bottom-of-SRAM Cortex-M7 `MPU` Region 0 `No Access` guard (`32 KB` = `2^(14+1)`).
///
/// Sized at `32 KB` (`0x8000`) in mapped physical SRAM (`HFNMIENA = 0`) so single-instruction
/// prologue allocations (`sub sp, #imm`, observed up to `0x958 = 2_392` B in release LTO ELFs) plus
/// the worst-case `104`-byte Cortex-M7 FPU exception frame stay strictly inside mapped SRAM before
/// the assembly `HardFault` entry pivots `MSP` onto [`FAULT_EMERGENCY_STACK_BYTES`].
pub const STACK_GUARD_SIZE_BYTES: u32 = 32 * 1024;

/// Usable downward-growing call-stack budget above the `32 KB` `MPU` guard (`64 KB`).
pub const STACK_USABLE_BYTES: u32 = 64 * 1024;

/// Dedicated 8-byte-aligned emergency stack (`512` B in `.bss` above `_stack_start`) switched onto
/// `MSP` at the very first instructions of `HardFault` prior to any `push`.
pub const FAULT_EMERGENCY_STACK_BYTES: usize = 512;

/// Worst-case Cortex-M7 hardware exception frame size with FPU state (`S0..S15`, `FPSCR`, aligner).
pub const CORTEX_M7_FPU_EXCEPTION_FRAME_BYTES: u32 = 104;

/// RTT control-block `flags & 0b11` mode requesting the target to spin when the up-buffer is full.
pub const RTT_MODE_BLOCK_IF_FULL: u32 = 2;

/// Classification of a downward stack allocation (`sp_before - alloc_bytes`) against a bottom-of-SRAM
/// `MPU` Region 0 guard (`[sram_base, sram_base + guard_bytes)`) with `HFNMIENA = 0`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StackOverflowOutcome {
    /// Allocation remains inside `[sram_base + guard_bytes, sram_base + guard_bytes + usable_bytes]`.
    WithinUsableStack,
    /// Allocation crosses below `_stack_end` into mapped `MPU` Region 0 SRAM, tripping `MemManage`
    /// -> `HardFault`, and hardware exception stacking (`hw_frame_bytes`) still lands `>= sram_base`
    /// so `HardFault` pivots `MSP` cleanly without Cortex-M7 `Lockup`.
    TrappedInMappedGuard {
        fault_sp: u32,
        post_hw_stack_sp: u32,
    },
    /// Allocation or hardware exception frame underflows below `sram_base` into unmapped address
    /// space, risking `STKERR` -> Cortex-M `Lockup`.
    UnmappedUnderflowLockup,
}

/// Evaluates whether a single-frame stack allocation of `alloc_bytes` starting from `sp_before`
/// stays in usable stack, traps cleanly inside the mapped `MPU` Region 0 guard, or underflows
/// unmapped memory below `sram_base`.
#[must_use]
pub const fn evaluate_stack_overflow_guard(
    sram_base: u32,
    guard_bytes: u32,
    usable_bytes: u32,
    sp_before: u32,
    alloc_bytes: u32,
    hw_frame_bytes: u32,
) -> StackOverflowOutcome {
    let Some(stack_end) = sram_base.checked_add(guard_bytes) else {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    };
    let Some(stack_start) = stack_end.checked_add(usable_bytes) else {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    };
    if sp_before < stack_end || sp_before > stack_start {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    }
    let Some(fault_sp) = sp_before.checked_sub(alloc_bytes) else {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    };
    if fault_sp >= stack_end {
        return StackOverflowOutcome::WithinUsableStack;
    }
    let Some(post_hw_stack_sp) = fault_sp.checked_sub(hw_frame_bytes) else {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    };
    if post_hw_stack_sp < sram_base {
        return StackOverflowOutcome::UnmappedUnderflowLockup;
    }
    StackOverflowOutcome::TrappedInMappedGuard {
        fault_sp,
        post_hw_stack_sp,
    }
}

/// Outcome of emitting a diagnostic frame in `#[panic_handler]` over a `defmt-rtt` 1.3 up-channel
/// prior to `SCB::sys_reset()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RttPanicWriteOutcome {
    /// `Channel::write_all` completes in `write_passes` bounded loop iterations (`0` when
    /// `message_bytes == 0`, `1` via `blocking_write` when `message_bytes <= available`, or
    /// `ceil(message_bytes / buf_size)` via `nonblocking_write`, which wraps at `buf_size` at the
    /// current write cursor without consulting the read cursor) and proceeds immediately to
    /// `SCB::sys_reset()`.
    BoundedProgress { write_passes: usize },
    /// `Channel::write_all` enters `blocking_write` and spins forever once `available == 0` waiting
    /// for a detached debug probe to advance the RTT read cursor (or `buf_size == 0` with non-empty
    /// input).
    SpinsWaitingForHost,
}

/// Evaluates `defmt-rtt` 1.3 `Channel::write_all` bounded progress in `#[panic_handler]` given the
/// `disable-blocking-mode` compile-time feature flag, runtime `channel_flags`, ring `buf_size`, and
/// `available_buffer_size` (`free_bytes <= buf_size - 1`).
#[must_use]
pub const fn evaluate_rtt_panic_write(
    disable_blocking_mode: bool,
    channel_flags: u32,
    buf_size: usize,
    free_bytes: usize,
    message_bytes: usize,
) -> RttPanicWriteOutcome {
    if message_bytes == 0 {
        return RttPanicWriteOutcome::BoundedProgress { write_passes: 0 };
    }
    if buf_size == 0 {
        return RttPanicWriteOutcome::SpinsWaitingForHost;
    }
    let host_requested_blocking = (channel_flags & 0b11) == RTT_MODE_BLOCK_IF_FULL;
    if !disable_blocking_mode && host_requested_blocking {
        let max_avail = buf_size - 1;
        let avail = if free_bytes <= max_avail {
            free_bytes
        } else {
            max_avail
        };
        if message_bytes > avail {
            return RttPanicWriteOutcome::SpinsWaitingForHost;
        }
        return RttPanicWriteOutcome::BoundedProgress { write_passes: 1 };
    }
    RttPanicWriteOutcome::BoundedProgress {
        write_passes: message_bytes.div_ceil(buf_size),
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

    /// Cycle-accurate STM32 RM0433 edge-aligned upcounting (`PWM Mode 1`: pin HIGH iff `ccxe && moe && cnt < active_ccr`)
    /// counter & output model verifying boot first-edge latency/pulse-width invariance.
    struct Rm0433UpcountPwmModel {
        arr: u32,
        cnt: u32,
        cen: bool,
        moe: bool,
        ccxe: [bool; 4],
        preload_ccr: [u32; 4],
        active_ccr: [u32; 4],
        uif: bool,
    }

    impl Rm0433UpcountPwmModel {
        fn new_stopped(arr: u32) -> Self {
            Self {
                arr,
                cnt: 0,
                cen: false,
                moe: false,
                ccxe: [false; 4],
                preload_ccr: [0; 4],
                active_ccr: [0; 4],
                uif: false,
            }
        }

        fn pin_high(&self, ch: usize) -> bool {
            self.ccxe[ch] && self.moe && (self.cnt < self.active_ccr[ch])
        }

        fn software_ug(&mut self) {
            self.cnt = 0;
            self.active_ccr = self.preload_ccr;
            self.uif = false; // URS = COUNTER_ONLY during software UG
        }

        fn tick_clock(&mut self) {
            if !self.cen {
                return;
            }
            if self.cnt >= self.arr {
                self.cnt = 0;
                self.active_ccr = self.preload_ccr;
                self.uif = true;
            } else {
                self.cnt += 1;
            }
        }
    }

    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: ARK FPV `PE6` (`nARMED`) high-Z disarm interlock and 9-channel disarmed PWM boot initialization
    #[test]
    fn boot_counter_parked_at_arr_keeps_pins_low_before_start_and_preserves_exact_first_pulse_width()
     {
        // Model TIM8 / TIM5 at scaled period `ARR = 2_499` (`max_duty = 2_500`, `disarmed = 900` ticks)
        // with an arbitrary `373`-tick interrupt/register-write delay between enabling Ch1..Ch4 and `CEN = 1`.
        let arr = 2_499_u32;
        let disarmed_ccr = 900_u32;
        let pre_start_delay_ticks = 373_u32;

        let mut m = Rm0433UpcountPwmModel::new_stopped(arr);
        m.preload_ccr = [disarmed_ccr; 4];
        m.software_ug();
        // Production boot sequence (`PwmBank::new_disarmed`): park `CNT = inactive_boot_counter(arr)`
        // BEFORE enabling `CCxE` and `MOE`.
        m.cnt = inactive_boot_counter(arr);
        m.moe = true;

        // Enable channels one-by-one with intervening delay ticks while `CEN == false`:
        let mut high_ticks_before_cen = [0_u32; 4];
        for ch_enable in 0..4 {
            m.ccxe[ch_enable] = true;
            for _ in 0..pre_start_delay_ticks {
                for ch in 0..4 {
                    if m.pin_high(ch) {
                        high_ticks_before_cen[ch] += 1;
                    }
                }
                m.tick_clock(); // CEN == false -> CNT stays parked at ARR
            }
        }
        assert_eq!(
            high_ticks_before_cen, [0; 4],
            "All 4 PWM pins MUST stay strictly LOW (inactive) throughout CCxE/MOE setup before CEN=1"
        );

        // Start timer (`CEN = 1`): tick 0 sits at `CNT = ARR` (still LOW), tick 1 rolls over `ARR -> 0`
        // (rising edge!), and ticks `1..=900` emit an exact `900`-tick first pulse on every channel!
        m.cen = true;
        assert!(!m.pin_high(0), "Still LOW at CNT == ARR prior to rollover");

        let mut first_rising_tick = [None; 4];
        let mut first_pulse_high_ticks = [0_u32; 4];
        for t in 1..=(arr + 1) {
            m.tick_clock(); // t=1 -> CNT=0 (rollover UEV!)
            for ch in 0..4 {
                if m.pin_high(ch) {
                    if first_rising_tick[ch].is_none() {
                        first_rising_tick[ch] = Some(t);
                    }
                    first_pulse_high_ticks[ch] += 1;
                }
            }
        }

        assert_eq!(first_rising_tick, [Some(1); 4]);
        assert_eq!(first_pulse_high_ticks, [disarmed_ccr; 4]);
    }

    /// Reference STM32 timer bank model with separate `preload` (`CCRx` written by software) and
    /// `active` (shadow compare register transferred only on `UEV`) plus `UIF` latch.
    #[derive(Clone, Copy)]
    struct SimulatedPreloadBank<const CH: usize> {
        preload: [u32; CH],
        active: [u32; CH],
        uif: bool,
    }

    impl<const CH: usize> SimulatedPreloadBank<CH> {
        fn new_boot_latched(disarmed: [u32; CH]) -> Self {
            Self {
                preload: disarmed,
                active: disarmed,
                uif: false,
            }
        }

        fn stage_preload(&mut self, duties: [u32; CH]) {
            self.preload = duties;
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
    fn preload_arm_sequencer_prevents_stale_high_throttle_and_progresses_under_1khz_identical_refresh()
     {
        let cfg = ActuatorConfig::ark_fpv_default();
        let max_duties = [
            600_000, 600_000, 600_000, 600_000, 60_000, 60_000, 60_000, 60_000, 60_000,
        ];
        let disarmed = cfg.disarmed_duties(&max_duties);

        let apply_cmd = |seq: &mut PreloadArmSequencer<3, 9>,
                         pe6_low: &mut bool,
                         tim5: &mut SimulatedPreloadBank<4>,
                         tim8: &mut SimulatedPreloadBank<4>,
                         tim4: &mut SimulatedPreloadBank<1>,
                         armed: bool,
                         cmds: &[f32; 9]| {
            let duties = cfg.map_duties(armed, cmds, &max_duties);
            let dir = seq.stage_command(armed, &duties);
            if !dir.drive_narmed_low {
                *pe6_low = false;
            }
            if dir.write_ccr_preload {
                tim5.stage_preload([duties[0], duties[1], duties[2], duties[3]]);
                tim8.stage_preload([duties[4], duties[5], duties[6], duties[7]]);
                tim4.stage_preload([duties[8]]);
            }
            if dir.clear_timer_uif_after_stage {
                tim5.clear_uif();
                tim8.clear_uif();
                tim4.clear_uif();
            }
            *pe6_low = dir.drive_narmed_low;
        };

        // Schedule A: 100-request 1 kHz (`1_000 us`) control tick refreshing identical `[0.0; 9]`
        // idle commands and polling at `t = 0, 1_000, 2_000, ..., 99_000 us` over three staggered
        // 400 Hz (`2_500 us`, rollovers at `700`, `1_600`, `2_300 us`) banks:
        // - Final hardware rollover completes at `2_300 us` (`<= 2_500 us` = 1 PWM period).
        // - First subsequent `poll_timer_updates` runs at `3_000 us`, asserting `PE6` LOW at
        //   `first_armed_poll_us == Some(3_000)` and keeping `PE6` LOW across all remaining polls!
        {
            let mut sim_seq = PreloadArmSequencer::<3, 9>::new_disarmed();
            let mut sim_pe6 = false;
            let mut b5 = SimulatedPreloadBank::new_boot_latched([disarmed[0]; 4]);
            let mut b8 = SimulatedPreloadBank::new_boot_latched([disarmed[4]; 4]);
            let mut b4 = SimulatedPreloadBank::new_boot_latched([disarmed[8]]);
            b5.hardware_rollover_uev();
            b8.hardware_rollover_uev();
            b4.hardware_rollover_uev();

            let mut last_required_rollover_us = None;
            let mut first_armed_poll_us = None;
            for poll_idx in 0..100_u32 {
                let poll_us = poll_idx * 1_000;
                if poll_idx > 0 {
                    let prev_poll_us = (poll_idx - 1) * 1_000;
                    for uev_t in (700..=100_000).step_by(2_500) {
                        if uev_t > prev_poll_us && uev_t <= poll_us {
                            b5.hardware_rollover_uev();
                        }
                    }
                    for uev_t in (1_600..=100_000).step_by(2_500) {
                        if uev_t > prev_poll_us && uev_t <= poll_us {
                            b8.hardware_rollover_uev();
                        }
                    }
                    for uev_t in (2_300..=100_000).step_by(2_500) {
                        if uev_t > prev_poll_us && uev_t <= poll_us {
                            b4.hardware_rollover_uev();
                            if last_required_rollover_us.is_none() {
                                last_required_rollover_us = Some(uev_t);
                            }
                        }
                    }
                }

                // At `poll_us`, control loop refreshes identical `[0.0; 9]` and then polls UIFs:
                apply_cmd(
                    &mut sim_seq,
                    &mut sim_pe6,
                    &mut b5,
                    &mut b8,
                    &mut b4,
                    true,
                    &[0.0; 9],
                );
                if first_armed_poll_us.is_none() {
                    assert!(!sim_pe6);
                }
                sim_pe6 = sim_seq.poll_timer_updates([b5.take_uif(), b8.take_uif(), b4.take_uif()]);
                if sim_pe6 && first_armed_poll_us.is_none() {
                    first_armed_poll_us = Some(poll_us);
                    assert_eq!(b5.active, [240_000; 4]);
                    assert_eq!(b8.active, [24_000; 4]);
                    assert_eq!(b4.active, [24_000]);
                }
                if first_armed_poll_us.is_some() {
                    assert!(sim_pe6, "Once latched, 1 kHz refreshes keep PE6 LOW");
                }
            }
            assert_eq!(last_required_rollover_us, Some(2_300));
            assert_eq!(first_armed_poll_us, Some(3_000));
        }

        // Schedule B: Single initial arm request at `t = 0` with polls at `0, 1_000, 2_000, 3_000 us`
        // over the same staggered 400 Hz banks: final rollover at `2_300 us`, first armed poll at `3_000 us`.
        {
            let mut sim_seq = PreloadArmSequencer::<3, 9>::new_disarmed();
            let mut sim_pe6 = false;
            let mut b5 = SimulatedPreloadBank::new_boot_latched([disarmed[0]; 4]);
            let mut b8 = SimulatedPreloadBank::new_boot_latched([disarmed[4]; 4]);
            let mut b4 = SimulatedPreloadBank::new_boot_latched([disarmed[8]]);
            b5.hardware_rollover_uev();
            b8.hardware_rollover_uev();
            b4.hardware_rollover_uev();

            apply_cmd(
                &mut sim_seq,
                &mut sim_pe6,
                &mut b5,
                &mut b8,
                &mut b4,
                true,
                &[0.0; 9],
            );
            assert!(!sim_pe6);

            let mut first_armed_poll_us = None;
            for poll_idx in 0..10_u32 {
                let poll_us = poll_idx * 1_000;
                if poll_idx > 0 {
                    let prev_poll_us = (poll_idx - 1) * 1_000;
                    for uev_t in (700..=10_000).step_by(2_500) {
                        if uev_t > prev_poll_us && uev_t <= poll_us {
                            b5.hardware_rollover_uev();
                        }
                    }
                    for uev_t in (1_600..=10_000).step_by(2_500) {
                        if uev_t > prev_poll_us && uev_t <= poll_us {
                            b8.hardware_rollover_uev();
                        }
                    }
                    for uev_t in (2_300..=10_000).step_by(2_500) {
                        if uev_t > prev_poll_us && uev_t <= poll_us {
                            b4.hardware_rollover_uev();
                        }
                    }
                }
                sim_pe6 = sim_seq.poll_timer_updates([b5.take_uif(), b8.take_uif(), b4.take_uif()]);
                if sim_pe6 && first_armed_poll_us.is_none() {
                    first_armed_poll_us = Some(poll_us);
                }
            }
            assert_eq!(first_armed_poll_us, Some(3_000));
        }

        // Schedule C: Changed pending duty while in `ArmingPendingLatch` (`[1.0; 9]` latched in
        // TIM5/TIM8 -> superseded by `[0.0; 9]` before TIM4 rolls over): resets barrier!
        {
            let mut tim5 = SimulatedPreloadBank::new_boot_latched([disarmed[0]; 4]);
            let mut tim8 = SimulatedPreloadBank::new_boot_latched([disarmed[4]; 4]);
            let mut tim4 = SimulatedPreloadBank::new_boot_latched([disarmed[8]]);
            let mut seq = PreloadArmSequencer::<3, 9>::new_disarmed();
            let mut pe6_low = false;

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
            assert!(!pe6_low);
            pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
            assert!(!pe6_low);

            tim5.hardware_rollover_uev();
            tim8.hardware_rollover_uev();
            pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
            assert!(!pe6_low);

            apply_cmd(
                &mut seq,
                &mut pe6_low,
                &mut tim5,
                &mut tim8,
                &mut tim4,
                true,
                &[0.0; 9],
            );
            assert!(!pe6_low);
            tim4.hardware_rollover_uev();
            pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
            assert!(
                !pe6_low,
                "Changed pending duty MUST reset barrier so TIM5/TIM8's superseded 2000 us is not exposed"
            );

            tim5.hardware_rollover_uev();
            tim8.hardware_rollover_uev();
            pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
            assert!(pe6_low);
            assert_eq!(tim5.active, [240_000; 4]);
            assert_eq!(tim8.active, [24_000; 4]);
            assert_eq!(tim4.active, [24_000]);
        }

        // Schedule D: Latched full-throttle (`ArmedLatched` at `[1.0; 9]` -> `480_000` / `48_000`
        // active) -> mid-period DISARM (`armed = false`) -> immediate `PE6` high-Z release +
        // disarmed preload staging -> same-period RE-ARM at idle (`[0.0; 9]`) before rollover:
        // verifies `ArmedLatched -> Disarmed -> ArmingPendingLatch -> ArmedLatched` requires fresh
        // confirmations from all 3 banks so stale `2_000 us` active shadow duties are never exposed!
        {
            let mut tim5 = SimulatedPreloadBank::new_boot_latched([disarmed[0]; 4]);
            let mut tim8 = SimulatedPreloadBank::new_boot_latched([disarmed[4]; 4]);
            let mut tim4 = SimulatedPreloadBank::new_boot_latched([disarmed[8]]);
            let mut seq = PreloadArmSequencer::<3, 9>::new_disarmed();
            let mut pe6_low = false;

            // 1. Reach `ArmedLatched` at full throttle (`1.0` -> `480_000` / `48_000`):
            apply_cmd(
                &mut seq,
                &mut pe6_low,
                &mut tim5,
                &mut tim8,
                &mut tim4,
                true,
                &[1.0; 9],
            );
            assert!(!pe6_low);
            tim5.hardware_rollover_uev();
            tim8.hardware_rollover_uev();
            tim4.hardware_rollover_uev();
            pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
            assert!(pe6_low);
            assert_eq!(seq.state(), ArmLatchState::ArmedLatched);
            assert_eq!(tim5.active, [480_000; 4]);
            assert_eq!(tim8.active, [48_000; 4]);
            assert_eq!(tim4.active, [48_000]);

            // 2. Mid-period disarm (`armed = false`) BEFORE any timer rolls over:
            //    `PE6` MUST release immediately, `state()` transitions to `Disarmed`, and disarmed
            //    duties are written into preload while active shadow registers still hold `2_000 us`.
            apply_cmd(
                &mut seq,
                &mut pe6_low,
                &mut tim5,
                &mut tim8,
                &mut tim4,
                false,
                &[0.0; 9],
            );
            assert!(
                !pe6_low,
                "Disarm from ArmedLatched MUST release PE6 immediately"
            );
            assert_eq!(seq.state(), ArmLatchState::Disarmed);
            assert_eq!(tim5.preload, [216_000; 4]);
            assert_eq!(tim5.active, [480_000; 4]);
            assert!(!seq.poll_timer_updates([true, true, true]));

            // 3. Re-arm at idle (`[0.0; 9]`) within the same PWM period while active shadow
            //    registers STILL hold `480_000` / `48_000` (`2_000 us`):
            tim5.uif = true; // stale pre-rearm UIF must be cleared on stage!
            apply_cmd(
                &mut seq,
                &mut pe6_low,
                &mut tim5,
                &mut tim8,
                &mut tim4,
                true,
                &[0.0; 9],
            );
            assert!(!pe6_low);
            pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
            assert!(!pe6_low, "Stale UIF cleared on re-arm");

            // Partial rollovers (`TIM5`, then `TIM8`) MUST keep `PE6` high-Z while `TIM4` still holds `48_000`:
            tim5.hardware_rollover_uev();
            pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
            assert!(!pe6_low);
            assert_eq!(tim4.active, [48_000]);

            tim8.hardware_rollover_uev();
            pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
            assert!(!pe6_low);
            assert_eq!(tim4.active, [48_000]);

            // Final bank (`TIM4`) rolls over (`24_000`): all 3 banks now hold idle (`1_000 us`), `PE6` goes LOW!
            tim4.hardware_rollover_uev();
            pe6_low = seq.poll_timer_updates([tim5.take_uif(), tim8.take_uif(), tim4.take_uif()]);
            assert!(pe6_low);
            assert_eq!(seq.state(), ArmLatchState::ArmedLatched);
            assert_eq!(tim5.active, [240_000; 4]);
            assert_eq!(tim8.active, [24_000; 4]);
            assert_eq!(tim4.active, [24_000]);
        }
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

    // spec: actuator-pwm / Pre-parameter universal zero-pulse configuration and per-domain PWM rate selection
    #[test]
    fn two_phase_zero_safe_to_domain_reconfigure_holds_pins_low_until_rollover() {
        // Phase 1 (pre-parameter load): `all_zero_safe()` starts at `ARR = 2_499` (`max_duty = 2_500`)
        // and must emit strictly zero high ticks across multiple rollovers.
        let safe_cfg = ActuatorConfig::all_zero_safe();
        let phase1_arr = u32::from(safe_cfg.period_us) - 1;
        let phase1_duties =
            safe_cfg.disarmed_duties(&[u32::from(safe_cfg.period_us); ACTUATOR_CHANNELS]);

        let mut m = Rm0433UpcountPwmModel::new_stopped(phase1_arr);
        m.preload_ccr = [
            phase1_duties[0],
            phase1_duties[1],
            phase1_duties[2],
            phase1_duties[3],
        ];
        m.software_ug();
        m.cnt = inactive_boot_counter(phase1_arr);
        m.ccxe = [true; 4];
        m.moe = true;
        m.cen = true;

        for _ in 0..(2 * (phase1_arr + 1)) {
            m.tick_clock();
            for ch in 0..4 {
                assert!(
                    !m.pin_high(ch),
                    "Phase 1 pre-param pins must remain 0 V LOW"
                );
            }
        }

        // Phase 2 (post-parameter load for Rover/SurfaceBoat): stop bank, latch 0 CCR, disconnect
        // CCxE, switch period to `20_000 us` (`50 Hz`), stage `1_500 us` neutral on Ch 0..=1 and
        // `0` on Ch 2..=3, run `UG = 1`, park `CNT = inactive_boot_counter(arr)`, re-enable CCxE + CEN.
        let surface_cfg = crate::mixer::domain_actuator_config(bbwire::VehicleDomain::Rover);
        assert_eq!(surface_cfg.pwm_hz(), 50);
        let phase2_max_duty = u32::from(surface_cfg.period_us);
        let phase2_arr = phase2_max_duty - 1;
        let phase2_duties = surface_cfg.disarmed_duties(&[phase2_max_duty; ACTUATOR_CHANNELS]);

        m.cen = false;
        m.preload_ccr = [0; 4];
        m.software_ug();
        m.ccxe = [false; 4];
        m.arr = phase2_arr;
        m.preload_ccr = [
            phase2_duties[0],
            phase2_duties[1],
            phase2_duties[2],
            phase2_duties[3],
        ];
        m.software_ug();
        m.cnt = inactive_boot_counter(phase2_arr);

        for ch_enable in 0..4 {
            m.ccxe[ch_enable] = true;
            for ch in 0..4 {
                assert!(
                    !m.pin_high(ch),
                    "Phase 2 reconfigure must keep pins LOW while stopped before CEN=1"
                );
            }
        }

        m.cen = true;
        let mut high_ticks = [0_u32; 4];
        for _ in 1..=(phase2_arr + 1) {
            m.tick_clock();
            for (ch, count) in high_ticks.iter_mut().enumerate() {
                if m.pin_high(ch) {
                    *count += 1;
                }
            }
        }
        assert_eq!(high_ticks, [1_500, 1_500, 0, 0]);
    }

    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: Safe-pins-first `panic` / `HardFault` reset handlers, control-loop-only `IWDG1` supervision, and `RCC.RSR` reset-reason reporting
    #[test]
    fn stack_guard_32kb_traps_oversized_frames_where_1kb_underflows_unmapped_sram() {
        let sram_base = 0x2400_0000_u32;
        let hw_frame = CORTEX_M7_FPU_EXCEPTION_FRAME_BYTES; // 104 B worst-case FPU frame

        // Independent arithmetic check: any single-instruction `sub sp` frame larger than
        // `(1_024 - 104) = 920` B from `_stack_end` underflows `< 0x2400_0000` under a 1 KB guard,
        // including the real `0x670` (1_648 B), `0x840` (2_112 B), and `0x958` (2_392 B) frames
        // emitted in firmware ELFs:
        for oversized_frame in [921_u32, 0x670, 0x840, 0x958, 16_384] {
            assert_eq!(
                evaluate_stack_overflow_guard(
                    sram_base,
                    1_024,
                    63 * 1024,
                    sram_base + 1_024,
                    oversized_frame,
                    hw_frame,
                ),
                StackOverflowOutcome::UnmappedUnderflowLockup,
            );

            // Under the 32 KB (`0x8000`) guard (`_stack_end = 0x2400_8000`), the exact same frames
            // trap inside mapped SRAM `[0x2400_0000, 0x2400_8000)` AND keep `post_hw_stack_sp >= 0x2400_0000`:
            let expected_fault_sp = (sram_base + STACK_GUARD_SIZE_BYTES) - oversized_frame;
            let expected_post_hw_sp = expected_fault_sp - hw_frame;
            assert!(expected_fault_sp < sram_base + STACK_GUARD_SIZE_BYTES);
            assert!(expected_post_hw_sp >= sram_base);
            assert_eq!(
                evaluate_stack_overflow_guard(
                    sram_base,
                    STACK_GUARD_SIZE_BYTES,
                    STACK_USABLE_BYTES,
                    sram_base + STACK_GUARD_SIZE_BYTES,
                    oversized_frame,
                    hw_frame,
                ),
                StackOverflowOutcome::TrappedInMappedGuard {
                    fault_sp: expected_fault_sp,
                    post_hw_stack_sp: expected_post_hw_sp,
                },
            );
        }

        // Exact boundary checks on the 32 KB guard (`max_trappable = 32_768 - 104 = 32_664` B):
        let stack_end = sram_base + STACK_GUARD_SIZE_BYTES;
        let stack_start = stack_end + STACK_USABLE_BYTES;
        assert_eq!(stack_end, 0x2400_8000);
        assert_eq!(stack_start, 0x2401_8000);
        assert_eq!(
            evaluate_stack_overflow_guard(
                sram_base,
                STACK_GUARD_SIZE_BYTES,
                STACK_USABLE_BYTES,
                stack_start,
                2_392,
                hw_frame,
            ),
            StackOverflowOutcome::WithinUsableStack,
        );
        assert_eq!(
            evaluate_stack_overflow_guard(
                sram_base,
                STACK_GUARD_SIZE_BYTES,
                STACK_USABLE_BYTES,
                stack_end + 2_392,
                2_392,
                hw_frame,
            ),
            StackOverflowOutcome::WithinUsableStack,
        );
        assert_eq!(
            evaluate_stack_overflow_guard(
                sram_base,
                STACK_GUARD_SIZE_BYTES,
                STACK_USABLE_BYTES,
                stack_end,
                1,
                hw_frame,
            ),
            StackOverflowOutcome::TrappedInMappedGuard {
                fault_sp: stack_end - 1,
                post_hw_stack_sp: stack_end - 1 - hw_frame,
            },
        );
        assert_eq!(
            evaluate_stack_overflow_guard(
                sram_base,
                STACK_GUARD_SIZE_BYTES,
                STACK_USABLE_BYTES,
                stack_end,
                STACK_GUARD_SIZE_BYTES - hw_frame,
                hw_frame,
            ),
            StackOverflowOutcome::TrappedInMappedGuard {
                fault_sp: sram_base + hw_frame,
                post_hw_stack_sp: sram_base,
            },
        );
        assert_eq!(
            evaluate_stack_overflow_guard(
                sram_base,
                STACK_GUARD_SIZE_BYTES,
                STACK_USABLE_BYTES,
                stack_end,
                STACK_GUARD_SIZE_BYTES - hw_frame + 1,
                hw_frame,
            ),
            StackOverflowOutcome::UnmappedUnderflowLockup,
        );
        // Invalid `sp_before` outside `[stack_end, stack_start]` and `u32` wrap fail closed:
        for bad_sp in [stack_end - 1, stack_start + 1] {
            assert_eq!(
                evaluate_stack_overflow_guard(
                    sram_base,
                    STACK_GUARD_SIZE_BYTES,
                    STACK_USABLE_BYTES,
                    bad_sp,
                    16,
                    hw_frame,
                ),
                StackOverflowOutcome::UnmappedUnderflowLockup,
            );
        }
        assert_eq!(
            evaluate_stack_overflow_guard(u32::MAX, 32_768, 65_536, u32::MAX, 16, hw_frame),
            StackOverflowOutcome::UnmappedUnderflowLockup,
        );
    }

    // spec: openspec/specs/firmware-bsp/spec.md#Requirement: Safe-pins-first `panic` / `HardFault` reset handlers, control-loop-only `IWDG1` supervision, and `RCC.RSR` reset-reason reporting
    #[test]
    fn panic_rtt_nonblocking_policy_never_spins_on_full_blocking_flagged_ring_before_watchdog() {
        // Independent loop oracle matching `defmt-rtt` 1.3.1 `Channel::write_all`:
        let sim_defmt_rtt_write_all = |disable_blocking: bool,
                                       flags: u32,
                                       buf_size: usize,
                                       free_bytes: usize,
                                       msg_bytes: usize|
         -> RttPanicWriteOutcome {
            let mut rem = msg_bytes;
            let mut passes = 0_usize;
            let host_connected = (flags & 0b11) == RTT_MODE_BLOCK_IF_FULL;
            let use_nonblocking = disable_blocking || !host_connected;
            let mut avail = if buf_size == 0 {
                0
            } else {
                free_bytes.min(buf_size - 1)
            };
            while rem > 0 {
                let consumed = if use_nonblocking {
                    rem.min(buf_size)
                } else if avail == 0 {
                    0
                } else {
                    let n = rem.min(avail);
                    avail -= n;
                    n
                };
                if consumed == 0 {
                    return RttPanicWriteOutcome::SpinsWaitingForHost;
                }
                rem -= consumed;
                passes += 1;
            }
            RttPanicWriteOutcome::BoundedProgress {
                write_passes: passes,
            }
        };

        let buf_size = 64_usize;
        // Pre-watchdog panic scenario: probe wrote `RTT_MODE_BLOCK_IF_FULL` (`2` or masked `0b110`),
        // disconnected, and the up-ring has `free_bytes < msg_bytes` (`0`, `12`, `47` vs `48` B):
        for flags in [RTT_MODE_BLOCK_IF_FULL, 0b100 | RTT_MODE_BLOCK_IF_FULL] {
            for free_bytes in [0_usize, 12, 47] {
                assert_eq!(
                    evaluate_rtt_panic_write(false, flags, buf_size, free_bytes, 48),
                    RttPanicWriteOutcome::SpinsWaitingForHost,
                );
                assert_eq!(
                    evaluate_rtt_panic_write(true, flags, buf_size, free_bytes, 48),
                    RttPanicWriteOutcome::BoundedProgress { write_passes: 1 },
                );
                for disable in [false, true] {
                    assert_eq!(
                        evaluate_rtt_panic_write(disable, flags, buf_size, free_bytes, 48),
                        sim_defmt_rtt_write_all(disable, flags, buf_size, free_bytes, 48),
                    );
                }
            }
        }

        // Multi-wrap `nonblocking_write` (`BUF_SIZE` chunks without consulting read cursor):
        for (msg_bytes, expected_passes) in [
            (0_usize, 0_usize),
            (1, 1),
            (64, 1),
            (65, 2),
            (128, 2),
            (129, 3),
        ] {
            let expected = RttPanicWriteOutcome::BoundedProgress {
                write_passes: expected_passes,
            };
            assert_eq!(
                evaluate_rtt_panic_write(true, RTT_MODE_BLOCK_IF_FULL, buf_size, 0, msg_bytes),
                expected,
            );
            assert_eq!(
                sim_defmt_rtt_write_all(true, RTT_MODE_BLOCK_IF_FULL, buf_size, 0, msg_bytes),
                expected,
            );
        }

        // Exact `available_buffer_size` ceiling (`buf_size - 1 = 63`), empty message, zero `buf_size`,
        // and non-blocking mode flags (`0`, `1`, `3`):
        assert_eq!(
            evaluate_rtt_panic_write(false, RTT_MODE_BLOCK_IF_FULL, 0, 0, 0),
            RttPanicWriteOutcome::BoundedProgress { write_passes: 0 },
        );
        assert_eq!(
            evaluate_rtt_panic_write(true, 0, 0, 0, 1),
            RttPanicWriteOutcome::SpinsWaitingForHost,
        );
        assert_eq!(
            evaluate_rtt_panic_write(false, RTT_MODE_BLOCK_IF_FULL, buf_size, 64, 63),
            RttPanicWriteOutcome::BoundedProgress { write_passes: 1 },
        );
        assert_eq!(
            evaluate_rtt_panic_write(false, RTT_MODE_BLOCK_IF_FULL, buf_size, 64, 64),
            RttPanicWriteOutcome::SpinsWaitingForHost,
        );
        assert_eq!(
            evaluate_rtt_panic_write(false, RTT_MODE_BLOCK_IF_FULL, buf_size, 48, 48),
            RttPanicWriteOutcome::BoundedProgress { write_passes: 1 },
        );
        for nonblocking_flag in [0_u32, 1, 3] {
            assert_eq!(
                evaluate_rtt_panic_write(false, nonblocking_flag, buf_size, 0, 48),
                RttPanicWriteOutcome::BoundedProgress { write_passes: 1 },
            );
        }
    }

    // spec: actuator-pwm / Pre-parameter universal zero-pulse configuration and per-domain PWM rate selection
    #[test]
    fn free_running_pwm_preserves_neutral_pulse_across_core_halt_and_unchanged_saves() {
        use crate::imu::BoardRotation;
        use crate::mixer::domain_actuator_config;
        use crate::param::{BootParamState, BootParamStatus, ParamBlock};
        use bbwire::VehicleDomain;

        let rover_cfg = domain_actuator_config(VehicleDomain::Rover);
        let arr = u32::from(rover_cfg.period_us) - 1; // 19_999 (20_000 us = 50 Hz)
        let neutral_ccr = 1_500_u32;

        let make_running_surface_bank = || {
            let mut m = Rm0433UpcountPwmModel::new_stopped(arr);
            m.preload_ccr = [neutral_ccr, neutral_ccr, 0, 0];
            m.software_ug();
            m.cnt = inactive_boot_counter(arr);
            m.ccxe = [true; 4];
            m.moe = true;
            m.cen = true;
            m
        };

        // Part A (Finding 4): SWD breakpoint occurs mid-pulse at `t = 700` (`CNT = 699 < 1_500`,
        // pin HIGH) and holds the CPU halted for `50_000 us` (`2.5` full 50 Hz frames).
        // - If `DBGMCU` froze the timer counter (`cen_during_halt = false`), the pin stays stuck
        //   HIGH for `700 + 50_000 + 800 = 51_500 us` (full-throttle saturation / runaway!).
        // - Keeping PWM timers free-running (`cen_during_halt = true`, freezing only `IWDG`)
        //   completes the exact `1_500 us` neutral pulse on schedule across every 20_000 us period!
        let measure_max_pulse_under_halt = |freeze_timer_on_halt: bool| -> u32 {
            let mut m = make_running_surface_bank();
            let mut cur_high = 0_u32;
            let mut max_high = 0_u32;
            for wall_us in 1..=70_000_u32 {
                let cpu_halted = (701..=50_700).contains(&wall_us);
                if !(cpu_halted && freeze_timer_on_halt) {
                    m.tick_clock();
                }
                if m.pin_high(0) {
                    cur_high += 1;
                    max_high = max_high.max(cur_high);
                } else {
                    cur_high = 0;
                }
            }
            max_high
        };
        assert_eq!(measure_max_pulse_under_halt(true), 51_500);
        assert_eq!(measure_max_pulse_under_halt(false), neutral_ccr);

        // Part B (Finding 5): Mid-pulse parameter saves (`CNT == 700`, pin HIGH) while disarmed:
        // - Unchanged Rover save and unrelated `imu_rotation` edit MUST yield `None` from
        //   `disarmed_reconfigure_target`, performing `0` timer stops and preserving the exact
        //   `1_500 us` active pulse without truncation.
        let mut m = make_running_surface_bank();
        let mut cur_cfg = rover_cfg;
        let mut reconfigure_ops = 0_u32;
        let mut pulse_widths_observed = [0_u32; 2];
        let mut pulse_idx = 0_usize;
        let mut cur_high = 0_u32;

        let mut boot_state = BootParamState {
            active_params: ParamBlock {
                vehicle_domain: 1,
                actuator_pwm_hz: 50,
                ..ParamBlock::default()
            },
            actuator_config: rover_cfg,
            status: BootParamStatus::Loaded {
                generation: 1,
                formatted_fresh: false,
                corrupt_slots_skipped: 0,
            },
        };

        for step in 1..=(2 * (arr + 1)) {
            m.tick_clock();
            // Trigger identical save at `step == 700` (mid first pulse) and unrelated IMU rotation
            // save at `step == 20_700` (mid second pulse):
            if step == 700 {
                if let Some(next_cfg) =
                    boot_state.disarmed_reconfigure_target(&cur_cfg, false, true)
                {
                    reconfigure_ops += 1;
                    m.cen = false;
                    m.preload_ccr = [0; 4];
                    m.software_ug();
                    cur_cfg = next_cfg;
                }
            } else if step == 20_700 {
                boot_state.active_params.imu_rotation = BoardRotation::Identity;
                boot_state.actuator_config = domain_actuator_config(
                    crate::param::decode_vehicle_domain(boot_state.active_params.vehicle_domain),
                );
                if let Some(next_cfg) =
                    boot_state.disarmed_reconfigure_target(&cur_cfg, false, true)
                {
                    reconfigure_ops += 1;
                    m.cen = false;
                    m.preload_ccr = [0; 4];
                    m.software_ug();
                    cur_cfg = next_cfg;
                }
            }

            if m.pin_high(0) {
                cur_high += 1;
            } else if cur_high > 0 {
                pulse_widths_observed[pulse_idx] = cur_high;
                pulse_idx += 1;
                cur_high = 0;
            }
        }
        assert_eq!(reconfigure_ops, 0);
        assert_eq!(pulse_widths_observed, [1_500, 1_500]);

        // Genuine `Rover -> Quadcopter` change triggers exactly 1 clean disarmed reconfigure:
        boot_state.active_params.vehicle_domain = 0;
        boot_state.actuator_config = domain_actuator_config(VehicleDomain::Quadcopter);
        let next = boot_state
            .disarmed_reconfigure_target(&cur_cfg, false, true)
            .expect("domain change must reconfigure disarmed timers");
        assert_eq!(next.pwm_hz(), 400);
    }
}
