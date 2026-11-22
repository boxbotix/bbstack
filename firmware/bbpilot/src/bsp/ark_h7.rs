// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Board Support Package for the `ARK Electronics FPV` (`STM32H743IIK6`).
//!
//! Pin map provenance: ARK Electronics `ARK FPV` hardware documentation and
//! BSD-3-Clause `PX4/PX4-Autopilot` (`boards/ark/fpv/`), documented in `docs/BOOTSTRAP.md`.

use bbcore::actuator::{
    ACTUATOR_CHANNELS, ACTUATOR_TIMER_BANKS, ActuatorConfig, ArmLatchState, DEFAULT_PWM_HZ,
    PreloadArmSequencer, inactive_boot_counter,
};
use embassy_stm32::Peri;
use embassy_stm32::gpio::{Flex, Level, Output, OutputType, Pull, Speed};
use embassy_stm32::peripherals;
use embassy_stm32::rcc::{PllMul, PllPreDiv};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::{CountingMode, OutputCompareMode, RoundTo, Timer};
use embassy_stm32::timer::simple_pwm::PwmPin;
use embassy_stm32::timer::{
    Ch1, Ch2, Ch3, Ch4, Channel, GeneralInstance4Channel, GeneralInstance32bit4Channel,
};

pub const BOARD_NAME: &str = "ARK Electronics FPV H7 (STM32H743IIK6)";

/// `ARK FPV` external crystal frequency (`PH0`/`PH1` = `16 MHz`).
pub const HSE_FREQ_HZ: u32 = 16_000_000;

/// Active-low onboard RGB status LEDs (`PE3` Red, `PE4` Green, `PE5` Blue).
pub struct StatusLeds {
    red: Output<'static>,
    green: Output<'static>,
    blue: Output<'static>,
}

impl StatusLeds {
    fn new_off(
        pe3: Peri<'static, peripherals::PE3>,
        pe4: Peri<'static, peripherals::PE4>,
        pe5: Peri<'static, peripherals::PE5>,
    ) -> Self {
        // Active-low (`nLED_*`): `Level::High` keeps all LEDs OFF at boot.
        Self {
            red: Output::new(pe3, Level::High, Speed::Low),
            green: Output::new(pe4, Level::High, Speed::Low),
            blue: Output::new(pe5, Level::High, Speed::Low),
        }
    }

    pub fn set_red(&mut self, on: bool) {
        if on {
            self.red.set_low();
        } else {
            self.red.set_high();
        }
    }

    pub fn set_green(&mut self, on: bool) {
        if on {
            self.green.set_low();
        } else {
            self.green.set_high();
        }
    }

    pub fn set_blue(&mut self, on: bool) {
        if on {
            self.blue.set_low();
        } else {
            self.blue.set_high();
        }
    }

    pub fn toggle_blue(&mut self) {
        self.blue.toggle();
    }
}

/// Private hardware arming interlock on `PE6` (`nARMED`).
///
/// Kept private inside [`Board`] so external callers cannot bypass [`PreloadArmSequencer`] and
/// assert `PE6` LOW before all three PWM timers (`TIM5`, `TIM8`, `TIM4`) have latched their
/// newly staged compare values on a post-staging Update Event (`UEV`).
struct ArmInterlock {
    pin: Flex<'static>,
    pin_driven_low: bool,
}

impl ArmInterlock {
    fn new_disarmed(pe6: Peri<'static, peripherals::PE6>) -> Self {
        let mut pin = Flex::new(pe6);
        pin.set_as_input(Pull::None);
        Self {
            pin,
            pin_driven_low: false,
        }
    }

    #[must_use]
    const fn is_driven_low(&self) -> bool {
        self.pin_driven_low
    }

    fn set_drive_low(&mut self, drive_low: bool) {
        if drive_low {
            if !self.pin_driven_low {
                self.pin.set_low();
                self.pin.set_as_output(Speed::Low);
                self.pin_driven_low = true;
            }
        } else if self.pin_driven_low {
            self.pin.set_as_input(Pull::None);
            self.pin_driven_low = false;
        }
    }
}

/// Trait writing the stopped timer counter (`CNT`) across both 16-bit (`TIM4`, `TIM8`) and 32-bit
/// (`TIM5`) timers so `PwmBank::new_disarmed` can park `CNT = ARR` (`inactive_boot_counter`) prior
/// to enabling `CCxE` and `MOE`.
trait ParkStoppedCounter: GeneralInstance4Channel {
    fn park_counter_at(timer: &Timer<'static, Self>, cnt: u32);
}

impl ParkStoppedCounter for peripherals::TIM5 {
    #[inline]
    fn park_counter_at(timer: &Timer<'static, Self>, cnt: u32) {
        fn write_32<T: GeneralInstance32bit4Channel>(t: &Timer<'static, T>, val: u32) {
            t.regs_gp32().cnt().write_value(val);
        }
        write_32(timer, cnt);
    }
}

impl ParkStoppedCounter for peripherals::TIM8 {
    #[inline]
    fn park_counter_at(timer: &Timer<'static, Self>, cnt: u32) {
        let cnt16 = u16::try_from(cnt).unwrap_or(u16::MAX);
        timer.regs_core().cnt().write(|r| r.set_cnt(cnt16));
    }
}

impl ParkStoppedCounter for peripherals::TIM4 {
    #[inline]
    fn park_counter_at(timer: &Timer<'static, Self>, cnt: u32) {
        let cnt16 = u16::try_from(cnt).unwrap_or(u16::MAX);
        timer.regs_core().cnt().write(|r| r.set_cnt(cnt16));
    }
}

/// Low-level hardware PWM timer bank owning its `Timer<T>` and `PwmPin` guards directly so boot
/// initialization:
/// 1. Transfers `PSC`, `ARR`, and disarmed `CCRx` preload values into active shadow registers via
///    `generate_update_event()` (`UG = 1`) while `CCxE = 0` and `CEN = 0`;
/// 2. Parks the stopped counter at `CNT = ARR` (`inactive_boot_counter(max_compare)`) so in
///    edge-aligned `PWM Mode 1` (`CNT < CCR`), every channel output evaluates **inactive LOW**
///    throughout `CCxE` / `MOE` enable writes and any intervening interrupt latency before `CEN = 1`;
/// 3. Starts `CEN = 1`, rolling `ARR -> 0` on the next clock tick to begin an exact, deterministic
///    first disarmed pulse (`900 us`) with zero software-latency stretch.
struct PwmBank<T: ParkStoppedCounter> {
    timer: Timer<'static, T>,
    max_duty: u32,
    _ch1: Option<PwmPin<'static, T, Ch1>>,
    _ch2: Option<PwmPin<'static, T, Ch2>>,
    _ch3: Option<PwmPin<'static, T, Ch3>>,
    _ch4: Option<PwmPin<'static, T, Ch4>>,
}

impl<T: ParkStoppedCounter> PwmBank<T> {
    #[allow(clippy::too_many_arguments)]
    fn new_disarmed(
        tim: Peri<'static, T>,
        ch1: Option<PwmPin<'static, T, Ch1>>,
        ch2: Option<PwmPin<'static, T, Ch2>>,
        ch3: Option<PwmPin<'static, T, Ch3>>,
        ch4: Option<PwmPin<'static, T, Ch4>>,
        freq: Hertz,
        config: &ActuatorConfig,
        channel_profiles: [Option<usize>; 4],
    ) -> Self {
        let timer = Timer::new(tim);
        timer.stop();
        timer.set_counting_mode(CountingMode::EdgeAlignedUp);
        timer.set_frequency(freq, RoundTo::Slower);
        timer.set_autoreload_preload(true);

        let max_compare: u32 = timer.get_max_compare_value().into();
        let max_duty = max_compare.saturating_add(1);

        let raw_channels = [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4];
        for (idx, &ch) in raw_channels.iter().enumerate() {
            timer.set_output_compare_mode(ch, OutputCompareMode::PwmMode1);
            timer.set_output_compare_preload(ch, true);
            let duty = match channel_profiles[idx] {
                Some(out_idx) => bbcore::actuator::channel_duty(
                    config.profiles[out_idx],
                    false,
                    0.0,
                    config.period_us,
                    max_duty,
                ),
                None => 0,
            };
            Self::write_ccr(&timer, ch, duty.min(max_duty));
        }

        // 1. Transfer PSC, ARR, and disarmed CCRx preload values into active shadow registers.
        timer.generate_update_event();
        // 2. Park stopped CNT at ARR (`inactive_boot_counter(max_compare)`) AFTER `UG=1` (which
        //    resets CNT to 0) so `CNT < CCR` is FALSE when `CCxE`/`MOE` expose the pins!
        T::park_counter_at(&timer, inactive_boot_counter(max_compare));
        let _ = timer.clear_update_interrupt();

        if ch1.is_some() {
            timer.enable_channel(Channel::Ch1, true);
        }
        if ch2.is_some() {
            timer.enable_channel(Channel::Ch2, true);
        }
        if ch3.is_some() {
            timer.enable_channel(Channel::Ch3, true);
        }
        if ch4.is_some() {
            timer.enable_channel(Channel::Ch4, true);
        }
        timer.enable_outputs(); // Sets BDTR.MOE on advanced timer TIM8 while CNT == ARR (inactive).
        timer.start();

        Self {
            timer,
            max_duty,
            _ch1: ch1,
            _ch2: ch2,
            _ch3: ch3,
            _ch4: ch4,
        }
    }

    #[inline]
    fn write_ccr(timer: &Timer<'static, T>, ch: Channel, duty: u32) {
        let clamped: T::Word = duty
            .try_into()
            .unwrap_or_else(|_| timer.get_max_compare_value());
        timer.set_compare_value(ch, clamped);
    }

    #[inline]
    fn stage_channel(&self, ch: Channel, duty: u32) {
        Self::write_ccr(&self.timer, ch, duty.min(self.max_duty));
    }

    #[inline]
    fn clear_uif(&self) -> bool {
        self.timer.clear_update_interrupt()
    }
}

/// 9-channel hardware timer PWM output bank across `PWM UART4` (Ch 1–4) and `PWM EXTRA` (Ch 5–9).
///
/// Connector & channel mapping (`docs/BOOTSTRAP.md`):
/// - **8-pin JST-GH `PWM UART4` (Pins 4–7 -> `TIM5`):**
///   - Ch 1: `PI0` (`TIM5_CH4`)
///   - Ch 2: `PH12` (`TIM5_CH3`)
///   - Ch 3: `PH11` (`TIM5_CH2`)
///   - Ch 4: `PH10` (`TIM5_CH1`)
/// - **6-pin JST-SH `PWM EXTRA` (Pins 1–4 -> `TIM8`, Pin 5 -> `TIM4`):**
///   - Ch 5: `PI5` (`TIM8_CH1`)
///   - Ch 6: `PI6` (`TIM8_CH2`)
///   - Ch 7: `PI7` (`TIM8_CH3`)
///   - Ch 8: `PI2` (`TIM8_CH4`)
///   - Ch 9: `PD12` (`TIM4_CH1`)
pub struct ActuatorOutputs {
    config: ActuatorConfig,
    max_duties: [u32; ACTUATOR_CHANNELS],
    tim5: PwmBank<peripherals::TIM5>,
    tim8: PwmBank<peripherals::TIM8>,
    tim4: PwmBank<peripherals::TIM4>,
}

impl ActuatorOutputs {
    #[allow(clippy::too_many_arguments)]
    fn new_disarmed(
        config: ActuatorConfig,
        tim5: Peri<'static, peripherals::TIM5>,
        pi0: Peri<'static, peripherals::PI0>,
        ph12: Peri<'static, peripherals::PH12>,
        ph11: Peri<'static, peripherals::PH11>,
        ph10: Peri<'static, peripherals::PH10>,
        tim8: Peri<'static, peripherals::TIM8>,
        pi5: Peri<'static, peripherals::PI5>,
        pi6: Peri<'static, peripherals::PI6>,
        pi7: Peri<'static, peripherals::PI7>,
        pi2: Peri<'static, peripherals::PI2>,
        tim4: Peri<'static, peripherals::TIM4>,
        pd12: Peri<'static, peripherals::PD12>,
    ) -> Self {
        let freq = Hertz(DEFAULT_PWM_HZ);

        // TIM5 channels map inversely to ARK FPV outputs 1..=4: CH1=Out4(idx 3), CH2=Out3(idx 2), CH3=Out2(idx 1), CH4=Out1(idx 0).
        let bank_tim5 = PwmBank::new_disarmed(
            tim5,
            Some(PwmPin::new(ph10, OutputType::PushPull)),
            Some(PwmPin::new(ph11, OutputType::PushPull)),
            Some(PwmPin::new(ph12, OutputType::PushPull)),
            Some(PwmPin::new(pi0, OutputType::PushPull)),
            freq,
            &config,
            [Some(3), Some(2), Some(1), Some(0)],
        );

        // TIM8 channels map 1:1 to ARK FPV outputs 5..=8: CH1=Out5(idx 4)..CH4=Out8(idx 7).
        let bank_tim8 = PwmBank::new_disarmed(
            tim8,
            Some(PwmPin::new(pi5, OutputType::PushPull)),
            Some(PwmPin::new(pi6, OutputType::PushPull)),
            Some(PwmPin::new(pi7, OutputType::PushPull)),
            Some(PwmPin::new(pi2, OutputType::PushPull)),
            freq,
            &config,
            [Some(4), Some(5), Some(6), Some(7)],
        );

        // TIM4_CH1 maps to ARK FPV output 9 (idx 8) on PD12.
        let bank_tim4 = PwmBank::new_disarmed(
            tim4,
            Some(PwmPin::new(pd12, OutputType::PushPull)),
            None,
            None,
            None,
            freq,
            &config,
            [Some(8), None, None, None],
        );

        let max_duties = [
            bank_tim5.max_duty,
            bank_tim5.max_duty,
            bank_tim5.max_duty,
            bank_tim5.max_duty,
            bank_tim8.max_duty,
            bank_tim8.max_duty,
            bank_tim8.max_duty,
            bank_tim8.max_duty,
            bank_tim4.max_duty,
        ];

        Self {
            config,
            max_duties,
            tim5: bank_tim5,
            tim8: bank_tim8,
            tim4: bank_tim4,
        }
    }

    #[must_use]
    pub const fn max_duties(&self) -> &[u32; ACTUATOR_CHANNELS] {
        &self.max_duties
    }

    fn stage_duties(&mut self, duties: &[u32; ACTUATOR_CHANNELS]) {
        // TIM5: Out1=CH4(PI0), Out2=CH3(PH12), Out3=CH2(PH11), Out4=CH1(PH10)
        self.tim5.stage_channel(Channel::Ch4, duties[0]);
        self.tim5.stage_channel(Channel::Ch3, duties[1]);
        self.tim5.stage_channel(Channel::Ch2, duties[2]);
        self.tim5.stage_channel(Channel::Ch1, duties[3]);

        // TIM8: Out5=CH1(PI5), Out6=CH2(PI6), Out7=CH3(PI7), Out8=CH4(PI2)
        self.tim8.stage_channel(Channel::Ch1, duties[4]);
        self.tim8.stage_channel(Channel::Ch2, duties[5]);
        self.tim8.stage_channel(Channel::Ch3, duties[6]);
        self.tim8.stage_channel(Channel::Ch4, duties[7]);

        // TIM4: Out9=CH1(PD12)
        self.tim4.stage_channel(Channel::Ch1, duties[8]);
    }

    fn clear_all_uif(&self) {
        let _ = self.tim5.clear_uif();
        let _ = self.tim8.clear_uif();
        let _ = self.tim4.clear_uif();
    }

    fn take_bank_uifs(&self) -> [bool; ACTUATOR_TIMER_BANKS] {
        [
            self.tim5.clear_uif(),
            self.tim8.clear_uif(),
            self.tim4.clear_uif(),
        ]
    }
}

/// Typed `ARK FPV` board handle encapsulating `StatusLeds`, private `PE6` `nARMED` interlock,
/// [`PreloadArmSequencer`], and the 9-channel `TIM5`/`TIM8`/`TIM4` PWM output banks.
pub struct Board {
    pub leds: StatusLeds,
    arm: ArmInterlock,
    sequencer: PreloadArmSequencer<ACTUATOR_TIMER_BANKS, ACTUATOR_CHANNELS>,
    actuators: ActuatorOutputs,
}

impl Board {
    #[must_use]
    pub const fn actuators(&self) -> &ActuatorOutputs {
        &self.actuators
    }

    #[must_use]
    pub const fn arm_latch_state(&self) -> ArmLatchState<ACTUATOR_TIMER_BANKS, ACTUATOR_CHANNELS> {
        self.sequencer.state()
    }

    /// Returns `true` ONLY when armed AND `PE6` (`nARMED`) has been asserted LOW after all three
    /// PWM timer banks (`TIM5`, `TIM8`, `TIM4`) confirmed a post-staging `UEV` rollover.
    #[must_use]
    pub const fn is_armed(&self) -> bool {
        self.arm.is_driven_low()
    }

    /// Stages normalized actuator setpoints without exposing stale pre-disarm or superseded active
    /// compares, while preserving arming progress under `1 kHz+` identical idle refreshes:
    /// - Disarm (`!armed`): immediately releases `PE6` high-Z BEFORE staging disarmed `CCRx` duties.
    /// - Initial arm or changed pending duty: keeps `PE6` high-Z, writes `CCRx` preload registers,
    ///   and clears stale `SR.UIF` flags across `TIM5`/`TIM8`/`TIM4`.
    /// - Identical pending duty refresh (`write_ccr_preload == false`): leaves `CCRx`, `SR.UIF`,
    ///   and collected rollover confirmations untouched so all three banks finish rolling over within
    ///   one `2_500 us` (`400 Hz`) period and [`Self::poll_arm_latch`] asserts `PE6` LOW on the first
    ///   subsequent poll (`<= 2_500 us + poll_period_us`, e.g. at `3_000 us` under `1 kHz` polling).
    pub fn apply_actuators(&mut self, armed: bool, cmds_norm: &[f32; ACTUATOR_CHANNELS]) {
        let duties = self
            .actuators
            .config
            .map_duties(armed, cmds_norm, &self.actuators.max_duties);
        let directive = self.sequencer.stage_command(armed, &duties);
        if !directive.drive_narmed_low {
            self.arm.set_drive_low(false);
        }
        if directive.write_ccr_preload {
            self.actuators.stage_duties(&duties);
        }
        if directive.clear_timer_uif_after_stage {
            self.actuators.clear_all_uif();
        }
        self.arm.set_drive_low(directive.drive_narmed_low);
    }

    /// Polls `SR.UIF` on `TIM5`, `TIM8`, and `TIM4` and drives `PE6` (`nARMED`) LOW once all three
    /// timer banks have latched their staged armed compare values into active shadow registers.
    pub fn poll_arm_latch(&mut self) -> bool {
        let uifs = self.actuators.take_bank_uifs();
        let drive_low = self.sequencer.poll_timer_updates(uifs);
        self.arm.set_drive_low(drive_low);
        drive_low
    }

    /// Forces `PE6` (`nARMED`) high-Z and stages disarmed pulse widths across all 9 PWM channels.
    pub fn enforce_disarmed(&mut self) {
        self.apply_actuators(false, &[0.0; ACTUATOR_CHANNELS]);
    }

    /// Toggles the disarmed heartbeat indicator (`nLED_BLUE`) while enforcing disarmed interlock state.
    pub fn heartbeat_disarmed(&mut self) {
        if self.is_armed() || !matches!(self.sequencer.state(), ArmLatchState::Disarmed) {
            self.enforce_disarmed();
        }
        self.leds.toggle_blue();
    }
}

/// Initializes the `ARK FPV` `480 MHz` (`VOS0`) clock tree (`16 MHz` HSE / `1` * `60` = `960 MHz` VCO),
/// locks `PE6` (`nARMED`) in high-Z disarmed mode, turns status LEDs off, and latches disarmed
/// pulse widths into active shadow registers with `CNT = ARR` (inactive LOW) across outputs 1–9
/// before enabling timer channels.
pub fn init() -> Board {
    let rcc = super::stm32h743_480mhz_clock_config(HSE_FREQ_HZ, PllPreDiv::DIV1, PllMul::MUL60);
    let p = embassy_stm32::init(rcc);

    // 1. Lock hardware arming line high-Z (DISARMED) before touching any actuator pin.
    let arm = ArmInterlock::new_disarmed(p.PE6);
    let leds = StatusLeds::new_off(p.PE3, p.PE4, p.PE5);

    // 2. Latch disarmed compare duties into active shadow registers with stopped CNT parked at ARR
    //    across TIM5, TIM8, and TIM4 before enabling channel outputs or starting counters.
    let actuators = ActuatorOutputs::new_disarmed(
        ActuatorConfig::ark_fpv_default(),
        p.TIM5,
        p.PI0,
        p.PH12,
        p.PH11,
        p.PH10,
        p.TIM8,
        p.PI5,
        p.PI6,
        p.PI7,
        p.PI2,
        p.TIM4,
        p.PD12,
    );

    defmt::info!(
        "ark_h7 init: nARMED=high-Z (disarmed={}us), max_duties=[tim5={}, tim8={}, tim4={}]",
        bbcore::actuator::DEFAULT_DISARMED_MOTOR_US,
        actuators.max_duties()[0],
        actuators.max_duties()[4],
        actuators.max_duties()[8],
    );

    Board {
        leds,
        arm,
        sequencer: PreloadArmSequencer::new_disarmed(),
        actuators,
    }
}
