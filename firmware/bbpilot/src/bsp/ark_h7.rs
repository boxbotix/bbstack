// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Board Support Package for the `ARK Electronics FPV` (`STM32H743IIK6`).
//!
//! Pin map provenance: ARK Electronics `ARK FPV` hardware documentation and
//! BSD-3-Clause `PX4/PX4-Autopilot` (`boards/ark/fpv/`), documented in `docs/BOOTSTRAP.md`.

use bbcore::actuator::{ACTUATOR_CHANNELS, ActuatorConfig, DEFAULT_PWM_HZ};
use embassy_stm32::Peri;
use embassy_stm32::gpio::{Flex, Level, Output, OutputType, Pull, Speed};
use embassy_stm32::peripherals;
use embassy_stm32::rcc::{PllMul, PllPreDiv};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::CountingMode;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm, SimplePwmChannel};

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

/// Hardware arming interlock on `PE6` (`nARMED`).
///
/// - **Disarmed (SAFE):** `PE6` is configured as a floating high-Z input (`Pull::None`) so the
///   board's external pull-up holds `nARMED` HIGH without push-pull rail contention.
/// - **Armed:** `PE6` preloads output-low (`ODR = 0`) before switching to push-pull output,
///   driving `nARMED` LOW cleanly.
pub struct ArmInterlock {
    pin: Flex<'static>,
    armed: bool,
}

impl ArmInterlock {
    fn new_disarmed(pe6: Peri<'static, peripherals::PE6>) -> Self {
        let mut pin = Flex::new(pe6);
        pin.set_as_input(Pull::None);
        Self { pin, armed: false }
    }

    #[must_use]
    pub const fn is_armed(&self) -> bool {
        self.armed
    }

    pub fn set_armed(&mut self, armed: bool) {
        if armed {
            self.pin.set_low();
            self.pin.set_as_output(Speed::Low);
        } else {
            self.pin.set_as_input(Pull::None);
        }
        self.armed = armed;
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
    out1_pi0: SimplePwmChannel<'static, peripherals::TIM5>,
    out2_ph12: SimplePwmChannel<'static, peripherals::TIM5>,
    out3_ph11: SimplePwmChannel<'static, peripherals::TIM5>,
    out4_ph10: SimplePwmChannel<'static, peripherals::TIM5>,
    out5_pi5: SimplePwmChannel<'static, peripherals::TIM8>,
    out6_pi6: SimplePwmChannel<'static, peripherals::TIM8>,
    out7_pi7: SimplePwmChannel<'static, peripherals::TIM8>,
    out8_pi2: SimplePwmChannel<'static, peripherals::TIM8>,
    out9_pd12: SimplePwmChannel<'static, peripherals::TIM4>,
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

        // TIM5 channels map inversely to ARK FPV outputs 1..=4: CH4=Ch1, CH3=Ch2, CH2=Ch3, CH1=Ch4.
        let pwm_tim5 = SimplePwm::new(
            tim5,
            Some(PwmPin::new(ph10, OutputType::PushPull)),
            Some(PwmPin::new(ph11, OutputType::PushPull)),
            Some(PwmPin::new(ph12, OutputType::PushPull)),
            Some(PwmPin::new(pi0, OutputType::PushPull)),
            freq,
            CountingMode::EdgeAlignedUp,
        );
        let tim5_chs = pwm_tim5.split();
        let mut out1_pi0 = tim5_chs.ch4;
        let mut out2_ph12 = tim5_chs.ch3;
        let mut out3_ph11 = tim5_chs.ch2;
        let mut out4_ph10 = tim5_chs.ch1;

        // TIM8 channels map 1:1 to ARK FPV outputs 5..=8: CH1=Ch5, CH2=Ch6, CH3=Ch7, CH4=Ch8.
        let pwm_tim8 = SimplePwm::new(
            tim8,
            Some(PwmPin::new(pi5, OutputType::PushPull)),
            Some(PwmPin::new(pi6, OutputType::PushPull)),
            Some(PwmPin::new(pi7, OutputType::PushPull)),
            Some(PwmPin::new(pi2, OutputType::PushPull)),
            freq,
            CountingMode::EdgeAlignedUp,
        );
        let tim8_chs = pwm_tim8.split();
        let mut out5_pi5 = tim8_chs.ch1;
        let mut out6_pi6 = tim8_chs.ch2;
        let mut out7_pi7 = tim8_chs.ch3;
        let mut out8_pi2 = tim8_chs.ch4;

        // TIM4_CH1 maps to ARK FPV output 9 on PD12.
        let pwm_tim4 = SimplePwm::new(
            tim4,
            Some(PwmPin::new(pd12, OutputType::PushPull)),
            None,
            None,
            None,
            freq,
            CountingMode::EdgeAlignedUp,
        );
        let mut out9_pd12 = pwm_tim4.split().ch1;

        let max_duties = [
            out1_pi0.max_duty_cycle(),
            out2_ph12.max_duty_cycle(),
            out3_ph11.max_duty_cycle(),
            out4_ph10.max_duty_cycle(),
            out5_pi5.max_duty_cycle(),
            out6_pi6.max_duty_cycle(),
            out7_pi7.max_duty_cycle(),
            out8_pi2.max_duty_cycle(),
            out9_pd12.max_duty_cycle(),
        ];

        // Load disarmed compare ticks into CCR registers BEFORE enabling any channel output stage.
        let disarmed = config.disarmed_duties(&max_duties);
        out1_pi0.set_duty_cycle(disarmed[0]);
        out2_ph12.set_duty_cycle(disarmed[1]);
        out3_ph11.set_duty_cycle(disarmed[2]);
        out4_ph10.set_duty_cycle(disarmed[3]);
        out5_pi5.set_duty_cycle(disarmed[4]);
        out6_pi6.set_duty_cycle(disarmed[5]);
        out7_pi7.set_duty_cycle(disarmed[6]);
        out8_pi2.set_duty_cycle(disarmed[7]);
        out9_pd12.set_duty_cycle(disarmed[8]);

        out1_pi0.enable();
        out2_ph12.enable();
        out3_ph11.enable();
        out4_ph10.enable();
        out5_pi5.enable();
        out6_pi6.enable();
        out7_pi7.enable();
        out8_pi2.enable();
        out9_pd12.enable();

        Self {
            config,
            max_duties,
            out1_pi0,
            out2_ph12,
            out3_ph11,
            out4_ph10,
            out5_pi5,
            out6_pi6,
            out7_pi7,
            out8_pi2,
            out9_pd12,
        }
    }

    #[must_use]
    pub const fn max_duties(&self) -> &[u32; ACTUATOR_CHANNELS] {
        &self.max_duties
    }

    fn write_duties(&mut self, duties: &[u32; ACTUATOR_CHANNELS]) {
        self.out1_pi0.set_duty_cycle(duties[0]);
        self.out2_ph12.set_duty_cycle(duties[1]);
        self.out3_ph11.set_duty_cycle(duties[2]);
        self.out4_ph10.set_duty_cycle(duties[3]);
        self.out5_pi5.set_duty_cycle(duties[4]);
        self.out6_pi6.set_duty_cycle(duties[5]);
        self.out7_pi7.set_duty_cycle(duties[6]);
        self.out8_pi2.set_duty_cycle(duties[7]);
        self.out9_pd12.set_duty_cycle(duties[8]);
    }
}

/// Typed `ARK FPV` board handle owning the status LEDs, `PE6` `nARMED` interlock, and 9 PWM channels.
pub struct Board {
    pub leds: StatusLeds,
    pub arm: ArmInterlock,
    pub actuators: ActuatorOutputs,
}

impl Board {
    /// Applies normalized actuator setpoints with glitch-free `nARMED` sequencing:
    /// - When disarming (`!armed`), `PE6` (`nARMED`) releases to high-Z BEFORE compare registers drop.
    /// - When arming (`armed`), compare registers update via `bbcore::actuator` BEFORE `PE6` drives LOW.
    pub fn apply_actuators(&mut self, armed: bool, cmds_norm: &[f32; ACTUATOR_CHANNELS]) {
        let duties = self
            .actuators
            .config
            .map_duties(armed, cmds_norm, &self.actuators.max_duties);
        if !armed {
            self.arm.set_armed(false);
            self.actuators.write_duties(&duties);
        } else {
            self.actuators.write_duties(&duties);
            self.arm.set_armed(true);
        }
    }

    /// Forces `PE6` (`nARMED`) high-Z and locks all 9 PWM channels to disarmed pulse widths.
    pub fn enforce_disarmed(&mut self) {
        self.apply_actuators(false, &[0.0; ACTUATOR_CHANNELS]);
    }

    /// Toggles the disarmed heartbeat indicator (`nLED_BLUE`) while asserting `!is_armed()`.
    pub fn heartbeat_disarmed(&mut self) {
        if self.arm.is_armed() {
            self.enforce_disarmed();
        }
        self.leds.toggle_blue();
    }
}

/// Initializes the `ARK FPV` `480 MHz` (`VOS0`) clock tree (`16 MHz` HSE / `1` * `60` = `960 MHz` VCO),
/// locks `PE6` (`nARMED`) in high-Z disarmed mode, turns status LEDs off, and preloads disarmed
/// pulse widths across outputs 1–9 before enabling timer channels.
pub fn init() -> Board {
    let rcc = super::stm32h743_480mhz_clock_config(HSE_FREQ_HZ, PllPreDiv::DIV1, PllMul::MUL60);
    let p = embassy_stm32::init(rcc);

    // 1. Lock hardware arming line high-Z (DISARMED) before touching any actuator pin.
    let arm = ArmInterlock::new_disarmed(p.PE6);
    let leds = StatusLeds::new_off(p.PE3, p.PE4, p.PE5);

    // 2. Preload disarmed compare duties across TIM5 (Ch 1-4), TIM8 (Ch 5-8), and TIM4 (Ch 9).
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
        actuators,
    }
}
