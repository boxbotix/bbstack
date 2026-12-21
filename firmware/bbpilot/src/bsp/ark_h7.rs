// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Board Support Package for the `ARK Electronics FPV` (`STM32H743IIK6`).
//!
//! Pin map provenance: ARK Electronics `ARK FPV` hardware documentation and
//! BSD-3-Clause `PX4/PX4-Autopilot` (`boards/ark/fpv/`), documented in `docs/BOOTSTRAP.md`.

use bbcore::actuator::{ACTUATOR_CHANNELS, ActuatorConfig};
use bbcore::imu::{BoardRotation, ImuSample};
use bbcore::legged::{JointBus, JointBusCommand, JointBusTelemetry, JointOutputMode};
use bbcore::param::{
    BootParamState, BootParamStatus, DisarmedActuatorGuard, FLASHWORD_BYTES, ParamBlock,
    ParamStore, ParamStoreError, RcReceiverMode, SlotReadFlash, SplitEraseFlash,
};
use bbcrsf::{CRSF_BAUDRATE, RcPhysicalBus};
pub use bbdrv::imu::ImuHealth;
use bbdrv::imu::{
    DrdyWaitOutcome, IMU_DMA_FRAME_LEN, ImuBus, ImuSession, ImuVariant, encode_reg_read,
    encode_reg_write,
};
use bbdrv::stm32h7::{
    BANK_ERASE_CR_LOCK, BANK_ERASE_CR_PSIZE_64BIT, BANK_ERASE_SR_BSY, BANK_ERASE_SR_EOP,
    BANK_ERASE_SR_ERROR_MASK, BANK_ERASE_SR_QW, BANK_ERASE_SR_WBNE, BankEraseOutcome,
    BankEraseTracker, STM32H7_FLASH_SR_SNECCERR, STM32H7_PLL1_Q_HZ,
    STM32H7_SCB_SHCSR_BUSFAULTPENDED, STM32H7_SPI1_PROBE_HZ, Stm32h7FlashwordProbeSnapshot,
    Stm32h7FlashwordReadOutcome, bank2_param_sector_number, bank2_param_sector_range,
    build_bank_erase_cr, evaluate_stm32h7_flashword_probe, stm32h7_can_start_flashword_probe,
    stm32h7_pll1_vco_matches, stm32h7_spi1_target_hz_for_ceiling,
};
use bbdxl::{
    DXL_BAUDRATE_2M, DXL_MAX_FRAME_LEN, DxlRxSource, DxlStatusParser, collect_xl430_sync_read,
    drain_stale_rx, encode_sync_read_present_vel_pos, encode_sync_write_goal_position,
    encode_sync_write_torque_enable, plan_xl430_writes,
};
use bbwire::{DEFAULT_TRUNK_BAUD, MAX_WIRE_FRAME_LEN, is_valid_trunk_baud};
use core::sync::atomic::{AtomicBool, Ordering};
use embassy_executor::Spawner;
use embassy_futures::poll_once;
use embassy_futures::select::{Either, select};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::flash::{Bank2Region, Blocking as FlashBlocking, Error as FlashError, Flash};
use embassy_stm32::gpio::{Flex, Level, Output, OutputType, Pull, Speed};
use embassy_stm32::mode::Async;
use embassy_stm32::spi::{self, MODE_3, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::{CountingMode, OutputCompareMode, RoundTo, Timer};
use embassy_stm32::timer::simple_pwm::PwmPin;
use embassy_stm32::timer::{
    Ch1, Ch2, Ch3, Ch4, Channel, GeneralInstance4Channel, GeneralInstance32bit4Channel,
};
use embassy_stm32::usart::{
    self, HalfDuplexReadback, OutputConfig, RingBufferedUartRx, Uart, UartTx,
};
use embassy_stm32::{Peri, bind_interrupts, dma, interrupt, pac, peripherals};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::Watch;
use embassy_time::{Duration, Instant, Ticker, Timer as AsyncTimer};
use embedded_storage::nor_flash::{
    ErrorType as NorFlashErrorType, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash,
};

bind_interrupts!(struct ArkIrqs {
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_STREAM2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
    DMA1_STREAM3 => dma::InterruptHandler<peripherals::DMA1_CH3>;
    DMA1_STREAM4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
    DMA1_STREAM5 => dma::InterruptHandler<peripherals::DMA1_CH5>;
    DMA1_STREAM6 => dma::InterruptHandler<peripherals::DMA1_CH6>;
    DMA1_STREAM7 => dma::InterruptHandler<peripherals::DMA1_CH7>;
    USART1 => usart::InterruptHandler<peripherals::USART1>;
    UART7 => usart::InterruptHandler<peripherals::UART7>;
    USART6 => usart::InterruptHandler<peripherals::USART6>;
    EXTI2 => exti::InterruptHandler<interrupt::typelevel::EXTI2>;
});

pub const BOARD_NAME: &str = "ARK Electronics FPV H7 (STM32H743IIK6)";

/// `ARK FPV` external crystal frequency (`PH0`/`PH1` = `16 MHz`).
pub const HSE_FREQ_HZ: u32 = 16_000_000;
const PLL1_PREDIV: u32 = 1;
const PLL1_MUL: u32 = 60;
const _: () = assert!(stm32h7_pll1_vco_matches(HSE_FREQ_HZ, PLL1_PREDIV, PLL1_MUL));

/// Bank 2 memory-mapped base address (`0x0810_0000`, `1 MB` total capacity).
const BANK2_BASE_ADDR: u32 = 0x0810_0000;
/// Bank 2 capacity in bytes (`1 MB`).
const BANK2_SIZE_BYTES: u32 = 1024 * 1024;
/// `STM32H743` Flash Bank 2 `FLASH_KEYR2` unlock register (`RM0433 §4.9.13`).
const STM32H7_FLASH_KEYR2_ADDR: usize = 0x5200_2104;
/// `STM32H743` Flash Bank 2 `FLASH_CR2` control register (`RM0433 §4.9.14`).
const STM32H7_FLASH_CR2_ADDR: usize = 0x5200_210C;
/// `STM32H743` Flash Bank 2 `FLASH_SR2` status register (`RM0433 §4.9.15`).
const STM32H7_FLASH_SR2_ADDR: usize = 0x5200_2110;
/// `STM32H743` Flash Bank 2 `FLASH_CCR2` clear register (`RM0433 §4.9.16`).
const STM32H7_FLASH_CCR2_ADDR: usize = 0x5200_2114;
/// `STM32H743` Flash Bank 2 `FLASH_ECC_FA2R` register (`RM0433 §4.9.25`).
const STM32H7_FLASH_ECC_FA2R_ADDR: usize = 0x5200_2160;
/// `STM32H743` Flash control register unlock keys (`RM0433 §4.4.2`).
const STM32H7_FLASH_KEY1: u32 = 0x4567_0123;
const STM32H7_FLASH_KEY2: u32 = 0xCDEF_89AB;
/// Bounded `3 s` hardware ceiling for a single `128 KB` Bank 2 sector erase (`RM0433` `t_SER`).
const BANK2_ERASE_TIMEOUT_US: u64 = 3_000_000;
/// Cortex-M7 `SCB->CCR` Configuration and Control Register (`BFHFNMIGN = bit 8`).
const CORTEX_M7_SCB_CCR_ADDR: usize = 0xE000_ED14;
const CORTEX_M7_SCB_CCR_BFHFNMIGN: u32 = 1 << 8;
/// Cortex-M7 `SCB->SHCSR` System Handler Control and State Register (`BUSFAULTPENDED = bit 14`).
const CORTEX_M7_SCB_SHCSR_ADDR: usize = 0xE000_ED24;
/// Cortex-M7 `SCB->CFSR` Configurable Fault Status Register (`BFSR = bits 15:8`, W1C).
const CORTEX_M7_SCB_CFSR_ADDR: usize = 0xE000_ED28;
/// Cortex-M7 `SCB->BFAR` BusFault Address Register (`ARMv7-M §B3.2.2`).
const CORTEX_M7_SCB_BFAR_ADDR: usize = 0xE000_ED38;

/// Bank 2 Sector 6 offset (`0x000C_0000` relative to `0x0810_0000` = `0x081C_0000`).
pub const PARAM_SECTOR_A_OFFSET: u32 = 0x000C_0000;
/// Bank 2 Sector 7 offset (`0x000E_0000` relative to `0x0810_0000` = `0x081E_0000`).
pub const PARAM_SECTOR_B_OFFSET: u32 = 0x000E_0000;
/// `STM32H743` erase sector size (`128 KB`).
pub const PARAM_SECTOR_SIZE: u32 = 128 * 1024;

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

/// Private hardware disarm interlock on `PE6` (`nARMED`).
///
/// Kept private inside [`Board`] and held as a floating high-Z input (`Pull::None`, pulled high
/// externally = SAFE/DISARMED) until live actuation introduces a tested arming transition.
struct ArmInterlock {
    pin: Flex<'static>,
}

impl ArmInterlock {
    fn new_disarmed(pe6: Peri<'static, peripherals::PE6>) -> Self {
        let mut pin = Flex::new(pe6);
        pin.set_as_input(Pull::None);
        Self { pin }
    }

    #[must_use]
    const fn is_driven_low(&self) -> bool {
        false
    }

    fn ensure_disarmed(&mut self) {
        self.pin.set_as_input(Pull::None);
    }
}

/// Trait writing the stopped timer counter (`CNT`) across both 16-bit (`TIM4`, `TIM8`) and 32-bit
/// (`TIM5`) timers so `PwmBank::configure_disarmed_locked` can park `CNT = ARR` (`max_compare`)
/// prior to enabling `CCxE` and `MOE`.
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
/// 2. Parks the stopped counter at `CNT = ARR` (`max_compare`) so in edge-aligned `PWM Mode 1`
///    (`CNT < CCR`), every channel output evaluates **inactive LOW** throughout `CCxE` / `MOE`
///    enable writes and any intervening interrupt latency before `CEN = 1`;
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
    fn configure_disarmed_locked(
        timer: &Timer<'static, T>,
        has_channels: [bool; 4],
        freq: Hertz,
        config: &ActuatorConfig,
        channel_profiles: [Option<usize>; 4],
    ) -> u32 {
        timer.stop();
        let raw_channels = [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4];
        // Latch zero compare into active shadow registers before disconnecting CCxE so every pin
        // enters and exits prescaler/ARR reconfiguration at 0 V LOW.
        for &ch in &raw_channels {
            Self::write_ccr(timer, ch, 0);
        }
        timer.generate_update_event();
        for &ch in &raw_channels {
            timer.enable_channel(ch, false);
        }

        timer.set_counting_mode(CountingMode::EdgeAlignedUp);
        timer.set_frequency(freq, RoundTo::Slower);
        timer.set_autoreload_preload(true);

        let max_compare: u32 = timer.get_max_compare_value().into();
        let max_duty = max_compare.saturating_add(1);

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
            Self::write_ccr(timer, ch, duty.min(max_duty));
        }

        // 1. Transfer PSC, ARR, and disarmed CCRx preload values into active shadow registers.
        timer.generate_update_event();
        // 2. Park stopped CNT at ARR (`max_compare`) AFTER `UG=1` (which resets CNT to 0) and
        //    BEFORE enabling `CCxE`/`MOE`/`CEN` so in edge-aligned `PWM Mode 1` (`CNT < CCR`),
        //    `ARR < CCR` is FALSE and every enabled pin stays strictly LOW until rollover.
        T::park_counter_at(timer, max_compare);
        let _ = timer.clear_update_interrupt();

        for (idx, &ch) in raw_channels.iter().enumerate() {
            if has_channels[idx] {
                timer.enable_channel(ch, true);
            }
        }
        timer.enable_outputs(); // Sets BDTR.MOE on advanced timer TIM8 while CNT == ARR (inactive).
        timer.start();
        max_duty
    }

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
        let has_channels = [ch1.is_some(), ch2.is_some(), ch3.is_some(), ch4.is_some()];
        let max_duty =
            Self::configure_disarmed_locked(&timer, has_channels, freq, config, channel_profiles);

        Self {
            timer,
            max_duty,
            _ch1: ch1,
            _ch2: ch2,
            _ch3: ch3,
            _ch4: ch4,
        }
    }

    fn reconfigure_disarmed(
        &mut self,
        freq: Hertz,
        config: &ActuatorConfig,
        channel_profiles: [Option<usize>; 4],
    ) {
        let has_channels = [
            self._ch1.is_some(),
            self._ch2.is_some(),
            self._ch3.is_some(),
            self._ch4.is_some(),
        ];
        self.max_duty = Self::configure_disarmed_locked(
            &self.timer,
            has_channels,
            freq,
            config,
            channel_profiles,
        );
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
        let freq = Hertz(config.pwm_hz());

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

    fn reconfigure_disarmed(&mut self, config: ActuatorConfig) {
        if self.config == config {
            return;
        }
        let freq = Hertz(config.pwm_hz());
        self.tim5
            .reconfigure_disarmed(freq, &config, [Some(3), Some(2), Some(1), Some(0)]);
        self.tim8
            .reconfigure_disarmed(freq, &config, [Some(4), Some(5), Some(6), Some(7)]);
        self.tim4
            .reconfigure_disarmed(freq, &config, [Some(8), None, None, None]);
        self.max_duties = [
            self.tim5.max_duty,
            self.tim5.max_duty,
            self.tim5.max_duty,
            self.tim5.max_duty,
            self.tim8.max_duty,
            self.tim8.max_duty,
            self.tim8.max_duty,
            self.tim8.max_duty,
            self.tim4.max_duty,
        ];
        self.config = config;
    }

    #[must_use]
    pub const fn config(&self) -> &ActuatorConfig {
        &self.config
    }

    #[must_use]
    pub const fn max_duties(&self) -> &[u32; ACTUATOR_CHANNELS] {
        &self.max_duties
    }

    fn stage_disarmed(&mut self) {
        let duties = self.config.disarmed_duties(&self.max_duties);
        self.stage_duties(&duties);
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
}

/// Mutually-exclusive ownership state for `SPI1` (`PA5` `SCK`, `PG9` `MISO`, `PB5` `MOSI`,
/// `DMA1_CH0`, `DMA1_CH1`) across switched `3.3 V` sensor-rail (`PI11`) discharge and active DMA
/// operation.
enum ArkSpi1DriverState {
    /// Rail de-energized: `SPI1` peripheral clock disabled (`Spi` dropped) and `PA5` (`SCK`),
    /// `PG9` (`MISO`), and `PB5` (`MOSI`) held in GPIO `Input` + `Pull::Down` (`MODER = INPUT`,
    /// `PUPDR = PULL_DOWN`, matching PX4 `board_spi_reset`) so no push-pull SPI output (such as
    /// `PB5` `MOSI`) can back-power sensor `VDDIO` through I/O protection diodes during the
    /// `10 ms` rail discharge.
    Parked {
        _sck: Flex<'static>,
        _miso: Flex<'static>,
        _mosi: Flex<'static>,
    },
    /// Rail energized: `Parked` `Flex` guards dropped first and `Spi::new` active in `SPI Mode 3`
    /// (`CPOL = 1, CPHA = 1`), restoring `AF5` peripheral functions on `PA5` (`SCK`), `PG9`
    /// (`MISO`), and `PB5` (`MOSI`).
    Active(Spi<'static, Async, spi::mode::Master>),
}

struct ArkSpi1Bus {
    sensor_pwr_en: Output<'static>,
    spi1: Peri<'static, peripherals::SPI1>,
    sck: Peri<'static, peripherals::PA5>,
    miso: Peri<'static, peripherals::PG9>,
    mosi: Peri<'static, peripherals::PB5>,
    tx_dma: Peri<'static, peripherals::DMA1_CH0>,
    rx_dma: Peri<'static, peripherals::DMA1_CH1>,
    driver: Option<ArkSpi1DriverState>,
    cs: Flex<'static>,
    drdy: ExtiInput<'static, Async>,
    configured_hz: u32,
}

impl ArkSpi1Bus {
    /// Disables `SPI1` (if active), parks `PI9` (`CS`), `PA5` (`SCK`), `PG9` (`MISO`), and `PB5`
    /// (`MOSI`) in `Input` + `Pull::Down` (`PF2` `DRDY` is permanently `ExtiInput` `Pull::Down`),
    /// and then drives `PI11` (`VDD_3V3_SENSORS1_EN`) LOW (`0.0 V`), matching PX4
    /// `board_spi_reset(10, 0xffff)` (`platforms/nuttx/src/px4/stm/stm32_common/spi/spi.cpp:318-404`).
    fn park_pins_and_cut_rail(&mut self) {
        self.configured_hz = STM32H7_SPI1_PROBE_HZ;
        self.cs.set_as_input(Pull::Down);
        // Drop any active `Spi` driver FIRST so `SPI1` clock is disabled in `RCC` and `Spi`'s
        // internal `Flex` / DMA handles are released before parking `PA5`/`PG9`/`PB5`.
        drop(self.driver.take());

        // SAFETY: `ArkSpi1Bus` exclusively owns `self.sck` (`PA5`), `self.miso` (`PG9`), and
        // `self.mosi` (`PB5`), and `self.driver` was cleared to `None` above (`Spi` dropped), so
        // zero other handles to these pins exist.
        let (mut sck, mut miso, mut mosi) = unsafe {
            (
                Flex::new(self.sck.clone_unchecked()),
                Flex::new(self.miso.clone_unchecked()),
                Flex::new(self.mosi.clone_unchecked()),
            )
        };
        sck.set_as_input(Pull::Down);
        miso.set_as_input(Pull::Down);
        mosi.set_as_input(Pull::Down);
        self.driver = Some(ArkSpi1DriverState::Parked {
            _sck: sck,
            _miso: miso,
            _mosi: mosi,
        });

        // Ensure all GPIO `MODER`/`PUPDR` writes on `AHB4` retire before dropping `PI11`.
        cortex_m::asm::dsb();
        self.sensor_pwr_en.set_low();
    }

    /// Drives `PI11` (`VDD_3V3_SENSORS1_EN`) HIGH (`3.3 V`), waits `100 us` for load-switch ramp
    /// (matching PX4 `board_spi_reset` `usleep(100)` at `spi.cpp:412`), restores `PI9` (`CS`)
    /// idle-HIGH push-pull output, drops parked GPIO `Flex` guards, and restores `SPI1` `AF5`
    /// peripheral functions (`SPI Mode 3`) on `PA5` (`SCK`), `PG9` (`MISO`), and `PB5` (`MOSI`).
    async fn power_rail_and_restore_spi(&mut self) -> Result<(), spi::Error> {
        if self.configured_hz == 0 || self.configured_hz > STM32H7_PLL1_Q_HZ {
            return Err(spi::Error::Framing);
        }

        self.sensor_pwr_en.set_high();
        cortex_m::asm::dsb();
        AsyncTimer::after_micros(100).await;

        self.cs.set_high();
        self.cs.set_as_output(Speed::VeryHigh);

        // Drop `Parked` `Flex` guards FIRST so `Flex::drop` (`set_as_disconnected`) runs BEFORE
        // `Spi::new` configures `AF5` on `PA5`, `PG9`, and `PB5`.
        drop(self.driver.take());

        let mut spi_cfg = spi::Config::default();
        spi_cfg.mode = MODE_3;
        spi_cfg.frequency = Hertz(self.configured_hz);

        // SAFETY: `ArkSpi1Bus` exclusively owns `SPI1`, `PA5`, `PB5`, `PG9`, `DMA1_CH0`, and
        // `DMA1_CH1`, and `self.driver` was cleared to `None` above (`Parked` guards dropped),
        // guaranteeing unique ownership for the new `Spi` instance.
        let spi = unsafe {
            Spi::new(
                self.spi1.clone_unchecked(),
                self.sck.clone_unchecked(),
                self.mosi.clone_unchecked(),
                self.miso.clone_unchecked(),
                self.tx_dma.clone_unchecked(),
                self.rx_dma.clone_unchecked(),
                ArkIrqs,
                spi_cfg,
            )
        };
        self.driver = Some(ArkSpi1DriverState::Active(spi));
        Ok(())
    }
}

impl ImuBus for ArkSpi1Bus {
    type Error = spi::Error;

    async fn set_sensor_rail(&mut self, powered: bool) -> Result<(), Self::Error> {
        if powered {
            self.power_rail_and_restore_spi().await
        } else {
            self.park_pins_and_cut_rail();
            Ok(())
        }
    }

    fn set_spi_frequency_hz(&mut self, max_spi_hz: u32) -> Result<u32, Self::Error> {
        let target_hz =
            stm32h7_spi1_target_hz_for_ceiling(max_spi_hz).ok_or(spi::Error::Framing)?;
        if target_hz == 0 || target_hz > STM32H7_PLL1_Q_HZ {
            return Err(spi::Error::Framing);
        }
        let Some(ArkSpi1DriverState::Active(spi)) = &mut self.driver else {
            return Err(spi::Error::Framing);
        };
        let mut cfg = spi::Config::default();
        cfg.mode = MODE_3;
        cfg.frequency = Hertz(target_hz);
        spi.set_config(&cfg).map_err(|()| spi::Error::Framing)?;
        self.configured_hz = target_hz;
        Ok(spi.get_current_config().frequency.0)
    }

    async fn read_reg(&mut self, reg: u8) -> Result<u8, Self::Error> {
        let Some(ArkSpi1DriverState::Active(spi)) = &mut self.driver else {
            return Err(spi::Error::Framing);
        };
        let tx = encode_reg_read(reg);
        let mut rx = [0u8; 2];
        self.cs.set_low();
        let res = spi.transfer(&mut rx, &tx).await;
        self.cs.set_high();
        res?;
        Ok(rx[1])
    }

    async fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), Self::Error> {
        let Some(ArkSpi1DriverState::Active(spi)) = &mut self.driver else {
            return Err(spi::Error::Framing);
        };
        let tx = encode_reg_write(reg, value);
        let mut rx = [0u8; 2];
        self.cs.set_low();
        let res = spi.transfer(&mut rx, &tx).await;
        self.cs.set_high();
        res
    }

    async fn transfer_burst14(
        &mut self,
        tx: &[u8; IMU_DMA_FRAME_LEN],
    ) -> Result<[u8; IMU_DMA_FRAME_LEN], Self::Error> {
        let Some(ArkSpi1DriverState::Active(spi)) = &mut self.driver else {
            return Err(spi::Error::Framing);
        };
        let mut rx = [0u8; IMU_DMA_FRAME_LEN];
        self.cs.set_low();
        let res = spi.transfer(&mut rx, tx).await;
        self.cs.set_high();
        res?;
        Ok(rx)
    }

    async fn delay_ms(&mut self, ms: u32) {
        AsyncTimer::after_millis(u64::from(ms)).await;
    }

    async fn wait_drdy_or_timeout(&mut self, timeout_ms: u32) -> DrdyWaitOutcome {
        match select(
            self.drdy.wait_for_rising_edge(),
            AsyncTimer::after(Duration::from_millis(u64::from(timeout_ms))),
        )
        .await
        {
            Either::First(()) => DrdyWaitOutcome::RisingEdge,
            Either::Second(()) => DrdyWaitOutcome::TimedOut,
        }
    }
}

/// `ARK FPV` `SPI1` (`PA5`/`PG9`/`PB5`/`PI9` CS, `PF2` `DRDY` `EXTI2`, `PI11` `VDD_3V3_SENSORS1_EN`)
/// async DMA inertial driver supporting both `IIM-42653` and `LSM6DSV32X` via [`ImuSession`].
pub struct ArkSpiImu {
    bus: ArkSpi1Bus,
    session: ImuSession,
}

struct ArkSpi1Pins {
    pwr_en: Peri<'static, peripherals::PI11>,
    spi1: Peri<'static, peripherals::SPI1>,
    sck: Peri<'static, peripherals::PA5>,
    mosi: Peri<'static, peripherals::PB5>,
    miso: Peri<'static, peripherals::PG9>,
    cs: Peri<'static, peripherals::PI9>,
    drdy: Peri<'static, peripherals::PF2>,
    exti2: Peri<'static, peripherals::EXTI2>,
    tx_dma: Peri<'static, peripherals::DMA1_CH0>,
    rx_dma: Peri<'static, peripherals::DMA1_CH1>,
}

impl ArkSpiImu {
    fn new_powered(pins: ArkSpi1Pins) -> Self {
        // Park `PI9` (`CS`), `PF2` (`DRDY`), `PA5` (`SCK`), `PG9` (`MISO`), and `PB5` (`MOSI`) in
        // GPIO `Input` + `Pull::Down` with `PI11` (`VDD_3V3_SENSORS1_EN`) held LOW at boot until
        // `ImuSession::probe_and_init` completes its `10 ms` rail discharge and brings `VDD_3V3`
        // + `SPI1` `AF5` (`SPI Mode 3`) up cleanly.
        let mut cs = Flex::new(pins.cs);
        cs.set_as_input(Pull::Down);
        let drdy = ExtiInput::new(pins.drdy, pins.exti2, Pull::Down, ArkIrqs);
        let sensor_pwr_en = Output::new(pins.pwr_en, Level::Low, Speed::Low);

        let mut bus = ArkSpi1Bus {
            sensor_pwr_en,
            spi1: pins.spi1,
            sck: pins.sck,
            miso: pins.miso,
            mosi: pins.mosi,
            tx_dma: pins.tx_dma,
            rx_dma: pins.rx_dma,
            driver: None,
            cs,
            drdy,
            configured_hz: STM32H7_SPI1_PROBE_HZ,
        };
        bus.park_pins_and_cut_rail();

        Self {
            bus,
            session: ImuSession::new(),
        }
    }

    /// Probes `SPI1` at `625 kHz` (`PLL1_Q / 256 <= 1 MHz`) across a bounded `44 ms` post-POR
    /// window (`>= 30 ms` `ST AN6016 §5.7`), configures & readback-verifies `1 kHz` UI `DRDY` mode,
    /// and steps `SPI1` up to `20 MHz` (`IIM-42653`) or `10 MHz` (`LSM6DSV32X`).
    pub async fn probe_and_init(&mut self, rotation: BoardRotation) -> Option<ImuVariant> {
        match self.session.probe_and_init(&mut self.bus, rotation).await {
            Some(ImuVariant::Iim42653) => {
                defmt::info!("ark_h7 spi1: IIM-42653 online at 20MHz (1kHz DRDY, verified)");
                Some(ImuVariant::Iim42653)
            }
            Some(ImuVariant::Lsm6dsv32x) => {
                defmt::info!("ark_h7 spi1: LSM6DSV32X online at 10MHz (1kHz HAODR DRDY, verified)");
                Some(ImuVariant::Lsm6dsv32x)
            }
            None => {
                defmt::warn!("ark_h7 spi1: no supported IMU responded within 44ms POR window");
                None
            }
        }
    }

    /// Waits for a `PF2` `DRDY` rising edge (`2 ms` bounded fallback gated by hardware fresh-data
    /// status registers so frozen/disconnected sensors never publish stale samples) and executes a
    /// single `15`-byte `SPI1` DMA burst read into AXI SRAM.
    pub async fn sample_1khz(&mut self, cal: &ParamBlock) -> Option<ImuSample> {
        self.session.sample_1khz(&mut self.bus, cal).await
    }
}

/// Bank 2 NOR-flash error wrapper distinguishing localized uncorrectable `32`-byte flashword ECC
/// errors (`FLASH_SR2.DBECCERR2`, e.g. from a brownout/power-cut mid-program) and non-blocking
/// Bank 2 sector-erase progress/faults from underlying `embassy-stm32` driver or bus errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bank2FlashError {
    Flash(FlashError),
    UncorrectableEcc,
    BusFault,
    OutOfBounds,
    NotAligned,
    EraseInProgress,
    EraseFault(u32),
    EraseTimeout,
}

pub type ParamFlashError = Bank2FlashError;

impl NorFlashError for Bank2FlashError {
    fn kind(&self) -> NorFlashErrorKind {
        match self {
            Self::Flash(err) => err.kind(),
            Self::UncorrectableEcc
            | Self::BusFault
            | Self::EraseInProgress
            | Self::EraseFault(_)
            | Self::EraseTimeout => NorFlashErrorKind::Other,
            Self::OutOfBounds => NorFlashErrorKind::OutOfBounds,
            Self::NotAligned => NorFlashErrorKind::NotAligned,
        }
    }
}

/// Fault-masked, non-masking `STM32H743` Bank 2 (`0x0810_0000..0x0820_0000`) `NorFlash` +
/// [`SlotReadFlash`] adapter.
///
/// Why this wrapper is required on `STM32H7`:
/// 1. `Bank2Region::read` in `embassy-stm32` performs a raw `core::slice::from_raw_parts` `memcpy`
///    over memory-mapped AXI Flash. Per `RM0433 §4.3.9`, reading a `256`-bit (`32`-byte) flashword
///    whose `9`-bit ECC syndrome was left corrupt by a power-cut write raises `FLASH_SR2.DBECCERR2`
///    and a synchronous Cortex-M7 precise `BusFault`. [`Bank2EccFlash`] probes each `32`-byte
///    flashword under `FAULTMASK = 1` + `SCB->CCR.BFHFNMIGN = 1`, synchronizes AXI loads with
///    `DSB`/`ISB`, and converts localized `DBECCERR2` into [`Bank2FlashError::UncorrectableEcc`].
/// 2. `Bank2Region::erase` in `embassy-stm32` wraps the entire `1–2 s` `128 KB` sector erase inside
///    `critical_section::with`, masking every interrupt and starving the `25 ms` `IWDG1` watchdog.
///    Because `firmware/bbpilot/build.rs` restricts all executable code, `.rodata`, and `.data` LMAs
///    strictly to Bank 1 (`0x0800_0000..0x0810_0000`), [`Bank2EccFlash`] drives `FLASH_KEYR2` /
///    `FLASH_CR2` / `FLASH_SR2` / `FLASH_CCR2` directly for Bank 2 Sectors `6` and `7` WITHOUT
///    masking interrupts across `QW2`/`BSY2`, and refuses Bank 2 AXI reads/writes with
///    [`Bank2FlashError::EraseInProgress`] while an asynchronous disarmed erase is active.
struct Bank2EccFlash {
    inner: Bank2Region<'static, FlashBlocking>,
    erase_tracker: BankEraseTracker,
    erase_started_at: Option<Instant>,
    watchdog_armed: bool,
}

impl Bank2EccFlash {
    const fn new(inner: Bank2Region<'static, FlashBlocking>) -> Self {
        Self {
            inner,
            erase_tracker: BankEraseTracker::new(),
            erase_started_at: None,
            watchdog_armed: false,
        }
    }

    /// Unlocks `FLASH_CR2` and starts a hardware `128 KB` sector erase (`PSIZE = 64-bit | SER2 | SNB2 | STRT2`)
    /// strictly on Bank 2 Sector `6` (`0x000C_0000`) or Sector `7` (`0x000E_0000`) without masking
    /// interrupts across the `1–2 s` `QW2`/`BSY2` erase window.
    fn begin_sector_erase(&mut self, from: u32, to: u32) -> Result<(), Bank2FlashError> {
        let erase_len = to.checked_sub(from).ok_or(Bank2FlashError::OutOfBounds)?;
        let sector =
            bank2_param_sector_number(from, erase_len).ok_or(Bank2FlashError::OutOfBounds)?;
        let cr_start = build_bank_erase_cr(sector).ok_or(Bank2FlashError::OutOfBounds)?;

        if self.erase_tracker.is_active() {
            return Err(Bank2FlashError::EraseInProgress);
        }

        // SAFETY: Accesses dedicated `STM32H743` Bank 2 Flash control/status registers (`0x5200_2104..0x5200_2114`);
        // `sector` is validated by `bank2_param_sector_number` to be strictly Sector 6 or Sector 7,
        // and all firmware instructions/literals reside in Bank 1 (`< 0x0810_0000`).
        unsafe {
            let keyr2_ptr = STM32H7_FLASH_KEYR2_ADDR as *mut u32;
            let cr2_ptr = STM32H7_FLASH_CR2_ADDR as *mut u32;
            let sr2_ptr = STM32H7_FLASH_SR2_ADDR as *const u32;
            let ccr2_ptr = STM32H7_FLASH_CCR2_ADDR as *mut u32;

            let sr2 = core::ptr::read_volatile(sr2_ptr);
            if (sr2 & (BANK_ERASE_SR_BSY | BANK_ERASE_SR_WBNE | BANK_ERASE_SR_QW)) != 0 {
                return Err(Bank2FlashError::EraseInProgress);
            }
            let clear_flags = sr2 & (BANK_ERASE_SR_EOP | BANK_ERASE_SR_ERROR_MASK);
            if clear_flags != 0 {
                core::ptr::write_volatile(ccr2_ptr, clear_flags);
            }

            if (core::ptr::read_volatile(cr2_ptr) & BANK_ERASE_CR_LOCK) != 0 {
                core::ptr::write_volatile(keyr2_ptr, STM32H7_FLASH_KEY1);
                core::ptr::write_volatile(keyr2_ptr, STM32H7_FLASH_KEY2);
                cortex_m::asm::dsb();
                if (core::ptr::read_volatile(cr2_ptr) & BANK_ERASE_CR_LOCK) != 0 {
                    return Err(Bank2FlashError::EraseFault(0));
                }
            }

            core::ptr::write_volatile(cr2_ptr, cr_start);
            cortex_m::asm::dsb();
        }

        self.erase_tracker.begin(sector);
        self.erase_started_at = Some(Instant::now());
        Ok(())
    }

    /// Polls `FLASH_SR2` once (`< 1 us`, zero interrupt masking) via [`BankEraseTracker`], keeping
    /// the Bank 2 access guard active and `FLASH_CR2` unlocked while `BSY2 | WBNE2 | QW2 != 0`
    /// even if an error flag has already asserted.
    fn step_sector_erase(&mut self) -> Result<bool, Bank2FlashError> {
        if !self.erase_tracker.is_active() {
            return Ok(true);
        }

        // SAFETY: Volatile read/clear/re-lock of Bank 2 `FLASH_SR2`/`FLASH_CCR2`/`FLASH_CR2` (`RM0433 §4.9`).
        // `step.relock_cr` is `true` ONLY once `BSY2 | WBNE2 | QW2 == 0`.
        let step = unsafe {
            let cr2_ptr = STM32H7_FLASH_CR2_ADDR as *mut u32;
            let sr2_ptr = STM32H7_FLASH_SR2_ADDR as *const u32;
            let ccr2_ptr = STM32H7_FLASH_CCR2_ADDR as *mut u32;

            let sr2 = core::ptr::read_volatile(sr2_ptr);
            let step = self.erase_tracker.poll_sr(sr2);
            if step.clear_sr_mask != 0 {
                core::ptr::write_volatile(ccr2_ptr, step.clear_sr_mask);
            }
            if step.relock_cr {
                core::ptr::write_volatile(cr2_ptr, BANK_ERASE_CR_PSIZE_64BIT);
                core::ptr::write_volatile(cr2_ptr, BANK_ERASE_CR_PSIZE_64BIT | BANK_ERASE_CR_LOCK);
                cortex_m::asm::dsb();
            }
            step
        };

        match step.outcome {
            BankEraseOutcome::Idle | BankEraseOutcome::Completed { .. } => {
                self.erase_started_at = None;
                Ok(true)
            }
            BankEraseOutcome::Fault { error_flags, .. } => {
                self.erase_started_at = None;
                Err(Bank2FlashError::EraseFault(error_flags))
            }
            BankEraseOutcome::Busy => {
                if self
                    .erase_started_at
                    .is_some_and(|t| t.elapsed().as_micros() > BANK2_ERASE_TIMEOUT_US)
                {
                    Err(Bank2FlashError::EraseTimeout)
                } else {
                    Ok(false)
                }
            }
        }
    }

    fn read_flashword_guarded(
        bank2_offset: u32,
        dst: &mut [u8; FLASHWORD_BYTES],
    ) -> Result<(), Bank2FlashError> {
        if !(bank2_offset as usize).is_multiple_of(FLASHWORD_BYTES) {
            return Err(Bank2FlashError::NotAligned);
        }
        let end = bank2_offset
            .checked_add(FLASHWORD_BYTES as u32)
            .ok_or(Bank2FlashError::OutOfBounds)?;
        if end > BANK2_SIZE_BYTES {
            return Err(Bank2FlashError::OutOfBounds);
        }

        let flashword_addr = BANK2_BASE_ADDR + bank2_offset;
        let word_addr = flashword_addr as *const u32;
        let expected_fw_index = bank2_offset >> 5;
        let mut words = [0u32; 8];

        // SAFETY:
        // 1. `bank2_offset` is verified 32-byte aligned and strictly within Bank 2 (`0x0810_0000..0x0820_0000`).
        // 2. `PRIMASK` and `FAULTMASK` are saved and set (`cpsid i`, `cpsid f`), followed immediately by
        //    `dsb(); isb();` so any in-flight store-buffer fault (`IMPRECISERR`) drains into `SCB->CFSR`
        //    before `stm32h7_can_start_flashword_probe` inspects pre-probe fault state.
        // 3. If any prior `DBECCERR`, `SCB->CFSR` `BFSR` bit, or `BUSFAULTPENDED` is already pending,
        //    we restore `FAULTMASK`/`PRIMASK` and abort WITHOUT clearing `CCR2`/`CFSR`/`SHCSR`, never
        //    swallowing an unrelated processor fault.
        // 4. Otherwise `SCB->CCR.BFHFNMIGN` (`bit 8`) masks synchronous data `BusFault`s on the 8
        //    volatile `u32` AXI Flash loads (`ARMv7-M §B1.5.6`), `evaluate_stm32h7_flashword_probe`
        //    validates `FLASH_SR2`, `FLASH_ECC_FA2R`, `SCB->CFSR`, `SCB->BFAR`, and `SCB->SHCSR`, and
        //    ONLY fault bits strictly attributed to this flashword's `DBECCERR`/`SNECCERR` are cleared.
        let outcome = unsafe {
            let primask: u32;
            let faultmask: u32;
            core::arch::asm!(
                "mrs {primask}, PRIMASK",
                "mrs {faultmask}, FAULTMASK",
                "cpsid i",
                "cpsid f",
                primask = out(reg) primask,
                faultmask = out(reg) faultmask,
                options(nomem, nostack, preserves_flags),
            );
            cortex_m::asm::dsb();
            cortex_m::asm::isb();

            let ccr_ptr = CORTEX_M7_SCB_CCR_ADDR as *mut u32;
            let cfsr_ptr = CORTEX_M7_SCB_CFSR_ADDR as *mut u32;
            let bfar_ptr = CORTEX_M7_SCB_BFAR_ADDR as *const u32;
            let shcsr_ptr = CORTEX_M7_SCB_SHCSR_ADDR as *mut u32;
            let sr2_ptr = STM32H7_FLASH_SR2_ADDR as *const u32;
            let ccr2_ptr = STM32H7_FLASH_CCR2_ADDR as *mut u32;
            let fa2r_ptr = STM32H7_FLASH_ECC_FA2R_ADDR as *const u32;

            let pre_sr2 = core::ptr::read_volatile(sr2_ptr);
            let pre_cfsr = core::ptr::read_volatile(cfsr_ptr);
            let pre_shcsr = core::ptr::read_volatile(shcsr_ptr);

            let probe_outcome = if !stm32h7_can_start_flashword_probe(pre_sr2, pre_cfsr, pre_shcsr)
            {
                Stm32h7FlashwordReadOutcome::UnrelatedBusFault
            } else {
                if (pre_sr2 & STM32H7_FLASH_SR_SNECCERR) != 0 {
                    core::ptr::write_volatile(ccr2_ptr, STM32H7_FLASH_SR_SNECCERR);
                }

                let orig_ccr = core::ptr::read_volatile(ccr_ptr);
                core::ptr::write_volatile(ccr_ptr, orig_ccr | CORTEX_M7_SCB_CCR_BFHFNMIGN);
                cortex_m::asm::dsb();
                cortex_m::asm::isb();

                let mut idx = 0;
                while idx < 8 {
                    words[idx] = core::ptr::read_volatile(word_addr.add(idx));
                    idx += 1;
                }

                cortex_m::asm::dsb();
                cortex_m::asm::isb();

                let sr2 = core::ptr::read_volatile(sr2_ptr);
                let far2 = core::ptr::read_volatile(fa2r_ptr);
                let cfsr = core::ptr::read_volatile(cfsr_ptr);
                let bfar = core::ptr::read_volatile(bfar_ptr);
                let shcsr = core::ptr::read_volatile(shcsr_ptr);

                let decision = evaluate_stm32h7_flashword_probe(Stm32h7FlashwordProbeSnapshot {
                    flashword_addr,
                    expected_flashword_index: expected_fw_index,
                    flash_sr: sr2,
                    flash_ecc_far: far2,
                    scb_cfsr: cfsr,
                    scb_bfar: bfar,
                    scb_shcsr: shcsr,
                });

                if decision.flash_ccr_clear_mask != 0 {
                    core::ptr::write_volatile(ccr2_ptr, decision.flash_ccr_clear_mask);
                }
                if decision.scb_cfsr_clear_mask != 0 {
                    core::ptr::write_volatile(cfsr_ptr, decision.scb_cfsr_clear_mask);
                }
                if decision.clear_busfault_pended {
                    core::ptr::write_volatile(shcsr_ptr, shcsr & !STM32H7_SCB_SHCSR_BUSFAULTPENDED);
                }

                core::ptr::write_volatile(ccr_ptr, orig_ccr);
                cortex_m::asm::dsb();
                cortex_m::asm::isb();

                decision.outcome
            };

            core::arch::asm!(
                "msr FAULTMASK, {faultmask}",
                "isb",
                "msr PRIMASK, {primask}",
                faultmask = in(reg) faultmask,
                primask = in(reg) primask,
                options(nomem, nostack, preserves_flags),
            );

            probe_outcome
        };

        match outcome {
            Stm32h7FlashwordReadOutcome::Clean
            | Stm32h7FlashwordReadOutcome::SingleBitCorrected => {
                for (chunk, word) in dst.as_chunks_mut::<4>().0.iter_mut().zip(words.iter()) {
                    *chunk = word.to_le_bytes();
                }
                Ok(())
            }
            Stm32h7FlashwordReadOutcome::UncorrectableSlotEcc => {
                Err(Bank2FlashError::UncorrectableEcc)
            }
            Stm32h7FlashwordReadOutcome::UnrelatedBusFault => Err(Bank2FlashError::BusFault),
        }
    }
}

impl NorFlashErrorType for Bank2EccFlash {
    type Error = Bank2FlashError;
}

impl ReadNorFlash for Bank2EccFlash {
    const READ_SIZE: usize = 1;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        if self.erase_tracker.is_active() {
            return Err(Bank2FlashError::EraseInProgress);
        }
        let len_u32 = u32::try_from(bytes.len()).map_err(|_| Bank2FlashError::OutOfBounds)?;
        let end = offset
            .checked_add(len_u32)
            .ok_or(Bank2FlashError::OutOfBounds)?;
        if end > BANK2_SIZE_BYTES {
            return Err(Bank2FlashError::OutOfBounds);
        }
        if bytes.is_empty() {
            return Ok(());
        }

        let mut pos = offset;
        let mut out_idx = 0usize;
        let mut fw_buf = [0u8; FLASHWORD_BYTES];
        while pos < end {
            let aligned_base = pos & !((FLASHWORD_BYTES as u32) - 1);
            Self::read_flashword_guarded(aligned_base, &mut fw_buf)?;
            let in_fw_start = (pos - aligned_base) as usize;
            let copy_len = (FLASHWORD_BYTES - in_fw_start).min(bytes.len() - out_idx);
            bytes[out_idx..out_idx + copy_len]
                .copy_from_slice(&fw_buf[in_fw_start..in_fw_start + copy_len]);
            pos += copy_len as u32;
            out_idx += copy_len;
        }
        Ok(())
    }

    fn capacity(&self) -> usize {
        self.inner.capacity()
    }
}

impl NorFlash for Bank2EccFlash {
    const WRITE_SIZE: usize = <Bank2Region<'static, FlashBlocking> as NorFlash>::WRITE_SIZE;
    const ERASE_SIZE: usize = <Bank2Region<'static, FlashBlocking> as NorFlash>::ERASE_SIZE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        let erase_len = to.checked_sub(from).ok_or(Bank2FlashError::OutOfBounds)?;
        let _ = bank2_param_sector_number(from, erase_len).ok_or(Bank2FlashError::OutOfBounds)?;

        if self.erase_tracker.is_active() && !self.step_sector_erase()? {
            return Err(Bank2FlashError::EraseInProgress);
        }

        self.begin_sector_erase(from, to)?;
        if self.watchdog_armed {
            if self.step_sector_erase()? {
                return Ok(());
            }
            return Err(Bank2FlashError::EraseInProgress);
        }

        loop {
            if self.step_sector_erase()? {
                return Ok(());
            }
        }
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        if self.erase_tracker.is_active() {
            return Err(Bank2FlashError::EraseInProgress);
        }
        let _ = u32::try_from(bytes.len()).map_err(|_| Bank2FlashError::OutOfBounds)?;
        self.inner
            .write(offset, bytes)
            .map_err(Bank2FlashError::Flash)
    }
}

impl SlotReadFlash for Bank2EccFlash {
    fn is_uncorrectable_slot_error(err: &Self::Error) -> bool {
        matches!(err, Bank2FlashError::UncorrectableEcc)
    }
}

impl SplitEraseFlash for Bank2EccFlash {
    fn set_watchdog_armed(&mut self, armed: bool) {
        self.watchdog_armed = armed;
    }

    fn is_erase_in_flight(&self) -> bool {
        self.erase_tracker.is_active()
    }

    fn erase_in_flight_range(&self) -> Option<(u32, u32)> {
        self.erase_tracker
            .active_sector()
            .and_then(bank2_param_sector_range)
    }

    fn start_sector_erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        self.begin_sector_erase(from, to)
    }

    fn poll_sector_erase(&mut self) -> Result<bool, Self::Error> {
        self.step_sector_erase()
    }

    fn erase_in_progress_error() -> Self::Error {
        Bank2FlashError::EraseInProgress
    }
}

/// Internal `STM32H743` Bank 2 (`0x081C_0000..0x0820_0000`) `CRC-32C` parameter storage handle.
pub struct Bank2ParamStorage {
    store: ParamStore<Bank2EccFlash>,
    boot_state: BootParamState,
}

impl Bank2ParamStorage {
    fn init_bank2(flash_peri: Peri<'static, peripherals::FLASH>) -> Self {
        let layout = Flash::new_blocking(flash_peri).into_blocking_regions();
        let bank2 = Bank2EccFlash::new(layout.bank2_region);
        let mut store = ParamStore::new(
            bank2,
            PARAM_SECTOR_A_OFFSET,
            PARAM_SECTOR_B_OFFSET,
            PARAM_SECTOR_SIZE,
        )
        .expect("valid STM32H7 Bank 2 sector geometry");
        let defaults = ParamBlock::ark_fpv_default();
        let boot_state = BootParamState::load_ecc(&mut store, &defaults);

        match boot_state.status {
            BootParamStatus::Loaded {
                generation,
                formatted_fresh,
                corrupt_slots_skipped,
            } => {
                defmt::info!(
                    "ark_h7 param: Bank2 CRC32C v2 store ok (gen={}, fresh={}, skipped={})",
                    generation,
                    formatted_fresh,
                    corrupt_slots_skipped,
                );
            }
            BootParamStatus::UnsupportedNewerVersion {
                version,
                generation,
            } => {
                defmt::warn!(
                    "ark_h7 param: Bank2 holds newer BBPM schema v{} (gen={}); locking store read-only and keeping actuators at 0V LOW",
                    version,
                    generation,
                );
            }
            BootParamStatus::CorruptUnrecovered => {
                defmt::warn!(
                    "ark_h7 param: Bank2 non-blank corrupt slots (zero valid CRC32C); keeping actuators locked at 0V LOW until explicit save"
                );
            }
            BootParamStatus::FlashReadFailed => {
                defmt::warn!(
                    "ark_h7 param: Bank2 Flash read fault; keeping actuators locked at 0V LOW"
                );
            }
        }

        Self { store, boot_state }
    }

    /// Advances non-blocking Bank 2 inactive-sector pre-compaction and bounded rescan (`<= 8`
    /// flashword reads per watchdog-armed call, zero interrupt masking, zero `IWDG1` feeding),
    /// applying any disarmed actuator profile transition (including `0V LOW` fallback on rescan
    /// error) before returning the storage `Result`.
    pub fn prepare_compaction_step_disarmed<R>(
        &mut self,
        watchdog_armed: bool,
        guard: DisarmedActuatorGuard,
        reconfigure_disarmed: R,
    ) -> Result<bool, ParamStoreError<Bank2FlashError>>
    where
        R: FnOnce(ActuatorConfig),
    {
        self.boot_state.prepare_compaction_step_disarmed(
            &mut self.store,
            watchdog_armed,
            guard,
            reconfigure_disarmed,
        )
    }

    pub fn save_if_changed_disarmed<R>(
        &mut self,
        params: &ParamBlock,
        watchdog_armed: bool,
        guard: DisarmedActuatorGuard,
        reconfigure_disarmed: R,
    ) -> Result<bool, ParamStoreError<Bank2FlashError>>
    where
        R: FnOnce(ActuatorConfig),
    {
        self.boot_state.save_if_changed_split_disarmed(
            &mut self.store,
            params,
            watchdog_armed,
            guard,
            reconfigure_disarmed,
        )
    }
}

/// `ARK FPV` `TELEM` (`UART7`) ring-buffered DMA RX capacity (`1024` bytes = `4x MAX_WIRE_FRAME_LEN`)
/// placed in DMA-reachable `D1 AXISRAM` (`0x2400_0000`, enforced by `firmware/bbpilot/build.rs`).
pub const UART7_DMA_RX_RING_BYTES: usize = 1024;

/// Bounded single-frame `UART7` TX timeout (`5 ms`) when `PE10` (`nCTS`) is held HIGH (`Pull::Up`
/// unplugged harness or stalled companion), keeping the TX task responsive without blocking `main`.
pub const UART7_TX_WRITE_TIMEOUT_US: u64 = 5_000;

struct AlignedDmaRxRing([u8; UART7_DMA_RX_RING_BYTES]);

static mut UART7_RX_DMA_RING: AlignedDmaRxRing = AlignedDmaRxRing([0u8; UART7_DMA_RX_RING_BYTES]);
static UART7_RING_CLAIMED: AtomicBool = AtomicBool::new(false);

struct ArkUart7Pins {
    uart7: Peri<'static, peripherals::UART7>,
    tx: Peri<'static, peripherals::PE8>,
    rx: Peri<'static, peripherals::PF6>,
    rts: Peri<'static, peripherals::PF8>,
    cts: Peri<'static, peripherals::PE10>,
    tx_dma: Peri<'static, peripherals::DMA1_CH2>,
    rx_dma: Peri<'static, peripherals::DMA1_CH3>,
}

impl ArkUart7Pins {
    fn into_split_trunk(
        self,
        baud_bps: u32,
    ) -> (UartTx<'static, Async>, RingBufferedUartRx<'static>) {
        let effective_baud = if is_valid_trunk_baud(baud_bps) {
            baud_bps
        } else {
            defmt::warn!(
                "ark_h7 uart7: invalid baud {} requested, clamping to default {}",
                baud_bps,
                DEFAULT_TRUNK_BAUD,
            );
            DEFAULT_TRUNK_BAUD
        };

        let claimed = UART7_RING_CLAIMED
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_ok();
        assert!(claimed, "ARK FPV UART7 DMA RX ring buffer claimed twice");

        let mut cfg = usart::Config::default();
        cfg.baudrate = effective_baud;
        // Pull `PF6` (`RX`) HIGH to UART idle-mark when the 5-wire trunk is unplugged so floating
        // input noise cannot generate spurious framing/break interrupt storms.
        cfg.rx_pull = Pull::Up;
        // Pull `PE10` (`nCTS`, active-low Clear-To-Send) HIGH when unplugged so `UART7` suppresses
        // stray TX bursts into an unpowered/disconnected companion until the companion drives `RTS` LOW.
        cfg.cts_pull = Pull::Up;
        cfg.detect_previous_overrun = true;

        let uart = Uart::new_with_rtscts(
            self.uart7,
            self.rx,
            self.tx,
            self.rts,
            self.cts,
            self.tx_dma,
            self.rx_dma,
            ArkIrqs,
            cfg,
        )
        .expect("valid ARK FPV UART7 RTS/CTS configuration");

        let (tx, rx) = uart.split();
        // SAFETY: `UART7_RING_CLAIMED` atomically guarantees single-caller exclusive `'static`
        // ownership of `UART7_RX_DMA_RING`, which resides in `RAM` (`D1 AXISRAM` `0x2400_0000`).
        let dma_ring: &'static mut [u8] =
            unsafe { &mut (*core::ptr::addr_of_mut!(UART7_RX_DMA_RING)).0 };
        let mut ring_rx = rx.into_ring_buffered(dma_ring);
        ring_rx.start_uart();

        defmt::info!(
            "ark_h7 uart7: TELEM online at {} bps (PE8 TX, PF6 RX, PF8 RTS, PE10 CTS, {}B DMA ring)",
            effective_baud,
            UART7_DMA_RX_RING_BYTES,
        );
        (tx, ring_rx)
    }
}

#[embassy_executor::task]
async fn uart7_trunk_rx_task(mut rx: RingBufferedUartRx<'static>) {
    let mut chunk = [0u8; 128];
    loop {
        match rx.read(&mut chunk).await {
            Ok(0) => {}
            Ok(n) => {
                let rx_mcu_us = Instant::now().as_micros();
                let _ = crate::trunk::ingest_uart_rx_chunk(rx_mcu_us, &chunk[..n]);
            }
            Err(_err) => {
                crate::trunk::record_uart_rx_error();
                rx.start_uart();
            }
        }
    }
}

#[embassy_executor::task]
async fn uart7_trunk_tx_task(mut tx: UartTx<'static, Async>) {
    let mut telem_rx = crate::trunk::subscribe_telemetry_frames()
        .expect("TELEMETRY_WATCH receiver slot available for UART7 TX task");
    // +1 leading byte reserved for a `0x00` COBS resync delimiter after any cancelled/timed-out
    // DMA write (e.g. byte 0 latched in `UART7->TDR` while `PE10` `nCTS` is pulled HIGH).
    let mut tx_wire_buf = [0u8; MAX_WIRE_FRAME_LEN + 1];
    let mut pending_telemetry = None;
    let mut need_resync_delimiter = false;

    loop {
        if pending_telemetry.is_none() {
            pending_telemetry = telem_rx.try_changed();
        }
        if !crate::trunk::has_pending_control_frame() && pending_telemetry.is_none() {
            match select(crate::trunk::TRUNK_TX_WAKE.wait(), telem_rx.changed()).await {
                Either::First(()) => {
                    if let Some(fresh) = telem_rx.try_changed() {
                        pending_telemetry = Some(fresh);
                    }
                }
                Either::Second(fresh) => {
                    pending_telemetry = Some(fresh);
                }
            }
        } else if let Some(fresh) = telem_rx.try_changed() {
            // Always prefer the freshest 250 Hz telemetry snapshot if a newer tick arrived.
            pending_telemetry = Some(fresh);
        }

        let tx_mcu_us = Instant::now().as_micros();
        let Ok((Some(wire_len), consumed_telem)) = crate::trunk::encode_next_trunk_frame(
            tx_mcu_us,
            pending_telemetry,
            &mut tx_wire_buf[1..],
        ) else {
            pending_telemetry = None;
            continue;
        };
        if consumed_telem {
            pending_telemetry = None;
        }
        let start = usize::from(!need_resync_delimiter);

        // Guard DMA TX with a bounded timeout so an unplugged companion (`PE10` `nCTS` pulled HIGH)
        // never permanently wedges the TX task when a companion is hot-plugged later; `Transfer::drop`
        // cleanly resets the DMA stream before `tx_wire_buf` goes out of borrow scope, and
        // `tx_wire_buf[0] == 0x00` terminates any partial byte left in `UART7->TDR` on recovery.
        match select(
            tx.write(&tx_wire_buf[start..1 + wire_len]),
            AsyncTimer::after(Duration::from_micros(UART7_TX_WRITE_TIMEOUT_US)),
        )
        .await
        {
            Either::First(Ok(())) => {
                need_resync_delimiter = false;
            }
            Either::First(Err(_)) | Either::Second(()) => {
                need_resync_delimiter = true;
            }
        }
    }
}

/// `ARK FPV` `RC` (`USART6`) ring-buffered DMA RX capacity (`32` bytes -> `16`-byte half-transfer
/// / full-transfer IRQ stride) placed in DMA-reachable `D1 AXISRAM` (`0x2400_0000`, enforced by
/// `firmware/bbpilot/build.rs`). With `embassy-stm32` `RingBufferedUartRx` (`eager_reads: None`),
/// intermittent `CRSF`/`GHST` frames wake on STM32's hardware `IDLE` line interrupt (`IDLEIE`),
/// while continuous zero-idle byte streams fall back to `16`-byte DMA half/full transfer interrupts
/// (`381 us` wire time at `420,000` baud 8N1). Bench #56 (`docs/hardware/bench-verification-m1b.md`
/// §1–2) measured sustained `55.5 Hz` `GHST` reception (`>50,000` frames, `0` overruns) with no
/// frame-to-override latency trace; physical end-to-end override latency remains unmeasured on
/// hardware (`#156` for 2-wire ELRS/CRSF was closed as not planned).
pub const USART6_DMA_RX_RING_BYTES: usize = 32;

/// Bounded idle poll interval (`50 ms`) inside `usart6_rc_rx_task` so passive `Auto` bus scanning
/// (`250 ms` dwell) and lock-loss re-scan (`> 1_000 ms` silence) advance deterministically even
/// when the currently selected pin carries zero UART edges.
const USART6_IDLE_POLL_US: u64 = 50_000;

#[repr(align(32))]
struct AlignedUsart6DmaRxRing([u8; USART6_DMA_RX_RING_BYTES]);

static mut USART6_RX_DMA_RING: AlignedUsart6DmaRxRing =
    AlignedUsart6DmaRxRing([0u8; USART6_DMA_RX_RING_BYTES]);
static USART6_RING_CLAIMED: AtomicBool = AtomicBool::new(false);

struct ArkUsart6Pins {
    usart6: Peri<'static, peripherals::USART6>,
    tx_pc6: Peri<'static, peripherals::PC6>,
    rx_pc7: Peri<'static, peripherals::PC7>,
    tx_dma: Peri<'static, peripherals::DMA1_CH4>,
    rx_dma: Peri<'static, peripherals::DMA1_CH5>,
}

struct ActiveUsart6Driver {
    // Keep `UartTx` alive alongside `RingBufferedUartRx` so `Uart` peripheral clocks and GPIO AF
    // configurations stay owned for the exact lifetime of the active bus window, while passive RX
    // never drives TX frames onto the wire until M2.2 telemetry sources exist.
    _tx: UartTx<'static, Async>,
    rx: RingBufferedUartRx<'static>,
    // Holds the unused pin (`PC7` in `PC6` half-duplex, or `PC6` in `PC7` half-duplex) in clean
    // `Input` + `Pull::Up` idle-mark state so floating traces cannot pick up RF/switching noise.
    _unused_pin: Option<Flex<'static>>,
}

struct ArkUsart6RcBus {
    pins: ArkUsart6Pins,
    driver: Option<ActiveUsart6Driver>,
}

impl ArkUsart6RcBus {
    fn new(pins: ArkUsart6Pins, initial_bus: RcPhysicalBus) -> Self {
        let claimed = USART6_RING_CLAIMED
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_ok();
        assert!(claimed, "ARK FPV USART6 DMA RX ring buffer claimed twice");

        let mut this = Self { pins, driver: None };
        this.reconfigure(initial_bus);
        this
    }

    fn reconfigure(&mut self, bus: RcPhysicalBus) {
        // 1. Drop any active `RingBufferedUartRx`, `UartTx`, and `Flex` guard FIRST so `DMA1_CH5`
        //    is stopped, `USART6` is disabled in `RCC`, and `PC6`/`PC7` are cleanly released before
        //    re-binding `USART6_RX_DMA_RING` or reconfiguring GPIO alternate functions.
        drop(self.driver.take());
        cortex_m::asm::dsb();

        let mut cfg = usart::Config::default();
        cfg.baudrate = CRSF_BAUDRATE;
        cfg.rx_pull = Pull::Up;
        cfg.detect_previous_overrun = true;

        // SAFETY: `ArkUsart6RcBus` is instantiated at most once (enforced by `USART6_RING_CLAIMED`
        // and `self.usart6.take()`), and `self.driver` was dropped to `None` above, guaranteeing
        // zero live borrows of `USART6`, `PC6`, `PC7`, `DMA1_CH4`, `DMA1_CH5`, or `USART6_RX_DMA_RING`.
        let (uart, unused_pin) = unsafe {
            match bus {
                RcPhysicalBus::GhstHalfDuplex => {
                    cfg.tx_config = OutputConfig::OpenDrainPullUp;
                    let mut pc7_idle = Flex::new(self.pins.rx_pc7.clone_unchecked());
                    pc7_idle.set_as_input(Pull::Up);
                    let u = Uart::new_half_duplex(
                        self.pins.usart6.clone_unchecked(),
                        self.pins.tx_pc6.clone_unchecked(),
                        self.pins.tx_dma.clone_unchecked(),
                        self.pins.rx_dma.clone_unchecked(),
                        ArkIrqs,
                        cfg,
                        HalfDuplexReadback::Readback,
                    )
                    .expect("valid ARK FPV USART6 PC6 1-wire GHST configuration");
                    (u, Some(pc7_idle))
                }
                RcPhysicalBus::CrsfFullDuplex => {
                    cfg.tx_config = OutputConfig::OpenDrainPullUp;
                    let u = Uart::new(
                        self.pins.usart6.clone_unchecked(),
                        self.pins.rx_pc7.clone_unchecked(),
                        self.pins.tx_pc6.clone_unchecked(),
                        self.pins.tx_dma.clone_unchecked(),
                        self.pins.rx_dma.clone_unchecked(),
                        ArkIrqs,
                        cfg,
                    )
                    .expect("valid ARK FPV USART6 PC6/PC7 2-wire CRSF configuration");
                    (u, None)
                }
                RcPhysicalBus::GhstHalfDuplexSwapped => {
                    cfg.tx_config = OutputConfig::OpenDrainPullUp;
                    let mut pc6_idle = Flex::new(self.pins.tx_pc6.clone_unchecked());
                    pc6_idle.set_as_input(Pull::Up);
                    let u = Uart::new_half_duplex_on_rx(
                        self.pins.usart6.clone_unchecked(),
                        self.pins.rx_pc7.clone_unchecked(),
                        self.pins.tx_dma.clone_unchecked(),
                        self.pins.rx_dma.clone_unchecked(),
                        ArkIrqs,
                        cfg,
                        HalfDuplexReadback::Readback,
                    )
                    .expect("valid ARK FPV USART6 PC7 swapped 1-wire GHST configuration");
                    (u, Some(pc6_idle))
                }
            }
        };

        let (tx, rx) = uart.split();
        // SAFETY: `self.driver` was `None` above, so `USART6_RX_DMA_RING` has zero active borrows
        // and resides in DMA-reachable `D1 AXISRAM` (`0x2400_0000`).
        let dma_ring: &'static mut [u8] =
            unsafe { &mut (*core::ptr::addr_of_mut!(USART6_RX_DMA_RING)).0 };
        let mut ring_rx = rx.into_ring_buffered(dma_ring);
        ring_rx.start_uart();

        self.driver = Some(ActiveUsart6Driver {
            _tx: tx,
            rx: ring_rx,
            _unused_pin: unused_pin,
        });
    }
}

fn rc_bus_label(bus: RcPhysicalBus) -> &'static str {
    match bus {
        RcPhysicalBus::GhstHalfDuplex => "GHST_1W_PC6",
        RcPhysicalBus::CrsfFullDuplex => "CRSF_2W_PC6_PC7",
        RcPhysicalBus::GhstHalfDuplexSwapped => "GHST_1W_PC7_SWAP",
    }
}

#[embassy_executor::task]
async fn usart6_rc_rx_task(mut rc_bus: ArkUsart6RcBus) {
    let mut chunk = [0u8; 64];
    loop {
        let rx_res = {
            let active = rc_bus
                .driver
                .as_mut()
                .expect("USART6 RC driver initialized");
            select(
                active.rx.read(&mut chunk),
                AsyncTimer::after(Duration::from_micros(USART6_IDLE_POLL_US)),
            )
            .await
        };

        match rx_res {
            Either::First(Ok(0)) => {}
            Either::First(Ok(n)) => {
                let rx_mcu_us = Instant::now().as_micros();
                let _ = crate::rc::ingest_rc_rx_chunk(rx_mcu_us, &chunk[..n]);
            }
            Either::First(Err(_err)) => {
                crate::rc::record_rc_uart_error();
                if let Some(active) = rc_bus.driver.as_mut() {
                    active.rx.start_uart();
                }
            }
            Either::Second(()) => {}
        }

        let now_mcu_us = Instant::now().as_micros();
        if let Some(next_bus) = crate::rc::poll_rc_bus_switch(now_mcu_us) {
            rc_bus.reconfigure(next_bus);
            defmt::debug!(
                "ark_h7 usart6: RC auto-scan switched to {} ({} bps)",
                rc_bus_label(next_bus),
                CRSF_BAUDRATE,
            );
        }
    }
}

/// `ARK FPV` `GPS` (`USART1`: `PB6` TX DMA, `PB7` RX DMA w/ `Pull::Up`, `PB8` `nTX_EN` active-low,
/// `PB9` `nRX_EN` active-low) ring-buffered DMA RX capacity (`512` bytes > `2x` 13-servo `Sync Read`
/// status burst) placed in DMA-reachable `D1 AXISRAM` (`0x2401_8000..0x2408_0000`).
pub const USART1_DXL_DMA_RX_RING_BYTES: usize = 512;

/// Number of Gate-1 `PhoneBot` `XL430-W250-T` joints (`IDs 1..=13`) polled at `200 Hz`.
pub const DXL_PHONEBOT_JOINT_COUNT: usize = 13;

/// Bitmask covering Gate-1 `PhoneBot` joint `IDs 1..=13` (`0x1FFF`).
pub const DXL_PHONEBOT_JOINT_MASK: u16 = 0x1FFF;

/// Bounded per-cycle `Sync Read` receive deadline (`3_000 us`) inside the `5_000 us` (`200 Hz`)
/// cycle budget (`~1.90 ms` modelled wire cycle across 13 `XL430`s at `2 Mbps`, `RDT = 5`).
pub const DXL_SYNC_READ_DEADLINE_US: u64 = 3_000;

/// Fault flag set in [`JointBusTelemetry::fault`] when a polled servo misses the `Sync Read` window.
pub use bbdxl::DXL_FAULT_TIMEOUT_BIT;

#[repr(align(32))]
struct AlignedUsart1DxlDmaRxRing([u8; USART1_DXL_DMA_RX_RING_BYTES]);

static mut USART1_DXL_RX_DMA_RING: AlignedUsart1DxlDmaRxRing =
    AlignedUsart1DxlDmaRxRing([0u8; USART1_DXL_DMA_RX_RING_BYTES]);
static USART1_DXL_RING_CLAIMED: AtomicBool = AtomicBool::new(false);

static DXL_CMD_WATCH: Watch<CriticalSectionRawMutex, JointBusCommand, 2> = Watch::new();
static DXL_TELEM_WATCH: Watch<CriticalSectionRawMutex, JointBusTelemetry, 2> = Watch::new();

/// Non-blocking `1 kHz` [`JointBus`] handle bridging `LeggedPostureSupervisor` to the `200 Hz`
/// `USART1` DMA [`DxlUartBus`] task without awaiting serial I/O in the control loop.
pub struct ArkDxlJointBusHandle {
    last_telemetry: JointBusTelemetry,
}

impl Default for ArkDxlJointBusHandle {
    fn default() -> Self {
        Self::new()
    }
}

impl ArkDxlJointBusHandle {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            last_telemetry: JointBusTelemetry::empty(),
        }
    }
}

impl JointBus for ArkDxlJointBusHandle {
    type Error = core::convert::Infallible;

    fn write_command(&mut self, cmd: &JointBusCommand) -> Result<(), Self::Error> {
        DXL_CMD_WATCH.sender().send(*cmd);
        Ok(())
    }

    fn read_telemetry(&mut self) -> Result<JointBusTelemetry, Self::Error> {
        if let Some(fresh) = DXL_TELEM_WATCH.try_get() {
            self.last_telemetry = fresh;
        }
        Ok(self.last_telemetry)
    }
}

struct ArkUsart1DxlPins {
    usart1: Peri<'static, peripherals::USART1>,
    tx_pb6: Peri<'static, peripherals::PB6>,
    rx_pb7: Peri<'static, peripherals::PB7>,
    n_tx_en_pb8: Peri<'static, peripherals::PB8>,
    n_rx_en_pb9: Peri<'static, peripherals::PB9>,
    tx_dma: Peri<'static, peripherals::DMA1_CH6>,
    rx_dma: Peri<'static, peripherals::DMA1_CH7>,
}

/// `ARK FPV` `USART1` (`2,000,000` baud `8N1`) half-duplex `TI SN74LV125AN` tri-state DMA driver
/// for `13x ROBOTIS DYNAMIXEL XL430-W250-T` (`IDs 1..=13`).
///
/// Break-before-make turnaround law:
/// - Idle RX (boot & post-TX): `PB8 = HIGH` (`nTX_EN` off / tri-state), `PB9 = LOW` (`nRX_EN` on).
/// - TX burst: `PB9 = HIGH` (blank RX echo) -> `PB8 = LOW` (drive bus) -> DMA TX + wait
///   `USART1 ISR.TC` -> `PB8 = HIGH` (tri-state TX) -> `PB9 = LOW` (re-enable RX).
pub struct DxlUartBus {
    tx: UartTx<'static, Async>,
    rx: RingBufferedUartRx<'static>,
    n_tx_en: Output<'static>,
    n_rx_en: Output<'static>,
    servo_ids: [u8; DXL_PHONEBOT_JOINT_COUNT],
    torque_enabled_mask: u16,
    parser: DxlStatusParser,
    tx_buf: [u8; DXL_MAX_FRAME_LEN],
}

impl DxlUartBus {
    fn from_pins(pins: ArkUsart1DxlPins) -> Self {
        let claimed = USART1_DXL_RING_CLAIMED
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_ok();
        assert!(
            claimed,
            "ARK FPV USART1 DXL DMA RX ring buffer claimed twice"
        );

        // Enforce break-before-make idle RX state (`PB8 = HIGH`, `PB9 = LOW`) before enabling USART1.
        let n_tx_en = Output::new(pins.n_tx_en_pb8, Level::High, Speed::VeryHigh);
        let n_rx_en = Output::new(pins.n_rx_en_pb9, Level::Low, Speed::VeryHigh);

        let mut cfg = usart::Config::default();
        cfg.baudrate = DXL_BAUDRATE_2M;
        cfg.rx_pull = Pull::Up;
        cfg.detect_previous_overrun = true;

        let uart = Uart::new(
            pins.usart1,
            pins.rx_pb7,
            pins.tx_pb6,
            pins.tx_dma,
            pins.rx_dma,
            ArkIrqs,
            cfg,
        )
        .expect("valid ARK FPV USART1 2 Mbps DXL configuration");
        let (tx, rx) = uart.split();

        // SAFETY: `USART1_DXL_RING_CLAIMED` atomically guarantees single-caller exclusive `'static`
        // ownership of `USART1_DXL_RX_DMA_RING` in `D1 AXISRAM` (`0x2401_8000..0x2408_0000`).
        let dma_ring: &'static mut [u8] =
            unsafe { &mut (*core::ptr::addr_of_mut!(USART1_DXL_RX_DMA_RING)).0 };
        let mut ring_rx = rx.into_ring_buffered(dma_ring);
        ring_rx.start_uart();

        defmt::info!(
            "ark_h7 usart1: DxlUartBus online at {} bps (PB6 TX DMA1_CH6, PB7 RX DMA1_CH7 Pull::Up, PB8 nTX_EN=HIGH, PB9 nRX_EN=LOW, {}B DMA ring)",
            DXL_BAUDRATE_2M,
            USART1_DXL_DMA_RX_RING_BYTES,
        );

        Self {
            tx,
            rx: ring_rx,
            n_tx_en,
            n_rx_en,
            servo_ids: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13],
            torque_enabled_mask: 0xFFFF, // force initial Sync Write Torque Enable = 0 on first cycle
            parser: DxlStatusParser::new(),
            tx_buf: [0u8; DXL_MAX_FRAME_LEN],
        }
    }

    async fn tx_frame_break_before_make(&mut self, len: usize, drain_rx_before_open: bool) {
        // 1. Blank RX echo first (`PB9 = HIGH`), then assert TX driver (`PB8 = LOW`).
        self.n_rx_en.set_high();
        cortex_m::asm::dsb();
        self.n_tx_en.set_low();
        cortex_m::asm::dsb();

        // 2. Transmit via DMA and wait for `USART1 ISR.TC` (final stop bit shifted out).
        let _ = self.tx.write(&self.tx_buf[..len]).await;
        let _ = self.tx.flush().await;
        let mut tc_spins = 0u32;
        while !pac::USART1.isr().read().tc() && tc_spins < 4_096 {
            tc_spins += 1;
        }
        cortex_m::asm::dsb();

        // 3. Tri-state TX driver first (`PB8 = HIGH`), optionally drain stale RX bytes while
        //    RX echo is still blanked (`PB9 = HIGH`), then re-enable RX (`PB9 = LOW`).
        self.n_tx_en.set_high();
        cortex_m::asm::dsb();
        if drain_rx_before_open {
            let mut rx_adapter = ArkDxlRxAdapter { rx: &mut self.rx };
            drain_stale_rx(&mut rx_adapter, &mut self.parser, 16);
        }
        self.n_rx_en.set_low();
        cortex_m::asm::dsb();
    }

    /// Executes one deterministic `200 Hz` `Sync Write (0x83)` + `Sync Read (0x82)` cycle across
    /// `IDs 1..=13`, validating goal representability BEFORE deriving the torque mask, isolating
    /// each `3 ms` response window via echo-blanked RX drain and timer-first deadline checks,
    /// ignoring `tau_ff_nm`, and reporting `trq_nm = [0.0; 16]` and fail-closed `vbus_mv = [0, 0]`.
    pub async fn exchange_cycle(
        &mut self,
        cmd: &JointBusCommand,
        now_us: u64,
    ) -> JointBusTelemetry {
        let mut pos_rad = [0.0f32; DXL_PHONEBOT_JOINT_COUNT];
        let mut i = 0;
        while i < DXL_PHONEBOT_JOINT_COUNT {
            pos_rad[i] = cmd.targets[i].pos_rad;
            i += 1;
        }
        let plan = plan_xl430_writes(
            &self.servo_ids,
            cmd.mode == JointOutputMode::ImpedanceControl,
            cmd.active_mask & DXL_PHONEBOT_JOINT_MASK,
            &pos_rad,
        );

        // 1. Sync Write Torque Enable (Addr 64, 1 B x 13) on state change or while TorqueOff.
        //    Unrepresentable goals were already cleared from `plan.torque_mask`, turning any
        //    previously enabled out-of-range axis off rather than leaving a stale goal enabled.
        if plan.torque_mask != self.torque_enabled_mask || plan.torque_mask == 0 {
            if let Ok(len) = encode_sync_write_torque_enable(&plan.torque_entries, &mut self.tx_buf)
            {
                self.tx_frame_break_before_make(len, false).await;
                self.torque_enabled_mask = plan.torque_mask;
            }
        }

        // 2. Sync Write Goal Position (Addr 116, 4 B LE x N) for validated enabled axes only.
        if plan.goal_count > 0
            && let Ok(len) = encode_sync_write_goal_position(
                &plan.goal_entries[..plan.goal_count],
                &mut self.tx_buf,
            )
        {
            self.tx_frame_break_before_make(len, false).await;
        }

        // 3. Sync Read Present Velocity + Present Position (Addr 128, 8 B x 13) with echo-blanked
        //    stale RX drain and timer-first absolute 3 ms deadline enforcement.
        let mut telem = JointBusTelemetry {
            uptime_us: now_us,
            ..JointBusTelemetry::empty()
        };
        if let Ok(len) = encode_sync_read_present_vel_pos(&self.servo_ids, &mut self.tx_buf) {
            self.tx_frame_break_before_make(len, true).await;
            let deadline_us = Instant::now()
                .as_micros()
                .saturating_add(DXL_SYNC_READ_DEADLINE_US);
            let mut rx_adapter = ArkDxlRxAdapter { rx: &mut self.rx };
            let rx_res = collect_xl430_sync_read(
                &mut rx_adapter,
                &mut self.parser,
                &self.servo_ids,
                deadline_us,
            )
            .await;
            telem.active_mask = rx_res.seen_mask;
            let mut j = 0;
            while j < DXL_PHONEBOT_JOINT_COUNT {
                telem.vel_rad_s[j] = rx_res.vel_rad_s[j];
                telem.pos_rad[j] = rx_res.pos_rad[j];
                telem.trq_nm[j] = 0.0;
                telem.fault[j] = rx_res.fault[j];
                j += 1;
            }
        }
        telem
    }
}

struct ArkDxlRxAdapter<'a> {
    rx: &'a mut RingBufferedUartRx<'static>,
}

impl DxlRxSource for ArkDxlRxAdapter<'_> {
    type Error = usart::Error;

    fn now_us(&self) -> u64 {
        Instant::now().as_micros()
    }

    fn try_drain_rx(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        match poll_once(self.rx.read(buf)) {
            core::task::Poll::Ready(res) => res,
            core::task::Poll::Pending => Ok(0),
        }
    }

    fn restart_rx(&mut self) {
        self.rx.start_uart();
    }

    async fn read_until_deadline(
        &mut self,
        buf: &mut [u8],
        deadline_us: u64,
    ) -> Option<Result<usize, Self::Error>> {
        if Instant::now().as_micros() >= deadline_us {
            return None;
        }
        // Poll the timer FIRST so expiry coinciding with a ready read or ready error never
        // accepts late bytes or retries past the 3 ms window.
        match select(
            AsyncTimer::at(Instant::from_micros(deadline_us)),
            self.rx.read(buf),
        )
        .await
        {
            Either::First(()) => None,
            Either::Second(res) => Some(res),
        }
    }
}

#[embassy_executor::task]
async fn usart1_dxl_bus_task(mut bus: DxlUartBus) {
    let mut ticker = Ticker::every(Duration::from_millis(5));
    let mut active_cmd = JointBusCommand::torque_off();
    loop {
        ticker.next().await;
        if let Some(latest) = DXL_CMD_WATCH.try_get() {
            active_cmd = latest;
        }
        let now_us = Instant::now().as_micros();
        let telem = bus.exchange_cycle(&active_cmd, now_us).await;
        DXL_TELEM_WATCH.sender().send(telem);
    }
}

/// Typed `ARK FPV` board handle encapsulating `StatusLeds`, private `PE6` `nARMED` interlock,
/// 9-channel `TIM5`/`TIM8`/`TIM4` PWM output banks, `SPI1` DMA IMU, `UART7` `RTS`/`CTS` companion
/// trunk pins, `USART6` `GHST`/`CRSF` RC pins, `USART1` `DxlUartBus` pins, Bank 2 `CRC-32C`
/// parameter storage, `RCC.RSR` reset-cause snapshot, and `IWDG1` hardware watchdog.
pub struct Board {
    pub leds: StatusLeds,
    arm: ArmInterlock,
    actuators: ActuatorOutputs,
    imu: ArkSpiImu,
    uart7: Option<ArkUart7Pins>,
    usart6: Option<ArkUsart6Pins>,
    usart1_dxl: Option<ArkUsart1DxlPins>,
    params: Bank2ParamStorage,
    boot_entropy: Result<[u32; 3], bbwire::BootEntropyError>,
    reset_cause: super::ResetCause,
    watchdog: super::ControlLoopWatchdog,
}

impl Board {
    #[must_use]
    pub const fn actuators(&self) -> &ActuatorOutputs {
        &self.actuators
    }

    /// Returns `true` ONLY when hardware `PE6` (`nARMED`) is driven LOW (`false` while locked
    /// disarmed in Phase 1).
    #[must_use]
    pub const fn is_armed(&self) -> bool {
        self.arm.is_driven_low()
    }

    #[must_use]
    pub const fn params(&self) -> &ParamBlock {
        &self.params.boot_state.active_params
    }

    #[must_use]
    pub const fn boot_param_state(&self) -> &BootParamState {
        &self.params.boot_state
    }

    #[must_use]
    pub const fn param_generation(&self) -> u32 {
        self.params.store.generation()
    }

    #[must_use]
    pub const fn reset_cause(&self) -> super::ResetCause {
        self.reset_cause
    }

    /// Unleashes `IWDG1` (`25 ms` window) immediately before entering the `1 kHz` control loop.
    pub fn unleash_watchdog(&mut self) {
        self.watchdog.unleash();
    }

    /// Pets `IWDG1`. Must ONLY be called once per completed `1 kHz` `CommandMux` + actuator step.
    #[inline]
    pub fn pet_watchdog(&mut self) {
        self.watchdog.pet();
    }

    /// Returns bounded per-boot initialized hardware entropy words (`STM32H7` `RNG`, 96-bit
    /// factory UID, post-bringup timer ticks, and parameter generation) for seeding
    /// [`bbwire::HelloFrame::session_nonce`].
    pub fn boot_session_entropy(&self) -> Result<[u32; 5], bbwire::BootEntropyError> {
        let [trng_lo, trng_hi, uid_folded] = self.boot_entropy?;
        let ticks = Instant::now().as_ticks();
        Ok([
            trng_lo,
            trng_hi,
            uid_folded,
            ticks as u32,
            ((ticks >> 32) as u32) ^ self.param_generation(),
        ])
    }

    #[must_use]
    pub const fn imu_health(&self) -> ImuHealth {
        self.imu.session.health()
    }

    #[must_use]
    pub const fn last_imu_sample(&self) -> Option<ImuSample> {
        self.imu.session.last_sample()
    }

    pub fn prepare_param_compaction_step(
        &mut self,
    ) -> Result<bool, ParamStoreError<ParamFlashError>> {
        let guard = DisarmedActuatorGuard {
            armed: self.is_armed(),
            current_config: *self.actuators.config(),
        };
        let watchdog_armed = self.watchdog.is_armed();
        let arm = &mut self.arm;
        let actuators = &mut self.actuators;
        self.params
            .prepare_compaction_step_disarmed(watchdog_armed, guard, |target_cfg| {
                arm.ensure_disarmed();
                actuators.reconfigure_disarmed(target_cfg);
            })
    }

    pub fn save_params_if_changed(
        &mut self,
        params: &ParamBlock,
    ) -> Result<bool, ParamStoreError<ParamFlashError>> {
        let guard = DisarmedActuatorGuard {
            armed: self.is_armed(),
            current_config: *self.actuators.config(),
        };
        let watchdog_armed = self.watchdog.is_armed();
        let arm = &mut self.arm;
        let actuators = &mut self.actuators;
        self.params
            .save_if_changed_disarmed(params, watchdog_armed, guard, |target_cfg| {
                arm.ensure_disarmed();
                actuators.reconfigure_disarmed(target_cfg);
            })
    }

    /// Configures `ARK FPV` `TELEM` (`UART7`: `PE8` `TX`, `PF6` `RX`, `PF8` `RTS`, `PE10` `CTS`)
    /// with hardware `RTS`/`CTS` flow control and spawns decoupled ring-buffered DMA RX/TX tasks.
    pub fn spawn_companion_trunk(&mut self, spawner: Spawner, baud_bps: u32) -> bool {
        let Some(pins) = self.uart7.take() else {
            return false;
        };
        let (tx, rx) = pins.into_split_trunk(baud_bps);
        spawner.spawn(uart7_trunk_rx_task(rx).expect("UART7 RX task slot available"));
        spawner.spawn(uart7_trunk_tx_task(tx).expect("UART7 TX task slot available"));
        true
    }

    /// Configures `ARK FPV` `RC` (`USART6` at `420,000` baud uninverted: 1-wire `GHST` on Pin 3
    /// `PC6` `USART6_TX` via `Uart::new_half_duplex`, 2-wire `CRSF` on `PC6` `TX` / `PC7` `RX` via
    /// `Uart::new`, or swapped `PC7` `Uart::new_half_duplex_on_rx`) and spawns the ring-buffered
    /// `DMA1_CH5` RC task feeding `crate::rc::RC_SNAPSHOT_WATCH`.
    pub fn spawn_rc_receiver(&mut self, spawner: Spawner, mode: RcReceiverMode) -> bool {
        let Some(pins) = self.usart6.take() else {
            return false;
        };
        let initial_bus = crate::rc::configure_rc_endpoint(mode);
        let rc_bus = ArkUsart6RcBus::new(pins, initial_bus);
        defmt::info!(
            "ark_h7 usart6: RC online at {} bps (mode={}, initial_bus={}, {}B DMA ring)",
            CRSF_BAUDRATE,
            mode.to_raw(),
            rc_bus_label(initial_bus),
            USART6_DMA_RX_RING_BYTES,
        );
        spawner.spawn(usart6_rc_rx_task(rc_bus).expect("USART6 RC task slot available"));
        true
    }

    /// Configures `ARK FPV` `GPS` (`USART1` `2,000,000` baud `8N1`, `PB6` TX `DMA1_CH6`, `PB7` RX
    /// `DMA1_CH7` w/ `Pull::Up`, `PB8` `nTX_EN` active-low, `PB9` `nRX_EN` active-low) and spawns
    /// the decoupled `200 Hz` [`DxlUartBus`] task (`Biped` only; leaves `PB6`–`PB9` untouched on
    /// other domains).
    pub fn spawn_dxl_joint_bus(&mut self, spawner: Spawner) -> bool {
        let Some(pins) = self.usart1_dxl.take() else {
            return false;
        };
        let dxl_bus = DxlUartBus::from_pins(pins);
        spawner.spawn(usart1_dxl_bus_task(dxl_bus).expect("USART1 DXL task slot available"));
        true
    }

    /// Probes `SPI1` (`IIM-42653` / `LSM6DSV32X`) while holding `PE6` (`nARMED`) disarmed.
    pub async fn bringup_sensors(&mut self) -> Option<ImuVariant> {
        self.enforce_disarmed();
        let rotation = self.params.boot_state.active_params.imu_rotation;
        let variant = self.imu.probe_and_init(rotation).await;
        self.leds.set_red(variant.is_none());
        variant
    }

    /// Performs one `1 kHz` `DRDY`-paced `SPI1` DMA inertial read with active parameter calibration.
    pub async fn step_imu_1khz(&mut self) -> Option<ImuSample> {
        let cal = self.params.boot_state.active_params;
        self.imu.sample_1khz(&cal).await
    }

    /// Performs one `1 kHz` `DRDY`-paced `SPI1` DMA inertial read while servicing `RC_MUX_WAKE`
    /// concurrently via [`bbcore::await_step_servicing_rc`] without cancelling the in-flight `SPI1`
    /// / `DRDY` future, enforcing disarmed `PE6` (`nARMED`) + PWM state on every wake.
    pub async fn step_imu_1khz_servicing_rc<F>(&mut self, mut on_rc_wake: F) -> Option<ImuSample>
    where
        F: FnMut(),
    {
        let cal = self.params.boot_state.active_params;
        let imu = &mut self.imu;
        let actuators = &mut self.actuators;
        let arm = &mut self.arm;
        bbcore::await_step_servicing_rc(
            imu.sample_1khz(&cal),
            || crate::rc::RC_MUX_WAKE.wait(),
            || {
                on_rc_wake();
                arm.ensure_disarmed();
                actuators.stage_disarmed();
                crate::rc::set_board_arm_inhibit(arm.is_driven_low(), Instant::now().as_micros());
            },
        )
        .await
    }

    /// Forces `PE6` (`nARMED`) high-Z before staging disarmed pulse widths across all 9 PWM channels.
    pub fn enforce_disarmed(&mut self) {
        self.arm.ensure_disarmed();
        self.actuators.stage_disarmed();
    }

    /// Toggles the disarmed heartbeat indicator (`nLED_BLUE`), enforces disarmed interlock state,
    /// and opportunistically steps non-blocking Bank 2 inactive-sector pre-compaction.
    pub fn heartbeat_disarmed(&mut self) {
        if self.is_armed() {
            self.enforce_disarmed();
        }
        let _ = self.prepare_param_compaction_step();
        self.leds.toggle_blue();
    }
}

#[inline(always)]
unsafe fn force_pins_low_push_pull<const N: usize>(port: pac::gpio::Gpio, pins: [usize; N]) {
    port.bsrr().write(|w| {
        for pin in pins {
            w.set_br(pin, true);
        }
    });
    port.otyper().modify(|w| {
        for pin in pins {
            w.set_ot(pin, pac::gpio::vals::Ot::PUSH_PULL);
        }
    });
    port.pupdr().modify(|w| {
        for pin in pins {
            w.set_pupdr(pin, pac::gpio::vals::Pupdr::PULL_DOWN);
        }
    });
    port.moder().modify(|w| {
        for pin in pins {
            w.set_moder(pin, pac::gpio::vals::Moder::OUTPUT);
        }
    });
}

/// Lock-free, zero-stack-frame `ARK FPV` emergency pin-safe routine for `#[panic_handler]` and
/// `HardFault`:
/// 1. Masks interrupts (`cpsid i`) and enables `GPIOE`/`GPIOI`/`GPIOH`/`GPIOD` clocks in `RCC.AHB4ENR`;
/// 2. Releases `PE6` (`nARMED`) to floating high-Z (`GPIOE.PUPDR = FLOATING`, `GPIOE.MODER = INPUT`);
/// 3. Disables `TIM8` (`BDTR.MOE = 0`, `CCER = 0`, `CR1.CEN = 0`), `TIM5`, and `TIM4` when clocked;
/// 4. Drives all 9 actuator pins (`PI0`, `PH12`, `PH11`, `PH10`, `PI5`, `PI6`, `PI7`, `PI2`, `PD12`)
///    to glitch-free push-pull `0 V` LOW (`BSRR.BR -> OTYPER -> PUPDR -> MODER = OUTPUT`) + `dsb()`.
///
/// # Safety
/// Bypasses Embassy peripheral borrows exclusively on terminal fault/panic paths immediately prior
/// to `SCB::sys_reset()`.
#[inline(always)]
pub unsafe fn emergency_safe_actuators() {
    cortex_m::interrupt::disable();

    pac::RCC.ahb4enr().modify(|w| {
        w.set_gpioeen(true);
        w.set_gpioien(true);
        w.set_gpiohen(true);
        w.set_gpioden(true);
    });
    let _ = pac::RCC.ahb4enr().read();

    pac::GPIOE
        .pupdr()
        .modify(|w| w.set_pupdr(6, pac::gpio::vals::Pupdr::FLOATING));
    pac::GPIOE
        .moder()
        .modify(|w| w.set_moder(6, pac::gpio::vals::Moder::INPUT));

    if pac::RCC.apb2enr().read().tim8en() {
        pac::TIM8.bdtr().modify(|w| {
            w.set_moe(false);
            w.set_aoe(false);
        });
        pac::TIM8.ccer().write(|_| {});
        pac::TIM8.cr1().modify(|w| w.set_cen(false));
    }
    if pac::RCC.apb1lenr().read().tim5en() {
        pac::TIM5.ccer().write(|_| {});
        pac::TIM5.cr1().modify(|w| w.set_cen(false));
    }
    if pac::RCC.apb1lenr().read().tim4en() {
        pac::TIM4.ccer().write(|_| {});
        pac::TIM4.cr1().modify(|w| w.set_cen(false));
    }

    // SAFETY: Caller is on an unrecoverable fault/panic path with interrupts masked.
    unsafe {
        force_pins_low_push_pull(pac::GPIOI, [0, 2, 5, 6, 7]);
        force_pins_low_push_pull(pac::GPIOH, [10, 11, 12]);
        force_pins_low_push_pull(pac::GPIOD, [12]);
    }
    // If `USART1` (`DxlUartBus`) was enabled, tri-state `PB8` (`nTX_EN` active-low = HIGH) FIRST
    // before `PB9` (`nRX_EN` = LOW) so a panicking MCU never jams the half-duplex DXL bus.
    if pac::RCC.apb2enr().read().usart1en() {
        pac::RCC.ahb4enr().modify(|w| w.set_gpioben(true));
        let _ = pac::RCC.ahb4enr().read();
        pac::GPIOB.bsrr().write(|w| w.set_bs(8, true));
        pac::GPIOB
            .otyper()
            .modify(|w| w.set_ot(8, pac::gpio::vals::Ot::PUSH_PULL));
        pac::GPIOB
            .moder()
            .modify(|w| w.set_moder(8, pac::gpio::vals::Moder::OUTPUT));
        cortex_m::asm::dsb();
        pac::GPIOB.bsrr().write(|w| w.set_br(9, true));
        pac::GPIOB
            .otyper()
            .modify(|w| w.set_ot(9, pac::gpio::vals::Ot::PUSH_PULL));
        pac::GPIOB
            .moder()
            .modify(|w| w.set_moder(9, pac::gpio::vals::Moder::OUTPUT));
    }
    cortex_m::asm::dsb();
}

/// Initializes Cortex-M7 `I-Cache` + `MPU` stack guard, configures the `ARK FPV` `480 MHz` (`VOS0`)
/// clock tree (`16 MHz` HSE / `1` * `60` = `960 MHz` VCO, `PLL1_Q = 160 MHz`), locks `PE6` (`nARMED`)
/// high-Z, holds all 9 actuator pins at `0 V` LOW until `Bank2Region` `CRC-32C` parameters load,
/// reconfigures disarmed PWM (`400 Hz` Quad `900 us` / `50 Hz` Surface `1_500 us` neutral), powers
/// `SPI1`, and captures `TELEM` (`UART7`), `RC` (`USART6`), and `IWDG1`.
pub fn init() -> Board {
    super::init_cortex_m7_core_and_stack_guard();
    let rcc = super::stm32h743_480mhz_clock_config(HSE_FREQ_HZ, PLL1_PREDIV, PLL1_MUL);
    let p = embassy_stm32::init(rcc);
    let reset_cause = super::read_and_clear_reset_cause();

    // 1. Lock hardware arming line high-Z (DISARMED) before touching any actuator or sensor pin.
    let arm = ArmInterlock::new_disarmed(p.PE6);
    let leds = StatusLeds::new_off(p.PE3, p.PE4, p.PE5);

    // 2. Pre-parameter universal safe state (`OPEN-Q-3` Option A): hold all 9 actuator pins at 0 V
    //    LOW (zero pulses) across every vehicle domain while sampling TRNG and reading Bank 2 Flash
    //    so a surface servo/ESC never sees a 900 us full-reverse pulse before `vehicle_domain` is known.
    let mut actuators = ActuatorOutputs::new_disarmed(
        ActuatorConfig::all_zero_safe(),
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

    // 3. Sample bounded per-boot hardware TRNG (`2 ms` deadline) + 96-bit UID entropy while
    //    actuators remain locked at 0 V LOW, load Bank 2 CRC-32C non-volatile parameters, and
    //    reconfigure TIM5/TIM8/TIM4 cleanly to the loaded domain's disarmed rate/idle pulses ONLY
    //    when Bank 2 parameters loaded cleanly (`Quadcopter`: 400 Hz 900 us Ch 1-4;
    //    `Rover`/`SurfaceBoat`: 50 Hz 1500 us Ch 1-2). On Flash read fault or unrecovered slot
    //    corruption, `disarmed_reconfigure_target` returns `None`, keeping all 9 pins at 0 V LOW!
    let boot_entropy = super::sample_stm32h7_boot_entropy(p.RNG);
    let params = Bank2ParamStorage::init_bank2(p.FLASH);
    if let Some(target_cfg) = params
        .boot_state
        .disarmed_reconfigure_target(actuators.config(), false)
    {
        actuators.reconfigure_disarmed(target_cfg);
    }

    // 4. Enable `PI11` (`VDD_3V3_SENSORS1_EN`) and bind `SPI1` DMA (`PA5`/`PG9`/`PB5`/`PI9` CS, `PF2` DRDY).
    let imu = ArkSpiImu::new_powered(ArkSpi1Pins {
        pwr_en: p.PI11,
        spi1: p.SPI1,
        sck: p.PA5,
        mosi: p.PB5,
        miso: p.PG9,
        cs: p.PI9,
        drdy: p.PF2,
        exti2: p.EXTI2,
        tx_dma: p.DMA1_CH0,
        rx_dma: p.DMA1_CH1,
    });

    // 5. Capture `TELEM` (`UART7`: `PE8` TX, `PF6` RX, `PF8` RTS, `PE10` CTS, `DMA1_CH2` TX, `DMA1_CH3` RX).
    let uart7 = Some(ArkUart7Pins {
        uart7: p.UART7,
        tx: p.PE8,
        rx: p.PF6,
        rts: p.PF8,
        cts: p.PE10,
        tx_dma: p.DMA1_CH2,
        rx_dma: p.DMA1_CH3,
    });

    // 6. Capture `RC` (`USART6`: `PC6` TX Pin 3, `PC7` RX Pin 2, `DMA1_CH4` TX, `DMA1_CH5` RX).
    let usart6 = Some(ArkUsart6Pins {
        usart6: p.USART6,
        tx_pc6: p.PC6,
        rx_pc7: p.PC7,
        tx_dma: p.DMA1_CH4,
        rx_dma: p.DMA1_CH5,
    });

    // 7. Capture `GPS` (`USART1`: `PB6` TX, `PB7` RX, `PB8` nTX_EN, `PB9` nRX_EN, `DMA1_CH6`/`CH7`)
    //    without configuring GPIO modes until `spawn_dxl_joint_bus()` is called for `Biped`.
    let usart1_dxl = Some(ArkUsart1DxlPins {
        usart1: p.USART1,
        tx_pb6: p.PB6,
        rx_pb7: p.PB7,
        n_tx_en_pb8: p.PB8,
        n_rx_en_pb9: p.PB9,
        tx_dma: p.DMA1_CH6,
        rx_dma: p.DMA1_CH7,
    });

    defmt::info!(
        "ark_h7 init: nARMED=high-Z (pwm={}Hz/{}us), max_duties=[tim5={}, tim8={}, tim4={}], param_gen={}, reset_rsr=0x{:08x}",
        actuators.config().pwm_hz(),
        actuators.config().period_us,
        actuators.max_duties()[0],
        actuators.max_duties()[4],
        actuators.max_duties()[8],
        params.store.generation(),
        reset_cause.raw,
    );

    Board {
        leds,
        arm,
        actuators,
        imu,
        uart7,
        usart6,
        usart1_dxl,
        params,
        boot_entropy,
        reset_cause,
        watchdog: super::ControlLoopWatchdog::new_unarmed(p.IWDG1),
    }
}
