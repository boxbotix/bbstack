// SPDX-License-Identifier: Apache-2.0 OR MIT

#[cfg(all(feature = "bsp-ark-h7", feature = "bsp-lucid-h7"))]
compile_error!(
    "Enable only one board feature (`bsp-ark-h7` or `bsp-lucid-h7`); pass `--no-default-features` when selecting `bsp-lucid-h7`."
);

#[cfg(not(any(feature = "bsp-ark-h7", feature = "bsp-lucid-h7")))]
compile_error!("Enable one board feature: `bsp-ark-h7` (default) or `bsp-lucid-h7`.");

#[cfg(feature = "bsp-ark-h7")]
pub mod ark_h7;
#[cfg(feature = "bsp-ark-h7")]
pub use ark_h7::{BOARD_NAME, Board, ImuHealth, ParamFlashError, init};

#[cfg(feature = "bsp-lucid-h7")]
pub mod lucid_h7;
#[cfg(feature = "bsp-lucid-h7")]
pub use lucid_h7::{BOARD_NAME, Board, ImuHealth, ParamFlashError, init};

use bbwire::{
    BOOT_ENTROPY_DEADLINE_US, BOOT_ENTROPY_MAX_POLLS, BootEntropyError, BootEntropyPoll,
    BootEntropySource, collect_bounded_boot_entropy,
};
use embassy_stm32::{Peri, pac, peripherals};
use embassy_time::Instant;

/// Human-readable label for [`BootEntropyError`] diagnostic logging.
#[must_use]
pub const fn boot_entropy_error_label(err: BootEntropyError) -> &'static str {
    match err {
        BootEntropyError::DeadlineExceeded => "deadline_exceeded",
        BootEntropyError::HardwareFault => "hardware_fault",
        BootEntropyError::StuckOutput => "stuck_output",
    }
}

/// Shared `STM32H743` `480 MHz` `SYSCLK` / `240 MHz` `HCLK` / `120 MHz` `APB1..APB4` (`VOS0`)
/// clock configuration driven by an external `HSE` crystal oscillator.
///
/// `HSI48` (`config.rcc.hsi48 = None`) is intentionally excluded from synchronous global `RCC`
/// startup because `embassy_stm32::rcc::init_hsi48` busy-waits unboundedly on `HSI48RDY`; instead,
/// [`Stm32h7BootRngSource`] brings `HSI48` up and gates it back off inside [`collect_bounded_boot_entropy`].
///
/// With `TimerPrescaler::DefaultX2` and `APBPrescaler::DIV2`, all `APB1`/`APB2` hardware timers
/// (`TIM2`, `TIM4`, `TIM5`, `TIM8`, `TIM15`) receive an exact `240 MHz` kernel clock.
pub fn stm32h743_480mhz_clock_config(
    hse_freq_hz: u32,
    prediv: embassy_stm32::rcc::PllPreDiv,
    mul: embassy_stm32::rcc::PllMul,
) -> embassy_stm32::Config {
    use embassy_stm32::rcc::{
        AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllDiv, PllSource, Sysclk, TimerPrescaler,
        VoltageScale,
    };
    use embassy_stm32::time::Hertz;

    let mut config = embassy_stm32::Config::default();
    config.rcc.hsi48 = None;
    config.rcc.hse = Some(Hse {
        freq: Hertz(hse_freq_hz),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv,
        mul,
        fracn: None,
        divp: Some(PllDiv::DIV2), // 960 MHz / 2 = 480 MHz SYSCLK
        divq: Some(PllDiv::DIV6), // 960 MHz / 6 = 160 MHz PLL1_Q (SPI1: /8 = 20 MHz, /16 = 10 MHz)
        divr: Some(PllDiv::DIV2), // 960 MHz / 2 = 480 MHz PLL1_R
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.voltage_scale = VoltageScale::Scale0;
    config.rcc.d1c_pre = AHBPrescaler::DIV1; // 480 MHz Cortex-M7 core
    config.rcc.ahb_pre = AHBPrescaler::DIV2; // 240 MHz AXI / AHB1..AHB4
    config.rcc.apb1_pre = APBPrescaler::DIV2; // 120 MHz APB1 (240 MHz timer kernel clock)
    config.rcc.apb2_pre = APBPrescaler::DIV2; // 120 MHz APB2 (240 MHz timer kernel clock)
    config.rcc.apb3_pre = APBPrescaler::DIV2; // 120 MHz APB3
    config.rcc.apb4_pre = APBPrescaler::DIV2; // 120 MHz APB4
    config.rcc.timer_prescaler = TimerPrescaler::DefaultX2;
    config
}

/// Non-blocking `STM32H743` `HSI48` + `RNG` register adapter (`RM0433 §8.7.2 / §8.7.32 / §34.4`)
/// holding exclusive peripheral ownership via `Peri<'static, peripherals::RNG>` without invoking
/// `embassy_stm32::rcc::init_hsi48` or `embassy_stm32::rng::Rng::new` (both of which busy-wait
/// unboundedly on hardware readiness).
struct Stm32h7BootRngSource {
    _peri: Peri<'static, peripherals::RNG>,
}

impl Stm32h7BootRngSource {
    const fn new(peri: Peri<'static, peripherals::RNG>) -> Self {
        Self { _peri: peri }
    }
}

impl BootEntropySource for Stm32h7BootRngSource {
    fn now_us(&mut self) -> u64 {
        Instant::now().as_micros()
    }

    fn start_oscillator(&mut self) {
        pac::RCC.cr().modify(|w| w.set_hsi48on(true));
    }

    fn is_oscillator_ready(&mut self) -> bool {
        pac::RCC.cr().read().hsi48rdy()
    }

    fn enable(&mut self) {
        pac::RCC
            .d2ccip2r()
            .modify(|w| w.set_rngsel(pac::rcc::vals::Rngsel::HSI48));
        pac::RCC.ahb2enr().modify(|w| w.set_rngen(true));
        let _ = pac::RCC.ahb2enr().read();
        pac::RNG.sr().write(|w| {
            w.set_ceis(false);
            w.set_seis(false);
        });
        pac::RNG.cr().write(|w| {
            w.set_ced(false);
            w.set_ie(false);
            w.set_rngen(true);
        });
    }

    fn reset(&mut self) {
        pac::RNG.cr().write(|w| {
            w.set_ced(false);
            w.set_ie(false);
            w.set_rngen(false);
        });
        pac::RNG.sr().write(|w| {
            w.set_ceis(false);
            w.set_seis(false);
        });
        pac::RNG.cr().write(|w| {
            w.set_ced(false);
            w.set_ie(false);
            w.set_rngen(true);
        });
    }

    fn poll_word(&mut self) -> BootEntropyPoll {
        let sr = pac::RNG.sr().read();
        if sr.cecs() || sr.secs() || sr.ceis() || sr.seis() {
            return BootEntropyPoll::HardwareFault;
        }
        if sr.drdy() {
            return BootEntropyPoll::Ready(pac::RNG.dr().read());
        }
        BootEntropyPoll::NotReady
    }

    fn disable(&mut self) {
        pac::RNG.cr().write(|w| w.set_rngen(false));
        pac::RCC.ahb2enr().modify(|w| w.set_rngen(false));
        pac::RCC.cr().modify(|w| w.set_hsi48on(false));
    }
}

/// Samples bounded per-boot initialized hardware entropy on `STM32H743`:
/// 1. Two conditioned 32-bit words from the hardware `RNG` (`HSI48` TRNG) bounded across `HSI48`
///    oscillator readiness, peripheral enable, fault recovery, and readout by
///    [`BOOT_ENTROPY_DEADLINE_US`] (`2 ms`) and [`BOOT_ENTROPY_MAX_POLLS`] (`4_096`), gating both
///    `RNG` and `HSI48` back off on every return,
/// 2. Folded `STM32` 96-bit factory unique device ID (`embassy_stm32::uid::uid()`).
pub fn sample_stm32h7_boot_entropy(
    rng_peri: Peri<'static, peripherals::RNG>,
) -> Result<[u32; 3], BootEntropyError> {
    let mut rng_source = Stm32h7BootRngSource::new(rng_peri);
    let [trng_lo, trng_hi] = collect_bounded_boot_entropy(
        &mut rng_source,
        BOOT_ENTROPY_DEADLINE_US,
        BOOT_ENTROPY_MAX_POLLS,
    )?;

    let uid = embassy_stm32::uid::uid();
    let uid_0 = u32::from_le_bytes([uid[0], uid[1], uid[2], uid[3]]);
    let uid_1 = u32::from_le_bytes([uid[4], uid[5], uid[6], uid[7]]);
    let uid_2 = u32::from_le_bytes([uid[8], uid[9], uid[10], uid[11]]);
    let uid_folded = uid_0 ^ uid_1.rotate_left(11) ^ uid_2.rotate_left(23);

    Ok([trng_lo, trng_hi, uid_folded])
}
