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

/// Shared `STM32H743` `480 MHz` `SYSCLK` / `240 MHz` `HCLK` / `120 MHz` `APB1..APB4` (`VOS0`)
/// clock configuration driven by an external `HSE` crystal oscillator.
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
