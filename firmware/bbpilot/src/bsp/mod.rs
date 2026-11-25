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

use core::mem::MaybeUninit;
use embassy_stm32::{Peri, bind_interrupts, peripherals, rng};

bind_interrupts!(struct BootRngIrqs {
    RNG => rng::InterruptHandler<peripherals::RNG>;
});

#[unsafe(link_section = ".uninit.bbpilot_boot_nonce")]
static mut BOOT_NONCE_RAM_WORD: MaybeUninit<u32> = MaybeUninit::uninit();

/// Shared `STM32H743` `480 MHz` `SYSCLK` / `240 MHz` `HCLK` / `120 MHz` `APB1..APB4` (`VOS0`)
/// clock configuration driven by an external `HSE` crystal oscillator, plus `HSI48` (`48 MHz`) for
/// one-shot boot-entropy sampling from the hardware `RNG`.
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
    config.rcc.hsi48 = Some(Default::default());
    config.rcc.mux.rngsel = embassy_stm32::rcc::mux::Rngsel::HSI48;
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

/// Samples per-boot hardware entropy on `STM32H743` combining:
/// 1. Two 32-bit words from the hardware `RNG` (`HSI48` thermal/oscillator TRNG) before dropping
///    `Rng` to gate the peripheral clock back off,
/// 2. An incremented `.uninit` SRAM word (advancing monotonically across warm/pin/watchdog resets
///    and capturing physical SRAM startup bits on cold POR),
/// 3. Folded `STM32` 96-bit factory unique device ID (`embassy_stm32::uid::uid()`).
pub fn sample_stm32h7_boot_entropy(rng_peri: Peri<'static, peripherals::RNG>) -> [u32; 4] {
    let mut hw_rng = rng::Rng::new(rng_peri, BootRngIrqs);
    let mut trng_bytes = [0u8; 8];
    hw_rng.fill_bytes(&mut trng_bytes);
    drop(hw_rng);

    let trng_lo = u32::from_le_bytes([trng_bytes[0], trng_bytes[1], trng_bytes[2], trng_bytes[3]]);
    let trng_hi = u32::from_le_bytes([trng_bytes[4], trng_bytes[5], trng_bytes[6], trng_bytes[7]]);

    // SAFETY: Called once synchronously inside `bsp::init()` before any tasks are spawned; reads
    // and advances the dedicated 4-byte `.uninit` word via volatile word accesses.
    let uninit_next = unsafe {
        let slot = (&raw mut BOOT_NONCE_RAM_WORD).cast::<u32>();
        let prev = core::ptr::read_volatile(slot);
        let next = prev.wrapping_add(0x9E37_79B9) ^ trng_lo.rotate_left(7);
        core::ptr::write_volatile(slot, next);
        next
    };

    let uid = embassy_stm32::uid::uid();
    let uid_0 = u32::from_le_bytes([uid[0], uid[1], uid[2], uid[3]]);
    let uid_1 = u32::from_le_bytes([uid[4], uid[5], uid[6], uid[7]]);
    let uid_2 = u32::from_le_bytes([uid[8], uid[9], uid[10], uid[11]]);
    let uid_folded = uid_0 ^ uid_1.rotate_left(11) ^ uid_2.rotate_left(23);

    [trng_lo, trng_hi, uninit_next, uid_folded]
}
