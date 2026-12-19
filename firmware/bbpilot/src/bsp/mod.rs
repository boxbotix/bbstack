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
pub use ark_h7::{
    BOARD_NAME, Board, HSE_FREQ_HZ, ImuHealth, ParamFlashError, emergency_safe_actuators, init,
};

#[cfg(feature = "bsp-lucid-h7")]
pub mod lucid_h7;
#[cfg(feature = "bsp-lucid-h7")]
pub use lucid_h7::{
    BOARD_NAME, Board, HSE_FREQ_HZ, ImuHealth, ParamFlashError, emergency_safe_actuators, init,
};

pub use bbcore::decode_vehicle_domain;
use bbdrv::stm32h7::{STACK_GUARD_SIZE_BYTES, STM32H7_PLL1_Q_DIV, stm32h7_pll1_vco_matches};
use bbwire::{
    BOOT_ENTROPY_DEADLINE_US, BOOT_ENTROPY_MAX_POLLS, BootEntropyError, BootEntropyPoll,
    BootEntropySource, collect_bounded_boot_entropy,
};
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_stm32::{Peri, pac, peripherals};
use embassy_time::Instant;

/// Runtime `IWDG1` timeout (`25 ms` on `~32 kHz` `LSI`: `25x` the `1 ms` reflex period and `> 12x`
/// the `2 ms` `SPI1` `DRDY` fallback timeout).
pub const CONTROL_LOOP_WATCHDOG_TIMEOUT_US: u32 = 25_000;

/// Base address of the bottom `32 KB` (`0x2400_0000..0x2400_8000`) Cortex-M7 `MPU` Region 0 guard
/// inside the `96 KB` downward-growing `STACK` region (`firmware/bbpilot/build.rs`).
pub const STACK_GUARD_BASE_ADDR: u32 = 0x2400_0000;

/// `MPU_RASR` `SIZE` field (`14 -> 2^(14+1) = 32_768 B = 32 KB`) matching [`STACK_GUARD_SIZE_BYTES`].
const STACK_GUARD_MPU_SIZE_EXP: u32 = 14;
const _: () = assert!(STACK_GUARD_SIZE_BYTES == (1_u32 << (STACK_GUARD_MPU_SIZE_EXP + 1)));

/// `MPU_RASR` for a `32 KB` (`SIZE = 14`) `No Access` (`AP = 0b000`) + `XN = 1` guard region
/// enabled in Thread and ISR modes.
const STACK_GUARD_MPU_RASR: u32 = (1 << 28) | (STACK_GUARD_MPU_SIZE_EXP << 1) | 1;

/// `MPU_CTRL`: `PRIVDEFENA = 1` (preserve default memory map outside Region 0 so `D1 AXISRAM` DMA
/// stays coherent with `D-Cache` disabled), `HFNMIENA = 0` (bypass MPU in `HardFault`/`NMI` so
/// hardware exception stacking into the `32 KB` mapped SRAM cushion never `Lockup`s prior to `MSP`
/// pivot onto `BBPILOT_FAULT_STACK`), `ENABLE = 1`.
const STACK_GUARD_MPU_CTRL: u32 = (1 << 2) | 1;

/// Decoded `STM32H743` `RCC.RSR` reset-status flags (`RM0433 §8.7.35`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct ResetCause {
    pub raw: u32,
    pub iwdg1: bool,
    pub wwdg1: bool,
    pub software: bool,
    pub pin: bool,
    pub por: bool,
    pub bor: bool,
    pub low_power: bool,
}

impl ResetCause {
    /// Returns `true` when the MCU rebooted due to a watchdog expiry, software fault/panic
    /// `SCB::sys_reset()`, or illegal low-power entry rather than a normal power-on reset.
    #[must_use]
    pub const fn is_abnormal_fault_or_watchdog(&self) -> bool {
        !self.por && (self.iwdg1 || self.wwdg1 || self.software || self.low_power)
    }
}

/// Live snapshot of `STM32H743` `RCC` clock-configuration registers read directly from silicon
/// (`RM0433 §8.7`). Reports active source, oscillator/PLL readiness, PLL1 source/dividers/enables,
/// fractional settings, and D1 core/AHB prescaler bitfields without assuming or claiming a
/// physically measured oscillator frequency.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RccBootSnapshot {
    pub sws: pac::rcc::vals::Sw,
    pub hse_rdy: bool,
    pub hsi_rdy: bool,
    pub csi_rdy: bool,
    pub pll1_rdy: bool,
    pub hsidiv_raw: u8,
    pub pll_src: pac::rcc::vals::Pllsrc,
    pub divm1: u8,
    pub pll1_n_raw: u16,
    pub pll1_p_raw: u8,
    pub pll1_q_raw: u8,
    pub divp1_en: bool,
    pub divq1_en: bool,
    pub pll1_frac_en: bool,
    pub pll1_fracn: u16,
    pub d1cpre_raw: u8,
    pub hpre_raw: u8,
}

impl RccBootSnapshot {
    #[must_use]
    pub const fn sws_label(&self) -> &'static str {
        match self.sws {
            pac::rcc::vals::Sw::HSI => "HSI",
            pac::rcc::vals::Sw::CSI => "CSI",
            pac::rcc::vals::Sw::HSE => "HSE",
            pac::rcc::vals::Sw::PLL1_P => "PLL1_P",
            _ => "UNKNOWN",
        }
    }

    #[must_use]
    pub const fn pll_src_label(&self) -> &'static str {
        match self.pll_src {
            pac::rcc::vals::Pllsrc::HSI => "HSI",
            pac::rcc::vals::Pllsrc::CSI => "CSI",
            pac::rcc::vals::Pllsrc::HSE => "HSE",
            pac::rcc::vals::Pllsrc::DISABLE => "DISABLE",
        }
    }
}

/// Reads the active `STM32H743` `RCC` clock-tree registers directly via typed PAC accessors.
#[must_use]
pub fn read_rcc_boot_snapshot() -> RccBootSnapshot {
    let cr = pac::RCC.cr().read();
    let cfgr = pac::RCC.cfgr().read();
    let d1cfgr = pac::RCC.d1cfgr().read();
    let pllckselr = pac::RCC.pllckselr().read();
    let pllcfgr = pac::RCC.pllcfgr().read();
    let pll1divr = pac::RCC.plldivr(0).read();
    let pll1fracr = pac::RCC.pllfracr(0).read();
    RccBootSnapshot {
        sws: cfgr.sws(),
        hse_rdy: cr.hserdy(),
        hsi_rdy: cr.hsirdy(),
        csi_rdy: cr.csirdy(),
        pll1_rdy: cr.pllrdy(0),
        hsidiv_raw: cr.hsidiv().to_bits(),
        pll_src: pllckselr.pllsrc(),
        divm1: pllckselr.divm(0).to_bits(),
        pll1_n_raw: pll1divr.plln().to_bits(),
        pll1_p_raw: pll1divr.pllp().to_bits(),
        pll1_q_raw: pll1divr.pllq().to_bits(),
        divp1_en: pllcfgr.divpen(0),
        divq1_en: pllcfgr.divqen(0),
        pll1_frac_en: pllcfgr.pllfracen(0),
        pll1_fracn: pll1fracr.fracn(),
        d1cpre_raw: d1cfgr.d1cpre().to_bits(),
        hpre_raw: d1cfgr.hpre().to_bits(),
    }
}

/// Reads latched `STM32H743` `RCC.RSR` flags and clears them (`RMVF = 1 -> 0`) so the next reset
/// reports only its own trigger.
pub fn read_and_clear_reset_cause() -> ResetCause {
    let rsr = pac::RCC.rsr().read();
    let cause = ResetCause {
        raw: rsr.0,
        iwdg1: rsr.iwdg1rstf(),
        wwdg1: rsr.wwdg1rstf(),
        software: rsr.sftrstf(),
        pin: rsr.pinrstf(),
        por: rsr.porrstf(),
        bor: rsr.borrstf(),
        low_power: rsr.lpwrrstf(),
    };
    pac::RCC.rsr().modify(|w| w.set_rmvf(true));
    let _ = pac::RCC.rsr().read();
    pac::RCC.rsr().modify(|w| w.set_rmvf(false));
    cause
}

/// Enables Cortex-M7 `I-Cache` (`D-Cache` intentionally kept **disabled** so `0x2401_8000..0x2408_0000`
/// `D1 AXISRAM` DMA buffers remain hardware-coherent), arms `MPU` Region 0 over the bottom `32 KB`
/// stack guard (`0x2400_0000..0x2400_8000`), and freezes **only** `IWDG1` on SWD halt in debug
/// builds (leaving PWM timers free-running so an SWD breakpoint mid-pulse never stretches a
/// `1_500 us` or `900 us` pulse HIGH for the duration of the halt).
pub fn init_cortex_m7_core_and_stack_guard() {
    if let Some(mut cp) = cortex_m::Peripherals::take() {
        cp.SCB.enable_icache();
        let dregions = (cp.MPU._type.read() >> 8) & 0xFF;
        if dregions > 0 {
            // SAFETY: Region 0 covers only the dedicated 32 KB stack-floor guard below `_stack_end`
            // (`0x2400_8000`); `PRIVDEFENA = 1` preserves the default memory map everywhere else
            // and `HFNMIENA = 0` keeps `HardFault` exempt from the guard.
            unsafe {
                cp.MPU.ctrl.write(0);
                cortex_m::asm::dsb();
                cortex_m::asm::isb();
                cp.MPU.rnr.write(0);
                cp.MPU.rbar.write(STACK_GUARD_BASE_ADDR);
                cp.MPU.rasr.write(STACK_GUARD_MPU_RASR);
                cp.MPU.ctrl.write(STACK_GUARD_MPU_CTRL);
                cortex_m::asm::dsb();
                cortex_m::asm::isb();
            }
        }
    }

    #[cfg(debug_assertions)]
    {
        pac::DBGMCU.apb4fzr1().modify(|w| w.set_iwdg1(true));
    }
}

/// `STM32H7` `IWDG1` handle held unarmed during Flash/sensor bring-up and unleashed immediately
/// before entering the `1 kHz` control loop (`OPEN-Q-2` Option A).
pub struct ControlLoopWatchdog {
    state: WatchdogState,
}

enum WatchdogState {
    Unarmed(Peri<'static, peripherals::IWDG1>),
    Armed(IndependentWatchdog<'static, peripherals::IWDG1>),
    Transitioning,
}

impl ControlLoopWatchdog {
    #[must_use]
    pub const fn new_unarmed(peri: Peri<'static, peripherals::IWDG1>) -> Self {
        Self {
            state: WatchdogState::Unarmed(peri),
        }
    }

    /// Unleashes `IWDG1` with [`CONTROL_LOOP_WATCHDOG_TIMEOUT_US`] (`25 ms`).
    pub fn unleash(&mut self) {
        match core::mem::replace(&mut self.state, WatchdogState::Transitioning) {
            WatchdogState::Unarmed(peri) => {
                let mut wdg = IndependentWatchdog::new(peri, CONTROL_LOOP_WATCHDOG_TIMEOUT_US);
                wdg.unleash();
                wdg.pet();
                self.state = WatchdogState::Armed(wdg);
            }
            WatchdogState::Armed(mut wdg) => {
                wdg.pet();
                self.state = WatchdogState::Armed(wdg);
            }
            WatchdogState::Transitioning => {}
        }
    }

    #[must_use]
    pub const fn is_armed(&self) -> bool {
        matches!(self.state, WatchdogState::Armed(_))
    }

    /// Reloads `IWDG1`. Must ONLY be called once per completed `1 kHz` `CommandMux` + actuator step.
    #[inline]
    pub fn pet(&mut self) {
        if let WatchdogState::Armed(wdg) = &mut self.state {
            wdg.pet();
        }
    }
}

/// Human-readable label for [`BootEntropyError`] diagnostic logging.
#[must_use]
pub const fn boot_entropy_error_label(err: BootEntropyError) -> &'static str {
    match err {
        BootEntropyError::DeadlineExceeded => "deadline_exceeded",
        BootEntropyError::HardwareFault => "hardware_fault",
        BootEntropyError::StuckOutput => "stuck_output",
    }
}

/// Human-readable label for [`bbwire::ParamLoadStatus`] diagnostic logging.
#[must_use]
pub const fn param_load_status_label(status: bbwire::ParamLoadStatus) -> &'static str {
    match status {
        bbwire::ParamLoadStatus::Loaded => "loaded",
        bbwire::ParamLoadStatus::UnsupportedNewerVersion => "unsupported_newer_version",
        bbwire::ParamLoadStatus::CorruptUnrecovered => "corrupt_unrecovered",
        bbwire::ParamLoadStatus::FlashReadFailed => "flash_read_failed",
    }
}

const fn stm32h7_pll_prediv(div: u32) -> embassy_stm32::rcc::PllPreDiv {
    match div {
        1 => embassy_stm32::rcc::PllPreDiv::DIV1,
        2 => embassy_stm32::rcc::PllPreDiv::DIV2,
        _ => panic!("unsupported STM32H7 PLL1 predivider"),
    }
}

const fn stm32h7_pll_mul(mul: u32) -> embassy_stm32::rcc::PllMul {
    match mul {
        60 => embassy_stm32::rcc::PllMul::MUL60,
        120 => embassy_stm32::rcc::PllMul::MUL120,
        _ => panic!("unsupported STM32H7 PLL1 multiplier"),
    }
}

const fn stm32h7_pll_div(div: u32) -> embassy_stm32::rcc::PllDiv {
    match div {
        2 => embassy_stm32::rcc::PllDiv::DIV2,
        6 => embassy_stm32::rcc::PllDiv::DIV6,
        _ => panic!("unsupported STM32H7 PLL1 output divider"),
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
    prediv: u32,
    mul: u32,
) -> embassy_stm32::Config {
    use embassy_stm32::rcc::{
        AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllDiv, PllSource, Sysclk, TimerPrescaler,
        VoltageScale,
    };
    use embassy_stm32::time::Hertz;

    assert!(stm32h7_pll1_vco_matches(hse_freq_hz, prediv, mul));

    let mut config = embassy_stm32::Config::default();
    config.rcc.hsi48 = None;
    config.rcc.hse = Some(Hse {
        freq: Hertz(hse_freq_hz),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: stm32h7_pll_prediv(prediv),
        mul: stm32h7_pll_mul(mul),
        fracn: None,
        divp: Some(PllDiv::DIV2), // 960 MHz / 2 = 480 MHz SYSCLK
        divq: Some(stm32h7_pll_div(STM32H7_PLL1_Q_DIV)), // derived from shared STM32H7_PLL1_Q_DIV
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
