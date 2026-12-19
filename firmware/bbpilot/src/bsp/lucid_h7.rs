// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Board Support Package stub for the `Triumph Lucid H7` (`STM32H743VIH6`, LQFP100).
//!
//! Initializes the shared `480 MHz` `STM32H743` (`VOS0`) clock tree (`8 MHz` HSE / `1` * `120` =
//! `960 MHz` VCO) while deferring the LQFP100 pin split to Phase 3 (`M3.1`).

use bbcore::actuator::ActuatorConfig;
use bbcore::imu::ImuSample;
use bbcore::param::{BootParamState, BootParamStatus, ParamBlock, ParamStoreError, RcReceiverMode};
pub use bbdrv::imu::ImuHealth;
use bbdrv::imu::ImuVariant;
use bbdrv::stm32h7::stm32h7_pll1_vco_matches;
use embassy_executor::Spawner;
use embassy_stm32::flash::Error as FlashError;
use embassy_time::{Instant, Timer};

pub type ParamFlashError = FlashError;

pub const BOARD_NAME: &str = "Triumph Lucid H7 (STM32H743VIH6)";

/// `Lucid H7` external crystal frequency (`8 MHz` standard flight-controller HSE).
pub const HSE_FREQ_HZ: u32 = 8_000_000;
const PLL1_PREDIV: u32 = 1;
const PLL1_MUL: u32 = 120;
const _: () = assert!(stm32h7_pll1_vco_matches(HSE_FREQ_HZ, PLL1_PREDIV, PLL1_MUL));

// shortcut: clock-only BSP stub on Lucid H7, add Lucid H7 LQFP100 pin map in Phase 3 M3.1
pub struct Board {
    config: ActuatorConfig,
    boot_state: BootParamState,
    armed: bool,
    boot_entropy: Result<[u32; 3], bbwire::BootEntropyError>,
    reset_cause: super::ResetCause,
    watchdog: super::ControlLoopWatchdog,
}

impl Board {
    #[must_use]
    pub const fn is_armed(&self) -> bool {
        self.armed
    }

    #[must_use]
    pub const fn params(&self) -> &ParamBlock {
        &self.boot_state.active_params
    }

    #[must_use]
    pub const fn boot_param_state(&self) -> &BootParamState {
        &self.boot_state
    }

    #[must_use]
    pub const fn param_generation(&self) -> u32 {
        1
    }

    #[must_use]
    pub const fn reset_cause(&self) -> super::ResetCause {
        self.reset_cause
    }

    pub fn unleash_watchdog(&mut self) {
        self.watchdog.unleash();
    }

    #[inline]
    pub fn pet_watchdog(&mut self) {
        self.watchdog.pet();
    }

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
        ImuHealth {
            variant: None,
            valid_samples: 0,
            invalid_samples: 0,
            spi_errors: 0,
            drdy_timeouts: 0,
        }
    }

    #[must_use]
    pub const fn last_imu_sample(&self) -> Option<ImuSample> {
        None
    }

    pub fn prepare_param_compaction_step(
        &mut self,
    ) -> Result<bool, ParamStoreError<ParamFlashError>> {
        bbcore::ensure_disarmed_for_param_save(self.armed)?;
        Ok(true)
    }

    pub fn save_params_if_changed(
        &mut self,
        params: &ParamBlock,
    ) -> Result<bool, ParamStoreError<ParamFlashError>> {
        bbcore::ensure_disarmed_for_param_save(self.armed)?;
        if !params.is_valid() {
            return Err(ParamStoreError::InvalidParamBlock);
        }
        let changed = !self.boot_state.active_params.payload_eq(params);
        self.boot_state.active_params = *params;
        let domain = super::decode_vehicle_domain(self.boot_state.active_params.vehicle_domain);
        let desired = bbcore::domain_actuator_config(domain);
        self.boot_state.actuator_config = desired;
        if self.config != desired {
            self.config = desired;
        }
        Ok(changed)
    }

    pub fn spawn_companion_trunk(&mut self, _spawner: Spawner, _baud_bps: u32) -> bool {
        false
    }

    pub fn spawn_rc_receiver(&mut self, _spawner: Spawner, _mode: RcReceiverMode) -> bool {
        false
    }

    pub async fn bringup_sensors(&mut self) -> Option<ImuVariant> {
        self.enforce_disarmed();
        None
    }

    pub async fn step_imu_1khz(&mut self) -> Option<ImuSample> {
        Timer::after_millis(1).await;
        None
    }

    pub async fn step_imu_1khz_servicing_rc<F>(&mut self, mut on_rc_wake: F) -> Option<ImuSample>
    where
        F: FnMut(),
    {
        bbcore::await_step_servicing_rc(
            Timer::after_millis(1),
            || crate::rc::RC_MUX_WAKE.wait(),
            || {
                on_rc_wake();
                self.enforce_disarmed();
                crate::rc::set_board_arm_inhibit(self.is_armed(), Instant::now().as_micros());
            },
        )
        .await;
        None
    }

    pub fn enforce_disarmed(&mut self) {
        self.armed = false;
    }

    pub fn heartbeat_disarmed(&mut self) {
        if self.armed {
            self.enforce_disarmed();
        }
    }
}

/// Terminal fault/panic pin-safe hook for `Lucid H7` (masks interrupts and drains writes; LQFP100
/// actuator timer pins are not wired until Phase 3 `M3.1`).
///
/// # Safety
/// Must only be called on an unrecoverable fault/panic path immediately prior to `SCB::sys_reset()`.
#[inline(always)]
pub unsafe fn emergency_safe_actuators() {
    cortex_m::interrupt::disable();
    cortex_m::asm::dsb();
}

pub fn init() -> Board {
    super::init_cortex_m7_core_and_stack_guard();
    let rcc = super::stm32h743_480mhz_clock_config(HSE_FREQ_HZ, PLL1_PREDIV, PLL1_MUL);
    let p = embassy_stm32::init(rcc);
    let reset_cause = super::read_and_clear_reset_cause();
    let boot_entropy = super::sample_stm32h7_boot_entropy(p.RNG);
    let params = ParamBlock::ark_fpv_default();
    let domain = super::decode_vehicle_domain(params.vehicle_domain);
    let config = bbcore::domain_actuator_config(domain);
    let boot_state = BootParamState {
        active_params: params,
        actuator_config: config,
        status: BootParamStatus::Loaded {
            generation: 1,
            formatted_fresh: false,
            corrupt_slots_skipped: 0,
        },
    };
    defmt::info!("lucid_h7 init: M3.1 pin map stub");
    Board {
        config,
        boot_state,
        armed: false,
        boot_entropy,
        reset_cause,
        watchdog: super::ControlLoopWatchdog::new_unarmed(p.IWDG1),
    }
}
