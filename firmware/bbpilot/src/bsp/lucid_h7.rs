// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Board Support Package stub for the `Triumph Lucid H7` (`STM32H743VIH6`, LQFP100).
//!
//! Initializes the shared `480 MHz` `STM32H743` (`VOS0`) clock tree (`8 MHz` HSE / `1` * `120` =
//! `960 MHz` VCO) while deferring the LQFP100 pin split to Phase 3 (`M3.1`).

use bbcore::actuator::ACTUATOR_CHANNELS;
use embassy_stm32::rcc::{PllMul, PllPreDiv};

pub const BOARD_NAME: &str = "Triumph Lucid H7 (STM32H743VIH6)";

/// `Lucid H7` external crystal frequency (`8 MHz` standard flight-controller HSE).
pub const HSE_FREQ_HZ: u32 = 8_000_000;

// shortcut: clock-only BSP stub on Lucid H7, add Lucid H7 LQFP100 pin map in Phase 3 M3.1
pub struct Board {
    armed: bool,
}

impl Board {
    pub fn apply_actuators(&mut self, armed: bool, _cmds_norm: &[f32; ACTUATOR_CHANNELS]) {
        self.armed = armed;
    }

    pub fn enforce_disarmed(&mut self) {
        self.armed = false;
    }

    pub fn heartbeat_disarmed(&mut self) {
        self.armed = false;
    }
}

pub fn init() -> Board {
    let rcc = super::stm32h743_480mhz_clock_config(HSE_FREQ_HZ, PllPreDiv::DIV1, PllMul::MUL120);
    let _p = embassy_stm32::init(rcc);
    defmt::info!("lucid_h7 init: 480MHz clock tree online (M3.1 pin map stub)");
    Board { armed: false }
}
