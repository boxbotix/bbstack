// SPDX-License-Identifier: Apache-2.0 OR MIT
#![no_std]
#![forbid(unsafe_code)]

//! Host-testable `#![no_std]` sans-IO chip drivers and `STM32H7` / Cortex-M7 hardware helpers
//! separated from the pure-math [`bbcore`] crate.

pub mod imu;
pub mod ina238;
pub mod stm32h7;
