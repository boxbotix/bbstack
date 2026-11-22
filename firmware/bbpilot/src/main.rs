// SPDX-License-Identifier: Apache-2.0 OR MIT
#![no_std]
#![no_main]

pub mod bsp;

use embassy_executor::Spawner;
use embassy_time::Timer;
use {bbcrsf as _, bbwire as _, defmt_rtt as _, panic_probe as _};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut board = bsp::init();
    board.enforce_disarmed();

    defmt::info!(
        "bbpilot booted on {} (SYSCLK=480MHz, HCLK=240MHz, SAFE_DISARMED)",
        bsp::BOARD_NAME,
    );

    loop {
        board.heartbeat_disarmed();
        Timer::after_millis(500).await;
    }
}
