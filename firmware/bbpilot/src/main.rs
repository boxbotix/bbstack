// SPDX-License-Identifier: Apache-2.0 OR MIT
#![no_std]
#![no_main]

pub mod bsp;

use bbcore::imu::ImuVariant;
use embassy_executor::Spawner;
use embassy_time::Timer;
use {bbcrsf as _, bbwire as _, defmt_rtt as _, panic_probe as _};

// Compile-time verification probe (`RUSTFLAGS="--cfg bbpilot_link_overflow_probe"`) proving that a
// firmware image exceeding the 1792 KB `0x0800_0000..0x081C_0000` ceiling fails to link rather than
// spilling into Bank 2 Sectors 6 & 7 (`0x081C_0000..0x0820_0000`).
#[cfg(bbpilot_link_overflow_probe)]
#[used]
static FLASH_OVERFLOW_PROBE: [u8; 1792 * 1024] = [0xA5; 1792 * 1024];

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut board = bsp::init();
    board.enforce_disarmed();

    let imu_variant = board.bringup_sensors().await;
    let variant_name = match imu_variant {
        Some(ImuVariant::Iim42653) => "IIM-42653",
        Some(ImuVariant::Lsm6dsv32x) => "LSM6DSV32X",
        None => "NONE",
    };

    defmt::info!(
        "bbpilot booted on {} (SYSCLK=480MHz, PLL1_Q=160MHz, IMU={}, param_gen={}, SAFE_DISARMED)",
        bsp::BOARD_NAME,
        variant_name,
        board.param_generation(),
    );

    let mut tick_1khz: u32 = 0;
    loop {
        if imu_variant.is_some() {
            let _ = board.step_imu_1khz().await;
        } else {
            Timer::after_millis(1).await;
        }

        tick_1khz = tick_1khz.wrapping_add(1);
        if tick_1khz.is_multiple_of(500) {
            board.heartbeat_disarmed();
        }
        if tick_1khz.is_multiple_of(1_000)
            && let Some(sample) = board.last_imu_sample()
        {
            let h = board.imu_health();
            defmt::debug!(
                "imu 1kHz ok={} inv={} err={} to={} gyro=[{}, {}, {}] accel=[{}, {}, {}] temp={}C",
                h.valid_samples,
                h.invalid_samples,
                h.spi_errors,
                h.drdy_timeouts,
                sample.gyro_rad_s[0],
                sample.gyro_rad_s[1],
                sample.gyro_rad_s[2],
                sample.accel_m_s2[0],
                sample.accel_m_s2[1],
                sample.accel_m_s2[2],
                sample.temp_c,
            );
        }
    }
}
