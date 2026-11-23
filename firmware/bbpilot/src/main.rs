// SPDX-License-Identifier: Apache-2.0 OR MIT
#![no_std]
#![no_main]

pub mod bsp;
pub mod trunk;

use bbcore::CommandMux;
use bbcore::imu::ImuVariant;
use bbwire::{DEFAULT_TRUNK_BAUD, McuTelemetry, VehicleDomain};
use embassy_executor::Spawner;
use embassy_time::{Instant, Timer};
use {bbcrsf as _, defmt_rtt as _, panic_probe as _};

// Compile-time verification probe (`RUSTFLAGS="--cfg bbpilot_link_overflow_probe"`) proving that a
// firmware image exceeding the 1792 KB `0x0800_0000..0x081C_0000` ceiling fails to link rather than
// spilling into Bank 2 Sectors 6 & 7 (`0x081C_0000..0x0820_0000`).
#[cfg(bbpilot_link_overflow_probe)]
#[used]
static FLASH_OVERFLOW_PROBE: [u8; 1792 * 1024] = [0xA5; 1792 * 1024];

fn decode_vehicle_domain(raw: u8) -> VehicleDomain {
    match raw {
        1 => VehicleDomain::Rover,
        2 => VehicleDomain::SurfaceBoat,
        _ => VehicleDomain::Quadcopter,
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut board = bsp::init();
    board.enforce_disarmed();

    let imu_variant = board.bringup_sensors().await;
    let variant_name = match imu_variant {
        Some(ImuVariant::Iim42653) => "IIM-42653",
        Some(ImuVariant::Lsm6dsv32x) => "LSM6DSV32X",
        None => "NONE",
    };

    let trunk_online = board.spawn_companion_trunk(spawner, DEFAULT_TRUNK_BAUD);
    let mut cmd_rx = trunk::subscribe_companion_commands()
        .expect("COMPANION_CMD_WATCH receiver slot available for 1 kHz reflex loop");
    let mut mux = CommandMux::new();
    let domain = decode_vehicle_domain(board.params().vehicle_domain);

    defmt::info!(
        "bbpilot booted on {} (SYSCLK=480MHz, PLL1_Q=160MHz, IMU={}, TELEM_UART7={}, baud={}, param_gen={}, SAFE_DISARMED)",
        bsp::BOARD_NAME,
        variant_name,
        trunk_online,
        DEFAULT_TRUNK_BAUD,
        board.param_generation(),
    );

    let mut tick_1khz: u32 = 0;
    let mut last_step_mcu_us: Option<u64> = None;
    let mut max_loop_dt_us: u16 = 0;

    loop {
        let imu_sample = if imu_variant.is_some() {
            board.step_imu_1khz().await
        } else {
            Timer::after_millis(1).await;
            None
        };

        let now_mcu_us = Instant::now().as_micros();
        let dt_u64 = last_step_mcu_us
            .and_then(|prev| now_mcu_us.checked_sub(prev))
            .unwrap_or(1_000);
        let loop_dt_us = u16::try_from(dt_u64).unwrap_or(u16::MAX);
        last_step_mcu_us = Some(now_mcu_us);
        max_loop_dt_us = max_loop_dt_us.max(loop_dt_us);

        // Drain freshest companion command & heartbeat from lock-free `UART7` watch/shared state.
        // Apply `update_companion_command` first and `note_companion_heartbeat` second so a `Ping`
        // arriving later in the same `1 ms` tick never has its fresher `hb_us` overwritten.
        if let Some(stamped) = cmd_rx.try_changed() {
            mux.update_companion_command(stamped.rx_mcu_us, stamped.command);
        }
        if let Some(hb_us) = trunk::latest_companion_heartbeat_mcu_us() {
            mux.note_companion_heartbeat(hb_us);
        }

        let mux_out = mux.step(now_mcu_us);
        let safe = mux_out.safe_envelope();
        // Until M1.3b (`#8` USART6 CRSF/GHST hardware RC pre-arm) and M0.3 mixers land, `mux.step`
        // keeps `safe.armed == false` without valid RC pre-arm; always enforce disarmed outputs
        // whenever `!safe.armed`.
        if !safe.armed {
            board.enforce_disarmed();
        } else {
            let _ = board.poll_arm_latch();
        }

        tick_1khz = tick_1khz.wrapping_add(1);

        // Stream 250 Hz (`4 ms`) `McuTelemetry` over `UART7` without awaiting serial I/O.
        if tick_1khz.is_multiple_of(4) {
            let sample = imu_sample.or_else(|| board.last_imu_sample());
            let (body_rates_rad_s, accel_body_m_s2) = match sample {
                Some(s) => (s.gyro_rad_s, s.accel_m_s2),
                None => ([0.0; 3], [0.0, 0.0, -9.806_65]),
            };
            trunk::publish_mcu_telemetry(McuTelemetry {
                uptime_us: now_mcu_us,
                domain,
                active_authority: mux_out.authority,
                armed: board.is_armed(),
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                body_rates_rad_s,
                accel_body_m_s2,
                loop_dt_us,
                max_loop_dt_us,
                failsafe_count: mux.transitions().to_mcu_failsafe,
                crc_error_count: trunk::trunk_crc_error_count(),
            });
        }

        if tick_1khz.is_multiple_of(500) && !safe.armed {
            board.heartbeat_disarmed();
        }
        if tick_1khz.is_multiple_of(1_000)
            && let Some(sample) = board.last_imu_sample()
        {
            let h = board.imu_health();
            defmt::debug!(
                "imu 1kHz ok={} inv={} err={} to={} wire_crc={} gyro=[{}, {}, {}] accel=[{}, {}, {}] temp={}C",
                h.valid_samples,
                h.invalid_samples,
                h.spi_errors,
                h.drdy_timeouts,
                trunk::trunk_crc_error_count(),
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
