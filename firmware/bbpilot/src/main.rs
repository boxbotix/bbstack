// SPDX-License-Identifier: Apache-2.0 OR MIT
#![no_std]
#![no_main]

pub mod bsp;
pub mod rc;
pub mod trunk;

use core::sync::atomic::{AtomicBool, Ordering};

use bbcore::{
    BootParamStatus, CommandMux, ImuTelemetryTracker, JointBus, JointBusCommand, JointBusTelemetry,
    LEGGED_STATIONARY_JOINT_VEL_RAD_S, LEGGED_STATIONARY_MAX_AGE_US, LeggedSupervisorConfig,
    NetworkArmRequest, StationaryDetector, await_step_servicing_rc, decode_vehicle_domain,
};
use bbcrsf::CRSF_BAUDRATE;
use bbdrv::imu::ImuVariant;
use bbdrv::stm32h7::FAULT_EMERGENCY_STACK_BYTES;
use bbwire::{McuTelemetry, VehicleDomain};
use cortex_m::peripheral::SCB;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_time::{Instant, Timer};

// Compile-time verification probe (`RUSTFLAGS="--cfg bbpilot_link_overflow_probe"`) proving that a
// firmware image exceeding the 1024 KB Bank 1 `0x0800_0000..0x0810_0000` ceiling fails to link rather
// than crossing into Bank 2 (`0x0810_0000..0x0820_0000`).
#[cfg(bbpilot_link_overflow_probe)]
#[used]
static FLASH_OVERFLOW_PROBE: [u8; 1024 * 1024] = [0xA5; 1024 * 1024];

static PANIC_IN_PROGRESS: AtomicBool = AtomicBool::new(false);

const _: () = assert!(FAULT_EMERGENCY_STACK_BYTES == 512);

/// Dedicated 8-byte-aligned emergency fault stack in `RAM` (`0x2401_8000..0x2408_0000`), isolated
/// above `_stack_start` so `HardFault` never executes a single `push` onto an exhausted `MSP`.
#[repr(C, align(8))]
struct FaultEmergencyStack([u8; FAULT_EMERGENCY_STACK_BYTES]);

#[unsafe(no_mangle)]
static mut BBPILOT_FAULT_STACK: FaultEmergencyStack =
    FaultEmergencyStack([0; FAULT_EMERGENCY_STACK_BYTES]);

/// Terminal Rust panic handler (`OPEN-Q-1` Option A):
/// 1. Unconditionally releases `PE6` (`nARMED`) high-Z and forces all 9 actuator pins to `0 V` LOW;
/// 2. Emits at most one re-entrancy-guarded non-blocking `defmt::error!` (`defmt-rtt/disable-blocking-mode`
///    guarantees `nonblocking_write` even if a detached probe set `MODE_BLOCK_IF_FULL`);
/// 3. Executes `dsb()` + `SCB::sys_reset()` into the disarmed boot sequence (never spins).
#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    // SAFETY: Unrecoverable panic path; interrupts are masked inside `emergency_safe_actuators`.
    unsafe {
        bsp::emergency_safe_actuators();
    }

    if !PANIC_IN_PROGRESS.swap(true, Ordering::AcqRel) {
        if let Some(loc) = info.location() {
            defmt::error!(
                "bbpilot PANIC (actuators forced safe): {}:{}:{}",
                loc.file(),
                loc.line(),
                loc.column(),
            );
        } else {
            defmt::error!("bbpilot PANIC (actuators forced safe): unknown location");
        }
    }

    cortex_m::asm::dsb();
    SCB::sys_reset()
}

/// Rust tail of `HardFault`, entered exclusively after `HardFault` assembly has masked interrupts
/// (`cpsid i`) and pivoted `MSP` onto [`BBPILOT_FAULT_STACK`].
#[unsafe(no_mangle)]
unsafe extern "C" fn bbpilot_hard_fault_reset() -> ! {
    // SAFETY: Unrecoverable CPU fault path executing on dedicated `BBPILOT_FAULT_STACK` in `RAM`.
    unsafe {
        bsp::emergency_safe_actuators();
    }
    cortex_m::asm::dsb();
    SCB::sys_reset()
}

// Stackless Cortex-M7 `HardFault` vector entry (`OPEN-Q-1` Option A + `OPEN-Q-4` Option B):
// - Linked directly into `__EXCEPTIONS` slot 3 (`HardFault`), bypassing `cortex-m-rt`'s
//   `HardFaultTrampoline` / `_HardFault` Rust prologue (`push {r7, lr}`);
// - Executes zero stack reads/writes before switching `MSP` onto `BBPILOT_FAULT_STACK + 512` in
//   `RAM`, then branches (`b`) into `bbpilot_hard_fault_reset` to cut `PE6` + all 9 actuator pins
//   to `0 V` LOW and trigger `SCB::sys_reset()`.
core::arch::global_asm!(
    ".section .HardFault.user, \"ax\"",
    ".global HardFault",
    ".type HardFault, %function",
    ".thumb_func",
    "HardFault:",
    "cpsid i",
    "ldr r0, =BBPILOT_FAULT_STACK + 512",
    "msr msp, r0",
    "dsb",
    "isb",
    "b bbpilot_hard_fault_reset",
    ".size HardFault, . - HardFault",
);

fn publish_board_arm_inhibit(board: &bsp::Board, now_mcu_us: u64) {
    rc::set_board_arm_inhibit(board.is_armed(), now_mcu_us);
}

fn step_mux_with_inputs(
    cmd_rx: &mut embassy_sync::watch::Receiver<
        'static,
        embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
        trunk::StampedCompanionCommand,
        { trunk::CMD_WATCH_RECEIVERS },
    >,
    stationary: &StationaryDetector,
    configured_domain: Option<VehicleDomain>,
    biped_dxl: &mut Option<bsp::ArkDxlJointBusHandle>,
    board_armed: bool,
    now_mcu_us: u64,
) -> (bbcore::MuxOutput, Option<VehicleDomain>, u32) {
    // Decoded RC snapshots were already applied directly to `CommandMux::update_crsf` in wire
    // arrival order under `RC_STATE`; now read the latest non-blocking joint telemetry, apply
    // the newest `CompanionCommand` since the last step, then at most one pending one-shot
    // `ArmRequestFrame` evaluated against MCU sent-`Pong` echo membership/age, `ImuSession`-fed
    // `StationaryDetector`, and (on `Biped`) `DxlUartBus` zero-joint-velocity stationary gating,
    // then run the shared post-mux legged supervisor step (`Biped` & `Quadruped`) inside
    // `rc::step_mux` BEFORE reporting state or writing joint outputs.
    let dxl_telem = biped_dxl
        .as_mut()
        .map_or_else(JointBusTelemetry::empty, |bus| {
            let Ok(telem) = bus.read_telemetry();
            telem
        });
    let latest_cmd = cmd_rx
        .try_changed()
        .map(|stamped| (stamped.rx_mcu_us, stamped.command));
    let latest_arm = trunk::take_pending_arm_request().map(|stamped| {
        let clock_locked = trunk::matches_recent_sent_pong(
            now_mcu_us,
            stamped.request.sync_ping_seq,
            stamped.request.sync_t3_mcu_us,
        );
        let joints_stationary = if configured_domain == Some(VehicleDomain::Biped) {
            biped_dxl.is_some()
                && dxl_telem.is_stationary(
                    LeggedSupervisorConfig::phonebot_biped_default().joint_mask(),
                    LEGGED_STATIONARY_JOINT_VEL_RAD_S,
                    now_mcu_us,
                    LEGGED_STATIONARY_MAX_AGE_US,
                )
        } else {
            true
        };
        (
            stamped.rx_mcu_us,
            NetworkArmRequest {
                seq: stamped.request.seq,
                timestamp_us: stamped.request.timestamp_us,
                clock_locked,
                vehicle_stationary: stationary.is_stationary(now_mcu_us) && joints_stationary,
            },
        )
    });
    let (mux_out, legged_out, mux_domain, mux_failsafe_count, arm_outcome) =
        rc::step_mux(latest_cmd, latest_arm, Some(&dxl_telem), now_mcu_us);
    // Enforce bench torque-off separately at the actuator output rather than forging `rc_arm_low`
    // into `LeggedPostureSupervisor`, keeping logical supervisor state truthful across both 1 kHz
    // ticks and RC wakeups while `PE6` remains hardware-disarmed.
    if let Some(dxl_bus) = biped_dxl.as_mut() {
        let wire_cmd = if board_armed {
            legged_out.map_or_else(JointBusCommand::torque_off, |out| out.command)
        } else {
            JointBusCommand::torque_off()
        };
        let _ = dxl_bus.write_command(&wire_cmd);
    }
    if let Some(outcome) = arm_outcome {
        match outcome {
            Ok(()) if mux_out.armed => defmt::info!(
                "bbpilot network arm accepted in CommandMux (PE6 remains hardware-disarmed)"
            ),
            Ok(()) => defmt::warn!(
                "bbpilot network arm accepted in CommandMux but immediately disarmed by legged supervisor (e.g. unmeasured/low VBUS; PE6 remains hardware-disarmed)"
            ),
            Err(reject) => defmt::warn!(
                "bbpilot network arm rejected: {}",
                defmt::Debug2Format(&reject),
            ),
        }
    }
    (mux_out, mux_domain, mux_failsafe_count)
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut board = bsp::init();
    board.enforce_disarmed();

    let reset_cause = board.reset_cause();
    if reset_cause.is_abnormal_fault_or_watchdog() {
        defmt::warn!(
            "bbpilot rebooted after fault/watchdog reset: {}",
            reset_cause,
        );
    }

    let imu_variant = board.bringup_sensors().await;
    let variant_name = match imu_variant {
        Some(ImuVariant::Iim42653) => "IIM-42653",
        Some(ImuVariant::Lsm6dsv32x) => "LSM6DSV32X",
        None => "NONE",
    };

    let boot_params = board.boot_param_state();
    let param_status = boot_params.status.to_wire();
    let rc_mode = boot_params.active_params.rc_receiver_mode;
    let trunk_baud_bps = boot_params.active_params.trunk_baud.as_bps();
    let configured_domain = matches!(boot_params.status, BootParamStatus::Loaded { .. })
        .then(|| decode_vehicle_domain(boot_params.active_params.vehicle_domain));
    rc::install_command_mux(CommandMux::from_boot_params(boot_params));
    publish_board_arm_inhibit(&board, Instant::now().as_micros());
    let rc_online = board.spawn_rc_receiver(spawner, rc_mode);
    let mut biped_dxl =
        if configured_domain == Some(VehicleDomain::Biped) && board.spawn_dxl_joint_bus(spawner) {
            Some(bsp::ArkDxlJointBusHandle::new())
        } else {
            None
        };

    let (trunk_online, trunk_nonce) = match board.boot_session_entropy() {
        Ok(entropy_words) => {
            let nonce = trunk::init_trunk_session_nonce(&entropy_words);
            let online = board.spawn_companion_trunk(spawner, trunk_baud_bps);
            (online, nonce)
        }
        Err(rng_err) => {
            defmt::warn!(
                "bbpilot boot RNG fault ({}); keeping companion trunk offline and starting disarmed 1 kHz reflex loop",
                bsp::boot_entropy_error_label(rng_err),
            );
            (false, 0)
        }
    };
    let mut cmd_rx = trunk::subscribe_companion_commands()
        .expect("COMPANION_CMD_WATCH receiver slot available for 1 kHz reflex loop");

    let rcc_snap = bsp::read_rcc_boot_snapshot();
    defmt::info!(
        "bbpilot booted on {} (rcc_sws={}, hse_rdy={}, hsi_rdy={}, csi_rdy={}, pll1_rdy={}, hsidiv_raw={}, pll_src={}, divm1={}, pll1_n_raw={}, pll1_p_raw={}, pll1_q_raw={}, divp1_en={}, divq1_en={}, pll1_frac_en={}, pll1_fracn={}, d1cpre_raw={}, hpre_raw={}, hse_nom_hz={}, IMU={}, RC_USART6={}@{}bps, TELEM_UART7={}@{}bps, session_nonce=0x{:08x}, param_status={}, param_gen={}, reset={}, IWDG1={}us, armed={})",
        bsp::BOARD_NAME,
        rcc_snap.sws_label(),
        rcc_snap.hse_rdy,
        rcc_snap.hsi_rdy,
        rcc_snap.csi_rdy,
        rcc_snap.pll1_rdy,
        rcc_snap.hsidiv_raw,
        rcc_snap.pll_src_label(),
        rcc_snap.divm1,
        rcc_snap.pll1_n_raw,
        rcc_snap.pll1_p_raw,
        rcc_snap.pll1_q_raw,
        rcc_snap.divp1_en,
        rcc_snap.divq1_en,
        rcc_snap.pll1_frac_en,
        rcc_snap.pll1_fracn,
        rcc_snap.d1cpre_raw,
        rcc_snap.hpre_raw,
        bsp::HSE_FREQ_HZ,
        variant_name,
        rc_online,
        CRSF_BAUDRATE,
        trunk_online,
        trunk_baud_bps,
        trunk_nonce,
        bsp::param_load_status_label(param_status),
        board.param_generation(),
        reset_cause,
        bsp::CONTROL_LOOP_WATCHDOG_TIMEOUT_US,
        board.is_armed(),
    );

    let mut tick_1khz: u32 = 0;
    let mut last_step_mcu_us: Option<u64> = None;
    let mut max_loop_dt_us: u16 = 0;
    let mut imu_telem = ImuTelemetryTracker::new();
    let mut stationary_detector = StationaryDetector::new();

    // Unleash `IWDG1` (`25 ms` window) right after disarmed bring-up immediately before the 1 kHz
    // loop (`OPEN-Q-2` Option A). Background DMA/UART/RC tasks never pet `IWDG1`.
    board.unleash_watchdog();

    loop {
        // Service `RC_MUX_WAKE` concurrently while awaiting `step_imu_1khz()` (or the `1 ms`
        // fallback timer when no IMU is present) without dropping the in-flight `SPI1` / `DRDY`
        // future, targeting the modelled `< 2 ms` RC override/disconnect preemption budget
        // (unmeasured on hardware) even if a detected IMU stalls for its `2 ms` `DRDY` timeout.
        let imu_sample = if imu_variant.is_some() {
            board
                .step_imu_1khz_servicing_rc(|| {
                    let wake_us = Instant::now().as_micros();
                    let _ = step_mux_with_inputs(
                        &mut cmd_rx,
                        &stationary_detector,
                        configured_domain,
                        &mut biped_dxl,
                        false,
                        wake_us,
                    );
                })
                .await
        } else {
            await_step_servicing_rc(
                Timer::after_millis(1),
                || rc::RC_MUX_WAKE.wait(),
                || {
                    let wake_us = Instant::now().as_micros();
                    board.enforce_disarmed();
                    let _ = step_mux_with_inputs(
                        &mut cmd_rx,
                        &stationary_detector,
                        configured_domain,
                        &mut biped_dxl,
                        board.is_armed(),
                        wake_us,
                    );
                    publish_board_arm_inhibit(&board, wake_us);
                },
            )
            .await;
            None
        };

        let now_mcu_us = Instant::now().as_micros();
        let imu_wire = imu_telem.record_poll(now_mcu_us, imu_sample);
        stationary_detector.record_poll(now_mcu_us, imu_sample);
        let dt_u64 = last_step_mcu_us
            .and_then(|prev| now_mcu_us.checked_sub(prev))
            .unwrap_or(1_000);
        let loop_dt_us = u16::try_from(dt_u64).unwrap_or(u16::MAX);
        last_step_mcu_us = Some(now_mcu_us);
        max_loop_dt_us = max_loop_dt_us.max(loop_dt_us);

        // shortcut: physical PE6 (`nARMED`) stays high-Z and PWM/DXL outputs stay disarmed, wire bbcore::mix_safe_envelope and a tested physical arming path once bench hardware and M2.1 EKF attitude fusion arrive
        board.enforce_disarmed();
        let (mux_out, mux_domain, mux_failsafe_count) = step_mux_with_inputs(
            &mut cmd_rx,
            &stationary_detector,
            configured_domain,
            &mut biped_dxl,
            board.is_armed(),
            now_mcu_us,
        );
        let safe = mux_out.safe_envelope();
        publish_board_arm_inhibit(&board, now_mcu_us);
        board.pet_watchdog();

        tick_1khz = tick_1khz.wrapping_add(1);

        // Stream 250 Hz (`4 ms`) `McuTelemetry` over `UART7` without awaiting serial I/O.
        if tick_1khz.is_multiple_of(4) {
            let total_crc_errors =
                trunk::trunk_crc_error_count().saturating_add(rc::rc_rx_error_count());
            trunk::publish_mcu_telemetry(McuTelemetry {
                uptime_us: now_mcu_us,
                domain: mux_domain,
                param_status,
                active_authority: mux_out.authority(),
                armed: board.is_armed(),
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: imu_wire,
                imu_fault_count: board.imu_health().total_faults(),
                loop_dt_us,
                max_loop_dt_us,
                failsafe_count: mux_failsafe_count,
                crc_error_count: total_crc_errors,
                schema_mismatch_count: trunk::trunk_schema_mismatch_count(),
            });
        }

        if tick_1khz.is_multiple_of(500) && !safe.is_armed() {
            board.heartbeat_disarmed();
        }
        if tick_1khz.is_multiple_of(1_000)
            && let Some(sample) = board.last_imu_sample()
        {
            let h = board.imu_health();
            let (_rc_bus, rc_locked) = rc::rc_bus_status();
            defmt::debug!(
                "imu 1kHz ok={} inv={} err={} to={} wire_crc={} wire_schema_err={} rc_ok={} rc_err={} rc_lock={} mux_armed={} gyro=[{}, {}, {}] accel=[{}, {}, {}] temp={}C",
                h.valid_samples,
                h.invalid_samples,
                h.spi_errors,
                h.drdy_timeouts,
                trunk::trunk_crc_error_count(),
                trunk::trunk_schema_mismatch_count(),
                rc::rc_uplink_frames_ok(),
                rc::rc_rx_error_count(),
                rc_locked,
                safe.is_armed(),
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
