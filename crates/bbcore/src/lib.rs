// SPDX-License-Identifier: Apache-2.0 OR MIT
#![no_std]
#![forbid(unsafe_code)]

pub mod actuator;
pub mod ekf;
pub mod imu;
pub mod mixer;
pub mod mux;
pub mod param;
pub mod reflex;

pub use actuator::{
    ACTUATOR_CHANNELS, ACTUATOR_TIMER_BANKS, ActuatorConfig, ArmLatchState,
    CORTEX_M7_FPU_EXCEPTION_FRAME_BYTES, ChannelProfile, DEFAULT_PERIOD_US, DEFAULT_PWM_HZ,
    FAULT_EMERGENCY_STACK_BYTES, PreloadArmSequencer, RTT_MODE_BLOCK_IF_FULL, RttPanicWriteOutcome,
    STACK_GUARD_SIZE_BYTES, STACK_USABLE_BYTES, SURFACE_PERIOD_US, SURFACE_PWM_HZ,
    StackOverflowOutcome, StageDirective, channel_duty, evaluate_rtt_panic_write,
    evaluate_stack_overflow_guard, inactive_boot_counter, pulse_us_to_duty, pulse_width_us,
};

pub use imu::ImuTelemetryTracker;
pub use imu::{
    AccelFullScale, ArkImuCodec, BoardRotation, DrdyWaitOutcome, GyroFullScale, IMU_BURST14_LEN,
    IMU_DMA_FRAME_LEN, IMU_PROBE_MAX_SPI_HZ, IMU_PROBE_SPI_HZ, IMU_RAIL_DISCHARGE_MS,
    Iim42653Config, ImuBus, ImuError, ImuHealth, ImuSample, ImuSession, ImuVariant,
    Lsm6dsv32xConfig, STANDARD_GRAVITY_M_S2, STM32H7_SPI1_KERNEL_HZ, stm32h7_spi_effective_hz,
    validate_spi_clock_hz,
};

pub use mixer::{
    BOAT_LAT_TRIM_KP, BOAT_MAX_SURGE_M_S, BOAT_MAX_YAW_RATE_RAD_S, BodyFeedback,
    DOMAIN_GAINS_BYTES, DomainGains, DomainMixOutput, DomainWrench, QUAD_DESCENT_MAX_THROTTLE_NORM,
    QUAD_DESCENT_THROTTLE_NORM, QUAD_HOVER_THROTTLE_NORM, QUAD_MAX_TILT_RAD,
    QUAD_MAX_YAW_RATE_RAD_S, ROVER_COURSE_KP, ROVER_MAX_SPEED_M_S, ROVER_MAX_YAW_RATE_RAD_S,
    allocate_differential_thrusters, allocate_quad_x, domain_actuator_config, mix_safe_envelope,
    normalize_quat, quat_to_euler_rad,
};

pub use mux::{
    AutonomousAction, BOAT_FAILSAFE_ZERO_THRUST_TIMEOUT_US, BoatManualControl,
    COMPANION_LAUNCH_MIN_M_S, COMPANION_TIMEOUT_US, CRSF_LINK_STATS_TIMEOUT_US, CRSF_TIMEOUT_US,
    CommandMux, CrsfInput, DomainManualControl, FailsafeAction, GROUND_IDLE_DISARM_US,
    IDLE_THROTTLE_MAX_NORM, LAUNCH_DWELL_US, MuxCommand, MuxOutput, MuxTransitions,
    NetworkArmReject, NetworkArmRequest, QUAD_FAILSAFE_DESCENT_TIMEOUT_US,
    QUAD_LAUNCH_THROTTLE_MIN_NORM, QuadManualControl, ROVER_FAILSAFE_BRAKE_TIMEOUT_US,
    RcLinkStatsTimeout, RoverManualControl, SafeAutonomousDemand, SafeDemand, SafeEnvelope,
    SanitizedRcSticks, TELEOP_DEADMAN_US, VelocitySetpoint, await_step_servicing_rc,
    mode_is_finite,
};

pub use param::{
    BANK_ERASE_CR_LOCK, BANK_ERASE_CR_PSIZE_64BIT, BANK_ERASE_CR_SER, BANK_ERASE_CR_STRT,
    BANK_ERASE_SR_BSY, BANK_ERASE_SR_EOP, BANK_ERASE_SR_ERROR_MASK, BANK_ERASE_SR_QW,
    BANK_ERASE_SR_WBNE, BankEraseOutcome, BankErasePoll, BankEraseStep, BankEraseTracker,
    BootParamState, BootParamStatus, DisarmedActuatorGuard, FLASHWORD_BYTES,
    MAX_WATCHDOG_SCAN_FLASHWORDS_PER_STEP, PARAM_RECORD_SIZE, PARAM_SCHEMA_VERSION,
    PARAM_V1_PAYLOAD_BYTES, PARAM_V1_RECORD_SIZE, ParamBlock, ParamLoadOutcome, ParamRecordError,
    ParamStore, ParamStoreError, PlainNorFlash, RcPolicy, RcReceiverMode, SlotReadFlash,
    SplitEraseFlash, bank2_param_sector_number, bank2_param_sector_range, build_bank_erase_cr,
    decode_v1_record, decode_vehicle_domain, encode_v1_record, ensure_disarmed_for_param_save,
    evaluate_bank_erase_sr,
};
pub use param::{
    Stm32h7FlashwordProbeDecision, Stm32h7FlashwordProbeSnapshot, Stm32h7FlashwordReadOutcome,
    classify_stm32h7_flashword_probe, evaluate_stm32h7_flashword_probe,
    stm32h7_can_start_flashword_probe,
};

#[cfg(test)]
mod tests {
    use super::*;
    use bbwire::{CompanionCommand, CompanionMode, ControlAuthority};

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn crsf_override_preempts_companion() {
        let mut mux = CommandMux::new();
        let crsf = CrsfInput {
            last_frame_us: 950_000,
            last_link_stats_us: 950_000,
            link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: false,
            override_switch_active: true,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.5,
        };
        let cmd = CompanionCommand {
            seq: 1,
            mcu_session_nonce: 1,
            producer_mcu_us: 990_000,
            source_age_us: 0,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 2.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        };
        mux.update_crsf(crsf);
        mux.update_companion_command(990_000, cmd);

        let out_at_150ms = mux.step(1_100_000);
        assert_eq!(
            out_at_150ms.authority(),
            ControlAuthority::DirectCrsfOverride
        );
        assert_eq!(out_at_150ms.command, MuxCommand::DirectCrsfOverride(crsf));

        let out_past_150ms = mux.step(1_100_001);
        assert_eq!(
            out_past_150ms.authority(),
            ControlAuthority::CompanionAutonomous
        );
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn stale_companion_triggers_mcu_failsafe() {
        let mut mux = CommandMux::new();
        let cmd = CompanionCommand {
            seq: 2,
            mcu_session_nonce: 1,
            producer_mcu_us: 500_000,
            source_age_us: 0,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        };
        mux.update_companion_command(500_000, cmd);
        let stale_auto = mux.step(1_000_000);
        assert_eq!(stale_auto.authority(), ControlAuthority::McuFailsafe);
        assert_eq!(
            stale_auto.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );

        let teleop_cmd = CompanionCommand {
            seq: 3,
            mcu_session_nonce: 1,
            producer_mcu_us: 800_000,
            source_age_us: 0,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 1.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        };
        mux.update_companion_command(800_000, teleop_cmd);
        let expected_vel = VelocitySetpoint {
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let teleop_at_200ms = mux.step(1_000_000);
        assert_eq!(
            teleop_at_200ms.authority(),
            ControlAuthority::CompanionTeleop
        );
        assert_eq!(
            teleop_at_200ms.command,
            MuxCommand::CompanionTeleop {
                velocity: expected_vel,
                deadman_active: false,
            }
        );

        let teleop_hb_expired = mux.step(1_000_001);
        assert_eq!(teleop_hb_expired.authority(), ControlAuthority::McuFailsafe);
        assert_eq!(
            teleop_hb_expired.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );

        mux.note_companion_heartbeat(1_000_000);
        assert_eq!(
            mux.step(1_100_000).command,
            MuxCommand::CompanionTeleop {
                velocity: expected_vel,
                deadman_active: false,
            }
        );
        assert_eq!(
            mux.step(1_100_001).command,
            MuxCommand::CompanionTeleop {
                velocity: VelocitySetpoint::ZERO,
                deadman_active: true,
            }
        );
    }
}
