// SPDX-License-Identifier: Apache-2.0 OR MIT
#![no_std]
#![forbid(unsafe_code)]

pub mod actuator;
pub mod ekf;
pub mod imu;
pub mod mixer;
pub mod mux;
pub mod param;

pub use actuator::{
    ACTUATOR_CHANNELS, ACTUATOR_TIMER_BANKS, ActuatorConfig, ArmLatchState, ChannelProfile,
    DEFAULT_PERIOD_US, DEFAULT_PWM_HZ, PreloadArmSequencer, StageDirective, channel_duty,
    inactive_boot_counter, pulse_us_to_duty, pulse_width_us,
};

pub use imu::{
    AccelFullScale, ArkImuCodec, BoardRotation, DrdyWaitOutcome, GyroFullScale, IMU_BURST14_LEN,
    IMU_DMA_FRAME_LEN, IMU_PROBE_MAX_SPI_HZ, IMU_PROBE_SPI_HZ, IMU_RAIL_DISCHARGE_MS,
    Iim42653Config, ImuBus, ImuError, ImuHealth, ImuSample, ImuSession, ImuVariant,
    Lsm6dsv32xConfig, STANDARD_GRAVITY_M_S2, STM32H7_SPI1_KERNEL_HZ, stm32h7_spi_effective_hz,
    validate_spi_clock_hz,
};

pub use mixer::{
    BOAT_LAT_TRIM_KP, BOAT_MAX_SURGE_M_S, BOAT_MAX_YAW_RATE_RAD_S, BodyFeedback, DomainMixOutput,
    DomainWrench, QUAD_HOVER_THROTTLE_NORM, QUAD_MAX_TILT_RAD, QUAD_MAX_YAW_RATE_RAD_S,
    ROVER_COURSE_KP, ROVER_MAX_SPEED_M_S, ROVER_MAX_YAW_RATE_RAD_S,
    allocate_differential_thrusters, allocate_quad_x, domain_actuator_config, mix_safe_envelope,
    normalize_quat, quat_to_euler_rad,
};

pub use mux::{
    COMPANION_TIMEOUT_US, CRSF_TIMEOUT_US, CommandMux, CrsfInput, IDLE_THROTTLE_MAX_NORM,
    MuxOutput, MuxTransitions, SafeEnvelope, TELEOP_DEADMAN_US, arbitrate_authority,
    await_step_servicing_rc, mode_is_finite,
};

pub use param::{
    FLASHWORD_BYTES, PARAM_RECORD_SIZE, ParamBlock, ParamLoadOutcome, ParamRecordError, ParamStore,
    ParamStoreError, PlainNorFlash, RcReceiverMode, SlotReadFlash, Stm32h7FlashwordProbeDecision,
    Stm32h7FlashwordProbeSnapshot, Stm32h7FlashwordReadOutcome, classify_stm32h7_flashword_probe,
    evaluate_stm32h7_flashword_probe, stm32h7_can_start_flashword_probe,
};

#[cfg(test)]
mod tests {
    use super::*;
    use bbwire::{CompanionCommand, CompanionMode, ControlAuthority};

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn crsf_override_preempts_companion() {
        let crsf = CrsfInput {
            last_frame_us: 950_000,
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
            timestamp_us: 990_000,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 2.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        };
        let (auth, _) = arbitrate_authority(1_000_000, Some(&crsf), Some(&cmd));
        assert_eq!(auth, ControlAuthority::DirectCrsfOverride);
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn stale_companion_triggers_mcu_failsafe() {
        let cmd = CompanionCommand {
            seq: 2,
            timestamp_us: 500_000,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        };
        let (auth, mode) = arbitrate_authority(1_000_000, None, Some(&cmd));
        assert_eq!(auth, ControlAuthority::McuFailsafe);
        assert_eq!(mode, CompanionMode::HoldPosition);

        let teleop_cmd = CompanionCommand {
            seq: 3,
            timestamp_us: 800_000,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 1.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        };
        assert_eq!(
            arbitrate_authority(1_000_000, None, Some(&teleop_cmd)),
            (ControlAuthority::CompanionTeleop, teleop_cmd.mode)
        );
        assert_eq!(
            arbitrate_authority(1_000_001, None, Some(&teleop_cmd)),
            (ControlAuthority::McuFailsafe, CompanionMode::HoldPosition)
        );
    }
}
