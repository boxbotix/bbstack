#![no_std]
#![forbid(unsafe_code)]

pub mod ekf;

use bbwire::{CompanionCommand, CompanionMode, ControlAuthority};

pub const CRSF_TIMEOUT_US: u64 = 150_000;
pub const TELEOP_DEADMAN_US: u64 = 300_000;
pub const COMPANION_TIMEOUT_US: u64 = 200_000;

#[derive(Debug, Clone, Copy)]
pub struct CrsfInput {
    pub last_frame_us: u64,
    pub link_quality: u8,
    pub override_switch_active: bool,
    pub roll_norm: f32,
    pub pitch_norm: f32,
    pub yaw_norm: f32,
    pub throttle_norm: f32,
}

pub fn arbitrate_authority(
    now_us: u64,
    crsf: Option<&CrsfInput>,
    companion: Option<&CompanionCommand>,
) -> (ControlAuthority, CompanionMode) {
    if let Some(rc) = crsf {
        let fresh = now_us.saturating_sub(rc.last_frame_us) <= CRSF_TIMEOUT_US;
        if fresh && rc.link_quality > 0 && rc.override_switch_active {
            return (
                ControlAuthority::DirectCrsfOverride,
                CompanionMode::HoldPosition,
            );
        }
    }

    if let Some(cmd) = companion {
        let age_us = now_us.saturating_sub(cmd.timestamp_us);
        if age_us <= COMPANION_TIMEOUT_US {
            return match cmd.mode {
                CompanionMode::TeleopVelocity { .. } if age_us <= TELEOP_DEADMAN_US => {
                    (ControlAuthority::CompanionTeleop, cmd.mode)
                }
                CompanionMode::TeleopVelocity { .. } => (
                    ControlAuthority::CompanionTeleop,
                    CompanionMode::TeleopVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                ),
                other => (ControlAuthority::CompanionAutonomous, other),
            };
        }
    }

    (ControlAuthority::McuFailsafe, CompanionMode::HoldPosition)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crsf_override_preempts_companion() {
        let crsf = CrsfInput {
            last_frame_us: 950_000,
            link_quality: 99,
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
    }
}
