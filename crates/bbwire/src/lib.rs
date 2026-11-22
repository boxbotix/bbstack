#![no_std]
#![forbid(unsafe_code)]

use serde::{Deserialize, Serialize};

pub const WIRE_PROTOCOL_VERSION: u8 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum VehicleDomain {
    Quadcopter,
    Rover,
    SurfaceBoat,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CompanionCommand {
    pub seq: u32,
    pub timestamp_us: u64,
    pub mode: CompanionMode,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum CompanionMode {
    Disarmed,
    TeleopVelocity {
        vx_m_s: f32,
        vy_m_s: f32,
        vz_m_s: f32,
        yaw_rate_rad_s: f32,
    },
    AutonomousVelocity {
        vx_m_s: f32,
        vy_m_s: f32,
        vz_m_s: f32,
        yaw_rate_rad_s: f32,
    },
    HoldPosition,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ControlAuthority {
    DirectCrsfOverride,
    CompanionTeleop,
    CompanionAutonomous,
    McuFailsafe,
}
