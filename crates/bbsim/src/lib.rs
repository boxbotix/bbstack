// SPDX-License-Identifier: Apache-2.0 OR MIT

pub mod joint_plant;
pub mod mujoco_udp;
pub mod physics;
#[cfg(unix)]
pub mod pty_mcu;
pub mod reflex_node;

pub use bbdrv::ina238::PowerTelemetry;
pub use joint_plant::{
    ActuatorModel, JOINT_BUS_PERIOD_US, JointActuatorFixture, JointPlant, JointPlantError,
    PLANT_QUAT_NORM_MIN_SQ, PlantImuState, sanitize_xl430_command,
};
pub use mujoco_udp::{
    MUJOCO_UDP_PROTOCOL_VERSION, STEP_REQUEST_LEN, STEP_REQUEST_MAGIC, STEP_RESPONSE_LEN,
    STEP_RESPONSE_MAGIC, StepRequest, StepResponse, UdpJointPlant,
};
pub use physics::{
    MAX_SUBSTEP_US, MAX_TOTAL_STEP_US, SitlConfig, SitlVehicle, VehicleState, WGS84_ECC_SQ,
    WGS84_INV_FLATTENING, WGS84_SEMI_MAJOR_M, Wgs84Origin, Wgs84Pose, yaw_rad_to_hdg_cdeg,
};
pub use reflex_node::{SplitMix64, VirtualReflexNode, crsf_rc_frame};

/// Deterministic nominal board-level `ARK 12S PAB` power-module telemetry for simulated vehicles:
/// `3S` (`11_100 mV`, `1_200 mA`) for `Biped`, `5S` (`20_000 mV`, `2_500 mA`) for `Quadruped`,
/// `4S` (`16_000 mV`, `1_500 mA`) for `Quadcopter`, and `4S` (`16_000 mV`, `1_000 mA`) for
/// `Rover` / `SurfaceBoat`.
#[must_use]
pub const fn simulated_power_telemetry(domain: bbwire::VehicleDomain) -> PowerTelemetry {
    match domain {
        bbwire::VehicleDomain::Biped => PowerTelemetry::Sample {
            voltage_mv: 11_100,
            current_ma: Some(1_200),
        },
        bbwire::VehicleDomain::Quadruped => PowerTelemetry::Sample {
            voltage_mv: 20_000,
            current_ma: Some(2_500),
        },
        bbwire::VehicleDomain::Quadcopter => PowerTelemetry::Sample {
            voltage_mv: 16_000,
            current_ma: Some(1_500),
        },
        bbwire::VehicleDomain::Rover | bbwire::VehicleDomain::SurfaceBoat => {
            PowerTelemetry::Sample {
                voltage_mv: 16_000,
                current_ma: Some(1_000),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // spec: wire-link / Companion-side `ARK 12S PAB` (`INA238`) power telemetry on trunk health and SITL
    #[test]
    fn simulated_power_telemetry_returns_deterministic_domain_defaults() {
        assert_eq!(
            simulated_power_telemetry(bbwire::VehicleDomain::Biped),
            PowerTelemetry::Sample {
                voltage_mv: 11_100,
                current_ma: Some(1_200),
            }
        );
        assert_eq!(
            simulated_power_telemetry(bbwire::VehicleDomain::Quadruped),
            PowerTelemetry::Sample {
                voltage_mv: 20_000,
                current_ma: Some(2_500),
            }
        );
        assert_eq!(
            simulated_power_telemetry(bbwire::VehicleDomain::Quadcopter),
            PowerTelemetry::Sample {
                voltage_mv: 16_000,
                current_ma: Some(1_500),
            }
        );
        assert_eq!(
            simulated_power_telemetry(bbwire::VehicleDomain::Rover),
            PowerTelemetry::Sample {
                voltage_mv: 16_000,
                current_ma: Some(1_000),
            }
        );
        assert_eq!(
            simulated_power_telemetry(bbwire::VehicleDomain::SurfaceBoat),
            PowerTelemetry::Sample {
                voltage_mv: 16_000,
                current_ma: Some(1_000),
            }
        );
    }
}
