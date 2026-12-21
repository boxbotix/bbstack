// SPDX-License-Identifier: Apache-2.0 OR MIT

pub mod joint_plant;
pub mod mujoco_udp;
pub mod physics;
#[cfg(unix)]
pub mod pty_mcu;
pub mod reflex_node;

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
