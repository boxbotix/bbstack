// SPDX-License-Identifier: Apache-2.0 OR MIT

pub mod physics;
#[cfg(unix)]
pub mod pty_mcu;
pub mod reflex_node;

pub use physics::{
    MAX_SUBSTEP_US, MAX_TOTAL_STEP_US, SitlConfig, SitlVehicle, VehicleState, WGS84_ECC_SQ,
    WGS84_INV_FLATTENING, WGS84_SEMI_MAJOR_M, Wgs84Origin, Wgs84Pose, yaw_rad_to_hdg_cdeg,
};
pub use reflex_node::{SplitMix64, VirtualReflexNode, crsf_rc_frame};
