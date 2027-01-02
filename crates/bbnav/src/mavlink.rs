// SPDX-License-Identifier: Apache-2.0 OR MIT
//
// Clean-room MAVLink v2 (`0xFD`) 22-message `0xB1` wire codec (9 core telemetry/command +
// 8 integer waypoint mission + 5 vehicle setup messages) derived strictly from MIT-licensed `mavlink/mavlink` XML
// schema definitions (`message_definitions/v1.0/{minimal,standard,common}.xml`
// @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`; Copyright (c) 2009-2026 Lorenz Meier and MAVLink
// Contributors; see `THIRD_PARTY_NOTICES`). Zero `ardupilotmega` or GPLv3 sources.
//
// MAVLink v2 message signing (#95) follows the MAVLink Developer Guide `en/guide/message_signing.md`
// @ `mavlink/mavlink-devguide` `398db5d74ca5b8750bacbe1e8b5adb343866f99e` (CC BY 4.0, Dronecode
// Project; see `THIRD_PARTY_NOTICES`). SHA-256 comes from the RustCrypto `sha2` crate.

//! Deterministic, sans-I/O MAVLink v2 (`0xFD`) `0xB1` edge codec, `LinkTier`-aware outbound
//! telemetry scheduler, and bounded inbound command translator (`M1.5a`).

use std::fmt;
use std::io::Read;
use std::net::{IpAddr, Ipv6Addr, SocketAddr};
use std::os::unix::fs::PermissionsExt;
use std::path::Path;

use bbcore::{
    BodyFeedback, COMPANION_TIMEOUT_US, TELEOP_DEADMAN_US, mode_is_finite, quat_to_euler_rad,
};
use bbwire::{
    CompanionCommand, CompanionMode, ControlAuthority, McuTelemetry, ParamLoadStatus,
    ParamSnapshot, ParamSnapshotValues, VehicleDomain, WIRE_BUILD_ID,
};
use sha2::{Digest, Sha256};

/// Maximum MCU-domain IMU sample age (`50_000 us` = `50 ms`) permitted when emitting MAVLink `#31`
/// `ATTITUDE_QUATERNION` body rates.
pub const MAX_IMU_SAMPLE_AGE_US: u64 = 50_000;

/// MAVLink v2 packet start byte (`STX`).
pub const MAVLINK_V2_MAGIC: u8 = 0xFD;
/// Fixed unsigned MAVLink v2 header byte length (`STX + len + incompat + compat + seq + sysid + compid + msgid[3]`).
pub const MAVLINK_V2_HEADER_LEN: usize = 10;
/// Fixed unsigned MAVLink v2 minimum packet byte length (`10B header + 2B X.25 CRC`).
pub const MAVLINK_V2_MIN_FRAME_LEN: usize = 12;
/// Maximum MAVLink v2 packet byte length (`10B header + 255B payload + 2B CRC + 13B signature`).
pub const MAVLINK_V2_MAX_FRAME_LEN: usize = 280;
/// `incompat_flags` bit marking a signed MAVLink v2 packet (`MAVLINK_IFLAG_SIGNED`).
pub const MAVLINK_IFLAG_SIGNED: u8 = 0x01;
/// Signature trailer length: `link_id` (1) + timestamp (6) + signature (6).
pub const MAVLINK_SIGNATURE_LEN: usize = 13;
/// Replay streams tracked per signed edge (`OPEN-Q-3`); a further new stream is refused.
pub const SIGNING_REPLAY_STREAMS: usize = 64;
/// A new stream's first frame may be at most this far behind local signing time (60 s in 10 µs).
pub const SIGNING_NEW_STREAM_MAX_LAG: u64 = 6_000_000;
/// Start commands must be within this of local signing time (5 s in 10 µs, `OPEN-Q-4`).
pub const SIGNING_START_COMMAND_MAX_OFFSET: u64 = 500_000;
/// Seconds from the Unix epoch to the MAVLink signing epoch, 2015-01-01 00:00:00 UTC.
const SIGNING_EPOCH_UNIX_S: u64 = 1_420_070_400;
const SIGNING_TIMESTAMP_MAX: u64 = (1 << 48) - 1;
/// Local signing time meaning "the companion clock is not set" (before 2015): every start
/// command is refused while it holds (`OPEN-Q-4`).
pub const SIGNING_CLOCK_UNSET: u64 = 0;
/// `HEARTBEAT.mavlink_version` reported by MAVLink v2 (`minimal.xml` version `3`).
pub const MAVLINK_VERSION_V2: u8 = 3;

/// `bbstack` Edge Contract v1 `HEARTBEAT.custom_mode[31:24]` magic byte.
pub const BBSTACK_CUSTOM_MODE_MAGIC: u8 = 0xB1;

/// `minimal.xml` `MAV_AUTOPILOT_GENERIC = 0`.
pub const MAV_AUTOPILOT_GENERIC: u8 = 0;
/// `minimal.xml` `MAV_COMP_ID_AUTOPILOT1 = 1`.
pub const MAV_COMP_ID_AUTOPILOT1: u8 = 1;

/// `minimal.xml` `MAV_TYPE_GENERIC = 0`.
pub const MAV_TYPE_GENERIC: u8 = 0;
/// `minimal.xml` `MAV_TYPE_QUADROTOR = 2`.
pub const MAV_TYPE_QUADROTOR: u8 = 2;
/// `minimal.xml` `MAV_TYPE_GCS = 6`.
pub const MAV_TYPE_GCS: u8 = 6;
/// `minimal.xml` `MAV_TYPE_GROUND_ROVER = 10`.
pub const MAV_TYPE_GROUND_ROVER: u8 = 10;
/// `minimal.xml` `MAV_TYPE_SURFACE_BOAT = 11`.
pub const MAV_TYPE_SURFACE_BOAT: u8 = 11;

/// `minimal.xml` `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1`.
pub const MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: u8 = 0x01;
/// `minimal.xml` `MAV_MODE_FLAG_SAFETY_ARMED = 128`.
pub const MAV_MODE_FLAG_SAFETY_ARMED: u8 = 0x80;

/// `minimal.xml` `MAV_STATE_STANDBY = 3`.
pub const MAV_STATE_STANDBY: u8 = 3;
/// `minimal.xml` `MAV_STATE_ACTIVE = 4`.
pub const MAV_STATE_ACTIVE: u8 = 4;
/// `minimal.xml` `MAV_STATE_CRITICAL = 5`.
pub const MAV_STATE_CRITICAL: u8 = 5;

/// `common.xml` `MAV_SEVERITY_WARNING = 4`.
pub const MAV_SEVERITY_WARNING: u8 = 4;
/// `common.xml` `MAV_SEVERITY_NOTICE = 5`.
pub const MAV_SEVERITY_NOTICE: u8 = 5;

/// `common.xml` `MAV_FRAME_LOCAL_NED = 1`.
pub const MAV_FRAME_LOCAL_NED: u8 = 1;
/// `common.xml` `MAV_FRAME_GLOBAL_INT = 5`.
pub const MAV_FRAME_GLOBAL_INT: u8 = 5;
/// `common.xml` `MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = 6`.
pub const MAV_FRAME_GLOBAL_RELATIVE_ALT_INT: u8 = 6;
/// `common.xml` `MAV_FRAME_BODY_NED = 8`.
pub const MAV_FRAME_BODY_NED: u8 = 8;

/// Exact `SET_POSITION_TARGET_LOCAL_NED.type_mask` enabling `vx, vy, vz` (`bits 3..=5` = `0`) and
/// `yaw_rate` (`bit 11` = `0`) while ignoring position (`bits 0..=2`), acceleration (`bits 6..=8`),
/// force (`bit 9`), and yaw (`bit 10`): `0b0000_0111_1100_0111 = 0x07C7`.
pub const POSITION_TARGET_VELOCITY_YAW_RATE_MASK: u16 = 0x07C7;

/// `common.xml` `MAV_CMD_NAV_WAYPOINT = 16`.
pub const MAV_CMD_NAV_WAYPOINT: u16 = 16;
/// `common.xml` `MAV_CMD_NAV_LOITER_UNLIM = 17`.
pub const MAV_CMD_NAV_LOITER_UNLIM: u16 = 17;
/// `common.xml` `MAV_CMD_DO_SET_MODE = 176`.
pub const MAV_CMD_DO_SET_MODE: u16 = 176;
/// `common.xml` `MAV_CMD_DO_PAUSE_CONTINUE = 193`.
pub const MAV_CMD_DO_PAUSE_CONTINUE: u16 = 193;
/// `common.xml` `MAV_CMD_DO_SET_MISSION_CURRENT = 224`.
pub const MAV_CMD_DO_SET_MISSION_CURRENT: u16 = 224;
/// `common.xml` `MAV_CMD_MISSION_START = 300`.
pub const MAV_CMD_MISSION_START: u16 = 300;
/// `common.xml` `MAV_CMD_COMPONENT_ARM_DISARM = 400`.
pub const MAV_CMD_COMPONENT_ARM_DISARM: u16 = 400;
/// `common.xml` `MAV_CMD_RUN_PREARM_CHECKS = 401`.
pub const MAV_CMD_RUN_PREARM_CHECKS: u16 = 401;
/// `common.xml` `MAV_CMD_REQUEST_MESSAGE = 512`.
pub const MAV_CMD_REQUEST_MESSAGE: u16 = 512;
/// `common.xml` `MAV_CMD_USER_1 = 31010` (`SitlLocal`-only fault & drift lab command).
pub const MAV_CMD_USER_1: u16 = 31_010;

/// `common.xml` `MAV_MISSION_TYPE_MISSION = 0` (sole mission type accepted by the `0xB1` contract).
pub const MAV_MISSION_TYPE_MISSION: u8 = 0;
/// `common.xml` `MAV_MISSION_TYPE_FENCE = 1` (rejected with `MAV_MISSION_UNSUPPORTED`).
pub const MAV_MISSION_TYPE_FENCE: u8 = 1;
/// `common.xml` `MAV_MISSION_TYPE_RALLY = 2` (rejected with `MAV_MISSION_UNSUPPORTED`).
pub const MAV_MISSION_TYPE_RALLY: u8 = 2;
/// `common.xml` `MAV_MISSION_TYPE_ALL = 255` (rejected with `MAV_MISSION_UNSUPPORTED`).
pub const MAV_MISSION_TYPE_ALL: u8 = 255;

/// `common.xml` `MAV_MISSION_RESULT` codes (`0..=15`).
pub const MAV_MISSION_ACCEPTED: u8 = 0;
pub const MAV_MISSION_ERROR: u8 = 1;
pub const MAV_MISSION_UNSUPPORTED_FRAME: u8 = 2;
pub const MAV_MISSION_UNSUPPORTED: u8 = 3;
pub const MAV_MISSION_NO_SPACE: u8 = 4;
pub const MAV_MISSION_INVALID: u8 = 5;
pub const MAV_MISSION_INVALID_PARAM1: u8 = 6;
pub const MAV_MISSION_INVALID_PARAM2: u8 = 7;
pub const MAV_MISSION_INVALID_PARAM3: u8 = 8;
pub const MAV_MISSION_INVALID_PARAM4: u8 = 9;
pub const MAV_MISSION_INVALID_PARAM5_X: u8 = 10;
pub const MAV_MISSION_INVALID_PARAM6_Y: u8 = 11;
pub const MAV_MISSION_INVALID_PARAM7: u8 = 12;
pub const MAV_MISSION_INVALID_SEQUENCE: u8 = 13;
pub const MAV_MISSION_DENIED: u8 = 14;
pub const MAV_MISSION_OPERATION_CANCELLED: u8 = 15;

/// `common.xml` `MISSION_STATE` values carried in `#42 MISSION_CURRENT.mission_state`.
pub const MISSION_STATE_UNKNOWN: u8 = 0;
pub const MISSION_STATE_NO_MISSION: u8 = 1;
pub const MISSION_STATE_NOT_STARTED: u8 = 2;
pub const MISSION_STATE_ACTIVE: u8 = 3;
pub const MISSION_STATE_PAUSED: u8 = 4;
pub const MISSION_STATE_COMPLETE: u8 = 5;

/// `common.xml` `MAV_RESULT_ACCEPTED = 0`.
pub const MAV_RESULT_ACCEPTED: u8 = 0;
/// `common.xml` `MAV_RESULT_TEMPORARILY_REJECTED = 1`.
pub const MAV_RESULT_TEMPORARILY_REJECTED: u8 = 1;
/// `common.xml` `MAV_RESULT_DENIED = 2`.
pub const MAV_RESULT_DENIED: u8 = 2;
/// `common.xml` `MAV_RESULT_UNSUPPORTED = 3`.
pub const MAV_RESULT_UNSUPPORTED: u8 = 3;
/// `common.xml` `MAV_RESULT_FAILED = 4`.
pub const MAV_RESULT_FAILED: u8 = 4;

/// `common.xml` `MAV_SYS_STATUS_SENSOR` preflight/observed sensor bitmask constants.
pub const MAV_SYS_STATUS_SENSOR_3D_GYRO: u32 = 0x0000_0001;
pub const MAV_SYS_STATUS_SENSOR_3D_ACCEL: u32 = 0x0000_0002;
pub const MAV_SYS_STATUS_SENSOR_RC_RECEIVER: u32 = 0x0001_0000;
pub const MAV_SYS_STATUS_PREARM_CHECK: u32 = 0x1000_0000;

/// `common.xml` `MAV_PARAM_TYPE` values (`1..=10`).
pub const MAV_PARAM_TYPE_UINT8: u8 = 1;
pub const MAV_PARAM_TYPE_INT8: u8 = 2;
pub const MAV_PARAM_TYPE_UINT16: u8 = 3;
pub const MAV_PARAM_TYPE_INT16: u8 = 4;
pub const MAV_PARAM_TYPE_UINT32: u8 = 5;
pub const MAV_PARAM_TYPE_INT32: u8 = 6;
pub const MAV_PARAM_TYPE_UINT64: u8 = 7;
pub const MAV_PARAM_TYPE_INT64: u8 = 8;
pub const MAV_PARAM_TYPE_REAL32: u8 = 9;
pub const MAV_PARAM_TYPE_REAL64: u8 = 10;

/// `common.xml` `FIRMWARE_VERSION_TYPE_DEV = 0` (low byte of packed `#148` version fields).
const FIRMWARE_VERSION_TYPE_DEV: u8 = 0;

const fn parse_version_u8(s: &str) -> u8 {
    let bytes = s.as_bytes();
    assert!(!bytes.is_empty(), "Cargo version component cannot be empty");
    let mut val: u16 = 0;
    let mut i = 0;
    while i < bytes.len() {
        let b = bytes[i];
        assert!(
            b >= b'0' && b <= b'9',
            "Cargo version component must be decimal"
        );
        val = val * 10 + (b - b'0') as u16;
        assert!(val <= 255, "Cargo version component exceeds u8");
        i += 1;
    }
    val as u8
}

const fn pack_mavlink_sw_version(major: u8, minor: u8, patch: u8, version_type: u8) -> u32 {
    u32::from_be_bytes([major, minor, patch, version_type])
}

/// Packed `#148 AUTOPILOT_VERSION` `flight_sw_version` / `middleware_sw_version` (`0.1.0` dev ->
/// `0x0001_0000`) derived at compile time from the workspace `Cargo.toml` version.
const BBSTACK_SW_VERSION_PACKED: u32 = pack_mavlink_sw_version(
    parse_version_u8(env!("CARGO_PKG_VERSION_MAJOR")),
    parse_version_u8(env!("CARGO_PKG_VERSION_MINOR")),
    parse_version_u8(env!("CARGO_PKG_VERSION_PATCH")),
    FIRMWARE_VERSION_TYPE_DEV,
);

/// `standard.xml` `MAV_PROTOCOL_CAPABILITY` bitmask constants (`#148 AUTOPILOT_VERSION.capabilities`).
pub const MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT: u64 = 1;
pub const MAV_PROTOCOL_CAPABILITY_MISSION_INT: u64 = 1 << 2;
pub const MAV_PROTOCOL_CAPABILITY_COMMAND_INT: u64 = 1 << 3;
pub const MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE: u64 = 1 << 4;
pub const MAV_PROTOCOL_CAPABILITY_FTP: u64 = 1 << 5;
pub const MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET: u64 = 1 << 6;
pub const MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED: u64 = 1 << 7;
pub const MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT: u64 = 1 << 8;
pub const MAV_PROTOCOL_CAPABILITY_TERRAIN: u64 = 1 << 9;
pub const MAV_PROTOCOL_CAPABILITY_FLIGHT_TERMINATION: u64 = 1 << 11;
pub const MAV_PROTOCOL_CAPABILITY_COMPASS_CALIBRATION: u64 = 1 << 12;
pub const MAV_PROTOCOL_CAPABILITY_MAVLINK2: u64 = 1 << 13;
pub const MAV_PROTOCOL_CAPABILITY_MISSION_FENCE: u64 = 1 << 14;
pub const MAV_PROTOCOL_CAPABILITY_MISSION_RALLY: u64 = 1 << 15;
pub const MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST: u64 = 1 << 17;

/// Maximum `PARAM_*.param_id` byte capacity (`common.xml` `char[16]`).
pub const MAX_PARAM_ID_LEN: usize = 16;

/// Maximum full v2 payload length across the 22-message `0xB1` contract (`#148 AUTOPILOT_VERSION`: `60 B` base + `18 B` `uid2`).
const MAX_CONTRACT_PAYLOAD_LEN: usize = 78;

/// Maximum `STATUSTEXT.text` character capacity (`common.xml` `char[50]`).
pub const MAX_STATUSTEXT_LEN: usize = 50;

/// Maximum valid `SYS_STATUS.load` processor utilization (`common.xml` `0..=1_000 d%` = `100.0%`).
pub const MAX_SYS_STATUS_LOAD_DPERCENT: u16 = 1_000;

/// Closed 22-message `0xB1` edge contract message IDs (`minimal.xml` + `standard.xml` + `common.xml`).
pub const MSG_ID_HEARTBEAT: u32 = 0;
pub const MSG_ID_SYS_STATUS: u32 = 1;
pub const MSG_ID_PARAM_REQUEST_READ: u32 = 20;
pub const MSG_ID_PARAM_REQUEST_LIST: u32 = 21;
pub const MSG_ID_PARAM_VALUE: u32 = 22;
pub const MSG_ID_PARAM_SET: u32 = 23;
pub const MSG_ID_ATTITUDE_QUATERNION: u32 = 31;
pub const MSG_ID_LOCAL_POSITION_NED: u32 = 32;
pub const MSG_ID_GLOBAL_POSITION_INT: u32 = 33;
pub const MSG_ID_MISSION_CURRENT: u32 = 42;
pub const MSG_ID_MISSION_REQUEST_LIST: u32 = 43;
pub const MSG_ID_MISSION_COUNT: u32 = 44;
pub const MSG_ID_MISSION_CLEAR_ALL: u32 = 45;
pub const MSG_ID_MISSION_ITEM_REACHED: u32 = 46;
pub const MSG_ID_MISSION_ACK: u32 = 47;
pub const MSG_ID_MISSION_REQUEST_INT: u32 = 51;
pub const MSG_ID_MISSION_ITEM_INT: u32 = 73;
pub const MSG_ID_COMMAND_LONG: u32 = 76;
pub const MSG_ID_COMMAND_ACK: u32 = 77;
pub const MSG_ID_SET_POSITION_TARGET_LOCAL_NED: u32 = 84;
pub const MSG_ID_AUTOPILOT_VERSION: u32 = 148;
pub const MSG_ID_STATUSTEXT: u32 = 253;

const CRC_EXTRA_HEARTBEAT: u8 = 50;
const CRC_EXTRA_SYS_STATUS: u8 = 124;
pub const CRC_EXTRA_PARAM_REQUEST_READ: u8 = 214;
pub const CRC_EXTRA_PARAM_REQUEST_LIST: u8 = 159;
pub const CRC_EXTRA_PARAM_VALUE: u8 = 220;
pub const CRC_EXTRA_PARAM_SET: u8 = 168;
const CRC_EXTRA_ATTITUDE_QUATERNION: u8 = 246;
const CRC_EXTRA_LOCAL_POSITION_NED: u8 = 185;
const CRC_EXTRA_GLOBAL_POSITION_INT: u8 = 104;
pub const CRC_EXTRA_MISSION_CURRENT: u8 = 28;
pub const CRC_EXTRA_MISSION_REQUEST_LIST: u8 = 132;
pub const CRC_EXTRA_MISSION_COUNT: u8 = 221;
pub const CRC_EXTRA_MISSION_CLEAR_ALL: u8 = 232;
pub const CRC_EXTRA_MISSION_ITEM_REACHED: u8 = 11;
pub const CRC_EXTRA_MISSION_ACK: u8 = 153;
pub const CRC_EXTRA_MISSION_REQUEST_INT: u8 = 196;
pub const CRC_EXTRA_MISSION_ITEM_INT: u8 = 38;
const CRC_EXTRA_COMMAND_LONG: u8 = 152;
const CRC_EXTRA_COMMAND_ACK: u8 = 143;
const CRC_EXTRA_SET_POSITION_TARGET_LOCAL_NED: u8 = 143;
pub const CRC_EXTRA_AUTOPILOT_VERSION: u8 = 178;
const CRC_EXTRA_STATUSTEXT: u8 = 83;

/// Outbound scheduler intervals in microseconds.
pub const HEARTBEAT_INTERVAL_US: u64 = 1_000_000;
pub const HIGH_RATE_SYS_STATUS_INTERVAL_US: u64 = 500_000;
pub const LORA_SYS_STATUS_INTERVAL_US: u64 = 5_000_000;
pub const HIGH_RATE_KINEMATICS_INTERVAL_US: u64 = 50_000;
pub const LORA_KINEMATICS_INTERVAL_US: u64 = 1_000_000;
pub const HIGH_RATE_GLOBAL_POS_INTERVAL_US: u64 = 200_000;
pub const LORA_GLOBAL_POS_INTERVAL_US: u64 = 1_000_000;

/// Transport tier encoded in `HEARTBEAT.custom_mode[23:20]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum LinkTier {
    /// Local loopback SITL (`127.0.0.1:14550`); enables `MAV_CMD_USER_1 (31010)` fault injection.
    SitlLocal = 0,
    /// Direct wired/bench link (`ARK Just A Pi` / local Ethernet).
    DirectBench = 1,
    /// High-rate IP mesh behind the node router (`900 MHz HaLow`, `10-30 Hz` velocity teleop).
    MeshHighRate = 2,
    /// Low-rate supervisory tier no MVP link selects, formerly `US915 LoRa` (`1 Hz` discrete commands only; `#84` locked out).
    MeshSupervisory = 3,
}

impl LinkTier {
    #[must_use]
    pub const fn from_nibble(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::SitlLocal),
            1 => Some(Self::DirectBench),
            2 => Some(Self::MeshHighRate),
            3 => Some(Self::MeshSupervisory),
            _ => None,
        }
    }
}

/// 4-bit health status nibble encoded in `HEARTBEAT.custom_mode[19:16]`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HealthFlags {
    /// Bit `16`: `bbwire::ClockSync::is_locked()`.
    pub clock_sync_locked: bool,
    /// Bit `17`: inbound `#84` teleop velocity clamped to zero after `> 300 ms` silence.
    pub teleop_deadman_clamped: bool,
    /// Bit `18`: `2.4 GHz` `CRSF`/`GHST` safety-pilot link healthy.
    pub crsf_link_healthy: bool,
    /// Bit `19`: companion-to-MCU `bbwire` trunk healthy (`<= 200 ms` fresh).
    pub companion_trunk_healthy: bool,
}

impl HealthFlags {
    #[must_use]
    pub fn to_nibble(self) -> u8 {
        [
            (self.clock_sync_locked, 0x01u8),
            (self.teleop_deadman_clamped, 0x02u8),
            (self.crsf_link_healthy, 0x04u8),
            (self.companion_trunk_healthy, 0x08u8),
        ]
        .into_iter()
        .fold(0u8, |acc, (set, bit)| if set { acc + bit } else { acc })
    }

    #[must_use]
    pub const fn from_nibble(nibble: u8) -> Self {
        Self {
            clock_sync_locked: (nibble & 0x01) != 0,
            teleop_deadman_clamped: (nibble & 0x02) != 0,
            crsf_link_healthy: (nibble & 0x04) != 0,
            companion_trunk_healthy: (nibble & 0x08) != 0,
        }
    }
}

/// Payload-free discriminant of [`CompanionMode`] encoded in `HEARTBEAT.custom_mode[11:8]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum CompanionModeKind {
    Disarmed = 0,
    TeleopVelocity = 1,
    AutonomousVelocity = 2,
    HoldPosition = 3,
    LeggedJointTargets = 4,
    BellyFlopPerch = 5,
}

impl CompanionModeKind {
    #[must_use]
    pub const fn from_mode(mode: &CompanionMode) -> Self {
        match *mode {
            CompanionMode::Disarmed => Self::Disarmed,
            CompanionMode::TeleopVelocity { .. } => Self::TeleopVelocity,
            CompanionMode::AutonomousVelocity { .. } => Self::AutonomousVelocity,
            CompanionMode::HoldPosition => Self::HoldPosition,
            CompanionMode::LeggedJointTargets(_) => Self::LeggedJointTargets,
            CompanionMode::BellyFlopPerch => Self::BellyFlopPerch,
        }
    }

    #[must_use]
    pub const fn from_nibble(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Disarmed),
            1 => Some(Self::TeleopVelocity),
            2 => Some(Self::AutonomousVelocity),
            3 => Some(Self::HoldPosition),
            4 => Some(Self::LeggedJointTargets),
            5 => Some(Self::BellyFlopPerch),
            _ => None,
        }
    }

    /// Converts a mode kind into its safe zero-velocity [`CompanionMode`] initializer.
    #[must_use]
    pub const fn into_zeroed_mode(self) -> CompanionMode {
        match self {
            Self::Disarmed => CompanionMode::Disarmed,
            Self::TeleopVelocity => CompanionMode::TeleopVelocity {
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            Self::AutonomousVelocity => CompanionMode::AutonomousVelocity {
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            Self::HoldPosition => CompanionMode::HoldPosition,
            Self::LeggedJointTargets | Self::BellyFlopPerch => CompanionMode::BellyFlopPerch,
        }
    }
}

/// Unpacked 32-bit `0xB1` `HEARTBEAT.custom_mode` word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CustomMode {
    pub link_tier: LinkTier,
    pub health_flags: HealthFlags,
    pub domain: VehicleDomain,
    pub companion_mode: CompanionModeKind,
    pub control_authority: ControlAuthority,
}

/// Typed `0xB1` `HEARTBEAT.custom_mode` and vehicle-heartbeat envelope errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CustomModeError {
    NonBbstackMagic(u8),
    InvalidLinkTier(u8),
    InvalidVehicleDomain(u8),
    InvalidCompanionMode(u8),
    InvalidControlAuthority(u8),
    MissingCustomModeFlag(u8),
    InvalidAutopilot(u8),
    MismatchedMavType { got: u8, expected: u8 },
}

impl fmt::Display for CustomModeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::NonBbstackMagic(m) => {
                write!(
                    f,
                    "custom_mode magic 0x{m:02X} != 0x{BBSTACK_CUSTOM_MODE_MAGIC:02X}"
                )
            }
            Self::InvalidLinkTier(v) => write!(f, "link_tier nibble {v} out of range 0..=3"),
            Self::InvalidVehicleDomain(v) => {
                write!(f, "vehicle_domain nibble {v} out of range 0..=4")
            }
            Self::InvalidCompanionMode(v) => {
                write!(f, "companion_mode nibble {v} out of range 0..=5")
            }
            Self::InvalidControlAuthority(v) => {
                write!(f, "control_authority byte {v} out of range 0..=3")
            }
            Self::MissingCustomModeFlag(base) => {
                write!(
                    f,
                    "base_mode 0x{base:02X} missing MAV_MODE_FLAG_CUSTOM_MODE_ENABLED"
                )
            }
            Self::InvalidAutopilot(ap) => {
                write!(f, "autopilot {ap} != MAV_AUTOPILOT_GENERIC (0)")
            }
            Self::MismatchedMavType { got, expected } => {
                write!(f, "heartbeat type {got} != expected MAV_TYPE {expected}")
            }
        }
    }
}

impl std::error::Error for CustomModeError {}

/// Maps [`VehicleDomain`] `1:1` onto its canonical `minimal.xml` `MAV_TYPE`.
#[must_use]
pub const fn domain_to_mav_type(domain: VehicleDomain) -> u8 {
    match domain {
        VehicleDomain::Quadcopter => MAV_TYPE_QUADROTOR,
        VehicleDomain::Rover => MAV_TYPE_GROUND_ROVER,
        VehicleDomain::SurfaceBoat => MAV_TYPE_SURFACE_BOAT,
        VehicleDomain::Biped | VehicleDomain::Quadruped => MAV_TYPE_GENERIC,
    }
}

const fn domain_to_nibble(domain: VehicleDomain) -> u8 {
    match domain {
        VehicleDomain::Quadcopter => 0,
        VehicleDomain::Rover => 1,
        VehicleDomain::SurfaceBoat => 2,
        VehicleDomain::Biped => 3,
        VehicleDomain::Quadruped => 4,
    }
}

const fn domain_from_nibble(raw: u8) -> Option<VehicleDomain> {
    match raw {
        0 => Some(VehicleDomain::Quadcopter),
        1 => Some(VehicleDomain::Rover),
        2 => Some(VehicleDomain::SurfaceBoat),
        3 => Some(VehicleDomain::Biped),
        4 => Some(VehicleDomain::Quadruped),
        _ => None,
    }
}

const fn authority_to_byte(authority: ControlAuthority) -> u8 {
    match authority {
        ControlAuthority::DirectCrsfOverride => 0,
        ControlAuthority::CompanionTeleop => 1,
        ControlAuthority::CompanionAutonomous => 2,
        ControlAuthority::McuFailsafe => 3,
    }
}

const fn authority_from_byte(raw: u8) -> Option<ControlAuthority> {
    match raw {
        0 => Some(ControlAuthority::DirectCrsfOverride),
        1 => Some(ControlAuthority::CompanionTeleop),
        2 => Some(ControlAuthority::CompanionAutonomous),
        3 => Some(ControlAuthority::McuFailsafe),
        _ => None,
    }
}

const fn link_tier_to_nibble(tier: LinkTier) -> u8 {
    match tier {
        LinkTier::SitlLocal => 0,
        LinkTier::DirectBench => 1,
        LinkTier::MeshHighRate => 2,
        LinkTier::MeshSupervisory => 3,
    }
}

const fn companion_mode_to_nibble(mode: CompanionModeKind) -> u8 {
    match mode {
        CompanionModeKind::Disarmed => 0,
        CompanionModeKind::TeleopVelocity => 1,
        CompanionModeKind::AutonomousVelocity => 2,
        CompanionModeKind::HoldPosition => 3,
        CompanionModeKind::LeggedJointTargets => 4,
        CompanionModeKind::BellyFlopPerch => 5,
    }
}

/// Packs [`CustomMode`] into its canonical 32-bit `0xB1` `HEARTBEAT.custom_mode` word.
#[must_use]
pub fn encode_custom_mode(cm: CustomMode) -> u32 {
    let tier_and_flags = (link_tier_to_nibble(cm.link_tier) << 4) + cm.health_flags.to_nibble();
    let domain_and_mode =
        (domain_to_nibble(cm.domain) << 4) + companion_mode_to_nibble(cm.companion_mode);
    u32::from_be_bytes([
        BBSTACK_CUSTOM_MODE_MAGIC,
        tier_and_flags,
        domain_and_mode,
        authority_to_byte(cm.control_authority),
    ])
}

/// Unpacks a 32-bit `HEARTBEAT.custom_mode` word under the `0xB1` edge contract.
pub const fn decode_custom_mode(word: u32) -> Result<CustomMode, CustomModeError> {
    let [magic, tier_and_flags, domain_and_mode, auth_raw] = word.to_be_bytes();
    if magic != BBSTACK_CUSTOM_MODE_MAGIC {
        return Err(CustomModeError::NonBbstackMagic(magic));
    }
    let tier_raw = tier_and_flags >> 4;
    let Some(link_tier) = LinkTier::from_nibble(tier_raw) else {
        return Err(CustomModeError::InvalidLinkTier(tier_raw));
    };
    let flags_raw = tier_and_flags & 0x0F;
    let domain_raw = domain_and_mode >> 4;
    let Some(domain) = domain_from_nibble(domain_raw) else {
        return Err(CustomModeError::InvalidVehicleDomain(domain_raw));
    };
    let mode_raw = domain_and_mode & 0x0F;
    let Some(companion_mode) = CompanionModeKind::from_nibble(mode_raw) else {
        return Err(CustomModeError::InvalidCompanionMode(mode_raw));
    };
    let Some(control_authority) = authority_from_byte(auth_raw) else {
        return Err(CustomModeError::InvalidControlAuthority(auth_raw));
    };
    Ok(CustomMode {
        link_tier,
        health_flags: HealthFlags::from_nibble(flags_raw),
        domain,
        companion_mode,
        control_authority,
    })
}

/// Validated `0xB1` vehicle `HEARTBEAT (#0)` state matching `bbops/internal/mavcodec.VehicleHeartbeat`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VehicleHeartbeat {
    pub armed: bool,
    pub base_mode: u8,
    pub system_status: u8,
    pub mavlink_version: u8,
    pub custom: CustomMode,
}

/// Builds a canonical `0xB1` vehicle [`HeartbeatMsg`] (`#0`) from [`VehicleHeartbeat`].
#[must_use]
pub fn encode_vehicle_heartbeat(vh: VehicleHeartbeat) -> HeartbeatMsg {
    let mut base_mode = vh.base_mode | MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    if vh.armed {
        base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
    } else {
        base_mode &= !MAV_MODE_FLAG_SAFETY_ARMED;
    }
    let mavlink_version = if vh.mavlink_version == 0 {
        MAVLINK_VERSION_V2
    } else {
        vh.mavlink_version
    };
    HeartbeatMsg {
        custom_mode: encode_custom_mode(vh.custom),
        mav_type: domain_to_mav_type(vh.custom.domain),
        autopilot: MAV_AUTOPILOT_GENERIC,
        base_mode,
        system_status: vh.system_status,
        mavlink_version,
    }
}

/// Validates and unpacks a `0xB1` vehicle [`HeartbeatMsg`] (`#0`).
pub const fn decode_vehicle_heartbeat(
    hb: HeartbeatMsg,
) -> Result<VehicleHeartbeat, CustomModeError> {
    let custom = match decode_custom_mode(hb.custom_mode) {
        Ok(cm) => cm,
        Err(err) => return Err(err),
    };
    if (hb.base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) == 0 {
        return Err(CustomModeError::MissingCustomModeFlag(hb.base_mode));
    }
    if hb.autopilot != MAV_AUTOPILOT_GENERIC {
        return Err(CustomModeError::InvalidAutopilot(hb.autopilot));
    }
    let expected = domain_to_mav_type(custom.domain);
    if hb.mav_type != expected {
        return Err(CustomModeError::MismatchedMavType {
            got: hb.mav_type,
            expected,
        });
    }
    Ok(VehicleHeartbeat {
        armed: (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0,
        base_mode: hb.base_mode,
        system_status: hb.system_status,
        mavlink_version: hb.mavlink_version,
        custom,
    })
}

/// `#0 HEARTBEAT` (`minimal.xml`, `CRC_EXTRA = 50`, `9` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HeartbeatMsg {
    pub custom_mode: u32,
    pub mav_type: u8,
    pub autopilot: u8,
    pub base_mode: u8,
    pub system_status: u8,
    pub mavlink_version: u8,
}

/// `#1 SYS_STATUS` (`common.xml`, `CRC_EXTRA = 124`, `31` base + `12` v2 extension bytes = `43` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SysStatusMsg {
    pub sensors_present: u32,
    pub sensors_enabled: u32,
    pub sensors_health: u32,
    pub load: u16,
    pub voltage_battery: u16,
    pub current_battery: i16,
    pub drop_rate_comm: u16,
    pub errors_comm: u16,
    pub errors_count1: u16,
    pub errors_count2: u16,
    pub errors_count3: u16,
    pub errors_count4: u16,
    pub battery_remaining: i8,
    pub sensors_present_extended: u32,
    pub sensors_enabled_extended: u32,
    pub sensors_health_extended: u32,
}

/// `#31 ATTITUDE_QUATERNION` (`common.xml`, `CRC_EXTRA = 246`, `32` base + `16` v2 extension bytes = `48` bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AttitudeQuaternionMsg {
    pub time_boot_ms: u32,
    pub q1: f32,
    pub q2: f32,
    pub q3: f32,
    pub q4: f32,
    pub rollspeed: f32,
    pub pitchspeed: f32,
    pub yawspeed: f32,
    pub repr_offset_q: [f32; 4],
}

/// `#32 LOCAL_POSITION_NED` (`common.xml`, `CRC_EXTRA = 185`, `28` bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalPositionNedMsg {
    pub time_boot_ms: u32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub vx: f32,
    pub vy: f32,
    pub vz: f32,
}

/// `#33 GLOBAL_POSITION_INT` (`standard.xml`/`common.xml`, `CRC_EXTRA = 104`, `28` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GlobalPositionIntMsg {
    pub time_boot_ms: u32,
    pub lat: i32,
    pub lon: i32,
    pub alt: i32,
    pub relative_alt: i32,
    pub vx: i16,
    pub vy: i16,
    pub vz: i16,
    pub hdg: u16,
}

/// `#76 COMMAND_LONG` (`common.xml`, `CRC_EXTRA = 152`, `33` bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommandLongMsg {
    pub target_system: u8,
    pub target_component: u8,
    pub command: u16,
    pub confirmation: u8,
    pub param1: f32,
    pub param2: f32,
    pub param3: f32,
    pub param4: f32,
    pub param5: f32,
    pub param6: f32,
    pub param7: f32,
}

/// `#77 COMMAND_ACK` (`common.xml`, `CRC_EXTRA = 143`, `3` base + `7` v2 extension bytes = `10` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CommandAckMsg {
    pub command: u16,
    pub result: u8,
    pub progress: u8,
    pub result_param2: i32,
    pub target_system: u8,
    pub target_component: u8,
}

/// `#84 SET_POSITION_TARGET_LOCAL_NED` (`common.xml`, `CRC_EXTRA = 143`, `53` bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SetPositionTargetLocalNedMsg {
    pub time_boot_ms: u32,
    pub target_system: u8,
    pub target_component: u8,
    pub coordinate_frame: u8,
    pub type_mask: u16,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub vx: f32,
    pub vy: f32,
    pub vz: f32,
    pub afx: f32,
    pub afy: f32,
    pub afz: f32,
    pub yaw: f32,
    pub yaw_rate: f32,
}

/// `#253 STATUSTEXT` (`common.xml`, `CRC_EXTRA = 83`, `51` base + `3` v2 extension bytes = `54` bytes).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StatusTextMsg {
    pub severity: u8,
    pub text: String,
    pub id: u16,
    pub chunk_seq: u8,
}

/// `#42 MISSION_CURRENT` (`common.xml`, `CRC_EXTRA = 28`, `2` base + `16` v2 extension bytes = `18` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MissionCurrentMsg {
    pub seq: u16,
    pub total: u16,
    pub mission_state: u8,
    pub mission_mode: u8,
    pub mission_id: u32,
    pub fence_id: u32,
    pub rally_points_id: u32,
}

/// `#43 MISSION_REQUEST_LIST` (`common.xml`, `CRC_EXTRA = 132`, `2` base + `1` v2 extension byte = `3` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MissionRequestListMsg {
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
}

/// `#44 MISSION_COUNT` (`common.xml`, `CRC_EXTRA = 221`, `4` base + `5` v2 extension bytes = `9` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MissionCountMsg {
    pub count: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
    pub opaque_id: u32,
}

/// `#45 MISSION_CLEAR_ALL` (`common.xml`, `CRC_EXTRA = 232`, `2` base + `1` v2 extension byte = `3` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MissionClearAllMsg {
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
}

/// `#46 MISSION_ITEM_REACHED` (`common.xml`, `CRC_EXTRA = 11`, `2` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MissionItemReachedMsg {
    pub seq: u16,
}

/// `#47 MISSION_ACK` (`common.xml`, `CRC_EXTRA = 153`, `3` base + `5` v2 extension bytes = `8` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MissionAckMsg {
    pub target_system: u8,
    pub target_component: u8,
    pub ack_type: u8,
    pub mission_type: u8,
    pub opaque_id: u32,
}

/// `#51 MISSION_REQUEST_INT` (`common.xml`, `CRC_EXTRA = 196`, `4` base + `1` v2 extension byte = `5` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MissionRequestIntMsg {
    pub seq: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
}

/// `#73 MISSION_ITEM_INT` (`common.xml`, `CRC_EXTRA = 38`, `37` base + `1` v2 extension byte = `38` bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MissionItemIntMsg {
    pub param1: f32,
    pub param2: f32,
    pub param3: f32,
    pub param4: f32,
    pub x: i32,
    pub y: i32,
    pub z: f32,
    pub seq: u16,
    pub command: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub frame: u8,
    pub current: u8,
    pub autocontinue: u8,
    pub mission_type: u8,
}

/// `#20 PARAM_REQUEST_READ` (`common.xml`, `CRC_EXTRA = 214`, `20` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParamRequestReadMsg {
    pub param_index: i16,
    pub target_system: u8,
    pub target_component: u8,
    pub param_id: [u8; MAX_PARAM_ID_LEN],
}

/// `#21 PARAM_REQUEST_LIST` (`common.xml`, `CRC_EXTRA = 159`, `2` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParamRequestListMsg {
    pub target_system: u8,
    pub target_component: u8,
}

/// `#22 PARAM_VALUE` (`common.xml`, `CRC_EXTRA = 220`, `25` bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParamValueMsg {
    pub param_value: f32,
    pub param_count: u16,
    pub param_index: u16,
    pub param_id: [u8; MAX_PARAM_ID_LEN],
    pub param_type: u8,
}

/// `#23 PARAM_SET` (`common.xml`, `CRC_EXTRA = 168`, `23` bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParamSetMsg {
    pub param_value: f32,
    pub target_system: u8,
    pub target_component: u8,
    pub param_id: [u8; MAX_PARAM_ID_LEN],
    pub param_type: u8,
}

/// `#148 AUTOPILOT_VERSION` (`standard.xml` included by `common.xml`, `CRC_EXTRA = 178`, `60` base + `18` v2 extension bytes = `78` bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AutopilotVersionMsg {
    pub capabilities: u64,
    pub uid: u64,
    pub flight_sw_version: u32,
    pub middleware_sw_version: u32,
    pub os_sw_version: u32,
    pub board_version: u32,
    pub vendor_id: u16,
    pub product_id: u16,
    pub flight_custom_version: [u8; 8],
    pub middleware_custom_version: [u8; 8],
    pub os_custom_version: [u8; 8],
    pub uid2: [u8; 18],
}

/// Closed 22-message `0xB1` MAVLink v2 contract payload union.
#[derive(Debug, Clone, PartialEq)]
pub enum MavlinkMessage {
    Heartbeat(HeartbeatMsg),
    SysStatus(SysStatusMsg),
    ParamRequestRead(ParamRequestReadMsg),
    ParamRequestList(ParamRequestListMsg),
    ParamValue(ParamValueMsg),
    ParamSet(ParamSetMsg),
    AttitudeQuaternion(AttitudeQuaternionMsg),
    LocalPositionNed(LocalPositionNedMsg),
    GlobalPositionInt(GlobalPositionIntMsg),
    MissionCurrent(MissionCurrentMsg),
    MissionRequestList(MissionRequestListMsg),
    MissionCount(MissionCountMsg),
    MissionClearAll(MissionClearAllMsg),
    MissionItemReached(MissionItemReachedMsg),
    MissionAck(MissionAckMsg),
    MissionRequestInt(MissionRequestIntMsg),
    MissionItemInt(MissionItemIntMsg),
    CommandLong(CommandLongMsg),
    CommandAck(CommandAckMsg),
    SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg),
    AutopilotVersion(AutopilotVersionMsg),
    StatusText(StatusTextMsg),
}

impl MavlinkMessage {
    #[must_use]
    pub const fn message_id(&self) -> u32 {
        match *self {
            Self::Heartbeat(_) => MSG_ID_HEARTBEAT,
            Self::SysStatus(_) => MSG_ID_SYS_STATUS,
            Self::ParamRequestRead(_) => MSG_ID_PARAM_REQUEST_READ,
            Self::ParamRequestList(_) => MSG_ID_PARAM_REQUEST_LIST,
            Self::ParamValue(_) => MSG_ID_PARAM_VALUE,
            Self::ParamSet(_) => MSG_ID_PARAM_SET,
            Self::AttitudeQuaternion(_) => MSG_ID_ATTITUDE_QUATERNION,
            Self::LocalPositionNed(_) => MSG_ID_LOCAL_POSITION_NED,
            Self::GlobalPositionInt(_) => MSG_ID_GLOBAL_POSITION_INT,
            Self::MissionCurrent(_) => MSG_ID_MISSION_CURRENT,
            Self::MissionRequestList(_) => MSG_ID_MISSION_REQUEST_LIST,
            Self::MissionCount(_) => MSG_ID_MISSION_COUNT,
            Self::MissionClearAll(_) => MSG_ID_MISSION_CLEAR_ALL,
            Self::MissionItemReached(_) => MSG_ID_MISSION_ITEM_REACHED,
            Self::MissionAck(_) => MSG_ID_MISSION_ACK,
            Self::MissionRequestInt(_) => MSG_ID_MISSION_REQUEST_INT,
            Self::MissionItemInt(_) => MSG_ID_MISSION_ITEM_INT,
            Self::CommandLong(_) => MSG_ID_COMMAND_LONG,
            Self::CommandAck(_) => MSG_ID_COMMAND_ACK,
            Self::SetPositionTargetLocalNed(_) => MSG_ID_SET_POSITION_TARGET_LOCAL_NED,
            Self::AutopilotVersion(_) => MSG_ID_AUTOPILOT_VERSION,
            Self::StatusText(_) => MSG_ID_STATUSTEXT,
        }
    }
}

/// Unsigned MAVLink v2 (`0xFD`) packet header + typed contract payload.
#[derive(Debug, Clone, PartialEq)]
pub struct MavlinkFrame {
    pub sequence: u8,
    pub system_id: u8,
    pub component_id: u8,
    pub message: MavlinkMessage,
}

/// The 13-byte MAVLink v2 signature trailer, as read from the wire. Only the decoder builds one,
/// so its timestamp always fits the 48 bits the signature covers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SignatureTrailer {
    link_id: u8,
    timestamp: u64,
    signature: [u8; 6],
}

impl SignatureTrailer {
    #[must_use]
    pub const fn link_id(&self) -> u8 {
        self.link_id
    }

    /// 48-bit timestamp, 10 µs units since 2015-01-01 00:00:00 UTC.
    #[must_use]
    pub const fn timestamp(&self) -> u64 {
        self.timestamp
    }

    #[must_use]
    pub const fn signature(&self) -> [u8; 6] {
        self.signature
    }
}

/// The signed part of a received frame: its trailer and the exact received bytes it covers.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SignedPart {
    trailer: SignatureTrailer,
    /// Header, payload and CRC as received; the signature covers these bytes, not a re-encoding.
    covered: Vec<u8>,
}

impl SignedPart {
    #[must_use]
    pub const fn trailer(&self) -> SignatureTrailer {
        self.trailer
    }
}

/// A decoded frame with its signature trailer, if it was signed. Not yet verified.
///
/// Only [`decode_received`] and [`MavlinkStreamParser::push_received`] build one, and both halves
/// are read-only, so the message the adapter acts on is always the one decoded from the bytes
/// the signature covers:
///
/// ```
/// # let wire = bbnav::encode_frame(&bbnav::MavlinkFrame {
/// #     sequence: 0, system_id: 255, component_id: 190,
/// #     message: bbnav::MavlinkMessage::Heartbeat(bbnav::mavlink::HeartbeatMsg {
/// #         custom_mode: 0, mav_type: 6, autopilot: 8, base_mode: 0, system_status: 4,
/// #         mavlink_version: 3 }) }).unwrap();
/// let rx = bbnav::decode_received(&wire).unwrap();
/// assert_eq!(rx.frame().system_id, 255);
/// assert!(rx.signed().is_none());
/// ```
///
/// Neither half can be replaced:
///
/// ```compile_fail
/// # let wire = bbnav::encode_frame(&bbnav::MavlinkFrame {
/// #     sequence: 0, system_id: 255, component_id: 190,
/// #     message: bbnav::MavlinkMessage::Heartbeat(bbnav::mavlink::HeartbeatMsg {
/// #         custom_mode: 0, mav_type: 6, autopilot: 8, base_mode: 0, system_status: 4,
/// #         mavlink_version: 3 }) }).unwrap();
/// let mut rx = bbnav::decode_received(&wire).unwrap();
/// rx.frame.system_id = 1;
/// ```
///
/// ```compile_fail
/// # let wire = bbnav::encode_frame(&bbnav::MavlinkFrame {
/// #     sequence: 0, system_id: 255, component_id: 190,
/// #     message: bbnav::MavlinkMessage::Heartbeat(bbnav::mavlink::HeartbeatMsg {
/// #         custom_mode: 0, mav_type: 6, autopilot: 8, base_mode: 0, system_status: 4,
/// #         mavlink_version: 3 }) }).unwrap();
/// let mut rx = bbnav::decode_received(&wire).unwrap();
/// rx.signed = None;
/// ```
///
/// ```compile_fail
/// # let wire = bbnav::encode_frame(&bbnav::MavlinkFrame {
/// #     sequence: 0, system_id: 255, component_id: 190,
/// #     message: bbnav::MavlinkMessage::Heartbeat(bbnav::mavlink::HeartbeatMsg {
/// #         custom_mode: 0, mav_type: 6, autopilot: 8, base_mode: 0, system_status: 4,
/// #         mavlink_version: 3 }) }).unwrap();
/// let rx = bbnav::decode_received(&wire).unwrap();
/// let mut trailer = rx.signed().unwrap().trailer();
/// trailer.timestamp = u64::MAX;
/// ```
#[derive(Debug, Clone, PartialEq)]
pub struct ReceivedFrame {
    frame: MavlinkFrame,
    signed: Option<SignedPart>,
}

impl ReceivedFrame {
    #[must_use]
    pub const fn frame(&self) -> &MavlinkFrame {
        &self.frame
    }

    #[must_use]
    pub const fn signed(&self) -> Option<&SignedPart> {
        self.signed.as_ref()
    }
}

/// Errors produced when encoding or decoding MAVLink v2 (`0xFD`) frames.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MavlinkError {
    EmptyFrame,
    NonV2Magic(u8),
    TruncatedFrame {
        len: usize,
        expected: usize,
    },
    TrailingBytes {
        extra: usize,
    },
    UnsupportedIncompatFlags(u8),
    InvalidEndpointIds {
        system_id: u8,
        component_id: u8,
    },
    EmptyPayload {
        message_id: u32,
    },
    PayloadTooLong {
        message_id: u32,
        len: usize,
        max: usize,
    },
    BadChecksum {
        message_id: u32,
        expected: u16,
        got: u16,
    },
    UnsupportedMessageId(u32),
    SysStatusLoadOutOfRange(u16),
    StatusTextTooLong(usize),
    StatusTextEmbeddedNul,
    StatusTextInvalidUtf8,
    BatchTooLarge {
        len: usize,
        max: usize,
    },
    /// [`EdgeIngress::NetworkSigned`] needs a key: use [`MavlinkEdgeAdapter::new_signed`].
    SigningKeyRequired,
    /// No outbound signing timestamp above the last one fits in 48 bits.
    SigningTimestampExhausted,
}

impl fmt::Display for MavlinkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::EmptyFrame => write!(f, "empty MAVLink frame"),
            Self::NonV2Magic(b) => write!(f, "non-MAVLink-v2 start byte 0x{b:02X} != 0xFD"),
            Self::TruncatedFrame { len, expected } => {
                write!(f, "truncated MAVLink v2 frame: len {len} < {expected}")
            }
            Self::TrailingBytes { extra } => {
                write!(
                    f,
                    "{extra} unexpected trailing byte(s) after MAVLink v2 frame"
                )
            }
            Self::UnsupportedIncompatFlags(flags) => {
                write!(f, "unsupported MAVLink v2 incompat_flags 0x{flags:02X}")
            }
            Self::InvalidEndpointIds {
                system_id,
                component_id,
            } => write!(
                f,
                "invalid MAVLink sender IDs sysid={system_id} compid={component_id} (must be 1..=255)"
            ),
            Self::EmptyPayload { message_id } => {
                write!(f, "empty v2 payload for non-empty message #{message_id}")
            }
            Self::PayloadTooLong {
                message_id,
                len,
                max,
            } => write!(
                f,
                "message #{message_id} payload length {len} exceeds schema max {max}"
            ),
            Self::BadChecksum {
                message_id,
                expected,
                got,
            } => write!(
                f,
                "X.25 CRC mismatch on message #{message_id}: expected 0x{expected:04X}, got 0x{got:04X}"
            ),
            Self::UnsupportedMessageId(id) => {
                write!(
                    f,
                    "unsupported MAVLink message #{id} outside 22-message 0xB1 contract"
                )
            }
            Self::SysStatusLoadOutOfRange(load) => {
                write!(
                    f,
                    "SYS_STATUS.load {load} exceeds common.xml [0, {MAX_SYS_STATUS_LOAD_DPERCENT}] d% range"
                )
            }
            Self::StatusTextTooLong(len) => {
                write!(
                    f,
                    "STATUSTEXT length {len} exceeds {MAX_STATUSTEXT_LEN} bytes"
                )
            }
            Self::StatusTextEmbeddedNul => write!(f, "STATUSTEXT must not contain embedded NUL"),
            Self::StatusTextInvalidUtf8 => write!(f, "STATUSTEXT contains invalid UTF-8"),
            Self::BatchTooLarge { len, max } => {
                write!(
                    f,
                    "MAVLink stream batch of {len} bytes exceeds {max}-byte limit"
                )
            }
            Self::SigningKeyRequired => write!(
                f,
                "EdgeIngress::NetworkSigned requires a signing key (MavlinkEdgeAdapter::new_signed)"
            ),
            Self::SigningTimestampExhausted => write!(
                f,
                "no MAVLink signing timestamp above the last one fits in 48 bits; frame not sent"
            ),
        }
    }
}

impl std::error::Error for MavlinkError {}

/// Computes ITU-T X.25 / `CRC-16/MCRF4XX` over `header_and_payload` (`bytes[1..10+len]`) plus
/// `crc_extra` (`init = 0xFFFF`).
#[must_use]
pub fn crc16_mcrf4xx(header_and_payload: &[u8], crc_extra: u8) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in header_and_payload {
        crc = crc16_accumulate(b, crc);
    }
    crc16_accumulate(crc_extra, crc)
}

#[inline]
const fn crc16_accumulate(b: u8, crc: u16) -> u16 {
    let mut tmp = b ^ (crc as u8);
    tmp ^= tmp << 4;
    let tmp16 = tmp as u16;
    (crc >> 8) ^ (tmp16 << 8) ^ (tmp16 << 3) ^ (tmp16 >> 4)
}

const fn message_spec(msg_id: u32) -> Option<(u8, usize)> {
    match msg_id {
        MSG_ID_HEARTBEAT => Some((CRC_EXTRA_HEARTBEAT, 9)),
        MSG_ID_SYS_STATUS => Some((CRC_EXTRA_SYS_STATUS, 43)),
        MSG_ID_PARAM_REQUEST_READ => Some((CRC_EXTRA_PARAM_REQUEST_READ, 20)),
        MSG_ID_PARAM_REQUEST_LIST => Some((CRC_EXTRA_PARAM_REQUEST_LIST, 2)),
        MSG_ID_PARAM_VALUE => Some((CRC_EXTRA_PARAM_VALUE, 25)),
        MSG_ID_PARAM_SET => Some((CRC_EXTRA_PARAM_SET, 23)),
        MSG_ID_ATTITUDE_QUATERNION => Some((CRC_EXTRA_ATTITUDE_QUATERNION, 48)),
        MSG_ID_LOCAL_POSITION_NED => Some((CRC_EXTRA_LOCAL_POSITION_NED, 28)),
        MSG_ID_GLOBAL_POSITION_INT => Some((CRC_EXTRA_GLOBAL_POSITION_INT, 28)),
        MSG_ID_MISSION_CURRENT => Some((CRC_EXTRA_MISSION_CURRENT, 18)),
        MSG_ID_MISSION_REQUEST_LIST => Some((CRC_EXTRA_MISSION_REQUEST_LIST, 3)),
        MSG_ID_MISSION_COUNT => Some((CRC_EXTRA_MISSION_COUNT, 9)),
        MSG_ID_MISSION_CLEAR_ALL => Some((CRC_EXTRA_MISSION_CLEAR_ALL, 3)),
        MSG_ID_MISSION_ITEM_REACHED => Some((CRC_EXTRA_MISSION_ITEM_REACHED, 2)),
        MSG_ID_MISSION_ACK => Some((CRC_EXTRA_MISSION_ACK, 8)),
        MSG_ID_MISSION_REQUEST_INT => Some((CRC_EXTRA_MISSION_REQUEST_INT, 5)),
        MSG_ID_MISSION_ITEM_INT => Some((CRC_EXTRA_MISSION_ITEM_INT, 38)),
        MSG_ID_COMMAND_LONG => Some((CRC_EXTRA_COMMAND_LONG, 33)),
        MSG_ID_COMMAND_ACK => Some((CRC_EXTRA_COMMAND_ACK, 10)),
        MSG_ID_SET_POSITION_TARGET_LOCAL_NED => Some((CRC_EXTRA_SET_POSITION_TARGET_LOCAL_NED, 53)),
        MSG_ID_AUTOPILOT_VERSION => Some((CRC_EXTRA_AUTOPILOT_VERSION, 78)),
        MSG_ID_STATUSTEXT => Some((CRC_EXTRA_STATUSTEXT, 54)),
        _ => None,
    }
}

#[inline]
fn trim_v2_payload(full: &[u8]) -> &[u8] {
    let len = full.iter().rposition(|&b| b != 0).map_or(1, |idx| idx + 1);
    &full[..len]
}

/// Encodes [`MavlinkFrame`] into a zero-trimmed unsigned MAVLink v2 (`0xFD`) packet.
pub fn encode_frame(frame: &MavlinkFrame) -> Result<Vec<u8>, MavlinkError> {
    encode_frame_with(frame, None)
}

/// Encodes `frame` signed with `key`, `link_id` and the 48-bit `timestamp`.
pub(crate) fn encode_signed_frame(
    frame: &MavlinkFrame,
    key: &MavlinkSigningKey,
    link_id: u8,
    timestamp: u64,
) -> Result<Vec<u8>, MavlinkError> {
    encode_frame_with(frame, Some((key, link_id, timestamp)))
}

fn encode_frame_with(
    frame: &MavlinkFrame,
    signing: Option<(&MavlinkSigningKey, u8, u64)>,
) -> Result<Vec<u8>, MavlinkError> {
    if frame.system_id == 0 || frame.component_id == 0 {
        return Err(MavlinkError::InvalidEndpointIds {
            system_id: frame.system_id,
            component_id: frame.component_id,
        });
    }

    let mut full_payload = [0u8; MAX_CONTRACT_PAYLOAD_LEN];
    let (msg_id, crc_extra, full_len) = match &frame.message {
        MavlinkMessage::Heartbeat(m) => {
            full_payload[0..4].copy_from_slice(&m.custom_mode.to_le_bytes());
            full_payload[4] = m.mav_type;
            full_payload[5] = m.autopilot;
            full_payload[6] = m.base_mode;
            full_payload[7] = m.system_status;
            full_payload[8] = m.mavlink_version;
            (MSG_ID_HEARTBEAT, CRC_EXTRA_HEARTBEAT, 9)
        }
        MavlinkMessage::SysStatus(m) => {
            if m.load > MAX_SYS_STATUS_LOAD_DPERCENT {
                return Err(MavlinkError::SysStatusLoadOutOfRange(m.load));
            }
            full_payload[0..4].copy_from_slice(&m.sensors_present.to_le_bytes());
            full_payload[4..8].copy_from_slice(&m.sensors_enabled.to_le_bytes());
            full_payload[8..12].copy_from_slice(&m.sensors_health.to_le_bytes());
            full_payload[12..14].copy_from_slice(&m.load.to_le_bytes());
            full_payload[14..16].copy_from_slice(&m.voltage_battery.to_le_bytes());
            full_payload[16..18].copy_from_slice(&m.current_battery.to_le_bytes());
            full_payload[18..20].copy_from_slice(&m.drop_rate_comm.to_le_bytes());
            full_payload[20..22].copy_from_slice(&m.errors_comm.to_le_bytes());
            full_payload[22..24].copy_from_slice(&m.errors_count1.to_le_bytes());
            full_payload[24..26].copy_from_slice(&m.errors_count2.to_le_bytes());
            full_payload[26..28].copy_from_slice(&m.errors_count3.to_le_bytes());
            full_payload[28..30].copy_from_slice(&m.errors_count4.to_le_bytes());
            full_payload[30] = m.battery_remaining as u8;
            full_payload[31..35].copy_from_slice(&m.sensors_present_extended.to_le_bytes());
            full_payload[35..39].copy_from_slice(&m.sensors_enabled_extended.to_le_bytes());
            full_payload[39..43].copy_from_slice(&m.sensors_health_extended.to_le_bytes());
            (MSG_ID_SYS_STATUS, CRC_EXTRA_SYS_STATUS, 43)
        }
        MavlinkMessage::ParamRequestRead(m) => {
            full_payload[0..2].copy_from_slice(&m.param_index.to_le_bytes());
            full_payload[2] = m.target_system;
            full_payload[3] = m.target_component;
            full_payload[4..20].copy_from_slice(&m.param_id);
            (MSG_ID_PARAM_REQUEST_READ, CRC_EXTRA_PARAM_REQUEST_READ, 20)
        }
        MavlinkMessage::ParamRequestList(m) => {
            full_payload[0] = m.target_system;
            full_payload[1] = m.target_component;
            (MSG_ID_PARAM_REQUEST_LIST, CRC_EXTRA_PARAM_REQUEST_LIST, 2)
        }
        MavlinkMessage::ParamValue(m) => {
            full_payload[0..4].copy_from_slice(&m.param_value.to_le_bytes());
            full_payload[4..6].copy_from_slice(&m.param_count.to_le_bytes());
            full_payload[6..8].copy_from_slice(&m.param_index.to_le_bytes());
            full_payload[8..24].copy_from_slice(&m.param_id);
            full_payload[24] = m.param_type;
            (MSG_ID_PARAM_VALUE, CRC_EXTRA_PARAM_VALUE, 25)
        }
        MavlinkMessage::ParamSet(m) => {
            full_payload[0..4].copy_from_slice(&m.param_value.to_le_bytes());
            full_payload[4] = m.target_system;
            full_payload[5] = m.target_component;
            full_payload[6..22].copy_from_slice(&m.param_id);
            full_payload[22] = m.param_type;
            (MSG_ID_PARAM_SET, CRC_EXTRA_PARAM_SET, 23)
        }
        MavlinkMessage::AttitudeQuaternion(m) => {
            full_payload[0..4].copy_from_slice(&m.time_boot_ms.to_le_bytes());
            full_payload[4..8].copy_from_slice(&m.q1.to_le_bytes());
            full_payload[8..12].copy_from_slice(&m.q2.to_le_bytes());
            full_payload[12..16].copy_from_slice(&m.q3.to_le_bytes());
            full_payload[16..20].copy_from_slice(&m.q4.to_le_bytes());
            full_payload[20..24].copy_from_slice(&m.rollspeed.to_le_bytes());
            full_payload[24..28].copy_from_slice(&m.pitchspeed.to_le_bytes());
            full_payload[28..32].copy_from_slice(&m.yawspeed.to_le_bytes());
            for (slot, val) in full_payload[32..48]
                .as_chunks_mut::<4>()
                .0
                .iter_mut()
                .zip(&m.repr_offset_q)
            {
                *slot = val.to_le_bytes();
            }
            (
                MSG_ID_ATTITUDE_QUATERNION,
                CRC_EXTRA_ATTITUDE_QUATERNION,
                48,
            )
        }
        MavlinkMessage::LocalPositionNed(m) => {
            full_payload[0..4].copy_from_slice(&m.time_boot_ms.to_le_bytes());
            full_payload[4..8].copy_from_slice(&m.x.to_le_bytes());
            full_payload[8..12].copy_from_slice(&m.y.to_le_bytes());
            full_payload[12..16].copy_from_slice(&m.z.to_le_bytes());
            full_payload[16..20].copy_from_slice(&m.vx.to_le_bytes());
            full_payload[20..24].copy_from_slice(&m.vy.to_le_bytes());
            full_payload[24..28].copy_from_slice(&m.vz.to_le_bytes());
            (MSG_ID_LOCAL_POSITION_NED, CRC_EXTRA_LOCAL_POSITION_NED, 28)
        }
        MavlinkMessage::GlobalPositionInt(m) => {
            full_payload[0..4].copy_from_slice(&m.time_boot_ms.to_le_bytes());
            full_payload[4..8].copy_from_slice(&m.lat.to_le_bytes());
            full_payload[8..12].copy_from_slice(&m.lon.to_le_bytes());
            full_payload[12..16].copy_from_slice(&m.alt.to_le_bytes());
            full_payload[16..20].copy_from_slice(&m.relative_alt.to_le_bytes());
            full_payload[20..22].copy_from_slice(&m.vx.to_le_bytes());
            full_payload[22..24].copy_from_slice(&m.vy.to_le_bytes());
            full_payload[24..26].copy_from_slice(&m.vz.to_le_bytes());
            full_payload[26..28].copy_from_slice(&m.hdg.to_le_bytes());
            (
                MSG_ID_GLOBAL_POSITION_INT,
                CRC_EXTRA_GLOBAL_POSITION_INT,
                28,
            )
        }
        MavlinkMessage::MissionCurrent(m) => {
            full_payload[0..2].copy_from_slice(&m.seq.to_le_bytes());
            full_payload[2..4].copy_from_slice(&m.total.to_le_bytes());
            full_payload[4] = m.mission_state;
            full_payload[5] = m.mission_mode;
            full_payload[6..10].copy_from_slice(&m.mission_id.to_le_bytes());
            full_payload[10..14].copy_from_slice(&m.fence_id.to_le_bytes());
            full_payload[14..18].copy_from_slice(&m.rally_points_id.to_le_bytes());
            (MSG_ID_MISSION_CURRENT, CRC_EXTRA_MISSION_CURRENT, 18)
        }
        MavlinkMessage::MissionRequestList(m) => {
            full_payload[0] = m.target_system;
            full_payload[1] = m.target_component;
            full_payload[2] = m.mission_type;
            (
                MSG_ID_MISSION_REQUEST_LIST,
                CRC_EXTRA_MISSION_REQUEST_LIST,
                3,
            )
        }
        MavlinkMessage::MissionCount(m) => {
            full_payload[0..2].copy_from_slice(&m.count.to_le_bytes());
            full_payload[2] = m.target_system;
            full_payload[3] = m.target_component;
            full_payload[4] = m.mission_type;
            full_payload[5..9].copy_from_slice(&m.opaque_id.to_le_bytes());
            (MSG_ID_MISSION_COUNT, CRC_EXTRA_MISSION_COUNT, 9)
        }
        MavlinkMessage::MissionClearAll(m) => {
            full_payload[0] = m.target_system;
            full_payload[1] = m.target_component;
            full_payload[2] = m.mission_type;
            (MSG_ID_MISSION_CLEAR_ALL, CRC_EXTRA_MISSION_CLEAR_ALL, 3)
        }
        MavlinkMessage::MissionItemReached(m) => {
            full_payload[0..2].copy_from_slice(&m.seq.to_le_bytes());
            (
                MSG_ID_MISSION_ITEM_REACHED,
                CRC_EXTRA_MISSION_ITEM_REACHED,
                2,
            )
        }
        MavlinkMessage::MissionAck(m) => {
            full_payload[0] = m.target_system;
            full_payload[1] = m.target_component;
            full_payload[2] = m.ack_type;
            full_payload[3] = m.mission_type;
            full_payload[4..8].copy_from_slice(&m.opaque_id.to_le_bytes());
            (MSG_ID_MISSION_ACK, CRC_EXTRA_MISSION_ACK, 8)
        }
        MavlinkMessage::MissionRequestInt(m) => {
            full_payload[0..2].copy_from_slice(&m.seq.to_le_bytes());
            full_payload[2] = m.target_system;
            full_payload[3] = m.target_component;
            full_payload[4] = m.mission_type;
            (MSG_ID_MISSION_REQUEST_INT, CRC_EXTRA_MISSION_REQUEST_INT, 5)
        }
        MavlinkMessage::MissionItemInt(m) => {
            full_payload[0..4].copy_from_slice(&m.param1.to_le_bytes());
            full_payload[4..8].copy_from_slice(&m.param2.to_le_bytes());
            full_payload[8..12].copy_from_slice(&m.param3.to_le_bytes());
            full_payload[12..16].copy_from_slice(&m.param4.to_le_bytes());
            full_payload[16..20].copy_from_slice(&m.x.to_le_bytes());
            full_payload[20..24].copy_from_slice(&m.y.to_le_bytes());
            full_payload[24..28].copy_from_slice(&m.z.to_le_bytes());
            full_payload[28..30].copy_from_slice(&m.seq.to_le_bytes());
            full_payload[30..32].copy_from_slice(&m.command.to_le_bytes());
            full_payload[32] = m.target_system;
            full_payload[33] = m.target_component;
            full_payload[34] = m.frame;
            full_payload[35] = m.current;
            full_payload[36] = m.autocontinue;
            full_payload[37] = m.mission_type;
            (MSG_ID_MISSION_ITEM_INT, CRC_EXTRA_MISSION_ITEM_INT, 38)
        }
        MavlinkMessage::CommandLong(m) => {
            full_payload[0..4].copy_from_slice(&m.param1.to_le_bytes());
            full_payload[4..8].copy_from_slice(&m.param2.to_le_bytes());
            full_payload[8..12].copy_from_slice(&m.param3.to_le_bytes());
            full_payload[12..16].copy_from_slice(&m.param4.to_le_bytes());
            full_payload[16..20].copy_from_slice(&m.param5.to_le_bytes());
            full_payload[20..24].copy_from_slice(&m.param6.to_le_bytes());
            full_payload[24..28].copy_from_slice(&m.param7.to_le_bytes());
            full_payload[28..30].copy_from_slice(&m.command.to_le_bytes());
            full_payload[30] = m.target_system;
            full_payload[31] = m.target_component;
            full_payload[32] = m.confirmation;
            (MSG_ID_COMMAND_LONG, CRC_EXTRA_COMMAND_LONG, 33)
        }
        MavlinkMessage::CommandAck(m) => {
            full_payload[0..2].copy_from_slice(&m.command.to_le_bytes());
            full_payload[2] = m.result;
            full_payload[3] = m.progress;
            full_payload[4..8].copy_from_slice(&m.result_param2.to_le_bytes());
            full_payload[8] = m.target_system;
            full_payload[9] = m.target_component;
            (MSG_ID_COMMAND_ACK, CRC_EXTRA_COMMAND_ACK, 10)
        }
        MavlinkMessage::SetPositionTargetLocalNed(m) => {
            full_payload[0..4].copy_from_slice(&m.time_boot_ms.to_le_bytes());
            full_payload[4..8].copy_from_slice(&m.x.to_le_bytes());
            full_payload[8..12].copy_from_slice(&m.y.to_le_bytes());
            full_payload[12..16].copy_from_slice(&m.z.to_le_bytes());
            full_payload[16..20].copy_from_slice(&m.vx.to_le_bytes());
            full_payload[20..24].copy_from_slice(&m.vy.to_le_bytes());
            full_payload[24..28].copy_from_slice(&m.vz.to_le_bytes());
            full_payload[28..32].copy_from_slice(&m.afx.to_le_bytes());
            full_payload[32..36].copy_from_slice(&m.afy.to_le_bytes());
            full_payload[36..40].copy_from_slice(&m.afz.to_le_bytes());
            full_payload[40..44].copy_from_slice(&m.yaw.to_le_bytes());
            full_payload[44..48].copy_from_slice(&m.yaw_rate.to_le_bytes());
            full_payload[48..50].copy_from_slice(&m.type_mask.to_le_bytes());
            full_payload[50] = m.target_system;
            full_payload[51] = m.target_component;
            full_payload[52] = m.coordinate_frame;
            (
                MSG_ID_SET_POSITION_TARGET_LOCAL_NED,
                CRC_EXTRA_SET_POSITION_TARGET_LOCAL_NED,
                53,
            )
        }
        MavlinkMessage::AutopilotVersion(m) => {
            full_payload[0..8].copy_from_slice(&m.capabilities.to_le_bytes());
            full_payload[8..16].copy_from_slice(&m.uid.to_le_bytes());
            full_payload[16..20].copy_from_slice(&m.flight_sw_version.to_le_bytes());
            full_payload[20..24].copy_from_slice(&m.middleware_sw_version.to_le_bytes());
            full_payload[24..28].copy_from_slice(&m.os_sw_version.to_le_bytes());
            full_payload[28..32].copy_from_slice(&m.board_version.to_le_bytes());
            full_payload[32..34].copy_from_slice(&m.vendor_id.to_le_bytes());
            full_payload[34..36].copy_from_slice(&m.product_id.to_le_bytes());
            full_payload[36..44].copy_from_slice(&m.flight_custom_version);
            full_payload[44..52].copy_from_slice(&m.middleware_custom_version);
            full_payload[52..60].copy_from_slice(&m.os_custom_version);
            full_payload[60..78].copy_from_slice(&m.uid2);
            (MSG_ID_AUTOPILOT_VERSION, CRC_EXTRA_AUTOPILOT_VERSION, 78)
        }
        MavlinkMessage::StatusText(m) => {
            let bytes = m.text.as_bytes();
            if bytes.len() > MAX_STATUSTEXT_LEN {
                return Err(MavlinkError::StatusTextTooLong(bytes.len()));
            }
            if bytes.contains(&0) {
                return Err(MavlinkError::StatusTextEmbeddedNul);
            }
            full_payload[0] = m.severity;
            full_payload[1..1 + bytes.len()].copy_from_slice(bytes);
            full_payload[51..53].copy_from_slice(&m.id.to_le_bytes());
            full_payload[53] = m.chunk_seq;
            (MSG_ID_STATUSTEXT, CRC_EXTRA_STATUSTEXT, 54)
        }
    };

    let trimmed = trim_v2_payload(&full_payload[..full_len]);
    let msg_id_le = msg_id.to_le_bytes();
    let mut out =
        Vec::with_capacity(MAVLINK_V2_HEADER_LEN + trimmed.len() + 2 + MAVLINK_SIGNATURE_LEN);
    out.push(MAVLINK_V2_MAGIC);
    out.push(trimmed.len() as u8);
    out.push(if signing.is_some() {
        MAVLINK_IFLAG_SIGNED
    } else {
        0
    }); // incompat_flags
    out.push(0); // compat_flags
    out.push(frame.sequence);
    out.push(frame.system_id);
    out.push(frame.component_id);
    out.extend_from_slice(&msg_id_le[..3]);
    out.extend_from_slice(trimmed);
    let crc = crc16_mcrf4xx(&out[1..], crc_extra);
    out.extend_from_slice(&crc.to_le_bytes());
    if let Some((key, link_id, timestamp)) = signing {
        if timestamp > SIGNING_TIMESTAMP_MAX {
            return Err(MavlinkError::SigningTimestampExhausted);
        }
        let signature = signature48(key, &out, link_id, timestamp);
        out.push(link_id);
        out.extend_from_slice(&timestamp.to_le_bytes()[..6]);
        out.extend_from_slice(&signature);
    }
    Ok(out)
}

/// First 48 bits of `SHA-256(key || covered || link_id || timestamp[48-bit LE])`.
fn signature48(key: &MavlinkSigningKey, covered: &[u8], link_id: u8, timestamp: u64) -> [u8; 6] {
    let mut hasher = Sha256::new();
    hasher.update(key.0);
    hasher.update(covered);
    hasher.update([link_id]);
    hasher.update(&timestamp.to_le_bytes()[..6]);
    let digest = hasher.finalize();
    let mut out = [0u8; 6];
    out.copy_from_slice(&digest[..6]);
    out
}

/// Whether `part` carries a correct signature under `key` (equal-time comparison).
pub(crate) fn signature_verifies(key: &MavlinkSigningKey, part: &SignedPart) -> bool {
    let t = &part.trailer;
    let expected = signature48(key, &part.covered, t.link_id, t.timestamp);
    expected
        .iter()
        .zip(t.signature)
        .fold(0u8, |acc, (a, b)| acc | (a ^ b))
        == 0
}

fn validate_v2_header(hdr: &[u8]) -> Result<(u8, usize, u32), MavlinkError> {
    let payload_len = hdr[1] as usize;
    let system_id = hdr[5];
    let component_id = hdr[6];
    if system_id == 0 || component_id == 0 {
        return Err(MavlinkError::InvalidEndpointIds {
            system_id,
            component_id,
        });
    }
    let msg_id = u32::from_le_bytes([hdr[7], hdr[8], hdr[9], 0]);
    let Some((crc_extra, max_payload_len)) = message_spec(msg_id) else {
        return Err(MavlinkError::UnsupportedMessageId(msg_id));
    };
    if payload_len == 0 {
        return Err(MavlinkError::EmptyPayload { message_id: msg_id });
    }
    if payload_len > max_payload_len {
        return Err(MavlinkError::PayloadTooLong {
            message_id: msg_id,
            len: payload_len,
            max: max_payload_len,
        });
    }
    Ok((crc_extra, payload_len, msg_id))
}

/// Decodes a single exact-length unsigned MAVLink v2 (`0xFD`) packet from `bytes`.
///
/// A signed packet is refused with `UnsupportedIncompatFlags(MAVLINK_IFLAG_SIGNED)` so a caller
/// of this unsigned API can never treat it as trusted; use [`decode_received`] for signed input.
pub fn decode_frame(bytes: &[u8]) -> Result<MavlinkFrame, MavlinkError> {
    let rx = decode_received(bytes)?;
    if rx.signed.is_some() {
        return Err(MavlinkError::UnsupportedIncompatFlags(MAVLINK_IFLAG_SIGNED));
    }
    Ok(rx.frame)
}

/// Decodes a single exact-length MAVLink v2 packet, unsigned or signed (`MAVLINK_IFLAG_SIGNED`).
///
/// The signature is parsed, not verified; [`MavlinkEdgeAdapter::handle_inbound_received`]
/// verifies it.
pub fn decode_received(bytes: &[u8]) -> Result<ReceivedFrame, MavlinkError> {
    if bytes.is_empty() {
        return Err(MavlinkError::EmptyFrame);
    }
    if bytes[0] != MAVLINK_V2_MAGIC {
        return Err(MavlinkError::NonV2Magic(bytes[0]));
    }
    if bytes.len() < MAVLINK_V2_MIN_FRAME_LEN {
        return Err(MavlinkError::TruncatedFrame {
            len: bytes.len(),
            expected: MAVLINK_V2_MIN_FRAME_LEN,
        });
    }
    let raw_payload_len = bytes[1] as usize;
    let incompat_flags = bytes[2];
    if incompat_flags & !MAVLINK_IFLAG_SIGNED != 0 {
        return Err(MavlinkError::UnsupportedIncompatFlags(incompat_flags));
    }
    let signed = incompat_flags == MAVLINK_IFLAG_SIGNED;
    let crc_end = MAVLINK_V2_HEADER_LEN + raw_payload_len + 2;
    let expected_frame_len = crc_end + if signed { MAVLINK_SIGNATURE_LEN } else { 0 };
    if bytes.len() < expected_frame_len {
        return Err(MavlinkError::TruncatedFrame {
            len: bytes.len(),
            expected: expected_frame_len,
        });
    }
    if bytes.len() > expected_frame_len {
        return Err(MavlinkError::TrailingBytes {
            extra: bytes.len() - expected_frame_len,
        });
    }

    let (crc_extra, payload_len, msg_id) = validate_v2_header(&bytes[..MAVLINK_V2_HEADER_LEN])?;
    let wire_crc = u16::from_le_bytes([
        bytes[MAVLINK_V2_HEADER_LEN + payload_len],
        bytes[MAVLINK_V2_HEADER_LEN + payload_len + 1],
    ]);
    let calc_crc = crc16_mcrf4xx(&bytes[1..MAVLINK_V2_HEADER_LEN + payload_len], crc_extra);
    if wire_crc != calc_crc {
        return Err(MavlinkError::BadChecksum {
            message_id: msg_id,
            expected: calc_crc,
            got: wire_crc,
        });
    }

    let mut padded = [0u8; MAX_CONTRACT_PAYLOAD_LEN];
    padded[..payload_len]
        .copy_from_slice(&bytes[MAVLINK_V2_HEADER_LEN..MAVLINK_V2_HEADER_LEN + payload_len]);
    let message = decode_padded_payload(msg_id, &padded)?;
    let signed = signed.then(|| {
        let t = &bytes[crc_end..];
        let mut ts = [0u8; 8];
        ts[..6].copy_from_slice(&t[1..7]);
        let mut signature = [0u8; 6];
        signature.copy_from_slice(&t[7..13]);
        SignedPart {
            trailer: SignatureTrailer {
                link_id: t[0],
                timestamp: u64::from_le_bytes(ts),
                signature,
            },
            covered: bytes[..crc_end].to_vec(),
        }
    });
    Ok(ReceivedFrame {
        frame: MavlinkFrame {
            sequence: bytes[4],
            system_id: bytes[5],
            component_id: bytes[6],
            message,
        },
        signed,
    })
}

fn read_u16(buf: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([buf[off], buf[off + 1]])
}

fn read_i16(buf: &[u8], off: usize) -> i16 {
    i16::from_le_bytes([buf[off], buf[off + 1]])
}

fn read_u32(buf: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

fn read_i32(buf: &[u8], off: usize) -> i32 {
    i32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

fn read_u64(buf: &[u8], off: usize) -> u64 {
    u64::from_le_bytes([
        buf[off],
        buf[off + 1],
        buf[off + 2],
        buf[off + 3],
        buf[off + 4],
        buf[off + 5],
        buf[off + 6],
        buf[off + 7],
    ])
}

fn read_f32(buf: &[u8], off: usize) -> f32 {
    f32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

fn read_bytes<const N: usize>(buf: &[u8], off: usize) -> [u8; N] {
    let mut out = [0u8; N];
    out.copy_from_slice(&buf[off..off + N]);
    out
}

fn decode_padded_payload(
    msg_id: u32,
    p: &[u8; MAX_CONTRACT_PAYLOAD_LEN],
) -> Result<MavlinkMessage, MavlinkError> {
    match msg_id {
        MSG_ID_HEARTBEAT => Ok(MavlinkMessage::Heartbeat(HeartbeatMsg {
            custom_mode: read_u32(p, 0),
            mav_type: p[4],
            autopilot: p[5],
            base_mode: p[6],
            system_status: p[7],
            mavlink_version: p[8],
        })),
        MSG_ID_SYS_STATUS => {
            let load = read_u16(p, 12);
            if load > MAX_SYS_STATUS_LOAD_DPERCENT {
                return Err(MavlinkError::SysStatusLoadOutOfRange(load));
            }
            Ok(MavlinkMessage::SysStatus(SysStatusMsg {
                sensors_present: read_u32(p, 0),
                sensors_enabled: read_u32(p, 4),
                sensors_health: read_u32(p, 8),
                load,
                voltage_battery: read_u16(p, 14),
                current_battery: read_i16(p, 16),
                drop_rate_comm: read_u16(p, 18),
                errors_comm: read_u16(p, 20),
                errors_count1: read_u16(p, 22),
                errors_count2: read_u16(p, 24),
                errors_count3: read_u16(p, 26),
                errors_count4: read_u16(p, 28),
                battery_remaining: p[30] as i8,
                sensors_present_extended: read_u32(p, 31),
                sensors_enabled_extended: read_u32(p, 35),
                sensors_health_extended: read_u32(p, 39),
            }))
        }
        MSG_ID_PARAM_REQUEST_READ => Ok(MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
            param_index: read_i16(p, 0),
            target_system: p[2],
            target_component: p[3],
            param_id: read_bytes(p, 4),
        })),
        MSG_ID_PARAM_REQUEST_LIST => Ok(MavlinkMessage::ParamRequestList(ParamRequestListMsg {
            target_system: p[0],
            target_component: p[1],
        })),
        MSG_ID_PARAM_VALUE => Ok(MavlinkMessage::ParamValue(ParamValueMsg {
            param_value: read_f32(p, 0),
            param_count: read_u16(p, 4),
            param_index: read_u16(p, 6),
            param_id: read_bytes(p, 8),
            param_type: p[24],
        })),
        MSG_ID_PARAM_SET => Ok(MavlinkMessage::ParamSet(ParamSetMsg {
            param_value: read_f32(p, 0),
            target_system: p[4],
            target_component: p[5],
            param_id: read_bytes(p, 6),
            param_type: p[22],
        })),
        MSG_ID_ATTITUDE_QUATERNION => {
            Ok(MavlinkMessage::AttitudeQuaternion(AttitudeQuaternionMsg {
                time_boot_ms: read_u32(p, 0),
                q1: read_f32(p, 4),
                q2: read_f32(p, 8),
                q3: read_f32(p, 12),
                q4: read_f32(p, 16),
                rollspeed: read_f32(p, 20),
                pitchspeed: read_f32(p, 24),
                yawspeed: read_f32(p, 28),
                repr_offset_q: [
                    read_f32(p, 32),
                    read_f32(p, 36),
                    read_f32(p, 40),
                    read_f32(p, 44),
                ],
            }))
        }
        MSG_ID_LOCAL_POSITION_NED => Ok(MavlinkMessage::LocalPositionNed(LocalPositionNedMsg {
            time_boot_ms: read_u32(p, 0),
            x: read_f32(p, 4),
            y: read_f32(p, 8),
            z: read_f32(p, 12),
            vx: read_f32(p, 16),
            vy: read_f32(p, 20),
            vz: read_f32(p, 24),
        })),
        MSG_ID_GLOBAL_POSITION_INT => Ok(MavlinkMessage::GlobalPositionInt(GlobalPositionIntMsg {
            time_boot_ms: read_u32(p, 0),
            lat: read_i32(p, 4),
            lon: read_i32(p, 8),
            alt: read_i32(p, 12),
            relative_alt: read_i32(p, 16),
            vx: read_i16(p, 20),
            vy: read_i16(p, 22),
            vz: read_i16(p, 24),
            hdg: read_u16(p, 26),
        })),
        MSG_ID_MISSION_CURRENT => Ok(MavlinkMessage::MissionCurrent(MissionCurrentMsg {
            seq: read_u16(p, 0),
            total: read_u16(p, 2),
            mission_state: p[4],
            mission_mode: p[5],
            mission_id: read_u32(p, 6),
            fence_id: read_u32(p, 10),
            rally_points_id: read_u32(p, 14),
        })),
        MSG_ID_MISSION_REQUEST_LIST => {
            Ok(MavlinkMessage::MissionRequestList(MissionRequestListMsg {
                target_system: p[0],
                target_component: p[1],
                mission_type: p[2],
            }))
        }
        MSG_ID_MISSION_COUNT => Ok(MavlinkMessage::MissionCount(MissionCountMsg {
            count: read_u16(p, 0),
            target_system: p[2],
            target_component: p[3],
            mission_type: p[4],
            opaque_id: read_u32(p, 5),
        })),
        MSG_ID_MISSION_CLEAR_ALL => Ok(MavlinkMessage::MissionClearAll(MissionClearAllMsg {
            target_system: p[0],
            target_component: p[1],
            mission_type: p[2],
        })),
        MSG_ID_MISSION_ITEM_REACHED => {
            Ok(MavlinkMessage::MissionItemReached(MissionItemReachedMsg {
                seq: read_u16(p, 0),
            }))
        }
        MSG_ID_MISSION_ACK => Ok(MavlinkMessage::MissionAck(MissionAckMsg {
            target_system: p[0],
            target_component: p[1],
            ack_type: p[2],
            mission_type: p[3],
            opaque_id: read_u32(p, 4),
        })),
        MSG_ID_MISSION_REQUEST_INT => Ok(MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
            seq: read_u16(p, 0),
            target_system: p[2],
            target_component: p[3],
            mission_type: p[4],
        })),
        MSG_ID_MISSION_ITEM_INT => Ok(MavlinkMessage::MissionItemInt(MissionItemIntMsg {
            param1: read_f32(p, 0),
            param2: read_f32(p, 4),
            param3: read_f32(p, 8),
            param4: read_f32(p, 12),
            x: read_i32(p, 16),
            y: read_i32(p, 20),
            z: read_f32(p, 24),
            seq: read_u16(p, 28),
            command: read_u16(p, 30),
            target_system: p[32],
            target_component: p[33],
            frame: p[34],
            current: p[35],
            autocontinue: p[36],
            mission_type: p[37],
        })),
        MSG_ID_COMMAND_LONG => Ok(MavlinkMessage::CommandLong(CommandLongMsg {
            param1: read_f32(p, 0),
            param2: read_f32(p, 4),
            param3: read_f32(p, 8),
            param4: read_f32(p, 12),
            param5: read_f32(p, 16),
            param6: read_f32(p, 20),
            param7: read_f32(p, 24),
            command: read_u16(p, 28),
            target_system: p[30],
            target_component: p[31],
            confirmation: p[32],
        })),
        MSG_ID_COMMAND_ACK => Ok(MavlinkMessage::CommandAck(CommandAckMsg {
            command: read_u16(p, 0),
            result: p[2],
            progress: p[3],
            result_param2: read_i32(p, 4),
            target_system: p[8],
            target_component: p[9],
        })),
        MSG_ID_SET_POSITION_TARGET_LOCAL_NED => Ok(MavlinkMessage::SetPositionTargetLocalNed(
            SetPositionTargetLocalNedMsg {
                time_boot_ms: read_u32(p, 0),
                x: read_f32(p, 4),
                y: read_f32(p, 8),
                z: read_f32(p, 12),
                vx: read_f32(p, 16),
                vy: read_f32(p, 20),
                vz: read_f32(p, 24),
                afx: read_f32(p, 28),
                afy: read_f32(p, 32),
                afz: read_f32(p, 36),
                yaw: read_f32(p, 40),
                yaw_rate: read_f32(p, 44),
                type_mask: read_u16(p, 48),
                target_system: p[50],
                target_component: p[51],
                coordinate_frame: p[52],
            },
        )),
        MSG_ID_AUTOPILOT_VERSION => Ok(MavlinkMessage::AutopilotVersion(AutopilotVersionMsg {
            capabilities: read_u64(p, 0),
            uid: read_u64(p, 8),
            flight_sw_version: read_u32(p, 16),
            middleware_sw_version: read_u32(p, 20),
            os_sw_version: read_u32(p, 24),
            board_version: read_u32(p, 28),
            vendor_id: read_u16(p, 32),
            product_id: read_u16(p, 34),
            flight_custom_version: read_bytes(p, 36),
            middleware_custom_version: read_bytes(p, 44),
            os_custom_version: read_bytes(p, 52),
            uid2: read_bytes(p, 60),
        })),
        MSG_ID_STATUSTEXT => {
            let text_slice = &p[1..51];
            let end = text_slice
                .iter()
                .position(|&b| b == 0)
                .unwrap_or(MAX_STATUSTEXT_LEN);
            let text = std::str::from_utf8(&text_slice[..end])
                .map_err(|_| MavlinkError::StatusTextInvalidUtf8)?
                .to_string();
            Ok(MavlinkMessage::StatusText(StatusTextMsg {
                severity: p[0],
                text,
                id: read_u16(p, 51),
                chunk_seq: p[53],
            }))
        }
        other => Err(MavlinkError::UnsupportedMessageId(other)),
    }
}

/// Largest input slice [`MavlinkStreamParser::push_bytes`] accepts in one call.
///
/// A larger slice is rejected whole with [`MavlinkError::BatchTooLarge`] and leaves the parser
/// state untouched; stream callers split reads with `data.chunks(MAVLINK_STREAM_MAX_BATCH_BYTES)`,
/// datagram callers drop the oversized datagram.
pub const MAVLINK_STREAM_MAX_BATCH_BYTES: usize = 4096;

/// Bounded streaming MAVLink v2 (`0xFD`) parser that resynchronizes cleanly across noise,
/// MAVLink v1 (`0xFE`) bytes, corrupted CRCs, and unsupported message IDs.
///
/// Bounds: between calls it retains at most `MAVLINK_V2_MAX_FRAME_LEN - 1` bytes (one incomplete
/// frame candidate); its buffer never grows past the capacity [`MavlinkStreamParser::new`]
/// reserves; each call scans with a cursor, compacts once, and returns at most one outcome per
/// byte it consumes (retained plus `data`).
#[derive(Debug)]
pub struct MavlinkStreamParser {
    buf: Vec<u8>,
    /// Bytes moved to the buffer front by compaction, the work that grew quadratically under #71.
    #[cfg(test)]
    shifted_bytes: usize,
}

impl Default for MavlinkStreamParser {
    fn default() -> Self {
        Self::new()
    }
}

impl MavlinkStreamParser {
    const CAPACITY: usize = MAVLINK_V2_MAX_FRAME_LEN - 1 + MAVLINK_STREAM_MAX_BATCH_BYTES;

    #[must_use]
    pub fn new() -> Self {
        Self {
            buf: Vec::with_capacity(Self::CAPACITY),
            #[cfg(test)]
            shifted_bytes: 0,
        }
    }

    /// Feeds up to [`MAVLINK_STREAM_MAX_BATCH_BYTES`] wire bytes into the parser and drains all
    /// completed unsigned frame or error outcomes.
    ///
    /// A signed frame is consumed whole and reported as
    /// `UnsupportedIncompatFlags(MAVLINK_IFLAG_SIGNED)`; use [`Self::push_received`] for signed input.
    pub fn push_bytes(&mut self, data: &[u8]) -> Vec<Result<MavlinkFrame, MavlinkError>> {
        self.push_received(data)
            .into_iter()
            .map(|outcome| {
                outcome.and_then(|rx| match rx.signed {
                    None => Ok(rx.frame),
                    Some(_) => Err(MavlinkError::UnsupportedIncompatFlags(MAVLINK_IFLAG_SIGNED)),
                })
            })
            .collect()
    }

    /// Like [`Self::push_bytes`], but yields signed frames with their unverified trailer.
    pub fn push_received(&mut self, data: &[u8]) -> Vec<Result<ReceivedFrame, MavlinkError>> {
        if data.len() > MAVLINK_STREAM_MAX_BATCH_BYTES {
            return vec![Err(MavlinkError::BatchTooLarge {
                len: data.len(),
                max: MAVLINK_STREAM_MAX_BATCH_BYTES,
            })];
        }
        let mut outcomes = Vec::new();
        self.buf.extend_from_slice(data);

        let mut cursor = 0;
        while cursor < self.buf.len() {
            let rest = &self.buf[cursor..];
            let resync_err = if rest[0] != MAVLINK_V2_MAGIC {
                Some(MavlinkError::NonV2Magic(rest[0]))
            } else {
                let Some(&incompat_flags) = rest.get(2) else {
                    break;
                };
                if incompat_flags & !MAVLINK_IFLAG_SIGNED != 0 {
                    Some(MavlinkError::UnsupportedIncompatFlags(incompat_flags))
                } else if rest.len() < MAVLINK_V2_HEADER_LEN {
                    break;
                } else {
                    match validate_v2_header(&rest[..MAVLINK_V2_HEADER_LEN]) {
                        Err(hdr_err) => Some(hdr_err),
                        Ok((_, payload_len, _)) => {
                            let trailer_len = if incompat_flags == MAVLINK_IFLAG_SIGNED {
                                MAVLINK_SIGNATURE_LEN
                            } else {
                                0
                            };
                            let frame_len = MAVLINK_V2_HEADER_LEN + payload_len + 2 + trailer_len;
                            if rest.len() < frame_len {
                                break;
                            }
                            match decode_received(&rest[..frame_len]) {
                                Ok(frame) => {
                                    cursor += frame_len;
                                    outcomes.push(Ok(frame));
                                    continue;
                                }
                                Err(err @ MavlinkError::BadChecksum { .. }) => Some(err),
                                Err(err) => {
                                    // CRC-16 + CRC_EXTRA passed, establishing the exact frame_len
                                    // boundary (e.g. StatusTextInvalidUtf8 containing 0xFD bytes).
                                    cursor += frame_len;
                                    outcomes.push(Err(err));
                                    continue;
                                }
                            }
                        }
                    }
                }
            };
            if let Some(err) = resync_err {
                outcomes.push(Err(err));
                cursor += 1;
                cursor += self.buf[cursor..]
                    .iter()
                    .position(|&b| b == MAVLINK_V2_MAGIC)
                    .unwrap_or(self.buf.len() - cursor);
            }
        }
        // The loop only stops early on a `0xFD` candidate shorter than its frame, so what stays is
        // below `MAVLINK_V2_MAX_FRAME_LEN` bytes and `buf` stays within its reserved capacity.
        #[cfg(test)]
        if cursor > 0 {
            self.shifted_bytes += self.buf.len() - cursor;
        }
        self.buf.drain(..cursor);
        outcomes
    }
}

/// Local-NED kinematic pose sample driving `#32 LOCAL_POSITION_NED` (`OPEN-Q-3` Option A).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalPositionSample {
    pub pos_ned_m: [f32; 3],
    pub vel_ned_m_s: [f32; 3],
}

/// Geodetic WGS84 pose sample driving `#33 GLOBAL_POSITION_INT` (`OPEN-Q-3` Option A).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlobalPositionSample {
    pub lat_deg_e7: i32,
    pub lon_deg_e7: i32,
    pub alt_mm: i32,
    pub relative_alt_mm: i32,
    pub vel_ned_m_s: [f32; 3],
    /// Compass heading in centidegrees (`0..36_000`, `0 = North`, `9_000 = East`).
    pub hdg_cdeg: u16,
}

/// Ingress bind trust classification for [`MavlinkEdgeAdapter`] (`#41` / `OPEN-Q-5` Option A).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeIngress {
    /// Local loopback (`127.0.0.1`) or authenticated `bblink` loopback delivery: inbound commands
    /// and velocity setpoints are evaluated under normal `LinkTier` rules.
    LoopbackTrusted,
    /// Non-loopback network UDP bind without a signing key (`#41`): outbound telemetry only;
    /// every inbound `#76 COMMAND_LONG` is denied (`MAV_RESULT_DENIED`), `#84` setpoints are
    /// dropped, and `#0` GCS liveness updates are ignored.
    UntrustedNetworkTelemetryOnly,
    /// Non-loopback network UDP bind with a signing key (#95): a frame whose signature, replay
    /// and clock checks pass is evaluated under [`Self::LoopbackTrusted`] rules; every other
    /// inbound frame is dropped with no reply. Built only by [`MavlinkEdgeAdapter::new_signed`].
    NetworkSigned,
}

/// Converts Unix-epoch microseconds to a MAVLink signing timestamp (10 µs units since
/// 2015-01-01 00:00:00 UTC); a clock before 2015 yields [`SIGNING_CLOCK_UNSET`], under which
/// every signed start command is refused.
#[must_use]
pub const fn signing_timestamp_from_unix_us(unix_us: u64) -> u64 {
    unix_us.saturating_sub(SIGNING_EPOCH_UNIX_S * 1_000_000) / 10
}

/// The 32-byte MAVLink v2 signing secret, loadable only from a local file (#95, #31).
///
/// It has no `Clone`, `Display` or serialization, and its `Debug` output is redacted.
// shortcut: key bytes are not zeroized on drop, add zeroize if the companion ever runs untrusted code in-process
pub struct MavlinkSigningKey([u8; 32]);

impl fmt::Debug for MavlinkSigningKey {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("MavlinkSigningKey(<redacted>)")
    }
}

/// Why a signing key file was refused. Messages never contain key bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SigningKeyError {
    Io(std::io::ErrorKind),
    NotAFile,
    WrongLength(u64),
    /// The file grants group or other access (`mode & 0o077 != 0`).
    PermissionsTooOpen(u32),
}

impl fmt::Display for SigningKeyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(kind) => write!(f, "cannot read MAVLink signing key file: {kind}"),
            Self::NotAFile => write!(f, "MAVLink signing key path is not a regular file"),
            Self::WrongLength(len) => {
                write!(
                    f,
                    "MAVLink signing key file is {len} bytes; it must be exactly 32"
                )
            }
            Self::PermissionsTooOpen(mode) => write!(
                f,
                "MAVLink signing key file mode {mode:o} grants group or other access; use chmod 600"
            ),
        }
    }
}

impl std::error::Error for SigningKeyError {}

impl MavlinkSigningKey {
    /// Loads exactly 32 raw bytes from `path`, refusing any other length and any file readable,
    /// writable or executable by group or other. Checks run on the opened file, not the path.
    pub fn load(path: &Path) -> Result<Self, SigningKeyError> {
        let mut file = std::fs::File::open(path).map_err(|e| SigningKeyError::Io(e.kind()))?;
        let meta = file.metadata().map_err(|e| SigningKeyError::Io(e.kind()))?;
        if !meta.is_file() {
            return Err(SigningKeyError::NotAFile);
        }
        let mode = meta.permissions().mode() & 0o777;
        if mode & 0o077 != 0 {
            return Err(SigningKeyError::PermissionsTooOpen(mode));
        }
        if meta.len() != 32 {
            return Err(SigningKeyError::WrongLength(meta.len()));
        }
        let mut key = [0u8; 32];
        file.read_exact(&mut key)
            .map_err(|e| SigningKeyError::Io(e.kind()))?;
        Ok(Self(key))
    }

    #[cfg(test)]
    pub(crate) const fn from_bytes(bytes: [u8; 32]) -> Self {
        Self(bytes)
    }
}

/// Signing state of an [`EdgeIngress::NetworkSigned`] adapter.
#[derive(Debug)]
struct EdgeSigning {
    key: MavlinkSigningKey,
    link_id: u8,
    replay: ReplayTable,
    last_tx_timestamp: Option<u64>,
    /// First set local signing time this adapter observed (`OPEN-Q-7` Option B). A signed start
    /// timestamped at or before it plus [`SIGNING_START_COMMAND_MAX_OFFSET`] may have been sent
    /// before this process started by a sender whose clock runs up to that far ahead
    /// (`OPEN-Q-8` Option A), so it is refused: that closes replay of starts captured before a
    /// companion restart, provided the companion's clock does not step backward across it.
    start_watermark: Option<u64>,
}

impl EdgeSigning {
    fn new(key: MavlinkSigningKey, link_id: u8) -> Self {
        Self {
            key,
            link_id,
            replay: ReplayTable::new(),
            last_tx_timestamp: None,
            start_watermark: None,
        }
    }

    /// Records `now_signing_ts` as the start watermark the first time the local clock reads a
    /// set, 48-bit-representable time (`1..=0xFFFF_FFFF_FFFF`). Any other reading is ignored, so
    /// an out-of-range sample cannot fix a watermark no signed start can pass.
    const fn observe_clock(&mut self, now_signing_ts: u64) {
        if self.start_watermark.is_none()
            && now_signing_ts != SIGNING_CLOCK_UNSET
            && now_signing_ts <= SIGNING_TIMESTAMP_MAX
        {
            self.start_watermark = Some(now_signing_ts);
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct ReplayStream {
    system_id: u8,
    component_id: u8,
    link_id: u8,
    last_timestamp: u64,
}

/// Fixed-size `(sysid, compid, link_id)` replay table (`OPEN-Q-3` Option A).
///
/// Checking and recording are separate so a verified frame that a later gate refuses (the
/// start-command clock bound) neither advances its stream nor takes a slot.
// shortcut: the table is not persisted, so after a companion restart a signed stop accepted in the last 60 s is replayable once per stream (worst effect a hold; starts are closed by the start watermark plus 5 s, OPEN-Q-7 B and OPEN-Q-8 A, if the companion clock does not step backward across the restart); persist per-stream high-water timestamps (OPEN-Q-7 Option C) if stop replay matters
#[derive(Debug)]
struct ReplayTable {
    streams: Vec<ReplayStream>,
}

/// Where an accepted frame is recorded: an existing stream, or a new one.
#[derive(Debug, Clone, Copy)]
enum ReplaySlot {
    Existing(usize),
    New,
}

impl ReplayTable {
    fn new() -> Self {
        Self {
            streams: Vec::with_capacity(SIGNING_REPLAY_STREAMS),
        }
    }

    /// Decides, without changing the table, whether an already verified frame is fresh.
    fn check(
        &self,
        system_id: u8,
        component_id: u8,
        link_id: u8,
        timestamp: u64,
        now: u64,
    ) -> Option<ReplaySlot> {
        if let Some(i) = self.streams.iter().position(|s| {
            s.system_id == system_id && s.component_id == component_id && s.link_id == link_id
        }) {
            return (timestamp > self.streams[i].last_timestamp).then_some(ReplaySlot::Existing(i));
        }
        let fresh = timestamp.saturating_add(SIGNING_NEW_STREAM_MAX_LAG) >= now;
        (fresh && self.streams.len() < SIGNING_REPLAY_STREAMS).then_some(ReplaySlot::New)
    }

    /// Records a frame that [`Self::check`] accepted and every later gate passed.
    fn commit(
        &mut self,
        slot: ReplaySlot,
        system_id: u8,
        component_id: u8,
        link_id: u8,
        timestamp: u64,
    ) {
        match slot {
            ReplaySlot::Existing(i) => self.streams[i].last_timestamp = timestamp,
            ReplaySlot::New => self.streams.push(ReplayStream {
                system_id,
                component_id,
                link_id,
                last_timestamp: timestamp,
            }),
        }
    }
}

/// Default MAVLink UDP edge bind address (`#41`): companion loopback only.
pub const DEFAULT_MAVLINK_UDP_BIND: &str = "127.0.0.1:14550";

/// Operator flag that permits a non-loopback MAVLink UDP bind (wired by `#24`'s runner).
pub const MAVLINK_NETWORK_BIND_FLAG: &str = "--mavlink-allow-network-bind";

/// Why a MAVLink UDP bind request was refused.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BindPolicyError {
    /// The address is not a literal `IP:port`; hostnames are never resolved (`#41` `OPEN-Q-3`).
    NotALiteralAddress(String),
    /// A non-loopback address was requested without [`MAVLINK_NETWORK_BIND_FLAG`].
    NetworkBindRequiresOverride(SocketAddr),
}

impl fmt::Display for BindPolicyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotALiteralAddress(addr) => write!(
                f,
                "MAVLink UDP bind '{addr}' is not a literal IP:port (hostnames are not resolved); \
                 use {DEFAULT_MAVLINK_UDP_BIND} for the companion-local edge"
            ),
            Self::NetworkBindRequiresOverride(addr) => write!(
                f,
                "MAVLink UDP bind {addr} is not loopback; pass {MAVLINK_NETWORK_BIND_FLAG} to \
                 serve telemetry only on a network address (all inbound commands are denied)"
            ),
        }
    }
}

impl std::error::Error for BindPolicyError {}

/// A MAVLink UDP bind address that passed the `#41` bind policy, with the trust it carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MavlinkUdpBind {
    addr: SocketAddr,
    ingress: EdgeIngress,
}

impl MavlinkUdpBind {
    /// Resolves `addr` (a literal `IP:port`) under the `#41` bind policy.
    ///
    /// Only `127.0.0.0/8` and `::1` are loopback. Every other address, including `0.0.0.0`, `::`
    /// and IPv4-mapped IPv6, is a network bind: refused unless `allow_network` is set, and then
    /// [`EdgeIngress::UntrustedNetworkTelemetryOnly`].
    pub fn resolve(addr: &str, allow_network: bool) -> Result<Self, BindPolicyError> {
        let addr: SocketAddr = addr
            .parse()
            .map_err(|_| BindPolicyError::NotALiteralAddress(addr.to_string()))?;
        let ingress = ingress_for_bound_ip(addr.ip());
        if ingress == EdgeIngress::UntrustedNetworkTelemetryOnly && !allow_network {
            return Err(BindPolicyError::NetworkBindRequiresOverride(addr));
        }
        Ok(Self { addr, ingress })
    }

    /// Like [`Self::resolve`] for an operator who supplied a signing key: an allowed network bind
    /// resolves to [`EdgeIngress::NetworkSigned`]; loopback stays [`EdgeIngress::LoopbackTrusted`].
    pub fn resolve_signed(addr: &str, allow_network: bool) -> Result<Self, BindPolicyError> {
        let mut bind = Self::resolve(addr, allow_network)?;
        if bind.ingress == EdgeIngress::UntrustedNetworkTelemetryOnly {
            bind.ingress = EdgeIngress::NetworkSigned;
        }
        Ok(bind)
    }

    #[must_use]
    pub const fn addr(&self) -> SocketAddr {
        self.addr
    }

    #[must_use]
    pub const fn ingress(&self) -> EdgeIngress {
        self.ingress
    }

    /// The line the runner prints to stderr at startup for a network bind; `None` on loopback.
    #[must_use]
    pub fn startup_warning(&self) -> Option<String> {
        match self.ingress {
            EdgeIngress::LoopbackTrusted => None,
            EdgeIngress::UntrustedNetworkTelemetryOnly => Some(format!(
                "MAVLINK EDGE ON NETWORK ADDRESS {}: UNSIGNED, TELEMETRY ONLY, ALL INBOUND COMMANDS DENIED",
                self.addr
            )),
            EdgeIngress::NetworkSigned => Some(format!(
                "MAVLINK EDGE ON NETWORK ADDRESS {}: SIGNED, UNSIGNED OR BADLY SIGNED FRAMES ARE DROPPED",
                self.addr
            )),
        }
    }
}

/// Returns `true` strictly for `127.0.0.0/8` and exact `::1` (rejecting IPv4-mapped `::ffff:127.0.0.1`).
pub(crate) const fn is_strict_loopback_ip(ip: IpAddr) -> bool {
    match ip {
        IpAddr::V4(v4) => v4.is_loopback(),
        // Exact `::1` match: IPv4-mapped `::ffff:127.0.0.1` is deliberately a network bind.
        IpAddr::V6(v6) => v6.to_bits() == Ipv6Addr::LOCALHOST.to_bits(),
    }
}

/// Trust for a socket bound to `ip`: loopback only for `127.0.0.0/8` and exactly `::1`.
const fn ingress_for_bound_ip(ip: IpAddr) -> EdgeIngress {
    if is_strict_loopback_ip(ip) {
        EdgeIngress::LoopbackTrusted
    } else {
        EdgeIngress::UntrustedNetworkTelemetryOnly
    }
}

/// Binds the MAVLink UDP edge socket for a resolved `bind` and returns it with its
/// [`EdgeIngress`], which the caller passes to [`MavlinkEdgeAdapter::new`].
///
/// The trust class of the address the OS actually bound must equal `bind.ingress()`; on a
/// mismatch the socket is dropped and an [`std::io::ErrorKind::InvalidData`] error returned, so
/// the startup warning and the adapter's trust can never disagree.
pub async fn bind_mavlink_udp(
    bind: &MavlinkUdpBind,
) -> std::io::Result<(tokio::net::UdpSocket, EdgeIngress)> {
    let socket = tokio::net::UdpSocket::bind(bind.addr).await?;
    let bound = socket.local_addr()?;
    let bound_loopback = ingress_for_bound_ip(bound.ip()) == EdgeIngress::LoopbackTrusted;
    if bound_loopback != (bind.ingress == EdgeIngress::LoopbackTrusted) {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            format!(
                "MAVLink UDP bind {} resolved as {:?} but the socket bound {bound} (loopback: {bound_loopback})",
                bind.addr, bind.ingress
            ),
        ));
    }
    Ok((socket, bind.ingress))
}

/// Explicit attitude quaternion observation state with companion monotonic receipt timestamp.
///
/// Pre-EKF MCU firmware (`firmware/bbpilot/src/main.rs`) populates `McuTelemetry.quat_wxyz` with a
/// constant `[1.0, 0.0, 0.0, 0.0]` placeholder while streaming live loop/health telemetry. Callers
/// pass [`AttitudeObservation::Unavailable`] whenever the upstream producer has no real attitude
/// estimate so [`MavlinkEdgeAdapter`] neither caches a fabricated North (`0 rad`) heading for
/// `MAV_FRAME_BODY_NED` velocity rotation nor broadcasts unestimated `#31 ATTITUDE_QUATERNION`
/// frames, while [`AttitudeObservation::Valid`] carries a genuine orientation sample (including a
/// real North/level `[1.0, 0.0, 0.0, 0.0]` observation).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AttitudeObservation {
    Unavailable,
    Valid {
        observed_us: u64,
        quat_wxyz: [f32; 4],
    },
}

/// Validated mainloop processor utilization (`d%`, tenths of a percent in `0..=1_000`) for
/// `#1 SYS_STATUS.load`.
///
/// `McuTelemetry.loop_dt_us` measures inter-tick loop period (`~1_000 us` at `1 kHz`), **not** CPU
/// busy execution time. Because MAVLink `SYS_STATUS.load` (`common.xml`) defines no `UINT16_MAX`
/// sentinel and restricts wire values to `[0..=1_000]` (`0.0%..=100.0%`), producers without
/// busy-time instrumentation (`firmware/bbpilot` pre-DWT busy counter) supply
/// [`MainloopLoad::UNAVAILABLE`] (encoded on the wire as `0`, while raw `loop_dt_us` and
/// `max_loop_dt_us` remain surfaced in `errors_count4` and `errors_count2`), and instrumented
/// producers construct [`MainloopLoad::from_busy_and_period_us`],
/// [`MainloopLoad::try_from_dpercent`], or [`MainloopLoad::from_dpercent_clamped`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MainloopLoad(Option<u16>);

impl MainloopLoad {
    /// Explicit policy when mainloop busy utilization is unavailable: represented as `None` in Rust
    /// and encoded on the wire as `0` (`0.0%`) within `common.xml`'s `[0..=1_000]` range.
    pub const UNAVAILABLE: Self = Self(None);

    /// Constructs a validated [`MainloopLoad`] from tenths of a percent (`0..=1_000`), returning
    /// `None` if `dpercent > 1_000`.
    #[must_use]
    pub const fn try_from_dpercent(dpercent: u16) -> Option<Self> {
        if dpercent <= MAX_SYS_STATUS_LOAD_DPERCENT {
            Some(Self(Some(dpercent)))
        } else {
            None
        }
    }

    /// Constructs a [`MainloopLoad`] from tenths of a percent, clamping values `> 1_000` to `1_000`.
    #[must_use]
    pub fn from_dpercent_clamped(dpercent: u16) -> Self {
        Self(Some(dpercent.min(MAX_SYS_STATUS_LOAD_DPERCENT)))
    }

    /// Computes nearest-rounded mainloop utilization (`d%`, clamped to `0..=1_000`) from measured
    /// busy execution time `busy_us` and loop period `period_us`, returning [`Self::UNAVAILABLE`]
    /// when `period_us == 0`.
    #[must_use]
    pub fn from_busy_and_period_us(busy_us: u32, period_us: u32) -> Self {
        if period_us == 0 {
            return Self::UNAVAILABLE;
        }
        let numer =
            u64::from(busy_us) * u64::from(MAX_SYS_STATUS_LOAD_DPERCENT) + u64::from(period_us) / 2;
        let dpercent = (numer / u64::from(period_us)).min(u64::from(MAX_SYS_STATUS_LOAD_DPERCENT));
        Self(Some(dpercent as u16))
    }

    /// Returns the measured utilization in `0..=1_000 d%`, or `None` when [`Self::UNAVAILABLE`].
    #[must_use]
    pub const fn as_dpercent(self) -> Option<u16> {
        self.0
    }

    /// Encodes [`MainloopLoad`] into the MAVLink `SYS_STATUS.load` wire value (`0..=1_000 d%`),
    /// mapping [`Self::UNAVAILABLE`] to `0`.
    #[must_use]
    pub const fn to_wire_dpercent(self) -> u16 {
        match self.0 {
            Some(dpercent) => dpercent,
            None => 0,
        }
    }
}

/// Explicit ground-contact observation state with companion monotonic receipt timestamp.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GroundContact {
    Unknown,
    OnGround { observed_us: u64 },
    Airborne { observed_us: u64 },
}

/// Point-in-time vehicle & trunk state fed into [`MavlinkEdgeAdapter::poll_outbound`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeStateInput {
    pub link_tier: LinkTier,
    pub telemetry: McuTelemetry,
    /// Companion monotonic timestamp (`rx_companion_us`) when `telemetry` was actually received on
    /// the serial trunk (`trunk.rs:499`). Polling an unchanged snapshot with advancing `now_us`
    /// never refreshes `telemetry_rx_us`.
    pub telemetry_rx_us: u64,
    /// Explicit orientation observation; `McuTelemetry.quat_wxyz` is never read directly so a
    /// pre-EKF `[1, 0, 0, 0]` hardware placeholder cannot masquerade as a North heading.
    pub attitude: AttitudeObservation,
    /// Explicit mainloop CPU utilization (`d%` in `0..=1_000`, or [`MainloopLoad::UNAVAILABLE`]).
    pub mainloop_load: MainloopLoad,
    pub ground_contact: GroundContact,
    pub clock_sync_locked: bool,
    pub crsf_link_healthy: bool,
    pub companion_trunk_healthy: bool,
    pub last_rtt_us: Option<u64>,
    /// Current-boot MCU `HelloFrame.build_id` from `TrunkHealthSnapshot.peer_build_id` (`None`
    /// prior to the first current-boot `HelloFrame` or after boot/stale invalidation).
    pub mcu_build_id: Option<u64>,
    /// Current-boot session-validated Wire v8 `ParamSnapshot` from
    /// `TrunkStateObservation.param_snapshot` (`None` prior to snapshot arrival or after
    /// boot/stale invalidation).
    pub param_snapshot: Option<ParamSnapshot>,
    pub local_position: Option<LocalPositionSample>,
    pub global_position: Option<GlobalPositionSample>,
}

/// Typed `SitlLocal`-only fault & drift directive decoded from `MAV_CMD_USER_1 (31010)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SitlFaultDirective {
    /// Companion-to-MCU trunk blackout duration in milliseconds (`param1`, `>= 0`).
    pub trunk_blackout_ms: u32,
    /// `None` when `param2 < 0.0` (leave unchanged), `Some(false)` when `param2 == 0.0`,
    /// `Some(true)` when `param2 > 0.0`.
    pub crsf_override_active: Option<bool>,
    /// 2D horizontal water current or wind drift `[v_north_m_s, v_east_m_s]` (`param3, param4`).
    pub drift_ned_m_s: [f32; 2],
    /// Synthetic safety-pilot arm switch (`param5`), decoded like `crsf_override_active`.
    pub arm_switch_high: Option<bool>,
}

/// Deterministic action produced by [`MavlinkEdgeAdapter::handle_inbound_frame`].
#[derive(Debug, Clone, PartialEq)]
pub struct InboundOutcome {
    /// Updated `CompanionCommand` staged by an accepted `#84` or `#76` frame, if any.
    pub command: Option<CompanionCommand>,
    /// Immediate `#77 COMMAND_ACK` (and any edge-burst frames) to transmit back to the sender.
    pub outbound_frames: Vec<MavlinkFrame>,
    /// `SitlLocal`-only fault/drift directive emitted by an accepted `MAV_CMD_USER_1 (31010)`.
    pub sitl_fault: Option<SitlFaultDirective>,
}

impl InboundOutcome {
    /// No command, no reply, no fault directive.
    const fn none() -> Self {
        Self {
            command: None,
            outbound_frames: Vec::new(),
            sitl_fault: None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct EmittedHeartbeatState {
    armed: bool,
    custom: CustomMode,
}

/// Stop/preemption events observed across coalesced telemetry samples between edge polls.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) struct InterveningStopEvents {
    pub(crate) saw_disarm: bool,
    pub(crate) saw_override_or_failsafe: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TrunkStateCache {
    rx_us: u64,
    armed: bool,
    authority: ControlAuthority,
    trunk_healthy: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Pose2dCache {
    observed_us: u64,
    pos_ne_m: [f64; 2],
}

/// Deterministic, sans-I/O MAVLink v2 (`0xFD`) `0xB1` edge adapter state machine.
#[derive(Debug)]
pub struct MavlinkEdgeAdapter {
    system_id: u8,
    component_id: u8,
    domain: VehicleDomain,
    link_tier: LinkTier,
    ingress: EdgeIngress,
    tx_seq: u8,
    cmd_seq: u32,
    staged_mode: Option<CompanionMode>,
    last_teleop_rx_us: Option<u64>,
    teleop_deadman_clamped: bool,
    mission_teleop_takeover: bool,
    last_gcs_heartbeat_us: Option<u64>,
    latest_attitude: Option<(u64, [f32; 4])>,
    latest_ground_contact: GroundContact,
    latest_trunk_state: Option<TrunkStateCache>,
    latest_pose_2d: Option<Pose2dCache>,
    latest_mcu_build_id: Option<u64>,
    latest_param_snapshot: Option<ParamSnapshotValues>,
    mission: crate::mission::MissionController,
    last_emitted_hb: Option<EmittedHeartbeatState>,
    last_heartbeat_tx_us: Option<u64>,
    last_sys_status_tx_us: Option<u64>,
    last_attitude_tx_us: Option<u64>,
    last_local_pos_tx_us: Option<u64>,
    last_global_pos_tx_us: Option<u64>,
    last_param_status: Option<ParamLoadStatus>,
    signing: Option<EdgeSigning>,
}

impl MavlinkEdgeAdapter {
    /// Creates a new sans-I/O `0xB1` edge adapter (`system_id` in `1..=254`, `component_id != 0`).
    ///
    /// `ingress` is fixed for the adapter's lifetime: derive it from the bound socket with
    /// [`MavlinkUdpBind::resolve`] / [`bind_mavlink_udp`], never from anything a peer sends.
    pub const fn new(
        system_id: u8,
        component_id: u8,
        domain: VehicleDomain,
        link_tier: LinkTier,
        ingress: EdgeIngress,
    ) -> Result<Self, MavlinkError> {
        if system_id == 0 || system_id == u8::MAX || component_id == 0 {
            return Err(MavlinkError::InvalidEndpointIds {
                system_id,
                component_id,
            });
        }
        if matches!(ingress, EdgeIngress::NetworkSigned) {
            return Err(MavlinkError::SigningKeyRequired);
        }
        Ok(Self {
            system_id,
            component_id,
            domain,
            link_tier,
            ingress,
            tx_seq: 0,
            cmd_seq: 0,
            staged_mode: None,
            last_teleop_rx_us: None,
            teleop_deadman_clamped: false,
            mission_teleop_takeover: false,
            last_gcs_heartbeat_us: None,
            latest_attitude: None,
            latest_ground_contact: GroundContact::Unknown,
            latest_trunk_state: None,
            latest_pose_2d: None,
            latest_mcu_build_id: None,
            latest_param_snapshot: None,
            mission: crate::mission::MissionController::new(),
            last_emitted_hb: None,
            last_heartbeat_tx_us: None,
            last_sys_status_tx_us: None,
            last_attitude_tx_us: None,
            last_local_pos_tx_us: None,
            last_global_pos_tx_us: None,
            last_param_status: None,
            signing: None,
        })
    }

    /// Creates an [`EdgeIngress::NetworkSigned`] adapter for a network bind resolved with
    /// [`MavlinkUdpBind::resolve_signed`]; `link_id` is this socket's signing link ID.
    pub fn new_signed(
        system_id: u8,
        component_id: u8,
        domain: VehicleDomain,
        link_tier: LinkTier,
        key: MavlinkSigningKey,
        link_id: u8,
    ) -> Result<Self, MavlinkError> {
        let mut adapter = Self::new(
            system_id,
            component_id,
            domain,
            link_tier,
            EdgeIngress::LoopbackTrusted,
        )?;
        adapter.ingress = EdgeIngress::NetworkSigned;
        adapter.signing = Some(EdgeSigning::new(key, link_id));
        Ok(adapter)
    }

    /// Creates an [`EdgeIngress::LoopbackTrusted`] adapter that also holds a verification key:
    /// unsigned frames take the loopback rules as before, a signed frame is accepted only if its
    /// signature and replay checks pass, and outbound frames stay unsigned.
    pub fn new_keyed_loopback(
        system_id: u8,
        component_id: u8,
        domain: VehicleDomain,
        link_tier: LinkTier,
        key: MavlinkSigningKey,
    ) -> Result<Self, MavlinkError> {
        let mut adapter = Self::new(
            system_id,
            component_id,
            domain,
            link_tier,
            EdgeIngress::LoopbackTrusted,
        )?;
        adapter.signing = Some(EdgeSigning::new(key, 0));
        Ok(adapter)
    }

    /// Encodes an outbound frame from this adapter for the wire. On
    /// [`EdgeIngress::NetworkSigned`] it is signed with this socket's link ID and a timestamp of
    /// at least `now_signing_ts` and above the previous one; on other ingress it is unsigned.
    ///
    /// When no such timestamp fits in 48 bits it returns
    /// [`MavlinkError::SigningTimestampExhausted`], sends nothing and keeps the last timestamp.
    pub fn encode_outbound(
        &mut self,
        frame: &MavlinkFrame,
        now_signing_ts: u64,
    ) -> Result<Vec<u8>, MavlinkError> {
        let Some(signing) = self
            .signing
            .as_mut()
            .filter(|_| self.ingress == EdgeIngress::NetworkSigned)
        else {
            return encode_frame(frame);
        };
        signing.observe_clock(now_signing_ts);
        let timestamp = signing
            .last_tx_timestamp
            .map_or(now_signing_ts, |last| now_signing_ts.max(last + 1));
        let wire = encode_signed_frame(frame, &signing.key, signing.link_id, timestamp)?;
        signing.last_tx_timestamp = Some(timestamp);
        Ok(wire)
    }

    #[must_use]
    pub const fn system_id(&self) -> u8 {
        self.system_id
    }

    #[must_use]
    pub const fn component_id(&self) -> u8 {
        self.component_id
    }

    #[must_use]
    pub const fn link_tier(&self) -> LinkTier {
        self.link_tier
    }

    pub const fn set_link_tier(&mut self, tier: LinkTier) {
        self.link_tier = tier;
    }

    /// Updates the adapter's vehicle domain (e.g. from a current-boot `Loaded` `McuTelemetry`
    /// observation on `LinkTier::DirectBench` before dispatching inbound commands).
    pub const fn set_domain(&mut self, domain: VehicleDomain) {
        self.domain = domain;
    }

    /// Refreshes the cached current-boot MCU `HelloFrame.build_id` from live trunk health before
    /// UDP dispatch so `#148 AUTOPILOT_VERSION` reflects a newly received `HelloFrame` (or a
    /// stale/boot clear) immediately without waiting for the next `20 ms` `poll_outbound` tick.
    pub(crate) const fn set_mcu_build_id(&mut self, build_id: Option<u64>) {
        self.latest_mcu_build_id = build_id;
    }

    /// Refreshes the cached current-boot validated `Loaded` `ParamSnapshotValues` from live trunk
    /// state before UDP dispatch so `#20`–`#23` reflect newly arrived snapshots (or boot/blackout
    /// clears) immediately without waiting for the next `20 ms` `poll_outbound` tick.
    pub(crate) fn set_param_snapshot(&mut self, snapshot: Option<ParamSnapshot>) {
        self.latest_param_snapshot = snapshot
            .filter(ParamSnapshot::is_valid)
            .and_then(|s| s.values);
    }

    /// Clears any staged companion mode and teleop deadman latch (e.g. on an MCU boot-session
    /// change) so stale pre-reboot modes are never restaged onto a freshly booted MCU.
    pub fn clear_staged_mode(&mut self) {
        self.staged_mode = None;
        self.last_teleop_rx_us = None;
        self.teleop_deadman_clamped = false;
        self.mission_teleop_takeover = false;
        self.latest_trunk_state = None;
        self.latest_pose_2d = None;
        self.latest_mcu_build_id = None;
        self.latest_param_snapshot = None;
        self.mission.clear_upload_staging();
    }

    #[must_use]
    pub const fn ingress(&self) -> EdgeIngress {
        self.ingress
    }

    #[must_use]
    pub const fn last_gcs_heartbeat_us(&self) -> Option<u64> {
        self.last_gcs_heartbeat_us
    }

    #[must_use]
    pub const fn teleop_deadman_clamped(&self) -> bool {
        self.teleop_deadman_clamped
    }

    /// Synchronizes externally-arbitrated command mode and teleop deadman clamp state (for
    /// example from `BblinkTeleopArbiter`) so `0xB1` `HEARTBEAT` custom-mode reporting reflects
    /// the actual active mode and deadman transitions rather than falling back to `HoldPosition`.
    pub fn sync_external_command_state(
        &mut self,
        staged_mode: Option<CompanionMode>,
        teleop_deadman_clamped: bool,
    ) {
        self.staged_mode = staged_mode;
        self.teleop_deadman_clamped = teleop_deadman_clamped;
        self.last_teleop_rx_us = None;
        self.mission_teleop_takeover = false;
    }

    #[must_use]
    pub const fn mission_runner_state(&self) -> crate::mission::MissionRunnerState {
        self.mission.runner_state()
    }

    #[must_use]
    pub const fn mission_current_seq(&self) -> u16 {
        self.mission.current_seq()
    }

    #[must_use]
    pub fn mission_len(&self) -> usize {
        self.mission.len()
    }

    #[must_use]
    pub(crate) fn active_upload_peer(&self) -> Option<(u8, u8)> {
        self.mission.active_upload_peer()
    }

    #[must_use]
    pub(crate) const fn staged_mode(&self) -> Option<CompanionMode> {
        self.staged_mode
    }

    #[must_use]
    pub(crate) const fn last_teleop_rx_us(&self) -> Option<u64> {
        self.last_teleop_rx_us
    }

    /// Invalidates cached trunk and 2D pose run eligibility until a fresh post-stop observation
    /// arrives, so inbound `MISSION_START` or `Continue` cannot read stale pre-stop authority.
    pub(crate) fn invalidate_run_eligibility(&mut self) {
        self.latest_trunk_state = None;
        self.latest_pose_2d = None;
    }

    /// Refreshes cached trunk and 2D pose run eligibility from a fresh observation at `now_us`.
    pub(crate) fn refresh_run_eligibility(&mut self, now_us: u64, input: &EdgeStateInput) {
        self.update_trunk_and_pose_cache(now_us, input);
    }

    fn update_trunk_and_pose_cache(&mut self, now_us: u64, input: &EdgeStateInput) {
        self.latest_trunk_state = Some(TrunkStateCache {
            rx_us: input.telemetry_rx_us,
            armed: input.telemetry.armed,
            authority: input.telemetry.active_authority,
            trunk_healthy: input.companion_trunk_healthy,
        });
        self.latest_pose_2d = if input.companion_trunk_healthy && input.telemetry_rx_us <= now_us {
            input
                .local_position
                .filter(local_sample_is_finite)
                .map(|local| Pose2dCache {
                    observed_us: input.telemetry_rx_us,
                    pos_ne_m: [f64::from(local.pos_ned_m[0]), f64::from(local.pos_ned_m[1])],
                })
        } else {
            None
        };
    }

    /// Applies intervening disarm or P1/P4 stop events observed on coalesced telemetry samples
    /// or 1 kHz SITL stop latches between edge polls so a brief override, failsafe, or disarm
    /// pulse before recovery is never overwritten. Disarm takes precedence (`Idle`), P1/P4 pauses
    /// to `HoldPosition` and clears active teleop velocity latches, run eligibility is invalidated
    /// on any stop until a fresh post-stop observation arrives, and no implicit restart occurs.
    pub(crate) fn apply_intervening_stop_events(
        &mut self,
        now_us: u64,
        events: InterveningStopEvents,
    ) -> Vec<MavlinkFrame> {
        let mut mission_msgs = Vec::new();
        self.apply_stop_conditions(
            now_us,
            events.saw_override_or_failsafe,
            events.saw_disarm,
            &mut mission_msgs,
        );
        if events.saw_override_or_failsafe || events.saw_disarm {
            self.invalidate_run_eligibility();
        }
        mission_msgs
            .into_iter()
            .map(|msg| self.next_frame(msg))
            .collect()
    }

    fn apply_stop_conditions(
        &mut self,
        now_us: u64,
        is_p1_or_p4: bool,
        is_disarmed: bool,
        mission_msgs: &mut Vec<MavlinkMessage>,
    ) {
        // 1. Hardware pilot preemption (P1) or MCU failsafe (P4) ALWAYS clears active velocity
        //    latches regardless of arm state, pausing any active mission to HoldPosition.
        if is_p1_or_p4 {
            if self.mission.runner_state() == crate::mission::MissionRunnerState::Running {
                if let Some(msg) = self.mission.pause_from_takeover(now_us) {
                    mission_msgs.push(msg);
                }
                self.staged_mode = Some(CompanionMode::HoldPosition);
                self.last_teleop_rx_us = None;
                self.teleop_deadman_clamped = false;
                self.mission_teleop_takeover = false;
            } else if self.mission_teleop_takeover {
                self.staged_mode = Some(CompanionMode::HoldPosition);
                self.last_teleop_rx_us = None;
                self.teleop_deadman_clamped = false;
                self.mission_teleop_takeover = false;
            } else if matches!(self.staged_mode, Some(CompanionMode::TeleopVelocity { .. })) {
                self.staged_mode = Some(CompanionModeKind::TeleopVelocity.into_zeroed_mode());
                self.last_teleop_rx_us = None;
            }
        }
        // 2. Disarm ALWAYS transitions the mission runner to Idle (taking precedence over Paused)
        //    and stages HoldPosition whenever a mission was running or in teleop takeover so no
        //    stale velocity demand survives across re-arm.
        if is_disarmed {
            let (was_running, burst) = self.mission.disarm_to_idle(now_us);
            if let Some(msg) = burst {
                mission_msgs.retain(|m| !matches!(m, MavlinkMessage::MissionCurrent(_)));
                mission_msgs.push(msg);
            }
            if was_running || self.mission_teleop_takeover {
                self.staged_mode = Some(CompanionMode::HoldPosition);
                self.last_teleop_rx_us = None;
                self.teleop_deadman_clamped = false;
                self.mission_teleop_takeover = false;
            }
        }
    }

    const fn mission_execution_supported(&self) -> bool {
        matches!(self.link_tier, LinkTier::SitlLocal)
            && matches!(
                self.domain,
                VehicleDomain::Rover | VehicleDomain::SurfaceBoat
            )
    }

    const fn fresh_pose_2d(&self, now_us: u64) -> Option<[f64; 2]> {
        match self.latest_pose_2d {
            Some(pose) if is_fresh_sample(now_us, pose.observed_us, COMPANION_TIMEOUT_US) => {
                Some(pose.pos_ne_m)
            }
            _ => None,
        }
    }

    const fn fresh_run_pose(&self, now_us: u64) -> Option<[f64; 2]> {
        let Some(trunk) = self.latest_trunk_state else {
            return None;
        };
        if !trunk.trunk_healthy
            || !trunk.armed
            || matches!(
                trunk.authority,
                ControlAuthority::DirectCrsfOverride | ControlAuthority::McuFailsafe
            )
            || !is_fresh_sample(now_us, trunk.rx_us, COMPANION_TIMEOUT_US)
        {
            return None;
        }
        self.fresh_pose_2d(now_us)
    }

    /// Returns the most recent trunk-validated [`AttitudeObservation`], if fresh within
    /// `COMPANION_TIMEOUT_US` (`200_000 us`) at `now_us`, or [`AttitudeObservation::Unavailable`]
    /// otherwise.
    #[must_use]
    pub const fn fresh_attitude(&self, now_us: u64) -> AttitudeObservation {
        match self.latest_attitude {
            Some((observed_us, quat_wxyz))
                if is_fresh_sample(now_us, observed_us, COMPANION_TIMEOUT_US) =>
            {
                AttitudeObservation::Valid {
                    observed_us,
                    quat_wxyz,
                }
            }
            _ => AttitudeObservation::Unavailable,
        }
    }

    /// Returns the most recent trunk-validated [`GroundContact`] observation, if fresh within
    /// `COMPANION_TIMEOUT_US` (`200_000 us`) at `now_us`, or [`GroundContact::Unknown`] otherwise.
    #[must_use]
    pub const fn fresh_ground_contact(&self, now_us: u64) -> GroundContact {
        match self.latest_ground_contact {
            GroundContact::OnGround { observed_us }
                if is_fresh_sample(now_us, observed_us, COMPANION_TIMEOUT_US) =>
            {
                GroundContact::OnGround { observed_us }
            }
            GroundContact::Airborne { observed_us }
                if is_fresh_sample(now_us, observed_us, COMPANION_TIMEOUT_US) =>
            {
                GroundContact::Airborne { observed_us }
            }
            _ => GroundContact::Unknown,
        }
    }

    /// Updates `now_us` teleop deadman expiry (`> 300_000 us`) and returns the active sanitized
    /// [`CompanionMode`] to stream over the `bbwire` trunk, or `None` when no active companion
    /// command has been staged (`OPEN-Q-4` Option A: never emits an implicit `Disarmed` command).
    pub fn current_companion_mode(&mut self, now_us: u64) -> Option<CompanionMode> {
        self.expire_teleop_deadman(now_us);
        self.staged_mode
    }

    fn expire_teleop_deadman(&mut self, now_us: u64) {
        if matches!(self.staged_mode, Some(CompanionMode::TeleopVelocity { .. }))
            && !self.teleop_deadman_clamped
            && self
                .last_teleop_rx_us
                .is_some_and(|last_rx_us| now_us.saturating_sub(last_rx_us) > TELEOP_DEADMAN_US)
        {
            if self.mission_teleop_takeover {
                // OPEN-Q-3 Option 1: teleop takeover steers live P2 while fresh, then stages
                // P3 HoldPosition on expiry while remaining Paused without auto-resume.
                self.staged_mode = Some(CompanionMode::HoldPosition);
                self.last_teleop_rx_us = None;
                self.teleop_deadman_clamped = false;
                self.mission_teleop_takeover = false;
            } else {
                self.staged_mode = Some(CompanionModeKind::TeleopVelocity.into_zeroed_mode());
                self.teleop_deadman_clamped = true;
            }
        }
    }

    fn next_frame(&mut self, message: MavlinkMessage) -> MavlinkFrame {
        let sequence = self.tx_seq;
        self.tx_seq = self.tx_seq.wrapping_add(1);
        MavlinkFrame {
            sequence,
            system_id: self.system_id,
            component_id: self.component_id,
            message,
        }
    }

    fn stage_command(&mut self, now_us: u64, mode: CompanionMode) -> CompanionCommand {
        self.cmd_seq = self.cmd_seq.wrapping_add(1);
        self.staged_mode = Some(mode);
        CompanionCommand {
            seq: self.cmd_seq,
            mcu_session_nonce: 1,
            producer_mcu_us: now_us,
            source_age_us: 0,
            mode,
        }
    }

    /// Evaluates the deterministic `LinkTier`-aware outbound schedule and instant transition
    /// edge-burst detector at monotonic timestamp `now_us`.
    pub fn poll_outbound(&mut self, now_us: u64, input: &EdgeStateInput) -> Vec<MavlinkFrame> {
        self.link_tier = input.link_tier;
        self.latest_mcu_build_id = input.mcu_build_id;
        self.set_param_snapshot(input.mcu_build_id.and(input.param_snapshot));
        let param_status = input.telemetry.param_status;
        let param_fault = param_status != ParamLoadStatus::Loaded;
        if !param_fault && let Some(domain) = input.telemetry.domain {
            self.domain = domain;
        }
        let param_fault_edge = param_fault && self.last_param_status != Some(param_status);
        self.last_param_status = Some(param_status);
        // Record sample receipt timestamps verbatim from `input.attitude` and `input.ground_contact`
        // without stamping `now_us` or reading `McuTelemetry.quat_wxyz` directly, so pre-EKF
        // `[1, 0, 0, 0]` hardware placeholders and unchanged snapshots never supply a false heading.
        self.latest_attitude = if input.companion_trunk_healthy {
            match input.attitude {
                AttitudeObservation::Valid {
                    observed_us,
                    quat_wxyz,
                } if observed_us <= now_us && quat_is_usable(quat_wxyz) => {
                    Some((observed_us, quat_wxyz))
                }
                _ => None,
            }
        } else {
            None
        };
        self.latest_ground_contact = if input.companion_trunk_healthy {
            match input.ground_contact {
                GroundContact::OnGround { observed_us }
                | GroundContact::Airborne { observed_us }
                    if observed_us <= now_us =>
                {
                    input.ground_contact
                }
                _ => GroundContact::Unknown,
            }
        } else {
            GroundContact::Unknown
        };
        self.update_trunk_and_pose_cache(now_us, input);
        self.expire_teleop_deadman(now_us);

        let mut mission_msgs = self.mission.poll_upload_timers(now_us);

        let is_p1_or_p4 = matches!(
            input.telemetry.active_authority,
            ControlAuthority::DirectCrsfOverride | ControlAuthority::McuFailsafe
        );
        self.apply_stop_conditions(
            now_us,
            is_p1_or_p4,
            !input.telemetry.armed,
            &mut mission_msgs,
        );

        if input.telemetry.armed
            && !is_p1_or_p4
            && self.mission.runner_state() == crate::mission::MissionRunnerState::Running
        {
            if self.mission_execution_supported()
                && let Some(pose_ne_m) = self.fresh_run_pose(now_us)
            {
                let (next_mode, step_msgs) =
                    self.mission.step_guidance(now_us, pose_ne_m, self.domain);
                if let Some(mode) = next_mode {
                    self.staged_mode = Some(mode);
                }
                mission_msgs.extend(step_msgs);
            } else {
                if let Some(msg) = self.mission.pause_from_takeover(now_us) {
                    mission_msgs.push(msg);
                }
                self.staged_mode = Some(CompanionMode::HoldPosition);
                self.last_teleop_rx_us = None;
                self.teleop_deadman_clamped = false;
                self.mission_teleop_takeover = false;
            }
        }

        let hb_companion_mode = match self.staged_mode {
            Some(ref mode) => CompanionModeKind::from_mode(mode),
            None if input.telemetry.armed => CompanionModeKind::HoldPosition,
            None => CompanionModeKind::Disarmed,
        };

        let current_hb = EmittedHeartbeatState {
            armed: input.telemetry.armed,
            custom: CustomMode {
                link_tier: self.link_tier,
                health_flags: HealthFlags {
                    clock_sync_locked: input.clock_sync_locked,
                    teleop_deadman_clamped: self.teleop_deadman_clamped,
                    crsf_link_healthy: input.crsf_link_healthy,
                    companion_trunk_healthy: input.companion_trunk_healthy,
                },
                domain: self.domain,
                companion_mode: hb_companion_mode,
                control_authority: input.telemetry.active_authority,
            },
        };

        let mut out = Vec::new();
        let edge_status = self
            .last_emitted_hb
            .and_then(|prev| describe_state_edge(prev, current_hb));
        let hb_edge = self.last_emitted_hb.is_some_and(|prev| prev != current_hb);
        let hb_periodic = is_due(self.last_heartbeat_tx_us, now_us, HEARTBEAT_INTERVAL_US);

        if hb_edge || hb_periodic || param_fault_edge {
            let system_status = if param_fault {
                MAV_STATE_CRITICAL
            } else {
                system_status_for(current_hb.armed, current_hb.custom.control_authority)
            };
            let hb_msg = encode_vehicle_heartbeat(VehicleHeartbeat {
                armed: current_hb.armed,
                base_mode: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                system_status,
                mavlink_version: MAVLINK_VERSION_V2,
                custom: current_hb.custom,
            });
            out.push(self.next_frame(MavlinkMessage::Heartbeat(hb_msg)));
            self.last_emitted_hb = Some(current_hb);
            self.last_heartbeat_tx_us = Some(now_us);

            if let Some((severity, text)) = edge_status {
                out.push(self.next_frame(MavlinkMessage::StatusText(StatusTextMsg {
                    severity,
                    text,
                    id: 0,
                    chunk_seq: 0,
                })));
            }
            if param_fault_edge {
                out.push(self.next_frame(MavlinkMessage::StatusText(StatusTextMsg {
                    severity: MAV_SEVERITY_WARNING,
                    text: param_fault_statustext(param_status).to_string(),
                    id: 0,
                    chunk_seq: 0,
                })));
            }
        }

        let (sys_interval_us, kin_interval_us, global_interval_us) = match self.link_tier {
            LinkTier::SitlLocal | LinkTier::DirectBench | LinkTier::MeshHighRate => (
                HIGH_RATE_SYS_STATUS_INTERVAL_US,
                HIGH_RATE_KINEMATICS_INTERVAL_US,
                HIGH_RATE_GLOBAL_POS_INTERVAL_US,
            ),
            LinkTier::MeshSupervisory => (
                LORA_SYS_STATUS_INTERVAL_US,
                LORA_KINEMATICS_INTERVAL_US,
                LORA_GLOBAL_POS_INTERVAL_US,
            ),
        };

        let time_boot_ms = u64_us_to_boot_ms(input.telemetry.uptime_us);

        if is_due(self.last_sys_status_tx_us, now_us, sys_interval_us) {
            out.push(self.next_frame(MavlinkMessage::SysStatus(SysStatusMsg {
                sensors_present: 0,
                sensors_enabled: 0,
                sensors_health: 0,
                load: input.mainloop_load.to_wire_dpercent(),
                voltage_battery: u16::MAX,
                current_battery: -1,
                drop_rate_comm: 0,
                errors_comm: u32_to_u16_sat(input.telemetry.crc_error_count),
                errors_count1: u32_to_u16_sat(input.telemetry.failsafe_count),
                errors_count2: input.telemetry.max_loop_dt_us,
                errors_count3: input.last_rtt_us.map_or(0, u64_to_u16_sat),
                errors_count4: input.telemetry.loop_dt_us,
                battery_remaining: -1,
                sensors_present_extended: 0,
                sensors_enabled_extended: 0,
                sensors_health_extended: 0,
            })));
            self.last_sys_status_tx_us = Some(now_us);
        }

        // Withhold #31 ATTITUDE_QUATERNION unless an explicit AttitudeObservation::Valid, fresh
        // trunk telemetry receipt, and a finite, fresh (`<= 50 ms` total age including companion
        // time elapsed since `telemetry_rx_us`) MCU IMU sample are all present.
        if let AttitudeObservation::Valid { quat_wxyz, .. } = self.fresh_attitude(now_us)
            && input.telemetry_rx_us <= now_us
            && let Some((imu_age_at_tx_us, [rollspeed, pitchspeed, yawspeed])) =
                input.telemetry.fresh_body_rates(MAX_IMU_SAMPLE_AGE_US)
            && imu_age_at_tx_us.saturating_add(now_us - input.telemetry_rx_us)
                <= MAX_IMU_SAMPLE_AGE_US
            && is_due(self.last_attitude_tx_us, now_us, kin_interval_us)
        {
            let [q1, q2, q3, q4] = quat_wxyz;
            out.push(
                self.next_frame(MavlinkMessage::AttitudeQuaternion(AttitudeQuaternionMsg {
                    time_boot_ms,
                    q1,
                    q2,
                    q3,
                    q4,
                    rollspeed,
                    pitchspeed,
                    yawspeed,
                    repr_offset_q: [0.0; 4],
                })),
            );
            self.last_attitude_tx_us = Some(now_us);
        }

        // OPEN-Q-3 Option A: withhold #32 and #33 until valid pose samples are provided.
        if let Some(local) = input.local_position
            && local_sample_is_finite(&local)
            && is_due(self.last_local_pos_tx_us, now_us, kin_interval_us)
        {
            out.push(
                self.next_frame(MavlinkMessage::LocalPositionNed(LocalPositionNedMsg {
                    time_boot_ms,
                    x: local.pos_ned_m[0],
                    y: local.pos_ned_m[1],
                    z: local.pos_ned_m[2],
                    vx: local.vel_ned_m_s[0],
                    vy: local.vel_ned_m_s[1],
                    vz: local.vel_ned_m_s[2],
                })),
            );
            self.last_local_pos_tx_us = Some(now_us);
        }

        if let Some(global) = input.global_position
            && global_sample_is_finite(&global)
            && is_due(self.last_global_pos_tx_us, now_us, global_interval_us)
        {
            out.push(
                self.next_frame(MavlinkMessage::GlobalPositionInt(GlobalPositionIntMsg {
                    time_boot_ms,
                    lat: global.lat_deg_e7,
                    lon: global.lon_deg_e7,
                    alt: global.alt_mm,
                    relative_alt: global.relative_alt_mm,
                    vx: m_s_to_cm_s_i16(global.vel_ned_m_s[0]),
                    vy: m_s_to_cm_s_i16(global.vel_ned_m_s[1]),
                    vz: m_s_to_cm_s_i16(global.vel_ned_m_s[2]),
                    hdg: global.hdg_cdeg % 36_000,
                })),
            );
            self.last_global_pos_tx_us = Some(now_us);
        }

        for msg in mission_msgs {
            out.push(self.next_frame(msg));
        }
        // Only emit periodic #42 MISSION_CURRENT on direct UDP link tiers; mesh tiers carry only
        // the bblink RF telemetry allowlist (#0, #1, #31, #32, #33, #77, #253).
        if !matches!(
            self.link_tier,
            LinkTier::MeshHighRate | LinkTier::MeshSupervisory
        ) && let Some(curr) = self.mission.poll_periodic_current(now_us)
        {
            out.push(self.next_frame(curr));
        }

        out
    }

    /// Processes a decoded, unsigned inbound [`MavlinkFrame`] at monotonic `now_us`.
    ///
    /// On [`EdgeIngress::NetworkSigned`] an unsigned frame has no effect and gets no reply.
    pub fn handle_inbound_frame(&mut self, now_us: u64, frame: &MavlinkFrame) -> InboundOutcome {
        if self.ingress == EdgeIngress::NetworkSigned {
            return InboundOutcome::none();
        }
        self.expire_teleop_deadman(now_us);
        if self.ingress == EdgeIngress::UntrustedNetworkTelemetryOnly {
            return self.deny_if_addressed(frame);
        }
        self.evaluate_trusted(now_us, frame)
    }

    /// Denies an addressed `#76 COMMAND_LONG` with `MAV_RESULT_DENIED` and drops every other
    /// frame without mutating staged mode (used on `UntrustedNetworkTelemetryOnly` and while
    /// `DirectBench` has not yet confirmed a current-boot `Loaded` domain).
    pub(crate) fn deny_if_addressed(&mut self, frame: &MavlinkFrame) -> InboundOutcome {
        if let MavlinkMessage::CommandLong(cmd) = &frame.message
            && self.targets_this_node(cmd.target_system, cmd.target_component)
        {
            let ack = self.next_frame(MavlinkMessage::CommandAck(CommandAckMsg {
                command: cmd.command,
                result: MAV_RESULT_DENIED,
                progress: 0,
                result_param2: 0,
                target_system: frame.system_id,
                target_component: frame.component_id,
            }));
            return InboundOutcome {
                command: None,
                outbound_frames: vec![ack],
                sitl_fault: None,
            };
        }
        InboundOutcome::none()
    }

    /// Processes a received frame, signed or not, at monotonic `now_us` and local signing time
    /// `now_signing_ts` (see [`signing_timestamp_from_unix_us`]).
    ///
    /// An unsigned frame takes the [`Self::handle_inbound_frame`] path. A signed frame is dropped
    /// with no reply unless this adapter holds a key, its signature verifies, the replay table
    /// accepts it and, for a start command on [`EdgeIngress::NetworkSigned`], local signing time
    /// is set, its timestamp is within [`SIGNING_START_COMMAND_MAX_OFFSET`] of `now_signing_ts`
    /// and more than that bound past the adapter's start watermark (the first set local signing
    /// time it observed); it is then evaluated under [`EdgeIngress::LoopbackTrusted`] rules. Replay state
    /// changes only for a frame that passes every check.
    pub fn handle_inbound_received(
        &mut self,
        now_us: u64,
        now_signing_ts: u64,
        rx: &ReceivedFrame,
    ) -> InboundOutcome {
        self.handle_inbound_received_checked(now_us, now_signing_ts, rx)
            .1
    }

    /// Same as [`Self::handle_inbound_received`], additionally returning whether `rx` passed
    /// ingress admission (used by `mavlink_udp` so unsigned, forged, replayed, or clock-refused
    /// frames on `NetworkSigned`, and unkeyed signed frames, never update `last_peer`).
    pub(crate) fn handle_inbound_received_checked(
        &mut self,
        now_us: u64,
        now_signing_ts: u64,
        rx: &ReceivedFrame,
    ) -> (bool, InboundOutcome) {
        // The local clock is the caller's, not the sender's: sample it before any packet check,
        // so an unsigned or forged first frame still fixes the watermark at the first set time.
        if let Some(signing) = self.signing.as_mut() {
            signing.observe_clock(now_signing_ts);
        }
        let Some(part) = &rx.signed else {
            if self.ingress == EdgeIngress::NetworkSigned {
                return (false, InboundOutcome::none());
            }
            return (true, self.handle_inbound_frame(now_us, &rx.frame));
        };
        let Some(signing) = self.signing.as_mut() else {
            return (false, InboundOutcome::none());
        };
        if !signature_verifies(&signing.key, part) {
            return (false, InboundOutcome::none());
        }
        let watermark = signing.start_watermark;
        let t = part.trailer;
        let (system_id, component_id) = (rx.frame.system_id, rx.frame.component_id);
        let Some(slot) = signing.replay.check(
            system_id,
            component_id,
            t.link_id,
            t.timestamp,
            now_signing_ts,
        ) else {
            return (false, InboundOutcome::none());
        };
        // The clock bound and the start watermark run before the replay table records the
        // frame, so a refused start neither advances its stream nor takes a slot.
        let start_refused = self.ingress == EdgeIngress::NetworkSigned
            && !self.exempt_from_start_clock_bound(&rx.frame.message)
            && (now_signing_ts == SIGNING_CLOCK_UNSET
                || t.timestamp.abs_diff(now_signing_ts) > SIGNING_START_COMMAND_MAX_OFFSET
                // `OPEN-Q-8` A: a sender may run up to the clock bound ahead of the companion, so
                // a start captured before a restart can carry up to `watermark + bound`.
                || watermark.is_none_or(|w| t.timestamp <= w + SIGNING_START_COMMAND_MAX_OFFSET));
        if start_refused {
            return (false, InboundOutcome::none());
        }
        if let Some(signing) = self.signing.as_mut() {
            signing
                .replay
                .commit(slot, system_id, component_id, t.link_id, t.timestamp);
        }
        self.expire_teleop_deadman(now_us);
        (true, self.evaluate_trusted(now_us, &rx.frame))
    }

    /// Stop commands, heartbeats, supported read-only `#148 AUTOPILOT_VERSION` queries (`#228`),
    /// and valid read-only `#21 PARAM_REQUEST_LIST` / `#20 PARAM_REQUEST_READ` queries (`#230`)
    /// skip the start-command clock bound (`OPEN-Q-4`). Every other frame, including `#23
    /// PARAM_SET` and commands this adapter does not translate, is held to it (fail closed).
    fn exempt_from_start_clock_bound(&self, message: &MavlinkMessage) -> bool {
        match message {
            MavlinkMessage::Heartbeat(_) | MavlinkMessage::ParamRequestList(_) => true,
            MavlinkMessage::ParamRequestRead(req) => {
                resolve_param_read_index(req.param_index, &req.param_id).is_some()
            }
            MavlinkMessage::CommandLong(cmd) => match cmd.command {
                MAV_CMD_NAV_LOITER_UNLIM => true,
                MAV_CMD_COMPONENT_ARM_DISARM => cmd.param1 == 0.0,
                MAV_CMD_DO_PAUSE_CONTINUE => all_params_finite(cmd) && cmd.param1 == 0.0,
                MAV_CMD_DO_SET_MODE => matches!(
                    decode_set_mode_param2(cmd.param2, self.domain),
                    Some(CompanionModeKind::HoldPosition | CompanionModeKind::BellyFlopPerch)
                ),
                MAV_CMD_REQUEST_MESSAGE => is_supported_autopilot_version_request(cmd),
                _ => false,
            },
            _ => false,
        }
    }

    /// The `LoopbackTrusted` rules, shared by loopback frames and verified signed frames.
    fn evaluate_trusted(&mut self, now_us: u64, frame: &MavlinkFrame) -> InboundOutcome {
        match &frame.message {
            MavlinkMessage::Heartbeat(hb) => {
                if hb.mav_type == MAV_TYPE_GCS {
                    self.last_gcs_heartbeat_us = Some(now_us);
                }
                InboundOutcome {
                    command: None,
                    outbound_frames: Vec::new(),
                    sitl_fault: None,
                }
            }
            MavlinkMessage::SetPositionTargetLocalNed(sp) => {
                let command = self.translate_position_target(now_us, sp);
                let mut outbound_frames = Vec::new();
                if command.is_some()
                    && let Some(burst) = self.mission.pause_from_takeover(now_us)
                {
                    self.mission_teleop_takeover = true;
                    outbound_frames.push(self.next_frame(burst));
                }
                InboundOutcome {
                    command,
                    outbound_frames,
                    sitl_fault: None,
                }
            }
            MavlinkMessage::CommandLong(cmd) => {
                if !self.targets_this_node(cmd.target_system, cmd.target_component) {
                    return InboundOutcome {
                        command: None,
                        outbound_frames: Vec::new(),
                        sitl_fault: None,
                    };
                }
                let (result, command, sitl_fault, extra_msgs) =
                    self.translate_command_long(now_us, cmd);
                let mut outbound_frames = Vec::with_capacity(1 + extra_msgs.len());
                outbound_frames.push(self.next_frame(MavlinkMessage::CommandAck(CommandAckMsg {
                    command: cmd.command,
                    result,
                    progress: 0,
                    result_param2: 0,
                    target_system: frame.system_id,
                    target_component: frame.component_id,
                })));
                for msg in extra_msgs {
                    outbound_frames.push(self.next_frame(msg));
                }
                InboundOutcome {
                    command,
                    outbound_frames,
                    sitl_fault,
                }
            }
            MavlinkMessage::MissionRequestList(msg) => {
                if !self.targets_this_node(msg.target_system, msg.target_component) {
                    return InboundOutcome::none();
                }
                let msgs = self
                    .mission
                    .handle_mission_request_list((frame.system_id, frame.component_id), msg);
                InboundOutcome {
                    command: None,
                    outbound_frames: msgs.into_iter().map(|m| self.next_frame(m)).collect(),
                    sitl_fault: None,
                }
            }
            MavlinkMessage::MissionCount(msg) => {
                if !self.targets_this_node(msg.target_system, msg.target_component) {
                    return InboundOutcome::none();
                }
                let msgs = self.mission.handle_mission_count(
                    now_us,
                    (frame.system_id, frame.component_id),
                    msg,
                );
                InboundOutcome {
                    command: None,
                    outbound_frames: msgs.into_iter().map(|m| self.next_frame(m)).collect(),
                    sitl_fault: None,
                }
            }
            MavlinkMessage::MissionClearAll(msg) => {
                if !self.targets_this_node(msg.target_system, msg.target_component) {
                    return InboundOutcome::none();
                }
                let msgs = self.mission.handle_mission_clear_all(
                    now_us,
                    (frame.system_id, frame.component_id),
                    msg,
                );
                InboundOutcome {
                    command: None,
                    outbound_frames: msgs.into_iter().map(|m| self.next_frame(m)).collect(),
                    sitl_fault: None,
                }
            }
            MavlinkMessage::MissionRequestInt(msg) => {
                if !self.targets_this_node(msg.target_system, msg.target_component) {
                    return InboundOutcome::none();
                }
                let msgs = self
                    .mission
                    .handle_mission_request_int((frame.system_id, frame.component_id), msg);
                InboundOutcome {
                    command: None,
                    outbound_frames: msgs.into_iter().map(|m| self.next_frame(m)).collect(),
                    sitl_fault: None,
                }
            }
            MavlinkMessage::MissionItemInt(msg) => {
                if !self.targets_this_node(msg.target_system, msg.target_component) {
                    return InboundOutcome::none();
                }
                let msgs = self.mission.handle_mission_item_int(
                    now_us,
                    (frame.system_id, frame.component_id),
                    msg,
                );
                InboundOutcome {
                    command: None,
                    outbound_frames: msgs.into_iter().map(|m| self.next_frame(m)).collect(),
                    sitl_fault: None,
                }
            }
            MavlinkMessage::ParamRequestList(msg) => {
                if !self.targets_this_node(msg.target_system, msg.target_component) {
                    return InboundOutcome::none();
                }
                let Some(values) = self.latest_param_snapshot else {
                    return InboundOutcome::none();
                };
                let outbound_frames = (0..PARAM_DESCRIPTORS.len())
                    .map(|idx| {
                        self.next_frame(MavlinkMessage::ParamValue(project_param_value(
                            idx, &values,
                        )))
                    })
                    .collect();
                InboundOutcome {
                    command: None,
                    outbound_frames,
                    sitl_fault: None,
                }
            }
            MavlinkMessage::ParamRequestRead(msg) => {
                if !self.targets_this_node(msg.target_system, msg.target_component) {
                    return InboundOutcome::none();
                }
                let (Some(idx), Some(values)) = (
                    resolve_param_read_index(msg.param_index, &msg.param_id),
                    self.latest_param_snapshot,
                ) else {
                    return InboundOutcome::none();
                };
                InboundOutcome {
                    command: None,
                    outbound_frames: vec![self.next_frame(MavlinkMessage::ParamValue(
                        project_param_value(idx, &values),
                    ))],
                    sitl_fault: None,
                }
            }
            MavlinkMessage::ParamSet(msg) => {
                if !self.targets_this_node(msg.target_system, msg.target_component) {
                    return InboundOutcome::none();
                }
                let mut outbound_frames = Vec::with_capacity(2);
                if let (Some(idx), Some(values)) = (
                    lookup_param_index_by_id(&msg.param_id),
                    self.latest_param_snapshot,
                ) {
                    outbound_frames.push(self.next_frame(MavlinkMessage::ParamValue(
                        project_param_value(idx, &values),
                    )));
                }
                outbound_frames.push(self.next_frame(MavlinkMessage::StatusText(StatusTextMsg {
                    severity: MAV_SEVERITY_WARNING,
                    text: PARAM_READ_ONLY_STATUSTEXT.to_string(),
                    id: 0,
                    chunk_seq: 0,
                })));
                InboundOutcome {
                    command: None,
                    outbound_frames,
                    sitl_fault: None,
                }
            }
            MavlinkMessage::SysStatus(_)
            | MavlinkMessage::AttitudeQuaternion(_)
            | MavlinkMessage::LocalPositionNed(_)
            | MavlinkMessage::GlobalPositionInt(_)
            | MavlinkMessage::MissionCurrent(_)
            | MavlinkMessage::MissionItemReached(_)
            | MavlinkMessage::MissionAck(_)
            | MavlinkMessage::CommandAck(_)
            | MavlinkMessage::StatusText(_)
            | MavlinkMessage::AutopilotVersion(_)
            | MavlinkMessage::ParamValue(_) => InboundOutcome::none(),
        }
    }

    const fn targets_this_node(&self, target_system: u8, target_component: u8) -> bool {
        let sys_ok = target_system == 0 || target_system == self.system_id;
        let comp_ok = target_component == 0 || target_component == self.component_id;
        sys_ok && comp_ok
    }

    fn translate_position_target(
        &mut self,
        now_us: u64,
        sp: &SetPositionTargetLocalNedMsg,
    ) -> Option<CompanionCommand> {
        if self.link_tier == LinkTier::MeshSupervisory {
            return None;
        }
        if !self.targets_this_node(sp.target_system, sp.target_component) {
            return None;
        }
        if sp.type_mask != POSITION_TARGET_VELOCITY_YAW_RATE_MASK {
            return None;
        }
        if ![sp.vx, sp.vy, sp.vz, sp.yaw_rate]
            .into_iter()
            .all(f32::is_finite)
        {
            return None;
        }

        let (vx_ned, vy_ned) = match sp.coordinate_frame {
            MAV_FRAME_LOCAL_NED => (clean_zero(sp.vx), clean_zero(sp.vy)),
            MAV_FRAME_BODY_NED => {
                let AttitudeObservation::Valid { quat_wxyz, .. } = self.fresh_attitude(now_us)
                else {
                    return None;
                };
                let (_, _, yaw_rad) = quat_to_euler_rad(quat_wxyz);
                let (sin_psi, cos_psi) = f64::from(yaw_rad).sin_cos();
                let vx_b = f64::from(sp.vx);
                let vy_b = f64::from(sp.vy);
                let vx = (vx_b * cos_psi - vy_b * sin_psi) as f32;
                let vy = (vx_b * sin_psi + vy_b * cos_psi) as f32;
                (clean_zero(vx), clean_zero(vy))
            }
            _ => return None,
        };

        let mode = CompanionMode::TeleopVelocity {
            vx_m_s: vx_ned,
            vy_m_s: vy_ned,
            vz_m_s: clean_zero(sp.vz),
            yaw_rate_rad_s: clean_zero(sp.yaw_rate),
        };
        if !mode_is_finite(&mode) {
            return None;
        }
        self.last_teleop_rx_us = Some(now_us);
        self.teleop_deadman_clamped = false;
        Some(self.stage_command(now_us, mode))
    }

    fn translate_command_long(
        &mut self,
        now_us: u64,
        cmd: &CommandLongMsg,
    ) -> (
        u8,
        Option<CompanionCommand>,
        Option<SitlFaultDirective>,
        Vec<MavlinkMessage>,
    ) {
        if !all_params_finite(cmd) {
            return (MAV_RESULT_DENIED, None, None, Vec::new());
        }
        match cmd.command {
            MAV_CMD_COMPONENT_ARM_DISARM => {
                // shortcut: deny both ARM_DISARM(1.0) and ARM_DISARM(0.0) over MAVLink UDP, upgrade when a dedicated MAVLink GCS arm/disarm design settles async MCU ack feedback and RAS-A param2=21196 forced-disarm policy (#168 uses bblink-ipc instead)
                (MAV_RESULT_DENIED, None, None, Vec::new())
            }
            MAV_CMD_NAV_LOITER_UNLIM => {
                self.last_teleop_rx_us = None;
                self.teleop_deadman_clamped = false;
                self.mission_teleop_takeover = false;
                let extra = self
                    .mission
                    .pause_from_takeover(now_us)
                    .into_iter()
                    .collect();
                let staged = self.stage_command(now_us, CompanionMode::HoldPosition);
                (MAV_RESULT_ACCEPTED, Some(staged), None, extra)
            }
            MAV_CMD_DO_SET_MODE => {
                let Some(base_flags) = exact_u8(cmd.param1) else {
                    return (MAV_RESULT_DENIED, None, None, Vec::new());
                };
                if (base_flags & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) == 0 {
                    return (MAV_RESULT_DENIED, None, None, Vec::new());
                }
                let Some(kind) = decode_set_mode_param2(cmd.param2, self.domain) else {
                    return (MAV_RESULT_DENIED, None, None, Vec::new());
                };
                self.teleop_deadman_clamped = false;
                let mut extra = Vec::new();
                if kind == CompanionModeKind::TeleopVelocity {
                    self.last_teleop_rx_us = Some(now_us);
                    if let Some(burst) = self.mission.pause_from_takeover(now_us) {
                        self.mission_teleop_takeover = true;
                        extra.push(burst);
                    }
                } else {
                    self.last_teleop_rx_us = None;
                    self.mission_teleop_takeover = false;
                    if let Some(burst) = self.mission.pause_from_takeover(now_us) {
                        extra.push(burst);
                    }
                }
                let staged = self.stage_command(now_us, kind.into_zeroed_mode());
                (MAV_RESULT_ACCEPTED, Some(staged), None, extra)
            }
            MAV_CMD_MISSION_START => {
                if !self.mission_execution_supported() {
                    return (MAV_RESULT_DENIED, None, None, Vec::new());
                }
                let Some(pose_ne_m) = self.fresh_run_pose(now_us) else {
                    return (MAV_RESULT_DENIED, None, None, Vec::new());
                };
                match self.mission.start(
                    now_us,
                    cmd.param1,
                    cmd.param2,
                    [cmd.param3, cmd.param4, cmd.param5, cmd.param6, cmd.param7],
                    pose_ne_m,
                    self.domain,
                ) {
                    Ok((mode, extra)) => {
                        self.last_teleop_rx_us = None;
                        self.teleop_deadman_clamped = false;
                        self.mission_teleop_takeover = false;
                        let staged = self.stage_command(now_us, mode);
                        (MAV_RESULT_ACCEPTED, Some(staged), None, extra)
                    }
                    Err(code) => (code, None, None, Vec::new()),
                }
            }
            MAV_CMD_DO_PAUSE_CONTINUE => {
                if !self.mission_execution_supported() {
                    return (MAV_RESULT_DENIED, None, None, Vec::new());
                }
                if cmd.param1 == 0.0 {
                    match self.mission.pause(now_us) {
                        Ok((mode, extra)) => {
                            self.last_teleop_rx_us = None;
                            self.teleop_deadman_clamped = false;
                            self.mission_teleop_takeover = false;
                            let staged = self.stage_command(now_us, mode);
                            (MAV_RESULT_ACCEPTED, Some(staged), None, extra)
                        }
                        Err(code) => (code, None, None, Vec::new()),
                    }
                } else if cmd.param1 == 1.0 {
                    let Some(pose_ne_m) = self.fresh_run_pose(now_us) else {
                        return (MAV_RESULT_DENIED, None, None, Vec::new());
                    };
                    match self.mission.resume(now_us, pose_ne_m, self.domain) {
                        Ok((mode, extra)) => {
                            self.last_teleop_rx_us = None;
                            self.teleop_deadman_clamped = false;
                            self.mission_teleop_takeover = false;
                            let staged = self.stage_command(now_us, mode);
                            (MAV_RESULT_ACCEPTED, Some(staged), None, extra)
                        }
                        Err(code) => (code, None, None, Vec::new()),
                    }
                } else {
                    (MAV_RESULT_DENIED, None, None, Vec::new())
                }
            }
            MAV_CMD_DO_SET_MISSION_CURRENT => {
                if !self.mission_execution_supported() {
                    return (MAV_RESULT_DENIED, None, None, Vec::new());
                }
                let pose_ne_m = self.fresh_pose_2d(now_us);
                match self.mission.set_current(
                    now_us,
                    cmd.param1,
                    cmd.param2,
                    pose_ne_m,
                    self.domain,
                ) {
                    Ok((updated_mode, extra)) => {
                        let staged = updated_mode.map(|m| self.stage_command(now_us, m));
                        (MAV_RESULT_ACCEPTED, staged, None, extra)
                    }
                    Err(code) => (code, None, None, Vec::new()),
                }
            }
            MAV_CMD_REQUEST_MESSAGE => {
                let Some(msg_id) = exact_mavlink_msg_id(cmd.param1) else {
                    return (MAV_RESULT_DENIED, None, None, Vec::new());
                };
                if msg_id == MSG_ID_AUTOPILOT_VERSION {
                    if is_supported_autopilot_version_request(cmd) {
                        (
                            MAV_RESULT_ACCEPTED,
                            None,
                            None,
                            vec![MavlinkMessage::AutopilotVersion(
                                self.autopilot_version_msg(),
                            )],
                        )
                    } else {
                        (MAV_RESULT_DENIED, None, None, Vec::new())
                    }
                } else {
                    (MAV_RESULT_UNSUPPORTED, None, None, Vec::new())
                }
            }
            MAV_CMD_USER_1 => {
                // Fault injection is a loopback SITL tool: a verified signed network frame is
                // judged by loopback rules but never reaches it.
                if self.link_tier != LinkTier::SitlLocal
                    || self.ingress != EdgeIngress::LoopbackTrusted
                {
                    return (MAV_RESULT_DENIED, None, None, Vec::new());
                }
                let Some(trunk_blackout_ms) = exact_u32_ms(cmd.param1) else {
                    return (MAV_RESULT_DENIED, None, None, Vec::new());
                };
                let (Some(crsf_override_active), Some(arm_switch_high)) =
                    (sitl_switch_param(cmd.param2), sitl_switch_param(cmd.param5))
                else {
                    return (MAV_RESULT_DENIED, None, None, Vec::new());
                };
                let directive = SitlFaultDirective {
                    trunk_blackout_ms,
                    crsf_override_active,
                    drift_ned_m_s: [clean_zero(cmd.param3), clean_zero(cmd.param4)],
                    arm_switch_high,
                };
                (MAV_RESULT_ACCEPTED, None, Some(directive), Vec::new())
            }
            _ => (MAV_RESULT_UNSUPPORTED, None, None, Vec::new()),
        }
    }

    fn autopilot_version_capabilities(&self) -> u64 {
        let mut caps = MAV_PROTOCOL_CAPABILITY_MAVLINK2
            | MAV_PROTOCOL_CAPABILITY_MISSION_INT
            | MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST;
        let is_rigid = matches!(
            self.domain,
            VehicleDomain::Quadcopter | VehicleDomain::Rover | VehicleDomain::SurfaceBoat
        );
        if is_rigid && self.link_tier != LinkTier::MeshSupervisory {
            caps |= MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED;
        }
        caps
    }

    fn autopilot_version_msg(&self) -> AutopilotVersionMsg {
        AutopilotVersionMsg {
            capabilities: self.autopilot_version_capabilities(),
            uid: 0,
            flight_sw_version: BBSTACK_SW_VERSION_PACKED,
            middleware_sw_version: BBSTACK_SW_VERSION_PACKED,
            os_sw_version: 0,
            board_version: 0,
            vendor_id: 0,
            product_id: 0,
            flight_custom_version: self.latest_mcu_build_id.map_or([0u8; 8], u64::to_le_bytes),
            middleware_custom_version: WIRE_BUILD_ID.to_le_bytes(),
            os_custom_version: [0u8; 8],
            uid2: [0u8; 18],
        }
    }
}

/// Fixed `#253 STATUSTEXT` refusal text for M2.6 read-only `#23 PARAM_SET` (`16 B <= 50 B` ASCII).
const PARAM_READ_ONLY_STATUSTEXT: &str = "PARAM: read-only";

struct ParamDescriptor {
    name: &'static [u8],
    param_type: u8,
    extract: fn(&ParamSnapshotValues) -> f32,
}

/// Fixed 35-entry `<= 16 B` `param_id` projection of `BBPM` v2 `ParamBlock` / `DomainGains`
/// (`docs/architecture/mavlink-0xb1-setup-contract.md` § 3, indices `0..=34`).
const PARAM_DESCRIPTORS: [ParamDescriptor; 35] = [
    ParamDescriptor {
        name: b"CAL_GYRO0_XOFF",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gyro_bias_rad_s[0],
    },
    ParamDescriptor {
        name: b"CAL_GYRO0_YOFF",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gyro_bias_rad_s[1],
    },
    ParamDescriptor {
        name: b"CAL_GYRO0_ZOFF",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gyro_bias_rad_s[2],
    },
    ParamDescriptor {
        name: b"CAL_ACC0_XOFF",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.accel_bias_m_s2[0],
    },
    ParamDescriptor {
        name: b"CAL_ACC0_YOFF",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.accel_bias_m_s2[1],
    },
    ParamDescriptor {
        name: b"CAL_ACC0_ZOFF",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.accel_bias_m_s2[2],
    },
    ParamDescriptor {
        name: b"CAL_ACC0_XSCALE",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.accel_scale[0],
    },
    ParamDescriptor {
        name: b"CAL_ACC0_YSCALE",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.accel_scale[1],
    },
    ParamDescriptor {
        name: b"CAL_ACC0_ZSCALE",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.accel_scale[2],
    },
    ParamDescriptor {
        name: b"SYS_IMU_ROT",
        param_type: MAV_PARAM_TYPE_UINT8,
        extract: |v| f32::from(v.imu_rotation),
    },
    ParamDescriptor {
        name: b"SYS_VEH_DOMAIN",
        param_type: MAV_PARAM_TYPE_UINT8,
        extract: |v| f32::from(v.vehicle_domain),
    },
    ParamDescriptor {
        name: b"SYS_ACT_PWM_HZ",
        param_type: MAV_PARAM_TYPE_UINT16,
        extract: |v| f32::from(v.actuator_pwm_hz),
    },
    ParamDescriptor {
        name: b"SYS_RC_RX_MODE",
        param_type: MAV_PARAM_TYPE_UINT8,
        extract: |v| f32::from(v.rc_receiver_mode),
    },
    ParamDescriptor {
        name: b"SYS_RC_POLICY",
        param_type: MAV_PARAM_TYPE_UINT8,
        extract: |v| f32::from(v.rc_policy),
    },
    ParamDescriptor {
        name: b"SYS_TRUNK_BAUD",
        param_type: MAV_PARAM_TYPE_UINT8,
        extract: |v| f32::from(v.trunk_baud),
    },
    ParamDescriptor {
        name: b"QUAD_HOVER_THR",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[0],
    },
    ParamDescriptor {
        name: b"QUAD_DESC_THR",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[1],
    },
    ParamDescriptor {
        name: b"QUAD_DESC_MAX",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[2],
    },
    ParamDescriptor {
        name: b"QUAD_MAX_TILT",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[3],
    },
    ParamDescriptor {
        name: b"QUAD_MAX_YAWR",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[4],
    },
    ParamDescriptor {
        name: b"QUAD_VEL_XY_KP",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[5],
    },
    ParamDescriptor {
        name: b"QUAD_VEL_Z_KP",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[6],
    },
    ParamDescriptor {
        name: b"QUAD_ATT_KP",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[7],
    },
    ParamDescriptor {
        name: b"QUAD_RATE_RP_KP",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[8],
    },
    ParamDescriptor {
        name: b"QUAD_RATE_YAW_KP",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[9],
    },
    ParamDescriptor {
        name: b"ROVER_MAX_SPD",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[10],
    },
    ParamDescriptor {
        name: b"ROVER_MAX_YAWR",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[11],
    },
    ParamDescriptor {
        name: b"ROVER_SPD_KP",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[12],
    },
    ParamDescriptor {
        name: b"ROVER_YAWR_KP",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[13],
    },
    ParamDescriptor {
        name: b"ROVER_COURSE_KP",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[14],
    },
    ParamDescriptor {
        name: b"BOAT_MAX_SURGE",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[15],
    },
    ParamDescriptor {
        name: b"BOAT_MAX_YAWR",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[16],
    },
    ParamDescriptor {
        name: b"BOAT_SURGE_KP",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[17],
    },
    ParamDescriptor {
        name: b"BOAT_YAWR_KP",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[18],
    },
    ParamDescriptor {
        name: b"BOAT_LAT_TRIM_KP",
        param_type: MAV_PARAM_TYPE_REAL32,
        extract: |v| v.gains[19],
    },
];

fn lookup_param_index_by_id(raw: &[u8; MAX_PARAM_ID_LEN]) -> Option<usize> {
    let len = raw.iter().position(|&b| b == 0).unwrap_or(MAX_PARAM_ID_LEN);
    let needle = &raw[..len];
    PARAM_DESCRIPTORS.iter().position(|d| d.name == needle)
}

fn resolve_param_read_index(param_index: i16, param_id: &[u8; MAX_PARAM_ID_LEN]) -> Option<usize> {
    if param_index == -1 {
        lookup_param_index_by_id(param_id)
    } else {
        usize::try_from(param_index)
            .ok()
            .filter(|&idx| idx < PARAM_DESCRIPTORS.len())
    }
}

fn project_param_value(idx: usize, values: &ParamSnapshotValues) -> ParamValueMsg {
    let desc = &PARAM_DESCRIPTORS[idx];
    let mut param_id = [0u8; MAX_PARAM_ID_LEN];
    param_id[..desc.name.len()].copy_from_slice(desc.name);
    ParamValueMsg {
        param_value: (desc.extract)(values),
        param_count: PARAM_DESCRIPTORS.len() as u16,
        param_index: idx as u16,
        param_id,
        param_type: desc.param_type,
    }
}

/// Decodes a `MAV_CMD_USER_1` switch parameter: `< 0` leaves the switch unchanged (`Some(None)`),
/// `0.0` is low, `1.0` is high, and any other value is invalid (`None`, answered `DENIED`).
fn sitl_switch_param(param: f32) -> Option<Option<bool>> {
    if param < 0.0 {
        Some(None)
    } else if param == 0.0 {
        Some(Some(false))
    } else if param == 1.0 {
        Some(Some(true))
    } else {
        None
    }
}

/// Decodes `MAV_CMD_DO_SET_MODE (176)` `param2` (#101): only an `f32`-exact `0xB1` custom-mode
/// word (`[31:24] == 0xB1`, matching `expected_domain`, and `companion_mode != Disarmed`, so mode
/// selection cannot bypass the `ARM_DISARM` disarm guard). Every value below `2^31` lacks the
/// magic, so a PX4-convention `main_mode` (`MANUAL = 1`, `ALTCTL = 2`, `POSCTL = 3`) never
/// aliases a `CompanionModeKind`. Every IEEE-754 `f32` in `[2^31, 2^32)` has `ULP = 256`, so
/// `[7:0] == 0x00` automatically; a sender must zero that byte itself or it can round into another mode.
fn decode_set_mode_param2(
    param2: f32,
    expected_domain: VehicleDomain,
) -> Option<CompanionModeKind> {
    if !(1.0..4_294_967_296.0).contains(&param2) || param2.fract() != 0.0 {
        return None;
    }
    let cm = decode_custom_mode(param2 as u32).ok()?;
    if cm.domain != expected_domain {
        return None;
    }
    let is_legged = matches!(
        expected_domain,
        VehicleDomain::Biped | VehicleDomain::Quadruped
    );
    match cm.companion_mode {
        CompanionModeKind::Disarmed | CompanionModeKind::LeggedJointTargets => None,
        CompanionModeKind::BellyFlopPerch => is_legged.then_some(CompanionModeKind::BellyFlopPerch),
        CompanionModeKind::TeleopVelocity | CompanionModeKind::AutonomousVelocity => {
            (!is_legged).then_some(cm.companion_mode)
        }
        CompanionModeKind::HoldPosition => Some(CompanionModeKind::HoldPosition),
    }
}

const fn is_fresh_sample(now_us: u64, sample_us: u64, timeout_us: u64) -> bool {
    matches!(now_us.checked_sub(sample_us), Some(age_us) if age_us <= timeout_us)
}

fn exact_u8(val: f32) -> Option<u8> {
    ((0.0..=255.0).contains(&val) && val.fract() == 0.0).then_some(val as u8)
}

fn exact_u32_ms(val: f32) -> Option<u32> {
    // Up to 2^24 ms (~4.66 hours) is integer-exact in IEEE-754 f32.
    ((0.0..=16_777_216.0).contains(&val) && val.fract() == 0.0).then_some(val as u32)
}

/// Decodes a `MAV_CMD_REQUEST_MESSAGE (512)` `param1` message ID: exact integer in the 24-bit
/// MAVLink v2 message-ID range `0..=0x00FF_FFFF` (`16_777_215` is integer-exact in `f32`).
fn exact_mavlink_msg_id(val: f32) -> Option<u32> {
    ((0.0..=16_777_215.0).contains(&val) && val.fract() == 0.0).then_some(val as u32)
}

/// Single shared validity predicate for `MAV_CMD_REQUEST_MESSAGE (512)` requesting
/// `#148 AUTOPILOT_VERSION`, used identically by `exempt_from_start_clock_bound` and
/// `translate_command_long`: finite parameters, `param1 == 148.0`, unused `param2..=param6 == 0.0`,
/// and `param7` selecting default (`0.0`) or requestor (`1.0`) reply routing (rejecting
/// unimplemented broadcast reply selection `2.0`).
fn is_supported_autopilot_version_request(cmd: &CommandLongMsg) -> bool {
    all_params_finite(cmd)
        && exact_mavlink_msg_id(cmd.param1) == Some(MSG_ID_AUTOPILOT_VERSION)
        && cmd.param2 == 0.0
        && cmd.param3 == 0.0
        && cmd.param4 == 0.0
        && cmd.param5 == 0.0
        && cmd.param6 == 0.0
        && (cmd.param7 == 0.0 || cmd.param7 == 1.0)
}

fn all_params_finite(cmd: &CommandLongMsg) -> bool {
    [
        cmd.param1, cmd.param2, cmd.param3, cmd.param4, cmd.param5, cmd.param6, cmd.param7,
    ]
    .into_iter()
    .all(f32::is_finite)
}

const fn is_due(last_tx_us: Option<u64>, now_us: u64, interval_us: u64) -> bool {
    match last_tx_us {
        None => true,
        Some(prev) => now_us.saturating_sub(prev) >= interval_us,
    }
}

const fn system_status_for(armed: bool, authority: ControlAuthority) -> u8 {
    if matches!(authority, ControlAuthority::McuFailsafe) {
        MAV_STATE_CRITICAL
    } else if armed {
        MAV_STATE_ACTIVE
    } else {
        MAV_STATE_STANDBY
    }
}

const fn param_fault_statustext(status: ParamLoadStatus) -> &'static str {
    match status {
        ParamLoadStatus::Loaded => "bbnav: params loaded",
        ParamLoadStatus::UnsupportedNewerVersion => "bbnav: param fault (UnsupportedNewerVersion)",
        ParamLoadStatus::CorruptUnrecovered => "bbnav: param fault (CorruptUnrecovered)",
        ParamLoadStatus::FlashReadFailed => "bbnav: param fault (FlashReadFailed)",
    }
}

fn describe_state_edge(
    prev: EmittedHeartbeatState,
    curr: EmittedHeartbeatState,
) -> Option<(u8, String)> {
    if prev == curr {
        return None;
    }
    if prev.custom.control_authority != curr.custom.control_authority {
        let severity = if matches!(curr.custom.control_authority, ControlAuthority::McuFailsafe) {
            MAV_SEVERITY_WARNING
        } else {
            MAV_SEVERITY_NOTICE
        };
        return Some((
            severity,
            format!("bbnav: authority -> {:?}", curr.custom.control_authority),
        ));
    }
    if prev.armed != curr.armed {
        let label = if curr.armed { "armed" } else { "disarmed" };
        return Some((MAV_SEVERITY_NOTICE, format!("bbnav: vehicle {label}")));
    }
    if !prev.custom.health_flags.teleop_deadman_clamped
        && curr.custom.health_flags.teleop_deadman_clamped
    {
        return Some((
            MAV_SEVERITY_WARNING,
            "bbnav: teleop 300ms deadman clamped".to_string(),
        ));
    }
    if prev.custom.companion_mode != curr.custom.companion_mode {
        return Some((
            MAV_SEVERITY_NOTICE,
            format!("bbnav: mode -> {:?}", curr.custom.companion_mode),
        ));
    }
    if prev.custom.link_tier != curr.custom.link_tier {
        return Some((
            MAV_SEVERITY_NOTICE,
            format!("bbnav: link_tier -> {:?}", curr.custom.link_tier),
        ));
    }
    Some((
        MAV_SEVERITY_NOTICE,
        format!(
            "bbnav: health flags 0x{:X} -> 0x{:X}",
            prev.custom.health_flags.to_nibble(),
            curr.custom.health_flags.to_nibble()
        ),
    ))
}

fn quat_is_usable(q: [f32; 4]) -> bool {
    BodyFeedback {
        quat_wxyz: q,
        ..BodyFeedback::level_at_rest()
    }
    .is_valid()
}

fn local_sample_is_finite(s: &LocalPositionSample) -> bool {
    s.pos_ned_m.iter().all(|v| v.is_finite()) && s.vel_ned_m_s.iter().all(|v| v.is_finite())
}

fn global_sample_is_finite(s: &GlobalPositionSample) -> bool {
    s.vel_ned_m_s.iter().all(|v| v.is_finite())
}

#[inline]
fn clean_zero(v: f32) -> f32 {
    if v == 0.0 { 0.0 } else { v }
}

fn u64_us_to_boot_ms(uptime_us: u64) -> u32 {
    u32::try_from(uptime_us / 1_000).unwrap_or(u32::MAX)
}

fn u32_to_u16_sat(v: u32) -> u16 {
    u16::try_from(v).unwrap_or(u16::MAX)
}

fn u64_to_u16_sat(v: u64) -> u16 {
    u16::try_from(v).unwrap_or(u16::MAX)
}

fn m_s_to_cm_s_i16(v_m_s: f32) -> i16 {
    if !v_m_s.is_finite() {
        return 0;
    }
    let cm_s = (f64::from(v_m_s) * 100.0).round();
    cm_s.clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16
}

#[cfg(test)]
mod tests {
    use super::*;
    use bbwire::ImuTelemetry;

    /// Independent poly-division ITU-T X.25 / `CRC-16/MCRF4XX` oracle (`poly = 0x8408` reflected,
    /// `init = 0xFFFF`, `xorout = 0x0000`) — uses bit-by-bit LFSR shift rather than production's
    /// byte-lookup nibble shift so a bug in `crc16_accumulate` is caught immediately.
    fn oracle_crc16_x25_bitwise(body: &[u8], crc_extra: u8) -> u16 {
        let mut crc: u16 = 0xFFFF;
        for &byte in body.iter().chain(std::iter::once(&crc_extra)) {
            crc ^= u16::from(byte);
            for _ in 0..8 {
                if (crc & 0x0001) != 0 {
                    crc = (crc >> 1) ^ 0x8408;
                } else {
                    crc >>= 1;
                }
            }
        }
        crc
    }

    fn build_raw_v2_packet(
        seq: u8,
        sysid: u8,
        compid: u8,
        msg_id: u32,
        payload: &[u8],
        crc_extra: u8,
    ) -> Vec<u8> {
        let mut pkt = Vec::with_capacity(MAVLINK_V2_HEADER_LEN + payload.len() + 2);
        pkt.push(MAVLINK_V2_MAGIC);
        pkt.push(payload.len() as u8);
        pkt.push(0);
        pkt.push(0);
        pkt.push(seq);
        pkt.push(sysid);
        pkt.push(compid);
        pkt.push((msg_id & 0xFF) as u8);
        pkt.push(((msg_id >> 8) & 0xFF) as u8);
        pkt.push(((msg_id >> 16) & 0xFF) as u8);
        pkt.extend_from_slice(payload);
        let crc = oracle_crc16_x25_bitwise(&pkt[1..], crc_extra);
        pkt.extend_from_slice(&crc.to_le_bytes());
        pkt
    }

    fn sample_telemetry() -> McuTelemetry {
        McuTelemetry {
            uptime_us: 2_500_000,
            domain: Some(VehicleDomain::SurfaceBoat),
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::CompanionTeleop,
            armed: true,
            arm_blockers: 0,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Sample {
                sample_mcu_us: 2_500_000,
                latest_read_ok: true,
                body_rates_rad_s: [0.02, -0.01, 0.15],
                accel_body_m_s2: [0.1, -0.05, -9.806_65],
                temp_c: 30.0,
            },
            imu_fault_count: 0,
            loop_dt_us: 995,
            max_loop_dt_us: 1_180,
            failsafe_count: 2,
            crc_error_count: 5,
            schema_mismatch_count: 0,
        }
    }

    fn set_fresh_uptime_us(telem: &mut McuTelemetry, uptime_us: u64) {
        telem.uptime_us = uptime_us;
        if let ImuTelemetry::Sample { sample_mcu_us, .. } = &mut telem.imu {
            *sample_mcu_us = uptime_us;
        }
    }

    fn sample_edge_input(link_tier: LinkTier) -> EdgeStateInput {
        let telemetry = sample_telemetry();
        EdgeStateInput {
            link_tier,
            telemetry,
            telemetry_rx_us: 0,
            attitude: AttitudeObservation::Valid {
                observed_us: 0,
                quat_wxyz: telemetry.quat_wxyz,
            },
            mainloop_load: MainloopLoad::from_busy_and_period_us(420, 1_000),
            ground_contact: GroundContact::OnGround { observed_us: 0 },
            clock_sync_locked: true,
            crsf_link_healthy: true,
            companion_trunk_healthy: true,
            last_rtt_us: Some(420),
            mcu_build_id: Some(WIRE_BUILD_ID),
            param_snapshot: None,
            local_position: Some(LocalPositionSample {
                pos_ned_m: [12.5, -4.25, 0.0],
                vel_ned_m_s: [1.8, 0.35, 0.0],
            }),
            global_position: Some(GlobalPositionSample {
                lat_deg_e7: 302_672_000,
                lon_deg_e7: -977_431_000,
                alt_mm: 150_000,
                relative_alt_mm: 0,
                vel_ned_m_s: [1.8, 0.35, 0.0],
                hdg_cdeg: 9_000,
            }),
        }
    }

    // spec: mavlink-edge / Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
    #[test]
    fn exhaustive_0xb1_custom_mode_and_vehicle_heartbeat_round_trip_and_rejections() {
        let tiers = [
            (0u32, LinkTier::SitlLocal),
            (1, LinkTier::DirectBench),
            (2, LinkTier::MeshHighRate),
            (3, LinkTier::MeshSupervisory),
        ];
        let domains = [
            (0u32, VehicleDomain::Quadcopter, MAV_TYPE_QUADROTOR),
            (1, VehicleDomain::Rover, MAV_TYPE_GROUND_ROVER),
            (2, VehicleDomain::SurfaceBoat, MAV_TYPE_SURFACE_BOAT),
            (3, VehicleDomain::Biped, MAV_TYPE_GENERIC),
            (4, VehicleDomain::Quadruped, MAV_TYPE_GENERIC),
        ];
        let modes = [
            (0u32, CompanionModeKind::Disarmed, CompanionMode::Disarmed),
            (
                1,
                CompanionModeKind::TeleopVelocity,
                CompanionMode::TeleopVelocity {
                    vx_m_s: 1.0,
                    vy_m_s: 2.0,
                    vz_m_s: 3.0,
                    yaw_rate_rad_s: 0.5,
                },
            ),
            (
                2,
                CompanionModeKind::AutonomousVelocity,
                CompanionMode::AutonomousVelocity {
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            ),
            (
                3,
                CompanionModeKind::HoldPosition,
                CompanionMode::HoldPosition,
            ),
            (
                4,
                CompanionModeKind::LeggedJointTargets,
                CompanionMode::LeggedJointTargets(bbwire::LeggedJointTargets {
                    active_mask: 0,
                    pos_le: [0; bbwire::JOINT_SLAB_BYTES],
                    vel_le: [0; bbwire::JOINT_SLAB_BYTES],
                    trq_le: [0; bbwire::JOINT_SLAB_BYTES],
                    kp_scale: [0; bbwire::MAX_JOINTS],
                    kd_scale: [0; bbwire::MAX_JOINTS],
                }),
            ),
            (
                5,
                CompanionModeKind::BellyFlopPerch,
                CompanionMode::BellyFlopPerch,
            ),
        ];
        let authorities = [
            (0u32, ControlAuthority::DirectCrsfOverride),
            (1, ControlAuthority::CompanionTeleop),
            (2, ControlAuthority::CompanionAutonomous),
            (3, ControlAuthority::McuFailsafe),
        ];

        let mut valid_count = 0usize;
        for &(t_bits, link_tier) in &tiers {
            for flags_nibble in 0u8..16 {
                let health_flags = HealthFlags {
                    clock_sync_locked: (flags_nibble & 0x01) != 0,
                    teleop_deadman_clamped: (flags_nibble & 0x02) != 0,
                    crsf_link_healthy: (flags_nibble & 0x04) != 0,
                    companion_trunk_healthy: (flags_nibble & 0x08) != 0,
                };
                for &(d_bits, domain, want_mav_type) in &domains {
                    for &(m_bits, mode_kind, sample_mode) in &modes {
                        assert_eq!(CompanionModeKind::from_mode(&sample_mode), mode_kind);
                        for &(a_bits, authority) in &authorities {
                            for armed in [false, true] {
                                valid_count += 1;
                                let cm = CustomMode {
                                    link_tier,
                                    health_flags,
                                    domain,
                                    companion_mode: mode_kind,
                                    control_authority: authority,
                                };
                                let want_word = 0xB100_0000u32
                                    | (t_bits << 20)
                                    | (u32::from(flags_nibble) << 16)
                                    | (d_bits << 12)
                                    | (m_bits << 8)
                                    | a_bits;
                                let got_word = encode_custom_mode(cm);
                                assert_eq!(got_word, want_word);
                                assert_eq!(decode_custom_mode(got_word), Ok(cm));

                                let vh_in = VehicleHeartbeat {
                                    armed,
                                    base_mode: 0x04,
                                    system_status: MAV_STATE_ACTIVE,
                                    mavlink_version: 0,
                                    custom: cm,
                                };
                                let hb = encode_vehicle_heartbeat(vh_in);
                                assert_eq!(hb.mav_type, want_mav_type);
                                assert_eq!(hb.autopilot, MAV_AUTOPILOT_GENERIC);
                                assert_eq!(hb.mavlink_version, MAVLINK_VERSION_V2);
                                assert_eq!((hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0, armed);
                                assert_ne!(hb.base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0);
                                let vh_out = decode_vehicle_heartbeat(hb).expect("valid hb");
                                assert_eq!(vh_out.armed, armed);
                                assert_eq!(vh_out.custom, cm);
                                assert_eq!(vh_out.system_status, MAV_STATE_ACTIVE);
                                assert_eq!(vh_out.mavlink_version, MAVLINK_VERSION_V2);
                            }
                        }
                    }
                }
            }
        }
        assert_eq!(valid_count, 4 * 16 * 5 * 6 * 4 * 2);

        // Exhaustive invalid magic & out-of-range nibbles/bytes:
        assert_eq!(
            decode_custom_mode(0x0000_0000),
            Err(CustomModeError::NonBbstackMagic(0x00))
        );
        assert_eq!(
            decode_custom_mode(0xB000_0000),
            Err(CustomModeError::NonBbstackMagic(0xB0))
        );
        for bad_tier in 4u8..=15 {
            let word = 0xB100_0000 | (u32::from(bad_tier) << 20);
            assert_eq!(
                decode_custom_mode(word),
                Err(CustomModeError::InvalidLinkTier(bad_tier))
            );
            assert_eq!(LinkTier::from_nibble(bad_tier), None);
        }
        for bad_domain in 5u8..=15 {
            let word = 0xB100_0000 | (u32::from(bad_domain) << 12);
            assert_eq!(
                decode_custom_mode(word),
                Err(CustomModeError::InvalidVehicleDomain(bad_domain))
            );
        }
        for bad_mode in 6u8..=15 {
            let word = 0xB100_0000 | (u32::from(bad_mode) << 8);
            assert_eq!(
                decode_custom_mode(word),
                Err(CustomModeError::InvalidCompanionMode(bad_mode))
            );
            assert_eq!(CompanionModeKind::from_nibble(bad_mode), None);
        }
        for bad_auth in [4u8, 5, 15, 16, 255] {
            let word = 0xB100_0000 | u32::from(bad_auth);
            assert_eq!(
                decode_custom_mode(word),
                Err(CustomModeError::InvalidControlAuthority(bad_auth))
            );
        }

        // Envelope violations on decode_vehicle_heartbeat:
        let base_cm = CustomMode {
            link_tier: LinkTier::SitlLocal,
            health_flags: HealthFlags::default(),
            domain: VehicleDomain::Quadcopter,
            companion_mode: CompanionModeKind::HoldPosition,
            control_authority: ControlAuthority::CompanionAutonomous,
        };
        let valid_hb = encode_vehicle_heartbeat(VehicleHeartbeat {
            armed: false,
            base_mode: 0,
            system_status: MAV_STATE_STANDBY,
            mavlink_version: MAVLINK_VERSION_V2,
            custom: base_cm,
        });
        let mut missing_flag_hb = valid_hb;
        missing_flag_hb.base_mode = 0x80;
        assert_eq!(
            decode_vehicle_heartbeat(missing_flag_hb),
            Err(CustomModeError::MissingCustomModeFlag(0x80))
        );
        let mut bad_ap_hb = valid_hb;
        bad_ap_hb.autopilot = 3; // MAV_AUTOPILOT_ARDUPILOTMEGA
        assert_eq!(
            decode_vehicle_heartbeat(bad_ap_hb),
            Err(CustomModeError::InvalidAutopilot(3))
        );
        let mut bad_type_hb = valid_hb;
        bad_type_hb.mav_type = MAV_TYPE_SURFACE_BOAT;
        assert_eq!(
            decode_vehicle_heartbeat(bad_type_hb),
            Err(CustomModeError::MismatchedMavType {
                got: MAV_TYPE_SURFACE_BOAT,
                expected: MAV_TYPE_QUADROTOR,
            })
        );
        for err in [
            CustomModeError::NonBbstackMagic(0xAA),
            CustomModeError::InvalidLinkTier(9),
            CustomModeError::InvalidVehicleDomain(7),
            CustomModeError::InvalidCompanionMode(8),
            CustomModeError::InvalidControlAuthority(6),
            CustomModeError::MissingCustomModeFlag(0),
            CustomModeError::InvalidAutopilot(12),
            CustomModeError::MismatchedMavType {
                got: 10,
                expected: 2,
            },
        ] {
            assert!(!err.to_string().is_empty());
        }
    }

    // spec: mavlink-edge / Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
    #[test]
    fn all_nine_contract_messages_match_independent_wire_oracle_zero_trimming_and_stream_resync() {
        // 1. Exact #0 HEARTBEAT golden wire oracle matching bbops/internal/mavcodec/frame_test.go:
        let hb_msg = encode_vehicle_heartbeat(VehicleHeartbeat {
            armed: true,
            base_mode: 0,
            system_status: 4,
            mavlink_version: 3,
            custom: CustomMode {
                link_tier: LinkTier::MeshHighRate,
                health_flags: HealthFlags {
                    clock_sync_locked: true,
                    teleop_deadman_clamped: false,
                    crsf_link_healthy: true,
                    companion_trunk_healthy: true,
                },
                domain: VehicleDomain::SurfaceBoat,
                companion_mode: CompanionModeKind::TeleopVelocity,
                control_authority: ControlAuthority::CompanionTeleop,
            },
        });
        let mut want_hb_payload = [0u8; 9];
        want_hb_payload[0..4].copy_from_slice(&0xB12D_2101u32.to_le_bytes());
        want_hb_payload[4] = MAV_TYPE_SURFACE_BOAT;
        want_hb_payload[5] = MAV_AUTOPILOT_GENERIC;
        want_hb_payload[6] = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_SAFETY_ARMED;
        want_hb_payload[7] = 4;
        want_hb_payload[8] = 3;
        let want_hb_wire = build_raw_v2_packet(17, 42, 1, 0, &want_hb_payload, 50);

        let hb_frame = MavlinkFrame {
            sequence: 17,
            system_id: 42,
            component_id: MAV_COMP_ID_AUTOPILOT1,
            message: MavlinkMessage::Heartbeat(hb_msg),
        };
        let got_hb_wire = encode_frame(&hb_frame).expect("encode hb");
        assert_eq!(got_hb_wire, want_hb_wire);
        assert_eq!(decode_frame(&got_hb_wire), Ok(hb_frame.clone()));

        // 2. Round-trip + independent CRC + zero-trimming verification across all 9 messages:
        let frames = vec![
            hb_frame,
            MavlinkFrame {
                sequence: 11,
                system_id: 2,
                component_id: 1,
                message: MavlinkMessage::SysStatus(SysStatusMsg {
                    sensors_present: 0x0000_FC1F,
                    sensors_enabled: 0x0000_FC1F,
                    sensors_health: 0x0000_FC1F,
                    load: 985,
                    voltage_battery: 16_800,
                    current_battery: -420,
                    drop_rate_comm: 7,
                    errors_comm: 3,
                    errors_count1: 1,
                    errors_count2: 1_390,
                    errors_count3: 740,
                    errors_count4: 9,
                    battery_remaining: 84,
                    sensors_present_extended: 0x0000_0005,
                    sensors_enabled_extended: 0x0000_0005,
                    sensors_health_extended: 0x0000_0001,
                }),
            },
            MavlinkFrame {
                sequence: 31,
                system_id: 12,
                component_id: 1,
                message: MavlinkMessage::AttitudeQuaternion(AttitudeQuaternionMsg {
                    time_boot_ms: 124_500,
                    q1: 0.707_106_77,
                    q2: 0.01,
                    q3: -0.02,
                    q4: 0.707_106_77,
                    rollspeed: 0.05,
                    pitchspeed: -0.03,
                    yawspeed: 0.22,
                    repr_offset_q: [0.0; 4], // exercises MAVLink v2 extension zero-trimming (48 -> 32 bytes)
                }),
            },
            MavlinkFrame {
                sequence: 32,
                system_id: 12,
                component_id: 1,
                message: MavlinkMessage::LocalPositionNed(LocalPositionNedMsg {
                    time_boot_ms: 125_000,
                    x: 15.25,
                    y: -8.5,
                    z: -2.0,
                    vx: 1.5,
                    vy: -0.25,
                    vz: 0.0, // exercises trailing float zero-trimming (28 -> 24 bytes)
                }),
            },
            MavlinkFrame {
                sequence: 33,
                system_id: 12,
                component_id: 1,
                message: MavlinkMessage::GlobalPositionInt(GlobalPositionIntMsg {
                    time_boot_ms: 125_200,
                    lat: 302_672_000,
                    lon: -977_431_000,
                    alt: 150_500,
                    relative_alt: 500,
                    vx: 150,
                    vy: -25,
                    vz: 10,
                    hdg: 9_000,
                }),
            },
            MavlinkFrame {
                sequence: 76,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::CommandLong(CommandLongMsg {
                    target_system: 1,
                    target_component: 1,
                    command: MAV_CMD_USER_1,
                    confirmation: 0, // exercises trailing byte zero-trimming (33 -> 32 bytes)
                    param1: 350.0,
                    param2: 1.0,
                    param3: 0.75,
                    param4: -0.5,
                    param5: 0.0,
                    param6: 0.0,
                    param7: 0.0,
                }),
            },
            MavlinkFrame {
                sequence: 77,
                system_id: 1,
                component_id: 1,
                message: MavlinkMessage::CommandAck(CommandAckMsg {
                    command: MAV_CMD_COMPONENT_ARM_DISARM,
                    result: MAV_RESULT_ACCEPTED,
                    progress: 0,
                    result_param2: 0,
                    target_system: 255,
                    target_component: 0, // exercises trailing byte zero-trimming (10 -> 9 bytes)
                }),
            },
            MavlinkFrame {
                sequence: 84,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                    time_boot_ms: 99_000,
                    target_system: 1,
                    target_component: 1,
                    coordinate_frame: MAV_FRAME_BODY_NED,
                    type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    vx: 2.0,
                    vy: -0.5,
                    vz: 0.0,
                    afx: 0.0,
                    afy: 0.0,
                    afz: 0.0,
                    yaw: 0.0,
                    yaw_rate: 0.3,
                }),
            },
            MavlinkFrame {
                sequence: 253,
                system_id: 1,
                component_id: 1,
                message: MavlinkMessage::StatusText(StatusTextMsg {
                    severity: MAV_SEVERITY_WARNING,
                    text: "bbnav: authority -> McuFailsafe".to_string(),
                    id: 0,
                    chunk_seq: 0, // exercises char[50] + v2 extension zero-trimming
                }),
            },
        ];

        for frame in &frames {
            let msg_id = frame.message.message_id();
            let (crc_extra, full_len) = message_spec(msg_id).expect("in contract");
            let wire = encode_frame(frame).expect("encode");
            assert_eq!(wire[0], MAVLINK_V2_MAGIC);
            let payload_len = wire[1] as usize;
            assert!((1..=full_len).contains(&payload_len));
            if payload_len > 1 {
                assert_ne!(
                    wire[MAVLINK_V2_HEADER_LEN + payload_len - 1],
                    0,
                    "v2 payload for #{msg_id} must trim trailing zero bytes"
                );
            }
            let want_crc =
                oracle_crc16_x25_bitwise(&wire[1..MAVLINK_V2_HEADER_LEN + payload_len], crc_extra);
            let got_crc = u16::from_le_bytes([
                wire[MAVLINK_V2_HEADER_LEN + payload_len],
                wire[MAVLINK_V2_HEADER_LEN + payload_len + 1],
            ]);
            assert_eq!(got_crc, want_crc);
            assert_eq!(decode_frame(&wire).as_ref(), Ok(frame));

            // Also verify untrimmed full-length payload decodes to the exact same struct:
            let mut untrimmed_payload = vec![0u8; full_len];
            untrimmed_payload[..payload_len]
                .copy_from_slice(&wire[MAVLINK_V2_HEADER_LEN..MAVLINK_V2_HEADER_LEN + payload_len]);
            let untrimmed_wire = build_raw_v2_packet(
                frame.sequence,
                frame.system_id,
                frame.component_id,
                msg_id,
                &untrimmed_payload,
                crc_extra,
            );
            assert_eq!(decode_frame(&untrimmed_wire).as_ref(), Ok(frame));

            // Every single bit flip in header/payload/CRC (except compat_flags byte 3? No, byte 3 IS covered by CRC!) is rejected:
            for idx in 0..wire.len() {
                let mut flipped = wire.clone();
                flipped[idx] ^= 0x01;
                assert!(
                    decode_frame(&flipped).is_err(),
                    "bit flip at byte {idx} on msg #{msg_id} must be rejected"
                );
            }
        }

        // All-zero payload trims down to exactly 1 byte (never 0 bytes) per MAVLink v2 spec:
        let all_zero_ack = MavlinkFrame {
            sequence: 0,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::CommandAck(CommandAckMsg {
                command: 0,
                result: 0,
                progress: 0,
                result_param2: 0,
                target_system: 0,
                target_component: 0,
            }),
        };
        let zero_ack_wire = encode_frame(&all_zero_ack).expect("encode zero ack");
        assert_eq!(zero_ack_wire[1], 1);
        assert_eq!(decode_frame(&zero_ack_wire), Ok(all_zero_ack));

        // 50-byte exact boundary STATUSTEXT works, 51 bytes and embedded NUL fail:
        let fifty = "A".repeat(MAX_STATUSTEXT_LEN);
        let ok_50 = MavlinkFrame {
            sequence: 1,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::StatusText(StatusTextMsg {
                severity: MAV_SEVERITY_NOTICE,
                text: fifty.clone(),
                id: 7,
                chunk_seq: 2,
            }),
        };
        let ok_50_wire = encode_frame(&ok_50).expect("50B statustext");
        assert_eq!(decode_frame(&ok_50_wire), Ok(ok_50));

        let err_51 = encode_frame(&MavlinkFrame {
            sequence: 1,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::StatusText(StatusTextMsg {
                severity: MAV_SEVERITY_NOTICE,
                text: "A".repeat(MAX_STATUSTEXT_LEN + 1),
                id: 0,
                chunk_seq: 0,
            }),
        });
        assert_eq!(
            err_51,
            Err(MavlinkError::StatusTextTooLong(MAX_STATUSTEXT_LEN + 1))
        );
        let err_nul = encode_frame(&MavlinkFrame {
            sequence: 1,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::StatusText(StatusTextMsg {
                severity: MAV_SEVERITY_NOTICE,
                text: "bad\0text".to_string(),
                id: 0,
                chunk_seq: 0,
            }),
        });
        assert_eq!(err_nul, Err(MavlinkError::StatusTextEmbeddedNul));

        // Reject invalid endpoint IDs, empty/truncated/trailing frames, incompat_flags, empty payload, overlong payload, invalid UTF-8, and out-of-contract IDs (#70 RC_CHANNELS_OVERRIDE, #21 PARAM_REQUEST_LIST, #44 MISSION_COUNT):
        assert_eq!(
            encode_frame(&MavlinkFrame {
                sequence: 0,
                system_id: 0,
                component_id: 1,
                message: MavlinkMessage::Heartbeat(hb_msg),
            }),
            Err(MavlinkError::InvalidEndpointIds {
                system_id: 0,
                component_id: 1
            })
        );
        assert_eq!(
            encode_frame(&MavlinkFrame {
                sequence: 0,
                system_id: 1,
                component_id: 0,
                message: MavlinkMessage::Heartbeat(hb_msg),
            }),
            Err(MavlinkError::InvalidEndpointIds {
                system_id: 1,
                component_id: 0
            })
        );
        assert_eq!(decode_frame(&[]), Err(MavlinkError::EmptyFrame));
        assert_eq!(
            decode_frame(&[0xFE, 9, 0, 1, 1, 0]),
            Err(MavlinkError::NonV2Magic(0xFE))
        );
        assert_eq!(
            decode_frame(&[0xFD, 1, 0, 0, 0, 1, 1, 0, 0, 0, 0]),
            Err(MavlinkError::TruncatedFrame {
                len: 11,
                expected: 12
            })
        );
        let mut with_trailing = got_hb_wire.clone();
        with_trailing.push(0x99);
        assert_eq!(
            decode_frame(&with_trailing),
            Err(MavlinkError::TrailingBytes { extra: 1 })
        );
        let mut signed_v2 = got_hb_wire.clone();
        signed_v2[2] = 0x01; // MAVLINK_IFLAG_SIGNED: the frame now needs its 13-byte trailer (#95)
        assert_eq!(
            decode_frame(&signed_v2),
            Err(MavlinkError::TruncatedFrame {
                len: 21,
                expected: 34
            })
        );
        let zero_sysid_pkt = build_raw_v2_packet(1, 0, 1, 0, &want_hb_payload, 50);
        assert_eq!(
            decode_frame(&zero_sysid_pkt),
            Err(MavlinkError::InvalidEndpointIds {
                system_id: 0,
                component_id: 1
            })
        );
        let zero_compid_pkt = build_raw_v2_packet(1, 1, 0, 0, &want_hb_payload, 50);
        assert_eq!(
            decode_frame(&zero_compid_pkt),
            Err(MavlinkError::InvalidEndpointIds {
                system_id: 1,
                component_id: 0
            })
        );
        let empty_payload_pkt = build_raw_v2_packet(1, 1, 1, 0, &[], 50);
        assert_eq!(
            decode_frame(&empty_payload_pkt),
            Err(MavlinkError::EmptyPayload { message_id: 0 })
        );
        let overlong_hb_pkt = build_raw_v2_packet(1, 1, 1, 0, &[1u8; 10], 50);
        assert_eq!(
            decode_frame(&overlong_hb_pkt),
            Err(MavlinkError::PayloadTooLong {
                message_id: 0,
                len: 10,
                max: 9
            })
        );
        let bad_utf8_pkt = build_raw_v2_packet(1, 1, 1, MSG_ID_STATUSTEXT, &[4, 0xFF, 0xFE], 83);
        assert_eq!(
            decode_frame(&bad_utf8_pkt),
            Err(MavlinkError::StatusTextInvalidUtf8)
        );

        for banned_id in [70u32, 37, 38, 39, 40, 41, 110, 256, 300, 11_000] {
            let pkt = build_raw_v2_packet(1, 255, 190, banned_id, &[1, 2, 3, 4], 99);
            assert_eq!(
                decode_frame(&pkt),
                Err(MavlinkError::UnsupportedMessageId(banned_id))
            );
        }

        // Streaming parser resynchronizes cleanly across v1 bytes, false 0xFD + bad CRC, banned #70 RC_CHANNELS_OVERRIDE, and split chunks:
        let mut stream = Vec::new();
        stream.extend_from_slice(&[0xFE, 0x09, 0x01]); // v1 garbage
        stream.extend_from_slice(&[0xFD, 0x02, 0x02, 0x00]); // unsupported incompat flag 0x02 (0x01 is signing, #95)
        stream.extend_from_slice(&got_hb_wire); // valid frame #1
        stream.extend_from_slice(&[0xFD, 0x03, 0x00, 0x00, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00]); // false 0xFD with valid frame nested right after!
        stream.extend_from_slice(&got_hb_wire); // valid frame #2 (starts inside the false frame's payload window!)
        let rc_override_pkt = build_raw_v2_packet(5, 255, 190, 70, &[0xAA; 18], 124);
        stream.extend_from_slice(&rc_override_pkt); // unsupported #70
        stream.extend_from_slice(&ok_50_wire); // valid frame #3

        let mut parser = MavlinkStreamParser::new();
        let mut decoded_ok = Vec::new();
        let mut saw_non_v2 = false;
        let mut saw_incompat = false;
        let mut saw_bad_crc = false;
        let mut saw_rc_override = false;
        for chunk in stream.chunks(7) {
            for item in parser.push_bytes(chunk) {
                match item {
                    Ok(f) => decoded_ok.push(f),
                    Err(MavlinkError::NonV2Magic(0xFE)) => saw_non_v2 = true,
                    Err(MavlinkError::UnsupportedIncompatFlags(0x02)) => saw_incompat = true,
                    Err(MavlinkError::BadChecksum { .. }) => saw_bad_crc = true,
                    Err(MavlinkError::UnsupportedMessageId(70)) => saw_rc_override = true,
                    Err(_) => {}
                }
            }
        }
        assert!(saw_non_v2);
        assert!(saw_incompat);
        assert!(saw_bad_crc);
        assert!(saw_rc_override);
        assert_eq!(decoded_ok.len(), 3);
        assert_eq!(decoded_ok[0], frames[0]);
        assert_eq!(decoded_ok[1], frames[0]);
        assert_eq!(decoded_ok[2].message.message_id(), MSG_ID_STATUSTEXT);

        for e in [
            MavlinkError::EmptyFrame,
            MavlinkError::NonV2Magic(0xFE),
            MavlinkError::TruncatedFrame {
                len: 3,
                expected: 12,
            },
            MavlinkError::TrailingBytes { extra: 2 },
            MavlinkError::UnsupportedIncompatFlags(1),
            MavlinkError::InvalidEndpointIds {
                system_id: 0,
                component_id: 0,
            },
            MavlinkError::EmptyPayload { message_id: 0 },
            MavlinkError::PayloadTooLong {
                message_id: 0,
                len: 20,
                max: 9,
            },
            MavlinkError::BadChecksum {
                message_id: 0,
                expected: 1,
                got: 2,
            },
            MavlinkError::UnsupportedMessageId(70),
            MavlinkError::SysStatusLoadOutOfRange(1_001),
            MavlinkError::StatusTextTooLong(55),
            MavlinkError::StatusTextEmbeddedNul,
            MavlinkError::StatusTextInvalidUtf8,
            MavlinkError::BatchTooLarge {
                len: 4097,
                max: 4096,
            },
        ] {
            assert!(!e.to_string().is_empty());
        }
    }

    // spec: mavlink-edge / LinkTier-aware outbound telemetry rate scheduler and edge-triggered state bursts
    #[test]
    fn outbound_scheduler_high_rate_vs_lora_stepdown_pose_gating_and_instant_edge_bursts() {
        assert!(
            MavlinkEdgeAdapter::new(
                0,
                1,
                VehicleDomain::Quadcopter,
                LinkTier::SitlLocal,
                EdgeIngress::LoopbackTrusted
            )
            .is_err()
        );
        assert!(
            MavlinkEdgeAdapter::new(
                255,
                1,
                VehicleDomain::Quadcopter,
                LinkTier::SitlLocal,
                EdgeIngress::LoopbackTrusted
            )
            .is_err()
        );
        assert!(
            MavlinkEdgeAdapter::new(
                1,
                0,
                VehicleDomain::Quadcopter,
                LinkTier::SitlLocal,
                EdgeIngress::LoopbackTrusted
            )
            .is_err()
        );

        // 1. High-rate 10.0s timeline (ticks 0..10_000_000 in 10ms = 10_000us increments):
        // Expected emissions over [0, 9_990_000]:
        //   #0 HEARTBEAT (1_000_000 us): 10 frames (0, 1s, ..., 9s)
        //   #1 SYS_STATUS (500_000 us): 20 frames
        //   #31 ATTITUDE_QUATERNION (50_000 us): 200 frames
        //   #32 LOCAL_POSITION_NED (50_000 us): 200 frames
        //   #33 GLOBAL_POSITION_INT (200_000 us): 50 frames
        //   #253 STATUSTEXT: 0 frames (no state transition)
        let mut high = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::SurfaceBoat,
            LinkTier::MeshHighRate,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("valid adapter");
        assert_eq!(high.system_id(), 1);
        assert_eq!(high.component_id(), MAV_COMP_ID_AUTOPILOT1);
        assert_eq!(high.link_tier(), LinkTier::MeshHighRate);

        let mut high_counts = [0usize; 256];
        let mut high_input = sample_edge_input(LinkTier::MeshHighRate);
        high_input.telemetry.crc_error_count = 100_000; // tests u16 saturation -> 65535
        high_input.telemetry.failsafe_count = 70_000;
        high_input.last_rtt_us = Some(90_000);
        for step in 0..1_000u64 {
            let now_us = step * 10_000;
            set_fresh_uptime_us(&mut high_input.telemetry, now_us);
            high_input.telemetry_rx_us = now_us;
            high_input.attitude = AttitudeObservation::Valid {
                observed_us: now_us,
                quat_wxyz: high_input.telemetry.quat_wxyz,
            };
            for f in high.poll_outbound(now_us, &high_input) {
                if let MavlinkMessage::SysStatus(sys) = &f.message {
                    assert_eq!(sys.load, 420);
                    assert_eq!(sys.errors_comm, u16::MAX);
                    assert_eq!(sys.errors_count1, u16::MAX);
                    assert_eq!(sys.errors_count2, 1_180);
                    assert_eq!(sys.errors_count3, u16::MAX);
                    assert_eq!(sys.errors_count4, 995);
                }
                if let MavlinkMessage::GlobalPositionInt(gp) = &f.message {
                    assert_eq!(gp.vx, 180);
                    assert_eq!(gp.vy, 35);
                    assert_eq!(gp.vz, 0);
                    assert_eq!(gp.hdg, 9_000);
                }
                high_counts[f.message.message_id() as usize] += 1;
            }
        }
        assert_eq!(high_counts[MSG_ID_HEARTBEAT as usize], 10);
        assert_eq!(high_counts[MSG_ID_SYS_STATUS as usize], 20);
        assert_eq!(high_counts[MSG_ID_ATTITUDE_QUATERNION as usize], 200);
        assert_eq!(high_counts[MSG_ID_LOCAL_POSITION_NED as usize], 200);
        assert_eq!(high_counts[MSG_ID_GLOBAL_POSITION_INT as usize], 50);
        assert_eq!(high_counts[MSG_ID_STATUSTEXT as usize], 0);

        // 2. MeshSupervisory (US915 LoRa) 10.0s timeline:
        //   #0 HEARTBEAT (1_000_000 us): 10
        //   #1 SYS_STATUS (5_000_000 us = 0.2 Hz): 2 (0s, 5s)
        //   #31, #32, #33 (1_000_000 us = 1 Hz): 10 each
        let mut lora = MavlinkEdgeAdapter::new(
            2,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::MeshSupervisory,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("valid lora adapter");
        let mut lora_counts = [0usize; 256];
        let mut lora_input = sample_edge_input(LinkTier::MeshSupervisory);
        lora_input.telemetry.domain = Some(VehicleDomain::Rover);
        for step in 0..1_000u64 {
            let now_us = step * 10_000;
            set_fresh_uptime_us(&mut lora_input.telemetry, now_us);
            lora_input.telemetry_rx_us = now_us;
            lora_input.attitude = AttitudeObservation::Valid {
                observed_us: now_us,
                quat_wxyz: lora_input.telemetry.quat_wxyz,
            };
            for f in lora.poll_outbound(now_us, &lora_input) {
                lora_counts[f.message.message_id() as usize] += 1;
            }
        }
        assert_eq!(lora_counts[MSG_ID_HEARTBEAT as usize], 10);
        assert_eq!(lora_counts[MSG_ID_SYS_STATUS as usize], 2);
        assert_eq!(lora_counts[MSG_ID_ATTITUDE_QUATERNION as usize], 10);
        assert_eq!(lora_counts[MSG_ID_LOCAL_POSITION_NED as usize], 10);
        assert_eq!(lora_counts[MSG_ID_GLOBAL_POSITION_INT as usize], 10);
        assert_eq!(lora_counts[MSG_ID_STATUSTEXT as usize], 0);

        // 3. OPEN-Q-3 Option A pose & pre-EKF attitude gating: when attitude is Unavailable (even
        // with bbpilot's [1, 0, 0, 0] placeholder in McuTelemetry) or body rates are stale/NaN, #31
        // is withheld; when local/global pose are None or non-finite, #32/#33 are withheld; and
        // MainloopLoad::UNAVAILABLE reports SYS_STATUS.load == 0 while preserving loop_dt_us in errors_count4:
        let mut bench = MavlinkEdgeAdapter::new(
            3,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("bench adapter");
        let mut unfixed = sample_edge_input(LinkTier::DirectBench);
        unfixed.telemetry.domain = Some(VehicleDomain::Quadcopter);
        unfixed.telemetry.loop_dt_us = 1_200;
        unfixed.telemetry.quat_wxyz = [1.0, 0.0, 0.0, 0.0];
        unfixed.attitude = AttitudeObservation::Unavailable;
        unfixed.mainloop_load = MainloopLoad::UNAVAILABLE;
        unfixed.local_position = None;
        unfixed.global_position = None;
        let initial = bench.poll_outbound(0, &unfixed);
        assert!(initial.iter().all(|f| {
            f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION
                && f.message.message_id() != MSG_ID_LOCAL_POSITION_NED
                && f.message.message_id() != MSG_ID_GLOBAL_POSITION_INT
        }));
        let bench_sys = initial
            .iter()
            .find_map(|f| match &f.message {
                MavlinkMessage::SysStatus(s) => Some(*s),
                _ => None,
            })
            .expect("initial SYS_STATUS");
        assert_eq!(bench_sys.load, 0);
        assert_eq!(bench_sys.errors_count4, 1_200);

        unfixed.attitude = AttitudeObservation::Valid {
            observed_us: 250_000,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        };
        unfixed.telemetry_rx_us = 250_000 - MAX_IMU_SAMPLE_AGE_US - 1; // stale body rates (+1 us past 50 ms)
        unfixed.local_position = Some(LocalPositionSample {
            pos_ned_m: [f32::NAN, 0.0, 0.0],
            vel_ned_m_s: [0.0; 3],
        });
        unfixed.global_position = Some(GlobalPositionSample {
            lat_deg_e7: 0,
            lon_deg_e7: 0,
            alt_mm: 0,
            relative_alt_mm: 0,
            vel_ned_m_s: [f32::INFINITY, 0.0, 0.0],
            hdg_cdeg: 36_000,
        });
        let nan_pose = bench.poll_outbound(250_000, &unfixed);
        assert!(nan_pose.iter().all(|f| {
            f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION
                && f.message.message_id() != MSG_ID_LOCAL_POSITION_NED
                && f.message.message_id() != MSG_ID_GLOBAL_POSITION_INT
        }));

        // Fresh telemetry_rx_us at exact +50_000 us boundary with NaN body_rates_rad_s still withholds #31,
        // then finite body_rates_rad_s emits #31:
        unfixed.attitude = AttitudeObservation::Valid {
            observed_us: 260_000,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        };
        unfixed.telemetry_rx_us = 260_000 - MAX_IMU_SAMPLE_AGE_US;
        unfixed.telemetry.imu = ImuTelemetry::Sample {
            sample_mcu_us: unfixed.telemetry.uptime_us,
            latest_read_ok: true,
            body_rates_rad_s: [0.0, f32::NAN, 0.0],
            accel_body_m_s2: [0.1, -0.05, -9.806_65],
            temp_c: 30.0,
        };
        assert!(
            bench
                .poll_outbound(260_000, &unfixed)
                .iter()
                .all(|f| f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION)
        );
        unfixed.telemetry.imu = ImuTelemetry::Sample {
            sample_mcu_us: unfixed.telemetry.uptime_us,
            latest_read_ok: true,
            body_rates_rad_s: [0.02, -0.01, 0.15],
            accel_body_m_s2: [0.1, -0.05, -9.806_65],
            temp_c: 30.0,
        };
        assert!(
            bench
                .poll_outbound(260_000, &unfixed)
                .iter()
                .any(|f| f.message.message_id() == MSG_ID_ATTITUDE_QUATERNION)
        );

        // 4. Instant mid-interval edge bursts (#0 HEARTBEAT + #253 STATUSTEXT) on authority, failsafe, arming, link_tier, and health-flag changes:
        let mut edge_input = sample_edge_input(LinkTier::SitlLocal);
        let mut edge_node = MavlinkEdgeAdapter::new(
            4,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::SurfaceBoat,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("edge node");
        let t0 = edge_node.poll_outbound(100_000, &edge_input);
        assert!(
            t0.iter()
                .any(|f| f.message.message_id() == MSG_ID_HEARTBEAT)
        );
        assert!(
            t0.iter()
                .all(|f| f.message.message_id() != MSG_ID_STATUSTEXT)
        );

        // 5 ms later (105_000 us — well inside 1s heartbeat period), flip to DirectCrsfOverride:
        edge_input.telemetry.active_authority = ControlAuthority::DirectCrsfOverride;
        let t1 = edge_node.poll_outbound(105_000, &edge_input);
        assert_eq!(t1.len(), 2);
        assert_eq!(t1[0].message.message_id(), MSG_ID_HEARTBEAT);
        assert_eq!(t1[1].message.message_id(), MSG_ID_STATUSTEXT);

        // 3 ms later (108_000 us), flip to McuFailsafe -> MAV_STATE_CRITICAL + WARNING statustext:
        edge_input.telemetry.active_authority = ControlAuthority::McuFailsafe;
        let t2 = edge_node.poll_outbound(108_000, &edge_input);
        assert_eq!(t2.len(), 2);
        match (&t2[0].message, &t2[1].message) {
            (MavlinkMessage::Heartbeat(hb), MavlinkMessage::StatusText(st)) => {
                assert_eq!(hb.system_status, MAV_STATE_CRITICAL);
                assert_eq!(st.severity, MAV_SEVERITY_WARNING);
                assert!(st.text.contains("McuFailsafe"));
            }
            other => panic!("expected Heartbeat + StatusText, got {other:?}"),
        }

        // Disarm edge at 110_000 us, LinkTier edge at 112_000 us, HealthFlags edge at 114_000 us:
        edge_input.telemetry.active_authority = ControlAuthority::CompanionTeleop;
        let _ = edge_node.poll_outbound(109_000, &edge_input);
        edge_input.telemetry.armed = false;
        let t3 = edge_node.poll_outbound(110_000, &edge_input);
        assert_eq!(t3.len(), 2);
        if let MavlinkMessage::Heartbeat(hb) = &t3[0].message {
            assert_eq!(hb.system_status, MAV_STATE_STANDBY);
            assert_eq!(hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED, 0);
        } else {
            panic!("expected Heartbeat");
        }

        edge_input.link_tier = LinkTier::DirectBench;
        let t4 = edge_node.poll_outbound(112_000, &edge_input);
        assert_eq!(t4.len(), 2);

        edge_input.companion_trunk_healthy = false;
        let t5 = edge_node.poll_outbound(114_000, &edge_input);
        assert_eq!(t5.len(), 2);
    }

    // spec: mavlink-edge / SitlLocal MAV_CMD_USER_1 synthetic arm switch parameter
    #[test]
    fn sitl_user_1_param5_drives_the_synthetic_arm_switch() {
        let user_1 = |param5: f32| MavlinkFrame {
            sequence: 0,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                target_system: 1,
                target_component: 1,
                command: MAV_CMD_USER_1,
                confirmation: 0,
                param1: 0.0,
                param2: -1.0,
                param3: 0.0,
                param4: 0.0,
                param5,
                param6: 0.0,
                param7: 0.0,
            }),
        };
        let ack_result = |out: &InboundOutcome| match out.outbound_frames[0].message {
            MavlinkMessage::CommandAck(ack) => ack.result,
            ref other => panic!("expected COMMAND_ACK, got {other:?}"),
        };
        let mut sitl = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("adapter");
        for (param5, expected) in [(-1.0, None), (0.0, Some(false)), (1.0, Some(true))] {
            let out = sitl.handle_inbound_frame(1_000, &user_1(param5));
            assert_eq!(ack_result(&out), MAV_RESULT_ACCEPTED, "param5 = {param5}");
            assert_eq!(
                out.sitl_fault.map(|d| d.arm_switch_high),
                Some(expected),
                "param5 = {param5}"
            );
        }
        let half = sitl.handle_inbound_frame(2_000, &user_1(0.5));
        assert_eq!(ack_result(&half), MAV_RESULT_DENIED);
        assert!(half.sitl_fault.is_none());

        let mut bench = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("adapter");
        let denied = bench.handle_inbound_frame(3_000, &user_1(1.0));
        assert_eq!(ack_result(&denied), MAV_RESULT_DENIED);
        assert!(denied.sitl_fault.is_none());
    }

    // spec: mavlink-edge / Bounded inbound velocity, mode, arming, and SitlLocal-only fault command translation
    #[test]
    fn inbound_body_ned_rotation_deadman_lora_lockout_nan_rejection_and_sitl_fault_gating() {
        let mut adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::SurfaceBoat,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("adapter");

        // Feed an initial attitude quaternion rotated +90 deg East yaw: q = [cos(pi/4), 0, 0, sin(pi/4)]
        let mut state = sample_edge_input(LinkTier::SitlLocal);
        let s = std::f32::consts::FRAC_1_SQRT_2;
        state.telemetry.quat_wxyz = [s, 0.0, 0.0, s];
        state.telemetry_rx_us = 1_000_000;
        state.attitude = AttitudeObservation::Valid {
            observed_us: 1_000_000,
            quat_wxyz: [s, 0.0, 0.0, s],
        };
        let _ = adapter.poll_outbound(1_000_000, &state);

        // 1. GCS HEARTBEAT (#0) records liveness, while non-GCS HEARTBEAT does not overwrite:
        let gcs_hb = MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0,
                mav_type: MAV_TYPE_GCS,
                autopilot: 8,
                base_mode: 0,
                system_status: 4,
                mavlink_version: 3,
            }),
        };
        let out_hb = adapter.handle_inbound_frame(1_010_000, &gcs_hb);
        assert!(out_hb.command.is_none());
        assert!(out_hb.outbound_frames.is_empty());
        assert_eq!(adapter.last_gcs_heartbeat_us(), Some(1_010_000));

        let peer_veh_hb = MavlinkFrame {
            sequence: 2,
            system_id: 2,
            component_id: 1,
            message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0,
                mav_type: MAV_TYPE_QUADROTOR,
                autopilot: 0,
                base_mode: 0,
                system_status: 4,
                mavlink_version: 3,
            }),
        };
        let _ = adapter.handle_inbound_frame(1_020_000, &peer_veh_hb);
        assert_eq!(adapter.last_gcs_heartbeat_us(), Some(1_010_000));

        // 2. #84 SET_POSITION_TARGET_LOCAL_NED in BODY_NED (8) at +90 deg East yaw:
        // Forward vx_body = 2.0 m/s, starboard vy_body = 0.5 m/s -> North vx_ned = -0.5, East vy_ned = +2.0:
        let body_ned_sp = MavlinkFrame {
            sequence: 3,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 1_030,
                target_system: 1,
                target_component: 1,
                coordinate_frame: MAV_FRAME_BODY_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 2.0,
                vy: 0.5,
                vz: -0.25,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.4,
            }),
        };
        let sp_out = adapter.handle_inbound_frame(1_030_000, &body_ned_sp);
        let cmd = sp_out.command.expect("accepted BODY_NED teleop");
        assert_eq!(cmd.producer_mcu_us, 1_030_000);
        assert_eq!(cmd.source_age_us, 0);
        match cmd.mode {
            CompanionMode::TeleopVelocity {
                vx_m_s,
                vy_m_s,
                vz_m_s,
                yaw_rate_rad_s,
            } => {
                assert!((vx_m_s - (-0.5)).abs() <= 1e-5, "vx_m_s={vx_m_s}");
                assert!((vy_m_s - 2.0).abs() <= 1e-5, "vy_m_s={vy_m_s}");
                assert!((vz_m_s - (-0.25)).abs() <= 1e-6);
                assert!((yaw_rate_rad_s - 0.4).abs() <= 1e-6);
            }
            other => panic!("expected TeleopVelocity, got {other:?}"),
        }

        // Reject wrong target, wrong type_mask, unsupported coordinate_frame, and NaN/Inf floats without corrupting staged_mode:
        let mut bad_sp = match &body_ned_sp.message {
            MavlinkMessage::SetPositionTargetLocalNed(m) => *m,
            _ => unreachable!(),
        };
        bad_sp.target_system = 99;
        assert!(
            adapter
                .handle_inbound_frame(
                    1_040_000,
                    &MavlinkFrame {
                        sequence: 4,
                        system_id: 255,
                        component_id: 190,
                        message: MavlinkMessage::SetPositionTargetLocalNed(bad_sp),
                    }
                )
                .command
                .is_none()
        );
        bad_sp.target_system = 1;
        bad_sp.type_mask = 0x0DF8; // position-only mask
        assert!(
            adapter
                .handle_inbound_frame(
                    1_041_000,
                    &MavlinkFrame {
                        sequence: 5,
                        system_id: 255,
                        component_id: 190,
                        message: MavlinkMessage::SetPositionTargetLocalNed(bad_sp),
                    }
                )
                .command
                .is_none()
        );
        bad_sp.type_mask = POSITION_TARGET_VELOCITY_YAW_RATE_MASK;
        bad_sp.coordinate_frame = 0; // MAV_FRAME_GLOBAL
        assert!(
            adapter
                .handle_inbound_frame(
                    1_042_000,
                    &MavlinkFrame {
                        sequence: 6,
                        system_id: 255,
                        component_id: 190,
                        message: MavlinkMessage::SetPositionTargetLocalNed(bad_sp),
                    }
                )
                .command
                .is_none()
        );
        bad_sp.coordinate_frame = MAV_FRAME_LOCAL_NED;
        for bad_float in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let mut nan_sp = bad_sp;
            nan_sp.vx = bad_float;
            assert!(
                adapter
                    .handle_inbound_frame(
                        1_043_000,
                        &MavlinkFrame {
                            sequence: 7,
                            system_id: 255,
                            component_id: 190,
                            message: MavlinkMessage::SetPositionTargetLocalNed(nan_sp),
                        }
                    )
                    .command
                    .is_none()
            );
        }

        // Boundary check on 300_000 us TELEOP_DEADMAN_US:
        // At 1_030_000 + 300_000 = 1_330_000 us (exact boundary), velocity is still active!
        assert!(!adapter.teleop_deadman_clamped());
        match adapter.current_companion_mode(1_330_000) {
            Some(CompanionMode::TeleopVelocity { vy_m_s, .. }) => {
                assert!((vy_m_s - 2.0).abs() <= 1e-5);
            }
            other => panic!("expected active TeleopVelocity at 300ms boundary, got {other:?}"),
        }
        // At 1_330_001 us (+1 us past 300ms), velocity clamps to exact [0.0; 4] and triggers instant #0 + #253 burst!
        assert_eq!(
            adapter.current_companion_mode(1_330_001),
            Some(CompanionMode::TeleopVelocity {
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            })
        );
        assert!(adapter.teleop_deadman_clamped());
        let deadman_burst = adapter.poll_outbound(1_330_001, &state);
        assert!(
            deadman_burst
                .iter()
                .any(|f| f.message.message_id() == MSG_ID_HEARTBEAT)
        );
        assert!(deadman_burst.iter().any(|f| matches!(
            &f.message,
            MavlinkMessage::StatusText(st) if st.text.contains("deadman")
        )));

        // 3. LOCAL_NED (1) clears deadman clamp, and MeshSupervisory (LoRa) locks out #84 completely:
        let local_sp = MavlinkFrame {
            sequence: 8,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 1_400,
                target_system: 0, // broadcast allowed
                target_component: 0,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 1.25,
                vy: -0.75,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: -0.1,
            }),
        };
        let local_out = adapter.handle_inbound_frame(1_400_000, &local_sp);
        assert!(local_out.command.is_some());
        assert!(!adapter.teleop_deadman_clamped());

        adapter.set_link_tier(LinkTier::MeshSupervisory);
        let lora_sp_out = adapter.handle_inbound_frame(1_410_000, &local_sp);
        assert!(
            lora_sp_out.command.is_none(),
            "#84 continuous velocity teleop must be rejected on MeshSupervisory LoRa"
        );

        // 4. #76 COMMAND_LONG -> #77 COMMAND_ACK (ARM_DISARM, NAV_LOITER_UNLIM, DO_SET_MODE f32-exact 0xB1xx_xx00, and SitlLocal-only MAV_CMD_USER_1):
        let make_cmd = |command: u16, p1: f32, p2: f32, p3: f32, p4: f32| MavlinkFrame {
            sequence: 20,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                target_system: 1,
                target_component: 1,
                command,
                confirmation: 0,
                param1: p1,
                param2: p2,
                param3: p3,
                param4: p4,
                param5: 0.0,
                param6: 0.0,
                param7: 0.0,
            }),
        };

        // Outside SitlLocal (currently MeshSupervisory), MAV_CMD_USER_1 is DENIED:
        for non_sitl in [
            LinkTier::DirectBench,
            LinkTier::MeshHighRate,
            LinkTier::MeshSupervisory,
        ] {
            adapter.set_link_tier(non_sitl);
            let denied = adapter
                .handle_inbound_frame(1_500_000, &make_cmd(MAV_CMD_USER_1, 350.0, 1.0, 0.5, -0.25));
            assert!(denied.command.is_none());
            assert!(denied.sitl_fault.is_none());
            assert_eq!(
                denied.outbound_frames[0].message,
                MavlinkMessage::CommandAck(CommandAckMsg {
                    command: MAV_CMD_USER_1,
                    result: MAV_RESULT_DENIED,
                    progress: 0,
                    result_param2: 0,
                    target_system: 255,
                    target_component: 190,
                })
            );
        }

        // In SitlLocal, MAV_CMD_USER_1 succeeds and emits SitlFaultDirective:
        adapter.set_link_tier(LinkTier::SitlLocal);
        let ok_fault = adapter
            .handle_inbound_frame(1_510_000, &make_cmd(MAV_CMD_USER_1, 350.0, 1.0, 0.75, -0.5));
        assert_eq!(
            ok_fault.sitl_fault,
            Some(SitlFaultDirective {
                trunk_blackout_ms: 350,
                crsf_override_active: Some(true),
                drift_ned_m_s: [0.75, -0.5],
                arm_switch_high: Some(false),
            })
        );
        assert_eq!(
            ok_fault.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_USER_1,
                result: MAV_RESULT_ACCEPTED,
                progress: 0,
                result_param2: 0,
                target_system: 255,
                target_component: 190,
            })
        );
        // param2 < 0 leaves CRSF override unchanged (`None`), param2 == 0 sets `Some(false)`, param2 == 2.0 is DENIED:
        assert_eq!(
            adapter
                .handle_inbound_frame(1_511_000, &make_cmd(MAV_CMD_USER_1, 0.0, -1.0, 0.0, 0.0))
                .sitl_fault
                .unwrap()
                .crsf_override_active,
            None
        );
        assert_eq!(
            adapter
                .handle_inbound_frame(1_512_000, &make_cmd(MAV_CMD_USER_1, 0.0, 0.0, 0.0, 0.0))
                .sitl_fault
                .unwrap()
                .crsf_override_active,
            Some(false)
        );
        assert!(
            adapter
                .handle_inbound_frame(1_513_000, &make_cmd(MAV_CMD_USER_1, 0.0, 2.0, 0.0, 0.0))
                .sitl_fault
                .is_none()
        );
        assert!(
            adapter
                .handle_inbound_frame(1_514_000, &make_cmd(MAV_CMD_USER_1, -5.0, 0.0, 0.0, 0.0))
                .sitl_fault
                .is_none()
        );

        // ARM_DISARM (400): OPEN-Q-4 Option A denies both param1 = 0 and param1 = 1 until the companion arm request lands (#90):
        let disarm_out = adapter.handle_inbound_frame(
            1_520_000,
            &make_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0, 0.0, 0.0),
        );
        assert!(disarm_out.command.is_none());
        assert_eq!(
            disarm_out.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_COMPONENT_ARM_DISARM,
                result: MAV_RESULT_DENIED,
                progress: 0,
                result_param2: 0,
                target_system: 255,
                target_component: 190,
            })
        );
        let arm_out = adapter.handle_inbound_frame(
            1_525_000,
            &make_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0, 0.0, 0.0),
        );
        assert!(arm_out.command.is_none());
        assert_eq!(
            arm_out.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_COMPONENT_ARM_DISARM,
                result: MAV_RESULT_DENIED,
                progress: 0,
                result_param2: 0,
                target_system: 255,
                target_component: 190,
            })
        );
        let bad_arm = adapter.handle_inbound_frame(
            1_526_000,
            &make_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 2.0, 0.0, 0.0, 0.0),
        );
        assert!(bad_arm.command.is_none());

        // DO_SET_MODE (176) with f32-exact 0xB100_2200 (SurfaceBoat AutonomousVelocity) and 0xB100_2300 (SurfaceBoat HoldPosition):
        let auto_out = adapter.handle_inbound_frame(
            1_530_000,
            &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, 0xB100_2200u32 as f32, 0.0, 0.0),
        );
        assert_eq!(
            auto_out.command.unwrap().mode,
            CompanionMode::AutonomousVelocity {
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            }
        );

        let exact_0xb1_hold = 0xB100_2300u32 as f32; // SurfaceBoat (2), HoldPosition (3), authority byte = 0x00 (f32-exact!)
        let hold_out = adapter.handle_inbound_frame(
            1_535_000,
            &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, exact_0xb1_hold, 0.0, 0.0),
        );
        assert_eq!(hold_out.command.unwrap().mode, CompanionMode::HoldPosition);

        // Wrong domain in 0xB1 word (Quadcopter 0 instead of SurfaceBoat 2) or missing CUSTOM_MODE_ENABLED flag or a small-integer param2 4.0 is DENIED:
        let wrong_domain_word = 0xB100_0300u32 as f32;
        assert!(
            adapter
                .handle_inbound_frame(
                    1_536_000,
                    &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, wrong_domain_word, 0.0, 0.0),
                )
                .command
                .is_none()
        );
        assert!(
            adapter
                .handle_inbound_frame(
                    1_537_000,
                    &make_cmd(MAV_CMD_DO_SET_MODE, 0.0, 0xB100_2100u32 as f32, 0.0, 0.0)
                )
                .command
                .is_none()
        );
        assert!(
            adapter
                .handle_inbound_frame(
                    1_538_000,
                    &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, 4.0, 0.0, 0.0)
                )
                .command
                .is_none()
        );
        // DO_SET_MODE into LeggedJointTargets (mode nibble 4) or BellyFlopPerch (mode nibble 5)
        // on a rigid domain (SurfaceBoat = 2) is denied without mutating the staged HoldPosition:
        for (idx, word) in [0xB100_2400u32, 0xB100_2500u32].into_iter().enumerate() {
            let out = adapter.handle_inbound_frame(
                1_539_000 + idx as u64,
                &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, word as f32, 0.0, 0.0),
            );
            assert!(out.command.is_none());
            assert!(matches!(
                out.outbound_frames.as_slice(),
                [MavlinkFrame {
                    message: MavlinkMessage::CommandAck(CommandAckMsg {
                        command: MAV_CMD_DO_SET_MODE,
                        result: MAV_RESULT_DENIED,
                        ..
                    }),
                    ..
                }]
            ));
            assert_eq!(
                adapter.current_companion_mode(1_539_000 + idx as u64),
                Some(CompanionMode::HoldPosition)
            );
        }

        // Cross-check all 5 domains: rigid domains deny BOTH BellyFlopPerch (5) and
        // LeggedJointTargets (4) without mutating staged HoldPosition, while legged domains
        // (Biped, Quadruped) accept BellyFlopPerch (5) and HoldPosition (3) and deny
        // LeggedJointTargets (4) and rigid velocity modes (1, 2) without mutating staged mode:
        for (domain, dom_nibble, is_legged) in [
            (VehicleDomain::Quadcopter, 0u32, false),
            (VehicleDomain::Rover, 1, false),
            (VehicleDomain::SurfaceBoat, 2, false),
            (VehicleDomain::Biped, 3, true),
            (VehicleDomain::Quadruped, 4, true),
        ] {
            let mut dom_adapter = MavlinkEdgeAdapter::new(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                domain,
                LinkTier::DirectBench,
                EdgeIngress::LoopbackTrusted,
            )
            .unwrap();
            let hold_word = 0xB100_0300u32 | (dom_nibble << 12);
            let perch_word = 0xB100_0500u32 | (dom_nibble << 12);
            let joint_word = 0xB100_0400u32 | (dom_nibble << 12);
            let teleop_word = 0xB100_0100u32 | (dom_nibble << 12);
            let auto_word = 0xB100_0200u32 | (dom_nibble << 12);

            let hold_res = dom_adapter.handle_inbound_frame(
                2_000_000,
                &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, hold_word as f32, 0.0, 0.0),
            );
            assert_eq!(hold_res.command.unwrap().mode, CompanionMode::HoldPosition);

            // JointTargets (4) is denied on all 5 domains; rigid velocity modes (1, 2) are denied on legged.
            let denied_words: &[u32] = if is_legged {
                &[joint_word, teleop_word, auto_word]
            } else {
                &[perch_word, joint_word]
            };
            for (step, &word) in denied_words.iter().enumerate() {
                let ts = 2_010_000 + (step as u64) * 10_000;
                let res = dom_adapter.handle_inbound_frame(
                    ts,
                    &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, word as f32, 0.0, 0.0),
                );
                assert!(res.command.is_none());
                assert!(matches!(
                    res.outbound_frames.as_slice(),
                    [MavlinkFrame {
                        message: MavlinkMessage::CommandAck(CommandAckMsg {
                            result: MAV_RESULT_DENIED,
                            ..
                        }),
                        ..
                    }]
                ));
                assert_eq!(
                    dom_adapter.current_companion_mode(ts),
                    Some(CompanionMode::HoldPosition)
                );
            }
            if is_legged {
                let perch_res = dom_adapter.handle_inbound_frame(
                    2_050_000,
                    &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, perch_word as f32, 0.0, 0.0),
                );
                assert_eq!(
                    perch_res.command.unwrap().mode,
                    CompanionMode::BellyFlopPerch
                );
                assert_eq!(
                    dom_adapter.current_companion_mode(2_050_000),
                    Some(CompanionMode::BellyFlopPerch)
                );
            }
        }

        // NAV_LOITER_UNLIM (17) -> HoldPosition; NaN param -> DENIED; unsupported MAV_CMD (e.g. MAV_CMD_DO_PARACHUTE = 208) -> UNSUPPORTED; unaddressed COMMAND_LONG -> ignored:
        let loiter_out = adapter.handle_inbound_frame(
            1_540_000,
            &make_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0, 0.0, 0.0),
        );
        assert_eq!(
            loiter_out.command.unwrap().mode,
            CompanionMode::HoldPosition
        );

        let nan_cmd = adapter.handle_inbound_frame(
            1_541_000,
            &make_cmd(MAV_CMD_NAV_LOITER_UNLIM, f32::NAN, 0.0, 0.0, 0.0),
        );
        assert_eq!(
            nan_cmd.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_NAV_LOITER_UNLIM,
                result: MAV_RESULT_DENIED,
                progress: 0,
                result_param2: 0,
                target_system: 255,
                target_component: 190,
            })
        );

        let unsup = adapter.handle_inbound_frame(1_542_000, &make_cmd(208, 0.0, 0.0, 0.0, 0.0));
        assert!(unsup.command.is_none());
        assert_eq!(
            unsup.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: 208,
                result: MAV_RESULT_UNSUPPORTED,
                progress: 0,
                result_param2: 0,
                target_system: 255,
                target_component: 190,
            })
        );

        let mut wrong_target_cmd = make_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0, 0.0, 0.0);
        if let MavlinkMessage::CommandLong(ref mut c) = wrong_target_cmd.message {
            c.target_system = 77;
        }
        let ignored = adapter.handle_inbound_frame(1_543_000, &wrong_target_cmd);
        assert!(ignored.outbound_frames.is_empty());
        assert!(ignored.command.is_none());
    }

    // spec: mavlink-edge / Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
    #[test]
    fn codec_and_parser_boundary_edges_match_independent_oracle() {
        // 1. encode_vehicle_heartbeat with pre-set CUSTOM_MODE_ENABLED | SAFETY_ARMED while armed=false:
        let custom = CustomMode {
            link_tier: LinkTier::DirectBench,
            health_flags: HealthFlags {
                clock_sync_locked: true,
                teleop_deadman_clamped: false,
                crsf_link_healthy: true,
                companion_trunk_healthy: true,
            },
            domain: VehicleDomain::Rover,
            companion_mode: CompanionModeKind::HoldPosition,
            control_authority: ControlAuthority::CompanionAutonomous,
        };
        let hb_disarmed = encode_vehicle_heartbeat(VehicleHeartbeat {
            armed: false,
            base_mode: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_SAFETY_ARMED,
            system_status: MAV_STATE_STANDBY,
            mavlink_version: MAVLINK_VERSION_V2,
            custom,
        });
        assert_eq!(hb_disarmed.base_mode, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED);

        // 2. #31 ATTITUDE_QUATERNION with non-zero v2 extension repr_offset_q preserves all 4 floats:
        let att_ext = MavlinkFrame {
            sequence: 19,
            system_id: 7,
            component_id: 2,
            message: MavlinkMessage::AttitudeQuaternion(AttitudeQuaternionMsg {
                time_boot_ms: 42_000,
                q1: 0.5,
                q2: -0.5,
                q3: 0.5,
                q4: 0.5,
                rollspeed: 0.1,
                pitchspeed: -0.2,
                yawspeed: 0.3,
                repr_offset_q: [0.5, -0.25, 0.125, 0.75],
            }),
        };
        let att_wire = encode_frame(&att_ext).unwrap();
        assert_eq!(att_wire[1], 48);
        assert_eq!(decode_frame(&att_wire).unwrap(), att_ext);

        // 3. 24-bit msg_id decoding across all 3 header bytes and multi-byte trailing error count:
        let multi_byte_id_pkt = build_raw_v2_packet(1, 1, 1, 0x03_02_01, &[1, 2], 0);
        assert_eq!(
            decode_frame(&multi_byte_id_pkt),
            Err(MavlinkError::UnsupportedMessageId(0x03_02_01))
        );

        let hb_frame = MavlinkFrame {
            sequence: 5,
            system_id: 7,
            component_id: 2,
            message: MavlinkMessage::Heartbeat(hb_disarmed),
        };
        let hb_wire = encode_frame(&hb_frame).unwrap();
        let mut with_three_trailing = hb_wire.clone();
        with_three_trailing.extend_from_slice(&[0xDE, 0xAD, 0xBE]);
        assert_eq!(
            decode_frame(&with_three_trailing),
            Err(MavlinkError::TrailingBytes { extra: 3 })
        );

        // 4. MavlinkStreamParser 2-byte partial header boundary + multi-byte noise/signed/CRC resync:
        let mut parser = MavlinkStreamParser::new();
        assert!(parser.push_bytes(&hb_wire[..2]).is_empty());
        assert_eq!(parser.push_bytes(&hb_wire[2..]), vec![Ok(hb_frame.clone())]);

        let mut noisy = vec![0xFE, 0x11, 0x22, 0x33];
        // Signed v2 header (incompat_flags = 0x01) followed by non-STX bytes; since #95 the header
        // is validated, and its message ID bytes (`0x00 0x00 0x01`, read from the next frame's
        // first bytes) are unsupported:
        noisy.extend_from_slice(&[0xFD, 0x02, 0x01, 0x44, 0x55]);
        // Corrupt-CRC v2 frame followed by non-STX bytes:
        noisy.extend_from_slice(&[
            0xFD, 0x02, 0x00, 0x00, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0xAA, 0xBB, 0xCC, 0xDD,
            0xEE, 0x99,
        ]);
        noisy.extend_from_slice(&hb_wire);
        let outcomes = parser.push_bytes(&noisy);
        assert_eq!(outcomes.len(), 4);
        assert_eq!(outcomes[0], Err(MavlinkError::NonV2Magic(0xFE)));
        assert_eq!(
            outcomes[1],
            Err(MavlinkError::UnsupportedMessageId(0x01_0000))
        );
        assert!(matches!(outcomes[2], Err(MavlinkError::BadChecksum { .. })));
        assert_eq!(outcomes[3], Ok(hb_frame));
    }

    // spec: mavlink-edge / Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
    // spec: mavlink-edge / LinkTier-aware outbound telemetry rate scheduler and edge-triggered state bursts
    // spec: mavlink-edge / Bounded inbound velocity, mode, arming, and SitlLocal-only fault command translation
    #[test]
    fn adapter_boundary_edges_and_seeded_sweep_match_reference() {
        assert!(!quat_is_usable([0.0, 0.0, 0.0, 0.0]));
        assert!(quat_is_usable([1.0, 0.0, 0.0, 0.0]));

        let mut adapter = MavlinkEdgeAdapter::new(
            7,
            2,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        assert_eq!(adapter.system_id(), 7);
        assert_eq!(adapter.component_id(), 2);

        // 1. Outbound saturation, battery sentinels (-1), and boot_ms conversion + u64::MAX saturation:
        let mut inp = sample_edge_input(LinkTier::SitlLocal);
        inp.telemetry.domain = Some(VehicleDomain::Rover);
        inp.telemetry.active_authority = ControlAuthority::DirectCrsfOverride;
        inp.telemetry.crc_error_count = 70_000;
        inp.telemetry.failsafe_count = 80_000;
        inp.last_rtt_us = Some(90_000);

        // Stage HoldPosition first and verify DirectCrsfOverride does NOT clobber HoldPosition:
        let loiter_frame = MavlinkFrame {
            sequence: 0,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                param1: 0.0,
                param2: 0.0,
                param3: 0.0,
                param4: 0.0,
                param5: 0.0,
                param6: 0.0,
                param7: 0.0,
                command: MAV_CMD_NAV_LOITER_UNLIM,
                target_system: 7,
                target_component: 2,
                confirmation: 0,
            }),
        };
        adapter.handle_inbound_frame(100, &loiter_frame);
        let frames0 = adapter.poll_outbound(1_000, &inp);
        let hb0 = frames0
            .iter()
            .find_map(|f| match &f.message {
                MavlinkMessage::Heartbeat(h) => Some(*h),
                _ => None,
            })
            .unwrap();
        assert_eq!(
            decode_vehicle_heartbeat(hb0).unwrap().custom.companion_mode,
            CompanionModeKind::HoldPosition
        );
        let sys0 = frames0
            .iter()
            .find_map(|f| match &f.message {
                MavlinkMessage::SysStatus(s) => Some(*s),
                _ => None,
            })
            .unwrap();
        assert_eq!(sys0.current_battery, -1);
        assert_eq!(sys0.battery_remaining, -1);
        assert_eq!(sys0.errors_comm, u16::MAX);
        assert_eq!(sys0.errors_count1, u16::MAX);
        assert_eq!(sys0.errors_count3, u16::MAX);

        let att0 = frames0
            .iter()
            .find_map(|f| match &f.message {
                MavlinkMessage::AttitudeQuaternion(a) => Some(*a),
                _ => None,
            })
            .unwrap();
        assert_eq!(att0.time_boot_ms, 2_500);

        // Saturate uptime_us -> u32::MAX at next 50 ms attitude tick:
        set_fresh_uptime_us(&mut inp.telemetry, u64::MAX);
        inp.telemetry_rx_us = 51_000;
        let frames_sat = adapter.poll_outbound(51_000, &inp);
        let att_sat = frames_sat
            .iter()
            .find_map(|f| match &f.message {
                MavlinkMessage::AttitudeQuaternion(a) => Some(*a),
                _ => None,
            })
            .unwrap();
        assert_eq!(att_sat.time_boot_ms, u32::MAX);

        // 2. State-edge STATUSTEXT coverage across mode, link_tier, health flags, and deadman clear:
        let make_cmd = |command: u16, p1: f32, p2: f32| MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                param1: p1,
                param2: p2,
                param3: 0.0,
                param4: 0.0,
                param5: 0.0,
                param6: 0.0,
                param7: 0.0,
                command,
                target_system: 7,
                target_component: 2,
                confirmation: 0,
            }),
        };
        inp.telemetry.active_authority = ControlAuthority::CompanionAutonomous;
        let _ = adapter.poll_outbound(60_000, &inp); // authority edge

        // Mode edge: HoldPosition -> AutonomousVelocity (Rover word 0xB100_1200):
        let auto_res = adapter.handle_inbound_frame(
            70_000,
            &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, 0xB100_1200u32 as f32),
        );
        assert!(auto_res.command.is_some());
        let mode_edge_frames = adapter.poll_outbound(71_000, &inp);
        assert!(mode_edge_frames.iter().any(|f| matches!(
            &f.message,
            MavlinkMessage::StatusText(s) if s.text == "bbnav: mode -> AutonomousVelocity"
        )));
        // AutonomousVelocity does NOT arm the 300 ms teleop deadman:
        let _ = adapter.poll_outbound(400_000, &inp);
        assert!(!adapter.teleop_deadman_clamped());

        // LinkTier edge: SitlLocal -> DirectBench:
        inp.link_tier = LinkTier::DirectBench;
        let tier_edge_frames = adapter.poll_outbound(410_000, &inp);
        assert!(tier_edge_frames.iter().any(|f| matches!(
            &f.message,
            MavlinkMessage::StatusText(s) if s.text == "bbnav: link_tier -> DirectBench"
        )));

        // Health-flags edge: clock_sync_locked true -> false:
        inp.clock_sync_locked = false;
        let health_edge_frames = adapter.poll_outbound(420_000, &inp);
        assert!(health_edge_frames.iter().any(|f| matches!(
            &f.message,
            MavlinkMessage::StatusText(s) if s.text.starts_with("bbnav: health flags ")
        )));

        // DO_SET_MODE(Rover TeleopVelocity word 0xB100_1100) DOES arm the 300 ms teleop deadman, and subsequent #84
        // clears deadman without re-emitting the "deadman clamped" warning:
        inp.telemetry.active_authority = ControlAuthority::CompanionTeleop;
        let _ = adapter.poll_outbound(430_000, &inp);
        assert!(
            adapter
                .handle_inbound_frame(
                    440_000,
                    &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, 0xB100_1100u32 as f32),
                )
                .command
                .is_some()
        );
        let _ = adapter.poll_outbound(441_000, &inp);
        let clamp_frames = adapter.poll_outbound(741_000, &inp);
        assert!(adapter.teleop_deadman_clamped());
        assert!(clamp_frames.iter().any(|f| matches!(
            &f.message,
            MavlinkMessage::StatusText(s) if s.text.contains("deadman clamped")
        )));

        // Asymmetric yaw = +60 deg (pi/3) BODY_NED teleop frame clears deadman and matches f64 trig:
        let half_yaw = std::f64::consts::FRAC_PI_6;
        let q_60 = [half_yaw.cos() as f32, 0.0, 0.0, half_yaw.sin() as f32];
        inp.telemetry_rx_us = 750_000;
        inp.telemetry.quat_wxyz = q_60;
        inp.attitude = AttitudeObservation::Valid {
            observed_us: 750_000,
            quat_wxyz: q_60,
        };
        let _ = adapter.poll_outbound(750_000, &inp);
        let make_sp = |frame: u8, vx: f32, vy: f32, vz: f32, yr: f32| MavlinkFrame {
            sequence: 2,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 750,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx,
                vy,
                vz,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: yr,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                target_system: 7,
                target_component: 2,
                coordinate_frame: frame,
            }),
        };
        let clear_res = adapter
            .handle_inbound_frame(751_000, &make_sp(MAV_FRAME_BODY_NED, 3.0, 2.0, -0.4, 0.25));
        let cmd = clear_res.command.unwrap();
        let expected_vx = (3.0_f64 * (std::f64::consts::FRAC_PI_3).cos()
            - 2.0_f64 * (std::f64::consts::FRAC_PI_3).sin()) as f32;
        let expected_vy = (3.0_f64 * (std::f64::consts::FRAC_PI_3).sin()
            + 2.0_f64 * (std::f64::consts::FRAC_PI_3).cos()) as f32;
        match cmd.mode {
            CompanionMode::TeleopVelocity {
                vx_m_s,
                vy_m_s,
                vz_m_s,
                yaw_rate_rad_s,
            } => {
                assert!(
                    (vx_m_s - expected_vx).abs() <= 1e-5,
                    "vx={vx_m_s} expected={expected_vx}"
                );
                assert!(
                    (vy_m_s - expected_vy).abs() <= 1e-5,
                    "vy={vy_m_s} expected={expected_vy}"
                );
                assert!((vz_m_s - (-0.4)).abs() <= 1e-6);
                assert!((yaw_rate_rad_s - 0.25).abs() <= 1e-6);
            }
            other => panic!("expected TeleopVelocity, got {other:?}"),
        }
        let post_clear_frames = adapter.poll_outbound(752_000, &inp);
        assert!(post_clear_frames.iter().any(|f| matches!(
            &f.message,
            MavlinkMessage::StatusText(s) if s.text.starts_with("bbnav: health flags ")
        )));

        // Individual NaN in each of vx, vy, vz, yaw_rate & f32::MAX overflow in BODY_NED are rejected:
        for bad_sp in [
            make_sp(MAV_FRAME_LOCAL_NED, f32::NAN, 0.0, 0.0, 0.0),
            make_sp(MAV_FRAME_LOCAL_NED, 0.0, f32::NAN, 0.0, 0.0),
            make_sp(MAV_FRAME_LOCAL_NED, 0.0, 0.0, f32::NAN, 0.0),
            make_sp(MAV_FRAME_LOCAL_NED, 0.0, 0.0, 0.0, f32::NAN),
            make_sp(MAV_FRAME_BODY_NED, f32::MAX, -f32::MAX, 0.0, 0.0),
        ] {
            assert!(
                adapter
                    .handle_inbound_frame(755_000, &bad_sp)
                    .command
                    .is_none()
            );
        }

        // 3. DO_SET_MODE & MAV_CMD_USER_1 numeric boundary validation:
        inp.link_tier = LinkTier::SitlLocal;
        let _ = adapter.poll_outbound(760_000, &inp);
        for (p1, p2) in [
            (-1.0, 0xB100_1300u32 as f32),
            (1.5, 0xB100_1300u32 as f32),
            (256.0, 0xB100_1300u32 as f32),
            (257.0, 0xB100_1300u32 as f32),
            (1.0, 1.0),
            (1.0, 2.0),
            (1.0, 3.0),
            (1.0, -1.0),
            (1.0, 0.0),
            (1.0, 0xB100_1000u32 as f32),
            (1.0, 1.5),
            (1.0, 4_294_967_296.0),
        ] {
            assert!(
                adapter
                    .handle_inbound_frame(761_000, &make_cmd(MAV_CMD_DO_SET_MODE, p1, p2))
                    .command
                    .is_none(),
                "expected DENIED for DO_SET_MODE({p1}, {p2})"
            );
        }
        let hold_res = adapter.handle_inbound_frame(
            762_000,
            &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, 0xB100_1300u32 as f32),
        );
        assert_eq!(hold_res.command.unwrap().mode, CompanionMode::HoldPosition);
        for bad_blackout in [-1.0, 1.5, 20_000_000.0] {
            let res =
                adapter.handle_inbound_frame(763_000, &make_cmd(MAV_CMD_USER_1, bad_blackout, 0.0));
            assert!(res.sitl_fault.is_none());
        }

        // 4. Deterministic SplitMix64 PRNG round-trip + chunked stream-parser sweep (128 iterations):
        let mut seed: u64 = 0xB1_2026_1124_0023;
        let mut next_u64 = || {
            seed = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = seed;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        };
        let mut stream_bytes = Vec::new();
        let mut expected_frames = Vec::new();
        for seq in 0u8..128 {
            let r = next_u64();
            let cm = CustomMode {
                link_tier: LinkTier::from_nibble((r & 3) as u8).unwrap(),
                health_flags: HealthFlags::from_nibble(((r >> 2) & 0x0F) as u8),
                domain: match (r >> 6) % 3 {
                    0 => VehicleDomain::Quadcopter,
                    1 => VehicleDomain::Rover,
                    _ => VehicleDomain::SurfaceBoat,
                },
                companion_mode: CompanionModeKind::from_nibble(((r >> 8) & 3) as u8).unwrap(),
                control_authority: match (r >> 10) & 3 {
                    0 => ControlAuthority::McuFailsafe,
                    1 => ControlAuthority::DirectCrsfOverride,
                    2 => ControlAuthority::CompanionAutonomous,
                    _ => ControlAuthority::CompanionTeleop,
                },
            };
            let word = encode_custom_mode(cm);
            assert_eq!(decode_custom_mode(word).unwrap(), cm);

            let frame = MavlinkFrame {
                sequence: seq,
                system_id: ((r >> 16) % 254 + 1) as u8,
                component_id: ((r >> 24) % 254 + 1) as u8,
                message: MavlinkMessage::Heartbeat(encode_vehicle_heartbeat(VehicleHeartbeat {
                    armed: (r & 0x8000) != 0,
                    base_mode: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    system_status: MAV_STATE_ACTIVE,
                    mavlink_version: MAVLINK_VERSION_V2,
                    custom: cm,
                })),
            };
            let wire = encode_frame(&frame).unwrap();
            let expected_crc =
                oracle_crc16_x25_bitwise(&wire[1..wire.len() - 2], CRC_EXTRA_HEARTBEAT);
            assert_eq!(
                u16::from_le_bytes([wire[wire.len() - 2], wire[wire.len() - 1]]),
                expected_crc
            );
            stream_bytes.extend_from_slice(&wire);
            expected_frames.push(Ok(frame));
        }
        let mut parser = MavlinkStreamParser::new();
        let mut decoded_stream = Vec::new();
        let mut cursor = 0usize;
        while cursor < stream_bytes.len() {
            let step = ((next_u64() % 19) + 1) as usize;
            let end = (cursor + step).min(stream_bytes.len());
            decoded_stream.extend(parser.push_bytes(&stream_bytes[cursor..end]));
            cursor = end;
        }
        assert_eq!(decoded_stream, expected_frames);
    }

    // spec: mavlink-edge / DO_SET_MODE accepts only the bbstack 0xB1 custom-mode word
    #[test]
    fn do_set_mode_denies_px4_main_modes_and_accepts_only_own_domain_0xb1_words() {
        // Oracle (#101): the 0xB1 magic sits in bits [31:24], so no `param2` below 2^31 can carry
        // it. RAS-A IOP v1.2 p.192 PX4 `main_mode` literals are MANUAL = 1, ALTCTL = 2, POSCTL = 3,
        // AUTO = 4, and its `sub_mode` values are small integers, so the 0..=255 grid covers every
        // p.192 pair. The largest f32 below 2^31 is 2^31 - 128 (ULP 128 in [2^30, 2^31)).
        const PX4_MAIN_MODES: [f32; 4] = [1.0, 2.0, 3.0, 4.0];
        const LARGEST_F32_BELOW_2_31: f32 = 2_147_483_520.0;
        assert_eq!(LARGEST_F32_BELOW_2_31 as u32, 0x7FFF_FF80);

        let mut adapter = MavlinkEdgeAdapter::new(
            1,
            1,
            VehicleDomain::SurfaceBoat,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        let cmd = |command: u16, p2: f32, p3: f32| MavlinkFrame {
            sequence: 0,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                target_system: 1,
                target_component: 1,
                command,
                confirmation: 0,
                param1: 1.0,
                param2: p2,
                param3: p3,
                param4: 0.0,
                param5: 0.0,
                param6: 0.0,
                param7: 0.0,
            }),
        };
        let ack_result = |out: &InboundOutcome| -> u8 {
            let acks: Vec<u8> = out
                .outbound_frames
                .iter()
                .filter_map(|f| match &f.message {
                    MavlinkMessage::CommandAck(a) if a.command == MAV_CMD_DO_SET_MODE => {
                        Some(a.result)
                    }
                    _ => None,
                })
                .collect();
            assert_eq!(acks.len(), 1, "exactly one DO_SET_MODE ACK expected");
            acks[0]
        };

        // Sentinel: HoldPosition staged through NAV_LOITER_UNLIM, not through DO_SET_MODE.
        let mut now_us = 1_000u64;
        assert!(
            adapter
                .handle_inbound_frame(now_us, &cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0))
                .command
                .is_some()
        );
        assert_eq!(
            adapter.current_companion_mode(now_us),
            Some(CompanionMode::HoldPosition)
        );

        let mut denied_probes: Vec<(f32, f32)> = Vec::with_capacity(256 * 256 + 8);
        for p2 in 0u16..=255 {
            for p3 in 0u16..=255 {
                denied_probes.push((f32::from(p2), f32::from(p3)));
            }
        }
        denied_probes.extend(PX4_MAIN_MODES.iter().map(|&m| (m, 0.0)));
        denied_probes.push((LARGEST_F32_BELOW_2_31, 0.0));
        // Own-domain words with the wrong domain (Quadcopter 0) or the Disarmed nibble:
        denied_probes.push((0xB100_0300u32 as f32, 0.0));
        denied_probes.push((0xB100_2000u32 as f32, 0.0));
        for (p2, p3) in denied_probes {
            now_us += 1;
            let out = adapter.handle_inbound_frame(now_us, &cmd(MAV_CMD_DO_SET_MODE, p2, p3));
            assert_eq!(
                ack_result(&out),
                MAV_RESULT_DENIED,
                "DO_SET_MODE(1, {p2}, {p3}) must be DENIED"
            );
            assert!(out.command.is_none(), "DO_SET_MODE(1, {p2}, {p3}) staged");
            assert_eq!(
                adapter.current_companion_mode(now_us),
                Some(CompanionMode::HoldPosition),
                "DO_SET_MODE(1, {p2}, {p3}) changed the staged mode"
            );
        }

        // SurfaceBoat (domain 2) words: [31:24] 0xB1, tier/flags 0x00, domain|mode, authority 0x00.
        for (word, want) in [
            (0xB100_2100u32, CompanionModeKind::TeleopVelocity),
            (0xB100_2200u32, CompanionModeKind::AutonomousVelocity),
            (0xB100_2300u32, CompanionModeKind::HoldPosition),
        ] {
            now_us += 1;
            let out =
                adapter.handle_inbound_frame(now_us, &cmd(MAV_CMD_DO_SET_MODE, word as f32, 0.0));
            assert_eq!(ack_result(&out), MAV_RESULT_ACCEPTED, "word 0x{word:08X}");
            assert_eq!(out.command.unwrap().mode, want.into_zeroed_mode());
            assert_eq!(
                adapter.current_companion_mode(now_us),
                Some(want.into_zeroed_mode())
            );
        }
    }

    // spec: mavlink-edge / Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
    #[test]
    fn all_nine_messages_match_pinned_common_xml_wire_bytes_bidirectional() {
        // Static schema-pinned MAVLink v2 wire bytes (`minimal.xml` + `common.xml` wire-reordered
        // layout + ITU-T X.25 CRC-16/MCRF4XX + CRC_EXTRA) with distinct non-zero values in every
        // field so any paired encoder+decoder field swap fails immediately.
        const FIXTURE_HB: &[u8] = &[
            0xFD, 0x09, 0x00, 0x00, 0x11, 0x2A, 0x01, 0x00, 0x00, 0x00, 0x01, 0x21, 0x2D, 0xB1,
            0x0B, 0x00, 0x81, 0x04, 0x03, 0x21, 0x60,
        ];
        const FIXTURE_SYS: &[u8] = &[
            0xFD, 0x2B, 0x00, 0x00, 0x12, 0x02, 0x01, 0x01, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01,
            0x08, 0x07, 0x06, 0x05, 0x0C, 0x0B, 0x0A, 0x09, 0xD9, 0x03, 0xA0, 0x41, 0x5C, 0xFE,
            0x11, 0x00, 0x17, 0x00, 0x1F, 0x00, 0x6E, 0x05, 0xE4, 0x02, 0x3B, 0x00, 0x54, 0x14,
            0x13, 0x12, 0x11, 0x18, 0x17, 0x16, 0x15, 0x1C, 0x1B, 0x1A, 0x19, 0x08, 0x0A,
        ];
        const FIXTURE_ATT: &[u8] = &[
            0xFD, 0x30, 0x00, 0x00, 0x13, 0x0C, 0x01, 0x1F, 0x00, 0x00, 0x54, 0xE6, 0x01, 0x00,
            0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x00, 0xBF, 0x00, 0x00, 0x80, 0x3E, 0x00, 0x00,
            0x40, 0x3F, 0x00, 0x00, 0x00, 0x3E, 0x00, 0x00, 0xC0, 0xBE, 0x00, 0x00, 0x20, 0x3F,
            0x00, 0x00, 0x80, 0x3D, 0x00, 0x00, 0x40, 0xBE, 0x00, 0x00, 0xA0, 0x3E, 0x00, 0x00,
            0x60, 0x3F, 0xA3, 0xDD,
        ];
        const FIXTURE_LPOS: &[u8] = &[
            0xFD, 0x1C, 0x00, 0x00, 0x14, 0x0C, 0x01, 0x20, 0x00, 0x00, 0x48, 0xE8, 0x01, 0x00,
            0x00, 0x00, 0x74, 0x41, 0x00, 0x00, 0x08, 0xC1, 0x00, 0x00, 0x30, 0xC0, 0x00, 0x00,
            0xC0, 0x3F, 0x00, 0x00, 0x20, 0xBF, 0x00, 0x00, 0xC0, 0x3E, 0xBA, 0xE5,
        ];
        const FIXTURE_GPOS: &[u8] = &[
            0xFD, 0x1C, 0x00, 0x00, 0x15, 0x0C, 0x01, 0x21, 0x00, 0x00, 0x10, 0xE9, 0x01, 0x00,
            0x80, 0x68, 0x0A, 0x12, 0x28, 0x96, 0xBD, 0xC5, 0xE4, 0x4B, 0x02, 0x00, 0x34, 0x30,
            0x00, 0x00, 0x96, 0x00, 0xE7, 0xFF, 0x2A, 0x00, 0x28, 0x23, 0x14, 0x10,
        ];
        const FIXTURE_CMDL: &[u8] = &[
            0xFD, 0x21, 0x00, 0x00, 0x16, 0xFF, 0xBE, 0x4C, 0x00, 0x00, 0x00, 0x00, 0xAF, 0x43,
            0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x40, 0x3F, 0x00, 0x00, 0x00, 0xBF, 0x00, 0x00,
            0x10, 0x40, 0x00, 0x00, 0x60, 0xC0, 0x00, 0x00, 0x84, 0x40, 0x22, 0x79, 0x07, 0x02,
            0x03, 0xFE, 0x06,
        ];
        const FIXTURE_ACK: &[u8] = &[
            0xFD, 0x0A, 0x00, 0x00, 0x17, 0x07, 0x02, 0x4D, 0x00, 0x00, 0x90, 0x01, 0x02, 0x4B,
            0x00, 0xFC, 0xFF, 0xFF, 0xFF, 0xBE, 0x33, 0x57,
        ];
        const FIXTURE_SPT: &[u8] = &[
            0xFD, 0x35, 0x00, 0x00, 0x18, 0xFF, 0xBE, 0x54, 0x00, 0x00, 0xB8, 0x82, 0x01, 0x00,
            0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0xC0, 0x00, 0x00, 0x60, 0x40, 0x00, 0x00,
            0x10, 0x40, 0x00, 0x00, 0x40, 0xBF, 0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x00, 0x3E,
            0x00, 0x00, 0x80, 0xBE, 0x00, 0x00, 0xC0, 0x3E, 0x00, 0x00, 0xC0, 0x3F, 0x00, 0x00,
            0x20, 0xBF, 0xC7, 0x07, 0x07, 0x02, 0x08, 0x2E, 0x5B,
        ];
        const FIXTURE_STAT: &[u8] = &[
            0xFD, 0x36, 0x00, 0x00, 0x19, 0x07, 0x02, 0xFD, 0x00, 0x00, 0x05, 0x62, 0x62, 0x6E,
            0x61, 0x76, 0x3A, 0x20, 0x6D, 0x6F, 0x64, 0x65, 0x20, 0x2D, 0x3E, 0x20, 0x48, 0x6F,
            0x6C, 0x64, 0x50, 0x6F, 0x73, 0x69, 0x74, 0x69, 0x6F, 0x6E, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x09, 0xB2, 0x22,
        ];

        let cases: [(&[u8], MavlinkFrame); 9] = [
            (
                FIXTURE_HB,
                MavlinkFrame {
                    sequence: 17,
                    system_id: 42,
                    component_id: 1,
                    message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                        custom_mode: 0xB12D_2101,
                        mav_type: MAV_TYPE_SURFACE_BOAT,
                        autopilot: MAV_AUTOPILOT_GENERIC,
                        base_mode: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_SAFETY_ARMED,
                        system_status: MAV_STATE_ACTIVE,
                        mavlink_version: MAVLINK_VERSION_V2,
                    }),
                },
            ),
            (
                FIXTURE_SYS,
                MavlinkFrame {
                    sequence: 18,
                    system_id: 2,
                    component_id: 1,
                    message: MavlinkMessage::SysStatus(SysStatusMsg {
                        sensors_present: 0x0102_0304,
                        sensors_enabled: 0x0506_0708,
                        sensors_health: 0x090A_0B0C,
                        load: 985,
                        voltage_battery: 16_800,
                        current_battery: -420,
                        drop_rate_comm: 17,
                        errors_comm: 23,
                        errors_count1: 31,
                        errors_count2: 1_390,
                        errors_count3: 740,
                        errors_count4: 59,
                        battery_remaining: 84,
                        sensors_present_extended: 0x1112_1314,
                        sensors_enabled_extended: 0x1516_1718,
                        sensors_health_extended: 0x191A_1B1C,
                    }),
                },
            ),
            (
                FIXTURE_ATT,
                MavlinkFrame {
                    sequence: 19,
                    system_id: 12,
                    component_id: 1,
                    message: MavlinkMessage::AttitudeQuaternion(AttitudeQuaternionMsg {
                        time_boot_ms: 124_500,
                        q1: 0.5,
                        q2: -0.5,
                        q3: 0.25,
                        q4: 0.75,
                        rollspeed: 0.125,
                        pitchspeed: -0.375,
                        yawspeed: 0.625,
                        repr_offset_q: [0.0625, -0.1875, 0.3125, 0.875],
                    }),
                },
            ),
            (
                FIXTURE_LPOS,
                MavlinkFrame {
                    sequence: 20,
                    system_id: 12,
                    component_id: 1,
                    message: MavlinkMessage::LocalPositionNed(LocalPositionNedMsg {
                        time_boot_ms: 125_000,
                        x: 15.25,
                        y: -8.5,
                        z: -2.75,
                        vx: 1.5,
                        vy: -0.625,
                        vz: 0.375,
                    }),
                },
            ),
            (
                FIXTURE_GPOS,
                MavlinkFrame {
                    sequence: 21,
                    system_id: 12,
                    component_id: 1,
                    message: MavlinkMessage::GlobalPositionInt(GlobalPositionIntMsg {
                        time_boot_ms: 125_200,
                        lat: 302_672_000,
                        lon: -977_431_000,
                        alt: 150_500,
                        relative_alt: 12_340,
                        vx: 150,
                        vy: -25,
                        vz: 42,
                        hdg: 9_000,
                    }),
                },
            ),
            (
                FIXTURE_CMDL,
                MavlinkFrame {
                    sequence: 22,
                    system_id: 255,
                    component_id: 190,
                    message: MavlinkMessage::CommandLong(CommandLongMsg {
                        param1: 350.0,
                        param2: 1.0,
                        param3: 0.75,
                        param4: -0.5,
                        param5: 2.25,
                        param6: -3.5,
                        param7: 4.125,
                        command: MAV_CMD_USER_1,
                        target_system: 7,
                        target_component: 2,
                        confirmation: 3,
                    }),
                },
            ),
            (
                FIXTURE_ACK,
                MavlinkFrame {
                    sequence: 23,
                    system_id: 7,
                    component_id: 2,
                    message: MavlinkMessage::CommandAck(CommandAckMsg {
                        command: MAV_CMD_COMPONENT_ARM_DISARM,
                        result: MAV_RESULT_DENIED,
                        progress: 75,
                        result_param2: -1_024,
                        target_system: 255,
                        target_component: 190,
                    }),
                },
            ),
            (
                FIXTURE_SPT,
                MavlinkFrame {
                    sequence: 24,
                    system_id: 255,
                    component_id: 190,
                    message: MavlinkMessage::SetPositionTargetLocalNed(
                        SetPositionTargetLocalNedMsg {
                            time_boot_ms: 99_000,
                            x: 1.0,
                            y: -2.0,
                            z: 3.5,
                            vx: 2.25,
                            vy: -0.75,
                            vz: 0.5,
                            afx: 0.125,
                            afy: -0.25,
                            afz: 0.375,
                            yaw: 1.5,
                            yaw_rate: -0.625,
                            type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                            target_system: 7,
                            target_component: 2,
                            coordinate_frame: MAV_FRAME_BODY_NED,
                        },
                    ),
                },
            ),
            (
                FIXTURE_STAT,
                MavlinkFrame {
                    sequence: 25,
                    system_id: 7,
                    component_id: 2,
                    message: MavlinkMessage::StatusText(StatusTextMsg {
                        severity: MAV_SEVERITY_NOTICE,
                        text: "bbnav: mode -> HoldPosition".to_string(),
                        id: 513,
                        chunk_seq: 9,
                    }),
                },
            ),
        ];

        for (pinned_bytes, expected_frame) in &cases {
            let msg_id = expected_frame.message.message_id();
            let encoded = encode_frame(expected_frame)
                .unwrap_or_else(|e| panic!("encode msg #{msg_id} failed: {e}"));
            assert_eq!(
                encoded.as_slice(),
                *pinned_bytes,
                "encode_frame wire mismatch against pinned fixture for msg #{msg_id}"
            );
            let decoded = decode_frame(pinned_bytes)
                .unwrap_or_else(|e| panic!("decode msg #{msg_id} failed: {e}"));
            assert_eq!(
                &decoded, expected_frame,
                "decode_frame struct mismatch against pinned fixture for msg #{msg_id}"
            );
        }
    }

    // spec: mavlink-edge / Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
    #[test]
    fn stream_parser_recovers_heartbeat_across_chunks_without_trusting_unverified_lengths() {
        let hb_frame = MavlinkFrame {
            sequence: 9,
            system_id: 42,
            component_id: MAV_COMP_ID_AUTOPILOT1,
            message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0xB10D_2302,
                mav_type: MAV_TYPE_SURFACE_BOAT,
                autopilot: MAV_AUTOPILOT_GENERIC,
                base_mode: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                system_status: MAV_STATE_STANDBY,
                mavlink_version: MAVLINK_VERSION_V2,
            }),
        };
        let hb_wire = encode_frame(&hb_frame).expect("encode heartbeat");

        // Damaged 10-byte v2 headers claiming large/invalid lengths immediately preceding a valid
        // 21-byte #0 HEARTBEAT (total stream length 31 bytes << 212 bytes claimed by len=200!):
        let damaged_headers: [([u8; MAVLINK_V2_HEADER_LEN], MavlinkError); 5] = [
            (
                [0xFD, 200, 0, 0, 1, 255, 190, 70, 0, 0],
                MavlinkError::UnsupportedMessageId(70),
            ),
            (
                [0xFD, 200, 0, 0, 1, 42, 1, 0, 0, 0],
                MavlinkError::PayloadTooLong {
                    message_id: 0,
                    len: 200,
                    max: 9,
                },
            ),
            (
                [0xFD, 0, 0, 0, 1, 42, 1, 0, 0, 0],
                MavlinkError::EmptyPayload { message_id: 0 },
            ),
            (
                [0xFD, 9, 0, 0, 1, 0, 1, 0, 0, 0],
                MavlinkError::InvalidEndpointIds {
                    system_id: 0,
                    component_id: 1,
                },
            ),
            (
                [0xFD, 9, 0, 0, 1, 1, 0, 0, 0, 0],
                MavlinkError::InvalidEndpointIds {
                    system_id: 1,
                    component_id: 0,
                },
            ),
        ];

        for (bad_hdr, want_err) in &damaged_headers {
            let mut boundary_parser = MavlinkStreamParser::new();
            assert!(boundary_parser.push_bytes(&bad_hdr[..9]).is_empty());
            assert_eq!(
                boundary_parser.push_bytes(&bad_hdr[9..]),
                vec![Err(want_err.clone())]
            );

            let mut stream = Vec::with_capacity(MAVLINK_V2_HEADER_LEN + hb_wire.len());
            stream.extend_from_slice(bad_hdr);
            stream.extend_from_slice(&hb_wire);
            for chunk_size in [1usize, 2, 3, 7, 10, 13, 64] {
                let mut parser = MavlinkStreamParser::new();
                let mut outcomes = Vec::new();
                for chunk in stream.chunks(chunk_size) {
                    outcomes.extend(parser.push_bytes(chunk));
                }
                assert!(
                    outcomes.contains(&Err(want_err.clone())),
                    "missing {want_err:?} for chunk_size={chunk_size}: {outcomes:?}"
                );
                let ok_frames: Vec<_> = outcomes.into_iter().filter_map(Result::ok).collect();
                assert_eq!(
                    ok_frames,
                    vec![hb_frame.clone()],
                    "failed to recover following heartbeat for {want_err:?} at chunk_size={chunk_size}"
                );
            }
        }

        // Also test an in-contract header (#31 ATTITUDE_QUATERNION, len = 32 -> frame_len = 44)
        // whose unverified body was truncated at byte 12 and followed by two 21-byte heartbeats
        // (12 + 21 + 21 = 54 >= 44 bytes):
        let mut corrupt_in_contract = vec![0xFD, 32, 0, 0, 3, 12, 1, 31, 0, 0, 0xAA, 0xBB];
        corrupt_in_contract.extend_from_slice(&hb_wire);
        corrupt_in_contract.extend_from_slice(&hb_wire);
        for chunk_size in [1usize, 3, 9, 64] {
            let mut parser = MavlinkStreamParser::new();
            let mut outcomes = Vec::new();
            for chunk in corrupt_in_contract.chunks(chunk_size) {
                outcomes.extend(parser.push_bytes(chunk));
            }
            assert!(
                outcomes
                    .iter()
                    .any(|o| matches!(o, Err(MavlinkError::BadChecksum { message_id: 31, .. })))
            );
            let ok_frames: Vec<_> = outcomes.into_iter().filter_map(Result::ok).collect();
            assert_eq!(ok_frames, vec![hb_frame.clone(), hb_frame.clone()]);
        }

        // Conversely, when X.25 CRC-16 + CRC_EXTRA=83 HAS verified the exact frame boundary on a
        // #253 STATUSTEXT packet containing an inner 0xFD byte and invalid UTF-8, the parser skips
        // the verified frame cleanly without false-syncing on the inner 0xFD byte:
        let crc_verified_bad_utf8 =
            build_raw_v2_packet(4, 1, 1, MSG_ID_STATUSTEXT, &[4, 0xFD, 0xFF, 0x01], 83);
        let mut verified_stream = crc_verified_bad_utf8;
        verified_stream.extend_from_slice(&hb_wire);
        for chunk_size in [1usize, 5, 64] {
            let mut parser = MavlinkStreamParser::new();
            let mut outcomes = Vec::new();
            for chunk in verified_stream.chunks(chunk_size) {
                outcomes.extend(parser.push_bytes(chunk));
            }
            assert_eq!(
                outcomes,
                vec![
                    Err(MavlinkError::StatusTextInvalidUtf8),
                    Ok(hb_frame.clone()),
                ]
            );
        }
    }

    /// #71: a run of `0xFD` bytes makes every byte a candidate whose `incompat_flags` (two bytes on)
    /// is nonzero. Expected outcomes are hand-derived: with `N` magic bytes followed by a heartbeat,
    /// candidates `0..N-1` read flags `0xFD`, candidate `N-1` reads the heartbeat's `len = 9` byte,
    /// then the heartbeat decodes. Work is bounded by the bytes compaction moves, which stays below
    /// one frame per call, and the buffer never reallocates.
    // spec: mavlink-edge / Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
    // spec: mavlink-edge / Bounded MavlinkStreamParser input, retained buffer, outcomes, and resynchronization work
    #[test]
    fn stream_parser_bounds_work_and_memory_on_magic_runs_fragments_and_oversized_batches() {
        let hb_frame = MavlinkFrame {
            sequence: 3,
            system_id: 7,
            component_id: MAV_COMP_ID_AUTOPILOT1,
            message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0xB10D_2302,
                mav_type: MAV_TYPE_GROUND_ROVER,
                autopilot: MAV_AUTOPILOT_GENERIC,
                base_mode: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                system_status: MAV_STATE_STANDBY,
                mavlink_version: MAVLINK_VERSION_V2,
            }),
        };
        let hb_wire = encode_frame(&hb_frame).expect("encode heartbeat");
        assert_eq!(hb_wire[1], 9);
        let capacity = MAVLINK_V2_MAX_FRAME_LEN - 1 + MAVLINK_STREAM_MAX_BATCH_BYTES;

        let expected_for_run = |n: usize| {
            let mut want: Vec<Result<MavlinkFrame, MavlinkError>> =
                vec![Err(MavlinkError::UnsupportedIncompatFlags(0xFD)); n - 1];
            want.push(Err(MavlinkError::UnsupportedIncompatFlags(9)));
            want.push(Ok(hb_frame.clone()));
            want
        };

        // Three maximal batches of magic bytes, then the heartbeat, fed at several fragmentations.
        let run_len = 3 * MAVLINK_STREAM_MAX_BATCH_BYTES;
        let mut stream = vec![MAVLINK_V2_MAGIC; run_len];
        stream.extend_from_slice(&hb_wire);
        for chunk_size in [1usize, 2, 7, 21, 267, MAVLINK_STREAM_MAX_BATCH_BYTES] {
            let mut parser = MavlinkStreamParser::new();
            assert_eq!(parser.buf.capacity(), capacity);
            let mut outcomes = Vec::new();
            let mut pushes = 0usize;
            for chunk in stream.chunks(chunk_size) {
                let retained_before = parser.buf.len();
                let shifted_before = parser.shifted_bytes;
                let batch = parser.push_bytes(chunk);
                pushes += 1;
                assert!(batch.len() <= retained_before + chunk.len());
                assert!(parser.shifted_bytes - shifted_before < MAVLINK_V2_MAX_FRAME_LEN);
                assert!(parser.buf.len() < MAVLINK_V2_MAX_FRAME_LEN);
                assert_eq!(parser.buf.capacity(), capacity, "chunk_size={chunk_size}");
                outcomes.extend(batch);
            }
            assert_eq!(
                outcomes,
                expected_for_run(run_len),
                "chunk_size={chunk_size}"
            );
            // A magic run carries at most two bytes (a candidate missing its flags byte) per call;
            // the heartbeat's own prefix is carried at most once per byte it has.
            assert!(
                parser.shifted_bytes <= 2 * pushes + hb_wire.len(),
                "chunk_size={chunk_size}: shifted {} bytes over {pushes} pushes",
                parser.shifted_bytes
            );
        }

        // One full-size batch: 4094 candidates resolve, the last two wait for their flags byte.
        let mut parser = MavlinkStreamParser::new();
        let outcomes = parser.push_bytes(&[MAVLINK_V2_MAGIC; MAVLINK_STREAM_MAX_BATCH_BYTES]);
        assert_eq!(outcomes.len(), MAVLINK_STREAM_MAX_BATCH_BYTES - 2);
        assert_eq!(parser.buf, [MAVLINK_V2_MAGIC; 2]);
        assert_eq!(parser.shifted_bytes, 2);
        let mut tail = parser.push_bytes(&hb_wire);
        tail.splice(0..0, outcomes);
        assert_eq!(tail, expected_for_run(MAVLINK_STREAM_MAX_BATCH_BYTES));

        // Oversized batch: rejected whole, and a frame split around it still decodes.
        let mut parser = MavlinkStreamParser::new();
        assert!(parser.push_bytes(&hb_wire[..5]).is_empty());
        assert_eq!(
            parser.push_bytes(&vec![0u8; MAVLINK_STREAM_MAX_BATCH_BYTES + 1]),
            vec![Err(MavlinkError::BatchTooLarge {
                len: 4097,
                max: 4096,
            })]
        );
        assert_eq!(parser.buf, hb_wire[..5]);
        assert_eq!(parser.push_bytes(&hb_wire[5..]), vec![Ok(hb_frame.clone())]);
        assert!(parser.buf.is_empty());

        // Exactly the limit is accepted: a zero-filled batch gives one non-magic error, then the
        // scan skips to the end.
        let mut parser = MavlinkStreamParser::default();
        assert_eq!(
            parser.push_bytes(&[0u8; MAVLINK_STREAM_MAX_BATCH_BYTES]),
            vec![Err(MavlinkError::NonV2Magic(0))]
        );
        assert!(parser.buf.is_empty());
        assert_eq!(parser.buf.capacity(), capacity);

        // Chunking invariance covers decoded frames, not diagnostics: noise skipped inside one
        // call reports once, the same noise split across calls reports once per call.
        let mut parser = MavlinkStreamParser::new();
        assert_eq!(
            parser.push_bytes(&[0x00, 0x00]),
            vec![Err(MavlinkError::NonV2Magic(0))]
        );
        let mut parser = MavlinkStreamParser::new();
        assert_eq!(
            parser.push_bytes(&[0x00]),
            vec![Err(MavlinkError::NonV2Magic(0))]
        );
        assert_eq!(
            parser.push_bytes(&[0x00]),
            vec![Err(MavlinkError::NonV2Magic(0))]
        );
    }

    // spec: mavlink-edge / Bounded inbound velocity, mode, arming, and SitlLocal-only fault command translation
    #[test]
    fn body_ned_velocity_and_ground_contact_require_explicit_fresh_receipt_without_poll_refresh() {
        use crate::trunk::CompanionTrunkCore;
        use bbwire::{
            CompanionFrame, CompanionFrameDecoder, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US,
            MAX_COBS_BODY_LEN, MAX_WIRE_FRAME_LEN, McuFrame, PongFrame, encode_mcu_frame,
        };

        let mut adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::SurfaceBoat,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("adapter");

        let make_sp = |frame: u8, vx: f32, vy: f32| MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 100,
                target_system: 1,
                target_component: 1,
                coordinate_frame: frame,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx,
                vy,
                vz: -0.2,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.15,
            }),
        };

        // 1. Startup (before any attitude/ground sample): BODY_NED is rejected; LOCAL_NED is accepted;
        // fresh_attitude is Unavailable and fresh_ground_contact is Unknown.
        assert_eq!(
            adapter.fresh_attitude(10_000),
            AttitudeObservation::Unavailable
        );
        assert_eq!(adapter.fresh_ground_contact(10_000), GroundContact::Unknown);
        assert!(
            adapter
                .handle_inbound_frame(10_000, &make_sp(MAV_FRAME_BODY_NED, 2.0, 0.5))
                .command
                .is_none(),
            "BODY_NED must be rejected before first valid attitude sample"
        );
        let local_startup = adapter
            .handle_inbound_frame(11_000, &make_sp(MAV_FRAME_LOCAL_NED, 1.5, -0.5))
            .command
            .expect("LOCAL_NED must succeed without attitude");
        assert_eq!(
            local_startup.mode,
            CompanionMode::TeleopVelocity {
                vx_m_s: 1.5,
                vy_m_s: -0.5,
                vz_m_s: -0.2,
                yaw_rate_rad_s: 0.15,
            }
        );

        // 2. Codex unchanged-snapshot probe: sample received at t = 100 us while trunk Pongs keep
        // CompanionTrunkCore::snapshot(...).state == Healthy past +200_000 us without new McuTelemetry.
        let mut trunk = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        let mut mcu_rx = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

        let ping_pong = |trunk: &mut CompanionTrunkCore,
                         mcu_rx: &mut CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
                         wire_buf: &mut [u8; MAX_WIRE_FRAME_LEN],
                         t_us: u64| {
            let ping_bytes = trunk.encode_ping(t_us, wire_buf).expect("encode ping");
            let mut decoded_ping = None;
            for &b in ping_bytes {
                if let Some(res) = mcu_rx.push_byte(b) {
                    decoded_ping = Some(res.expect("valid ping"));
                }
            }
            trunk.note_ping_sent();
            let CompanionFrame::Ping(p) = decoded_ping.expect("ping frame") else {
                panic!("expected Ping");
            };
            let pong_frame = McuFrame::Pong(PongFrame {
                ping_seq: p.ping_seq,
                t1_companion_tx_us: p.t1_companion_tx_us,
                t2_mcu_rx_us: t_us + 5,
                t3_mcu_tx_us: t_us + 10,
            });
            let pong_bytes = encode_mcu_frame(&pong_frame, wire_buf).expect("encode pong");
            assert!(trunk.ingest_rx_bytes(t_us + 20, pong_bytes).is_none());
        };

        let s = std::f32::consts::FRAC_1_SQRT_2;
        let mut state = sample_edge_input(LinkTier::SitlLocal);
        set_fresh_uptime_us(&mut state.telemetry, 100);
        state.telemetry.quat_wxyz = [s, 0.0, 0.0, s]; // +90 deg East
        state.telemetry_rx_us = 100;
        state.attitude = AttitudeObservation::Valid {
            observed_us: 100,
            quat_wxyz: [s, 0.0, 0.0, s],
        };
        state.ground_contact = GroundContact::OnGround { observed_us: 100 };

        let telem_frame = McuFrame::Telemetry(state.telemetry);
        let telem_bytes = encode_mcu_frame(&telem_frame, &mut wire_buf).expect("encode telem");
        assert!(trunk.ingest_rx_bytes(100, telem_bytes).is_some());
        ping_pong(&mut trunk, &mut mcu_rx, &mut wire_buf, 100);
        assert_eq!(
            trunk.snapshot(120).state,
            crate::trunk::LinkHealthState::Healthy
        );

        let _ = adapter.poll_outbound(100, &state);
        assert_eq!(
            adapter.fresh_attitude(100),
            AttitudeObservation::Valid {
                observed_us: 100,
                quat_wxyz: [s, 0.0, 0.0, s],
            }
        );
        assert_eq!(
            adapter.fresh_ground_contact(100),
            GroundContact::OnGround { observed_us: 100 }
        );
        // Querying backwards (< observed_us) returns Unavailable/Unknown and rejects BODY_NED:
        assert_eq!(adapter.fresh_attitude(99), AttitudeObservation::Unavailable);
        assert_eq!(adapter.fresh_ground_contact(99), GroundContact::Unknown);
        assert!(
            adapter
                .handle_inbound_frame(99, &make_sp(MAV_FRAME_BODY_NED, 2.0, 0.5))
                .command
                .is_none()
        );
        // Exact +200_000 us boundary (200_100 us) is still fresh:
        assert_eq!(
            adapter.fresh_attitude(100 + COMPANION_TIMEOUT_US),
            AttitudeObservation::Valid {
                observed_us: 100,
                quat_wxyz: [s, 0.0, 0.0, s],
            }
        );
        assert_eq!(
            adapter.fresh_ground_contact(100 + COMPANION_TIMEOUT_US),
            GroundContact::OnGround { observed_us: 100 }
        );
        let east_cmd = adapter
            .handle_inbound_frame(
                100 + COMPANION_TIMEOUT_US,
                &make_sp(MAV_FRAME_BODY_NED, 2.0, 0.5),
            )
            .command
            .expect("BODY_NED accepted at exact +200_000 us boundary");
        match east_cmd.mode {
            CompanionMode::TeleopVelocity { vx_m_s, vy_m_s, .. } => {
                assert!((vx_m_s - (-0.5)).abs() <= 1e-5, "vx_m_s={vx_m_s}");
                assert!((vy_m_s - 2.0).abs() <= 1e-5, "vy_m_s={vy_m_s}");
            }
            other => panic!("expected TeleopVelocity, got {other:?}"),
        }
        // +1 us past boundary (200_101 us) expires:
        assert_eq!(
            adapter.fresh_attitude(100 + COMPANION_TIMEOUT_US + 1),
            AttitudeObservation::Unavailable
        );
        assert_eq!(
            adapter.fresh_ground_contact(100 + COMPANION_TIMEOUT_US + 1),
            GroundContact::Unknown
        );

        // Keep trunk Healthy via Pongs at 150_000 us and 300_000 us WITHOUT any new McuTelemetry,
        // and re-poll the UNCHANGED EdgeStateInput (`telemetry_rx_us = 100`, `observed_us = 100`)
        // at 300_100 us and 300_101 us:
        ping_pong(&mut trunk, &mut mcu_rx, &mut wire_buf, 150_000);
        ping_pong(&mut trunk, &mut mcu_rx, &mut wire_buf, 300_000);
        let snap_300k = trunk.snapshot(300_100);
        assert_eq!(snap_300k.state, crate::trunk::LinkHealthState::Healthy);
        state.companion_trunk_healthy = snap_300k.state == crate::trunk::LinkHealthState::Healthy;

        let _ = adapter.poll_outbound(300_100, &state);
        let _ = adapter.poll_outbound(300_101, &state);

        // Neither ground contact nor attitude may be refreshed by polling an unchanged snapshot!
        assert_eq!(
            adapter.fresh_attitude(300_102),
            AttitudeObservation::Unavailable,
            "unchanged AttitudeObservation snapshot must remain expired despite healthy trunk Pongs"
        );
        assert_eq!(
            adapter.fresh_ground_contact(300_102),
            GroundContact::Unknown,
            "unchanged GroundContact snapshot must remain expired despite healthy trunk Pongs"
        );
        assert!(
            adapter
                .handle_inbound_frame(300_103, &make_sp(MAV_FRAME_BODY_NED, 2.0, 0.5))
                .command
                .is_none(),
            "unchanged attitude snapshot must remain expired despite poll_outbound at 300_101 us"
        );
        assert!(
            adapter
                .handle_inbound_frame(300_103, &make_sp(MAV_FRAME_LOCAL_NED, 0.8, -0.4))
                .command
                .is_some(),
            "LOCAL_NED must remain independent when attitude is stale"
        );

        // 3. Future receipt timestamps (`> now_us` at poll time) are discarded outright rather
        // than becoming valid once `now_us` catches up to `observed_us`:
        state.telemetry_rx_us = 300_500;
        state.attitude = AttitudeObservation::Valid {
            observed_us: 300_500,
            quat_wxyz: [s, 0.0, 0.0, -s],
        };
        state.ground_contact = GroundContact::Airborne {
            observed_us: 300_500,
        };
        let _ = adapter.poll_outbound(300_499, &state);
        assert_eq!(
            adapter.fresh_attitude(300_499),
            AttitudeObservation::Unavailable
        );
        assert_eq!(
            adapter.fresh_attitude(300_500),
            AttitudeObservation::Unavailable,
            "future-stamped AttitudeObservation at poll_outbound must be discarded, not cached"
        );
        assert_eq!(
            adapter.fresh_ground_contact(300_499),
            GroundContact::Unknown
        );
        assert_eq!(
            adapter.fresh_ground_contact(300_500),
            GroundContact::Unknown,
            "future-stamped GroundContact at poll_outbound must be discarded, not cached"
        );
        assert!(
            adapter
                .handle_inbound_frame(300_500, &make_sp(MAV_FRAME_BODY_NED, 2.0, 0.5))
                .command
                .is_none(),
            "future-stamped AttitudeObservation at poll_outbound must be discarded, not cached"
        );

        // 4. Genuine new sample at 300_500 us (`Airborne` + `-90 deg` West) restores both immediately,
        // and Airborne also honors exact +200_000 us / +200_001 us and backwards-timestamp boundaries:
        let _ = adapter.poll_outbound(300_500, &state);
        assert_eq!(
            adapter.fresh_ground_contact(300_499),
            GroundContact::Unknown
        );
        assert_eq!(
            adapter.fresh_ground_contact(300_500),
            GroundContact::Airborne {
                observed_us: 300_500
            }
        );
        assert_eq!(
            adapter.fresh_ground_contact(300_500 + COMPANION_TIMEOUT_US),
            GroundContact::Airborne {
                observed_us: 300_500
            }
        );
        assert_eq!(
            adapter.fresh_ground_contact(300_500 + COMPANION_TIMEOUT_US + 1),
            GroundContact::Unknown
        );
        let west_cmd = adapter
            .handle_inbound_frame(300_510, &make_sp(MAV_FRAME_BODY_NED, 2.0, 0.5))
            .command
            .expect("BODY_NED recovers on genuinely fresh -90 deg West attitude");
        match west_cmd.mode {
            CompanionMode::TeleopVelocity { vx_m_s, vy_m_s, .. } => {
                assert!((vx_m_s - 0.5).abs() <= 1e-5, "vx_m_s={vx_m_s}");
                assert!((vy_m_s - (-2.0)).abs() <= 1e-5, "vy_m_s={vy_m_s}");
            }
            other => panic!("expected TeleopVelocity, got {other:?}"),
        }

        // 5. Invalid quaternion & unhealthy trunk each clear cached state cleanly:
        state.telemetry_rx_us = 310_000;
        state.attitude = AttitudeObservation::Valid {
            observed_us: 310_000,
            quat_wxyz: [0.0, 0.0, 0.0, 0.0],
        };
        state.ground_contact = GroundContact::OnGround {
            observed_us: 310_000,
        };
        let _ = adapter.poll_outbound(310_000, &state);
        assert_eq!(
            adapter.fresh_attitude(310_010),
            AttitudeObservation::Unavailable
        );
        assert!(
            adapter
                .handle_inbound_frame(310_010, &make_sp(MAV_FRAME_BODY_NED, 2.0, 0.5))
                .command
                .is_none(),
            "BODY_NED must be rejected after invalid quaternion sample"
        );
        assert_eq!(
            adapter.fresh_ground_contact(310_010),
            GroundContact::OnGround {
                observed_us: 310_000
            }
        );

        let yaw_120 = 2.0 * std::f64::consts::FRAC_PI_3;
        let half_120 = 0.5 * yaw_120;
        let q_120 = [half_120.cos() as f32, 0.0, 0.0, half_120.sin() as f32];
        state.telemetry_rx_us = 320_000;
        state.telemetry.quat_wxyz = q_120;
        state.attitude = AttitudeObservation::Valid {
            observed_us: 320_000,
            quat_wxyz: q_120,
        };
        state.companion_trunk_healthy = false;
        let _ = adapter.poll_outbound(320_000, &state);
        assert_eq!(
            adapter.fresh_attitude(320_000),
            AttitudeObservation::Unavailable
        );
        assert_eq!(
            adapter.fresh_ground_contact(320_000),
            GroundContact::Unknown
        );
        assert!(
            adapter
                .handle_inbound_frame(320_010, &make_sp(MAV_FRAME_BODY_NED, 2.0, 0.5))
                .command
                .is_none(),
            "BODY_NED must be rejected when companion trunk is unhealthy"
        );

        // 6. Codex Round 3 Finding 1 probe: pre-EKF placeholder McuTelemetry (`quat_wxyz: [1, 0, 0, 0]`
        // on healthy DirectBench with `AttitudeObservation::Unavailable`) vs a genuine North-facing
        // `AttitudeObservation::Valid { quat_wxyz: [1, 0, 0, 0], .. }`:
        let mut bench_adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("bench adapter");
        let mut bench_state = sample_edge_input(LinkTier::DirectBench);
        bench_state.telemetry.domain = Some(VehicleDomain::Quadcopter);
        set_fresh_uptime_us(&mut bench_state.telemetry, 500_000);
        // Exact pre-EKF placeholder emitted by `firmware/bbpilot/src/main.rs:147`:
        bench_state.telemetry.quat_wxyz = [1.0, 0.0, 0.0, 0.0];
        bench_state.telemetry_rx_us = 500_000;
        bench_state.attitude = AttitudeObservation::Unavailable;
        bench_state.companion_trunk_healthy = true;

        let placeholder_out = bench_adapter.poll_outbound(500_000, &bench_state);
        assert_eq!(
            bench_adapter.fresh_attitude(500_000),
            AttitudeObservation::Unavailable
        );
        assert!(
            placeholder_out
                .iter()
                .all(|f| f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION),
            "#31 ATTITUDE_QUATERNION must be withheld when attitude is Unavailable despite [1, 0, 0, 0] in McuTelemetry"
        );
        assert!(
            bench_adapter
                .handle_inbound_frame(500_000, &make_sp(MAV_FRAME_BODY_NED, 2.0, 0.0))
                .command
                .is_none(),
            "pre-EKF placeholder [1, 0, 0, 0] with AttitudeObservation::Unavailable must never synthesize North BODY_NED velocity"
        );
        let bench_local = bench_adapter
            .handle_inbound_frame(500_010, &make_sp(MAV_FRAME_LOCAL_NED, 1.25, -0.75))
            .command
            .expect("LOCAL_NED must remain available on DirectBench when attitude is Unavailable");
        assert_eq!(
            bench_local.mode,
            CompanionMode::TeleopVelocity {
                vx_m_s: 1.25,
                vy_m_s: -0.75,
                vz_m_s: -0.2,
                yaw_rate_rad_s: 0.15,
            }
        );

        // Now provide a genuine North-facing identity observation (`Valid` [1, 0, 0, 0]), while setting
        // `McuTelemetry.quat_wxyz = [0, 0, 0, 0]` to verify `McuTelemetry.quat_wxyz` is never consulted:
        bench_state.telemetry.quat_wxyz = [0.0, 0.0, 0.0, 0.0];
        bench_state.telemetry_rx_us = 560_000;
        bench_state.attitude = AttitudeObservation::Valid {
            observed_us: 560_000,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        };
        let valid_identity_out = bench_adapter.poll_outbound(560_000, &bench_state);
        assert_eq!(
            bench_adapter.fresh_attitude(560_000),
            AttitudeObservation::Valid {
                observed_us: 560_000,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            }
        );
        let emitted_att = valid_identity_out
            .iter()
            .find_map(|f| match &f.message {
                MavlinkMessage::AttitudeQuaternion(a) => Some(*a),
                _ => None,
            })
            .expect("#31 ATTITUDE_QUATERNION emitted for genuine identity observation");
        assert_eq!(
            [
                emitted_att.q1,
                emitted_att.q2,
                emitted_att.q3,
                emitted_att.q4
            ],
            [1.0, 0.0, 0.0, 0.0]
        );
        let north_cmd = bench_adapter
            .handle_inbound_frame(560_010, &make_sp(MAV_FRAME_BODY_NED, 2.0, 0.5))
            .command
            .expect("genuine North-facing identity observation must accept BODY_NED");
        match north_cmd.mode {
            CompanionMode::TeleopVelocity { vx_m_s, vy_m_s, .. } => {
                assert!((vx_m_s - 2.0).abs() <= 1e-5, "vx_m_s={vx_m_s}");
                assert!((vy_m_s - 0.5).abs() <= 1e-5, "vy_m_s={vy_m_s}");
            }
            other => panic!("expected TeleopVelocity, got {other:?}"),
        }

        // Reverting attitude to Unavailable immediately clears cached attitude even if McuTelemetry
        // goes back to [1, 0, 0, 0]:
        bench_state.telemetry.quat_wxyz = [1.0, 0.0, 0.0, 0.0];
        bench_state.telemetry_rx_us = 620_000;
        bench_state.attitude = AttitudeObservation::Unavailable;
        let cleared_out = bench_adapter.poll_outbound(620_000, &bench_state);
        assert_eq!(
            bench_adapter.fresh_attitude(620_000),
            AttitudeObservation::Unavailable
        );
        assert!(
            cleared_out
                .iter()
                .all(|f| f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION)
        );
        assert!(
            bench_adapter
                .handle_inbound_frame(620_010, &make_sp(MAV_FRAME_BODY_NED, 2.0, 0.5))
                .command
                .is_none()
        );
    }

    // spec: mavlink-edge / Bounded inbound velocity, mode, arming, and SitlLocal-only fault command translation
    #[test]
    fn startup_p1_handover_and_denied_arm_disarm_match_trunk_and_command_mux_oracle() {
        use crate::trunk::CompanionTrunkCore;
        use bbcore::{AutonomousAction, CommandMux, CrsfInput, FailsafeAction, MuxCommand};
        use bbwire::{
            CompanionFrame, CompanionFrameDecoder, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US,
            HelloFrame, MAX_COBS_BODY_LEN, MAX_WIRE_FRAME_LEN, McuFrame, PongFrame,
            encode_mcu_frame,
        };

        let mut mux = CommandMux::for_domain(VehicleDomain::Quadcopter);
        let mut trunk = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        let mut mcu_rx = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

        let feed_crsf = |mux: &mut CommandMux, now_us: u64, arm: bool, ovr: bool, thr: f32| {
            mux.update_crsf(CrsfInput {
                last_frame_us: now_us,
                last_link_stats_us: now_us,
                link_stats_timeout: bbcore::RcLinkStatsTimeout::Crsf300Ms,
                link_quality: 100,
                arm_switch_active: arm,
                override_switch_active: ovr,
                aux_posture_stand: false,
                roll_norm: 0.0,
                pitch_norm: 0.0,
                yaw_norm: 0.0,
                throttle_norm: thr,
            });
        };

        let deliver_companion_bytes_to_mux =
            |mux: &mut CommandMux,
             mcu_rx: &mut CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
             now_mcu_us: u64,
             bytes: &[u8]|
             -> Vec<CompanionFrame> {
                let mut frames = Vec::new();
                for &b in bytes {
                    if let Some(res) = mcu_rx.push_byte(b) {
                        let frame = res.expect("valid companion->MCU wire frame");
                        match frame {
                            CompanionFrame::Ping(_)
                            | CompanionFrame::Hello(_)
                            | CompanionFrame::ArmRequest(_) => {}
                            CompanionFrame::Command(cmd) => {
                                mux.update_companion_command(now_mcu_us, cmd);
                            }
                        }
                        frames.push(frame);
                    }
                }
                frames
            };

        let make_cmd = |command: u16, p1: f32, p2: f32| MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                param1: p1,
                param2: p2,
                param3: 0.0,
                param4: 0.0,
                param5: 0.0,
                param6: 0.0,
                param7: 0.0,
                command,
                target_system: 1,
                target_component: 1,
                confirmation: 0,
            }),
        };
        let ack_result = |out: &InboundOutcome| match &out.outbound_frames[0].message {
            MavlinkMessage::CommandAck(ack) => ack.result,
            other => panic!("expected CommandAck, got {other:?}"),
        };

        // 1. Hardware pilot arms Quadcopter via clean zero-throttle CRSF false->true edge in
        // DirectCrsfOverride (P1), then climbs at 0.45 throttle:
        feed_crsf(&mut mux, 10_000, false, true, 0.0);
        assert!(!mux.step(10_000).armed);
        feed_crsf(&mut mux, 20_000, true, true, 0.0);
        assert!(mux.step(20_000).armed);
        for &t_us in &[30_000_u64, 130_000, 230_000, 330_000, 430_000, 530_000] {
            feed_crsf(&mut mux, t_us, true, true, 0.45);
            let p1_flying = mux.step(t_us);
            assert!(p1_flying.armed);
            assert_eq!(p1_flying.authority(), ControlAuthority::DirectCrsfOverride);
        }
        assert!(mux.has_launched());

        // 2. Companion boots/restarts mid-flight while aircraft is armed & airborne in P1:
        let mut adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("adapter");
        assert_eq!(adapter.current_companion_mode(550_000), None);

        // Identify MCU boot via Hello before locking trunk ClockSync via Ping -> MCU Pong:
        let hello_wire = encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(1)), &mut wire_buf)
            .expect("hello");
        trunk.ingest_rx_bytes(550_000, hello_wire);
        let ping_wire = trunk.encode_ping(550_000, &mut wire_buf).expect("ping");
        let rx_frames = deliver_companion_bytes_to_mux(&mut mux, &mut mcu_rx, 550_000, ping_wire);
        trunk.note_ping_sent();
        let CompanionFrame::Ping(p) = rx_frames[0] else {
            panic!("expected Ping");
        };
        let pong_frame = McuFrame::Pong(PongFrame {
            ping_seq: p.ping_seq,
            t1_companion_tx_us: p.t1_companion_tx_us,
            t2_mcu_rx_us: 550_005,
            t3_mcu_tx_us: 550_010,
        });
        let pong_wire = encode_mcu_frame(&pong_frame, &mut wire_buf).expect("pong");
        trunk.ingest_rx_bytes(550_020, pong_wire);

        let mut state = sample_edge_input(LinkTier::SitlLocal);
        state.telemetry.domain = Some(VehicleDomain::Quadcopter);
        set_fresh_uptime_us(&mut state.telemetry, 560_000);
        state.telemetry.armed = true;
        state.telemetry.active_authority = ControlAuthority::DirectCrsfOverride;
        state.telemetry_rx_us = 560_000;
        state.ground_contact = GroundContact::Airborne {
            observed_us: 560_000,
        };
        let telem_frame = McuFrame::Telemetry(state.telemetry);
        let telem_wire = encode_mcu_frame(&telem_frame, &mut wire_buf).expect("telem");
        assert!(trunk.ingest_rx_bytes(560_000, telem_wire).is_some());
        assert_eq!(
            trunk.snapshot(560_000).state,
            crate::trunk::LinkHealthState::Healthy
        );

        let boot_frames = adapter.poll_outbound(560_000, &state);
        assert_eq!(
            adapter.current_companion_mode(560_000),
            None,
            "fresh companion must never stage an implicit CompanionMode::Disarmed"
        );
        // Armed HEARTBEAT when staged_mode is None reports HoldPosition (3), never Disarmed (0):
        let hb_msg = boot_frames
            .iter()
            .find_map(|f| match &f.message {
                MavlinkMessage::Heartbeat(h) => Some(h),
                _ => None,
            })
            .expect("boot heartbeat");
        let boot_hb = decode_vehicle_heartbeat(*hb_msg).expect("decode boot heartbeat");
        assert!(boot_hb.armed);
        assert_eq!(
            boot_hb.custom.companion_mode,
            CompanionModeKind::HoldPosition
        );

        // Because current_companion_mode is None, companion sends Ping heartbeats only (zero
        // CompanionCommand frames), and when pilot flips override_switch_active off (P1 -> companion
        // handover), CommandMux enters McuFailsafe (LevelDescent) with propulsion ARMED!
        let ping_wire_2 = trunk.encode_ping(580_000, &mut wire_buf).expect("ping 2");
        let _ = deliver_companion_bytes_to_mux(&mut mux, &mut mcu_rx, 580_000, ping_wire_2);
        trunk.note_ping_sent();
        if let Some(mode) = adapter.current_companion_mode(580_000) {
            panic!("unexpected staged mode before operator command: {mode:?}");
        }
        feed_crsf(&mut mux, 580_000, true, false, 0.45); // P1 override released mid-air!
        let handover_out = mux.step(580_000);
        assert!(
            handover_out.armed,
            "releasing P1 after companion restart with zero commands must preserve propulsion (McuFailsafe LevelDescent), never disarm mid-air"
        );
        assert_eq!(handover_out.authority(), ControlAuthority::McuFailsafe);
        assert_eq!(
            handover_out.command,
            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
        );

        state.telemetry.active_authority = handover_out.authority();
        state.telemetry_rx_us = 580_000;
        state.ground_contact = GroundContact::Airborne {
            observed_us: 580_000,
        };
        let handover_frames = adapter.poll_outbound(580_000, &state);
        assert!(handover_frames.iter().any(|f| matches!(
            &f.message,
            MavlinkMessage::StatusText(s) if s.text == "bbnav: authority -> McuFailsafe"
        )));

        // 3. OPEN-Q-4 Option A: BOTH ARM_DISARM(1.0) and ARM_DISARM(0.0) (plus force magic &
        // DO_SET_MODE Disarmed bypasses) are DENIED across every LinkTier and every GroundContact
        // state (Unknown, Airborne, and fresh OnGround), emitting zero Disarmed frames:
        for tier in [
            LinkTier::SitlLocal,
            LinkTier::DirectBench,
            LinkTier::MeshHighRate,
            LinkTier::MeshSupervisory,
        ] {
            for gc in [
                GroundContact::Unknown,
                GroundContact::Airborne {
                    observed_us: 590_000,
                },
                GroundContact::OnGround {
                    observed_us: 590_000,
                },
            ] {
                state.link_tier = tier;
                state.telemetry_rx_us = 590_000;
                state.ground_contact = gc;
                let _ = adapter.poll_outbound(590_000, &state);

                for attempt in [
                    make_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0),
                    make_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0),
                    make_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 21_196.0),
                    make_cmd(MAV_CMD_COMPONENT_ARM_DISARM, -1.0, 0.0),
                    make_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 2.0, 0.0),
                    make_cmd(MAV_CMD_DO_SET_MODE, 1.0, 0.0),
                    make_cmd(MAV_CMD_DO_SET_MODE, 1.0, 0xB100_0000u32 as f32),
                ] {
                    let res = adapter.handle_inbound_frame(595_000, &attempt);
                    assert_eq!(ack_result(&res), MAV_RESULT_DENIED);
                    assert!(res.command.is_none());
                    assert_eq!(adapter.current_companion_mode(595_000), None);
                }
            }
        }

        // Physical RC disarm (`arm_switch_active = false`) cleanly disarms CommandMux, and while
        // staged_mode is None, disarmed HEARTBEAT reports CompanionModeKind::Disarmed (0):
        feed_crsf(&mut mux, 600_000, false, false, 0.0);
        let rc_disarmed = mux.step(600_000);
        assert!(!rc_disarmed.armed);
        state.link_tier = LinkTier::SitlLocal;
        state.telemetry.armed = false;
        state.telemetry.active_authority = ControlAuthority::McuFailsafe;
        state.telemetry_rx_us = 600_000;
        state.ground_contact = GroundContact::OnGround {
            observed_us: 600_000,
        };
        let disarmed_frames = adapter.poll_outbound(600_000, &state);
        let disarmed_hb = disarmed_frames
            .iter()
            .find_map(|f| match &f.message {
                MavlinkMessage::Heartbeat(h) => Some(decode_vehicle_heartbeat(*h).unwrap()),
                _ => None,
            })
            .expect("disarmed edge heartbeat");
        assert!(!disarmed_hb.armed);
        assert_eq!(
            disarmed_hb.custom.companion_mode,
            CompanionModeKind::Disarmed
        );
        assert!(disarmed_frames.iter().any(|f| matches!(
            &f.message,
            MavlinkMessage::StatusText(s) if s.text == "bbnav: vehicle disarmed"
        )));

        // 4. Pilot re-arms in P1, operator stages HoldPosition via NAV_LOITER_UNLIM, trunk streams
        // CompanionCommand over COBS, and releasing P1 hands directly into CompanionAutonomous:
        feed_crsf(&mut mux, 610_000, true, true, 0.0);
        assert!(mux.step(610_000).armed);
        let hold_res =
            adapter.handle_inbound_frame(615_000, &make_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0));
        assert_eq!(ack_result(&hold_res), MAV_RESULT_ACCEPTED);
        assert!(hold_res.command.is_some());
        let staged = adapter
            .current_companion_mode(615_000)
            .expect("staged HoldPosition");
        assert_eq!(staged, CompanionMode::HoldPosition);

        let cmd_wire = trunk
            .encode_command(615_000, staged, &mut wire_buf)
            .expect("encode_command ok")
            .expect("clock locked");
        let _ = deliver_companion_bytes_to_mux(&mut mux, &mut mcu_rx, 615_000, cmd_wire);
        trunk.note_command_sent(615_000);
        feed_crsf(&mut mux, 620_000, true, false, 0.45);
        let auto_out = mux.step(620_000);
        assert!(auto_out.armed);
        assert_eq!(auto_out.authority(), ControlAuthority::CompanionAutonomous);
        assert_eq!(
            auto_out.command,
            MuxCommand::CompanionAutonomous(AutonomousAction::HoldPosition)
        );

        // Even after TeleopVelocity deadman clamp, denied ARM_DISARM(0.0) on fresh OnGround must
        // keep staged_mode at zeroed TeleopVelocity (never CompanionMode::Disarmed) and keep mux armed:
        assert!(
            adapter
                .handle_inbound_frame(
                    630_000,
                    &make_cmd(MAV_CMD_DO_SET_MODE, 1.0, 0xB100_0100u32 as f32),
                )
                .command
                .is_some()
        );
        let clamped_mode = adapter
            .current_companion_mode(630_000 + TELEOP_DEADMAN_US + 1)
            .expect("clamped teleop");
        assert!(adapter.teleop_deadman_clamped());
        assert_eq!(
            clamped_mode,
            CompanionModeKind::TeleopVelocity.into_zeroed_mode()
        );

        state.telemetry.armed = true;
        state.telemetry.active_authority = ControlAuthority::CompanionTeleop;
        state.telemetry_rx_us = 940_000;
        state.ground_contact = GroundContact::OnGround {
            observed_us: 940_000,
        };
        let _ = adapter.poll_outbound(940_000, &state);
        let denied_disarm = adapter
            .handle_inbound_frame(945_000, &make_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0));
        assert_eq!(ack_result(&denied_disarm), MAV_RESULT_DENIED);
        assert!(denied_disarm.command.is_none());
        let mode_after_deny = adapter
            .current_companion_mode(945_000)
            .expect("still TeleopVelocity");
        assert_eq!(
            mode_after_deny,
            CompanionModeKind::TeleopVelocity.into_zeroed_mode()
        );
    }

    // spec: mavlink-edge / Bounded inbound velocity, mode, arming, and SitlLocal-only fault command translation
    #[test]
    fn untrusted_network_telemetry_only_blocks_all_inbound_mutations_while_streaming_telemetry() {
        // Endpoint ID validation applies regardless of ingress:
        assert_eq!(
            MavlinkEdgeAdapter::new(
                0,
                1,
                VehicleDomain::Quadcopter,
                LinkTier::SitlLocal,
                EdgeIngress::UntrustedNetworkTelemetryOnly,
            )
            .unwrap_err(),
            MavlinkError::InvalidEndpointIds {
                system_id: 0,
                component_id: 1,
            }
        );

        let mut adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::SitlLocal,
            EdgeIngress::UntrustedNetworkTelemetryOnly,
        )
        .expect("untrusted adapter");
        assert_eq!(
            adapter.ingress(),
            EdgeIngress::UntrustedNetworkTelemetryOnly
        );

        // Outbound telemetry schedules normally on UntrustedNetworkTelemetryOnly:
        let mut state = sample_edge_input(LinkTier::SitlLocal);
        state.telemetry_rx_us = 10_000;
        let outbound = adapter.poll_outbound(10_000, &state);
        assert!(
            outbound
                .iter()
                .any(|f| matches!(&f.message, MavlinkMessage::Heartbeat(_))),
            "outbound telemetry must remain active on UntrustedNetworkTelemetryOnly"
        );

        // 1. Unsigned #0 GCS HEARTBEAT is ignored (does NOT update last_gcs_heartbeat_us):
        let gcs_hb = MavlinkFrame {
            sequence: 3,
            system_id: 250,
            component_id: 190,
            message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0,
                mav_type: MAV_TYPE_GCS,
                autopilot: 8,
                base_mode: 0,
                system_status: MAV_STATE_ACTIVE,
                mavlink_version: MAVLINK_VERSION_V2,
            }),
        };
        let hb_out = adapter.handle_inbound_frame(15_000, &gcs_hb);
        assert!(hb_out.command.is_none());
        assert!(hb_out.outbound_frames.is_empty());
        assert!(hb_out.sitl_fault.is_none());
        assert_eq!(adapter.last_gcs_heartbeat_us(), None);

        // 2. Inbound #84 velocity setpoints (LOCAL_NED & BODY_NED) are silently dropped:
        for coord_frame in [MAV_FRAME_LOCAL_NED, MAV_FRAME_BODY_NED] {
            let sp_frame = MavlinkFrame {
                sequence: 4,
                system_id: 250,
                component_id: 190,
                message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                    time_boot_ms: 20,
                    target_system: 1,
                    target_component: 1,
                    coordinate_frame: coord_frame,
                    type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    vx: 1.5,
                    vy: -0.5,
                    vz: 0.0,
                    afx: 0.0,
                    afy: 0.0,
                    afz: 0.0,
                    yaw: 0.0,
                    yaw_rate: 0.2,
                }),
            };
            let sp_out = adapter.handle_inbound_frame(20_000, &sp_frame);
            assert!(sp_out.command.is_none());
            assert!(sp_out.outbound_frames.is_empty());
            assert_eq!(adapter.current_companion_mode(20_000), None);
        }

        // 3. Addressed #76 COMMAND_LONG frames (including SitlLocal MAV_CMD_USER_1) return
        // MAV_RESULT_DENIED with exact sender addressing and zero state mutation:
        for (cmd_id, p1, p2, tgt_sys, tgt_comp) in [
            (MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0, 1u8, 1u8),
            (MAV_CMD_DO_SET_MODE, 1.0, 0xB100_0300u32 as f32, 0, 0),
            (MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0, 1, 1),
            (MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0, 1, 1),
            (MAV_CMD_USER_1, 250.0, 1.0, 1, 1),
        ] {
            let cmd_frame = MavlinkFrame {
                sequence: 9,
                system_id: 250,
                component_id: 190,
                message: MavlinkMessage::CommandLong(CommandLongMsg {
                    param1: p1,
                    param2: p2,
                    param3: 0.5,
                    param4: -0.25,
                    param5: 0.0,
                    param6: 0.0,
                    param7: 0.0,
                    command: cmd_id,
                    target_system: tgt_sys,
                    target_component: tgt_comp,
                    confirmation: 0,
                }),
            };
            let out = adapter.handle_inbound_frame(25_000, &cmd_frame);
            assert!(out.command.is_none());
            assert!(out.sitl_fault.is_none());
            assert_eq!(out.outbound_frames.len(), 1);
            assert_eq!(out.outbound_frames[0].system_id, 1);
            assert_eq!(out.outbound_frames[0].component_id, MAV_COMP_ID_AUTOPILOT1);
            assert_eq!(
                out.outbound_frames[0].message,
                MavlinkMessage::CommandAck(CommandAckMsg {
                    command: cmd_id,
                    result: MAV_RESULT_DENIED,
                    progress: 0,
                    result_param2: 0,
                    target_system: 250,
                    target_component: 190,
                })
            );
            assert_eq!(adapter.current_companion_mode(25_000), None);
        }

        // 4. Unaddressed #76 COMMAND_LONG frames produce zero outbound frames (no ACK storm):
        for (tgt_sys, tgt_comp) in [(2u8, 1u8), (1u8, 99u8)] {
            let other_cmd = MavlinkFrame {
                sequence: 10,
                system_id: 250,
                component_id: 190,
                message: MavlinkMessage::CommandLong(CommandLongMsg {
                    param1: 0.0,
                    param2: 0.0,
                    param3: 0.0,
                    param4: 0.0,
                    param5: 0.0,
                    param6: 0.0,
                    param7: 0.0,
                    command: MAV_CMD_NAV_LOITER_UNLIM,
                    target_system: tgt_sys,
                    target_component: tgt_comp,
                    confirmation: 0,
                }),
            };
            let out = adapter.handle_inbound_frame(26_000, &other_cmd);
            assert!(out.command.is_none());
            assert!(out.outbound_frames.is_empty());
        }

        // 5. Positive control: the same heartbeat on a LoopbackTrusted adapter records liveness, so
        // the drop above is the ingress gate, not the frame. Trust cannot be changed afterwards.
        let mut trusted = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("trusted adapter");
        let _ = trusted.handle_inbound_frame(30_000, &gcs_hb);
        assert_eq!(trusted.last_gcs_heartbeat_us(), Some(30_000));
    }

    // spec: mavlink-edge / Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
    // spec: mavlink-edge / LinkTier-aware outbound telemetry rate scheduler and edge-triggered state bursts
    #[test]
    fn sys_status_mainloop_load_tenths_percent_unavailable_policy_and_wire_bounds() {
        // 1. MainloopLoad constructors, exact rounding boundaries, clamping, and UNAVAILABLE policy:
        assert_eq!(MainloopLoad::UNAVAILABLE.as_dpercent(), None);
        assert_eq!(MainloopLoad::UNAVAILABLE.to_wire_dpercent(), 0);

        assert_eq!(
            MainloopLoad::try_from_dpercent(0).and_then(MainloopLoad::as_dpercent),
            Some(0)
        );
        assert_eq!(
            MainloopLoad::try_from_dpercent(999).and_then(MainloopLoad::as_dpercent),
            Some(999)
        );
        assert_eq!(
            MainloopLoad::try_from_dpercent(MAX_SYS_STATUS_LOAD_DPERCENT)
                .and_then(MainloopLoad::as_dpercent),
            Some(1_000)
        );
        assert_eq!(MainloopLoad::try_from_dpercent(1_001), None);
        assert_eq!(MainloopLoad::try_from_dpercent(u16::MAX), None);

        assert_eq!(
            MainloopLoad::from_dpercent_clamped(0).as_dpercent(),
            Some(0)
        );
        assert_eq!(
            MainloopLoad::from_dpercent_clamped(999).as_dpercent(),
            Some(999)
        );
        assert_eq!(
            MainloopLoad::from_dpercent_clamped(1_000).as_dpercent(),
            Some(1_000)
        );
        assert_eq!(
            MainloopLoad::from_dpercent_clamped(1_001).as_dpercent(),
            Some(1_000)
        );
        assert_eq!(
            MainloopLoad::from_dpercent_clamped(1_200).as_dpercent(),
            Some(1_000)
        );

        // Zero period -> UNAVAILABLE; nearest-integer half-up rounding & u32::MAX safety:
        assert_eq!(
            MainloopLoad::from_busy_and_period_us(0, 0),
            MainloopLoad::UNAVAILABLE
        );
        assert_eq!(
            MainloopLoad::from_busy_and_period_us(500, 0),
            MainloopLoad::UNAVAILABLE
        );
        assert_eq!(
            MainloopLoad::from_busy_and_period_us(999, 2_000_000).as_dpercent(),
            Some(0)
        );
        assert_eq!(
            MainloopLoad::from_busy_and_period_us(1_000, 2_000_000).as_dpercent(),
            Some(1)
        );
        assert_eq!(
            MainloopLoad::from_busy_and_period_us(1, 3).as_dpercent(),
            Some(333)
        );
        assert_eq!(
            MainloopLoad::from_busy_and_period_us(2, 3).as_dpercent(),
            Some(667)
        );
        assert_eq!(
            MainloopLoad::from_busy_and_period_us(999, 1_000).as_dpercent(),
            Some(999)
        );
        assert_eq!(
            MainloopLoad::from_busy_and_period_us(1_000, 1_000).as_dpercent(),
            Some(1_000)
        );
        assert_eq!(
            MainloopLoad::from_busy_and_period_us(1_001, 1_000).as_dpercent(),
            Some(1_000)
        );
        assert_eq!(
            MainloopLoad::from_busy_and_period_us(u32::MAX / 2, u32::MAX).as_dpercent(),
            Some(500)
        );
        assert_eq!(
            MainloopLoad::from_busy_and_period_us(u32::MAX, u32::MAX).as_dpercent(),
            Some(1_000)
        );

        // 2. Equal loop periods (`1_000 us` and `1_200 us`) with different busy fractions vs
        // UNAVAILABLE through MavlinkEdgeAdapter::poll_outbound:
        let mut adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("adapter");
        let mut state = sample_edge_input(LinkTier::DirectBench);
        let mut now_us = 0u64;
        for (period_us, load, expected_wire_load) in [
            (1_000u16, MainloopLoad::UNAVAILABLE, 0u16),
            (1_000, MainloopLoad::from_busy_and_period_us(0, 1_000), 0),
            (
                1_000,
                MainloopLoad::from_busy_and_period_us(125, 1_000),
                125,
            ),
            (
                1_000,
                MainloopLoad::from_busy_and_period_us(750, 1_000),
                750,
            ),
            (
                1_000,
                MainloopLoad::from_busy_and_period_us(1_000, 1_000),
                1_000,
            ),
            // 1_200 us jittered loop period (`firmware/bbpilot/src/main.rs:118-123` case):
            (1_200, MainloopLoad::UNAVAILABLE, 0),
            (
                1_200,
                MainloopLoad::from_busy_and_period_us(240, 1_200),
                200,
            ),
            (
                1_200,
                MainloopLoad::from_busy_and_period_us(900, 1_200),
                750,
            ),
            (
                1_200,
                MainloopLoad::from_busy_and_period_us(1_350, 1_200),
                1_000,
            ),
        ] {
            state.telemetry.loop_dt_us = period_us;
            set_fresh_uptime_us(&mut state.telemetry, now_us);
            state.telemetry_rx_us = now_us;
            state.mainloop_load = load;
            let frames = adapter.poll_outbound(now_us, &state);
            let sys = frames
                .iter()
                .find_map(|f| match &f.message {
                    MavlinkMessage::SysStatus(s) => Some(*s),
                    _ => None,
                })
                .expect("SYS_STATUS due every 500 ms");
            assert!(
                sys.load <= MAX_SYS_STATUS_LOAD_DPERCENT,
                "SYS_STATUS.load={} exceeded 1000 d%",
                sys.load
            );
            assert_eq!(sys.load, expected_wire_load);
            assert_eq!(sys.errors_count4, period_us);
            now_us += HIGH_RATE_SYS_STATUS_INTERVAL_US;
        }

        // 3. Wire codec enforces SYS_STATUS.load in [0..=1_000] on both encode and decode:
        let make_sys_frame = |load: u16| MavlinkFrame {
            sequence: 7,
            system_id: 1,
            component_id: MAV_COMP_ID_AUTOPILOT1,
            message: MavlinkMessage::SysStatus(SysStatusMsg {
                sensors_present: 0,
                sensors_enabled: 0,
                sensors_health: 0,
                load,
                voltage_battery: u16::MAX,
                current_battery: -1,
                drop_rate_comm: 0,
                errors_comm: 0,
                errors_count1: 0,
                errors_count2: 1_200,
                errors_count3: 0,
                errors_count4: 1_200,
                battery_remaining: -1,
                sensors_present_extended: 0,
                sensors_enabled_extended: 0,
                sensors_health_extended: 0,
            }),
        };

        for ok_load in [0u16, 1_000] {
            let expected = make_sys_frame(ok_load);
            let wire = encode_frame(&expected).expect("valid SYS_STATUS.load");
            assert_eq!(
                decode_frame(&wire).expect("decode valid SYS_STATUS"),
                expected
            );
        }

        for bad_load in [1_001u16, 1_200, u16::MAX] {
            let err = encode_frame(&make_sys_frame(bad_load)).unwrap_err();
            assert_eq!(err, MavlinkError::SysStatusLoadOutOfRange(bad_load));
            assert!(err.to_string().contains(&bad_load.to_string()));
        }

        // Craft valid-CRC raw v2 SYS_STATUS frames with load = 1_000 (control) and load = 1_001:
        let mut raw_payload_1000 = [0u8; 31];
        raw_payload_1000[12..14].copy_from_slice(&1_000u16.to_le_bytes());
        raw_payload_1000[14..16].copy_from_slice(&u16::MAX.to_le_bytes());
        raw_payload_1000[16..18].copy_from_slice(&(-1i16).to_le_bytes());
        raw_payload_1000[30] = (-1i8) as u8;
        let ok_pkt = build_raw_v2_packet(4, 1, 1, MSG_ID_SYS_STATUS, &raw_payload_1000, 124);
        match decode_frame(&ok_pkt).expect("load=1000 valid").message {
            MavlinkMessage::SysStatus(s) => assert_eq!(s.load, 1_000),
            other => panic!("expected SysStatus, got {other:?}"),
        }

        let mut raw_payload_1001 = raw_payload_1000;
        raw_payload_1001[12..14].copy_from_slice(&1_001u16.to_le_bytes());
        let bad_pkt = build_raw_v2_packet(5, 1, 1, MSG_ID_SYS_STATUS, &raw_payload_1001, 124);
        assert_eq!(
            decode_frame(&bad_pkt),
            Err(MavlinkError::SysStatusLoadOutOfRange(1_001))
        );

        // Stream parser drains verified-CRC out-of-range SYS_STATUS cleanly without desyncing:
        let hb_frame = MavlinkFrame {
            sequence: 6,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0xB100_0000,
                mav_type: MAV_TYPE_QUADROTOR,
                autopilot: MAV_AUTOPILOT_GENERIC,
                base_mode: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                system_status: MAV_STATE_STANDBY,
                mavlink_version: MAVLINK_VERSION_V2,
            }),
        };
        let hb_wire = encode_frame(&hb_frame).expect("encode hb");
        let mut stream = Vec::new();
        stream.extend_from_slice(&bad_pkt);
        stream.extend_from_slice(&hb_wire);
        let mut parser = MavlinkStreamParser::new();
        assert_eq!(
            parser.push_bytes(&stream),
            vec![
                Err(MavlinkError::SysStatusLoadOutOfRange(1_001)),
                Ok(hb_frame),
            ]
        );
    }

    // spec: wire-link / Explicit IMU measurement availability, sample age, and fault count in McuTelemetry
    #[test]
    fn attitude_quaternion_withheld_when_imu_unavailable_or_stale_past_50ms() {
        let mut adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("valid adapter");

        let mut input = sample_edge_input(LinkTier::DirectBench);
        input.telemetry.uptime_us = 500_000;
        input.telemetry_rx_us = 100_000;
        input.attitude = AttitudeObservation::Valid {
            observed_us: 100_000,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        };

        // 1. Pre-boot Unavailable IMU withholds #31 even when attitude and trunk receipt are fresh.
        input.telemetry.imu = ImuTelemetry::Unavailable;
        let out_unavail = adapter.poll_outbound(100_000, &input);
        assert!(
            out_unavail
                .iter()
                .all(|f| f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION)
        );

        // 2. Disconnected IMU cached sample at 50_001 us age (> MAX_IMU_SAMPLE_AGE_US) withholds #31.
        input.telemetry.imu = ImuTelemetry::Sample {
            sample_mcu_us: 500_000 - MAX_IMU_SAMPLE_AGE_US - 1,
            latest_read_ok: false,
            body_rates_rad_s: [0.11, -0.22, 0.33],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            temp_c: 29.0,
        };
        input.telemetry.imu_fault_count = 51;
        let out_stale = adapter.poll_outbound(100_000, &input);
        assert!(
            out_stale
                .iter()
                .all(|f| f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION)
        );

        // 3. Exact 50_000 us boundary (`== MAX_IMU_SAMPLE_AGE_US`) emits #31 with exact rates.
        input.telemetry.imu = ImuTelemetry::Sample {
            sample_mcu_us: 500_000 - MAX_IMU_SAMPLE_AGE_US,
            latest_read_ok: false,
            body_rates_rad_s: [0.11, -0.22, 0.33],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            temp_c: 29.0,
        };
        let out_exact = adapter.poll_outbound(100_000, &input);
        let att = out_exact
            .iter()
            .find_map(|f| match &f.message {
                MavlinkMessage::AttitudeQuaternion(msg) => Some(*msg),
                _ => None,
            })
            .expect("expected #31 at exact 50 ms IMU sample age cutoff");
        assert_eq!(
            [att.rollspeed, att.pitchspeed, att.yawspeed],
            [0.11, -0.22, 0.33]
        );

        // 4. Subsequent disconnect advancing uptime_us past 50 ms again withholds #31 at next kinematic tick.
        input.telemetry.uptime_us = 600_000;
        input.telemetry_rx_us = 200_000;
        input.attitude = AttitudeObservation::Valid {
            observed_us: 200_000,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        };
        let out_post_disconnect = adapter.poll_outbound(200_000, &input);
        assert!(
            out_post_disconnect
                .iter()
                .all(|f| f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION)
        );

        // 5. Unrefreshed cached telemetry (`telemetry_rx_us` fixed while companion `now_us` advances):
        //    exercise exact `50_000 us` vs `50_001 us` emission-time age with separate adapters so
        //    rate limiting cannot mask stale republication, plus `0 -> 100_000 us` on one adapter.
        let cached_zero_rx = sample_edge_input(LinkTier::DirectBench);
        let mut adapter_50k = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        assert!(
            adapter_50k
                .poll_outbound(MAX_IMU_SAMPLE_AGE_US, &cached_zero_rx)
                .iter()
                .any(|f| f.message.message_id() == MSG_ID_ATTITUDE_QUATERNION),
            "cached sample aged exactly 50_000 us since receipt must emit #31"
        );

        let mut adapter_50k_plus_1 = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        assert!(
            adapter_50k_plus_1
                .poll_outbound(MAX_IMU_SAMPLE_AGE_US + 1, &cached_zero_rx)
                .iter()
                .all(|f| f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION),
            "cached sample aged 50_001 us since receipt must withhold #31"
        );

        let mut adapter_repub = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        assert!(
            adapter_repub
                .poll_outbound(0, &cached_zero_rx)
                .iter()
                .any(|f| f.message.message_id() == MSG_ID_ATTITUDE_QUATERNION)
        );
        assert!(
            adapter_repub
                .poll_outbound(100_000, &cached_zero_rx)
                .iter()
                .all(|f| f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION),
            "cached sample from t=0 must not be republished at t=100_000 us"
        );

        // Combined MCU sample age (`20_000 us`) + companion receipt age (`30_000` vs `30_001 us`):
        let mut combined_input = sample_edge_input(LinkTier::DirectBench);
        combined_input.telemetry.uptime_us = 500_000;
        combined_input.telemetry.imu = ImuTelemetry::Sample {
            sample_mcu_us: 480_000,
            latest_read_ok: false,
            body_rates_rad_s: [0.1, 0.2, 0.3],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            temp_c: 25.0,
        };
        combined_input.telemetry_rx_us = 100_000;
        combined_input.attitude = AttitudeObservation::Valid {
            observed_us: 100_000,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        };

        let mut adapter_combined_ok = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        assert!(
            adapter_combined_ok
                .poll_outbound(130_000, &combined_input)
                .iter()
                .any(|f| f.message.message_id() == MSG_ID_ATTITUDE_QUATERNION)
        );

        let mut adapter_combined_stale = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        assert!(
            adapter_combined_stale
                .poll_outbound(130_001, &combined_input)
                .iter()
                .all(|f| f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION)
        );

        let mut future_rx_input = sample_edge_input(LinkTier::DirectBench);
        future_rx_input.telemetry_rx_us = 100_001;
        let mut adapter_future_rx = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        assert!(
            adapter_future_rx
                .poll_outbound(100_000, &future_rx_input)
                .iter()
                .all(|f| f.message.message_id() != MSG_ID_ATTITUDE_QUATERNION),
            "future telemetry_rx_us > now_us must withhold #31"
        );
    }

    // spec: mavlink-edge / Loopback-default MAVLink UDP bind policy
    #[test]
    fn udp_bind_policy_classifies_literal_addresses_and_fails_closed() {
        use EdgeIngress::{LoopbackTrusted as Trusted, UntrustedNetworkTelemetryOnly as Untrusted};
        // Oracle: the #41 ruling (reconciled, sha256:83399003106f) and OPEN-Q-3 Option A, written
        // out as literals. `None` = refused without the override.
        let table: &[(&str, Option<EdgeIngress>, EdgeIngress)] = &[
            ("127.0.0.1:14550", Some(Trusted), Trusted),
            ("127.1.2.3:0", Some(Trusted), Trusted),
            ("127.255.255.254:14550", Some(Trusted), Trusted),
            ("[::1]:14550", Some(Trusted), Trusted),
            ("0.0.0.0:14550", None, Untrusted),
            ("[::]:14550", None, Untrusted),
            ("192.168.1.10:14550", None, Untrusted),
            ("10.0.0.2:14550", None, Untrusted),
            ("128.0.0.1:14550", None, Untrusted),
            ("[::ffff:127.0.0.1]:14550", None, Untrusted),
            ("[::2]:14550", None, Untrusted),
            ("[fe80::1]:14550", None, Untrusted),
        ];
        for &(addr, without_override, with_override) in table {
            let parsed: SocketAddr = addr.parse().unwrap();
            match (MavlinkUdpBind::resolve(addr, false), without_override) {
                (Ok(bind), Some(expected)) => {
                    assert_eq!(bind.ingress(), expected, "{addr}");
                    assert_eq!(bind.addr(), parsed, "{addr}");
                }
                (Err(err), None) => assert_eq!(
                    err,
                    BindPolicyError::NetworkBindRequiresOverride(parsed),
                    "{addr}"
                ),
                (got, want) => panic!("{addr}: got {got:?}, want {want:?}"),
            }
            let bind = MavlinkUdpBind::resolve(addr, true).expect(addr);
            assert_eq!(bind.ingress(), with_override, "{addr}");
            assert_eq!(bind.addr(), parsed, "{addr}");
            match with_override {
                Trusted => assert_eq!(bind.startup_warning(), None, "{addr}"),
                Untrusted => assert_eq!(
                    bind.startup_warning().as_deref(),
                    Some(
                        format!(
                            "MAVLINK EDGE ON NETWORK ADDRESS {parsed}: UNSIGNED, TELEMETRY ONLY, \
                             ALL INBOUND COMMANDS DENIED"
                        )
                        .as_str()
                    ),
                    "{addr}"
                ),
                EdgeIngress::NetworkSigned => panic!("resolve never yields NetworkSigned"),
            }
            // A keyed operator: loopback stays trusted, every network bind becomes NetworkSigned
            // with its own warning, and the override is still required.
            let signed = MavlinkUdpBind::resolve_signed(addr, true).expect(addr);
            assert_eq!(signed.addr(), parsed, "{addr}");
            if with_override == Trusted {
                assert_eq!(signed.ingress(), Trusted, "{addr}");
                assert_eq!(signed.startup_warning(), None, "{addr}");
            } else {
                assert!(
                    MavlinkUdpBind::resolve_signed(addr, false).is_err(),
                    "{addr}"
                );
                assert_eq!(signed.ingress(), EdgeIngress::NetworkSigned, "{addr}");
                assert_eq!(
                    signed.startup_warning(),
                    Some(format!(
                        "MAVLINK EDGE ON NETWORK ADDRESS {parsed}: SIGNED, UNSIGNED OR BADLY \
                         SIGNED FRAMES ARE DROPPED"
                    )),
                    "{addr}"
                );
            }
        }

        // Hostnames and malformed strings are never resolved, with or without the override:
        for addr in [
            "localhost:14550",
            "localhost",
            "127.0.0.1",
            "",
            "127.0.0.1:99999",
        ] {
            for allow in [false, true] {
                assert_eq!(
                    MavlinkUdpBind::resolve(addr, allow),
                    Err(BindPolicyError::NotALiteralAddress(addr.to_string())),
                    "{addr} allow={allow}"
                );
            }
        }

        // The default constant resolves to the trusted companion-local edge:
        let default = MavlinkUdpBind::resolve(DEFAULT_MAVLINK_UDP_BIND, false).unwrap();
        assert_eq!(default.addr(), "127.0.0.1:14550".parse().unwrap());
        assert_eq!(default.ingress(), Trusted);

        // Operator-facing errors name the fix:
        let msg = BindPolicyError::NetworkBindRequiresOverride("0.0.0.0:14550".parse().unwrap())
            .to_string();
        assert!(
            msg.contains("0.0.0.0:14550") && msg.contains(MAVLINK_NETWORK_BIND_FLAG),
            "{msg}"
        );
        let msg = BindPolicyError::NotALiteralAddress("localhost:14550".into()).to_string();
        assert!(
            msg.contains("localhost:14550") && msg.contains("127.0.0.1:14550"),
            "{msg}"
        );
    }

    /// A non-loopback IPv4 address of this host, found by routing a UDP socket toward TEST-NET-1
    /// (`connect` on UDP sends nothing).
    fn host_non_loopback_ipv4() -> Option<std::net::Ipv4Addr> {
        let probe = std::net::UdpSocket::bind("0.0.0.0:0").ok()?;
        probe.connect("192.0.2.1:9").ok()?;
        match probe.local_addr().ok()?.ip() {
            IpAddr::V4(v4) if !v4.is_loopback() && !v4.is_unspecified() => Some(v4),
            _ => None,
        }
    }

    // spec: mavlink-edge / Loopback-default MAVLink UDP bind policy
    // spec: mavlink-edge / Bind-derived EdgeIngress fixed at construction
    #[tokio::test]
    async fn default_bind_is_unreachable_at_the_host_network_address() {
        use std::time::Duration;
        let Some(lan_ip) = host_non_loopback_ipv4() else {
            eprintln!("skipped: host has no non-loopback IPv4 address to send from");
            return;
        };
        let sender = std::net::UdpSocket::bind((lan_ip, 0)).expect("sender on LAN address");
        let mut buf = [0u8; 16];

        // Positive control: an all-interfaces bind (override given) receives a datagram sent to
        // the LAN address, so the path delivers, and the bound socket reports untrusted.
        let any = MavlinkUdpBind::resolve("0.0.0.0:0", true).unwrap();
        let (any_sock, any_ingress) = bind_mavlink_udp(&any).await.unwrap();
        assert_eq!(any_ingress, EdgeIngress::UntrustedNetworkTelemetryOnly);
        let any_port = any_sock.local_addr().unwrap().port();
        sender.send_to(b"control", (lan_ip, any_port)).unwrap();
        match tokio::time::timeout(Duration::from_secs(2), any_sock.recv_from(&mut buf)).await {
            Ok(Ok((n, _))) => assert_eq!(&buf[..n], b"control"),
            // A host firewall (macOS application firewall) can drop self-addressed LAN datagrams;
            // the negative check below means nothing then. CI (Linux) must deliver.
            _ if std::env::var_os("CI").is_none() => {
                eprintln!("skipped: {lan_ip} does not deliver to itself on this host");
                return;
            }
            other => panic!(
                "positive control: LAN datagram must reach an all-interfaces bind: {other:?}"
            ),
        }

        // Default policy (loopback, no override). It works locally ...
        let local = MavlinkUdpBind::resolve("127.0.0.1:0", false).unwrap();
        let (local_sock, local_ingress) = bind_mavlink_udp(&local).await.unwrap();
        assert_eq!(local_ingress, EdgeIngress::LoopbackTrusted);
        let local_addr = local_sock.local_addr().unwrap();
        assert!(local_addr.ip().is_loopback());
        let loop_sender = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        loop_sender.send_to(b"local", local_addr).unwrap();
        let (n, _) = tokio::time::timeout(Duration::from_secs(2), local_sock.recv_from(&mut buf))
            .await
            .expect("loopback datagram must reach the default bind")
            .unwrap();
        assert_eq!(&buf[..n], b"local");

        // ... and receives nothing sent to the same port at the LAN address.
        let sent = sender
            .send_to(b"remote", (lan_ip, local_addr.port()))
            .expect("negative probe must be sent, or the timeout below proves nothing");
        assert_eq!(sent, b"remote".len());
        assert!(
            tokio::time::timeout(Duration::from_millis(500), local_sock.recv_from(&mut buf))
                .await
                .is_err(),
            "default loopback bind must not receive datagrams addressed to {lan_ip}"
        );
    }

    // spec: mavlink-edge / Bind-derived EdgeIngress fixed at construction
    #[test]
    fn commands_from_a_resolved_network_bind_are_denied_end_to_end() {
        let make_cmd = |command: u16, p1: f32, p2: f32| MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                param1: p1,
                param2: p2,
                param3: 0.0,
                param4: 0.0,
                param5: 0.0,
                param6: 0.0,
                param7: 0.0,
                command,
                target_system: 1,
                target_component: 1,
                confirmation: 0,
            }),
        };
        let setpoint = MavlinkFrame {
            sequence: 2,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 1,
                target_system: 1,
                target_component: 1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 1.0,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            }),
        };
        let build = |addr: &str, allow: bool| {
            let bind = MavlinkUdpBind::resolve(addr, allow).unwrap();
            MavlinkEdgeAdapter::new(
                1,
                1,
                VehicleDomain::Quadcopter,
                LinkTier::SitlLocal,
                bind.ingress(),
            )
            .unwrap()
        };
        let commands = [
            make_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0),
            make_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0),
            make_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0),
            make_cmd(MAV_CMD_DO_SET_MODE, 1.0, 0xB100_0100u32 as f32),
        ];

        // Network bind with override: every command DENIED, nothing staged, setpoint dropped.
        let mut net = build("192.168.1.10:14550", true);
        for (i, cmd) in commands.iter().enumerate() {
            let now = 10_000 + i as u64 * 1_000;
            let out = net.handle_inbound_frame(now, cmd);
            assert!(out.command.is_none(), "cmd {i}");
            assert_eq!(out.outbound_frames.len(), 1, "cmd {i}");
            match &out.outbound_frames[0].message {
                MavlinkMessage::CommandAck(ack) => {
                    assert_eq!(ack.result, MAV_RESULT_DENIED, "cmd {i}");
                    assert_eq!((ack.target_system, ack.target_component), (255, 190));
                }
                other => panic!("cmd {i}: expected CommandAck, got {other:?}"),
            }
            assert_eq!(net.current_companion_mode(now), None, "cmd {i}");
        }
        let out = net.handle_inbound_frame(20_000, &setpoint);
        assert!(out.command.is_none() && out.outbound_frames.is_empty());
        assert_eq!(net.current_companion_mode(20_000), None);

        // Positive control on a loopback bind: the same frames are evaluated normally (arm and
        // disarm stay denied until #90; loiter, set-mode and the setpoint are accepted).
        let mut lo = build(DEFAULT_MAVLINK_UDP_BIND, false);
        let expected = [
            MAV_RESULT_DENIED,
            MAV_RESULT_DENIED,
            MAV_RESULT_ACCEPTED,
            MAV_RESULT_ACCEPTED,
        ];
        for (i, (cmd, want)) in commands.iter().zip(expected).enumerate() {
            let out = lo.handle_inbound_frame(10_000 + i as u64 * 1_000, cmd);
            match &out.outbound_frames[0].message {
                MavlinkMessage::CommandAck(ack) => assert_eq!(ack.result, want, "cmd {i}"),
                other => panic!("cmd {i}: expected CommandAck, got {other:?}"),
            }
            assert_eq!(
                out.command.is_some(),
                want == MAV_RESULT_ACCEPTED,
                "cmd {i}"
            );
        }
        assert!(lo.handle_inbound_frame(20_000, &setpoint).command.is_some());
    }

    // spec: mavlink-edge / Bind-derived EdgeIngress fixed at construction
    #[tokio::test]
    async fn bind_refuses_a_socket_whose_bound_trust_differs_from_the_resolved_trust() {
        use EdgeIngress::{LoopbackTrusted as Trusted, UntrustedNetworkTelemetryOnly as Untrusted};
        // Oracle: spec line "the bind helper SHALL re-check the bound socket's local address
        // against the resolved trust". Port 0 is ephemeral, so only the trust class is compared.
        // `MavlinkUdpBind` is built directly to forge resolved trust that `resolve` never emits.
        let cases: [(&str, EdgeIngress, Option<EdgeIngress>); 4] = [
            ("127.0.0.1:0", Trusted, Some(Trusted)),
            ("0.0.0.0:0", Untrusted, Some(Untrusted)),
            // Resolved untrusted, bound loopback:
            ("127.0.0.1:0", Untrusted, None),
            // Resolved trusted, bound all-interfaces:
            ("0.0.0.0:0", Trusted, None),
        ];
        for (addr, resolved, want) in cases {
            let bind = MavlinkUdpBind {
                addr: addr.parse().unwrap(),
                ingress: resolved,
            };
            match (bind_mavlink_udp(&bind).await, want) {
                (Ok((sock, ingress)), Some(expected)) => {
                    assert_eq!(ingress, expected, "{addr} {resolved:?}");
                    assert_eq!(
                        sock.local_addr().unwrap().ip(),
                        bind.addr().ip(),
                        "{addr} {resolved:?}"
                    );
                }
                (Err(err), None) => {
                    assert_eq!(
                        err.kind(),
                        std::io::ErrorKind::InvalidData,
                        "{addr} {resolved:?}"
                    );
                }
                (got, want) => panic!(
                    "{addr} {resolved:?}: got {:?}, want {want:?}",
                    got.map(|(_, ingress)| ingress)
                ),
            }
        }
    }

    // ---- MAVLink v2 message signing (#95) ----

    /// Signed `#0 HEARTBEAT` (seq 5, sysid 1, compid 1, custom_mode 0x01020304, type 2,
    /// autopilot 0, base_mode 0x81, status 4, version 3), key `01..=20`, link 7, timestamp
    /// `0x1234_5678_9ABC`. Every byte, the CRC and the signature were computed outside this crate
    /// by Python's `hashlib` and a hand-written CRC-16/MCRF4XX (`CRC_EXTRA` 50):
    /// `sha256(key + covered + bytes([7]) + ts.to_bytes(6, "little")).digest()[:6]`.
    const GOLDEN_SIGNED_HEARTBEAT: [u8; 34] = [
        0xFD, 0x09, 0x01, 0x00, 0x05, 0x01, 0x01, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01, 0x02,
        0x00, 0x81, 0x04, 0x03, 0xE7, 0x57, 0x07, 0xBC, 0x9A, 0x78, 0x56, 0x34, 0x12, 0x1B, 0x58,
        0xA1, 0xF7, 0x98, 0xB6,
    ];

    fn golden_key() -> MavlinkSigningKey {
        let mut key = [0u8; 32];
        for (i, b) in key.iter_mut().enumerate() {
            *b = i as u8 + 1;
        }
        MavlinkSigningKey::from_bytes(key)
    }

    fn test_key() -> MavlinkSigningKey {
        MavlinkSigningKey::from_bytes([0xA5; 32])
    }

    /// Local signing time used by the signed-ingress tests (an arbitrary 2026-era value).
    const NOW_TS: u64 = 37_000_000_000_000;

    fn gcs_cmd(command: u16, p1: f32, p2: f32) -> MavlinkFrame {
        MavlinkFrame {
            sequence: 3,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                target_system: 1,
                target_component: 1,
                command,
                confirmation: 0,
                param1: p1,
                param2: p2,
                param3: 0.0,
                param4: 0.0,
                param5: 0.0,
                param6: 0.0,
                param7: 0.0,
            }),
        }
    }

    /// `DO_SET_MODE` with an f32-exact `0xB1` word for a quadcopter in `kind`.
    fn set_mode(kind: CompanionModeKind) -> MavlinkFrame {
        let word = 0xB100_0000u32 | (u32::from(kind as u8) << 8);
        gcs_cmd(MAV_CMD_DO_SET_MODE, 1.0, word as f32)
    }

    fn local_ned_setpoint() -> MavlinkFrame {
        MavlinkFrame {
            sequence: 4,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 0,
                target_system: 1,
                target_component: 1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 1.0,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            }),
        }
    }

    fn signed_rx(
        frame: &MavlinkFrame,
        key: &MavlinkSigningKey,
        link_id: u8,
        ts: u64,
    ) -> ReceivedFrame {
        decode_received(&encode_signed_frame(frame, key, link_id, ts).unwrap()).unwrap()
    }

    /// A signed adapter that has just started: no clock observed yet.
    fn fresh_signed_adapter() -> MavlinkEdgeAdapter {
        MavlinkEdgeAdapter::new_signed(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::SitlLocal,
            test_key(),
            9,
        )
        .expect("signed adapter")
    }

    /// A signed adapter that started 10 s before `NOW_TS`, past the `OPEN-Q-8` startup gate, for
    /// tests about everything except startup.
    fn signed_adapter() -> MavlinkEdgeAdapter {
        let mut a = fresh_signed_adapter();
        a.signing
            .as_mut()
            .unwrap()
            .observe_clock(NOW_TS - 1_000_000);
        a
    }

    fn loopback_adapter() -> MavlinkEdgeAdapter {
        MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .expect("loopback adapter")
    }

    fn only_ack(out: &InboundOutcome) -> u8 {
        assert_eq!(out.outbound_frames.len(), 1, "{out:?}");
        match &out.outbound_frames[0].message {
            MavlinkMessage::CommandAck(ack) => ack.result,
            other => panic!("expected COMMAND_ACK, got {other:?}"),
        }
    }

    fn assert_no_effect(out: &InboundOutcome) {
        assert_eq!(out, &InboundOutcome::none());
    }

    // spec: mavlink-edge / Signed MAVLink v2 frame verification
    #[test]
    fn signed_heartbeat_matches_hashlib_golden_vector_and_any_tamper_fails() {
        let hb = MavlinkFrame {
            sequence: 5,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0x0102_0304,
                mav_type: 2,
                autopilot: 0,
                base_mode: 0x81,
                system_status: 4,
                mavlink_version: 3,
            }),
        };
        let key = golden_key();
        assert_eq!(
            encode_signed_frame(&hb, &key, 7, 0x1234_5678_9ABC).unwrap(),
            GOLDEN_SIGNED_HEARTBEAT
        );
        let rx = decode_received(&GOLDEN_SIGNED_HEARTBEAT).unwrap();
        assert_eq!(rx.frame, hb);
        let part = rx.signed.clone().expect("signed");
        assert_eq!(
            part.trailer,
            SignatureTrailer {
                link_id: 7,
                timestamp: 0x1234_5678_9ABC,
                signature: [0x1B, 0x58, 0xA1, 0xF7, 0x98, 0xB6],
            }
        );
        assert!(signature_verifies(&key, &part));
        // Read-only views carry the 48-bit wire values.
        let trailer = rx.signed().unwrap().trailer();
        assert_eq!(
            (trailer.link_id(), trailer.timestamp(), trailer.signature()),
            (7, 0x1234_5678_9ABC, [0x1B, 0x58, 0xA1, 0xF7, 0x98, 0xB6])
        );
        assert_eq!(rx.frame(), &hb);

        // The unsigned APIs never hand out a signed frame.
        assert_eq!(
            decode_frame(&GOLDEN_SIGNED_HEARTBEAT),
            Err(MavlinkError::UnsupportedIncompatFlags(MAVLINK_IFLAG_SIGNED))
        );

        // Any single covered bit, the link ID, the timestamp, the signature or the key changes
        // the outcome.
        for i in 0..part.covered.len() {
            for bit in 0..8 {
                let mut t = part.clone();
                t.covered[i] ^= 1 << bit;
                assert!(!signature_verifies(&key, &t), "covered byte {i} bit {bit}");
            }
        }
        let mut t = part.clone();
        t.trailer.link_id ^= 1;
        assert!(!signature_verifies(&key, &t));
        for bit in 0..48 {
            let mut t = part.clone();
            t.trailer.timestamp ^= 1 << bit;
            assert!(!signature_verifies(&key, &t), "timestamp bit {bit}");
        }
        for i in 0..6 {
            let mut t = part.clone();
            t.trailer.signature[i] ^= 0x80;
            assert!(!signature_verifies(&key, &t), "signature byte {i}");
        }
        let mut other = [0u8; 32];
        for (i, b) in other.iter_mut().enumerate() {
            *b = i as u8 + 1;
        }
        other[31] ^= 1;
        assert!(!signature_verifies(
            &MavlinkSigningKey::from_bytes(other),
            &part
        ));

        // Only the signed bit is understood; any other incompat flag still fails.
        for flags in [0x02u8, 0x03, 0x80] {
            let mut bytes = GOLDEN_SIGNED_HEARTBEAT;
            bytes[2] = flags;
            assert_eq!(
                decode_received(&bytes),
                Err(MavlinkError::UnsupportedIncompatFlags(flags))
            );
        }
        // A signed frame missing one trailer byte is truncated, not decoded.
        assert_eq!(
            decode_received(&GOLDEN_SIGNED_HEARTBEAT[..33]),
            Err(MavlinkError::TruncatedFrame {
                len: 33,
                expected: 34
            })
        );
    }

    // spec: mavlink-edge / Bounded MavlinkStreamParser input, retained buffer, outcomes, and resynchronization work
    #[test]
    fn signed_heartbeat_decodes_at_every_chunking_within_280_byte_bound() {
        assert_eq!(MAVLINK_V2_MAX_FRAME_LEN, 280);
        let unsigned = encode_frame(&MavlinkFrame {
            sequence: 6,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0,
                mav_type: 2,
                autopilot: 0,
                base_mode: 0,
                system_status: 4,
                mavlink_version: 3,
            }),
        })
        .unwrap();
        let mut stream = vec![0x00, 0x55];
        stream.extend_from_slice(&GOLDEN_SIGNED_HEARTBEAT);
        stream.extend_from_slice(&unsigned);
        let golden = decode_received(&GOLDEN_SIGNED_HEARTBEAT).unwrap();
        let plain = decode_frame(&unsigned).unwrap();
        for chunk_size in [1usize, 2, 7, 13, 33, 34, 35, MAVLINK_STREAM_MAX_BATCH_BYTES] {
            let mut received = MavlinkStreamParser::new();
            let mut unsigned_only = MavlinkStreamParser::new();
            let mut got_rx = Vec::new();
            let mut got_plain = Vec::new();
            for chunk in stream.chunks(chunk_size) {
                got_rx.extend(received.push_received(chunk));
                got_plain.extend(unsigned_only.push_bytes(chunk));
                assert!(received.buf.len() < 280);
                assert!(unsigned_only.buf.len() < 280);
            }
            // Noise error counts may differ by chunking; the decoded frames may not.
            let noise = |e: &MavlinkError| matches!(e, MavlinkError::NonV2Magic(_));
            assert!(got_rx.iter().filter_map(|r| r.as_ref().err()).all(noise));
            assert_eq!(
                got_rx
                    .into_iter()
                    .filter_map(Result::ok)
                    .collect::<Vec<_>>(),
                vec![
                    golden.clone(),
                    ReceivedFrame {
                        frame: plain.clone(),
                        signed: None
                    },
                ],
                "chunk_size={chunk_size}"
            );
            // The unsigned API consumes the signed frame whole and refuses it once.
            let (oks, errs): (Vec<_>, Vec<_>) = got_plain.into_iter().partition(Result::is_ok);
            assert_eq!(oks, vec![Ok(plain.clone())], "chunk_size={chunk_size}");
            let refused: Vec<_> = errs
                .into_iter()
                .filter_map(Result::err)
                .filter(|e| !noise(e))
                .collect();
            assert_eq!(
                refused,
                vec![MavlinkError::UnsupportedIncompatFlags(MAVLINK_IFLAG_SIGNED)],
                "chunk_size={chunk_size}"
            );
        }
    }

    // spec: mavlink-edge / Signed-frame replay stream table
    #[test]
    fn replays_are_dropped_and_forgeries_never_advance_replay_state() {
        let key = test_key();
        let hold = gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0);
        let mut a = signed_adapter();

        let first = signed_rx(&hold, &key, 1, NOW_TS);
        assert_eq!(
            only_ack(&a.handle_inbound_received(1_000, NOW_TS, &first)),
            MAV_RESULT_ACCEPTED
        );
        // The identical frame again is a replay.
        assert_no_effect(&a.handle_inbound_received(2_000, NOW_TS, &first));

        // A wrong-key frame far in the future is dropped and must not raise the stream's high
        // water mark: a genuine frame timestamped below the forgery is still accepted.
        let forged = signed_rx(&hold, &golden_key(), 1, NOW_TS + 1_000_000);
        assert_no_effect(&a.handle_inbound_received(3_000, NOW_TS, &forged));
        let genuine = signed_rx(&hold, &key, 1, NOW_TS + 500);
        assert_eq!(
            only_ack(&a.handle_inbound_received(4_000, NOW_TS, &genuine)),
            MAV_RESULT_ACCEPTED
        );

        // A new stream may start at most 60 s behind local signing time.
        let stale = signed_rx(&hold, &key, 2, NOW_TS - 6_100_000);
        assert_no_effect(&a.handle_inbound_received(5_000, NOW_TS, &stale));
        let lagging = signed_rx(&hold, &key, 3, NOW_TS - 5_900_000);
        assert_eq!(
            only_ack(&a.handle_inbound_received(6_000, NOW_TS, &lagging)),
            MAV_RESULT_ACCEPTED
        );
        // Exactly 60 s behind is "not more than 60 s behind", so it is accepted.
        let boundary = signed_rx(&hold, &key, 4, NOW_TS - 6_000_000);
        assert_eq!(
            only_ack(&a.handle_inbound_received(7_000, NOW_TS, &boundary)),
            MAV_RESULT_ACCEPTED
        );
    }

    // spec: mavlink-edge / Signed-frame replay stream table
    #[test]
    fn a_full_replay_table_refuses_new_streams_and_keeps_existing_ones() {
        let key = test_key();
        let hold = gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0);
        let mut a = signed_adapter();
        for link in 0..64u8 {
            let rx = signed_rx(&hold, &key, link, NOW_TS);
            assert_eq!(
                only_ack(&a.handle_inbound_received(1_000, NOW_TS, &rx)),
                MAV_RESULT_ACCEPTED,
                "link {link}"
            );
        }
        let sixty_fifth = signed_rx(&hold, &key, 64, NOW_TS);
        assert_no_effect(&a.handle_inbound_received(2_000, NOW_TS, &sixty_fifth));
        let first_again = signed_rx(&hold, &key, 0, NOW_TS + 1);
        assert_eq!(
            only_ack(&a.handle_inbound_received(3_000, NOW_TS, &first_again)),
            MAV_RESULT_ACCEPTED
        );
    }

    // spec: mavlink-edge / Signed network ingress
    #[test]
    fn network_signed_drops_unsigned_and_forged_commands_and_matches_loopback_when_signed() {
        assert_eq!(
            MavlinkEdgeAdapter::new(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                VehicleDomain::Quadcopter,
                LinkTier::SitlLocal,
                EdgeIngress::NetworkSigned,
            )
            .unwrap_err(),
            MavlinkError::SigningKeyRequired
        );
        let key = test_key();
        let commands = [
            gcs_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0),
            gcs_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0),
            set_mode(CompanionModeKind::HoldPosition),
        ];
        let mut a = signed_adapter();
        assert_eq!(a.ingress(), EdgeIngress::NetworkSigned);
        for (i, cmd) in commands.iter().enumerate() {
            let now = 1_000 + i as u64;
            assert_no_effect(&a.handle_inbound_frame(now, cmd));
            let unsigned_rx = decode_received(&encode_frame(cmd).unwrap()).unwrap();
            assert_no_effect(&a.handle_inbound_received(now, NOW_TS, &unsigned_rx));
            let forged = signed_rx(cmd, &golden_key(), 1, NOW_TS + i as u64);
            assert_no_effect(&a.handle_inbound_received(now, NOW_TS, &forged));
        }
        let gcs_hb = MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0,
                mav_type: MAV_TYPE_GCS,
                autopilot: 0,
                base_mode: 0,
                system_status: 4,
                mavlink_version: 3,
            }),
        };
        assert_no_effect(&a.handle_inbound_frame(1_500, &gcs_hb));
        assert_eq!(a.current_companion_mode(2_000), None);
        assert_eq!(a.last_gcs_heartbeat_us(), None);

        // Correctly signed: the same result a loopback adapter gives for the unsigned command.
        let mut lo = loopback_adapter();
        for (i, cmd) in commands.iter().enumerate() {
            let now = 10_000 + i as u64;
            let signed = a.handle_inbound_received(
                now,
                NOW_TS,
                &signed_rx(cmd, &key, 1, NOW_TS + 10 + i as u64),
            );
            let loopback = lo.handle_inbound_frame(now, cmd);
            assert_eq!(only_ack(&signed), only_ack(&loopback), "command {i}");
            assert_eq!(signed.command, loopback.command, "command {i}");
            assert_eq!(
                a.current_companion_mode(now),
                lo.current_companion_mode(now),
                "command {i}"
            );
        }
        assert_eq!(
            only_ack(&lo.handle_inbound_frame(20_000, &commands[0])),
            MAV_RESULT_DENIED
        );
        assert_eq!(
            a.current_companion_mode(20_000),
            Some(CompanionMode::HoldPosition)
        );
        let hb =
            a.handle_inbound_received(30_000, NOW_TS, &signed_rx(&gcs_hb, &key, 1, NOW_TS + 100));
        assert_no_effect(&hb);
        assert_eq!(a.last_gcs_heartbeat_us(), Some(30_000));

        // A network bind without a key keeps the #41 behaviour: signed frames are dropped.
        let mut untrusted = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::SitlLocal,
            EdgeIngress::UntrustedNetworkTelemetryOnly,
        )
        .unwrap();
        assert_no_effect(&untrusted.handle_inbound_received(
            1_000,
            NOW_TS,
            &signed_rx(&commands[2], &key, 1, NOW_TS),
        ));
        assert_eq!(untrusted.current_companion_mode(1_000), None);
    }

    // spec: mavlink-edge / Signed start-command clock bound
    #[test]
    fn signed_start_commands_need_clocks_within_5s_and_stops_do_not() {
        let key = test_key();
        let six_s = 600_000;
        let four_s = 400_000;
        let mut a = signed_adapter();

        let teleop = set_mode(CompanionModeKind::TeleopVelocity);
        assert_no_effect(&a.handle_inbound_received(
            1_000,
            NOW_TS,
            &signed_rx(&teleop, &key, 1, NOW_TS + six_s),
        ));
        assert_no_effect(&a.handle_inbound_received(
            1_000,
            NOW_TS,
            &signed_rx(&local_ned_setpoint(), &key, 2, NOW_TS - six_s),
        ));
        let arm = gcs_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0);
        assert_no_effect(&a.handle_inbound_received(
            1_000,
            NOW_TS,
            &signed_rx(&arm, &key, 3, NOW_TS + six_s),
        ));
        assert_eq!(a.current_companion_mode(1_000), None);

        // Stops are honoured at the same offset.
        let hold = gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0);
        assert_eq!(
            only_ack(&a.handle_inbound_received(
                2_000,
                NOW_TS,
                &signed_rx(&hold, &key, 4, NOW_TS - six_s)
            )),
            MAV_RESULT_ACCEPTED
        );
        assert_eq!(
            a.current_companion_mode(2_000),
            Some(CompanionMode::HoldPosition)
        );
        let hold_mode = set_mode(CompanionModeKind::HoldPosition);
        assert_eq!(
            only_ack(&a.handle_inbound_received(
                2_500,
                NOW_TS,
                &signed_rx(&hold_mode, &key, 5, NOW_TS + six_s)
            )),
            MAV_RESULT_ACCEPTED
        );
        let disarm = gcs_cmd(MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0);
        assert_eq!(
            only_ack(&a.handle_inbound_received(
                2_600,
                NOW_TS,
                &signed_rx(&disarm, &key, 6, NOW_TS + six_s)
            )),
            MAV_RESULT_DENIED
        );

        // A signed GCS heartbeat counts as liveness however far the clocks disagree.
        let gcs_hb = MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0,
                mav_type: MAV_TYPE_GCS,
                autopilot: 0,
                base_mode: 0,
                system_status: 4,
                mavlink_version: 3,
            }),
        };
        assert_no_effect(&a.handle_inbound_received(
            2_700,
            NOW_TS,
            &signed_rx(&gcs_hb, &key, 10, NOW_TS + six_s),
        ));
        assert_eq!(a.last_gcs_heartbeat_us(), Some(2_700));

        // Exactly 5 s off is within the bound.
        assert_eq!(
            only_ack(&a.handle_inbound_received(
                2_800,
                NOW_TS,
                &signed_rx(&teleop, &key, 11, NOW_TS + 500_000)
            )),
            MAV_RESULT_ACCEPTED
        );

        // Inside 5 s, start commands are accepted.
        assert_eq!(
            only_ack(&a.handle_inbound_received(
                3_000,
                NOW_TS,
                &signed_rx(&teleop, &key, 7, NOW_TS + four_s)
            )),
            MAV_RESULT_ACCEPTED
        );
        // A sender 4 s behind is accepted once its timestamps pass the start watermark (the
        // first local signing time this adapter saw, NOW_TS).
        let later = NOW_TS + 500_000;
        let sp = a.handle_inbound_received(
            3_100,
            later,
            &signed_rx(&local_ned_setpoint(), &key, 8, later - four_s),
        );
        assert!(sp.command.is_some(), "{sp:?}");
    }

    // spec: mavlink-edge / Signed start-command clock bound
    #[test]
    fn signing_timestamp_counts_10us_ticks_since_2015() {
        assert_eq!(signing_timestamp_from_unix_us(1_420_070_400_000_000), 0);
        assert_eq!(
            signing_timestamp_from_unix_us(1_420_070_401_000_000),
            100_000
        );
        assert_eq!(signing_timestamp_from_unix_us(1_420_070_400_000_019), 1);
        assert_eq!(signing_timestamp_from_unix_us(0), 0);
    }

    // spec: mavlink-edge / Signed outbound frames on NetworkSigned
    #[test]
    fn network_signed_outbound_frames_verify_with_strictly_increasing_timestamps() {
        let verify_key = test_key();
        let mut a = signed_adapter();
        let mut state = sample_edge_input(LinkTier::SitlLocal);
        let mut last = None;
        let mut count = 0;
        for step in 0..30u64 {
            let now_us = step * 50_000;
            state.telemetry_rx_us = now_us;
            let mut frames = a.poll_outbound(now_us, &state);
            let hold = signed_rx(
                &gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0),
                &verify_key,
                1,
                NOW_TS + step,
            );
            frames.extend(
                a.handle_inbound_received(now_us, NOW_TS, &hold)
                    .outbound_frames,
            );
            for frame in &frames {
                let rx = decode_received(&a.encode_outbound(frame, NOW_TS).unwrap()).unwrap();
                assert_eq!(&rx.frame, frame);
                let part = rx.signed.expect("signed outbound");
                assert!(signature_verifies(&verify_key, &part));
                assert_eq!(part.trailer.link_id, 9);
                assert!(part.trailer.timestamp >= NOW_TS);
                if let Some(prev) = last {
                    assert!(part.trailer.timestamp > prev);
                }
                last = Some(part.trailer.timestamp);
                count += 1;
            }
        }
        assert!(count > 30, "telemetry and acks were emitted: {count}");

        // Loopback and keyless network adapters stay unsigned.
        let frame = gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0);
        let mut lo = loopback_adapter();
        assert_eq!(
            lo.encode_outbound(&frame, NOW_TS).unwrap(),
            encode_frame(&frame).unwrap()
        );
        let mut untrusted = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::SitlLocal,
            EdgeIngress::UntrustedNetworkTelemetryOnly,
        )
        .unwrap();
        assert_eq!(
            untrusted.encode_outbound(&frame, NOW_TS).unwrap(),
            encode_frame(&frame).unwrap()
        );
    }

    // spec: mavlink-edge / Local-only signing key provisioning
    #[test]
    fn signing_key_file_loads_only_32_byte_owner_only_files_and_stays_redacted() {
        let dir = std::env::temp_dir().join(format!("bbnav-signing-key-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir(&dir).unwrap();
        let write = |name: &str, len: usize, mode: u32| {
            let path = dir.join(name);
            std::fs::write(&path, vec![0xA5; len]).unwrap();
            std::fs::set_permissions(&path, std::fs::Permissions::from_mode(mode)).unwrap();
            path
        };
        let ok = MavlinkSigningKey::load(&write("ok", 32, 0o600)).expect("32-byte 0600 key");
        assert_eq!(ok.0, [0xA5; 32]);
        assert_eq!(
            MavlinkSigningKey::load(&write("short", 31, 0o600)).unwrap_err(),
            SigningKeyError::WrongLength(31)
        );
        assert_eq!(
            MavlinkSigningKey::load(&write("long", 33, 0o600)).unwrap_err(),
            SigningKeyError::WrongLength(33)
        );
        assert_eq!(
            MavlinkSigningKey::load(&write("open", 32, 0o644)).unwrap_err(),
            SigningKeyError::PermissionsTooOpen(0o644)
        );
        assert_eq!(
            MavlinkSigningKey::load(&write("group", 32, 0o640)).unwrap_err(),
            SigningKeyError::PermissionsTooOpen(0o640)
        );
        assert_eq!(
            MavlinkSigningKey::load(&dir.join("missing")).unwrap_err(),
            SigningKeyError::Io(std::io::ErrorKind::NotFound)
        );
        std::fs::set_permissions(&dir, std::fs::Permissions::from_mode(0o700)).unwrap();
        assert_eq!(
            MavlinkSigningKey::load(&dir).unwrap_err(),
            SigningKeyError::NotAFile
        );

        // Neither the key nor a signed adapter's Debug output carries key bytes.
        assert_eq!(format!("{ok:?}"), "MavlinkSigningKey(<redacted>)");
        let adapter = MavlinkEdgeAdapter::new_signed(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::SitlLocal,
            ok,
            0,
        )
        .unwrap();
        let debug = format!("{adapter:?}");
        assert!(debug.contains("MavlinkSigningKey(<redacted>)"));
        assert!(!debug.contains("165"), "key byte 0xA5 leaked: {debug}");

        // SETUP_SIGNING (#256) is outside the allowlist and is never decoded.
        let mut setup = vec![0xFD, 42, 0, 0, 0, 255, 190, 0x00, 0x01, 0x00];
        setup.extend_from_slice(&[0u8; 44]);
        assert_eq!(
            MavlinkStreamParser::new().push_received(&setup),
            vec![Err(MavlinkError::UnsupportedMessageId(256))]
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    // ---- Round 1 review fixes (#95, PR #104) ----

    // spec: mavlink-edge / Signed start-command clock bound
    #[test]
    fn with_the_local_clock_unset_signed_starts_are_refused_and_holds_honoured() {
        let key = test_key();
        let mut a = signed_adapter();
        let unset = SIGNING_CLOCK_UNSET;
        // Two unset clocks agree to the tick, and the start is still refused.
        let teleop = set_mode(CompanionModeKind::TeleopVelocity);
        assert_no_effect(&a.handle_inbound_received(1_000, unset, &signed_rx(&teleop, &key, 1, 0)));
        assert_no_effect(&a.handle_inbound_received(
            1_000,
            unset,
            &signed_rx(&local_ned_setpoint(), &key, 2, 100),
        ));
        assert_eq!(a.current_companion_mode(1_000), None);
        let hold = gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0);
        assert_eq!(
            only_ack(&a.handle_inbound_received(2_000, unset, &signed_rx(&hold, &key, 3, 0))),
            MAV_RESULT_ACCEPTED
        );
        assert_eq!(
            a.current_companion_mode(2_000),
            Some(CompanionMode::HoldPosition)
        );
    }

    // spec: mavlink-edge / Signed-frame replay stream table
    // spec: mavlink-edge / Signed start-command clock bound
    #[test]
    fn a_start_refused_by_the_clock_bound_leaves_replay_state_untouched() {
        let key = test_key();
        let hold = gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0);
        let teleop = set_mode(CompanionModeKind::TeleopVelocity);

        // Same stream: a fast-clock start is refused, then the sender corrects its clock and a
        // fresh hold timestamped below the refused start is accepted.
        let mut a = signed_adapter();
        assert_no_effect(&a.handle_inbound_received(
            1_000,
            NOW_TS,
            &signed_rx(&teleop, &key, 1, NOW_TS + 600_000),
        ));
        assert_eq!(
            only_ack(&a.handle_inbound_received(
                2_000,
                NOW_TS,
                &signed_rx(&hold, &key, 1, NOW_TS + 1)
            )),
            MAV_RESULT_ACCEPTED
        );

        // A refused start on a new stream takes no slot: with 63 streams in use, a refused start
        // on stream 64 leaves room for a hold on another stream, and only then is the table full.
        let mut b = signed_adapter();
        for link in 0..63u8 {
            assert_eq!(
                only_ack(&b.handle_inbound_received(
                    1_000,
                    NOW_TS,
                    &signed_rx(&hold, &key, link, NOW_TS)
                )),
                MAV_RESULT_ACCEPTED
            );
        }
        assert_no_effect(&b.handle_inbound_received(
            2_000,
            NOW_TS,
            &signed_rx(&teleop, &key, 63, NOW_TS - 600_000),
        ));
        assert_eq!(
            only_ack(&b.handle_inbound_received(
                3_000,
                NOW_TS,
                &signed_rx(&hold, &key, 64, NOW_TS)
            )),
            MAV_RESULT_ACCEPTED
        );
        assert_no_effect(&b.handle_inbound_received(
            4_000,
            NOW_TS,
            &signed_rx(&hold, &key, 65, NOW_TS),
        ));
    }

    // spec: mavlink-edge / Signed network ingress
    // spec: mavlink-edge / Bounded inbound velocity, mode, arming, and SitlLocal-only fault command translation
    #[test]
    fn sitl_fault_injection_needs_loopback_even_for_verified_signed_frames() {
        let key = test_key();
        let fault = gcs_cmd(MAV_CMD_USER_1, 350.0, 1.0);
        let mut network = signed_adapter();
        assert_eq!(network.link_tier(), LinkTier::SitlLocal);
        let out =
            // Timestamped after the start watermark so only the fault gate can refuse it.
            network.handle_inbound_received(1_000, NOW_TS, &signed_rx(&fault, &key, 1, NOW_TS + 1));
        assert_eq!(only_ack(&out), MAV_RESULT_DENIED);
        assert_eq!(out.sitl_fault, None);

        let mut lo = loopback_adapter();
        let out = lo.handle_inbound_frame(1_000, &fault);
        assert_eq!(only_ack(&out), MAV_RESULT_ACCEPTED);
        assert!(out.sitl_fault.is_some());

        let mut keyed = MavlinkEdgeAdapter::new_keyed_loopback(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::SitlLocal,
            test_key(),
        )
        .unwrap();
        let out = keyed.handle_inbound_received(1_000, NOW_TS, &signed_rx(&fault, &key, 1, NOW_TS));
        assert_eq!(only_ack(&out), MAV_RESULT_ACCEPTED);
        assert!(out.sitl_fault.is_some());
    }

    // spec: mavlink-edge / Keyed loopback verification
    #[test]
    fn keyed_loopback_keeps_unsigned_traffic_and_verifies_signed_frames() {
        let key = test_key();
        let mut a = MavlinkEdgeAdapter::new_keyed_loopback(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::SitlLocal,
            test_key(),
        )
        .unwrap();
        assert_eq!(a.ingress(), EdgeIngress::LoopbackTrusted);
        let hold = set_mode(CompanionModeKind::HoldPosition);
        // Unsigned input: the loopback rules, through both entry points.
        assert_eq!(
            only_ack(&a.handle_inbound_frame(1_000, &hold)),
            MAV_RESULT_ACCEPTED
        );
        let unsigned_rx = decode_received(&encode_frame(&hold).unwrap()).unwrap();
        assert_eq!(
            only_ack(&a.handle_inbound_received(1_100, NOW_TS, &unsigned_rx)),
            MAV_RESULT_ACCEPTED
        );
        // Valid signed input is accepted once; its replay and a wrong-key frame are dropped.
        let loiter = gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0);
        let good = signed_rx(&loiter, &key, 1, NOW_TS);
        assert_eq!(
            only_ack(&a.handle_inbound_received(2_000, NOW_TS, &good)),
            MAV_RESULT_ACCEPTED
        );
        assert_no_effect(&a.handle_inbound_received(2_100, NOW_TS, &good));
        assert_no_effect(&a.handle_inbound_received(
            2_200,
            NOW_TS,
            &signed_rx(&loiter, &golden_key(), 1, NOW_TS + 1),
        ));
        // The network-only start-command clock bound does not apply on loopback, where the same
        // command unsigned is accepted anyway.
        let teleop = set_mode(CompanionModeKind::TeleopVelocity);
        assert_eq!(
            only_ack(&a.handle_inbound_received(
                3_000,
                NOW_TS,
                &signed_rx(&teleop, &key, 2, NOW_TS + 600_000)
            )),
            MAV_RESULT_ACCEPTED
        );
        // Loopback output stays unsigned.
        assert_eq!(
            a.encode_outbound(&loiter, NOW_TS).unwrap(),
            encode_frame(&loiter).unwrap()
        );
    }

    // spec: mavlink-edge / Signed outbound frames on NetworkSigned
    #[test]
    fn outbound_signing_refuses_a_timestamp_past_48_bits_and_keeps_the_last_one() {
        let frame = gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0);
        let max = 0xFFFF_FFFF_FFFF_u64;
        let mut a = signed_adapter();
        let last_legal = decode_received(&a.encode_outbound(&frame, max).unwrap()).unwrap();
        assert_eq!(last_legal.signed().unwrap().trailer().timestamp(), max);
        for _ in 0..2 {
            assert_eq!(
                a.encode_outbound(&frame, max),
                Err(MavlinkError::SigningTimestampExhausted)
            );
            assert_eq!(a.signing.as_ref().unwrap().last_tx_timestamp, Some(max));
        }

        let mut b = fresh_signed_adapter();
        assert_eq!(
            b.encode_outbound(&frame, max + 1),
            Err(MavlinkError::SigningTimestampExhausted)
        );
        assert_eq!(b.signing.as_ref().unwrap().last_tx_timestamp, None);
        // The unrepresentable reading fixes no start watermark either.
        assert_eq!(b.signing.as_ref().unwrap().start_watermark, None);
        let first = decode_received(&b.encode_outbound(&frame, NOW_TS).unwrap()).unwrap();
        assert_eq!(first.signed().unwrap().trailer().timestamp(), NOW_TS);
        // After the corrected clock sample, inbound signed starts work again once past the
        // startup gate.
        assert_eq!(b.signing.as_ref().unwrap().start_watermark, Some(NOW_TS));
        let teleop = set_mode(CompanionModeKind::TeleopVelocity);
        let past_gate = NOW_TS + 500_001;
        assert_eq!(
            only_ack(&b.handle_inbound_received(
                1_000,
                past_gate,
                &signed_rx(&teleop, &test_key(), 1, past_gate)
            )),
            MAV_RESULT_ACCEPTED
        );
        // The inbound path ignores an out-of-range reading the same way, and a start seen while
        // no watermark exists is refused.
        let mut c = fresh_signed_adapter();
        assert_no_effect(&c.handle_inbound_received(
            1_000,
            max + 1,
            &signed_rx(&teleop, &test_key(), 1, max),
        ));
        assert_eq!(c.signing.as_ref().unwrap().start_watermark, None);
    }

    // spec: mavlink-edge / Signed start watermark across companion restarts
    #[test]
    fn the_first_inbound_clock_sample_sets_the_watermark_even_for_an_unsigned_or_forged_frame() {
        let key = test_key();
        let teleop = set_mode(CompanionModeKind::TeleopVelocity);
        let hold = gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0);
        for first in [
            decode_received(&encode_frame(&hold).unwrap()).unwrap(),
            signed_rx(&hold, &golden_key(), 1, NOW_TS),
        ] {
            let mut a = fresh_signed_adapter();
            assert_no_effect(&a.handle_inbound_received(1_000, NOW_TS, &first));
            assert_eq!(a.signing.as_ref().unwrap().start_watermark, Some(NOW_TS));
            // A genuine start past the startup gate, sent before the second local observation, is
            // accepted; had the watermark waited for that observation it would be refused.
            let sent = NOW_TS + 500_010;
            assert_eq!(
                only_ack(&a.handle_inbound_received(
                    2_000,
                    sent + 10,
                    &signed_rx(&teleop, &key, 2, sent)
                )),
                MAV_RESULT_ACCEPTED
            );
        }
    }

    // spec: mavlink-edge / Signed start watermark across companion restarts
    #[test]
    fn after_a_restart_starts_captured_before_it_are_dropped_and_holds_work_at_once() {
        let key = test_key();
        let teleop = set_mode(CompanionModeKind::TeleopVelocity);
        let hold = gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0);
        let bound = SIGNING_START_COMMAND_MAX_OFFSET; // 5 s
        assert_eq!(bound, 500_000);

        // The companion restarts and first reads its clock at `w`. Each sender sent a start and a
        // setpoint one tick before `w` in real time, stamped with its own clock skew; those are the
        // captures an attacker replays, still inside every clock window.
        let w = NOW_TS;
        for (skew, link) in [(-500_000i64, 1u8), (0, 2), (500_000, 3)] {
            let stamp = (w - 1).checked_add_signed(skew).unwrap();
            let mut after = fresh_signed_adapter();
            let replayed_start = signed_rx(&teleop, &key, link, stamp);
            let replayed_setpoint = signed_rx(&local_ned_setpoint(), &key, link + 10, stamp);
            assert_no_effect(&after.handle_inbound_received(10, w, &replayed_start));
            assert_no_effect(&after.handle_inbound_received(20, w, &replayed_setpoint));
            assert_eq!(after.current_companion_mode(20), None, "skew {skew}");
            // A replayed hold from the same sender is honoured at once.
            assert_eq!(
                only_ack(&after.handle_inbound_received(
                    30,
                    w,
                    &signed_rx(&hold, &key, link + 20, stamp)
                )),
                MAV_RESULT_ACCEPTED,
                "skew {skew}"
            );
            // A fresh start from this sender is accepted once its stamp passes `w + 5 s`: at local
            // time `w + 5 s + 1 - skew`, inside the 5 s clock bound for every admitted skew.
            let now = (w + bound + 1).checked_add_signed(-skew).unwrap();
            assert_eq!(
                only_ack(&after.handle_inbound_received(
                    40,
                    now,
                    &signed_rx(&teleop, &key, link, w + bound + 1)
                )),
                MAV_RESULT_ACCEPTED,
                "skew {skew}"
            );
        }

        // The exact boundary: `w + 5 s` is refused, one tick later is accepted.
        let mut edge = fresh_signed_adapter();
        assert_eq!(
            only_ack(&edge.handle_inbound_received(10, w, &signed_rx(&hold, &key, 9, w))),
            MAV_RESULT_ACCEPTED
        );
        assert_no_effect(&edge.handle_inbound_received(
            20,
            w + bound,
            &signed_rx(&teleop, &key, 4, w + bound),
        ));
        assert_eq!(
            only_ack(&edge.handle_inbound_received(
                30,
                w + bound,
                &signed_rx(&teleop, &key, 4, w + bound + 1)
            )),
            MAV_RESULT_ACCEPTED
        );

        // Outbound telemetry at startup also fixes the watermark; an unset clock does not.
        let frame = gcs_cmd(MAV_CMD_NAV_LOITER_UNLIM, 0.0, 0.0);
        let mut c = fresh_signed_adapter();
        c.encode_outbound(&frame, SIGNING_CLOCK_UNSET).unwrap();
        assert_eq!(c.signing.as_ref().unwrap().start_watermark, None);
        c.encode_outbound(&frame, w).unwrap();
        c.encode_outbound(&frame, w + 50).unwrap();
        assert_eq!(c.signing.as_ref().unwrap().start_watermark, Some(w));
        assert_no_effect(&c.handle_inbound_received(
            10,
            w + bound,
            &signed_rx(&teleop, &key, 1, w + bound),
        ));
        assert_eq!(
            only_ack(&c.handle_inbound_received(
                20,
                w + bound,
                &signed_rx(&teleop, &key, 1, w + bound + 1)
            )),
            MAV_RESULT_ACCEPTED
        );
    }

    // spec: wire-link / Boot parameter load status and explicit unknown vehicle domain in McuTelemetry (Wire v4)
    #[test]
    fn mavlink_edge_forces_critical_heartbeat_and_fault_edge_statustext_on_param_load_failure() {
        let mut adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();

        for (idx, (status, expected_text)) in [
            (
                ParamLoadStatus::UnsupportedNewerVersion,
                "bbnav: param fault (UnsupportedNewerVersion)",
            ),
            (
                ParamLoadStatus::CorruptUnrecovered,
                "bbnav: param fault (CorruptUnrecovered)",
            ),
            (
                ParamLoadStatus::FlashReadFailed,
                "bbnav: param fault (FlashReadFailed)",
            ),
        ]
        .into_iter()
        .enumerate()
        {
            let t0 = 1_000_000 + (idx as u64) * 2_000_000;
            let mut input = sample_edge_input(LinkTier::DirectBench);
            input.telemetry.domain = None;
            input.telemetry.param_status = status;
            input.telemetry.armed = false;
            input.telemetry.active_authority = ControlAuthority::CompanionAutonomous; // synthetic non-failsafe: must still force CRITICAL

            let frames = adapter.poll_outbound(t0, &input);
            let hb = frames
                .iter()
                .find_map(|f| match &f.message {
                    MavlinkMessage::Heartbeat(h) => Some(*h),
                    _ => None,
                })
                .expect("expected immediate HEARTBEAT on param fault edge");
            assert_eq!(hb.system_status, MAV_STATE_CRITICAL);
            assert_eq!(hb.mav_type, MAV_TYPE_GROUND_ROVER);

            let status_texts: Vec<&StatusTextMsg> = frames
                .iter()
                .filter_map(|f| match &f.message {
                    MavlinkMessage::StatusText(s) => Some(s),
                    _ => None,
                })
                .collect();
            assert!(
                status_texts
                    .iter()
                    .any(|s| s.severity == MAV_SEVERITY_WARNING && s.text == expected_text),
                "missing warning STATUSTEXT {expected_text:?}, got {status_texts:?}"
            );

            // Second poll with identical fault must not re-spam fault STATUSTEXT before next periodic tick.
            let frames_repeat = adapter.poll_outbound(t0 + 10_000, &input);
            assert!(
                !frames_repeat
                    .iter()
                    .any(|f| matches!(f.message, MavlinkMessage::StatusText(_)))
            );
        }
    }

    // spec: mavlink-edge / Wire v6 legged `HEARTBEAT` nibbles and legged `BellyFlopPerch` `DO_SET_MODE` on the MAVLink edge
    #[test]
    fn legged_belly_flop_perch_is_stop_exempt_under_network_signed_clock_offset() {
        let six_s = 600_000u64;
        for (domain, dom_nibble) in [(VehicleDomain::Biped, 3u32), (VehicleDomain::Quadruped, 4)] {
            let key = test_key();
            let mut adapter = MavlinkEdgeAdapter::new_signed(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                domain,
                LinkTier::DirectBench,
                test_key(),
                7,
            )
            .unwrap();
            let perch_word = 0xB100_0500u32 | (dom_nibble << 12);
            let perch_cmd = gcs_cmd(MAV_CMD_DO_SET_MODE, 1.0, perch_word as f32);
            // Signed BellyFlopPerch at a 6 s clock offset is honoured immediately as a stop command.
            let out = adapter.handle_inbound_received(
                1_000_000,
                NOW_TS,
                &signed_rx(&perch_cmd, &key, 1, NOW_TS + six_s),
            );
            assert_eq!(only_ack(&out), MAV_RESULT_ACCEPTED);
            assert_eq!(out.command.unwrap().mode, CompanionMode::BellyFlopPerch);
            assert_eq!(
                adapter.current_companion_mode(1_000_000),
                Some(CompanionMode::BellyFlopPerch)
            );
        }
    }

    // spec: mavlink-edge / 0xB1 integer waypoint mission wire contract
    #[test]
    fn mission_contract_constants_match_common_xml_and_owner_decisions() {
        assert_eq!(MAV_FRAME_GLOBAL_INT, 5);
        assert_eq!(MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 6);
        assert_eq!(MAV_CMD_NAV_WAYPOINT, 16);
        assert_eq!(MAV_CMD_DO_PAUSE_CONTINUE, 193);
        assert_eq!(MAV_CMD_DO_SET_MISSION_CURRENT, 224);
        assert_eq!(MAV_CMD_MISSION_START, 300);

        assert_eq!(MAV_MISSION_TYPE_MISSION, 0);
        assert_eq!(MAV_MISSION_TYPE_FENCE, 1);
        assert_eq!(MAV_MISSION_TYPE_RALLY, 2);
        assert_eq!(MAV_MISSION_TYPE_ALL, 255);

        assert_eq!(MAV_MISSION_ACCEPTED, 0);
        assert_eq!(MAV_MISSION_ERROR, 1);
        assert_eq!(MAV_MISSION_UNSUPPORTED_FRAME, 2);
        assert_eq!(MAV_MISSION_UNSUPPORTED, 3);
        assert_eq!(MAV_MISSION_NO_SPACE, 4);
        assert_eq!(MAV_MISSION_INVALID, 5);
        assert_eq!(MAV_MISSION_INVALID_PARAM1, 6);
        assert_eq!(MAV_MISSION_INVALID_PARAM2, 7);
        assert_eq!(MAV_MISSION_INVALID_PARAM3, 8);
        assert_eq!(MAV_MISSION_INVALID_PARAM4, 9);
        assert_eq!(MAV_MISSION_INVALID_PARAM5_X, 10);
        assert_eq!(MAV_MISSION_INVALID_PARAM6_Y, 11);
        assert_eq!(MAV_MISSION_INVALID_PARAM7, 12);
        assert_eq!(MAV_MISSION_INVALID_SEQUENCE, 13);
        assert_eq!(MAV_MISSION_DENIED, 14);
        assert_eq!(MAV_MISSION_OPERATION_CANCELLED, 15);

        assert_eq!(MISSION_STATE_UNKNOWN, 0);
        assert_eq!(MISSION_STATE_NO_MISSION, 1);
        assert_eq!(MISSION_STATE_NOT_STARTED, 2);
        assert_eq!(MISSION_STATE_ACTIVE, 3);
        assert_eq!(MISSION_STATE_PAUSED, 4);
        assert_eq!(MISSION_STATE_COMPLETE, 5);

        assert_eq!(MSG_ID_MISSION_CURRENT, 42);
        assert_eq!(MSG_ID_MISSION_REQUEST_LIST, 43);
        assert_eq!(MSG_ID_MISSION_COUNT, 44);
        assert_eq!(MSG_ID_MISSION_CLEAR_ALL, 45);
        assert_eq!(MSG_ID_MISSION_ITEM_REACHED, 46);
        assert_eq!(MSG_ID_MISSION_ACK, 47);
        assert_eq!(MSG_ID_MISSION_REQUEST_INT, 51);
        assert_eq!(MSG_ID_MISSION_ITEM_INT, 73);

        assert_eq!(CRC_EXTRA_MISSION_CURRENT, 28);
        assert_eq!(CRC_EXTRA_MISSION_REQUEST_LIST, 132);
        assert_eq!(CRC_EXTRA_MISSION_COUNT, 221);
        assert_eq!(CRC_EXTRA_MISSION_CLEAR_ALL, 232);
        assert_eq!(CRC_EXTRA_MISSION_ITEM_REACHED, 11);
        assert_eq!(CRC_EXTRA_MISSION_ACK, 153);
        assert_eq!(CRC_EXTRA_MISSION_REQUEST_INT, 196);
        assert_eq!(CRC_EXTRA_MISSION_ITEM_INT, 38);
    }

    // spec: mavlink-edge / Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
    // spec: mavlink-edge / Sans-I/O integer MISSION_* wire codecs and Slice-1 ignored-message deferral
    #[test]
    fn mission_wire_golden_vectors_zero_trimming_and_crc_extra_oracle() {
        // 1. #42 MISSION_CURRENT (CRC_EXTRA = 28, full 18 B): populated + zero-trimmed + untrimmed.
        let mc_full = MavlinkFrame {
            sequence: 10,
            system_id: 1,
            component_id: MAV_COMP_ID_AUTOPILOT1,
            message: MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                seq: 0x0102,
                total: 0x0304,
                mission_state: MISSION_STATE_ACTIVE,
                mission_mode: 2,
                mission_id: 0x1122_3344,
                fence_id: 0x5566_7788,
                rally_points_id: 0x99AA_BBCC,
            }),
        };
        let want_mc_full: [u8; 18] = [
            0x02, 0x01, // seq
            0x04, 0x03, // total
            0x03, // mission_state (ACTIVE)
            0x02, // mission_mode
            0x44, 0x33, 0x22, 0x11, // mission_id
            0x88, 0x77, 0x66, 0x55, // fence_id
            0xCC, 0xBB, 0xAA, 0x99, // rally_points_id
        ];
        assert_eq!(mc_full.message.message_id(), 42);
        let got_mc_full = encode_frame(&mc_full).unwrap();
        assert_eq!(
            got_mc_full,
            build_raw_v2_packet(10, 1, 1, 42, &want_mc_full, 28)
        );
        assert_eq!(decode_frame(&got_mc_full).unwrap(), mc_full);

        // #42 all-zero payload trims to 1 byte [0x00]; untrimmed 18 zero bytes also decodes identically.
        let mc_zero = MavlinkFrame {
            sequence: 11,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                seq: 0,
                total: 0,
                mission_state: 0,
                mission_mode: 0,
                mission_id: 0,
                fence_id: 0,
                rally_points_id: 0,
            }),
        };
        let got_mc_zero = encode_frame(&mc_zero).unwrap();
        assert_eq!(got_mc_zero, build_raw_v2_packet(11, 1, 1, 42, &[0x00], 28));
        assert_eq!(decode_frame(&got_mc_zero).unwrap(), mc_zero);
        let untrimmed_mc_zero = build_raw_v2_packet(11, 1, 1, 42, &[0u8; 18], 28);
        assert_eq!(decode_frame(&untrimmed_mc_zero).unwrap(), mc_zero);

        // 2. #43 MISSION_REQUEST_LIST (CRC_EXTRA = 132, 2 B base + 1 B v2 mission_type):
        //    cover both trimmed mission_type == 0 (2 B) and populated extension (3 B).
        let mrl_trimmed = MavlinkFrame {
            sequence: 12,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::MissionRequestList(MissionRequestListMsg {
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
            }),
        };
        assert_eq!(mrl_trimmed.message.message_id(), 43);
        let got_mrl_trimmed = encode_frame(&mrl_trimmed).unwrap();
        assert_eq!(
            got_mrl_trimmed,
            build_raw_v2_packet(12, 255, 190, 43, &[1, 1], 132)
        );
        assert_eq!(decode_frame(&got_mrl_trimmed).unwrap(), mrl_trimmed);
        // Untrimmed [1, 1, 0] decodes identically to trimmed [1, 1].
        let untrimmed_mrl = build_raw_v2_packet(12, 255, 190, 43, &[1, 1, 0], 132);
        assert_eq!(decode_frame(&untrimmed_mrl).unwrap(), mrl_trimmed);

        let mrl_ext = MavlinkFrame {
            sequence: 13,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::MissionRequestList(MissionRequestListMsg {
                target_system: 7,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_FENCE,
            }),
        };
        let got_mrl_ext = encode_frame(&mrl_ext).unwrap();
        assert_eq!(
            got_mrl_ext,
            build_raw_v2_packet(13, 255, 190, 43, &[7, 1, 1], 132)
        );
        assert_eq!(decode_frame(&got_mrl_ext).unwrap(), mrl_ext);

        // 3. #44 MISSION_COUNT (CRC_EXTRA = 221, 4 B base + 5 B ext = 9 B).
        let mcnt_ext = MavlinkFrame {
            sequence: 14,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::MissionCount(MissionCountMsg {
                count: 128,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_RALLY,
                opaque_id: 0xDEAD_BEEF,
            }),
        };
        let want_mcnt_ext: [u8; 9] = [0x80, 0x00, 1, 1, 2, 0xEF, 0xBE, 0xAD, 0xDE];
        assert_eq!(mcnt_ext.message.message_id(), 44);
        let got_mcnt_ext = encode_frame(&mcnt_ext).unwrap();
        assert_eq!(
            got_mcnt_ext,
            build_raw_v2_packet(14, 255, 190, 44, &want_mcnt_ext, 221)
        );
        assert_eq!(decode_frame(&got_mcnt_ext).unwrap(), mcnt_ext);

        // #44 empty-store download reply (count = 0, mission_type = 0, opaque_id = 0) trims to 4 B.
        let mcnt_empty = MavlinkFrame {
            sequence: 15,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::MissionCount(MissionCountMsg {
                count: 0,
                target_system: 255,
                target_component: 190,
                mission_type: MAV_MISSION_TYPE_MISSION,
                opaque_id: 0,
            }),
        };
        let got_mcnt_empty = encode_frame(&mcnt_empty).unwrap();
        assert_eq!(
            got_mcnt_empty,
            build_raw_v2_packet(15, 1, 1, 44, &[0, 0, 255, 190], 221)
        );
        assert_eq!(decode_frame(&got_mcnt_empty).unwrap(), mcnt_empty);

        // 4. #45 MISSION_CLEAR_ALL (CRC_EXTRA = 232, 2 B base + 1 B ext = 3 B).
        let mclr_trimmed = MavlinkFrame {
            sequence: 16,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::MissionClearAll(MissionClearAllMsg {
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
            }),
        };
        assert_eq!(mclr_trimmed.message.message_id(), 45);
        let got_mclr_trimmed = encode_frame(&mclr_trimmed).unwrap();
        assert_eq!(
            got_mclr_trimmed,
            build_raw_v2_packet(16, 255, 190, 45, &[1, 1], 232)
        );
        assert_eq!(decode_frame(&got_mclr_trimmed).unwrap(), mclr_trimmed);

        let mclr_all = MavlinkFrame {
            sequence: 17,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::MissionClearAll(MissionClearAllMsg {
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_ALL,
            }),
        };
        let got_mclr_all = encode_frame(&mclr_all).unwrap();
        assert_eq!(
            got_mclr_all,
            build_raw_v2_packet(17, 255, 190, 45, &[1, 1, 255], 232)
        );
        assert_eq!(decode_frame(&got_mclr_all).unwrap(), mclr_all);

        // 5. #46 MISSION_ITEM_REACHED (CRC_EXTRA = 11, 2 B).
        let mreach_hi = MavlinkFrame {
            sequence: 18,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::MissionItemReached(MissionItemReachedMsg { seq: 0x0205 }),
        };
        assert_eq!(mreach_hi.message.message_id(), 46);
        let got_mreach_hi = encode_frame(&mreach_hi).unwrap();
        assert_eq!(
            got_mreach_hi,
            build_raw_v2_packet(18, 1, 1, 46, &[0x05, 0x02], 11)
        );
        assert_eq!(decode_frame(&got_mreach_hi).unwrap(), mreach_hi);

        let mreach_lo = MavlinkFrame {
            sequence: 19,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::MissionItemReached(MissionItemReachedMsg { seq: 5 }),
        };
        let got_mreach_lo = encode_frame(&mreach_lo).unwrap();
        assert_eq!(got_mreach_lo, build_raw_v2_packet(19, 1, 1, 46, &[5], 11));
        assert_eq!(decode_frame(&got_mreach_lo).unwrap(), mreach_lo);

        // 6. #47 MISSION_ACK (CRC_EXTRA = 153, 3 B base + 5 B ext = 8 B).
        let mack_full = MavlinkFrame {
            sequence: 20,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::MissionAck(MissionAckMsg {
                target_system: 255,
                target_component: 190,
                ack_type: MAV_MISSION_OPERATION_CANCELLED,
                mission_type: MAV_MISSION_TYPE_FENCE,
                opaque_id: 0x0102_0304,
            }),
        };
        let want_mack_full: [u8; 8] = [255, 190, 15, 1, 0x04, 0x03, 0x02, 0x01];
        assert_eq!(mack_full.message.message_id(), 47);
        let got_mack_full = encode_frame(&mack_full).unwrap();
        assert_eq!(
            got_mack_full,
            build_raw_v2_packet(20, 1, 1, 47, &want_mack_full, 153)
        );
        assert_eq!(decode_frame(&got_mack_full).unwrap(), mack_full);

        let mack_accepted = MavlinkFrame {
            sequence: 21,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::MissionAck(MissionAckMsg {
                target_system: 255,
                target_component: 190,
                ack_type: MAV_MISSION_ACCEPTED,
                mission_type: MAV_MISSION_TYPE_MISSION,
                opaque_id: 0,
            }),
        };
        let got_mack_accepted = encode_frame(&mack_accepted).unwrap();
        assert_eq!(
            got_mack_accepted,
            build_raw_v2_packet(21, 1, 1, 47, &[255, 190], 153)
        );
        assert_eq!(decode_frame(&got_mack_accepted).unwrap(), mack_accepted);

        // 7. #51 MISSION_REQUEST_INT (CRC_EXTRA = 196, 4 B base + 1 B ext = 5 B).
        let mreq_trimmed = MavlinkFrame {
            sequence: 22,
            system_id: 1,
            component_id: 1,
            message: MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
                seq: 0x007F,
                target_system: 255,
                target_component: 190,
                mission_type: MAV_MISSION_TYPE_MISSION,
            }),
        };
        assert_eq!(mreq_trimmed.message.message_id(), 51);
        let got_mreq_trimmed = encode_frame(&mreq_trimmed).unwrap();
        assert_eq!(
            got_mreq_trimmed,
            build_raw_v2_packet(22, 1, 1, 51, &[0x7F, 0x00, 255, 190], 196)
        );
        assert_eq!(decode_frame(&got_mreq_trimmed).unwrap(), mreq_trimmed);

        let mreq_ext = MavlinkFrame {
            sequence: 23,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
                seq: 0x0109,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_RALLY,
            }),
        };
        let got_mreq_ext = encode_frame(&mreq_ext).unwrap();
        assert_eq!(
            got_mreq_ext,
            build_raw_v2_packet(23, 255, 190, 51, &[0x09, 0x01, 1, 1, 2], 196)
        );
        assert_eq!(decode_frame(&got_mreq_ext).unwrap(), mreq_ext);

        // 8. #73 MISSION_ITEM_INT (CRC_EXTRA = 38, 37 B base + 1 B ext = 38 B):
        //    both full 38 B (populated extension, negative WGS84 coords, NaN yaw) and trimmed 37 B.
        let wp_trimmed = MavlinkFrame {
            sequence: 24,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::MissionItemInt(MissionItemIntMsg {
                param1: 0.0,
                param2: 2.5,
                param3: 0.0,
                param4: 90.0,
                x: 377_749_295,    // +37.7749295 deg
                y: -1_224_194_155, // -122.4194155 deg
                z: 12.5,
                seq: 7,
                command: MAV_CMD_NAV_WAYPOINT,
                target_system: 1,
                target_component: 1,
                frame: MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                current: 0,
                autocontinue: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
            }),
        };
        let mut want_wp_37 = Vec::with_capacity(37);
        want_wp_37.extend_from_slice(&0.0f32.to_le_bytes());
        want_wp_37.extend_from_slice(&2.5f32.to_le_bytes());
        want_wp_37.extend_from_slice(&0.0f32.to_le_bytes());
        want_wp_37.extend_from_slice(&90.0f32.to_le_bytes());
        want_wp_37.extend_from_slice(&377_749_295i32.to_le_bytes());
        want_wp_37.extend_from_slice(&(-1_224_194_155i32).to_le_bytes());
        want_wp_37.extend_from_slice(&12.5f32.to_le_bytes());
        want_wp_37.extend_from_slice(&7u16.to_le_bytes());
        want_wp_37.extend_from_slice(&16u16.to_le_bytes());
        want_wp_37.push(1); // target_system
        want_wp_37.push(1); // target_component
        want_wp_37.push(6); // MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        want_wp_37.push(0); // current
        want_wp_37.push(1); // autocontinue (mission_type = 0 trimmed!)
        assert_eq!(wp_trimmed.message.message_id(), 73);
        let got_wp_trimmed = encode_frame(&wp_trimmed).unwrap();
        assert_eq!(
            got_wp_trimmed,
            build_raw_v2_packet(24, 255, 190, 73, &want_wp_37, 38)
        );
        assert_eq!(decode_frame(&got_wp_trimmed).unwrap(), wp_trimmed);

        let wp_ext_nan_yaw = MavlinkFrame {
            sequence: 25,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::MissionItemInt(MissionItemIntMsg {
                param1: 0.0,
                param2: 0.0,
                param3: 0.0,
                param4: f32::NAN,
                x: -338_688_197,
                y: 1_512_092_955,
                z: 0.0,
                seq: 0,
                command: MAV_CMD_NAV_WAYPOINT,
                target_system: 1,
                target_component: 1,
                frame: MAV_FRAME_GLOBAL_INT,
                current: 1,
                autocontinue: 1,
                mission_type: MAV_MISSION_TYPE_FENCE,
            }),
        };
        let got_wp_ext = encode_frame(&wp_ext_nan_yaw).unwrap();
        assert_eq!(got_wp_ext[1], 38); // full 38-byte payload with non-zero mission_type
        let decoded_wp_ext = decode_frame(&got_wp_ext).unwrap();
        match decoded_wp_ext.message {
            MavlinkMessage::MissionItemInt(m) => {
                assert!(m.param4.is_nan());
                assert_eq!(m.x, -338_688_197);
                assert_eq!(m.y, 1_512_092_955);
                assert_eq!(m.frame, MAV_FRAME_GLOBAL_INT);
                assert_eq!(m.current, 1);
                assert_eq!(m.autocontinue, 1);
                assert_eq!(m.mission_type, MAV_MISSION_TYPE_FENCE);
            }
            other => panic!("expected MissionItemInt, got {other:?}"),
        }

        // Reject empty payload, overlong payload (max + 1), and bad CRC for all 8 mission IDs.
        for (msg_id, crc_extra, max_len) in [
            (42u32, 28u8, 18usize),
            (43, 132, 3),
            (44, 221, 9),
            (45, 232, 3),
            (46, 11, 2),
            (47, 153, 8),
            (51, 196, 5),
            (73, 38, 38),
        ] {
            let empty_pkt = build_raw_v2_packet(1, 1, 1, msg_id, &[], crc_extra);
            assert_eq!(
                decode_frame(&empty_pkt),
                Err(MavlinkError::EmptyPayload { message_id: msg_id })
            );
            let overlong_pkt =
                build_raw_v2_packet(1, 1, 1, msg_id, &vec![1u8; max_len + 1], crc_extra);
            assert_eq!(
                decode_frame(&overlong_pkt),
                Err(MavlinkError::PayloadTooLong {
                    message_id: msg_id,
                    len: max_len + 1,
                    max: max_len,
                })
            );
            let mut bad_crc = build_raw_v2_packet(1, 1, 1, msg_id, &[1u8], crc_extra);
            let last = bad_crc.len() - 1;
            bad_crc[last] ^= 0xFF;
            assert!(matches!(
                decode_frame(&bad_crc),
                Err(MavlinkError::BadChecksum {
                    message_id: id, ..
                }) if id == msg_id
            ));
        }
    }

    // spec: mavlink-edge / Sans-I/O integer MISSION_* wire codecs and Slice-1 ignored-message deferral
    #[test]
    fn mission_stream_parser_fuzz_resync_and_excluded_legacy_ids() {
        let frames = [
            MavlinkFrame {
                sequence: 0,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionRequestList(MissionRequestListMsg {
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }),
            },
            MavlinkFrame {
                sequence: 1,
                system_id: 1,
                component_id: 1,
                message: MavlinkMessage::MissionCount(MissionCountMsg {
                    count: 2,
                    target_system: 255,
                    target_component: 190,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }),
            },
            MavlinkFrame {
                sequence: 2,
                system_id: 1,
                component_id: 1,
                message: MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
                    seq: 0,
                    target_system: 255,
                    target_component: 190,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }),
            },
            MavlinkFrame {
                sequence: 3,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionItemInt(MissionItemIntMsg {
                    param1: 0.0,
                    param2: 2.0,
                    param3: 0.0,
                    param4: 0.0,
                    x: 377_750_000,
                    y: -1_224_190_000,
                    z: 0.0,
                    seq: 0,
                    command: MAV_CMD_NAV_WAYPOINT,
                    target_system: 1,
                    target_component: 1,
                    frame: MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    current: 0,
                    autocontinue: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }),
            },
            MavlinkFrame {
                sequence: 4,
                system_id: 1,
                component_id: 1,
                message: MavlinkMessage::MissionAck(MissionAckMsg {
                    target_system: 255,
                    target_component: 190,
                    ack_type: MAV_MISSION_ACCEPTED,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }),
            },
            MavlinkFrame {
                sequence: 5,
                system_id: 1,
                component_id: 1,
                message: MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                    seq: 0,
                    total: 2,
                    mission_state: MISSION_STATE_ACTIVE,
                    mission_mode: 0,
                    mission_id: 0,
                    fence_id: 0,
                    rally_points_id: 0,
                }),
            },
            MavlinkFrame {
                sequence: 6,
                system_id: 1,
                component_id: 1,
                message: MavlinkMessage::MissionItemReached(MissionItemReachedMsg { seq: 0 }),
            },
            MavlinkFrame {
                sequence: 7,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionClearAll(MissionClearAllMsg {
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }),
            },
        ];

        // Interleave valid frames with v1 noise, false 0xFD, corrupted CRC, and excluded legacy IDs (#39, #40, #41).
        let mut stream = Vec::new();
        stream.extend_from_slice(&[0xFE, 0x10, 0x00, 0x55]); // v1 noise
        for (idx, frame) in frames.iter().enumerate() {
            if idx == 1 {
                stream.extend_from_slice(&build_raw_v2_packet(9, 255, 190, 39, &[1, 2, 3, 4], 254));
            }
            if idx == 3 {
                stream.extend_from_slice(&build_raw_v2_packet(
                    10,
                    255,
                    190,
                    40,
                    &[1, 2, 3, 4],
                    230,
                ));
            }
            if idx == 5 {
                stream.extend_from_slice(&build_raw_v2_packet(11, 255, 190, 41, &[1, 2, 3, 4], 28));
            }
            if idx == 6 {
                // False 0xFD header with corrupted CRC right before valid frame.
                let mut corrupted = encode_frame(frame).unwrap();
                let last = corrupted.len() - 1;
                corrupted[last] ^= 0x5A;
                stream.extend_from_slice(&corrupted);
            }
            stream.extend_from_slice(&encode_frame(frame).unwrap());
        }

        for chunk_size in [1usize, 2, 3, 7, 19, 64, MAVLINK_STREAM_MAX_BATCH_BYTES] {
            let mut parser = MavlinkStreamParser::new();
            let mut decoded = Vec::new();
            let mut rejected_ids = Vec::new();
            let mut saw_bad_crc = false;
            for chunk in stream.chunks(chunk_size) {
                for outcome in parser.push_bytes(chunk) {
                    match outcome {
                        Ok(f) => decoded.push(f),
                        Err(MavlinkError::UnsupportedMessageId(id)) => rejected_ids.push(id),
                        Err(MavlinkError::BadChecksum { .. }) => saw_bad_crc = true,
                        Err(_) => {}
                    }
                }
                assert!(parser.buf.len() < MAVLINK_V2_MAX_FRAME_LEN);
            }
            assert_eq!(decoded, frames, "mismatch at chunk_size={chunk_size}");
            assert!(
                rejected_ids.contains(&39)
                    && rejected_ids.contains(&40)
                    && rejected_ids.contains(&41),
                "expected legacy #39/#40/#41 rejections at chunk_size={chunk_size}, got {rejected_ids:?}"
            );
            assert!(
                saw_bad_crc,
                "expected BadChecksum at chunk_size={chunk_size}"
            );
        }

        // Signed mission frame round-trips through MavlinkStreamParser::push_received.
        let key = test_key();
        let signed_wire = encode_signed_frame(&frames[0], &key, 4, NOW_TS).unwrap();
        let mut parser = MavlinkStreamParser::new();
        let mut signed_decoded = Vec::new();
        for chunk in signed_wire.chunks(5) {
            for item in parser.push_received(chunk) {
                signed_decoded.push(item.unwrap());
            }
        }
        assert_eq!(signed_decoded.len(), 1);
        assert_eq!(signed_decoded[0].frame(), &frames[0]);
        assert_eq!(signed_decoded[0].signed().unwrap().trailer().link_id(), 4);
        assert_eq!(
            signed_decoded[0].signed().unwrap().trailer().timestamp(),
            NOW_TS
        );
    }

    // spec: mavlink-edge / Sans-I/O integer MISSION_* wire codecs and Slice-1 ignored-message deferral
    // spec: mavlink-edge / Single-shot mission execution commands, 0xB1 reporting, and fail-closed authority takeover
    #[test]
    fn mission_slice2_adapter_ingress_gates_signed_pause_takeovers_and_disarm() {
        let mut rover = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();

        let make_state = |now_us: u64,
                          domain: VehicleDomain,
                          tier: LinkTier,
                          armed: bool,
                          authority: ControlAuthority,
                          pos_n: f32| {
            let mut input = sample_edge_input(tier);
            set_fresh_uptime_us(&mut input.telemetry, now_us);
            input.telemetry.domain = Some(domain);
            input.telemetry.armed = armed;
            input.telemetry.active_authority = authority;
            input.telemetry_rx_us = now_us;
            input.attitude = AttitudeObservation::Valid {
                observed_us: now_us,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            };
            input.local_position = Some(LocalPositionSample {
                pos_ned_m: [pos_n, 0.0, 0.0],
                vel_ned_m_s: [0.0, 0.0, 0.0],
            });
            input
        };

        let wp_frame = |seq: u16, north_m: f64| {
            let p = bbsim::Wgs84Origin::default().project_ned_f64([north_m, 0.0, 0.0], 0.0);
            MavlinkFrame {
                sequence: seq as u8,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionItemInt(MissionItemIntMsg {
                    param1: 0.0,
                    param2: 2.0,
                    param3: 0.0,
                    param4: f32::NAN,
                    x: p.lat_deg_e7,
                    y: p.lon_deg_e7,
                    z: 0.0,
                    seq,
                    command: MAV_CMD_NAV_WAYPOINT,
                    target_system: 1,
                    target_component: 1,
                    frame: MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    current: 0,
                    autocontinue: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }),
            }
        };

        let count_frame = |count: u16| MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::MissionCount(MissionCountMsg {
                count,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
                opaque_id: 0,
            }),
        };

        let teleop_frame = MavlinkFrame {
            sequence: 0,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 1_000,
                target_system: 1,
                target_component: 1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 1.5,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            }),
        };

        // 1. Standalone teleop keeps existing 300_000 us zero-velocity clamp.
        let mut s = make_state(
            1_000_000,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            true,
            ControlAuthority::CompanionAutonomous,
            0.0,
        );
        let _ = rover.poll_outbound(1_000_000, &s);
        assert!(
            rover
                .handle_inbound_frame(1_000_000, &teleop_frame)
                .command
                .is_some()
        );
        assert_eq!(
            rover.current_companion_mode(1_300_001),
            Some(CompanionModeKind::TeleopVelocity.into_zeroed_mode())
        );
        assert!(rover.teleop_deadman_clamped());

        // 2. Empty store: 224 returns MAV_RESULT_FAILED (4), 300 returns MAV_RESULT_DENIED (2).
        assert_eq!(
            only_ack(&rover.handle_inbound_frame(
                1_310_000,
                &gcs_cmd(MAV_CMD_DO_SET_MISSION_CURRENT, 0.0, 0.0),
            )),
            MAV_RESULT_FAILED
        );
        assert_eq!(
            only_ack(
                &rover.handle_inbound_frame(1_310_000, &gcs_cmd(MAV_CMD_MISSION_START, 0.0, 0.0),)
            ),
            MAV_RESULT_DENIED
        );

        // Upload 2 waypoints at 10 m and 20 m North.
        let _ = rover.handle_inbound_frame(1_320_000, &count_frame(2));
        let _ = rover.handle_inbound_frame(1_330_000, &wp_frame(0, 10.0));
        let commit = rover.handle_inbound_frame(1_340_000, &wp_frame(1, 20.0));
        assert!(commit.outbound_frames.iter().any(|f| matches!(
            f.message,
            MavlinkMessage::MissionAck(MissionAckMsg {
                ack_type: MAV_MISSION_ACCEPTED,
                ..
            })
        )));
        assert_eq!(rover.mission_len(), 2);

        // Refresh healthy armed state, then START -> Running, AutonomousVelocity.
        s = make_state(
            1_400_000,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            true,
            ControlAuthority::CompanionAutonomous,
            0.0,
        );
        let _ = rover.poll_outbound(1_400_000, &s);
        let start_out =
            rover.handle_inbound_frame(1_410_000, &gcs_cmd(MAV_CMD_MISSION_START, 0.0, 0.0));
        assert!(matches!(
            start_out.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_MISSION_START,
                result: MAV_RESULT_ACCEPTED,
                ..
            })
        ));
        assert_eq!(
            rover.mission_runner_state(),
            crate::mission::MissionRunnerState::Running
        );
        assert!(matches!(
            rover.current_companion_mode(1_410_000),
            Some(CompanionMode::AutonomousVelocity { vx_m_s, .. }) if vx_m_s > 1.5
        ));

        // 3. OPEN-Q-3 Option 1 (#84 teleop takeover): Running -> Paused, live P2 steers, then
        //    > 300_000 us expiry stages P3 HoldPosition (preserving seq, no auto-resume).
        let take_out = rover.handle_inbound_frame(1_420_000, &teleop_frame);
        assert!(matches!(
            take_out.command.as_ref().map(|c| c.mode),
            Some(CompanionMode::TeleopVelocity { vx_m_s, .. }) if (vx_m_s - 1.5).abs() < 1e-5
        ));
        assert_eq!(
            rover.mission_runner_state(),
            crate::mission::MissionRunnerState::Paused
        );
        assert!(take_out.outbound_frames.iter().any(|f| matches!(
            f.message,
            MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                mission_state: MISSION_STATE_PAUSED,
                ..
            })
        )));
        assert_eq!(
            rover.current_companion_mode(1_720_001),
            Some(CompanionMode::HoldPosition)
        );
        assert!(!rover.teleop_deadman_clamped());
        assert_eq!(
            rover.mission_runner_state(),
            crate::mission::MissionRunnerState::Paused
        );

        // 4. OPEN-Q-3 Option 1 (DO_SET_MODE TeleopVelocity takeover): resume then DO_SET_MODE
        //    Teleop -> Paused, zeroed P2 TeleopVelocity -> expiry stages P3 HoldPosition.
        s = make_state(
            1_800_000,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            true,
            ControlAuthority::CompanionAutonomous,
            2.0,
        );
        let _ = rover.poll_outbound(1_800_000, &s);
        let cont =
            rover.handle_inbound_frame(1_810_000, &gcs_cmd(MAV_CMD_DO_PAUSE_CONTINUE, 1.0, 0.0));
        assert!(matches!(
            cont.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                result: MAV_RESULT_ACCEPTED,
                ..
            })
        ));
        let set_teleop = rover.handle_inbound_frame(
            1_820_000,
            &gcs_cmd(MAV_CMD_DO_SET_MODE, 1.0, 0xB100_1100u32 as f32),
        );
        assert!(matches!(
            set_teleop.command.as_ref().map(|c| c.mode),
            Some(CompanionMode::TeleopVelocity { vx_m_s, .. }) if vx_m_s == 0.0
        ));
        assert_eq!(
            rover.mission_runner_state(),
            crate::mission::MissionRunnerState::Paused
        );
        assert_eq!(
            rover.current_companion_mode(2_120_001),
            Some(CompanionMode::HoldPosition)
        );

        // 5. DirectCrsfOverride and trunk loss pause Running -> Paused + HoldPosition without auto-resume.
        s = make_state(
            2_200_000,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            true,
            ControlAuthority::CompanionAutonomous,
            3.0,
        );
        let _ = rover.poll_outbound(2_200_000, &s);
        let _ =
            rover.handle_inbound_frame(2_210_000, &gcs_cmd(MAV_CMD_DO_PAUSE_CONTINUE, 1.0, 0.0));
        s = make_state(
            2_230_000,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            true,
            ControlAuthority::DirectCrsfOverride,
            3.0,
        );
        let rc_frames = rover.poll_outbound(2_230_000, &s);
        assert_eq!(
            rover.mission_runner_state(),
            crate::mission::MissionRunnerState::Paused
        );
        assert_eq!(
            rover.current_companion_mode(2_230_000),
            Some(CompanionMode::HoldPosition)
        );
        assert!(rc_frames.iter().any(|f| matches!(
            f.message,
            MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                mission_state: MISSION_STATE_PAUSED,
                ..
            })
        )));

        // Releasing RC override holds position with zero auto-resume.
        s = make_state(
            2_260_000,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            true,
            ControlAuthority::CompanionAutonomous,
            3.0,
        );
        let _ = rover.poll_outbound(2_260_000, &s);
        assert_eq!(
            rover.mission_runner_state(),
            crate::mission::MissionRunnerState::Paused
        );
        assert_eq!(
            rover.current_companion_mode(2_260_000),
            Some(CompanionMode::HoldPosition)
        );

        // Resume then lose trunk health -> Paused + HoldPosition.
        let _ =
            rover.handle_inbound_frame(2_270_000, &gcs_cmd(MAV_CMD_DO_PAUSE_CONTINUE, 1.0, 0.0));
        s = make_state(
            2_290_000,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            true,
            ControlAuthority::CompanionAutonomous,
            3.0,
        );
        s.companion_trunk_healthy = false;
        let _ = rover.poll_outbound(2_290_000, &s);
        assert_eq!(
            rover.mission_runner_state(),
            crate::mission::MissionRunnerState::Paused
        );
        assert_eq!(
            rover.current_companion_mode(2_290_000),
            Some(CompanionMode::HoldPosition)
        );

        // 6. Disarm resets runner to Idle (preserving waypoints) and clears AutonomousVelocity to HoldPosition.
        s = make_state(
            2_320_000,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            true,
            ControlAuthority::CompanionAutonomous,
            3.0,
        );
        let _ = rover.poll_outbound(2_320_000, &s);
        let _ =
            rover.handle_inbound_frame(2_330_000, &gcs_cmd(MAV_CMD_DO_PAUSE_CONTINUE, 1.0, 0.0));
        assert_eq!(
            rover.mission_runner_state(),
            crate::mission::MissionRunnerState::Running
        );
        s.telemetry.armed = false;
        s.telemetry_rx_us = 2_350_000;
        let _ = rover.poll_outbound(2_350_000, &s);
        assert_eq!(
            rover.mission_runner_state(),
            crate::mission::MissionRunnerState::Idle
        );
        assert_eq!(rover.mission_len(), 2);
        assert_eq!(
            rover.current_companion_mode(2_350_000),
            Some(CompanionMode::HoldPosition)
        );

        // 7. GCS silence continues Running mission to Completed -> HoldPosition.
        s.telemetry.armed = true;
        s.telemetry_rx_us = 2_400_000;
        let _ = rover.poll_outbound(2_400_000, &s);
        let _ = rover.handle_inbound_frame(2_410_000, &gcs_cmd(MAV_CMD_MISSION_START, 0.0, 0.0));
        // Advance past WP 0 (10 m) and WP 1 (20 m) with NO GCS heartbeat ever received.
        assert!(rover.last_gcs_heartbeat_us().is_none());
        let s_wp0 = make_state(
            20_000_000,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            true,
            ControlAuthority::CompanionAutonomous,
            10.0,
        );
        let wp0_out = rover.poll_outbound(20_000_000, &s_wp0);
        assert!(wp0_out.iter().any(|f| matches!(
            f.message,
            MavlinkMessage::MissionItemReached(MissionItemReachedMsg { seq: 0 })
        )));
        let s_wp1 = make_state(
            40_000_000,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            true,
            ControlAuthority::CompanionAutonomous,
            20.0,
        );
        let wp1_out = rover.poll_outbound(40_000_000, &s_wp1);
        assert!(wp1_out.iter().any(|f| matches!(
            f.message,
            MavlinkMessage::MissionItemReached(MissionItemReachedMsg { seq: 1 })
        )));
        assert_eq!(
            rover.mission_runner_state(),
            crate::mission::MissionRunnerState::Completed
        );
        assert_eq!(
            rover.current_companion_mode(40_000_000),
            Some(CompanionMode::HoldPosition)
        );

        // 8. Denied domains/tiers (Quadcopter, Biped, Quadruped, DirectBench, UntrustedNetworkTelemetryOnly).
        for (domain, tier, ingress) in [
            (
                VehicleDomain::Quadcopter,
                LinkTier::SitlLocal,
                EdgeIngress::LoopbackTrusted,
            ),
            (
                VehicleDomain::Biped,
                LinkTier::SitlLocal,
                EdgeIngress::LoopbackTrusted,
            ),
            (
                VehicleDomain::Quadruped,
                LinkTier::SitlLocal,
                EdgeIngress::LoopbackTrusted,
            ),
            (
                VehicleDomain::Rover,
                LinkTier::DirectBench,
                EdgeIngress::LoopbackTrusted,
            ),
            (
                VehicleDomain::SurfaceBoat,
                LinkTier::SitlLocal,
                EdgeIngress::UntrustedNetworkTelemetryOnly,
            ),
        ] {
            let mut denied =
                MavlinkEdgeAdapter::new(1, MAV_COMP_ID_AUTOPILOT1, domain, tier, ingress).unwrap();
            for cmd in [
                gcs_cmd(MAV_CMD_MISSION_START, 0.0, 0.0),
                gcs_cmd(MAV_CMD_DO_PAUSE_CONTINUE, 0.0, 0.0),
                gcs_cmd(MAV_CMD_DO_SET_MISSION_CURRENT, 0.0, 0.0),
            ] {
                assert_eq!(
                    only_ack(&denied.handle_inbound_frame(1_000_000, &cmd)),
                    MAV_RESULT_DENIED
                );
            }
            if ingress == EdgeIngress::UntrustedNetworkTelemetryOnly {
                assert_eq!(
                    denied.handle_inbound_frame(1_000_000, &count_frame(1)),
                    InboundOutcome::none()
                );
            }
        }

        // 9. NetworkSigned: 6 s clock-offset Pause (193, 0) is stop-exempt and succeeds while
        //    Start (300), Continue (193, 1), and SetCurrent (224) drop silently.
        let key = test_key();
        let mut signed = MavlinkEdgeAdapter::new_signed(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::SurfaceBoat,
            LinkTier::SitlLocal,
            test_key(),
            3,
        )
        .unwrap();
        let boat_state = make_state(
            3_000_000,
            VehicleDomain::SurfaceBoat,
            LinkTier::SitlLocal,
            true,
            ControlAuthority::CompanionAutonomous,
            0.0,
        );
        let _ = signed.poll_outbound(3_000_000, &boat_state);
        // Set watermark at NOW_TS, then upload and start past startup gate.
        let _ = signed.handle_inbound_received(
            1_000_000,
            NOW_TS,
            &decode_received(&encode_frame(&count_frame(1)).unwrap()).unwrap(),
        );
        let mut ts = NOW_TS + SIGNING_START_COMMAND_MAX_OFFSET + 100;
        for f in [
            count_frame(1),
            wp_frame(0, 10.0),
            gcs_cmd(MAV_CMD_MISSION_START, 0.0, 0.0),
        ] {
            ts += 1;
            let rx = signed_rx(&f, &key, 1, ts);
            let _ = signed.handle_inbound_received(3_000_000, ts, &rx);
        }
        assert_eq!(
            signed.mission_runner_state(),
            crate::mission::MissionRunnerState::Running
        );
        // 6 s clock offset: Start/Continue/SetCurrent drop silently; Pause (193, 0) succeeds!
        let six_s = 600_000u64;
        for blocked_cmd in [
            gcs_cmd(MAV_CMD_MISSION_START, 0.0, 0.0),
            gcs_cmd(MAV_CMD_DO_PAUSE_CONTINUE, 1.0, 0.0),
            gcs_cmd(MAV_CMD_DO_SET_MISSION_CURRENT, 0.0, 0.0),
        ] {
            let rx = signed_rx(&blocked_cmd, &key, 2, ts + six_s);
            assert_eq!(
                signed.handle_inbound_received(3_010_000, ts, &rx),
                InboundOutcome::none()
            );
        }
        let pause_rx = signed_rx(
            &gcs_cmd(MAV_CMD_DO_PAUSE_CONTINUE, 0.0, 0.0),
            &key,
            2,
            ts + six_s,
        );
        let pause_out = signed.handle_inbound_received(3_020_000, ts, &pause_rx);
        assert!(matches!(
            pause_out.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_DO_PAUSE_CONTINUE,
                result: MAV_RESULT_ACCEPTED,
                ..
            })
        ));
        assert_eq!(
            signed.mission_runner_state(),
            crate::mission::MissionRunnerState::Paused
        );
        assert_eq!(
            signed.current_companion_mode(3_020_000),
            Some(CompanionMode::HoldPosition)
        );
    }

    // spec: mavlink-edge / Single-shot mission execution commands, 0xB1 reporting, and fail-closed authority takeover
    // spec: mavlink-edge / Bounded sans-I/O 0xB1 mission transfer, candidate staging, and progress telemetry
    #[test]
    fn mission_stop_conditions_clear_disarmed_preemption_takeover_disarm_and_guard_mesh_42() {
        let make_state = |now_us: u64,
                          domain: VehicleDomain,
                          tier: LinkTier,
                          armed: bool,
                          authority: ControlAuthority| {
            let mut input = sample_edge_input(tier);
            set_fresh_uptime_us(&mut input.telemetry, now_us);
            input.telemetry.domain = Some(domain);
            input.telemetry.armed = armed;
            input.telemetry.active_authority = authority;
            input.telemetry_rx_us = now_us;
            input.attitude = AttitudeObservation::Valid {
                observed_us: now_us,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            };
            input.local_position = Some(LocalPositionSample {
                pos_ned_m: [0.0, 0.0, 0.0],
                vel_ned_m_s: [0.0, 0.0, 0.0],
            });
            input
        };
        let teleop_1ms = MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 0,
                target_system: 1,
                target_component: 1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 1.0,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            }),
        };
        let wp0 = {
            let p = bbsim::Wgs84Origin::default().project_ned_f64([20.0, 0.0, 0.0], 0.0);
            MavlinkFrame {
                sequence: 2,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionItemInt(MissionItemIntMsg {
                    param1: 0.0,
                    param2: 2.0,
                    param3: 0.0,
                    param4: f32::NAN,
                    x: p.lat_deg_e7,
                    y: p.lon_deg_e7,
                    z: 0.0,
                    seq: 0,
                    command: MAV_CMD_NAV_WAYPOINT,
                    target_system: 1,
                    target_component: 1,
                    frame: MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    current: 0,
                    autocontinue: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }),
            }
        };
        let count1 = MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::MissionCount(MissionCountMsg {
                count: 1,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
                opaque_id: 0,
            }),
        };

        // 1. Finding 2a: standalone #84 (1 m/s) followed 10 ms later by DISARMED P1 or P4 MUST
        //    zero TeleopVelocity regardless of arm state (restoring base invariant).
        for auth in [
            ControlAuthority::DirectCrsfOverride,
            ControlAuthority::McuFailsafe,
        ] {
            let mut a = MavlinkEdgeAdapter::new(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                VehicleDomain::Rover,
                LinkTier::SitlLocal,
                EdgeIngress::LoopbackTrusted,
            )
            .unwrap();
            assert!(
                a.handle_inbound_frame(1_000_000, &teleop_1ms)
                    .command
                    .is_some()
            );
            let s = make_state(
                1_010_000,
                VehicleDomain::Rover,
                LinkTier::SitlLocal,
                false,
                auth,
            );
            let _ = a.poll_outbound(1_010_000, &s);
            assert_eq!(
                a.current_companion_mode(1_010_000),
                Some(CompanionModeKind::TeleopVelocity.into_zeroed_mode()),
                "disarmed {auth:?} must zero standalone teleop"
            );
        }

        // 2. Finding 2b: Running -> #84 (1 m/s) -> disarm (and Running -> DO_SET_MODE(Teleop) ->
        //    #84 -> disarm, plus disarmed P1 + prompt release) MUST stage HoldPosition and Idle
        //    so zero live velocity survives into re-arm or quick override release.
        for via_do_set_mode in [false, true] {
            let mut a = MavlinkEdgeAdapter::new(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                VehicleDomain::Rover,
                LinkTier::SitlLocal,
                EdgeIngress::LoopbackTrusted,
            )
            .unwrap();
            let s0 = make_state(
                1_000_000,
                VehicleDomain::Rover,
                LinkTier::SitlLocal,
                true,
                ControlAuthority::CompanionAutonomous,
            );
            let _ = a.poll_outbound(1_000_000, &s0);
            let _ = a.handle_inbound_frame(1_010_000, &count1);
            let _ = a.handle_inbound_frame(1_020_000, &wp0);
            let _ = a.handle_inbound_frame(1_030_000, &gcs_cmd(MAV_CMD_MISSION_START, 0.0, 0.0));
            assert_eq!(
                a.mission_runner_state(),
                crate::mission::MissionRunnerState::Running
            );
            if via_do_set_mode {
                let _ = a.handle_inbound_frame(
                    1_035_000,
                    &gcs_cmd(MAV_CMD_DO_SET_MODE, 1.0, 0xB100_1100u32 as f32),
                );
            }
            assert!(
                a.handle_inbound_frame(1_040_000, &teleop_1ms)
                    .command
                    .is_some()
            );
            assert_eq!(
                a.mission_runner_state(),
                crate::mission::MissionRunnerState::Paused
            );
            // Disarm while authority is CompanionTeleop -> Idle + HoldPosition (NOT 1 m/s!).
            let s_disarm = make_state(
                1_050_000,
                VehicleDomain::Rover,
                LinkTier::SitlLocal,
                false,
                ControlAuthority::CompanionTeleop,
            );
            let disarm_frames = a.poll_outbound(1_050_000, &s_disarm);
            assert_eq!(
                a.mission_runner_state(),
                crate::mission::MissionRunnerState::Idle
            );
            assert_eq!(
                a.current_companion_mode(1_050_000),
                Some(CompanionMode::HoldPosition)
            );
            assert!(disarm_frames.iter().any(|f| matches!(
                f.message,
                MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                    seq: 0,
                    total: 1,
                    mission_state: MISSION_STATE_NOT_STARTED,
                    ..
                })
            )));
            // Prompt re-arm / release within 300 ms stays HoldPosition + Idle!
            let s_rearm = make_state(
                1_080_000,
                VehicleDomain::Rover,
                LinkTier::SitlLocal,
                true,
                ControlAuthority::CompanionAutonomous,
            );
            let _ = a.poll_outbound(1_080_000, &s_rearm);
            assert_eq!(
                a.mission_runner_state(),
                crate::mission::MissionRunnerState::Idle
            );
            assert_eq!(
                a.current_companion_mode(1_080_000),
                Some(CompanionMode::HoldPosition)
            );
        }

        // 3. Finding 8: off-target, untrusted, and failed-signed MISSION_* frames stay silent
        //    with zero store or replay mutation.
        let mut a = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        let off_target_frames = [
            MavlinkFrame {
                sequence: 1,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionRequestList(MissionRequestListMsg {
                    target_system: 9,
                    target_component: 1,
                    mission_type: 0,
                }),
            },
            MavlinkFrame {
                sequence: 2,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionCount(MissionCountMsg {
                    count: 1,
                    target_system: 1,
                    target_component: 9,
                    mission_type: 0,
                    opaque_id: 0,
                }),
            },
            MavlinkFrame {
                sequence: 3,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionClearAll(MissionClearAllMsg {
                    target_system: 9,
                    target_component: 1,
                    mission_type: 0,
                }),
            },
            MavlinkFrame {
                sequence: 4,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
                    seq: 0,
                    target_system: 9,
                    target_component: 1,
                    mission_type: 0,
                }),
            },
            MavlinkFrame {
                sequence: 5,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionItemInt(MissionItemIntMsg {
                    target_system: 9,
                    ..match wp0.message {
                        MavlinkMessage::MissionItemInt(m) => m,
                        _ => unreachable!(),
                    }
                }),
            },
        ];
        for f in &off_target_frames {
            assert_eq!(a.handle_inbound_frame(1_000_000, f), InboundOutcome::none());
        }
        assert_eq!(a.mission_len(), 0);

        let key = test_key();
        let bad_key = MavlinkSigningKey::from_bytes([0xDD; 32]);
        let mut signed = MavlinkEdgeAdapter::new_signed(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            test_key(),
            1,
        )
        .unwrap();
        // Unsigned sets watermark NOW_TS and produces no reply.
        assert_eq!(
            signed.handle_inbound_received(
                1_000_000,
                NOW_TS,
                &decode_received(&encode_frame(&count1).unwrap()).unwrap(),
            ),
            InboundOutcome::none()
        );
        // Wrong key, pre-watermark (<= W+5s), and 6s clock-offset signed COUNT all drop silently.
        let forged = signed_rx(&count1, &bad_key, 1, NOW_TS + 600_000);
        assert_eq!(
            signed.handle_inbound_received(1_010_000, NOW_TS + 600_000, &forged),
            InboundOutcome::none()
        );
        let pre_wm = signed_rx(&count1, &key, 1, NOW_TS + SIGNING_START_COMMAND_MAX_OFFSET);
        assert_eq!(
            signed.handle_inbound_received(
                1_020_000,
                NOW_TS + SIGNING_START_COMMAND_MAX_OFFSET,
                &pre_wm
            ),
            InboundOutcome::none()
        );
        let skew_ts = NOW_TS + 1_000_000;
        let skewed = signed_rx(&count1, &key, 1, skew_ts + 600_000);
        assert_eq!(
            signed.handle_inbound_received(1_030_000, skew_ts, &skewed),
            InboundOutcome::none()
        );
        assert!(!signed.active_upload_peer().is_some());

        // 4. Non-blocking mesh guard: MeshHighRate and MeshSupervisory ticks NEVER emit #42
        //    MISSION_CURRENT and stay strictly within the bblink RF telemetry allowlist
        //    (#0, #1, #31, #32, #33, #77, #253).
        const RF_ALLOWED_IDS: [u32; 7] = [0, 1, 31, 32, 33, 77, 253];
        for tier in [LinkTier::MeshHighRate, LinkTier::MeshSupervisory] {
            let mut m = MavlinkEdgeAdapter::new(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                VehicleDomain::Rover,
                tier,
                EdgeIngress::LoopbackTrusted,
            )
            .unwrap();
            let s = make_state(
                1_000_000,
                VehicleDomain::Rover,
                tier,
                true,
                ControlAuthority::CompanionAutonomous,
            );
            let frames = m.poll_outbound(1_000_000, &s);
            assert!(!frames.is_empty());
            for f in &frames {
                let id = f.message.message_id();
                assert!(
                    RF_ALLOWED_IDS.contains(&id),
                    "mesh tier {tier:?} emitted unsupported msg id {id}"
                );
            }
        }
    }

    // spec: mavlink-edge / 0xB1 vehicle setup, parameter, and preflight wire contract
    #[test]
    fn setup_contract_constants_and_message_ids_match_pinned_xml() {
        assert_eq!(MAX_PARAM_ID_LEN, 16);
        assert_eq!(MAV_CMD_RUN_PREARM_CHECKS, 401);
        assert_eq!(MAV_CMD_REQUEST_MESSAGE, 512);
        assert_eq!(MAV_RESULT_TEMPORARILY_REJECTED, 1);

        assert_eq!(MAV_SYS_STATUS_SENSOR_3D_GYRO, 0x0000_0001);
        assert_eq!(MAV_SYS_STATUS_SENSOR_3D_ACCEL, 0x0000_0002);
        assert_eq!(MAV_SYS_STATUS_SENSOR_RC_RECEIVER, 0x0001_0000);
        assert_eq!(MAV_SYS_STATUS_PREARM_CHECK, 0x1000_0000);

        assert_eq!(MAV_PARAM_TYPE_UINT8, 1);
        assert_eq!(MAV_PARAM_TYPE_INT8, 2);
        assert_eq!(MAV_PARAM_TYPE_UINT16, 3);
        assert_eq!(MAV_PARAM_TYPE_INT16, 4);
        assert_eq!(MAV_PARAM_TYPE_UINT32, 5);
        assert_eq!(MAV_PARAM_TYPE_INT32, 6);
        assert_eq!(MAV_PARAM_TYPE_UINT64, 7);
        assert_eq!(MAV_PARAM_TYPE_INT64, 8);
        assert_eq!(MAV_PARAM_TYPE_REAL32, 9);
        assert_eq!(MAV_PARAM_TYPE_REAL64, 10);

        assert_eq!(MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT, 1);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_MISSION_INT, 4);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_COMMAND_INT, 8);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE, 16);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_FTP, 32);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET, 64);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED, 128);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT, 256);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_TERRAIN, 512);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_FLIGHT_TERMINATION, 2048);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_COMPASS_CALIBRATION, 4096);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_MAVLINK2, 8192);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_MISSION_FENCE, 16384);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_MISSION_RALLY, 32768);
        assert_eq!(MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST, 131072);

        assert_eq!(MSG_ID_PARAM_REQUEST_READ, 20);
        assert_eq!(MSG_ID_PARAM_REQUEST_LIST, 21);
        assert_eq!(MSG_ID_PARAM_VALUE, 22);
        assert_eq!(MSG_ID_PARAM_SET, 23);
        assert_eq!(MSG_ID_AUTOPILOT_VERSION, 148);

        assert_eq!(CRC_EXTRA_PARAM_REQUEST_READ, 214);
        assert_eq!(CRC_EXTRA_PARAM_REQUEST_LIST, 159);
        assert_eq!(CRC_EXTRA_PARAM_VALUE, 220);
        assert_eq!(CRC_EXTRA_PARAM_SET, 168);
        assert_eq!(CRC_EXTRA_AUTOPILOT_VERSION, 178);
        assert!(
            MavlinkError::UnsupportedMessageId(300)
                .to_string()
                .contains("22-message")
        );

        assert_eq!(
            MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
                param_index: -1,
                target_system: 1,
                target_component: 1,
                param_id: [0; MAX_PARAM_ID_LEN],
            })
            .message_id(),
            20
        );
        assert_eq!(
            MavlinkMessage::ParamRequestList(ParamRequestListMsg {
                target_system: 1,
                target_component: 1,
            })
            .message_id(),
            21
        );
        assert_eq!(
            MavlinkMessage::ParamValue(ParamValueMsg {
                param_value: 0.0,
                param_count: 35,
                param_index: 0,
                param_id: [0; MAX_PARAM_ID_LEN],
                param_type: MAV_PARAM_TYPE_REAL32,
            })
            .message_id(),
            22
        );
        assert_eq!(
            MavlinkMessage::ParamSet(ParamSetMsg {
                param_value: 0.0,
                target_system: 1,
                target_component: 1,
                param_id: [0; MAX_PARAM_ID_LEN],
                param_type: MAV_PARAM_TYPE_REAL32,
            })
            .message_id(),
            23
        );
        assert_eq!(
            MavlinkMessage::AutopilotVersion(AutopilotVersionMsg {
                capabilities: 0,
                uid: 0,
                flight_sw_version: 0,
                middleware_sw_version: 0,
                os_sw_version: 0,
                board_version: 0,
                vendor_id: 0,
                product_id: 0,
                flight_custom_version: [0; 8],
                middleware_custom_version: [0; 8],
                os_custom_version: [0; 8],
                uid2: [0; 18],
            })
            .message_id(),
            148
        );
    }

    // spec: mavlink-edge / Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
    // spec: mavlink-edge / Sans-I/O PARAM_* and AUTOPILOT_VERSION wire codecs and Slice-1 ignored-message deferral
    #[test]
    fn setup_wire_golden_vectors_uid2_trimming_param_id_and_crc_extra_oracle() {
        let assert_golden = |frame: &MavlinkFrame, want_payload: &[u8], crc_extra: u8| {
            let wire = encode_frame(frame).expect("encode setup frame");
            let msg_id = frame.message.message_id();
            let id_le = msg_id.to_le_bytes();
            let mut expected = Vec::with_capacity(MAVLINK_V2_HEADER_LEN + want_payload.len() + 2);
            expected.extend_from_slice(&[
                0xFD,
                want_payload.len() as u8,
                0x00,
                0x00,
                frame.sequence,
                frame.system_id,
                frame.component_id,
                id_le[0],
                id_le[1],
                id_le[2],
            ]);
            expected.extend_from_slice(want_payload);
            let crc = oracle_crc16_x25_bitwise(&expected[1..], crc_extra);
            expected.extend_from_slice(&crc.to_le_bytes());
            assert_eq!(wire, expected, "golden wire mismatch for msg #{msg_id}");
            assert_eq!(
                decode_frame(&wire).expect("decode golden setup frame"),
                *frame
            );
        };

        // 1. #20 PARAM_REQUEST_READ (CRC_EXTRA = 214, full 20 B):
        //    (a) full 16-byte non-NUL param_id ("QUAD_RATE_YAW_KP") with param_index = -1 (0xFFFF)
        let prr_full = MavlinkFrame {
            sequence: 11,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
                param_index: -1,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                param_id: *b"QUAD_RATE_YAW_KP",
            }),
        };
        let want_prr_full: [u8; 20] = [
            0xFF, 0xFF, // param_index = -1
            0x01, // target_system
            0x01, // target_component
            b'Q', b'U', b'A', b'D', b'_', b'R', b'A', b'T', b'E', b'_', b'Y', b'A', b'W', b'_',
            b'K', b'P',
        ];
        assert_golden(&prr_full, &want_prr_full, 214);

        //    (b) NUL-padded param_id ("SYS_RC_POLICY\0\0\0") trims trailing zeros to 17 B on wire
        let prr_trimmed = MavlinkFrame {
            sequence: 12,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
                param_index: 13,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                param_id: *b"SYS_RC_POLICY\0\0\0",
            }),
        };
        let want_prr_trimmed: [u8; 17] = [
            0x0D, 0x00, // param_index = 13
            0x01, 0x01, b'S', b'Y', b'S', b'_', b'R', b'C', b'_', b'P', b'O', b'L', b'I', b'C',
            b'Y',
        ];
        assert_golden(&prr_trimmed, &want_prr_trimmed, 214);
        //    (c) untrimmed 20 B payload decodes identically to trimmed
        let untrimmed_prr = build_raw_v2_packet(
            12,
            255,
            190,
            20,
            &[
                0x0D, 0x00, 0x01, 0x01, b'S', b'Y', b'S', b'_', b'R', b'C', b'_', b'P', b'O', b'L',
                b'I', b'C', b'Y', 0, 0, 0,
            ],
            214,
        );
        assert_eq!(decode_frame(&untrimmed_prr).unwrap(), prr_trimmed);
        //    (d) oversized payload rejected
        assert_eq!(
            decode_frame(&build_raw_v2_packet(1, 255, 190, 20, &[0x11; 21], 214)),
            Err(MavlinkError::PayloadTooLong {
                message_id: 20,
                len: 21,
                max: 20,
            })
        );

        // 2. #21 PARAM_REQUEST_LIST (CRC_EXTRA = 159, full 2 B):
        let prl_full = MavlinkFrame {
            sequence: 13,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestList(ParamRequestListMsg {
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
            }),
        };
        assert_golden(&prl_full, &[0x01, 0x01], 159);
        let prl_bcast_comp = MavlinkFrame {
            sequence: 14,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestList(ParamRequestListMsg {
                target_system: 7,
                target_component: 0,
            }),
        };
        assert_golden(&prl_bcast_comp, &[0x07], 159);
        assert_eq!(
            decode_frame(&build_raw_v2_packet(14, 255, 190, 21, &[0x07, 0x00], 159)).unwrap(),
            prl_bcast_comp
        );
        assert_eq!(
            decode_frame(&build_raw_v2_packet(1, 255, 190, 21, &[1, 1, 0], 159)),
            Err(MavlinkError::PayloadTooLong {
                message_id: 21,
                len: 3,
                max: 2,
            })
        );

        // 3. #22 PARAM_VALUE (CRC_EXTRA = 220, full 25 B):
        //    C-cast f32 encoding of 400.0 (0x43C8_0000 -> LE [0x00, 0x00, 0xC8, 0x43]) + full 16 B param_id
        let pv_full = MavlinkFrame {
            sequence: 15,
            system_id: 1,
            component_id: MAV_COMP_ID_AUTOPILOT1,
            message: MavlinkMessage::ParamValue(ParamValueMsg {
                param_value: 400.0,
                param_count: 35,
                param_index: 34,
                param_id: *b"BOAT_LAT_TRIM_KP",
                param_type: MAV_PARAM_TYPE_REAL32,
            }),
        };
        let want_pv_full: [u8; 25] = [
            0x00, 0x00, 0xC8, 0x43, // param_value = 400.0f32
            0x23, 0x00, // param_count = 35
            0x22, 0x00, // param_index = 34
            b'B', b'O', b'A', b'T', b'_', b'L', b'A', b'T', b'_', b'T', b'R', b'I', b'M', b'_',
            b'K', b'P', 0x09, // MAV_PARAM_TYPE_REAL32
        ];
        assert_golden(&pv_full, &want_pv_full, 220);
        //    Zero-extension from 1-byte minimal payload
        let pv_min = decode_frame(&build_raw_v2_packet(16, 1, 1, 22, &[0x00], 220)).unwrap();
        assert_eq!(
            pv_min.message,
            MavlinkMessage::ParamValue(ParamValueMsg {
                param_value: 0.0,
                param_count: 0,
                param_index: 0,
                param_id: [0; 16],
                param_type: 0,
            })
        );
        assert_eq!(
            decode_frame(&build_raw_v2_packet(1, 1, 1, 22, &[0x22; 26], 220)),
            Err(MavlinkError::PayloadTooLong {
                message_id: 22,
                len: 26,
                max: 25,
            })
        );

        // 4. #23 PARAM_SET (CRC_EXTRA = 168, full 23 B):
        //    param_value = 0.5 (0x3F00_0000 -> LE [0x00, 0x00, 0x00, 0x3F])
        let ps_full = MavlinkFrame {
            sequence: 17,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamSet(ParamSetMsg {
                param_value: 0.5,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                param_id: *b"QUAD_HOVER_THR\0\0",
                param_type: MAV_PARAM_TYPE_REAL32,
            }),
        };
        let want_ps_full: [u8; 23] = [
            0x00, 0x00, 0x00, 0x3F, // param_value = 0.5f32
            0x01, 0x01, // target_system, target_component
            b'Q', b'U', b'A', b'D', b'_', b'H', b'O', b'V', b'E', b'R', b'_', b'T', b'H', b'R',
            0x00, 0x00, 0x09, // MAV_PARAM_TYPE_REAL32
        ];
        assert_golden(&ps_full, &want_ps_full, 168);
        assert_eq!(
            decode_frame(&build_raw_v2_packet(1, 255, 190, 23, &[0x33; 24], 168)),
            Err(MavlinkError::PayloadTooLong {
                message_id: 23,
                len: 24,
                max: 23,
            })
        );

        // 5. #148 AUTOPILOT_VERSION (standard.xml, CRC_EXTRA = 178, 60 B base + 18 B uid2 = 78 B):
        //    (a) full 78 B payload with every byte offset distinct (verifying read_u64 & uid2)
        let av_full = MavlinkFrame {
            sequence: 18,
            system_id: 1,
            component_id: MAV_COMP_ID_AUTOPILOT1,
            message: MavlinkMessage::AutopilotVersion(AutopilotVersionMsg {
                capabilities: 0x0102_0304_0506_2084,
                uid: 0x1112_1314_1516_1718,
                flight_sw_version: 0x0001_0203,
                middleware_sw_version: 0x0405_0607,
                os_sw_version: 0x0809_0A0B,
                board_version: 0x0C0D_0E0F,
                vendor_id: 0x1A2B,
                product_id: 0x3C4D,
                flight_custom_version: [0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7],
                middleware_custom_version: [0xB0, 0xB1, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7],
                os_custom_version: [0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7],
                uid2: [
                    0xD0, 0xD1, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xDB, 0xDC,
                    0xDD, 0xDE, 0xDF, 0xE0, 0xE1,
                ],
            }),
        };
        let want_av_full: [u8; 78] = [
            0x84, 0x20, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, // capabilities (0..8)
            0x18, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11, // uid (8..16)
            0x03, 0x02, 0x01, 0x00, // flight_sw_version (16..20)
            0x07, 0x06, 0x05, 0x04, // middleware_sw_version (20..24)
            0x0B, 0x0A, 0x09, 0x08, // os_sw_version (24..28)
            0x0F, 0x0E, 0x0D, 0x0C, // board_version (28..32)
            0x2B, 0x1A, // vendor_id (32..34)
            0x4D, 0x3C, // product_id (34..36)
            0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, // flight_custom_version (36..44)
            0xB0, 0xB1, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6,
            0xB7, // middleware_custom_version (44..52)
            0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, // os_custom_version (52..60)
            0xD0, 0xD1, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xDB, 0xDC, 0xDD,
            0xDE, 0xDF, 0xE0, 0xE1, // uid2 (60..78)
        ];
        assert_golden(&av_full, &want_av_full, 178);

        //    (b) zeroed uid2 + os_custom_version trims to 52 B (<= 60 B base), and untrimmed 60 B
        //        and 78 B zero-extended packets decode identically
        let av_trimmed = MavlinkFrame {
            sequence: 19,
            system_id: 1,
            component_id: MAV_COMP_ID_AUTOPILOT1,
            message: MavlinkMessage::AutopilotVersion(AutopilotVersionMsg {
                capabilities: MAV_PROTOCOL_CAPABILITY_MAVLINK2
                    | MAV_PROTOCOL_CAPABILITY_MISSION_INT
                    | MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED
                    | MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST,
                uid: 0,
                flight_sw_version: 0x0001_0000,
                middleware_sw_version: 0x0001_0000,
                os_sw_version: 0,
                board_version: 0,
                vendor_id: 0,
                product_id: 0,
                flight_custom_version: [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88],
                middleware_custom_version: [0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x01],
                os_custom_version: [0; 8],
                uid2: [0; 18],
            }),
        };
        let mut want_av_52 = [0u8; 52];
        // capabilities = 8192 + 4 + 128 + 131072 = 139396 = 0x0002_2084
        want_av_52[0..8].copy_from_slice(&0x0000_0000_0002_2084u64.to_le_bytes());
        want_av_52[16..20].copy_from_slice(&0x0001_0000u32.to_le_bytes());
        want_av_52[20..24].copy_from_slice(&0x0001_0000u32.to_le_bytes());
        want_av_52[36..44].copy_from_slice(&[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]);
        want_av_52[44..52].copy_from_slice(&[0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x01]);
        assert_golden(&av_trimmed, &want_av_52, 178);

        let mut base_60 = [0u8; 60];
        base_60[..52].copy_from_slice(&want_av_52);
        assert_eq!(
            decode_frame(&build_raw_v2_packet(19, 1, 1, 148, &base_60, 178)).unwrap(),
            av_trimmed
        );
        let mut full_78 = [0u8; 78];
        full_78[..52].copy_from_slice(&want_av_52);
        assert_eq!(
            decode_frame(&build_raw_v2_packet(19, 1, 1, 148, &full_78, 178)).unwrap(),
            av_trimmed
        );
        assert_eq!(
            decode_frame(&build_raw_v2_packet(1, 1, 1, 148, &[0x44; 79], 178)),
            Err(MavlinkError::PayloadTooLong {
                message_id: 148,
                len: 79,
                max: 78,
            })
        );
    }

    // spec: mavlink-edge / Clean-room MAVLink v2 common-subset wire framing and 0xB1 HEARTBEAT custom_mode codec
    // spec: mavlink-edge / Bounded MavlinkStreamParser input, retained buffer, outcomes, and resynchronization work
    // spec: mavlink-edge / Sans-I/O PARAM_* and AUTOPILOT_VERSION wire codecs and Slice-1 ignored-message deferral
    #[test]
    fn setup_stream_parser_chunked_resync_and_excluded_ids() {
        let frames = vec![
            MavlinkFrame {
                sequence: 1,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
                    param_index: -1,
                    target_system: 1,
                    target_component: 1,
                    param_id: *b"SYS_VEH_DOMAIN\0\0",
                }),
            },
            MavlinkFrame {
                sequence: 2,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::ParamRequestList(ParamRequestListMsg {
                    target_system: 1,
                    target_component: 1,
                }),
            },
            MavlinkFrame {
                sequence: 3,
                system_id: 1,
                component_id: 1,
                message: MavlinkMessage::ParamValue(ParamValueMsg {
                    param_value: 1.0,
                    param_count: 35,
                    param_index: 10,
                    param_id: *b"SYS_VEH_DOMAIN\0\0",
                    param_type: MAV_PARAM_TYPE_UINT8,
                }),
            },
            MavlinkFrame {
                sequence: 4,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::ParamSet(ParamSetMsg {
                    param_value: 2.0,
                    target_system: 1,
                    target_component: 1,
                    param_id: *b"ROVER_MAX_SPD\0\0\0",
                    param_type: MAV_PARAM_TYPE_REAL32,
                }),
            },
            MavlinkFrame {
                sequence: 5,
                system_id: 1,
                component_id: 1,
                message: MavlinkMessage::AutopilotVersion(AutopilotVersionMsg {
                    capabilities: MAV_PROTOCOL_CAPABILITY_MAVLINK2,
                    uid: 0x0123_4567_89AB_CDEF,
                    flight_sw_version: 0x0001_0000,
                    middleware_sw_version: 0x0001_0000,
                    os_sw_version: 0,
                    board_version: 0,
                    vendor_id: 0,
                    product_id: 0,
                    flight_custom_version: [1, 2, 3, 4, 5, 6, 7, 8],
                    middleware_custom_version: [9, 10, 11, 12, 13, 14, 15, 16],
                    os_custom_version: [0; 8],
                    uid2: [0x5A; 18],
                }),
            },
        ];

        let excluded_ids = [37u32, 38, 39, 40, 41, 70, 110, 256, 300];
        let mut stream = Vec::new();
        stream.extend_from_slice(&[0x00, 0xFE, 0xFD, 0x01, 0x02]); // noise + bad incompat
        for (i, f) in frames.iter().enumerate() {
            let mut bad_crc = encode_frame(f).unwrap();
            let last = bad_crc.len() - 1;
            bad_crc[last] ^= 0xFF;
            stream.extend_from_slice(&bad_crc);
            if let Some(&excl) = excluded_ids.get(i) {
                stream.extend_from_slice(&build_raw_v2_packet(
                    i as u8,
                    255,
                    190,
                    excl,
                    &[0xAA, 0xBB],
                    42,
                ));
            }
            stream.extend_from_slice(&encode_frame(f).unwrap());
        }
        for &excl in &excluded_ids[frames.len()..] {
            stream.extend_from_slice(&build_raw_v2_packet(9, 255, 190, excl, &[0xCC], 77));
        }

        for chunk_size in [1usize, 2, 3, 7, 19, 64, 280, stream.len()] {
            let mut parser = MavlinkStreamParser::new();
            let mut ok_frames = Vec::new();
            let mut unsupported_seen = Vec::new();
            for chunk in stream.chunks(chunk_size) {
                for outcome in parser.push_bytes(chunk) {
                    match outcome {
                        Ok(f) => ok_frames.push(f),
                        Err(MavlinkError::UnsupportedMessageId(id)) => unsupported_seen.push(id),
                        Err(_) => {}
                    }
                }
                assert!(parser.buf.len() < MAVLINK_V2_MAX_FRAME_LEN);
            }
            assert_eq!(
                ok_frames, frames,
                "decoded frames differ at chunk={chunk_size}"
            );
            for &excl in &excluded_ids {
                assert!(
                    unsupported_seen.contains(&excl),
                    "excluded id #{excl} not reported at chunk={chunk_size}"
                );
            }
        }
    }

    // spec: mavlink-edge / Sans-I/O PARAM_* and AUTOPILOT_VERSION wire codecs and Slice-1 ignored-message deferral
    #[test]
    fn setup_slice1_adapter_ignores_new_messages_and_preserves_ingress_dispatch_and_deadman() {
        let setup_frames = [
            MavlinkFrame {
                sequence: 1,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
                    param_index: -1,
                    target_system: 1,
                    target_component: 1,
                    param_id: *b"SYS_RC_POLICY\0\0\0",
                }),
            },
            MavlinkFrame {
                sequence: 2,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::ParamRequestList(ParamRequestListMsg {
                    target_system: 1,
                    target_component: 1,
                }),
            },
            MavlinkFrame {
                sequence: 3,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::ParamValue(ParamValueMsg {
                    param_value: 0.0,
                    param_count: 35,
                    param_index: 0,
                    param_id: *b"CAL_GYRO0_XOFF\0\0",
                    param_type: MAV_PARAM_TYPE_REAL32,
                }),
            },
            MavlinkFrame {
                sequence: 4,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::ParamSet(ParamSetMsg {
                    param_value: 1.0,
                    target_system: 1,
                    target_component: 1,
                    param_id: *b"SYS_RC_POLICY\0\0\0",
                    param_type: MAV_PARAM_TYPE_UINT8,
                }),
            },
            MavlinkFrame {
                sequence: 5,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::AutopilotVersion(AutopilotVersionMsg {
                    capabilities: MAV_PROTOCOL_CAPABILITY_MAVLINK2,
                    uid: 0,
                    flight_sw_version: 0,
                    middleware_sw_version: 0,
                    os_sw_version: 0,
                    board_version: 0,
                    vendor_id: 0,
                    product_id: 0,
                    flight_custom_version: [0; 8],
                    middleware_custom_version: [0; 8],
                    os_custom_version: [0; 8],
                    uid2: [0; 18],
                }),
            },
        ];

        let cmd_frame = |seq: u8, target_sys: u8, command: u16, param1: f32| MavlinkFrame {
            sequence: seq,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                param1,
                param2: 0.0,
                param3: 0.0,
                param4: 0.0,
                param5: 0.0,
                param6: 0.0,
                param7: 0.0,
                command,
                target_system: target_sys,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                confirmation: 0,
            }),
        };

        let teleop_cmd = MavlinkFrame {
            sequence: 10,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 0,
                target_system: 1,
                target_component: 1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 1.5,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            }),
        };

        // 1. LoopbackTrusted: active teleop unaffected by setup frames; deadman still clamps at >300ms;
        //    addressed 512/401 answer UNSUPPORTED; off-target 512/401 stay silent.
        let mut lb = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        assert!(
            lb.handle_inbound_frame(1_000_000, &teleop_cmd)
                .command
                .is_some()
        );
        for (i, f) in setup_frames.iter().enumerate() {
            let out = lb.handle_inbound_frame(1_050_000 + (i as u64) * 1_000, f);
            if matches!(f.message, MavlinkMessage::ParamSet(_)) {
                assert!(out.command.is_none());
                assert!(out.sitl_fault.is_none());
                assert_eq!(out.outbound_frames.len(), 1);
                assert_eq!(
                    out.outbound_frames[0].message,
                    MavlinkMessage::StatusText(StatusTextMsg {
                        severity: MAV_SEVERITY_WARNING,
                        text: "PARAM: read-only".to_string(),
                        id: 0,
                        chunk_seq: 0,
                    })
                );
            } else {
                assert_eq!(out, InboundOutcome::none());
            }
        }
        assert_eq!(
            lb.current_companion_mode(1_200_000),
            Some(CompanionMode::TeleopVelocity {
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            })
        );
        assert_eq!(
            lb.mission_runner_state(),
            crate::mission::MissionRunnerState::Idle
        );
        // Deprecated #300 PROTOCOL_VERSION fails wire decoding (UnsupportedMessageId), whereas
        // deprecated MAV_CMD_REQUEST_PROTOCOL_VERSION (519) decodes as #76 COMMAND_LONG and takes
        // the existing command-dispatch path (UNSUPPORTED / telemetry-only DENIED / silent off-target
        // or failed signed admission).
        const MAV_CMD_REQUEST_PROTOCOL_VERSION_DEPRECATED: u16 = 519;
        assert_eq!(
            decode_frame(&build_raw_v2_packet(1, 255, 190, 300, &[1, 2, 3, 4], 217)),
            Err(MavlinkError::UnsupportedMessageId(300))
        );

        for (cmd_id, p1) in [
            (MAV_CMD_REQUEST_MESSAGE, 300.0),
            (MAV_CMD_RUN_PREARM_CHECKS, 0.0),
            (MAV_CMD_REQUEST_PROTOCOL_VERSION_DEPRECATED, 1.0),
        ] {
            let out = lb.handle_inbound_frame(1_210_000, &cmd_frame(20, 1, cmd_id, p1));
            assert!(out.command.is_none());
            assert_eq!(out.outbound_frames.len(), 1);
            assert!(matches!(
                out.outbound_frames[0].message,
                MavlinkMessage::CommandAck(CommandAckMsg {
                    command,
                    result: MAV_RESULT_UNSUPPORTED,
                    ..
                }) if command == cmd_id
            ));
            // Off-target stays silent.
            assert_eq!(
                lb.handle_inbound_frame(1_215_000, &cmd_frame(21, 99, cmd_id, p1)),
                InboundOutcome::none()
            );
        }
        // Non-finite parameter on #76(519) answers DENIED.
        let nan_519 = lb.handle_inbound_frame(
            1_216_000,
            &cmd_frame(22, 1, MAV_CMD_REQUEST_PROTOCOL_VERSION_DEPRECATED, f32::NAN),
        );
        assert!(nan_519.command.is_none());
        assert_eq!(nan_519.outbound_frames.len(), 1);
        assert!(matches!(
            nan_519.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_REQUEST_PROTOCOL_VERSION_DEPRECATED,
                result: MAV_RESULT_DENIED,
                ..
            })
        ));
        // Deadman still clamps to zero past 300_000 us despite setup frames at 1_050_000..1_054_000.
        assert_eq!(
            lb.current_companion_mode(1_300_001),
            Some(CompanionModeKind::TeleopVelocity.into_zeroed_mode())
        );

        // 2. UntrustedNetworkTelemetryOnly: setup frames silent, 512/401 DENIED.
        let mut untrusted = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::DirectBench,
            EdgeIngress::UntrustedNetworkTelemetryOnly,
        )
        .unwrap();
        for f in &setup_frames {
            assert_eq!(
                untrusted.handle_inbound_frame(1_000_000, f),
                InboundOutcome::none()
            );
        }
        for (cmd_id, p1) in [
            (MAV_CMD_REQUEST_MESSAGE, 300.0),
            (MAV_CMD_RUN_PREARM_CHECKS, 0.0),
            (MAV_CMD_REQUEST_PROTOCOL_VERSION_DEPRECATED, 1.0),
        ] {
            let out = untrusted.handle_inbound_frame(1_010_000, &cmd_frame(30, 1, cmd_id, p1));
            assert!(out.command.is_none());
            assert_eq!(out.outbound_frames.len(), 1);
            assert!(matches!(
                out.outbound_frames[0].message,
                MavlinkMessage::CommandAck(CommandAckMsg {
                    command,
                    result: MAV_RESULT_DENIED,
                    ..
                }) if command == cmd_id
            ));
            assert_eq!(
                untrusted.handle_inbound_frame(1_015_000, &cmd_frame(31, 99, cmd_id, p1)),
                InboundOutcome::none()
            );
        }

        // 3. NetworkSigned: unsigned/forged/skewed silent; admitted setup frames silent;
        //    admitted 512/401 answer UNSUPPORTED.
        let key = test_key();
        let bad_key = MavlinkSigningKey::from_bytes([0xCC; 32]);
        let mut signed = MavlinkEdgeAdapter::new_signed(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::DirectBench,
            test_key(),
            1,
        )
        .unwrap();
        // Seed start watermark NOW_TS via unsigned setup frame (must drop silently).
        let unsigned_prl = decode_received(&encode_frame(&setup_frames[1]).unwrap()).unwrap();
        assert_eq!(
            signed.handle_inbound_received(1_000_000, NOW_TS, &unsigned_prl),
            InboundOutcome::none()
        );
        let past_wm = NOW_TS + SIGNING_START_COMMAND_MAX_OFFSET + 100;
        // Wrong key and 6s-skewed 512/401/519 stay silent.
        let forged_512 = signed_rx(
            &cmd_frame(40, 1, MAV_CMD_REQUEST_MESSAGE, 148.0),
            &bad_key,
            1,
            past_wm,
        );
        assert_eq!(
            signed.handle_inbound_received(1_010_000, past_wm, &forged_512),
            InboundOutcome::none()
        );
        let skewed_401 = signed_rx(
            &cmd_frame(41, 1, MAV_CMD_RUN_PREARM_CHECKS, 0.0),
            &key,
            1,
            past_wm + 600_000,
        );
        assert_eq!(
            signed.handle_inbound_received(1_020_000, past_wm, &skewed_401),
            InboundOutcome::none()
        );
        let forged_519 = signed_rx(
            &cmd_frame(42, 1, MAV_CMD_REQUEST_PROTOCOL_VERSION_DEPRECATED, 1.0),
            &bad_key,
            1,
            past_wm,
        );
        assert_eq!(
            signed.handle_inbound_received(1_025_000, past_wm, &forged_519),
            InboundOutcome::none()
        );
        // Admitted setup frames before ParamSnapshot: #20/#21 withheld, #22/#148 permanently
        // ignored, and #23 emits only the read-only STATUSTEXT refusal (zero #22, zero mutation).
        for (i, f) in setup_frames.iter().enumerate() {
            let ts = past_wm + (i as u64) + 1;
            let rx = signed_rx(f, &key, 1, ts);
            let out = signed.handle_inbound_received(1_030_000 + (i as u64) * 1_000, ts, &rx);
            if matches!(f.message, MavlinkMessage::ParamSet(_)) {
                assert!(out.command.is_none());
                assert!(out.sitl_fault.is_none());
                assert_eq!(out.outbound_frames.len(), 1);
                assert_eq!(
                    out.outbound_frames[0].message,
                    MavlinkMessage::StatusText(StatusTextMsg {
                        severity: MAV_SEVERITY_WARNING,
                        text: "PARAM: read-only".to_string(),
                        id: 0,
                        chunk_seq: 0,
                    })
                );
            } else {
                assert_eq!(out, InboundOutcome::none());
            }
        }
        // Admitted unsupported 512(300), 401, and deprecated 519 answer UNSUPPORTED.
        for (i, (cmd_id, p1)) in [
            (MAV_CMD_REQUEST_MESSAGE, 300.0),
            (MAV_CMD_RUN_PREARM_CHECKS, 0.0),
            (MAV_CMD_REQUEST_PROTOCOL_VERSION_DEPRECATED, 1.0),
        ]
        .into_iter()
        .enumerate()
        {
            let ts = past_wm + 20 + (i as u64);
            let rx = signed_rx(&cmd_frame(50 + i as u8, 1, cmd_id, p1), &key, 1, ts);
            let out = signed.handle_inbound_received(1_040_000 + (i as u64) * 1_000, ts, &rx);
            assert!(out.command.is_none());
            assert_eq!(out.outbound_frames.len(), 1);
            assert!(matches!(
                out.outbound_frames[0].message,
                MavlinkMessage::CommandAck(CommandAckMsg {
                    command,
                    result: MAV_RESULT_UNSUPPORTED,
                    ..
                }) if command == cmd_id
            ));
        }
    }

    // spec: mavlink-edge / Runtime #148 AUTOPILOT_VERSION discovery via MAV_CMD_REQUEST_MESSAGE (512)
    #[test]
    fn autopilot_version_request_512_fields_capabilities_validation_and_ingress() {
        const MAV_CMD_REQUEST_PROTOCOL_VERSION_DEPRECATED: u16 = 519;

        // 1. Independent compile-time version packer oracle (multi-digit + packed 0.1.0).
        assert_eq!(parse_version_u8("0"), 0);
        assert_eq!(parse_version_u8("12"), 12);
        assert_eq!(parse_version_u8("255"), 255);
        assert_eq!(pack_mavlink_sw_version(1, 2, 3, 0), 0x0102_0300);
        assert_eq!(pack_mavlink_sw_version(0, 1, 0, 0xFF), 0x0001_00FF);
        assert_eq!(BBSTACK_SW_VERSION_PACKED, 0x0001_0000);

        let req_512 = |seq: u8, target_sys: u8, target_comp: u8, params: [f32; 7]| MavlinkFrame {
            sequence: seq,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                target_system: target_sys,
                target_component: target_comp,
                command: MAV_CMD_REQUEST_MESSAGE,
                confirmation: 0,
                param1: params[0],
                param2: params[1],
                param3: params[2],
                param4: params[3],
                param5: params[4],
                param6: params[5],
                param7: params[6],
            }),
        };

        let expect_accepted_version = |out: &InboundOutcome| -> AutopilotVersionMsg {
            assert!(out.command.is_none());
            assert!(out.sitl_fault.is_none());
            assert_eq!(out.outbound_frames.len(), 2);
            assert_eq!(
                out.outbound_frames[0].message,
                MavlinkMessage::CommandAck(CommandAckMsg {
                    command: MAV_CMD_REQUEST_MESSAGE,
                    result: MAV_RESULT_ACCEPTED,
                    progress: 0,
                    result_param2: 0,
                    target_system: 255,
                    target_component: 190,
                })
            );
            match out.outbound_frames[1].message {
                MavlinkMessage::AutopilotVersion(v) => v,
                ref other => panic!("expected #148 AUTOPILOT_VERSION, got {other:?}"),
            }
        };

        // 2. Pre-Hello ([0; 8]) -> poll_outbound(Some) -> set_mcu_build_id -> clear_staged_mode ->
        //    poll_outbound(None), preserving staged teleop mode & 300 ms deadman untouched.
        let mut lb = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        let teleop = MavlinkFrame {
            sequence: 0,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 0,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 1.25,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            }),
        };
        assert!(
            lb.handle_inbound_frame(1_000_000, &teleop)
                .command
                .is_some()
        );

        for (i, (tsys, tcomp, p7)) in [(1, MAV_COMP_ID_AUTOPILOT1, 0.0), (0, 0, 1.0)]
            .into_iter()
            .enumerate()
        {
            let out = lb.handle_inbound_frame(
                1_100_000 + (i as u64) * 10_000,
                &req_512(
                    1 + i as u8,
                    tsys,
                    tcomp,
                    [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, p7],
                ),
            );
            let v = expect_accepted_version(&out);
            assert_eq!(v.flight_sw_version, 0x0001_0000);
            assert_eq!(v.middleware_sw_version, 0x0001_0000);
            assert_eq!(v.os_sw_version, 0);
            assert_eq!(v.board_version, 0);
            assert_eq!(v.vendor_id, 0);
            assert_eq!(v.product_id, 0);
            assert_eq!(v.uid, 0);
            assert_eq!(v.flight_custom_version, [0u8; 8]);
            assert_eq!(v.middleware_custom_version, WIRE_BUILD_ID.to_le_bytes());
            assert_eq!(v.os_custom_version, [0u8; 8]);
            assert_eq!(v.uid2, [0u8; 18]);
            assert_eq!(v.capabilities, 8_192 | 4 | 131_072 | 128);
        }
        // Querying #148 does not refresh the 300_000 us teleop deadman.
        assert_eq!(
            lb.current_companion_mode(1_300_001),
            Some(CompanionModeKind::TeleopVelocity.into_zeroed_mode())
        );

        let mut input = sample_edge_input(LinkTier::SitlLocal);
        input.mcu_build_id = Some(0x0123_4567_89AB_CDEF);
        let _ = lb.poll_outbound(1_350_000, &input);
        let v_post = expect_accepted_version(&lb.handle_inbound_frame(
            1_360_000,
            &req_512(
                3,
                1,
                MAV_COMP_ID_AUTOPILOT1,
                [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
        ));
        assert_eq!(
            v_post.flight_custom_version,
            [0xEF, 0xCD, 0xAB, 0x89, 0x67, 0x45, 0x23, 0x01]
        );

        lb.set_mcu_build_id(Some(0xDEAD_BEEF_CAFE_BABE));
        let v_refreshed = expect_accepted_version(&lb.handle_inbound_frame(
            1_370_000,
            &req_512(
                4,
                1,
                MAV_COMP_ID_AUTOPILOT1,
                [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
        ));
        assert_eq!(
            v_refreshed.flight_custom_version,
            [0xBE, 0xBA, 0xFE, 0xCA, 0xEF, 0xBE, 0xAD, 0xDE]
        );

        lb.clear_staged_mode();
        let v_cleared = expect_accepted_version(&lb.handle_inbound_frame(
            1_380_000,
            &req_512(
                5,
                1,
                MAV_COMP_ID_AUTOPILOT1,
                [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
        ));
        assert_eq!(v_cleared.flight_custom_version, [0u8; 8]);

        input.mcu_build_id = Some(0x55AA_1122_3344_6677);
        let _ = lb.poll_outbound(1_390_000, &input);
        input.mcu_build_id = None;
        let _ = lb.poll_outbound(1_400_000, &input);
        let v_none = expect_accepted_version(&lb.handle_inbound_frame(
            1_410_000,
            &req_512(
                6,
                1,
                MAV_COMP_ID_AUTOPILOT1,
                [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
        ));
        assert_eq!(v_none.flight_custom_version, [0u8; 8]);

        // 3. Exhaustive 5-domain x 4-LinkTier capability matrix + forbidden-bit audit.
        let forbidden_bits: u64 = MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT
            | MAV_PROTOCOL_CAPABILITY_COMMAND_INT
            | MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE
            | MAV_PROTOCOL_CAPABILITY_FTP
            | MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET
            | MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT
            | MAV_PROTOCOL_CAPABILITY_TERRAIN
            | MAV_PROTOCOL_CAPABILITY_FLIGHT_TERMINATION
            | MAV_PROTOCOL_CAPABILITY_COMPASS_CALIBRATION
            | MAV_PROTOCOL_CAPABILITY_MISSION_FENCE
            | MAV_PROTOCOL_CAPABILITY_MISSION_RALLY;

        let domains = [
            (VehicleDomain::Quadcopter, true),
            (VehicleDomain::Rover, true),
            (VehicleDomain::SurfaceBoat, true),
            (VehicleDomain::Biped, false),
            (VehicleDomain::Quadruped, false),
        ];
        let tiers = [
            (LinkTier::SitlLocal, true),
            (LinkTier::DirectBench, true),
            (LinkTier::MeshHighRate, true),
            (LinkTier::MeshSupervisory, false),
        ];
        for (domain, is_rigid) in domains {
            for (tier, allows_vel) in tiers {
                let mut adapter = MavlinkEdgeAdapter::new(
                    1,
                    MAV_COMP_ID_AUTOPILOT1,
                    domain,
                    tier,
                    EdgeIngress::LoopbackTrusted,
                )
                .unwrap();
                let v = expect_accepted_version(&adapter.handle_inbound_frame(
                    10_000,
                    &req_512(
                        1,
                        1,
                        MAV_COMP_ID_AUTOPILOT1,
                        [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    ),
                ));
                let expected_caps = if is_rigid && allows_vel {
                    8_192 | 4 | 131_072 | 128
                } else {
                    8_192 | 4 | 131_072
                };
                assert_eq!(
                    v.capabilities, expected_caps,
                    "domain={domain:?} tier={tier:?}"
                );
                assert_eq!(
                    v.capabilities & forbidden_bits,
                    0,
                    "forbidden capability bit set for domain={domain:?} tier={tier:?}"
                );
            }
        }

        // 4. Separate MISSION_INT transfer capability from mission-execution domain/tier gates
        //    (PR #232 reviewer check): Quad SITL, Boat SITL, and DirectBench Rover all advertise
        //    MISSION_INT and accept #44 -> #51 transfer, while MISSION_START (300) is DENIED on
        //    Quad SITL and DirectBench Rover.
        for (domain, tier, start_allowed) in [
            (VehicleDomain::Quadcopter, LinkTier::SitlLocal, false),
            (VehicleDomain::SurfaceBoat, LinkTier::SitlLocal, true),
            (VehicleDomain::Rover, LinkTier::DirectBench, false),
        ] {
            let mut adapter = MavlinkEdgeAdapter::new(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                domain,
                tier,
                EdgeIngress::LoopbackTrusted,
            )
            .unwrap();
            let v = expect_accepted_version(&adapter.handle_inbound_frame(
                10_000,
                &req_512(
                    1,
                    1,
                    MAV_COMP_ID_AUTOPILOT1,
                    [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                ),
            ));
            assert_ne!(v.capabilities & MAV_PROTOCOL_CAPABILITY_MISSION_INT, 0);
            let mc = MavlinkFrame {
                sequence: 2,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionCount(MissionCountMsg {
                    count: 1,
                    target_system: 1,
                    target_component: MAV_COMP_ID_AUTOPILOT1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }),
            };
            let mc_out = adapter.handle_inbound_frame(20_000, &mc);
            assert!(
                matches!(
                    mc_out.outbound_frames.as_slice(),
                    [f] if matches!(f.message, MavlinkMessage::MissionRequestInt(req) if req.seq == 0)
                ),
                "integer mission transfer must work for {domain:?}/{tier:?}"
            );
            let wp = MavlinkFrame {
                sequence: 3,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::MissionItemInt(MissionItemIntMsg {
                    param1: 0.0,
                    param2: 0.0,
                    param3: 0.0,
                    param4: 0.0,
                    x: 302_672_000,
                    y: -977_431_000,
                    z: 10.0,
                    seq: 0,
                    command: MAV_CMD_NAV_WAYPOINT,
                    target_system: 1,
                    target_component: MAV_COMP_ID_AUTOPILOT1,
                    frame: MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    current: 0,
                    autocontinue: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }),
            };
            let wp_out = adapter.handle_inbound_frame(30_000, &wp);
            assert!(
                wp_out.outbound_frames.iter().any(|f| matches!(
                    f.message,
                    MavlinkMessage::MissionAck(ack) if ack.ack_type == MAV_MISSION_ACCEPTED
                )),
                "expected MissionAck(ACCEPTED), got {:?}",
                wp_out.outbound_frames
            );
            let mut st = sample_edge_input(tier);
            st.telemetry.domain = Some(domain);
            st.telemetry.armed = true;
            st.telemetry.active_authority = ControlAuthority::CompanionAutonomous;
            let _ = adapter.poll_outbound(40_000, &st);
            let start = MavlinkFrame {
                sequence: 4,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::CommandLong(CommandLongMsg {
                    target_system: 1,
                    target_component: MAV_COMP_ID_AUTOPILOT1,
                    command: MAV_CMD_MISSION_START,
                    confirmation: 0,
                    param1: 0.0,
                    param2: 0.0,
                    param3: 0.0,
                    param4: 0.0,
                    param5: 0.0,
                    param6: 0.0,
                    param7: 0.0,
                }),
            };
            let start_out = adapter.handle_inbound_frame(50_000, &start);
            let expected_start = if start_allowed {
                MAV_RESULT_ACCEPTED
            } else {
                MAV_RESULT_DENIED
            };
            assert!(
                matches!(
                    start_out.outbound_frames.first().map(|f| &f.message),
                    Some(MavlinkMessage::CommandAck(CommandAckMsg {
                        command: MAV_CMD_MISSION_START,
                        result,
                        ..
                    })) if *result == expected_start
                ),
                "start result mismatch for {domain:?}/{tier:?}"
            );
        }

        // 5. Strict 512 parameter validation, target filtering, and unsupported/deprecated IDs.
        assert_eq!(
            lb.handle_inbound_frame(
                1_500_000,
                &req_512(
                    10,
                    99,
                    MAV_COMP_ID_AUTOPILOT1,
                    [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
                ),
            ),
            InboundOutcome::none()
        );
        assert_eq!(
            lb.handle_inbound_frame(
                1_501_000,
                &req_512(11, 1, 99, [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            ),
            InboundOutcome::none()
        );
        let denied_cases: [[f32; 7]; 14] = [
            [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [148.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [16_777_216.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [f32::NAN, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [f32::INFINITY, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [148.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [148.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            [148.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [148.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [148.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0],
            [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0],
            [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5],
            [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, f32::NAN],
        ];
        for (i, params) in denied_cases.into_iter().enumerate() {
            let out = lb.handle_inbound_frame(
                1_510_000 + (i as u64) * 1_000,
                &req_512(20 + i as u8, 1, MAV_COMP_ID_AUTOPILOT1, params),
            );
            assert!(out.command.is_none());
            assert_eq!(out.outbound_frames.len(), 1, "params={params:?}");
            assert!(
                matches!(
                    out.outbound_frames[0].message,
                    MavlinkMessage::CommandAck(CommandAckMsg {
                        command: MAV_CMD_REQUEST_MESSAGE,
                        result: MAV_RESULT_DENIED,
                        ..
                    })
                ),
                "expected DENIED for params={params:?}, got {:?}",
                out.outbound_frames[0].message
            );
        }
        for (i, unsupported_id) in [0.0, 1.0, 110.0, 147.0, 149.0, 300.0, 16_777_215.0]
            .into_iter()
            .enumerate()
        {
            let out = lb.handle_inbound_frame(
                1_550_000 + (i as u64) * 1_000,
                &req_512(
                    40 + i as u8,
                    1,
                    MAV_COMP_ID_AUTOPILOT1,
                    [unsupported_id, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                ),
            );
            assert!(out.command.is_none());
            assert_eq!(out.outbound_frames.len(), 1, "id={unsupported_id}");
            assert!(matches!(
                out.outbound_frames[0].message,
                MavlinkMessage::CommandAck(CommandAckMsg {
                    command: MAV_CMD_REQUEST_MESSAGE,
                    result: MAV_RESULT_UNSUPPORTED,
                    ..
                })
            ));
        }
        // Deprecated #300 fails decode; deprecated #76(519) stays UNSUPPORTED on trusted ingress.
        assert_eq!(
            decode_frame(&build_raw_v2_packet(1, 255, 190, 300, &[1, 2, 3, 4], 217)),
            Err(MavlinkError::UnsupportedMessageId(300))
        );
        let out_519 = lb.handle_inbound_frame(
            1_570_000,
            &MavlinkFrame {
                sequence: 50,
                system_id: 255,
                component_id: 190,
                message: MavlinkMessage::CommandLong(CommandLongMsg {
                    target_system: 1,
                    target_component: MAV_COMP_ID_AUTOPILOT1,
                    command: MAV_CMD_REQUEST_PROTOCOL_VERSION_DEPRECATED,
                    confirmation: 0,
                    param1: 1.0,
                    param2: 0.0,
                    param3: 0.0,
                    param4: 0.0,
                    param5: 0.0,
                    param6: 0.0,
                    param7: 0.0,
                }),
            },
        );
        assert_eq!(out_519.outbound_frames.len(), 1);
        assert!(matches!(
            out_519.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_REQUEST_PROTOCOL_VERSION_DEPRECATED,
                result: MAV_RESULT_UNSUPPORTED,
                ..
            })
        ));

        // 6. UntrustedNetworkTelemetryOnly denies 512(148) with no #148.
        let mut untrusted = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::UntrustedNetworkTelemetryOnly,
        )
        .unwrap();
        let u_out = untrusted.handle_inbound_frame(
            10_000,
            &req_512(
                1,
                1,
                MAV_COMP_ID_AUTOPILOT1,
                [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
        );
        assert_eq!(u_out.outbound_frames.len(), 1);
        assert!(matches!(
            u_out.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_REQUEST_MESSAGE,
                result: MAV_RESULT_DENIED,
                ..
            })
        ));

        // 7. NetworkSigned: valid 512(148) (param7 = 0 or 1) is query-exempt from the 5 s clock
        //    bound and startup watermark while enforcing SHA-256 and replay protection; skewed
        //    malformed or skewed unsupported 512 fails admission silently without advancing replay
        //    state; admitted malformed returns DENIED and admitted unsupported returns UNSUPPORTED.
        let key = test_key();
        let bad_key = MavlinkSigningKey::from_bytes([0xDD; 32]);
        let mut signed = MavlinkEdgeAdapter::new_signed(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            test_key(),
            3,
        )
        .unwrap();
        let mut signed_input = sample_edge_input(LinkTier::SitlLocal);
        signed_input.mcu_build_id = Some(0x1357_2468_ABCD_EF01);
        let _ = signed.poll_outbound(1_000, &signed_input);

        // Pre-watermark + 6 s behind local clock: valid 512(148, p7=0) accepted immediately!
        let valid_p7_0 = req_512(
            1,
            1,
            MAV_COMP_ID_AUTOPILOT1,
            [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        );
        let rx_behind = signed_rx(&valid_p7_0, &key, 1, NOW_TS - 600_000);
        let v_behind =
            expect_accepted_version(&signed.handle_inbound_received(2_000, NOW_TS, &rx_behind));
        assert_eq!(
            v_behind.flight_custom_version,
            0x1357_2468_ABCD_EF01_u64.to_le_bytes()
        );
        // Exact replay dropped silently.
        assert_eq!(
            signed.handle_inbound_received(3_000, NOW_TS, &rx_behind),
            InboundOutcome::none()
        );
        // Unsigned and wrong-key dropped silently.
        let unsigned_rx = decode_received(&encode_frame(&valid_p7_0).unwrap()).unwrap();
        assert_eq!(
            signed.handle_inbound_received(4_000, NOW_TS, &unsigned_rx),
            InboundOutcome::none()
        );
        let forged_rx = signed_rx(&valid_p7_0, &bad_key, 1, NOW_TS + 10);
        assert_eq!(
            signed.handle_inbound_received(5_000, NOW_TS, &forged_rx),
            InboundOutcome::none()
        );

        // Skewed malformed (each param2..param6 non-zero, param7=2.0, bad param1, NaN) and skewed
        // unsupported (300.0) at a HIGH timestamp (+6 s ahead): ALL fail signed admission silently
        // and leave replay state UNCHANGED (proved by accepting a lower timestamp immediately after).
        let high_skew_ts = NOW_TS + 600_000;
        let skewed_refused_params: [[f32; 7]; 10] = [
            [148.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [148.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            [148.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [148.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [148.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0],
            [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [148.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [f32::NAN, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [300.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ];
        for (i, params) in skewed_refused_params.into_iter().enumerate() {
            let f = req_512(60 + i as u8, 1, MAV_COMP_ID_AUTOPILOT1, params);
            let rx = signed_rx(&f, &key, 1, high_skew_ts + (i as u64));
            assert_eq!(
                signed.handle_inbound_received(10_000 + (i as u64) * 1_000, NOW_TS, &rx),
                InboundOutcome::none(),
                "skewed non-exempt 512 must fail admission silently: {params:?}"
            );
        }
        // Replay state was NOT advanced to `high_skew_ts`: a valid 512(148, p7=1) at `NOW_TS + 1`
        // (< high_skew_ts) is STILL accepted on stream (255, 190, 1)!
        let valid_p7_1 = req_512(
            75,
            1,
            MAV_COMP_ID_AUTOPILOT1,
            [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        );
        let rx_lower = signed_rx(&valid_p7_1, &key, 1, NOW_TS + 1);
        let _ = expect_accepted_version(&signed.handle_inbound_received(30_000, NOW_TS, &rx_lower));

        // Now advance past watermark (`NOW_TS + SIGNING_START_COMMAND_MAX_OFFSET + 100`) and verify
        // admitted malformed 512 returns DENIED and admitted unsupported 512(300) returns UNSUPPORTED.
        let past_wm = NOW_TS + SIGNING_START_COMMAND_MAX_OFFSET + 100;
        let malformed_admitted = signed_rx(
            &req_512(
                80,
                1,
                MAV_COMP_ID_AUTOPILOT1,
                [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0],
            ),
            &key,
            1,
            past_wm,
        );
        let m_out = signed.handle_inbound_received(40_000, past_wm, &malformed_admitted);
        assert_eq!(m_out.outbound_frames.len(), 1);
        assert!(matches!(
            m_out.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_REQUEST_MESSAGE,
                result: MAV_RESULT_DENIED,
                ..
            })
        ));
        let unsupported_admitted = signed_rx(
            &req_512(
                81,
                1,
                MAV_COMP_ID_AUTOPILOT1,
                [300.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
            &key,
            1,
            past_wm + 1,
        );
        let u_adm = signed.handle_inbound_received(41_000, past_wm + 1, &unsupported_admitted);
        assert_eq!(u_adm.outbound_frames.len(), 1);
        assert!(matches!(
            u_adm.outbound_frames[0].message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_REQUEST_MESSAGE,
                result: MAV_RESULT_UNSUPPORTED,
                ..
            })
        ));
    }

    // spec: mavlink-edge / Runtime read-only 0xB1 MAVLink PARAM_* list/read service and permanent safety fence
    #[test]
    fn param_service_reference_model_withholding_lookup_fence_and_ingress() {
        let pad_id = |name: &[u8]| -> [u8; MAX_PARAM_ID_LEN] {
            let mut out = [0u8; MAX_PARAM_ID_LEN];
            out[..name.len()].copy_from_slice(name);
            out
        };

        // Independent 35-field distinguishable snapshot matching docs/architecture/mavlink-0xb1-setup-contract.md § 3.
        let vals1 = ParamSnapshotValues {
            gyro_bias_rad_s: [-0.0125, 0.025, -0.0375],
            accel_bias_m_s2: [0.125, -0.25, 0.375],
            accel_scale: [1.01, 0.99, 1.02],
            imu_rotation: 1,
            vehicle_domain: 2,
            actuator_pwm_hz: 400,
            rc_receiver_mode: 3,
            rc_policy: 1,
            trunk_baud: 1,
            gains: [
                0.55, // 15 QUAD_HOVER_THR
                0.35, // 16 QUAD_DESC_THR
                0.45, // 17 QUAD_DESC_MAX
                0.61, // 18 QUAD_MAX_TILT
                1.72, // 19 QUAD_MAX_YAWR
                0.23, // 20 QUAD_VEL_XY_KP
                0.34, // 21 QUAD_VEL_Z_KP
                4.56, // 22 QUAD_ATT_KP
                0.17, // 23 QUAD_RATE_RP_KP
                0.28, // 24 QUAD_RATE_YAW_KP (16 B)
                2.59, // 25 ROVER_MAX_SPD
                1.81, // 26 ROVER_MAX_YAWR
                0.72, // 27 ROVER_SPD_KP
                0.63, // 28 ROVER_YAWR_KP
                1.44, // 29 ROVER_COURSE_KP
                1.95, // 30 BOAT_MAX_SURGE
                1.16, // 31 BOAT_MAX_YAWR
                0.87, // 32 BOAT_SURGE_KP
                0.58, // 33 BOAT_YAWR_KP
                0.49, // 34 BOAT_LAT_TRIM_KP (16 B)
            ],
        };
        let snap1 = ParamSnapshot {
            session_nonce: 0x1001,
            param_status: ParamLoadStatus::Loaded,
            generation: 1,
            values: Some(vals1),
        };
        assert!(snap1.is_valid());

        // Independent literal oracle table derived directly from contract § 3.
        let expected_table: [(&[u8], u8, f32); 35] = [
            (b"CAL_GYRO0_XOFF", MAV_PARAM_TYPE_REAL32, -0.0125),
            (b"CAL_GYRO0_YOFF", MAV_PARAM_TYPE_REAL32, 0.025),
            (b"CAL_GYRO0_ZOFF", MAV_PARAM_TYPE_REAL32, -0.0375),
            (b"CAL_ACC0_XOFF", MAV_PARAM_TYPE_REAL32, 0.125),
            (b"CAL_ACC0_YOFF", MAV_PARAM_TYPE_REAL32, -0.25),
            (b"CAL_ACC0_ZOFF", MAV_PARAM_TYPE_REAL32, 0.375),
            (b"CAL_ACC0_XSCALE", MAV_PARAM_TYPE_REAL32, 1.01),
            (b"CAL_ACC0_YSCALE", MAV_PARAM_TYPE_REAL32, 0.99),
            (b"CAL_ACC0_ZSCALE", MAV_PARAM_TYPE_REAL32, 1.02),
            (b"SYS_IMU_ROT", MAV_PARAM_TYPE_UINT8, 1.0),
            (b"SYS_VEH_DOMAIN", MAV_PARAM_TYPE_UINT8, 2.0),
            (b"SYS_ACT_PWM_HZ", MAV_PARAM_TYPE_UINT16, 400.0),
            (b"SYS_RC_RX_MODE", MAV_PARAM_TYPE_UINT8, 3.0),
            (b"SYS_RC_POLICY", MAV_PARAM_TYPE_UINT8, 1.0),
            (b"SYS_TRUNK_BAUD", MAV_PARAM_TYPE_UINT8, 1.0),
            (b"QUAD_HOVER_THR", MAV_PARAM_TYPE_REAL32, 0.55),
            (b"QUAD_DESC_THR", MAV_PARAM_TYPE_REAL32, 0.35),
            (b"QUAD_DESC_MAX", MAV_PARAM_TYPE_REAL32, 0.45),
            (b"QUAD_MAX_TILT", MAV_PARAM_TYPE_REAL32, 0.61),
            (b"QUAD_MAX_YAWR", MAV_PARAM_TYPE_REAL32, 1.72),
            (b"QUAD_VEL_XY_KP", MAV_PARAM_TYPE_REAL32, 0.23),
            (b"QUAD_VEL_Z_KP", MAV_PARAM_TYPE_REAL32, 0.34),
            (b"QUAD_ATT_KP", MAV_PARAM_TYPE_REAL32, 4.56),
            (b"QUAD_RATE_RP_KP", MAV_PARAM_TYPE_REAL32, 0.17),
            (b"QUAD_RATE_YAW_KP", MAV_PARAM_TYPE_REAL32, 0.28),
            (b"ROVER_MAX_SPD", MAV_PARAM_TYPE_REAL32, 2.59),
            (b"ROVER_MAX_YAWR", MAV_PARAM_TYPE_REAL32, 1.81),
            (b"ROVER_SPD_KP", MAV_PARAM_TYPE_REAL32, 0.72),
            (b"ROVER_YAWR_KP", MAV_PARAM_TYPE_REAL32, 0.63),
            (b"ROVER_COURSE_KP", MAV_PARAM_TYPE_REAL32, 1.44),
            (b"BOAT_MAX_SURGE", MAV_PARAM_TYPE_REAL32, 1.95),
            (b"BOAT_MAX_YAWR", MAV_PARAM_TYPE_REAL32, 1.16),
            (b"BOAT_SURGE_KP", MAV_PARAM_TYPE_REAL32, 0.87),
            (b"BOAT_YAWR_KP", MAV_PARAM_TYPE_REAL32, 0.58),
            (b"BOAT_LAT_TRIM_KP", MAV_PARAM_TYPE_REAL32, 0.49),
        ];
        let expected_msg = |idx: usize| -> ParamValueMsg {
            let (name, param_type, param_value) = expected_table[idx];
            ParamValueMsg {
                param_value,
                param_count: 35,
                param_index: idx as u16,
                param_id: pad_id(name),
                param_type,
            }
        };
        let expected_warn = MavlinkMessage::StatusText(StatusTextMsg {
            severity: MAV_SEVERITY_WARNING,
            text: "PARAM: read-only".to_string(),
            id: 0,
            chunk_seq: 0,
        });

        let req_list = |seq: u8, target_sys: u8, target_comp: u8| MavlinkFrame {
            sequence: seq,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestList(ParamRequestListMsg {
                target_system: target_sys,
                target_component: target_comp,
            }),
        };
        let req_read =
            |seq: u8, target_sys: u8, target_comp: u8, param_index: i16, param_id: [u8; 16]| {
                MavlinkFrame {
                    sequence: seq,
                    system_id: 255,
                    component_id: 190,
                    message: MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
                        param_index,
                        target_system: target_sys,
                        target_component: target_comp,
                        param_id,
                    }),
                }
            };
        let req_set = |seq: u8,
                       target_sys: u8,
                       target_comp: u8,
                       param_id: [u8; 16],
                       param_value: f32,
                       param_type: u8| MavlinkFrame {
            sequence: seq,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamSet(ParamSetMsg {
                param_value,
                target_system: target_sys,
                target_component: target_comp,
                param_id,
                param_type,
            }),
        };

        let mut lb = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::SurfaceBoat,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();

        // 1. Pre-snapshot withholding: #21/#20 emit nothing; #23 emits only PARAM: read-only.
        assert_eq!(
            lb.handle_inbound_frame(1_000, &req_list(1, 1, MAV_COMP_ID_AUTOPILOT1)),
            InboundOutcome::none()
        );
        assert_eq!(
            lb.handle_inbound_frame(
                2_000,
                &req_read(2, 1, MAV_COMP_ID_AUTOPILOT1, -1, pad_id(b"SYS_RC_POLICY"))
            ),
            InboundOutcome::none()
        );
        assert_eq!(
            lb.handle_inbound_frame(3_000, &req_read(3, 1, MAV_COMP_ID_AUTOPILOT1, 0, [0; 16])),
            InboundOutcome::none()
        );
        let pre_set = lb.handle_inbound_frame(
            4_000,
            &req_set(
                4,
                1,
                MAV_COMP_ID_AUTOPILOT1,
                pad_id(b"SYS_RC_POLICY"),
                0.0,
                MAV_PARAM_TYPE_UINT8,
            ),
        );
        assert!(pre_set.command.is_none());
        assert!(pre_set.sitl_fault.is_none());
        assert_eq!(pre_set.outbound_frames.len(), 1);
        assert_eq!(pre_set.outbound_frames[0].message, expected_warn);

        // 2. Non-Loaded and invalid snapshots must never populate the cache.
        let mut bad_pwm = vals1;
        bad_pwm.actuator_pwm_hz = 49;
        let mut bad_nan = vals1;
        bad_nan.gyro_bias_rad_s[0] = f32::NAN;
        let mut bad_quad = vals1;
        bad_quad.gains[1] = 0.50;
        bad_quad.gains[2] = 0.45;
        let rejected_snaps = [
            ParamSnapshot {
                session_nonce: 0x1001,
                param_status: ParamLoadStatus::CorruptUnrecovered,
                generation: 0,
                values: None,
            },
            ParamSnapshot {
                session_nonce: 0x1001,
                param_status: ParamLoadStatus::FlashReadFailed,
                generation: 0,
                values: None,
            },
            ParamSnapshot {
                session_nonce: 0x1001,
                param_status: ParamLoadStatus::UnsupportedNewerVersion,
                generation: 2,
                values: None,
            },
            ParamSnapshot {
                session_nonce: 0,
                param_status: ParamLoadStatus::Loaded,
                generation: 1,
                values: Some(vals1),
            },
            ParamSnapshot {
                session_nonce: 0x1001,
                param_status: ParamLoadStatus::Loaded,
                generation: 0,
                values: Some(vals1),
            },
            ParamSnapshot {
                session_nonce: 0x1001,
                param_status: ParamLoadStatus::Loaded,
                generation: u32::MAX,
                values: Some(vals1),
            },
            ParamSnapshot {
                session_nonce: 0x1001,
                param_status: ParamLoadStatus::Loaded,
                generation: 1,
                values: Some(bad_pwm),
            },
            ParamSnapshot {
                session_nonce: 0x1001,
                param_status: ParamLoadStatus::Loaded,
                generation: 1,
                values: Some(bad_nan),
            },
            ParamSnapshot {
                session_nonce: 0x1001,
                param_status: ParamLoadStatus::Loaded,
                generation: 1,
                values: Some(bad_quad),
            },
        ];
        for bad in rejected_snaps {
            lb.set_param_snapshot(Some(bad));
            assert_eq!(
                lb.handle_inbound_frame(5_000, &req_list(5, 1, MAV_COMP_ID_AUTOPILOT1)),
                InboundOutcome::none(),
                "invalid/non-Loaded snapshot must withhold #22: {bad:?}"
            );
        }

        // 3. Valid Loaded snapshot via poll_outbound -> full 35-item #21 burst matches oracle bit-for-bit.
        let mut input = sample_edge_input(LinkTier::SitlLocal);
        input.param_snapshot = Some(snap1);
        let _ = lb.poll_outbound(10_000, &input);

        // Broadcast target (0, 0) and exact target (1, 1) both emit all 35 values in order 0..=34.
        for (target_sys, target_comp) in [(1, MAV_COMP_ID_AUTOPILOT1), (0, 0)] {
            let list_out = lb.handle_inbound_frame(11_000, &req_list(6, target_sys, target_comp));
            assert!(list_out.command.is_none());
            assert!(list_out.sitl_fault.is_none());
            assert_eq!(list_out.outbound_frames.len(), 35);
            for (idx, frame) in list_out.outbound_frames.iter().enumerate() {
                assert_eq!(frame.system_id, 1);
                assert_eq!(frame.component_id, MAV_COMP_ID_AUTOPILOT1);
                match frame.message {
                    MavlinkMessage::ParamValue(got) => {
                        let want = expected_msg(idx);
                        assert_eq!(got.param_index, want.param_index);
                        assert_eq!(got.param_count, want.param_count);
                        assert_eq!(got.param_id, want.param_id);
                        assert_eq!(got.param_type, want.param_type);
                        assert_eq!(got.param_value.to_bits(), want.param_value.to_bits());
                    }
                    ref other => panic!("expected #22 at idx {idx}, got {other:?}"),
                }
            }
        }
        // Off-target #21 stays silent.
        assert_eq!(
            lb.handle_inbound_frame(12_000, &req_list(7, 2, MAV_COMP_ID_AUTOPILOT1)),
            InboundOutcome::none()
        );
        assert_eq!(
            lb.handle_inbound_frame(12_500, &req_list(8, 1, 99)),
            InboundOutcome::none()
        );

        // Distinguish all three binary {0, 1} fields (imu_rotation=9, rc_policy=13, trunk_baud=14)
        // one-hot against literal triples so swapping any pair of extractors fails immediately.
        for (imu_rot, rc_pol, baud, expected_triple) in [
            (1u8, 0u8, 0u8, [1.0f32, 0.0, 0.0]),
            (0, 1, 0, [0.0, 1.0, 0.0]),
            (0, 0, 1, [0.0, 0.0, 1.0]),
        ] {
            let mut v = vals1;
            v.imu_rotation = imu_rot;
            v.rc_policy = rc_pol;
            v.trunk_baud = baud;
            lb.set_param_snapshot(Some(ParamSnapshot {
                session_nonce: 0x1001,
                param_status: ParamLoadStatus::Loaded,
                generation: 1,
                values: Some(v),
            }));
            let out = lb.handle_inbound_frame(13_000, &req_list(9, 1, MAV_COMP_ID_AUTOPILOT1));
            assert_eq!(out.outbound_frames.len(), 35);
            let got_triple = [9usize, 13, 14].map(|idx| match out.outbound_frames[idx].message {
                MavlinkMessage::ParamValue(pv) => {
                    assert_eq!(pv.param_index, idx as u16);
                    assert_eq!(pv.param_type, MAV_PARAM_TYPE_UINT8);
                    pv.param_value
                }
                ref other => panic!("expected #22 at idx {idx}, got {other:?}"),
            });
            assert_eq!(
                got_triple, expected_triple,
                "binary fields (imu_rotation, rc_policy, trunk_baud) mismatch"
            );
        }
        lb.set_param_snapshot(Some(snap1));

        // 4. #20 PARAM_REQUEST_READ by param_id (all 35 including 16 B names and NUL + trailing
        //    junk) and by param_index (0..=34 ignoring param_id), plus invalid/unknown/off-target.
        for idx in 0..35 {
            let want = expected_msg(idx);
            let by_name = lb.handle_inbound_frame(
                20_000 + idx as u64,
                &req_read(idx as u8, 1, MAV_COMP_ID_AUTOPILOT1, -1, want.param_id),
            );
            assert_eq!(by_name.outbound_frames.len(), 1);
            assert_eq!(
                by_name.outbound_frames[0].message,
                MavlinkMessage::ParamValue(want)
            );

            let by_idx = lb.handle_inbound_frame(
                30_000 + idx as u64,
                &req_read(idx as u8, 1, MAV_COMP_ID_AUTOPILOT1, idx as i16, [0xFF; 16]),
            );
            assert_eq!(by_idx.outbound_frames.len(), 1);
            assert_eq!(
                by_idx.outbound_frames[0].message,
                MavlinkMessage::ParamValue(want)
            );
        }
        // First-NUL C-string slice matches despite trailing non-zero bytes after NUL.
        let mut nul_junk = *b"SYS_RC_POLICY\0XX";
        let junk_out = lb.handle_inbound_frame(
            35_000,
            &req_read(40, 1, MAV_COMP_ID_AUTOPILOT1, -1, nul_junk),
        );
        assert_eq!(junk_out.outbound_frames.len(), 1);
        assert_eq!(
            junk_out.outbound_frames[0].message,
            MavlinkMessage::ParamValue(expected_msg(13))
        );
        // Invalid indices, unknown/empty/non-UTF-8 param_id, and off-target #20 stay silent.
        for (target_sys, target_comp, p_idx, p_id) in [
            (1, MAV_COMP_ID_AUTOPILOT1, -2, pad_id(b"SYS_RC_POLICY")),
            (1, MAV_COMP_ID_AUTOPILOT1, i16::MIN, [0; 16]),
            (1, MAV_COMP_ID_AUTOPILOT1, 35, [0; 16]),
            (1, MAV_COMP_ID_AUTOPILOT1, i16::MAX, [0; 16]),
            (1, MAV_COMP_ID_AUTOPILOT1, -1, [0; 16]),
            (1, MAV_COMP_ID_AUTOPILOT1, -1, pad_id(b"NO_SUCH_PARAM")),
            (1, MAV_COMP_ID_AUTOPILOT1, -1, [0xFF; 16]),
            (2, MAV_COMP_ID_AUTOPILOT1, 0, [0; 16]),
            (1, 99, -1, pad_id(b"SYS_RC_POLICY")),
        ] {
            assert_eq!(
                lb.handle_inbound_frame(
                    36_000,
                    &req_read(41, target_sys, target_comp, p_idx, p_id)
                ),
                InboundOutcome::none()
            );
        }

        // 5. #23 PARAM_SET refusal & immutability: stage active teleop first, then exercise all 9
        //    contract § 2.2 permanent exclusions by name, other IDs, malformed values, unknown &
        //    non-UTF-8 IDs, and off-target framing.
        let teleop_cmd = MavlinkFrame {
            sequence: 50,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 0,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 1.25,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            }),
        };
        assert!(
            lb.handle_inbound_frame(1_000_000, &teleop_cmd)
                .command
                .is_some()
        );

        // All 9 permanent read-only safety exclusions from contract § 2.2 exercised individually by name:
        let nine_fenced: [(&[u8], usize, f32, u8); 9] = [
            (b"SYS_IMU_ROT", 9, 0.0, MAV_PARAM_TYPE_UINT8),
            (b"SYS_VEH_DOMAIN", 10, 0.0, MAV_PARAM_TYPE_UINT8),
            (b"SYS_ACT_PWM_HZ", 11, 50.0, MAV_PARAM_TYPE_UINT16),
            (b"SYS_RC_RX_MODE", 12, 0.0, MAV_PARAM_TYPE_UINT8),
            (b"SYS_RC_POLICY", 13, 0.0, MAV_PARAM_TYPE_UINT8),
            (b"SYS_TRUNK_BAUD", 14, 0.0, MAV_PARAM_TYPE_UINT8),
            (b"QUAD_HOVER_THR", 15, 0.9, MAV_PARAM_TYPE_REAL32),
            (b"QUAD_DESC_THR", 16, 0.1, MAV_PARAM_TYPE_REAL32),
            (b"QUAD_DESC_MAX", 17, 0.8, MAV_PARAM_TYPE_REAL32),
        ];
        // Plus representative non-fenced IDs (including 16 B names and malformed NaN/wrong-type):
        let other_known: [(&[u8], usize, f32, u8); 5] = [
            (b"CAL_GYRO0_XOFF", 0, 9.9, MAV_PARAM_TYPE_REAL32),
            (b"QUAD_MAX_TILT", 18, f32::NAN, MAV_PARAM_TYPE_UINT8),
            (
                b"QUAD_RATE_YAW_KP",
                24,
                f32::INFINITY,
                MAV_PARAM_TYPE_REAL32,
            ),
            (b"ROVER_MAX_SPD", 25, 99.0, MAV_PARAM_TYPE_UINT16),
            (b"BOAT_LAT_TRIM_KP", 34, -5.0, MAV_PARAM_TYPE_REAL32),
        ];
        for (k, (name, idx, attempted, ptype)) in
            nine_fenced.into_iter().chain(other_known).enumerate()
        {
            let out = lb.handle_inbound_frame(
                1_010_000 + (k as u64) * 1_000,
                &req_set(
                    60 + k as u8,
                    1,
                    MAV_COMP_ID_AUTOPILOT1,
                    pad_id(name),
                    attempted,
                    ptype,
                ),
            );
            assert!(out.command.is_none());
            assert!(out.sitl_fault.is_none());
            assert_eq!(out.outbound_frames.len(), 2);
            assert_eq!(
                out.outbound_frames[0].message,
                MavlinkMessage::ParamValue(expected_msg(idx))
            );
            assert_eq!(out.outbound_frames[1].message, expected_warn);
            assert!(encode_frame(&out.outbound_frames[1]).is_ok());
        }
        // Unknown and non-UTF-8 param_id on #23: no #22 fabricated, only fixed PARAM: read-only.
        nul_junk[0] = 0xFF;
        for bad_id in [pad_id(b"UNKNOWN_PARAM"), [0; 16], [0xFF; 16], nul_junk] {
            let out = lb.handle_inbound_frame(
                1_050_000,
                &req_set(
                    90,
                    1,
                    MAV_COMP_ID_AUTOPILOT1,
                    bad_id,
                    1.0,
                    MAV_PARAM_TYPE_REAL32,
                ),
            );
            assert!(out.command.is_none());
            assert!(out.sitl_fault.is_none());
            assert_eq!(out.outbound_frames.len(), 1);
            assert_eq!(out.outbound_frames[0].message, expected_warn);
            assert!(encode_frame(&out.outbound_frames[0]).is_ok());
        }
        // Off-target #23 stays silent; inbound #22 stays permanently ignored.
        assert_eq!(
            lb.handle_inbound_frame(
                1_060_000,
                &req_set(
                    91,
                    2,
                    MAV_COMP_ID_AUTOPILOT1,
                    pad_id(b"SYS_RC_POLICY"),
                    0.0,
                    MAV_PARAM_TYPE_UINT8,
                ),
            ),
            InboundOutcome::none()
        );
        assert_eq!(
            lb.handle_inbound_frame(
                1_061_000,
                &MavlinkFrame {
                    sequence: 92,
                    system_id: 255,
                    component_id: 190,
                    message: MavlinkMessage::ParamValue(expected_msg(0)),
                },
            ),
            InboundOutcome::none()
        );
        // Teleop command and 300 ms deadman untouched; all 35 parameters remain bit-for-bit unchanged.
        assert_eq!(
            lb.current_companion_mode(1_200_000),
            Some(CompanionMode::TeleopVelocity {
                vx_m_s: 1.25,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            })
        );
        assert_eq!(
            lb.current_companion_mode(1_300_001),
            Some(CompanionModeKind::TeleopVelocity.into_zeroed_mode())
        );
        let after_list =
            lb.handle_inbound_frame(1_305_000, &req_list(93, 1, MAV_COMP_ID_AUTOPILOT1));
        assert_eq!(after_list.outbound_frames.len(), 35);
        for (idx, frame) in after_list.outbound_frames.iter().enumerate() {
            assert_eq!(frame.message, MavlinkMessage::ParamValue(expected_msg(idx)));
        }

        // 6. set_param_snapshot refresh, clear_staged_mode() clear, and poll_outbound(None) clear.
        let mut vals2 = vals1;
        vals2.actuator_pwm_hz = 250;
        let snap2 = ParamSnapshot {
            session_nonce: 0x2002,
            param_status: ParamLoadStatus::Loaded,
            generation: 2,
            values: Some(vals2),
        };
        lb.set_param_snapshot(Some(snap2));
        let refreshed = lb.handle_inbound_frame(
            1_310_000,
            &req_read(94, 1, MAV_COMP_ID_AUTOPILOT1, -1, pad_id(b"SYS_ACT_PWM_HZ")),
        );
        assert_eq!(
            refreshed.outbound_frames[0].message,
            MavlinkMessage::ParamValue(ParamValueMsg {
                param_value: 250.0,
                param_count: 35,
                param_index: 11,
                param_id: pad_id(b"SYS_ACT_PWM_HZ"),
                param_type: MAV_PARAM_TYPE_UINT16,
            })
        );
        lb.clear_staged_mode();
        assert_eq!(
            lb.handle_inbound_frame(1_311_000, &req_list(95, 1, MAV_COMP_ID_AUTOPILOT1)),
            InboundOutcome::none()
        );
        input.param_snapshot = Some(snap1);
        let _ = lb.poll_outbound(1_312_000, &input);
        assert_eq!(
            lb.handle_inbound_frame(1_313_000, &req_list(96, 1, MAV_COMP_ID_AUTOPILOT1))
                .outbound_frames
                .len(),
            35
        );
        input.param_snapshot = None;
        let _ = lb.poll_outbound(1_314_000, &input);
        assert_eq!(
            lb.handle_inbound_frame(1_315_000, &req_list(97, 1, MAV_COMP_ID_AUTOPILOT1)),
            InboundOutcome::none()
        );
        // Missing current-boot Hello build_id (e.g. > 200 ms blackout invalidation) also withholds #22.
        input.param_snapshot = Some(snap1);
        input.mcu_build_id = None;
        let _ = lb.poll_outbound(1_316_000, &input);
        assert_eq!(
            lb.handle_inbound_frame(1_317_000, &req_list(98, 1, MAV_COMP_ID_AUTOPILOT1)),
            InboundOutcome::none()
        );

        // 7. UntrustedNetworkTelemetryOnly: silently drops #20/#21/#23 even with Loaded snapshot.
        let mut untrusted = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::SurfaceBoat,
            LinkTier::DirectBench,
            EdgeIngress::UntrustedNetworkTelemetryOnly,
        )
        .unwrap();
        untrusted.set_param_snapshot(Some(snap1));
        assert_eq!(
            untrusted.handle_inbound_frame(1_000, &req_list(1, 1, MAV_COMP_ID_AUTOPILOT1)),
            InboundOutcome::none()
        );
        assert_eq!(
            untrusted.handle_inbound_frame(
                2_000,
                &req_read(2, 1, MAV_COMP_ID_AUTOPILOT1, -1, pad_id(b"SYS_RC_POLICY"))
            ),
            InboundOutcome::none()
        );
        assert_eq!(
            untrusted.handle_inbound_frame(
                3_000,
                &req_set(
                    3,
                    1,
                    MAV_COMP_ID_AUTOPILOT1,
                    pad_id(b"SYS_RC_POLICY"),
                    0.0,
                    MAV_PARAM_TYPE_UINT8,
                ),
            ),
            InboundOutcome::none()
        );

        // 8. NetworkSigned: 6 s skew & pre-watermark accepted for #21 and valid #20; forged,
        //    replayed, unsigned, skewed invalid #20, and skewed/pre-watermark #23 fail silently
        //    with replay state unchanged; in-window #23 past watermark emits signed #22 + #253.
        let key = test_key();
        let bad_key = MavlinkSigningKey::from_bytes([0xEE; 32]);
        let mut signed = MavlinkEdgeAdapter::new_signed(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::SurfaceBoat,
            LinkTier::SitlLocal,
            test_key(),
            7,
        )
        .unwrap();
        signed.set_param_snapshot(Some(snap1));

        // Unsigned frame seeds watermark NOW_TS and drops silently.
        let unsigned_list =
            decode_received(&encode_frame(&req_list(1, 1, MAV_COMP_ID_AUTOPILOT1)).unwrap())
                .unwrap();
        assert_eq!(
            signed.handle_inbound_received(1_000, NOW_TS, &unsigned_list),
            InboundOutcome::none()
        );

        // Skewed (+6 s) invalid #20 and skewed (+6 s) / pre-watermark #23 fail silently WITHOUT
        // advancing replay state on stream (255, 190, 1).
        let skewed_ts = NOW_TS + 600_000;
        for (seq, frame, ts) in [
            (
                2u8,
                req_read(2, 1, MAV_COMP_ID_AUTOPILOT1, 35, [0; 16]),
                skewed_ts + 50,
            ),
            (
                3,
                req_read(3, 1, MAV_COMP_ID_AUTOPILOT1, -2, [0; 16]),
                skewed_ts + 60,
            ),
            (
                4,
                req_read(4, 1, MAV_COMP_ID_AUTOPILOT1, -1, pad_id(b"NO_SUCH_PARAM")),
                skewed_ts + 70,
            ),
            (
                5,
                req_set(
                    5,
                    1,
                    MAV_COMP_ID_AUTOPILOT1,
                    pad_id(b"SYS_RC_POLICY"),
                    0.0,
                    MAV_PARAM_TYPE_UINT8,
                ),
                skewed_ts + 80,
            ),
            (
                6,
                req_set(
                    6,
                    1,
                    MAV_COMP_ID_AUTOPILOT1,
                    pad_id(b"SYS_RC_POLICY"),
                    0.0,
                    MAV_PARAM_TYPE_UINT8,
                ),
                NOW_TS + SIGNING_START_COMMAND_MAX_OFFSET,
            ),
        ] {
            let rx = signed_rx(&frame, &key, 1, ts);
            assert_eq!(
                signed.handle_inbound_received(2_000 + u64::from(seq), NOW_TS, &rx),
                InboundOutcome::none(),
                "skewed/pre-watermark rejected frame seq={seq} must drop silently"
            );
        }
        // Forged (wrong key) #21 drops silently without touching replay state.
        let forged_list = signed_rx(
            &req_list(7, 1, MAV_COMP_ID_AUTOPILOT1),
            &bad_key,
            1,
            skewed_ts + 90,
        );
        assert_eq!(
            signed.handle_inbound_received(3_000, NOW_TS, &forged_list),
            InboundOutcome::none()
        );

        // Pre-watermark valid #21 at timestamp NOW_TS succeeds (proving none of the refused future
        // frames above advanced stream (255, 190, 1)), and its exact replay drops silently.
        let s_list = signed_rx(&req_list(8, 1, MAV_COMP_ID_AUTOPILOT1), &key, 1, NOW_TS);
        let s_list_out = signed.handle_inbound_received(4_000, NOW_TS, &s_list);
        assert_eq!(s_list_out.outbound_frames.len(), 35);
        assert_eq!(
            signed.handle_inbound_received(4_500, NOW_TS, &s_list),
            InboundOutcome::none()
        );

        // +6 s skewed valid #20 by param_id and by param_index both succeed and reject replay.
        let s_read_name = signed_rx(
            &req_read(
                9,
                1,
                MAV_COMP_ID_AUTOPILOT1,
                -1,
                pad_id(b"BOAT_LAT_TRIM_KP"),
            ),
            &key,
            1,
            skewed_ts,
        );
        let s_read_name_out = signed.handle_inbound_received(5_000, NOW_TS, &s_read_name);
        assert_eq!(s_read_name_out.outbound_frames.len(), 1);
        assert_eq!(
            s_read_name_out.outbound_frames[0].message,
            MavlinkMessage::ParamValue(expected_msg(34))
        );
        assert_eq!(
            signed.handle_inbound_received(5_500, NOW_TS, &s_read_name),
            InboundOutcome::none()
        );
        let s_read_idx = signed_rx(
            &req_read(10, 1, MAV_COMP_ID_AUTOPILOT1, 11, [0; 16]),
            &key,
            1,
            skewed_ts + 1,
        );
        let s_read_idx_out = signed.handle_inbound_received(6_000, NOW_TS, &s_read_idx);
        assert_eq!(s_read_idx_out.outbound_frames.len(), 1);
        assert_eq!(
            s_read_idx_out.outbound_frames[0].message,
            MavlinkMessage::ParamValue(expected_msg(11))
        );

        // Fresh in-window signed #23 past watermark W + 5 s emits #22 + #253 and signs cleanly.
        let fresh_ts = skewed_ts + 100;
        let s_set = signed_rx(
            &req_set(
                11,
                1,
                MAV_COMP_ID_AUTOPILOT1,
                pad_id(b"QUAD_HOVER_THR"),
                0.9,
                MAV_PARAM_TYPE_REAL32,
            ),
            &key,
            1,
            fresh_ts,
        );
        let s_set_out = signed.handle_inbound_received(7_000, fresh_ts, &s_set);
        assert_eq!(s_set_out.outbound_frames.len(), 2);
        assert_eq!(
            s_set_out.outbound_frames[0].message,
            MavlinkMessage::ParamValue(expected_msg(15))
        );
        assert_eq!(s_set_out.outbound_frames[1].message, expected_warn);
        for f in &s_set_out.outbound_frames {
            let wire = signed.encode_outbound(f, fresh_ts).expect("signed reply");
            let dec = decode_received(&wire).expect("valid signed frame");
            let sp = dec.signed().expect("must carry signature");
            assert!(signature_verifies(&key, sp));
        }
    }
}
