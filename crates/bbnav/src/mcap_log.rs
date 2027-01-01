// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Self-describing `.mcap` flight recorder and read-only Foxglove WebSocket live server fed from
//! the trunk's opt-in [`TrunkTapEvent`] tap (`openspec` capability `telemetry-mcap`).
//!
//! Every channel is `json` with an embedded `jsonschema` schema derived from the `bbnav`-owned
//! record types below, so a reader needs only the file, and old recordings stay readable after
//! `bbwire` changes. `log_time` is the companion monotonic clock (ns since trunk start, sampled at
//! receipt or local command write completion); `publish_time` is the MCU clock mapped onto the
//! companion clock by the `ClockSync` offset in force when the item was published (or when the
//! command was encoded) whenever the clock was locked and the mapped value fits in unsigned
//! nanoseconds (`>= 0` and `<= u64::MAX`), else `log_time` (retaining the raw MCU timestamp and
//! recorded `clock_offset_us` in the payload).

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::fs::{File, OpenOptions};
use std::io::{self, Seek, Write};
use std::net::SocketAddr;
use std::path::Path;
use std::rc::Rc;
use std::sync::Arc;

use bbcore::ACTUATOR_CHANNELS;
use bbsim::{VehicleState, Wgs84Pose};
use bbwire::{
    CompanionCommand, CompanionMode, ControlAuthority, ImuTelemetry, MAX_JOINTS, McuTelemetry,
    ParamLoadStatus, ParamSnapshot, ParamSnapshotValues, VehicleDomain, WIRE_SCHEMA_HASH,
};
use foxglove::{
    Context, FoxgloveError, PartialMetadata, RawChannel, Schema, WebSocketServer,
    WebSocketServerHandle,
};
use mcap::records::MessageHeader;
use mcap::{McapError, WriteOptions, Writer};
use schemars::JsonSchema;
use serde::Serialize;
use tokio::sync::Notify;
use tokio::sync::broadcast::{self, error::RecvError};

use crate::trunk::{
    JointClockDomain, JointTelemetryTap, LinkHealthState, PolicyActionTap, PolicyObservationTap,
    TrunkHealthSnapshot, TrunkTapEvent,
};

/// Decoded MCU telemetry frames.
pub const TOPIC_TELEMETRY: &str = "/mcu/telemetry";
/// Companion commands whose trunk write completed.
pub const TOPIC_COMMAND: &str = "/companion/command";
/// Trunk link health, `ClockSync` offset and RTT, published each writer tick.
pub const TOPIC_HEALTH: &str = "/trunk/health";
/// Items a lagging consumer lost from the tap, counted exactly.
pub const TOPIC_DROPS: &str = "/bbnav/recorder_drops";
/// Policy tick proprioceptive observations (and fail-closed input rejections).
pub const TOPIC_POLICY_OBSERVATION: &str = "/policy/observation";
/// Policy tick raw/clamped actions, joint targets, inference latency, and fail-closed status.
pub const TOPIC_POLICY_ACTION: &str = "/policy/action";
/// Joint bus telemetry (kinematics, rail/per-servo voltage, temperature, faults, supervisor phase).
pub const TOPIC_JOINT_TELEMETRY: &str = "/joint/telemetry";
/// Read-only MCU `BBPM` v2 parameter snapshots (`McuFrame::ParamSnapshot`).
pub const TOPIC_PARAM_SNAPSHOT: &str = "/mcu/param_snapshot";
/// Simulated vehicle ground-truth state and WGS84 pose (`bbnav sitl`).
pub const TOPIC_TRUTH_POSE: &str = "/sim/truth_pose";

/// Creates an `.mcap` file only if `path` does not exist yet, so a mistyped or reused path can
/// never truncate an earlier recording.
///
/// # Errors
/// Returns the underlying [`std::io::Error`] if the file already exists or cannot be created.
pub fn create_recording(path: &Path) -> std::io::Result<File> {
    OpenOptions::new().write(true).create_new(true).open(path)
}

fn invalid_input_mcap(msg: impl Into<String>) -> McapError {
    McapError::Io(io::Error::new(io::ErrorKind::InvalidInput, msg.into()))
}

fn invalid_input_foxglove(msg: impl Into<String>) -> FoxgloveError {
    FoxgloveError::IoError(io::Error::new(io::ErrorKind::InvalidInput, msg.into()))
}

fn ensure_unique_sysids(sysids: &[u8]) -> Result<(), String> {
    let mut seen = BTreeSet::new();
    for &sysid in sysids {
        if !seen.insert(sysid) {
            return Err(format!("duplicate SITL sysid {sysid}"));
        }
    }
    Ok(())
}

/// Returns the uniform multi-vehicle SITL topic prefix `/sysid/<n>`.
#[must_use]
pub fn sitl_topic_prefix(sysid: u8) -> String {
    format!("/sysid/{sysid}")
}

fn prefixed_topic(prefix: &str, suffix: &str) -> String {
    if prefix.is_empty() {
        suffix.to_string()
    } else {
        format!("{prefix}{suffix}")
    }
}

/// Uncompressed bytes buffered per MCAP chunk before it is compressed and written.
pub const RECORDER_CHUNK_BYTES: u64 = 64 * 1024;

/// Default Foxglove live server address documented for `--foxglove-listen`.
pub const DEFAULT_FOXGLOVE_LISTEN: &str = "127.0.0.1:8765";

#[derive(Debug, Clone, Copy, Serialize, JsonSchema)]
pub enum DomainRecord {
    Quadcopter,
    Rover,
    SurfaceBoat,
    Biped,
    Quadruped,
}

impl From<VehicleDomain> for DomainRecord {
    fn from(d: VehicleDomain) -> Self {
        match d {
            VehicleDomain::Quadcopter => Self::Quadcopter,
            VehicleDomain::Rover => Self::Rover,
            VehicleDomain::SurfaceBoat => Self::SurfaceBoat,
            VehicleDomain::Biped => Self::Biped,
            VehicleDomain::Quadruped => Self::Quadruped,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, JsonSchema)]
pub enum ParamLoadStatusRecord {
    Loaded,
    UnsupportedNewerVersion,
    CorruptUnrecovered,
    FlashReadFailed,
}

impl From<ParamLoadStatus> for ParamLoadStatusRecord {
    fn from(s: ParamLoadStatus) -> Self {
        match s {
            ParamLoadStatus::Loaded => Self::Loaded,
            ParamLoadStatus::UnsupportedNewerVersion => Self::UnsupportedNewerVersion,
            ParamLoadStatus::CorruptUnrecovered => Self::CorruptUnrecovered,
            ParamLoadStatus::FlashReadFailed => Self::FlashReadFailed,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, JsonSchema)]
pub enum AuthorityRecord {
    DirectCrsfOverride,
    CompanionTeleop,
    CompanionAutonomous,
    McuFailsafe,
}

impl From<ControlAuthority> for AuthorityRecord {
    fn from(a: ControlAuthority) -> Self {
        match a {
            ControlAuthority::DirectCrsfOverride => Self::DirectCrsfOverride,
            ControlAuthority::CompanionTeleop => Self::CompanionTeleop,
            ControlAuthority::CompanionAutonomous => Self::CompanionAutonomous,
            ControlAuthority::McuFailsafe => Self::McuFailsafe,
        }
    }
}

/// A wire float as JSON: JSON has no NaN or infinity, so a non-finite value is recorded as `null`
/// and every float field's schema admits `null`.
fn finite(v: f32) -> Option<f32> {
    v.is_finite().then_some(v)
}

/// One `/mcu/telemetry` message: [`McuTelemetry`] flattened so Foxglove can plot each field.
/// Float fields are `null` where the MCU sent a non-finite value.
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct McuTelemetryRecord {
    pub uptime_us: u64,
    pub domain: Option<DomainRecord>,
    pub param_status: ParamLoadStatusRecord,
    pub active_authority: AuthorityRecord,
    pub armed: bool,
    pub arm_blockers: u16,
    pub quat_wxyz: [Option<f32>; 4],
    pub imu_available: bool,
    pub imu_sample_mcu_us: Option<u64>,
    pub imu_latest_read_ok: Option<bool>,
    pub body_rates_rad_s: Option<[Option<f32>; 3]>,
    pub accel_body_m_s2: Option<[Option<f32>; 3]>,
    pub imu_temp_c: Option<f32>,
    pub imu_fault_count: u32,
    pub loop_dt_us: u16,
    pub max_loop_dt_us: u16,
    pub failsafe_count: u32,
    pub crc_error_count: u32,
    pub schema_mismatch_count: u32,
    /// `ClockSync` offset (`mcu_us - companion_us`) used for `publish_time`; null when unlocked.
    pub clock_offset_us: Option<i64>,
}

impl McuTelemetryRecord {
    #[must_use]
    pub fn new(t: &McuTelemetry, clock_offset_us: Option<i64>) -> Self {
        let (imu_available, sample) = match t.imu {
            ImuTelemetry::Unavailable => (false, None),
            ImuTelemetry::Sample {
                sample_mcu_us,
                latest_read_ok,
                body_rates_rad_s,
                accel_body_m_s2,
                temp_c,
            } => (
                true,
                Some((
                    sample_mcu_us,
                    latest_read_ok,
                    body_rates_rad_s,
                    accel_body_m_s2,
                    temp_c,
                )),
            ),
        };
        Self {
            uptime_us: t.uptime_us,
            domain: if t.param_status == ParamLoadStatus::Loaded {
                t.domain.map(Into::into)
            } else {
                None
            },
            param_status: t.param_status.into(),
            active_authority: t.active_authority.into(),
            armed: t.armed,
            arm_blockers: t.arm_blockers,
            quat_wxyz: t.quat_wxyz.map(finite),
            imu_available,
            imu_sample_mcu_us: sample.map(|s| s.0),
            imu_latest_read_ok: sample.map(|s| s.1),
            body_rates_rad_s: sample.map(|s| s.2.map(finite)),
            accel_body_m_s2: sample.map(|s| s.3.map(finite)),
            imu_temp_c: sample.and_then(|s| finite(s.4)),
            imu_fault_count: t.imu_fault_count,
            loop_dt_us: t.loop_dt_us,
            max_loop_dt_us: t.max_loop_dt_us,
            failsafe_count: t.failsafe_count,
            crc_error_count: t.crc_error_count,
            schema_mismatch_count: t.schema_mismatch_count,
            clock_offset_us,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, JsonSchema)]
pub enum CommandModeRecord {
    Disarmed,
    TeleopVelocity,
    AutonomousVelocity,
    HoldPosition,
    LeggedJointTargets,
    BellyFlopPerch,
}

/// One `/companion/command` message: a sent [`CompanionCommand`] with its velocity setpoint
/// flattened (null for modes without one, or for a non-finite value).
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct CompanionCommandRecord {
    pub seq: u32,
    pub producer_mcu_us: u64,
    pub source_age_us: u64,
    pub mode: CommandModeRecord,
    pub vx_m_s: Option<f32>,
    pub vy_m_s: Option<f32>,
    pub vz_m_s: Option<f32>,
    pub yaw_rate_rad_s: Option<f32>,
    pub clock_offset_us: Option<i64>,
}

impl CompanionCommandRecord {
    #[must_use]
    pub fn new(c: &CompanionCommand, clock_offset_us: Option<i64>) -> Self {
        let (mode, vel) = match c.mode {
            CompanionMode::Disarmed => (CommandModeRecord::Disarmed, None),
            CompanionMode::HoldPosition => (CommandModeRecord::HoldPosition, None),
            CompanionMode::LeggedJointTargets(_) => (CommandModeRecord::LeggedJointTargets, None),
            CompanionMode::BellyFlopPerch => (CommandModeRecord::BellyFlopPerch, None),
            CompanionMode::TeleopVelocity {
                vx_m_s,
                vy_m_s,
                vz_m_s,
                yaw_rate_rad_s,
            } => (
                CommandModeRecord::TeleopVelocity,
                Some([vx_m_s, vy_m_s, vz_m_s, yaw_rate_rad_s]),
            ),
            CompanionMode::AutonomousVelocity {
                vx_m_s,
                vy_m_s,
                vz_m_s,
                yaw_rate_rad_s,
            } => (
                CommandModeRecord::AutonomousVelocity,
                Some([vx_m_s, vy_m_s, vz_m_s, yaw_rate_rad_s]),
            ),
        };
        Self {
            seq: c.seq,
            producer_mcu_us: c.producer_mcu_us,
            source_age_us: c.source_age_us,
            mode,
            vx_m_s: vel.and_then(|v| finite(v[0])),
            vy_m_s: vel.and_then(|v| finite(v[1])),
            vz_m_s: vel.and_then(|v| finite(v[2])),
            yaw_rate_rad_s: vel.and_then(|v| finite(v[3])),
            clock_offset_us,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, JsonSchema)]
pub enum LinkStateRecord {
    Connecting,
    Syncing,
    Healthy,
    Stale,
}

impl From<LinkHealthState> for LinkStateRecord {
    fn from(s: LinkHealthState) -> Self {
        match s {
            LinkHealthState::Connecting => Self::Connecting,
            LinkHealthState::Syncing => Self::Syncing,
            LinkHealthState::Healthy => Self::Healthy,
            LinkHealthState::Stale => Self::Stale,
        }
    }
}

/// One `/trunk/health` message: a [`TrunkHealthSnapshot`]. `peer_build_id` is hex text because a
/// `u64` exceeds the integer range JavaScript readers decode exactly.
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct TrunkHealthRecord {
    pub state: LinkStateRecord,
    pub transport_closed: bool,
    pub clock_locked: bool,
    pub offset_us: Option<i64>,
    pub last_rtt_us: Option<u64>,
    pub valid_clock_samples: u32,
    pub rejected_clock_samples: u32,
    pub rx_frames_ok: u64,
    pub rx_telemetry_frames: u64,
    pub rx_pong_frames: u64,
    pub rx_hello_frames: u64,
    pub rx_decode_errors: u64,
    pub rx_schema_mismatches: u64,
    pub rx_wrong_direction: u64,
    pub unmatched_pongs: u64,
    pub tx_pings_sent: u64,
    pub tx_hellos_sent: u64,
    pub tx_commands_sent: u64,
    pub tx_write_timeouts: u64,
    pub last_rx_age_us: Option<u64>,
    pub peer_build_id: Option<String>,
    pub mcu_domain: Option<DomainRecord>,
    pub mcu_param_status: Option<ParamLoadStatusRecord>,
    pub mcu_crc_error_count: u32,
    pub mcu_schema_mismatch_count: u32,
    pub mcu_failsafe_count: u32,
    pub mcu_max_loop_dt_us: u16,
    pub mcu_imu_available: bool,
    pub mcu_imu_latest_ok: bool,
    pub mcu_imu_sample_age_us: Option<u64>,
    pub mcu_imu_fault_count: u32,
    pub power_available: bool,
    pub battery_voltage_mv: Option<u32>,
    pub battery_current_ma: Option<i32>,
}

impl From<&TrunkHealthSnapshot> for TrunkHealthRecord {
    fn from(h: &TrunkHealthSnapshot) -> Self {
        Self {
            state: h.state.into(),
            transport_closed: h.transport_closed,
            clock_locked: h.clock_locked,
            offset_us: h.offset_us,
            last_rtt_us: h.last_rtt_us,
            valid_clock_samples: h.valid_clock_samples,
            rejected_clock_samples: h.rejected_clock_samples,
            rx_frames_ok: h.rx_frames_ok,
            rx_telemetry_frames: h.rx_telemetry_frames,
            rx_pong_frames: h.rx_pong_frames,
            rx_hello_frames: h.rx_hello_frames,
            rx_decode_errors: h.rx_decode_errors,
            rx_schema_mismatches: h.rx_schema_mismatches,
            rx_wrong_direction: h.rx_wrong_direction,
            unmatched_pongs: h.unmatched_pongs,
            tx_pings_sent: h.tx_pings_sent,
            tx_hellos_sent: h.tx_hellos_sent,
            tx_commands_sent: h.tx_commands_sent,
            tx_write_timeouts: h.tx_write_timeouts,
            last_rx_age_us: h.last_rx_age_us,
            peer_build_id: h.peer_build_id.map(|id| format!("{id:016x}")),
            mcu_domain: if h.mcu_param_status == Some(ParamLoadStatus::Loaded) {
                h.mcu_domain.map(Into::into)
            } else {
                None
            },
            mcu_param_status: h.mcu_param_status.map(Into::into),
            mcu_crc_error_count: h.mcu_crc_error_count,
            mcu_schema_mismatch_count: h.mcu_schema_mismatch_count,
            mcu_failsafe_count: h.mcu_failsafe_count,
            mcu_max_loop_dt_us: h.mcu_max_loop_dt_us,
            mcu_imu_available: h.mcu_imu_available,
            mcu_imu_latest_ok: h.mcu_imu_latest_ok,
            mcu_imu_sample_age_us: h.mcu_imu_sample_age_us,
            mcu_imu_fault_count: h.mcu_imu_fault_count,
            power_available: h.power.is_available(),
            battery_voltage_mv: h.power.voltage_mv(),
            battery_current_ma: h.power.current_ma(),
        }
    }
}

/// One `/bbnav/recorder_drops` message: tap items the named consumer lost because it lagged.
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct RecorderDropsRecord {
    /// `"mcap"` or `"foxglove"`.
    pub consumer: String,
    pub dropped: u64,
    pub dropped_total: u64,
}

/// A channel the recorder and live server both advertise.
pub struct ChannelSpec {
    pub topic: &'static str,
    pub schema_name: &'static str,
    pub schema_json: Vec<u8>,
}

fn json_schema<T: JsonSchema>() -> Vec<u8> {
    serde_json::to_vec(&schemars::schema_for!(T)).expect("derived JSON Schema serializes")
}

/// One `/policy/observation` message: MJX-facing FLU observation components and fail-closed
/// rejection reason. Non-finite floats serialize as JSON `null`.
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct PolicyObservationRecord {
    pub tick_companion_us: u64,
    pub clock_offset_us: Option<i64>,
    pub mcu_telemetry_uptime_us: Option<u64>,
    pub joint_telemetry_uptime_us: Option<u64>,
    pub active_mask: u16,
    pub gravity_flu: Option<[Option<f32>; 3]>,
    pub body_rates_flu: Option<[Option<f32>; 3]>,
    pub twist_flu: Option<[Option<f32>; 3]>,
    pub q_delta_rad: Option<Vec<Option<f32>>>,
    pub dq_rad_s: Option<Vec<Option<f32>>>,
    pub prev_action: Option<Vec<Option<f32>>>,
    pub flat: Option<Vec<Option<f32>>>,
    pub reject_reason: Option<String>,
}

impl From<&PolicyObservationTap> for PolicyObservationRecord {
    fn from(obs: &PolicyObservationTap) -> Self {
        Self {
            tick_companion_us: obs.tick_companion_us,
            clock_offset_us: obs.clock_offset_us,
            mcu_telemetry_uptime_us: obs.mcu_telemetry_uptime_us,
            joint_telemetry_uptime_us: obs.joint_telemetry_uptime_us,
            active_mask: obs.active_mask,
            gravity_flu: obs.gravity_flu.map(|a| a.map(|v| v.and_then(finite))),
            body_rates_flu: obs.body_rates_flu.map(|a| a.map(|v| v.and_then(finite))),
            twist_flu: obs.twist_flu.map(|a| a.map(|v| v.and_then(finite))),
            q_delta_rad: obs
                .q_delta_rad
                .as_ref()
                .map(|v| v.iter().map(|&x| x.and_then(finite)).collect()),
            dq_rad_s: obs
                .dq_rad_s
                .as_ref()
                .map(|v| v.iter().map(|&x| x.and_then(finite)).collect()),
            prev_action: obs
                .prev_action
                .as_ref()
                .map(|v| v.iter().map(|&x| x.and_then(finite)).collect()),
            flat: obs
                .flat
                .as_ref()
                .map(|v| v.iter().map(|&x| x.and_then(finite)).collect()),
            reject_reason: obs.reject_reason.clone(),
        }
    }
}

/// One `/policy/action` message: raw/clamped actions, joint position targets, inference duration,
/// and applied/fail-closed status. Non-finite floats serialize as JSON `null`.
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct PolicyActionRecord {
    pub tick_companion_us: u64,
    pub clock_offset_us: Option<i64>,
    pub active_mask: u16,
    pub raw_action: Option<Vec<Option<f32>>>,
    pub clamped_action: Option<Vec<Option<f32>>>,
    pub q_target_rad: Option<[Option<f32>; MAX_JOINTS]>,
    pub inference_us: u32,
    pub applied: bool,
    pub reject_reason: Option<String>,
}

impl From<&PolicyActionTap> for PolicyActionRecord {
    fn from(act: &PolicyActionTap) -> Self {
        Self {
            tick_companion_us: act.tick_companion_us,
            clock_offset_us: act.clock_offset_us,
            active_mask: act.active_mask,
            raw_action: act
                .raw_action
                .as_ref()
                .map(|v| v.iter().map(|&x| x.and_then(finite)).collect()),
            clamped_action: act
                .clamped_action
                .as_ref()
                .map(|v| v.iter().map(|&x| x.and_then(finite)).collect()),
            q_target_rad: act.q_target_rad.map(|a| a.map(|v| v.and_then(finite))),
            inference_us: act.inference_us,
            applied: act.applied,
            reject_reason: act.reject_reason.clone(),
        }
    }
}

/// Scheduled `50 Hz` simulator ground-truth tap item emitted by `bbnav sitl`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimTruthPoseTap {
    /// Companion monotonic time (us since SITL `base`) when the sample was emitted.
    pub companion_us: u64,
    /// Simulated MCU tick time (us on this vehicle's MCU clock).
    pub mcu_us: u64,
    /// Constant MCU-to-base offset (`mcu_us - base_us`) for this simulated vehicle.
    pub mcu_offset_us: u64,
    pub sysid: u8,
    pub domain: VehicleDomain,
    pub armed: bool,
    pub active_authority: ControlAuthority,
    pub state: VehicleState,
    pub pose: Wgs84Pose,
}

/// One `/sim/truth_pose` message carrying full simulated rigid-body state, WGS84 pose, arming,
/// and active authority. Non-finite floats serialize as JSON `null`.
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct SimTruthPoseRecord {
    pub sysid: u8,
    pub domain: DomainRecord,
    pub mcu_us: u64,
    pub armed: bool,
    pub active_authority: AuthorityRecord,
    pub pos_ned_m: [Option<f32>; 3],
    pub vel_ned_m_s: [Option<f32>; 3],
    pub quat_wxyz: [Option<f32>; 4],
    pub body_rates_rad_s: [Option<f32>; 3],
    pub accel_body_m_s2: [Option<f32>; 3],
    pub actuators: [Option<f32>; ACTUATOR_CHANNELS],
    pub lat_deg_e7: i32,
    pub lon_deg_e7: i32,
    pub alt_mm: i32,
    pub relative_alt_mm: i32,
    pub hdg_cdeg: u16,
}

impl From<&SimTruthPoseTap> for SimTruthPoseRecord {
    fn from(tap: &SimTruthPoseTap) -> Self {
        Self {
            sysid: tap.sysid,
            domain: tap.domain.into(),
            mcu_us: tap.mcu_us,
            armed: tap.armed,
            active_authority: tap.active_authority.into(),
            pos_ned_m: tap.state.pos_ned_m.map(finite),
            vel_ned_m_s: tap.state.vel_ned_m_s.map(finite),
            quat_wxyz: tap.state.quat_wxyz.map(finite),
            body_rates_rad_s: tap.state.body_rates_rad_s.map(finite),
            accel_body_m_s2: tap.state.accel_body_m_s2.map(finite),
            actuators: tap.state.actuators.map(finite),
            lat_deg_e7: tap.pose.lat_deg_e7,
            lon_deg_e7: tap.pose.lon_deg_e7,
            alt_mm: tap.pose.alt_mm,
            relative_alt_mm: tap.pose.relative_alt_mm,
            hdg_cdeg: tap.pose.hdg_cdeg,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, JsonSchema)]
pub enum JointClockDomainRecord {
    Mcu,
    Companion,
}

impl From<JointClockDomain> for JointClockDomainRecord {
    fn from(d: JointClockDomain) -> Self {
        match d {
            JointClockDomain::Mcu => Self::Mcu,
            JointClockDomain::Companion => Self::Companion,
        }
    }
}

/// One `/joint/telemetry` message: true-joint kinematics, active-rail and optional per-servo
/// voltage (`mV`), per-servo temperatures (`°C`), fault masks, and optional supervisor phase /
/// FTDI latency metadata. Non-finite floats serialize as JSON `null`.
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct JointTelemetryRecord {
    pub tick_companion_us: u64,
    pub clock_offset_us: Option<i64>,
    pub uptime_us: u64,
    pub clock_domain: JointClockDomainRecord,
    pub active_mask: u16,
    pub pos_rad: [Option<f32>; MAX_JOINTS],
    pub vel_rad_s: [Option<f32>; MAX_JOINTS],
    pub trq_nm: [Option<f32>; MAX_JOINTS],
    pub vbus_mv: [u16; 2],
    pub servo_vbus_mv: Option<[u16; MAX_JOINTS]>,
    pub temp_c: [i8; MAX_JOINTS],
    pub fault: [u8; MAX_JOINTS],
    pub supervisor_phase: Option<String>,
    pub latency_timer_ms: Option<u8>,
}

impl From<&JointTelemetryTap> for JointTelemetryRecord {
    fn from(jt: &JointTelemetryTap) -> Self {
        Self {
            tick_companion_us: jt.tick_companion_us,
            clock_offset_us: jt.clock_offset_us,
            uptime_us: jt.uptime_us,
            clock_domain: jt.clock_domain.into(),
            active_mask: jt.active_mask,
            pos_rad: jt.pos_rad.map(|v| v.and_then(finite)),
            vel_rad_s: jt.vel_rad_s.map(|v| v.and_then(finite)),
            trq_nm: jt.trq_nm.map(|v| v.and_then(finite)),
            vbus_mv: jt.vbus_mv,
            servo_vbus_mv: jt.servo_vbus_mv,
            temp_c: jt.temp_c,
            fault: jt.fault,
            supervisor_phase: jt.supervisor_phase.clone(),
            latency_timer_ms: jt.latency_timer_ms,
        }
    }
}

/// Flattened active `BBPM` v2 parameter values inside [`ParamSnapshotRecord`]. Non-finite floats
/// serialize as JSON `null`.
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct ParamSnapshotValuesRecord {
    pub gyro_bias_rad_s: [Option<f32>; 3],
    pub accel_bias_m_s2: [Option<f32>; 3],
    pub accel_scale: [Option<f32>; 3],
    pub imu_rotation: u8,
    pub vehicle_domain: u8,
    pub actuator_pwm_hz: u16,
    pub rc_receiver_mode: u8,
    pub rc_policy: u8,
    pub trunk_baud: u8,
    pub gains: [Option<f32>; 20],
}

impl From<&ParamSnapshotValues> for ParamSnapshotValuesRecord {
    fn from(v: &ParamSnapshotValues) -> Self {
        Self {
            gyro_bias_rad_s: v.gyro_bias_rad_s.map(finite),
            accel_bias_m_s2: v.accel_bias_m_s2.map(finite),
            accel_scale: v.accel_scale.map(finite),
            imu_rotation: v.imu_rotation,
            vehicle_domain: v.vehicle_domain,
            actuator_pwm_hz: v.actuator_pwm_hz,
            rc_receiver_mode: v.rc_receiver_mode,
            rc_policy: v.rc_policy,
            trunk_baud: v.trunk_baud,
            gains: v.gains.map(finite),
        }
    }
}

/// One `/mcu/param_snapshot` message: session-validated Wire v8 [`ParamSnapshot`].
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct ParamSnapshotRecord {
    pub session_nonce: u32,
    pub param_status: ParamLoadStatusRecord,
    pub generation: u32,
    pub values: Option<ParamSnapshotValuesRecord>,
    pub clock_offset_us: Option<i64>,
}

impl ParamSnapshotRecord {
    #[must_use]
    pub fn new(snap: &ParamSnapshot, clock_offset_us: Option<i64>) -> Self {
        Self {
            session_nonce: snap.session_nonce,
            param_status: snap.param_status.into(),
            generation: snap.generation,
            values: snap.values.as_ref().map(ParamSnapshotValuesRecord::from),
            clock_offset_us,
        }
    }
}

/// The eight trunk recorded channels in a fixed order; [`EncodedMessage::channel`] indexes it.
#[must_use]
pub fn channel_specs() -> [ChannelSpec; TRUNK_CHANNEL_COUNT] {
    [
        ChannelSpec {
            topic: TOPIC_TELEMETRY,
            schema_name: "bbnav.McuTelemetryRecord",
            schema_json: json_schema::<McuTelemetryRecord>(),
        },
        ChannelSpec {
            topic: TOPIC_COMMAND,
            schema_name: "bbnav.CompanionCommandRecord",
            schema_json: json_schema::<CompanionCommandRecord>(),
        },
        ChannelSpec {
            topic: TOPIC_HEALTH,
            schema_name: "bbnav.TrunkHealthRecord",
            schema_json: json_schema::<TrunkHealthRecord>(),
        },
        ChannelSpec {
            topic: TOPIC_DROPS,
            schema_name: "bbnav.RecorderDropsRecord",
            schema_json: json_schema::<RecorderDropsRecord>(),
        },
        ChannelSpec {
            topic: TOPIC_POLICY_OBSERVATION,
            schema_name: "bbnav.PolicyObservationRecord",
            schema_json: json_schema::<PolicyObservationRecord>(),
        },
        ChannelSpec {
            topic: TOPIC_POLICY_ACTION,
            schema_name: "bbnav.PolicyActionRecord",
            schema_json: json_schema::<PolicyActionRecord>(),
        },
        ChannelSpec {
            topic: TOPIC_JOINT_TELEMETRY,
            schema_name: "bbnav.JointTelemetryRecord",
            schema_json: json_schema::<JointTelemetryRecord>(),
        },
        ChannelSpec {
            topic: TOPIC_PARAM_SNAPSHOT,
            schema_name: "bbnav.ParamSnapshotRecord",
            schema_json: json_schema::<ParamSnapshotRecord>(),
        },
    ]
}

/// Channel schema specification for SITL `/sim/truth_pose`.
#[must_use]
pub fn truth_pose_channel_spec() -> ChannelSpec {
    ChannelSpec {
        topic: TOPIC_TRUTH_POSE,
        schema_name: "bbnav.SimTruthPoseRecord",
        schema_json: json_schema::<SimTruthPoseRecord>(),
    }
}

const CH_TELEMETRY: usize = 0;
const CH_COMMAND: usize = 1;
const CH_HEALTH: usize = 2;
const CH_DROPS: usize = 3;
const CH_POLICY_OBSERVATION: usize = 4;
const CH_POLICY_ACTION: usize = 5;
const CH_JOINT_TELEMETRY: usize = 6;
const CH_PARAM_SNAPSHOT: usize = 7;
const TRUNK_CHANNEL_COUNT: usize = 8;
const CH_TRUTH_POSE: usize = 8;
const SITL_CHANNEL_COUNT: usize = 9;

/// A tap item serialized for one channel.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EncodedMessage {
    /// Index into [`channel_specs`] (or `7` for [`truth_pose_channel_spec`]).
    pub channel: usize,
    pub log_time_ns: u64,
    pub publish_time_ns: u64,
    pub data: Vec<u8>,
}

/// Maps an MCU timestamp onto the companion clock in ns (`companion = mcu - offset`), or returns
/// `fallback_ns` when the clock was unlocked or the mapping falls before the companion epoch.
#[must_use]
pub fn mcu_us_to_companion_ns(mcu_us: u64, clock_offset_us: Option<i64>, fallback_ns: u64) -> u64 {
    let Some(offset) = clock_offset_us else {
        return fallback_ns;
    };
    let companion_us = i128::from(mcu_us) - i128::from(offset);
    u64::try_from(companion_us)
        .ok()
        .and_then(|us| us.checked_mul(1_000))
        .unwrap_or(fallback_ns)
}

/// Maps a simulated vehicle's MCU tick timestamp onto the shared SITL monotonic clock in ns
/// (`(mcu_us - mcu_offset_us) * 1_000`), falling back to `fallback_ns` on underflow or overflow.
#[must_use]
pub fn sim_mcu_us_to_base_ns(mcu_us: u64, mcu_offset_us: u64, fallback_ns: u64) -> u64 {
    mcu_us
        .checked_sub(mcu_offset_us)
        .and_then(|us| us.checked_mul(1_000))
        .unwrap_or(fallback_ns)
}

/// Shifts a trunk-local encoded message onto the shared SITL `base` monotonic clock by adding
/// `trunk_boot_offset_us` (microseconds between SITL `base` and trunk boot).
#[must_use]
pub fn shift_encoded_time(mut msg: EncodedMessage, trunk_boot_offset_us: u64) -> EncodedMessage {
    let delta_ns = us_to_ns(trunk_boot_offset_us);
    msg.log_time_ns = msg.log_time_ns.saturating_add(delta_ns);
    msg.publish_time_ns = msg.publish_time_ns.saturating_add(delta_ns);
    msg
}

fn us_to_ns(us: u64) -> u64 {
    us.saturating_mul(1_000)
}

fn to_json<T: Serialize>(record: &T) -> Vec<u8> {
    serde_json::to_vec(record).expect("record types serialize to JSON")
}

/// Serializes one SITL ground-truth sample for `/sim/truth_pose`.
#[must_use]
pub fn encode_truth_pose(tap: &SimTruthPoseTap) -> EncodedMessage {
    let log_time_ns = us_to_ns(tap.companion_us);
    EncodedMessage {
        channel: CH_TRUTH_POSE,
        log_time_ns,
        publish_time_ns: sim_mcu_us_to_base_ns(tap.mcu_us, tap.mcu_offset_us, log_time_ns),
        data: to_json(&SimTruthPoseRecord::from(tap)),
    }
}

/// Serializes one tap item for its channel.
#[must_use]
pub fn encode_tap_event(event: &TrunkTapEvent) -> EncodedMessage {
    match event {
        TrunkTapEvent::Telemetry {
            rx_companion_us,
            clock_offset_us,
            telemetry,
        } => {
            let log_time_ns = us_to_ns(*rx_companion_us);
            EncodedMessage {
                channel: CH_TELEMETRY,
                log_time_ns,
                publish_time_ns: mcu_us_to_companion_ns(
                    telemetry.uptime_us,
                    *clock_offset_us,
                    log_time_ns,
                ),
                data: to_json(&McuTelemetryRecord::new(telemetry, *clock_offset_us)),
            }
        }
        TrunkTapEvent::CommandSent {
            tx_companion_us,
            clock_offset_us,
            command,
        } => {
            let log_time_ns = us_to_ns(*tx_companion_us);
            EncodedMessage {
                channel: CH_COMMAND,
                log_time_ns,
                publish_time_ns: mcu_us_to_companion_ns(
                    command.producer_mcu_us,
                    *clock_offset_us,
                    log_time_ns,
                ),
                data: to_json(&CompanionCommandRecord::new(command, *clock_offset_us)),
            }
        }
        TrunkTapEvent::Health {
            companion_us,
            health,
        } => {
            let log_time_ns = us_to_ns(*companion_us);
            EncodedMessage {
                channel: CH_HEALTH,
                log_time_ns,
                publish_time_ns: log_time_ns,
                data: to_json(&TrunkHealthRecord::from(health)),
            }
        }
        TrunkTapEvent::PolicyObservation(obs) => {
            let log_time_ns = us_to_ns(obs.tick_companion_us);
            EncodedMessage {
                channel: CH_POLICY_OBSERVATION,
                log_time_ns,
                publish_time_ns: log_time_ns,
                data: to_json(&PolicyObservationRecord::from(obs.as_ref())),
            }
        }
        TrunkTapEvent::PolicyAction(act) => {
            let log_time_ns = us_to_ns(act.tick_companion_us);
            EncodedMessage {
                channel: CH_POLICY_ACTION,
                log_time_ns,
                publish_time_ns: log_time_ns,
                data: to_json(&PolicyActionRecord::from(act.as_ref())),
            }
        }
        TrunkTapEvent::JointTelemetry(jt) => {
            let log_time_ns = us_to_ns(jt.tick_companion_us);
            let publish_time_ns = match jt.clock_domain {
                JointClockDomain::Mcu => {
                    mcu_us_to_companion_ns(jt.uptime_us, jt.clock_offset_us, log_time_ns)
                }
                JointClockDomain::Companion => us_to_ns(jt.uptime_us),
            };
            EncodedMessage {
                channel: CH_JOINT_TELEMETRY,
                log_time_ns,
                publish_time_ns,
                data: to_json(&JointTelemetryRecord::from(jt.as_ref())),
            }
        }
        TrunkTapEvent::ParamSnapshot {
            rx_companion_us,
            clock_offset_us,
            snapshot,
        } => {
            let log_time_ns = us_to_ns(*rx_companion_us);
            EncodedMessage {
                channel: CH_PARAM_SNAPSHOT,
                log_time_ns,
                publish_time_ns: log_time_ns,
                data: to_json(&ParamSnapshotRecord::new(snapshot, *clock_offset_us)),
            }
        }
    }
}

fn encode_drops(
    consumer: &str,
    log_time_ns: u64,
    dropped: u64,
    dropped_total: u64,
) -> EncodedMessage {
    EncodedMessage {
        channel: CH_DROPS,
        log_time_ns,
        publish_time_ns: log_time_ns,
        data: to_json(&RecorderDropsRecord {
            consumer: consumer.to_string(),
            dropped,
            dropped_total,
        }),
    }
}

/// What a finished recording held.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RecorderSummary {
    pub messages: u64,
    pub dropped: u64,
}

/// Per-vehicle sink accounting with generated drop reports separated from source data events.
/// After draining, `source_events_produced_during_subscription == data_messages + dropped`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct VehicleSinkSummary {
    pub sysid: u8,
    /// Data events written or forwarded, excluding generated `/bbnav/recorder_drops` reports.
    pub data_messages: u64,
    /// Generated `/bbnav/recorder_drops` messages written or forwarded.
    pub drop_reports: u64,
    /// Sum of `RecvError::Lagged(n)` loss increments attributed to this vehicle on this sink.
    pub dropped: u64,
}

/// Detailed multi-vehicle sink summary pairing the aggregate [`RecorderSummary`] with exact
/// per-vehicle accounting.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct MultiSinkSummary {
    pub total: RecorderSummary,
    pub vehicles: Vec<VehicleSinkSummary>,
}

/// One vehicle's independent per-sink broadcast subscriptions (no intermediate queue).
pub struct VehicleTapSubscription {
    pub sysid: u8,
    /// Microseconds between SITL `base` and this vehicle's trunk boot instant.
    pub trunk_boot_offset_us: u64,
    pub trunk_rx: broadcast::Receiver<TrunkTapEvent>,
    pub truth_rx: broadcast::Receiver<SimTruthPoseTap>,
}

struct VehicleRecorderState {
    sysid: u8,
    topic_prefix: String,
    metadata_name: String,
    channel_ids: [u16; SITL_CHANNEL_COUNT],
    has_truth_channel: bool,
    last_log_time_ns: u64,
    last_channel_log_time_ns: [u64; SITL_CHANNEL_COUNT],
    data_messages: u64,
    drop_reports: u64,
    dropped: u64,
    domain: Option<VehicleDomain>,
    peer_build_id: Option<u64>,
}

impl VehicleRecorderState {
    fn summary(&self) -> VehicleSinkSummary {
        VehicleSinkSummary {
            sysid: self.sysid,
            data_messages: self.data_messages,
            drop_reports: self.drop_reports,
            dropped: self.dropped,
        }
    }
}

/// Writes tap items to an `.mcap` stream for either a single `bbnav trunk` vehicle (unprefixed
/// topics, `"vehicle"` metadata) or multi-vehicle `bbnav sitl` (`/sysid/<n>/...` topics, shared
/// schemas, `"vehicle:<sysid>"` metadata). File I/O is blocking: run on a dedicated OS thread.
pub struct McapRecorder<W: Write + Seek> {
    writer: Writer<W>,
    sequence: u32,
    summary: RecorderSummary,
    vehicles: Vec<VehicleRecorderState>,
}

impl<W: Write + Seek> McapRecorder<W> {
    fn create_writer(
        w: W,
        wall_clock_unix_ns: u64,
        start_us: u64,
        log_time_desc: &str,
        publish_time_desc: &str,
    ) -> Result<Writer<W>, McapError> {
        let mut writer = WriteOptions::new()
            .compression(Some(mcap::Compression::Zstd))
            // Small chunks bound what an abrupt stop loses and how long a disk fault stays
            // unnoticed: about 0.5 s of 250 Hz telemetry plus health per chunk.
            .chunk_size(Some(RECORDER_CHUNK_BYTES))
            .profile("")
            .library(concat!("bbnav/", env!("CARGO_PKG_VERSION")))
            .create(w)?;
        writer.write_metadata(&mcap::records::Metadata {
            name: "clock".to_string(),
            metadata: BTreeMap::from([
                (
                    "wall_clock_unix_ns".to_string(),
                    wall_clock_unix_ns.to_string(),
                ),
                (
                    "companion_monotonic_ns".to_string(),
                    us_to_ns(start_us).to_string(),
                ),
                ("log_time".to_string(), log_time_desc.to_string()),
                ("publish_time".to_string(), publish_time_desc.to_string()),
            ]),
        })?;
        Ok(writer)
    }

    fn register_vehicle_channels(
        writer: &mut Writer<W>,
        schema_ids: &[u16],
        topic_prefix: &str,
        include_truth_pose: bool,
    ) -> Result<[u16; SITL_CHANNEL_COUNT], McapError> {
        let mut channel_ids = [0u16; SITL_CHANNEL_COUNT];
        for (idx, spec) in channel_specs().iter().enumerate() {
            let topic = prefixed_topic(topic_prefix, spec.topic);
            channel_ids[idx] =
                writer.add_channel(schema_ids[idx], &topic, "json", &BTreeMap::new())?;
        }
        if include_truth_pose {
            let topic = prefixed_topic(topic_prefix, TOPIC_TRUTH_POSE);
            channel_ids[CH_TRUTH_POSE] =
                writer.add_channel(schema_ids[CH_TRUTH_POSE], &topic, "json", &BTreeMap::new())?;
        }
        Ok(channel_ids)
    }

    fn add_shared_schemas(
        writer: &mut Writer<W>,
        include_truth_pose: bool,
    ) -> Result<Vec<u16>, McapError> {
        let mut schema_ids = Vec::with_capacity(SITL_CHANNEL_COUNT);
        for spec in channel_specs() {
            schema_ids.push(writer.add_schema(
                spec.schema_name,
                "jsonschema",
                &spec.schema_json,
            )?);
        }
        if include_truth_pose {
            let truth = truth_pose_channel_spec();
            schema_ids.push(writer.add_schema(
                truth.schema_name,
                "jsonschema",
                &truth.schema_json,
            )?);
        }
        Ok(schema_ids)
    }

    /// Starts a single-vehicle `bbnav trunk` recording and writes the `clock` metadata record
    /// pairing `wall_clock_unix_ns` with `start_companion_us` on the trunk's monotonic clock.
    ///
    /// # Errors
    /// Returns the underlying [`McapError`] if the header, schemas, channels or metadata cannot
    /// be written.
    pub fn new(
        w: W,
        sysid: u8,
        wall_clock_unix_ns: u64,
        start_companion_us: u64,
    ) -> Result<Self, McapError> {
        let mut writer = Self::create_writer(
            w,
            wall_clock_unix_ns,
            start_companion_us,
            "companion monotonic ns since trunk start",
            "MCU time mapped onto the companion clock by the ClockSync offset when locked, else log_time",
        )?;
        let schema_ids = Self::add_shared_schemas(&mut writer, false)?;
        let channel_ids = Self::register_vehicle_channels(&mut writer, &schema_ids, "", false)?;
        let start_ns = us_to_ns(start_companion_us);
        Ok(Self {
            writer,
            sequence: 0,
            summary: RecorderSummary::default(),
            vehicles: vec![VehicleRecorderState {
                sysid,
                topic_prefix: String::new(),
                metadata_name: "vehicle".to_string(),
                channel_ids,
                has_truth_channel: false,
                last_log_time_ns: start_ns,
                last_channel_log_time_ns: [0; SITL_CHANNEL_COUNT],
                data_messages: 0,
                drop_reports: 0,
                dropped: 0,
                domain: None,
                peer_build_id: None,
            }],
        })
    }

    /// Starts a multi-vehicle `bbnav sitl` recording sharing one set of `jsonschema` schemas
    /// across uniform `/sysid/<n>/...` channels and one shared SITL monotonic `base` clock.
    ///
    /// # Errors
    /// Returns [`McapError`] if `sysids` contains duplicate vehicle IDs or if the header,
    /// schemas, channels or metadata cannot be written.
    pub fn new_sitl(
        w: W,
        sysids: &[u8],
        wall_clock_unix_ns: u64,
        start_base_us: u64,
    ) -> Result<Self, McapError> {
        ensure_unique_sysids(sysids).map_err(invalid_input_mcap)?;
        let mut writer = Self::create_writer(
            w,
            wall_clock_unix_ns,
            start_base_us,
            "companion monotonic ns since SITL start",
            "MCU or simulated tick time mapped onto the shared SITL monotonic clock when locked/known, else log_time",
        )?;
        let schema_ids = Self::add_shared_schemas(&mut writer, true)?;
        let start_ns = us_to_ns(start_base_us);
        let mut vehicles = Vec::with_capacity(sysids.len());
        for &sysid in sysids {
            let prefix = sitl_topic_prefix(sysid);
            let channel_ids =
                Self::register_vehicle_channels(&mut writer, &schema_ids, &prefix, true)?;
            vehicles.push(VehicleRecorderState {
                sysid,
                topic_prefix: prefix,
                metadata_name: format!("vehicle:{sysid}"),
                channel_ids,
                has_truth_channel: true,
                last_log_time_ns: start_ns,
                last_channel_log_time_ns: [0; SITL_CHANNEL_COUNT],
                data_messages: 0,
                drop_reports: 0,
                dropped: 0,
                domain: None,
                peer_build_id: None,
            });
        }
        Ok(Self {
            writer,
            sequence: 0,
            summary: RecorderSummary::default(),
            vehicles,
        })
    }

    fn write_encoded_for(
        &mut self,
        vehicle_idx: usize,
        msg: &EncodedMessage,
        is_drop_report: bool,
    ) -> Result<(), McapError> {
        let Some(v) = self.vehicles.get_mut(vehicle_idx) else {
            return Err(invalid_input_mcap(format!(
                "recorder vehicle slot {vehicle_idx} out of range (len {})",
                self.vehicles.len()
            )));
        };
        if msg.channel >= CH_TRUTH_POSE && !v.has_truth_channel {
            return Err(invalid_input_mcap(format!(
                "recorder vehicle slot {vehicle_idx} (sysid {}) has no /sim/truth_pose channel",
                v.sysid
            )));
        }
        let log_time_ns = msg.log_time_ns.max(v.last_channel_log_time_ns[msg.channel]);
        self.sequence = self.sequence.wrapping_add(1);
        self.writer.write_to_known_channel(
            &MessageHeader {
                channel_id: v.channel_ids[msg.channel],
                sequence: self.sequence,
                log_time: log_time_ns,
                publish_time: msg.publish_time_ns,
            },
            &msg.data,
        )?;
        self.summary.messages += 1;
        if is_drop_report {
            v.drop_reports += 1;
        } else {
            v.data_messages += 1;
        }
        v.last_channel_log_time_ns[msg.channel] = log_time_ns;
        v.last_log_time_ns = v.last_log_time_ns.max(log_time_ns);
        Ok(())
    }

    /// Records one tap item for the single-vehicle recorder (`vehicle_idx = 0`).
    ///
    /// # Errors
    /// Returns the underlying [`McapError`] on a write failure.
    pub fn record(&mut self, event: &TrunkTapEvent) -> Result<(), McapError> {
        self.record_for(0, 0, event)
    }

    /// Records one trunk tap item for `vehicle_idx`, shifting timestamps onto the shared SITL
    /// `base` clock by `trunk_boot_offset_us`.
    ///
    /// # Errors
    /// Returns [`McapError`] if `vehicle_idx` is out of range or on a write failure.
    pub fn record_for(
        &mut self,
        vehicle_idx: usize,
        trunk_boot_offset_us: u64,
        event: &TrunkTapEvent,
    ) -> Result<(), McapError> {
        let Some(v) = self.vehicles.get_mut(vehicle_idx) else {
            return Err(invalid_input_mcap(format!(
                "recorder vehicle slot {vehicle_idx} out of range (len {})",
                self.vehicles.len()
            )));
        };
        match event {
            TrunkTapEvent::Telemetry { telemetry, .. } => {
                if telemetry.param_status == ParamLoadStatus::Loaded
                    && let Some(domain) = telemetry.domain
                {
                    v.domain.get_or_insert(domain);
                }
            }
            TrunkTapEvent::Health { health, .. } => {
                if let Some(id) = health.peer_build_id {
                    v.peer_build_id.get_or_insert(id);
                }
            }
            TrunkTapEvent::CommandSent { .. }
            | TrunkTapEvent::PolicyObservation(_)
            | TrunkTapEvent::PolicyAction(_)
            | TrunkTapEvent::JointTelemetry(_)
            | TrunkTapEvent::ParamSnapshot { .. } => {}
        }
        let msg = shift_encoded_time(encode_tap_event(event), trunk_boot_offset_us);
        self.write_encoded_for(vehicle_idx, &msg, false)
    }

    /// Records one scheduled `/sim/truth_pose` sample for `vehicle_idx`.
    ///
    /// # Errors
    /// Returns [`McapError`] if `vehicle_idx` is out of range, the slot has no `/sim/truth_pose`
    /// channel, `tap.sysid` does not match the slot's `sysid`, or on a write failure.
    pub fn record_truth_for(
        &mut self,
        vehicle_idx: usize,
        tap: &SimTruthPoseTap,
    ) -> Result<(), McapError> {
        let Some(v) = self.vehicles.get_mut(vehicle_idx) else {
            return Err(invalid_input_mcap(format!(
                "recorder vehicle slot {vehicle_idx} out of range (len {})",
                self.vehicles.len()
            )));
        };
        if !v.has_truth_channel {
            return Err(invalid_input_mcap(format!(
                "recorder vehicle slot {vehicle_idx} (sysid {}) has no /sim/truth_pose channel",
                v.sysid
            )));
        }
        if tap.sysid != v.sysid {
            return Err(invalid_input_mcap(format!(
                "truth pose sysid {} does not match recorder slot sysid {}",
                tap.sysid, v.sysid
            )));
        }
        v.domain.get_or_insert(tap.domain);
        let msg = encode_truth_pose(tap);
        self.write_encoded_for(vehicle_idx, &msg, false)
    }

    /// Records that this single-vehicle recorder lost `dropped` tap items, stamped at the latest
    /// `log_time` seen so the drops channel stays monotonic.
    ///
    /// # Errors
    /// Returns the underlying [`McapError`] on a write failure.
    pub fn record_dropped(&mut self, dropped: u64) -> Result<(), McapError> {
        self.record_dropped_for(0, dropped)
    }

    /// Records that this recorder lost `dropped` source items on `vehicle_idx`, stamped at that
    /// vehicle's latest `log_time` seen so its drops channel stays monotonic.
    ///
    /// # Errors
    /// Returns [`McapError`] if `vehicle_idx` is out of range or on a write failure.
    pub fn record_dropped_for(
        &mut self,
        vehicle_idx: usize,
        dropped: u64,
    ) -> Result<(), McapError> {
        let Some(v) = self.vehicles.get_mut(vehicle_idx) else {
            return Err(invalid_input_mcap(format!(
                "recorder vehicle slot {vehicle_idx} out of range (len {})",
                self.vehicles.len()
            )));
        };
        v.dropped += dropped;
        let (log_time_ns, dropped_total) = (v.last_log_time_ns, v.dropped);
        self.summary.dropped += dropped;
        let msg = encode_drops("mcap", log_time_ns, dropped, dropped_total);
        self.write_encoded_for(vehicle_idx, &msg, true)
    }

    /// Writes per-vehicle metadata records (`"vehicle"` or `"vehicle:<sysid>"`), the MCAP summary
    /// and footer, and returns both aggregate and per-vehicle accounting.
    ///
    /// # Errors
    /// Returns the underlying [`McapError`] if metadata or the summary cannot be written.
    pub fn finish_detailed(mut self) -> Result<(W, MultiSinkSummary), McapError> {
        let mut vehicle_summaries = Vec::with_capacity(self.vehicles.len());
        for v in &self.vehicles {
            let mut metadata = BTreeMap::from([
                ("sysid".to_string(), v.sysid.to_string()),
                (
                    "wire_schema_hash".to_string(),
                    format!("{WIRE_SCHEMA_HASH:08x}"),
                ),
                (
                    "bbnav_version".to_string(),
                    env!("CARGO_PKG_VERSION").to_string(),
                ),
            ]);
            if !v.topic_prefix.is_empty() {
                metadata.insert("topic_prefix".to_string(), v.topic_prefix.clone());
            }
            if let Some(domain) = v.domain {
                metadata.insert("domain".to_string(), format!("{domain:?}"));
            }
            if let Some(id) = v.peer_build_id {
                metadata.insert("peer_build_id".to_string(), format!("{id:016x}"));
            }
            self.writer.write_metadata(&mcap::records::Metadata {
                name: v.metadata_name.clone(),
                metadata,
            })?;
            vehicle_summaries.push(v.summary());
        }
        self.writer.finish()?;
        Ok((
            self.writer.into_inner(),
            MultiSinkSummary {
                total: self.summary,
                vehicles: vehicle_summaries,
            },
        ))
    }

    /// Writes the `vehicle` metadata record and the MCAP summary and footer.
    ///
    /// # Errors
    /// Returns the underlying [`McapError`] if metadata or the summary cannot be written.
    pub fn finish(self) -> Result<(W, RecorderSummary), McapError> {
        self.finish_detailed().map(|(w, s)| (w, s.total))
    }
}

/// Drains `rx` into `recorder` until every tap sender is dropped, then finishes the file. A
/// `Lagged(n)` gap is written to `/bbnav/recorder_drops`. Blocking: call from
/// `tokio::task::spawn_blocking` or a plain thread.
///
/// # Errors
/// Returns the first [`McapError`]; the trunk is unaffected because the tap never waits on it.
pub fn run_mcap_recorder<W: Write + Seek>(
    mut rx: broadcast::Receiver<TrunkTapEvent>,
    mut recorder: McapRecorder<W>,
) -> Result<(W, RecorderSummary), McapError> {
    loop {
        match rx.blocking_recv() {
            Ok(event) => recorder.record(&event)?,
            Err(RecvError::Lagged(n)) => recorder.record_dropped(n)?,
            Err(RecvError::Closed) => return recorder.finish(),
        }
    }
}

trait MultiVehicleSink: 'static {
    fn on_trunk(&mut self, vehicle_idx: usize, offset_us: u64, ev: &TrunkTapEvent) -> bool;
    fn on_truth(&mut self, vehicle_idx: usize, tap: &SimTruthPoseTap) -> bool;
    fn on_lag(&mut self, vehicle_idx: usize, dropped: u64) -> bool;
}

struct AbortOnPanicGuard<S> {
    state: Rc<RefCell<(S, bool)>>,
    abort: Rc<Notify>,
    armed: bool,
}

impl<S> Drop for AbortOnPanicGuard<S> {
    fn drop(&mut self) {
        if self.armed {
            if let Ok(mut guard) = self.state.try_borrow_mut() {
                guard.1 = true;
            }
            self.abort.notify_waiters();
        }
    }
}

/// Directly drains every vehicle's trunk and truth `broadcast::Receiver`s on the current OS
/// thread with zero intermediate ring buffer, routing each subscription to its validated
/// `slot_idx`. Blocking inside any callback stalls only this thread, letting each source
/// `broadcast` overflow independently and report exact `RecvError::Lagged(n)` counts attributed
/// to its `(slot_idx, sink)`. Any panic inside a local drain task wakes sibling tasks and is
/// propagated to the caller rather than swallowed.
fn drain_vehicle_subscriptions<S: MultiVehicleSink>(
    slot_subscriptions: Vec<(usize, VehicleTapSubscription)>,
    sink: S,
) -> S {
    let rt = tokio::runtime::Builder::new_current_thread()
        .build()
        .expect("current-thread sink runtime");
    let state = Rc::new(RefCell::new((sink, false)));
    let abort = Rc::new(Notify::new());
    let local = tokio::task::LocalSet::new();
    let mut handles = Vec::with_capacity(slot_subscriptions.len() * 2);

    for (slot_idx, sub) in slot_subscriptions {
        let mut trunk_rx = sub.trunk_rx;
        let offset = sub.trunk_boot_offset_us;
        let trunk_state = Rc::clone(&state);
        let trunk_abort = Rc::clone(&abort);
        handles.push(local.spawn_local(async move {
            let mut panic_guard = AbortOnPanicGuard {
                state: Rc::clone(&trunk_state),
                abort: Rc::clone(&trunk_abort),
                armed: true,
            };
            loop {
                if trunk_state.borrow().1 {
                    break;
                }
                let item = tokio::select! {
                    biased;
                    () = trunk_abort.notified() => break,
                    res = trunk_rx.recv() => res,
                };
                let keep_going = {
                    let mut s = trunk_state.borrow_mut();
                    if s.1 {
                        false
                    } else {
                        let ok = match item {
                            Ok(ev) => s.0.on_trunk(slot_idx, offset, &ev),
                            Err(RecvError::Lagged(n)) => s.0.on_lag(slot_idx, n),
                            Err(RecvError::Closed) => break,
                        };
                        if !ok {
                            s.1 = true;
                        }
                        ok
                    }
                };
                if !keep_going {
                    trunk_abort.notify_waiters();
                    break;
                }
            }
            panic_guard.armed = false;
        }));

        let mut truth_rx = sub.truth_rx;
        let truth_state = Rc::clone(&state);
        let truth_abort = Rc::clone(&abort);
        handles.push(local.spawn_local(async move {
            let mut panic_guard = AbortOnPanicGuard {
                state: Rc::clone(&truth_state),
                abort: Rc::clone(&truth_abort),
                armed: true,
            };
            loop {
                if truth_state.borrow().1 {
                    break;
                }
                let item = tokio::select! {
                    biased;
                    () = truth_abort.notified() => break,
                    res = truth_rx.recv() => res,
                };
                let keep_going = {
                    let mut s = truth_state.borrow_mut();
                    if s.1 {
                        false
                    } else {
                        let ok = match item {
                            Ok(tap) => s.0.on_truth(slot_idx, &tap),
                            Err(RecvError::Lagged(n)) => s.0.on_lag(slot_idx, n),
                            Err(RecvError::Closed) => break,
                        };
                        if !ok {
                            s.1 = true;
                        }
                        ok
                    }
                };
                if !keep_going {
                    truth_abort.notify_waiters();
                    break;
                }
            }
            panic_guard.armed = false;
        }));
    }

    rt.block_on(local.run_until(async move {
        for handle in handles {
            if let Err(err) = handle.await {
                if err.is_panic() {
                    std::panic::resume_unwind(err.into_panic());
                }
                panic!("SITL sink drain task cancelled unexpectedly: {err}");
            }
        }
    }));
    Rc::try_unwrap(state)
        .ok()
        .expect("all local drain tasks completed")
        .into_inner()
        .0
}

/// Validates a strict 1-to-1 bijection between `subscriptions` and `recorder`'s SITL vehicle
/// slots by `sysid`, rejecting cardinality mismatches, duplicate `sysid`s, unknown `sysid`s, or
/// non-SITL recorders before any message is drained or written.
fn resolve_mcap_subscriptions<W: Write + Seek>(
    recorder: &McapRecorder<W>,
    subscriptions: Vec<VehicleTapSubscription>,
) -> Result<Vec<(usize, VehicleTapSubscription)>, McapError> {
    if subscriptions.len() != recorder.vehicles.len() {
        return Err(invalid_input_mcap(format!(
            "subscription count {} does not match recorder vehicle count {}",
            subscriptions.len(),
            recorder.vehicles.len()
        )));
    }
    let mut sysid_to_slot = BTreeMap::new();
    for (slot_idx, v) in recorder.vehicles.iter().enumerate() {
        if !v.has_truth_channel {
            return Err(invalid_input_mcap(format!(
                "recorder slot {slot_idx} (sysid {}) was not initialized for SITL recording",
                v.sysid
            )));
        }
        if sysid_to_slot.insert(v.sysid, slot_idx).is_some() {
            return Err(invalid_input_mcap(format!(
                "duplicate recorder sysid {}",
                v.sysid
            )));
        }
    }
    let mut seen = BTreeSet::new();
    let mut resolved = Vec::with_capacity(subscriptions.len());
    for sub in subscriptions {
        if !seen.insert(sub.sysid) {
            return Err(invalid_input_mcap(format!(
                "duplicate subscription sysid {}",
                sub.sysid
            )));
        }
        let Some(&slot_idx) = sysid_to_slot.get(&sub.sysid) else {
            return Err(invalid_input_mcap(format!(
                "subscription sysid {} has no matching recorder slot",
                sub.sysid
            )));
        };
        resolved.push((slot_idx, sub));
    }
    Ok(resolved)
}

struct McapSink<W: Write + Seek> {
    recorder: McapRecorder<W>,
    error: Option<McapError>,
}

impl<W: Write + Seek + 'static> MultiVehicleSink for McapSink<W> {
    fn on_trunk(&mut self, vehicle_idx: usize, offset_us: u64, ev: &TrunkTapEvent) -> bool {
        match self.recorder.record_for(vehicle_idx, offset_us, ev) {
            Ok(()) => true,
            Err(err) => {
                self.error = Some(err);
                false
            }
        }
    }

    fn on_truth(&mut self, vehicle_idx: usize, tap: &SimTruthPoseTap) -> bool {
        match self.recorder.record_truth_for(vehicle_idx, tap) {
            Ok(()) => true,
            Err(err) => {
                self.error = Some(err);
                false
            }
        }
    }

    fn on_lag(&mut self, vehicle_idx: usize, dropped: u64) -> bool {
        match self.recorder.record_dropped_for(vehicle_idx, dropped) {
            Ok(()) => true,
            Err(err) => {
                self.error = Some(err);
                false
            }
        }
    }
}

/// Drains per-vehicle trunk and truth subscriptions directly into `recorder` until every sender
/// drops, then finishes the `.mcap` file. Must run on a dedicated OS thread (not inside a tokio
/// runtime worker thread).
///
/// Validates a strict 1-to-1 `sysid` bijection between `subscriptions` and `recorder` before
/// draining, routing each subscription to its matching recorder slot regardless of ordering.
///
/// # Errors
/// Returns [`McapError`] if `subscriptions` do not form a 1-to-1 `sysid` match with `recorder`,
/// if any truth sample carries a mismatched `sysid`, or on the first write failure; vehicle
/// trunks and physics continue unaffected.
pub fn run_sitl_mcap_recorder<W: Write + Seek + 'static>(
    subscriptions: Vec<VehicleTapSubscription>,
    recorder: McapRecorder<W>,
) -> Result<(W, MultiSinkSummary), McapError> {
    let slot_subscriptions = resolve_mcap_subscriptions(&recorder, subscriptions)?;
    let sink = drain_vehicle_subscriptions(
        slot_subscriptions,
        McapSink {
            recorder,
            error: None,
        },
    );
    if let Some(err) = sink.error {
        return Err(err);
    }
    sink.recorder.finish_detailed()
}

/// Runs [`run_sitl_mcap_recorder`] on its own OS thread and reports the first write error
/// immediately via `on_error` while simulated vehicles keep running.
pub fn spawn_sitl_mcap_recorder<W, F>(
    subscriptions: Vec<VehicleTapSubscription>,
    recorder: McapRecorder<W>,
    on_error: F,
) -> std::thread::JoinHandle<Result<(W, MultiSinkSummary), McapError>>
where
    W: Write + Seek + Send + 'static,
    F: FnOnce(&McapError) + Send + 'static,
{
    std::thread::spawn(move || {
        let result = run_sitl_mcap_recorder(subscriptions, recorder);
        if let Err(err) = &result {
            on_error(err);
        }
        result
    })
}

/// The live forwarder's accounting: turns each tap receive into the message to log, or `None`
/// once the tap has closed. A `Lagged(n)` gap becomes a `/bbnav/recorder_drops` message stamped
/// at the latest `log_time` forwarded, so that channel stays monotonic.
#[derive(Debug, Default)]
struct LiveForwardState {
    summary: RecorderSummary,
    last_log_time_ns: u64,
}

impl LiveForwardState {
    fn next(&mut self, received: Result<TrunkTapEvent, RecvError>) -> Option<EncodedMessage> {
        let msg = match received {
            Ok(event) => {
                let msg = encode_tap_event(&event);
                self.last_log_time_ns = self.last_log_time_ns.max(msg.log_time_ns);
                msg
            }
            Err(RecvError::Lagged(n)) => {
                self.summary.dropped += n;
                encode_drops("foxglove", self.last_log_time_ns, n, self.summary.dropped)
            }
            Err(RecvError::Closed) => return None,
        };
        self.summary.messages += 1;
        Some(msg)
    }
}

struct VehicleLiveState {
    sysid: u8,
    channels: Vec<Arc<RawChannel>>,
    last_log_time_ns: u64,
    last_channel_log_time_ns: [u64; SITL_CHANNEL_COUNT],
    data_messages: u64,
    drop_reports: u64,
    dropped: u64,
}

impl VehicleLiveState {
    fn log_msg(&mut self, msg: &EncodedMessage, is_drop_report: bool) {
        let log_time_ns = msg
            .log_time_ns
            .max(self.last_channel_log_time_ns[msg.channel]);
        self.channels[msg.channel].log_with_meta(
            &msg.data,
            PartialMetadata {
                log_time: Some(log_time_ns),
            },
        );
        self.last_channel_log_time_ns[msg.channel] = log_time_ns;
        self.last_log_time_ns = self.last_log_time_ns.max(log_time_ns);
        if is_drop_report {
            self.drop_reports += 1;
        } else {
            self.data_messages += 1;
        }
    }

    fn summary(&self) -> VehicleSinkSummary {
        VehicleSinkSummary {
            sysid: self.sysid,
            data_messages: self.data_messages,
            drop_reports: self.drop_reports,
            dropped: self.dropped,
        }
    }
}

/// Runs [`run_mcap_recorder`] on its own OS thread and calls `on_error` from that thread the
/// moment the recording fails, while the trunk keeps running, so a disk fault is reported during
/// the flight rather than when the trunk exits.
pub fn spawn_mcap_recorder<W, F>(
    rx: broadcast::Receiver<TrunkTapEvent>,
    recorder: McapRecorder<W>,
    on_error: F,
) -> std::thread::JoinHandle<Result<(W, RecorderSummary), McapError>>
where
    W: Write + Seek + Send + 'static,
    F: FnOnce(&McapError) + Send + 'static,
{
    std::thread::spawn(move || {
        let result = run_mcap_recorder(rx, recorder);
        if let Err(err) = &result {
            on_error(err);
        }
        result
    })
}

enum LiveForwarderJoin {
    Single(std::thread::JoinHandle<RecorderSummary>),
    Multi(std::thread::JoinHandle<Result<MultiSinkSummary, FoxgloveError>>),
}

/// A bound read-only Foxglove WebSocket server awaiting channel registration and forwarder start.
/// Allows `bbnav sitl` to bind the listener before creating an `.mcap` file while keeping
/// fallible multi-vehicle shutdown restricted to the checked SITL runner.
pub(crate) struct BoundFoxgloveServer {
    ctx: Arc<Context>,
    server: WebSocketServerHandle,
}

impl BoundFoxgloveServer {
    /// Binds a read-only Foxglove WebSocket server on `addr` advertising no client-publish,
    /// parameter, or service capabilities.
    ///
    /// # Errors
    /// Returns [`FoxgloveError`] if the listener cannot bind.
    pub(crate) async fn bind(addr: SocketAddr) -> Result<Self, FoxgloveError> {
        let ctx = Context::new();
        let server = WebSocketServer::new()
            .name("bbnav")
            .context(&ctx)
            .bind(addr.ip().to_string(), addr.port())
            .start()
            .await?;
        Ok(Self { ctx, server })
    }

    /// The bound TCP port (useful when listening on port `0`).
    #[must_use]
    pub(crate) fn port(&self) -> u16 {
        self.server.port()
    }

    /// Registers `/sysid/<n>/...` channels for every vehicle in `subscriptions` and starts the
    /// live forwarder thread on this server.
    ///
    /// # Errors
    /// Returns [`FoxgloveError`] if a channel cannot be created.
    pub(crate) fn start_sitl(
        self,
        subscriptions: Vec<VehicleTapSubscription>,
    ) -> Result<FoxgloveLive, FoxgloveError> {
        let forwarder = spawn_sitl_live_forwarder(&self.ctx, subscriptions)?;
        Ok(FoxgloveLive {
            server: self.server,
            forwarder: LiveForwarderJoin::Multi(forwarder),
        })
    }

    /// Stops a bound server that was never started (for atomic startup rollback).
    pub(crate) async fn stop(self) {
        self.server.stop().wait().await;
    }
}

/// A running read-only Foxglove WebSocket server and the thread forwarding tap items into it.
pub struct FoxgloveLive {
    server: WebSocketServerHandle,
    forwarder: LiveForwarderJoin,
}

impl FoxgloveLive {
    /// The bound TCP port (useful when listening on port `0`).
    #[must_use]
    pub fn port(&self) -> u16 {
        self.server.port()
    }

    /// Stops the server and returns detailed per-vehicle and aggregate forwarder accounting. The
    /// forwarder ends when every tap sender is dropped, so shut the trunk(s) down first.
    ///
    /// # Errors
    /// Returns an error string if the multi-vehicle forwarder rejected an inconsistent payload or
    /// its OS thread panicked.
    pub(crate) async fn stop_detailed(self) -> Result<MultiSinkSummary, String> {
        let forwarder = self.forwarder;
        let result = tokio::task::spawn_blocking(move || match forwarder {
            LiveForwarderJoin::Single(handle) => handle
                .join()
                .map(|total| MultiSinkSummary {
                    total,
                    vehicles: Vec::new(),
                })
                .map_err(|_| "bbnav foxglove live forwarder thread panicked".to_string()),
            LiveForwarderJoin::Multi(handle) => match handle.join() {
                Ok(Ok(summary)) => Ok(summary),
                Ok(Err(err)) => Err(err.to_string()),
                Err(_) => Err("bbnav sitl foxglove live forwarder thread panicked".to_string()),
            },
        })
        .await
        .map_err(|_| "bbnav foxglove join task cancelled".to_string())?;
        self.server.stop().wait().await;
        result
    }

    /// Stops the single-vehicle server and returns what the forwarder sent and lost. The
    /// forwarder ends when every tap sender is dropped, so shut the trunk down first.
    pub async fn stop(self) -> RecorderSummary {
        self.stop_detailed()
            .await
            .map_or_else(|_| RecorderSummary::default(), |s| s.total)
    }
}

fn register_foxglove_channels(
    ctx: &Arc<Context>,
    topic_prefix: &str,
    include_truth_pose: bool,
) -> Result<Vec<Arc<RawChannel>>, FoxgloveError> {
    let mut channels = Vec::with_capacity(if include_truth_pose {
        SITL_CHANNEL_COUNT
    } else {
        TRUNK_CHANNEL_COUNT
    });
    for spec in channel_specs() {
        let topic = prefixed_topic(topic_prefix, spec.topic);
        channels.push(
            ctx.channel_builder(&topic)
                .message_encoding("json")
                .schema(Schema::new(
                    spec.schema_name,
                    "jsonschema",
                    spec.schema_json,
                ))
                .build_raw()?,
        );
    }
    if include_truth_pose {
        let spec = truth_pose_channel_spec();
        let topic = prefixed_topic(topic_prefix, spec.topic);
        channels.push(
            ctx.channel_builder(&topic)
                .message_encoding("json")
                .schema(Schema::new(
                    spec.schema_name,
                    "jsonschema",
                    spec.schema_json,
                ))
                .build_raw()?,
        );
    }
    Ok(channels)
}

/// Registers the six trunk channels on `ctx` and forwards `rx` into them from a dedicated OS
/// thread. Logging to a sink happens on that thread only, so even a sink that blocks outright
/// stalls just the forwarder: the tap keeps its never-waiting send, the forwarder lags, and the
/// loss is written to `/bbnav/recorder_drops` once it catches up.
///
/// # Errors
/// Returns [`FoxgloveError`] if a channel cannot be created.
pub fn spawn_live_forwarder(
    ctx: &Arc<Context>,
    mut rx: broadcast::Receiver<TrunkTapEvent>,
) -> Result<std::thread::JoinHandle<RecorderSummary>, FoxgloveError> {
    let channels = register_foxglove_channels(ctx, "", false)?;
    let ctx = Arc::clone(ctx);
    Ok(std::thread::spawn(move || {
        let mut state = LiveForwardState::default();
        while let Some(msg) = state.next(rx.blocking_recv()) {
            channels[msg.channel].log_with_meta(
                &msg.data,
                PartialMetadata {
                    log_time: Some(msg.log_time_ns),
                },
            );
        }
        // Keep the context (and its channels) alive until the tap closes.
        drop(ctx);
        state.summary
    }))
}

struct FoxgloveMultiSink {
    vehicles: Vec<VehicleLiveState>,
    error: Option<FoxgloveError>,
}

impl MultiVehicleSink for FoxgloveMultiSink {
    fn on_trunk(&mut self, vehicle_idx: usize, offset_us: u64, ev: &TrunkTapEvent) -> bool {
        let msg = shift_encoded_time(encode_tap_event(ev), offset_us);
        self.vehicles[vehicle_idx].log_msg(&msg, false);
        true
    }

    fn on_truth(&mut self, vehicle_idx: usize, tap: &SimTruthPoseTap) -> bool {
        let v = &mut self.vehicles[vehicle_idx];
        if tap.sysid != v.sysid {
            self.error = Some(invalid_input_foxglove(format!(
                "truth pose sysid {} does not match Foxglove slot sysid {}",
                tap.sysid, v.sysid
            )));
            return false;
        }
        let msg = encode_truth_pose(tap);
        v.log_msg(&msg, false);
        true
    }

    fn on_lag(&mut self, vehicle_idx: usize, dropped: u64) -> bool {
        let v = &mut self.vehicles[vehicle_idx];
        v.dropped += dropped;
        let msg = encode_drops("foxglove", v.last_log_time_ns, dropped, v.dropped);
        v.log_msg(&msg, true);
        true
    }
}

/// Registers `/sysid/<n>/...` channels (including `/sim/truth_pose`) on `ctx` for each vehicle
/// and forwards its trunk and truth subscriptions directly from a dedicated OS thread with no
/// intermediate ring buffer. Lag at any source receiver is attributed directly to `(sysid,
/// "foxglove")` on `/sysid/<n>/bbnav/recorder_drops` and excluded from `data_messages`.
///
/// # Errors
/// Returns [`FoxgloveError`] if `subscriptions` contains duplicate `sysid`s or if a channel
/// cannot be created. The spawned thread returns [`Err`] if a truth sample carries a `sysid`
/// that does not match its slot (without forwarding that message).
pub fn spawn_sitl_live_forwarder(
    ctx: &Arc<Context>,
    subscriptions: Vec<VehicleTapSubscription>,
) -> Result<std::thread::JoinHandle<Result<MultiSinkSummary, FoxgloveError>>, FoxgloveError> {
    let sysids: Vec<u8> = subscriptions.iter().map(|s| s.sysid).collect();
    ensure_unique_sysids(&sysids).map_err(invalid_input_foxglove)?;
    let mut vehicles = Vec::with_capacity(subscriptions.len());
    for sub in &subscriptions {
        let prefix = sitl_topic_prefix(sub.sysid);
        let channels = register_foxglove_channels(ctx, &prefix, true)?;
        vehicles.push(VehicleLiveState {
            sysid: sub.sysid,
            channels,
            last_log_time_ns: 0,
            last_channel_log_time_ns: [0; SITL_CHANNEL_COUNT],
            data_messages: 0,
            drop_reports: 0,
            dropped: 0,
        });
    }
    let slot_subscriptions: Vec<(usize, VehicleTapSubscription)> =
        subscriptions.into_iter().enumerate().collect();
    let ctx = Arc::clone(ctx);
    Ok(std::thread::spawn(move || {
        let sink = drain_vehicle_subscriptions(
            slot_subscriptions,
            FoxgloveMultiSink {
                vehicles,
                error: None,
            },
        );
        // Keep the context (and its channels) alive until every tap closes.
        drop(ctx);
        if let Some(err) = sink.error {
            return Err(err);
        }
        let mut total = RecorderSummary::default();
        let mut summaries = Vec::with_capacity(sink.vehicles.len());
        for v in sink.vehicles {
            let s = v.summary();
            total.messages += s.data_messages + s.drop_reports;
            total.dropped += s.dropped;
            summaries.push(s);
        }
        Ok(MultiSinkSummary {
            total,
            vehicles: summaries,
        })
    }))
}

/// Starts a Foxglove WebSocket server on `addr` advertising the six trunk channels with their
/// `jsonschema` schemas and no client capabilities (no publish, parameters or services), and
/// forwards `rx` into it ([`spawn_live_forwarder`]). The server queues a bounded backlog per
/// client and drops a slow client's oldest messages rather than wait.
///
/// # Errors
/// Returns [`FoxgloveError`] if the listener cannot bind or a channel cannot be created.
pub async fn start_foxglove_live(
    addr: SocketAddr,
    rx: broadcast::Receiver<TrunkTapEvent>,
) -> Result<FoxgloveLive, FoxgloveError> {
    let bound = BoundFoxgloveServer::bind(addr).await?;
    let forwarder = spawn_live_forwarder(&bound.ctx, rx)?;
    Ok(FoxgloveLive {
        server: bound.server,
        forwarder: LiveForwarderJoin::Single(forwarder),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    fn telemetry(uptime_us: u64, domain: VehicleDomain) -> McuTelemetry {
        McuTelemetry {
            uptime_us,
            domain: Some(domain),
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            arm_blockers: 0,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Sample {
                sample_mcu_us: uptime_us - 1_000,
                latest_read_ok: true,
                body_rates_rad_s: [0.1, -0.2, 0.3],
                accel_body_m_s2: [0.0, 0.0, -9.80665],
                temp_c: 31.5,
            },
            imu_fault_count: 2,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_250,
            failsafe_count: 1,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        }
    }

    fn recorded(buf: &[u8]) -> Vec<(String, u64, u64, serde_json::Value)> {
        mcap::MessageStream::new(buf)
            .unwrap()
            .map(|m| {
                let m = m.unwrap();
                (
                    m.channel.topic.clone(),
                    m.log_time,
                    m.publish_time,
                    serde_json::from_slice(&m.data).unwrap(),
                )
            })
            .collect()
    }

    fn metadata(buf: &[u8], name: &str) -> BTreeMap<String, String> {
        mcap::read::LinearReader::new(buf)
            .unwrap()
            .find_map(|r| match r.unwrap() {
                mcap::records::Record::Metadata(m) if m.name == name => Some(m.metadata),
                _ => None,
            })
            .unwrap_or_else(|| panic!("no {name} metadata record"))
    }

    // spec: telemetry-mcap / Non-blocking trunk telemetry tap with counted drop-oldest loss
    #[test]
    fn live_forwarder_counts_lag_and_stamps_drops_at_latest_log_time() {
        let mut state = LiveForwardState::default();
        let telem = state
            .next(Ok(TrunkTapEvent::Telemetry {
                rx_companion_us: 600_000,
                clock_offset_us: None,
                telemetry: telemetry(1_000_000, VehicleDomain::Rover),
            }))
            .unwrap();
        assert_eq!(telem.log_time_ns, 600_000_000);
        let drops = state.next(Err(RecvError::Lagged(3))).unwrap();
        assert_eq!(drops.log_time_ns, 600_000_000);
        let v: serde_json::Value = serde_json::from_slice(&drops.data).unwrap();
        assert_eq!(
            (
                v["consumer"].as_str(),
                v["dropped"].as_u64(),
                v["dropped_total"].as_u64()
            ),
            (Some("foxglove"), Some(3), Some(3))
        );
        // An older item must not pull the drops stamp backwards.
        let health = crate::trunk::CompanionTrunkCore::new(200_000, 20_000, 500).snapshot(0);
        state
            .next(Ok(TrunkTapEvent::Health {
                companion_us: 500_000,
                health,
            }))
            .unwrap();
        let drops = state.next(Err(RecvError::Lagged(2))).unwrap();
        assert_eq!(drops.log_time_ns, 600_000_000);
        let v: serde_json::Value = serde_json::from_slice(&drops.data).unwrap();
        assert_eq!(v["dropped_total"], 5);
        assert!(state.next(Err(RecvError::Closed)).is_none());
        assert_eq!(
            state.summary,
            RecorderSummary {
                messages: 4,
                dropped: 5
            }
        );
    }

    // spec: telemetry-mcap / Recorder clock semantics and vehicle identity metadata
    #[test]
    fn mcu_time_maps_onto_companion_clock_by_offset() {
        // offset = mcu_us - companion_us. MCU 1_000_000 us with offset 420_000 us was companion
        // 580_000 us = 580_000_000 ns. A sign error would give 1_420_000_000.
        assert_eq!(
            mcu_us_to_companion_ns(1_000_000, Some(420_000), 7),
            580_000_000
        );
        // MCU booted after the companion: offset -250_000 us -> companion 1_250_000 us.
        assert_eq!(
            mcu_us_to_companion_ns(1_000_000, Some(-250_000), 7),
            1_250_000_000
        );
        // Unlocked, or mapped before the companion epoch: fall back to log_time.
        assert_eq!(mcu_us_to_companion_ns(1_000_000, None, 7), 7);
        assert_eq!(mcu_us_to_companion_ns(100, Some(420_000), 7), 7);
    }

    // spec: telemetry-mcap / Recorder clock semantics and vehicle identity metadata
    // spec: telemetry-mcap / Self-describing `.mcap` flight recorder channels
    #[test]
    fn recorder_writes_json_channels_publish_time_and_metadata() {
        let mut rec =
            McapRecorder::new(Cursor::new(Vec::new()), 7, 1_700_000_000_123, 500_000).unwrap();
        rec.record(&TrunkTapEvent::Telemetry {
            rx_companion_us: 600_000,
            clock_offset_us: Some(420_000),
            telemetry: telemetry(1_000_000, VehicleDomain::Rover),
        })
        .unwrap();
        rec.record(&TrunkTapEvent::CommandSent {
            tx_companion_us: 610_000,
            clock_offset_us: Some(420_000),
            command: CompanionCommand {
                seq: 9,
                mcu_session_nonce: 1,
                producer_mcu_us: 1_020_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 1.5,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: -0.5,
                },
            },
        })
        .unwrap();
        let mut health = crate::trunk::CompanionTrunkCore::new(200_000, 20_000, 500).snapshot(0);
        health.peer_build_id = Some(0xABCD);
        rec.record(&TrunkTapEvent::Health {
            companion_us: 620_000,
            health,
        })
        .unwrap();
        rec.record(&TrunkTapEvent::Telemetry {
            rx_companion_us: 700_000,
            clock_offset_us: None,
            telemetry: telemetry(1_100_000, VehicleDomain::Quadcopter),
        })
        .unwrap();
        rec.record_dropped(3).unwrap();
        let (cursor, summary) = rec.finish().unwrap();
        assert_eq!(
            summary,
            RecorderSummary {
                messages: 5,
                dropped: 3
            }
        );
        let buf = cursor.into_inner();

        let msgs = recorded(&buf);
        let times: Vec<(&str, u64, u64)> = msgs
            .iter()
            .map(|(t, l, p, _)| (t.as_str(), *l, *p))
            .collect();
        assert_eq!(
            times,
            [
                // 1_000_000 - 420_000 = 580_000 us
                (TOPIC_TELEMETRY, 600_000_000, 580_000_000),
                // 1_020_000 - 420_000 = 600_000 us
                (TOPIC_COMMAND, 610_000_000, 600_000_000),
                (TOPIC_HEALTH, 620_000_000, 620_000_000),
                // unlocked: publish_time = log_time
                (TOPIC_TELEMETRY, 700_000_000, 700_000_000),
                // drops stamped at the latest log_time seen
                (TOPIC_DROPS, 700_000_000, 700_000_000),
            ]
        );
        assert_eq!(msgs[0].3["domain"], "Rover");
        assert_eq!(
            msgs[0].3["body_rates_rad_s"][2].as_f64().unwrap() as f32,
            0.3
        );
        assert_eq!(msgs[0].3["clock_offset_us"], 420_000);
        assert_eq!(msgs[1].3["mode"], "TeleopVelocity");
        assert_eq!(msgs[1].3["yaw_rate_rad_s"], -0.5);
        assert_eq!(msgs[2].3["peer_build_id"], "000000000000abcd");
        assert!(msgs[3].3["clock_offset_us"].is_null());
        assert_eq!(msgs[4].3["consumer"], "mcap");
        assert_eq!(msgs[4].3["dropped_total"], 3);

        for m in mcap::MessageStream::new(&buf).unwrap() {
            let m = m.unwrap();
            assert_eq!(m.channel.message_encoding, "json");
            assert_eq!(m.channel.schema.as_ref().unwrap().encoding, "jsonschema");
        }

        let clock = metadata(&buf, "clock");
        assert_eq!(clock["wall_clock_unix_ns"], "1700000000123");
        assert_eq!(clock["companion_monotonic_ns"], "500000000");
        let vehicle = metadata(&buf, "vehicle");
        assert_eq!(vehicle["sysid"], "7");
        // First-seen domain, not the latest.
        assert_eq!(vehicle["domain"], "Rover");
        assert_eq!(vehicle["peer_build_id"], "000000000000abcd");
        assert_eq!(
            vehicle["wire_schema_hash"],
            format!("{WIRE_SCHEMA_HASH:08x}")
        );
    }

    // spec: wire-link / Boot parameter load status and explicit unknown vehicle domain in McuTelemetry (Wire v4)
    // spec: telemetry-mcap / Recorder clock semantics and vehicle identity metadata
    #[test]
    fn faulted_param_telemetry_records_null_domain_and_omits_observed_vehicle_domain_metadata() {
        let mut rec = McapRecorder::new(Cursor::new(Vec::new()), 9, 1_700_000_000_000, 100_000)
            .expect("create recorder");
        let mut fault_telem = telemetry(104_000, VehicleDomain::Quadcopter);
        fault_telem.domain = None;
        fault_telem.param_status = ParamLoadStatus::CorruptUnrecovered;
        rec.record(&TrunkTapEvent::Telemetry {
            rx_companion_us: 104_000,
            clock_offset_us: None,
            telemetry: fault_telem,
        })
        .unwrap();

        // Even a malformed frame claiming Some(Quadcopter) while faulted must record null domain
        // in both `/mcu/telemetry` JSON and observed `vehicle.domain` metadata.
        let mut bad_fault_telem = telemetry(108_000, VehicleDomain::Quadcopter);
        bad_fault_telem.param_status = ParamLoadStatus::FlashReadFailed;
        rec.record(&TrunkTapEvent::Telemetry {
            rx_companion_us: 108_000,
            clock_offset_us: None,
            telemetry: bad_fault_telem,
        })
        .unwrap();

        // Direct faulted `/trunk/health` snapshots with a leaked domain also strip `mcu_domain` to null.
        let mut bad_health =
            crate::trunk::CompanionTrunkCore::new(200_000, 5_000, 500).snapshot(112_000);
        bad_health.mcu_domain = Some(VehicleDomain::Quadcopter);
        bad_health.mcu_param_status = Some(ParamLoadStatus::UnsupportedNewerVersion);
        rec.record(&TrunkTapEvent::Health {
            companion_us: 112_000,
            health: bad_health,
        })
        .unwrap();

        let (cursor, summary) = rec.finish().unwrap();
        assert_eq!(summary.messages, 3);
        let buf = cursor.into_inner();
        let msgs = recorded(&buf);
        assert!(msgs[0].3["domain"].is_null());
        assert_eq!(msgs[0].3["param_status"], "CorruptUnrecovered");
        assert!(msgs[1].3["domain"].is_null());
        assert_eq!(msgs[1].3["param_status"], "FlashReadFailed");
        assert!(msgs[2].3["mcu_domain"].is_null());
        assert_eq!(msgs[2].3["mcu_param_status"], "UnsupportedNewerVersion");

        let vehicle = metadata(&buf, "vehicle");
        assert_eq!(vehicle["sysid"], "9");
        assert!(!vehicle.contains_key("domain"));
    }

    // spec: telemetry-mcap / Recorder clock semantics and vehicle identity metadata
    #[test]
    fn recorder_preserves_first_seen_domain_and_build_id_across_identity_change() {
        const FIRST_BUILD_ID: u64 = 0x1111_2222_3333_4444;
        const SECOND_BUILD_ID: u64 = 0x5555_6666_7777_8888;

        let mut rec =
            McapRecorder::new(Cursor::new(Vec::new()), 7, 1_700_000_000_123, 500_000).unwrap();
        let base_health = crate::trunk::CompanionTrunkCore::new(200_000, 20_000, 500).snapshot(0);

        // Unidentified health before first Hello must not lock peer_build_id to None.
        let mut h0 = base_health;
        h0.peer_build_id = None;
        rec.record(&TrunkTapEvent::Health {
            companion_us: 510_000,
            health: h0,
        })
        .unwrap();

        // First identified peer: build ID 1 + Rover.
        let mut h1 = base_health;
        h1.peer_build_id = Some(FIRST_BUILD_ID);
        rec.record(&TrunkTapEvent::Health {
            companion_us: 520_000,
            health: h1,
        })
        .unwrap();
        rec.record(&TrunkTapEvent::Telemetry {
            rx_companion_us: 530_000,
            clock_offset_us: None,
            telemetry: telemetry(1_000_000, VehicleDomain::Rover),
        })
        .unwrap();

        // Second identified peer after reboot/reflash: build ID 2 + Quadcopter.
        let mut h2 = base_health;
        h2.peer_build_id = Some(SECOND_BUILD_ID);
        rec.record(&TrunkTapEvent::Health {
            companion_us: 600_000,
            health: h2,
        })
        .unwrap();
        rec.record(&TrunkTapEvent::Telemetry {
            rx_companion_us: 610_000,
            clock_offset_us: None,
            telemetry: telemetry(100_000, VehicleDomain::Quadcopter),
        })
        .unwrap();

        // Later unidentified health must also leave the first-seen build ID intact.
        let mut h3 = base_health;
        h3.peer_build_id = None;
        rec.record(&TrunkTapEvent::Health {
            companion_us: 620_000,
            health: h3,
        })
        .unwrap();

        let (cursor, summary) = rec.finish().unwrap();
        assert_eq!(
            summary,
            RecorderSummary {
                messages: 6,
                dropped: 0
            }
        );
        let buf = cursor.into_inner();

        let vehicle = metadata(&buf, "vehicle");
        assert_eq!(vehicle["domain"], "Rover");
        assert_eq!(vehicle["peer_build_id"], "1111222233334444");

        let msgs = recorded(&buf);
        let health_ids: Vec<Option<&str>> = msgs
            .iter()
            .filter(|(topic, ..)| topic == TOPIC_HEALTH)
            .map(|(_, _, _, v)| v["peer_build_id"].as_str())
            .collect();
        assert_eq!(
            health_ids,
            [
                None,
                Some("1111222233334444"),
                Some("5555666677778888"),
                None,
            ]
        );
        let domains: Vec<&str> = msgs
            .iter()
            .filter(|(topic, ..)| topic == TOPIC_TELEMETRY)
            .map(|(_, _, _, v)| v["domain"].as_str().unwrap())
            .collect();
        assert_eq!(domains, ["Rover", "Quadcopter"]);
    }

    fn truth_tap(sysid: u8, domain: VehicleDomain, mcu_us: u64, offset_us: u64) -> SimTruthPoseTap {
        SimTruthPoseTap {
            companion_us: mcu_us.saturating_sub(offset_us) + 500,
            mcu_us,
            mcu_offset_us: offset_us,
            sysid,
            domain,
            armed: true,
            active_authority: ControlAuthority::CompanionTeleop,
            state: VehicleState {
                pos_ned_m: [1.5, -2.0, -3.5],
                vel_ned_m_s: [0.5, 0.25, -0.1],
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                body_rates_rad_s: [0.01, -0.02, 0.03],
                accel_body_m_s2: [0.0, 0.0, -9.80665],
                actuators: [0.1, 0.2, 0.3, 0.4, 0.0, 0.0, 0.0, 0.0, 0.0],
            },
            pose: Wgs84Pose {
                lat_deg_e7: 302_672_000,
                lon_deg_e7: -977_431_000,
                alt_mm: 153_500,
                relative_alt_mm: 3_500,
                hdg_cdeg: 9_000,
            },
        }
    }

    // spec: telemetry-mcap / Self-describing `/sim/truth_pose` ground-truth channel and multi-vehicle SITL per-sink recording
    #[test]
    fn truth_pose_clock_mapping_shift_and_nonfinite_schema_validation() {
        // Exact offset subtraction: (2_500_000 - 1_000_000) * 1_000 = 1_500_000_000 ns.
        assert_eq!(
            sim_mcu_us_to_base_ns(2_500_000, 1_000_000, 99),
            1_500_000_000
        );
        // Underflow (mcu_us < mcu_offset_us) and u64 overflow fall back to fallback_ns.
        assert_eq!(sim_mcu_us_to_base_ns(500_000, 1_000_000, 99), 99);
        assert_eq!(sim_mcu_us_to_base_ns(u64::MAX, 0, 77), 77);

        let base_msg = EncodedMessage {
            channel: CH_TELEMETRY,
            log_time_ns: 100_000,
            publish_time_ns: 80_000,
            data: Vec::new(),
        };
        let shifted = shift_encoded_time(base_msg.clone(), 25);
        assert_eq!(shifted.log_time_ns, 125_000);
        assert_eq!(shifted.publish_time_ns, 105_000);
        assert_eq!(shift_encoded_time(base_msg.clone(), 0), base_msg);

        // Non-finite floats across every VehicleState array serialize as JSON null and pass
        // validation against the embedded SimTruthPoseRecord JSON Schema.
        let mut tap = truth_tap(3, VehicleDomain::SurfaceBoat, 3_020_000, 3_000_000);
        tap.state.pos_ned_m[1] = f32::NAN;
        tap.state.vel_ned_m_s[0] = f32::INFINITY;
        tap.state.quat_wxyz[2] = f32::NEG_INFINITY;
        tap.state.body_rates_rad_s[2] = f32::NAN;
        tap.state.accel_body_m_s2[0] = f32::INFINITY;
        tap.state.actuators[4] = f32::NEG_INFINITY;

        let encoded = encode_truth_pose(&tap);
        assert_eq!(encoded.channel, CH_TRUTH_POSE);
        assert_eq!(encoded.log_time_ns, 20_500_000);
        assert_eq!(encoded.publish_time_ns, 20_000_000);

        let spec = truth_pose_channel_spec();
        let schema_val: serde_json::Value = serde_json::from_slice(&spec.schema_json).unwrap();
        let validator = jsonschema::validator_for(&schema_val).unwrap();
        let payload: serde_json::Value = serde_json::from_slice(&encoded.data).unwrap();
        assert!(
            validator.is_valid(&payload),
            "truth pose payload failed embedded schema validation"
        );
        assert_eq!(payload["sysid"], 3);
        assert_eq!(payload["domain"], "SurfaceBoat");
        assert_eq!(payload["mcu_us"], 3_020_000);
        assert_eq!(payload["armed"], true);
        assert_eq!(payload["active_authority"], "CompanionTeleop");
        assert!(payload["pos_ned_m"][1].is_null());
        assert!(payload["vel_ned_m_s"][0].is_null());
        assert!(payload["quat_wxyz"][2].is_null());
        assert!(payload["body_rates_rad_s"][2].is_null());
        assert!(payload["accel_body_m_s2"][0].is_null());
        assert!(payload["actuators"][4].is_null());
        assert_eq!(payload["lat_deg_e7"], 302_672_000);
        assert_eq!(payload["hdg_cdeg"], 9_000);
    }

    // spec: telemetry-mcap / Self-describing `/sim/truth_pose` ground-truth channel and multi-vehicle SITL per-sink recording
    #[test]
    fn sitl_mcap_recorder_shares_schemas_prefixes_topics_and_tracks_first_seen_metadata() {
        let mut rec =
            McapRecorder::new_sitl(Cursor::new(Vec::new()), &[7, 8], 1_700_000_000_000, 0).unwrap();
        let base_health = crate::trunk::CompanionTrunkCore::new(200_000, 20_000, 500).snapshot(0);
        let mut h7 = base_health;
        h7.peer_build_id = Some(0x1111_0000_0000_0007);
        let mut h8 = base_health;
        h8.peer_build_id = Some(0x2222_0000_0000_0008);

        rec.record_for(
            0,
            100,
            &TrunkTapEvent::Telemetry {
                rx_companion_us: 10_000,
                clock_offset_us: Some(1_000_100),
                telemetry: telemetry(1_010_000, VehicleDomain::Quadcopter),
            },
        )
        .unwrap();
        rec.record_for(
            0,
            100,
            &TrunkTapEvent::Health {
                companion_us: 10_500,
                health: h7,
            },
        )
        .unwrap();
        rec.record_truth_for(
            0,
            &truth_tap(7, VehicleDomain::Quadcopter, 1_010_000, 1_000_000),
        )
        .unwrap();
        rec.record_for(
            1,
            250,
            &TrunkTapEvent::Telemetry {
                rx_companion_us: 20_000,
                clock_offset_us: Some(2_000_250),
                telemetry: telemetry(2_020_000, VehicleDomain::Rover),
            },
        )
        .unwrap();
        rec.record_for(
            1,
            250,
            &TrunkTapEvent::Health {
                companion_us: 20_500,
                health: h8,
            },
        )
        .unwrap();
        rec.record_truth_for(1, &truth_tap(8, VehicleDomain::Rover, 2_020_000, 2_000_000))
            .unwrap();
        rec.record_dropped_for(0, 4).unwrap();

        let (cursor, summary) = rec.finish_detailed().unwrap();
        assert_eq!(
            summary.vehicles,
            vec![
                VehicleSinkSummary {
                    sysid: 7,
                    data_messages: 3,
                    drop_reports: 1,
                    dropped: 4,
                },
                VehicleSinkSummary {
                    sysid: 8,
                    data_messages: 3,
                    drop_reports: 0,
                    dropped: 0,
                },
            ]
        );
        assert_eq!(
            summary.total,
            RecorderSummary {
                messages: 7,
                dropped: 4,
            }
        );

        let buf = cursor.into_inner();
        // Exactly 7 shared Schema records across 2 vehicles (14 Channel records).
        let mut schema_count = 0usize;
        let mut channel_count = 0usize;
        for record in mcap::read::LinearReader::new(&buf).unwrap() {
            match record.unwrap() {
                mcap::records::Record::Schema { .. } => schema_count += 1,
                mcap::records::Record::Channel(_) => channel_count += 1,
                _ => {}
            }
        }
        assert_eq!(schema_count, SITL_CHANNEL_COUNT);
        assert_eq!(channel_count, 2 * SITL_CHANNEL_COUNT);

        // Trunk telemetry shifted by trunk_boot_offset_us aligns publish_time with /sim/truth_pose.
        let msgs = recorded(&buf);
        let v7_telem = msgs
            .iter()
            .find(|(t, ..)| t == "/sysid/7/mcu/telemetry")
            .unwrap();
        let v7_truth = msgs
            .iter()
            .find(|(t, ..)| t == "/sysid/7/sim/truth_pose")
            .unwrap();
        // (1_010_000 - 1_000_100 + 100) * 1_000 = 10_000_000 ns on shared base clock.
        assert_eq!(v7_telem.1, 10_100_000);
        assert_eq!(v7_telem.2, 10_000_000);
        assert_eq!(v7_truth.2, 10_000_000);

        let v7_meta = metadata(&buf, "vehicle:7");
        assert_eq!(v7_meta["sysid"], "7");
        assert_eq!(v7_meta["topic_prefix"], "/sysid/7");
        assert_eq!(v7_meta["domain"], "Quadcopter");
        assert_eq!(v7_meta["peer_build_id"], "1111000000000007");
        let v8_meta = metadata(&buf, "vehicle:8");
        assert_eq!(v8_meta["sysid"], "8");
        assert_eq!(v8_meta["topic_prefix"], "/sysid/8");
        assert_eq!(v8_meta["domain"], "Rover");
        assert_eq!(v8_meta["peer_build_id"], "2222000000000008");
    }

    struct LiveTestSink {
        id: foxglove::SinkId,
        gate: std::sync::Mutex<LiveSinkGate>,
        cv: std::sync::Condvar,
    }

    #[derive(Default)]
    struct LiveSinkGate {
        open: bool,
        entered: bool,
        data_by_sysid: BTreeMap<u8, u64>,
        drops_by_sysid: BTreeMap<u8, u64>,
    }

    impl LiveTestSink {
        fn new(open: bool) -> Arc<Self> {
            Arc::new(Self {
                id: foxglove::SinkId::next(),
                gate: std::sync::Mutex::new(LiveSinkGate {
                    open,
                    ..LiveSinkGate::default()
                }),
                cv: std::sync::Condvar::new(),
            })
        }

        fn wait_entered(&self) {
            let mut g = self.gate.lock().unwrap();
            while !g.entered {
                g = self.cv.wait(g).unwrap();
            }
        }

        fn open(&self) {
            let mut g = self.gate.lock().unwrap();
            g.open = true;
            self.cv.notify_all();
        }
    }

    impl foxglove::Sink for LiveTestSink {
        fn id(&self) -> foxglove::SinkId {
            self.id
        }

        fn log(
            &self,
            channel: &foxglove::RawChannel,
            msg: &[u8],
            _metadata: &foxglove::Metadata,
        ) -> Result<(), foxglove::FoxgloveError> {
            let topic = channel.topic();
            let sysid: u8 = topic
                .strip_prefix("/sysid/")
                .and_then(|rest| rest.split('/').next())
                .and_then(|s| s.parse().ok())
                .expect("SITL topic carries /sysid/<n>/ prefix");
            let mut g = self.gate.lock().unwrap();
            g.entered = true;
            self.cv.notify_all();
            if topic.ends_with(TOPIC_DROPS) {
                let v: serde_json::Value = serde_json::from_slice(msg).unwrap();
                *g.drops_by_sysid.entry(sysid).or_default() += v["dropped"].as_u64().unwrap();
            } else {
                *g.data_by_sysid.entry(sysid).or_default() += 1;
            }
            while !g.open {
                g = self.cv.wait(g).unwrap();
            }
            Ok(())
        }
    }

    // spec: telemetry-mcap / Self-describing `/sim/truth_pose` ground-truth channel and multi-vehicle SITL per-sink recording
    #[test]
    fn independent_sink_stalls_attribute_unequal_per_vehicle_losses_without_affecting_healthy_sink()
    {
        for stall_mcap in [true, false] {
            // Two vehicles with bounded broadcasts (cap 16) publishing interleaved events at
            // unequal rates: sysid 1 sends 80 trunk + 36 truth (116 total); sysid 2 sends
            // 36 trunk + 24 truth (60 total), including non-finite float fixtures on both.
            let (v1_trunk_tx, _) = broadcast::channel::<TrunkTapEvent>(16);
            let (v1_truth_tx, _) = broadcast::channel::<SimTruthPoseTap>(16);
            let (v2_trunk_tx, _) = broadcast::channel::<TrunkTapEvent>(16);
            let (v2_truth_tx, _) = broadcast::channel::<SimTruthPoseTap>(16);

            let mcap_subs = vec![
                VehicleTapSubscription {
                    sysid: 1,
                    trunk_boot_offset_us: 0,
                    trunk_rx: v1_trunk_tx.subscribe(),
                    truth_rx: v1_truth_tx.subscribe(),
                },
                VehicleTapSubscription {
                    sysid: 2,
                    trunk_boot_offset_us: 0,
                    trunk_rx: v2_trunk_tx.subscribe(),
                    truth_rx: v2_truth_tx.subscribe(),
                },
            ];
            let fg_subs = vec![
                VehicleTapSubscription {
                    sysid: 1,
                    trunk_boot_offset_us: 0,
                    trunk_rx: v1_trunk_tx.subscribe(),
                    truth_rx: v1_truth_tx.subscribe(),
                },
                VehicleTapSubscription {
                    sysid: 2,
                    trunk_boot_offset_us: 0,
                    trunk_rx: v2_trunk_tx.subscribe(),
                    truth_rx: v2_truth_tx.subscribe(),
                },
            ];

            let live_ctx = Context::new();
            let live_sink = LiveTestSink::new(stall_mcap);
            live_ctx.add_sink(live_sink.clone());
            let fg_thread = spawn_sitl_live_forwarder(&live_ctx, fg_subs).unwrap();

            let mcap_recorder =
                McapRecorder::new_sitl(Cursor::new(Vec::new()), &[1, 2], 1_700_000_000_000, 0)
                    .unwrap();

            // When stall_mcap is true, keep mcap_subs unread until all sends finish while
            // Foxglove drains live; when stall_mcap is false, run MCAP live while Foxglove is
            // blocked inside LiveTestSink on its first event.
            let (mcap_thread, deferred_mcap) = if stall_mcap {
                (None, Some((mcap_subs, mcap_recorder)))
            } else {
                (
                    Some(spawn_sitl_mcap_recorder(mcap_subs, mcap_recorder, |e| {
                        panic!("unexpected mcap error: {e}")
                    })),
                    None,
                )
            };

            let mut produced: BTreeMap<u8, u64> = BTreeMap::from([(1, 0), (2, 0)]);

            let send_trunk = |produced: &mut BTreeMap<u8, u64>,
                              sysid: u8,
                              seq: u64,
                              tx: &broadcast::Sender<TrunkTapEvent>| {
                let dom = if sysid == 1 {
                    VehicleDomain::Quadcopter
                } else {
                    VehicleDomain::Rover
                };
                let _ = tx.send(TrunkTapEvent::Telemetry {
                    rx_companion_us: 1_000 + seq * 4_000,
                    clock_offset_us: Some(1_000_000),
                    telemetry: telemetry(1_001_000 + seq * 4_000, dom),
                });
                *produced.get_mut(&sysid).unwrap() += 1;
            };
            let send_truth =
                |produced: &mut BTreeMap<u8, u64>,
                 sysid: u8,
                 seq: u64,
                 nonfinite: bool,
                 tx: &broadcast::Sender<SimTruthPoseTap>| {
                    let dom = if sysid == 1 {
                        VehicleDomain::Quadcopter
                    } else {
                        VehicleDomain::Rover
                    };
                    let mut tap = truth_tap(sysid, dom, 1_000_000 + (seq + 1) * 20_000, 1_000_000);
                    if nonfinite {
                        tap.state.pos_ned_m[0] = f32::NAN;
                    }
                    let _ = tx.send(tap);
                    *produced.get_mut(&sysid).unwrap() += 1;
                };

            if !stall_mcap {
                send_trunk(&mut produced, 1, 0, &v1_trunk_tx);
                live_sink.wait_entered();
            }

            // Interleave unequal bursts across both vehicles, pausing every 4 sends so the
            // unaffected sink stays well within the 16-slot capacity while the stalled sink
            // overflows all four source broadcasts by unequal amounts.
            for i in 0..80u64 {
                let seq = if stall_mcap { i } else { i + 1 };
                send_trunk(&mut produced, 1, seq, &v1_trunk_tx);
                if i < 36 {
                    send_truth(&mut produced, 1, i, i == 0, &v1_truth_tx);
                    send_trunk(&mut produced, 2, i, &v2_trunk_tx);
                }
                if i < 24 {
                    send_truth(&mut produced, 2, i, i == 0, &v2_truth_tx);
                }
                if i % 4 == 3 {
                    std::thread::sleep(std::time::Duration::from_millis(2));
                }
            }

            // Close all senders.
            drop(v1_trunk_tx);
            drop(v1_truth_tx);
            drop(v2_trunk_tx);
            drop(v2_truth_tx);

            if !stall_mcap {
                live_sink.open();
            }

            let fg_summary = fg_thread.join().unwrap().unwrap();
            let (mcap_cursor, mcap_summary) = match (mcap_thread, deferred_mcap) {
                (Some(h), None) => h.join().unwrap().unwrap(),
                (None, Some((subs, rec))) => {
                    spawn_sitl_mcap_recorder(subs, rec, |e| panic!("unexpected mcap error: {e}"))
                        .join()
                        .unwrap()
                        .unwrap()
                }
                _ => unreachable!(),
            };

            // Independent MCAP read-back verifying schema validity, data counts (excluding drop
            // reports), and drop-report sums per sysid.
            let buf = mcap_cursor.into_inner();
            let mut mcap_data_by_sysid: BTreeMap<u8, u64> = BTreeMap::from([(1, 0), (2, 0)]);
            let mut mcap_drops_by_sysid: BTreeMap<u8, u64> = BTreeMap::from([(1, 0), (2, 0)]);
            let mut validators = BTreeMap::new();
            for msg in mcap::MessageStream::new(&buf).unwrap() {
                let msg = msg.unwrap();
                let schema = msg.channel.schema.as_ref().unwrap();
                let validator = validators.entry(schema.id).or_insert_with(|| {
                    let s: serde_json::Value = serde_json::from_slice(&schema.data).unwrap();
                    jsonschema::validator_for(&s).unwrap()
                });
                let val: serde_json::Value = serde_json::from_slice(&msg.data).unwrap();
                assert!(validator.is_valid(&val));
                let sysid: u8 = msg
                    .channel
                    .topic
                    .strip_prefix("/sysid/")
                    .unwrap()
                    .split('/')
                    .next()
                    .unwrap()
                    .parse()
                    .unwrap();
                if msg.channel.topic.ends_with(TOPIC_DROPS) {
                    *mcap_drops_by_sysid.get_mut(&sysid).unwrap() +=
                        val["dropped"].as_u64().unwrap();
                } else {
                    *mcap_data_by_sysid.get_mut(&sysid).unwrap() += 1;
                }
            }

            let live_gate = live_sink.gate.lock().unwrap();
            for (idx, sysid) in [1u8, 2u8].into_iter().enumerate() {
                let prod = produced[&sysid];
                let m = mcap_summary.vehicles[idx];
                let f = fg_summary.vehicles[idx];
                assert_eq!(m.sysid, sysid);
                assert_eq!(f.sysid, sysid);
                assert_eq!(m.data_messages, mcap_data_by_sysid[&sysid]);
                assert_eq!(m.dropped, mcap_drops_by_sysid[&sysid]);
                assert_eq!(m.data_messages + m.dropped, prod);

                let live_data = *live_gate.data_by_sysid.get(&sysid).unwrap_or(&0);
                let live_drops = *live_gate.drops_by_sysid.get(&sysid).unwrap_or(&0);
                assert_eq!(f.data_messages, live_data);
                assert_eq!(f.dropped, live_drops);
                assert_eq!(f.data_messages + f.dropped, prod);
            }

            if stall_mcap {
                // MCAP was stalled and lost unequal counts (sysid 1 > sysid 2); Foxglove had 0 loss.
                assert!(mcap_summary.vehicles[0].dropped > mcap_summary.vehicles[1].dropped);
                assert!(mcap_summary.vehicles[1].dropped > 0);
                assert_eq!(fg_summary.total.dropped, 0);
                assert_eq!(fg_summary.vehicles[0].data_messages, produced[&1]);
                assert_eq!(fg_summary.vehicles[1].data_messages, produced[&2]);
            } else {
                // Foxglove was stalled and lost unequal counts (sysid 1 > sysid 2); MCAP had 0 loss.
                assert!(fg_summary.vehicles[0].dropped > fg_summary.vehicles[1].dropped);
                assert!(fg_summary.vehicles[1].dropped > 0);
                assert_eq!(mcap_summary.total.dropped, 0);
                assert_eq!(mcap_summary.vehicles[0].data_messages, produced[&1]);
                assert_eq!(mcap_summary.vehicles[1].data_messages, produced[&2]);
            }
        }
    }

    // spec: telemetry-mcap / Self-describing `/sim/truth_pose` ground-truth channel and multi-vehicle SITL per-sink recording
    #[test]
    fn sitl_sinks_validate_sysid_bijection_duplicates_truth_sysid_and_propagate_panics() {
        // 1. Reversed subscription order [8, 7] against recorder [7, 8] routes every payload,
        //    metadata record, and capacity-1 lag drop to its true sysid.
        let (t7_tx, _) = broadcast::channel::<TrunkTapEvent>(4);
        let (p7_tx, _) = broadcast::channel::<SimTruthPoseTap>(4);
        let (t8_tx, _) = broadcast::channel::<TrunkTapEvent>(4);
        let (p8_tx, _) = broadcast::channel::<SimTruthPoseTap>(1);

        let subs_reversed = vec![
            VehicleTapSubscription {
                sysid: 8,
                trunk_boot_offset_us: 0,
                trunk_rx: t8_tx.subscribe(),
                truth_rx: p8_tx.subscribe(),
            },
            VehicleTapSubscription {
                sysid: 7,
                trunk_boot_offset_us: 0,
                trunk_rx: t7_tx.subscribe(),
                truth_rx: p7_tx.subscribe(),
            },
        ];

        // Overflow sysid 8's capacity-1 truth broadcast by 1 drop; send 1 truth + 1 telemetry for 7.
        let _ = p8_tx.send(truth_tap(8, VehicleDomain::Rover, 2_020_000, 2_000_000));
        let _ = p8_tx.send(truth_tap(8, VehicleDomain::Rover, 2_040_000, 2_000_000));
        let _ = p7_tx.send(truth_tap(
            7,
            VehicleDomain::Quadcopter,
            1_020_000,
            1_000_000,
        ));
        let _ = t7_tx.send(TrunkTapEvent::Telemetry {
            rx_companion_us: 20_000,
            clock_offset_us: Some(1_000_000),
            telemetry: telemetry(1_020_000, VehicleDomain::Quadcopter),
        });
        drop((t7_tx, p7_tx, t8_tx, p8_tx));

        let rec = McapRecorder::new_sitl(Cursor::new(Vec::new()), &[7, 8], 0, 0).unwrap();
        let (cursor, summary) = run_sitl_mcap_recorder(subs_reversed, rec).unwrap();
        assert_eq!(
            summary.vehicles,
            vec![
                VehicleSinkSummary {
                    sysid: 7,
                    data_messages: 2,
                    drop_reports: 0,
                    dropped: 0,
                },
                VehicleSinkSummary {
                    sysid: 8,
                    data_messages: 1,
                    drop_reports: 1,
                    dropped: 1,
                },
            ]
        );
        let buf = cursor.into_inner();
        let msgs = recorded(&buf);
        let truth_8: Vec<_> = msgs
            .iter()
            .filter(|(t, ..)| t == "/sysid/8/sim/truth_pose")
            .collect();
        assert_eq!(truth_8.len(), 1);
        assert_eq!(truth_8[0].3["sysid"], 8);
        let drops_8: Vec<_> = msgs
            .iter()
            .filter(|(t, ..)| t == "/sysid/8/bbnav/recorder_drops")
            .collect();
        assert_eq!(drops_8.len(), 1);
        assert_eq!(drops_8[0].3["dropped"], 1);
        let truth_7: Vec<_> = msgs
            .iter()
            .filter(|(t, ..)| t == "/sysid/7/sim/truth_pose")
            .collect();
        assert_eq!(truth_7.len(), 1);
        assert_eq!(truth_7[0].3["sysid"], 7);
        assert!(
            !msgs
                .iter()
                .any(|(t, ..)| t == "/sysid/7/bbnav/recorder_drops")
        );
        assert_eq!(metadata(&buf, "vehicle:7")["domain"], "Quadcopter");
        assert_eq!(metadata(&buf, "vehicle:8")["domain"], "Rover");

        // 2. Duplicate sysids in McapRecorder::new_sitl are rejected before writing.
        assert!(McapRecorder::new_sitl(Cursor::new(Vec::new()), &[7, 7], 0, 0).is_err());

        // Helper to make a closed empty subscription for a sysid.
        let empty_sub = |sysid: u8| {
            let (ttx, trx) = broadcast::channel::<TrunkTapEvent>(2);
            let (ptx, prx) = broadcast::channel::<SimTruthPoseTap>(2);
            drop((ttx, ptx));
            VehicleTapSubscription {
                sysid,
                trunk_boot_offset_us: 0,
                trunk_rx: trx,
                truth_rx: prx,
            }
        };

        // 3. Wrong cardinality ([7] vs [7, 8] and [7, 8] vs [7]), disjoint IDs ([7, 8] vs [7, 9]),
        //    and duplicate subscription IDs ([7, 7]) are rejected upfront.
        let rec_one = McapRecorder::new_sitl(Cursor::new(Vec::new()), &[7], 0, 0).unwrap();
        assert!(run_sitl_mcap_recorder(vec![empty_sub(7), empty_sub(8)], rec_one).is_err());

        let rec_two = McapRecorder::new_sitl(Cursor::new(Vec::new()), &[7, 8], 0, 0).unwrap();
        assert!(run_sitl_mcap_recorder(vec![empty_sub(7)], rec_two).is_err());

        let rec_disjoint = McapRecorder::new_sitl(Cursor::new(Vec::new()), &[7, 8], 0, 0).unwrap();
        assert!(run_sitl_mcap_recorder(vec![empty_sub(7), empty_sub(9)], rec_disjoint).is_err());

        let rec_dup_sub = McapRecorder::new_sitl(Cursor::new(Vec::new()), &[7, 8], 0, 0).unwrap();
        assert!(run_sitl_mcap_recorder(vec![empty_sub(7), empty_sub(7)], rec_dup_sub).is_err());

        let fg_ctx = Context::new();
        assert!(spawn_sitl_live_forwarder(&fg_ctx, vec![empty_sub(7), empty_sub(7)]).is_err());

        // 4. Inconsistent SimTruthPoseTap.sysid after a valid sample (valid 8 then invalid 7 on
        //    slot 8) fails both MCAP and Foxglove without forwarding the corrupt sample or
        //    reporting Ok.
        let (t8_tx, _) = broadcast::channel::<TrunkTapEvent>(4);
        let (p8_tx, _) = broadcast::channel::<SimTruthPoseTap>(4);
        let mcap_bad_sub = vec![VehicleTapSubscription {
            sysid: 8,
            trunk_boot_offset_us: 0,
            trunk_rx: t8_tx.subscribe(),
            truth_rx: p8_tx.subscribe(),
        }];
        let fg_bad_sub = vec![VehicleTapSubscription {
            sysid: 8,
            trunk_boot_offset_us: 0,
            trunk_rx: t8_tx.subscribe(),
            truth_rx: p8_tx.subscribe(),
        }];
        let _ = p8_tx.send(truth_tap(8, VehicleDomain::Rover, 2_020_000, 2_000_000));
        let _ = p8_tx.send(truth_tap(7, VehicleDomain::Rover, 2_040_000, 2_000_000));
        drop((t8_tx, p8_tx));

        let rec_bad = McapRecorder::new_sitl(Cursor::new(Vec::new()), &[8], 0, 0).unwrap();
        assert!(run_sitl_mcap_recorder(mcap_bad_sub, rec_bad).is_err());

        let bad_ctx = Context::new();
        let bad_sink = LiveTestSink::new(true);
        bad_ctx.add_sink(bad_sink.clone());
        let fg_handle = spawn_sitl_live_forwarder(&bad_ctx, fg_bad_sub).unwrap();
        assert!(fg_handle.join().unwrap().is_err());
        // Only the single valid sysid-8 sample was forwarded; the invalid sysid-7 sample was not.
        assert_eq!(
            bad_sink.gate.lock().unwrap().data_by_sysid.get(&8).copied(),
            Some(1)
        );
        assert!(!bad_sink.gate.lock().unwrap().data_by_sysid.contains_key(&7));

        // 5. Crate-internal SITL server path (BoundFoxgloveServer::start_sitl -> stop_detailed)
        //    surfaces the valid-then-invalid sysid error rather than hiding it behind a zeroed
        //    summary, while the valid-only control returns Ok with count 1.
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            for send_invalid in [false, true] {
                let (t8_tx, _) = broadcast::channel::<TrunkTapEvent>(4);
                let (p8_tx, _) = broadcast::channel::<SimTruthPoseTap>(4);
                let bound = BoundFoxgloveServer::bind("127.0.0.1:0".parse().unwrap())
                    .await
                    .unwrap();
                let live = bound
                    .start_sitl(vec![VehicleTapSubscription {
                        sysid: 8,
                        trunk_boot_offset_us: 0,
                        trunk_rx: t8_tx.subscribe(),
                        truth_rx: p8_tx.subscribe(),
                    }])
                    .unwrap();
                let _ = p8_tx.send(truth_tap(8, VehicleDomain::Rover, 2_020_000, 2_000_000));
                if send_invalid {
                    let _ = p8_tx.send(truth_tap(7, VehicleDomain::Rover, 2_040_000, 2_000_000));
                }
                drop((t8_tx, p8_tx));
                let res = live.stop_detailed().await;
                if send_invalid {
                    let err = res.expect_err("valid-then-invalid must fail stop_detailed");
                    assert!(
                        err.contains("truth pose sysid 7 does not match Foxglove slot sysid 8"),
                        "{err}"
                    );
                } else {
                    let summary = res.expect("valid-only control must succeed");
                    assert_eq!(summary.total.messages, 1);
                    assert_eq!(summary.vehicles[0].data_messages, 1);
                }
            }
        });

        // 6. A panic inside a local drain task wakes idle sibling tasks and propagates instead of
        //    being swallowed as success.
        struct PanickingSink;
        impl MultiVehicleSink for PanickingSink {
            fn on_trunk(&mut self, _: usize, _: u64, _: &TrunkTapEvent) -> bool {
                panic!("synthetic sink panic");
            }
            fn on_truth(&mut self, _: usize, _: &SimTruthPoseTap) -> bool {
                true
            }
            fn on_lag(&mut self, _: usize, _: u64) -> bool {
                true
            }
        }
        let (idle_ttx, idle_trx) = broadcast::channel::<TrunkTapEvent>(2);
        let (idle_ptx, idle_prx) = broadcast::channel::<SimTruthPoseTap>(2);
        let (panic_ttx, panic_trx) = broadcast::channel::<TrunkTapEvent>(2);
        let (panic_ptx, panic_prx) = broadcast::channel::<SimTruthPoseTap>(2);
        let _ = panic_ttx.send(TrunkTapEvent::Telemetry {
            rx_companion_us: 1_000,
            clock_offset_us: None,
            telemetry: telemetry(1_000, VehicleDomain::Rover),
        });
        let panic_result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            drain_vehicle_subscriptions(
                vec![
                    (
                        0,
                        VehicleTapSubscription {
                            sysid: 1,
                            trunk_boot_offset_us: 0,
                            trunk_rx: idle_trx,
                            truth_rx: idle_prx,
                        },
                    ),
                    (
                        1,
                        VehicleTapSubscription {
                            sysid: 2,
                            trunk_boot_offset_us: 0,
                            trunk_rx: panic_trx,
                            truth_rx: panic_prx,
                        },
                    ),
                ],
                PanickingSink,
            );
        }));
        drop((idle_ttx, idle_ptx, panic_ttx, panic_ptx));
        assert!(panic_result.is_err(), "local task panic must propagate");
    }
}
