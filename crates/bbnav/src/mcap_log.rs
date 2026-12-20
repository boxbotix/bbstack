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

// shortcut: no SITL ground-truth channel, add `/sim/truth_pose` when `bbnav sitl` gains recording (#107)

use std::collections::BTreeMap;
use std::io::{Seek, Write};
use std::net::SocketAddr;
use std::sync::Arc;

use bbwire::{
    CompanionCommand, CompanionMode, ControlAuthority, ImuTelemetry, LeggedJointTargets,
    MAX_JOINTS, McuTelemetry, ParamLoadStatus, VehicleDomain, WIRE_SCHEMA_HASH,
};
use foxglove::{
    Context, FoxgloveError, PartialMetadata, RawChannel, Schema, WebSocketServer,
    WebSocketServerHandle,
};
use mcap::records::MessageHeader;
use mcap::{McapError, WriteOptions, Writer};
use schemars::JsonSchema;
use serde::Serialize;
use tokio::sync::broadcast::{self, error::RecvError};

use crate::trunk::{
    LinkHealthState, PolicyActionTap, PolicyObservationTap, TrunkHealthSnapshot, TrunkTapEvent,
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

/// Per-axis decoded true-joint targets carried inside `/companion/command` for
/// [`CompanionMode::LeggedJointTargets`].
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct LeggedJointTargetsRecord {
    pub active_mask: u16,
    pub pos_rad: [f32; MAX_JOINTS],
    pub vel_rad_s: [f32; MAX_JOINTS],
    pub trq_nm: [f32; MAX_JOINTS],
    pub kp_scale: [f32; MAX_JOINTS],
    pub kd_scale: [f32; MAX_JOINTS],
}

impl From<&LeggedJointTargets> for LeggedJointTargetsRecord {
    fn from(t: &LeggedJointTargets) -> Self {
        Self {
            active_mask: t.active_mask,
            pos_rad: t.pos_rad(),
            vel_rad_s: t.vel_rad_s(),
            trq_nm: t.trq_nm(),
            kp_scale: t.kp_scale_f32(),
            kd_scale: t.kd_scale_f32(),
        }
    }
}

/// One `/companion/command` message: a sent [`CompanionCommand`] with its velocity setpoint
/// flattened (null for modes without one, or for a non-finite value) and decoded per-axis
/// [`LeggedJointTargetsRecord`] when `mode` is `LeggedJointTargets`.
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
    pub legged_targets: Option<LeggedJointTargetsRecord>,
    pub clock_offset_us: Option<i64>,
}

impl CompanionCommandRecord {
    #[must_use]
    pub fn new(c: &CompanionCommand, clock_offset_us: Option<i64>) -> Self {
        let (mode, vel, legged_targets) = match c.mode {
            CompanionMode::Disarmed => (CommandModeRecord::Disarmed, None, None),
            CompanionMode::HoldPosition => (CommandModeRecord::HoldPosition, None, None),
            CompanionMode::LeggedJointTargets(ref targets) => (
                CommandModeRecord::LeggedJointTargets,
                None,
                Some(LeggedJointTargetsRecord::from(targets)),
            ),
            CompanionMode::BellyFlopPerch => (CommandModeRecord::BellyFlopPerch, None, None),
            CompanionMode::TeleopVelocity {
                vx_m_s,
                vy_m_s,
                vz_m_s,
                yaw_rate_rad_s,
            } => (
                CommandModeRecord::TeleopVelocity,
                Some([vx_m_s, vy_m_s, vz_m_s, yaw_rate_rad_s]),
                None,
            ),
            CompanionMode::AutonomousVelocity {
                vx_m_s,
                vy_m_s,
                vz_m_s,
                yaw_rate_rad_s,
            } => (
                CommandModeRecord::AutonomousVelocity,
                Some([vx_m_s, vy_m_s, vz_m_s, yaw_rate_rad_s]),
                None,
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
            legged_targets,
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

/// The six recorded channels in a fixed order; [`EncodedMessage::channel`] indexes it.
#[must_use]
pub fn channel_specs() -> [ChannelSpec; 6] {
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
    ]
}

const CH_TELEMETRY: usize = 0;
const CH_COMMAND: usize = 1;
const CH_HEALTH: usize = 2;
const CH_DROPS: usize = 3;
const CH_POLICY_OBSERVATION: usize = 4;
const CH_POLICY_ACTION: usize = 5;

/// A tap item serialized for one channel.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EncodedMessage {
    /// Index into [`channel_specs`].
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

fn us_to_ns(us: u64) -> u64 {
    us.saturating_mul(1_000)
}

fn to_json<T: Serialize>(record: &T) -> Vec<u8> {
    serde_json::to_vec(record).expect("record types serialize to JSON")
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

/// Writes tap items to an `.mcap` stream. File I/O is blocking: run it on a blocking thread
/// ([`run_mcap_recorder`]), never on a trunk task.
pub struct McapRecorder<W: Write + Seek> {
    writer: Writer<W>,
    channel_ids: [u16; 6],
    sequence: u32,
    summary: RecorderSummary,
    last_log_time_ns: u64,
    sysid: u8,
    domain: Option<VehicleDomain>,
    peer_build_id: Option<u64>,
}

impl<W: Write + Seek> McapRecorder<W> {
    /// Starts a recording and writes the `clock` metadata record pairing `wall_clock_unix_ns`
    /// with `start_companion_us` on the trunk's monotonic clock.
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
        let mut writer = WriteOptions::new()
            .compression(Some(mcap::Compression::Zstd))
            // Small chunks bound what an abrupt stop loses and how long a disk fault stays
            // unnoticed: about 0.5 s of 250 Hz telemetry plus health per chunk.
            .chunk_size(Some(RECORDER_CHUNK_BYTES))
            .profile("")
            .library(concat!("bbnav/", env!("CARGO_PKG_VERSION")))
            .create(w)?;
        let mut channel_ids = [0u16; 6];
        for (slot, spec) in channel_ids.iter_mut().zip(channel_specs()) {
            let schema_id = writer.add_schema(spec.schema_name, "jsonschema", &spec.schema_json)?;
            *slot = writer.add_channel(schema_id, spec.topic, "json", &BTreeMap::new())?;
        }
        writer.write_metadata(&mcap::records::Metadata {
            name: "clock".to_string(),
            metadata: BTreeMap::from([
                (
                    "wall_clock_unix_ns".to_string(),
                    wall_clock_unix_ns.to_string(),
                ),
                (
                    "companion_monotonic_ns".to_string(),
                    us_to_ns(start_companion_us).to_string(),
                ),
                (
                    "log_time".to_string(),
                    "companion monotonic ns since trunk start".to_string(),
                ),
                (
                    "publish_time".to_string(),
                    "MCU time mapped onto the companion clock by the ClockSync offset when locked, else log_time".to_string(),
                ),
            ]),
        })?;
        Ok(Self {
            writer,
            channel_ids,
            sequence: 0,
            summary: RecorderSummary::default(),
            last_log_time_ns: us_to_ns(start_companion_us),
            sysid,
            domain: None,
            peer_build_id: None,
        })
    }

    fn write_encoded(&mut self, msg: &EncodedMessage) -> Result<(), McapError> {
        self.sequence = self.sequence.wrapping_add(1);
        self.writer.write_to_known_channel(
            &MessageHeader {
                channel_id: self.channel_ids[msg.channel],
                sequence: self.sequence,
                log_time: msg.log_time_ns,
                publish_time: msg.publish_time_ns,
            },
            &msg.data,
        )?;
        self.summary.messages += 1;
        self.last_log_time_ns = self.last_log_time_ns.max(msg.log_time_ns);
        Ok(())
    }

    /// Records one tap item on its channel.
    ///
    /// # Errors
    /// Returns the underlying [`McapError`] on a write failure.
    pub fn record(&mut self, event: &TrunkTapEvent) -> Result<(), McapError> {
        match event {
            TrunkTapEvent::Telemetry { telemetry, .. } => {
                if telemetry.param_status == ParamLoadStatus::Loaded
                    && let Some(domain) = telemetry.domain
                {
                    self.domain.get_or_insert(domain);
                }
            }
            TrunkTapEvent::Health { health, .. } => {
                if let Some(id) = health.peer_build_id {
                    self.peer_build_id.get_or_insert(id);
                }
            }
            TrunkTapEvent::CommandSent { .. }
            | TrunkTapEvent::PolicyObservation(_)
            | TrunkTapEvent::PolicyAction(_) => {}
        }
        self.write_encoded(&encode_tap_event(event))
    }

    /// Records that this recorder lost `dropped` tap items, stamped at the latest `log_time` seen
    /// so the drops channel stays monotonic.
    ///
    /// # Errors
    /// Returns the underlying [`McapError`] on a write failure.
    pub fn record_dropped(&mut self, dropped: u64) -> Result<(), McapError> {
        self.summary.dropped += dropped;
        let msg = encode_drops("mcap", self.last_log_time_ns, dropped, self.summary.dropped);
        self.write_encoded(&msg)
    }

    /// Writes the `vehicle` metadata record and the MCAP summary and footer.
    ///
    /// # Errors
    /// Returns the underlying [`McapError`] if metadata or the summary cannot be written.
    pub fn finish(mut self) -> Result<(W, RecorderSummary), McapError> {
        let mut vehicle = BTreeMap::from([
            ("sysid".to_string(), self.sysid.to_string()),
            (
                "wire_schema_hash".to_string(),
                format!("{WIRE_SCHEMA_HASH:08x}"),
            ),
            (
                "bbnav_version".to_string(),
                env!("CARGO_PKG_VERSION").to_string(),
            ),
        ]);
        if let Some(domain) = self.domain {
            vehicle.insert("domain".to_string(), format!("{domain:?}"));
        }
        if let Some(id) = self.peer_build_id {
            vehicle.insert("peer_build_id".to_string(), format!("{id:016x}"));
        }
        self.writer.write_metadata(&mcap::records::Metadata {
            name: "vehicle".to_string(),
            metadata: vehicle,
        })?;
        self.writer.finish()?;
        Ok((self.writer.into_inner(), self.summary))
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

/// A running read-only Foxglove WebSocket server and the thread forwarding the tap into it.
pub struct FoxgloveLive {
    server: WebSocketServerHandle,
    forwarder: std::thread::JoinHandle<RecorderSummary>,
}

impl FoxgloveLive {
    /// The bound TCP port (useful when listening on port `0`).
    #[must_use]
    pub fn port(&self) -> u16 {
        self.server.port()
    }

    /// Stops the server and returns what the forwarder sent and lost. The forwarder ends when
    /// every tap sender is dropped, so shut the trunk down first.
    pub async fn stop(self) -> RecorderSummary {
        let forwarder = self.forwarder;
        let summary = tokio::task::spawn_blocking(move || forwarder.join())
            .await
            .ok()
            .and_then(Result::ok)
            .unwrap_or_default();
        self.server.stop().wait().await;
        summary
    }
}

/// Registers the four recorded channels on `ctx` and forwards `rx` into them from a dedicated OS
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
    let mut channels: Vec<Arc<RawChannel>> = Vec::with_capacity(6);
    for spec in channel_specs() {
        channels.push(
            ctx.channel_builder(spec.topic)
                .message_encoding("json")
                .schema(Schema::new(
                    spec.schema_name,
                    "jsonschema",
                    spec.schema_json,
                ))
                .build_raw()?,
        );
    }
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

/// Starts a Foxglove WebSocket server on `addr` advertising the four recorded channels with
/// their `jsonschema` schemas and no client capabilities (no publish, parameters or services),
/// and forwards `rx` into it ([`spawn_live_forwarder`]). The server queues a bounded backlog per
/// client and drops a slow client's oldest messages rather than wait.
///
/// # Errors
/// Returns [`FoxgloveError`] if the listener cannot bind or a channel cannot be created.
pub async fn start_foxglove_live(
    addr: SocketAddr,
    rx: broadcast::Receiver<TrunkTapEvent>,
) -> Result<FoxgloveLive, FoxgloveError> {
    let ctx = Context::new();
    let server = WebSocketServer::new()
        .name("bbnav")
        .context(&ctx)
        .bind(addr.ip().to_string(), addr.port())
        .start()
        .await?;
    let forwarder = spawn_live_forwarder(&ctx, rx)?;
    Ok(FoxgloveLive { server, forwarder })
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
}
