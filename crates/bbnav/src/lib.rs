// SPDX-License-Identifier: Apache-2.0 OR MIT

pub mod bblink_ipc;
pub mod mavlink;
pub mod mavlink_udp;
pub mod mcap_log;
pub mod policy;
pub mod power;
pub mod sitl;
pub mod soak;
pub mod trunk;

pub use bbdrv::ina238::PowerTelemetry;
pub use power::{DEFAULT_POWER_I2C_DEV, DEFAULT_POWER_POLL_INTERVAL_US, Ina238Bus, Ina238Monitor};

pub use bblink_ipc::{
    BblinkClientKey, BblinkCmdReject, BblinkRejectReason, BblinkSupervisoryCmd,
    BblinkTeleopArbiter, BblinkVelocityCmd, LeggedTeleopPosture, TrunkBblinkTask,
    body_frd_to_local_ned_xy, host_monotonic_us, load_0600_client_key, local_ned_to_body_frd_xy,
    parse_pubkey_hex, start_trunk_bblink_ipc, start_trunk_bblink_ipc_with_clock_offset,
    start_trunk_bblink_ipc_with_host_offset,
};
pub use mavlink::{
    AttitudeObservation, BBSTACK_CUSTOM_MODE_MAGIC, BindPolicyError, CompanionModeKind, CustomMode,
    CustomModeError, DEFAULT_MAVLINK_UDP_BIND, EdgeIngress, EdgeStateInput, GlobalPositionSample,
    GroundContact, HealthFlags, InboundOutcome, LinkTier, LocalPositionSample,
    MAV_AUTOPILOT_GENERIC, MAV_CMD_COMPONENT_ARM_DISARM, MAV_CMD_DO_SET_MODE,
    MAV_CMD_NAV_LOITER_UNLIM, MAV_CMD_USER_1, MAV_COMP_ID_AUTOPILOT1, MAV_FRAME_BODY_NED,
    MAV_FRAME_LOCAL_NED, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MAV_MODE_FLAG_SAFETY_ARMED,
    MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED, MAV_RESULT_UNSUPPORTED, MAV_TYPE_GCS,
    MAV_TYPE_GROUND_ROVER, MAV_TYPE_QUADROTOR, MAV_TYPE_SURFACE_BOAT, MAVLINK_IFLAG_SIGNED,
    MAVLINK_NETWORK_BIND_FLAG, MAVLINK_STREAM_MAX_BATCH_BYTES, MAVLINK_V2_MAGIC,
    MAX_IMU_SAMPLE_AGE_US, MAX_SYS_STATUS_LOAD_DPERCENT, MainloopLoad, MavlinkEdgeAdapter,
    MavlinkError, MavlinkFrame, MavlinkMessage, MavlinkSigningKey, MavlinkStreamParser,
    MavlinkUdpBind, POSITION_TARGET_VELOCITY_YAW_RATE_MASK, ReceivedFrame, SignatureTrailer,
    SignedPart, SigningKeyError, SitlFaultDirective, bind_mavlink_udp, decode_custom_mode,
    decode_frame, decode_received, decode_vehicle_heartbeat, encode_custom_mode, encode_frame,
    encode_vehicle_heartbeat, signing_timestamp_from_unix_us,
};
pub use mavlink_udp::{MAVLINK_EDGE_PERIOD_US, TrunkMavlinkEdge, start_trunk_mavlink_udp};
pub use policy::{
    POLICY_FEEDBACK_BUDGET_US, POLICY_MAX_JOINTS, POLICY_PERIOD_US, PolicySupervisor,
    PolicyTickOutcome, PolicyTickReject, StampedTwist, TrunkPolicyTask, resolve_twist,
    start_trunk_policy, validate_feedback_at,
};
pub use soak::{
    BlackoutCycleBracket, BracketRejectReason, CampaignReport, DEFAULT_HITL_BLACKOUT_INTERVAL_S,
    DEFAULT_HITL_BLACKOUT_MS, DEFAULT_HITL_DURATION_S, DEFAULT_HITL_MAX_LOOP_DT_US,
    DEFAULT_HITL_RECOVERY_TIMEOUT_MS, DEFAULT_HITL_REPORT_INTERVAL_S, DEFAULT_HITL_WARMUP_S,
    HitlSoakConfig, HitlSoakSummary, MCU_TELEMETRY_TICKS, MIN_HITL_BLACKOUT_MS,
    MIN_HITL_MAX_LOOP_DT_US, SimulatedLink, SoakConfig, SoakRxChunk, SoakSummary, SoakTransport,
    TELEMETRY_STALE_TIMEOUT_US, format_hitl_soak_summary, parse_hitl_soak_args, parse_soak_args,
    run_fault_campaign, run_hitl_soak, run_soak, validate_blackout_bracket,
};
pub use trunk::{
    ARM_INTENT_MAX_COMPANION_AGE_US, ArmRequestIntent, ClockSyncBounds, CompanionTrunkCore,
    CompanionTrunkHandle, DEFAULT_COMMAND_INTERVAL_US, DEFAULT_PING_INTERVAL_US,
    DEFAULT_SERIAL_PORT, DEFAULT_SYSID, DEFAULT_TAP_CAPACITY, DEFAULT_WRITE_TIMEOUT_US,
    LinkHealthState, MAX_INFLIGHT_PINGS, PolicyActionTap, PolicyObservationTap, TrunkCommandHandle,
    TrunkConfig, TrunkError, TrunkHealthSnapshot, TrunkRunOutcome, TrunkStateObservation,
    TrunkTapEvent, build_serial_port_builder, drive_trunk_until_exit, drive_trunk_until_exit_or,
    open_serial_trunk, parse_trunk_args, spawn_companion_trunk_io,
    spawn_companion_trunk_io_with_tx_discard, spawn_serial_trunk, spawn_serial_trunk_stream,
};
