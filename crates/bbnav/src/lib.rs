// SPDX-License-Identifier: Apache-2.0 OR MIT

pub mod bblink_ipc;
pub mod dxl_u2d2;
pub mod mavlink;
pub mod mavlink_udp;
pub mod mcap_log;
pub mod mission;
pub mod policy;
pub mod power;
pub mod sitl;
pub mod soak;
pub mod trunk;

pub use bbdrv::ina238::PowerTelemetry;
pub use dxl_u2d2::{
    BIPED_JOINT_MASK, BIPED_SERVO_COUNT, BIPED_SERVO_IDS, BipedU2d2Controller, DXL_U2D2_PERIOD_US,
    DXL_U2D2_RX_DEADLINE_US, DXL_U2D2_SHUTDOWN_TIMEOUT_US, FTDI_REQUIRED_LATENCY_MS,
    LINUX_FTDI_SYSFS_ROOT, TrunkDxlU2d2Task, U2d2Error, build_u2d2_serial_port_builder,
    joint_bus_to_wire_telemetry, open_u2d2_serial, spawn_u2d2_jointbus_io, start_trunk_dxl_u2d2,
    supervisor_phase_label, verify_or_set_ftdi_latency_timer, xl430_read_to_joint_bus_telemetry,
};
pub use power::{DEFAULT_POWER_I2C_DEV, DEFAULT_POWER_POLL_INTERVAL_US, Ina238Bus, Ina238Monitor};

pub use bblink_ipc::{
    BblinkClientKey, BblinkCmdReject, BblinkRejectReason, BblinkSupervisoryCmd,
    BblinkTeleopArbiter, BblinkVelocityCmd, LeggedTeleopPosture, TrunkBblinkTask,
    body_frd_to_local_ned_xy, host_monotonic_us, load_0600_client_key, local_ned_to_body_frd_xy,
    parse_pubkey_hex, start_trunk_bblink_ipc, start_trunk_bblink_ipc_with_clock_offset,
    start_trunk_bblink_ipc_with_host_offset,
};
pub use mavlink::{
    AttitudeObservation, AutopilotVersionMsg, BBSTACK_CUSTOM_MODE_MAGIC, BindPolicyError,
    CRC_EXTRA_AUTOPILOT_VERSION, CRC_EXTRA_MISSION_ACK, CRC_EXTRA_MISSION_CLEAR_ALL,
    CRC_EXTRA_MISSION_COUNT, CRC_EXTRA_MISSION_CURRENT, CRC_EXTRA_MISSION_ITEM_INT,
    CRC_EXTRA_MISSION_ITEM_REACHED, CRC_EXTRA_MISSION_REQUEST_INT, CRC_EXTRA_MISSION_REQUEST_LIST,
    CRC_EXTRA_PARAM_REQUEST_LIST, CRC_EXTRA_PARAM_REQUEST_READ, CRC_EXTRA_PARAM_SET,
    CRC_EXTRA_PARAM_VALUE, CompanionModeKind, CustomMode, CustomModeError,
    DEFAULT_MAVLINK_UDP_BIND, EdgeIngress, EdgeStateInput, GlobalPositionSample, GroundContact,
    HealthFlags, InboundOutcome, LinkTier, LocalPositionSample, MAV_AUTOPILOT_GENERIC,
    MAV_CMD_COMPONENT_ARM_DISARM, MAV_CMD_DO_PAUSE_CONTINUE, MAV_CMD_DO_SET_MISSION_CURRENT,
    MAV_CMD_DO_SET_MODE, MAV_CMD_MISSION_START, MAV_CMD_NAV_LOITER_UNLIM, MAV_CMD_NAV_WAYPOINT,
    MAV_CMD_REQUEST_MESSAGE, MAV_CMD_RUN_PREARM_CHECKS, MAV_CMD_USER_1, MAV_COMP_ID_AUTOPILOT1,
    MAV_FRAME_BODY_NED, MAV_FRAME_GLOBAL_INT, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
    MAV_FRAME_LOCAL_NED, MAV_MISSION_ACCEPTED, MAV_MISSION_DENIED, MAV_MISSION_ERROR,
    MAV_MISSION_INVALID, MAV_MISSION_INVALID_PARAM1, MAV_MISSION_INVALID_PARAM2,
    MAV_MISSION_INVALID_PARAM3, MAV_MISSION_INVALID_PARAM4, MAV_MISSION_INVALID_PARAM5_X,
    MAV_MISSION_INVALID_PARAM6_Y, MAV_MISSION_INVALID_PARAM7, MAV_MISSION_INVALID_SEQUENCE,
    MAV_MISSION_NO_SPACE, MAV_MISSION_OPERATION_CANCELLED, MAV_MISSION_TYPE_ALL,
    MAV_MISSION_TYPE_FENCE, MAV_MISSION_TYPE_MISSION, MAV_MISSION_TYPE_RALLY,
    MAV_MISSION_UNSUPPORTED, MAV_MISSION_UNSUPPORTED_FRAME, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    MAV_MODE_FLAG_SAFETY_ARMED, MAV_PARAM_TYPE_INT8, MAV_PARAM_TYPE_INT16, MAV_PARAM_TYPE_INT32,
    MAV_PARAM_TYPE_INT64, MAV_PARAM_TYPE_REAL32, MAV_PARAM_TYPE_REAL64, MAV_PARAM_TYPE_UINT8,
    MAV_PARAM_TYPE_UINT16, MAV_PARAM_TYPE_UINT32, MAV_PARAM_TYPE_UINT64,
    MAV_PROTOCOL_CAPABILITY_COMMAND_INT, MAV_PROTOCOL_CAPABILITY_COMPASS_CALIBRATION,
    MAV_PROTOCOL_CAPABILITY_FLIGHT_TERMINATION, MAV_PROTOCOL_CAPABILITY_FTP,
    MAV_PROTOCOL_CAPABILITY_MAVLINK2, MAV_PROTOCOL_CAPABILITY_MISSION_FENCE,
    MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT, MAV_PROTOCOL_CAPABILITY_MISSION_INT,
    MAV_PROTOCOL_CAPABILITY_MISSION_RALLY, MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE,
    MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST, MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET,
    MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT,
    MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED, MAV_PROTOCOL_CAPABILITY_TERRAIN,
    MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED, MAV_RESULT_FAILED, MAV_RESULT_TEMPORARILY_REJECTED,
    MAV_RESULT_UNSUPPORTED, MAV_SYS_STATUS_PREARM_CHECK, MAV_SYS_STATUS_SENSOR_3D_ACCEL,
    MAV_SYS_STATUS_SENSOR_3D_GYRO, MAV_SYS_STATUS_SENSOR_RC_RECEIVER, MAV_TYPE_GCS,
    MAV_TYPE_GROUND_ROVER, MAV_TYPE_QUADROTOR, MAV_TYPE_SURFACE_BOAT, MAVLINK_IFLAG_SIGNED,
    MAVLINK_NETWORK_BIND_FLAG, MAVLINK_STREAM_MAX_BATCH_BYTES, MAVLINK_V2_MAGIC,
    MAX_IMU_SAMPLE_AGE_US, MAX_PARAM_ID_LEN, MAX_SYS_STATUS_LOAD_DPERCENT, MISSION_STATE_ACTIVE,
    MISSION_STATE_COMPLETE, MISSION_STATE_NO_MISSION, MISSION_STATE_NOT_STARTED,
    MISSION_STATE_PAUSED, MISSION_STATE_UNKNOWN, MSG_ID_AUTOPILOT_VERSION, MSG_ID_MISSION_ACK,
    MSG_ID_MISSION_CLEAR_ALL, MSG_ID_MISSION_COUNT, MSG_ID_MISSION_CURRENT,
    MSG_ID_MISSION_ITEM_INT, MSG_ID_MISSION_ITEM_REACHED, MSG_ID_MISSION_REQUEST_INT,
    MSG_ID_MISSION_REQUEST_LIST, MSG_ID_PARAM_REQUEST_LIST, MSG_ID_PARAM_REQUEST_READ,
    MSG_ID_PARAM_SET, MSG_ID_PARAM_VALUE, MainloopLoad, MavlinkEdgeAdapter, MavlinkError,
    MavlinkFrame, MavlinkMessage, MavlinkSigningKey, MavlinkStreamParser, MavlinkUdpBind,
    MissionAckMsg, MissionClearAllMsg, MissionCountMsg, MissionCurrentMsg, MissionItemIntMsg,
    MissionItemReachedMsg, MissionRequestIntMsg, MissionRequestListMsg,
    POSITION_TARGET_VELOCITY_YAW_RATE_MASK, ParamRequestListMsg, ParamRequestReadMsg, ParamSetMsg,
    ParamValueMsg, ReceivedFrame, SignatureTrailer, SignedPart, SigningKeyError,
    SitlFaultDirective, bind_mavlink_udp, decode_custom_mode, decode_frame, decode_received,
    decode_vehicle_heartbeat, encode_custom_mode, encode_frame, encode_vehicle_heartbeat,
    signing_timestamp_from_unix_us,
};
pub use mavlink_udp::{MAVLINK_EDGE_PERIOD_US, TrunkMavlinkEdge, start_trunk_mavlink_udp};
pub use mission::{
    BOAT_DEFAULT_ACCEPT_RADIUS_M, BOAT_DEFAULT_CRUISE_SPEED_M_S, MAX_ACCEPT_RADIUS_OVERRIDE_M,
    MAX_MISSION_ITEMS, MIN_ACCEPT_RADIUS_OVERRIDE_M, MISSION_CURRENT_EMPTY_TOTAL,
    MISSION_CURRENT_INTERVAL_US, MISSION_UPLOAD_RETRY_INTERVAL_US, MISSION_UPLOAD_TIMEOUT_US,
    MissionController, MissionRunnerState, ROVER_DEFAULT_ACCEPT_RADIUS_M,
    ROVER_DEFAULT_CRUISE_SPEED_M_S, StoredWaypoint, domain_guidance_defaults,
    effective_accept_radius_m, project_waypoint_ne_m, pure_pursuit_velocity_ne,
    validate_mission_item,
};
pub use policy::{
    POLICY_FEEDBACK_BUDGET_US, POLICY_MAX_JOINTS, POLICY_PERIOD_US, PolicySupervisor,
    PolicyTickOutcome, PolicyTickReject, StampedTwist, TrunkPolicyTask, resolve_twist,
    start_trunk_policy, validate_feedback_at, validate_feedback_with_clock_at,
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
    JointClockDomain, JointTelemetryTap, LinkHealthState, MAX_INFLIGHT_PINGS, PolicyActionTap,
    PolicyObservationTap, StagedCommandSnapshot, TrunkCommandHandle, TrunkConfig, TrunkError,
    TrunkHealthSnapshot, TrunkRunOutcome, TrunkStateObservation, TrunkTapEvent,
    build_serial_port_builder, drive_trunk_until_exit, drive_trunk_until_exit_or,
    drive_trunk_until_exit_with_pre_shutdown, open_serial_trunk, parse_trunk_args,
    spawn_companion_trunk_io, spawn_companion_trunk_io_with_power,
    spawn_companion_trunk_io_with_tx_discard, spawn_serial_trunk, spawn_serial_trunk_stream,
};
