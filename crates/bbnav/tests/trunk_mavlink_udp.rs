// SPDX-License-Identifier: Apache-2.0 OR MIT

//! End-to-end host integration tests for `bbnav trunk --mavlink-udp` (`LinkTier::DirectBench`,
//! `#106`) over `tokio::io::duplex` against `bbwire::McuTrunkEndpoint` and `bbcore::CommandMux`.

use bbcore::{CommandMux, MuxCommand, RcPolicy};
use bbnav::mavlink::{
    AutopilotVersionMsg, CommandLongMsg, HeartbeatMsg, MAV_CMD_COMPONENT_ARM_DISARM,
    MAV_CMD_DO_SET_MODE, MAV_CMD_REQUEST_MESSAGE, MAV_CMD_USER_1, MAV_COMP_ID_AUTOPILOT1,
    MAV_FRAME_BODY_NED, MAV_FRAME_LOCAL_NED, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    MAV_PROTOCOL_CAPABILITY_MAVLINK2, MAV_PROTOCOL_CAPABILITY_MISSION_INT,
    MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST,
    MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED,
    MAV_SEVERITY_WARNING, MAV_TYPE_GCS, MavlinkFrame, MavlinkMessage, MavlinkStreamParser,
    MavlinkUdpBind, POSITION_TARGET_VELOCITY_YAW_RATE_MASK, ParamRequestListMsg,
    ParamRequestReadMsg, ParamSetMsg, ParamValueMsg, SetPositionTargetLocalNedMsg,
    decode_vehicle_heartbeat, encode_frame,
};
use bbnav::{
    EdgeIngress, LinkHealthState, LinkTier, TrunkConfig, spawn_companion_trunk_io,
    start_trunk_mavlink_udp,
};
use bbwire::{
    CompanionCommand, CompanionFrame, CompanionFrameDecoder, CompanionMode, ControlAuthority,
    HelloFrame, ImuTelemetry, MAX_COBS_BODY_LEN, MAX_WIRE_FRAME_LEN, McuFrame, McuTelemetry,
    McuTrunkEndpoint, ParamLoadStatus, ParamSnapshot, ParamSnapshotValues, PingFrame,
    VehicleDomain, decode_companion_frame, encode_companion_frame, encode_mcu_frame,
};
use std::net::SocketAddr;
use std::pin::Pin;
use std::sync::{Arc, Mutex};
use std::task::{Context, Poll, Waker};
use std::time::Duration;
use tokio::io::{AsyncReadExt, AsyncWrite, AsyncWriteExt, DuplexStream};
use tokio::net::UdpSocket;
use tokio::sync::watch;
use tokio::time::{Instant, timeout};

const ROVER_HOLD_MODE_WORD: f32 = 0xB100_1300_u32 as f32;
const QUAD_HOLD_MODE_WORD: f32 = 0xB100_0300_u32 as f32;

fn gcs_frame(message: MavlinkMessage) -> Vec<u8> {
    encode_frame(&MavlinkFrame {
        sequence: 0,
        system_id: 255,
        component_id: 190,
        message,
    })
    .expect("valid MAVLink v2 frame")
}

fn gcs_heartbeat() -> Vec<u8> {
    gcs_frame(MavlinkMessage::Heartbeat(HeartbeatMsg {
        custom_mode: 0,
        mav_type: MAV_TYPE_GCS,
        autopilot: 8,
        base_mode: 0,
        system_status: 4,
        mavlink_version: 3,
    }))
}

fn do_set_mode_frame(target_system: u8, mode_word: f32) -> Vec<u8> {
    gcs_frame(MavlinkMessage::CommandLong(CommandLongMsg {
        target_system,
        target_component: MAV_COMP_ID_AUTOPILOT1,
        command: MAV_CMD_DO_SET_MODE,
        confirmation: 0,
        param1: f32::from(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
        param2: mode_word,
        param3: 0.0,
        param4: 0.0,
        param5: 0.0,
        param6: 0.0,
        param7: 0.0,
    }))
}

fn arm_disarm_frame(target_system: u8, arm: f32) -> Vec<u8> {
    gcs_frame(MavlinkMessage::CommandLong(CommandLongMsg {
        target_system,
        target_component: MAV_COMP_ID_AUTOPILOT1,
        command: MAV_CMD_COMPONENT_ARM_DISARM,
        confirmation: 0,
        param1: arm,
        param2: 0.0,
        param3: 0.0,
        param4: 0.0,
        param5: 0.0,
        param6: 0.0,
        param7: 0.0,
    }))
}

fn user1_fault_frame(target_system: u8) -> Vec<u8> {
    gcs_frame(MavlinkMessage::CommandLong(CommandLongMsg {
        target_system,
        target_component: MAV_COMP_ID_AUTOPILOT1,
        command: MAV_CMD_USER_1,
        confirmation: 0,
        param1: 100.0,
        param2: -1.0,
        param3: 0.0,
        param4: 0.0,
        param5: -1.0,
        param6: 0.0,
        param7: 0.0,
    }))
}

fn velocity_setpoint_frame(target_system: u8, coordinate_frame: u8, vx: f32) -> Vec<u8> {
    gcs_frame(MavlinkMessage::SetPositionTargetLocalNed(
        SetPositionTargetLocalNedMsg {
            time_boot_ms: 0,
            target_system,
            target_component: MAV_COMP_ID_AUTOPILOT1,
            coordinate_frame,
            type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
            x: 0.0,
            y: 0.0,
            z: 0.0,
            vx,
            vy: 0.0,
            vz: 0.0,
            afx: 0.0,
            afy: 0.0,
            afz: 0.0,
            yaw: 0.0,
            yaw_rate: 0.0,
        },
    ))
}

async fn recv_matching<F, T>(sock: &UdpSocket, deadline: Duration, mut pred: F) -> Option<T>
where
    F: FnMut(&MavlinkFrame) -> Option<T>,
{
    let mut buf = [0u8; 4096];
    let end = Instant::now() + deadline;
    while let Some(rem) = end.checked_duration_since(Instant::now()) {
        let Ok(Ok((n, _))) = timeout(rem, sock.recv_from(&mut buf)).await else {
            break;
        };
        for frame in MavlinkStreamParser::new()
            .push_bytes(&buf[..n])
            .into_iter()
            .flatten()
        {
            if let Some(found) = pred(&frame) {
                return Some(found);
            }
        }
    }
    None
}

async fn send_and_expect_ack(
    sock: &UdpSocket,
    dest: SocketAddr,
    frame_bytes: &[u8],
    command: u16,
    expected_result: u8,
) {
    sock.send_to(frame_bytes, dest).await.unwrap();
    let got = recv_matching(sock, Duration::from_secs(2), |f| match &f.message {
        MavlinkMessage::CommandAck(ack) if ack.command == command => Some(ack.result),
        _ => None,
    })
    .await
    .unwrap_or_else(|| panic!("timed out waiting for COMMAND_ACK for command {command}"));
    assert_eq!(
        got, expected_result,
        "unexpected COMMAND_ACK result for command {command}"
    );
}

fn make_telemetry(
    uptime_us: u64,
    domain: Option<VehicleDomain>,
    param_status: ParamLoadStatus,
    authority: ControlAuthority,
) -> McuTelemetry {
    McuTelemetry {
        uptime_us,
        domain,
        param_status,
        active_authority: authority,
        armed: false,
        arm_blockers: 0,
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        imu: ImuTelemetry::Sample {
            sample_mcu_us: uptime_us,
            latest_read_ok: true,
            body_rates_rad_s: [0.01, -0.02, 0.03],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            temp_c: 28.0,
        },
        imu_fault_count: 0,
        loop_dt_us: 1_000,
        max_loop_dt_us: 1_025,
        failsafe_count: 0,
        crc_error_count: 0,
        schema_mismatch_count: 0,
    }
}

/// Control state for a scriptable `McuTrunkEndpoint` + `CommandMux` peer over `tokio::io::duplex`.
#[derive(Debug, Clone)]
struct McuSimControl {
    silent: bool,
    send_telemetry: bool,
    domain: Option<VehicleDomain>,
    param_status: ParamLoadStatus,
    authority_override: Option<ControlAuthority>,
    reboot_nonce: Option<u32>,
}

#[derive(Debug, Clone, Default)]
struct McuSimObserved {
    boot_id: u64,
    active_boot_nonce: u32,
    raw_commands_in_boot: u64,
    raw_stale_nonce_commands_in_boot: u64,
    commands_in_boot: u64,
    last_command_mode: Option<CompanionMode>,
    authority: Option<ControlAuthority>,
    mux_teleop_vx: Option<f32>,
    safe_zero_motion: bool,
    ever_companion_in_boot: bool,
}

impl McuSimObserved {
    fn reset_for_reboot(&mut self, active_boot_nonce: u32) {
        self.boot_id += 1;
        self.active_boot_nonce = active_boot_nonce;
        self.raw_commands_in_boot = 0;
        self.raw_stale_nonce_commands_in_boot = 0;
        self.commands_in_boot = 0;
        self.last_command_mode = None;
        self.authority = Some(ControlAuthority::McuFailsafe);
        self.mux_teleop_vx = None;
        self.safe_zero_motion = true;
        self.ever_companion_in_boot = false;
    }
}

/// Classifies one decoded raw `CompanionCommand` against the active boot's `mcu_session_nonce`
/// before `McuTrunkEndpoint` filtering: frames targeting `active_boot_nonce` increment
/// `raw_commands_in_boot`, while pre-reboot in-flight frames carrying an older nonce increment
/// `raw_stale_nonce_commands_in_boot`.
fn record_raw_command_for_boot(
    obs: &mut McuSimObserved,
    active_boot_nonce: u32,
    cmd: &CompanionCommand,
) {
    if cmd.mcu_session_nonce == active_boot_nonce {
        obs.raw_commands_in_boot += 1;
    } else {
        obs.raw_stale_nonce_commands_in_boot += 1;
    }
}

/// Feeds one raw RX byte slice into the simulated MCU peer's raw frame decoder,
/// `McuTrunkEndpoint`, and `CommandMux`, scoping `raw_commands_in_boot` to `active_boot_nonce`.
fn ingest_mcu_sim_rx_bytes(
    raw_dec: &mut CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
    ep: &mut McuTrunkEndpoint<8>,
    mux: &mut CommandMux,
    obs: &mut McuSimObserved,
    active_boot_nonce: u32,
    now_mcu_us: u64,
    bytes: &[u8],
) {
    debug_assert_eq!(active_boot_nonce, ep.session_nonce());
    for &byte in bytes {
        if let Some(Ok(CompanionFrame::Command(cmd))) = raw_dec.push_byte(byte) {
            record_raw_command_for_boot(obs, active_boot_nonce, &cmd);
        }
    }
    let rx = ep.ingest_rx_bytes(now_mcu_us, bytes);
    if let Some((rx_us, cmd)) = rx.latest_command {
        mux.update_companion_command(rx_us, cmd);
        obs.commands_in_boot += 1;
        obs.last_command_mode = Some(cmd.mode);
    }
}

/// Returns `true` iff `obs` shows a quiet rebooted boot prior to any fresh operator command:
/// matching `expected_boot_id` and `expected_boot_nonce`, zero raw commands targeting the active
/// boot nonce, zero accepted commands, zero companion authority transitions, and `McuFailsafe`.
fn rebooted_boot_is_quiet_before_fresh_command(
    obs: &McuSimObserved,
    expected_boot_id: u64,
    expected_boot_nonce: u32,
) -> bool {
    obs.boot_id == expected_boot_id
        && obs.active_boot_nonce == expected_boot_nonce
        && obs.raw_commands_in_boot == 0
        && obs.commands_in_boot == 0
        && !obs.ever_companion_in_boot
        && obs.authority == Some(ControlAuthority::McuFailsafe)
}

fn spawn_mcu_peer(
    mcu_io: DuplexStream,
    initial_nonce: u32,
    ctrl: Arc<Mutex<McuSimControl>>,
    obs: Arc<Mutex<McuSimObserved>>,
    mut stop: watch::Receiver<bool>,
) -> tokio::task::JoinHandle<()> {
    tokio::spawn(async move {
        let (mut rd, mut wr) = tokio::io::split(mcu_io);
        let mut ep = McuTrunkEndpoint::<8>::new();
        ep.reseed_session_nonce(initial_nonce);
        let mut active_boot_nonce = ep.session_nonce();
        obs.lock().unwrap().active_boot_nonce = active_boot_nonce;
        let mut raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
        let mut boot_origin = Instant::now();
        let mcu_base_offset_us: u64 = 1_000_000;
        let mut rx_buf = [0u8; 512];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut tick = tokio::time::interval(Duration::from_millis(4));
        tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

        loop {
            tokio::select! {
                _ = stop.changed() => break,
                read_res = rd.read(&mut rx_buf) => {
                    let Ok(n) = read_res else { break };
                    if n == 0 {
                        break;
                    }
                    let cfg = ctrl.lock().unwrap().clone();
                    if cfg.silent {
                        continue;
                    }
                    let now_mcu_us = mcu_base_offset_us
                        + u64::try_from(boot_origin.elapsed().as_micros()).unwrap_or(u64::MAX);
                    {
                        let mut g = obs.lock().unwrap();
                        ingest_mcu_sim_rx_bytes(
                            &mut raw_dec,
                            &mut ep,
                            &mut mux,
                            &mut g,
                            active_boot_nonce,
                            now_mcu_us,
                            &rx_buf[..n],
                        );
                    }
                    // Answer queued Pongs immediately so ClockSync stays tight.
                    while let Ok(Some(pong_wire)) = ep.encode_next_pong(now_mcu_us, &mut wire_buf) {
                        if wr.write_all(pong_wire).await.is_err() {
                            return;
                        }
                    }
                }
                _ = tick.tick() => {
                    let mut reboot_to = None;
                    {
                        let mut g = ctrl.lock().unwrap();
                        if let Some(new_nonce) = g.reboot_nonce.take() {
                            reboot_to = Some(new_nonce);
                        }
                    }
                    if let Some(new_nonce) = reboot_to {
                        ep = McuTrunkEndpoint::<8>::new();
                        ep.reseed_session_nonce(new_nonce);
                        active_boot_nonce = ep.session_nonce();
                        raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                        mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
                        boot_origin = Instant::now();
                        obs.lock().unwrap().reset_for_reboot(active_boot_nonce);
                        // Send the new boot's Hello immediately.
                        let now_mcu_us = mcu_base_offset_us;
                        if let Ok((Some(hello_wire), _)) =
                            ep.encode_next_outbound(now_mcu_us, None, &mut wire_buf)
                            && wr.write_all(hello_wire).await.is_err()
                        {
                            break;
                        }
                    }

                    let cfg = ctrl.lock().unwrap().clone();
                    if cfg.silent {
                        continue;
                    }
                    let now_mcu_us = mcu_base_offset_us
                        + u64::try_from(boot_origin.elapsed().as_micros()).unwrap_or(u64::MAX);
                    let mux_out = mux.step(now_mcu_us);
                    let authority = cfg.authority_override.unwrap_or_else(|| mux_out.authority());
                    {
                        let mut g = obs.lock().unwrap();
                        g.authority = Some(authority);
                        g.mux_teleop_vx = match mux_out.command {
                            MuxCommand::CompanionTeleop { velocity, .. } => Some(velocity.vx_m_s),
                            _ => None,
                        };
                        g.safe_zero_motion = mux_out.safe_envelope().is_zero_motion();
                        if matches!(
                            mux_out.authority(),
                            ControlAuthority::CompanionAutonomous
                                | ControlAuthority::CompanionTeleop
                        ) {
                            g.ever_companion_in_boot = true;
                        }
                    }

                    let telem = cfg.send_telemetry.then(|| {
                        make_telemetry(now_mcu_us, cfg.domain, cfg.param_status, authority)
                    });
                    if let Ok((Some(frame_wire), _)) =
                        ep.encode_next_outbound(now_mcu_us, telem, &mut wire_buf)
                        && wr.write_all(frame_wire).await.is_err()
                    {
                        break;
                    }
                }
            }
        }
    })
}

// spec: mavlink-edge / Live DirectBench MAVLink v2 UDP edge and initial peer on bbnav trunk
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn unsigned_lan_direct_bench_streams_to_mavlink_peer_denies_commands_without_hijack_and_bursts_transitions()
 {
    // Oracle: #41 startup warning matches keyless network bind policy verbatim.
    let resolved = MavlinkUdpBind::resolve("0.0.0.0:14550", true).unwrap();
    assert_eq!(
        resolved.ingress(),
        EdgeIngress::UntrustedNetworkTelemetryOnly
    );
    assert!(
        resolved
            .startup_warning()
            .unwrap()
            .contains("UNSIGNED, TELEMETRY ONLY, ALL INBOUND COMMANDS DENIED")
    );

    let (comp_io, mcu_io) = tokio::io::duplex(16_384);
    let (comp_rd, comp_wr) = tokio::io::split(comp_io);
    let bbops_peer = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    let bbops_addr = bbops_peer.local_addr().unwrap();

    let cfg = TrunkConfig {
        mavlink_udp: Some("0.0.0.0:0".to_string()),
        mavlink_allow_network_bind: true,
        mavlink_peer: Some(bbops_addr),
        sysid: 7,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg.clone()).unwrap();
    let edge = start_trunk_mavlink_udp(&cfg, &handle).await.unwrap();
    assert_eq!(edge.ingress(), EdgeIngress::UntrustedNetworkTelemetryOnly);
    let edge_dest: SocketAddr = format!("127.0.0.1:{}", edge.local_addr().port())
        .parse()
        .unwrap();

    let mcu_ctrl = Arc::new(Mutex::new(McuSimControl {
        silent: false,
        send_telemetry: true,
        domain: Some(VehicleDomain::Rover),
        param_status: ParamLoadStatus::Loaded,
        authority_override: None,
        reboot_nonce: None,
    }));
    let mcu_obs = Arc::new(Mutex::new(McuSimObserved::default()));
    let (mcu_stop_tx, mcu_stop_rx) = watch::channel(false);
    let mcu_task = spawn_mcu_peer(
        mcu_io,
        0xAA01_0001,
        Arc::clone(&mcu_ctrl),
        Arc::clone(&mcu_obs),
        mcu_stop_rx,
    );

    // 1. Passive bbops_peer (never sends anything) receives DirectBench HEARTBEAT + SYS_STATUS
    //    with #31/#32/#33 withheld.
    let mut saw_hb = false;
    let mut saw_sys = false;
    let end = Instant::now() + Duration::from_secs(2);
    let mut buf = [0u8; 4096];
    while !(saw_hb && saw_sys) && Instant::now() < end {
        let Ok(Ok((n, _))) =
            timeout(Duration::from_millis(500), bbops_peer.recv_from(&mut buf)).await
        else {
            break;
        };
        for frame in MavlinkStreamParser::new()
            .push_bytes(&buf[..n])
            .into_iter()
            .flatten()
        {
            assert_eq!(frame.system_id, 7);
            match &frame.message {
                MavlinkMessage::Heartbeat(hb) => {
                    let decoded = decode_vehicle_heartbeat(*hb).expect("0xB1 heartbeat");
                    assert_eq!(decoded.custom.link_tier, LinkTier::DirectBench);
                    assert_eq!(decoded.custom.domain, VehicleDomain::Rover);
                    assert!(!decoded.armed);
                    assert!(!decoded.custom.health_flags.crsf_link_healthy);
                    if decoded.custom.health_flags.clock_sync_locked
                        && decoded.custom.health_flags.companion_trunk_healthy
                    {
                        saw_hb = true;
                    }
                }
                MavlinkMessage::SysStatus(sys) => {
                    assert_eq!(sys.load, 0, "MainloopLoad::UNAVAILABLE encodes as 0");
                    saw_sys = true;
                }
                MavlinkMessage::AttitudeQuaternion(_)
                | MavlinkMessage::LocalPositionNed(_)
                | MavlinkMessage::GlobalPositionInt(_) => {
                    panic!("pre-EKF DirectBench must withhold #31/#32/#33: {frame:?}");
                }
                _ => {}
            }
        }
    }
    assert!(
        saw_hb,
        "passive --mavlink-peer must receive Healthy DirectBench HEARTBEAT"
    );
    assert!(saw_sys, "passive --mavlink-peer must receive SYS_STATUS");

    // 2. Second LAN socket probes unsigned #76 and #84: receives MAV_RESULT_DENIED, zero
    //    CompanionCommand frames reach MCU, and periodic telemetry stays pinned to bbops_peer.
    let probe_sock = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    send_and_expect_ack(
        &probe_sock,
        edge_dest,
        &do_set_mode_frame(7, ROVER_HOLD_MODE_WORD),
        MAV_CMD_DO_SET_MODE,
        MAV_RESULT_DENIED,
    )
    .await;
    probe_sock
        .send_to(
            &velocity_setpoint_frame(7, MAV_FRAME_LOCAL_NED, 1.0),
            edge_dest,
        )
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(80)).await;
    assert_eq!(
        mcu_obs.lock().unwrap().commands_in_boot,
        0,
        "untrusted LAN bind must forward zero commands to MCU"
    );

    // 3. MCU switches to DirectCrsfOverride -> bbops_peer (still pinned, NOT probe_sock!) receives
    //    immediate #0 HEARTBEAT (crsf_link_healthy = true) + #253 STATUSTEXT.
    mcu_ctrl.lock().unwrap().authority_override = Some(ControlAuthority::DirectCrsfOverride);
    let mut saw_override_hb = false;
    let mut saw_override_text = false;
    let end = Instant::now() + Duration::from_secs(2);
    while !(saw_override_hb && saw_override_text) && Instant::now() < end {
        let Ok(Ok((n, _))) =
            timeout(Duration::from_millis(500), bbops_peer.recv_from(&mut buf)).await
        else {
            break;
        };
        for frame in MavlinkStreamParser::new()
            .push_bytes(&buf[..n])
            .into_iter()
            .flatten()
        {
            match &frame.message {
                MavlinkMessage::Heartbeat(hb) => {
                    let d = decode_vehicle_heartbeat(*hb).unwrap();
                    if d.custom.control_authority == ControlAuthority::DirectCrsfOverride
                        && d.custom.health_flags.crsf_link_healthy
                    {
                        saw_override_hb = true;
                    }
                }
                MavlinkMessage::StatusText(st) if st.text.contains("DirectCrsfOverride") => {
                    saw_override_text = true;
                }
                _ => {}
            }
        }
    }
    assert!(
        saw_override_hb && saw_override_text,
        "expected DirectCrsfOverride edge burst on pinned --mavlink-peer"
    );

    // 4. MCU goes silent past 200 ms -> bbops_peer receives immediate Stale edge burst (#0 + #253).
    mcu_ctrl.lock().unwrap().silent = true;
    let mut saw_stale_hb = false;
    let mut saw_stale_text = false;
    let end = Instant::now() + Duration::from_secs(2);
    while !(saw_stale_hb && saw_stale_text) && Instant::now() < end {
        let Ok(Ok((n, _))) =
            timeout(Duration::from_millis(500), bbops_peer.recv_from(&mut buf)).await
        else {
            break;
        };
        for frame in MavlinkStreamParser::new()
            .push_bytes(&buf[..n])
            .into_iter()
            .flatten()
        {
            match &frame.message {
                MavlinkMessage::Heartbeat(hb) => {
                    let d = decode_vehicle_heartbeat(*hb).unwrap();
                    if !d.custom.health_flags.companion_trunk_healthy
                        && !d.custom.health_flags.clock_sync_locked
                    {
                        saw_stale_hb = true;
                    }
                }
                MavlinkMessage::StatusText(st) if st.text.contains("health flags") => {
                    saw_stale_text = true;
                }
                _ => {}
            }
        }
    }
    assert!(
        saw_stale_hb && saw_stale_text,
        "expected Stale health-flags edge burst on pinned --mavlink-peer"
    );

    // Confirm probe_sock never stole periodic telemetry.
    assert!(
        timeout(Duration::from_millis(80), probe_sock.recv_from(&mut buf))
            .await
            .is_err(),
        "probe_sock must not receive periodic telemetry when --mavlink-peer is pinned"
    );

    edge.stop().await;
    let _ = mcu_stop_tx.send(true);
    let _ = handle.shutdown().await;
    let _ = mcu_task.await;
}

// spec: mavlink-edge / DirectBench current-boot domain and guarded-write epoch gating
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn loopback_direct_bench_gates_pre_loaded_commands_drives_command_mux_and_enforces_teleop_deadman()
 {
    let (comp_io, mcu_io) = tokio::io::duplex(16_384);
    let (comp_rd, comp_wr) = tokio::io::split(comp_io);
    let cfg = TrunkConfig {
        mavlink_udp: Some("127.0.0.1:0".to_string()),
        sysid: 3,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg.clone()).unwrap();
    let edge = start_trunk_mavlink_udp(&cfg, &handle).await.unwrap();
    assert_eq!(edge.ingress(), EdgeIngress::LoopbackTrusted);
    let edge_addr = edge.local_addr();

    let mcu_ctrl = Arc::new(Mutex::new(McuSimControl {
        silent: false,
        send_telemetry: false,
        domain: None,
        param_status: ParamLoadStatus::CorruptUnrecovered,
        authority_override: None,
        reboot_nonce: None,
    }));
    let mcu_obs = Arc::new(Mutex::new(McuSimObserved::default()));
    let (mcu_stop_tx, mcu_stop_rx) = watch::channel(false);
    let mcu_task = spawn_mcu_peer(
        mcu_io,
        0xBB01_0001,
        Arc::clone(&mcu_ctrl),
        Arc::clone(&mcu_obs),
        mcu_stop_rx,
    );

    // Wait for ClockSync lock before any telemetry has been sent.
    let lock_deadline = Instant::now() + Duration::from_secs(2);
    while !handle.latest_health().clock_locked && Instant::now() < lock_deadline {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(handle.latest_health().clock_locked);

    let client = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    client.send_to(&gcs_heartbeat(), edge_addr).await.unwrap();

    // 1. Pre-telemetry: DO_SET_MODE (Quad AND Rover) denied; #84 dropped; zero commands reach MCU.
    send_and_expect_ack(
        &client,
        edge_addr,
        &do_set_mode_frame(3, QUAD_HOLD_MODE_WORD),
        MAV_CMD_DO_SET_MODE,
        MAV_RESULT_DENIED,
    )
    .await;
    send_and_expect_ack(
        &client,
        edge_addr,
        &do_set_mode_frame(3, ROVER_HOLD_MODE_WORD),
        MAV_CMD_DO_SET_MODE,
        MAV_RESULT_DENIED,
    )
    .await;
    client
        .send_to(
            &velocity_setpoint_frame(3, MAV_FRAME_LOCAL_NED, 1.0),
            edge_addr,
        )
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(60)).await;
    assert_eq!(mcu_obs.lock().unwrap().commands_in_boot, 0);

    // 2. Param fault telemetry (CorruptUnrecovered, domain: None): emits MAV_STATE_CRITICAL +
    //    #253 STATUSTEXT ("param fault (CorruptUnrecovered)") while still denying loopback commands.
    mcu_ctrl.lock().unwrap().send_telemetry = true;
    let mut saw_critical_hb = false;
    let mut saw_fault_text = false;
    let fault_end = Instant::now() + Duration::from_secs(2);
    let mut buf = [0u8; 4096];
    while !(saw_critical_hb && saw_fault_text) && Instant::now() < fault_end {
        let Ok(Ok((n, _))) = timeout(Duration::from_millis(500), client.recv_from(&mut buf)).await
        else {
            break;
        };
        for frame in MavlinkStreamParser::new()
            .push_bytes(&buf[..n])
            .into_iter()
            .flatten()
        {
            match &frame.message {
                MavlinkMessage::Heartbeat(hb) if hb.system_status == 5 => saw_critical_hb = true,
                MavlinkMessage::StatusText(st)
                    if st.text.contains("param fault (CorruptUnrecovered)") =>
                {
                    saw_fault_text = true;
                }
                _ => {}
            }
        }
    }
    assert!(
        saw_critical_hb && saw_fault_text,
        "expected MAV_STATE_CRITICAL heartbeat and param-fault STATUSTEXT on CorruptUnrecovered"
    );
    send_and_expect_ack(
        &client,
        edge_addr,
        &do_set_mode_frame(3, ROVER_HOLD_MODE_WORD),
        MAV_CMD_DO_SET_MODE,
        MAV_RESULT_DENIED,
    )
    .await;
    assert_eq!(mcu_obs.lock().unwrap().commands_in_boot, 0);

    // 3. MCU reports Loaded Rover telemetry.
    {
        let mut g = mcu_ctrl.lock().unwrap();
        g.domain = Some(VehicleDomain::Rover);
        g.param_status = ParamLoadStatus::Loaded;
    }
    let saw_rover = recv_matching(&client, Duration::from_secs(2), |f| match &f.message {
        MavlinkMessage::Heartbeat(hb) => {
            let d = decode_vehicle_heartbeat(*hb).ok()?;
            (d.custom.domain == VehicleDomain::Rover).then_some(())
        }
        _ => None,
    })
    .await;
    assert!(saw_rover.is_some(), "expected Loaded Rover heartbeat");

    // 4. Denied commands on DirectBench: MAV_CMD_USER_1, ARM_DISARM(1/0), wrong-domain DO_SET_MODE, BODY_NED #84.
    send_and_expect_ack(
        &client,
        edge_addr,
        &user1_fault_frame(3),
        MAV_CMD_USER_1,
        MAV_RESULT_DENIED,
    )
    .await;
    send_and_expect_ack(
        &client,
        edge_addr,
        &arm_disarm_frame(3, 1.0),
        MAV_CMD_COMPONENT_ARM_DISARM,
        MAV_RESULT_DENIED,
    )
    .await;
    send_and_expect_ack(
        &client,
        edge_addr,
        &arm_disarm_frame(3, 0.0),
        MAV_CMD_COMPONENT_ARM_DISARM,
        MAV_RESULT_DENIED,
    )
    .await;
    send_and_expect_ack(
        &client,
        edge_addr,
        &do_set_mode_frame(3, QUAD_HOLD_MODE_WORD),
        MAV_CMD_DO_SET_MODE,
        MAV_RESULT_DENIED,
    )
    .await;
    client
        .send_to(
            &velocity_setpoint_frame(3, MAV_FRAME_BODY_NED, 1.0),
            edge_addr,
        )
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(60)).await;
    assert_eq!(
        mcu_obs.lock().unwrap().commands_in_boot,
        0,
        "denied commands and pre-EKF BODY_NED must stage nothing"
    );

    // 5. Rover Hold -> ACCEPTED -> CommandMux enters CompanionAutonomous.
    send_and_expect_ack(
        &client,
        edge_addr,
        &do_set_mode_frame(3, ROVER_HOLD_MODE_WORD),
        MAV_CMD_DO_SET_MODE,
        MAV_RESULT_ACCEPTED,
    )
    .await;
    let hold_deadline = Instant::now() + Duration::from_secs(2);
    while mcu_obs.lock().unwrap().authority != Some(ControlAuthority::CompanionAutonomous)
        && Instant::now() < hold_deadline
    {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(
        mcu_obs.lock().unwrap().authority,
        Some(ControlAuthority::CompanionAutonomous)
    );

    // 6. LOCAL_NED #84 velocity -> CommandMux enters CompanionTeleop with vx = 1.25 m/s (while
    //    disarmed safe_envelope stays zero motion), then stops sending past 300 ms -> CommandMux
    //    clamps teleop velocity to 0.0 m/s + adapter emits deadman HEARTBEAT.
    client
        .send_to(
            &velocity_setpoint_frame(3, MAV_FRAME_LOCAL_NED, 1.25),
            edge_addr,
        )
        .await
        .unwrap();
    let teleop_deadline = Instant::now() + Duration::from_secs(2);
    while (mcu_obs.lock().unwrap().authority != Some(ControlAuthority::CompanionTeleop)
        || mcu_obs.lock().unwrap().mux_teleop_vx != Some(1.25))
        && Instant::now() < teleop_deadline
    {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(
        mcu_obs.lock().unwrap().authority,
        Some(ControlAuthority::CompanionTeleop)
    );
    assert_eq!(mcu_obs.lock().unwrap().mux_teleop_vx, Some(1.25));
    assert!(
        mcu_obs.lock().unwrap().safe_zero_motion,
        "disarmed safe envelope must keep zero actuator motion"
    );

    let saw_deadman = recv_matching(&client, Duration::from_secs(2), |f| match &f.message {
        MavlinkMessage::Heartbeat(hb) => {
            let d = decode_vehicle_heartbeat(*hb).ok()?;
            d.custom.health_flags.teleop_deadman_clamped.then_some(())
        }
        _ => None,
    })
    .await;
    assert!(
        saw_deadman.is_some(),
        "expected 300 ms teleop deadman heartbeat"
    );
    let zero_deadline = Instant::now() + Duration::from_secs(1);
    while mcu_obs.lock().unwrap().mux_teleop_vx != Some(0.0) && Instant::now() < zero_deadline {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(
        mcu_obs.lock().unwrap().mux_teleop_vx,
        Some(0.0),
        "CommandMux must clamp teleop velocity to 0.0 after 300 ms deadman"
    );

    edge.stop().await;
    let _ = mcu_stop_tx.send(true);
    let _ = handle.shutdown().await;
    let _ = mcu_task.await;
}

// spec: mavlink-edge / DirectBench current-boot domain and guarded-write epoch gating
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn pre_tick_mcu_reboot_and_clock_relock_never_replays_old_staged_hold_while_same_boot_recovers()
 {
    let (comp_io, mcu_io) = tokio::io::duplex(16_384);
    let (comp_rd, comp_wr) = tokio::io::split(comp_io);
    let cfg = TrunkConfig {
        ping_interval_us: 5_000,
        command_interval_us: 20_000,
        mavlink_udp: Some("127.0.0.1:0".to_string()),
        sysid: 4,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg.clone()).unwrap();
    let edge = start_trunk_mavlink_udp(&cfg, &handle).await.unwrap();
    let edge_addr = edge.local_addr();

    let mcu_ctrl = Arc::new(Mutex::new(McuSimControl {
        silent: false,
        send_telemetry: true,
        domain: Some(VehicleDomain::Rover),
        param_status: ParamLoadStatus::Loaded,
        authority_override: None,
        reboot_nonce: None,
    }));
    let mcu_obs = Arc::new(Mutex::new(McuSimObserved::default()));
    let (mcu_stop_tx, mcu_stop_rx) = watch::channel(false);
    let mcu_task = spawn_mcu_peer(
        mcu_io,
        0xCC01_0001,
        Arc::clone(&mcu_ctrl),
        Arc::clone(&mcu_obs),
        mcu_stop_rx,
    );

    let client = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    client.send_to(&gcs_heartbeat(), edge_addr).await.unwrap();
    let ready = recv_matching(&client, Duration::from_secs(2), |f| match &f.message {
        MavlinkMessage::Heartbeat(hb) => {
            let d = decode_vehicle_heartbeat(*hb).ok()?;
            (d.custom.health_flags.clock_sync_locked && d.custom.domain == VehicleDomain::Rover)
                .then_some(())
        }
        _ => None,
    })
    .await;
    assert!(ready.is_some());

    // 1. Stage Rover Hold on Boot 1 -> CommandMux enters CompanionAutonomous.
    send_and_expect_ack(
        &client,
        edge_addr,
        &do_set_mode_frame(4, ROVER_HOLD_MODE_WORD),
        MAV_CMD_DO_SET_MODE,
        MAV_RESULT_ACCEPTED,
    )
    .await;
    let hold_deadline = Instant::now() + Duration::from_secs(2);
    while mcu_obs.lock().unwrap().authority != Some(ControlAuthority::CompanionAutonomous)
        && Instant::now() < hold_deadline
    {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(
        mcu_obs.lock().unwrap().authority,
        Some(ControlAuthority::CompanionAutonomous)
    );

    // 2. Same-boot blackout (> 200 ms) -> trunk goes Stale, then resumes on SAME boot ->
    //    clock relocks and HoldPosition recovers CompanionAutonomous automatically.
    mcu_ctrl.lock().unwrap().silent = true;
    let stale_deadline = Instant::now() + Duration::from_secs(2);
    while handle.latest_health().state != LinkHealthState::Stale && Instant::now() < stale_deadline
    {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(handle.latest_health().state, LinkHealthState::Stale);

    mcu_ctrl.lock().unwrap().silent = false;
    let recover_deadline = Instant::now() + Duration::from_secs(2);
    while (handle.latest_health().state != LinkHealthState::Healthy
        || mcu_obs.lock().unwrap().authority != Some(ControlAuthority::CompanionAutonomous))
        && Instant::now() < recover_deadline
    {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(handle.latest_health().state, LinkHealthState::Healthy);
    assert_eq!(
        mcu_obs.lock().unwrap().authority,
        Some(ControlAuthority::CompanionAutonomous),
        "same-boot clock recovery must preserve CompanionAutonomous"
    );

    // 3. Reboot MCU (new Hello nonce) with an old staged Hold still in mode_tx and rapid 5 ms
    //    Ping/Pong relock BEFORE the 20 ms edge tick runs: ZERO old commands may reach Boot 2
    //    or retake CompanionAutonomous.
    let epoch_before = handle.observe_state().boot_session_epoch;
    mcu_ctrl.lock().unwrap().reboot_nonce = Some(0xCC02_0002);
    let reboot_deadline = Instant::now() + Duration::from_secs(2);
    while (handle.observe_state().boot_session_epoch == epoch_before
        || !handle.latest_health().clock_locked)
        && Instant::now() < reboot_deadline
    {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(handle.observe_state().boot_session_epoch > epoch_before);
    assert!(handle.latest_health().clock_locked);

    // Let several 20 ms edge ticks run with Boot 2 Loaded telemetry and NO new client command.
    tokio::time::sleep(Duration::from_millis(140)).await;
    {
        let snap = mcu_obs.lock().unwrap().clone();
        assert_eq!(snap.boot_id, 1);
        assert_eq!(snap.active_boot_nonce, 0xCC02_0002);
        assert_eq!(
            snap.raw_commands_in_boot, 0,
            "zero raw CompanionCommand frames targeting Boot 2 may reach rebooted MCU before fresh command"
        );
        assert_eq!(
            snap.commands_in_boot, 0,
            "zero old staged Hold commands may reach rebooted MCU"
        );
        assert!(
            !snap.ever_companion_in_boot,
            "rebooted mux must never retake companion authority from old staged Hold"
        );
        assert_eq!(snap.authority, Some(ControlAuthority::McuFailsafe));
        assert!(
            rebooted_boot_is_quiet_before_fresh_command(&snap, 1, 0xCC02_0002),
            "rebooted MCU boot must stay quiet before a fresh operator command: {snap:?}"
        );
    }

    // 4. After current-boot confirmation, a fresh operator DO_SET_MODE succeeds and takes authority.
    send_and_expect_ack(
        &client,
        edge_addr,
        &do_set_mode_frame(4, ROVER_HOLD_MODE_WORD),
        MAV_CMD_DO_SET_MODE,
        MAV_RESULT_ACCEPTED,
    )
    .await;
    let fresh_deadline = Instant::now() + Duration::from_secs(2);
    while mcu_obs.lock().unwrap().authority != Some(ControlAuthority::CompanionAutonomous)
        && Instant::now() < fresh_deadline
    {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    {
        let snap = mcu_obs.lock().unwrap().clone();
        assert_eq!(snap.authority, Some(ControlAuthority::CompanionAutonomous));
        assert!(
            snap.raw_commands_in_boot >= 1,
            "fresh Boot 2 operator command must increment Boot 2 raw-command count"
        );
        assert!(snap.commands_in_boot >= 1);
    }

    edge.stop().await;
    let _ = mcu_stop_tx.send(true);
    let _ = handle.shutdown().await;
    let _ = mcu_task.await;
}

/// AsyncWrite wrapper around the companion TX duplex half that deterministically blocks ONLY
/// decoded `CompanionFrame::Command(HoldPosition)` frames before their first byte (letting Ping
/// and Hello pass unobstructed), notifies tests when parked inside `PurgeGuardedWriter::poll_write`,
/// and records `parked_at` so tests verify release strictly before `write_timeout`.
#[derive(Default)]
struct TxGateState {
    block_hold_command: bool,
    parked_polls: usize,
    parked_at: Option<Instant>,
    parked_nonce: Option<u32>,
    waker: Option<Waker>,
}

struct TxGateWriter<W> {
    inner: W,
    state: Arc<Mutex<TxGateState>>,
}

impl<W: AsyncWrite + Unpin> AsyncWrite for TxGateWriter<W> {
    fn poll_write(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<std::io::Result<usize>> {
        {
            let mut g = self.state.lock().unwrap();
            if g.block_hold_command
                && let Ok(CompanionFrame::Command(cmd)) = decode_companion_frame(buf)
                && cmd.mode == CompanionMode::HoldPosition
            {
                g.parked_polls += 1;
                if g.parked_at.is_none() {
                    g.parked_at = Some(Instant::now());
                    g.parked_nonce = Some(cmd.mcu_session_nonce);
                }
                g.waker = Some(cx.waker().clone());
                return Poll::Pending;
            }
        }
        Pin::new(&mut self.inner).poll_write(cx, buf)
    }

    fn poll_flush(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
        Pin::new(&mut self.inner).poll_flush(cx)
    }

    fn poll_shutdown(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
        Pin::new(&mut self.inner).poll_shutdown(cx)
    }
}

// spec: mavlink-edge / DirectBench current-boot domain and guarded-write epoch gating
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn encoded_boot_tagged_hold_blocked_in_tx_abandoned_on_reboot_without_stalling_trunk() {
    let (comp_io, mcu_io) = tokio::io::duplex(16_384);
    let (comp_rd, comp_wr_raw) = tokio::io::split(comp_io);
    let tx_gate = Arc::new(Mutex::new(TxGateState::default()));
    let comp_wr = TxGateWriter {
        inner: comp_wr_raw,
        state: Arc::clone(&tx_gate),
    };

    // 250 ms write timeout ensures releasing TX after observing Boot 2 Hello happens strictly
    // before write_timeout (asserted below alongside tx_write_timeouts == 0).
    let cfg = TrunkConfig {
        ping_interval_us: 25_000,
        command_interval_us: 100_000,
        write_timeout_us: 250_000,
        mavlink_udp: Some("127.0.0.1:0".to_string()),
        sysid: 5,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg.clone()).unwrap();
    let edge = start_trunk_mavlink_udp(&cfg, &handle).await.unwrap();
    let edge_addr = edge.local_addr();

    let (mut mcu_rd, mut mcu_wr) = tokio::io::split(mcu_io);
    let mut ep1 = McuTrunkEndpoint::<8>::new();
    ep1.reseed_session_nonce(0xDD01_0001);
    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let mut rx_buf = [0u8; 512];

    // Step 1: Bring up Boot 1 (Hello + Ping/Pong clock lock + Loaded Rover telemetry).
    let (Some(hello1), _) = ep1
        .encode_next_outbound(1_000_000, None, &mut wire_buf)
        .unwrap()
    else {
        panic!("Boot 1 Hello must encode");
    };
    mcu_wr.write_all(hello1).await.unwrap();

    let boot1_origin = Instant::now();
    let boot1_us =
        || 1_000_000_u64 + u64::try_from(boot1_origin.elapsed().as_micros()).unwrap_or(u64::MAX);
    let lock_deadline = Instant::now() + Duration::from_secs(2);
    while (!handle.latest_health().clock_locked || handle.observe_state().telemetry.is_none())
        && Instant::now() < lock_deadline
    {
        if let Ok(Ok(n)) = timeout(Duration::from_millis(10), mcu_rd.read(&mut rx_buf)).await
            && n > 0
        {
            let now = boot1_us();
            let _ = ep1.ingest_rx_bytes(now, &rx_buf[..n]);
            while let Ok(Some(pong)) = ep1.encode_next_pong(boot1_us(), &mut wire_buf) {
                mcu_wr.write_all(pong).await.unwrap();
            }
        }
        let t = make_telemetry(
            boot1_us(),
            Some(VehicleDomain::Rover),
            ParamLoadStatus::Loaded,
            ControlAuthority::McuFailsafe,
        );
        let wire = encode_mcu_frame(&McuFrame::Telemetry(t), &mut wire_buf).unwrap();
        mcu_wr.write_all(wire).await.unwrap();
    }
    assert!(handle.latest_health().clock_locked);
    assert!(handle.observe_state().telemetry.is_some());
    let epoch_boot1 = handle.observe_state().boot_session_epoch;

    // Step 2: Arm TxGateWriter to park ONLY on an encoded CompanionFrame::Command(HoldPosition),
    //         then send loopback DO_SET_MODE Rover Hold so the writer passes the pre-encode check,
    //         encodes HoldPosition (nonce 0xDD01_0001), and parks inside PurgeGuardedWriter::poll_write.
    let client = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    {
        let mut g = tx_gate.lock().unwrap();
        g.block_hold_command = true;
        g.parked_polls = 0;
        g.parked_at = None;
        g.parked_nonce = None;
    }
    send_and_expect_ack(
        &client,
        edge_addr,
        &do_set_mode_frame(5, ROVER_HOLD_MODE_WORD),
        MAV_CMD_DO_SET_MODE,
        MAV_RESULT_ACCEPTED,
    )
    .await;

    let park_deadline = Instant::now() + Duration::from_secs(2);
    while tx_gate.lock().unwrap().parked_polls == 0 && Instant::now() < park_deadline {
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    let parked_at = {
        let g = tx_gate.lock().unwrap();
        assert!(
            g.parked_polls >= 1,
            "encoded boot-tagged Hold must be parked in PurgeGuardedWriter::poll_write"
        );
        assert_eq!(
            g.parked_nonce,
            Some(0xDD01_0001),
            "parked frame must specifically be Boot 1's encoded HoldPosition command"
        );
        g.parked_at.expect("parked_at recorded")
    };

    // Drain any pre-reboot Ping/Hello bytes already sitting in the duplex buffer before Boot 2 starts.
    while let Ok(Ok(n)) = timeout(Duration::from_millis(2), mcu_rd.read(&mut rx_buf)).await {
        if n == 0 {
            break;
        }
    }

    // Step 3: While the Boot 1 Hold stays blocked before its first byte, switch to Boot 2
    //         (changed Hello nonce 0xDD02_0002) and deliver Boot 2 Hello on RX so
    //         invalidate_boot_session increments boot_session_epoch.
    let mut ep2 = McuTrunkEndpoint::<8>::new();
    ep2.reseed_session_nonce(0xDD02_0002);
    let mut raw_dec2 = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
    let mut mux2 = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
    let (Some(hello2), _) = ep2
        .encode_next_outbound(500_000, None, &mut wire_buf)
        .unwrap()
    else {
        panic!("Boot 2 Hello must encode");
    };
    mcu_wr.write_all(hello2).await.unwrap();

    let epoch_deadline = Instant::now() + Duration::from_secs(2);
    while handle.observe_state().boot_session_epoch == epoch_boot1
        && Instant::now() < epoch_deadline
    {
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    let epoch_boot2 = handle.observe_state().boot_session_epoch;
    assert!(epoch_boot2 > epoch_boot1);

    // Step 4: Release TX strictly before the 250 ms write timeout and inspect the RAW wire stream
    //         with CompanionFrameDecoder BEFORE ep2.ingest_rx_bytes filtering.
    let release_elapsed = parked_at.elapsed();
    assert!(
        release_elapsed < Duration::from_millis(200),
        "must release blocked Hold strictly before 250 ms write_timeout (elapsed={release_elapsed:?})"
    );
    let waker = {
        let mut g = tx_gate.lock().unwrap();
        g.block_hold_command = false;
        g.waker.take().expect("parked writer waker")
    };
    waker.wake();

    let boot2_origin = Instant::now();
    let boot2_us =
        || 500_000_u64 + u64::try_from(boot2_origin.elapsed().as_micros()).unwrap_or(u64::MAX);
    let mut raw_boot2_old_cmds = Vec::new();
    let mut boot2_old_cmds = 0u64;
    let observe_end = Instant::now() + Duration::from_millis(160);
    while Instant::now() < observe_end {
        if let Ok(Ok(n)) = timeout(Duration::from_millis(10), mcu_rd.read(&mut rx_buf)).await
            && n > 0
        {
            for &byte in &rx_buf[..n] {
                if let Some(Ok(CompanionFrame::Command(cmd))) = raw_dec2.push_byte(byte) {
                    raw_boot2_old_cmds.push(cmd);
                }
            }
            let rx = ep2.ingest_rx_bytes(boot2_us(), &rx_buf[..n]);
            if let Some((rx_us, cmd)) = rx.latest_command {
                boot2_old_cmds += 1;
                mux2.update_companion_command(rx_us, cmd);
            }
            while let Ok(Some(pong)) = ep2.encode_next_pong(boot2_us(), &mut wire_buf) {
                mcu_wr.write_all(pong).await.unwrap();
            }
        }
        let now = boot2_us();
        let auth = mux2.step(now).authority();
        let t = make_telemetry(
            now,
            Some(VehicleDomain::Rover),
            ParamLoadStatus::Loaded,
            auth,
        );
        let wire = encode_mcu_frame(&McuFrame::Telemetry(t), &mut wire_buf).unwrap();
        mcu_wr.write_all(wire).await.unwrap();
    }
    assert!(
        raw_boot2_old_cmds.is_empty(),
        "raw wire stream before ep2 filtering must carry ZERO abandoned Boot 1 Hold commands, got {raw_boot2_old_cmds:?}"
    );
    assert_eq!(
        boot2_old_cmds, 0,
        "abandoned old HoldPosition must not reach the new Boot 2 endpoint"
    );
    assert_eq!(
        handle.latest_health().tx_write_timeouts,
        0,
        "blocked Hold must abort on BootEpochMismatch rather than hitting write_timeout"
    );
    assert_eq!(
        mux2.step(boot2_us()).authority(),
        ControlAuthority::McuFailsafe
    );
    assert!(
        !handle.latest_health().transport_closed,
        "trunk must stay running after BootEpochMismatch"
    );
    assert!(
        handle.latest_health().clock_locked,
        "trunk must relock ClockSync cleanly on Boot 2"
    );

    // Step 5: Issue a fresh current-boot DO_SET_MODE Rover Hold -> delivered on raw wire with
    //         Boot 2's nonce and reaches CompanionAutonomous on mux2.
    send_and_expect_ack(
        &client,
        edge_addr,
        &do_set_mode_frame(5, ROVER_HOLD_MODE_WORD),
        MAV_CMD_DO_SET_MODE,
        MAV_RESULT_ACCEPTED,
    )
    .await;
    let mut raw_boot2_fresh_cmds = Vec::new();
    let mut boot2_fresh_cmds = 0u64;
    let fresh_deadline = Instant::now() + Duration::from_secs(2);
    while mux2.step(boot2_us()).authority() != ControlAuthority::CompanionAutonomous
        && Instant::now() < fresh_deadline
    {
        if let Ok(Ok(n)) = timeout(Duration::from_millis(10), mcu_rd.read(&mut rx_buf)).await
            && n > 0
        {
            for &byte in &rx_buf[..n] {
                if let Some(Ok(CompanionFrame::Command(cmd))) = raw_dec2.push_byte(byte) {
                    raw_boot2_fresh_cmds.push(cmd);
                }
            }
            let rx = ep2.ingest_rx_bytes(boot2_us(), &rx_buf[..n]);
            if let Some((rx_us, cmd)) = rx.latest_command {
                boot2_fresh_cmds += 1;
                mux2.update_companion_command(rx_us, cmd);
            }
            while let Ok(Some(pong)) = ep2.encode_next_pong(boot2_us(), &mut wire_buf) {
                mcu_wr.write_all(pong).await.unwrap();
            }
        }
        let now = boot2_us();
        let auth = mux2.step(now).authority();
        let t = make_telemetry(
            now,
            Some(VehicleDomain::Rover),
            ParamLoadStatus::Loaded,
            auth,
        );
        let wire = encode_mcu_frame(&McuFrame::Telemetry(t), &mut wire_buf).unwrap();
        mcu_wr.write_all(wire).await.unwrap();
    }
    assert!(boot2_fresh_cmds >= 1);
    assert!(
        raw_boot2_fresh_cmds
            .iter()
            .all(|cmd| cmd.mcu_session_nonce == 0xDD02_0002),
        "every raw Boot 2 command must carry Boot 2's nonce: {raw_boot2_fresh_cmds:?}"
    );
    assert_eq!(
        mux2.step(boot2_us()).authority(),
        ControlAuthority::CompanionAutonomous
    );

    edge.stop().await;
    let _ = handle.shutdown().await;
}

// spec: mavlink-edge / DirectBench current-boot domain and guarded-write epoch gating
#[tokio::test(start_paused = true)]
async fn pre_tick_reboot_relock_consumes_zero_command_seq_before_edge_ticks() {
    // Deterministic paused-time test controlling edge ticks explicitly: verifies that when the
    // old boot's staged HoldPosition revision remains pending across MCU reboot + ClockSync relock
    // (before any edge tick clears it), the pre-encode epoch check prevents encoding entirely
    // (zero raw wire commands AND zero consumed `next_cmd_seq` sequence numbers), while same-boot
    // clock recovery still delivers and a fresh current-boot stage carries exact `last_seq + 1`.
    let (comp_io, mcu_io) = tokio::io::duplex(16_384);
    let (comp_rd, comp_wr) = tokio::io::split(comp_io);
    let (mut mcu_rd, mut mcu_wr) = tokio::io::split(mcu_io);
    let cfg = TrunkConfig {
        ping_interval_us: 25_000,
        command_interval_us: 20_000,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg).unwrap();

    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let mut rx_buf = [0u8; 512];
    let mut raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();

    // Helper: drain pending companion bytes, decode raw frames, feed `ep`, and reply with Pong.
    async fn pump_mcu(
        mcu_rd: &mut tokio::io::ReadHalf<DuplexStream>,
        mcu_wr: &mut tokio::io::WriteHalf<DuplexStream>,
        ep: &mut McuTrunkEndpoint<8>,
        raw_dec: &mut CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
        mcu_us: u64,
        wire_buf: &mut [u8; MAX_WIRE_FRAME_LEN],
        rx_buf: &mut [u8; 512],
    ) -> (
        Vec<bbwire::CompanionCommand>,
        Option<(u64, bbwire::CompanionCommand)>,
    ) {
        let mut raw_cmds = Vec::new();
        let mut ep_cmd = None;
        while let Ok(Ok(n)) = timeout(Duration::from_millis(1), mcu_rd.read(rx_buf)).await {
            if n == 0 {
                break;
            }
            for &byte in &rx_buf[..n] {
                if let Some(Ok(CompanionFrame::Command(cmd))) = raw_dec.push_byte(byte) {
                    raw_cmds.push(cmd);
                }
            }
            let rx = ep.ingest_rx_bytes(mcu_us, &rx_buf[..n]);
            if rx.latest_command.is_some() {
                ep_cmd = rx.latest_command;
            }
            while let Ok(Some(pong)) = ep.encode_next_pong(mcu_us, wire_buf) {
                mcu_wr.write_all(pong).await.unwrap();
            }
        }
        (raw_cmds, ep_cmd)
    }

    // 1. Bring up Boot 1 (nonce 0xEE01_0001): Hello + Ping/Pong lock + Loaded Rover telemetry.
    let mut ep1 = McuTrunkEndpoint::<8>::with_session_nonce(0xEE01_0001);
    let mut mux1 = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
    let h1 = encode_mcu_frame(
        &McuFrame::Hello(HelloFrame::current(0xEE01_0001)),
        &mut wire_buf,
    )
    .unwrap()
    .to_vec();
    mcu_wr.write_all(&h1).await.unwrap();
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    tokio::time::advance(Duration::from_millis(25)).await;
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    let boot1_base_us = 1_000_000u64;
    let boot1_us = boot1_base_us + handle.now_companion_us();
    let _ = pump_mcu(
        &mut mcu_rd,
        &mut mcu_wr,
        &mut ep1,
        &mut raw_dec,
        boot1_us,
        &mut wire_buf,
        &mut rx_buf,
    )
    .await;
    let t1 = encode_mcu_frame(
        &McuFrame::Telemetry(make_telemetry(
            boot1_us,
            Some(VehicleDomain::Rover),
            ParamLoadStatus::Loaded,
            ControlAuthority::McuFailsafe,
        )),
        &mut wire_buf,
    )
    .unwrap()
    .to_vec();
    mcu_wr.write_all(&t1).await.unwrap();
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    let obs1 = handle.observe_state();
    assert!(obs1.health.clock_locked);
    let epoch1 = obs1.boot_session_epoch;

    // 2. Stage Boot 1 HoldPosition tagged with `epoch1` -> delivered with seq == 1.
    let now1 = handle.now_companion_us();
    assert!(handle.set_command_mode_for_boot(epoch1, now1, CompanionMode::HoldPosition));
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    let boot1_us = boot1_base_us + handle.now_companion_us();
    let (raw1, ep_cmd1) = pump_mcu(
        &mut mcu_rd,
        &mut mcu_wr,
        &mut ep1,
        &mut raw_dec,
        boot1_us,
        &mut wire_buf,
        &mut rx_buf,
    )
    .await;
    assert_eq!(raw1.len(), 1);
    assert_eq!(raw1[0].seq, 1);
    assert_eq!(raw1[0].mcu_session_nonce, 0xEE01_0001);
    let (rx_us, cmd) = ep_cmd1.expect("Boot 1 Hold delivered");
    mux1.update_companion_command(rx_us, cmd);
    assert_eq!(
        mux1.step(boot1_us).authority(),
        ControlAuthority::CompanionAutonomous
    );

    // 3. Same-boot clock loss (> 200 ms silence -> Stale) + same-boot relock (same nonce 0xEE01_0001):
    //    existing staged revision re-delivers with seq == 2 and restores CompanionAutonomous.
    tokio::time::advance(Duration::from_millis(220)).await;
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    let obs_stale = handle.observe_state();
    assert_eq!(obs_stale.health.state, LinkHealthState::Stale);
    assert!(!obs_stale.health.clock_locked);
    // Drain any unanswered Pings queued during the blackout before starting same-boot recovery.
    let mut drain_buf = [0u8; 512];
    while let Ok(Ok(n)) = timeout(Duration::from_millis(1), mcu_rd.read(&mut drain_buf)).await {
        if n == 0 {
            break;
        }
        for &byte in &drain_buf[..n] {
            let _ = raw_dec.push_byte(byte);
        }
    }
    let h1_same = encode_mcu_frame(
        &McuFrame::Hello(HelloFrame::current(0xEE01_0001)),
        &mut wire_buf,
    )
    .unwrap()
    .to_vec();
    mcu_wr.write_all(&h1_same).await.unwrap();
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    // Restage fresh same-boot Hold while ClockSync is unlocked, then answer a fresh Ping so
    // ClockSync relocks on the SAME boot_session_epoch and delivers the already-staged revision.
    let now1_relock = handle.now_companion_us();
    assert!(handle.set_command_mode_for_boot(epoch1, now1_relock, CompanionMode::HoldPosition));
    tokio::time::advance(Duration::from_millis(25)).await;
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    let boot1_us = boot1_base_us + handle.now_companion_us();
    let (mut raw_recover, mut ep_cmd_recover) = pump_mcu(
        &mut mcu_rd,
        &mut mcu_wr,
        &mut ep1,
        &mut raw_dec,
        boot1_us,
        &mut wire_buf,
        &mut rx_buf,
    )
    .await;
    for _ in 0..12 {
        tokio::task::yield_now().await;
    }
    assert!(
        handle.observe_state().health.clock_locked,
        "same-boot Pong must relock ClockSync"
    );
    assert_eq!(handle.observe_state().boot_session_epoch, epoch1);
    tokio::time::advance(Duration::from_millis(25)).await;
    for _ in 0..12 {
        tokio::task::yield_now().await;
    }
    let boot1_us = boot1_base_us + handle.now_companion_us();
    let (raw_recover_b, ep_cmd_recover_b) = pump_mcu(
        &mut mcu_rd,
        &mut mcu_wr,
        &mut ep1,
        &mut raw_dec,
        boot1_us,
        &mut wire_buf,
        &mut rx_buf,
    )
    .await;
    raw_recover.extend(raw_recover_b);
    if ep_cmd_recover_b.is_some() {
        ep_cmd_recover = ep_cmd_recover_b;
    }
    assert_eq!(
        raw_recover.len(),
        1,
        "same-boot relock must deliver refreshed Hold"
    );
    let last_boot1_seq = raw_recover[0].seq;
    assert_eq!(last_boot1_seq, 2);
    let (rx_us, cmd) = ep_cmd_recover.expect("same-boot Hold delivered");
    mux1.update_companion_command(rx_us, cmd);
    assert_eq!(
        mux1.step(boot1_us).authority(),
        ControlAuthority::CompanionAutonomous
    );

    // 4. PRE-TICK REBOOT + CLOCK RELOCK WITH OLD `epoch1` HOLD STILL PENDING IN `mode_tx`:
    //    Do NOT call `clear_command_mode()` (simulating no edge tick before relock!).
    //    Stage a fresh `epoch1` Hold right before reboot so it is within the 200 ms producer window
    //    when Boot 2 relocks (ensuring `encode_command_staged` WOULD encode and increment `next_cmd_seq`
    //    if the pre-encode epoch comparison at trunk.rs were removed!).
    let pre_reboot_now = handle.now_companion_us();
    assert!(handle.set_command_mode_for_boot(epoch1, pre_reboot_now, CompanionMode::HoldPosition));
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    let boot1_us = boot1_base_us + handle.now_companion_us();
    let (raw_pre, _) = pump_mcu(
        &mut mcu_rd,
        &mut mcu_wr,
        &mut ep1,
        &mut raw_dec,
        boot1_us,
        &mut wire_buf,
        &mut rx_buf,
    )
    .await;
    let last_boot1_seq = raw_pre.last().map_or(last_boot1_seq, |c| c.seq);

    // Switch MCU to Boot 2 (nonce 0xEE02_0002), send Hello 2, advance 25 ms for Ping, answer Pong 2
    // so Boot 2 relocks ClockSync while the old `epoch1` revision is STILL pending in `mode_tx`!
    let mut ep2 = McuTrunkEndpoint::<8>::with_session_nonce(0xEE02_0002);
    let mut mux2 = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
    let boot2_base_us = 500_000u64;
    let h2 = encode_mcu_frame(
        &McuFrame::Hello(HelloFrame::current(0xEE02_0002)),
        &mut wire_buf,
    )
    .unwrap()
    .to_vec();
    mcu_wr.write_all(&h2).await.unwrap();
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    tokio::time::advance(Duration::from_millis(25)).await;
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    let boot2_us = boot2_base_us + handle.now_companion_us();
    let (raw_b2_a, ep_cmd_b2_a) = pump_mcu(
        &mut mcu_rd,
        &mut mcu_wr,
        &mut ep2,
        &mut raw_dec,
        boot2_us,
        &mut wire_buf,
        &mut rx_buf,
    )
    .await;
    for _ in 0..12 {
        tokio::task::yield_now().await;
    }
    // Atomically verify new boot_session_epoch AND clock_locked TOGETHER while old revision is still pending!
    let obs2 = handle.observe_state();
    assert!(obs2.boot_session_epoch > epoch1);
    assert!(
        obs2.health.clock_locked,
        "Boot 2 must have relocked ClockSync while old epoch1 revision is still pending"
    );
    let epoch2 = obs2.boot_session_epoch;

    // Advance across a command_interval tick so cmd_ticker also runs while old revision is pending.
    tokio::time::advance(Duration::from_millis(25)).await;
    for _ in 0..12 {
        tokio::task::yield_now().await;
    }
    let boot2_us = boot2_base_us + handle.now_companion_us();
    let (raw_b2_b, ep_cmd_b2_b) = pump_mcu(
        &mut mcu_rd,
        &mut mcu_wr,
        &mut ep2,
        &mut raw_dec,
        boot2_us,
        &mut wire_buf,
        &mut rx_buf,
    )
    .await;
    assert!(
        raw_b2_a.is_empty() && raw_b2_b.is_empty(),
        "zero raw CompanionCommand frames may be emitted on Boot 2 before fresh stage: a={raw_b2_a:?}, b={raw_b2_b:?}"
    );
    assert!(ep_cmd_b2_a.is_none() && ep_cmd_b2_b.is_none());
    assert_eq!(
        mux2.step(boot2_us).authority(),
        ControlAuthority::McuFailsafe
    );

    // 5. Now stage a FRESH current-boot command tagged with `epoch2`: verify its wire `seq` is
    //    EXACTLY `last_boot1_seq + 1` (proving the pre-encode check skipped `encode_command_staged`
    //    and consumed ZERO command sequence numbers across the pre-tick reboot + relock!).
    let now2 = handle.now_companion_us();
    assert!(handle.set_command_mode_for_boot(epoch2, now2, CompanionMode::HoldPosition));
    for _ in 0..12 {
        tokio::task::yield_now().await;
    }
    let boot2_us = boot2_base_us + handle.now_companion_us();
    let (raw_fresh, ep_cmd_fresh) = pump_mcu(
        &mut mcu_rd,
        &mut mcu_wr,
        &mut ep2,
        &mut raw_dec,
        boot2_us,
        &mut wire_buf,
        &mut rx_buf,
    )
    .await;
    assert_eq!(raw_fresh.len(), 1);
    assert_eq!(raw_fresh[0].mcu_session_nonce, 0xEE02_0002);
    assert_eq!(
        raw_fresh[0].seq,
        last_boot1_seq.wrapping_add(1),
        "pre-tick reboot + relock must not consume any command sequence number before fresh stage"
    );
    let (rx_us, cmd) = ep_cmd_fresh.expect("fresh Boot 2 Hold delivered");
    mux2.update_companion_command(rx_us, cmd);
    assert_eq!(
        mux2.step(boot2_us).authority(),
        ControlAuthority::CompanionAutonomous
    );

    let _ = handle.shutdown().await;
}

fn encode_test_command(
    seq: u32,
    mcu_session_nonce: u32,
    producer_mcu_us: u64,
    mode: CompanionMode,
) -> Vec<u8> {
    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
    encode_companion_frame(
        &CompanionFrame::Command(CompanionCommand {
            seq,
            mcu_session_nonce,
            producer_mcu_us,
            source_age_us: 0,
            mode,
        }),
        &mut wire_buf,
    )
    .expect("valid CompanionCommand frame")
    .to_vec()
}

// spec: mavlink-edge / DirectBench current-boot domain and guarded-write epoch gating
#[test]
fn mcu_sim_rx_stale_boot1_inflight_command_leaves_boot2_raw_count_zero_and_is_rejected() {
    let mut obs = McuSimObserved {
        boot_id: 0,
        active_boot_nonce: 0xCC01_0001,
        raw_commands_in_boot: 5,
        raw_stale_nonce_commands_in_boot: 2,
        commands_in_boot: 5,
        last_command_mode: Some(CompanionMode::HoldPosition),
        authority: Some(ControlAuthority::CompanionAutonomous),
        mux_teleop_vx: Some(1.0),
        safe_zero_motion: false,
        ever_companion_in_boot: true,
    };
    obs.reset_for_reboot(0xCC02_0002);
    assert_eq!(obs.boot_id, 1);
    assert_eq!(obs.active_boot_nonce, 0xCC02_0002);
    assert_eq!(obs.raw_commands_in_boot, 0);
    assert_eq!(obs.raw_stale_nonce_commands_in_boot, 0);
    assert_eq!(obs.commands_in_boot, 0);
    assert_eq!(obs.last_command_mode, None);
    assert_eq!(obs.authority, Some(ControlAuthority::McuFailsafe));
    assert_eq!(obs.mux_teleop_vx, None);
    assert!(obs.safe_zero_motion);
    assert!(!obs.ever_companion_in_boot);

    let mut raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
    let mut ep = McuTrunkEndpoint::<8>::new();
    ep.reseed_session_nonce(0xCC02_0002);
    let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
    let active_boot_nonce = ep.session_nonce();

    // Non-command Ping frame does not increment either command counter.
    let mut ping_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let ping_wire = encode_companion_frame(
        &CompanionFrame::Ping(PingFrame {
            ping_seq: 1,
            t1_companion_tx_us: 100_000,
        }),
        &mut ping_buf,
    )
    .expect("valid Ping frame")
    .to_vec();
    ingest_mcu_sim_rx_bytes(
        &mut raw_dec,
        &mut ep,
        &mut mux,
        &mut obs,
        active_boot_nonce,
        1_005_000,
        &ping_wire,
    );
    assert_eq!(obs.raw_commands_in_boot, 0);
    assert_eq!(obs.raw_stale_nonce_commands_in_boot, 0);
    assert_eq!(obs.commands_in_boot, 0);

    // Pre-reboot in-flight Boot 1 HoldPosition arriving after Boot 2 reset stays isolated from
    // Boot 2's raw-command counter and is rejected by McuTrunkEndpoint.
    let stale_boot1_hold =
        encode_test_command(7, 0xCC01_0001, 1_010_000, CompanionMode::HoldPosition);
    ingest_mcu_sim_rx_bytes(
        &mut raw_dec,
        &mut ep,
        &mut mux,
        &mut obs,
        active_boot_nonce,
        1_010_000,
        &stale_boot1_hold,
    );
    assert_eq!(obs.raw_commands_in_boot, 0);
    assert_eq!(obs.raw_stale_nonce_commands_in_boot, 1);
    assert_eq!(obs.commands_in_boot, 0);
    assert_eq!(obs.last_command_mode, None);
    assert_eq!(
        mux.step(1_010_000).authority(),
        ControlAuthority::McuFailsafe
    );
    assert!(rebooted_boot_is_quiet_before_fresh_command(
        &obs,
        1,
        0xCC02_0002
    ));

    // A second stale Boot 1 frame still leaves Boot 2 raw-command count at 0 and accepted count at 0.
    let stale_boot1_teleop = encode_test_command(
        8,
        0xCC01_0001,
        1_020_000,
        CompanionMode::TeleopVelocity {
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        },
    );
    ingest_mcu_sim_rx_bytes(
        &mut raw_dec,
        &mut ep,
        &mut mux,
        &mut obs,
        active_boot_nonce,
        1_020_000,
        &stale_boot1_teleop,
    );
    assert_eq!(obs.raw_commands_in_boot, 0);
    assert_eq!(obs.raw_stale_nonce_commands_in_boot, 2);
    assert_eq!(obs.commands_in_boot, 0);
    assert_eq!(obs.last_command_mode, None);
    assert_eq!(
        mux.step(1_020_000).authority(),
        ControlAuthority::McuFailsafe
    );
    assert!(rebooted_boot_is_quiet_before_fresh_command(
        &obs,
        1,
        0xCC02_0002
    ));
}

// spec: mavlink-edge / DirectBench current-boot domain and guarded-write epoch gating
#[test]
fn mcu_sim_rx_boot2_raw_command_before_fresh_command_increments_raw_count_and_fails_quiet_check() {
    let mut base_obs = McuSimObserved::default();
    base_obs.reset_for_reboot(0xCC02_0002);
    assert!(rebooted_boot_is_quiet_before_fresh_command(
        &base_obs,
        1,
        0xCC02_0002
    ));

    // Any raw Boot 2 command alone (even with commands_in_boot == 0 and McuFailsafe) fails the check.
    let mut raw_only_obs = base_obs.clone();
    record_raw_command_for_boot(
        &mut raw_only_obs,
        0xCC02_0002,
        &CompanionCommand {
            seq: 1,
            mcu_session_nonce: 0xCC02_0002,
            producer_mcu_us: 1_010_000,
            source_age_us: 0,
            mode: CompanionMode::HoldPosition,
        },
    );
    assert_eq!(raw_only_obs.raw_commands_in_boot, 1);
    assert_eq!(raw_only_obs.raw_stale_nonce_commands_in_boot, 0);
    assert_eq!(raw_only_obs.commands_in_boot, 0);
    assert!(!rebooted_boot_is_quiet_before_fresh_command(
        &raw_only_obs,
        1,
        0xCC02_0002
    ));

    // Each remaining quiet-boot guard must fail independently when violated.
    assert!(!rebooted_boot_is_quiet_before_fresh_command(
        &base_obs,
        2,
        0xCC02_0002
    ));
    assert!(!rebooted_boot_is_quiet_before_fresh_command(
        &base_obs,
        1,
        0xCC01_0001
    ));
    let mut accepted_only = base_obs.clone();
    accepted_only.commands_in_boot = 1;
    assert!(!rebooted_boot_is_quiet_before_fresh_command(
        &accepted_only,
        1,
        0xCC02_0002
    ));
    let mut ever_comp = base_obs.clone();
    ever_comp.ever_companion_in_boot = true;
    assert!(!rebooted_boot_is_quiet_before_fresh_command(
        &ever_comp,
        1,
        0xCC02_0002
    ));
    let mut comp_auth = base_obs.clone();
    comp_auth.authority = Some(ControlAuthority::CompanionAutonomous);
    assert!(!rebooted_boot_is_quiet_before_fresh_command(
        &comp_auth,
        1,
        0xCC02_0002
    ));
    let mut no_auth = base_obs.clone();
    no_auth.authority = None;
    assert!(!rebooted_boot_is_quiet_before_fresh_command(
        &no_auth,
        1,
        0xCC02_0002
    ));

    // Mixed single-read chunk: stale Boot 1 frame followed by a Boot 2 raw frame increments stale
    // count to 1, Boot 2 raw count to 1, and fails the pre-fresh-command check.
    let mut obs = base_obs;
    let mut raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
    let mut ep = McuTrunkEndpoint::<8>::new();
    ep.reseed_session_nonce(0xCC02_0002);
    let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
    let active_boot_nonce = ep.session_nonce();

    let mut mixed_chunk =
        encode_test_command(9, 0xCC01_0001, 1_010_000, CompanionMode::HoldPosition);
    let boot2_cmd = encode_test_command(1, 0xCC02_0002, 1_010_000, CompanionMode::HoldPosition);
    mixed_chunk.extend_from_slice(&boot2_cmd);

    ingest_mcu_sim_rx_bytes(
        &mut raw_dec,
        &mut ep,
        &mut mux,
        &mut obs,
        active_boot_nonce,
        1_010_000,
        &mixed_chunk,
    );
    assert_eq!(obs.raw_stale_nonce_commands_in_boot, 1);
    assert_eq!(obs.raw_commands_in_boot, 1);
    assert_eq!(obs.commands_in_boot, 1);
    assert_eq!(obs.last_command_mode, Some(CompanionMode::HoldPosition));
    assert_eq!(
        mux.step(1_010_000).authority(),
        ControlAuthority::CompanionAutonomous
    );
    assert!(!rebooted_boot_is_quiet_before_fresh_command(
        &obs,
        1,
        0xCC02_0002
    ));

    // Replayed-seq Boot 2 frame is dropped by McuTrunkEndpoint (commands_in_boot stays 1) while
    // still incrementing raw_commands_in_boot to 2 before endpoint filtering.
    ingest_mcu_sim_rx_bytes(
        &mut raw_dec,
        &mut ep,
        &mut mux,
        &mut obs,
        active_boot_nonce,
        1_015_000,
        &boot2_cmd,
    );
    assert_eq!(obs.raw_commands_in_boot, 2);
    assert_eq!(obs.commands_in_boot, 1);
    assert_eq!(obs.raw_stale_nonce_commands_in_boot, 1);
}

// spec: mavlink-edge / DirectBench current-boot domain and guarded-write epoch gating
#[test]
fn mcu_sim_rx_fresh_boot2_operator_commands_increment_raw_and_accepted_counts() {
    let mut obs = McuSimObserved::default();
    obs.reset_for_reboot(0xCC02_0002);
    let mut raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
    let mut ep = McuTrunkEndpoint::<8>::new();
    ep.reseed_session_nonce(0xCC02_0002);
    let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
    let active_boot_nonce = ep.session_nonce();

    // 1. Pre-reboot Boot 1 frame arrives first after reboot reset -> Boot 2 stays quiet.
    let stale_boot1 = encode_test_command(10, 0xCC01_0001, 1_005_000, CompanionMode::HoldPosition);
    ingest_mcu_sim_rx_bytes(
        &mut raw_dec,
        &mut ep,
        &mut mux,
        &mut obs,
        active_boot_nonce,
        1_005_000,
        &stale_boot1,
    );
    assert_eq!(obs.raw_commands_in_boot, 0);
    assert_eq!(obs.raw_stale_nonce_commands_in_boot, 1);
    assert_eq!(obs.commands_in_boot, 0);
    assert_eq!(
        mux.step(1_005_000).authority(),
        ControlAuthority::McuFailsafe
    );
    assert!(rebooted_boot_is_quiet_before_fresh_command(
        &obs,
        1,
        0xCC02_0002
    ));

    // 2. Fresh Boot 2 operator HoldPosition increments both raw_commands_in_boot and commands_in_boot.
    let fresh_hold = encode_test_command(1, 0xCC02_0002, 1_020_000, CompanionMode::HoldPosition);
    ingest_mcu_sim_rx_bytes(
        &mut raw_dec,
        &mut ep,
        &mut mux,
        &mut obs,
        active_boot_nonce,
        1_020_000,
        &fresh_hold,
    );
    assert_eq!(obs.raw_commands_in_boot, 1);
    assert_eq!(obs.commands_in_boot, 1);
    assert_eq!(obs.raw_stale_nonce_commands_in_boot, 1);
    assert_eq!(obs.last_command_mode, Some(CompanionMode::HoldPosition));
    assert_eq!(
        mux.step(1_020_000).authority(),
        ControlAuthority::CompanionAutonomous
    );

    // 3. Subsequent fresh Boot 2 operator TeleopVelocity increments both counters to 2.
    let teleop_mode = CompanionMode::TeleopVelocity {
        vx_m_s: 0.75,
        vy_m_s: 0.0,
        vz_m_s: 0.0,
        yaw_rate_rad_s: 0.0,
    };
    let fresh_teleop = encode_test_command(2, 0xCC02_0002, 1_040_000, teleop_mode);
    ingest_mcu_sim_rx_bytes(
        &mut raw_dec,
        &mut ep,
        &mut mux,
        &mut obs,
        active_boot_nonce,
        1_040_000,
        &fresh_teleop,
    );
    assert_eq!(obs.raw_commands_in_boot, 2);
    assert_eq!(obs.commands_in_boot, 2);
    assert_eq!(obs.raw_stale_nonce_commands_in_boot, 1);
    assert_eq!(obs.last_command_mode, Some(teleop_mode));
    assert_eq!(
        mux.step(1_040_000).authority(),
        ControlAuthority::CompanionTeleop
    );
}

// spec: mavlink-edge / Runtime #148 AUTOPILOT_VERSION discovery via MAV_CMD_REQUEST_MESSAGE (512)
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn direct_bench_autopilot_version_gates_pre_loaded_and_tracks_hello_and_reboot() {
    let (comp_io, mut mcu_io) = tokio::io::duplex(8192);
    let (comp_rd, comp_wr) = tokio::io::split(comp_io);
    let trunk_cfg = TrunkConfig {
        sysid: 1,
        mavlink_udp: Some("127.0.0.1:0".to_string()),
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(comp_rd, comp_wr, trunk_cfg.clone()).unwrap();
    let edge = start_trunk_mavlink_udp(&trunk_cfg, &handle).await.unwrap();
    let gcs = UdpSocket::bind("127.0.0.1:0").await.unwrap();

    let req_512 = gcs_frame(MavlinkMessage::CommandLong(CommandLongMsg {
        target_system: 1,
        target_component: MAV_COMP_ID_AUTOPILOT1,
        command: MAV_CMD_REQUEST_MESSAGE,
        confirmation: 0,
        param1: 148.0,
        param2: 0.0,
        param3: 0.0,
        param4: 0.0,
        param5: 0.0,
        param6: 0.0,
        param7: 0.0,
    }));

    // 1. Pre-Loaded (no telemetry yet): DirectBench denies 512(148) with zero #148 emitted so
    //    the placeholder Quadcopter domain never leaks into capabilities.
    send_and_expect_ack(
        &gcs,
        edge.local_addr(),
        &req_512,
        MAV_CMD_REQUEST_MESSAGE,
        MAV_RESULT_DENIED,
    )
    .await;
    assert!(
        recv_matching(&gcs, Duration::from_millis(80), |f| match f.message {
            MavlinkMessage::AutopilotVersion(v) => Some(v),
            _ => None,
        })
        .await
        .is_none(),
        "pre-Loaded DirectBench must never emit #148"
    );

    async fn recv_accepted_version(sock: &UdpSocket) -> AutopilotVersionMsg {
        let mut ack_ok = false;
        let mut ver: Option<AutopilotVersionMsg> = None;
        let mut buf = [0u8; 4096];
        let deadline = Instant::now() + Duration::from_secs(2);
        while (!ack_ok || ver.is_none()) && Instant::now() < deadline {
            let rem = deadline.saturating_duration_since(Instant::now());
            let (n, _) = timeout(rem, sock.recv_from(&mut buf))
                .await
                .expect("expected #77 ACCEPTED + #148")
                .unwrap();
            for f in MavlinkStreamParser::new()
                .push_bytes(&buf[..n])
                .into_iter()
                .flatten()
            {
                match f.message {
                    MavlinkMessage::CommandAck(ack) if ack.command == MAV_CMD_REQUEST_MESSAGE => {
                        assert_eq!(ack.result, MAV_RESULT_ACCEPTED);
                        ack_ok = true;
                    }
                    MavlinkMessage::AutopilotVersion(v) => ver = Some(v),
                    _ => {}
                }
            }
        }
        ver.expect("missing #148 AUTOPILOT_VERSION")
    }

    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let mut health = handle.health_receiver();

    // 2. Post-Loaded Biped telemetry BEFORE HelloFrame: #148 returns [0; 8] build ID and
    //    clears SET_POSITION_TARGET_LOCAL_NED for legged domain.
    let biped_telem = make_telemetry(
        100_000,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
        ControlAuthority::McuFailsafe,
    );
    let biped_bytes = encode_mcu_frame(&McuFrame::Telemetry(biped_telem), &mut wire_buf)
        .unwrap()
        .to_vec();
    mcu_io.write_all(&biped_bytes).await.unwrap();
    timeout(
        Duration::from_secs(1),
        health.wait_for(|h| h.mcu_domain == Some(VehicleDomain::Biped)),
    )
    .await
    .expect("trunk must confirm Loaded Biped")
    .unwrap();
    tokio::time::sleep(Duration::from_millis(5)).await;
    gcs.send_to(&req_512, edge.local_addr()).await.unwrap();
    let v_pre_hello = recv_accepted_version(&gcs).await;
    assert_eq!(v_pre_hello.flight_custom_version, [0u8; 8]);
    assert_eq!(
        v_pre_hello.middleware_custom_version,
        bbwire::WIRE_BUILD_ID.to_le_bytes()
    );
    assert_eq!(
        v_pre_hello.capabilities,
        MAV_PROTOCOL_CAPABILITY_MAVLINK2
            | MAV_PROTOCOL_CAPABILITY_MISSION_INT
            | MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST
    );

    // 3. Boot 1 HelloFrame + Loaded Biped telemetry: #148 reports Boot 1 build_id.
    let build1: u64 = 0xCAFE_BABE_1234_5678;
    let mut h1 = HelloFrame::current(0x1111);
    h1.build_id = build1;
    let h1_bytes = encode_mcu_frame(&McuFrame::Hello(h1), &mut wire_buf)
        .unwrap()
        .to_vec();
    mcu_io.write_all(&h1_bytes).await.unwrap();
    let biped_telem2 = make_telemetry(
        120_000,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
        ControlAuthority::McuFailsafe,
    );
    let biped_bytes2 = encode_mcu_frame(&McuFrame::Telemetry(biped_telem2), &mut wire_buf)
        .unwrap()
        .to_vec();
    mcu_io.write_all(&biped_bytes2).await.unwrap();
    timeout(
        Duration::from_secs(1),
        health.wait_for(|h| {
            h.peer_build_id == Some(build1) && h.mcu_domain == Some(VehicleDomain::Biped)
        }),
    )
    .await
    .expect("trunk must confirm Boot 1 Hello + Biped telemetry")
    .unwrap();
    tokio::time::sleep(Duration::from_millis(5)).await;
    gcs.send_to(&req_512, edge.local_addr()).await.unwrap();
    let v_boot1 = recv_accepted_version(&gcs).await;
    assert_eq!(v_boot1.flight_custom_version, build1.to_le_bytes());
    assert_eq!(
        v_boot1.capabilities,
        MAV_PROTOCOL_CAPABILITY_MAVLINK2
            | MAV_PROTOCOL_CAPABILITY_MISSION_INT
            | MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST
    );

    // 4. MCU reboot (Boot 2 HelloFrame with new nonce & build_id) + Loaded Rover telemetry:
    //    #148 updates immediately to Boot 2 build_id and rigid Rover capabilities.
    let build2: u64 = 0x8765_4321_FEED_FACE;
    let mut h2 = HelloFrame::current(0x2222);
    h2.build_id = build2;
    let h2_bytes = encode_mcu_frame(&McuFrame::Hello(h2), &mut wire_buf)
        .unwrap()
        .to_vec();
    mcu_io.write_all(&h2_bytes).await.unwrap();
    let rover_telem = make_telemetry(
        50_000,
        Some(VehicleDomain::Rover),
        ParamLoadStatus::Loaded,
        ControlAuthority::McuFailsafe,
    );
    let rover_bytes = encode_mcu_frame(&McuFrame::Telemetry(rover_telem), &mut wire_buf)
        .unwrap()
        .to_vec();
    mcu_io.write_all(&rover_bytes).await.unwrap();
    timeout(
        Duration::from_secs(1),
        health.wait_for(|h| {
            h.peer_build_id == Some(build2) && h.mcu_domain == Some(VehicleDomain::Rover)
        }),
    )
    .await
    .expect("trunk must confirm Boot 2 Hello + Rover telemetry")
    .unwrap();
    tokio::time::sleep(Duration::from_millis(5)).await;
    gcs.send_to(&req_512, edge.local_addr()).await.unwrap();
    let v_boot2 = recv_accepted_version(&gcs).await;
    assert_eq!(v_boot2.flight_custom_version, build2.to_le_bytes());
    assert_eq!(
        v_boot2.capabilities,
        MAV_PROTOCOL_CAPABILITY_MAVLINK2
            | MAV_PROTOCOL_CAPABILITY_MISSION_INT
            | MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST
            | MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED
    );

    edge.stop().await;
    let _ = handle.shutdown().await;
}

// spec: mavlink-edge / Runtime read-only 0xB1 MAVLink PARAM_* list/read service and permanent safety fence
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn direct_bench_param_service_withholds_pre_loaded_pre_snapshot_and_across_reboot() {
    use std::collections::BTreeMap;

    let (comp_io, mut mcu_io) = tokio::io::duplex(16_384);
    let (comp_rd, comp_wr) = tokio::io::split(comp_io);
    let trunk_cfg = TrunkConfig {
        sysid: 1,
        mavlink_udp: Some("127.0.0.1:0".to_string()),
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(comp_rd, comp_wr, trunk_cfg.clone()).unwrap();
    let edge = start_trunk_mavlink_udp(&trunk_cfg, &handle).await.unwrap();
    let gcs = UdpSocket::bind("127.0.0.1:0").await.unwrap();

    let req_list = gcs_frame(MavlinkMessage::ParamRequestList(ParamRequestListMsg {
        target_system: 1,
        target_component: MAV_COMP_ID_AUTOPILOT1,
    }));
    let req_pwm = gcs_frame(MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
        param_index: -1,
        target_system: 1,
        target_component: MAV_COMP_ID_AUTOPILOT1,
        param_id: *b"SYS_ACT_PWM_HZ\0\0",
    }));
    let req_set = gcs_frame(MavlinkMessage::ParamSet(ParamSetMsg {
        param_value: 999.0,
        target_system: 1,
        target_component: MAV_COMP_ID_AUTOPILOT1,
        param_id: *b"SYS_ACT_PWM_HZ\0\0",
        param_type: 3,
    }));

    let make_snap = |nonce: u32, generation: u32, pwm_hz: u16| ParamSnapshot {
        session_nonce: nonce,
        param_status: ParamLoadStatus::Loaded,
        generation,
        values: Some(ParamSnapshotValues {
            gyro_bias_rad_s: [0.0; 3],
            accel_bias_m_s2: [0.0; 3],
            accel_scale: [1.0; 3],
            imu_rotation: 0,
            vehicle_domain: 1,
            actuator_pwm_hz: pwm_hz,
            rc_receiver_mode: 0,
            rc_policy: 0,
            trunk_baud: 0,
            gains: [
                0.5, 0.3, 0.4, 0.5, 1.5, 0.2, 0.3, 4.0, 0.15, 0.25, 2.0, 1.5, 0.6, 0.5, 1.2, 1.5,
                1.0, 0.7, 0.5, 0.4,
            ],
        }),
    };

    // 1. Pre-Loaded: #21, #20, and #23 all emit zero frames on DirectBench.
    for pkt in [&req_list, &req_pwm, &req_set] {
        gcs.send_to(pkt, edge.local_addr()).await.unwrap();
    }
    assert!(
        recv_matching(&gcs, Duration::from_millis(100), |f| Some(
            f.message.clone()
        ))
        .await
        .is_none(),
        "pre-Loaded DirectBench must emit zero frames for #20/#21/#23"
    );

    // 2. Post-Loaded Boot 1 Hello + Telemetry WITHOUT ParamSnapshot:
    //    #21/#20 withhold #22; #23 emits only PARAM: read-only without #22.
    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let mut health = handle.health_receiver();
    let nonce1 = 0x1111_AAAA;
    mcu_io
        .write_all(
            encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(nonce1)), &mut wire_buf).unwrap(),
        )
        .await
        .unwrap();
    let t1 = make_telemetry(
        100_000,
        Some(VehicleDomain::Rover),
        ParamLoadStatus::Loaded,
        ControlAuthority::McuFailsafe,
    );
    mcu_io
        .write_all(encode_mcu_frame(&McuFrame::Telemetry(t1), &mut wire_buf).unwrap())
        .await
        .unwrap();
    timeout(
        Duration::from_secs(1),
        health.wait_for(|h| h.mcu_domain == Some(VehicleDomain::Rover)),
    )
    .await
    .unwrap()
    .unwrap();
    tokio::time::sleep(Duration::from_millis(5)).await;

    gcs.send_to(&req_list, edge.local_addr()).await.unwrap();
    gcs.send_to(&req_pwm, edge.local_addr()).await.unwrap();
    assert!(
        recv_matching(&gcs, Duration::from_millis(80), |f| match f.message {
            MavlinkMessage::ParamValue(pv) => Some(pv),
            _ => None,
        })
        .await
        .is_none(),
        "pre-snapshot DirectBench must withhold #22"
    );
    gcs.send_to(&req_set, edge.local_addr()).await.unwrap();
    let pre_warn = recv_matching(&gcs, Duration::from_secs(1), |f| match &f.message {
        MavlinkMessage::StatusText(st) => Some(st.clone()),
        MavlinkMessage::ParamValue(pv) => panic!("must not emit #22 pre-snapshot: {pv:?}"),
        _ => None,
    })
    .await
    .expect("post-Loaded pre-snapshot #23 must emit PARAM: read-only");
    assert_eq!(pre_warn.severity, MAV_SEVERITY_WARNING);
    assert_eq!(pre_warn.text, "PARAM: read-only");

    // 3. Boot 1 ParamSnapshot (pwm = 400): #21 returns all 35 values, #23 echoes unchanged 400 + warning.
    mcu_io
        .write_all(
            encode_mcu_frame(
                &McuFrame::ParamSnapshot(make_snap(nonce1, 1, 400)),
                &mut wire_buf,
            )
            .unwrap(),
        )
        .await
        .unwrap();
    timeout(Duration::from_secs(1), async {
        while handle.observe_state().param_snapshot.is_none() {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .unwrap();
    gcs.send_to(&req_list, edge.local_addr()).await.unwrap();
    let mut boot1_params = BTreeMap::<u16, ParamValueMsg>::new();
    let mut rx_buf = [0u8; 4096];
    let dl1 = Instant::now() + Duration::from_secs(2);
    while boot1_params.len() < 35 && Instant::now() < dl1 {
        let rem = dl1.saturating_duration_since(Instant::now());
        let (n, _) = timeout(rem, gcs.recv_from(&mut rx_buf))
            .await
            .expect("Boot 1 #21 must return 35 #22 frames")
            .unwrap();
        for f in MavlinkStreamParser::new()
            .push_bytes(&rx_buf[..n])
            .into_iter()
            .flatten()
        {
            if let MavlinkMessage::ParamValue(pv) = f.message {
                boot1_params.insert(pv.param_index, pv);
            }
        }
    }
    assert_eq!(boot1_params.len(), 35);
    assert_eq!(boot1_params[&11].param_value, 400.0);

    // 3b. Stale blackout (> 200 ms without MCU frames) on live DirectBench UDP:
    //     #21 and #20 withhold #22 immediately, #23 emits only PARAM: read-only, and resuming
    //     same-boot Hello recovers normal #20 replies.
    tokio::time::sleep(Duration::from_millis(220)).await;
    assert_eq!(handle.observe_state().health.state, LinkHealthState::Stale);
    gcs.send_to(&req_list, edge.local_addr()).await.unwrap();
    gcs.send_to(&req_pwm, edge.local_addr()).await.unwrap();
    assert!(
        recv_matching(&gcs, Duration::from_millis(80), |f| match f.message {
            MavlinkMessage::ParamValue(pv) => Some(pv),
            _ => None,
        })
        .await
        .is_none(),
        "stale DirectBench must withhold #22 for #21/#20"
    );
    gcs.send_to(&req_set, edge.local_addr()).await.unwrap();
    let stale_warn = recv_matching(&gcs, Duration::from_secs(1), |f| match &f.message {
        MavlinkMessage::StatusText(st) => Some(st.clone()),
        MavlinkMessage::ParamValue(pv) => panic!("stale DirectBench #23 must not emit #22: {pv:?}"),
        _ => None,
    })
    .await
    .expect("stale DirectBench #23 must emit PARAM: read-only");
    assert_eq!(stale_warn.severity, MAV_SEVERITY_WARNING);
    assert_eq!(stale_warn.text, "PARAM: read-only");

    mcu_io
        .write_all(
            encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(nonce1)), &mut wire_buf).unwrap(),
        )
        .await
        .unwrap();
    timeout(Duration::from_secs(1), async {
        while handle.observe_state().health.state == LinkHealthState::Stale {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .unwrap();
    gcs.send_to(&req_pwm, edge.local_addr()).await.unwrap();
    let rec_pwm = recv_matching(&gcs, Duration::from_secs(1), |f| match f.message {
        MavlinkMessage::ParamValue(pv) => Some(pv),
        _ => None,
    })
    .await
    .expect("recovered DirectBench #20 must resume returning Boot 1 400 Hz");
    assert_eq!(rec_pwm.param_value, 400.0);

    // 4. MCU reboot (Boot 2 Hello nonce2 + Loaded Telemetry WITHOUT Boot 2 ParamSnapshot yet):
    //    Boot 1 snapshot is cleared atomically and #21/#20 withhold #22 until Boot 2 snapshot arrives.
    let nonce2 = 0x2222_BBBB;
    mcu_io
        .write_all(
            encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(nonce2)), &mut wire_buf).unwrap(),
        )
        .await
        .unwrap();
    let t2 = make_telemetry(
        50_000,
        Some(VehicleDomain::Rover),
        ParamLoadStatus::Loaded,
        ControlAuthority::McuFailsafe,
    );
    mcu_io
        .write_all(encode_mcu_frame(&McuFrame::Telemetry(t2), &mut wire_buf).unwrap())
        .await
        .unwrap();
    timeout(Duration::from_secs(1), async {
        while handle.observe_state().param_snapshot.is_some()
            || handle.observe_state().telemetry.map(|(t, _)| t.uptime_us) != Some(50_000)
        {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .unwrap();
    tokio::time::sleep(Duration::from_millis(5)).await;
    gcs.send_to(&req_list, edge.local_addr()).await.unwrap();
    assert!(
        recv_matching(&gcs, Duration::from_millis(80), |f| match f.message {
            MavlinkMessage::ParamValue(pv) => Some(pv),
            _ => None,
        })
        .await
        .is_none(),
        "post-reboot DirectBench must withhold stale Boot 1 #22 before Boot 2 ParamSnapshot"
    );

    // 5. Boot 2 ParamSnapshot (pwm = 250): #20 immediately serves Boot 2's 250 Hz.
    mcu_io
        .write_all(
            encode_mcu_frame(
                &McuFrame::ParamSnapshot(make_snap(nonce2, 2, 250)),
                &mut wire_buf,
            )
            .unwrap(),
        )
        .await
        .unwrap();
    timeout(Duration::from_secs(1), async {
        while handle.observe_state().param_snapshot.is_none() {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .unwrap();
    gcs.send_to(&req_pwm, edge.local_addr()).await.unwrap();
    let boot2_pwm = recv_matching(&gcs, Duration::from_secs(1), |f| match f.message {
        MavlinkMessage::ParamValue(pv) => Some(pv),
        _ => None,
    })
    .await
    .expect("Boot 2 #20 must return new boot's ParamValue");
    assert_eq!(boot2_pwm.param_value, 250.0);

    edge.stop().await;
    let _ = handle.shutdown().await;
}
