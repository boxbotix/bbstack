// SPDX-License-Identifier: Apache-2.0 OR MIT

//! End-to-end host integration tests for `bbnav trunk --mavlink-udp` (`LinkTier::DirectBench`,
//! `#106`) over `tokio::io::duplex` against `bbwire::McuTrunkEndpoint` and `bbcore::CommandMux`.

use bbcore::{CommandMux, MuxCommand, RcPolicy};
use bbnav::mavlink::{
    CommandLongMsg, HeartbeatMsg, MAV_CMD_COMPONENT_ARM_DISARM, MAV_CMD_DO_SET_MODE,
    MAV_CMD_USER_1, MAV_COMP_ID_AUTOPILOT1, MAV_FRAME_BODY_NED, MAV_FRAME_LOCAL_NED,
    MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED, MAV_TYPE_GCS,
    MavlinkFrame, MavlinkMessage, MavlinkStreamParser, MavlinkUdpBind,
    POSITION_TARGET_VELOCITY_YAW_RATE_MASK, SetPositionTargetLocalNedMsg, decode_vehicle_heartbeat,
    encode_frame,
};
use bbnav::{
    EdgeIngress, LinkHealthState, LinkTier, TrunkConfig, spawn_companion_trunk_io,
    start_trunk_mavlink_udp,
};
use bbwire::{
    CompanionMode, ControlAuthority, ImuTelemetry, MAX_WIRE_FRAME_LEN, McuFrame, McuTelemetry,
    McuTrunkEndpoint, ParamLoadStatus, VehicleDomain, encode_mcu_frame,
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
    commands_in_boot: u64,
    last_command_mode: Option<CompanionMode>,
    authority: Option<ControlAuthority>,
    mux_teleop_vx: Option<f32>,
    safe_zero_motion: bool,
    ever_companion_in_boot: bool,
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
                    let rx = ep.ingest_rx_bytes(now_mcu_us, &rx_buf[..n]);
                    if let Some((rx_us, cmd)) = rx.latest_command {
                        mux.update_companion_command(rx_us, cmd);
                        let mut g = obs.lock().unwrap();
                        g.commands_in_boot += 1;
                        g.last_command_mode = Some(cmd.mode);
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
                        mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
                        boot_origin = Instant::now();
                        {
                            let mut g = obs.lock().unwrap();
                            g.boot_id += 1;
                            g.commands_in_boot = 0;
                            g.last_command_mode = None;
                            g.authority = Some(ControlAuthority::McuFailsafe);
                            g.mux_teleop_vx = None;
                            g.safe_zero_motion = true;
                            g.ever_companion_in_boot = false;
                        }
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
        assert_eq!(
            snap.commands_in_boot, 0,
            "zero old staged Hold commands may reach rebooted MCU"
        );
        assert!(
            !snap.ever_companion_in_boot,
            "rebooted mux must never retake companion authority from old staged Hold"
        );
        assert_eq!(snap.authority, Some(ControlAuthority::McuFailsafe));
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
    assert_eq!(
        mcu_obs.lock().unwrap().authority,
        Some(ControlAuthority::CompanionAutonomous)
    );
    assert!(mcu_obs.lock().unwrap().commands_in_boot >= 1);

    edge.stop().await;
    let _ = mcu_stop_tx.send(true);
    let _ = handle.shutdown().await;
    let _ = mcu_task.await;
}

/// AsyncWrite wrapper around the companion TX duplex half that can deterministically block
/// writes before their first byte, notify tests when parked inside `PurgeGuardedWriter::poll_write`,
/// and release writes before `write_timeout`.
#[derive(Default)]
struct TxGateState {
    blocked: bool,
    parked_polls: usize,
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
            if g.blocked {
                g.parked_polls += 1;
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

    // Long ping/command intervals and 250 ms write timeout ensure that when we arm the gate and
    // send DO_SET_MODE, the writer parks on the encoded HoldPosition (not a Ping) and releases
    // well before write_timeout after the reboot Hello arrives.
    let cfg = TrunkConfig {
        ping_interval_us: 100_000,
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

    // Step 2: Block companion TX before first byte, then send loopback DO_SET_MODE Rover Hold so
    //         the writer passes the pre-encode boot_session_epoch check, encodes HoldPosition,
    //         and parks inside PurgeGuardedWriter::poll_write.
    let client = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    {
        let mut g = tx_gate.lock().unwrap();
        g.blocked = true;
        g.parked_polls = 0;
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
    assert!(
        tx_gate.lock().unwrap().parked_polls >= 1,
        "encoded boot-tagged Hold must be parked in PurgeGuardedWriter::poll_write"
    );

    // Step 3: While TX stays blocked, switch to a fresh Boot 2 McuTrunkEndpoint (changed Hello
    //         nonce) and deliver Boot 2 Hello on RX so invalidate_boot_session increments the epoch.
    let mut ep2 = McuTrunkEndpoint::<8>::new();
    ep2.reseed_session_nonce(0xDD02_0002);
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

    // Step 4: Release TX well before the 250 ms write timeout and run Boot 2 Pong + Loaded
    //         telemetry. Verify zero old HoldPosition frames reach ep2 and trunk stays running.
    let waker = {
        let mut g = tx_gate.lock().unwrap();
        g.blocked = false;
        g.waker.take().expect("parked writer waker")
    };
    waker.wake();

    let boot2_origin = Instant::now();
    let boot2_us =
        || 500_000_u64 + u64::try_from(boot2_origin.elapsed().as_micros()).unwrap_or(u64::MAX);
    let mut boot2_old_cmds = 0u64;
    let observe_end = Instant::now() + Duration::from_millis(160);
    while Instant::now() < observe_end {
        if let Ok(Ok(n)) = timeout(Duration::from_millis(10), mcu_rd.read(&mut rx_buf)).await
            && n > 0
        {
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
    assert_eq!(
        boot2_old_cmds, 0,
        "abandoned old HoldPosition must not reach the new Boot 2 endpoint"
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

    // Step 5: Issue a fresh current-boot DO_SET_MODE Rover Hold -> delivered to ep2 -> CompanionAutonomous.
    send_and_expect_ack(
        &client,
        edge_addr,
        &do_set_mode_frame(5, ROVER_HOLD_MODE_WORD),
        MAV_CMD_DO_SET_MODE,
        MAV_RESULT_ACCEPTED,
    )
    .await;
    let mut boot2_fresh_cmds = 0u64;
    let fresh_deadline = Instant::now() + Duration::from_secs(2);
    while mux2.step(boot2_us()).authority() != ControlAuthority::CompanionAutonomous
        && Instant::now() < fresh_deadline
    {
        if let Ok(Ok(n)) = timeout(Duration::from_millis(10), mcu_rd.read(&mut rx_buf)).await
            && n > 0
        {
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
    assert_eq!(
        mux2.step(boot2_us()).authority(),
        ControlAuthority::CompanionAutonomous
    );

    edge.stop().await;
    let _ = handle.shutdown().await;
}
