// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::path::PathBuf;
use std::time::Duration;

use bbcore::{JointBusTelemetry, LEGGED_CROUCH_DURATION_US, LeggedPosturePhase, RcPolicy};
use bbnav::{
    ARM_INTENT_MAX_COMPANION_AGE_US, BblinkClientKey, BblinkCmdReject, BblinkRejectReason,
    BblinkSupervisoryCmd, BblinkTeleopArbiter, BblinkVelocityCmd, CompanionTrunkHandle,
    LeggedTeleopPosture, LinkTier, PolicySupervisor, TrunkConfig, TrunkTapEvent,
    body_frd_to_local_ned_xy, load_0600_client_key, local_ned_to_body_frd_xy, parse_pubkey_hex,
    parse_trunk_args, spawn_companion_trunk_io,
};
use bbpolicy::{CommandedTwist, PolicyConfig, PolicyRunner};
use bbsim::{SitlConfig, VirtualReflexNode};
use bbwire::{
    CompanionFrame, CompanionFrameDecoder, CompanionMode, ControlAuthority, HelloFrame,
    JointTelemetry, MAX_COBS_BODY_LEN, MAX_JOINTS, MAX_WIRE_FRAME_LEN, McuFrame, McuTrunkEndpoint,
    VehicleDomain, encode_mcu_frame,
};
use tokio::io::{AsyncReadExt, AsyncWriteExt};

fn fixture_onnx_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("bbpolicy")
        .join("tests")
        .join("fixtures")
        .join("mlp_4dof.onnx")
}

fn fixture_4dof_policy_config() -> PolicyConfig {
    PolicyConfig {
        active_mask: 0b0000_0000_0000_1111,
        q_default_rad: [0.0; MAX_JOINTS],
        q_min_rad: [-1.5; MAX_JOINTS],
        q_max_rad: [1.5; MAX_JOINTS],
        action_scale: [0.25; MAX_JOINTS],
        action_clip: 1.0,
        kp_scale: [1.0; MAX_JOINTS],
        kd_scale: [0.5; MAX_JOINTS],
    }
}

fn make_policy_runner() -> PolicyRunner {
    PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config()).unwrap()
}

fn spawn_node_trunk(
    domain: VehicleDomain,
) -> (
    VirtualReflexNode,
    CompanionTrunkHandle,
    tokio::io::DuplexStream,
) {
    let node = VirtualReflexNode::with_physics_and_rc_policy(
        domain,
        RcPolicy::Optional,
        SitlConfig::default(),
    );
    let (comp_io, mcu_io) = tokio::io::duplex(32_768);
    let (rx, tx) = tokio::io::split(comp_io);
    let cfg = TrunkConfig {
        baud_rate: 3_000_000,
        sysid: 1,
        ping_interval_us: 25_000,
        command_interval_us: 20_000,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(rx, tx, cfg).unwrap();
    (node, handle, mcu_io)
}

fn write_key_file(path: &std::path::Path, bytes: &[u8], mode: u32) {
    std::fs::write(path, bytes).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(mode)).unwrap();
    }
}

fn healthy_biped_joint_bus_telem(now_us: u64) -> JointBusTelemetry {
    JointBusTelemetry {
        uptime_us: now_us,
        active_mask: 0x1FFF,
        pos_rad: [0.0; MAX_JOINTS],
        vel_rad_s: [0.0; MAX_JOINTS],
        trq_nm: [0.0; MAX_JOINTS],
        vbus_mv: [11_400, 0],
        temp_c: [30; MAX_JOINTS],
        fault: [0; MAX_JOINTS],
    }
}

fn wire_joint_telemetry(now_us: u64) -> JointTelemetry {
    JointTelemetry::from_physical(
        now_us,
        0x1FFF,
        &[0.0; MAX_JOINTS],
        &[0.0; MAX_JOINTS],
        &[0.0; MAX_JOINTS],
        &[1.0; MAX_JOINTS],
        &[0.5; MAX_JOINTS],
        [11_400, 0],
        [30; MAX_JOINTS],
        [0; MAX_JOINTS],
    )
    .unwrap()
}

/// Pumps one VirtualReflexNode tick and exchanges raw wire bytes across `mcu_io`.
async fn pump_node_tick(
    node: &mut VirtualReflexNode,
    mcu_io: &mut tokio::io::DuplexStream,
    mcu_us: u64,
    emit_joints: bool,
) -> Vec<CompanionFrame> {
    let mut rx_buf = [0u8; 4096];
    let mut observed = Vec::new();
    let mut spy = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
    while let Ok(Ok(n)) =
        tokio::time::timeout(Duration::from_millis(0), mcu_io.read(&mut rx_buf)).await
    {
        if n == 0 {
            break;
        }
        for &b in &rx_buf[..n] {
            if let Some(Ok(frame)) = spy.push_byte(b) {
                observed.push(frame);
            }
        }
        node.feed_companion_bytes(mcu_us, &rx_buf[..n]);
    }
    if emit_joints {
        node.set_joint_telemetry(healthy_biped_joint_bus_telem(mcu_us));
    }
    let _ = node.step_1khz(mcu_us);
    let mut out = Vec::new();
    node.poll_companion_tx(mcu_us, &mut out);
    if !out.is_empty() {
        let _ = mcu_io.write_all(&out).await;
    }
    if emit_joints {
        let mut jbuf = [0u8; MAX_WIRE_FRAME_LEN];
        let jwire = encode_mcu_frame(
            &McuFrame::JointTelemetry(wire_joint_telemetry(mcu_us)),
            &mut jbuf,
        )
        .unwrap();
        let _ = mcu_io.write_all(jwire).await;
    }
    observed
}

async fn establish_healthy_node_trunk(
    domain: VehicleDomain,
) -> (
    CompanionTrunkHandle,
    VirtualReflexNode,
    tokio::io::DuplexStream,
    u64,
) {
    let mut node = VirtualReflexNode::with_physics_and_rc_policy(
        domain,
        RcPolicy::Optional,
        SitlConfig::default(),
    );
    let (comp_io, mut mcu_io) = tokio::io::duplex(16_384);
    let (rx, tx) = tokio::io::split(comp_io);
    let cfg = TrunkConfig {
        baud_rate: 3_000_000,
        ping_interval_us: 25_000,
        command_interval_us: 20_000,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(rx, tx, cfg).unwrap();

    // Advance 600 ms at 1 kHz (1 ms steps) so ClockSync RTT stays <= 1 ms (< 5 ms limit),
    // Loaded domain confirms, and StationaryDetector satisfies 500 ms stillness.
    let mut mcu_us = 1_000u64;
    for step in 0..600u64 {
        let emit_joints = domain == VehicleDomain::Biped && step % 5 == 0;
        let _ = pump_node_tick(&mut node, &mut mcu_io, mcu_us, emit_joints).await;
        tokio::task::yield_now().await;
        tokio::time::advance(Duration::from_millis(1)).await;
        tokio::task::yield_now().await;
        mcu_us += 1_000;
    }
    let obs = handle.observe_state();
    assert_eq!(obs.health.state, bbnav::LinkHealthState::Healthy);
    assert!(obs.health.clock_locked);
    assert_eq!(obs.health.mcu_domain, Some(domain));
    assert!(node.is_stationary(mcu_us.saturating_sub(1_000)));
    (handle, node, mcu_io, mcu_us)
}

/// Steps the paused Tokio runtime, 1 kHz VirtualReflexNode, and 50 Hz BblinkTeleopArbiter for
/// `ms` milliseconds in 1 ms increments so ClockSync RTT stays <= 1 ms.
async fn step_world_ms(
    arbiter: &mut BblinkTeleopArbiter,
    node: &mut VirtualReflexNode,
    mcu_io: &mut tokio::io::DuplexStream,
    mcu_us: &mut u64,
    now_v: &mut u64,
    ms: u64,
    emit_joints: bool,
) -> (Vec<CompanionFrame>, usize) {
    let mut all_frames = Vec::new();
    let mut telemetry_count = 0usize;
    for i in 0..ms {
        if i % 20 == 0 {
            telemetry_count += arbiter.step_tick(*now_v).len();
        }
        let frames = pump_node_tick(node, mcu_io, *mcu_us, emit_joints && i % 5 == 0).await;
        all_frames.extend(frames);
        tokio::task::yield_now().await;
        tokio::time::advance(Duration::from_millis(1)).await;
        tokio::task::yield_now().await;
        *mcu_us += 1_000;
        *now_v += 1_000;
    }
    (all_frames, telemetry_count)
}

// spec: wire-link / Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
#[test]
fn bblink_ipc_cli_flags_validate_key_perms_exclusions_and_3mbps_combo() {
    let dir = std::env::temp_dir().join(format!("bbnav-bblink-cli-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let good_key = dir.join("client.key");
    let bad_perm_key = dir.join("client_0644.key");
    let bad_len_key = dir.join("client_short.key");
    write_key_file(&good_key, &[0x42u8; 32], 0o600);
    write_key_file(&bad_perm_key, &[0x42u8; 32], 0o644);
    write_key_file(&bad_len_key, &[0x42u8; 31], 0o600);

    let key_loaded = load_0600_client_key(&good_key).unwrap();
    assert!(!format!("{key_loaded:?}").contains("42"));
    let pub_hex = "11".repeat(32);
    assert_eq!(parse_pubkey_hex(&pub_hex).unwrap(), [0x11u8; 32]);
    assert!(parse_pubkey_hex("zz").is_err());

    let sock = dir.join("vehicle.sock");
    let sock_s = sock.to_string_lossy().to_string();
    let good_s = good_key.to_string_lossy().to_string();
    let bad_perm_s = bad_perm_key.to_string_lossy().to_string();
    let bad_len_s = bad_len_key.to_string_lossy().to_string();

    // Default startup stays passive.
    let def = parse_trunk_args(&[]).unwrap();
    assert!(def.bblink_ipc.is_none());
    assert!(!def.bench_hold);

    // Valid 3 Mbps + --bblink-ipc + --policy-onnx + --policy-config combination succeeds!
    let valid_args = vec![
        "--baud".into(),
        "3000000".into(),
        "--sysid".into(),
        "1".into(),
        "--bblink-ipc".into(),
        sock_s.clone(),
        "--bblink-client-key".into(),
        good_s.clone(),
        "--bblink-server-pubkey".into(),
        pub_hex.clone(),
        "--policy-onnx".into(),
        fixture_onnx_path().to_string_lossy().to_string(),
        "--policy-config".into(),
        dir.join("policy.json").to_string_lossy().to_string(),
    ];
    let parsed = parse_trunk_args(&valid_args).unwrap();
    assert_eq!(parsed.baud_rate, 3_000_000);
    assert_eq!(parsed.bblink_ipc.as_deref(), Some(sock.as_path()));
    assert!(parsed.policy_onnx.is_some());

    // Orphan flags, exclusions, sysid=255, and bad key files all fail closed.
    for bad in [
        vec!["--bblink-ipc".into(), sock_s.clone()],
        vec![
            "--bblink-ipc".into(),
            sock_s.clone(),
            "--bblink-client-key".into(),
            good_s.clone(),
            "--bblink-server-pubkey".into(),
            pub_hex.clone(),
            "--bench-hold".into(),
        ],
        vec![
            "--bblink-ipc".into(),
            sock_s.clone(),
            "--bblink-client-key".into(),
            good_s.clone(),
            "--bblink-server-pubkey".into(),
            pub_hex.clone(),
            "--mavlink-udp".into(),
            "127.0.0.1:14550".into(),
        ],
        vec![
            "--sysid".into(),
            "255".into(),
            "--bblink-ipc".into(),
            sock_s.clone(),
            "--bblink-client-key".into(),
            good_s.clone(),
            "--bblink-server-pubkey".into(),
            pub_hex.clone(),
        ],
        vec![
            "--bblink-ipc".into(),
            sock_s.clone(),
            "--bblink-client-key".into(),
            bad_perm_s,
            "--bblink-server-pubkey".into(),
            pub_hex.clone(),
        ],
        vec![
            "--bblink-ipc".into(),
            sock_s,
            "--bblink-client-key".into(),
            bad_len_s,
            "--bblink-server-pubkey".into(),
            pub_hex,
        ],
    ] {
        assert!(
            parse_trunk_args(&bad).is_err(),
            "expected error for {bad:?}"
        );
    }

    let _ = std::fs::remove_dir_all(&dir);
}

// spec: wire-link / Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
#[test]
fn pending_network_arm_enqueued_before_expiry_is_discarded_at_dispatch_at_expiry_or_boot_change() {
    let mut core = bbnav::CompanionTrunkCore::new(200_000, 5_000, 500);
    let mut ep = McuTrunkEndpoint::<4>::new();
    let mut buf = [0u8; MAX_WIRE_FRAME_LEN];

    // Establish Hello + ClockSync lock at t=100_000.
    let hello_wire = encode_mcu_frame(
        &McuFrame::Hello(HelloFrame {
            wire_version: bbwire::WIRE_PROTOCOL_VERSION,
            schema_hash: bbwire::WIRE_SCHEMA_HASH,
            build_id: 1,
            session_nonce: 0xCAFE_BABE,
            last_arm_seq: None,
        }),
        &mut buf,
    )
    .unwrap();
    let _ = core.ingest_rx_bytes(50_000, hello_wire);
    let mut ping_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let ping_wire = core.encode_ping(99_000, &mut ping_buf).unwrap();
    let _ = ep.ingest_rx_bytes(199_500, ping_wire);
    let mut pong_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let pong_wire = ep
        .encode_next_pong(199_600, &mut pong_buf)
        .unwrap()
        .unwrap();
    let _ = core.ingest_rx_bytes(100_000, pong_wire);

    // 1. Enqueue just before expiry (t=100_000, exp=105_000) and dispatch AT expiry (t=105_000) -> discarded!
    let intent = core.begin_arm_request_before(100_000, 105_000).unwrap();
    assert_eq!(intent.expires_at_companion_us(), Some(105_000));
    let mut out = [0u8; MAX_WIRE_FRAME_LEN];
    assert!(
        core.encode_arm_request(105_000, intent, &mut out)
            .unwrap()
            .is_none()
    );

    // 2. Enqueue at expiry (t=105_000, exp=105_000) -> rejected immediately at submission!
    assert!(core.begin_arm_request_before(105_000, 105_000).is_none());

    // 3. Enqueue before expiry (t=100_000, exp=105_000), MCU reboots (new session_nonce) before dispatch -> discarded!
    let intent2 = core.begin_arm_request_before(100_000, 105_000).unwrap();
    let reboot_hello = encode_mcu_frame(
        &McuFrame::Hello(HelloFrame {
            wire_version: bbwire::WIRE_PROTOCOL_VERSION,
            schema_hash: bbwire::WIRE_SCHEMA_HASH,
            build_id: 1,
            session_nonce: 0xDEAD_BEEF,
            last_arm_seq: None,
        }),
        &mut buf,
    )
    .unwrap();
    let _ = core.ingest_rx_bytes(101_000, reboot_hello);
    assert!(
        core.encode_arm_request(102_000, intent2, &mut out)
            .unwrap()
            .is_none()
    );

    // 4. Re-lock on new boot, enqueue before expiry, dispatch strictly before expiry -> emitted!
    let ping_wire2 = core.encode_ping(103_000, &mut ping_buf).unwrap();
    let mut ep2 = McuTrunkEndpoint::<4>::new();
    let _ = ep2.ingest_rx_bytes(203_500, ping_wire2);
    let pong_wire2 = ep2
        .encode_next_pong(203_600, &mut pong_buf)
        .unwrap()
        .unwrap();
    let _ = core.ingest_rx_bytes(104_000, pong_wire2);
    let intent3 = core.begin_arm_request_before(104_000, 105_000).unwrap();
    assert!(
        core.encode_arm_request(104_999, intent3, &mut out)
            .unwrap()
            .is_some()
    );
}

// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[test]
fn yaw_rotation_helpers_match_independent_trig_oracle_and_reject_degenerate_quats() {
    let q_90 = [
        std::f32::consts::FRAC_1_SQRT_2,
        0.0,
        0.0,
        std::f32::consts::FRAC_1_SQRT_2,
    ];
    let (vn, ve) = body_frd_to_local_ned_xy(q_90, 1.0, 0.0).unwrap();
    assert!(vn.abs() < 1e-5);
    assert!((ve - 1.0).abs() < 1e-5);
    let (vb_x, vb_y) = local_ned_to_body_frd_xy(q_90, 0.0, 1.0).unwrap();
    assert!((vb_x - 1.0).abs() < 1e-5);
    assert!(vb_y.abs() < 1e-5);
    assert!(local_ned_to_body_frd_xy([0.0; 4], 1.0, 0.0).is_none());
    assert!(body_frd_to_local_ned_xy([f32::NAN, 0.0, 0.0, 0.0], 1.0, 0.0).is_none());
}

// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn rover_end_to_end_exact_300ms_zero_velocity_with_no_next_packet_and_scheduling_delay() {
    let (handle, mut node, mut mcu_io, mut mcu_us) =
        establish_healthy_node_trunk(VehicleDomain::Rover).await;

    let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
    // Structural LinkState guards: zero dest_hash and retired tier 3 fail closed.
    assert!(!arbiter.handle_link_state([0x00; 16], 2));
    assert!(!arbiter.handle_link_state([0xAA; 16], 3));
    assert!(arbiter.handle_link_state([0xAA; 16], 2)); // MeshHighRate
    assert_eq!(arbiter.link_tier(), Some(LinkTier::MeshHighRate));

    // Explicit two-step Arm hygiene: Disarm -> Hold -> Arm (RcPolicy::Optional).
    let mut now_v = 10_000_000u64;
    assert_eq!(
        arbiter.handle_supervisory_cmd(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 2, // Disarm
                param: 0.0,
            },
            now_v,
        ),
        None
    );
    // Reject legged Walk (8) on Rover.
    assert_eq!(
        arbiter
            .handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 8,
                    param: 0.0,
                },
                now_v,
            )
            .unwrap()
            .reason,
        BblinkRejectReason::InvalidFields
    );

    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        220,
        false,
    )
    .await;

    assert_eq!(
        arbiter.handle_supervisory_cmd(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 3, // Hold
                param: 0.0,
            },
            now_v,
        ),
        None
    );
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        60,
        false,
    )
    .await;
    assert_eq!(
        arbiter.handle_supervisory_cmd(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 1, // Arm
                param: 0.0,
            },
            now_v,
        ),
        None
    );
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        60,
        false,
    )
    .await;
    assert!(
        node.mux_mut().is_armed(),
        "Rover must arm on valid Disarm->Hold->Arm"
    );

    // Send LOCAL_NED TeleopVelocity with 100 ms remaining lifetime.
    let vel_deadline = now_v + 100_000;
    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: vel_deadline,
                frame: 1,
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.2,
            },
            now_v,
        ),
        None
    );

    let (frames, _) = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        45,
        false,
    )
    .await;
    let saw_nonzero = frames.iter().any(|f| {
        matches!(
            f,
            CompanionFrame::Command(c)
                if matches!(c.mode, CompanionMode::TeleopVelocity { vx_m_s, .. } if (vx_m_s - 1.5).abs() < 1e-4)
        )
    });
    assert!(saw_nonzero);

    // Advance past exact deadline (age >= 300 ms) WITH NO NEXT PACKET:
    // bbnav must command explicit zero velocity!
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        60,
        false,
    )
    .await;
    assert!(now_v >= vel_deadline);

    let (frames_after, _) = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        60,
        false,
    )
    .await;
    let saw_zero_after_expiry = frames_after.iter().any(|f| {
        matches!(
            f,
            CompanionFrame::Command(c)
                if matches!(
                    c.mode,
                    CompanionMode::TeleopVelocity {
                        vx_m_s,
                        vy_m_s,
                        vz_m_s,
                        yaw_rate_rad_s,
                    } if vx_m_s == 0.0 && vy_m_s == 0.0 && vz_m_s == 0.0 && yaw_rate_rad_s == 0.0
                )
        )
    });
    assert!(
        saw_zero_after_expiry,
        "Rover must command exact zero velocity at age >= 300 ms with no next packet"
    );

    // Downstream scheduling delay test: stage a velocity with only 15 ms remaining,
    // delay 25 ms before MCU steps -> MCU CommandMux sees > 300 ms source_age and clamps!
    let tight_dl = now_v + 15_000;
    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: tight_dl,
                frame: 1,
                vx_m_s: 2.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            now_v,
        ),
        None
    );
    // Let trunk emit the frame, then delay MCU processing by 25 ms without refreshing arbiter!
    for _ in 0..25 {
        tokio::task::yield_now().await;
        tokio::time::advance(Duration::from_millis(1)).await;
        tokio::task::yield_now().await;
        mcu_us += 1_000;
        now_v += 1_000;
    }
    let _ = pump_node_tick(&mut node, &mut mcu_io, mcu_us, false).await;
    let (mux_out, _) = node.step_1khz(mcu_us);
    assert!(
        matches!(
            mux_out.command,
            bbcore::MuxCommand::CompanionTeleop {
                deadman_active: true,
                ..
            } | bbcore::MuxCommand::McuFailsafe(_)
        ),
        "expected deadman clamp after downstream scheduling delay, got {:?}",
        mux_out.command
    );

    // LoRa tier rejects velocity with reason=5, sets LinkTier::MeshSupervisory, and clears active state.
    // Re-delivering MeshHighRate (2) preserves active state; BODY_NED on Rover requires attitude_valid.
    assert_eq!(
        arbiter
            .handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 100_000,
                    frame: 8, // BODY_NED while attitude_valid == false -> InvalidFields
                    vx_m_s: 0.5,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                now_v,
            )
            .unwrap()
            .reason,
        BblinkRejectReason::InvalidFields
    );
    arbiter.set_attitude_valid(true);
    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 300_000, // exact 300_000 us boundary accepted
                frame: 8,
                vx_m_s: 0.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            now_v,
        ),
        None
    );
    // Exact boundary rejects: rem == 0, rem == 300_001, and individual NaN axes + bad frame.
    for (dl, frame, vx, vy, vz, yr, expected) in [
        (
            now_v,
            1u8,
            0.1f32,
            0.0,
            0.0,
            0.0,
            BblinkRejectReason::ExpiredOrFuture,
        ),
        (
            now_v + 300_001,
            1,
            0.1,
            0.0,
            0.0,
            0.0,
            BblinkRejectReason::ExpiredOrFuture,
        ),
        (
            now_v + 100_000,
            9,
            0.1,
            0.0,
            0.0,
            0.0,
            BblinkRejectReason::InvalidFields,
        ),
        (
            now_v + 100_000,
            1,
            f32::NAN,
            0.0,
            0.0,
            0.0,
            BblinkRejectReason::InvalidFields,
        ),
        (
            now_v + 100_000,
            1,
            0.0,
            f32::NAN,
            0.0,
            0.0,
            BblinkRejectReason::InvalidFields,
        ),
        (
            now_v + 100_000,
            1,
            0.0,
            0.0,
            f32::NAN,
            0.0,
            BblinkRejectReason::InvalidFields,
        ),
        (
            now_v + 100_000,
            1,
            0.0,
            0.0,
            0.0,
            f32::NAN,
            BblinkRejectReason::InvalidFields,
        ),
    ] {
        assert_eq!(
            arbiter
                .handle_teleop_velocity(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: dl,
                        frame,
                        vx_m_s: vx,
                        vy_m_s: vy,
                        vz_m_s: vz,
                        yaw_rate_rad_s: yr,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            expected
        );
    }

    // Unavailable tier (0xFF) rejects velocity with reason=5 and clears active state.
    assert!(arbiter.handle_link_state([0xAA; 16], 0xFF));
    assert_eq!(arbiter.link_tier(), None);
    assert_eq!(
        arbiter
            .handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 100_000,
                    frame: 1,
                    vx_m_s: 0.5,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                now_v,
            )
            .unwrap()
            .reason,
        BblinkRejectReason::VelocityUnavailableTier
    );

    let _ = handle.shutdown().await;
}

// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn biped_13dof_posture_walk_exit_hygiene_300ms_zero_twist_crouch_and_mid_walk_kill() {
    let (handle, mut node, mut mcu_io, mut mcu_us) =
        establish_healthy_node_trunk(VehicleDomain::Biped).await;

    let policy = PolicySupervisor::new(make_policy_runner(), handle.command_handle());
    let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), Some(policy)).unwrap();
    assert!(arbiter.handle_link_state([0xBB; 16], 2)); // MeshHighRate
    let mut now_v = 20_000_000u64;

    // 1. Disarm -> CrouchSafe -> Arm on 13-DoF Biped.
    let mut total_telemetry_count = 0usize;
    for raw_cmd in [2u8, 9, 1] {
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        let (_, tc) = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            if raw_cmd == 2 { 220 } else { 60 },
            true,
        )
        .await;
        total_telemetry_count += tc;
    }
    assert!(
        node.mux_mut().is_armed(),
        "13-DoF Biped must arm on Disarm->CrouchSafe->Arm"
    );

    // 2. Stand: rejects TeleopVelocity with PendingStop (reason=2) without mutating posture.
    assert_eq!(
        arbiter.handle_supervisory_cmd(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 7, // Stand
                param: 0.0,
            },
            now_v,
        ),
        None
    );
    assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::Stand);
    assert_eq!(
        arbiter
            .handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 150_000,
                    frame: 8,
                    vx_m_s: 0.5,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                now_v,
            )
            .unwrap()
            .reason,
        BblinkRejectReason::PendingStop
    );
    assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::Stand);

    // 3. Walk -> supply live twist -> leave Walk (Stand) -> re-enter Walk: prior twist cleared!
    assert_eq!(
        arbiter.handle_supervisory_cmd(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 8, // Walk
                param: 0.0,
            },
            now_v,
        ),
        None
    );
    // LOCAL_NED on Biped must fail closed while attitude is unavailable (stock pre-EKF identity).
    assert_eq!(
        arbiter
            .handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 250_000,
                    frame: 1,
                    vx_m_s: 0.7,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.1,
                },
                now_v,
            )
            .unwrap()
            .reason,
        BblinkRejectReason::InvalidFields
    );
    arbiter.set_attitude_valid(true);
    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 250_000,
                frame: 1, // LOCAL_NED yaw-rotates into body FRD on Biped once attitude is valid
                vx_m_s: 0.7,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.1,
            },
            now_v,
        ),
        None
    );
    assert!(arbiter.has_active_twist());
    // Reject non-finite vx/vy/vz/yaw_rate individually on Biped (where trunk set_command_mode is not called).
    for (vx, vy, vz, yr) in [
        (f32::NAN, 0.0f32, 0.0f32, 0.0f32),
        (0.0, f32::NAN, 0.0, 0.0),
        (0.0, 0.0, f32::NAN, 0.0),
        (0.0, 0.0, 0.0, f32::NAN),
    ] {
        assert_eq!(
            arbiter
                .handle_teleop_velocity(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 150_000,
                        frame: 8,
                        vx_m_s: vx,
                        vy_m_s: vy,
                        vz_m_s: vz,
                        yaw_rate_rad_s: yr,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::InvalidFields
        );
    }
    // Re-delivering MeshHighRate (2) preserves active twist; dropping to Unavailable (0xFF) clears it!
    assert!(arbiter.handle_link_state([0xBB; 16], 2));
    assert!(arbiter.has_active_twist());
    assert!(arbiter.handle_link_state([0xBB; 16], 0xFF));
    assert!(!arbiter.has_active_twist());
    assert!(arbiter.handle_link_state([0xBB; 16], 2));
    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 250_000,
                frame: 8,
                vx_m_s: 0.7,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.1,
            },
            now_v,
        ),
        None
    );
    assert!(arbiter.has_active_twist());

    assert_eq!(
        arbiter.handle_supervisory_cmd(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 7, // Stand
                param: 0.0,
            },
            now_v,
        ),
        None
    );
    assert!(!arbiter.has_active_twist());

    assert_eq!(
        arbiter.handle_supervisory_cmd(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 8, // Walk
                param: 0.0,
            },
            now_v,
        ),
        None
    );
    assert!(!arbiter.has_active_twist());

    // Supply fresh velocity with 60 ms remaining; verify active then cleared at >= deadline with NO next packet!
    let walk_dl = now_v + 60_000;
    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: walk_dl,
                frame: 8,
                vx_m_s: 0.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            now_v,
        ),
        None
    );
    assert!(arbiter.has_active_twist());

    let (_, telemetry_count) = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        100,
        true,
    )
    .await;
    total_telemetry_count += telemetry_count;
    assert!(now_v >= walk_dl);
    assert!(
        !arbiter.has_active_twist(),
        "Walk must clear twist at >= deadline with no next packet"
    );
    assert!(
        total_telemetry_count > 0,
        "0xB1 UxsTelemetry frames must be produced"
    );
    assert_eq!(
        node.last_legged_output().unwrap().phase,
        LeggedPosturePhase::CompanionActive
    );

    // 4. CrouchSafe immediately requests 700 ms P1_CROUCH_SAFE -> ArmedIdle (0 W)!
    assert_eq!(
        arbiter.handle_supervisory_cmd(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 9, // CrouchSafe
                param: 0.0,
            },
            now_v,
        ),
        None
    );
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        60,
        true,
    )
    .await;
    assert!(matches!(
        node.last_legged_output().unwrap().phase,
        LeggedPosturePhase::Crouching {
            lock_until_disarm: false,
            ..
        }
    ));

    // Finish 700 ms crouch -> ArmedIdle (TorqueOff), then re-enter Walk and verify Disarm
    // triggers locked 700 ms crouch to zero power + mux disarm!
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        750,
        true,
    )
    .await;
    assert_eq!(
        node.last_legged_output().unwrap().phase,
        LeggedPosturePhase::ArmedIdle
    );

    assert_eq!(
        arbiter.handle_supervisory_cmd(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 8, // Walk
                param: 0.0,
            },
            now_v,
        ),
        None
    );
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        60,
        true,
    )
    .await;
    assert_eq!(
        node.last_legged_output().unwrap().phase,
        LeggedPosturePhase::CompanionActive
    );

    // 5. Disarm while walking immediately requests locked 700 ms crouch to zero power + disarm!
    assert_eq!(
        arbiter.handle_supervisory_cmd(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 2, // Disarm
                param: 0.0,
            },
            now_v,
        ),
        None
    );
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        60,
        true,
    )
    .await;
    assert!(matches!(
        node.last_legged_output().unwrap().phase,
        LeggedPosturePhase::Crouching {
            lock_until_disarm: true,
            ..
        }
    ));
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        750,
        true,
    )
    .await;
    assert!(!node.mux_mut().is_armed(), "Disarm crouch must disarm mux");

    // 6. Re-arm cleanly (Disarm->CrouchSafe->Arm -> Walk) and simulate mid-walk CM5 kill!
    for raw_cmd in [2u8, 9, 1, 8] {
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            if raw_cmd == 2 { 220 } else { 60 },
            true,
        )
        .await;
    }
    assert_eq!(
        node.last_legged_output().unwrap().phase,
        LeggedPosturePhase::CompanionActive
    );

    // Simulate mid-walk CM5 kill (`kill -9 bbnav`): shut down companion trunk completely!
    let _ = handle.shutdown().await;
    drop(mcu_io);

    let mut saw_crouching = false;
    let mut saw_fault_latched = false;
    let total_steps = ((250_000 + LEGGED_CROUCH_DURATION_US + 50_000) / 1_000) as usize;
    for _ in 0..total_steps {
        node.set_joint_telemetry(healthy_biped_joint_bus_telem(mcu_us));
        let (mux_out, _) = node.step_1khz(mcu_us);
        let phase = node.last_legged_output().unwrap().phase;
        if matches!(
            phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: true,
                ..
            }
        ) {
            saw_crouching = true;
            assert_eq!(mux_out.authority(), ControlAuthority::McuFailsafe);
        }
        if phase == LeggedPosturePhase::FaultLatchedTorqueOff {
            saw_fault_latched = true;
        }
        mcu_us += 1_000;
    }
    assert!(
        saw_crouching,
        "mid-walk CM5 kill must trigger locked 700 ms P1_CROUCH_SAFE"
    );
    assert!(
        saw_fault_latched,
        "locked crouch must latch FaultLatchedTorqueOff and request mux disarm"
    );
    assert!(
        !node.mux_mut().is_armed(),
        "mux must disarm on completion of fault P1_CROUCH_SAFE"
    );
    assert_eq!(
        node.last_legged_output().unwrap().phase,
        LeggedPosturePhase::Disarmed
    );
    assert_eq!(
        node.last_legged_output().unwrap().command.mode,
        bbcore::JointOutputMode::TorqueOff
    );

    let k = BblinkClientKey::from_bytes(&[0x7Au8; 32]);
    assert_eq!(k.verifying_key_bytes().len(), 32);
}

// spec: bblink-ipc / Full per-vehicle initial LinkState snapshot
// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn rover_velocity_unavailable_loss_duplicate_tiers_and_recovery_never_refresh_stale_motion() {
    let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
    let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
    let mut mcu_us = 0u64;
    let mut now_v = 10_000_000u64;

    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        650,
        false,
    )
    .await;
    assert!(arbiter.handle_link_state([0xAA; 16], 2));

    // Disarm -> Hold -> Arm.
    for raw_cmd in [2u8, 3, 1] {
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            if raw_cmd == 2 { 220 } else { 60 },
            false,
        )
        .await;
    }
    assert!(node.mux_mut().is_armed());

    // Send 1.5 m/s with 100 ms remaining lifetime.
    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 100_000,
                frame: 1,
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            now_v,
        ),
        None
    );
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        40,
        false,
    )
    .await;
    assert!(matches!(
        node.last_command().unwrap().1.mode,
        CompanionMode::TeleopVelocity { vx_m_s, .. } if (vx_m_s - 1.5).abs() < 1e-4
    ));

    // At +40 ms switch to 0xFF Unavailable, send duplicate 0xFF, and send NO more velocity.
    assert!(arbiter.handle_link_state([0xAA; 16], 0xFF));
    assert!(arbiter.handle_link_state([0xAA; 16], 0xFF));
    assert!(!arbiter.has_active_rover_vel());
    assert!(arbiter.teleop_deadman_clamped());

    // Advance 400 ms (+440 ms total): wire and mux MUST report exact 0.0 m/s!
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        400,
        false,
    )
    .await;
    assert_eq!(
        node.last_command().unwrap().1.mode,
        CompanionMode::TeleopVelocity {
            vx_m_s: 0.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        }
    );
    assert!(matches!(
        node.step_1khz(mcu_us).0.command,
        bbcore::MuxCommand::CompanionTeleop { velocity, .. }
            if velocity.vx_m_s == 0.0 && velocity.vy_m_s == 0.0
    ));

    // Restore tier 2 + duplicate tier 2 and advance 700 ms (+1,140 ms total): STILL 0.0 m/s until fresh input!
    assert!(arbiter.handle_link_state([0xAA; 16], 2));
    assert!(arbiter.handle_link_state([0xAA; 16], 2));
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        700,
        false,
    )
    .await;
    assert_eq!(
        node.last_command().unwrap().1.mode,
        CompanionMode::TeleopVelocity {
            vx_m_s: 0.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        }
    );
    assert!(matches!(
        node.step_1khz(mcu_us).0.command,
        bbcore::MuxCommand::CompanionTeleop { velocity, .. }
            if velocity.vx_m_s == 0.0 && velocity.vy_m_s == 0.0
    ));

    // Fresh post-recovery velocity moves Rover again.
    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 150_000,
                frame: 1,
                vx_m_s: 0.9,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            now_v,
        ),
        None
    );
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        40,
        false,
    )
    .await;
    assert!(matches!(
        node.last_command().unwrap().1.mode,
        CompanionMode::TeleopVelocity { vx_m_s, .. } if (vx_m_s - 0.9).abs() < 1e-4
    ));

    let _ = handle.shutdown().await;
}

// spec: bblink-ipc / Authenticated session-bound UDP RF envelope and peer ClockSync lifetime bound
// spec: wire-link / Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
#[tokio::test(start_paused = true)]
async fn local_ipc_shared_clock_bounds_and_delayed_receipt_never_extend_expiry() {
    let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
    let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
    let mut mcu_us = 0u64;
    let mut now_v = 20_000_000u64;

    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        650,
        false,
    )
    .await;
    assert!(arbiter.handle_link_state([0xAA; 16], 2));
    for raw_cmd in [2u8, 3] {
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            if raw_cmd == 2 { 220 } else { 40 },
            false,
        )
        .await;
    }

    // 1. Future created_mono_us > rx_v_us, zero span, and oversized span rejected on BOTH types.
    for (created, deadline) in [
        (now_v + 1, now_v + 100_000),
        (now_v, now_v),
        (now_v, now_v + 300_001),
    ] {
        assert_eq!(
            arbiter
                .handle_teleop_velocity(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: created,
                        deadline_mono_us: deadline,
                        frame: 1,
                        vx_m_s: 0.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::ExpiredOrFuture
        );
    }
    for (created, deadline) in [
        (now_v + 1, now_v + 500_000),
        (now_v, now_v),
        (now_v, now_v + 2_000_001),
    ] {
        assert_eq!(
            arbiter
                .handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: created,
                        deadline_mono_us: deadline,
                        raw_cmd: 1,
                        param: 0.0,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::ExpiredOrFuture
        );
    }

    // 2. Paired receipt timestamp + 100 ms processing delay with 50 ms TTL: Arm MUST be rejected
    //    at consumption and Rover MUST stay disarmed (never adding old remaining TTL to later now)!
    let rx_v_arm = now_v;
    let rx_trunk_arm = handle.now_companion_us();
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        100,
        false,
    )
    .await;
    assert_eq!(
        arbiter
            .handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: rx_v_arm,
                    deadline_mono_us: rx_v_arm + 50_000,
                    raw_cmd: 1, // Arm
                    param: 0.0,
                },
                rx_v_arm,
                rx_trunk_arm,
            )
            .unwrap()
            .reason,
        BblinkRejectReason::ExpiredOrFuture
    );
    let (frames, _) = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        60,
        false,
    )
    .await;
    assert!(!node.mux_mut().is_armed());
    assert!(
        !frames
            .iter()
            .any(|f| matches!(f, CompanionFrame::ArmRequest(_))),
        "delayed expired Arm must emit zero ArmRequest frames"
    );

    // 3. Shared host CLOCK_MONOTONIC returns a live monotonic microsecond reading.
    let t1 = bbnav::host_monotonic_us();
    let t2 = bbnav::host_monotonic_us();
    assert!(t2 >= t1);

    let _ = handle.shutdown().await;
}

// spec: bblink-ipc / Single-slot stop cancellation and observable CmdReject refusal
// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn superseding_stops_and_disconnect_invalidate_arm_and_enforce_disarm_hold_window() {
    // A. Rover: Arm then Hold without yielding -> Arm invalidated (zero ArmRequest on wire);
    //    Arm then Disarm without yielding -> Arm invalidated; Arm then disconnect -> invalidated.
    for cancel_kind in ["hold", "disarm", "disconnect"] {
        let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 30_000_000u64;
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            false,
        )
        .await;
        assert!(arbiter.handle_link_state([0xAA; 16], 2));
        for raw_cmd in [2u8, 3] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                if raw_cmd == 2 { 220 } else { 60 },
                false,
            )
            .await;
        }

        // Submit Arm, then IMMEDIATELY supersede without yielding!
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 1,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        match cancel_kind {
            "hold" => {
                assert_eq!(
                    arbiter.handle_supervisory_cmd(
                        BblinkSupervisoryCmd {
                            sysid: 1,
                            created_mono_us: now_v,
                            deadline_mono_us: now_v + 500_000,
                            raw_cmd: 3,
                            param: 0.0,
                        },
                        now_v,
                    ),
                    None
                );
            }
            "disarm" => {
                assert_eq!(
                    arbiter.handle_supervisory_cmd(
                        BblinkSupervisoryCmd {
                            sysid: 1,
                            created_mono_us: now_v,
                            deadline_mono_us: now_v + 500_000,
                            raw_cmd: 2,
                            param: 0.0,
                        },
                        now_v,
                    ),
                    None
                );
            }
            "disconnect" => arbiter.on_disconnect_or_reboot(),
            _ => unreachable!(),
        }
        let (frames, _) = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            100,
            false,
        )
        .await;
        assert!(
            !frames
                .iter()
                .any(|f| matches!(f, CompanionFrame::ArmRequest(_))),
            "Rover {cancel_kind} must invalidate pending Arm before wire write"
        );
        assert!(!node.mux_mut().is_armed());
        let _ = handle.shutdown().await;
    }

    // B. Biped: Arm then CrouchSafe / Disarm / Hold / disconnect without yielding -> zero ArmRequest on wire.
    for cancel_kind in ["crouch_safe", "disarm", "hold", "disconnect"] {
        let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Biped);
        let runner =
            PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config())
                .unwrap();
        let sup = PolicySupervisor::new(runner, handle.command_handle());
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), Some(sup)).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 31_000_000u64;
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            true,
        )
        .await;
        assert!(arbiter.handle_link_state([0xBB; 16], 2));
        for raw_cmd in [2u8, 9] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                if raw_cmd == 2 { 220 } else { 60 },
                true,
            )
            .await;
        }
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 1,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        match cancel_kind {
            "crouch_safe" | "disarm" | "hold" => {
                let stop_cmd = match cancel_kind {
                    "crouch_safe" => 9,
                    "disarm" => 2,
                    "hold" => 3,
                    _ => unreachable!(),
                };
                assert_eq!(
                    arbiter.handle_supervisory_cmd(
                        BblinkSupervisoryCmd {
                            sysid: 1,
                            created_mono_us: now_v,
                            deadline_mono_us: now_v + 500_000,
                            raw_cmd: stop_cmd,
                            param: 0.0,
                        },
                        now_v,
                    ),
                    None
                );
            }
            "disconnect" => arbiter.on_disconnect_or_reboot(),
            _ => unreachable!(),
        }
        let (frames, _) = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            100,
            true,
        )
        .await;
        assert!(
            !frames
                .iter()
                .any(|f| matches!(f, CompanionFrame::ArmRequest(_))),
            "Biped {cancel_kind} must invalidate pending Arm"
        );
        assert!(!node.mux_mut().is_armed());
        let _ = handle.shutdown().await;
    }

    // C. R1-A: Disarm hold window (ARM_INTENT_MAX_COMPANION_AGE_US) refuses intervening commands
    //    with PendingStop even after armed==false telemetry arrives early, then releases once the
    //    hold window + post-window disarmed McuTelemetry complete; meanwhile Hold -> velocity
    //    (Rover) and CrouchSafe -> Stand (Biped) follow the later operator command (latest-only).
    {
        let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 32_000_000u64;
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            false,
        )
        .await;
        assert!(arbiter.handle_link_state([0xAA; 16], 2));

        // Send Disarm while already disarmed; test the EXACT ARM_INTENT_MAX_COMPANION_AGE_US
        // boundary: at age == ARM_INTENT_MAX_COMPANION_AGE_US - 1 (even with fresh armed==false
        // McuTelemetry), the hold MUST stay active and refuse Hold, Arm, and Velocity with
        // PendingStop; at age == ARM_INTENT_MAX_COMPANION_AGE_US + post-window McuTelemetry it releases!
        let disarm_start_us = handle.now_companion_us();
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 2,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            190,
            false,
        )
        .await;
        // Advance to exact ARM_INTENT_MAX_COMPANION_AGE_US - 1 us:
        let to_minus_1 = (disarm_start_us + ARM_INTENT_MAX_COMPANION_AGE_US - 1)
            .saturating_sub(handle.now_companion_us());
        tokio::time::advance(Duration::from_micros(to_minus_1)).await;
        mcu_us += to_minus_1;
        now_v += to_minus_1;
        assert!(arbiter.is_disarm_held());
        for raw_cmd in [1u8, 3] {
            assert_eq!(
                arbiter
                    .handle_supervisory_cmd(
                        BblinkSupervisoryCmd {
                            sysid: 1,
                            created_mono_us: now_v,
                            deadline_mono_us: now_v + 500_000,
                            raw_cmd,
                            param: 0.0,
                        },
                        now_v,
                    )
                    .unwrap()
                    .reason,
                BblinkRejectReason::PendingStop
            );
        }
        assert_eq!(
            arbiter
                .handle_teleop_velocity(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 250_000,
                        frame: 1,
                        vx_m_s: 1.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::PendingStop
        );

        // Advance +1 us to exact ARM_INTENT_MAX_COMPANION_AGE_US WITHOUT new post-window
        // McuTelemetry: stale pre-window armed==false telemetry MUST NOT release the hold yet!
        tokio::time::advance(Duration::from_micros(1)).await;
        mcu_us += 1;
        now_v += 1;
        let _ = arbiter.step_tick(now_v);
        assert!(
            arbiter.is_disarm_held(),
            "stale pre-window McuTelemetry must NOT release Disarm hold before post-window telemetry arrives"
        );
        // Re-align paused Tokio clock to an integer millisecond boundary before subsequent trunks.
        let rem_to_ms = (1_000 - (mcu_us % 1_000)) % 1_000;
        if rem_to_ms > 0 {
            tokio::time::advance(Duration::from_micros(rem_to_ms)).await;
            mcu_us += rem_to_ms;
            now_v += rem_to_ms;
        }

        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            30,
            false,
        )
        .await;
        assert!(!arbiter.is_disarm_held());
        for raw_cmd in [3u8, 1] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                60,
                false,
            )
            .await;
        }
        assert!(node.mux_mut().is_armed());

        // Hold followed immediately by velocity follows the later operator velocity command.
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 3,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        assert_eq!(
            arbiter.handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 250_000,
                    frame: 1,
                    vx_m_s: 1.5,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            60,
            false,
        )
        .await;
        assert!(
            matches!(
                node.last_command(),
                Some(c) if matches!(c.1.mode, CompanionMode::TeleopVelocity { vx_m_s, .. } if (vx_m_s - 1.5).abs() < 1e-4)
            ),
            "Hold followed immediately by velocity must follow the later velocity command, got {:?}",
            node.last_command()
        );
        let _ = handle.shutdown().await;
    }

    // Biped back-to-back CrouchSafe -> Stand follows the later Stand command (base latest-only).
    {
        let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Biped);
        let runner =
            PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config())
                .unwrap();
        let sup = PolicySupervisor::new(runner, handle.command_handle());
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), Some(sup)).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 33_000_000u64;
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            true,
        )
        .await;
        assert!(arbiter.handle_link_state([0xBB; 16], 2));
        for raw_cmd in [2u8, 9, 1, 8] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                if raw_cmd == 2 { 220 } else { 60 },
                true,
            )
            .await;
        }
        assert_eq!(
            node.last_legged_output().unwrap().phase,
            LeggedPosturePhase::CompanionActive,
            "Biped must enter CompanionActive before CrouchSafe -> Stand (armed={}, last_arm={:?}, last_cmd={:?})",
            node.mux_mut().is_armed(),
            node.last_arm_outcome(),
            node.last_command()
        );
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 9, // CrouchSafe
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 7, // Stand
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            60,
            true,
        )
        .await;
        assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::Stand);
        assert_eq!(
            node.last_legged_output().unwrap().phase,
            LeggedPosturePhase::CompanionActive,
            "CrouchSafe followed immediately by Stand must follow Stand (base latest-only)"
        );
        let _ = handle.shutdown().await;
    }
}

// spec: wire-link / Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn boot_loaded_confirmed_us_strictly_gates_queued_velocity_posture_and_arm_including_ties_and_reboot()
 {
    let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
    let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
    let mut mcu_us = 0u64;
    let mut now_v = 40_000_000u64;

    // Step ONLY until Loaded boot confirmation arrives so a frame stamped at confirmed_us - 1
    // or confirmed_us (with 250 ms TTL) is STILL LIVE at consumption, isolating the boot gate!
    for _ in 0..200 {
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            5,
            false,
        )
        .await;
        if handle.observe_state().boot_loaded_confirmed_us.is_some()
            && handle.observe_state().health.state == bbnav::LinkHealthState::Healthy
        {
            break;
        }
    }
    assert!(arbiter.handle_link_state([0xAA; 16], 2));

    let confirmed_us = handle
        .observe_state()
        .boot_loaded_confirmed_us
        .expect("Loaded boot confirmation timestamp must be recorded");
    assert!(confirmed_us > 0);
    assert!(
        handle.now_companion_us().saturating_sub(confirmed_us) < 100_000,
        "test must run while pre-confirmation timestamps are still within TTL"
    );

    // Pre-confirmation (confirmed_us - 1) and exact tie (confirmed_us) MUST be rejected with
    // InvalidFields (not ExpiredOrFuture) for still-live velocity, Hold/Disarm, and Arm!
    for stale_rx_trunk in [confirmed_us - 1, confirmed_us] {
        assert_eq!(
            arbiter
                .handle_teleop_velocity_at(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 250_000,
                        frame: 1,
                        vx_m_s: 1.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    now_v,
                    stale_rx_trunk,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::InvalidFields
        );
        for raw_cmd in [1u8, 2, 3] {
            assert_eq!(
                arbiter
                    .handle_supervisory_cmd_at(
                        BblinkSupervisoryCmd {
                            sysid: 1,
                            created_mono_us: now_v,
                            deadline_mono_us: now_v + 500_000,
                            raw_cmd,
                            param: 0.0,
                        },
                        now_v,
                        stale_rx_trunk,
                    )
                    .unwrap()
                    .reason,
                BblinkRejectReason::InvalidFields
            );
        }
    }

    // Positive control strictly after confirmation succeeds.
    tokio::time::advance(Duration::from_millis(2)).await;
    now_v += 2_000;
    let fresh_rx = handle.now_companion_us();
    assert!(fresh_rx > confirmed_us);
    assert_eq!(
        arbiter.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 3,
                param: 0.0,
            },
            now_v,
            fresh_rx,
        ),
        None
    );

    // Simulate MCU reboot (new VirtualReflexNode with new session nonce): old-boot receipt
    // timestamp (still within 250 ms / 500 ms TTL!) MUST be rejected in boot 2 after relock!
    let pre_reboot_rx_trunk = handle.now_companion_us();
    let mut node2 = VirtualReflexNode::with_physics_and_rc_policy(
        VehicleDomain::Rover,
        RcPolicy::Optional,
        SitlConfig::default(),
    );
    node2.wire_trunk_mut().reseed_session_nonce(0xDEAD_BEEF);
    let mut mcu_us2 = 0u64;
    for _ in 0..200 {
        let _ = step_world_ms(
            &mut arbiter,
            &mut node2,
            &mut mcu_io,
            &mut mcu_us2,
            &mut now_v,
            5,
            false,
        )
        .await;
        let obs = handle.observe_state();
        if obs
            .boot_loaded_confirmed_us
            .is_some_and(|c| c > pre_reboot_rx_trunk)
            && obs.health.state == bbnav::LinkHealthState::Healthy
        {
            break;
        }
    }
    let confirmed2 = handle
        .observe_state()
        .boot_loaded_confirmed_us
        .expect("boot 2 confirmation recorded");
    assert!(confirmed2 > pre_reboot_rx_trunk);
    assert!(
        handle
            .now_companion_us()
            .saturating_sub(pre_reboot_rx_trunk)
            < 200_000,
        "pre-reboot receipt must still be within 250 ms velocity TTL to isolate boot check"
    );

    assert_eq!(
        arbiter
            .handle_teleop_velocity_at(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 250_000,
                    frame: 1,
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                now_v,
                pre_reboot_rx_trunk,
            )
            .unwrap()
            .reason,
        BblinkRejectReason::InvalidFields
    );
    assert_eq!(
        arbiter
            .handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 1,
                    param: 0.0,
                },
                now_v,
                pre_reboot_rx_trunk,
            )
            .unwrap()
            .reason,
        BblinkRejectReason::InvalidFields
    );

    let _ = handle.shutdown().await;
}

// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn walk_twist_deadline_suppresses_expired_inference_and_supplies_zero_twist_oracle() {
    let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Biped);
    let runner =
        PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config()).unwrap();
    let sup = PolicySupervisor::new(runner, handle.command_handle());
    let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), Some(sup)).unwrap();
    let mut mcu_us = 0u64;
    let mut now_v = 50_000_000u64;

    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        650,
        true,
    )
    .await;
    assert!(arbiter.handle_link_state([0xBB; 16], 2));
    for raw_cmd in [2u8, 9, 1, 8] {
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            if raw_cmd == 2 { 220 } else { 60 },
            true,
        )
        .await;
    }

    // Independent oracle for zero vs nonzero twist on mlp_4dof.onnx (4 active outputs 0..4 vs
    // 13-axis 0x1fff joint feedback).
    let jt = wire_joint_telemetry(mcu_us);
    let mut zero_oracle =
        PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config()).unwrap();
    let mut zero_steady = zero_oracle
        .step(
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            CommandedTwist::ZERO,
            &jt,
        )
        .unwrap()
        .targets;
    for _ in 0..12 {
        zero_steady = zero_oracle
            .step(
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                CommandedTwist::ZERO,
                &jt,
            )
            .unwrap()
            .targets;
    }

    // Submit a nonzero Walk twist with ONLY 1 ms remaining!
    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 1_000,
                frame: 8,
                vx_m_s: 0.9,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.3,
            },
            now_v,
        ),
        None
    );
    assert!(arbiter.has_active_twist());

    // Stage nonzero Walk targets with 1 ms deadline, then simulate a 5 ms trunk writer stall
    // before the writer flushes: guarded trunk dispatch aborts the expired nonzero targets,
    // and the next tick supplies exact zero-twist oracle targets!
    let _ = arbiter.step_tick(now_v);
    tokio::time::advance(Duration::from_millis(5)).await;
    now_v += 5_000;
    for _ in 0..5 {
        mcu_us += 1_000;
        node.set_joint_telemetry(healthy_biped_joint_bus_telem(mcu_us));
        let _ = node.step_1khz(mcu_us);
    }
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        280,
        true,
    )
    .await;
    assert!(!arbiter.has_active_twist());
    assert!(arbiter.teleop_deadman_clamped());
    let emitted = match node.last_command().unwrap().1.mode {
        CompanionMode::LeggedJointTargets(t) => t,
        other => panic!("expected LeggedJointTargets, got {other:?}"),
    };
    assert_eq!(emitted.active_mask, 0x000F);
    assert_eq!(
        emitted.pos_le[..4],
        zero_steady.pos_le[..4],
        "expired Walk twist must emit exact zero-twist oracle targets, never expired nonzero targets"
    );

    let _ = handle.shutdown().await;
}

// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn walk_post_inference_expiry_hook_suppresses_nonzero_targets_and_emits_zero_twist_oracle() {
    use bbnav::{PolicyTickOutcome, StampedTwist};
    use std::sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, Ordering},
    };

    let (node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Biped);
    let node = Arc::new(tokio::sync::Mutex::new(node));
    let stop = Arc::new(AtomicBool::new(false));
    let latest_mcu_us = Arc::new(AtomicU64::new(0));
    let node_ref = Arc::clone(&node);
    let stop_ref = Arc::clone(&stop);
    let mcu_ref = Arc::clone(&latest_mcu_us);

    let bg = tokio::spawn(async move {
        let origin = std::time::Instant::now();
        let mut rx_buf = [0u8; 4096];
        let mut out_buf = Vec::new();
        let mut jbuf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut last_us = 0u64;
        let mut step = 0u64;
        let mut tick = tokio::time::interval(Duration::from_millis(1));
        tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        while !stop_ref.load(Ordering::Relaxed) {
            tick.tick().await;
            let target_us =
                (u64::try_from(origin.elapsed().as_micros()).unwrap_or(u64::MAX) / 1_000) * 1_000;
            if target_us <= last_us {
                continue;
            }
            let mut n = node_ref.lock().await;
            let mut mcu_us = last_us;
            while mcu_us < target_us {
                mcu_us += 1_000;
                if mcu_us == target_us {
                    while let Ok(Ok(k)) =
                        tokio::time::timeout(Duration::from_millis(0), mcu_io.read(&mut rx_buf))
                            .await
                    {
                        if k == 0 {
                            break;
                        }
                        n.feed_companion_bytes(mcu_us, &rx_buf[..k]);
                    }
                }
                if step.is_multiple_of(5) {
                    n.set_joint_telemetry(healthy_biped_joint_bus_telem(mcu_us));
                }
                let _ = n.step_1khz(mcu_us);
                mcu_ref.store(mcu_us, Ordering::Relaxed);
                if mcu_us == target_us {
                    out_buf.clear();
                    n.poll_companion_tx(mcu_us, &mut out_buf);
                    if !out_buf.is_empty() {
                        let _ = mcu_io.write_all(&out_buf).await;
                    }
                    let jwire = encode_mcu_frame(
                        &McuFrame::JointTelemetry(wire_joint_telemetry(mcu_us)),
                        &mut jbuf,
                    )
                    .unwrap();
                    let _ = mcu_io.write_all(jwire).await;
                }
                step += 1;
            }
            last_us = mcu_us;
        }
    });

    // Wait for healthy + clock lock + joint telemetry.
    let dl = std::time::Instant::now() + Duration::from_secs(3);
    loop {
        let obs = handle.observe_state();
        if obs.health.state == bbnav::LinkHealthState::Healthy
            && obs.health.clock_locked
            && obs.telemetry.is_some()
            && obs.joint_telemetry.is_some()
        {
            break;
        }
        assert!(std::time::Instant::now() < dl);
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    let mut sup = PolicySupervisor::new(make_policy_runner(), handle.command_handle());
    let now_c = handle.now_companion_us();
    // Nonzero twist with only 2 ms remaining; post-inference hook sleeps 8 ms (past deadline,
    // still well inside 50 ms feedback budget) so PolicySupervisor MUST suppress the expired
    // nonzero result and immediately output exact zero-twist targets!
    let outcome = sup.step_tick_with_deadline_and_post_infer_hook(
        Some(StampedTwist {
            rx_companion_us: now_c,
            twist: CommandedTwist {
                vx_m_s: 0.9,
                vy_m_s: 0.0,
                yaw_rate_rad_s: 0.3,
            },
        }),
        Some(now_c + 2_000),
        || std::thread::sleep(Duration::from_millis(8)),
    );
    let PolicyTickOutcome::Applied { output, .. } = outcome else {
        panic!("expected zero-twist fallback Applied outcome, got {outcome:?}");
    };
    // Independent oracle: observation twist slots must be exact ZERO (not 0.9 / 0.3) and
    // targets must equal a fresh PolicyRunner stepped with CommandedTwist::ZERO!
    let mut zero_oracle = make_policy_runner();
    let expected = zero_oracle
        .step(
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            CommandedTwist::ZERO,
            &wire_joint_telemetry(0),
        )
        .unwrap();
    assert_eq!(output.observation.twist_flu, [0.0, 0.0, 0.0]);
    assert_eq!(output.targets.pos_le[..4], expected.targets.pos_le[..4]);

    stop.store(true, Ordering::Relaxed);
    let _ = bg.await;
    let _ = handle.shutdown().await;
}

// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
// spec: bblink-ipc / Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03, rigid and legged commands)
#[tokio::test(start_paused = true)]
async fn bblink_arbiter_heartbeats_report_actual_mode_and_deadman_and_reject_unsupported_supervisory()
 {
    use bbnav::{CompanionModeKind, MavlinkMessage, decode_frame, decode_vehicle_heartbeat};

    let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
    let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
    let mut mcu_us = 0u64;
    let mut now_v = 60_000_000u64;
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        650,
        false,
    )
    .await;
    assert!(arbiter.handle_link_state([0xAA; 16], 2));

    // Disarm -> Hold -> Arm.
    for raw_cmd in [2u8, 3, 1] {
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            if raw_cmd == 2 { 220 } else { 60 },
            false,
        )
        .await;
    }
    assert!(node.mux_mut().is_armed());

    // Unsupported RTL (4), NudgeHeading (5), SetCruiseSpeed (6) return observable CmdReject
    // instead of silently substituting HoldPosition!
    for (raw_cmd, param) in [(4u8, 0.0f32), (5, 0.5), (6, 1.0)] {
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd,
                    param,
                },
                now_v,
            ),
            Some(BblinkCmdReject {
                sysid: 1,
                rejected_type: 0x03,
                rejected_cmd: raw_cmd,
                reason: BblinkRejectReason::InvalidFields,
            })
        );
    }

    // Command live Rover velocity (1.2 m/s, 80 ms TTL) and decode emitted 0xB1 HEARTBEAT:
    // MUST report CompanionModeKind::TeleopVelocity with teleop_deadman_clamped = false!
    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 80_000,
                frame: 1,
                vx_m_s: 1.2,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            now_v,
        ),
        None
    );
    let frames_moving = arbiter.step_tick(now_v);
    let mut saw_moving_hb = false;
    for raw in frames_moving {
        if let MavlinkMessage::Heartbeat(hb) = decode_frame(&raw).unwrap().message {
            let vhb = decode_vehicle_heartbeat(hb).unwrap();
            assert_eq!(vhb.custom.companion_mode, CompanionModeKind::TeleopVelocity);
            assert!(!vhb.custom.health_flags.teleop_deadman_clamped);
            saw_moving_hb = true;
        }
    }
    assert!(
        saw_moving_hb,
        "moving Rover must emit TeleopVelocity 0xB1 heartbeat"
    );

    // Advance past 80 ms deadline while keeping MCU healthy and verify the emitted 0xB1
    // heartbeat transitions to teleop_deadman_clamped = true (keeping TeleopVelocity mode)!
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        100,
        false,
    )
    .await;
    assert!(arbiter.teleop_deadman_clamped());
    let mut saw_clamped_hb = false;
    for _ in 0..60 {
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            20,
            false,
        )
        .await;
        for raw in arbiter.step_tick(now_v) {
            if let MavlinkMessage::Heartbeat(hb) = decode_frame(&raw).unwrap().message {
                let vhb = decode_vehicle_heartbeat(hb).unwrap();
                if vhb.custom.companion_mode == CompanionModeKind::TeleopVelocity
                    && vhb.custom.health_flags.teleop_deadman_clamped
                {
                    saw_clamped_hb = true;
                }
            }
        }
        if saw_clamped_hb {
            break;
        }
    }
    assert!(
        saw_clamped_hb,
        "clamped Rover must report teleop_deadman_clamped=true in 0xB1 heartbeat"
    );

    let _ = handle.shutdown().await;
}

// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn biped_local_ned_and_rover_body_ned_gate_yaw_rotation_on_fresh_valid_attitude() {
    // Helper that pumps ONLY Ping/Pong (suppressing McuTelemetry) so link health stays Healthy
    // while telemetry ages past 200 ms — isolating the telemetry freshness gate from link health!
    async fn pump_pongs_only_ms(
        node: &mut VirtualReflexNode,
        mcu_io: &mut tokio::io::DuplexStream,
        mcu_us: &mut u64,
        now_v: &mut u64,
        ms: u64,
    ) {
        let mut rx_buf = [0u8; 4096];
        let mut pbuf = [0u8; MAX_WIRE_FRAME_LEN];
        for _ in 0..ms {
            tokio::time::advance(Duration::from_millis(1)).await;
            *mcu_us += 1_000;
            *now_v += 1_000;
            for _ in 0..3 {
                tokio::task::yield_now().await;
            }
            while let Ok(Ok(k)) =
                tokio::time::timeout(Duration::from_millis(0), mcu_io.read(&mut rx_buf)).await
            {
                if k == 0 {
                    break;
                }
                node.feed_companion_bytes(*mcu_us, &rx_buf[..k]);
            }
            while node.wire_trunk().has_pending_pong() {
                if let Ok(Some(slice)) = node.wire_trunk_mut().encode_next_pong(*mcu_us, &mut pbuf)
                {
                    let _ = mcu_io.write_all(slice).await;
                }
            }
        }
    }

    // Helper to inject one McuTelemetry sample carrying an explicit 90-degree yaw quaternion.
    async fn inject_yaw90_telemetry(
        domain: VehicleDomain,
        mcu_io: &mut tokio::io::DuplexStream,
        mcu_us: u64,
        armed: bool,
    ) {
        let s = core::f32::consts::FRAC_1_SQRT_2;
        let telem = bbwire::McuTelemetry {
            uptime_us: mcu_us,
            active_authority: ControlAuthority::CompanionTeleop,
            armed,
            arm_blockers: 0,
            domain: Some(domain),
            param_status: bbwire::ParamLoadStatus::Loaded,
            quat_wxyz: [s, 0.0, 0.0, s], // +90 deg yaw (NED -> FRD)
            imu: bbwire::ImuTelemetry::Sample {
                sample_mcu_us: mcu_us,
                latest_read_ok: true,
                body_rates_rad_s: [0.0; 3],
                accel_body_m_s2: [0.0, 0.0, -9.81],
                temp_c: 25.0,
            },
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_000,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        let wire = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut buf).unwrap();
        mcu_io.write_all(wire).await.unwrap();
        if domain == VehicleDomain::Biped {
            let jw = encode_mcu_frame(
                &McuFrame::JointTelemetry(wire_joint_telemetry(mcu_us)),
                &mut buf,
            )
            .unwrap();
            mcu_io.write_all(jw).await.unwrap();
        }
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
    }

    // === A. Biped LOCAL_NED (frame = 1) ===
    {
        let mut node = VirtualReflexNode::with_physics_and_rc_policy(
            VehicleDomain::Biped,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        let (comp_io, mut mcu_io) = tokio::io::duplex(32_768);
        let (rx, tx) = tokio::io::split(comp_io);
        let cfg = TrunkConfig {
            baud_rate: 3_000_000,
            sysid: 1,
            ping_interval_us: 25_000,
            command_interval_us: 20_000,
            tap_capacity: Some(256),
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(rx, tx, cfg).unwrap();
        let mut tap_rx = handle.tap_receiver().unwrap();
        let runner =
            PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config())
                .unwrap();
        let sup = PolicySupervisor::new(runner, handle.command_handle());
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), Some(sup)).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 70_000_000u64;

        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            true,
        )
        .await;
        assert!(arbiter.handle_link_state([0xBB; 16], 2));
        for raw_cmd in [2u8, 9, 1, 8] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                if raw_cmd == 2 { 220 } else { 60 },
                true,
            )
            .await;
        }

        // 1. Unavailable identity (attitude_valid == false) -> LOCAL_NED rejected!
        assert_eq!(
            arbiter
                .handle_teleop_velocity(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 200_000,
                        frame: 1,
                        vx_m_s: 1.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::InvalidFields
        );

        // 2. Enable attitude_valid, keep Ping/Pong HEALTHY for 250 ms with no new telemetry ->
        //    trunk stays Healthy, yet stale (> 200 ms) telemetry rejects Biped LOCAL_NED!
        arbiter.set_attitude_valid(true);
        pump_pongs_only_ms(&mut node, &mut mcu_io, &mut mcu_us, &mut now_v, 250).await;
        assert_eq!(
            handle.observe_state().health.state,
            bbnav::LinkHealthState::Healthy,
            "link must remain Healthy via Pong while telemetry ages past 200 ms"
        );
        assert_eq!(
            arbiter
                .handle_teleop_velocity(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 200_000,
                        frame: 1,
                        vx_m_s: 1.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::InvalidFields
        );

        // 3. Fresh valid 90-degree yaw telemetry: verify the actual rotated LOCAL_NED twist
        //    reaches PolicySupervisor's PolicyObservation (vx_n = +1.0 with +90 deg yaw rotates
        //    to body FRD (0.0, -1.0, 0.0) -> body FLU twist_flu = [0.0, +1.0, 0.0])!
        while let Ok(_) | Err(tokio::sync::broadcast::error::TryRecvError::Lagged(_)) =
            tap_rx.try_recv()
        {}
        inject_yaw90_telemetry(VehicleDomain::Biped, &mut mcu_io, mcu_us, true).await;
        assert_eq!(
            arbiter.handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 200_000,
                    frame: 1, // LOCAL_NED north = +1.0 m/s
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = arbiter.step_tick(now_v);
        let mut observed_twist_flu = None;
        loop {
            match tap_rx.try_recv() {
                Ok(TrunkTapEvent::PolicyObservation(obs)) if obs.reject_reason.is_none() => {
                    observed_twist_flu = obs.twist_flu;
                }
                Ok(_) | Err(tokio::sync::broadcast::error::TryRecvError::Lagged(_)) => continue,
                Err(_) => break,
            }
        }
        let [Some(vx_flu), Some(vy_flu), Some(wz_flu)] =
            observed_twist_flu.expect("PolicySupervisor must emit rotated PolicyObservationTap")
        else {
            panic!("PolicyObservationTap.twist_flu must contain finite rotated components");
        };
        assert!(
            vx_flu.abs() < 1e-4 && (vy_flu - 1.0).abs() < 1e-4 && wz_flu.abs() < 1e-4,
            "Biped LOCAL_NED north=+1.0 at +90deg yaw must reach PolicyObservation as FLU (0, +1, 0), got ({vx_flu}, {vy_flu}, {wz_flu})"
        );

        // 4. Exact 200_000 us attitude-staleness boundary: accepted at 200_000 us, rejected at 200_001 us!
        inject_yaw90_telemetry(VehicleDomain::Biped, &mut mcu_io, mcu_us, true).await;
        let telem_rx_us = handle.observe_state().telemetry.unwrap().1;
        let delta_to_200ms = (telem_rx_us + 200_000).saturating_sub(handle.now_companion_us());
        tokio::time::advance(Duration::from_micros(delta_to_200ms)).await;
        now_v += delta_to_200ms;
        assert_eq!(
            handle.now_companion_us().saturating_sub(telem_rx_us),
            200_000
        );
        assert_eq!(
            arbiter.handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 200_000,
                    frame: 1, // LOCAL_NED north = +1.0 m/s
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                now_v,
            ),
            None
        );
        assert!(arbiter.has_active_twist());

        // 1 us past 200 ms (age == 200_001 us) -> rejected!
        tokio::time::advance(Duration::from_micros(1)).await;
        now_v += 1;
        assert_eq!(
            arbiter
                .handle_teleop_velocity(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 200_000,
                        frame: 1,
                        vx_m_s: 1.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::InvalidFields
        );
        let _ = handle.shutdown().await;
    }
}

// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn rover_body_ned_gates_yaw_rotation_on_fresh_valid_attitude_with_healthy_pings() {
    async fn pump_pongs_only_ms(
        node: &mut VirtualReflexNode,
        mcu_io: &mut tokio::io::DuplexStream,
        mcu_us: &mut u64,
        now_v: &mut u64,
        ms: u64,
    ) {
        let mut rx_buf = [0u8; 4096];
        let mut pbuf = [0u8; MAX_WIRE_FRAME_LEN];
        for _ in 0..ms {
            tokio::time::advance(Duration::from_millis(1)).await;
            *mcu_us += 1_000;
            *now_v += 1_000;
            for _ in 0..3 {
                tokio::task::yield_now().await;
            }
            while let Ok(Ok(k)) =
                tokio::time::timeout(Duration::from_millis(0), mcu_io.read(&mut rx_buf)).await
            {
                if k == 0 {
                    break;
                }
                node.feed_companion_bytes(*mcu_us, &rx_buf[..k]);
            }
            while node.wire_trunk().has_pending_pong() {
                if let Ok(Some(slice)) = node.wire_trunk_mut().encode_next_pong(*mcu_us, &mut pbuf)
                {
                    let _ = mcu_io.write_all(slice).await;
                }
            }
        }
    }

    async fn inject_yaw90_telemetry(
        domain: VehicleDomain,
        mcu_io: &mut tokio::io::DuplexStream,
        mcu_us: u64,
        armed: bool,
    ) {
        let s = core::f32::consts::FRAC_1_SQRT_2;
        let telem = bbwire::McuTelemetry {
            uptime_us: mcu_us,
            active_authority: ControlAuthority::CompanionTeleop,
            armed,
            arm_blockers: 0,
            domain: Some(domain),
            param_status: bbwire::ParamLoadStatus::Loaded,
            quat_wxyz: [s, 0.0, 0.0, s], // +90 deg yaw (NED -> FRD)
            imu: bbwire::ImuTelemetry::Unavailable,
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_000,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        let wire = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut buf).unwrap();
        mcu_io.write_all(wire).await.unwrap();
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
    }

    // === B. Rover BODY_NED (frame = 8) ===
    {
        let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 71_000_000u64;

        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            false,
        )
        .await;
        assert!(arbiter.handle_link_state([0xAA; 16], 2));
        for raw_cmd in [2u8, 3, 1] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                if raw_cmd == 2 { 220 } else { 60 },
                false,
            )
            .await;
        }
        assert!(
            node.mux_mut().is_armed(),
            "Rover must arm: arm_outcome={:?}, last_cmd={:?}, health={:?}",
            node.last_arm_outcome(),
            node.last_command(),
            handle.observe_state().health
        );

        // 1. Unavailable identity -> Rover BODY_NED (frame = 8) rejected!
        assert_eq!(
            arbiter
                .handle_teleop_velocity(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 200_000,
                        frame: 8,
                        vx_m_s: 1.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::InvalidFields
        );

        // 2. Enable attitude_valid, keep Ping/Pong HEALTHY for 250 ms without new telemetry ->
        //    stale telemetry rejects Rover BODY_NED even while trunk stays Healthy!
        arbiter.set_attitude_valid(true);
        pump_pongs_only_ms(&mut node, &mut mcu_io, &mut mcu_us, &mut now_v, 250).await;
        assert_eq!(
            handle.observe_state().health.state,
            bbnav::LinkHealthState::Healthy
        );
        assert_eq!(
            arbiter
                .handle_teleop_velocity(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 200_000,
                        frame: 8,
                        vx_m_s: 1.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::InvalidFields
        );

        // 3. Inject fresh valid +90 deg yaw telemetry: body forward (+1.0, 0.0) rotates to
        //    LOCAL_NED east (0.0, +1.0) on the actual wire CompanionCommand!
        inject_yaw90_telemetry(VehicleDomain::Rover, &mut mcu_io, mcu_us, true).await;
        assert_eq!(
            arbiter.handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 200_000,
                    frame: 8, // BODY_NED forward = +1.0 m/s
                    vx_m_s: 1.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                now_v,
            ),
            None
        );
        let (frames, _) = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            30,
            false,
        )
        .await;
        let rotated_vel = frames
            .iter()
            .find_map(|f| match f {
                CompanionFrame::Command(c) => match c.mode {
                    CompanionMode::TeleopVelocity { vx_m_s, vy_m_s, .. }
                        if vx_m_s.abs() + vy_m_s.abs() > 0.5 =>
                    {
                        Some((vx_m_s, vy_m_s))
                    }
                    _ => None,
                },
                _ => None,
            })
            .expect("Rover BODY_NED +90 deg rotated velocity must be emitted on wire");
        assert!(
            rotated_vel.0.abs() < 1e-4 && (rotated_vel.1 - 1.0).abs() < 1e-4,
            "expected LOCAL_NED (0.0, +1.0) for +90 deg yaw body forward, got {rotated_vel:?}"
        );
        let _ = handle.shutdown().await;
    }
}

// spec: wire-link / Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn bbnav_vehicle_ipc_client_closes_immediately_on_malformed_header_without_body() {
    use ed25519_dalek::{Signer, SigningKey};
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::UnixListener;

    let dir = std::env::temp_dir().join(format!("bbnav-bad-hdr-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let sock = dir.join("veh.sock");
    let cli_key_path = dir.join("cli.key");
    let cli_seed = [0x61u8; 32];
    let srv_seed = [0x62u8; 32];
    let srv_key = SigningKey::from_bytes(&srv_seed);
    std::fs::write(&cli_key_path, cli_seed).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&cli_key_path, std::fs::Permissions::from_mode(0o600)).unwrap();
    }

    let listener = UnixListener::bind(&sock).unwrap();
    let srv_pub = srv_key.verifying_key().to_bytes();
    let mut srv_pub_hex = String::with_capacity(64);
    for b in srv_pub {
        use std::fmt::Write as _;
        let _ = write!(&mut srv_pub_hex, "{b:02x}");
    }

    let server_task = tokio::spawn(async move {
        let (mut s, _) = listener.accept().await.unwrap();
        // Read Hello (6 + 64 B).
        let mut hello = [0u8; 70];
        s.read_exact(&mut hello).await.unwrap();
        let cli_pub: [u8; 32] = hello[6..38].try_into().unwrap();
        let cli_nonce: [u8; 32] = hello[38..70].try_into().unwrap();
        let srv_nonce = [0x77u8; 32];
        let mut msg = Vec::from(&b"bblink-ipc-v1-srv"[..]);
        msg.extend_from_slice(&cli_nonce);
        msg.extend_from_slice(&srv_nonce);
        msg.extend_from_slice(&cli_pub);
        let sig = srv_key.sign(&msg).to_bytes();
        let mut ch = vec![1, 0xFF, 0x02, 0x00, 128, 0];
        ch.extend_from_slice(&srv_pub);
        ch.extend_from_slice(&srv_nonce);
        ch.extend_from_slice(&sig);
        s.write_all(&ch).await.unwrap();
        // Read Auth (6 + 64 B), send Ready (6 B).
        let mut auth = [0u8; 70];
        s.read_exact(&mut auth).await.unwrap();
        s.write_all(&[1, 0xFF, 0x04, 0x00, 0, 0]).await.unwrap();
        // Send ONLY a malformed 6-byte header claiming TeleopVelocity with len=33 (no body bytes!).
        s.write_all(&[1, 0x00, 0x02, 0x00, 33, 0]).await.unwrap();
        s.flush().await.unwrap();

        // bbnav client MUST close immediately (<< 2 s) without waiting for 33 body bytes!
        let mut buf = [0u8; 1];
        let n = tokio::time::timeout(Duration::from_millis(300), s.read(&mut buf))
            .await
            .expect("bbnav client must close immediately on malformed 6-byte header")
            .unwrap();
        assert_eq!(
            n, 0,
            "expected EOF from bbnav client after malformed header"
        );
    });

    let (_node, handle, _mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
    let cfg = TrunkConfig {
        sysid: 1,
        bblink_ipc: Some(sock.clone()),
        bblink_client_key: Some(cli_key_path),
        bblink_server_pubkey: Some(srv_pub_hex),
        ..TrunkConfig::default()
    };
    let task = bbnav::start_trunk_bblink_ipc(&cfg, &handle).await.unwrap();
    server_task.await.unwrap();
    task.stop().await;
    let _ = handle.shutdown().await;
    let _ = std::fs::remove_dir_all(&dir);
}

// spec: bblink-ipc / Single-slot stop cancellation and observable CmdReject refusal
// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn disarm_arbiter_hold_survives_motion_joint_telemetry_gap_and_same_boot_eof_on_actual_mux() {
    // 1. Rover armed: single Disarm immediately followed by (a) fresh 1.5 m/s velocity 5 ms later
    //    (refused PendingStop), (b) Hold 5 ms later (refused PendingStop), or (c) immediate
    //    same-boot IPC EOF with ZERO further arbiter.step_tick() calls -> in EVERY case the actual
    //    Rover CommandMux MUST disarm with ZERO second Disarm!
    for follow_kind in ["velocity_5ms_later", "hold_lower_stop", "immediate_ipc_eof"] {
        let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 80_000_000u64;

        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            false,
        )
        .await;
        assert!(arbiter.handle_link_state([0xAA; 16], 2));
        for raw_cmd in [2u8, 3, 1] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                if raw_cmd == 2 { 220 } else { 60 },
                false,
            )
            .await;
        }
        assert!(node.mux_mut().is_armed());

        let disarm_trunk_us = handle.now_companion_us();
        let disarm_v_us = now_v;
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: disarm_v_us,
                    deadline_mono_us: disarm_v_us + 500_000,
                    raw_cmd: 2, // Disarm
                    param: 0.0,
                },
                disarm_v_us,
                disarm_trunk_us,
            ),
            None
        );
        assert!(arbiter.is_disarm_held());
        match follow_kind {
            "velocity_5ms_later" => {
                tokio::time::advance(Duration::from_millis(5)).await;
                now_v += 5_000;
                let vel_trunk_us = handle.now_companion_us();
                assert_eq!(
                    arbiter
                        .handle_teleop_velocity_at(
                            BblinkVelocityCmd {
                                sysid: 1,
                                created_mono_us: now_v,
                                deadline_mono_us: now_v + 250_000,
                                frame: 1,
                                vx_m_s: 1.5,
                                vy_m_s: 0.0,
                                vz_m_s: 0.0,
                                yaw_rate_rad_s: 0.0,
                            },
                            now_v,
                            vel_trunk_us,
                        )
                        .unwrap()
                        .reason,
                    BblinkRejectReason::PendingStop
                );
                let _ = step_world_ms(
                    &mut arbiter,
                    &mut node,
                    &mut mcu_io,
                    &mut mcu_us,
                    &mut now_v,
                    60,
                    false,
                )
                .await;
            }
            "hold_lower_stop" => {
                assert_eq!(
                    arbiter
                        .handle_supervisory_cmd_at(
                            BblinkSupervisoryCmd {
                                sysid: 1,
                                created_mono_us: disarm_v_us,
                                deadline_mono_us: disarm_v_us + 500_000,
                                raw_cmd: 3, // Hold refused during Disarm hold
                                param: 0.0,
                            },
                            disarm_v_us,
                            disarm_trunk_us,
                        )
                        .unwrap()
                        .reason,
                    BblinkRejectReason::PendingStop
                );
                let _ = step_world_ms(
                    &mut arbiter,
                    &mut node,
                    &mut mcu_io,
                    &mut mcu_us,
                    &mut now_v,
                    60,
                    false,
                )
                .await;
            }
            "immediate_ipc_eof" => {
                // Simulate real IPC task EOF: call on_disconnect_or_reboot and pump ONLY the
                // trunk <-> VirtualReflexNode (ZERO arbiter.step_tick calls)!
                arbiter.on_disconnect_or_reboot();
                let mut rx_buf = [0u8; 512];
                let mut out_buf = Vec::new();
                for _ in 0..60 {
                    tokio::time::advance(Duration::from_millis(1)).await;
                    mcu_us += 1_000;
                    for _ in 0..3 {
                        tokio::task::yield_now().await;
                    }
                    while let Ok(Ok(k)) =
                        tokio::time::timeout(Duration::from_millis(0), mcu_io.read(&mut rx_buf))
                            .await
                    {
                        if k == 0 {
                            break;
                        }
                        node.feed_companion_bytes(mcu_us, &rx_buf[..k]);
                    }
                    let _ = node.step_1khz(mcu_us);
                    out_buf.clear();
                    node.poll_companion_tx(mcu_us, &mut out_buf);
                    if !out_buf.is_empty() {
                        let _ = mcu_io.write_all(&out_buf).await;
                    }
                }
            }
            _ => unreachable!(),
        }
        assert!(
            !node.mux_mut().is_armed(),
            "Rover single Disarm followed by {follow_kind} must disarm actual mux without a second Disarm"
        );
        let _ = handle.shutdown().await;
    }

    // 2. Round-3 Finding 2 reviewer history (telemetry gap recovery + boot change):
    //    Armed Rover receives Disarm, then Hold 5 ms later (refused PendingStop), then ordinary
    //    McuTelemetry is withheld for 250 ms while 50 Hz ticks and healthy Pongs continue.
    //    The hold MUST stay active during the gap (never wedging the writer!), then release once
    //    ordinary McuTelemetry(armed == false) resumes so Hold, Arm, and fresh velocity all work!
    {
        let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 80_500_000u64;
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            false,
        )
        .await;
        assert!(arbiter.handle_link_state([0xAA; 16], 2));
        for raw_cmd in [2u8, 3, 1] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                if raw_cmd == 2 { 220 } else { 60 },
                false,
            )
            .await;
        }
        assert!(node.mux_mut().is_armed());

        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 2, // Disarm
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        // 5 ms later: Hold is refused with PendingStop (never enters a stuck writer slot!).
        tokio::time::advance(Duration::from_millis(5)).await;
        mcu_us += 5_000;
        now_v += 5_000;
        assert_eq!(
            arbiter
                .handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd: 3, // Hold
                        param: 0.0,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::PendingStop
        );

        // Withhold ordinary McuTelemetry for 250 ms while keeping 50 Hz ticks and healthy Pongs
        // flowing (and stepping the node so Disarm actually disarms the mux!).
        let mut rx_buf = [0u8; 512];
        let mut pbuf = [0u8; MAX_WIRE_FRAME_LEN];
        for step in 0..250u64 {
            tokio::time::advance(Duration::from_millis(1)).await;
            mcu_us += 1_000;
            now_v += 1_000;
            for _ in 0..3 {
                tokio::task::yield_now().await;
            }
            while let Ok(Ok(k)) =
                tokio::time::timeout(Duration::from_millis(0), mcu_io.read(&mut rx_buf)).await
            {
                if k == 0 {
                    break;
                }
                node.feed_companion_bytes(mcu_us, &rx_buf[..k]);
            }
            let _ = node.step_1khz(mcu_us);
            while node.wire_trunk().has_pending_pong() {
                if let Ok(Some(slice)) = node.wire_trunk_mut().encode_next_pong(mcu_us, &mut pbuf) {
                    let _ = mcu_io.write_all(slice).await;
                }
            }
            if step.is_multiple_of(20) {
                let _ = arbiter.step_tick(now_v);
            }
        }
        assert!(
            !node.mux_mut().is_armed(),
            "Disarm must disarm mux during telemetry gap"
        );
        assert!(
            arbiter.is_disarm_held(),
            "Disarm hold MUST NOT release without post-window ordinary McuTelemetry(armed==false)"
        );

        // Restore ordinary McuTelemetry: within 40 ms hold releases, Hold + Arm + fresh 1.5 m/s
        // velocity all succeed with zero writer wedge!
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            40,
            false,
        )
        .await;
        assert!(
            !arbiter.is_disarm_held(),
            "Disarm hold must release once ordinary McuTelemetry(armed==false) resumes after hold window"
        );
        for raw_cmd in [3u8, 1] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                60,
                false,
            )
            .await;
        }
        assert!(
            node.mux_mut().is_armed(),
            "Rover must re-arm after telemetry gap recovery"
        );
        assert_eq!(
            arbiter.handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 250_000,
                    frame: 1,
                    vx_m_s: 1.5,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            40,
            false,
        )
        .await;
        assert!(
            matches!(
                node.last_command(),
                Some(c) if matches!(c.1.mode, CompanionMode::TeleopVelocity { vx_m_s, .. } if (vx_m_s - 1.5).abs() < 1e-4)
            ),
            "fresh Rover velocity must reach MCU after telemetry gap recovery, got {:?}",
            node.last_command()
        );

        // Boot change also ends Disarm hold immediately.
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 2,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        assert!(arbiter.is_disarm_held());
        let mut hbuf = [0u8; MAX_WIRE_FRAME_LEN];
        let hwire = encode_mcu_frame(
            &McuFrame::Hello(HelloFrame::current(0xDEAD_BEEF)),
            &mut hbuf,
        )
        .unwrap();
        mcu_io.write_all(hwire).await.unwrap();
        for _ in 0..6 {
            tokio::task::yield_now().await;
        }
        let _ = arbiter.step_tick(now_v);
        assert!(
            !arbiter.is_disarm_held(),
            "MCU boot change must end Disarm hold cleanly"
        );
        let _ = handle.shutdown().await;
    }

    // 3. Round-3 Finding 1 reviewer history (Biped JointTelemetry before real mux tick) AND
    //    same-boot IPC EOF immediately after Disarm:
    //    Armed Biped in Walk receives single Disarm. Feed Disarm + Ping to the node WITHOUT
    //    stepping the mux yet, and inject matching Pong + valid JointTelemetry stamped t3 + 100 us
    //    (with NO new ordinary McuTelemetry!). The Disarm hold MUST stay active (refusing Stand,
    //    Walk, Hold, CrouchSafe, Arm, and Velocity with PendingStop), and stepping the mux MUST
    //    enter locked Crouching and disarm cleanly!
    {
        let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Biped);
        let runner =
            PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config())
                .unwrap();
        let sup = PolicySupervisor::new(runner, handle.command_handle());
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), Some(sup)).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 81_000_000u64;

        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            true,
        )
        .await;
        assert!(arbiter.handle_link_state([0xBB; 16], 2));
        for raw_cmd in [2u8, 9, 1, 8] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                if raw_cmd == 2 { 220 } else { 60 },
                true,
            )
            .await;
        }
        assert_eq!(
            node.last_legged_output().unwrap().phase,
            LeggedPosturePhase::CompanionActive
        );

        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 2, // Disarm
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        assert!(arbiter.is_disarm_held());

        // Advance past ARM_INTENT_MAX_COMPANION_AGE_US while feeding Disarm + Pings to node
        // WITHOUT stepping the mux, returning Pongs + valid JointTelemetry stamped t3 + 100 us
        // (NO ordinary McuTelemetry!). JointTelemetry must NEVER release the Disarm hold!
        let mut rx_buf = [0u8; 512];
        let mut fbuf = [0u8; MAX_WIRE_FRAME_LEN];
        for _ in 0..220 {
            tokio::time::advance(Duration::from_millis(1)).await;
            mcu_us += 1_000;
            now_v += 1_000;
            for _ in 0..3 {
                tokio::task::yield_now().await;
            }
            while let Ok(Ok(k)) =
                tokio::time::timeout(Duration::from_millis(0), mcu_io.read(&mut rx_buf)).await
            {
                if k == 0 {
                    break;
                }
                node.feed_companion_bytes(mcu_us, &rx_buf[..k]);
            }
            while node.wire_trunk().has_pending_pong() {
                if let Ok(Some(slice)) = node.wire_trunk_mut().encode_next_pong(mcu_us, &mut fbuf) {
                    let _ = mcu_io.write_all(slice).await;
                }
            }
            let jt = wire_joint_telemetry(mcu_us + 100);
            let jw = encode_mcu_frame(&McuFrame::JointTelemetry(jt), &mut fbuf).unwrap();
            let _ = mcu_io.write_all(jw).await;
            if mcu_us.is_multiple_of(20_000) {
                let _ = arbiter.step_tick(now_v);
            }
        }
        assert!(
            arbiter.is_disarm_held(),
            "JointTelemetry alone must NEVER release R1-A Disarm hold while armed McuTelemetry persists"
        );
        for raw_cmd in [1u8, 3, 7, 8, 9] {
            assert_eq!(
                arbiter
                    .handle_supervisory_cmd(
                        BblinkSupervisoryCmd {
                            sysid: 1,
                            created_mono_us: now_v,
                            deadline_mono_us: now_v + 500_000,
                            raw_cmd,
                            param: 0.0,
                        },
                        now_v,
                    )
                    .unwrap()
                    .reason,
                BblinkRejectReason::PendingStop,
                "cmd={raw_cmd} must be refused with PendingStop while JointTelemetry-only Disarm hold is active"
            );
        }
        assert_eq!(
            arbiter
                .handle_teleop_velocity(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 200_000,
                        frame: 8,
                        vx_m_s: 0.8,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    now_v,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::PendingStop
        );

        // Now step the mux normally: Disarm enters locked 700 ms Crouching and disarms!
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            60,
            true,
        )
        .await;
        assert!(matches!(
            node.last_legged_output().unwrap().phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: true,
                ..
            }
        ));
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            750,
            true,
        )
        .await;
        assert!(!node.mux_mut().is_armed());
        assert!(!arbiter.is_disarm_held());
        let _ = handle.shutdown().await;
    }

    // 4. Biped in Walk: single Disarm followed IMMEDIATELY by same-boot IPC EOF (ZERO further
    //    arbiter.step_tick calls!) -> Disarmed stays staged, enters locked Crouching, completes
    //    700 ms crouch to 0 W, and disarms!
    {
        let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Biped);
        let runner =
            PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config())
                .unwrap();
        let sup = PolicySupervisor::new(runner, handle.command_handle());
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), Some(sup)).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 82_000_000u64;
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            true,
        )
        .await;
        assert!(arbiter.handle_link_state([0xBB; 16], 2));
        for raw_cmd in [2u8, 9, 1, 8] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                if raw_cmd == 2 { 220 } else { 60 },
                true,
            )
            .await;
        }
        assert_eq!(
            node.last_legged_output().unwrap().phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 2, // Disarm
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        arbiter.on_disconnect_or_reboot();

        // Pump ONLY trunk <-> node (ZERO arbiter.step_tick calls) for 800 ms.
        let mut rx_buf = [0u8; 512];
        let mut out_buf = Vec::new();
        let mut jbuf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut saw_locked_crouch = false;
        for _ in 0..800 {
            tokio::time::advance(Duration::from_millis(1)).await;
            mcu_us += 1_000;
            for _ in 0..3 {
                tokio::task::yield_now().await;
            }
            while let Ok(Ok(k)) =
                tokio::time::timeout(Duration::from_millis(0), mcu_io.read(&mut rx_buf)).await
            {
                if k == 0 {
                    break;
                }
                node.feed_companion_bytes(mcu_us, &rx_buf[..k]);
            }
            node.set_joint_telemetry(healthy_biped_joint_bus_telem(mcu_us));
            let _ = node.step_1khz(mcu_us);
            if matches!(
                node.last_legged_output().map(|o| o.phase),
                Some(LeggedPosturePhase::Crouching {
                    lock_until_disarm: true,
                    ..
                })
            ) {
                saw_locked_crouch = true;
            }
            out_buf.clear();
            node.poll_companion_tx(mcu_us, &mut out_buf);
            if !out_buf.is_empty() {
                let _ = mcu_io.write_all(&out_buf).await;
            }
            let jw = encode_mcu_frame(
                &McuFrame::JointTelemetry(wire_joint_telemetry(mcu_us)),
                &mut jbuf,
            )
            .unwrap();
            let _ = mcu_io.write_all(jw).await;
        }
        assert!(
            saw_locked_crouch,
            "Biped Disarm followed by immediate same-boot EOF must enter locked Crouching"
        );
        assert!(
            !node.mux_mut().is_armed(),
            "Biped Disarm followed by immediate same-boot EOF must complete 700 ms crouch and disarm"
        );
        let _ = handle.shutdown().await;
    }
}

// spec: bblink-ipc / Authenticated session-bound UDP RF envelope and peer ClockSync lifetime bound
// spec: wire-link / Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
#[tokio::test(start_paused = true)]
async fn rover_first_300ms_underflow_refusal_and_inter_sample_preemption_never_extend_expiry() {
    let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
    let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
    let mut mcu_us = 0u64;
    let mut now_v = 90_000_000u64;

    // Step ONLY until healthy + Loaded (around ~80 ms < 300 ms trunk uptime!).
    for _ in 0..200 {
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            5,
            false,
        )
        .await;
        let obs = handle.observe_state();
        if obs.boot_loaded_confirmed_us.is_some()
            && obs.health.state == bbnav::LinkHealthState::Healthy
            && obs.health.clock_locked
        {
            break;
        }
    }
    assert!(
        handle.now_companion_us() < 200_000,
        "test must check Rover short-lifetime refusal during the first 300 ms of trunk uptime (now={} us)",
        handle.now_companion_us()
    );
    assert!(arbiter.handle_link_state([0xAA; 16], 2));

    // 1. Short 10 ms remaining lifetime during the first 300 ms of trunk uptime:
    //    `deadline_trunk_us < 300_000` -> checked_sub underflows -> MUST refuse (never saturate to 0)!
    assert_eq!(
        arbiter
            .handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 10_000,
                    frame: 1,
                    vx_m_s: 1.5,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                now_v,
            )
            .unwrap()
            .reason,
        BblinkRejectReason::ExpiredOrFuture
    );
    assert!(!arbiter.has_active_rover_vel());

    // Advance past 650 ms so StationaryDetector is satisfied and trunk uptime > 300 ms.
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        600,
        false,
    )
    .await;
    for raw_cmd in [2u8, 3] {
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd,
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            if raw_cmd == 2 { 220 } else { 40 },
            false,
        )
        .await;
    }

    // 2. Inter-sample preemption: trunk sampled at T (5 ms left), then 10 ms preemption before
    //    vehicle CLOCK_MONOTONIC is sampled (`rx_v_us = T_v + 10 ms > deadline_v = T_v + 5 ms`) ->
    //    Arm MUST be rejected and emit zero ArmRequest frames!
    let rx_trunk_before_preempt = handle.now_companion_us();
    let arm_created_v = now_v;
    let arm_deadline_v = now_v + 5_000;
    tokio::time::advance(Duration::from_millis(10)).await;
    now_v += 10_000;
    let rx_v_after_preempt = now_v;
    assert_eq!(
        arbiter
            .handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: arm_created_v,
                    deadline_mono_us: arm_deadline_v,
                    raw_cmd: 1, // Arm
                    param: 0.0,
                },
                rx_v_after_preempt,
                rx_trunk_before_preempt,
            )
            .unwrap()
            .reason,
        BblinkRejectReason::ExpiredOrFuture
    );
    let (frames, _) = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        40,
        false,
    )
    .await;
    assert!(!node.mux_mut().is_armed());
    assert!(
        !frames
            .iter()
            .any(|f| matches!(f, CompanionFrame::ArmRequest(_)))
    );

    // 3. Arm legitimately, then send a 10 ms remaining velocity at uptime > 300 ms and verify
    //    the wire frame carries source_age_us >= 290_000 and clamps to 0.0 m/s after 15 ms!
    assert_eq!(
        arbiter.handle_supervisory_cmd(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 500_000,
                raw_cmd: 1,
                param: 0.0,
            },
            now_v,
        ),
        None
    );
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        60,
        false,
    )
    .await;
    assert!(node.mux_mut().is_armed());

    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 10_000,
                frame: 1,
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            now_v,
        ),
        None
    );
    let (vframes, _) = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        20,
        false,
    )
    .await;
    for f in &vframes {
        if let CompanionFrame::Command(c) = f
            && matches!(c.mode, CompanionMode::TeleopVelocity { vx_m_s, .. } if vx_m_s > 1.0)
        {
            assert!(
                c.source_age_us >= 290_000,
                "10 ms remaining Rover frame must carry source_age_us >= 290_000, got {}",
                c.source_age_us
            );
        }
    }
    assert!(matches!(
        node.step_1khz(mcu_us).0.command,
        bbcore::MuxCommand::CompanionTeleop { velocity, .. } if velocity.vx_m_s == 0.0
    ));
    let _ = handle.shutdown().await;
}

// spec: wire-link / Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn conservatively_mapped_rf_receipt_gates_queued_frames_across_loaded_and_relock_including_ties()
 {
    let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
    let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
    let mut mcu_us = 0u64;
    let mut now_v = 95_000_000u64;

    for _ in 0..200 {
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            5,
            false,
        )
        .await;
        let obs = handle.observe_state();
        if obs.boot_loaded_confirmed_us.is_some()
            && obs.health.state == bbnav::LinkHealthState::Healthy
        {
            break;
        }
    }
    assert!(arbiter.handle_link_state([0xAA; 16], 2));
    let confirmed_us = handle.observe_state().boot_loaded_confirmed_us.unwrap();

    // Advance 600 ms AFTER Loaded so local UDS read `rx_trunk_us` is well past confirmation,
    // simulating a frame buffered in the vehicle writer queue or Unix socket across Loaded!
    let _ = step_world_ms(
        &mut arbiter,
        &mut node,
        &mut mcu_io,
        &mut mcu_us,
        &mut now_v,
        600,
        false,
    )
    .await;
    let rx_trunk_us = handle.now_companion_us();
    assert!(rx_trunk_us >= confirmed_us + 600_000);

    // 1. Pre-confirmation (`confirmed_us - 1`) and exact tie (`confirmed_us`) RF receipt mapped
    //    via `created_mono_us` MUST be rejected with InvalidFields for Arm, Disarm, Hold, and
    //    velocity even though local UDS read `rx_trunk_us` is 600 ms after confirmation!
    for mapped_rf_rx in [confirmed_us - 1, confirmed_us] {
        let ipc_wait_us = rx_trunk_us - mapped_rf_rx;
        let created_v = now_v - ipc_wait_us;
        for raw_cmd in [1u8, 2, 3] {
            assert_eq!(
                arbiter
                    .handle_supervisory_cmd_at(
                        BblinkSupervisoryCmd {
                            sysid: 1,
                            created_mono_us: created_v,
                            deadline_mono_us: created_v + 1_500_000,
                            raw_cmd,
                            param: 0.0,
                        },
                        now_v,
                        rx_trunk_us,
                    )
                    .unwrap()
                    .reason,
                BblinkRejectReason::InvalidFields
            );
        }
    }
    // Velocity buffered 200 ms across Loaded (mapped_rf_rx <= confirmed_us) also rejected!
    {
        let (mut node_v, handle_v, mut mcu_io_v) = spawn_node_trunk(VehicleDomain::Biped);
        let runner =
            PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config())
                .unwrap();
        let sup = PolicySupervisor::new(runner, handle_v.command_handle());
        let mut arb_v = BblinkTeleopArbiter::new(1, handle_v.command_handle(), Some(sup)).unwrap();
        let mut mu = 0u64;
        let mut nv = 96_000_000u64;
        for _ in 0..200 {
            let _ = step_world_ms(
                &mut arb_v,
                &mut node_v,
                &mut mcu_io_v,
                &mut mu,
                &mut nv,
                5,
                true,
            )
            .await;
            let obs = handle_v.observe_state();
            if obs.boot_loaded_confirmed_us.is_some()
                && obs.health.state == bbnav::LinkHealthState::Healthy
            {
                break;
            }
        }
        assert!(arb_v.handle_link_state([0xBB; 16], 2));
        let conf_b = handle_v.observe_state().boot_loaded_confirmed_us.unwrap();
        let _ = step_world_ms(
            &mut arb_v,
            &mut node_v,
            &mut mcu_io_v,
            &mut mu,
            &mut nv,
            100,
            true,
        )
        .await;
        let rxt = handle_v.now_companion_us();
        for mapped_rf_rx in [conf_b - 1, conf_b] {
            let wait_us = rxt - mapped_rf_rx;
            let created_v = nv - wait_us;
            assert_eq!(
                arb_v
                    .handle_teleop_velocity_at(
                        BblinkVelocityCmd {
                            sysid: 1,
                            created_mono_us: created_v,
                            deadline_mono_us: created_v + 280_000,
                            frame: 8,
                            vx_m_s: 0.5,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        },
                        nv,
                        rxt,
                    )
                    .unwrap()
                    .reason,
                BblinkRejectReason::InvalidFields
            );
            for raw_cmd in [7u8, 8, 9] {
                assert_eq!(
                    arb_v
                        .handle_supervisory_cmd_at(
                            BblinkSupervisoryCmd {
                                sysid: 1,
                                created_mono_us: created_v,
                                deadline_mono_us: created_v + 500_000,
                                raw_cmd,
                                param: 0.0,
                            },
                            nv,
                            rxt,
                        )
                        .unwrap()
                        .reason,
                    BblinkRejectReason::InvalidFields
                );
            }
        }
        let _ = handle_v.shutdown().await;
    }

    // 2. Positive control: `rf_rx_trunk_us == confirmed_us + 1` succeeds!
    let wait_ok = rx_trunk_us - (confirmed_us + 1);
    let created_ok = now_v - wait_ok;
    assert_eq!(
        arbiter.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: created_ok,
                deadline_mono_us: created_ok + 1_500_000,
                raw_cmd: 3, // Hold
                param: 0.0,
            },
            now_v,
            rx_trunk_us,
        ),
        None
    );

    // 3. Reboot relock: pre-reboot `created_mono_us` buffered across reboot -> rejected in boot 2!
    let pre_reboot_v = now_v;
    let mut node2 = VirtualReflexNode::with_physics_and_rc_policy(
        VehicleDomain::Rover,
        RcPolicy::Optional,
        SitlConfig::default(),
    );
    node2.wire_trunk_mut().reseed_session_nonce(0xCAFE_1234);
    let mut mcu_us2 = 0u64;
    for _ in 0..200 {
        let _ = step_world_ms(
            &mut arbiter,
            &mut node2,
            &mut mcu_io,
            &mut mcu_us2,
            &mut now_v,
            5,
            false,
        )
        .await;
        let obs = handle.observe_state();
        if obs
            .boot_loaded_confirmed_us
            .is_some_and(|c| c > rx_trunk_us)
            && obs.health.state == bbnav::LinkHealthState::Healthy
        {
            break;
        }
    }
    let rx_trunk_boot2 = handle.now_companion_us();
    assert_eq!(
        arbiter
            .handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: pre_reboot_v,
                    deadline_mono_us: pre_reboot_v + 1_500_000,
                    raw_cmd: 3,
                    param: 0.0,
                },
                now_v,
                rx_trunk_boot2,
            )
            .unwrap()
            .reason,
        BblinkRejectReason::InvalidFields
    );

    let _ = handle.shutdown().await;
}

// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn blocked_tx_writer_same_mode_guard_aborts_superseded_and_expired_walk_frames() {
    use std::pin::Pin;
    use std::sync::{Arc, Mutex};
    use std::task::{Context, Poll, Waker};
    use tokio::io::AsyncWrite;

    #[derive(Default)]
    struct GateState {
        blocked: bool,
        /// Optional partial-write budget before blocking (tests COBS_ABORT_RESYNC on abort).
        allow_bytes_before_block: usize,
        waker: Option<Waker>,
        tx_bytes: Vec<u8>,
        all_tx_bytes: Vec<u8>,
    }

    #[derive(Clone, Default)]
    struct GatedWriter(Arc<Mutex<GateState>>);

    impl AsyncWrite for GatedWriter {
        fn poll_write(
            self: Pin<&mut Self>,
            cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            let mut st = self.0.lock().unwrap();
            if st.blocked {
                if st.allow_bytes_before_block > 0 && !buf.is_empty() {
                    let take = st.allow_bytes_before_block.min(buf.len());
                    st.allow_bytes_before_block -= take;
                    st.tx_bytes.extend_from_slice(&buf[..take]);
                    st.all_tx_bytes.extend_from_slice(&buf[..take]);
                    return Poll::Ready(Ok(take));
                }
                st.waker = Some(cx.waker().clone());
                return Poll::Pending;
            }
            st.tx_bytes.extend_from_slice(buf);
            st.all_tx_bytes.extend_from_slice(buf);
            Poll::Ready(Ok(buf.len()))
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    #[allow(clippy::too_many_arguments)]
    async fn pump_ms(
        node: &mut VirtualReflexNode,
        arbiter: &mut BblinkTeleopArbiter,
        gated: &GatedWriter,
        mcu_tx: &mut tokio::io::DuplexStream,
        mcu_us: &mut u64,
        now_v: &mut u64,
        out_buf: &mut Vec<u8>,
        jbuf: &mut [u8; MAX_WIRE_FRAME_LEN],
    ) {
        tokio::time::advance(Duration::from_millis(1)).await;
        *mcu_us += 1_000;
        *now_v += 1_000;
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        let chunk: Vec<u8> = std::mem::take(&mut gated.0.lock().unwrap().tx_bytes);
        if !chunk.is_empty() {
            node.feed_companion_bytes(*mcu_us, &chunk);
        }
        node.set_joint_telemetry(healthy_biped_joint_bus_telem(*mcu_us));
        let _ = node.step_1khz(*mcu_us);
        out_buf.clear();
        node.poll_companion_tx(*mcu_us, out_buf);
        if !out_buf.is_empty() {
            let _ = mcu_tx.write_all(out_buf).await;
        }
        let jw = encode_mcu_frame(
            &McuFrame::JointTelemetry(wire_joint_telemetry(*mcu_us)),
            jbuf,
        )
        .unwrap();
        let _ = mcu_tx.write_all(jw).await;
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        if (*mcu_us).is_multiple_of(20_000) {
            let _ = arbiter.step_tick(*now_v);
            for _ in 0..4 {
                tokio::task::yield_now().await;
            }
        }
    }

    async fn setup_walking_biped(
        seed_v: u64,
    ) -> (
        VirtualReflexNode,
        CompanionTrunkHandle,
        GatedWriter,
        tokio::io::DuplexStream,
        BblinkTeleopArbiter,
        u64,
        u64,
        Vec<u8>,
        [u8; MAX_WIRE_FRAME_LEN],
    ) {
        let mut node = VirtualReflexNode::with_physics_and_rc_policy(
            VehicleDomain::Biped,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        let (comp_rx, mut mcu_tx) = tokio::io::duplex(32_768);
        let gated = GatedWriter::default();
        let cfg = TrunkConfig {
            baud_rate: 3_000_000,
            sysid: 1,
            ping_interval_us: 25_000,
            command_interval_us: 20_000,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rx, gated.clone(), cfg).unwrap();
        let runner =
            PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config())
                .unwrap();
        let sup = PolicySupervisor::new(runner, handle.command_handle());
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), Some(sup)).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = seed_v;
        let mut out_buf = Vec::new();
        let mut jbuf = [0u8; MAX_WIRE_FRAME_LEN];
        for _ in 0..650 {
            pump_ms(
                &mut node,
                &mut arbiter,
                &gated,
                &mut mcu_tx,
                &mut mcu_us,
                &mut now_v,
                &mut out_buf,
                &mut jbuf,
            )
            .await;
        }
        assert!(arbiter.handle_link_state([0xBB; 16], 2));
        for raw_cmd in [2u8, 9, 1, 8] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let steps = if raw_cmd == 2 { 220 } else { 60 };
            for _ in 0..steps {
                pump_ms(
                    &mut node,
                    &mut arbiter,
                    &gated,
                    &mut mcu_tx,
                    &mut mcu_us,
                    &mut now_v,
                    &mut out_buf,
                    &mut jbuf,
                )
                .await;
            }
        }
        assert_eq!(
            node.last_legged_output().unwrap().phase,
            LeggedPosturePhase::CompanionActive
        );
        (
            node, handle, gated, mcu_tx, arbiter, mcu_us, now_v, out_buf, jbuf,
        )
    }

    // 1. Round-3 Finding 3a exact history + partial-write COBS_ABORT_RESYNC:
    //    Give nonzero Walk tick 200 ms lifetime (still live!), allow 4 partial bytes then block TX,
    //    issue Stand at +5 ms, Walk at +12 ms, run next policy tick at +20 ms without fresh
    //    velocity, then release TX. EVERY emitted frame must exclude the pre-exit nonzero target,
    //    and the first decoded LeggedJointTargets after unblocking must be zero-twist with clean
    //    COBS resynchronization!
    {
        let (
            mut node,
            handle,
            gated,
            mut mcu_tx,
            mut arbiter,
            mut mcu_us,
            mut now_v,
            mut out_buf,
            mut jbuf,
        ) = setup_walking_biped(97_000_000).await;

        let mut pre_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut delivered_before = 0usize;
        for &b in &gated.0.lock().unwrap().all_tx_bytes {
            if let Some(Ok(CompanionFrame::Command(c))) = pre_dec.push_byte(b)
                && matches!(c.mode, CompanionMode::LeggedJointTargets(_))
            {
                delivered_before += 1;
            }
        }
        let mut oracle = make_policy_runner();
        for _ in 0..delivered_before {
            let _ = oracle
                .step(
                    [1.0, 0.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0],
                    CommandedTwist::ZERO,
                    &wire_joint_telemetry(0),
                )
                .unwrap();
        }
        let stale_nonzero_target = oracle
            .step(
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                CommandedTwist {
                    vx_m_s: 0.9,
                    vy_m_s: 0.0,
                    yaw_rate_rad_s: 0.3,
                },
                &wire_joint_telemetry(0),
            )
            .unwrap()
            .targets;
        // Under R3, the dropped nonzero tick retains its computed prev_action; the next zero-twist
        // policy tick after Walk -> Stand -> Walk must match this exact 8-byte expected output!
        let expected_first_zero_target = oracle
            .step(
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                CommandedTwist::ZERO,
                &wire_joint_telemetry(0),
            )
            .unwrap()
            .targets;
        assert_ne!(
            expected_first_zero_target.pos_le[..8],
            stale_nonzero_target.pos_le[..8],
            "expected post-re-entry zero-twist target must differ from pre-exit nonzero target"
        );

        {
            let mut st = gated.0.lock().unwrap();
            st.all_tx_bytes.clear();
            st.tx_bytes.clear();
            st.blocked = true;
            st.allow_bytes_before_block = 4; // partial write mid-frame before blocking!
        }
        assert_eq!(
            arbiter.handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 200_000, // 200 ms: still live across Stand/Walk!
                    frame: 8,
                    vx_m_s: 0.9,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.3,
                },
                now_v,
            ),
            None
        );
        let _ = arbiter.step_tick(now_v);
        for _ in 0..6 {
            tokio::task::yield_now().await;
        }
        // Confirm partial bytes entered wire before blocking:
        assert_eq!(gated.0.lock().unwrap().all_tx_bytes.len(), 4);

        // +5 ms: Stand (clears staging per R2-A -> wakes & aborts blocked partial frame!).
        tokio::time::advance(Duration::from_millis(5)).await;
        mcu_us += 5_000;
        now_v += 5_000;
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 7, // Stand
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        for _ in 0..6 {
            tokio::task::yield_now().await;
        }

        // +12 ms (+7 ms more): Walk re-entry (clears staging per R2-A).
        tokio::time::advance(Duration::from_millis(7)).await;
        mcu_us += 7_000;
        now_v += 7_000;
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 8, // Walk
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        for _ in 0..6 {
            tokio::task::yield_now().await;
        }

        // +20 ms (+8 ms more): refresh MCU telemetry/joints so policy tick succeeds without fresh velocity.
        tokio::time::advance(Duration::from_millis(8)).await;
        mcu_us += 8_000;
        now_v += 8_000;
        node.set_joint_telemetry(healthy_biped_joint_bus_telem(mcu_us));
        let _ = node.step_1khz(mcu_us);
        out_buf.clear();
        node.poll_companion_tx(mcu_us, &mut out_buf);
        if !out_buf.is_empty() {
            let _ = mcu_tx.write_all(&out_buf).await;
        }
        let jw = encode_mcu_frame(
            &McuFrame::JointTelemetry(wire_joint_telemetry(mcu_us)),
            &mut jbuf,
        )
        .unwrap();
        let _ = mcu_tx.write_all(jw).await;
        for _ in 0..6 {
            tokio::task::yield_now().await;
        }
        let _ = arbiter.step_tick(now_v);
        for _ in 0..6 {
            tokio::task::yield_now().await;
        }

        // Release TX and pump frames into VirtualReflexNode.
        {
            let mut st = gated.0.lock().unwrap();
            st.blocked = false;
            if let Some(w) = st.waker.take() {
                w.wake();
            }
        }
        for _ in 0..30 {
            pump_ms(
                &mut node,
                &mut arbiter,
                &gated,
                &mut mcu_tx,
                &mut mcu_us,
                &mut now_v,
                &mut out_buf,
                &mut jbuf,
            )
            .await;
        }

        let all_after = gated.0.lock().unwrap().all_tx_bytes.clone();
        // Verify partial-write abort emitted COBS_ABORT_RESYNC (>= MAX_COBS_BODY_LEN nonzero bytes
        // followed by 0x00) immediately after the 4 partial bytes!
        let resync_run = all_after[4..].iter().take_while(|&&b| b != 0).count();
        assert!(
            resync_run >= MAX_COBS_BODY_LEN,
            "aborted 4-byte partial write must emit COBS_ABORT_RESYNC before next frame (got run {resync_run})"
        );
        let mut dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut emitted = Vec::new();
        for &b in &all_after {
            if let Some(Ok(CompanionFrame::Command(c))) = dec.push_byte(b)
                && let CompanionMode::LeggedJointTargets(t) = c.mode
            {
                emitted.push(t);
            }
        }
        assert!(
            !emitted.is_empty(),
            "fresh post-re-entry zero-twist target must decode cleanly after COBS_ABORT_RESYNC"
        );
        assert_eq!(
            emitted[0].pos_le[..8],
            expected_first_zero_target.pos_le[..8],
            "first decoded target after Walk -> Stand -> Walk must match exact expected R3 zero-twist output across all 4 i16 positions (8 bytes)"
        );
        for (i, t) in emitted.iter().enumerate() {
            assert_ne!(
                t.pos_le[..8],
                stale_nonzero_target.pos_le[..8],
                "emitted frame #{i} after Walk -> Stand -> Walk must NEVER match pre-exit nonzero target!"
            );
        }
        let _ = handle.shutdown().await;
    }

    // 2. Blocked live 200 ms Walk target aborted immediately on Biped LinkState::Unavailable,
    //    CrouchSafe, Disarm, and IPC disconnect!
    for event in ["biped_link_loss", "crouch_safe", "disarm", "disconnect"] {
        let (
            mut node,
            handle,
            gated,
            mut mcu_tx,
            mut arbiter,
            mut mcu_us,
            mut now_v,
            mut out_buf,
            mut jbuf,
        ) = setup_walking_biped(98_000_000).await;

        let mut pre_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut delivered_before = 0usize;
        for &b in &gated.0.lock().unwrap().all_tx_bytes {
            if let Some(Ok(CompanionFrame::Command(c))) = pre_dec.push_byte(b)
                && matches!(c.mode, CompanionMode::LeggedJointTargets(_))
            {
                delivered_before += 1;
            }
        }
        let mut oracle = make_policy_runner();
        for _ in 0..delivered_before {
            let _ = oracle
                .step(
                    [1.0, 0.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0],
                    CommandedTwist::ZERO,
                    &wire_joint_telemetry(0),
                )
                .unwrap();
        }
        let stale_nonzero = oracle
            .step(
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                CommandedTwist {
                    vx_m_s: 0.9,
                    vy_m_s: 0.0,
                    yaw_rate_rad_s: 0.3,
                },
                &wire_joint_telemetry(0),
            )
            .unwrap()
            .targets;

        {
            let mut st = gated.0.lock().unwrap();
            st.all_tx_bytes.clear();
            st.tx_bytes.clear();
            st.blocked = true;
            st.allow_bytes_before_block = 0;
        }
        assert_eq!(
            arbiter.handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 200_000,
                    frame: 8,
                    vx_m_s: 0.9,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.3,
                },
                now_v,
            ),
            None
        );
        let _ = arbiter.step_tick(now_v);
        for _ in 0..6 {
            tokio::task::yield_now().await;
        }

        match event {
            "biped_link_loss" => assert!(arbiter.handle_link_state([0xBB; 16], 0xFF)),
            "crouch_safe" => assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd: 9,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            ),
            "disarm" => assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd: 2,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            ),
            "disconnect" => arbiter.on_disconnect_or_reboot(),
            _ => unreachable!(),
        }
        for _ in 0..6 {
            tokio::task::yield_now().await;
        }
        {
            let mut st = gated.0.lock().unwrap();
            st.blocked = false;
            if let Some(w) = st.waker.take() {
                w.wake();
            }
        }
        for _ in 0..40 {
            pump_ms(
                &mut node,
                &mut arbiter,
                &gated,
                &mut mcu_tx,
                &mut mcu_us,
                &mut now_v,
                &mut out_buf,
                &mut jbuf,
            )
            .await;
        }

        let mut dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        for &b in &gated.0.lock().unwrap().all_tx_bytes {
            if let Some(Ok(CompanionFrame::Command(c))) = dec.push_byte(b)
                && let CompanionMode::LeggedJointTargets(t) = c.mode
            {
                assert_ne!(
                    t.pos_le[..8],
                    stale_nonzero.pos_le[..8],
                    "event {event} must abort blocked live nonzero Walk target before wire TX"
                );
            }
        }
        if event == "crouch_safe" || event == "disarm" {
            assert!(
                matches!(
                    node.last_legged_output().unwrap().phase,
                    LeggedPosturePhase::Crouching { lock_until_disarm, .. }
                        if lock_until_disarm == (event == "disarm")
                ),
                "event {event} must enter Crouching after aborting blocked Walk target"
            );
        }
        let _ = handle.shutdown().await;
    }

    // 3. R2-A arm-preserving clear (Stand does NOT cancel a pending Arm) AND same-mode refresh
    //    does NOT abort a blocked write AND R3 deadline abort drops an expired 1 ms Walk target.
    {
        let mut node = VirtualReflexNode::with_physics_and_rc_policy(
            VehicleDomain::Biped,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        let (comp_rx, mut mcu_tx) = tokio::io::duplex(32_768);
        let gated = GatedWriter::default();
        let cfg = TrunkConfig {
            baud_rate: 3_000_000,
            sysid: 1,
            ping_interval_us: 25_000,
            command_interval_us: 20_000,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rx, gated.clone(), cfg).unwrap();
        let runner =
            PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config())
                .unwrap();
        let sup = PolicySupervisor::new(runner, handle.command_handle());
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), Some(sup)).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 99_000_000u64;
        let mut out_buf = Vec::new();
        let mut jbuf = [0u8; MAX_WIRE_FRAME_LEN];
        for _ in 0..650 {
            pump_ms(
                &mut node,
                &mut arbiter,
                &gated,
                &mut mcu_tx,
                &mut mcu_us,
                &mut now_v,
                &mut out_buf,
                &mut jbuf,
            )
            .await;
        }
        assert!(arbiter.handle_link_state([0xBB; 16], 2));
        for raw_cmd in [2u8, 9] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let steps = if raw_cmd == 2 { 220 } else { 60 };
            for _ in 0..steps {
                pump_ms(
                    &mut node,
                    &mut arbiter,
                    &gated,
                    &mut mcu_tx,
                    &mut mcu_us,
                    &mut now_v,
                    &mut out_buf,
                    &mut jbuf,
                )
                .await;
            }
        }
        // Submit Arm, then immediately send Stand (which calls clear_staged_command_preserving_arm):
        // Arm MUST still be delivered and arm the Biped!
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 1, // Arm
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 7, // Stand -> clear_staged_command_preserving_arm
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        for _ in 0..60 {
            pump_ms(
                &mut node,
                &mut arbiter,
                &gated,
                &mut mcu_tx,
                &mut mcu_us,
                &mut now_v,
                &mut out_buf,
                &mut jbuf,
            )
            .await;
        }
        assert!(
            node.mux_mut().is_armed(),
            "Stand's R2-A staging clear must NOT cancel a pending Arm"
        );

        // Same-mode refresh AND LinkState::Unavailable while Biped is in CrouchSafe must NOT
        // clear or abort the in-flight BellyFlopPerch frame!
        gated.0.lock().unwrap().all_tx_bytes.clear();
        gated.0.lock().unwrap().blocked = true;
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 9, // CrouchSafe -> BellyFlopPerch
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        // Same-mode refresh via step_tick while blocked must NOT abort the in-flight frame:
        let _ = arbiter.step_tick(now_v);
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        // LinkState::Unavailable while in CrouchSafe (after step_tick!) must NOT clear staging!
        assert!(arbiter.handle_link_state([0xBB; 16], 0xFF));
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        {
            let mut st = gated.0.lock().unwrap();
            st.blocked = false;
            if let Some(w) = st.waker.take() {
                w.wake();
            }
        }
        // Pump ONLY trunk <-> node (no step_tick) for 10 ms so if LinkState::Unavailable had
        // cleared staging, BellyFlopPerch would have been aborted and never reached the node!
        for _ in 0..10 {
            tokio::time::advance(Duration::from_millis(1)).await;
            mcu_us += 1_000;
            now_v += 1_000;
            for _ in 0..4 {
                tokio::task::yield_now().await;
            }
            let chunk: Vec<u8> = std::mem::take(&mut gated.0.lock().unwrap().tx_bytes);
            if !chunk.is_empty() {
                node.feed_companion_bytes(mcu_us, &chunk);
            }
            node.set_joint_telemetry(healthy_biped_joint_bus_telem(mcu_us));
            let _ = node.step_1khz(mcu_us);
            out_buf.clear();
            node.poll_companion_tx(mcu_us, &mut out_buf);
            if !out_buf.is_empty() {
                let _ = mcu_tx.write_all(&out_buf).await;
            }
        }
        assert!(matches!(
            node.last_legged_output().unwrap().phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: false,
                ..
            }
        ));
        assert!(arbiter.handle_link_state([0xBB; 16], 2));

        // R3: 1 ms expired Walk target blocked in TX aborts on deadline without reaching wire.
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 8, // Walk
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        for _ in 0..60 {
            pump_ms(
                &mut node,
                &mut arbiter,
                &gated,
                &mut mcu_tx,
                &mut mcu_us,
                &mut now_v,
                &mut out_buf,
                &mut jbuf,
            )
            .await;
        }
        let mut pre_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut post_crouch_targets = Vec::new();
        for &b in &gated.0.lock().unwrap().all_tx_bytes {
            if let Some(Ok(CompanionFrame::Command(c))) = pre_dec.push_byte(b)
                && let CompanionMode::LeggedJointTargets(t) = c.mode
            {
                post_crouch_targets.push(t);
            }
        }
        assert!(
            !post_crouch_targets.is_empty(),
            "Walk after CrouchSafe must emit LeggedJointTargets"
        );
        let mut exp_oracle = make_policy_runner();
        let fresh_step0 = exp_oracle
            .step(
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                CommandedTwist::ZERO,
                &wire_joint_telemetry(0),
            )
            .unwrap();
        assert_eq!(
            post_crouch_targets[0].pos_le[..8],
            fresh_step0.targets.pos_le[..8],
            "first Walk tick after CrouchSafe must match freshly reset PolicyRunner history"
        );
        for _ in 1..post_crouch_targets.len() {
            let _ = exp_oracle
                .step(
                    [1.0, 0.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0],
                    CommandedTwist::ZERO,
                    &wire_joint_telemetry(0),
                )
                .unwrap();
        }
        let expired_nonzero = exp_oracle
            .step(
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                CommandedTwist {
                    vx_m_s: 0.9,
                    vy_m_s: 0.0,
                    yaw_rate_rad_s: 0.3,
                },
                &wire_joint_telemetry(0),
            )
            .unwrap()
            .targets;

        gated.0.lock().unwrap().all_tx_bytes.clear();
        gated.0.lock().unwrap().blocked = true;
        assert_eq!(
            arbiter.handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 1_000, // 1 ms
                    frame: 8,
                    vx_m_s: 0.9,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.3,
                },
                now_v,
            ),
            None
        );
        let _ = arbiter.step_tick(now_v);
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        for _ in 0..5 {
            tokio::time::advance(Duration::from_millis(1)).await;
            mcu_us += 1_000;
            now_v += 1_000;
            for _ in 0..3 {
                tokio::task::yield_now().await;
            }
        }
        {
            let mut st = gated.0.lock().unwrap();
            st.blocked = false;
            if let Some(w) = st.waker.take() {
                w.wake();
            }
        }
        for _ in 0..25 {
            pump_ms(
                &mut node,
                &mut arbiter,
                &gated,
                &mut mcu_tx,
                &mut mcu_us,
                &mut now_v,
                &mut out_buf,
                &mut jbuf,
            )
            .await;
        }
        let mut dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut emitted = Vec::new();
        for &b in &gated.0.lock().unwrap().all_tx_bytes {
            if let Some(Ok(CompanionFrame::Command(c))) = dec.push_byte(b)
                && let CompanionMode::LeggedJointTargets(t) = c.mode
            {
                emitted.push(t);
            }
        }
        assert!(
            !emitted.is_empty(),
            "post-expiry zero-twist target must emit once writer unblocks"
        );
        for (i, t) in emitted.iter().enumerate() {
            assert_ne!(
                t.pos_le[..8],
                expired_nonzero.pos_le[..8],
                "emitted frame #{i} must NEVER contain the 1 ms expired nonzero target"
            );
        }
        let _ = handle.shutdown().await;
    }
}

// spec: wire-link / Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn uds_buffered_pre_loaded_supervisory_command_rejected_after_loaded_confirmation() {
    use ed25519_dalek::{Signer, SigningKey};
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::UnixListener;

    let dir = std::env::temp_dir().join(format!("bbnav-uds-preloaded-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let sock = dir.join("veh.sock");
    let cli_key_path = dir.join("cli.key");
    let cli_seed = [0x65u8; 32];
    let srv_seed = [0x66u8; 32];
    let srv_key = SigningKey::from_bytes(&srv_seed);
    std::fs::write(&cli_key_path, cli_seed).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&cli_key_path, std::fs::Permissions::from_mode(0o600)).unwrap();
    }

    let listener = UnixListener::bind(&sock).unwrap();
    let srv_pub = srv_key.verifying_key().to_bytes();
    let mut srv_pub_hex = String::with_capacity(64);
    for b in srv_pub {
        use std::fmt::Write as _;
        let _ = write!(&mut srv_pub_hex, "{b:02x}");
    }

    // Stamp vehicle RF receipt (`created_mono_us`) BEFORE Loaded confirmation happens!
    let pre_loaded_v_us = bbnav::host_monotonic_us();
    let (loaded_tx, loaded_rx) = tokio::sync::oneshot::channel::<()>();

    let server_task = tokio::spawn(async move {
        let (mut s, _) = listener.accept().await.unwrap();
        let mut hello = [0u8; 70];
        s.read_exact(&mut hello).await.unwrap();
        let cli_pub: [u8; 32] = hello[6..38].try_into().unwrap();
        let cli_nonce: [u8; 32] = hello[38..70].try_into().unwrap();
        let srv_nonce = [0x88u8; 32];
        let mut msg = Vec::from(&b"bblink-ipc-v1-srv"[..]);
        msg.extend_from_slice(&cli_nonce);
        msg.extend_from_slice(&srv_nonce);
        msg.extend_from_slice(&cli_pub);
        let sig = srv_key.sign(&msg).to_bytes();
        let mut ch = vec![1, 0xFF, 0x02, 0x00, 128, 0];
        ch.extend_from_slice(&srv_pub);
        ch.extend_from_slice(&srv_nonce);
        ch.extend_from_slice(&sig);
        s.write_all(&ch).await.unwrap();
        let mut auth = [0u8; 70];
        s.read_exact(&mut auth).await.unwrap();
        s.write_all(&[1, 0xFF, 0x04, 0x00, 0, 0]).await.unwrap();
        // Send LinkState MeshHighRate (17 B).
        let mut ls = vec![1, 0xFF, 0x05, 0x00, 17, 0];
        ls.extend_from_slice(&[0xAA; 16]);
        ls.push(2);
        s.write_all(&ls).await.unwrap();

        // Wait until MCU confirms ParamLoadStatus::Loaded, THEN deliver the frame that was
        // buffered from pre_loaded_v_us (still live with 1.5 s TTL!).
        let _ = loaded_rx.await;
        let mut cmd = vec![1, 0x00, 0x03, 0x00, 22, 0];
        cmd.push(1); // sysid
        cmd.extend_from_slice(&pre_loaded_v_us.to_le_bytes());
        cmd.extend_from_slice(&(pre_loaded_v_us + 1_500_000).to_le_bytes());
        cmd.push(3); // Hold
        cmd.extend_from_slice(&0.0f32.to_le_bytes());
        s.write_all(&cmd).await.unwrap();
        s.flush().await.unwrap();

        // Read frames until we observe CmdReject(InvalidFields) for the buffered pre-Loaded Hold!
        let deadline = std::time::Instant::now() + Duration::from_secs(2);
        let mut saw_reject = false;
        while std::time::Instant::now() < deadline {
            let mut hdr = [0u8; 6];
            if tokio::time::timeout(Duration::from_millis(200), s.read_exact(&mut hdr))
                .await
                .is_ok_and(|r| r.is_ok())
            {
                let len = u16::from_le_bytes([hdr[4], hdr[5]]) as usize;
                let mut body = vec![0u8; len];
                s.read_exact(&mut body).await.unwrap();
                if hdr[1] == 0xFF
                    && hdr[2] == 0x06
                    && body == [1, 0x03, 3, BblinkRejectReason::InvalidFields as u8]
                {
                    saw_reject = true;
                    break;
                }
            }
        }
        assert!(
            saw_reject,
            "UDS-buffered pre-Loaded Hold must return CmdReject(InvalidFields) after Loaded confirmation"
        );
    });

    let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
    let cfg = TrunkConfig {
        sysid: 1,
        bblink_ipc: Some(sock.clone()),
        bblink_client_key: Some(cli_key_path),
        bblink_server_pubkey: Some(srv_pub_hex),
        ..TrunkConfig::default()
    };
    let task = bbnav::start_trunk_bblink_ipc(&cfg, &handle).await.unwrap();

    // Sleep 40 ms so pre_loaded_v_us is strictly BEFORE Loaded confirmation, then pump MCU
    // until trunk reports Healthy + Loaded confirmation!
    tokio::time::sleep(Duration::from_millis(40)).await;
    let mut mcu_us = 0u64;
    let mut rx_buf = [0u8; 4096];
    let mut out_buf = Vec::new();
    let start_wall = std::time::Instant::now();
    while start_wall.elapsed() < Duration::from_secs(2) {
        tokio::time::sleep(Duration::from_millis(2)).await;
        mcu_us += 2_000;
        while let Ok(Ok(k)) =
            tokio::time::timeout(Duration::from_millis(0), mcu_io.read(&mut rx_buf)).await
        {
            if k == 0 {
                break;
            }
            node.feed_companion_bytes(mcu_us, &rx_buf[..k]);
        }
        let _ = node.step_1khz(mcu_us);
        out_buf.clear();
        node.poll_companion_tx(mcu_us, &mut out_buf);
        if !out_buf.is_empty() {
            let _ = mcu_io.write_all(&out_buf).await;
        }
        let obs = handle.observe_state();
        if obs.boot_loaded_confirmed_us.is_some()
            && obs.health.state == bbnav::LinkHealthState::Healthy
        {
            break;
        }
    }
    assert!(handle.observe_state().boot_loaded_confirmed_us.is_some());
    let _ = loaded_tx.send(());

    server_task.await.unwrap();
    task.stop().await;
    let _ = handle.shutdown().await;
    let _ = std::fs::remove_dir_all(&dir);
}

// spec: bblink-ipc / Single-slot stop cancellation and observable CmdReject refusal
// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(start_paused = true)]
async fn disarm_release_fence_rejects_pre_release_queued_commands_across_both_domains_and_queues() {
    // === A. Rover: both queues (128-entry channel delay + pre-UDS read delay), tick releasing
    //        hold before dequeue, LinkState release path, exact release tie, repeat Disarm,
    //        fresh positive control, and MCU reboot reset ===
    {
        let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Rover);
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), None).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 110_000_000u64;

        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            false,
        )
        .await;
        assert!(arbiter.handle_link_state([0xAA; 16], 2));
        for raw_cmd in [2u8, 3, 1] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                if raw_cmd == 2 { 220 } else { 60 },
                false,
            )
            .await;
        }
        assert!(node.mux_mut().is_armed());

        // Accept Disarm at t=0; capture pre-release timestamps at +180 ms (Hold), +190 ms (Arm),
        // and +195 ms (Velocity) while the hold is active.
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 2, // Disarm
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        assert!(arbiter.is_disarm_held());

        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            180,
            false,
        )
        .await;
        let hold_v_us = now_v;
        let hold_trunk_us = handle.now_companion_us();

        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            10,
            false,
        )
        .await;
        let arm_v_us = now_v;
        let arm_trunk_us = handle.now_companion_us();

        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            5,
            false,
        )
        .await;
        let vel_v_us = now_v;
        let vel_trunk_us = handle.now_companion_us();
        assert!(arbiter.is_disarm_held());

        // Advance to +225 ms so a qualifying disarmed McuTelemetry arrives and arbiter.step_tick()
        // releases disarm_hold BEFORE the delayed commands are dequeued!
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            30,
            false,
        )
        .await;
        assert!(
            !arbiter.is_disarm_held(),
            "tick must have released disarm_hold before dequeue"
        );
        assert!(!node.mux_mut().is_armed());
        let after_release_trunk_us = handle.now_companion_us();

        // Queue 1 (128-entry channel delay after UDS read): Hold (+180 ms), Arm (+190 ms), and
        // Velocity (+195 ms) dequeued at +225 ms after tick release -> ALL refused PendingStop!
        assert_eq!(
            arbiter
                .handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: hold_v_us,
                        deadline_mono_us: hold_v_us + 500_000,
                        raw_cmd: 3, // Hold
                        param: 0.0,
                    },
                    hold_v_us,
                    hold_trunk_us,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::PendingStop
        );
        assert_eq!(
            arbiter
                .handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: arm_v_us,
                        deadline_mono_us: arm_v_us + 500_000,
                        raw_cmd: 1, // Arm
                        param: 0.0,
                    },
                    arm_v_us,
                    arm_trunk_us,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::PendingStop
        );
        assert_eq!(
            arbiter
                .handle_teleop_velocity_at(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: vel_v_us,
                        deadline_mono_us: vel_v_us + 250_000,
                        frame: 1,
                        vx_m_s: 1.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    vel_v_us,
                    vel_trunk_us,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::PendingStop
        );

        // Queue 2 (delay BEFORE UDS read: rx_trunk_us == +225 ms > release_us, while
        // created_mono_us == +180/+190/+195 ms -> mapped rf_rx_trunk_us <= release_us!):
        assert_eq!(
            arbiter
                .handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: hold_v_us,
                        deadline_mono_us: hold_v_us + 500_000,
                        raw_cmd: 3, // Hold
                        param: 0.0,
                    },
                    now_v,
                    after_release_trunk_us,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::PendingStop
        );
        assert_eq!(
            arbiter
                .handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: arm_v_us,
                        deadline_mono_us: arm_v_us + 500_000,
                        raw_cmd: 1, // Arm
                        param: 0.0,
                    },
                    now_v,
                    after_release_trunk_us,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::PendingStop
        );
        assert_eq!(
            arbiter
                .handle_teleop_velocity_at(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: vel_v_us,
                        deadline_mono_us: vel_v_us + 250_000,
                        frame: 1,
                        vx_m_s: 1.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    now_v,
                    after_release_trunk_us,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::PendingStop
        );

        // Pump 60 ms: ZERO ArmRequest frames on wire and Rover mux stays disarmed!
        let (frames, _) = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            60,
            false,
        )
        .await;
        assert!(
            !frames
                .iter()
                .any(|f| matches!(f, CompanionFrame::ArmRequest(_))),
            "delayed pre-release Hold+Arm pair must emit ZERO ArmRequest frames"
        );
        assert!(
            !node.mux_mut().is_armed(),
            "Rover mux must stay disarmed after delayed pre-release Hold+Arm pair"
        );

        // Repeat Disarm with pre-release timestamp is STILL accepted (preserving repeat Disarm),
        // and LinkState::Unavailable release path also records the release fence!
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: hold_v_us,
                    deadline_mono_us: hold_v_us + 500_000,
                    raw_cmd: 2, // Repeat Disarm
                    param: 0.0,
                },
                now_v,
                handle.now_companion_us(),
            ),
            None
        );
        assert!(arbiter.is_disarm_held());
        let pre_link_release_v = now_v;
        let pre_link_release_trunk = handle.now_companion_us();
        // Step trunk + node ONLY (no arbiter.step_tick) for 220 ms so telemetry qualifies, then
        // let handle_link_state(Unavailable) release the hold and record its exact release_us!
        for _ in 0..220 {
            let _ = pump_node_tick(&mut node, &mut mcu_io, mcu_us, false).await;
            tokio::task::yield_now().await;
            tokio::time::advance(Duration::from_millis(1)).await;
            tokio::task::yield_now().await;
            mcu_us += 1_000;
            now_v += 1_000;
        }
        let release_telem_rx_us = handle.observe_state().telemetry.unwrap().1;
        assert!(arbiter.handle_link_state([0xAA; 16], 0xFF));
        assert!(
            !arbiter.is_disarm_held(),
            "LinkState::Unavailable must release qualifying Disarm hold and record fence"
        );
        assert!(arbiter.handle_link_state([0xAA; 16], 2));
        // Pre-release Hold AND exact release-timestamp tie MUST both be refused PendingStop!
        assert_eq!(
            arbiter
                .handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: pre_link_release_v,
                        deadline_mono_us: pre_link_release_v + 500_000,
                        raw_cmd: 3,
                        param: 0.0,
                    },
                    pre_link_release_v,
                    pre_link_release_trunk,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::PendingStop
        );
        let tie_delta = handle
            .now_companion_us()
            .saturating_sub(release_telem_rx_us);
        let tie_v = now_v.saturating_sub(tie_delta);
        assert_eq!(
            arbiter
                .handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: tie_v,
                        deadline_mono_us: tie_v + 500_000,
                        raw_cmd: 3,
                        param: 0.0,
                    },
                    tie_v,
                    release_telem_rx_us,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::PendingStop,
            "exact tie at qualifying telemetry receipt timestamp must fail closed with PendingStop"
        );

        // Fresh positive control strictly after release_us: Hold -> Arm -> Velocity all succeed!
        for raw_cmd in [3u8, 1] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                60,
                false,
            )
            .await;
        }
        assert!(
            node.mux_mut().is_armed(),
            "fresh Hold+Arm strictly after release must arm Rover"
        );
        assert_eq!(
            arbiter.handle_teleop_velocity(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 250_000,
                    frame: 1,
                    vx_m_s: 1.2,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                now_v,
            ),
            None
        );

        // Reboot clears disarm_release_fence_trunk_us cleanly; after relocking on boot 2,
        // pre-reboot Hold is refused (InvalidFields) and fresh boot-2 Hold is accepted.
        let boot1_epoch = handle.observe_state().boot_session_epoch;
        let pre_reboot_v = now_v;
        let pre_reboot_trunk = handle.now_companion_us();

        // Reboot onto a freshly booted (disarmed) Rover MCU; its boot-2 Hello advances
        // boot_session_epoch cleanly and clears disarm_release_fence_trunk_us on relock.
        node = VirtualReflexNode::with_physics_and_rc_policy(
            VehicleDomain::Rover,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        mcu_us = 1_000;
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            false,
        )
        .await;
        assert!(!arbiter.is_disarm_held());
        let boot2_obs = handle.observe_state();
        assert_eq!(
            boot2_obs.boot_session_epoch,
            boot1_epoch + 1,
            "reboot must advance boot_session_epoch cleanly to boot 2"
        );
        assert_eq!(boot2_obs.health.state, bbnav::LinkHealthState::Healthy);
        assert!(boot2_obs.health.clock_locked);
        let boot2_confirmed_us = boot2_obs
            .boot_loaded_confirmed_us
            .expect("boot 2 Loaded must be confirmed after relock");
        assert!(boot2_confirmed_us > pre_reboot_trunk);
        assert!(!node.mux_mut().is_armed());

        // Pre-reboot Hold (still within 2 s supervisory TTL) MUST be refused on boot 2 via both
        // delayed-channel and pre-UDS-delay receipt paths (boot confirmation fence -> InvalidFields).
        assert_eq!(
            arbiter
                .handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: pre_reboot_v,
                        deadline_mono_us: pre_reboot_v + 2_000_000,
                        raw_cmd: 3, // Hold
                        param: 0.0,
                    },
                    pre_reboot_v,
                    pre_reboot_trunk,
                )
                .unwrap()
                .reason,
            BblinkRejectReason::InvalidFields,
            "pre-reboot Hold with boot-1 receipt timestamp must be refused on boot 2"
        );
        assert_eq!(
            arbiter
                .handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: pre_reboot_v,
                        deadline_mono_us: pre_reboot_v + 2_000_000,
                        raw_cmd: 3, // Hold
                        param: 0.0,
                    },
                    now_v,
                    handle.now_companion_us(),
                )
                .unwrap()
                .reason,
            BblinkRejectReason::InvalidFields,
            "pre-reboot Hold delayed before UDS read must be refused on boot 2"
        );

        // Fresh boot-2 Hold strictly after boot-2 Loaded confirmation MUST be accepted and wire-emitted.
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 3, // Hold
                    param: 0.0,
                },
                now_v,
            ),
            None,
            "fresh boot-2 Hold must be accepted after reboot relock"
        );
        let (boot2_frames, _) = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            60,
            false,
        )
        .await;
        assert!(
            boot2_frames.iter().any(|f| matches!(
                f,
                CompanionFrame::Command(c) if c.mode == CompanionMode::HoldPosition
            )),
            "fresh boot-2 Hold must emit CompanionMode::HoldPosition on wire"
        );
        let _ = handle.shutdown().await;
    }

    // === B. Biped: both queues (128-entry channel delay + pre-UDS read delay) after tick
    //        releases hold across Hold, CrouchSafe, Arm, Stand, Walk, and Velocity, asserting
    //        zero ArmRequest + disarmed mux, plus repeat Disarm and fresh positive control ===
    {
        let (mut node, handle, mut mcu_io) = spawn_node_trunk(VehicleDomain::Biped);
        let runner =
            PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config())
                .unwrap();
        let sup = PolicySupervisor::new(runner, handle.command_handle());
        let mut arbiter = BblinkTeleopArbiter::new(1, handle.command_handle(), Some(sup)).unwrap();
        let mut mcu_us = 0u64;
        let mut now_v = 111_000_000u64;

        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            650,
            true,
        )
        .await;
        assert!(arbiter.handle_link_state([0xBB; 16], 2));
        for raw_cmd in [2u8, 9, 1, 8] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                if raw_cmd == 2 { 220 } else { 60 },
                true,
            )
            .await;
        }
        assert_eq!(
            node.last_legged_output().unwrap().phase,
            LeggedPosturePhase::CompanionActive
        );

        // Disarm while walking -> 700 ms crouch before mux disarms; capture pre-release stamps
        // at +600 ms (still armed & crouching, so hold is active and 500 ms TTL stays live at +780 ms!).
        assert_eq!(
            arbiter.handle_supervisory_cmd(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: now_v,
                    deadline_mono_us: now_v + 500_000,
                    raw_cmd: 2, // Disarm
                    param: 0.0,
                },
                now_v,
            ),
            None
        );
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            600,
            true,
        )
        .await;
        assert!(arbiter.is_disarm_held());
        let pre_v_us = now_v;
        let pre_trunk_us = handle.now_companion_us();

        // Advance another 180 ms (total 780 ms): crouch finishes, mux disarms, tick releases hold!
        let _ = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            180,
            true,
        )
        .await;
        assert!(!node.mux_mut().is_armed());
        assert!(!arbiter.is_disarm_held());
        let after_trunk_us = handle.now_companion_us();

        // Both Queue 1 (128-entry channel delay) AND Queue 2 (pre-UDS read delay) refuse
        // Hold (3), CrouchSafe (9), Arm (1), Stand (7), Walk (8), and Velocity with PendingStop!
        for (label, rx_v, rx_t) in [
            ("queue_128", pre_v_us, pre_trunk_us),
            ("uds_delay", now_v, after_trunk_us),
        ] {
            for raw_cmd in [3u8, 9, 1, 7, 8] {
                assert_eq!(
                    arbiter
                        .handle_supervisory_cmd_at(
                            BblinkSupervisoryCmd {
                                sysid: 1,
                                created_mono_us: pre_v_us,
                                deadline_mono_us: pre_v_us + 500_000,
                                raw_cmd,
                                param: 0.0,
                            },
                            rx_v,
                            rx_t,
                        )
                        .unwrap()
                        .reason,
                    BblinkRejectReason::PendingStop,
                    "Biped {label} pre-release cmd={raw_cmd} must be refused PendingStop"
                );
            }
            assert_eq!(
                arbiter
                    .handle_teleop_velocity_at(
                        BblinkVelocityCmd {
                            sysid: 1,
                            created_mono_us: pre_v_us,
                            deadline_mono_us: pre_v_us + 250_000,
                            frame: 8,
                            vx_m_s: 0.8,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        },
                        rx_v,
                        rx_t,
                    )
                    .unwrap()
                    .reason,
                BblinkRejectReason::PendingStop,
                "Biped {label} pre-release Velocity must be refused PendingStop"
            );
        }

        let (frames, _) = step_world_ms(
            &mut arbiter,
            &mut node,
            &mut mcu_io,
            &mut mcu_us,
            &mut now_v,
            60,
            true,
        )
        .await;
        assert!(
            !frames
                .iter()
                .any(|f| matches!(f, CompanionFrame::ArmRequest(_))),
            "delayed pre-release Biped CrouchSafe+Arm must emit ZERO ArmRequest frames"
        );
        assert!(!node.mux_mut().is_armed());

        // Fresh positive control strictly after release: CrouchSafe -> Arm -> Stand -> Walk!
        for raw_cmd in [9u8, 1, 7, 8] {
            assert_eq!(
                arbiter.handle_supervisory_cmd(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: now_v,
                        deadline_mono_us: now_v + 500_000,
                        raw_cmd,
                        param: 0.0,
                    },
                    now_v,
                ),
                None
            );
            let _ = step_world_ms(
                &mut arbiter,
                &mut node,
                &mut mcu_io,
                &mut mcu_us,
                &mut now_v,
                60,
                true,
            )
            .await;
        }
        assert!(
            node.mux_mut().is_armed(),
            "fresh post-release CrouchSafe+Arm must arm Biped"
        );
        let _ = handle.shutdown().await;
    }
}

// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn purge_guarded_writer_holds_watch_guard_across_poll_write_and_resyncs_between_polls() {
    use std::pin::Pin;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Condvar, Mutex};
    use std::task::{Context, Poll, Waker};
    use tokio::io::AsyncWrite;

    const CONDVAR_WAIT_TIMEOUT: Duration = Duration::from_secs(5);

    fn decode_single_companion_frame(buf: &[u8]) -> Option<CompanionFrame> {
        let mut dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut decoded = None;
        for (idx, &b) in buf.iter().enumerate() {
            if let Some(res) = dec.push_byte(b) {
                if idx + 1 != buf.len() {
                    return None;
                }
                decoded = res.ok();
            }
        }
        decoded
    }

    #[derive(Default)]
    struct SyncGateInner {
        /// When set, the partial-write gate intercepts ONLY a complete wire frame decoding to
        /// `CompanionFrame::Command` with this exact `CompanionMode`. Non-matching frames (such as
        /// interleaved `Ping`s or `COBS_ABORT_RESYNC`) pass straight through unblocked.
        intercept_mode: Option<CompanionMode>,
        /// When > 0, `poll_write` accepts at most this many bytes of the matched target frame
        /// before parking its remainder in `Poll::Pending`.
        partial_budget: usize,
        /// True once the matched target frame's prefix was accepted and its remainder is parked
        /// or paused inside the final synchronous inner `poll_write`.
        intercepted_active: bool,
        /// Full wire bytes of the frame that triggered the gate so tests can decode and verify
        /// the intercepted frame is the intended target command.
        intercepted_frame_wire: Vec<u8>,
        /// Byte offset inside `all_tx_bytes` where the intercepted prefix starts.
        intercept_offset: Option<usize>,
        /// Count of `CompanionFrame::Ping` frames that bypassed the armed gate while waiting for
        /// the target command frame.
        passed_pings_while_armed: usize,
        /// When true and `intercepted_active` (with `partial_budget == 0`), `poll_write` returns
        /// `Poll::Pending` and saves `waker`.
        block_poll: bool,
        /// When true and `intercepted_active`, the next non-blocked `poll_write` (the remainder of
        /// the intercepted command frame) signals `entered_final_poll` and waits (bounded by
        /// `CONDVAR_WAIT_TIMEOUT`) until `release_final_poll` becomes true BEFORE accepting bytes.
        pause_inside_poll: bool,
        entered_final_poll: bool,
        release_final_poll: bool,
        writer_wait_timed_out: bool,
        waker: Option<Waker>,
        tx_bytes: Vec<u8>,
        all_tx_bytes: Vec<u8>,
    }

    #[derive(Clone, Default)]
    struct SyncGateWriter(Arc<(Mutex<SyncGateInner>, Condvar)>);

    impl SyncGateWriter {
        fn arm_for_mode(&self, mode: CompanionMode, partial_budget: usize) {
            let (lock, _) = &*self.0;
            let mut st = lock.lock().unwrap();
            st.all_tx_bytes.clear();
            st.intercept_mode = Some(mode);
            st.partial_budget = partial_budget;
            st.intercepted_active = false;
            st.intercepted_frame_wire.clear();
            st.intercept_offset = None;
            st.passed_pings_while_armed = 0;
            st.block_poll = true;
            st.pause_inside_poll = false;
            st.entered_final_poll = false;
            st.release_final_poll = false;
            st.writer_wait_timed_out = false;
            st.waker = None;
        }

        fn release_all(&self) {
            let (lock, cvar) = &*self.0;
            let mut st = lock
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            st.block_poll = false;
            st.intercept_mode = None;
            st.intercepted_active = false;
            st.pause_inside_poll = false;
            st.release_final_poll = true;
            if let Some(w) = st.waker.take() {
                w.wake();
            }
            cvar.notify_all();
        }
    }

    /// Always releases any blocked or paused `SyncGateWriter` on scope exit (including panic) so a
    /// failing assertion cannot strand the multi-thread Tokio runtime.
    struct SyncGateReleaseGuard<'a>(&'a SyncGateWriter);

    impl Drop for SyncGateReleaseGuard<'_> {
        fn drop(&mut self) {
            self.0.release_all();
        }
    }

    impl AsyncWrite for SyncGateWriter {
        fn poll_write(
            self: Pin<&mut Self>,
            cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            let (lock, cvar) = &*self.0;
            let mut st = lock.lock().unwrap();
            if st.block_poll {
                if !st.intercepted_active {
                    let decoded = decode_single_companion_frame(buf);
                    let matched = matches!(
                        (&decoded, st.intercept_mode),
                        (Some(CompanionFrame::Command(cmd)), Some(target)) if cmd.mode == target
                    );
                    if !matched {
                        if matches!(decoded, Some(CompanionFrame::Ping(_))) {
                            st.passed_pings_while_armed += 1;
                        }
                        st.tx_bytes.extend_from_slice(buf);
                        st.all_tx_bytes.extend_from_slice(buf);
                        return Poll::Ready(Ok(buf.len()));
                    }
                    st.intercepted_active = true;
                    st.intercepted_frame_wire = buf.to_vec();
                    st.intercept_offset = Some(st.all_tx_bytes.len());
                }
                if st.partial_budget > 0 && !buf.is_empty() {
                    let take = st.partial_budget.min(buf.len());
                    st.partial_budget -= take;
                    st.tx_bytes.extend_from_slice(&buf[..take]);
                    st.all_tx_bytes.extend_from_slice(&buf[..take]);
                    return Poll::Ready(Ok(take));
                }
                st.waker = Some(cx.waker().clone());
                return Poll::Pending;
            }
            if st.pause_inside_poll && st.intercepted_active {
                st.pause_inside_poll = false;
                st.entered_final_poll = true;
                cvar.notify_all();
                let wait_deadline = std::time::Instant::now() + CONDVAR_WAIT_TIMEOUT;
                while !st.release_final_poll {
                    let Some(rem) = wait_deadline.checked_duration_since(std::time::Instant::now())
                    else {
                        st.writer_wait_timed_out = true;
                        break;
                    };
                    let (next_st, timeout_res) = cvar.wait_timeout(st, rem).unwrap();
                    st = next_st;
                    if timeout_res.timed_out() && !st.release_final_poll {
                        st.writer_wait_timed_out = true;
                        break;
                    }
                }
                st.intercepted_active = false;
                st.intercept_mode = None;
            }
            st.tx_bytes.extend_from_slice(buf);
            st.all_tx_bytes.extend_from_slice(buf);
            Poll::Ready(Ok(buf.len()))
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    // Helper: establish a healthy trunk + armed Biped on a multi-thread runtime with SyncGateWriter.
    async fn setup_mt_trunk() -> (
        CompanionTrunkHandle,
        SyncGateWriter,
        tokio::task::JoinHandle<()>,
        tokio::sync::watch::Sender<bool>,
    ) {
        let (comp_rx, mut mcu_tx) = tokio::io::duplex(32_768);
        let gated = SyncGateWriter::default();
        let cfg = TrunkConfig {
            baud_rate: 3_000_000,
            sysid: 1,
            ping_interval_us: 25_000,
            command_interval_us: 20_000,
            write_timeout_us: 500_000,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rx, gated.clone(), cfg).unwrap();

        // Background MCU responder keeps Hello/Pong/McuTelemetry alive on wall-clock time.
        let (stop_tx, mut stop_rx) = tokio::sync::watch::channel(false);
        let gated_bg = gated.clone();
        let mcu_task = tokio::spawn(async move {
            let mut node = VirtualReflexNode::with_physics_and_rc_policy(
                VehicleDomain::Biped,
                RcPolicy::Optional,
                SitlConfig::default(),
            );
            let mut mcu_us = 1_000u64;
            let mut out_buf = Vec::new();
            let mut jbuf = [0u8; MAX_WIRE_FRAME_LEN];
            while !*stop_rx.borrow_and_update() {
                tokio::time::sleep(Duration::from_millis(2)).await;
                mcu_us += 2_000;
                let chunk = {
                    let mut st = gated_bg.0.0.lock().unwrap();
                    std::mem::take(&mut st.tx_bytes)
                };
                if !chunk.is_empty() {
                    node.feed_companion_bytes(mcu_us, &chunk);
                }
                node.set_joint_telemetry(healthy_biped_joint_bus_telem(mcu_us));
                let _ = node.step_1khz(mcu_us);
                out_buf.clear();
                node.poll_companion_tx(mcu_us, &mut out_buf);
                if !out_buf.is_empty() {
                    let _ = mcu_tx.write_all(&out_buf).await;
                }
                let jw = encode_mcu_frame(
                    &McuFrame::JointTelemetry(wire_joint_telemetry(mcu_us)),
                    &mut jbuf,
                )
                .unwrap();
                let _ = mcu_tx.write_all(jw).await;
            }
        });

        let deadline = std::time::Instant::now() + Duration::from_secs(3);
        while std::time::Instant::now() < deadline {
            let obs = handle.observe_state();
            if obs.health.state == bbnav::LinkHealthState::Healthy
                && obs.health.clock_locked
                && obs.boot_loaded_confirmed_us.is_some()
            {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert_eq!(
            handle.observe_state().health.state,
            bbnav::LinkHealthState::Healthy
        );
        (handle, gated, mcu_task, stop_tx)
    }

    let sample_targets = bbwire::LeggedJointTargets {
        active_mask: 0x000f,
        pos_le: [0x22; 32],
        vel_le: [0; 32],
        trq_le: [0; 32],
        kp_scale: [0x80; 16],
        kd_scale: [0x40; 16],
    };

    // === Part A: Concurrent clear_staged_command_preserving_arm() AND concurrent replacement
    //     cannot complete ahead of byte acceptance inside an in-progress synchronous poll_write! ===
    for mutator_kind in ["clear", "replace"] {
        let (handle, gated, mcu_task, stop_tx) = setup_mt_trunk().await;
        let _release_guard = SyncGateReleaseGuard(&gated);
        let cmd = handle.command_handle();
        let obs = cmd.observe_state();
        let target_mode = CompanionMode::LeggedJointTargets(sample_targets);

        // Arm the selective writer to write 4 partial bytes of ONLY LeggedJointTargets then block,
        // then pause inside the final synchronous inner poll_write!
        gated.arm_for_mode(target_mode, 4);
        let t_now = cmd.now_companion_us();
        assert!(cmd.set_command_mode_for_boot_before(
            obs.boot_session_epoch,
            t_now,
            t_now + 300_000,
            target_mode,
        ));

        // Wait until the target command's 4 partial bytes are written and poll_write is parked.
        let wait_dl = std::time::Instant::now() + Duration::from_secs(2);
        while std::time::Instant::now() < wait_dl {
            {
                let st = gated.0.0.lock().unwrap();
                if st.intercepted_active && st.waker.is_some() {
                    break;
                }
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let (intercepted, has_waker, offset, total_len, intercepted_wire) = {
            let st = gated.0.0.lock().unwrap();
            (
                st.intercepted_active,
                st.waker.is_some(),
                st.intercept_offset,
                st.all_tx_bytes.len(),
                st.intercepted_frame_wire.clone(),
            )
        };
        assert!(
            intercepted && has_waker,
            "selective gate must intercept LeggedJointTargets and park its remainder"
        );
        let offset = offset.expect("intercept_offset must be recorded");
        let prefix_len = total_len - offset;
        assert_eq!(prefix_len, 4);
        assert!(
            matches!(
                decode_single_companion_frame(&intercepted_wire),
                Some(CompanionFrame::Command(c)) if c.mode == target_mode
            ),
            "intercepted frame in Part A ({mutator_kind}) must decode to LeggedJointTargets"
        );

        // Resume TX with pause_inside_poll = true so poll_write holds the watch read guard and
        // pauses inside inner poll_write BEFORE accepting the remainder!
        {
            let mut st = gated.0.0.lock().unwrap();
            st.block_poll = false;
            st.pause_inside_poll = true;
            if let Some(w) = st.waker.take() {
                w.wake();
            }
        }
        // Bounded wait for writer thread to enter the synchronous inner poll_write!
        let entered = {
            let (lock, cvar) = &*gated.0;
            let mut st = lock.lock().unwrap();
            let enter_deadline = std::time::Instant::now() + CONDVAR_WAIT_TIMEOUT;
            while !st.entered_final_poll {
                let Some(rem) = enter_deadline.checked_duration_since(std::time::Instant::now())
                else {
                    break;
                };
                let (next_st, timeout_res) = cvar.wait_timeout(st, rem).unwrap();
                st = next_st;
                if timeout_res.timed_out() {
                    break;
                }
            }
            st.entered_final_poll
        };
        if !entered {
            gated.release_all();
            panic!(
                "writer thread did not enter final poll_write within {CONDVAR_WAIT_TIMEOUT:?} ({mutator_kind})"
            );
        }

        // Spawn another OS thread calling clear_staged_command_preserving_arm() or replacement!
        let mutator_started = Arc::new(AtomicBool::new(false));
        let mutator_finished = Arc::new(AtomicBool::new(false));
        let ms_clone = Arc::clone(&mutator_started);
        let mf_clone = Arc::clone(&mutator_finished);
        let cmd_clone = cmd.clone();
        let boot_epoch = obs.boot_session_epoch;
        let mutator_thread = std::thread::spawn(move || {
            ms_clone.store(true, Ordering::Release);
            if mutator_kind == "clear" {
                cmd_clone.clear_staged_command_preserving_arm();
            } else {
                let now = cmd_clone.now_companion_us();
                let _ =
                    cmd_clone.set_command_mode_for_boot(boot_epoch, now, CompanionMode::Disarmed);
            }
            mf_clone.store(true, Ordering::Release);
        });
        while !mutator_started.load(Ordering::Acquire) {
            std::thread::yield_now();
        }
        // Give the mutator thread 35 ms to attempt acquiring the watch write lock, capture the
        // observation, and ALWAYS release the paused writer BEFORE asserting so a failure cannot
        // strand the multi-thread Tokio runtime.
        std::thread::sleep(Duration::from_millis(35));
        let finished_while_paused = mutator_finished.load(Ordering::Acquire);

        // Release inner poll_write so it accepts the remainder and drops the watch read guard!
        {
            let (lock, cvar) = &*gated.0;
            let mut st = lock.lock().unwrap();
            st.release_final_poll = true;
            cvar.notify_all();
        }
        mutator_thread.join().unwrap();
        let writer_timed_out = gated.0.0.lock().unwrap().writer_wait_timed_out;
        assert!(
            !writer_timed_out,
            "writer condvar wait must be released before timeout ({mutator_kind})"
        );
        assert!(
            !finished_while_paused,
            "concurrent {mutator_kind} MUST block until in-progress synchronous inner poll_write completes"
        );
        assert!(
            mutator_finished.load(Ordering::Acquire),
            "concurrent {mutator_kind} must complete cleanly once inner poll_write drops guard"
        );

        let _ = stop_tx.send(true);
        let _ = mcu_task.await;
        let _ = handle.shutdown().await;
    }

    // === Part B: Clear winning BETWEEN polls aborts immediately and emits COBS_ABORT_RESYNC
    //     padding instead of the remainder (both immediately and after a delayed scheduling window
    //     where an interleaved Ping passes through the armed gate);
    //     Part C: Same-mode refresh between polls succeeds! ===
    {
        let (handle, gated, mcu_task, stop_tx) = setup_mt_trunk().await;
        let _release_guard = SyncGateReleaseGuard(&gated);
        let cmd = handle.command_handle();
        let obs = cmd.observe_state();
        let target_mode = CompanionMode::LeggedJointTargets(sample_targets);

        // Part B: immediate staging AND delayed scheduling check (waiting past Ping interval so at
        // least one Ping frame passes through unblocked before LeggedJointTargets is staged).
        for wait_for_interleaved_ping in [false, true] {
            if wait_for_interleaved_ping {
                cmd.clear_staged_command_preserving_arm();
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
            gated.arm_for_mode(target_mode, 4);

            if wait_for_interleaved_ping {
                // Delay past the 25 ms Ping interval and confirm at least one Ping bypassed the
                // armed 4-byte gate without consuming partial_budget or triggering interception.
                let ping_dl = std::time::Instant::now() + Duration::from_millis(500);
                let min_delay_until = std::time::Instant::now() + Duration::from_millis(35);
                while std::time::Instant::now() < ping_dl {
                    let pings = gated.0.0.lock().unwrap().passed_pings_while_armed;
                    if pings >= 1 && std::time::Instant::now() >= min_delay_until {
                        break;
                    }
                    tokio::time::sleep(Duration::from_millis(2)).await;
                }
                let (passed_pings, intercepted_early, remaining_budget) = {
                    let st = gated.0.0.lock().unwrap();
                    (
                        st.passed_pings_while_armed,
                        st.intercepted_active,
                        st.partial_budget,
                    )
                };
                assert!(
                    passed_pings >= 1,
                    "delayed scheduling check must observe at least one interleaved Ping passing through the armed gate"
                );
                assert!(
                    !intercepted_early && remaining_budget == 4,
                    "interleaved Ping must NOT consume the 4-byte partial_budget or activate the gate"
                );
            }

            let t_now = cmd.now_companion_us();
            assert!(cmd.set_command_mode_for_boot_before(
                obs.boot_session_epoch,
                t_now,
                t_now + 300_000,
                target_mode,
            ));
            let wait_dl = std::time::Instant::now() + Duration::from_secs(2);
            while std::time::Instant::now() < wait_dl {
                {
                    let st = gated.0.0.lock().unwrap();
                    if st.intercepted_active && st.waker.is_some() {
                        break;
                    }
                }
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
            let (intercepted, has_waker, offset, total_len, intercepted_wire) = {
                let st = gated.0.0.lock().unwrap();
                (
                    st.intercepted_active,
                    st.waker.is_some(),
                    st.intercept_offset,
                    st.all_tx_bytes.len(),
                    st.intercepted_frame_wire.clone(),
                )
            };
            assert!(
                intercepted && has_waker,
                "selective gate must intercept LeggedJointTargets (delayed={wait_for_interleaved_ping})"
            );
            let offset = offset.expect("intercept_offset must be recorded");
            let prefix_len = total_len - offset;
            assert_eq!(prefix_len, 4);
            assert!(
                matches!(
                    decode_single_companion_frame(&intercepted_wire),
                    Some(CompanionFrame::Command(c)) if c.mode == target_mode
                ),
                "intercepted frame in Part B (delayed={wait_for_interleaved_ping}) must decode to LeggedJointTargets, not Ping"
            );

            // Clear between polls: returns immediately (no guard held across Poll::Pending!) and aborts!
            cmd.clear_staged_command_preserving_arm();
            tokio::time::sleep(Duration::from_millis(15)).await;
            gated.release_all();
            let t_crouch = cmd.now_companion_us();
            assert!(cmd.set_command_mode_for_boot(
                obs.boot_session_epoch,
                t_crouch,
                CompanionMode::BellyFlopPerch,
            ));

            let decode_dl = std::time::Instant::now() + Duration::from_secs(1);
            let mut all_b = Vec::new();
            let mut modes = Vec::new();
            while std::time::Instant::now() < decode_dl {
                all_b = gated.0.0.lock().unwrap().all_tx_bytes.clone();
                modes.clear();
                let mut dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                for &b in &all_b[offset..] {
                    if let Some(Ok(CompanionFrame::Command(c))) = dec.push_byte(b) {
                        modes.push(c.mode);
                    }
                }
                if modes.contains(&CompanionMode::BellyFlopPerch) {
                    break;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }

            let resync_run = all_b[offset + 4..].iter().take_while(|&&b| b != 0).count();
            assert!(
                resync_run >= MAX_COBS_BODY_LEN,
                "clear winning between polls (delayed={wait_for_interleaved_ping}) must emit COBS_ABORT_RESYNC padding instead of remainder (got run {resync_run})"
            );
            assert!(
                !modes
                    .iter()
                    .any(|m| matches!(m, CompanionMode::LeggedJointTargets(_))),
                "aborted LeggedJointTargets remainder must NEVER decode on wire (delayed={wait_for_interleaved_ping})"
            );
            assert!(
                modes.contains(&CompanionMode::BellyFlopPerch),
                "subsequent BellyFlopPerch must decode cleanly after COBS_ABORT_RESYNC (delayed={wait_for_interleaved_ping})"
            );
        }

        // Part C: Same-mode refresh between polls succeeds cleanly without COBS_ABORT_RESYNC!
        gated.arm_for_mode(CompanionMode::Disarmed, 4);
        let t_refresh1 = cmd.now_companion_us();
        assert!(cmd.set_command_mode_for_boot(
            obs.boot_session_epoch,
            t_refresh1,
            CompanionMode::Disarmed,
        ));
        let wait_dl2 = std::time::Instant::now() + Duration::from_secs(2);
        while std::time::Instant::now() < wait_dl2 {
            {
                let st = gated.0.0.lock().unwrap();
                if st.intercepted_active && st.waker.is_some() {
                    break;
                }
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let (intercepted_c, has_waker_c, offset_c, total_len_c, intercepted_wire_c) = {
            let st = gated.0.0.lock().unwrap();
            (
                st.intercepted_active,
                st.waker.is_some(),
                st.intercept_offset,
                st.all_tx_bytes.len(),
                st.intercepted_frame_wire.clone(),
            )
        };
        assert!(
            intercepted_c && has_waker_c,
            "selective gate must intercept Disarmed in Part C"
        );
        let offset_c = offset_c.expect("intercept_offset must be recorded");
        let prefix_len_c = total_len_c - offset_c;
        assert_eq!(prefix_len_c, 4);
        assert!(
            matches!(
                decode_single_companion_frame(&intercepted_wire_c),
                Some(CompanionFrame::Command(c)) if c.mode == CompanionMode::Disarmed
            ),
            "intercepted frame in Part C must decode to Disarmed, not Ping or BellyFlopPerch"
        );

        // Same-mode refresh between polls: must NOT abort!
        let t_refresh2 = cmd.now_companion_us();
        assert!(cmd.set_command_mode_for_boot(
            obs.boot_session_epoch,
            t_refresh2,
            CompanionMode::Disarmed,
        ));
        tokio::time::sleep(Duration::from_millis(10)).await;
        gated.release_all();

        let decode_dl_c = std::time::Instant::now() + Duration::from_secs(1);
        let mut all_c = Vec::new();
        let mut modes_c = Vec::new();
        while std::time::Instant::now() < decode_dl_c {
            all_c = gated.0.0.lock().unwrap().all_tx_bytes.clone();
            modes_c.clear();
            let mut dec_c = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            for &b in &all_c[offset_c..] {
                if let Some(Ok(CompanionFrame::Command(c))) = dec_c.push_byte(b) {
                    modes_c.push(c.mode);
                }
            }
            if modes_c.contains(&CompanionMode::Disarmed) {
                break;
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let resync_run_c = all_c[offset_c + 4..]
            .iter()
            .take_while(|&&b| b != 0)
            .count();
        assert!(
            resync_run_c < MAX_COBS_BODY_LEN,
            "same-mode refresh between polls must NOT trigger COBS_ABORT_RESYNC (got run {resync_run_c})"
        );
        assert!(
            modes_c.contains(&CompanionMode::Disarmed),
            "same-mode refresh between polls must finish delivering Disarmed cleanly"
        );

        let _ = stop_tx.send(true);
        let _ = mcu_task.await;
        let _ = handle.shutdown().await;
    }
}
