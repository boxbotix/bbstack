// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::path::PathBuf;
use std::time::Duration;

use bbcore::{JointBusTelemetry, LEGGED_CROUCH_DURATION_US, LeggedPosturePhase, RcPolicy};
use bbnav::{
    BblinkClientKey, BblinkRejectReason, BblinkSupervisoryCmd, BblinkTeleopArbiter,
    BblinkVelocityCmd, CompanionTrunkHandle, LeggedTeleopPosture, LinkTier, PolicySupervisor,
    TrunkConfig, body_frd_to_local_ned_xy, load_0600_client_key, local_ned_to_body_frd_xy,
    parse_pubkey_hex, parse_trunk_args, spawn_companion_trunk_io,
};
use bbpolicy::{PolicyConfig, PolicyRunner};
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
            60,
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
    assert_eq!(
        arbiter.handle_teleop_velocity(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: now_v,
                deadline_mono_us: now_v + 250_000,
                frame: 1, // LOCAL_NED yaw-rotates into body FRD on Biped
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
            60,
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
