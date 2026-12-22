// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Full cross-crate Gate-1 integration test:
//! `bbops` (0600 UDS) -> ground `bblink` -> signed UDP RF (independent host clocks) ->
//! vehicle `bblink` -> `0600` UDS -> `bbnav` (`--bblink-ipc` + `--policy-onnx`) ->
//! `tokio::io::duplex` -> `bbsim::VirtualReflexNode` (13-DoF Biped).

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::{
    Arc,
    atomic::{AtomicBool, AtomicU64, Ordering},
};
use std::time::{Duration, Instant};

use bbcore::{JointBusTelemetry, LeggedPosturePhase, RcPolicy};
use bblink::daemon::{
    GroundDaemonConfig, MonotonicClock, RfPeerConfig, VehicleDaemonConfig, client_handshake,
    read_ipc_frame, start_ground_daemon, start_vehicle_daemon, write_ipc_frame,
};
use bblink::ipc::{
    IpcFrame, IpcLinkTier, IpcRole, RedactedSigningKey, SupervisoryCommand, VEL_FRAME_BODY_NED,
};
use bblink::scheduler::VehicleRoute;
use bbnav::{
    CompanionModeKind, MavlinkMessage, TrunkConfig, decode_frame, decode_vehicle_heartbeat,
    spawn_companion_trunk_io, start_trunk_bblink_ipc,
};
use bbpolicy::{CommandedTwist, PolicyConfig, PolicyRunner};
use bbsim::{SitlConfig, VirtualReflexNode};
use bbwire::{
    JointTelemetry, MAX_JOINTS, MAX_WIRE_FRAME_LEN, McuFrame, VehicleDomain, encode_mcu_frame,
};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::UnixStream;
use tokio::sync::Mutex;

fn hex_pubkey(bytes: &[u8; 32]) -> String {
    let mut s = String::with_capacity(64);
    for b in bytes {
        use std::fmt::Write as _;
        let _ = write!(&mut s, "{b:02x}");
    }
    s
}

fn write_0600_key(path: &std::path::Path, seed: &[u8; 32]) {
    std::fs::write(path, seed).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600)).unwrap();
    }
}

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

// spec: bblink-ipc / Authenticated session-bound UDP RF envelope and peer ClockSync lifetime bound
// spec: policy-runner / Posture-gated bblink IPC teleop and supervisory integration in bbnav
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn full_stack_bbops_bblink_rf_bbnav_virtual_reflex_biped_and_walk_transition_invalidation() {
    let dir = std::env::temp_dir().join(format!("bbstack-gate1-e2e-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    let ground_sock = dir.join("ground.sock");
    let vehicle_sock = dir.join("vehicle.sock");
    let bbnav_key_path = dir.join("bbnav.key");
    let policy_cfg_path = dir.join("policy_4dof.json");
    std::fs::write(
        &policy_cfg_path,
        serde_json::to_string(&fixture_4dof_policy_config()).unwrap(),
    )
    .unwrap();

    let ground_key = RedactedSigningKey::from_bytes(&[0x11; 32]);
    let vehicle_key = RedactedSigningKey::from_bytes(&[0x22; 32]);
    let bbops_key = RedactedSigningKey::from_bytes(&[0x33; 32]);
    let bbnav_seed = [0x44u8; 32];
    let bbnav_key = RedactedSigningKey::from_bytes(&bbnav_seed);
    write_0600_key(&bbnav_key_path, &bbnav_seed);

    let ground_dest = [0xA1; 16];
    let vehicle_dest = [0xB1; 16];
    let route = VehicleRoute {
        dest_hash: vehicle_dest,
        sysid: 1,
        domain: VehicleDomain::Biped,
    };

    // Independent host monotonic clock origins: ground shifted by +900 s vs real host
    // CLOCK_MONOTONIC on vehicle bblink AND production start_trunk_bblink_ipc on bbnav
    // with staggered startup (zero shared synthetic Instant origin).
    let ground_clock = MonotonicClock::with_offset_us(900_000_000);
    let vehicle_clock = MonotonicClock::host_monotonic();

    // Reserve loopback UDP ports with retry on AddrInUse (ground binds 127.0.0.1:0 directly).
    let (ground, mut vehicle) = {
        let mut started = None;
        for attempt in 0..16 {
            let probe_v = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let v_addr = probe_v.local_addr().unwrap();
            drop(probe_v);

            let mut vehicle_tiers = HashMap::new();
            vehicle_tiers.insert(1, IpcLinkTier::MeshHighRate);

            let g = start_ground_daemon(GroundDaemonConfig {
                local_dest_hash: ground_dest,
                local_key: ground_key.clone(),
                udp_bind: "127.0.0.1:0".parse().unwrap(),
                ground_ipc_path: Some(ground_sock.clone()),
                authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
                vehicles: vec![route],
                rf_peers: vec![RfPeerConfig {
                    dest_hash: vehicle_dest,
                    pubkey: vehicle_key.verifying_key_bytes(),
                    udp_addr: v_addr,
                }],
                initial_vehicle_tiers: vehicle_tiers,
                clock: ground_clock,
                test_tx_delay_ms: 0,
            })
            .await
            .unwrap();

            match start_vehicle_daemon(VehicleDaemonConfig {
                vehicle_route: route,
                local_key: vehicle_key.clone(),
                udp_bind: v_addr,
                ground_peer: RfPeerConfig {
                    dest_hash: ground_dest,
                    pubkey: ground_key.verifying_key_bytes(),
                    udp_addr: g.udp_addr(),
                },
                vehicle_ipc_path: Some(vehicle_sock.clone()),
                authorized_bbnav_pubkey: Some(bbnav_key.verifying_key_bytes()),
                initial_link_tier: IpcLinkTier::MeshHighRate,
                clock: vehicle_clock,
            })
            .await
            {
                Ok(v) => {
                    started = Some((g, v));
                    break;
                }
                Err(e)
                    if (e.contains("Address already in use") || e.contains("AddrInUse"))
                        && attempt < 15 =>
                {
                    g.stop().await;
                    continue;
                }
                Err(e) => {
                    g.stop().await;
                    panic!("vehicle start failed: {e}");
                }
            }
        }
        started.unwrap()
    };

    assert!(
        vehicle.wait_clock_locked(Duration::from_secs(3)).await,
        "RF 3-way session + PeerClockBound must lock across independent clocks"
    );

    // Start 13-DoF Biped VirtualReflexNode + bbnav CompanionTrunkHandle over tokio::io::duplex.
    let node = Arc::new(Mutex::new(VirtualReflexNode::with_physics_and_rc_policy(
        VehicleDomain::Biped,
        RcPolicy::Optional,
        SitlConfig::default(),
    )));
    let (comp_io, mut mcu_io) = tokio::io::duplex(32_768);
    let (rx, tx) = tokio::io::split(comp_io);
    let trunk_cfg = TrunkConfig {
        baud_rate: 3_000_000,
        sysid: 1,
        ping_interval_us: 25_000,
        command_interval_us: 20_000,
        policy_onnx: Some(fixture_onnx_path()),
        policy_config: Some(policy_cfg_path),
        bblink_ipc: Some(vehicle_sock.clone()),
        bblink_client_key: Some(bbnav_key_path),
        bblink_server_pubkey: Some(hex_pubkey(&vehicle_key.verifying_key_bytes())),
        ..TrunkConfig::default()
    };
    let trunk = spawn_companion_trunk_io(rx, tx, trunk_cfg.clone()).unwrap();

    // Stagger startup between vehicle bblink and bbnav to prove shared host CLOCK_MONOTONIC
    // never skews deadlines across independent process start times.
    tokio::time::sleep(Duration::from_millis(80)).await;

    // Start production bbnav --bblink-ipc client (reading OS CLOCK_MONOTONIC directly, including
    // synchronous ONNX load) BEFORE starting the 1 kHz VirtualReflexNode loop so ONNX model
    // loading never stalls ClockSync convergence.
    let bblink_task = start_trunk_bblink_ipc(&trunk_cfg, &trunk).await.unwrap();

    let stop_node = Arc::new(AtomicBool::new(false));
    let latest_mcu_us = Arc::new(AtomicU64::new(0));
    let node_task_ref = Arc::clone(&node);
    let stop_node_ref = Arc::clone(&stop_node);
    let latest_mcu_us_ref = Arc::clone(&latest_mcu_us);
    let node_task = tokio::spawn(async move {
        let node_origin = Instant::now();
        let mut rx_buf = [0u8; 4096];
        let mut out_buf = Vec::new();
        let mut jbuf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut last_mcu_us = 0u64;
        let mut step_idx = 0u64;
        let mut tick = tokio::time::interval(Duration::from_millis(1));
        tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        while !stop_node_ref.load(Ordering::Relaxed) {
            tick.tick().await;
            let wall_us = u64::try_from(node_origin.elapsed().as_micros()).unwrap_or(u64::MAX);
            // Floor to exact 1_000 us (1 kHz) ticks so MCU clock never leads wall clock and
            // StationaryDetector always sees exact 1_000 us cadence under CI scheduler jitter.
            let target_us = (wall_us / 1_000) * 1_000;
            if target_us <= last_mcu_us {
                continue;
            }
            let mut n = node_task_ref.lock().await;
            let mut mcu_us = last_mcu_us;
            while mcu_us < target_us {
                mcu_us = mcu_us.saturating_add(1_000);
                // Only ingest companion RX bytes on the present tick (`mcu_us == target_us`) so
                // frames arriving right now are never back-dated to an earlier catch-up tick!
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
                if step_idx.is_multiple_of(5) {
                    n.set_joint_telemetry(healthy_biped_joint_bus_telem(mcu_us));
                }
                let _ = n.step_1khz(mcu_us);
                latest_mcu_us_ref.store(mcu_us, Ordering::Relaxed);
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
                step_idx += 1;
            }
            last_mcu_us = mcu_us;
        }
    });

    // Wait for trunk Healthy + ClockSync lock + StationaryDetector (500 ms).
    let healthy_deadline = Instant::now() + Duration::from_secs(3);
    loop {
        let obs = trunk.observe_state();
        let stationary = {
            let n = node.lock().await;
            n.is_stationary(latest_mcu_us.load(Ordering::Relaxed))
        };
        if obs.health.state == bbnav::LinkHealthState::Healthy
            && obs.health.clock_locked
            && obs.health.peer_build_id.is_some()
            && obs.health.mcu_domain == Some(VehicleDomain::Biped)
            && stationary
        {
            break;
        }
        assert!(
            Instant::now() < healthy_deadline,
            "trunk failed to become healthy and stationary: {:?}",
            obs.health
        );
        tokio::time::sleep(Duration::from_millis(20)).await;
    }

    // Connect bbops client to ground bblink 0600 UDS and verify per-vehicle 17 B LinkState snapshot.
    let mut bbops = UnixStream::connect(&ground_sock).await.unwrap();
    client_handshake(
        &mut bbops,
        IpcRole::GroundClient,
        &bbops_key,
        &ground_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    let ls0 = read_ipc_frame(&mut bbops, IpcRole::GroundClient)
        .await
        .unwrap();
    assert!(matches!(
        ls0,
        IpcFrame::LinkState {
            dest_hash,
            link_tier: IpcLinkTier::MeshHighRate,
        } if dest_hash == vehicle_dest
    ));

    // Give vehicle bblink -> bbnav LinkState delivery a moment to settle.
    tokio::time::sleep(Duration::from_millis(50)).await;

    // 1. Disarm -> CrouchSafe -> Arm over the real RF + UDS + duplex stack!
    for cmd in [
        SupervisoryCommand::Disarm,
        SupervisoryCommand::CrouchSafe,
        SupervisoryCommand::Arm,
    ] {
        let now_g = ground_clock.now_us();
        write_ipc_frame(
            &mut bbops,
            &IpcFrame::SupervisoryCmd {
                sysid: 1,
                created_mono_us: now_g,
                deadline_mono_us: now_g + 500_000,
                raw_cmd: cmd as u8,
                param: 0.0,
            },
        )
        .await
        .unwrap();
        let wait_ms = if cmd == SupervisoryCommand::Disarm {
            250
        } else {
            90
        };
        tokio::time::sleep(Duration::from_millis(wait_ms)).await;
    }

    let armed_deadline = Instant::now() + Duration::from_secs(2);
    loop {
        if node.lock().await.mux().is_armed() {
            break;
        }
        if Instant::now() >= armed_deadline {
            let n = node.lock().await;
            panic!(
                "13-DoF Biped must arm across real stack; arm_outcome={:?}, last_cmd={:?}, trunk={:?}",
                n.last_arm_outcome(),
                n.last_command(),
                trunk.observe_state().health
            );
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }

    // 2. Walk -> queued old velocity -> Stand -> Walk transition hygiene + independent
    //    4-output (`active_mask = 0x000f`) vs 13-axis (`0x1fff` JointTelemetry/posture) oracle:
    //    compute independent zero-twist vs nonzero-twist reference targets from a standalone
    //    PolicyRunner with the exact mlp_4dof.onnx fixture.
    let mut zero_oracle_runner =
        PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config()).unwrap();
    let zero_oracle_targets = zero_oracle_runner
        .step(
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            CommandedTwist::ZERO,
            &wire_joint_telemetry(0),
        )
        .unwrap()
        .targets;
    let mut zero_steady_targets = zero_oracle_targets;
    for _ in 0..16 {
        zero_steady_targets = zero_oracle_runner
            .step(
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                CommandedTwist::ZERO,
                &wire_joint_telemetry(0),
            )
            .unwrap()
            .targets;
    }

    let mut nonzero_oracle_runner =
        PolicyRunner::from_onnx_path(fixture_onnx_path(), fixture_4dof_policy_config()).unwrap();
    let nonzero_oracle_targets = nonzero_oracle_runner
        .step(
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            CommandedTwist {
                vx_m_s: 0.8,
                vy_m_s: 0.0,
                yaw_rate_rad_s: 0.2,
            },
            &wire_joint_telemetry(0),
        )
        .unwrap()
        .targets;
    assert_ne!(
        zero_steady_targets.pos_le[..8],
        nonzero_oracle_targets.pos_le[..8],
        "mlp_4dof.onnx fixture must distinguish nonzero twist from zero twist across all 4 i16 outputs (8 bytes)"
    );

    // Enter Walk, send an old pre-exit velocity with 290 ms TTL, immediately leave Walk via Stand,
    // and re-enter Walk while the old velocity TTL is STILL LIVE: the pre-exit velocity MUST be
    // cleared so re-entered Walk supplies zero twist across all 4 i16 outputs (8 bytes) BEFORE
    // the old velocity's TTL would have expired!
    let t0 = ground_clock.now_us();
    write_ipc_frame(
        &mut bbops,
        &IpcFrame::SupervisoryCmd {
            sysid: 1,
            created_mono_us: t0,
            deadline_mono_us: t0 + 500_000,
            raw_cmd: SupervisoryCommand::Walk as u8,
            param: 0.0,
        },
    )
    .await
    .unwrap();
    tokio::time::sleep(Duration::from_millis(25)).await;
    let t_old = ground_clock.now_us();
    let old_vel_wall_deadline = Instant::now() + Duration::from_millis(290);
    write_ipc_frame(
        &mut bbops,
        &IpcFrame::TeleopVelocity {
            sysid: 1,
            created_mono_us: t_old,
            deadline_mono_us: t_old + 290_000,
            frame: VEL_FRAME_BODY_NED,
            vx_m_s: 0.8,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.2,
        },
    )
    .await
    .unwrap();
    // Immediately Stand then Walk; old velocity must not carry across re-entry while still live!
    for cmd in [SupervisoryCommand::Stand, SupervisoryCommand::Walk] {
        let now_g = ground_clock.now_us();
        write_ipc_frame(
            &mut bbops,
            &IpcFrame::SupervisoryCmd {
                sysid: 1,
                created_mono_us: now_g,
                deadline_mono_us: now_g + 500_000,
                raw_cmd: cmd as u8,
                param: 0.0,
            },
        )
        .await
        .unwrap();
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    // Confirm zero-twist output across ALL 4 i16 outputs (8 bytes) AFTER Walk re-entry WHILE
    // old velocity's 290 ms TTL is STILL LIVE!
    let mut saw_zero_reentry = false;
    while Instant::now() < old_vel_wall_deadline {
        if let Some(cmd) = node.lock().await.last_command()
            && let bbwire::CompanionMode::LeggedJointTargets(t) = cmd.1.mode
            && t.active_mask == 0x000F
            && (t.pos_le[..8] == zero_steady_targets.pos_le[..8]
                || t.pos_le[..8] == zero_oracle_targets.pos_le[..8])
        {
            saw_zero_reentry = true;
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(
        saw_zero_reentry,
        "Walk -> Stand -> Walk re-entry must emit zero-twist targets across all 4 i16 outputs (8 bytes) while old velocity TTL is still live"
    );

    // Send a fresh post-entry BODY_NED TeleopVelocity in Walk with 220 ms TTL.
    let now_g = ground_clock.now_us();
    write_ipc_frame(
        &mut bbops,
        &IpcFrame::TeleopVelocity {
            sysid: 1,
            created_mono_us: now_g,
            deadline_mono_us: now_g + 220_000,
            frame: VEL_FRAME_BODY_NED,
            vx_m_s: 0.8,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.2,
        },
    )
    .await
    .unwrap();

    // Verify Biped reaches CompanionActive with nonzero-twist 4-DoF targets (all 8 bytes distinct
    // from zero twist) AND bbops decodes a genuine 0xB1 HEARTBEAT reporting LeggedJointTargets!
    let mut saw_nonzero_targets = false;
    let mut saw_legged_heartbeat = false;
    let poll_deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < poll_deadline && !(saw_nonzero_targets && saw_legged_heartbeat) {
        {
            let n = node.lock().await;
            if n.last_legged_output()
                .is_some_and(|o| o.phase == LeggedPosturePhase::CompanionActive)
                && let Some(cmd) = n.last_command()
                && let bbwire::CompanionMode::LeggedJointTargets(t) = cmd.1.mode
                && t.active_mask == 0x000F
                && t.pos_le[..8] != zero_steady_targets.pos_le[..8]
                && t.pos_le[..8] != zero_oracle_targets.pos_le[..8]
            {
                saw_nonzero_targets = true;
            }
        }
        if let Ok(Ok(IpcFrame::UxsTelemetry {
            sysid: 1,
            mavlink_frame,
        })) = tokio::time::timeout(
            Duration::from_millis(25),
            read_ipc_frame(&mut bbops, IpcRole::GroundClient),
        )
        .await
        {
            let decoded = decode_frame(&mavlink_frame).expect("valid 0xB1 MAVLink v2 frame");
            if let MavlinkMessage::Heartbeat(hb) = decoded.message {
                let vhb = decode_vehicle_heartbeat(hb).expect("valid 0xB1 custom_mode");
                if vhb.custom.companion_mode == CompanionModeKind::LeggedJointTargets {
                    saw_legged_heartbeat = true;
                }
            }
        }
    }
    assert!(
        saw_nonzero_targets,
        "fresh post-entry Walk velocity must drive nonzero 4-DoF targets distinct from zero-twist oracle"
    );
    assert!(
        saw_legged_heartbeat,
        "bbops must receive decoded 0xB1 HEARTBEAT reporting CompanionModeKind::LeggedJointTargets"
    );

    // Wait past the 220 ms deadline with NO next velocity packet and verify targets return to
    // zero-twist across all 4 i16 outputs (8 bytes) while remaining in CompanionActive.
    tokio::time::sleep(Duration::from_millis(320)).await;
    let mut saw_expired_zero = false;
    let exp_deadline = Instant::now() + Duration::from_secs(1);
    while Instant::now() < exp_deadline {
        if let Some(cmd) = node.lock().await.last_command()
            && let bbwire::CompanionMode::LeggedJointTargets(t) = cmd.1.mode
            && t.active_mask == 0x000F
            && (t.pos_le[..8] == zero_steady_targets.pos_le[..8]
                || t.pos_le[..8] == zero_oracle_targets.pos_le[..8])
        {
            saw_expired_zero = true;
            break;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    assert!(
        saw_expired_zero,
        "Walk must return to zero-twist targets after 220 ms expiry with no next packet"
    );

    // 3. CrouchSafe over RF immediately triggers 700 ms P1_CROUCH_SAFE on Biped!
    let now_g = ground_clock.now_us();
    write_ipc_frame(
        &mut bbops,
        &IpcFrame::SupervisoryCmd {
            sysid: 1,
            created_mono_us: now_g,
            deadline_mono_us: now_g + 500_000,
            raw_cmd: SupervisoryCommand::CrouchSafe as u8,
            param: 0.0,
        },
    )
    .await
    .unwrap();

    let mut saw_crouch = false;
    let crouch_deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < crouch_deadline {
        if node.lock().await.last_legged_output().is_some_and(|o| {
            matches!(
                o.phase,
                LeggedPosturePhase::Crouching {
                    lock_until_disarm: false,
                    ..
                } | LeggedPosturePhase::ArmedIdle
            )
        }) {
            saw_crouch = true;
            break;
        }
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    assert!(
        saw_crouch,
        "CrouchSafe over RF must trigger 700 ms P1_CROUCH_SAFE"
    );

    // Clean shutdown.
    stop_node.store(true, Ordering::Relaxed);
    let _ = node_task.await;
    bblink_task.stop().await;
    let _ = trunk.shutdown().await;
    drop(bbops);
    vehicle.stop().await;
    ground.stop().await;
    let _ = std::fs::remove_dir_all(&dir);
}
