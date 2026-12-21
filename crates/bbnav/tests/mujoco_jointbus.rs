// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Closed-loop simulated joint-tracking and companion-loss verification (#167):
//! `50 Hz` `bbpolicy::PolicyRunner` (`mlp_4dof.onnx`) + `bbnav::PolicySupervisor`
//! -> `bbnav::trunk` (`bbwire` over `tokio::io::duplex`)
//! -> `bbsim::VirtualReflexNode` (`1 kHz` mux + `LeggedPostureSupervisor` + `200 Hz` `UdpJointPlant`)
//! <-> loopback `127.0.0.1` mock `MuJoCo` UDP runner backed by `JointActuatorFixture`
//! -> simulated companion kill (with explicit off-cycle onset) -> `700 ms` `P1_CROUCH_SAFE` cosine
//! ramp -> supervisor `TorqueOff` + disarm at `crouch_start + 700 ms` -> plant `TorqueOff` on the
//! first scheduled `200 Hz` bus cycle (`0–4 ms` later) -> post-fault companion restart refusal.

use std::net::{IpAddr, Ipv4Addr, SocketAddr, UdpSocket};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use bbcore::{
    JointOutputMode, LEGGED_CROUCH_DURATION_US, LeggedPosturePhase, LeggedSupervisorConfig,
    RcPolicy,
};
use bbcrsf::{CRSF_MAX_PACKET_LEN, CRSF_TICKS_MID, LinkStatistics, encode_link_statistics};
use bbnav::{
    LinkHealthState, PolicySupervisor, PolicyTickOutcome, StampedTwist, TrunkConfig,
    spawn_companion_trunk_io,
};
use bbpolicy::{CommandedTwist, PolicyConfig, PolicyRunner};
use bbsim::{
    ActuatorModel, JointActuatorFixture, STEP_REQUEST_LEN, StepRequest, StepResponse,
    UdpJointPlant, VirtualReflexNode, crsf_rc_frame,
};
use bbwire::{
    CompanionCommand, CompanionFrame, CompanionMode, ControlAuthority, LeggedJointTargets,
    MAX_JOINTS, MAX_WIRE_FRAME_LEN, VehicleDomain, encode_companion_frame,
};
use futures_util::FutureExt;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

const SPARSE_MASK_4DOF: u16 = 0b0000_0000_0010_1101; // bits 0, 2, 3, 5
const ACTIVE_JOINTS: [usize; 4] = [0, 2, 3, 5];
const DISTINCT_Q_DEFAULT: [(usize, f32); 4] = [(0, 0.10), (2, -0.25), (3, 0.25), (5, 0.65)];
const DISTINCT_Q_BELLY_REST: [(usize, f32); 4] = [(0, -0.45), (2, -0.90), (3, -0.30), (5, -0.10)];
const MCU_OFFSET_US: u64 = 500_000;

fn bbpolicy_fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("bbpolicy")
        .join("tests")
        .join("fixtures")
        .join(name)
}

fn sample_policy_config() -> PolicyConfig {
    let mut q_default_rad = [0.0f32; MAX_JOINTS];
    let mut q_min_rad = [-1.5f32; MAX_JOINTS];
    let mut q_max_rad = [1.5f32; MAX_JOINTS];
    let mut action_scale = [0.0f32; MAX_JOINTS];
    let mut kp_scale = [0.0f32; MAX_JOINTS];
    let mut kd_scale = [0.0f32; MAX_JOINTS];

    for (idx, q_def) in DISTINCT_Q_DEFAULT {
        q_default_rad[idx] = q_def;
        q_min_rad[idx] = -1.2;
        q_max_rad[idx] = 1.2;
        action_scale[idx] = 0.25;
        kp_scale[idx] = 1.0;
        kd_scale[idx] = 0.75;
    }

    PolicyConfig {
        active_mask: SPARSE_MASK_4DOF,
        q_default_rad,
        q_min_rad,
        q_max_rad,
        action_scale,
        action_clip: 1.0,
        kp_scale,
        kd_scale,
    }
}

fn rc_burst_centered(arm_high: bool) -> Vec<u8> {
    let mut buf = [0u8; CRSF_MAX_PACKET_LEN];
    let stats = LinkStatistics {
        uplink_rssi_ant1: 42,
        uplink_rssi_ant2: 44,
        uplink_link_quality: 100,
        uplink_snr_db: 10,
        active_antenna: 0,
        rf_mode: 2,
        uplink_tx_power: 3,
        downlink_rssi: 48,
        downlink_link_quality: 99,
        downlink_snr_db: 9,
    };
    let mut bytes = encode_link_statistics(&stats, &mut buf).unwrap().to_vec();
    bytes.extend_from_slice(crsf_rc_frame(
        CRSF_TICKS_MID,
        CRSF_TICKS_MID,
        CRSF_TICKS_MID,
        CRSF_TICKS_MID,
        arm_high,
        false,
        &mut buf,
    ));
    bytes
}

#[derive(Debug, Clone, Copy)]
struct RecordedUdpStep {
    now_us: u64,
    mode: JointOutputMode,
    active_mask: u16,
    req_pos_rad: [f32; MAX_JOINTS],
    pos_rad: [f32; MAX_JOINTS],
    trq_nm: [f32; MAX_JOINTS],
}

struct MockMujocoServer {
    addr: SocketAddr,
    stop: Arc<AtomicBool>,
    log: Arc<Mutex<Vec<RecordedUdpStep>>>,
    join: Option<std::thread::JoinHandle<()>>,
}

impl MockMujocoServer {
    fn spawn(model: ActuatorModel, initial_pos: [f32; MAX_JOINTS]) -> Self {
        let socket = UdpSocket::bind(SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 0)).unwrap();
        socket
            .set_read_timeout(Some(Duration::from_millis(20)))
            .unwrap();
        let addr = socket.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = stop.clone();
        let log = Arc::new(Mutex::new(Vec::new()));
        let log_bg = log.clone();

        let join = std::thread::spawn(move || {
            let mut fixture = JointActuatorFixture::new(model, SPARSE_MASK_4DOF, initial_pos);
            let mut buf = [0u8; STEP_REQUEST_LEN + 16];
            while !stop_bg.load(Ordering::Relaxed) {
                let Ok((n, src)) = socket.recv_from(&mut buf) else {
                    continue;
                };
                let req = StepRequest::decode(&buf[..n]).expect("valid BBMJ request");
                assert_eq!(req.actuator_model, model);
                let cmd = req.to_command();
                let (sim_time_us, jt, imu) = fixture.step(&cmd, req.now_us, req.dt_us);
                log_bg.lock().unwrap().push(RecordedUdpStep {
                    now_us: req.now_us,
                    mode: req.mode,
                    active_mask: req.active_mask,
                    req_pos_rad: req.pos_rad,
                    pos_rad: jt.pos_rad,
                    trq_nm: jt.trq_nm,
                });
                let resp = StepResponse::from_feedback(req.step_seq, sim_time_us, &jt, &imu);
                socket.send_to(&resp.encode(), src).unwrap();
            }
        });

        Self {
            addr,
            stop,
            log,
            join: Some(join),
        }
    }

    fn steps(&self) -> Vec<RecordedUdpStep> {
        self.log.lock().unwrap().clone()
    }
}

impl Drop for MockMujocoServer {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

/// Runs the full closed-loop simulated joint-tracking and off-cycle companion-loss verification
/// for `(domain, actuator_model)`.
async fn run_closed_loop_legged_case(domain: VehicleDomain, actuator_model: ActuatorModel) {
    let mut initial_pos = [0.0f32; MAX_JOINTS];
    let mut q_belly_rest = [0.0f32; MAX_JOINTS];
    for (idx, q_def) in DISTINCT_Q_DEFAULT {
        initial_pos[idx] = q_def;
    }
    for (idx, q_rest) in DISTINCT_Q_BELLY_REST {
        q_belly_rest[idx] = q_rest;
    }

    let (active_vbus_rails, vbus_cutoff_mv) = match domain {
        VehicleDomain::Biped => (1, 10_200),
        VehicleDomain::Quadruped => (2, 15_300),
        _ => unreachable!(),
    };
    let sup_cfg = LeggedSupervisorConfig::new(
        domain,
        active_vbus_rails,
        vbus_cutoff_mv,
        SPARSE_MASK_4DOF,
        q_belly_rest,
        initial_pos,
        0.6,
        1.8,
        1.0,
        1.0,
    )
    .unwrap();

    let server = MockMujocoServer::spawn(actuator_model, initial_pos);
    let init_fixture = JointActuatorFixture::new(actuator_model, SPARSE_MASK_4DOF, initial_pos);
    let udp_plant = UdpJointPlant::new(
        SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 0),
        server.addr,
        actuator_model,
        Duration::from_millis(200),
        init_fixture.telemetry(0),
    )
    .unwrap();
    let mut node = VirtualReflexNode::with_joint_plant(
        domain,
        RcPolicy::Required,
        sup_cfg,
        Box::new(udp_plant),
    )
    .unwrap();

    // Advance 3 pre-start 1 kHz ticks so the 200 Hz JointBus schedule is intentionally offset
    // from the 20 ms (50 Hz) companion command phase, ensuring the >200 ms companion-kill timeout
    // lands off-cycle (tick_index % 5 != 0) from scheduled bus writes.
    let mut node_tick_idx: u64 = 0;
    for pre in 0..3u64 {
        let _ = node.step_1khz(MCU_OFFSET_US - 3_000 + pre * 1_000);
        node_tick_idx += 1;
    }

    let (companion_io, mut mcu_io) = tokio::io::duplex(32_768);
    let (comp_rx, comp_tx) = tokio::io::split(companion_io);
    let trunk_cfg = TrunkConfig {
        serial_port: "in-memory-mujoco-sitl".to_string(),
        baud_rate: 3_000_000,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(comp_rx, comp_tx, trunk_cfg).unwrap();
    let cmd_handle = handle.command_handle();

    let runner =
        PolicyRunner::from_onnx_path(bbpolicy_fixture("mlp_4dof.onnx"), sample_policy_config())
            .expect("load checked-in mlp_4dof.onnx fixture");
    let mut policy_sup = PolicySupervisor::new(runner, cmd_handle.clone());

    let mut rx_buf = [0u8; 2048];
    let mut mcu_tx = Vec::new();
    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

    let mut armed_at_ms: Option<u64> = None;
    let mut applied_policy_ticks: u32 = 0;
    let mut saw_active_joint_motion = false;
    let mut saw_per_axis_request_parity = false;
    let mut last_delivered_targets: Option<[f32; MAX_JOINTS]> = None;
    let mut last_active_measured_pos: Option<[f32; MAX_JOINTS]> = None;
    let mut saw_nonzero_moteus_torque = false;
    let mut companion_killed_at_ms: Option<u64> = None;
    let mut last_delivered_cmd: Option<CompanionCommand> = None;
    let mut crouch_start_mcu_us: Option<u64> = None;
    let mut crouch_start_tick_idx: Option<u64> = None;
    let mut crouch_start_q0: Option<[f32; MAX_JOINTS]> = None;
    let mut saw_midpoint_cosine_check = false;
    let mut supervisor_torque_off_mcu_us: Option<u64> = None;
    let mut plant_torque_off_mcu_us: Option<u64> = None;
    let mut restart_injected = false;
    let mut restart_refused_ticks: u32 = 0;

    for ms in 1..=2_400u64 {
        tokio::time::advance(Duration::from_millis(1)).await;
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }

        let now_c = handle.now_companion_us();
        let now_m = MCU_OFFSET_US + now_c;
        let killed = companion_killed_at_ms.is_some();

        // Drain companion -> MCU bytes while companion is alive.
        if !killed {
            while let Some(Ok(n)) = mcu_io.read(&mut rx_buf).now_or_never() {
                if n == 0 {
                    break;
                }
                node.feed_companion_bytes(now_m, &rx_buf[..n]);
                if let Some((_, cmd)) = node.last_command() {
                    last_delivered_cmd = Some(cmd);
                    if let CompanionMode::LeggedJointTargets(t) = cmd.mode {
                        last_delivered_targets = Some(t.pos_rad());
                    }
                }
            }
        }

        // Before arming: hold neutral HoldPosition once clock locks so RC-switch arming passes #85.
        let obs = handle.observe_state();
        if armed_at_ms.is_none()
            && obs.health.clock_locked
            && obs.telemetry.is_some()
            && obs.joint_telemetry.is_some()
        {
            let _ = cmd_handle.set_command_mode_at(now_c, CompanionMode::HoldPosition);
        }

        // 50 Hz safety-pilot RC (override off, centered sticks): low until neutral HoldPosition
        // is seen by the MCU, then arm high.
        if ms.is_multiple_of(20) {
            let arm_high = armed_at_ms.is_some() || node.last_command().is_some();
            node.feed_rc_bytes(now_m, &rc_burst_centered(arm_high));
        }

        // Once armed and companion is alive, run 50 Hz PolicySupervisor.
        if !killed && armed_at_ms.is_some() && ms.is_multiple_of(20) {
            let outcome = policy_sup.step_tick(Some(StampedTwist {
                rx_companion_us: now_c,
                twist: CommandedTwist {
                    vx_m_s: 0.4,
                    vy_m_s: -0.1,
                    yaw_rate_rad_s: 0.15,
                },
            }));
            if let PolicyTickOutcome::Applied { .. } = outcome {
                applied_policy_ticks += 1;
            }
        }

        // After post-fault disarm + plant TorqueOff, inject fresh returning companion targets
        // (without cycling RC arm low) to prove FaultLatchedTorqueOff refuses torque resume.
        if let Some(plant_off_us) = plant_torque_off_mcu_us
            && now_m >= plant_off_us + 20_000
            && !restart_injected
        {
            restart_injected = true;
            let resume_targets = LeggedJointTargets::from_physical(
                SPARSE_MASK_4DOF,
                &initial_pos,
                &[0.0; MAX_JOINTS],
                &[0.0; MAX_JOINTS],
                &[1.0; MAX_JOINTS],
                &[0.75; MAX_JOINTS],
            )
            .unwrap();
            let resume_cmd = CompanionFrame::Command(CompanionCommand {
                seq: 100_000,
                mcu_session_nonce: node.wire_trunk().session_nonce(),
                producer_mcu_us: now_m,
                source_age_us: 0,
                mode: CompanionMode::LeggedJointTargets(resume_targets),
            });
            node.feed_companion_bytes(
                now_m,
                encode_companion_frame(&resume_cmd, &mut wire_buf).unwrap(),
            );
        }

        let steps_before = server.steps().len();
        let (out, _env) = node.step_1khz(now_m);
        let cur_tick_idx = node_tick_idx;
        node_tick_idx += 1;
        let lo = node.last_legged_output().expect("legged supervisor active");

        if armed_at_ms.is_none() && out.armed {
            armed_at_ms = Some(ms);
        }

        // Check active simulated joint tracking and per-axis request parity while companion is alive.
        if !killed && lo.phase == LeggedPosturePhase::CompanionActive {
            let jt = node.joint_telemetry();
            last_active_measured_pos = Some(jt.pos_rad);
            if ACTIVE_JOINTS
                .iter()
                .all(|&i| (jt.pos_rad[i] - initial_pos[i]).abs() > 0.005)
                || ACTIVE_JOINTS
                    .iter()
                    .any(|&i| (jt.pos_rad[i] - initial_pos[i]).abs() > 0.01)
            {
                saw_active_joint_motion = true;
            }
            if let Some(delivered_pos) = last_delivered_targets {
                // Confirm distinct per-axis policy targets (so swapping axes 2 & 5 is distinguishable).
                assert!(
                    (delivered_pos[2] - delivered_pos[5]).abs() > 0.10,
                    "policy targets on axes 2 and 5 must stay distinct: {} vs {}",
                    delivered_pos[2],
                    delivered_pos[5]
                );
                let steps = server.steps();
                if steps.len() > steps_before {
                    let latest = *steps.last().unwrap();
                    assert_eq!(latest.mode, JointOutputMode::ImpedanceControl);
                    assert_eq!(latest.active_mask, SPARSE_MASK_4DOF);
                    let req_tol = match actuator_model {
                        ActuatorModel::Xl430PositionServo => {
                            (core::f32::consts::TAU / 4096.0) + 1e-4
                        }
                        ActuatorModel::MoteusFocImpedance => 1e-5,
                    };
                    for i in ACTIVE_JOINTS {
                        assert!(
                            (latest.req_pos_rad[i] - delivered_pos[i]).abs() <= req_tol,
                            "{domain:?} axis {i} UDP StepRequest pos {} drifted from delivered wire target {} (tol {req_tol})",
                            latest.req_pos_rad[i],
                            delivered_pos[i]
                        );
                    }
                    saw_per_axis_request_parity = true;
                }
            }
            match actuator_model {
                ActuatorModel::Xl430PositionServo => {
                    assert_eq!(jt.trq_nm, [0.0; MAX_JOINTS]);
                }
                ActuatorModel::MoteusFocImpedance => {
                    if ACTIVE_JOINTS.iter().any(|&i| jt.trq_nm[i].abs() > 0.05) {
                        saw_nonzero_moteus_torque = true;
                    }
                }
            }
        }

        // Trigger simulated companion kill once we have sustained active policy tracking and
        // confirm the latest delivered command's 201 ms timeout will land off-cycle (% 5 != 0).
        if companion_killed_at_ms.is_none()
            && applied_policy_ticks >= 20
            && saw_active_joint_motion
            && lo.phase == LeggedPosturePhase::CompanionActive
            && let Some(cmd) = last_delivered_cmd
        {
            // First 1 kHz tick where (now_m - producer_mcu_us) + source_age_us > 200_000 us.
            let remaining_budget_us = 200_001u64.saturating_sub(cmd.source_age_us);
            let first_expired_mcu_us = cmd.producer_mcu_us.saturating_add(remaining_budget_us);
            if first_expired_mcu_us > now_m {
                let delta_ticks = (first_expired_mcu_us - now_m).div_ceil(1_000);
                if !(cur_tick_idx + delta_ticks).is_multiple_of(5) {
                    companion_killed_at_ms = Some(ms);
                }
            }
        }

        // Track P1_CROUCH_SAFE onset, cosine ramp, supervisor TorqueOff at +700 ms, and next bus cycle.
        if killed && crouch_start_mcu_us.is_none() {
            if let LeggedPosturePhase::Crouching {
                start_us,
                lock_until_disarm,
            } = lo.phase
            {
                assert!(lock_until_disarm);
                assert_eq!(out.authority(), ControlAuthority::McuFailsafe);
                let cmd = last_delivered_cmd.unwrap();
                let source_age_us = (now_m - cmd.producer_mcu_us).saturating_add(cmd.source_age_us);
                assert!(
                    source_age_us > 200_000 && source_age_us <= 201_000,
                    "failsafe onset at total source age {source_age_us} us (producer_age={}, wire_source_age={})",
                    now_m - cmd.producer_mcu_us,
                    cmd.source_age_us
                );
                assert_ne!(
                    cur_tick_idx % 5,
                    0,
                    "crouch onset must land off-cycle from 200 Hz bus (tick_idx={cur_tick_idx})"
                );
                crouch_start_mcu_us = Some(start_us);
                crouch_start_tick_idx = Some(cur_tick_idx);
                let mut q0 = [0.0f32; MAX_JOINTS];
                for i in ACTIVE_JOINTS {
                    q0[i] = lo.command.targets[i].pos_rad;
                }
                crouch_start_q0 = Some(q0);
            }
        } else if let (Some(start_us), Some(q0)) = (crouch_start_mcu_us, crouch_start_q0) {
            let dt_us = now_m - start_us;
            if dt_us == 350_000 {
                // Independent cosine midpoint oracle: s(0.5) = 0.5 * (1 - cos(pi/2)) = 0.5.
                assert_eq!(lo.command.mode, JointOutputMode::ImpedanceControl);
                for i in ACTIVE_JOINTS {
                    let expected_mid = 0.5 * (q0[i] + q_belly_rest[i]);
                    assert!(
                        (lo.command.targets[i].pos_rad - expected_mid).abs() < 1e-4,
                        "joint {i} cosine midpoint mismatch: got {}, expected {expected_mid}",
                        lo.command.targets[i].pos_rad
                    );
                }
                saw_midpoint_cosine_check = true;
            } else if dt_us == LEGGED_CROUCH_DURATION_US {
                // Supervisor MUST request TorqueOff and disarm at exact crouch_start + 700 ms.
                assert_eq!(lo.phase, LeggedPosturePhase::FaultLatchedTorqueOff);
                assert_eq!(lo.command.mode, JointOutputMode::TorqueOff);
                assert!(!out.armed && !node.mux().is_armed());
                supervisor_torque_off_mcu_us = Some(now_m);
                // Because onset was off-cycle (tick_idx % 5 != 0), no 200 Hz bus step fired on this tick!
                assert_eq!(
                    server.steps().len(),
                    steps_before,
                    "off-cycle 700 ms tick must not coincide with a scheduled bus cycle"
                );
            }
        }

        // Detect first scheduled 200 Hz bus cycle delivering TorqueOff to the external UDP runner.
        if let Some(sup_off_us) = supervisor_torque_off_mcu_us
            && plant_torque_off_mcu_us.is_none()
        {
            let steps = server.steps();
            if steps.len() > steps_before {
                let latest = *steps.last().unwrap();
                assert_eq!(latest.mode, JointOutputMode::TorqueOff);
                assert_eq!(latest.active_mask, 0);
                let delivery_delay_us = latest.now_us - sup_off_us;
                assert!(
                    (1_000..=4_000).contains(&delivery_delay_us),
                    "off-cycle plant TorqueOff must arrive on next scheduled 200 Hz cycle (1..=4 ms), got {delivery_delay_us} us"
                );
                plant_torque_off_mcu_us = Some(latest.now_us);
            }
        }

        if restart_injected {
            assert!(!out.armed && !node.mux().is_armed());
            assert_eq!(lo.command.mode, JointOutputMode::TorqueOff);
            assert_eq!(lo.phase, LeggedPosturePhase::Disarmed);
            restart_refused_ticks += 1;
        }

        // Send MCU -> companion frames while companion is alive.
        mcu_tx.clear();
        node.poll_companion_tx(now_m, &mut mcu_tx);
        if !killed && !mcu_tx.is_empty() {
            mcu_io.write_all(&mcu_tx).await.unwrap();
            mcu_io.flush().await.unwrap();
        }
    }

    let _ = handle.shutdown().await;

    assert!(armed_at_ms.is_some(), "{domain:?} never armed");
    assert!(
        applied_policy_ticks >= 20,
        "{domain:?} applied only {applied_policy_ticks} policy ticks"
    );
    assert!(saw_active_joint_motion, "{domain:?} joints did not move");
    assert!(
        saw_per_axis_request_parity,
        "{domain:?} never verified per-axis UDP StepRequest parity"
    );
    // Verify per-axis simulated feedback remained within each axis's own physical tracking envelope
    // around its distinct q_default (allowing XL430 quantization and 50 Hz moving-target follower
    // lag) and stayed strictly closer to its own target than to swapped peer axis 2 <-> 5.
    let final_active_target = last_delivered_targets.expect("delivered policy targets");
    let final_active_pos = last_active_measured_pos.expect("active measured joint positions");
    let policy_cfg = sample_policy_config();
    let envelope_pad = match actuator_model {
        ActuatorModel::Xl430PositionServo => 0.12,
        ActuatorModel::MoteusFocImpedance => 0.05,
    };
    for i in ACTIVE_JOINTS {
        let max_dev = policy_cfg.action_scale[i] + envelope_pad;
        assert!(
            (final_active_pos[i] - policy_cfg.q_default_rad[i]).abs() <= max_dev,
            "{domain:?} active feedback on axis {i} ({}) drifted outside axis tracking envelope {} ± {max_dev}",
            final_active_pos[i],
            policy_cfg.q_default_rad[i]
        );
    }
    if actuator_model == ActuatorModel::MoteusFocImpedance {
        for i in ACTIVE_JOINTS {
            assert!(
                (final_active_pos[i] - final_active_target[i]).abs() < 0.06,
                "{domain:?} moteus feedback on axis {i} ({}) did not closely track delivered target {}",
                final_active_pos[i],
                final_active_target[i]
            );
        }
    }
    assert!(
        (final_active_pos[2] - final_active_target[2]).abs()
            < (final_active_pos[2] - final_active_target[5]).abs()
    );
    assert!(
        (final_active_pos[5] - final_active_target[5]).abs()
            < (final_active_pos[5] - final_active_target[2]).abs()
    );
    if actuator_model == ActuatorModel::MoteusFocImpedance {
        assert!(
            saw_nonzero_moteus_torque,
            "moteus must report non-zero applied torque under active tracking"
        );
    }
    assert!(companion_killed_at_ms.is_some(), "companion kill not armed");
    assert!(
        crouch_start_mcu_us.is_some() && crouch_start_tick_idx.is_some(),
        "P1_CROUCH_SAFE did not start"
    );
    assert!(saw_midpoint_cosine_check, "midpoint cosine check missed");
    assert!(
        supervisor_torque_off_mcu_us.is_some(),
        "supervisor did not disarm at +700 ms"
    );
    let plant_off_us = plant_torque_off_mcu_us.expect("UDP runner never received TorqueOff");

    // Verify simulated plant joints moved smoothly and substantially toward q_belly_rest during
    // the 700 ms overdamped cosine crouch (accounting for high-kd follower lag on moteus).
    let q0 = crouch_start_q0.unwrap();
    let steps = server.steps();
    let off_step = steps
        .iter()
        .find(|s| s.now_us == plant_off_us)
        .expect("recorded plant TorqueOff step");
    for i in ACTIVE_JOINTS {
        let initial_err = (q0[i] - q_belly_rest[i]).abs();
        let final_err = (off_step.pos_rad[i] - q_belly_rest[i]).abs();
        assert!(
            final_err < 0.15 && final_err < 0.25 * initial_err,
            "{domain:?} joint {i} did not converge toward q_belly_rest ({}) from {} during 700 ms crouch: got {} (final_err={final_err}, initial_err={initial_err})",
            q_belly_rest[i],
            q0[i],
            off_step.pos_rad[i]
        );
        if actuator_model == ActuatorModel::Xl430PositionServo {
            assert_eq!(off_step.trq_nm[i], 0.0);
        }
    }

    assert!(restart_injected && restart_refused_ticks >= 10);
    // Confirm post-restart bus steps kept sending TorqueOff to the external UDP runner.
    let tail_steps: Vec<_> = steps
        .iter()
        .filter(|s| s.now_us >= plant_off_us + 20_000)
        .collect();
    assert!(!tail_steps.is_empty());
    assert!(
        tail_steps
            .iter()
            .all(|s| s.mode == JointOutputMode::TorqueOff)
    );
}

// spec: sitl-physics / Packed lockstep loopback-UDP external `MuJoCo` stepper contract and closed-loop `bbpolicy` verification
#[tokio::test(start_paused = true)]
async fn closed_loop_50hz_bbpolicy_biped_xl430_and_off_cycle_companion_kill_crouch() {
    run_closed_loop_legged_case(VehicleDomain::Biped, ActuatorModel::Xl430PositionServo).await;
}

// spec: sitl-physics / Packed lockstep loopback-UDP external `MuJoCo` stepper contract and closed-loop `bbpolicy` verification
#[tokio::test(start_paused = true)]
async fn closed_loop_50hz_bbpolicy_quadruped_moteus_and_off_cycle_companion_kill_crouch() {
    run_closed_loop_legged_case(VehicleDomain::Quadruped, ActuatorModel::MoteusFocImpedance).await;
}

// spec: sitl-physics / `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
#[tokio::test(start_paused = true)]
async fn delayed_and_per_tick_tx_polls_with_split_reads_preserve_trunk_boot_epoch_and_clock_lock() {
    #[derive(Clone, Copy, Debug)]
    enum PollSchedule {
        PerTick,
        Periodic { period_ms: u64, phase_ms: u64 },
        SwitchAt100Ms { period_ms: u64, phase_ms: u64 },
    }

    let mut initial_pos = [0.0f32; MAX_JOINTS];
    for (idx, q) in DISTINCT_Q_DEFAULT {
        initial_pos[idx] = q;
    }
    let sup_cfg = LeggedSupervisorConfig::new(
        VehicleDomain::Biped,
        1,
        10_200,
        SPARSE_MASK_4DOF,
        initial_pos,
        initial_pos,
        0.6,
        1.8,
        1.0,
        1.0,
    )
    .unwrap();

    // PolicySupervisor joint freshness budget is 50 ms.
    const POLICY_SUPERVISOR_BUDGET_US: u64 = 50_000;

    let schedules = [
        PollSchedule::PerTick,
        PollSchedule::Periodic {
            period_ms: 5,
            phase_ms: 0,
        },
        PollSchedule::Periodic {
            period_ms: 5,
            phase_ms: 3,
        },
        PollSchedule::Periodic {
            period_ms: 10,
            phase_ms: 0,
        },
        PollSchedule::Periodic {
            period_ms: 10,
            phase_ms: 4,
        },
        PollSchedule::Periodic {
            period_ms: 20,
            phase_ms: 0,
        },
        PollSchedule::Periodic {
            period_ms: 20,
            phase_ms: 7,
        },
        PollSchedule::Periodic {
            period_ms: 20,
            phase_ms: 15,
        },
        PollSchedule::SwitchAt100Ms {
            period_ms: 5,
            phase_ms: 0,
        },
        PollSchedule::SwitchAt100Ms {
            period_ms: 10,
            phase_ms: 0,
        },
        PollSchedule::SwitchAt100Ms {
            period_ms: 20,
            phase_ms: 0,
        },
    ];

    for schedule in schedules {
        let server = MockMujocoServer::spawn(ActuatorModel::Xl430PositionServo, initial_pos);
        let init_fixture = JointActuatorFixture::new(
            ActuatorModel::Xl430PositionServo,
            SPARSE_MASK_4DOF,
            initial_pos,
        );
        let udp_plant = UdpJointPlant::new(
            SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 0),
            server.addr,
            ActuatorModel::Xl430PositionServo,
            Duration::from_millis(200),
            init_fixture.telemetry(0),
        )
        .unwrap();
        let mut node = VirtualReflexNode::with_joint_plant(
            VehicleDomain::Biped,
            RcPolicy::Required,
            sup_cfg,
            Box::new(udp_plant),
        )
        .unwrap();

        let (companion_io, mut mcu_io) = tokio::io::duplex(32_768);
        let (comp_rx, comp_tx) = tokio::io::split(companion_io);
        let trunk_cfg = TrunkConfig {
            serial_port: "in-memory-delayed-poll-sitl".to_string(),
            baud_rate: 3_000_000,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, trunk_cfg).unwrap();

        let mut rx_buf = [0u8; 2048];
        let mut mcu_tx = Vec::new();
        let mut locked_epoch: Option<u64> = None;
        let mut telem_uptimes: Vec<u64> = Vec::new();
        let mut joint_uptimes: Vec<u64> = Vec::new();
        let mut post_100ms_joints: u32 = 0;

        for ms in 1..=500u64 {
            tokio::time::advance(Duration::from_millis(1)).await;
            for _ in 0..4 {
                tokio::task::yield_now().await;
            }
            let now_c = handle.now_companion_us();
            let now_m = MCU_OFFSET_US + now_c;

            while let Some(Ok(n)) = mcu_io.read(&mut rx_buf).now_or_never() {
                if n == 0 {
                    break;
                }
                node.feed_companion_bytes(now_m, &rx_buf[..n]);
            }

            let _ = node.step_1khz(now_m);

            let should_poll = match schedule {
                PollSchedule::PerTick => true,
                PollSchedule::Periodic {
                    period_ms,
                    phase_ms,
                } => ms % period_ms == phase_ms,
                PollSchedule::SwitchAt100Ms {
                    period_ms,
                    phase_ms,
                } => ms <= 100 || ms % period_ms == phase_ms,
            };
            if should_poll {
                mcu_tx.clear();
                node.poll_companion_tx(now_m, &mut mcu_tx);
                // Deliver through split 7-byte chunks into real bbnav::trunk async reader.
                for chunk in mcu_tx.chunks(7) {
                    mcu_io.write_all(chunk).await.unwrap();
                    mcu_io.flush().await.unwrap();
                    tokio::task::yield_now().await;
                }
                for _ in 0..4 {
                    tokio::task::yield_now().await;
                }
            }

            let obs = handle.observe_state();
            if let Some((t, _)) = obs.telemetry
                && telem_uptimes.last().is_none_or(|&prev| t.uptime_us > prev)
            {
                telem_uptimes.push(t.uptime_us);
            }
            if let Some((jt, _)) = obs.joint_telemetry
                && joint_uptimes.last().is_none_or(|&prev| jt.uptime_us > prev)
            {
                joint_uptimes.push(jt.uptime_us);
                if ms > 100 {
                    post_100ms_joints += 1;
                }
            }

            if obs.health.clock_locked && obs.health.state == LinkHealthState::Healthy {
                match locked_epoch {
                    None => locked_epoch = Some(obs.boot_session_epoch),
                    Some(expected_epoch) => {
                        assert_eq!(
                            obs.boot_session_epoch, expected_epoch,
                            "schedule={schedule:?} at ms={ms}: spurious boot_session_epoch bump"
                        );
                    }
                }
            }
        }

        let final_obs = handle.observe_state();
        assert!(
            final_obs.health.clock_locked && final_obs.health.state == LinkHealthState::Healthy,
            "schedule={schedule:?}: trunk lost clock lock: {:?}",
            final_obs.health
        );
        assert!(locked_epoch.is_some());
        assert_eq!(Some(final_obs.boot_session_epoch), locked_epoch);
        assert!(
            telem_uptimes.len() >= 20,
            "schedule={schedule:?}: too few McuTelemetry frames ({})",
            telem_uptimes.len()
        );
        assert!(
            joint_uptimes.len() >= 20,
            "schedule={schedule:?}: too few JointTelemetry frames ({})",
            joint_uptimes.len()
        );
        assert!(
            post_100ms_joints >= 18,
            "schedule={schedule:?}: JointTelemetry starved after 100 ms ({post_100ms_joints})"
        );

        let max_telem_gap = telem_uptimes
            .windows(2)
            .map(|w| w[1] - w[0])
            .max()
            .unwrap_or(0);
        let max_joint_gap = joint_uptimes
            .windows(2)
            .map(|w| w[1] - w[0])
            .max()
            .unwrap_or(0);
        assert!(
            max_telem_gap <= POLICY_SUPERVISOR_BUDGET_US,
            "schedule={schedule:?}: McuTelemetry gap {max_telem_gap} us exceeded 50 ms budget"
        );
        assert!(
            max_joint_gap <= POLICY_SUPERVISOR_BUDGET_US,
            "schedule={schedule:?}: JointTelemetry gap {max_joint_gap} us exceeded 50 ms budget"
        );

        let _ = handle.shutdown().await;
    }
}

// spec: sitl-physics / `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
#[tokio::test(start_paused = true)]
async fn future_joint_plant_uptime_fails_closed_and_preserves_trunk_epoch_and_next_joint_frame() {
    #[derive(Debug)]
    struct FutureSpikePlant {
        active_mask: u16,
        spike_ticks: [u64; 2],
        step_index: u64,
        telemetry: bbcore::JointBusTelemetry,
    }

    impl bbcore::JointBus for FutureSpikePlant {
        type Error = bbsim::JointPlantError;

        fn write_command(&mut self, _cmd: &bbcore::JointBusCommand) -> Result<(), Self::Error> {
            Ok(())
        }

        fn read_telemetry(&mut self) -> Result<bbcore::JointBusTelemetry, Self::Error> {
            Ok(self.telemetry)
        }
    }

    impl bbsim::JointPlant for FutureSpikePlant {
        fn step_plant(
            &mut self,
            now_us: u64,
            _dt_us: u64,
        ) -> Result<bbsim::PlantImuState, bbsim::JointPlantError> {
            let idx = self.step_index;
            self.step_index += 1;
            let uptime_us = if self.spike_ticks.contains(&idx) {
                now_us + 1_000_000
            } else {
                now_us
            };
            self.telemetry = bbcore::JointBusTelemetry {
                uptime_us,
                active_mask: self.active_mask,
                pos_rad: [0.0; MAX_JOINTS],
                vel_rad_s: [0.0; MAX_JOINTS],
                trq_nm: [0.0; MAX_JOINTS],
                vbus_mv: [11_400, 0],
                temp_c: [30; MAX_JOINTS],
                fault: [0; MAX_JOINTS],
            };
            Ok(bbsim::PlantImuState::level_stationary(now_us))
        }
    }

    let mut initial_pos = [0.0f32; MAX_JOINTS];
    for (idx, q) in DISTINCT_Q_DEFAULT {
        initial_pos[idx] = q;
    }
    let sup_cfg = LeggedSupervisorConfig::new(
        VehicleDomain::Biped,
        1,
        10_200,
        SPARSE_MASK_4DOF,
        initial_pos,
        initial_pos,
        0.6,
        1.8,
        1.0,
        1.0,
    )
    .unwrap();

    // Inject future jt.uptime_us (+1_000_000 us) on bus step 1 (ms=6 -> 1_006_000 offset) and
    // again after ClockSync lock on bus step 21 (ms=106).
    let plant = FutureSpikePlant {
        active_mask: SPARSE_MASK_4DOF,
        spike_ticks: [1, 21],
        step_index: 0,
        telemetry: bbcore::JointBusTelemetry {
            uptime_us: 0,
            active_mask: SPARSE_MASK_4DOF,
            vbus_mv: [11_400, 0],
            ..bbcore::JointBusTelemetry::empty()
        },
    };
    let mut node = VirtualReflexNode::with_joint_plant(
        VehicleDomain::Biped,
        RcPolicy::Required,
        sup_cfg,
        Box::new(plant),
    )
    .unwrap();

    let (companion_io, mut mcu_io) = tokio::io::duplex(32_768);
    let (comp_rx, comp_tx) = tokio::io::split(companion_io);
    let trunk_cfg = TrunkConfig {
        serial_port: "in-memory-future-jt-sitl".to_string(),
        baud_rate: 3_000_000,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(comp_rx, comp_tx, trunk_cfg).unwrap();

    let mut rx_buf = [0u8; 2048];
    let mut mcu_tx = Vec::new();
    let mut locked_epoch: Option<u64> = None;
    let mut seen_jt_uptimes: Vec<u64> = Vec::new();
    let mut spike1_future_us = 0u64;
    let mut spike1_next_valid_us = 0u64;
    let mut spike2_future_us = 0u64;
    let mut spike2_next_valid_us = 0u64;

    for ms in 1..=250u64 {
        tokio::time::advance(Duration::from_millis(1)).await;
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        let now_c = handle.now_companion_us();
        let now_m = MCU_OFFSET_US + now_c;
        if ms == 6 {
            spike1_future_us = now_m + 1_000_000;
        } else if ms == 11 {
            spike1_next_valid_us = now_m;
        } else if ms == 106 {
            spike2_future_us = now_m + 1_000_000;
        } else if ms == 111 {
            spike2_next_valid_us = now_m;
        }

        while let Some(Ok(n)) = mcu_io.read(&mut rx_buf).now_or_never() {
            if n == 0 {
                break;
            }
            node.feed_companion_bytes(now_m, &rx_buf[..n]);
        }

        let _ = node.step_1khz(now_m);
        mcu_tx.clear();
        node.poll_companion_tx(now_m, &mut mcu_tx);
        for chunk in mcu_tx.chunks(7) {
            mcu_io.write_all(chunk).await.unwrap();
            mcu_io.flush().await.unwrap();
            tokio::task::yield_now().await;
        }
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }

        let obs = handle.observe_state();
        if let Some((jt, _)) = obs.joint_telemetry
            && seen_jt_uptimes.last() != Some(&jt.uptime_us)
        {
            assert_ne!(jt.uptime_us, spike1_future_us);
            assert_ne!(jt.uptime_us, spike2_future_us);
            seen_jt_uptimes.push(jt.uptime_us);
        }
        if obs.health.clock_locked && obs.health.state == LinkHealthState::Healthy {
            match locked_epoch {
                None => locked_epoch = Some(obs.boot_session_epoch),
                Some(expected) => assert_eq!(
                    obs.boot_session_epoch, expected,
                    "future jt.uptime_us caused spurious boot_session_epoch bump at ms={ms}"
                ),
            }
        }
    }

    let final_obs = handle.observe_state();
    assert!(
        final_obs.health.clock_locked && final_obs.health.state == LinkHealthState::Healthy,
        "trunk lost clock lock after future jt.uptime_us spike: {:?}",
        final_obs.health
    );
    assert!(locked_epoch.is_some());
    assert_eq!(Some(final_obs.boot_session_epoch), locked_epoch);
    assert!(
        seen_jt_uptimes.contains(&spike1_next_valid_us),
        "next valid JointTelemetry after 6 ms future spike ({spike1_next_valid_us}) was not delivered"
    );
    assert!(
        seen_jt_uptimes.contains(&spike2_next_valid_us),
        "next valid JointTelemetry after 106 ms future spike ({spike2_next_valid_us}) was not delivered"
    );

    let _ = handle.shutdown().await;
}

// spec: sitl-physics / `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
#[tokio::test(start_paused = true)]
async fn lagged_joint_samples_up_to_one_tick_deliver_bounded_feedback_across_delayed_trunk_polls() {
    #[derive(Debug)]
    struct LaggedPlant {
        active_mask: u16,
        lag_us: u64,
        telemetry: bbcore::JointBusTelemetry,
    }

    impl bbcore::JointBus for LaggedPlant {
        type Error = bbsim::JointPlantError;

        fn write_command(&mut self, _cmd: &bbcore::JointBusCommand) -> Result<(), Self::Error> {
            Ok(())
        }

        fn read_telemetry(&mut self) -> Result<bbcore::JointBusTelemetry, Self::Error> {
            Ok(self.telemetry)
        }
    }

    impl bbsim::JointPlant for LaggedPlant {
        fn step_plant(
            &mut self,
            now_us: u64,
            _dt_us: u64,
        ) -> Result<bbsim::PlantImuState, bbsim::JointPlantError> {
            self.telemetry = bbcore::JointBusTelemetry {
                uptime_us: now_us - self.lag_us,
                active_mask: self.active_mask,
                pos_rad: [0.0; MAX_JOINTS],
                vel_rad_s: [0.0; MAX_JOINTS],
                trq_nm: [0.0; MAX_JOINTS],
                vbus_mv: [11_400, 0],
                temp_c: [30; MAX_JOINTS],
                fault: [0; MAX_JOINTS],
            };
            Ok(bbsim::PlantImuState::level_stationary(now_us))
        }
    }

    #[derive(Clone, Copy, Debug)]
    enum LagPollSchedule {
        Periodic { period_ms: u64, phase_ms: u64 },
        SwitchAt100Ms { period_ms: u64, phase_ms: u64 },
    }

    let mut initial_pos = [0.0f32; MAX_JOINTS];
    for (idx, q) in DISTINCT_Q_DEFAULT {
        initial_pos[idx] = q;
    }
    let sup_cfg = LeggedSupervisorConfig::new(
        VehicleDomain::Biped,
        1,
        10_200,
        SPARSE_MASK_4DOF,
        initial_pos,
        initial_pos,
        0.6,
        1.8,
        1.0,
        1.0,
    )
    .unwrap();

    // Reviewer 3b exact repro (1 us lag at 5 ms polls) plus 1-tick (1_000 us) lag across 4/5/10/20
    // ms periodic and switch-at-100-ms schedules through real CompanionTrunkCore.
    let cases = [
        (
            1u64,
            LagPollSchedule::Periodic {
                period_ms: 5,
                phase_ms: 0,
            },
        ),
        (
            1u64,
            LagPollSchedule::Periodic {
                period_ms: 10,
                phase_ms: 0,
            },
        ),
        (
            1u64,
            LagPollSchedule::Periodic {
                period_ms: 20,
                phase_ms: 0,
            },
        ),
        (
            1u64,
            LagPollSchedule::SwitchAt100Ms {
                period_ms: 5,
                phase_ms: 0,
            },
        ),
        (
            1_000u64,
            LagPollSchedule::Periodic {
                period_ms: 4,
                phase_ms: 0,
            },
        ),
        (
            1_000u64,
            LagPollSchedule::Periodic {
                period_ms: 5,
                phase_ms: 0,
            },
        ),
        (
            1_000u64,
            LagPollSchedule::Periodic {
                period_ms: 20,
                phase_ms: 7,
            },
        ),
        (
            1_000u64,
            LagPollSchedule::SwitchAt100Ms {
                period_ms: 20,
                phase_ms: 0,
            },
        ),
    ];

    for (lag_us, schedule) in cases {
        let plant = LaggedPlant {
            active_mask: SPARSE_MASK_4DOF,
            lag_us,
            telemetry: bbcore::JointBusTelemetry {
                uptime_us: 0,
                active_mask: SPARSE_MASK_4DOF,
                vbus_mv: [11_400, 0],
                ..bbcore::JointBusTelemetry::empty()
            },
        };
        let mut node = VirtualReflexNode::with_joint_plant(
            VehicleDomain::Biped,
            RcPolicy::Required,
            sup_cfg,
            Box::new(plant),
        )
        .unwrap();

        let (companion_io, mut mcu_io) = tokio::io::duplex(32_768);
        let (comp_rx, comp_tx) = tokio::io::split(companion_io);
        let trunk_cfg = TrunkConfig {
            serial_port: "in-memory-lagged-poll-sitl".to_string(),
            baud_rate: 3_000_000,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, trunk_cfg).unwrap();

        let mut rx_buf = [0u8; 2048];
        let mut mcu_tx = Vec::new();
        let mut locked_epoch: Option<u64> = None;
        let mut joint_uptimes: Vec<u64> = Vec::new();
        let mut max_joint_age_us = 0u64;

        for ms in 1..=500u64 {
            tokio::time::advance(Duration::from_millis(1)).await;
            for _ in 0..4 {
                tokio::task::yield_now().await;
            }
            let now_c = handle.now_companion_us();
            let now_m = MCU_OFFSET_US + now_c;

            while let Some(Ok(n)) = mcu_io.read(&mut rx_buf).now_or_never() {
                if n == 0 {
                    break;
                }
                node.feed_companion_bytes(now_m, &rx_buf[..n]);
            }

            let _ = node.step_1khz(now_m);
            let should_poll = match schedule {
                LagPollSchedule::Periodic {
                    period_ms,
                    phase_ms,
                } => ms % period_ms == phase_ms,
                LagPollSchedule::SwitchAt100Ms {
                    period_ms,
                    phase_ms,
                } => ms <= 100 || ms % period_ms == phase_ms,
            };
            if should_poll {
                mcu_tx.clear();
                node.poll_companion_tx(now_m, &mut mcu_tx);
                for chunk in mcu_tx.chunks(7) {
                    mcu_io.write_all(chunk).await.unwrap();
                    mcu_io.flush().await.unwrap();
                    tokio::task::yield_now().await;
                }
                for _ in 0..4 {
                    tokio::task::yield_now().await;
                }
            }

            let obs = handle.observe_state();
            if let Some((jt, _)) = obs.joint_telemetry {
                if joint_uptimes.last().is_none_or(|&prev| jt.uptime_us > prev) {
                    joint_uptimes.push(jt.uptime_us);
                }
                if ms >= 25 {
                    max_joint_age_us = max_joint_age_us.max(now_m.saturating_sub(jt.uptime_us));
                }
            }
            if obs.health.clock_locked && obs.health.state == LinkHealthState::Healthy {
                match locked_epoch {
                    None => locked_epoch = Some(obs.boot_session_epoch),
                    Some(expected) => assert_eq!(
                        obs.boot_session_epoch, expected,
                        "lag_us={lag_us} schedule={schedule:?} at ms={ms}: epoch bump"
                    ),
                }
            }
        }

        let final_obs = handle.observe_state();
        assert!(
            final_obs.health.clock_locked && final_obs.health.state == LinkHealthState::Healthy,
            "lag_us={lag_us} schedule={schedule:?}: trunk lost lock: {:?}",
            final_obs.health
        );
        assert!(locked_epoch.is_some());
        assert_eq!(Some(final_obs.boot_session_epoch), locked_epoch);
        let period_ms = match schedule {
            LagPollSchedule::Periodic { period_ms, .. }
            | LagPollSchedule::SwitchAt100Ms { period_ms, .. } => period_ms,
        };
        let min_joints = (500 / period_ms.max(5)).saturating_sub(2) as usize;
        assert!(
            joint_uptimes.len() >= min_joints,
            "lag_us={lag_us} schedule={schedule:?}: got {} joint frames, expected >= {min_joints}",
            joint_uptimes.len()
        );
        let max_gap_us = joint_uptimes
            .windows(2)
            .map(|w| w[1] - w[0])
            .max()
            .unwrap_or(0);
        let bound_gap_us = period_ms.max(5) * 1_000 + 4_000;
        assert!(
            max_gap_us <= bound_gap_us,
            "lag_us={lag_us} schedule={schedule:?}: joint gap {max_gap_us} us > {bound_gap_us} us"
        );
        assert!(
            max_joint_age_us <= 29_000,
            "lag_us={lag_us} schedule={schedule:?}: joint age {max_joint_age_us} us > 29 ms"
        );

        let _ = handle.shutdown().await;
    }
}
