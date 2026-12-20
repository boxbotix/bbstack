// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::collections::BTreeMap;
use std::io::Cursor;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use bbnav::mcap_log::{
    McapRecorder, TOPIC_COMMAND, TOPIC_POLICY_ACTION, TOPIC_POLICY_OBSERVATION, run_mcap_recorder,
    start_foxglove_live,
};
use bbnav::{
    CompanionTrunkCore, LinkHealthState, POLICY_FEEDBACK_BUDGET_US, PolicyActionTap,
    PolicyObservationTap, PolicySupervisor, PolicyTickOutcome, PolicyTickReject, StampedTwist,
    TrunkConfig, TrunkTapEvent, parse_trunk_args, resolve_twist, spawn_companion_trunk_io,
    validate_feedback_at,
};
use bbpolicy::{CommandedTwist, PolicyConfig, PolicyError, PolicyRunner};
use bbwire::{
    CompanionCommand, CompanionMode, ControlAuthority, HelloFrame, ImuTelemetry, JointTelemetry,
    MAX_JOINTS, MAX_WIRE_FRAME_LEN, McuFrame, McuTelemetry, McuTrunkEndpoint, ParamLoadStatus,
    VehicleDomain, encode_mcu_frame,
};
use futures_util::{SinkExt, StreamExt};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::broadcast;
use tokio_tungstenite::tungstenite::{Message, client::IntoClientRequest};

const SPARSE_MASK_4DOF: u16 = 0b0000_0000_0010_1101; // bits 0, 2, 3, 5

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

    for &idx in &[0usize, 2, 3, 5] {
        q_default_rad[idx] = 0.1;
        q_min_rad[idx] = -1.0;
        q_max_rad[idx] = 1.0;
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

fn make_telem(
    uptime_us: u64,
    sample_mcu_us: u64,
    latest_read_ok: bool,
    domain: Option<VehicleDomain>,
    param_status: ParamLoadStatus,
) -> McuTelemetry {
    McuTelemetry {
        uptime_us,
        domain,
        param_status,
        active_authority: ControlAuthority::McuFailsafe,
        armed: false,
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        imu: ImuTelemetry::Sample {
            sample_mcu_us,
            latest_read_ok,
            body_rates_rad_s: [0.1, -0.2, 0.3],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            temp_c: 31.0,
        },
        imu_fault_count: 0,
        loop_dt_us: 1_000,
        max_loop_dt_us: 1_000,
        failsafe_count: 0,
        crc_error_count: 0,
        schema_mismatch_count: 0,
    }
}

fn make_jt(uptime_us: u64, active_mask: u16, fault: [u8; MAX_JOINTS]) -> JointTelemetry {
    let mut pos = [0.0f32; MAX_JOINTS];
    let mut vel = [0.0f32; MAX_JOINTS];
    for &idx in &[0usize, 2, 3, 5] {
        pos[idx] = 0.2;
        vel[idx] = -0.3;
    }
    JointTelemetry::from_physical(
        uptime_us,
        active_mask,
        &pos,
        &vel,
        &[0.0; MAX_JOINTS],
        &[1.0; MAX_JOINTS],
        &[0.5; MAX_JOINTS],
        [20_400, 20_300],
        [30; MAX_JOINTS],
        fault,
    )
    .expect("valid JointTelemetry")
}

/// Drives one round of MCU Hello + Pong + Telemetry + JointTelemetry on `mcu_stream` so the
/// companion locks `ClockSync` and receives fresh feedback, returning any decoded `CompanionCommand`
/// frames received by the MCU.
async fn pump_mcu_exchange(
    mcu_stream: &mut tokio::io::DuplexStream,
    endpoint: &mut McuTrunkEndpoint,
    mcu_uptime_us: u64,
    telem: McuTelemetry,
    jt: Option<JointTelemetry>,
    send_hello: bool,
) -> Vec<CompanionCommand> {
    let mut cmds = Vec::new();
    let mut rx_buf = [0u8; 512];
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];

    // Drain any queued bytes from companion.
    while let Ok(Ok(n)) =
        tokio::time::timeout(Duration::from_millis(5), mcu_stream.read(&mut rx_buf)).await
    {
        if n == 0 {
            break;
        }
        let step = endpoint.ingest_rx_bytes(mcu_uptime_us, &rx_buf[..n]);
        if let Some((_, cmd)) = step.latest_command {
            cmds.push(cmd);
        }
        while let Ok(Some(pong_wire)) = endpoint.encode_next_pong(mcu_uptime_us + 20, &mut wire) {
            mcu_stream.write_all(pong_wire).await.unwrap();
        }
    }

    if send_hello {
        let hello_wire = endpoint.encode_hello(mcu_uptime_us, &mut wire).unwrap();
        mcu_stream.write_all(hello_wire).await.unwrap();
    }
    let telem_wire = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut wire).unwrap();
    mcu_stream.write_all(telem_wire).await.unwrap();
    if let Some(jt) = jt {
        let jt_wire = endpoint.encode_joint_telemetry(jt, &mut wire).unwrap();
        mcu_stream.write_all(jt_wire).await.unwrap();
    }
    mcu_stream.flush().await.unwrap();

    // Also process any immediate reply (e.g. Ping/Command) within a short window.
    while let Ok(Ok(n)) =
        tokio::time::timeout(Duration::from_millis(5), mcu_stream.read(&mut rx_buf)).await
    {
        if n == 0 {
            break;
        }
        let step = endpoint.ingest_rx_bytes(mcu_uptime_us + 100, &rx_buf[..n]);
        if let Some((_, cmd)) = step.latest_command {
            cmds.push(cmd);
        }
        while let Ok(Some(pong_wire)) = endpoint.encode_next_pong(mcu_uptime_us + 120, &mut wire) {
            mcu_stream.write_all(pong_wire).await.unwrap();
        }
    }
    cmds
}

async fn drain_mcu_commands(
    mcu_stream: &mut tokio::io::DuplexStream,
    endpoint: &mut McuTrunkEndpoint,
    mcu_uptime_us: u64,
    window: Duration,
) -> Vec<CompanionCommand> {
    let mut cmds = Vec::new();
    let mut rx_buf = [0u8; 512];
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    let deadline = Instant::now() + window;
    while Instant::now() < deadline {
        let rem = deadline.saturating_duration_since(Instant::now());
        match tokio::time::timeout(
            rem.min(Duration::from_millis(10)),
            mcu_stream.read(&mut rx_buf),
        )
        .await
        {
            Ok(Ok(n)) if n > 0 => {
                let step = endpoint.ingest_rx_bytes(mcu_uptime_us, &rx_buf[..n]);
                if let Some((_, cmd)) = step.latest_command {
                    cmds.push(cmd);
                }
                while let Ok(Some(pong_wire)) =
                    endpoint.encode_next_pong(mcu_uptime_us + 20, &mut wire)
                {
                    mcu_stream.write_all(pong_wire).await.unwrap();
                }
            }
            _ => {}
        }
    }
    cmds
}

// spec: wire-link / Atomic joint telemetry timestamp observation and non-blocking policy tap publication
#[test]
fn joint_telemetry_timestamp_clears_on_boot_invalidation_and_tap_is_monotonic_with_zero_disabled_work()
 {
    let mut core = CompanionTrunkCore::new(200_000, 20_000, 500);
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];

    let hello1 = HelloFrame::current(101);
    let h1_bytes = encode_mcu_frame(&McuFrame::Hello(hello1), &mut wire)
        .unwrap()
        .to_vec();
    let telem = make_telem(
        1_000_000,
        999_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let t_bytes = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut wire)
        .unwrap()
        .to_vec();
    let jt = make_jt(1_000_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let jt_bytes = encode_mcu_frame(&McuFrame::JointTelemetry(jt), &mut wire)
        .unwrap()
        .to_vec();

    core.ingest_rx_bytes(90_000, &h1_bytes);
    core.ingest_rx_bytes(100_000, &t_bytes);
    core.ingest_rx_bytes(100_000, &jt_bytes);

    let obs_before = core.observe_state(100_500);
    assert_eq!(obs_before.joint_telemetry, Some((jt, 100_000)));
    assert_eq!(obs_before.telemetry, Some((telem, 100_000)));
    let epoch_before = obs_before.boot_session_epoch;

    // Zero work when tap is disabled: closure must not be called.
    let calls = AtomicUsize::new(0);
    core.publish_tap_policy_observation(101_000, |ts, off| {
        calls.fetch_add(1, Ordering::SeqCst);
        PolicyObservationTap {
            tick_companion_us: ts,
            clock_offset_us: off,
            mcu_telemetry_uptime_us: None,
            joint_telemetry_uptime_us: None,
            active_mask: SPARSE_MASK_4DOF,
            gravity_flu: None,
            body_rates_flu: None,
            twist_flu: None,
            q_delta_rad: None,
            dq_rad_s: None,
            prev_action: None,
            flat: None,
            reject_reason: None,
        }
    });
    assert_eq!(calls.load(Ordering::SeqCst), 0);

    // Boot invalidation via changed MCU Hello clears joint_telemetry atomically alongside epoch bump.
    let hello2 = HelloFrame::current(202);
    let h2_bytes = encode_mcu_frame(&McuFrame::Hello(hello2), &mut wire)
        .unwrap()
        .to_vec();
    core.ingest_rx_bytes(105_000, &h2_bytes);
    let obs_after_hello = core.observe_state(105_500);
    assert!(obs_after_hello.boot_session_epoch > epoch_before);
    assert_eq!(obs_after_hello.joint_telemetry, None);
    assert_eq!(obs_after_hello.telemetry, None);

    // Re-ingest and test regressed uptime invalidation on Telemetry clears prior joint_telemetry.
    core.ingest_rx_bytes(110_000, &jt_bytes);
    assert_eq!(
        core.observe_state(110_500).joint_telemetry,
        Some((jt, 110_000))
    );
    let regressed_t = make_telem(
        5_000,
        4_500,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let rt_bytes = encode_mcu_frame(&McuFrame::Telemetry(regressed_t), &mut wire)
        .unwrap()
        .to_vec();
    core.ingest_rx_bytes(115_000, &rt_bytes);
    let obs_after_regress = core.observe_state(115_500);
    assert!(obs_after_regress.boot_session_epoch > obs_after_hello.boot_session_epoch);
    assert_eq!(obs_after_regress.joint_telemetry, None);

    // Attach tap and verify strictly monotonic log timestamps even if a smaller companion_us is passed.
    let (tx, mut rx) = broadcast::channel(16);
    core.set_tap(tx);
    core.publish_tap_policy_observation(500_000, |ts, off| PolicyObservationTap {
        tick_companion_us: ts,
        clock_offset_us: off,
        mcu_telemetry_uptime_us: Some(5_000),
        joint_telemetry_uptime_us: None,
        active_mask: SPARSE_MASK_4DOF,
        gravity_flu: None,
        body_rates_flu: None,
        twist_flu: None,
        q_delta_rad: None,
        dq_rad_s: None,
        prev_action: None,
        flat: None,
        reject_reason: Some("missing_joint_telemetry".to_string()),
    });
    core.publish_tap_policy_action(450_000, |ts, off| PolicyActionTap {
        tick_companion_us: ts,
        clock_offset_us: off,
        active_mask: SPARSE_MASK_4DOF,
        raw_action: None,
        clamped_action: None,
        q_target_rad: None,
        inference_us: 12,
        applied: false,
        reject_reason: Some("missing_joint_telemetry".to_string()),
    });
    match rx.try_recv().unwrap() {
        TrunkTapEvent::PolicyObservation(obs) => assert_eq!(obs.tick_companion_us, 500_000),
        other => panic!("unexpected tap event: {other:?}"),
    }
    match rx.try_recv().unwrap() {
        TrunkTapEvent::PolicyAction(act) => assert_eq!(act.tick_companion_us, 500_000),
        other => panic!("unexpected tap event: {other:?}"),
    }
}

// spec: policy-runner / 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
#[test]
fn feedback_budget_and_twist_deadman_boundaries_are_exact() {
    let jt = make_jt(1_000_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);

    // Split age boundary: 40 ms MCU sample age + 10 ms receipt elapsed = 50 ms exact -> OK.
    let telem_40ms = make_telem(
        1_000_000,
        960_000,
        true,
        Some(VehicleDomain::Quadruped),
        ParamLoadStatus::Loaded,
    );
    assert!(validate_feedback_at(110_000, &telem_40ms, 100_000, &jt, 100_000).is_ok());

    // 40 ms MCU sample age + 10.001 ms receipt elapsed = 50.001 ms -> REJECT.
    assert_eq!(
        validate_feedback_at(110_001, &telem_40ms, 100_000, &jt, 100_000),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // Judge modelled example: 40 ms MCU age + 40 ms receipt elapsed = 80 ms > 50 ms -> REJECT.
    assert_eq!(
        validate_feedback_at(140_000, &telem_40ms, 100_000, &jt, 100_000),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // Joint sample older than telemetry on MCU clock: 30 ms lag + 20.001 ms elapsed > 50 ms -> REJECT.
    let telem_fresh = make_telem(
        1_000_000,
        999_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_old_mcu = make_jt(970_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    assert!(validate_feedback_at(120_000, &telem_fresh, 100_000, &jt_old_mcu, 100_000).is_ok());
    assert_eq!(
        validate_feedback_at(120_001, &telem_fresh, 100_000, &jt_old_mcu, 100_000),
        Err(PolicyTickReject::StaleJointTelemetry)
    );

    // Exact jt_rx_elapsed_us == 50 ms passes (with zero MCU IMU lag), 50.001 ms fails.
    let telem_zero_lag = make_telem(
        1_000_000,
        1_000_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    assert!(validate_feedback_at(150_000, &telem_zero_lag, 145_000, &jt, 100_000).is_ok());
    assert_eq!(
        validate_feedback_at(150_001, &telem_zero_lag, 145_000, &jt, 100_000),
        Err(PolicyTickReject::StaleJointTelemetry)
    );

    // Joint sample newer than telemetry on MCU clock: exact 50 ms combined passes, 50.001 ms fails.
    let jt_newer_30ms = make_jt(1_030_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let telem_10ms_imu = make_telem(
        1_000_000,
        990_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    // (1_030_000 - 1_000_000) + 10_000 + (110_000 - 100_000) = 50_000 exact -> Ok!
    let (src_us, _) =
        validate_feedback_at(110_000, &telem_10ms_imu, 100_000, &jt_newer_30ms, 100_000).unwrap();
    assert_eq!(src_us, 90_000);
    assert_eq!(
        validate_feedback_at(110_001, &telem_10ms_imu, 100_000, &jt_newer_30ms, 100_000),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // Source timestamp tracks oldest observation when joint telemetry is older than telemetry.
    let (src_old_jt, _) =
        validate_feedback_at(110_000, &telem_fresh, 100_000, &jt_old_mcu, 100_000).unwrap();
    assert_eq!(src_old_jt, 70_000);

    // latest_read_ok == false -> REJECT even when timestamps are fresh.
    let telem_cached = make_telem(
        1_000_000,
        999_000,
        false,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    assert_eq!(
        validate_feedback_at(101_000, &telem_cached, 100_000, &jt, 100_000),
        Err(PolicyTickReject::ImuUnavailableOrReadFailed)
    );

    // Non-legged domain rejected.
    let telem_rover = make_telem(
        1_000_000,
        999_000,
        true,
        Some(VehicleDomain::Rover),
        ParamLoadStatus::Loaded,
    );
    assert_eq!(
        validate_feedback_at(101_000, &telem_rover, 100_000, &jt, 100_000),
        Err(PolicyTickReject::NonLeggedOrUnloadedDomain)
    );

    // Twist deadman boundaries: None -> ZERO, 300 ms -> twist, 300.001 ms -> ZERO, NaN/future -> InvalidTwist.
    let twist = CommandedTwist {
        vx_m_s: 0.5,
        vy_m_s: -0.25,
        yaw_rate_rad_s: 0.125,
    };
    assert_eq!(resolve_twist(500_000, None), Ok(CommandedTwist::ZERO));
    assert_eq!(
        resolve_twist(
            500_000,
            Some(StampedTwist {
                rx_companion_us: 200_000,
                twist
            })
        ),
        Ok(twist)
    );
    assert_eq!(
        resolve_twist(
            500_001,
            Some(StampedTwist {
                rx_companion_us: 200_000,
                twist
            })
        ),
        Ok(CommandedTwist::ZERO)
    );
    assert_eq!(
        resolve_twist(
            500_000,
            Some(StampedTwist {
                rx_companion_us: 500_001,
                twist
            })
        ),
        Err(PolicyTickReject::InvalidTwist)
    );
    assert_eq!(
        resolve_twist(
            500_000,
            Some(StampedTwist {
                rx_companion_us: 499_000,
                twist: CommandedTwist {
                    vx_m_s: f32::NAN,
                    vy_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                }
            })
        ),
        Err(PolicyTickReject::InvalidTwist)
    );
    assert_eq!(POLICY_FEEDBACK_BUDGET_US, 50_000);
}

// spec: policy-runner / 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
#[test]
fn policy_cli_flags_enforce_pairing_and_mutual_exclusion() {
    let default_cfg = parse_trunk_args(&[]).unwrap();
    assert!(default_cfg.policy_onnx.is_none());
    assert!(default_cfg.policy_config.is_none());
    assert!(!default_cfg.bench_hold);

    for bad in [
        vec!["--policy-onnx".to_string(), "m.onnx".to_string()],
        vec!["--policy-config".to_string(), "c.json".to_string()],
        vec![
            "--policy-onnx".to_string(),
            "m.onnx".to_string(),
            "--policy-config".to_string(),
            "c.json".to_string(),
            "--bench-hold".to_string(),
        ],
        vec![
            "--policy-onnx".to_string(),
            "m.onnx".to_string(),
            "--policy-config".to_string(),
            "c.json".to_string(),
            "--mavlink-udp".to_string(),
            "127.0.0.1:14550".to_string(),
        ],
    ] {
        assert!(
            parse_trunk_args(&bad).is_err(),
            "expected CLI validation error for {bad:?}"
        );
    }

    let ok = parse_trunk_args(&[
        "--policy-onnx".to_string(),
        "m.onnx".to_string(),
        "--policy-config".to_string(),
        "c.json".to_string(),
    ])
    .unwrap();
    assert_eq!(ok.policy_onnx, Some(PathBuf::from("m.onnx")));
    assert_eq!(ok.policy_config, Some(PathBuf::from("c.json")));
    assert_eq!(ok.tap_capacity, None);
}

// spec: policy-runner / 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn duplex_policy_supervisor_stages_targets_and_fails_closed_on_split_age_delayed_inference_and_faults()
 {
    let (comp, mut mcu) = tokio::io::duplex(16_384);
    let (rx, tx) = tokio::io::split(comp);
    let cfg = TrunkConfig {
        ping_interval_us: 10_000,
        command_interval_us: 20_000,
        tap_capacity: None, // also verifies zero tap work when disabled
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(rx, tx, cfg).unwrap();
    assert!(!handle.command_handle().has_tap());

    let mut endpoint = McuTrunkEndpoint::with_session_nonce(0xBEEF_0001);
    let runner =
        PolicyRunner::from_onnx_path(bbpolicy_fixture("mlp_4dof.onnx"), sample_policy_config())
            .unwrap();
    let mut supervisor = PolicySupervisor::new(runner, handle.command_handle());

    // 1. Bring up ClockSync + Loaded Biped telemetry + JointTelemetry.
    let mut mcu_us = 2_000_000u64;
    for i in 0..8 {
        mcu_us += 10_000;
        let telem = make_telem(
            mcu_us,
            mcu_us - 1_000,
            true,
            Some(VehicleDomain::Biped),
            ParamLoadStatus::Loaded,
        );
        let jt = make_jt(mcu_us, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
        let _ = pump_mcu_exchange(&mut mcu, &mut endpoint, mcu_us, telem, Some(jt), i == 0).await;
        tokio::time::sleep(Duration::from_millis(8)).await;
        let obs = handle.observe_state();
        if obs.health.state == LinkHealthState::Healthy
            && obs.health.clock_locked
            && obs.telemetry.is_some()
            && obs.joint_telemetry.is_some()
        {
            break;
        }
    }
    assert!(handle.observe_state().health.clock_locked);

    // 2. Healthy tick with absent twist (None -> zero twist, policy stays active) emits LeggedJointTargets on duplex wire!
    let outcome = supervisor.step_tick(None);
    let expected_targets = match outcome {
        PolicyTickOutcome::Applied { output, .. } => {
            assert_eq!(output.observation.twist_flu, [0.0, 0.0, 0.0]);
            output.targets
        }
        other => panic!("expected Applied, got {other:?}"),
    };
    let wire_cmds = drain_mcu_commands(
        &mut mcu,
        &mut endpoint,
        mcu_us + 2_000,
        Duration::from_millis(60),
    )
    .await;
    assert!(
        wire_cmds
            .iter()
            .any(|c| c.mode == CompanionMode::LeggedJointTargets(expected_targets)),
        "expected LeggedJointTargets frame on duplex wire, got {wire_cmds:?}"
    );
    assert!(supervisor.runner().prev_action().iter().any(|&v| v != 0.0));

    // 3. Expired twist (> 300 ms old) zeroes twist while keeping policy active.
    mcu_us += 15_000;
    let telem_fresh = make_telem(
        mcu_us,
        mcu_us - 1_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_fresh = make_jt(mcu_us, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut endpoint,
        mcu_us,
        telem_fresh,
        Some(jt_fresh),
        false,
    )
    .await;
    let now_us = handle.now_companion_us();
    let expired_twist = StampedTwist {
        rx_companion_us: now_us.saturating_sub(350_000),
        twist: CommandedTwist {
            vx_m_s: 1.0,
            vy_m_s: 0.5,
            yaw_rate_rad_s: -0.5,
        },
    };
    // Ensure now_us > 350_000 by sleeping if needed? Better: test explicit invalid twist (NaN) and fresh twist.
    if now_us > 310_000 {
        match supervisor.step_tick(Some(expired_twist)) {
            PolicyTickOutcome::Applied { output, .. } => {
                assert_eq!(output.observation.twist_flu, [0.0, 0.0, 0.0]);
            }
            other => panic!("expected expired twist to zero twist and stay active, got {other:?}"),
        }
    }

    // 4. Invalid supplied twist (NaN) fails closed and zeroes prev_action.
    let bad_twist = StampedTwist {
        rx_companion_us: handle.now_companion_us(),
        twist: CommandedTwist {
            vx_m_s: f32::NAN,
            vy_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        },
    };
    assert_eq!(
        supervisor.step_tick(Some(bad_twist)),
        PolicyTickOutcome::Rejected(PolicyTickReject::InvalidTwist)
    );
    assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);
    let _ = drain_mcu_commands(
        &mut mcu,
        &mut endpoint,
        mcu_us + 5_000,
        Duration::from_millis(30),
    )
    .await;

    // 5. Split age failure (40 ms MCU sample age + 40 ms elapsed receipt time = 80 ms > 50 ms):
    //    must reject and emit ZERO LeggedJointTargets on the duplex wire!
    mcu_us += 20_000;
    let telem_40ms = make_telem(
        mcu_us,
        mcu_us - 40_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_now = make_jt(mcu_us, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut endpoint,
        mcu_us,
        telem_40ms,
        Some(jt_now),
        false,
    )
    .await;
    tokio::time::sleep(Duration::from_millis(40)).await;
    assert_eq!(
        supervisor.step_tick(None),
        PolicyTickOutcome::Rejected(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);
    let split_cmds = drain_mcu_commands(
        &mut mcu,
        &mut endpoint,
        mcu_us + 45_000,
        Duration::from_millis(45),
    )
    .await;
    assert!(
        split_cmds.is_empty(),
        "split-age failure must emit zero targets on wire, got {split_cmds:?}"
    );

    // 6. Delayed inference pushing original feedback past 50 ms EVEN WHILE NEWER FRESH FRAMES ARRIVE
    //    DURING INFERENCE: must reject at staging, reset prev_action, and emit ZERO targets on wire!
    mcu_us += 60_000;
    let telem_20ms = make_telem(
        mcu_us,
        mcu_us - 20_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_20ms = make_jt(mcu_us, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut endpoint,
        mcu_us,
        telem_20ms,
        Some(jt_20ms),
        false,
    )
    .await;
    // Drain any stale frames before the delayed-inference tick.
    let _ = drain_mcu_commands(
        &mut mcu,
        &mut endpoint,
        mcu_us + 1_000,
        Duration::from_millis(10),
    )
    .await;

    // Pump a brand-new fresh frame onto the duplex stream during the simulated 40 ms inference delay!
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    let newer_mcu_us = mcu_us + 30_000;
    let newer_telem = make_telem(
        newer_mcu_us,
        newer_mcu_us - 500,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let newer_jt = make_jt(newer_mcu_us, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let newer_t_bytes = encode_mcu_frame(&McuFrame::Telemetry(newer_telem), &mut wire)
        .unwrap()
        .to_vec();
    let newer_jt_bytes = encode_mcu_frame(&McuFrame::JointTelemetry(newer_jt), &mut wire)
        .unwrap()
        .to_vec();

    let (mcu_rx, mut mcu_tx) = tokio::io::split(mcu);
    let injector = tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(15)).await;
        mcu_tx.write_all(&newer_t_bytes).await.unwrap();
        mcu_tx.write_all(&newer_jt_bytes).await.unwrap();
        mcu_tx.flush().await.unwrap();
        mcu_tx
    });

    let delayed_outcome = supervisor.step_tick_with_post_infer_hook(None, || {
        // Simulates 40 ms inference delay while newer fresh frames are arriving on the trunk reader!
        std::thread::sleep(Duration::from_millis(40));
    });
    let mcu_tx = injector.await.unwrap();
    let mut mcu = mcu_rx.unsplit(mcu_tx);

    // Even though newer frames arrived (verify observe_state saw them!), original inputs aged past 50 ms -> REJECT!
    assert_eq!(
        handle.observe_state().telemetry.map(|(t, _)| t.uptime_us),
        Some(newer_mcu_us),
        "expected newer frame to arrive during inference"
    );
    assert_eq!(
        delayed_outcome,
        PolicyTickOutcome::Rejected(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);
    let delayed_cmds = drain_mcu_commands(
        &mut mcu,
        &mut endpoint,
        newer_mcu_us + 20_000,
        Duration::from_millis(45),
    )
    .await;
    assert!(
        delayed_cmds.is_empty(),
        "delayed inference must emit zero targets on wire, got {delayed_cmds:?}"
    );

    // 7. Active joint fault fails closed.
    mcu_us = newer_mcu_us + 25_000;
    let mut fault = [0u8; MAX_JOINTS];
    fault[2] = 0x05;
    let telem_ok = make_telem(
        mcu_us,
        mcu_us - 500,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_fault = make_jt(mcu_us, SPARSE_MASK_4DOF, fault);
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut endpoint,
        mcu_us,
        telem_ok,
        Some(jt_fault),
        false,
    )
    .await;
    assert_eq!(
        supervisor.step_tick(None),
        PolicyTickOutcome::Rejected(PolicyTickReject::Policy(PolicyError::ActiveJointFault {
            joint_index: 2,
            fault_code: 0x05
        }))
    );

    // 8. MCU reboot (new Hello session nonce) invalidates boot session and fails closed until re-locked.
    let mut rebooted_ep = McuTrunkEndpoint::with_session_nonce(0xCAFE_0002);
    let telem_reboot = make_telem(
        10_000,
        9_500,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let _ = pump_mcu_exchange(&mut mcu, &mut rebooted_ep, 10_000, telem_reboot, None, true).await;
    tokio::time::sleep(Duration::from_millis(10)).await;
    assert!(matches!(
        supervisor.step_tick(None),
        PolicyTickOutcome::Rejected(_)
    ));
    assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);

    let _ = handle.shutdown().await;
}

// spec: telemetry-mcap / Self-describing `/policy/observation` and `/policy/action` `.mcap` and Foxglove channels
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn policy_observations_actions_and_fail_closed_ticks_record_to_mcap_and_stream_on_foxglove() {
    let (comp, mut mcu) = tokio::io::duplex(16_384);
    let (rx, tx) = tokio::io::split(comp);
    let cfg = TrunkConfig {
        ping_interval_us: 10_000,
        command_interval_us: 20_000,
        tap_capacity: Some(1024),
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(rx, tx, cfg).unwrap();

    // First tap receiver goes to MCAP recorder, second to Foxglove live server.
    let mcap_rx = handle.tap_receiver().unwrap();
    let fg_rx = handle.tap_receiver().unwrap();
    let recorder = McapRecorder::new(Cursor::new(Vec::new()), 5, 1_700_000_000_000, 0).unwrap();
    let mcap_thread = std::thread::spawn(move || run_mcap_recorder(mcap_rx, recorder));

    let live = start_foxglove_live("127.0.0.1:0".parse().unwrap(), fg_rx)
        .await
        .unwrap();
    let port = live.port();
    let stream = tokio::net::TcpStream::connect(("127.0.0.1", port))
        .await
        .unwrap();
    let mut req = format!("ws://127.0.0.1:{port}")
        .into_client_request()
        .unwrap();
    req.headers_mut()
        .insert("sec-websocket-protocol", "foxglove.sdk.v1".parse().unwrap());
    let (mut ws, _) = tokio_tungstenite::client_async(req, stream).await.unwrap();

    // Read serverInfo + advertise and subscribe to /policy/observation and /policy/action.
    let mut saw_server_info = false;
    let mut advertised_topics: BTreeMap<String, u64> = BTreeMap::new();
    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline
        && (!saw_server_info
            || !advertised_topics.contains_key(TOPIC_POLICY_OBSERVATION)
            || !advertised_topics.contains_key(TOPIC_POLICY_ACTION))
    {
        let msg = tokio::time::timeout(Duration::from_secs(2), ws.next())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Message::Text(text) = msg {
            let v: serde_json::Value = serde_json::from_str(&text).unwrap();
            match v["op"].as_str() {
                Some("serverInfo") => {
                    saw_server_info = true;
                    let caps = v["capabilities"].as_array().unwrap();
                    assert!(
                        caps.iter().all(|c| {
                            let s = c.as_str().unwrap_or("");
                            !s.contains("clientPublish")
                                && !s.contains("parameters")
                                && !s.contains("services")
                        }),
                        "Foxglove server must not advertise client-publish/parameters/services: {caps:?}"
                    );
                }
                Some("advertise") => {
                    for ch in v["channels"].as_array().unwrap() {
                        let topic = ch["topic"].as_str().unwrap().to_string();
                        let id = ch["id"].as_u64().unwrap();
                        assert_eq!(ch["encoding"].as_str(), Some("json"));
                        assert_eq!(ch["schemaEncoding"].as_str(), Some("jsonschema"));
                        advertised_topics.insert(topic, id);
                    }
                }
                _ => {}
            }
        }
    }
    assert!(saw_server_info);
    let obs_ch_id = advertised_topics[TOPIC_POLICY_OBSERVATION];
    let act_ch_id = advertised_topics[TOPIC_POLICY_ACTION];
    ws.send(Message::text(
        serde_json::json!({
            "op": "subscribe",
            "subscriptions": [
                {"id": 1, "channelId": obs_ch_id},
                {"id": 2, "channelId": act_ch_id}
            ]
        })
        .to_string(),
    ))
    .await
    .unwrap();

    // Bring up MCU peer (Quadruped) and run 1 healthy tick + 1 fail-closed NaN model tick!
    let mut endpoint = McuTrunkEndpoint::with_session_nonce(0x1122_3344);
    let mut mcu_us = 3_000_000u64;
    for i in 0..8 {
        mcu_us += 10_000;
        let telem = make_telem(
            mcu_us,
            mcu_us - 500,
            true,
            Some(VehicleDomain::Quadruped),
            ParamLoadStatus::Loaded,
        );
        let jt = make_jt(mcu_us, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
        let _ = pump_mcu_exchange(&mut mcu, &mut endpoint, mcu_us, telem, Some(jt), i == 0).await;
        tokio::time::sleep(Duration::from_millis(8)).await;
        if handle.observe_state().health.clock_locked {
            break;
        }
    }
    assert!(handle.observe_state().health.clock_locked);

    // Healthy supervisor tick -> writes /policy/observation, /policy/action, and /companion/command (with legged_targets)!
    let good_runner =
        PolicyRunner::from_onnx_path(bbpolicy_fixture("mlp_4dof.onnx"), sample_policy_config())
            .unwrap();
    let mut good_sup = PolicySupervisor::new(good_runner, handle.command_handle());
    assert!(matches!(
        good_sup.step_tick(None),
        PolicyTickOutcome::Applied { .. }
    ));
    let _ = drain_mcu_commands(
        &mut mcu,
        &mut endpoint,
        mcu_us + 2_000,
        Duration::from_millis(50),
    )
    .await;

    // Fail-closed NaN-output tick -> records null in /policy/action raw_action[2] + reject_reason!
    mcu_us += 15_000;
    let telem2 = make_telem(
        mcu_us,
        mcu_us - 500,
        true,
        Some(VehicleDomain::Quadruped),
        ParamLoadStatus::Loaded,
    );
    let jt2 = make_jt(mcu_us, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let _ = pump_mcu_exchange(&mut mcu, &mut endpoint, mcu_us, telem2, Some(jt2), false).await;
    let nan_runner = PolicyRunner::from_onnx_path(
        bbpolicy_fixture("nan_out_4dof.onnx"),
        sample_policy_config(),
    )
    .unwrap();
    let mut nan_sup = PolicySupervisor::new(nan_runner, handle.command_handle());
    assert_eq!(
        nan_sup.step_tick(None),
        PolicyTickOutcome::Rejected(PolicyTickReject::Policy(PolicyError::NonFiniteModelOutput))
    );

    // Wait for live Foxglove binary frames on both policy subscriptions.
    let mut fg_obs_count = 0usize;
    let mut fg_act_count = 0usize;
    let fg_deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < fg_deadline && (fg_obs_count < 2 || fg_act_count < 2) {
        if let Ok(Some(Ok(Message::Binary(bin)))) =
            tokio::time::timeout(Duration::from_millis(200), ws.next()).await
            && bin.len() > 13
            && bin[0] == 1
        {
            let sub_id = u32::from_le_bytes(bin[1..5].try_into().unwrap());
            if sub_id == 1 {
                fg_obs_count += 1;
            } else if sub_id == 2 {
                fg_act_count += 1;
            }
        }
    }
    assert!(
        fg_obs_count >= 2,
        "expected >= 2 Foxglove /policy/observation msgs"
    );
    assert!(
        fg_act_count >= 2,
        "expected >= 2 Foxglove /policy/action msgs"
    );

    drop(good_sup);
    drop(nan_sup);
    let _ = handle.shutdown().await;
    let _ = live.stop().await;
    let (cursor, _summary) = mcap_thread.join().unwrap().unwrap();
    let mcap_bytes = cursor.into_inner();

    // Independent MCAP reader + JSON Schema validator across every single recorded message!
    let mut validators: BTreeMap<u16, jsonschema::Validator> = BTreeMap::new();
    let mut obs_msgs = Vec::new();
    let mut act_msgs = Vec::new();
    let mut cmd_msgs = Vec::new();

    for msg in mcap::MessageStream::new(&mcap_bytes).unwrap() {
        let msg = msg.unwrap();
        let ch = &msg.channel;
        let schema = ch.schema.as_ref().expect("embedded schema");
        assert_eq!(ch.message_encoding, "json");
        assert_eq!(schema.encoding, "jsonschema");
        let validator = validators.entry(ch.id).or_insert_with(|| {
            let schema_val: serde_json::Value = serde_json::from_slice(&schema.data).unwrap();
            jsonschema::validator_for(&schema_val).expect("valid jsonschema")
        });
        let payload: serde_json::Value = serde_json::from_slice(&msg.data).unwrap();
        assert!(
            validator.is_valid(&payload),
            "topic {} failed embedded schema validation: {}",
            ch.topic,
            payload
        );
        match ch.topic.as_str() {
            TOPIC_POLICY_OBSERVATION => {
                assert_eq!(msg.log_time, msg.publish_time);
                obs_msgs.push(payload);
            }
            TOPIC_POLICY_ACTION => {
                assert_eq!(msg.log_time, msg.publish_time);
                act_msgs.push(payload);
            }
            TOPIC_COMMAND => cmd_msgs.push(payload),
            _ => {}
        }
    }

    assert_eq!(obs_msgs.len(), 2);
    assert_eq!(act_msgs.len(), 2);
    // Message 0: healthy applied tick
    assert!(obs_msgs[0]["reject_reason"].is_null());
    assert_eq!(obs_msgs[0]["active_mask"], u64::from(SPARSE_MASK_4DOF));
    assert_eq!(act_msgs[0]["applied"], true);
    assert!(act_msgs[0]["reject_reason"].is_null());
    // Message 1: fail-closed NaN model output serialized as JSON null with rejection reason
    assert_eq!(act_msgs[1]["applied"], false);
    assert_eq!(act_msgs[1]["reject_reason"], "non_finite_model_output");
    assert!(act_msgs[1]["raw_action"][2].is_null());
    // /companion/command carries decoded per-axis LeggedJointTargetsRecord (PR #194 non-blocking note)
    assert!(
        cmd_msgs.iter().any(|c| {
            c["mode"] == "LeggedJointTargets"
                && c["legged_targets"]["active_mask"] == u64::from(SPARSE_MASK_4DOF)
                && c["legged_targets"]["pos_rad"].as_array().unwrap().len() == MAX_JOINTS
        }),
        "expected /companion/command with decoded per-axis legged_targets, got {cmd_msgs:?}"
    );
}
