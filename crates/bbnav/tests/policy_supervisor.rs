// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::collections::{BTreeMap, BTreeSet};
use std::io::Cursor;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use bbnav::mcap_log::{
    McapRecorder, TOPIC_COMMAND, TOPIC_DROPS, TOPIC_HEALTH, TOPIC_POLICY_ACTION,
    TOPIC_POLICY_OBSERVATION, TOPIC_TELEMETRY, channel_specs, run_mcap_recorder,
    start_foxglove_live,
};
use bbnav::{
    CompanionTrunkCore, LinkHealthState, POLICY_FEEDBACK_BUDGET_US, PolicyActionTap,
    PolicyObservationTap, PolicySupervisor, PolicyTickOutcome, PolicyTickReject, StampedTwist,
    TrunkConfig, TrunkTapEvent, parse_trunk_args, resolve_twist, spawn_companion_trunk_io,
    start_trunk_policy, validate_feedback_at,
};
use bbpolicy::{CommandedTwist, PolicyConfig, PolicyError, PolicyRunner};
use bbwire::{
    CompanionCommand, CompanionMode, ControlAuthority, HelloFrame, ImuTelemetry, JointTelemetry,
    MAX_JOINTS, MAX_WIRE_FRAME_LEN, McuFrame, McuTelemetry, McuTrunkEndpoint, ParamLoadStatus,
    VehicleDomain, encode_mcu_frame,
};
use futures_util::{SinkExt, StreamExt};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::{broadcast, watch};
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

/// Computes an MCU monotonic timestamp aligned to a fixed offset above `handle.now_companion_us()`
/// so `ClockSync` converges cleanly against real wall-clock elapsed time on the duplex link.
fn mcu_now(base_offset_us: u64, handle: &bbnav::CompanionTrunkHandle) -> u64 {
    base_offset_us.saturating_add(handle.now_companion_us())
}

async fn pump_mcu_exchange(
    mcu_stream: &mut tokio::io::DuplexStream,
    endpoint: &mut McuTrunkEndpoint,
    base_offset_us: u64,
    handle: &bbnav::CompanionTrunkHandle,
    telem: McuTelemetry,
    jt: Option<JointTelemetry>,
    send_hello: bool,
) -> Vec<CompanionCommand> {
    let mut cmds = Vec::new();
    let mut rx_buf = [0u8; 512];
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];

    while let Ok(Ok(n)) =
        tokio::time::timeout(Duration::from_millis(5), mcu_stream.read(&mut rx_buf)).await
    {
        if n == 0 {
            break;
        }
        let now_mcu = mcu_now(base_offset_us, handle);
        let step = endpoint.ingest_rx_bytes(now_mcu, &rx_buf[..n]);
        if let Some((_, cmd)) = step.latest_command {
            cmds.push(cmd);
        }
        while let Ok(Some(pong_wire)) =
            endpoint.encode_next_pong(mcu_now(base_offset_us, handle), &mut wire)
        {
            mcu_stream.write_all(pong_wire).await.unwrap();
        }
    }

    if send_hello {
        let hello_wire = endpoint
            .encode_hello(mcu_now(base_offset_us, handle), &mut wire)
            .unwrap();
        mcu_stream.write_all(hello_wire).await.unwrap();
    }
    let telem_wire = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut wire).unwrap();
    mcu_stream.write_all(telem_wire).await.unwrap();
    if let Some(jt) = jt {
        let jt_wire = endpoint.encode_joint_telemetry(jt, &mut wire).unwrap();
        mcu_stream.write_all(jt_wire).await.unwrap();
    }
    mcu_stream.flush().await.unwrap();

    while let Ok(Ok(n)) =
        tokio::time::timeout(Duration::from_millis(5), mcu_stream.read(&mut rx_buf)).await
    {
        if n == 0 {
            break;
        }
        let now_mcu = mcu_now(base_offset_us, handle);
        let step = endpoint.ingest_rx_bytes(now_mcu, &rx_buf[..n]);
        if let Some((_, cmd)) = step.latest_command {
            cmds.push(cmd);
        }
        while let Ok(Some(pong_wire)) =
            endpoint.encode_next_pong(mcu_now(base_offset_us, handle), &mut wire)
        {
            mcu_stream.write_all(pong_wire).await.unwrap();
        }
    }
    cmds
}

async fn drain_mcu_commands(
    mcu_stream: &mut tokio::io::DuplexStream,
    endpoint: &mut McuTrunkEndpoint,
    base_offset_us: u64,
    handle: &bbnav::CompanionTrunkHandle,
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
                let now_mcu = mcu_now(base_offset_us, handle);
                let step = endpoint.ingest_rx_bytes(now_mcu, &rx_buf[..n]);
                if let Some((_, cmd)) = step.latest_command {
                    cmds.push(cmd);
                }
                while let Ok(Some(pong_wire)) =
                    endpoint.encode_next_pong(mcu_now(base_offset_us, handle), &mut wire)
                {
                    mcu_stream.write_all(pong_wire).await.unwrap();
                }
            }
            _ => {}
        }
    }
    cmds
}

async fn wait_for_locked_legged_trunk(
    mcu: &mut tokio::io::DuplexStream,
    endpoint: &mut McuTrunkEndpoint,
    base_offset_us: u64,
    handle: &bbnav::CompanionTrunkHandle,
    domain: VehicleDomain,
) {
    for i in 0..16 {
        let now_mcu = mcu_now(base_offset_us, handle);
        let telem = make_telem(
            now_mcu,
            now_mcu - 500,
            true,
            Some(domain),
            ParamLoadStatus::Loaded,
        );
        let jt = make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
        let _ = pump_mcu_exchange(
            mcu,
            endpoint,
            base_offset_us,
            handle,
            telem,
            Some(jt),
            i == 0,
        )
        .await;
        tokio::time::sleep(Duration::from_millis(8)).await;
        let obs = handle.observe_state();
        if obs.health.state == LinkHealthState::Healthy
            && obs.health.clock_locked
            && obs.telemetry.is_some()
            && obs.joint_telemetry.is_some()
        {
            return;
        }
    }
    panic!("trunk failed to lock ClockSync and receive legged telemetry");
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
    let offset = 900_000i64; // mcu_us = companion_us + 900_000
    let jt = make_jt(1_000_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);

    // 1. Common transit delay on an aligned telemetry/joint pair (72 ms held in transit):
    //    MCU stamped at 1_000_000 (companion 100_000), delivered at 172_000, evaluated at 175_000.
    let telem_aligned = make_telem(
        1_000_000,
        999_000,
        true,
        Some(VehicleDomain::Quadruped),
        ParamLoadStatus::Loaded,
    );
    assert_eq!(
        validate_feedback_at(175_000, offset, &telem_aligned, 172_000, &jt, 172_000),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    // Exact 50 ms boundary with common transit delay: IMU at MCU 999_000 (companion 99_000),
    // delivered at 148_000, evaluated at 149_000 -> age 50_000 exact -> Ok; 149_001 -> Err.
    let (src_transit, _) =
        validate_feedback_at(149_000, offset, &telem_aligned, 148_000, &jt, 148_000).unwrap();
    assert_eq!(src_transit, 99_000);
    assert_eq!(
        validate_feedback_at(149_001, offset, &telem_aligned, 148_000, &jt, 148_000),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 2. Split age boundary: 40 ms MCU sample age + 10 ms receipt elapsed = 50 ms exact -> OK; +1 us -> REJECT.
    let telem_40ms = make_telem(
        1_000_000,
        960_000,
        true,
        Some(VehicleDomain::Quadruped),
        ParamLoadStatus::Loaded,
    );
    let (src_split, _) =
        validate_feedback_at(110_000, offset, &telem_40ms, 100_000, &jt, 100_000).unwrap();
    assert_eq!(src_split, 60_000);
    assert_eq!(
        validate_feedback_at(110_001, offset, &telem_40ms, 100_000, &jt, 100_000),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(
        validate_feedback_at(140_000, offset, &telem_40ms, 100_000, &jt, 100_000),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 3. Ordering A (joint newer than telemetry, coalesced receipt):
    //    IMU at MCU 990_000, telem at 1_000_000, jt at 1_030_000, both arrive at companion 100_000.
    //    Even with offset = 900_000 (mapping IMU to 90_000), the cross-frame causal bound proves
    //    IMU is 40 ms older than jt => source <= 60_000! Exact 50 ms at 110_000 passes; 110_001 fails.
    let jt_newer_30ms = make_jt(1_030_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let telem_10ms_imu = make_telem(
        1_000_000,
        990_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let (src_order_a, _) = validate_feedback_at(
        110_000,
        930_000,
        &telem_10ms_imu,
        100_000,
        &jt_newer_30ms,
        100_000,
    )
    .unwrap();
    assert_eq!(src_order_a, 60_000);
    // Also verify causal receipt bound pulls source to 60_000 even if offset were 900_000:
    let (src_order_a_causal, _) = validate_feedback_at(
        110_000,
        offset,
        &telem_10ms_imu,
        100_000,
        &jt_newer_30ms,
        100_000,
    )
    .unwrap();
    assert_eq!(src_order_a_causal, 60_000);
    assert_eq!(
        validate_feedback_at(
            110_001,
            930_000,
            &telem_10ms_imu,
            100_000,
            &jt_newer_30ms,
            100_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 4. Ordering B (no double counting of overlapping intervals!):
    //    IMU sample and joint sample BOTH at MCU 970_000 (companion 70_000), joint received at 70_000,
    //    telemetry with MCU uptime 1_000_000 received at 100_000. At companion 100_000 both are 30 ms old!
    let telem_imu_970 = make_telem(
        1_000_000,
        970_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_970 = make_jt(970_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let (src_order_b, _) =
        validate_feedback_at(100_000, offset, &telem_imu_970, 100_000, &jt_970, 70_000).unwrap();
    assert_eq!(src_order_b, 70_000);
    // Exact 50 ms boundary at 120_000 passes; 120_001 fails.
    let (src_order_b_edge, _) =
        validate_feedback_at(120_000, offset, &telem_imu_970, 100_000, &jt_970, 70_000).unwrap();
    assert_eq!(src_order_b_edge, 70_000);
    assert_eq!(
        validate_feedback_at(120_001, offset, &telem_imu_970, 100_000, &jt_970, 70_000),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 5. Joint sample older than telemetry on MCU clock (coalesced at 100_000): 30 ms lag + 20 ms -> exact 50 ms.
    let telem_zero_lag = make_telem(
        1_000_000,
        1_000_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let (src_old_jt, _) =
        validate_feedback_at(120_000, offset, &telem_zero_lag, 100_000, &jt_970, 100_000).unwrap();
    assert_eq!(src_old_jt, 70_000);
    // Also verify causal receipt bound pulls jt source to 70_000 even if offset maps jt younger (90_000):
    let (src_old_jt_causal, _) =
        validate_feedback_at(120_000, 880_000, &telem_zero_lag, 100_000, &jt_970, 100_000).unwrap();
    assert_eq!(src_old_jt_causal, 70_000);
    assert_eq!(
        validate_feedback_at(120_001, offset, &telem_zero_lag, 100_000, &jt_970, 100_000),
        Err(PolicyTickReject::StaleJointTelemetry)
    );

    // 6. Exact jt_rx_elapsed_us == 50 ms passes, 50.001 ms fails (with aligned MCU clocks).
    let jt_1000 = make_jt(1_000_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let telem_1045 = make_telem(
        1_045_000,
        1_045_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let (src_jt_edge, _) =
        validate_feedback_at(150_000, offset, &telem_1045, 145_000, &jt_1000, 100_000).unwrap();
    assert_eq!(src_jt_edge, 100_000);
    assert_eq!(
        validate_feedback_at(150_001, offset, &telem_1045, 145_000, &jt_1000, 100_000),
        Err(PolicyTickReject::StaleJointTelemetry)
    );

    // 7. Equal MCU timestamp causal tightening: jt == imu_sample_mcu_us arrives earlier at 60_000
    //    while telem arrives at 100_000 -> imu_source_us <= 60_000 -> fails StaleOrInvalidImu at 110_001.
    assert_eq!(
        validate_feedback_at(110_001, offset, &telem_imu_970, 100_000, &jt_970, 60_000),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 8. Unrepresentable pre-epoch source (negative companion time) is REJECTED, never saturated to 0.
    assert_eq!(
        validate_feedback_at(20_000, 1_100_000, &telem_zero_lag, 20_000, &jt_1000, 20_000),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(
        validate_feedback_at(20_000, 990_000, &telem_40ms, 20_000, &jt_1000, 20_000),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(
        validate_feedback_at(20_000, 980_000, &telem_zero_lag, 20_000, &jt_970, 20_000),
        Err(PolicyTickReject::StaleJointTelemetry)
    );
    // Pre-epoch jt_mapped_us while imu_mapped_us is valid:
    let jt_pre_epoch = make_jt(970_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    assert_eq!(
        validate_feedback_at(
            30_000,
            980_000,
            &telem_zero_lag,
            25_000,
            &jt_pre_epoch,
            25_000
        ),
        Err(PolicyTickReject::StaleJointTelemetry)
    );
    // Pre-epoch imu_from_jt_bound_us:
    assert_eq!(
        validate_feedback_at(
            30_000,
            980_000,
            &telem_10ms_imu,
            25_000,
            &jt_newer_30ms,
            25_000
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 9. Future receipt timestamps rejected.
    assert_eq!(
        validate_feedback_at(99_999, offset, &telem_zero_lag, 100_000, &jt_1000, 99_999),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(
        validate_feedback_at(99_999, offset, &telem_zero_lag, 99_999, &jt_1000, 100_000),
        Err(PolicyTickReject::StaleJointTelemetry)
    );

    // 10. latest_read_ok == false, Unavailable, and non-legged domain rejected.
    let telem_cached = make_telem(
        1_000_000,
        999_000,
        false,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    assert_eq!(
        validate_feedback_at(101_000, offset, &telem_cached, 100_000, &jt, 100_000),
        Err(PolicyTickReject::ImuUnavailableOrReadFailed)
    );
    let telem_rover = make_telem(
        1_000_000,
        999_000,
        true,
        Some(VehicleDomain::Rover),
        ParamLoadStatus::Loaded,
    );
    assert_eq!(
        validate_feedback_at(101_000, offset, &telem_rover, 100_000, &jt, 100_000),
        Err(PolicyTickReject::NonLeggedOrUnloadedDomain)
    );

    // 11. Twist deadman boundaries: None -> ZERO, 300 ms -> twist, 300.001 ms -> ZERO, NaN/future -> InvalidTwist.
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
async fn duplex_policy_supervisor_stages_targets_and_fails_closed_on_transit_delay_split_age_delayed_inference_and_faults()
 {
    let (comp, mut mcu) = tokio::io::duplex(16_384);
    let (rx, tx) = tokio::io::split(comp);
    let cfg = TrunkConfig {
        ping_interval_us: 10_000,
        command_interval_us: 20_000,
        tap_capacity: None,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(rx, tx, cfg).unwrap();
    assert!(!handle.command_handle().has_tap());

    const BASE_OFFSET_US: u64 = 2_000_000;
    let mut endpoint = McuTrunkEndpoint::with_session_nonce(0xBEEF_0001);
    let runner =
        PolicyRunner::from_onnx_path(bbpolicy_fixture("mlp_4dof.onnx"), sample_policy_config())
            .unwrap();
    let mut supervisor = PolicySupervisor::new(runner, handle.command_handle());

    wait_for_locked_legged_trunk(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        VehicleDomain::Biped,
    )
    .await;

    // 1. Healthy tick with explicit 15 ms MCU IMU age: wire `source_age_us` must reflect >= 15 ms!
    let now_mcu = mcu_now(BASE_OFFSET_US, &handle);
    let telem_15ms = make_telem(
        now_mcu,
        now_mcu - 15_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_now = make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        telem_15ms,
        Some(jt_now),
        false,
    )
    .await;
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
        BASE_OFFSET_US,
        &handle,
        Duration::from_millis(60),
    )
    .await;
    let matched_cmd = wire_cmds
        .iter()
        .find(|c| c.mode == CompanionMode::LeggedJointTargets(expected_targets))
        .expect("expected LeggedJointTargets frame on duplex wire");
    assert!(
        matched_cmd.source_age_us >= 15_000,
        "wire source_age_us ({}) must reflect >= 15 ms original sample age",
        matched_cmd.source_age_us
    );
    assert!(supervisor.runner().prev_action().iter().any(|&v| v != 0.0));

    // 2. Common 72 ms transit delay on an aligned telemetry/joint pair in a locked duplex run:
    //    capture both frames at t0, hold them 72 ms WITHOUT advancing MCU Pong t3 past t0 (so
    //    boot_session_epoch stays unchanged and ClockSync stays locked), then deliver both
    //    together -> MUST reject via locked-clock age, reset prev_action, and emit ZERO targets!
    let epoch_before_hold = handle.observe_state().boot_session_epoch;
    let stale_mcu_ts = mcu_now(BASE_OFFSET_US, &handle);
    let held_telem = make_telem(
        stale_mcu_ts,
        stale_mcu_ts - 1_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let held_jt = make_jt(stale_mcu_ts, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    handle.clear_command_mode();
    tokio::time::sleep(Duration::from_millis(72)).await;
    // Deliver held frames directly without replying to Pongs first so boot_session_epoch is unchanged.
    {
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let t_wire = encode_mcu_frame(&McuFrame::Telemetry(held_telem), &mut wire)
            .unwrap()
            .to_vec();
        let j_wire = endpoint
            .encode_joint_telemetry(held_jt, &mut wire)
            .unwrap()
            .to_vec();
        mcu.write_all(&t_wire).await.unwrap();
        mcu.write_all(&j_wire).await.unwrap();
        mcu.flush().await.unwrap();
    }
    let wait_hold = Instant::now();
    while wait_hold.elapsed() < Duration::from_millis(50) {
        if handle
            .observe_state()
            .telemetry
            .is_some_and(|(t, _)| t.uptime_us == stale_mcu_ts)
            && handle
                .observe_state()
                .joint_telemetry
                .is_some_and(|(j, _)| j.uptime_us == stale_mcu_ts)
        {
            break;
        }
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    assert_eq!(
        handle.observe_state().boot_session_epoch,
        epoch_before_hold,
        "72 ms hold must test locked-clock transit delay without boot invalidation"
    );
    assert!(handle.observe_state().health.clock_locked);
    assert_eq!(
        supervisor.step_tick(None),
        PolicyTickOutcome::Rejected(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);
    let transit_cmds = drain_mcu_commands(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        Duration::from_millis(45),
    )
    .await;
    assert!(
        transit_cmds.is_empty(),
        "72 ms common transit delay must emit zero targets on wire, got {transit_cmds:?}"
    );

    // 3. Unconditional expired twist (> 300 ms old): advance past 310 ms companion uptime while
    //    keeping link/telemetry fresh, then ALWAYS assert zero twist AND wire LeggedJointTargets!
    while handle.now_companion_us() < 320_000 {
        let now_mcu = mcu_now(BASE_OFFSET_US, &handle);
        let t = make_telem(
            now_mcu,
            now_mcu - 500,
            true,
            Some(VehicleDomain::Biped),
            ParamLoadStatus::Loaded,
        );
        let j = make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
        let _ = pump_mcu_exchange(
            &mut mcu,
            &mut endpoint,
            BASE_OFFSET_US,
            &handle,
            t,
            Some(j),
            false,
        )
        .await;
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    let now_mcu = mcu_now(BASE_OFFSET_US, &handle);
    let t_exp = make_telem(
        now_mcu,
        now_mcu - 500,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let j_exp = make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        t_exp,
        Some(j_exp),
        false,
    )
    .await;
    let now_comp = handle.now_companion_us();
    assert!(
        now_comp >= 320_000,
        "expired-twist check must run unconditionally"
    );
    let expired_twist = StampedTwist {
        rx_companion_us: now_comp - 305_000,
        twist: CommandedTwist {
            vx_m_s: 1.0,
            vy_m_s: 0.5,
            yaw_rate_rad_s: -0.5,
        },
    };
    let exp_targets = match supervisor.step_tick(Some(expired_twist)) {
        PolicyTickOutcome::Applied { output, .. } => {
            assert_eq!(output.observation.twist_flu, [0.0, 0.0, 0.0]);
            output.targets
        }
        other => panic!("expired twist must zero twist and keep policy active, got {other:?}"),
    };
    let exp_cmds = drain_mcu_commands(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        Duration::from_millis(45),
    )
    .await;
    assert!(
        exp_cmds
            .iter()
            .any(|c| c.mode == CompanionMode::LeggedJointTargets(exp_targets)),
        "expected LeggedJointTargets on wire for expired twist"
    );

    // 4. Invalid supplied twist (NaN) fails closed and zeroes prev_action.
    let now_mcu = mcu_now(BASE_OFFSET_US, &handle);
    let t_bad_tw = make_telem(
        now_mcu,
        now_mcu - 500,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let j_bad_tw = make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        t_bad_tw,
        Some(j_bad_tw),
        false,
    )
    .await;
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
        BASE_OFFSET_US,
        &handle,
        Duration::from_millis(30),
    )
    .await;

    // 5. Split age failure (40 ms MCU sample age + 40 ms elapsed receipt time = 80 ms > 50 ms).
    let now_mcu = mcu_now(BASE_OFFSET_US, &handle);
    let telem_40ms = make_telem(
        now_mcu,
        now_mcu - 40_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_40 = make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        telem_40ms,
        Some(jt_40),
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
        BASE_OFFSET_US,
        &handle,
        Duration::from_millis(45),
    )
    .await;
    assert!(
        split_cmds.is_empty(),
        "split-age failure must emit zero targets on wire, got {split_cmds:?}"
    );

    // 6. Delayed inference pushing original feedback past 50 ms EVEN WHILE NEWER FRESH FRAMES ARRIVE!
    let now_mcu = mcu_now(BASE_OFFSET_US, &handle);
    let telem_20ms = make_telem(
        now_mcu,
        now_mcu - 20_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_20ms = make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        telem_20ms,
        Some(jt_20ms),
        false,
    )
    .await;
    let _ = drain_mcu_commands(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        Duration::from_millis(10),
    )
    .await;

    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    let newer_mcu_us = now_mcu + 35_000;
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
        std::thread::sleep(Duration::from_millis(40));
    });
    let mcu_tx = injector.await.unwrap();
    let mut mcu = mcu_rx.unsplit(mcu_tx);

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
        BASE_OFFSET_US,
        &handle,
        Duration::from_millis(45),
    )
    .await;
    assert!(
        delayed_cmds.is_empty(),
        "delayed inference must emit zero targets on wire, got {delayed_cmds:?}"
    );

    // 7. Active joint fault fails closed.
    let now_mcu = mcu_now(BASE_OFFSET_US, &handle);
    let mut fault = [0u8; MAX_JOINTS];
    fault[2] = 0x05;
    let telem_ok = make_telem(
        now_mcu,
        now_mcu - 500,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_fault = make_jt(now_mcu, SPARSE_MASK_4DOF, fault);
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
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

    // 8. MCU reboot invalidates boot session and fails closed.
    let mut rebooted_ep = McuTrunkEndpoint::with_session_nonce(0xCAFE_0002);
    let telem_reboot = make_telem(
        10_000,
        9_500,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut rebooted_ep,
        0,
        &handle,
        telem_reboot,
        None,
        true,
    )
    .await;
    tokio::time::sleep(Duration::from_millis(10)).await;
    assert!(matches!(
        supervisor.step_tick(None),
        PolicyTickOutcome::Rejected(_)
    ));
    assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);

    let _ = handle.shutdown().await;
}

// spec: policy-runner / 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn post_inference_faults_veto_staging_with_fresh_original_inputs() {
    #[derive(Clone, Copy)]
    enum MidInferFault {
        HealthyControl,
        ActiveJointFault,
        LostActiveMask,
        ImuReadFailed,
        DegenerateQuat,
        NonLeggedDomain,
    }

    for case in [
        MidInferFault::HealthyControl,
        MidInferFault::ActiveJointFault,
        MidInferFault::LostActiveMask,
        MidInferFault::ImuReadFailed,
        MidInferFault::DegenerateQuat,
        MidInferFault::NonLeggedDomain,
    ] {
        let (comp, mut mcu) = tokio::io::duplex(16_384);
        let (rx, tx) = tokio::io::split(comp);
        let cfg = TrunkConfig {
            ping_interval_us: 10_000,
            command_interval_us: 20_000,
            tap_capacity: None,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(rx, tx, cfg).unwrap();
        const BASE_OFFSET_US: u64 = 2_000_000;
        let mut endpoint = McuTrunkEndpoint::with_session_nonce(0x4455_0001);
        let runner =
            PolicyRunner::from_onnx_path(bbpolicy_fixture("mlp_4dof.onnx"), sample_policy_config())
                .unwrap();
        let mut supervisor = PolicySupervisor::new(runner, handle.command_handle());

        wait_for_locked_legged_trunk(
            &mut mcu,
            &mut endpoint,
            BASE_OFFSET_US,
            &handle,
            VehicleDomain::Quadruped,
        )
        .await;

        // Establish fresh entry feedback (< 5 ms old).
        let entry_mcu = mcu_now(BASE_OFFSET_US, &handle);
        let entry_telem = make_telem(
            entry_mcu,
            entry_mcu - 500,
            true,
            Some(VehicleDomain::Quadruped),
            ParamLoadStatus::Loaded,
        );
        let entry_jt = make_jt(entry_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
        let _ = pump_mcu_exchange(
            &mut mcu,
            &mut endpoint,
            BASE_OFFSET_US,
            &handle,
            entry_telem,
            Some(entry_jt),
            false,
        )
        .await;
        handle.clear_command_mode();
        let _ = drain_mcu_commands(
            &mut mcu,
            &mut endpoint,
            BASE_OFFSET_US,
            &handle,
            Duration::from_millis(10),
        )
        .await;

        // Build the newer frame to inject during the post-inference hook while original inputs stay < 20 ms old!
        let next_mcu = mcu_now(BASE_OFFSET_US, &handle) + 2_000;
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let mut inject_bytes = Vec::new();
        match case {
            MidInferFault::HealthyControl => {
                let t = make_telem(
                    next_mcu,
                    next_mcu - 200,
                    true,
                    Some(VehicleDomain::Quadruped),
                    ParamLoadStatus::Loaded,
                );
                let j = make_jt(next_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
                inject_bytes.extend_from_slice(
                    encode_mcu_frame(&McuFrame::Telemetry(t), &mut wire).unwrap(),
                );
                inject_bytes.extend_from_slice(
                    encode_mcu_frame(&McuFrame::JointTelemetry(j), &mut wire).unwrap(),
                );
            }
            MidInferFault::ActiveJointFault => {
                let mut fault = [0u8; MAX_JOINTS];
                fault[2] = 5;
                let j = make_jt(next_mcu, SPARSE_MASK_4DOF, fault);
                inject_bytes.extend_from_slice(
                    encode_mcu_frame(&McuFrame::JointTelemetry(j), &mut wire).unwrap(),
                );
            }
            MidInferFault::LostActiveMask => {
                let j = make_jt(next_mcu, SPARSE_MASK_4DOF & !(1 << 3), [0; MAX_JOINTS]);
                inject_bytes.extend_from_slice(
                    encode_mcu_frame(&McuFrame::JointTelemetry(j), &mut wire).unwrap(),
                );
            }
            MidInferFault::ImuReadFailed => {
                let t = make_telem(
                    next_mcu,
                    next_mcu - 200,
                    false,
                    Some(VehicleDomain::Quadruped),
                    ParamLoadStatus::Loaded,
                );
                inject_bytes.extend_from_slice(
                    encode_mcu_frame(&McuFrame::Telemetry(t), &mut wire).unwrap(),
                );
            }
            MidInferFault::DegenerateQuat => {
                let mut t = make_telem(
                    next_mcu,
                    next_mcu - 200,
                    true,
                    Some(VehicleDomain::Quadruped),
                    ParamLoadStatus::Loaded,
                );
                t.quat_wxyz = [0.0; 4];
                inject_bytes.extend_from_slice(
                    encode_mcu_frame(&McuFrame::Telemetry(t), &mut wire).unwrap(),
                );
            }
            MidInferFault::NonLeggedDomain => {
                let t = make_telem(
                    next_mcu,
                    next_mcu - 200,
                    true,
                    Some(VehicleDomain::Rover),
                    ParamLoadStatus::Loaded,
                );
                inject_bytes.extend_from_slice(
                    encode_mcu_frame(&McuFrame::Telemetry(t), &mut wire).unwrap(),
                );
            }
        }

        let (mcu_rx, mut mcu_tx) = tokio::io::split(mcu);
        let (trigger_tx, trigger_rx) = tokio::sync::oneshot::channel::<()>();
        let injector = tokio::spawn(async move {
            let _ = trigger_rx.await;
            mcu_tx.write_all(&inject_bytes).await.unwrap();
            mcu_tx.flush().await.unwrap();
            mcu_tx
        });

        let cmd_obs = handle.command_handle();
        let outcome = supervisor.step_tick_with_post_infer_hook(None, move || {
            let _ = trigger_tx.send(());
            let wait_start = Instant::now();
            while wait_start.elapsed() < Duration::from_millis(25) {
                let o = cmd_obs.observe_state();
                let seen_t = o.telemetry.is_some_and(|(t, _)| t.uptime_us == next_mcu);
                let seen_j = o
                    .joint_telemetry
                    .is_some_and(|(j, _)| j.uptime_us == next_mcu);
                if seen_t || seen_j {
                    break;
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        let mcu_tx = injector.await.unwrap();
        let mut mcu = mcu_rx.unsplit(mcu_tx);

        let wire_cmds = drain_mcu_commands(
            &mut mcu,
            &mut endpoint,
            BASE_OFFSET_US,
            &handle,
            Duration::from_millis(45),
        )
        .await;

        match case {
            MidInferFault::HealthyControl => {
                assert!(matches!(outcome, PolicyTickOutcome::Applied { .. }));
                assert!(supervisor.runner().prev_action().iter().any(|&v| v != 0.0));
                assert!(
                    wire_cmds
                        .iter()
                        .any(|c| matches!(c.mode, CompanionMode::LeggedJointTargets(_))),
                    "healthy control must transmit LeggedJointTargets"
                );
            }
            MidInferFault::ActiveJointFault => {
                assert_eq!(
                    outcome,
                    PolicyTickOutcome::Rejected(PolicyTickReject::Policy(
                        PolicyError::ActiveJointFault {
                            joint_index: 2,
                            fault_code: 5,
                        }
                    ))
                );
                assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);
                assert!(wire_cmds.is_empty());
            }
            MidInferFault::LostActiveMask => {
                assert_eq!(
                    outcome,
                    PolicyTickOutcome::Rejected(PolicyTickReject::Policy(
                        PolicyError::MissingActiveJoints {
                            expected: SPARSE_MASK_4DOF,
                            actual: SPARSE_MASK_4DOF & !(1 << 3),
                        }
                    ))
                );
                assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);
                assert!(wire_cmds.is_empty());
            }
            MidInferFault::ImuReadFailed => {
                assert_eq!(
                    outcome,
                    PolicyTickOutcome::Rejected(PolicyTickReject::ImuUnavailableOrReadFailed)
                );
                assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);
                assert!(wire_cmds.is_empty());
            }
            MidInferFault::DegenerateQuat => {
                assert_eq!(
                    outcome,
                    PolicyTickOutcome::Rejected(PolicyTickReject::Policy(
                        PolicyError::DegenerateQuaternion
                    ))
                );
                assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);
                assert!(wire_cmds.is_empty());
            }
            MidInferFault::NonLeggedDomain => {
                assert_eq!(
                    outcome,
                    PolicyTickOutcome::Rejected(PolicyTickReject::NonLeggedOrUnloadedDomain)
                );
                assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);
                assert!(wire_cmds.is_empty());
            }
        }
        let _ = handle.shutdown().await;
    }
}

// spec: policy-runner / 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn production_50hz_policy_task_emits_cadence_handles_wire_faults_and_stops_cleanly() {
    #[derive(Clone, Copy)]
    struct PeerMode {
        domain: VehicleDomain,
        latest_read_ok: bool,
        emit_joint: bool,
    }

    let dir = std::env::temp_dir().join(format!("bbnav-prod-policy-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let cfg_path = dir.join("policy_4dof.json");
    std::fs::write(
        &cfg_path,
        serde_json::to_string(&sample_policy_config()).unwrap(),
    )
    .unwrap();

    let (comp, mut mcu) = tokio::io::duplex(32_768);
    let (rx, tx) = tokio::io::split(comp);
    let trunk_cfg = TrunkConfig {
        ping_interval_us: 10_000,
        command_interval_us: 20_000,
        tap_capacity: None,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(rx, tx, trunk_cfg).unwrap();

    let policy_task =
        start_trunk_policy(&bbpolicy_fixture("mlp_4dof.onnx"), &cfg_path, &handle).unwrap();

    const BASE_OFFSET_US: u64 = 5_000_000;
    let peer_mode = Arc::new(Mutex::new(PeerMode {
        domain: VehicleDomain::Biped,
        latest_read_ok: true,
        emit_joint: true,
    }));
    let received_cmds: Arc<Mutex<Vec<(Instant, CompanionCommand)>>> =
        Arc::new(Mutex::new(Vec::new()));
    let (stop_peer_tx, mut stop_peer_rx) = watch::channel(false);

    let peer_mode_bg = Arc::clone(&peer_mode);
    let received_cmds_bg = Arc::clone(&received_cmds);
    let peer_cmd_handle = handle.command_handle();
    let peer_task = tokio::spawn(async move {
        let mut ep: McuTrunkEndpoint = McuTrunkEndpoint::with_session_nonce(0x7788_0001);
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let mut rx_buf = [0u8; 512];
        let mut ticker = tokio::time::interval(Duration::from_millis(5));
        let mut sent_hello = false;
        loop {
            tokio::select! {
                biased;
                res = stop_peer_rx.changed() => {
                    if res.is_err() || *stop_peer_rx.borrow_and_update() {
                        break;
                    }
                }
                read_res = mcu.read(&mut rx_buf) => {
                    let Ok(n) = read_res else { break };
                    if n == 0 { break; }
                    let now_mcu = BASE_OFFSET_US.saturating_add(peer_cmd_handle.now_companion_us());
                    let step = ep.ingest_rx_bytes(now_mcu, &rx_buf[..n]);
                    if let Some((_, cmd)) = step.latest_command {
                        received_cmds_bg.lock().unwrap().push((Instant::now(), cmd));
                    }
                    while let Ok(Some(pong)) = ep.encode_next_pong(
                        BASE_OFFSET_US.saturating_add(peer_cmd_handle.now_companion_us()),
                        &mut wire,
                    ) {
                        let _ = mcu.write_all(pong).await;
                    }
                    let _ = mcu.flush().await;
                }
                _ = ticker.tick() => {
                    let mode = *peer_mode_bg.lock().unwrap();
                    let now_mcu = BASE_OFFSET_US.saturating_add(peer_cmd_handle.now_companion_us());
                    if !sent_hello {
                        sent_hello = true;
                        let h = ep.encode_hello(now_mcu, &mut wire).unwrap();
                        let _ = mcu.write_all(h).await;
                    }
                    let t = make_telem(
                        now_mcu,
                        now_mcu - 500,
                        mode.latest_read_ok,
                        Some(mode.domain),
                        ParamLoadStatus::Loaded,
                    );
                    let tw = encode_mcu_frame(&McuFrame::Telemetry(t), &mut wire).unwrap();
                    let _ = mcu.write_all(tw).await;
                    if mode.emit_joint {
                        let j = make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
                        let jw = ep.encode_joint_telemetry(j, &mut wire).unwrap();
                        let _ = mcu.write_all(jw).await;
                    }
                    let _ = mcu.flush().await;
                }
            }
        }
    });

    // 1. Wait for >= 5 successive 50 Hz (20 ms) LeggedJointTargets commands on the duplex wire!
    let wait_start = Instant::now();
    while wait_start.elapsed() < Duration::from_secs(2) {
        if received_cmds.lock().unwrap().len() >= 5 {
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let steady: Vec<(Instant, CompanionCommand)> = received_cmds.lock().unwrap().clone();
    assert!(
        steady.len() >= 5,
        "expected >= 5 production 50 Hz commands, got {}",
        steady.len()
    );
    for (_, cmd) in &steady {
        assert!(matches!(cmd.mode, CompanionMode::LeggedJointTargets(_)));
        assert!(
            cmd.source_age_us <= 60_000,
            "fresh wire command source_age_us unexpectedly high: {}",
            cmd.source_age_us
        );
    }
    let span_ms = steady
        .last()
        .unwrap()
        .0
        .duration_since(steady.first().unwrap().0)
        .as_millis();
    let avg_period_ms = span_ms / ((steady.len() - 1) as u128);
    assert!(
        (10..=45).contains(&avg_period_ms),
        "expected ~20 ms (50 Hz) production cadence, observed avg {avg_period_ms} ms over {} cmds",
        steady.len()
    );

    // 2. Wire case A: failed IMU read (`latest_read_ok == false`) halts new commands!
    peer_mode.lock().unwrap().latest_read_ok = false;
    tokio::time::sleep(Duration::from_millis(60)).await;
    let count_after_settle = received_cmds.lock().unwrap().len();
    tokio::time::sleep(Duration::from_millis(90)).await;
    assert_eq!(
        received_cmds.lock().unwrap().len(),
        count_after_settle,
        "latest_read_ok == false must halt new LeggedJointTargets on wire"
    );

    // Recover and confirm commands resume.
    peer_mode.lock().unwrap().latest_read_ok = true;
    tokio::time::sleep(Duration::from_millis(80)).await;
    assert!(
        received_cmds.lock().unwrap().len() > count_after_settle,
        "commands must resume after IMU read recovers"
    );

    // 3. Wire case B: stale JointTelemetry (> 50 ms without JointTelemetry while McuTelemetry continues) halts commands!
    peer_mode.lock().unwrap().emit_joint = false;
    tokio::time::sleep(Duration::from_millis(95)).await;
    let count_after_stale_jt = received_cmds.lock().unwrap().len();
    tokio::time::sleep(Duration::from_millis(90)).await;
    assert_eq!(
        received_cmds.lock().unwrap().len(),
        count_after_stale_jt,
        "stale JointTelemetry must halt new LeggedJointTargets on wire"
    );

    // Recover and confirm commands resume.
    peer_mode.lock().unwrap().emit_joint = true;
    tokio::time::sleep(Duration::from_millis(80)).await;
    assert!(
        received_cmds.lock().unwrap().len() > count_after_stale_jt,
        "commands must resume after JointTelemetry recovers"
    );

    // 4. Wire case C: non-legged domain (Rover) halts new commands!
    peer_mode.lock().unwrap().domain = VehicleDomain::Rover;
    tokio::time::sleep(Duration::from_millis(60)).await;
    let count_after_rover = received_cmds.lock().unwrap().len();
    tokio::time::sleep(Duration::from_millis(90)).await;
    assert_eq!(
        received_cmds.lock().unwrap().len(),
        count_after_rover,
        "non-legged domain must halt new LeggedJointTargets on wire"
    );

    // Recover to Biped and confirm commands resume.
    peer_mode.lock().unwrap().domain = VehicleDomain::Biped;
    tokio::time::sleep(Duration::from_millis(80)).await;
    assert!(
        received_cmds.lock().unwrap().len() > count_after_rover,
        "commands must resume after returning to Biped"
    );

    // 5. Stopping the production policy task halts all LeggedJointTargets while trunk stays alive!
    policy_task.stop().await;
    tokio::time::sleep(Duration::from_millis(50)).await;
    let count_after_stop = received_cmds.lock().unwrap().len();
    tokio::time::sleep(Duration::from_millis(90)).await;
    assert_eq!(
        received_cmds.lock().unwrap().len(),
        count_after_stop,
        "policy_task.stop() must completely cease LeggedJointTargets emission"
    );

    let _ = stop_peer_tx.send(true);
    let _ = peer_task.await;
    let _ = handle.shutdown().await;
    std::fs::remove_dir_all(&dir).unwrap();
}

// spec: telemetry-mcap / Self-describing `/policy/observation` and `/policy/action` `.mcap` and Foxglove channels
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn policy_observations_actions_and_fail_closed_ticks_record_to_mcap_and_stream_on_foxglove() {
    // Verify the 4 existing channels preserve exact base topic names and `/companion/command`
    // retains its unchanged 9-property schema (no extra `legged_targets` field).
    let specs = channel_specs();
    let topics: Vec<&str> = specs.iter().map(|s| s.topic).collect();
    assert_eq!(
        topics,
        [
            TOPIC_TELEMETRY,
            TOPIC_COMMAND,
            TOPIC_HEALTH,
            TOPIC_DROPS,
            TOPIC_POLICY_OBSERVATION,
            TOPIC_POLICY_ACTION,
        ]
    );
    let cmd_schema: serde_json::Value = serde_json::from_slice(&specs[1].schema_json).unwrap();
    let cmd_props: BTreeSet<&str> = cmd_schema["properties"]
        .as_object()
        .unwrap()
        .keys()
        .map(String::as_str)
        .collect();
    let expected_cmd_props: BTreeSet<&str> = [
        "clock_offset_us",
        "mode",
        "producer_mcu_us",
        "seq",
        "source_age_us",
        "vx_m_s",
        "vy_m_s",
        "vz_m_s",
        "yaw_rate_rad_s",
    ]
    .into_iter()
    .collect();
    assert_eq!(cmd_props, expected_cmd_props);

    let (comp, mut mcu) = tokio::io::duplex(16_384);
    let (rx, tx) = tokio::io::split(comp);
    let cfg = TrunkConfig {
        ping_interval_us: 10_000,
        command_interval_us: 20_000,
        tap_capacity: Some(1024),
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(rx, tx, cfg).unwrap();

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

    const BASE_OFFSET_US: u64 = 3_000_000;
    let mut endpoint = McuTrunkEndpoint::with_session_nonce(0x1122_3344);
    wait_for_locked_legged_trunk(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        VehicleDomain::Quadruped,
    )
    .await;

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
        BASE_OFFSET_US,
        &handle,
        Duration::from_millis(50),
    )
    .await;

    let now_mcu = mcu_now(BASE_OFFSET_US, &handle);
    let telem2 = make_telem(
        now_mcu,
        now_mcu - 500,
        true,
        Some(VehicleDomain::Quadruped),
        ParamLoadStatus::Loaded,
    );
    let jt2 = make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let _ = pump_mcu_exchange(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        telem2,
        Some(jt2),
        false,
    )
    .await;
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
    assert!(obs_msgs[0]["reject_reason"].is_null());
    assert_eq!(obs_msgs[0]["active_mask"], u64::from(SPARSE_MASK_4DOF));
    assert_eq!(act_msgs[0]["applied"], true);
    assert!(act_msgs[0]["reject_reason"].is_null());
    assert_eq!(act_msgs[1]["applied"], false);
    assert_eq!(act_msgs[1]["reject_reason"], "non_finite_model_output");
    assert!(act_msgs[1]["raw_action"][2].is_null());

    // `/companion/command` records `mode == "LeggedJointTargets"` with exact unchanged base fields.
    let legged_cmd = cmd_msgs
        .iter()
        .find(|c| c["mode"] == "LeggedJointTargets")
        .expect("expected LeggedJointTargets on /companion/command");
    let keys: BTreeSet<&str> = legged_cmd
        .as_object()
        .unwrap()
        .keys()
        .map(String::as_str)
        .collect();
    assert_eq!(keys, expected_cmd_props);
}
