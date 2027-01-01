// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::collections::{BTreeMap, BTreeSet};
use std::io::Cursor;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use bbnav::mcap_log::{
    McapRecorder, TOPIC_COMMAND, TOPIC_DROPS, TOPIC_HEALTH, TOPIC_JOINT_TELEMETRY,
    TOPIC_POLICY_ACTION, TOPIC_POLICY_OBSERVATION, TOPIC_TELEMETRY, channel_specs,
    run_mcap_recorder, start_foxglove_live,
};
use bbnav::{
    ClockSyncBounds, CompanionTrunkCore, JointClockDomain, LinkHealthState,
    POLICY_FEEDBACK_BUDGET_US, PolicyActionTap, PolicyObservationTap, PolicySupervisor,
    PolicyTickOutcome, PolicyTickReject, StampedTwist, TrunkConfig, TrunkHealthSnapshot,
    TrunkStateObservation, TrunkTapEvent, parse_trunk_args, resolve_twist,
    spawn_companion_trunk_io, start_trunk_policy, validate_feedback_at,
};
use bbpolicy::{CommandedTwist, PolicyConfig, PolicyError, PolicyRunner};
use bbwire::{
    CLOCK_DRIFT_GUARD_US, CompanionCommand, CompanionFrame, CompanionMode, ControlAuthority,
    HelloFrame, ImuTelemetry, JointTelemetry, MAX_JOINTS, MAX_WIRE_FRAME_LEN, McuFrame,
    McuTelemetry, McuTrunkEndpoint, ParamLoadStatus, PongFrame, VehicleDomain,
    decode_companion_frame, encode_companion_frame, encode_mcu_frame,
};
use futures_util::{FutureExt, SinkExt, StreamExt};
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
        arm_blockers: 0,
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

/// Returns `true` iff `obs` satisfies every peer-health and clock-lock precondition required by
/// [`PolicySupervisor`] (`clock_sync_bounds`, `Healthy`, `clock_locked`, `peer_build_id`, open transport).
fn is_healthy_locked_peer(obs: &TrunkStateObservation) -> bool {
    obs.clock_sync_bounds.is_some()
        && obs.health.state == LinkHealthState::Healthy
        && obs.health.clock_locked
        && obs.health.peer_build_id.is_some()
        && !obs.health.transport_closed
}

/// Returns `true` iff `obs` reflects the exact stamped `McuTelemetry` uptime and, when requested,
/// the exact stamped `JointTelemetry` uptime.
fn observed_exact_feedback(
    obs: &TrunkStateObservation,
    expected_telem_uptime_us: u64,
    expected_jt_uptime_us: Option<u64>,
) -> bool {
    let telem_ok = obs
        .telemetry
        .is_some_and(|(t, _)| t.uptime_us == expected_telem_uptime_us);
    let jt_ok = expected_jt_uptime_us.is_none_or(|jt_up| {
        obs.joint_telemetry
            .is_some_and(|(j, _)| j.uptime_us == jt_up)
    });
    telem_ok && jt_ok
}

/// Advances `raw_mcu_us` strictly past any telemetry/joint-telemetry uptime already observed in
/// `obs` so newly stamped frames never regress MCU uptime or alias a prior observation in the same
/// microsecond.
fn next_monotonic_mcu_us(raw_mcu_us: u64, obs: &TrunkStateObservation) -> u64 {
    let prev_max = obs
        .telemetry
        .map(|(t, _)| t.uptime_us)
        .into_iter()
        .chain(obs.joint_telemetry.map(|(j, _)| j.uptime_us))
        .max();
    match prev_max {
        Some(prev) => raw_mcu_us.max(prev.saturating_add(1)),
        None => raw_mcu_us,
    }
}

/// Feeds `bytes` into `endpoint` one COBS-delimited frame at a time so multiple coalesced
/// `CompanionCommand` frames in a single duplex read are all preserved in wire order.
fn ingest_endpoint_rx_bytes(
    endpoint: &mut McuTrunkEndpoint,
    now_mcu_us: u64,
    bytes: &[u8],
) -> Vec<CompanionCommand> {
    let mut cmds = Vec::new();
    for chunk in bytes.split_inclusive(|&b| b == 0x00) {
        let step = endpoint.ingest_rx_bytes(now_mcu_us, chunk);
        if let Some((_, cmd)) = step.latest_command {
            cmds.push(cmd);
        }
    }
    cmds
}

/// Non-blockingly drains all bytes currently buffered on `mcu_stream`, returning any buffered
/// `CompanionCommand`s and discarding queued stale `Pong` replies so aged buffered `Ping`s never
/// inflate `ClockSync` bounds or race ahead of freshly stamped feedback.
fn drain_buffered_mcu_rx(
    mcu_stream: &mut tokio::io::DuplexStream,
    endpoint: &mut McuTrunkEndpoint,
    base_offset_us: u64,
    handle: &bbnav::CompanionTrunkHandle,
) -> Vec<CompanionCommand> {
    let mut cmds = Vec::new();
    let mut rx_buf = [0u8; 512];
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    while let Some(Ok(n)) = mcu_stream.read(&mut rx_buf).now_or_never() {
        if n == 0 {
            break;
        }
        let now_mcu = mcu_now(base_offset_us, handle);
        cmds.extend(ingest_endpoint_rx_bytes(endpoint, now_mcu, &rx_buf[..n]));
        while let Ok(Some(_)) = endpoint.encode_next_pong(now_mcu, &mut wire) {}
    }
    cmds
}

async fn write_pending_pongs(
    mcu_stream: &mut tokio::io::DuplexStream,
    endpoint: &mut McuTrunkEndpoint,
    base_offset_us: u64,
    handle: &bbnav::CompanionTrunkHandle,
) {
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    let mut wrote = false;
    while let Ok(Some(pong_wire)) =
        endpoint.encode_next_pong(mcu_now(base_offset_us, handle), &mut wire)
    {
        mcu_stream.write_all(pong_wire).await.unwrap();
        wrote = true;
    }
    if wrote {
        mcu_stream.flush().await.unwrap();
    }
}

/// Ensures the companion trunk has recorded the MCU `Hello` (`peer_build_id`) and holds a fresh,
/// healthy `ClockSync` lock by actively replying to live `Ping`s with no timed silence drains.
async fn ensure_healthy_locked_peer(
    mcu_stream: &mut tokio::io::DuplexStream,
    endpoint: &mut McuTrunkEndpoint,
    base_offset_us: u64,
    handle: &bbnav::CompanionTrunkHandle,
    cmds: &mut Vec<CompanionCommand>,
) {
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    let mut rx_buf = [0u8; 512];

    // Send Hello first and wait until `peer_build_id` is installed so the first-Hello boot
    // invalidation completes before answering live Pings.
    if handle.observe_state().health.peer_build_id.is_none() {
        let hello_wire = endpoint
            .encode_hello(mcu_now(base_offset_us, handle), &mut wire)
            .unwrap();
        mcu_stream.write_all(hello_wire).await.unwrap();
        mcu_stream.flush().await.unwrap();

        let hello_deadline = Instant::now() + Duration::from_secs(2);
        while handle.observe_state().health.peer_build_id.is_none() {
            assert!(
                Instant::now() < hello_deadline,
                "trunk failed to record MCU Hello peer_build_id: {:?}",
                handle.observe_state().health
            );
            cmds.extend(drain_buffered_mcu_rx(
                mcu_stream,
                endpoint,
                base_offset_us,
                handle,
            ));
            tokio::time::sleep(Duration::from_micros(500)).await;
        }
    }

    // Discard any pre-existing buffered Pings so we only answer live Pings with sub-ms RTT.
    cmds.extend(drain_buffered_mcu_rx(
        mcu_stream,
        endpoint,
        base_offset_us,
        handle,
    ));

    let lock_start = Instant::now();
    let deadline = lock_start + Duration::from_secs(5);
    loop {
        let obs = handle.observe_state();
        let sync_fresh = obs.clock_sync_bounds.is_some_and(|b| {
            handle
                .now_companion_us()
                .saturating_sub(b.last_accepted_t4_us)
                <= 500_000
        });
        let tight_rtt = obs.health.last_rtt_us.is_some_and(|rtt| rtt <= 5_000)
            || lock_start.elapsed() >= Duration::from_millis(300);
        if is_healthy_locked_peer(&obs) && sync_fresh && tight_rtt {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "trunk failed to achieve healthy locked peer: health={:?}, bounds={:?}",
            obs.health,
            obs.clock_sync_bounds
        );

        if obs.health.peer_build_id.is_none() {
            let hello_wire = endpoint
                .encode_hello(mcu_now(base_offset_us, handle), &mut wire)
                .unwrap();
            mcu_stream.write_all(hello_wire).await.unwrap();
            mcu_stream.flush().await.unwrap();
        }

        if let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(20), mcu_stream.read(&mut rx_buf)).await
            && n > 0
        {
            let now_mcu = mcu_now(base_offset_us, handle);
            cmds.extend(ingest_endpoint_rx_bytes(endpoint, now_mcu, &rx_buf[..n]));
            write_pending_pongs(mcu_stream, endpoint, base_offset_us, handle).await;
            tokio::task::yield_now().await;
        }
    }
}

async fn wait_for_observed_feedback(
    handle: &bbnav::CompanionTrunkHandle,
    expected_telem_uptime_us: u64,
    expected_jt_uptime_us: Option<u64>,
    require_healthy_locked: bool,
    timeout: Duration,
) {
    let deadline = Instant::now() + timeout;
    loop {
        let obs = handle.observe_state();
        if observed_exact_feedback(&obs, expected_telem_uptime_us, expected_jt_uptime_us)
            && (!require_healthy_locked || is_healthy_locked_peer(&obs))
        {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "timed out waiting for exact feedback (telem={expected_telem_uptime_us}, jt={expected_jt_uptime_us:?}, require_healthy_locked={require_healthy_locked}): obs_telem={:?}, obs_jt={:?}, health={:?}, bounds={:?}",
            obs.telemetry.map(|(t, rx)| (t.uptime_us, rx)),
            obs.joint_telemetry.map(|(j, rx)| (j.uptime_us, rx)),
            obs.health,
            obs.clock_sync_bounds
        );
        tokio::time::sleep(Duration::from_micros(500)).await;
    }
}

/// Drains buffered companion bytes first, ensures a healthy fresh-locked peer, stamps fresh
/// feedback strictly after any prior `Pong`/telemetry timestamp, sends the pair, and waits
/// deterministically for the exact stamped pair and healthy locked peer with zero timed drains.
async fn send_fresh_feedback_and_wait<F>(
    mcu_stream: &mut tokio::io::DuplexStream,
    endpoint: &mut McuTrunkEndpoint,
    base_offset_us: u64,
    handle: &bbnav::CompanionTrunkHandle,
    build_feedback: F,
) -> (u64, Vec<CompanionCommand>)
where
    F: FnOnce(u64) -> (McuTelemetry, Option<JointTelemetry>),
{
    let mut cmds = drain_buffered_mcu_rx(mcu_stream, endpoint, base_offset_us, handle);
    let obs = handle.observe_state();
    let sync_needs_refresh = !is_healthy_locked_peer(&obs)
        || obs.clock_sync_bounds.is_some_and(|b| {
            handle
                .now_companion_us()
                .saturating_sub(b.last_accepted_t4_us)
                > 500_000
        });
    if sync_needs_refresh {
        ensure_healthy_locked_peer(mcu_stream, endpoint, base_offset_us, handle, &mut cmds).await;
        cmds.extend(drain_buffered_mcu_rx(
            mcu_stream,
            endpoint,
            base_offset_us,
            handle,
        ));
    }

    let now_mcu = next_monotonic_mcu_us(mcu_now(base_offset_us, handle), &handle.observe_state());
    let (telem, jt) = build_feedback(now_mcu);
    let expected_telem_uptime = telem.uptime_us;
    let expected_jt_uptime = jt.map(|j| j.uptime_us);

    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    let telem_wire = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut wire).unwrap();
    mcu_stream.write_all(telem_wire).await.unwrap();
    if let Some(jt) = jt {
        let jt_wire = endpoint.encode_joint_telemetry(jt, &mut wire).unwrap();
        mcu_stream.write_all(jt_wire).await.unwrap();
    }
    mcu_stream.flush().await.unwrap();

    wait_for_observed_feedback(
        handle,
        expected_telem_uptime,
        expected_jt_uptime,
        true,
        Duration::from_secs(2),
    )
    .await;

    (now_mcu, cmds)
}

/// Actively reads `mcu_stream` (answering live `Ping`s) until a `CompanionCommand` matching
/// `predicate` arrives on the wire, returning immediately without waiting out a fixed window.
async fn wait_for_mcu_command<F>(
    mcu_stream: &mut tokio::io::DuplexStream,
    endpoint: &mut McuTrunkEndpoint,
    base_offset_us: u64,
    handle: &bbnav::CompanionTrunkHandle,
    timeout: Duration,
    mut predicate: F,
) -> CompanionCommand
where
    F: FnMut(&CompanionCommand) -> bool,
{
    let mut seen = Vec::new();
    let mut rx_buf = [0u8; 512];
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        let rem = deadline.saturating_duration_since(Instant::now());
        if let Ok(Ok(n)) = tokio::time::timeout(
            rem.min(Duration::from_millis(20)),
            mcu_stream.read(&mut rx_buf),
        )
        .await
            && n > 0
        {
            let now_mcu = mcu_now(base_offset_us, handle);
            let batch = ingest_endpoint_rx_bytes(endpoint, now_mcu, &rx_buf[..n]);
            write_pending_pongs(mcu_stream, endpoint, base_offset_us, handle).await;
            for cmd in batch {
                if predicate(&cmd) {
                    return cmd;
                }
                seen.push(cmd);
            }
        }
    }
    panic!(
        "timed out after {timeout:?} waiting for matching CompanionCommand on duplex wire; saw {seen:?}"
    );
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
    let deadline = Instant::now() + window;
    while Instant::now() < deadline {
        let rem = deadline.saturating_duration_since(Instant::now());
        if let Ok(Ok(n)) = tokio::time::timeout(
            rem.min(Duration::from_millis(10)),
            mcu_stream.read(&mut rx_buf),
        )
        .await
            && n > 0
        {
            let now_mcu = mcu_now(base_offset_us, handle);
            cmds.extend(ingest_endpoint_rx_bytes(endpoint, now_mcu, &rx_buf[..n]));
            write_pending_pongs(mcu_stream, endpoint, base_offset_us, handle).await;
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
) -> u64 {
    let mut cmds = Vec::new();
    ensure_healthy_locked_peer(mcu, endpoint, base_offset_us, handle, &mut cmds).await;
    // Keep companion uptime above the 500 us IMU sample age + RTT/drift guard even when the
    // initial Ping locks at t ~= 0 so conservative sample-time mapping never underflows epoch 0.
    let rem_us = 8_000u64.saturating_sub(handle.now_companion_us());
    if rem_us > 0 {
        tokio::time::sleep(Duration::from_micros(rem_us)).await;
    }
    let (now_mcu, _) =
        send_fresh_feedback_and_wait(mcu, endpoint, base_offset_us, handle, |now_mcu| {
            (
                make_telem(
                    now_mcu,
                    now_mcu - 500,
                    true,
                    Some(domain),
                    ParamLoadStatus::Loaded,
                ),
                Some(make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
            )
        })
        .await;
    now_mcu
}

// spec: policy-runner / 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
#[test]
fn duplex_readiness_monotonic_stamp_and_coalesced_rx_helpers_match_literal_oracles() {
    let healthy_snapshot = TrunkHealthSnapshot {
        state: LinkHealthState::Healthy,
        transport_closed: false,
        clock_locked: true,
        offset_us: Some(2_000_000),
        last_rtt_us: Some(400),
        valid_clock_samples: 1,
        rejected_clock_samples: 0,
        rx_frames_ok: 3,
        rx_telemetry_frames: 1,
        rx_pong_frames: 1,
        rx_hello_frames: 1,
        rx_decode_errors: 0,
        rx_schema_mismatches: 0,
        rx_wrong_direction: 0,
        unmatched_pongs: 0,
        tx_pings_sent: 1,
        tx_hellos_sent: 1,
        tx_commands_sent: 0,
        tx_write_timeouts: 0,
        last_rx_age_us: Some(100),
        peer_build_id: Some(0x1234_5678),
        mcu_domain: Some(VehicleDomain::Quadruped),
        mcu_param_status: Some(ParamLoadStatus::Loaded),
        mcu_crc_error_count: 0,
        mcu_schema_mismatch_count: 0,
        mcu_failsafe_count: 0,
        mcu_max_loop_dt_us: 1_000,
        mcu_imu_available: true,
        mcu_imu_latest_ok: true,
        mcu_imu_sample_age_us: Some(500),
        mcu_imu_fault_count: 0,
        power: bbnav::PowerTelemetry::Unavailable,
    };
    let bounds = ClockSyncBounds {
        offset_us: 2_000_000,
        sample_offset_bounds_us: (1_999_800, 2_000_200),
        last_accepted_t4_us: 100_000,
    };
    let telem = make_telem(
        2_100_000,
        2_099_500,
        true,
        Some(VehicleDomain::Quadruped),
        ParamLoadStatus::Loaded,
    );
    let jt = make_jt(2_100_500, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let base_obs = TrunkStateObservation {
        boot_session_epoch: 1,
        clock_lock_epoch: 1,
        boot_loaded_confirmed_us: Some(90_000),
        telemetry: Some((telem, 100_000)),
        telemetry_in_current_lock_session: true,
        param_snapshot: None,
        joint_telemetry: Some((jt, 100_500)),
        joint_telemetry_clock: Some(JointClockDomain::Mcu),
        clock_sync_bounds: Some(bounds),
        health: healthy_snapshot,
        ark_stop_event_seq: 0,
        local_disarm_stop_seq: 0,
        local_posture_stop_seq: 0,
        walk_liveness_deadline_us: None,
    };

    // 1. `is_healthy_locked_peer` requires all 5 preconditions (1 positive + 5 single-field negatives).
    assert!(is_healthy_locked_peer(&base_obs));
    let mut no_bounds = base_obs;
    no_bounds.clock_sync_bounds = None;
    assert!(!is_healthy_locked_peer(&no_bounds));
    let mut not_healthy = base_obs;
    not_healthy.health.state = LinkHealthState::Syncing;
    assert!(!is_healthy_locked_peer(&not_healthy));
    let mut unlocked = base_obs;
    unlocked.health.clock_locked = false;
    assert!(!is_healthy_locked_peer(&unlocked));
    let mut no_peer_build = base_obs;
    no_peer_build.health.peer_build_id = None;
    assert!(!is_healthy_locked_peer(&no_peer_build));
    let mut closed = base_obs;
    closed.health.transport_closed = true;
    assert!(!is_healthy_locked_peer(&closed));

    // 2. `observed_exact_feedback` requires exact telem uptime and exact optional jt uptime.
    assert!(observed_exact_feedback(
        &base_obs,
        2_100_000,
        Some(2_100_500)
    ));
    assert!(observed_exact_feedback(&base_obs, 2_100_000, None));
    assert!(!observed_exact_feedback(
        &base_obs,
        2_100_001,
        Some(2_100_500)
    ));
    assert!(!observed_exact_feedback(
        &base_obs,
        2_100_000,
        Some(2_100_501)
    ));
    let mut missing_telem = base_obs;
    missing_telem.telemetry = None;
    assert!(!observed_exact_feedback(
        &missing_telem,
        2_100_000,
        Some(2_100_500)
    ));
    let mut missing_jt = base_obs;
    missing_jt.joint_telemetry = None;
    assert!(observed_exact_feedback(&missing_jt, 2_100_000, None));
    assert!(!observed_exact_feedback(
        &missing_jt,
        2_100_000,
        Some(2_100_500)
    ));

    // 3. `next_monotonic_mcu_us` clamps strictly above max(telem, jt) uptime without regressing.
    assert_eq!(next_monotonic_mcu_us(2_200_000, &base_obs), 2_200_000);
    assert_eq!(next_monotonic_mcu_us(2_100_500, &base_obs), 2_100_501);
    assert_eq!(next_monotonic_mcu_us(2_099_000, &base_obs), 2_100_501);
    assert_eq!(next_monotonic_mcu_us(2_100_000, &missing_jt), 2_100_001);
    let mut empty_obs = base_obs;
    empty_obs.telemetry = None;
    empty_obs.joint_telemetry = None;
    assert_eq!(next_monotonic_mcu_us(123_456, &empty_obs), 123_456);

    // 4. `ingest_endpoint_rx_bytes` preserves every coalesced and split CompanionCommand frame.
    let mut ep = McuTrunkEndpoint::with_session_nonce(0xABCD_0001);
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    let cmd1 = CompanionCommand {
        seq: 1,
        producer_mcu_us: 2_000_000,
        source_age_us: 1_000,
        mcu_session_nonce: ep.session_nonce(),
        mode: CompanionMode::HoldPosition,
    };
    let cmd2 = CompanionCommand {
        seq: 2,
        producer_mcu_us: 2_020_000,
        source_age_us: 2_000,
        mcu_session_nonce: ep.session_nonce(),
        mode: CompanionMode::HoldPosition,
    };
    let cmd3 = CompanionCommand {
        seq: 3,
        producer_mcu_us: 2_040_000,
        source_age_us: 3_000,
        mcu_session_nonce: ep.session_nonce(),
        mode: CompanionMode::HoldPosition,
    };
    let mut coalesced = Vec::new();
    coalesced.extend_from_slice(
        encode_companion_frame(&CompanionFrame::Command(cmd1), &mut wire).unwrap(),
    );
    coalesced.extend_from_slice(
        encode_companion_frame(&CompanionFrame::Command(cmd2), &mut wire).unwrap(),
    );
    let cmd3_bytes = encode_companion_frame(&CompanionFrame::Command(cmd3), &mut wire)
        .unwrap()
        .to_vec();
    let split_at = cmd3_bytes.len() / 2;
    coalesced.extend_from_slice(&cmd3_bytes[..split_at]);

    let first_batch = ingest_endpoint_rx_bytes(&mut ep, 2_050_000, &coalesced);
    assert_eq!(first_batch, vec![cmd1, cmd2]);
    let second_batch = ingest_endpoint_rx_bytes(&mut ep, 2_050_500, &cmd3_bytes[split_at..]);
    assert_eq!(second_batch, vec![cmd3]);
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
    fn exact_bounds(offset_us: i64, anchor_t4_us: u64) -> ClockSyncBounds {
        ClockSyncBounds {
            offset_us,
            sample_offset_bounds_us: (offset_us, offset_us),
            last_accepted_t4_us: anchor_t4_us,
        }
    }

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
        validate_feedback_at(
            175_000,
            exact_bounds(offset, 100_000),
            &telem_aligned,
            172_000,
            &jt,
            172_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    // Conservative transit boundary with exact offset + CLOCK_DRIFT_GUARD_US (25) + skew_bound_us:
    // IMU at MCU 999_000, anchor t4 = 148_965, now = 148_965:
    //   prelim_c = 99_000, span = 49_965 -> skew = 5, drift_guard = 30 -> mapped = 98_970.
    //   age = 148_965 - 98_970 = 49_995 -> scale_interval_upper_bound_us(49_995) = 50_000 -> Ok!
    //   At now = 148_966: age = 49_996 -> scaled = 50_001 -> Err!
    let (src_transit, _) = validate_feedback_at(
        148_965,
        exact_bounds(offset, 148_965),
        &telem_aligned,
        148_000,
        &jt,
        148_000,
    )
    .unwrap();
    assert_eq!(src_transit, 98_970);
    assert_eq!(
        validate_feedback_at(
            148_966,
            exact_bounds(offset, 148_966),
            &telem_aligned,
            148_000,
            &jt,
            148_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 1b. Asymmetric Ping/Pong bounds (200 us forward / 4_000 us return, true offset 2_000_000):
    //     sample_min = 1_996_000, sample_max = 2_000_200, filtered midpoint = 1_998_100.
    //     With true sample at companion 6_200 (MCU 2_006_200), delivered at 11_200, evaluated at
    //     57_200 (true age 51_000 us), midpoint alone would map to 8_100 (49_100 us, false accept),
    //     while causal upper bound (2_000_200 + 25 + 5 = 2_000_230) maps to 5_970 -> REJECT!
    let asym_200_4000 = ClockSyncBounds {
        offset_us: 1_998_100,
        sample_offset_bounds_us: (1_996_000, 2_000_200),
        last_accepted_t4_us: 10_000,
    };
    let telem_asym = make_telem(
        2_006_200,
        2_006_200,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_asym = make_jt(2_006_200, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    assert_eq!(
        validate_feedback_at(57_200, asym_200_4000, &telem_asym, 11_200, &jt_asym, 11_200),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    // Fresh control under the exact same asymmetric 200/4000 lock (true age 15_000 us -> Ok):
    let (src_asym_fresh, _) =
        validate_feedback_at(21_200, asym_200_4000, &telem_asym, 11_200, &jt_asym, 11_200).unwrap();
    // prelim_c = 6_000, span = max(11_200, 4_000) = 11_200 -> skew = 2, drift_guard = 27
    // mapped = 2_006_200 - (2_000_200 + 27) = 5_973.
    assert_eq!(src_asym_fresh, 5_973);

    // 1c. Post-slew case where filtered `offset_us > sample_max_offset_us`:
    //     offset_us = 2_000_500, sample_bounds = (1_999_800, 2_000_000), anchor = 10_000.
    //     At now = 55_900 (true age 49_700), sample_max alone would map to 6_170 (49_730 <= 50_000),
    //     whereas max(offset_us, sample_max) = 2_000_500 maps to 5_670 (age 50_230 -> REJECT!).
    let slew_high_offset = ClockSyncBounds {
        offset_us: 2_000_500,
        sample_offset_bounds_us: (1_999_800, 2_000_000),
        last_accepted_t4_us: 10_000,
    };
    assert_eq!(
        validate_feedback_at(
            55_900,
            slew_high_offset,
            &telem_asym,
            11_200,
            &jt_asym,
            11_200,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 1d. Sync-anchor drift/skew allowance: when `last_accepted_t4_us` is 900 ms behind `now`,
    //     `skew_bound_us(900_000) = 90 us` (total guard = 25 + 90 = 115 us) rejects a sample that
    //     would pass with only `CLOCK_DRIFT_GUARD_US = 25 us`.
    //     MCU sample at 2_950_100, offset 2_000_000 -> prelim_c = 950_100, now = 1_000_000:
    //     - With fresh anchor t4 = 1_000_000: span = 49_900 -> skew = 5, guard = 30 -> mapped = 950_070,
    //       age = 49_930 -> scaled = 49_935 <= 50_000 -> Ok!
    //     - With 900 ms old anchor t4 = 100_000: span = 900_000 -> skew = 90, guard = 115 -> mapped = 949_985,
    //       age = 50_015 > 50_000 -> Err!
    let telem_skew = make_telem(
        2_950_100,
        2_950_100,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_skew = make_jt(2_950_100, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let (src_fresh_anchor, _) = validate_feedback_at(
        1_000_000,
        exact_bounds(2_000_000, 1_000_000),
        &telem_skew,
        960_000,
        &jt_skew,
        960_000,
    )
    .unwrap();
    assert_eq!(src_fresh_anchor, 950_070);
    assert_eq!(
        validate_feedback_at(
            1_000_000,
            exact_bounds(2_000_000, 100_000),
            &telem_skew,
            960_000,
            &jt_skew,
            960_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    // Also verify `sample_span_us` matters when `now == t4` (now.abs_diff(t4) == 0):
    // prelim_c = 950_033, now = t4 = 1_000_000 -> sample_span = 49_967 -> skew = 5, guard = 30
    // -> mapped = 950_003 -> age = 49_997 -> scaled = 50_002 -> Err (whereas without sample_span,
    // guard would be 25 -> mapped = 950_008 -> age = 49_992 -> scaled = 49_997 -> false Ok!).
    let telem_sample_span = make_telem(
        2_950_033,
        2_950_033,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_sample_span = make_jt(2_950_033, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    assert_eq!(
        validate_feedback_at(
            1_000_000,
            exact_bounds(2_000_000, 1_000_000),
            &telem_sample_span,
            960_000,
            &jt_sample_span,
            960_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(CLOCK_DRIFT_GUARD_US, 25);

    // 2. Split age boundary: 40 ms MCU sample age + 10 ms receipt elapsed.
    //    With receipt bound controlling (mapped = 59_970 if offset=900_000, so use offset=890_000
    //    to isolate the receipt bound at 60_000): 49_995 us companion elapsed -> scaled 50_000 -> Ok;
    //    49_996 us -> scaled 50_001 -> Err.
    let telem_40ms = make_telem(
        1_000_000,
        960_000,
        true,
        Some(VehicleDomain::Quadruped),
        ParamLoadStatus::Loaded,
    );
    let (src_split, _) = validate_feedback_at(
        109_995,
        exact_bounds(890_000, 109_995),
        &telem_40ms,
        100_000,
        &jt,
        100_000,
    )
    .unwrap();
    assert_eq!(src_split, 60_000);
    assert_eq!(
        validate_feedback_at(
            109_996,
            exact_bounds(890_000, 109_996),
            &telem_40ms,
            100_000,
            &jt,
            100_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(
        validate_feedback_at(
            140_000,
            exact_bounds(offset, 140_000),
            &telem_40ms,
            100_000,
            &jt,
            100_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 3. Ordering A (joint newer than telemetry, coalesced receipt):
    //    IMU at MCU 990_000, telem at 1_000_000, jt at 1_030_000, both arrive at companion 100_000.
    //    Even with offset = 900_000 (mapping IMU to ~89_970), the cross-frame causal bound proves
    //    IMU is 40 ms older than jt => source <= 60_000! Exact skew-bounded 50 ms at 109_995 passes;
    //    109_996 fails.
    let jt_newer_30ms = make_jt(1_030_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let telem_10ms_imu = make_telem(
        1_000_000,
        990_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let (src_order_a_causal, _) = validate_feedback_at(
        109_995,
        exact_bounds(offset, 109_995),
        &telem_10ms_imu,
        100_000,
        &jt_newer_30ms,
        100_000,
    )
    .unwrap();
    assert_eq!(src_order_a_causal, 60_000);
    assert_eq!(
        validate_feedback_at(
            109_996,
            exact_bounds(offset, 109_996),
            &telem_10ms_imu,
            100_000,
            &jt_newer_30ms,
            100_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 4. Ordering B (no double counting of overlapping intervals!):
    //    IMU sample and joint sample BOTH at MCU 970_000, joint received at 70_000,
    //    telemetry with MCU uptime 1_000_000 received at 100_000. At companion 100_000 both are 30 ms old!
    let telem_imu_970 = make_telem(
        1_000_000,
        970_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let jt_970 = make_jt(970_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let (src_order_b, _) = validate_feedback_at(
        100_000,
        exact_bounds(890_000, 100_000),
        &telem_imu_970,
        100_000,
        &jt_970,
        70_000,
    )
    .unwrap();
    assert_eq!(src_order_b, 70_000);
    // Exact skew-bounded 50 ms boundary at 119_995 passes; 119_996 fails.
    let (src_order_b_edge, _) = validate_feedback_at(
        119_995,
        exact_bounds(890_000, 119_995),
        &telem_imu_970,
        100_000,
        &jt_970,
        70_000,
    )
    .unwrap();
    assert_eq!(src_order_b_edge, 70_000);
    assert_eq!(
        validate_feedback_at(
            119_996,
            exact_bounds(890_000, 119_996),
            &telem_imu_970,
            100_000,
            &jt_970,
            70_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 5. Joint sample older than telemetry on MCU clock (coalesced at 100_000): 30 ms lag + 20 ms -> exact boundary.
    let telem_zero_lag = make_telem(
        1_000_000,
        1_000_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let (src_old_jt_causal, _) = validate_feedback_at(
        119_995,
        exact_bounds(880_000, 119_995),
        &telem_zero_lag,
        100_000,
        &jt_970,
        100_000,
    )
    .unwrap();
    assert_eq!(src_old_jt_causal, 70_000);
    assert_eq!(
        validate_feedback_at(
            119_996,
            exact_bounds(880_000, 119_996),
            &telem_zero_lag,
            100_000,
            &jt_970,
            100_000,
        ),
        Err(PolicyTickReject::StaleJointTelemetry)
    );

    // 6. Exact jt_rx_elapsed_us boundary (with aligned MCU clocks): 49_995 -> Ok; 49_996 -> Err.
    let jt_1000 = make_jt(1_000_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    let telem_1045 = make_telem(
        1_045_000,
        1_045_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let (src_jt_edge, _) = validate_feedback_at(
        149_995,
        exact_bounds(890_000, 149_995),
        &telem_1045,
        145_000,
        &jt_1000,
        100_000,
    )
    .unwrap();
    assert_eq!(src_jt_edge, 100_000);
    assert_eq!(
        validate_feedback_at(
            149_996,
            exact_bounds(890_000, 149_996),
            &telem_1045,
            145_000,
            &jt_1000,
            100_000,
        ),
        Err(PolicyTickReject::StaleJointTelemetry)
    );

    // 7. Equal MCU timestamp causal tightening: jt == imu_sample_mcu_us arrives earlier at 60_000
    //    while telem arrives at 100_000 -> imu_source_us <= 60_000 -> fails StaleOrInvalidImu at 109_996.
    assert_eq!(
        validate_feedback_at(
            109_996,
            exact_bounds(890_000, 109_996),
            &telem_imu_970,
            100_000,
            &jt_970,
            60_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 8. Unrepresentable pre-epoch source (negative companion time) is REJECTED, never saturated to 0.
    assert_eq!(
        validate_feedback_at(
            20_000,
            exact_bounds(1_100_000, 20_000),
            &telem_zero_lag,
            20_000,
            &jt_1000,
            20_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(
        validate_feedback_at(
            20_000,
            exact_bounds(990_000, 20_000),
            &telem_40ms,
            20_000,
            &jt_1000,
            20_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(
        validate_feedback_at(
            20_000,
            exact_bounds(980_000, 20_000),
            &telem_zero_lag,
            20_000,
            &jt_970,
            20_000,
        ),
        Err(PolicyTickReject::StaleJointTelemetry)
    );
    // Pre-epoch jt_mapped_us while imu_mapped_us is valid:
    let jt_pre_epoch = make_jt(970_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    assert_eq!(
        validate_feedback_at(
            30_000,
            exact_bounds(980_000, 30_000),
            &telem_zero_lag,
            25_000,
            &jt_pre_epoch,
            25_000,
        ),
        Err(PolicyTickReject::StaleJointTelemetry)
    );
    // Pre-epoch imu_from_jt_bound_us:
    assert_eq!(
        validate_feedback_at(
            30_000,
            exact_bounds(980_000, 30_000),
            &telem_10ms_imu,
            25_000,
            &jt_newer_30ms,
            25_000,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );

    // 9. Future receipt timestamps rejected.
    assert_eq!(
        validate_feedback_at(
            99_999,
            exact_bounds(offset, 99_999),
            &telem_zero_lag,
            100_000,
            &jt_1000,
            99_999,
        ),
        Err(PolicyTickReject::StaleOrInvalidImu)
    );
    assert_eq!(
        validate_feedback_at(
            99_999,
            exact_bounds(offset, 99_999),
            &telem_zero_lag,
            99_999,
            &jt_1000,
            100_000,
        ),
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
        validate_feedback_at(
            101_000,
            exact_bounds(offset, 101_000),
            &telem_cached,
            100_000,
            &jt,
            100_000,
        ),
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
        validate_feedback_at(
            101_000,
            exact_bounds(offset, 101_000),
            &telem_rover,
            100_000,
            &jt,
            100_000,
        ),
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
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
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
    // Ensure companion uptime exceeds 15 ms + RTT/drift guard so conservative sample-time mapping
    // stays post-epoch (`>= 0`) even when initial ClockSync locks in <= 10 ms.
    let rem_us = 25_000u64.saturating_sub(handle.now_companion_us());
    if rem_us > 0 {
        tokio::time::sleep(Duration::from_micros(rem_us)).await;
    }
    let _ = send_fresh_feedback_and_wait(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        |now_mcu| {
            (
                make_telem(
                    now_mcu,
                    now_mcu - 15_000,
                    true,
                    Some(VehicleDomain::Biped),
                    ParamLoadStatus::Loaded,
                ),
                Some(make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
            )
        },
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
    let matched_cmd = wait_for_mcu_command(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        Duration::from_millis(250),
        |c| c.mode == CompanionMode::LeggedJointTargets(expected_targets),
    )
    .await;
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
    handle.clear_command_mode();
    tokio::time::sleep(Duration::from_millis(2)).await;
    let _ = drain_buffered_mcu_rx(&mut mcu, &mut endpoint, BASE_OFFSET_US, &handle);
    let epoch_before_hold = handle.observe_state().boot_session_epoch;
    let stale_mcu_ts =
        next_monotonic_mcu_us(mcu_now(BASE_OFFSET_US, &handle), &handle.observe_state());
    let held_telem = make_telem(
        stale_mcu_ts,
        stale_mcu_ts - 1_000,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    let held_jt = make_jt(stale_mcu_ts, SPARSE_MASK_4DOF, [0; MAX_JOINTS]);
    tokio::time::sleep(Duration::from_millis(72)).await;
    // Drain buffered bytes without replying to Pongs so boot_session_epoch stays unchanged and
    // no prior command can leak into the absence check below.
    let _ = drain_buffered_mcu_rx(&mut mcu, &mut endpoint, BASE_OFFSET_US, &handle);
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
    wait_for_observed_feedback(
        &handle,
        stale_mcu_ts,
        Some(stale_mcu_ts),
        false,
        Duration::from_secs(1),
    )
    .await;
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

    // 3. Unconditional expired twist (> 300 ms old): advance past 320 ms companion uptime while
    //    keeping link/telemetry fresh, then ALWAYS assert zero twist AND wire LeggedJointTargets!
    while handle.now_companion_us() < 320_000 {
        let _ = send_fresh_feedback_and_wait(
            &mut mcu,
            &mut endpoint,
            BASE_OFFSET_US,
            &handle,
            |now_mcu| {
                (
                    make_telem(
                        now_mcu,
                        now_mcu - 500,
                        true,
                        Some(VehicleDomain::Biped),
                        ParamLoadStatus::Loaded,
                    ),
                    Some(make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
                )
            },
        )
        .await;
        let rem_us = 320_000u64.saturating_sub(handle.now_companion_us());
        if rem_us > 0 {
            tokio::time::sleep(Duration::from_micros(rem_us.min(20_000))).await;
        }
    }
    let _ = send_fresh_feedback_and_wait(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        |now_mcu| {
            (
                make_telem(
                    now_mcu,
                    now_mcu - 500,
                    true,
                    Some(VehicleDomain::Biped),
                    ParamLoadStatus::Loaded,
                ),
                Some(make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
            )
        },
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
    let _ = wait_for_mcu_command(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        Duration::from_millis(250),
        |c| c.mode == CompanionMode::LeggedJointTargets(exp_targets),
    )
    .await;
    handle.clear_command_mode();

    // 4. Invalid supplied twist (NaN) fails closed and zeroes prev_action.
    let _ = send_fresh_feedback_and_wait(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        |now_mcu| {
            (
                make_telem(
                    now_mcu,
                    now_mcu - 500,
                    true,
                    Some(VehicleDomain::Biped),
                    ParamLoadStatus::Loaded,
                ),
                Some(make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
            )
        },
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

    // 5. Split age failure (40 ms MCU sample age + 40 ms elapsed receipt time = 80 ms > 50 ms).
    let _ = send_fresh_feedback_and_wait(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        |now_mcu| {
            (
                make_telem(
                    now_mcu,
                    now_mcu - 40_000,
                    true,
                    Some(VehicleDomain::Biped),
                    ParamLoadStatus::Loaded,
                ),
                Some(make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
            )
        },
    )
    .await;
    tokio::time::sleep(Duration::from_millis(40)).await;
    let _ = drain_buffered_mcu_rx(&mut mcu, &mut endpoint, BASE_OFFSET_US, &handle);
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
    let (entry_mcu_20ms, _) = send_fresh_feedback_and_wait(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        |now_mcu| {
            (
                make_telem(
                    now_mcu,
                    now_mcu - 20_000,
                    true,
                    Some(VehicleDomain::Biped),
                    ParamLoadStatus::Loaded,
                ),
                Some(make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
            )
        },
    )
    .await;

    let (mcu_rx, mut mcu_tx) = tokio::io::split(mcu);
    let (trigger_tx, trigger_rx) = tokio::sync::oneshot::channel::<()>();
    let (injected_tx, injected_rx) = tokio::sync::oneshot::channel::<u64>();
    let inj_cmd = handle.command_handle();
    let injector = tokio::spawn(async move {
        let _ = trigger_rx.await;
        tokio::time::sleep(Duration::from_millis(15)).await;
        let newer_mcu_us = next_monotonic_mcu_us(
            BASE_OFFSET_US.saturating_add(inj_cmd.now_companion_us()),
            &inj_cmd.observe_state(),
        )
        .max(entry_mcu_20ms.saturating_add(1_000));
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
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
        mcu_tx.write_all(&newer_t_bytes).await.unwrap();
        mcu_tx.write_all(&newer_jt_bytes).await.unwrap();
        mcu_tx.flush().await.unwrap();
        let _ = injected_tx.send(newer_mcu_us);
        (mcu_tx, newer_mcu_us)
    });

    let hook_cmd_obs = handle.command_handle();
    let mut hook_ran = false;
    let mut injected_rx = injected_rx;
    let delayed_outcome = supervisor.step_tick_with_post_infer_hook(None, || {
        hook_ran = true;
        let _ = trigger_tx.send(());
        let hook_start = Instant::now();
        let mut target_newer: Option<u64> = None;
        let wait_deadline = hook_start + Duration::from_millis(500);
        while Instant::now() < wait_deadline {
            if target_newer.is_none()
                && let Ok(ts) = injected_rx.try_recv()
            {
                target_newer = Some(ts);
            }
            let newer_seen = target_newer.is_some_and(|ts| {
                observed_exact_feedback(&hook_cmd_obs.observe_state(), ts, Some(ts))
            });
            if newer_seen && hook_start.elapsed() >= Duration::from_millis(40) {
                break;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    });
    let (mcu_tx, newer_mcu_us) = injector.await.unwrap();
    let mut mcu = mcu_rx.unsplit(mcu_tx);

    assert!(
        hook_ran,
        "20 ms original feedback must pass entry validation and invoke post_infer_hook"
    );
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
    let mut fault = [0u8; MAX_JOINTS];
    fault[2] = 0x05;
    let _ = send_fresh_feedback_and_wait(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        |now_mcu| {
            (
                make_telem(
                    now_mcu,
                    now_mcu - 500,
                    true,
                    Some(VehicleDomain::Biped),
                    ParamLoadStatus::Loaded,
                ),
                Some(make_jt(now_mcu, SPARSE_MASK_4DOF, fault)),
            )
        },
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
    let epoch_before_reboot = handle.observe_state().boot_session_epoch;
    let mut rebooted_ep: McuTrunkEndpoint = McuTrunkEndpoint::with_session_nonce(0xCAFE_0002);
    let telem_reboot = make_telem(
        10_000,
        9_500,
        true,
        Some(VehicleDomain::Biped),
        ParamLoadStatus::Loaded,
    );
    {
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let hello_wire = rebooted_ep.encode_hello(10_000, &mut wire).unwrap();
        mcu.write_all(hello_wire).await.unwrap();
        let telem_wire = encode_mcu_frame(&McuFrame::Telemetry(telem_reboot), &mut wire).unwrap();
        mcu.write_all(telem_wire).await.unwrap();
        mcu.flush().await.unwrap();
    }
    let reboot_deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < reboot_deadline {
        let obs = handle.observe_state();
        if obs.boot_session_epoch > epoch_before_reboot
            && observed_exact_feedback(&obs, 10_000, None)
        {
            break;
        }
        tokio::time::sleep(Duration::from_micros(500)).await;
    }
    assert!(
        handle.observe_state().boot_session_epoch > epoch_before_reboot,
        "MCU reboot Hello must advance boot_session_epoch"
    );
    assert!(matches!(
        supervisor.step_tick(None),
        PolicyTickOutcome::Rejected(_)
    ));
    assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);

    let _ = handle.shutdown().await;
}

// spec: policy-runner / 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn post_inference_faults_veto_staging_with_fresh_original_inputs() {
    #[derive(Clone, Copy, Debug)]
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

        // Clear any staged command and stamp a fresh entry pair strictly after draining pending
        // frames, waiting deterministically for that exact pair + healthy locked peer (zero extra
        // timed drain before invoking the post-inference hook).
        handle.clear_command_mode();
        let (entry_mcu, _) = send_fresh_feedback_and_wait(
            &mut mcu,
            &mut endpoint,
            BASE_OFFSET_US,
            &handle,
            |now_mcu| {
                (
                    make_telem(
                        now_mcu,
                        now_mcu - 500,
                        true,
                        Some(VehicleDomain::Quadruped),
                        ParamLoadStatus::Loaded,
                    ),
                    Some(make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
                )
            },
        )
        .await;

        // Build the newer frame to inject during the post-inference hook while original inputs stay fresh!
        let next_mcu = mcu_now(BASE_OFFSET_US, &handle).max(entry_mcu.saturating_add(500));
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let mut inject_bytes = Vec::new();
        let (expect_telem, expect_jt) = match case {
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
                (true, true)
            }
            MidInferFault::ActiveJointFault => {
                let mut fault = [0u8; MAX_JOINTS];
                fault[2] = 5;
                let j = make_jt(next_mcu, SPARSE_MASK_4DOF, fault);
                inject_bytes.extend_from_slice(
                    encode_mcu_frame(&McuFrame::JointTelemetry(j), &mut wire).unwrap(),
                );
                (false, true)
            }
            MidInferFault::LostActiveMask => {
                let j = make_jt(next_mcu, SPARSE_MASK_4DOF & !(1 << 3), [0; MAX_JOINTS]);
                inject_bytes.extend_from_slice(
                    encode_mcu_frame(&McuFrame::JointTelemetry(j), &mut wire).unwrap(),
                );
                (false, true)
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
                (true, false)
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
                (true, false)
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
                (true, false)
            }
        };

        let (mcu_rx, mut mcu_tx) = tokio::io::split(mcu);
        let (trigger_tx, trigger_rx) = tokio::sync::oneshot::channel::<()>();
        let injector = tokio::spawn(async move {
            let _ = trigger_rx.await;
            mcu_tx.write_all(&inject_bytes).await.unwrap();
            mcu_tx.flush().await.unwrap();
            mcu_tx
        });

        let cmd_obs = handle.command_handle();
        let mut observed_injected = false;
        let outcome = supervisor.step_tick_with_post_infer_hook(None, || {
            let _ = trigger_tx.send(());
            let wait_start = Instant::now();
            while wait_start.elapsed() < Duration::from_millis(250) {
                let o = cmd_obs.observe_state();
                let seen_t =
                    !expect_telem || o.telemetry.is_some_and(|(t, _)| t.uptime_us == next_mcu);
                let seen_j = !expect_jt
                    || o.joint_telemetry
                        .is_some_and(|(j, _)| j.uptime_us == next_mcu);
                if seen_t && seen_j {
                    observed_injected = true;
                    break;
                }
                if wait_start.elapsed() < Duration::from_millis(2) {
                    std::thread::yield_now();
                } else {
                    std::thread::sleep(Duration::from_micros(200));
                }
            }
        });
        let mcu_tx = injector.await.unwrap();
        let mut mcu = mcu_rx.unsplit(mcu_tx);
        assert!(
            observed_injected,
            "case {case:?}: post-inference hook must observe injected frame(s) at uptime {next_mcu}"
        );

        if matches!(case, MidInferFault::HealthyControl) {
            assert!(matches!(outcome, PolicyTickOutcome::Applied { .. }));
            assert!(supervisor.runner().prev_action().iter().any(|&v| v != 0.0));
            let _ = wait_for_mcu_command(
                &mut mcu,
                &mut endpoint,
                BASE_OFFSET_US,
                &handle,
                Duration::from_millis(250),
                |c| matches!(c.mode, CompanionMode::LeggedJointTargets(_)),
            )
            .await;
        } else {
            let expected_reject = match case {
                MidInferFault::HealthyControl => unreachable!(),
                MidInferFault::ActiveJointFault => {
                    PolicyTickReject::Policy(PolicyError::ActiveJointFault {
                        joint_index: 2,
                        fault_code: 5,
                    })
                }
                MidInferFault::LostActiveMask => {
                    PolicyTickReject::Policy(PolicyError::MissingActiveJoints {
                        expected: SPARSE_MASK_4DOF,
                        actual: SPARSE_MASK_4DOF & !(1 << 3),
                    })
                }
                MidInferFault::ImuReadFailed => PolicyTickReject::ImuUnavailableOrReadFailed,
                MidInferFault::DegenerateQuat => {
                    PolicyTickReject::Policy(PolicyError::DegenerateQuaternion)
                }
                MidInferFault::NonLeggedDomain => PolicyTickReject::NonLeggedOrUnloadedDomain,
            };
            assert_eq!(outcome, PolicyTickOutcome::Rejected(expected_reject));
            assert_eq!(supervisor.runner().prev_action(), &[0.0; 4]);
            let wire_cmds = drain_mcu_commands(
                &mut mcu,
                &mut endpoint,
                BASE_OFFSET_US,
                &handle,
                Duration::from_millis(45),
            )
            .await;
            assert!(wire_cmds.is_empty());
        }
        let _ = handle.shutdown().await;
    }
}

async fn yield_tasks(rounds: usize) {
    for _ in 0..rounds {
        tokio::task::yield_now().await;
    }
}

/// Non-blocking duplex drain for `start_paused = true` tests: reads all currently buffered
/// companion frames without ever advancing paused Tokio time.
fn drain_companion_frames_nonblocking(
    mcu: &mut tokio::io::DuplexStream,
    rx_accum: &mut Vec<u8>,
) -> Vec<CompanionFrame> {
    let mut tmp = [0u8; 1024];
    while let Some(Ok(n)) = mcu.read(&mut tmp).now_or_never() {
        if n == 0 {
            break;
        }
        rx_accum.extend_from_slice(&tmp[..n]);
    }
    let mut frames = Vec::new();
    while let Some(delim) = rx_accum.iter().position(|&b| b == 0x00) {
        let raw: Vec<u8> = rx_accum.drain(..=delim).collect();
        if let Ok(frame) = decode_companion_frame(&raw) {
            frames.push(frame);
        }
    }
    frames
}

// spec: policy-runner / 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
#[tokio::test(start_paused = true)]
async fn asymmetric_clock_sync_rejects_over_budget_feedback_under_paused_time() {
    #[derive(Clone, Copy, Debug)]
    enum OldestSensor {
        ImuOldest,
        JointOldest,
        BothEqual,
    }

    const TRUE_OFFSET_US: u64 = 2_000_000;

    async fn run_case(
        fwd_us: u64,
        rev_us: u64,
        true_age_us: u64,
        oldest: OldestSensor,
        expect_applied: bool,
    ) {
        let (comp, mut mcu) = tokio::io::duplex(32_768);
        let (rx, tx) = tokio::io::split(comp);
        let cfg = TrunkConfig {
            // 150 ms Ping interval: capture one clean post-Hello Ping at t = 150 ms (within the
            // 200 ms stale timeout), then the entire ~60 ms feedback test completes before the
            // next Ping at t = 300 ms.
            ping_interval_us: 150_000,
            command_interval_us: 20_000,
            tap_capacity: None,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(rx, tx, cfg).unwrap();
        let runner =
            PolicyRunner::from_onnx_path(bbpolicy_fixture("mlp_4dof.onnx"), sample_policy_config())
                .unwrap();
        let mut supervisor = PolicySupervisor::new(runner, handle.command_handle());
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let mut rx_accum = Vec::new();

        // 1. Send MCU Hello at t = 0 and wait until `peer_build_id` is recorded (so the initial
        //    pre-Hello `invalidate_boot_session` is already complete before we answer a Ping).
        let hello = encode_mcu_frame(
            &McuFrame::Hello(HelloFrame::current(0xA5A5_0001)),
            &mut wire,
        )
        .unwrap();
        mcu.write_all(hello).await.unwrap();
        mcu.flush().await.unwrap();
        yield_tasks(40).await;
        assert!(handle.observe_state().health.peer_build_id.is_some());
        let _ = drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum);

        // 2. Advance one Ping interval (150 ms), capture the clean post-Hello Ping, and deliver
        //    the asymmetric Pong at t4 = t1 + fwd_us + rev_us with t2 = t3 = TRUE_OFFSET + t1 + fwd_us.
        tokio::time::advance(Duration::from_micros(150_000)).await;
        yield_tasks(40).await;
        let ping_frames = drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum);
        let ping = ping_frames
            .iter()
            .rev()
            .find_map(|f| match f {
                CompanionFrame::Ping(p) => Some(*p),
                _ => None,
            })
            .expect("trunk must emit post-Hello Ping at t = 150 ms");
        tokio::time::advance(Duration::from_micros(fwd_us + rev_us)).await;
        yield_tasks(10).await;
        let pong = PongFrame {
            ping_seq: ping.ping_seq,
            t1_companion_tx_us: ping.t1_companion_tx_us,
            t2_mcu_rx_us: TRUE_OFFSET_US + ping.t1_companion_tx_us + fwd_us,
            t3_mcu_tx_us: TRUE_OFFSET_US + ping.t1_companion_tx_us + fwd_us,
        };
        let pong_wire = encode_mcu_frame(&McuFrame::Pong(pong), &mut wire).unwrap();
        mcu.write_all(pong_wire).await.unwrap();
        mcu.flush().await.unwrap();
        yield_tasks(30).await;

        let lock_obs = handle.observe_state();
        assert!(lock_obs.health.clock_locked);
        assert_eq!(lock_obs.health.state, LinkHealthState::Healthy);
        let bounds = lock_obs
            .clock_sync_bounds
            .expect("locked trunk must expose atomic ClockSyncBounds");
        assert_eq!(
            bounds.sample_offset_bounds_us,
            (
                (TRUE_OFFSET_US - rev_us) as i64,
                (TRUE_OFFSET_US + fwd_us) as i64,
            )
        );

        // 3. Seed non-zero prev_action with one fresh healthy tick, then drain the wire.
        let seed_comp_us = handle.now_companion_us();
        let seed_mcu_us = TRUE_OFFSET_US + seed_comp_us;
        let seed_t = encode_mcu_frame(
            &McuFrame::Telemetry(make_telem(
                seed_mcu_us,
                seed_mcu_us,
                true,
                Some(VehicleDomain::Biped),
                ParamLoadStatus::Loaded,
            )),
            &mut wire,
        )
        .unwrap();
        mcu.write_all(seed_t).await.unwrap();
        let seed_j = encode_mcu_frame(
            &McuFrame::JointTelemetry(make_jt(seed_mcu_us, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
            &mut wire,
        )
        .unwrap();
        mcu.write_all(seed_j).await.unwrap();
        mcu.flush().await.unwrap();
        yield_tasks(30).await;
        assert!(matches!(
            supervisor.step_tick(None),
            PolicyTickOutcome::Applied { .. }
        ));
        assert!(
            supervisor
                .runner()
                .prev_action()
                .iter()
                .any(|&v| v.abs() > 1e-6)
        );
        yield_tasks(30).await;
        let _ = drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum);
        handle.command_handle().clear_command_mode();
        yield_tasks(20).await;
        let _ = drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum);

        // 4. Construct target feedback whose oldest sensor sample occurs at `sample_origin_comp_us`,
        //    deliver both frames 5 ms later, then tick at `sample_origin_comp_us + true_age_us`
        //    without any intervening Pong.
        tokio::time::advance(Duration::from_micros(2_000)).await;
        yield_tasks(10).await;
        let sample_origin_comp_us = handle.now_companion_us();
        let oldest_mcu_us = TRUE_OFFSET_US + sample_origin_comp_us;
        let (telem, jt) = match oldest {
            OldestSensor::ImuOldest => (
                make_telem(
                    oldest_mcu_us + 2_000,
                    oldest_mcu_us,
                    true,
                    Some(VehicleDomain::Biped),
                    ParamLoadStatus::Loaded,
                ),
                make_jt(oldest_mcu_us + 2_000, SPARSE_MASK_4DOF, [0; MAX_JOINTS]),
            ),
            OldestSensor::JointOldest => (
                make_telem(
                    oldest_mcu_us + 2_000,
                    oldest_mcu_us + 2_000,
                    true,
                    Some(VehicleDomain::Biped),
                    ParamLoadStatus::Loaded,
                ),
                make_jt(oldest_mcu_us, SPARSE_MASK_4DOF, [0; MAX_JOINTS]),
            ),
            OldestSensor::BothEqual => (
                make_telem(
                    oldest_mcu_us,
                    oldest_mcu_us,
                    true,
                    Some(VehicleDomain::Biped),
                    ParamLoadStatus::Loaded,
                ),
                make_jt(oldest_mcu_us, SPARSE_MASK_4DOF, [0; MAX_JOINTS]),
            ),
        };
        tokio::time::advance(Duration::from_micros(5_000)).await;
        yield_tasks(10).await;
        // Send the older MCU uptime frame first so MCU uptime stays monotonic on the wire
        // (avoids triggering `CompanionTrunkCore`'s uptime-regression boot invalidation).
        if matches!(oldest, OldestSensor::JointOldest) {
            let jw = encode_mcu_frame(&McuFrame::JointTelemetry(jt), &mut wire).unwrap();
            mcu.write_all(jw).await.unwrap();
            let tw = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut wire).unwrap();
            mcu.write_all(tw).await.unwrap();
        } else {
            let tw = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut wire).unwrap();
            mcu.write_all(tw).await.unwrap();
            let jw = encode_mcu_frame(&McuFrame::JointTelemetry(jt), &mut wire).unwrap();
            mcu.write_all(jw).await.unwrap();
        }
        mcu.flush().await.unwrap();
        yield_tasks(30).await;

        assert!(true_age_us >= 5_000);
        tokio::time::advance(Duration::from_micros(true_age_us - 5_000)).await;
        yield_tasks(10).await;

        let outcome = supervisor.step_tick(None);
        yield_tasks(30).await;
        let wire_cmds: Vec<CompanionCommand> =
            drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum)
                .into_iter()
                .filter_map(|f| match f {
                    CompanionFrame::Command(c) => Some(c),
                    _ => None,
                })
                .collect();

        if expect_applied {
            assert!(
                matches!(outcome, PolicyTickOutcome::Applied { .. }),
                "fresh control ({fwd_us}/{rev_us}, age={true_age_us}, {oldest:?}) must apply, got {outcome:?}"
            );
            assert!(
                supervisor
                    .runner()
                    .prev_action()
                    .iter()
                    .any(|&v| v.abs() > 1e-6),
                "fresh control must retain non-zero prev_action"
            );
            assert_eq!(
                wire_cmds.len(),
                1,
                "fresh control must emit exactly one wire LeggedJointTargets"
            );
            assert!(matches!(
                wire_cmds[0].mode,
                CompanionMode::LeggedJointTargets(_)
            ));
            assert!(
                wire_cmds[0].source_age_us <= POLICY_FEEDBACK_BUDGET_US,
                "fresh control wire source_age_us {} exceeded 50 ms budget",
                wire_cmds[0].source_age_us
            );
        } else {
            assert!(
                matches!(
                    outcome,
                    PolicyTickOutcome::Rejected(
                        PolicyTickReject::StaleOrInvalidImu | PolicyTickReject::StaleJointTelemetry
                    )
                ),
                "asymmetric over-budget case ({fwd_us}/{rev_us}, age={true_age_us}, {oldest:?}) must reject, got {outcome:?}"
            );
            assert_eq!(
                supervisor.runner().prev_action(),
                &[0.0; 4],
                "rejected asymmetric tick must zero prev_action"
            );
            assert!(
                wire_cmds.is_empty(),
                "rejected asymmetric tick ({fwd_us}/{rev_us}, age={true_age_us}, {oldest:?}) must emit zero wire targets, got {wire_cmds:?}"
            );
        }
        let _ = handle.shutdown().await;
    }

    // All four rows from the Round-2 asymmetric clock-sync table must reject:
    run_case(200, 200, 50_001, OldestSensor::BothEqual, false).await;
    run_case(200, 300, 50_001, OldestSensor::BothEqual, false).await;
    run_case(200, 300, 50_051, OldestSensor::BothEqual, false).await;
    // Repeat the worst asymmetric case (200 / 4,000, true age 51,000 us) across all three oldest
    // sensor orderings:
    run_case(200, 4_000, 51_000, OldestSensor::ImuOldest, false).await;
    run_case(200, 4_000, 51_000, OldestSensor::JointOldest, false).await;
    run_case(200, 4_000, 51_000, OldestSensor::BothEqual, false).await;
    // Fresh control under the exact same asymmetric 200 / 4,000 lock must succeed cleanly:
    run_case(200, 4_000, 15_000, OldestSensor::BothEqual, true).await;
}

// spec: policy-runner / 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
#[tokio::test(start_paused = true)]
async fn supervisor_staging_boundary_at_49995_and_49996_us_with_literal_wire_age() {
    const TRUE_OFFSET_US: u64 = 2_000_000;

    async fn run_boundary_case(stage_us: u64, expect_applied: bool) {
        let (comp, mut mcu) = tokio::io::duplex(32_768);
        let (rx, tx) = tokio::io::split(comp);
        let cfg = TrunkConfig {
            ping_interval_us: 150_000,
            command_interval_us: 20_000,
            tap_capacity: None,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(rx, tx, cfg).unwrap();
        let runner =
            PolicyRunner::from_onnx_path(bbpolicy_fixture("mlp_4dof.onnx"), sample_policy_config())
                .unwrap();
        let mut supervisor = PolicySupervisor::new(runner, handle.command_handle());
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let mut rx_accum = Vec::new();

        // 1. Send MCU Hello at t = 0 and lock ClockSync symmetrically (200 / 200 us) on the
        //    post-Hello Ping at t1 = 150_000 -> t4 = 150_400, sample_max = 2_000_200.
        let hello = encode_mcu_frame(
            &McuFrame::Hello(HelloFrame::current(0xA5A5_0002)),
            &mut wire,
        )
        .unwrap();
        mcu.write_all(hello).await.unwrap();
        mcu.flush().await.unwrap();
        yield_tasks(40).await;
        assert!(handle.observe_state().health.peer_build_id.is_some());
        let _ = drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum);

        tokio::time::advance(Duration::from_micros(150_000)).await;
        yield_tasks(40).await;
        let ping = drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum)
            .into_iter()
            .rev()
            .find_map(|f| match f {
                CompanionFrame::Ping(p) => Some(p),
                _ => None,
            })
            .expect("trunk must emit post-Hello Ping at t = 150 ms");
        assert_eq!(ping.t1_companion_tx_us, 150_000);
        tokio::time::advance(Duration::from_micros(400)).await; // t = 150_400
        yield_tasks(10).await;
        let pong = PongFrame {
            ping_seq: ping.ping_seq,
            t1_companion_tx_us: 150_000,
            t2_mcu_rx_us: TRUE_OFFSET_US + 150_200,
            t3_mcu_tx_us: TRUE_OFFSET_US + 150_200,
        };
        let pw = encode_mcu_frame(&McuFrame::Pong(pong), &mut wire).unwrap();
        mcu.write_all(pw).await.unwrap();
        mcu.flush().await.unwrap();
        yield_tasks(40).await;
        let lock_obs = handle.observe_state();
        assert!(lock_obs.health.clock_locked);
        assert_eq!(
            lock_obs.clock_sync_bounds,
            Some(ClockSyncBounds {
                offset_us: 2_000_000,
                sample_offset_bounds_us: (1_999_800, 2_000_200),
                last_accepted_t4_us: 150_400,
            })
        );

        // 2. Seed non-zero prev_action with one fresh tick at t = 150_400, then clear staged mode.
        let seed_mcu = TRUE_OFFSET_US + 150_400;
        let st = encode_mcu_frame(
            &McuFrame::Telemetry(make_telem(
                seed_mcu,
                seed_mcu,
                true,
                Some(VehicleDomain::Biped),
                ParamLoadStatus::Loaded,
            )),
            &mut wire,
        )
        .unwrap();
        mcu.write_all(st).await.unwrap();
        let sj = encode_mcu_frame(
            &McuFrame::JointTelemetry(make_jt(seed_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
            &mut wire,
        )
        .unwrap();
        mcu.write_all(sj).await.unwrap();
        mcu.flush().await.unwrap();
        yield_tasks(40).await;
        assert!(matches!(
            supervisor.step_tick(None),
            PolicyTickOutcome::Applied { .. }
        ));
        assert!(
            supervisor
                .runner()
                .prev_action()
                .iter()
                .any(|&v| v.abs() > 1e-6)
        );
        yield_tasks(30).await;
        let _ = drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum);
        handle.command_handle().clear_command_mode();
        yield_tasks(20).await;
        let _ = drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum);

        // 3. Deliver aligned feedback sampled at companion t = 160_000 (MCU 2_160_000) at
        //    companion t = 165_000. Hand derivation of conservative source at staging:
        //      base_upper_offset = 2_000_200
        //      span_from_t4 = stage_us - 150_400 = 59_364..=59_365 -> skew_bound_us = 6
        //      drift_guard = 25 + 6 = 31 -> upper_offset = 2_000_231
        //      conservative_source = 2_160_000 - 2_000_231 = 159_769
        //    Exact boundaries:
        //      stage_us = 159_769 + 49_995 = 209_764 -> scale_interval_upper_bound_us(49_995) = 50_000 (Applied)
        //      stage_us = 159_769 + 49_996 = 209_765 -> scale_interval_upper_bound_us(49_996) = 50_001 (Rejected)
        tokio::time::advance(Duration::from_micros(165_000 - handle.now_companion_us())).await;
        yield_tasks(10).await;
        assert_eq!(handle.now_companion_us(), 165_000);
        let sample_mcu = TRUE_OFFSET_US + 160_000;
        let tw = encode_mcu_frame(
            &McuFrame::Telemetry(make_telem(
                sample_mcu,
                sample_mcu,
                true,
                Some(VehicleDomain::Biped),
                ParamLoadStatus::Loaded,
            )),
            &mut wire,
        )
        .unwrap();
        mcu.write_all(tw).await.unwrap();
        let jw = encode_mcu_frame(
            &McuFrame::JointTelemetry(make_jt(sample_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
            &mut wire,
        )
        .unwrap();
        mcu.write_all(jw).await.unwrap();
        mcu.flush().await.unwrap();
        yield_tasks(40).await;

        tokio::time::advance(Duration::from_micros(stage_us - handle.now_companion_us())).await;
        yield_tasks(10).await;
        assert_eq!(handle.now_companion_us(), stage_us);

        let outcome = supervisor.step_tick(None);
        yield_tasks(40).await;
        let wire_cmds: Vec<CompanionCommand> =
            drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum)
                .into_iter()
                .filter_map(|f| match f {
                    CompanionFrame::Command(c) => Some(c),
                    _ => None,
                })
                .collect();

        if expect_applied {
            match outcome {
                PolicyTickOutcome::Applied {
                    source_companion_us,
                    ..
                } => assert_eq!(source_companion_us, 159_769),
                other => {
                    panic!("expected Applied at conservative source + 49_995 us, got {other:?}")
                }
            }
            assert!(
                supervisor
                    .runner()
                    .prev_action()
                    .iter()
                    .any(|&v| v.abs() > 1e-6),
                "applied boundary tick must retain non-zero prev_action"
            );
            assert_eq!(
                wire_cmds.len(),
                1,
                "applied boundary tick must emit exactly one wire LeggedJointTargets"
            );
            assert!(matches!(
                wire_cmds[0].mode,
                CompanionMode::LeggedJointTargets(_)
            ));
            assert_eq!(wire_cmds[0].source_age_us, 50_000);
        } else {
            assert_eq!(
                outcome,
                PolicyTickOutcome::Rejected(PolicyTickReject::StaleOrInvalidImu),
                "conservative source + 49_996 us must fail closed"
            );
            assert_eq!(
                supervisor.runner().prev_action(),
                &[0.0; 4],
                "rejected boundary tick must zero prev_action"
            );
            assert!(
                wire_cmds.is_empty(),
                "rejected boundary tick must emit zero wire targets, got {wire_cmds:?}"
            );
        }
        let _ = handle.shutdown().await;
    }

    // Exact inclusive boundary: conservative source (159_769) + 49_995 = 209_764 -> Applied, wire source_age_us == 50_000.
    run_boundary_case(209_764, true).await;
    // One microsecond over: conservative source (159_769) + 49_996 = 209_765 -> Rejected, zero prev_action, zero wire targets.
    run_boundary_case(209_765, false).await;
}

// spec: policy-runner / 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
#[tokio::test(start_paused = true)]
async fn production_50hz_policy_task_cadence_is_exact_under_paused_time() {
    const BASE_OFFSET_US: u64 = 5_000_000;

    let dir = std::env::temp_dir().join(format!("bbnav-prod-policy-paused-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let cfg_path = dir.join("policy_4dof.json");
    std::fs::write(
        &cfg_path,
        serde_json::to_string(&sample_policy_config()).unwrap(),
    )
    .unwrap();

    let (comp, mut mcu) = tokio::io::duplex(32_768);
    let (rx, tx) = tokio::io::split(comp);
    // Set `command_interval_us` to 1 s so ONLY `start_trunk_policy`'s 50 Hz `set_command_mode_for_boot`
    // triggers `writer_mode_rx.changed()` wire transmissions during the 150 ms cadence window.
    let trunk_cfg = TrunkConfig {
        ping_interval_us: 25_000,
        command_interval_us: 1_000_000,
        tap_capacity: None,
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(rx, tx, trunk_cfg).unwrap();
    let policy_task =
        start_trunk_policy(&bbpolicy_fixture("mlp_4dof.onnx"), &cfg_path, &handle).unwrap();

    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    let mut rx_accum = Vec::new();

    // 1. Send MCU Hello at t = 0 and confirm `peer_build_id` is installed before locking ClockSync
    //    on the clean post-Hello Ping at t = 25_000 us.
    let hello = encode_mcu_frame(
        &McuFrame::Hello(HelloFrame::current(0x7788_0002)),
        &mut wire,
    )
    .unwrap();
    mcu.write_all(hello).await.unwrap();
    mcu.flush().await.unwrap();
    yield_tasks(40).await;
    assert!(handle.observe_state().health.peer_build_id.is_some());
    let _ = drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum);

    // Advance to t = 25_000 us (next Ping after Hello; note policy_task ticks are at 0, 20, 40, 60, 80, 100 ms).
    tokio::time::advance(Duration::from_micros(25_000)).await;
    yield_tasks(40).await;
    let boot_frames = drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum);
    let ping0 = boot_frames
        .iter()
        .rev()
        .find_map(|f| match f {
            CompanionFrame::Ping(p) => Some(*p),
            _ => None,
        })
        .expect("trunk must emit post-Hello Ping at t = 25 ms");
    tokio::time::advance(Duration::from_micros(400)).await; // t = 25_400 us
    yield_tasks(10).await;
    let pong0 = PongFrame {
        ping_seq: ping0.ping_seq,
        t1_companion_tx_us: ping0.t1_companion_tx_us,
        t2_mcu_rx_us: BASE_OFFSET_US + ping0.t1_companion_tx_us + 200,
        t3_mcu_tx_us: BASE_OFFSET_US + ping0.t1_companion_tx_us + 200,
    };
    let pw0 = encode_mcu_frame(&McuFrame::Pong(pong0), &mut wire).unwrap();
    mcu.write_all(pw0).await.unwrap();
    mcu.flush().await.unwrap();
    yield_tasks(40).await;
    assert!(handle.observe_state().health.clock_locked);

    // Helper: push fresh legged McuTelemetry + JointTelemetry stamped at current paused time.
    async fn push_fresh_feedback(
        mcu: &mut tokio::io::DuplexStream,
        handle: &bbnav::CompanionTrunkHandle,
        wire: &mut [u8; MAX_WIRE_FRAME_LEN],
    ) {
        let now_mcu = BASE_OFFSET_US + handle.now_companion_us();
        let tw = encode_mcu_frame(
            &McuFrame::Telemetry(make_telem(
                now_mcu,
                now_mcu - 500,
                true,
                Some(VehicleDomain::Biped),
                ParamLoadStatus::Loaded,
            )),
            wire,
        )
        .unwrap();
        mcu.write_all(tw).await.unwrap();
        let jw = encode_mcu_frame(
            &McuFrame::JointTelemetry(make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
            wire,
        )
        .unwrap();
        mcu.write_all(jw).await.unwrap();
        mcu.flush().await.unwrap();
        yield_tasks(30).await;
    }

    // 2. Feed fresh feedback at t = 35_000 us and verify NO command fires before t = 40_000 us.
    tokio::time::advance(Duration::from_micros(9_600)).await; // t = 35_000 us
    push_fresh_feedback(&mut mcu, &handle, &mut wire).await;
    tokio::time::advance(Duration::from_micros(4_000)).await; // t = 39_000 us
    yield_tasks(30).await;
    let early_cmds: Vec<CompanionCommand> =
        drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum)
            .into_iter()
            .filter_map(|f| match f {
                CompanionFrame::Command(c) => Some(c),
                _ => None,
            })
            .collect();
    assert!(
        early_cmds.is_empty(),
        "no policy command may fire before the 40 ms tick (t=39 ms), got {early_cmds:?}"
    );

    // 3. Advance exact 1 ms to t = 40_000 us -> first healthy 50 Hz LeggedJointTargets MUST arrive!
    tokio::time::advance(Duration::from_micros(1_000)).await; // t = 40_000 us
    yield_tasks(40).await;
    let tick1_cmds: Vec<CompanionCommand> =
        drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum)
            .into_iter()
            .filter_map(|f| match f {
                CompanionFrame::Command(c) => Some(c),
                _ => None,
            })
            .collect();
    assert_eq!(
        tick1_cmds.len(),
        1,
        "expected exactly 1 command at t = 20 ms (first 50 Hz tick), got {tick1_cmds:?}"
    );
    assert!(matches!(
        tick1_cmds[0].mode,
        CompanionMode::LeggedJointTargets(_)
    ));
    assert!(tick1_cmds[0].source_age_us <= POLICY_FEEDBACK_BUDGET_US);
    let mut prev_cmd = tick1_cmds[0];

    // 4. Verify 3 consecutive 20 ms periods (40 ms, 60 ms, 80 ms):
    //    - Zero commands at +10 ms and +19 ms (catches faster-than-50 Hz regressions)
    //    - Exactly 1 command at exact +20 ms (catches 40 ms / half-rate or slower regressions!)
    for cycle in 1..=3u32 {
        tokio::time::advance(Duration::from_micros(10_000)).await;
        push_fresh_feedback(&mut mcu, &handle, &mut wire).await;
        let mid_cmds: Vec<CompanionCommand> =
            drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum)
                .into_iter()
                .filter_map(|f| match f {
                    CompanionFrame::Command(c) => Some(c),
                    _ => None,
                })
                .collect();
        assert!(
            mid_cmds.is_empty(),
            "cycle {cycle}: unexpected command at +10 ms: {mid_cmds:?}"
        );

        tokio::time::advance(Duration::from_micros(9_000)).await;
        push_fresh_feedback(&mut mcu, &handle, &mut wire).await;
        let pre_cmds: Vec<CompanionCommand> =
            drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum)
                .into_iter()
                .filter_map(|f| match f {
                    CompanionFrame::Command(c) => Some(c),
                    _ => None,
                })
                .collect();
        assert!(
            pre_cmds.is_empty(),
            "cycle {cycle}: unexpected command at +19 ms (before 20 ms boundary): {pre_cmds:?}"
        );

        tokio::time::advance(Duration::from_micros(1_000)).await;
        yield_tasks(40).await;
        let tick_cmds: Vec<CompanionCommand> =
            drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum)
                .into_iter()
                .filter_map(|f| match f {
                    CompanionFrame::Command(c) => Some(c),
                    _ => None,
                })
                .collect();
        assert_eq!(
            tick_cmds.len(),
            1,
            "cycle {cycle}: expected exactly 1 LeggedJointTargets at exact +20 ms boundary, got {tick_cmds:?}"
        );
        assert!(matches!(
            tick_cmds[0].mode,
            CompanionMode::LeggedJointTargets(_)
        ));
        assert!(tick_cmds[0].source_age_us <= POLICY_FEEDBACK_BUDGET_US);
        assert_eq!(tick_cmds[0].seq, prev_cmd.seq + 1);
        if cycle == 1 {
            // Second policy step uses non-zero prev_action from step 1, producing distinct targets.
            assert_ne!(
                tick_cmds[0].mode, prev_cmd.mode,
                "second 50 Hz tick must reflect updated prev_action"
            );
        }
        prev_cmd = tick_cmds[0];
    }

    // 5. Stopping the policy task ceases all further LeggedJointTargets emission across 100 ms.
    policy_task.stop().await;
    for _ in 0..5 {
        tokio::time::advance(Duration::from_micros(20_000)).await;
        push_fresh_feedback(&mut mcu, &handle, &mut wire).await;
        let post_stop_cmds: Vec<CompanionCommand> =
            drain_companion_frames_nonblocking(&mut mcu, &mut rx_accum)
                .into_iter()
                .filter_map(|f| match f {
                    CompanionFrame::Command(c) => Some(c),
                    _ => None,
                })
                .collect();
        assert!(
            post_stop_cmds.is_empty(),
            "zero commands may emit after policy_task.stop(), got {post_stop_cmds:?}"
        );
    }

    let _ = handle.shutdown().await;
    std::fs::remove_dir_all(&dir).unwrap();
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
                    let rx_cmds = ingest_endpoint_rx_bytes(&mut ep, now_mcu, &rx_buf[..n]);
                    if !rx_cmds.is_empty() {
                        let rx_at = Instant::now();
                        let mut guard = received_cmds_bg.lock().unwrap();
                        for cmd in rx_cmds {
                            guard.push((rx_at, cmd));
                        }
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
    let fault_a_deadline = Instant::now() + Duration::from_secs(1);
    while handle.observe_state().health.mcu_imu_latest_ok {
        assert!(
            Instant::now() < fault_a_deadline,
            "trunk failed to observe latest_read_ok == false"
        );
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    tokio::time::sleep(Duration::from_millis(50)).await;
    let count_after_settle = received_cmds.lock().unwrap().len();
    tokio::time::sleep(Duration::from_millis(90)).await;
    assert_eq!(
        received_cmds.lock().unwrap().len(),
        count_after_settle,
        "latest_read_ok == false must halt new LeggedJointTargets on wire"
    );

    // Recover and confirm commands resume.
    peer_mode.lock().unwrap().latest_read_ok = true;
    let recover_a_deadline = Instant::now() + Duration::from_millis(500);
    while received_cmds.lock().unwrap().len() <= count_after_settle
        && Instant::now() < recover_a_deadline
    {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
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
    let recover_b_deadline = Instant::now() + Duration::from_millis(500);
    while received_cmds.lock().unwrap().len() <= count_after_stale_jt
        && Instant::now() < recover_b_deadline
    {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(
        received_cmds.lock().unwrap().len() > count_after_stale_jt,
        "commands must resume after JointTelemetry recovers"
    );

    // 4. Wire case C: non-legged domain (Rover) halts new commands!
    peer_mode.lock().unwrap().domain = VehicleDomain::Rover;
    let fault_c_deadline = Instant::now() + Duration::from_secs(1);
    while handle.observe_state().health.mcu_domain != Some(VehicleDomain::Rover) {
        assert!(
            Instant::now() < fault_c_deadline,
            "trunk failed to observe VehicleDomain::Rover"
        );
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    tokio::time::sleep(Duration::from_millis(50)).await;
    let count_after_rover = received_cmds.lock().unwrap().len();
    tokio::time::sleep(Duration::from_millis(90)).await;
    assert_eq!(
        received_cmds.lock().unwrap().len(),
        count_after_rover,
        "non-legged domain must halt new LeggedJointTargets on wire"
    );

    // Recover to Biped and confirm commands resume.
    peer_mode.lock().unwrap().domain = VehicleDomain::Biped;
    let recover_c_deadline = Instant::now() + Duration::from_millis(500);
    while received_cmds.lock().unwrap().len() <= count_after_rover
        && Instant::now() < recover_c_deadline
    {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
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
            TOPIC_JOINT_TELEMETRY,
            bbnav::mcap_log::TOPIC_PARAM_SNAPSHOT,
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

    // Load both ONNX models before locking the duplex trunk so tract optimization never ages
    // fresh feedback between delivery and `step_tick`.
    let good_runner =
        PolicyRunner::from_onnx_path(bbpolicy_fixture("mlp_4dof.onnx"), sample_policy_config())
            .unwrap();
    let nan_runner = PolicyRunner::from_onnx_path(
        bbpolicy_fixture("nan_out_4dof.onnx"),
        sample_policy_config(),
    )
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

    let mut good_sup = PolicySupervisor::new(good_runner, handle.command_handle());
    assert!(matches!(
        good_sup.step_tick(None),
        PolicyTickOutcome::Applied { .. }
    ));
    let _ = wait_for_mcu_command(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        Duration::from_millis(250),
        |c| matches!(c.mode, CompanionMode::LeggedJointTargets(_)),
    )
    .await;
    handle.clear_command_mode();

    let _ = send_fresh_feedback_and_wait(
        &mut mcu,
        &mut endpoint,
        BASE_OFFSET_US,
        &handle,
        |now_mcu| {
            (
                make_telem(
                    now_mcu,
                    now_mcu - 500,
                    true,
                    Some(VehicleDomain::Quadruped),
                    ParamLoadStatus::Loaded,
                ),
                Some(make_jt(now_mcu, SPARSE_MASK_4DOF, [0; MAX_JOINTS])),
            )
        },
    )
    .await;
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
