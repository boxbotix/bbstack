// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::collections::{BTreeMap, BTreeSet};
use std::io::Cursor;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use bbcore::{
    JointBusTelemetry, JointOutputMode, LEGGED_CROUCH_DURATION_US, LeggedPosturePhase,
    LeggedSupervisorConfig, PHONEBOT_3S_VBUS_CUTOFF_MV,
};
use bbdxl::{
    DXL_FAULT_TIMEOUT_BIT, DXL_HEADER, DXL_INST_STATUS, DXL_INST_SYNC_READ, DXL_INST_SYNC_WRITE,
    XL430_ADDR_GOAL_POSITION, XL430_ADDR_PRESENT_VELOCITY, XL430_ADDR_TORQUE_ENABLE,
    XL430_SYNC_READ_TELEM_LEN, crc16, encode_instruction_packet,
};
use bbnav::mcap_log::{
    McapRecorder, TOPIC_COMMAND, TOPIC_DROPS, TOPIC_HEALTH, TOPIC_JOINT_TELEMETRY,
    TOPIC_POLICY_ACTION, TOPIC_POLICY_OBSERVATION, TOPIC_TELEMETRY, channel_specs,
    run_mcap_recorder, start_foxglove_live,
};
use bbnav::{
    BIPED_JOINT_MASK, BIPED_SERVO_COUNT, BblinkRejectReason, BblinkSupervisoryCmd,
    BblinkTeleopArbiter, BblinkVelocityCmd, BipedU2d2Controller, ClockSyncBounds,
    CompanionTrunkCore, JointClockDomain, JointTelemetryTap, LeggedTeleopPosture, LinkHealthState,
    POLICY_FEEDBACK_BUDGET_US, PolicySupervisor, PolicyTickOutcome, PolicyTickReject,
    PowerTelemetry, StagedCommandSnapshot, TrunkConfig, TrunkHealthSnapshot, TrunkStateObservation,
    U2d2Error, build_u2d2_serial_port_builder, parse_trunk_args, spawn_companion_trunk_io,
    spawn_companion_trunk_io_with_power, spawn_u2d2_jointbus_io, validate_feedback_with_clock_at,
    verify_or_set_ftdi_latency_timer,
};
use bbpolicy::{PolicyConfig, PolicyRunner};
use bbwire::{
    CompanionMode, ControlAuthority, HelloFrame, ImuTelemetry, JointTelemetry, LeggedJointTargets,
    MAX_JOINTS, MAX_WIRE_FRAME_LEN, McuFrame, McuTelemetry, McuTrunkEndpoint, ParamLoadStatus,
    VehicleDomain, decode_companion_frame, encode_mcu_frame, scale_interval_upper_bound_us,
};
use futures_util::{SinkExt, StreamExt};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio_tungstenite::tungstenite::client::IntoClientRequest;

fn temp_dir(label: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "bbnav-u2d2-{label}-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn make_health(state: LinkHealthState, clock_locked: bool) -> TrunkHealthSnapshot {
    TrunkHealthSnapshot {
        state,
        transport_closed: false,
        clock_locked,
        offset_us: clock_locked.then_some(500_000_000),
        last_rtt_us: clock_locked.then_some(400),
        valid_clock_samples: 4,
        rejected_clock_samples: 0,
        rx_frames_ok: 100,
        rx_telemetry_frames: 90,
        rx_pong_frames: 10,
        rx_hello_frames: 1,
        rx_decode_errors: 0,
        rx_schema_mismatches: 0,
        rx_wrong_direction: 0,
        unmatched_pongs: 0,
        tx_pings_sent: 10,
        tx_hellos_sent: 1,
        tx_commands_sent: 50,
        tx_write_timeouts: 0,
        last_rx_age_us: Some(4_000),
        peer_build_id: Some(0xBEEF_CAFE_0001_0002),
        mcu_domain: Some(VehicleDomain::Biped),
        mcu_param_status: Some(ParamLoadStatus::Loaded),
        mcu_crc_error_count: 0,
        mcu_schema_mismatch_count: 0,
        mcu_failsafe_count: 0,
        mcu_max_loop_dt_us: 1_000,
        mcu_imu_available: true,
        mcu_imu_latest_ok: true,
        mcu_imu_sample_age_us: Some(500),
        mcu_imu_fault_count: 0,
        power: PowerTelemetry::Sample {
            voltage_mv: 22_200,
            current_ma: Some(3_500),
        },
    }
}

fn make_biped_telem(uptime_us: u64, armed: bool, authority: ControlAuthority) -> McuTelemetry {
    McuTelemetry {
        uptime_us,
        domain: Some(VehicleDomain::Biped),
        param_status: ParamLoadStatus::Loaded,
        active_authority: authority,
        armed,
        arm_blockers: 0,
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        imu: ImuTelemetry::Sample {
            sample_mcu_us: uptime_us.saturating_sub(500),
            latest_read_ok: true,
            body_rates_rad_s: [0.0; 3],
            accel_body_m_s2: [0.0, 0.0, -9.80665],
            temp_c: 32.0,
        },
        imu_fault_count: 0,
        loop_dt_us: 1_000,
        max_loop_dt_us: 1_000,
        failsafe_count: 0,
        crc_error_count: 0,
        schema_mismatch_count: 0,
    }
}

fn make_obs(
    boot_epoch: u64,
    state: LinkHealthState,
    armed: bool,
    authority: ControlAuthority,
) -> TrunkStateObservation {
    let telem = make_biped_telem(500_100_000, armed, authority);
    TrunkStateObservation {
        boot_session_epoch: boot_epoch,
        clock_lock_epoch: 1,
        boot_loaded_confirmed_us: Some(1_000),
        telemetry: Some((telem, 100_000)),
        telemetry_in_current_lock_session: state == LinkHealthState::Healthy,
        param_snapshot: None,
        joint_telemetry: None,
        joint_telemetry_clock: None,
        clock_sync_bounds: (state == LinkHealthState::Healthy).then_some(ClockSyncBounds {
            offset_us: 500_000_000,
            sample_offset_bounds_us: (499_999_900, 500_000_100),
            last_accepted_t4_us: 100_000,
        }),
        health: make_health(state, state == LinkHealthState::Healthy),
        ark_stop_event_seq: 0,
        local_disarm_stop_seq: 0,
        local_posture_stop_seq: 0,
        walk_liveness_deadline_us: None,
    }
}

fn staged_snap(t_us: u64, mode: CompanionMode) -> StagedCommandSnapshot {
    StagedCommandSnapshot {
        revision: 1,
        staged_at_companion_us: t_us,
        source_companion_us: t_us,
        boot_session_epoch: Some(1),
        expires_at_companion_us: None,
        mode,
    }
}

fn active_masked_targets(mask: u16, pos: f32) -> CompanionMode {
    CompanionMode::LeggedJointTargets(
        LeggedJointTargets::from_physical(
            mask,
            &[pos; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[1.0; MAX_JOINTS],
            &[1.0; MAX_JOINTS],
        )
        .unwrap(),
    )
}

fn make_joint_bus_telem(now_us: u64, pos: f32, vel: f32, vbus_mv: u16) -> JointBusTelemetry {
    JointBusTelemetry {
        uptime_us: now_us,
        active_mask: BIPED_JOINT_MASK,
        pos_rad: [pos; MAX_JOINTS],
        vel_rad_s: [vel; MAX_JOINTS],
        trq_nm: [0.0; MAX_JOINTS],
        vbus_mv: [vbus_mv, 0],
        temp_c: [35; MAX_JOINTS],
        fault: [0; MAX_JOINTS],
    }
}

fn active_biped_targets(pos: f32) -> CompanionMode {
    CompanionMode::LeggedJointTargets(
        LeggedJointTargets::from_physical(
            BIPED_JOINT_MASK,
            &[pos; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[1.0; MAX_JOINTS],
            &[1.0; MAX_JOINTS],
        )
        .unwrap(),
    )
}

/// Independent hand-derived cosine crouch oracle matching `q0 + 0.5*(1 - cos(pi*t/700ms))*(q1 - q0)`.
fn independent_crouch_oracle(q0: f32, q1: f32, dt_us: u64) -> f32 {
    let frac = (dt_us as f64 / LEGGED_CROUCH_DURATION_US as f64).clamp(0.0, 1.0);
    let s = 0.5 * (1.0 - (std::f64::consts::PI * frac).cos());
    (f64::from(q0) + s * (f64::from(q1) - f64::from(q0))) as f32
}

fn non_trivial_biped_cfg() -> LeggedSupervisorConfig {
    LeggedSupervisorConfig::new(
        VehicleDomain::Biped,
        1,
        PHONEBOT_3S_VBUS_CUTOFF_MV,
        BIPED_JOINT_MASK,
        [-0.6; MAX_JOINTS],
        [0.4; MAX_JOINTS],
        0.6,
        1.8,
        1.0,
        1.0,
    )
    .unwrap()
}

/// Arms `ctrl` cleanly (disarmed -> clean ARK arm -> active `LeggedJointTargets` at `q_active`).
fn bring_controller_to_active(ctrl: &mut BipedU2d2Controller, start_us: u64, q_active: f32) -> u64 {
    let mut t = start_us;
    let disarmed_obs = make_obs(
        1,
        LinkHealthState::Healthy,
        false,
        ControlAuthority::CompanionAutonomous,
    );
    let armed_obs = make_obs(
        1,
        LinkHealthState::Healthy,
        true,
        ControlAuthority::CompanionAutonomous,
    );

    // 1. Clean disarmed observation (arms latch & primes local mux Disarmed).
    let s0 = ctrl.step(
        t,
        &disarmed_obs,
        None,
        &make_joint_bus_telem(t, 0.0, 0.0, 11_200),
        false,
    );
    assert!(!s0.mux_armed_after);
    assert_eq!(s0.supervisor_out.command.mode, JointOutputMode::TorqueOff);

    // 2. ARK reports armed=true with stationary joints and healthy rail -> arms into ArmedIdle (TorqueOff).
    t += 10_000;
    let s1 = ctrl.step(
        t,
        &armed_obs,
        None,
        &make_joint_bus_telem(t, 0.0, 0.0, 11_200),
        false,
    );
    assert!(s1.mux_armed_after);
    assert_eq!(s1.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);
    assert_eq!(s1.supervisor_out.command.mode, JointOutputMode::TorqueOff);

    // 3. Active LeggedJointTargets enters CompanionActive (`ImpedanceControl`, all 13 joints).
    t += 10_000;
    let s2 = ctrl.step(
        t,
        &armed_obs,
        Some(staged_snap(t, active_biped_targets(q_active))),
        &make_joint_bus_telem(t, q_active, 0.0, 11_200),
        false,
    );
    assert!(s2.mux_armed_after);
    assert_eq!(s2.supervisor_out.phase, LeggedPosturePhase::CompanionActive);
    assert_eq!(
        s2.supervisor_out.command.mode,
        JointOutputMode::ImpedanceControl
    );
    assert_eq!(s2.supervisor_out.command.active_mask, BIPED_JOINT_MASK);
    t
}

/// Asserts that a triggered active stop executes the exact `700 ms` damped cosine descent from
/// `q_start` to `-0.6 rad` without restarting on repeated triggers or returning targets, then
/// transitions to `TorqueOff` and disarms locally requiring a fresh arm cycle.
fn assert_active_stop_crouch_to_torque_off(
    ctrl: &mut BipedU2d2Controller,
    t0: u64,
    q_start: f32,
    mut obs_for_tick: impl FnMut(u64) -> TrunkStateObservation,
    mut mode_for_tick: impl FnMut(u64) -> Option<StagedCommandSnapshot>,
    mut telem_for_tick: impl FnMut(u64) -> JointBusTelemetry,
) {
    let q_rest = -0.6f32;
    for dt in [0u64, 175_000, 350_000, 525_000, 690_000] {
        let t = t0 + dt;
        let obs = obs_for_tick(t);
        let mode = mode_for_tick(t);
        let jt = telem_for_tick(t);
        let step = ctrl.step(t, &obs, mode, &jt, false);
        assert!(
            matches!(
                step.supervisor_out.phase,
                LeggedPosturePhase::Crouching { start_us, lock_until_disarm: true } if start_us == t0
            ),
            "expected non-restarting locked crouch at dt={dt}, got {:?}",
            step.supervisor_out.phase
        );
        assert_eq!(
            step.supervisor_out.command.mode,
            JointOutputMode::ImpedanceControl
        );
        assert_eq!(step.supervisor_out.command.active_mask, BIPED_JOINT_MASK);
        let expected = independent_crouch_oracle(q_start, q_rest, dt);
        for (i, target) in step
            .supervisor_out
            .command
            .targets
            .iter()
            .enumerate()
            .take(BIPED_SERVO_COUNT)
        {
            assert!(
                (target.pos_rad - expected).abs() < 1e-5,
                "joint {i} at dt={dt}: got {}, expected {expected}",
                target.pos_rad
            );
            assert_eq!(target.tau_ff_nm, 0.0);
        }
    }

    // At dt = 700_000 us, crouch finishes -> TorqueOff + local mux disarmed.
    let t_done = t0 + LEGGED_CROUCH_DURATION_US;
    let obs = obs_for_tick(t_done);
    let mode = mode_for_tick(t_done);
    let jt = telem_for_tick(t_done);
    let done = ctrl.step(t_done, &obs, mode, &jt, false);
    assert_eq!(done.supervisor_out.command.mode, JointOutputMode::TorqueOff);
    assert_eq!(done.supervisor_out.command.active_mask, 0);
    assert!(!done.mux_armed_after);
    assert!(!ctrl.is_local_armed());

    // Attempting to stay armed with ARK still armed=true (without a clean disarm cycle) MUST stay disarmed
    // even with neutral BellyFlopPerch staging!
    let t_retry = t_done + 10_000;
    let armed_obs = make_obs(
        1,
        LinkHealthState::Healthy,
        true,
        ControlAuthority::CompanionAutonomous,
    );
    let retry = ctrl.step(
        t_retry,
        &armed_obs,
        Some(staged_snap(t_retry, CompanionMode::BellyFlopPerch)),
        &make_joint_bus_telem(t_retry, q_rest, 0.0, 11_400),
        false,
    );
    assert!(!retry.mux_armed_after);
    assert_eq!(
        retry.supervisor_out.command.mode,
        JointOutputMode::TorqueOff
    );
}

// spec: dxl-bus / Single-process Linux `U2D2` `100 Hz` `Biped` `JointBus` runner and FTDI `1 ms` latency (`crates/bbnav`)
#[test]
fn ftdi_latency_timer_verifies_readonly_1ms_sets_16_to_1_and_fails_closed_on_errors() {
    let dir = temp_dir("ftdi");
    let dev_dir = dir.join("dev");
    let sysfs_root = dir.join("sysfs");
    std::fs::create_dir_all(&dev_dir).unwrap();
    std::fs::create_dir_all(sysfs_root.join("ttyUSB0")).unwrap();

    let tty_dev = dev_dir.join("ttyUSB0");
    std::fs::write(&tty_dev, b"").unwrap();
    let by_id = dev_dir.join("usb-FTDI_U2D2");
    #[cfg(unix)]
    std::os::unix::fs::symlink(&tty_dev, &by_id).unwrap();

    let timer_file = sysfs_root.join("ttyUSB0").join("latency_timer");

    // 1. Existing read-only `1` succeeds without needing write access (direct & symlink).
    std::fs::write(&timer_file, b"1\n").unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&timer_file, std::fs::Permissions::from_mode(0o444)).unwrap();
    }
    assert_eq!(
        verify_or_set_ftdi_latency_timer(&tty_dev, &sysfs_root).unwrap(),
        1
    );
    #[cfg(unix)]
    assert_eq!(
        verify_or_set_ftdi_latency_timer(&by_id, &sysfs_root).unwrap(),
        1
    );

    // 2. Writable `16` -> updated to `1` and verified on read-back.
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&timer_file, std::fs::Permissions::from_mode(0o644)).unwrap();
    }
    std::fs::write(&timer_file, b"16\n").unwrap();
    assert_eq!(
        verify_or_set_ftdi_latency_timer(&tty_dev, &sysfs_root).unwrap(),
        1
    );
    assert_eq!(std::fs::read_to_string(&timer_file).unwrap().trim(), "1");

    // 3. Unwritable `16` (`0o444`) fails closed (skip only if running as root uid 0).
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::write(&timer_file, b"16\n").unwrap();
        std::fs::set_permissions(&timer_file, std::fs::Permissions::from_mode(0o444)).unwrap();
        let is_root = std::process::Command::new("id")
            .arg("-u")
            .output()
            .ok()
            .and_then(|o| String::from_utf8(o.stdout).ok())
            .is_some_and(|s| s.trim() == "0");
        if !is_root {
            assert!(matches!(
                verify_or_set_ftdi_latency_timer(&tty_dev, &sysfs_root),
                Err(U2d2Error::LatencyTimerWriteFailed { current_ms: 16, .. })
            ));
        }
        std::fs::set_permissions(&timer_file, std::fs::Permissions::from_mode(0o644)).unwrap();
    }

    // 4. Invalid values (`0`, non-numeric), missing sysfs file, and nonexistent/empty paths fail closed.
    for bad in ["0\n", "not-a-number\n", ""] {
        std::fs::write(&timer_file, bad).unwrap();
        assert!(matches!(
            verify_or_set_ftdi_latency_timer(&tty_dev, &sysfs_root),
            Err(U2d2Error::LatencyTimerInvalid { .. })
        ));
    }
    std::fs::remove_file(&timer_file).unwrap();
    assert!(matches!(
        verify_or_set_ftdi_latency_timer(&tty_dev, &sysfs_root),
        Err(U2d2Error::LatencyTimerMissing { .. })
    ));
    assert!(matches!(
        verify_or_set_ftdi_latency_timer(PathBuf::from("").as_path(), &sysfs_root),
        Err(U2d2Error::InvalidDevicePath(_))
    ));
    assert!(matches!(
        verify_or_set_ftdi_latency_timer(dir.join("no-such-tty").as_path(), &sysfs_root),
        Err(U2d2Error::InvalidDevicePath(_))
    ));

    let _builder = build_u2d2_serial_port_builder("/dev/ttyUSB0");
    std::fs::remove_dir_all(&dir).unwrap();
}

// spec: wire-link / Opt-in `bbnav trunk --dxl-serial` CLI validation, exclusivity, and companion-clock `JointTelemetry` observation
#[test]
fn dxl_serial_cli_validation_exclusivity_and_clock_domain_observation() {
    // Default config keeps dxl_serial = None (passive).
    let def = parse_trunk_args(&[]).unwrap();
    assert_eq!(def.dxl_serial, None);

    // Valid standalone & combined with policy/mcap.
    let standalone =
        parse_trunk_args(&["--dxl-serial".to_string(), "/dev/ttyUSB0".to_string()]).unwrap();
    assert_eq!(standalone.dxl_serial.as_deref(), Some("/dev/ttyUSB0"));

    let combined = parse_trunk_args(&[
        "--dxl-serial".to_string(),
        "/dev/ttyUSB0".to_string(),
        "--policy-onnx".to_string(),
        "/tmp/p.onnx".to_string(),
        "--policy-config".to_string(),
        "/tmp/p.json".to_string(),
        "--mcap-out".to_string(),
        "/tmp/out.mcap".to_string(),
    ])
    .unwrap();
    assert_eq!(combined.dxl_serial.as_deref(), Some("/dev/ttyUSB0"));

    // Reject empty, missing value, --bench-hold, and --mavlink-udp.
    for bad in [
        vec!["--dxl-serial".to_string()],
        vec!["--dxl-serial".to_string(), "   ".to_string()],
        vec![
            "--dxl-serial".to_string(),
            "/dev/ttyUSB0".to_string(),
            "--bench-hold".to_string(),
        ],
        vec![
            "--dxl-serial".to_string(),
            "/dev/ttyUSB0".to_string(),
            "--mavlink-udp".to_string(),
            "127.0.0.1:14550".to_string(),
        ],
    ] {
        assert!(
            parse_trunk_args(&bad).is_err(),
            "expected error for {bad:?}"
        );
    }

    // CompanionTrunkCore distinguishes Companion vs Mcu joint telemetry clock domain.
    let mut core = CompanionTrunkCore::new(200_000, 5_000, 500);
    let local_jt = JointTelemetry::from_physical(
        42_000,
        BIPED_JOINT_MASK,
        &[0.1; MAX_JOINTS],
        &[0.0; MAX_JOINTS],
        &[0.0; MAX_JOINTS],
        &[0.0; MAX_JOINTS],
        &[0.0; MAX_JOINTS],
        [11_100, 0],
        [30; MAX_JOINTS],
        [0; MAX_JOINTS],
    )
    .unwrap();
    core.publish_local_joint_telemetry(local_jt, 42_500);
    let obs_local = core.observe_state(43_000);
    assert_eq!(obs_local.joint_telemetry, Some((local_jt, 42_500)));
    assert_eq!(
        obs_local.joint_telemetry_clock,
        Some(JointClockDomain::Companion)
    );

    // MCU wire JointTelemetry tags JointClockDomain::Mcu.
    let mcu_jt = JointTelemetry::from_physical(
        9_000_000,
        BIPED_JOINT_MASK,
        &[0.2; MAX_JOINTS],
        &[0.0; MAX_JOINTS],
        &[0.0; MAX_JOINTS],
        &[0.0; MAX_JOINTS],
        &[0.0; MAX_JOINTS],
        [11_200, 0],
        [31; MAX_JOINTS],
        [0; MAX_JOINTS],
    )
    .unwrap();
    let mut frame_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let frame_bytes = encode_mcu_frame(&McuFrame::JointTelemetry(mcu_jt), &mut frame_buf).unwrap();
    let _ = core.ingest_rx_bytes(50_000, frame_bytes);
    let obs_mcu = core.observe_state(51_000);
    assert_eq!(obs_mcu.joint_telemetry, Some((mcu_jt, 50_000)));
    assert_eq!(obs_mcu.joint_telemetry_clock, Some(JointClockDomain::Mcu));
}

// spec: dxl-bus / `U2D2` `Biped` active-stop crouch outcomes and crash boundary (`crates/bbnav`)
#[test]
fn u2d2_biped_controller_active_stops_drive_700ms_crouch_to_torque_off_and_preserve_t0() {
    let q_active = 0.5f32;

    // 0. Hot-start safety: starting with ARK already armed=true without seeing clean disarm stays TorqueOff,
    //    AND missing telemetry / stale / wrong domain / unloaded params / boot change NEVER prime arming
    //    and ALWAYS invalidate an earlier clean disarmed observation.
    {
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let armed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        // Startup before any telemetry arrives must NOT prime arming.
        let mut missing_obs = armed_obs;
        missing_obs.telemetry = None;
        let s_missing = ctrl.step(
            90_000,
            &missing_obs,
            Some(staged_snap(90_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(90_000, 0.0, 0.0, 11_200),
            false,
        );
        assert!(!s_missing.mux_armed_after);
        for k in 0..5u64 {
            let t = 100_000 + k * 10_000;
            let s = ctrl.step(
                t,
                &armed_obs,
                Some(staged_snap(t, CompanionMode::BellyFlopPerch)),
                &make_joint_bus_telem(t, 0.0, 0.0, 11_200),
                false,
            );
            assert!(!s.mux_armed_after);
            assert_eq!(s.supervisor_out.command.mode, JointOutputMode::TorqueOff);
        }

        // Clean disarm followed by session loss (Stale / boot change / wrong domain / unloaded)
        // invalidates permission so a subsequent armed frame with neutral staging is refused.
        let disarmed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            false,
            ControlAuthority::CompanionAutonomous,
        );
        let mut wrong_domain_obs = disarmed_obs;
        wrong_domain_obs.telemetry.as_mut().unwrap().0.domain = Some(VehicleDomain::Quadruped);
        let mut unloaded_obs = disarmed_obs;
        unloaded_obs.telemetry.as_mut().unwrap().0.param_status =
            ParamLoadStatus::CorruptUnrecovered;
        let stale_armed_obs = make_obs(
            1,
            LinkHealthState::Stale,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        let boot2_armed_obs = make_obs(
            2,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        let override_disarmed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            false,
            ControlAuthority::DirectCrsfOverride,
        );
        let failsafe_disarmed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            false,
            ControlAuthority::McuFailsafe,
        );
        let mut latched_stop_armed_obs = armed_obs;
        latched_stop_armed_obs.ark_stop_event_seq = 1;
        for (idx, breaker) in [
            missing_obs,
            wrong_domain_obs,
            unloaded_obs,
            stale_armed_obs,
            boot2_armed_obs,
            override_disarmed_obs,
            failsafe_disarmed_obs,
            latched_stop_armed_obs,
        ]
        .into_iter()
        .enumerate()
        {
            let mut c = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
            let base = 200_000 + (idx as u64) * 100_000;
            let _ = c.step(
                base,
                &disarmed_obs,
                Some(staged_snap(base, CompanionMode::BellyFlopPerch)),
                &make_joint_bus_telem(base, 0.0, 0.0, 11_200),
                false,
            );
            let _ = c.step(
                base + 10_000,
                &breaker,
                Some(staged_snap(base + 10_000, CompanionMode::BellyFlopPerch)),
                &make_joint_bus_telem(base + 10_000, 0.0, 0.0, 11_200),
                false,
            );
            let mut follow_armed = armed_obs;
            follow_armed.boot_session_epoch = breaker.boot_session_epoch;
            follow_armed.ark_stop_event_seq = breaker.ark_stop_event_seq;
            let s_refused = c.step(
                base + 20_000,
                &follow_armed,
                Some(staged_snap(base + 20_000, CompanionMode::BellyFlopPerch)),
                &make_joint_bus_telem(base + 20_000, 0.0, 0.0, 11_200),
                false,
            );
            assert!(
                !s_refused.mux_armed_after,
                "case {idx} must invalidate clean disarm permission"
            );
        }

        // Controller constructed after prior trunk stop events (non-zero initial stop seqs)
        // initializes its baseline cleanly on tick 0 without mistaking prior history for a stop.
        {
            let mut c = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
            let mut init_disarmed = disarmed_obs;
            init_disarmed.ark_stop_event_seq = 7;
            init_disarmed.local_disarm_stop_seq = 3;
            init_disarmed.local_posture_stop_seq = 5;
            let mut init_armed = armed_obs;
            init_armed.ark_stop_event_seq = 7;
            init_armed.local_disarm_stop_seq = 3;
            init_armed.local_posture_stop_seq = 5;
            let _ = c.step(
                100_000,
                &init_disarmed,
                None,
                &make_joint_bus_telem(100_000, 0.0, 0.0, 11_200),
                false,
            );
            let s_init_arm = c.step(
                110_000,
                &init_armed,
                None,
                &make_joint_bus_telem(110_000, 0.0, 0.0, 11_200),
                false,
            );
            assert!(
                s_init_arm.mux_armed_after,
                "pre-existing stop seqs at tick 0 must initialize baseline cleanly"
            );
        }

        // Exact reviewer probe: continuously armed ARK -> Stale outage -> 700 ms crouch -> TorqueOff
        // -> +710 ms still Stale (Disarmed) -> +720 ms Healthy armed with neutral staging -> MUST NOT rearm!
        // Then real disarmed Biped observation -> armed Biped observation DOES rearm cleanly!
        let mut c = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_act = bring_controller_to_active(&mut c, 100_000, q_active);
        let t0 = t_act + 10_000;
        let stale_obs = make_obs(
            1,
            LinkHealthState::Stale,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        for dt in [0u64, 350_000, 700_000, 710_000] {
            let t = t0 + dt;
            let _ = c.step(
                t,
                &stale_obs,
                Some(staged_snap(t, CompanionMode::BellyFlopPerch)),
                &make_joint_bus_telem(t, q_active, 0.0, 11_200),
                false,
            );
        }
        assert!(!c.is_local_armed());
        let s_no_rearm = c.step(
            t0 + 720_000,
            &armed_obs,
            Some(staged_snap(t0 + 720_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(t0 + 720_000, -0.6, 0.0, 11_200),
            false,
        );
        assert!(
            !s_no_rearm.mux_armed_after,
            "Stale outage must never grant rearm permission while ARK stays armed"
        );
        // Real disarmed Biped observation in the healthy session -> armed Biped DOES arm!
        let _ = c.step(
            t0 + 730_000,
            &disarmed_obs,
            Some(staged_snap(t0 + 730_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(t0 + 730_000, -0.6, 0.0, 11_200),
            false,
        );
        let s_real_rearm = c.step(
            t0 + 740_000,
            &armed_obs,
            Some(staged_snap(t0 + 740_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(t0 + 740_000, -0.6, 0.0, 11_200),
            false,
        );
        assert!(s_real_rearm.mux_armed_after);
        assert_eq!(
            s_real_rearm.supervisor_out.phase,
            LeggedPosturePhase::ArmedIdle
        );
    }

    // 0b. Pre-arm boundaries: exact 10_200 mV refuses arming while 10_201 mV with neutral
    //     BellyFlopPerch arms cleanly into ArmedIdle; ArmedIdle stays armed across 300 ms of
    //     None staging, whereas CompanionActive with None staging trips > 200 ms failsafe crouch.
    {
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let disarmed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            false,
            ControlAuthority::CompanionAutonomous,
        );
        let armed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        // Boot-while-armed: without first observing a disarmed ARK frame, arming must stay refused
        // even across multiple healthy ticks.
        for t in [80_000u64, 90_000u64] {
            let s_boot_armed = ctrl.step(
                t,
                &armed_obs,
                Some(staged_snap(t, CompanionMode::BellyFlopPerch)),
                &make_joint_bus_telem(t, 0.0, 0.0, 11_200),
                false,
            );
            assert!(!s_boot_armed.mux_armed_after);
        }
        // Clean disarmed ARK frame with healthy rail primes arming without latching VBUS cutoff.
        let _ = ctrl.step(
            100_000,
            &disarmed_obs,
            Some(staged_snap(100_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(100_000, 0.0, 0.0, 11_200),
            false,
        );
        // Exact 10_200 mV cutoff refuses arming even when the VBUS latch was not previously set
        // (must stay in Disarmed without transiently arming into FaultLatchedTorqueOff).
        let s_low = ctrl.step(
            110_000,
            &armed_obs,
            Some(staged_snap(110_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(110_000, 0.0, 0.0, 10_200),
            false,
        );
        assert!(!s_low.mux_armed_after);
        assert_eq!(s_low.supervisor_out.phase, LeggedPosturePhase::Disarmed);
        assert!(!s_low.supervisor_out.request_mux_disarm);
        // Disarmed healthy at 10_201 mV clears VBUS latch; moving joints or non-neutral targets still refuse arming.
        let _ = ctrl.step(
            120_000,
            &disarmed_obs,
            Some(staged_snap(120_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(120_000, 0.0, 0.0, 10_201),
            false,
        );
        let s_moving = ctrl.step(
            122_000,
            &armed_obs,
            Some(staged_snap(122_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(122_000, 0.0, 0.2, 10_201),
            false,
        );
        assert!(!s_moving.mux_armed_after);
        let s_non_neutral = ctrl.step(
            124_000,
            &armed_obs,
            Some(staged_snap(124_000, active_biped_targets(0.5))),
            &make_joint_bus_telem(124_000, 0.0, 0.0, 10_201),
            false,
        );
        assert!(!s_non_neutral.mux_armed_after);
        let s_arm = ctrl.step(
            130_000,
            &armed_obs,
            Some(staged_snap(130_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(130_000, 0.0, 0.0, 10_201),
            false,
        );
        assert!(s_arm.mux_armed_after);
        assert_eq!(s_arm.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);

        // ArmedIdle stays armed across neutral BellyFlopPerch staging and across 300 ms of staged_mode == None.
        let s_idle_neutral = ctrl.step(
            200_000,
            &armed_obs,
            Some(staged_snap(200_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(200_000, 0.0, 0.0, 11_200),
            false,
        );
        assert!(s_idle_neutral.mux_armed_after);
        assert_eq!(
            s_idle_neutral.supervisor_out.phase,
            LeggedPosturePhase::ArmedIdle
        );
        let s_idle = ctrl.step(
            430_000,
            &armed_obs,
            None,
            &make_joint_bus_telem(430_000, 0.0, 0.0, 11_200),
            false,
        );
        assert!(s_idle.mux_armed_after);
        assert_eq!(s_idle.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);

        // Enter CompanionActive, then withhold staged_mode past 200 ms -> trips McuFailsafe crouch!
        let s_act = ctrl.step(
            440_000,
            &armed_obs,
            Some(staged_snap(440_000, active_biped_targets(q_active))),
            &make_joint_bus_telem(440_000, q_active, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_act.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        let t_fail = 440_000 + 200_001;
        let s_fail = ctrl.step(
            t_fail,
            &armed_obs,
            None,
            &make_joint_bus_telem(t_fail, q_active, 0.0, 11_200),
            false,
        );
        assert!(matches!(
            s_fail.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: true,
                ..
            }
        ));
    }

    // 1. Remote ARK armed-to-disarmed from active U2D2 control -> 700 ms cosine crouch -> TorqueOff -> local disarm.
    {
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_active = bring_controller_to_active(&mut ctrl, 100_000, q_active);
        let t0 = t_active + 10_000;
        let disarmed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            false,
            ControlAuthority::CompanionAutonomous,
        );
        // Even if returning LeggedJointTargets are still staged, remote disarm blocks motion immediately.
        assert_active_stop_crouch_to_torque_off(
            &mut ctrl,
            t0,
            q_active,
            |_| disarmed_obs,
            |t| Some(staged_snap(t, active_biped_targets(0.9))),
            |t| make_joint_bus_telem(t, q_active, 0.0, 11_200),
        );
    }

    // 2. Companion Disarm, CrouchSafe (BellyFlopPerch), HoldPosition.
    for stop_mode in [
        CompanionMode::Disarmed,
        CompanionMode::BellyFlopPerch,
        CompanionMode::HoldPosition,
    ] {
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_active = bring_controller_to_active(&mut ctrl, 100_000, q_active);
        let t0 = t_active + 10_000;
        let armed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        assert_active_stop_crouch_to_torque_off(
            &mut ctrl,
            t0,
            q_active,
            |_| armed_obs,
            // Repeat stop trigger on first tick, then attempt returning motion targets mid-crouch (must not cancel/restart!).
            |t| {
                if t == t0 {
                    Some(staged_snap(t, stop_mode))
                } else {
                    Some(staged_snap(t, active_biped_targets(0.9)))
                }
            },
            |t| make_joint_bus_telem(t, q_active, 0.0, 11_200),
        );
    }

    // 3. ARK FPV DirectCrsfOverride, McuFailsafe, UART7 Stale timeout, and MCU reboot (boot_session_epoch + 1).
    let fault_obs_cases = [
        make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::DirectCrsfOverride,
        ),
        make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::McuFailsafe,
        ),
        make_obs(
            1,
            LinkHealthState::Stale,
            true,
            ControlAuthority::CompanionAutonomous,
        ),
        make_obs(
            2,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        ),
    ];
    for fault_obs in fault_obs_cases {
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_active = bring_controller_to_active(&mut ctrl, 100_000, q_active);
        let t0 = t_active + 10_000;
        assert_active_stop_crouch_to_torque_off(
            &mut ctrl,
            t0,
            q_active,
            |_| fault_obs,
            |t| Some(staged_snap(t, active_biped_targets(0.9))),
            |t| make_joint_bus_telem(t, q_active, 0.0, 11_200),
        );
    }

    // 4. Servo-rail sag <= 10_200 mV (and 0 mV all-silent) with voltage rebound to 11_400 mV mid-crouch:
    //    VBUS latch stays set across rebound and drives full 700 ms crouch -> TorqueOff -> local disarm.
    for sag_mv in [10_200u16, 0u16] {
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_active = bring_controller_to_active(&mut ctrl, 100_000, q_active);
        let t0 = t_active + 10_000;
        let armed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        assert_active_stop_crouch_to_torque_off(
            &mut ctrl,
            t0,
            q_active,
            |_| armed_obs,
            |t| Some(staged_snap(t, active_biped_targets(0.9))),
            |t| {
                // Voltage sags at t0, then rebounds to 11_400 mV on every subsequent tick!
                let mv = if t == t0 { sag_mv } else { 11_400 };
                make_joint_bus_telem(t, q_active, 0.0, mv)
            },
        );
    }

    // 5. Clean SIGINT/SIGTERM (`request_shutdown()`).
    {
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_active = bring_controller_to_active(&mut ctrl, 100_000, q_active);
        let t0 = t_active + 10_000;
        ctrl.request_shutdown();
        let armed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        assert_active_stop_crouch_to_torque_off(
            &mut ctrl,
            t0,
            q_active,
            |_| armed_obs,
            |t| Some(staged_snap(t, active_biped_targets(0.9))),
            |t| make_joint_bus_telem(t, q_active, 0.0, 11_200),
        );
        assert!(ctrl.is_shutdown_settled());
    }

    // 6. Real local RC-low (`real_local_rc_low = true`) retains Row T0 same-tick TorqueOff veto
    //    from both CompanionActive and mid-Crouching!
    {
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_active = bring_controller_to_active(&mut ctrl, 100_000, q_active);
        let t_veto = t_active + 10_000;
        let armed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        let veto = ctrl.step(
            t_veto,
            &armed_obs,
            Some(staged_snap(t_veto, active_biped_targets(0.9))),
            &make_joint_bus_telem(t_veto, q_active, 0.0, 11_200),
            true,
        );
        assert_eq!(veto.supervisor_out.phase, LeggedPosturePhase::Disarmed);
        assert_eq!(veto.supervisor_out.command.mode, JointOutputMode::TorqueOff);
        assert!(!veto.mux_armed_after);
    }

    // 7. Sparse 4-axis mask (`0x000F`) vs full 13-axis mask (`0x1FFF`) crouch write intersection:
    //    rail sag, remote disarm, and shutdown stops MUST keep IDs 5..=13 Torque Enable = 0 with
    //    ZERO Goal Position writes across the entire 700 ms descent.
    for trigger_kind in ["rail_sag", "remote_disarm", "shutdown"] {
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let disarmed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            false,
            ControlAuthority::CompanionAutonomous,
        );
        let armed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        let _ = ctrl.step(
            100_000,
            &disarmed_obs,
            None,
            &make_joint_bus_telem(100_000, 0.0, 0.0, 11_200),
            false,
        );
        let _ = ctrl.step(
            110_000,
            &armed_obs,
            None,
            &make_joint_bus_telem(110_000, 0.0, 0.0, 11_200),
            false,
        );
        let sparse_mask = 0x000Fu16;
        let s_act = ctrl.step(
            120_000,
            &armed_obs,
            Some(staged_snap(
                120_000,
                active_masked_targets(sparse_mask, q_active),
            )),
            &make_joint_bus_telem(120_000, q_active, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_act.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(s_act.supervisor_out.command.active_mask, sparse_mask);

        if trigger_kind == "shutdown" {
            ctrl.request_shutdown();
        }
        let t0 = 130_000u64;
        for dt in [0u64, 175_000, 350_000, 690_000] {
            let t = t0 + dt;
            let obs = if trigger_kind == "remote_disarm" {
                disarmed_obs
            } else {
                armed_obs
            };
            let vbus = if trigger_kind == "rail_sag" && dt == 0 {
                10_200
            } else {
                11_200
            };
            let s = ctrl.step(
                t,
                &obs,
                Some(staged_snap(t, active_masked_targets(sparse_mask, 0.9))),
                &make_joint_bus_telem(t, q_active, 0.0, vbus),
                false,
            );
            assert!(matches!(
                s.supervisor_out.phase,
                LeggedPosturePhase::Crouching {
                    lock_until_disarm: true,
                    ..
                }
            ));
            assert_eq!(
                s.supervisor_out.command.active_mask, sparse_mask,
                "{trigger_kind} at dt={dt} must not newly energize inactive axes 5..=13"
            );
            let expected_pos = independent_crouch_oracle(q_active, -0.6, dt);
            for (i, target) in s.supervisor_out.command.targets.iter().enumerate().take(4) {
                assert!(
                    (target.pos_rad - expected_pos).abs() < 1e-5,
                    "{trigger_kind} dt={dt} active axis {i} mismatch"
                );
            }
            for (i, target) in s.supervisor_out.command.targets.iter().enumerate().skip(4) {
                assert_eq!(
                    *target,
                    bbcore::JointAxisTarget::ZERO,
                    "{trigger_kind} dt={dt} inactive axis {i} target must be ZERO"
                );
            }
            let mut pos_arr = [0.0f32; BIPED_SERVO_COUNT];
            for (i, slot) in pos_arr.iter_mut().enumerate() {
                *slot = s.supervisor_out.command.targets[i].pos_rad;
            }
            let plan = bbdxl::plan_xl430_writes(
                &bbnav::BIPED_SERVO_IDS,
                s.supervisor_out.command.mode == JointOutputMode::ImpedanceControl,
                s.supervisor_out.command.active_mask,
                &pos_arr,
            );
            assert_eq!(plan.torque_mask, sparse_mask);
            assert_eq!(plan.goal_count, 4);
            let goal_ids: Vec<u8> = plan.goal_entries[..plan.goal_count]
                .iter()
                .map(|&(id, _)| id)
                .collect();
            assert_eq!(goal_ids, vec![1, 2, 3, 4]);
            for &(id, en) in &plan.torque_entries {
                assert_eq!(en, id <= 4, "{trigger_kind}: unexpected torque on ID {id}");
            }
        }
        let s_done = ctrl.step(
            t0 + LEGGED_CROUCH_DURATION_US,
            &armed_obs,
            None,
            &make_joint_bus_telem(t0 + LEGGED_CROUCH_DURATION_US, -0.6, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_done.supervisor_out.command.mode,
            JointOutputMode::TorqueOff
        );
        assert!(!s_done.mux_armed_after);
    }
}

fn fixture_4dof_policy() -> (PolicyConfig, PathBuf) {
    let cfg = PolicyConfig {
        active_mask: 0b0000_0000_0000_1111,
        q_default_rad: [0.0; MAX_JOINTS],
        q_min_rad: [-2.0; MAX_JOINTS],
        q_max_rad: [2.0; MAX_JOINTS],
        action_scale: [0.25; MAX_JOINTS],
        action_clip: 1.0,
        kp_scale: [1.0; MAX_JOINTS],
        kd_scale: [0.5; MAX_JOINTS],
    };
    let onnx = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("bbpolicy")
        .join("tests")
        .join("fixtures")
        .join("mlp_4dof.onnx");
    (cfg, onnx)
}

async fn lock_duplex_biped_trunk(
    handle: &bbnav::CompanionTrunkHandle,
    mcu_stream: &mut tokio::io::DuplexStream,
    mcu_offset_us: u64,
) -> McuTrunkEndpoint {
    let mut ep = McuTrunkEndpoint::new();
    let mut rx_buf = [0u8; 512];
    let mut tx_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let hello = McuFrame::Hello(HelloFrame {
        wire_version: bbwire::WIRE_PROTOCOL_VERSION,
        schema_hash: bbwire::WIRE_SCHEMA_HASH,
        build_id: 0x1234_5678_9ABC_DEF0,
        session_nonce: ep.session_nonce(),
        last_arm_seq: None,
    });
    let hbytes = encode_mcu_frame(&hello, &mut tx_buf).unwrap();
    mcu_stream.write_all(hbytes).await.unwrap();

    for _ in 0..80 {
        let now_c = handle.now_companion_us();
        let now_m = now_c + mcu_offset_us;
        let telem = make_biped_telem(now_m, true, ControlAuthority::CompanionAutonomous);
        let tbytes = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut tx_buf).unwrap();
        mcu_stream.write_all(tbytes).await.unwrap();
        tokio::task::yield_now().await;
        if let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(1), mcu_stream.read(&mut rx_buf)).await
            && n > 0
        {
            let rx_m = handle.now_companion_us() + mcu_offset_us;
            let _ = ep.ingest_rx_bytes(rx_m, &rx_buf[..n]);
            while let Some(pbytes) = ep.encode_next_pong(rx_m, &mut tx_buf).unwrap() {
                mcu_stream.write_all(pbytes).await.unwrap();
            }
            tokio::task::yield_now().await;
        }
        tokio::time::advance(Duration::from_millis(5)).await;
        tokio::task::yield_now().await;
        let obs = handle.observe_state();
        if obs.health.state == LinkHealthState::Healthy
            && obs.health.clock_locked
            && obs.telemetry_in_current_lock_session
            && obs.boot_loaded_confirmed_us.is_some()
        {
            return ep;
        }
    }
    panic!("duplex biped trunk did not lock");
}

// spec: policy-runner / Companion-clock local `U2D2` `JointTelemetry` fusion into `50 Hz` `PolicySupervisor` and `U2D2` `Biped` deadman crouch
#[tokio::test(start_paused = true)]
async fn companion_clock_bounded_age_entry_staging_and_u2d2_bblink_deadman_crouch() {
    // 1. Exact 100 ppm bounded-age arithmetic oracle:
    //    49_995 us raw -> 50_000 us bounded (PASS); 49_996 us raw -> 50_001 us bounded (FAIL).
    assert_eq!(
        scale_interval_upper_bound_us(49_995),
        POLICY_FEEDBACK_BUDGET_US
    );
    assert_eq!(
        scale_interval_upper_bound_us(49_996),
        POLICY_FEEDBACK_BUDGET_US + 1
    );

    let big_offset_us = 500_000_000i64;
    let now_c = 1_000_000u64;
    let bounds = ClockSyncBounds {
        offset_us: big_offset_us,
        sample_offset_bounds_us: (big_offset_us, big_offset_us),
        last_accepted_t4_us: now_c,
    };
    let telem = make_biped_telem(
        (now_c as i64 + big_offset_us) as u64,
        true,
        ControlAuthority::CompanionAutonomous,
    );
    let make_local_jt = |sample_c_us: u64, fault0: u8| {
        let mut fault = [0u8; MAX_JOINTS];
        fault[0] = fault0;
        JointTelemetry::from_physical(
            sample_c_us,
            0b0000_0000_0000_1111,
            &[0.1; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            [11_200, 0],
            [30; MAX_JOINTS],
            fault,
        )
        .unwrap()
    };

    // 49_995 us raw elapsed passes; 49_996 us fails; future sample (> rx) fails.
    let jt_pass = make_local_jt(now_c - 49_995, 0);
    assert!(
        validate_feedback_with_clock_at(
            now_c,
            bounds,
            &telem,
            now_c,
            &jt_pass,
            now_c,
            JointClockDomain::Companion
        )
        .is_ok()
    );
    let jt_fail = make_local_jt(now_c - 49_996, 0);
    assert_eq!(
        validate_feedback_with_clock_at(
            now_c,
            bounds,
            &telem,
            now_c,
            &jt_fail,
            now_c,
            JointClockDomain::Companion
        ),
        Err(PolicyTickReject::StaleJointTelemetry)
    );
    let jt_future = make_local_jt(now_c + 1, 0);
    assert_eq!(
        validate_feedback_with_clock_at(
            now_c,
            bounds,
            &telem,
            now_c,
            &jt_future,
            now_c,
            JointClockDomain::Companion
        ),
        Err(PolicyTickReject::StaleJointTelemetry)
    );

    // 2. End-to-end PolicySupervisor with huge MCU offset (+500 s) + local Companion JointTelemetry,
    //    checking both entry and staging freshness (newer local sample during inference cannot rescue stale entry).
    let (comp, mut mcu) = tokio::io::duplex(8192);
    let (rx, tx) = tokio::io::split(comp);
    let handle = spawn_companion_trunk_io(rx, tx, TrunkConfig::default()).unwrap();
    // Helper to keep duplex MCU trunk Healthy & ClockSync locked while advancing paused time.
    async fn pump_healthy_ms(
        handle: &bbnav::CompanionTrunkHandle,
        mcu: &mut tokio::io::DuplexStream,
        ep: &mut McuTrunkEndpoint,
        mcu_offset_us: u64,
        total_ms: u64,
    ) {
        let mut rx_buf = [0u8; 512];
        let mut tx_buf = [0u8; MAX_WIRE_FRAME_LEN];
        for _ in 0..(total_ms / 10) {
            tokio::time::advance(Duration::from_millis(10)).await;
            let now_m = handle.now_companion_us() + mcu_offset_us;
            let tb = encode_mcu_frame(
                &McuFrame::Telemetry(make_biped_telem(
                    now_m,
                    true,
                    ControlAuthority::CompanionAutonomous,
                )),
                &mut tx_buf,
            )
            .unwrap();
            mcu.write_all(tb).await.unwrap();
            tokio::task::yield_now().await;
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(0), mcu.read(&mut rx_buf)).await
                && n > 0
            {
                let rx_m = handle.now_companion_us() + mcu_offset_us;
                let _ = ep.ingest_rx_bytes(rx_m, &rx_buf[..n]);
                while let Some(pb) = ep.encode_next_pong(rx_m, &mut tx_buf).unwrap() {
                    mcu.write_all(pb).await.unwrap();
                }
            }
            tokio::task::yield_now().await;
        }
    }

    let mut ep = lock_duplex_biped_trunk(&handle, &mut mcu, 500_000_000).await;

    let (pcfg, onnx_path) = fixture_4dof_policy();
    let runner = PolicyRunner::from_onnx_path(&onnx_path, pcfg).unwrap();
    let cmd = handle.command_handle();
    let mut sup = PolicySupervisor::new(runner, cmd.clone());

    pump_healthy_ms(&handle, &mut mcu, &mut ep, 500_000_000, 60).await;
    let t_now = cmd.now_companion_us();
    cmd.update_local_joint_telemetry(make_local_jt(t_now, 0), t_now);
    let first = sup.step_tick(None);
    assert!(
        matches!(first, PolicyTickOutcome::Applied { .. }),
        "expected Applied, got {first:?}"
    );

    // Staging check: sample is valid at entry, newer faulted local joint vetoes staging!
    let t_entry = cmd.now_companion_us();
    cmd.update_local_joint_telemetry(make_local_jt(t_entry - 49_990, 0), t_entry);
    let cmd_hook = cmd.clone();
    let outcome = sup.step_tick_with_post_infer_hook(None, move || {
        let now_h = cmd_hook.now_companion_us();
        cmd_hook.update_local_joint_telemetry(make_local_jt(now_h, DXL_FAULT_TIMEOUT_BIT), now_h);
    });
    assert!(matches!(
        outcome,
        PolicyTickOutcome::Rejected(PolicyTickReject::Policy(_))
    ));

    // 3. BblinkTeleopArbiter U2D2 Biped deadman crouch vs Stand preservation vs non-U2D2 parity.
    let (pcfg2, onnx_path2) = fixture_4dof_policy();
    let runner2 = PolicyRunner::from_onnx_path(&onnx_path2, pcfg2).unwrap();
    let sup2 = PolicySupervisor::new(runner2, cmd.clone());
    let mut arbiter = BblinkTeleopArbiter::new(1, cmd.clone(), Some(sup2)).unwrap();
    arbiter.set_u2d2_deadman_crouch(true);

    let t_cur = cmd.now_companion_us();
    cmd.update_local_joint_telemetry(make_local_jt(t_cur, 0), t_cur);
    assert!(arbiter.handle_link_state([0xAA; 16], 2));

    // Stand works without any Walk velocity stream even past 300 ms.
    let t_stand = cmd.now_companion_us();
    assert_eq!(
        arbiter.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: t_stand,
                deadline_mono_us: t_stand + 1_000_000,
                raw_cmd: 7, // Stand
                param: 0.0,
            },
            t_stand,
            t_stand,
        ),
        None
    );
    pump_healthy_ms(&handle, &mut mcu, &mut ep, 500_000_000, 350).await;
    let t_after_stand = cmd.now_companion_us();
    cmd.update_local_joint_telemetry(make_local_jt(t_after_stand, 0), t_after_stand);
    let _ = arbiter.step_tick(t_after_stand);
    assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::Stand);

    // Enter Walk, send a velocity packet, then let >= 300 ms elapse -> MUST transition to CrouchSafe (BellyFlopPerch)!
    let t_walk = cmd.now_companion_us();
    assert_eq!(
        arbiter.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: t_walk,
                deadline_mono_us: t_walk + 1_000_000,
                raw_cmd: 8, // Walk
                param: 0.0,
            },
            t_walk,
            t_walk,
        ),
        None
    );
    assert_eq!(
        arbiter.handle_teleop_velocity_at(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: t_walk,
                deadline_mono_us: t_walk + 300_000,
                frame: 8, // BODY_NED
                vx_m_s: 0.3,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            t_walk,
            t_walk,
        ),
        None
    );
    assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::Walk);

    pump_healthy_ms(&handle, &mut mcu, &mut ep, 500_000_000, 300).await;
    let t_exp = cmd.now_companion_us();
    cmd.update_local_joint_telemetry(make_local_jt(t_exp, 0), t_exp);
    let _ = arbiter.step_tick(t_exp);
    assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::CrouchSafe);
    assert!(matches!(
        cmd.latest_staged_command(),
        Some(StagedCommandSnapshot {
            mode: CompanionMode::BellyFlopPerch,
            ..
        })
    ));

    // LinkState::Unavailable while in Stand immediately transitions to CrouchSafe in U2D2 mode.
    let t_stand2 = cmd.now_companion_us();
    assert_eq!(
        arbiter.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: t_stand2,
                deadline_mono_us: t_stand2 + 1_000_000,
                raw_cmd: 7,
                param: 0.0,
            },
            t_stand2,
            t_stand2,
        ),
        None
    );
    assert!(arbiter.handle_link_state([0xAA; 16], 0xFF));
    assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::CrouchSafe);

    let _ = handle.shutdown().await;
}

type TorqueWriteLog = Arc<Mutex<Vec<Vec<(u8, bool)>>>>;
type GoalWriteLog = Arc<Mutex<Vec<Vec<(u8, u32)>>>>;

/// Minimal mock 13-servo XL430-W250-T responder observing Sync Write (Torque Enable / Goal Position)
/// and answering Sync Read (Addr 128, 19 B) with configurable per-servo voltage and temperature.
async fn run_mock_xl430_bus(
    mut stream: tokio::io::DuplexStream,
    observed_torque_writes: TorqueWriteLog,
    observed_goal_writes: GoalWriteLog,
    vbus_0p1v: u16,
    temp_c: u8,
) {
    let mut buf = Vec::<u8>::new();
    let mut chunk = [0u8; 256];
    let mut resp_buf = [0u8; 64];
    while let Ok(n) = stream.read(&mut chunk).await {
        if n == 0 {
            break;
        }
        buf.extend_from_slice(&chunk[..n]);
        while buf.len() >= 9 {
            let Some(pos) = buf.windows(4).position(|w| w == DXL_HEADER) else {
                buf.clear();
                break;
            };
            if pos > 0 {
                buf.drain(..pos);
            }
            if buf.len() < 7 {
                break;
            }
            let pkt_len = usize::from(u16::from_le_bytes([buf[5], buf[6]]));
            let total = 7 + pkt_len;
            if buf.len() < total {
                break;
            }
            let expected_crc = crc16(&buf[..total - 2]);
            let actual_crc = u16::from_le_bytes([buf[total - 2], buf[total - 1]]);
            if expected_crc != actual_crc {
                buf.drain(..4);
                continue;
            }
            let frame: Vec<u8> = buf.drain(..total).collect();
            let inst = frame[7];
            let params = &frame[8..total - 2];
            if inst == DXL_INST_SYNC_WRITE && params.len() >= 4 {
                let addr = u16::from_le_bytes([params[0], params[1]]);
                let dlen = usize::from(u16::from_le_bytes([params[2], params[3]]));
                let body = &params[4..];
                if addr == XL430_ADDR_TORQUE_ENABLE && dlen == 1 {
                    let mut entries = Vec::new();
                    for &[id, en] in body.as_chunks::<2>().0 {
                        entries.push((id, en != 0));
                    }
                    observed_torque_writes.lock().unwrap().push(entries);
                } else if addr == XL430_ADDR_GOAL_POSITION && dlen == 4 {
                    let mut entries = Vec::new();
                    for &[id, b0, b1, b2, b3] in body.as_chunks::<5>().0 {
                        let ticks = u32::from_le_bytes([b0, b1, b2, b3]);
                        entries.push((id, ticks));
                    }
                    observed_goal_writes.lock().unwrap().push(entries);
                }
            } else if inst == DXL_INST_SYNC_READ && params.len() >= 4 {
                let addr = u16::from_le_bytes([params[0], params[1]]);
                let dlen = u16::from_le_bytes([params[2], params[3]]);
                if addr == XL430_ADDR_PRESENT_VELOCITY && dlen == XL430_SYNC_READ_TELEM_LEN {
                    for &id in &params[4..] {
                        let mut p = [0u8; 20];
                        p[0] = 0; // no hardware error
                        p[1..5].copy_from_slice(&0i32.to_le_bytes()); // vel = 0
                        p[5..9].copy_from_slice(&2048i32.to_le_bytes()); // pos = 0 rad
                        p[17..19].copy_from_slice(&vbus_0p1v.to_le_bytes());
                        p[19] = temp_c;
                        let rlen =
                            encode_instruction_packet(id, DXL_INST_STATUS, &p, &mut resp_buf)
                                .unwrap();
                        if stream.write_all(&resp_buf[..rlen]).await.is_err() {
                            return;
                        }
                    }
                    let _ = stream.flush().await;
                }
            }
        }
    }
}

// spec: dxl-bus / Single-process Linux `U2D2` `100 Hz` `Biped` `JointBus` runner and FTDI `1 ms` latency (`crates/bbnav`)
// spec: telemetry-mcap / Self-describing `/joint/telemetry` `.mcap` and read-only Foxglove channel
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn u2d2_100hz_mock_bus_soak_and_mcap_foxglove_joint_telemetry_validation() {
    // 1. Spawn trunk with tap enabled + distinct ARK 12S PAB board power (22_400 mV, 1_850 mA),
    //    mock MCU peer streaming disarmed Biped McuTelemetry, and spawn_u2d2_jointbus_io against
    //    mock 13-servo XL430 bus (11_100 mV, 37 C).
    let (comp, mut mcu) = tokio::io::duplex(16_384);
    let (trunk_rx, trunk_tx) = tokio::io::split(comp);
    let cfg = TrunkConfig {
        tap_capacity: Some(256),
        ..TrunkConfig::default()
    };
    let board_power = PowerTelemetry::Sample {
        voltage_mv: 22_400,
        current_ma: Some(1_850),
    };
    let handle = spawn_companion_trunk_io_with_power(trunk_rx, trunk_tx, cfg, board_power).unwrap();
    let rec_rx = handle.tap_receiver().unwrap();
    let live_rx = handle.tap_receiver().unwrap();

    let live = start_foxglove_live("127.0.0.1:0".parse().unwrap(), live_rx)
        .await
        .unwrap();
    let port = live.port();
    let tcp = tokio::net::TcpStream::connect(("127.0.0.1", port))
        .await
        .unwrap();
    let mut req = format!("ws://127.0.0.1:{port}")
        .into_client_request()
        .unwrap();
    req.headers_mut()
        .insert("sec-websocket-protocol", "foxglove.sdk.v1".parse().unwrap());
    let (mut ws, _) = tokio_tungstenite::client_async(req, tcp).await.unwrap();

    // Verify Foxglove serverInfo advertises ZERO clientPublish / parameters / services capabilities
    // and advertises all 7 trunk channels including `/joint/telemetry`.
    let mut advertised_topics = BTreeMap::<String, (u64, serde_json::Value)>::new();
    let mut saw_server_info = false;
    while !saw_server_info || !advertised_topics.contains_key(TOPIC_JOINT_TELEMETRY) {
        let msg = tokio::time::timeout(Duration::from_secs(2), ws.next())
            .await
            .expect("foxglove handshake timeout")
            .unwrap()
            .unwrap();
        if let tokio_tungstenite::tungstenite::Message::Text(txt) = msg {
            let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
            match v["op"].as_str() {
                Some("serverInfo") => {
                    saw_server_info = true;
                    let caps = v["capabilities"].as_array().unwrap();
                    for cap in caps {
                        let c = cap.as_str().unwrap_or("");
                        assert_ne!(c, "clientPublish");
                        assert_ne!(c, "parameters");
                        assert_ne!(c, "services");
                    }
                }
                Some("advertise") => {
                    for ch in v["channels"].as_array().unwrap() {
                        let topic = ch["topic"].as_str().unwrap().to_string();
                        let id = ch["id"].as_u64().unwrap();
                        let schema: serde_json::Value =
                            serde_json::from_str(ch["schema"].as_str().unwrap()).unwrap();
                        advertised_topics.insert(topic, (id, schema));
                    }
                }
                _ => {}
            }
        }
    }
    for expected in [
        TOPIC_TELEMETRY,
        TOPIC_COMMAND,
        TOPIC_HEALTH,
        TOPIC_DROPS,
        TOPIC_POLICY_OBSERVATION,
        TOPIC_POLICY_ACTION,
        TOPIC_JOINT_TELEMETRY,
    ] {
        assert!(
            advertised_topics.contains_key(expected),
            "missing {expected}"
        );
    }

    // Subscribe to BOTH `/trunk/health` (ARK 12S PAB board power) AND `/joint/telemetry` (XL430 servo power).
    let (health_ch_id, health_schema) = &advertised_topics[TOPIC_HEALTH];
    let (joint_ch_id, joint_schema) = &advertised_topics[TOPIC_JOINT_TELEMETRY];
    let fg_health_validator = jsonschema::validator_for(health_schema).unwrap();
    let fg_joint_validator = jsonschema::validator_for(joint_schema).unwrap();
    ws.send(tokio_tungstenite::tungstenite::Message::Text(
        serde_json::json!({
            "op": "subscribe",
            "subscriptions": [
                { "id": 1, "channelId": health_ch_id },
                { "id": 2, "channelId": joint_ch_id }
            ]
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();

    // Start mock 13-servo XL430 bus (11.1 V = 111, 37 C) + 100 Hz U2D2 runner.
    let (dxl_host, dxl_bus) = tokio::io::duplex(16_384);
    let (dxl_rx, dxl_tx) = tokio::io::split(dxl_host);
    let torque_log = Arc::new(Mutex::new(Vec::new()));
    let goal_log = Arc::new(Mutex::new(Vec::new()));
    let mock_task = tokio::spawn(run_mock_xl430_bus(
        dxl_bus,
        Arc::clone(&torque_log),
        Arc::clone(&goal_log),
        111,
        37,
    ));
    let dxl_task = spawn_u2d2_jointbus_io(
        dxl_rx,
        dxl_tx,
        &handle,
        1,
        LeggedSupervisorConfig::phonebot_biped_default(),
    );

    // Feed disarmed Biped McuTelemetry so passive soak runs cleanly.
    let mut tx_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let tbytes = encode_mcu_frame(
        &McuFrame::Telemetry(make_biped_telem(
            10_000,
            false,
            ControlAuthority::McuFailsafe,
        )),
        &mut tx_buf,
    )
    .unwrap();
    let _ = mcu.write_all(tbytes).await;

    // Wait for at least 3 100 Hz cycles of local XL430 telemetry.
    let mut saw_local = false;
    for _ in 0..40 {
        let obs = handle.observe_state();
        if let Some((jt, _)) = obs.joint_telemetry
            && obs.joint_telemetry_clock == Some(JointClockDomain::Companion)
            && jt.active_mask == BIPED_JOINT_MASK
            && jt.vbus_mv == [11_100, 0]
            && jt.temp_c[0] == 37
        {
            saw_local = true;
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(
        saw_local,
        "expected local 100 Hz Companion JointTelemetry with 11_100 mV and 37 C"
    );

    // Also inject one JointTelemetryTap containing NaN to prove non-finite floats serialize as null.
    handle
        .command_handle()
        .publish_joint_telemetry(|tick_us, offset| JointTelemetryTap {
            tick_companion_us: tick_us,
            clock_offset_us: offset,
            uptime_us: tick_us,
            clock_domain: JointClockDomain::Companion,
            active_mask: BIPED_JOINT_MASK,
            pos_rad: [Some(f32::NAN); MAX_JOINTS],
            vel_rad_s: [Some(f32::INFINITY); MAX_JOINTS],
            trq_nm: [Some(0.0); MAX_JOINTS],
            vbus_mv: [11_100, 0],
            servo_vbus_mv: Some([11_100; MAX_JOINTS]),
            temp_c: [37; MAX_JOINTS],
            fault: [0; MAX_JOINTS],
            supervisor_phase: Some("disarmed".to_string()),
            latency_timer_ms: Some(1),
        });

    // Every passive soak torque write must keep all 13 servos Torque Enable = 0 and emit zero Goal Positions.
    {
        let writes = torque_log.lock().unwrap();
        assert!(!writes.is_empty());
        for batch in writes.iter() {
            assert_eq!(batch.len(), BIPED_SERVO_COUNT);
            assert!(batch.iter().all(|&(_, en)| !en));
        }
        assert!(goal_log.lock().unwrap().is_empty());
    }

    // Receive live subscribed Foxglove binary messages on BOTH `/trunk/health` (ARK 12S PAB)
    // and `/joint/telemetry` (XL430) and validate actual payloads against their advertised schemas.
    let mut fg_saw_health_board_power = false;
    let mut fg_saw_joint_servo_power = false;
    let fg_deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    while (!fg_saw_health_board_power || !fg_saw_joint_servo_power)
        && tokio::time::Instant::now() < fg_deadline
    {
        if let Ok(Some(Ok(tokio_tungstenite::tungstenite::Message::Binary(bin)))) =
            tokio::time::timeout(Duration::from_millis(500), ws.next()).await
            && bin.len() >= 13
            && bin[0] == 0x01
        {
            let sub_id = u32::from_le_bytes(bin[1..5].try_into().unwrap());
            let payload: serde_json::Value = serde_json::from_slice(&bin[13..]).unwrap();
            match sub_id {
                1 => {
                    assert!(
                        fg_health_validator.is_valid(&payload),
                        "invalid live Foxglove /trunk/health: {payload}"
                    );
                    if payload["power_available"].as_bool() == Some(true)
                        && payload["battery_voltage_mv"].as_u64() == Some(22_400)
                        && payload["battery_current_ma"].as_i64() == Some(1_850)
                    {
                        fg_saw_health_board_power = true;
                    }
                }
                2 => {
                    assert!(
                        fg_joint_validator.is_valid(&payload),
                        "invalid live Foxglove /joint/telemetry: {payload}"
                    );
                    if payload["vbus_mv"][0].as_u64() == Some(11_100)
                        && payload["servo_vbus_mv"][0].as_u64() == Some(11_100)
                        && payload["temp_c"][0].as_i64() == Some(37)
                        && payload["latency_timer_ms"].as_u64() == Some(1)
                    {
                        fg_saw_joint_servo_power = true;
                    }
                }
                _ => {}
            }
        }
    }
    assert!(
        fg_saw_health_board_power,
        "expected subscribed live Foxglove /trunk/health with distinct ARK 12S PAB 22_400 mV / 1_850 mA"
    );
    assert!(
        fg_saw_joint_servo_power,
        "expected subscribed live Foxglove /joint/telemetry with distinct XL430 11_100 mV / 37 C"
    );

    // Graceful shutdown before trunk shutdown so final tap messages flush into MCAP!
    dxl_task.stop_graceful().await.unwrap();
    mock_task.abort();
    let _ = handle.shutdown().await;

    // Drain tap into an in-memory MCAP file on a blocking thread and validate every message
    // against its embedded jsonschema.
    let recorder =
        McapRecorder::new(Cursor::new(Vec::new()), 1, 1_700_000_000_000_000_000, 0).unwrap();
    let (cursor, _summary) =
        tokio::task::spawn_blocking(move || run_mcap_recorder(rec_rx, recorder))
            .await
            .unwrap()
            .unwrap();
    let mcap_bytes = cursor.into_inner();

    let mut joint_msgs = 0usize;
    let mut saw_nan_null = false;
    let mut saw_servo_vbus = false;
    let mut saw_mcap_board_power = false;
    let mut schema_validators = BTreeMap::<u16, jsonschema::Validator>::new();
    let mut topic_by_channel = BTreeMap::<u16, String>::new();

    for msg in mcap::MessageStream::new(&mcap_bytes).unwrap() {
        let msg = msg.unwrap();
        let ch = msg.channel;
        topic_by_channel
            .entry(ch.id)
            .or_insert_with(|| ch.topic.clone());
        let validator = schema_validators.entry(ch.id).or_insert_with(|| {
            let schema_record = ch.schema.as_ref().expect("embedded jsonschema");
            assert_eq!(schema_record.encoding, "jsonschema");
            let schema_val: serde_json::Value =
                serde_json::from_slice(&schema_record.data).unwrap();
            jsonschema::validator_for(&schema_val).unwrap()
        });
        let payload: serde_json::Value = serde_json::from_slice(&msg.data).unwrap();
        assert!(
            validator.is_valid(&payload),
            "invalid message on {}: {payload}",
            ch.topic
        );
        if ch.topic == TOPIC_HEALTH
            && payload["power_available"].as_bool() == Some(true)
            && payload["battery_voltage_mv"].as_u64() == Some(22_400)
            && payload["battery_current_ma"].as_i64() == Some(1_850)
        {
            saw_mcap_board_power = true;
        }
        if ch.topic == TOPIC_JOINT_TELEMETRY {
            joint_msgs += 1;
            if payload["pos_rad"][0].is_null() && payload["vel_rad_s"][0].is_null() {
                saw_nan_null = true;
            }
            if payload["servo_vbus_mv"][0].as_u64() == Some(11_100)
                && payload["temp_c"][0].as_i64() == Some(37)
                && payload["latency_timer_ms"].as_u64() == Some(1)
            {
                saw_servo_vbus = true;
            }
        }
    }
    assert!(joint_msgs >= 2);
    assert!(
        saw_mcap_board_power,
        "expected MCAP /trunk/health with distinct ARK 12S PAB 22_400 mV / 1_850 mA"
    );
    assert!(
        saw_nan_null,
        "expected non-finite floats to serialize as JSON null"
    );
    assert!(
        saw_servo_vbus,
        "expected per-servo 11_100 mV, 37 C, and latency_timer_ms=1"
    );

    // Verify channel_specs preserves all prior topics in exact order (`/joint/telemetry` 7th,
    // `/mcu/param_snapshot` 8th).
    let spec_topics: Vec<&str> = channel_specs().iter().map(|s| s.topic).collect();
    assert_eq!(spec_topics.len(), 8);
    assert_eq!(spec_topics[6], TOPIC_JOINT_TELEMETRY);
    assert_eq!(spec_topics[7], bbnav::mcap_log::TOPIC_PARAM_SNAPSHOT);
    let _ = ws.close(None).await;
    let _ = live.stop().await;
    let _ = decode_companion_frame(&[]);
    let _ = BTreeSet::<u8>::new();
}

// ---------------------------------------------------------------------------
// Round 1 review regression & full integration tests (Findings 2, 3, 4, 5, 6)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WriteFaultAction {
    Allow,
    FailTimedOut,
    PartialWriteZero(usize),
    StallForever,
}

type WriteFaultPolicy = Arc<Mutex<Box<dyn FnMut(&[u8]) -> WriteFaultAction + Send>>>;

struct FaultInjectingWriter<W> {
    inner: W,
    policy: WriteFaultPolicy,
    pending_action: Option<WriteFaultAction>,
}

impl<W> FaultInjectingWriter<W> {
    fn new(inner: W, policy: impl FnMut(&[u8]) -> WriteFaultAction + Send + 'static) -> Self {
        Self {
            inner,
            policy: Arc::new(Mutex::new(Box::new(policy))),
            pending_action: None,
        }
    }
}

impl<W: tokio::io::AsyncWrite + Unpin> tokio::io::AsyncWrite for FaultInjectingWriter<W> {
    fn poll_write(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        buf: &[u8],
    ) -> std::task::Poll<std::io::Result<usize>> {
        let action = match self.pending_action {
            Some(a) => a,
            None => (self.policy.lock().unwrap())(buf),
        };
        match action {
            WriteFaultAction::Allow => {
                self.pending_action = None;
                std::pin::Pin::new(&mut self.inner).poll_write(cx, buf)
            }
            WriteFaultAction::FailTimedOut => {
                self.pending_action = None;
                std::task::Poll::Ready(Err(std::io::Error::new(
                    std::io::ErrorKind::TimedOut,
                    "injected write timeout",
                )))
            }
            WriteFaultAction::PartialWriteZero(k) => {
                if self.pending_action.is_none() && k > 0 && k < buf.len() {
                    self.pending_action = Some(WriteFaultAction::PartialWriteZero(0));
                    std::pin::Pin::new(&mut self.inner).poll_write(cx, &buf[..k])
                } else {
                    self.pending_action = None;
                    std::task::Poll::Ready(Err(std::io::Error::new(
                        std::io::ErrorKind::WriteZero,
                        "injected partial write zero",
                    )))
                }
            }
            WriteFaultAction::StallForever => {
                self.pending_action = Some(WriteFaultAction::StallForever);
                std::task::Poll::Pending
            }
        }
    }

    fn poll_flush(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.inner).poll_flush(cx)
    }

    fn poll_shutdown(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.inner).poll_shutdown(cx)
    }
}

fn advance_paused_sync(dur: Duration) {
    use std::future::Future;
    let mut fut = std::pin::pin!(tokio::time::advance(dur));
    let waker = std::task::Waker::noop();
    let mut cx = std::task::Context::from_waker(waker);
    for _ in 0..4 {
        if fut.as_mut().poll(&mut cx).is_ready() {
            break;
        }
    }
}

fn classify_dxl_sync_write(frame: &[u8]) -> Option<u16> {
    if frame.len() >= 12 && frame[0..4] == DXL_HEADER && frame[7] == DXL_INST_SYNC_WRITE {
        Some(u16::from_le_bytes([frame[8], frame[9]]))
    } else {
        None
    }
}

async fn pump_duplex_biped_mcu(
    handle: &bbnav::CompanionTrunkHandle,
    mcu: &mut tokio::io::DuplexStream,
    ep: &mut McuTrunkEndpoint,
    mcu_offset_us: u64,
    armed: bool,
    authority: ControlAuthority,
    total_ms: u64,
) {
    let mut rx_buf = [0u8; 512];
    let mut tx_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let steps = (total_ms / 10).max(1);
    for _ in 0..steps {
        tokio::time::advance(Duration::from_millis(10)).await;
        let now_m = handle.now_companion_us() + mcu_offset_us;
        let tb = encode_mcu_frame(
            &McuFrame::Telemetry(make_biped_telem(now_m, armed, authority)),
            &mut tx_buf,
        )
        .unwrap();
        mcu.write_all(tb).await.unwrap();
        tokio::task::yield_now().await;
        if let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(0), mcu.read(&mut rx_buf)).await
            && n > 0
        {
            let rx_m = handle.now_companion_us() + mcu_offset_us;
            let _ = ep.ingest_rx_bytes(rx_m, &rx_buf[..n]);
            while let Some(pb) = ep.encode_next_pong(rx_m, &mut tx_buf).unwrap() {
                mcu.write_all(pb).await.unwrap();
            }
        }
        tokio::task::yield_now().await;
    }
}

/// Locks a duplex Biped trunk starting in `disarmed` state so `BipedU2d2Controller` observes a
/// clean disarmed Biped session before arming.
async fn lock_duplex_biped_trunk_disarmed(
    handle: &bbnav::CompanionTrunkHandle,
    mcu_stream: &mut tokio::io::DuplexStream,
    mcu_offset_us: u64,
) -> McuTrunkEndpoint {
    let mut ep = McuTrunkEndpoint::new();
    let mut rx_buf = [0u8; 512];
    let mut tx_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let hello = McuFrame::Hello(HelloFrame {
        wire_version: bbwire::WIRE_PROTOCOL_VERSION,
        schema_hash: bbwire::WIRE_SCHEMA_HASH,
        build_id: 0x1234_5678_9ABC_DEF0,
        session_nonce: ep.session_nonce(),
        last_arm_seq: None,
    });
    let hbytes = encode_mcu_frame(&hello, &mut tx_buf).unwrap();
    mcu_stream.write_all(hbytes).await.unwrap();

    for _ in 0..80 {
        let now_c = handle.now_companion_us();
        let now_m = now_c + mcu_offset_us;
        let telem = make_biped_telem(now_m, false, ControlAuthority::CompanionAutonomous);
        let tbytes = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut tx_buf).unwrap();
        mcu_stream.write_all(tbytes).await.unwrap();
        tokio::task::yield_now().await;
        if let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(1), mcu_stream.read(&mut rx_buf)).await
            && n > 0
        {
            let rx_m = handle.now_companion_us() + mcu_offset_us;
            let _ = ep.ingest_rx_bytes(rx_m, &rx_buf[..n]);
            while let Some(pbytes) = ep.encode_next_pong(rx_m, &mut tx_buf).unwrap() {
                mcu_stream.write_all(pbytes).await.unwrap();
            }
            tokio::task::yield_now().await;
        }
        tokio::time::advance(Duration::from_millis(5)).await;
        tokio::task::yield_now().await;
        let obs = handle.observe_state();
        if obs.health.state == LinkHealthState::Healthy
            && obs.health.clock_locked
            && obs.telemetry_in_current_lock_session
            && obs.boot_loaded_confirmed_us.is_some()
        {
            return ep;
        }
    }
    panic!("duplex biped trunk did not lock");
}

// spec: dxl-bus / Single-process Linux `U2D2` `100 Hz` `Biped` `JointBus` runner and FTDI `1 ms` latency (`crates/bbnav`)
#[tokio::test(start_paused = true)]
async fn u2d2_write_gating_disable_preservation_and_shutdown_error_surfacing() {
    // 1. Failing Goal Position writes (TimedOut + partial WriteZero) MUST gate Torque Enable = 1;
    //    transient shutdown disable failure MUST retry and succeed; persistent disable failure and
    //    stalled writes MUST fail stop_graceful with Err(U2d2Error::ShutdownDisableFailed).
    for (label, goal_fault, disable_failures_before_ok, expect_shutdown_ok) in [
        (
            "goal_timeout_and_retry_ok",
            WriteFaultAction::FailTimedOut,
            2usize,
            true,
        ),
        (
            "goal_partial_and_persist_fail",
            WriteFaultAction::PartialWriteZero(8),
            99usize,
            false,
        ),
        (
            "stalled_disable_fail",
            WriteFaultAction::Allow,
            99usize,
            false,
        ),
    ] {
        let (comp, mut mcu) = tokio::io::duplex(16_384);
        let (trunk_rx, trunk_tx) = tokio::io::split(comp);
        let handle = spawn_companion_trunk_io(trunk_rx, trunk_tx, TrunkConfig::default()).unwrap();
        let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;

        let (dxl_host, dxl_bus) = tokio::io::duplex(16_384);
        let (dxl_rx, dxl_tx_raw) = tokio::io::split(dxl_host);
        let torque_log = Arc::new(Mutex::new(Vec::new()));
        let goal_log = Arc::new(Mutex::new(Vec::new()));
        let mock_task = tokio::spawn(run_mock_xl430_bus(
            dxl_bus,
            Arc::clone(&torque_log),
            Arc::clone(&goal_log),
            112,
            34,
        ));

        let inject_disable_faults = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let inject_flag_w = Arc::clone(&inject_disable_faults);
        let goal_faults_left = Arc::new(std::sync::atomic::AtomicUsize::new(usize::from(
            goal_fault != WriteFaultAction::Allow,
        )));
        let disable_faults_left = Arc::new(std::sync::atomic::AtomicUsize::new(
            disable_failures_before_ok,
        ));
        let stall_mode = label == "stalled_disable_fail";

        let wire_order = Arc::new(Mutex::new(Vec::<&'static str>::new()));
        let wire_order_w = Arc::clone(&wire_order);
        let dxl_tx =
            FaultInjectingWriter::new(dxl_tx_raw, move |buf| match classify_dxl_sync_write(buf) {
                Some(XL430_ADDR_GOAL_POSITION) => {
                    if goal_faults_left.load(std::sync::atomic::Ordering::SeqCst) > 0 {
                        goal_faults_left.fetch_sub(1, std::sync::atomic::Ordering::SeqCst);
                        wire_order_w.lock().unwrap().push("goal_failed");
                        return goal_fault;
                    }
                    wire_order_w.lock().unwrap().push("goal_ok");
                    WriteFaultAction::Allow
                }
                Some(XL430_ADDR_TORQUE_ENABLE) => {
                    let body = &buf[12..buf.len() - 2];
                    let all_off = body.as_chunks::<2>().0.iter().all(|&[_, en]| en == 0);
                    if !all_off {
                        wire_order_w.lock().unwrap().push("torque_enable");
                    } else if inject_flag_w.load(std::sync::atomic::Ordering::SeqCst)
                        && disable_faults_left.load(std::sync::atomic::Ordering::SeqCst) > 0
                    {
                        disable_faults_left.fetch_sub(1, std::sync::atomic::Ordering::SeqCst);
                        wire_order_w.lock().unwrap().push("torque_disable_failed");
                        return if stall_mode {
                            WriteFaultAction::StallForever
                        } else {
                            WriteFaultAction::FailTimedOut
                        };
                    } else {
                        wire_order_w.lock().unwrap().push("torque_disable_ok");
                    }
                    WriteFaultAction::Allow
                }
                _ => WriteFaultAction::Allow,
            });

        let dxl_task = spawn_u2d2_jointbus_io(dxl_rx, dxl_tx, &handle, 1, non_trivial_biped_cfg());
        let cmd = handle.command_handle();

        // Prime disarmed, then arm cleanly, then enter CompanionActive with 4-axis mask.
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            false,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;

        let boot = handle.observe_state().boot_session_epoch;
        for _ in 0..5 {
            let now = cmd.now_companion_us();
            assert!(cmd.set_command_mode_for_boot(boot, now, active_masked_targets(0x000F, 0.4),));
            pump_duplex_biped_mcu(
                &handle,
                &mut mcu,
                &mut ep,
                500_000_000,
                true,
                ControlAuthority::CompanionAutonomous,
                10,
            )
            .await;
        }

        // Verify: every Torque Enable = 1 batch observed by the mock bus was preceded by at least
        // one successfully decoded Goal Position batch, AND only IDs 1..=4 were enabled.
        {
            let goals = goal_log.lock().unwrap();
            let torques = torque_log.lock().unwrap();
            assert!(
                !goals.is_empty(),
                "{label}: expected goal writes once healthy"
            );
            let first_enable_idx = torques
                .iter()
                .position(|b| b.iter().any(|&(_, en)| en))
                .expect("expected active torque enable after goal write succeeded");
            assert!(
                torques[first_enable_idx]
                    .iter()
                    .all(|&(id, en)| en == (id <= 4)),
                "{label}: active mask must stay on IDs 1..=4"
            );
            assert!(
                !goals.is_empty(),
                "{label}: goal write must succeed before torque enable"
            );
            let order = wire_order.lock().unwrap();
            for (idx, &ev) in order.iter().enumerate() {
                if ev == "torque_enable" {
                    assert!(
                        idx > 0 && order[idx - 1] == "goal_ok",
                        "{label}: torque_enable at {idx} must immediately follow goal_ok, got {order:?}"
                    );
                }
                if ev == "goal_failed" {
                    assert_ne!(
                        order.get(idx + 1).copied(),
                        Some("torque_enable"),
                        "{label}: failed goal write must NEVER be followed by torque_enable: {order:?}"
                    );
                }
            }
        }

        // Arm disable fault injection right before graceful shutdown!
        inject_disable_faults.store(true, std::sync::atomic::Ordering::SeqCst);
        let stop_res = dxl_task.stop_graceful().await;
        if expect_shutdown_ok {
            assert!(
                stop_res.is_ok(),
                "{label}: transient disable failure should recover on bounded retry, got {stop_res:?}"
            );
            let torques = torque_log.lock().unwrap();
            let last = torques.last().expect("expected final disable frame");
            assert!(
                last.iter().all(|&(_, en)| !en),
                "{label}: last accepted torque frame must be all disabled"
            );
        } else {
            assert!(
                matches!(
                    stop_res,
                    Err(U2d2Error::ShutdownDisableFailed { .. } | U2d2Error::ShutdownTimeout)
                ),
                "{label}: persistent/stalled disable failure must return Err, got {stop_res:?}"
            );
        }

        mock_task.abort();
        let _ = handle.shutdown().await;
    }
}

// spec: dxl-bus / `U2D2` `Biped` active-stop crouch outcomes and crash boundary (`crates/bbnav`)
#[tokio::test(start_paused = true)]
async fn coalesced_ark_frames_and_back_to_back_ipc_stops_lock_descent_without_intervening_motion() {
    let q_active = 0.5f32;

    // 1. Coalesced ARK telemetry frames 4 ms apart (DirectCrsfOverride -> CompanionAutonomous,
    //    McuFailsafe -> CompanionAutonomous, armed: false -> armed: true) ingested before the
    //    next 100 Hz BipedU2d2Controller tick MUST still trigger ONE locked 700 ms descent with
    //    ZERO intervening motion!
    for transient in [
        make_biped_telem(500_204_000, true, ControlAuthority::DirectCrsfOverride),
        make_biped_telem(500_204_000, true, ControlAuthority::McuFailsafe),
        make_biped_telem(500_204_000, false, ControlAuthority::CompanionAutonomous),
    ] {
        let mut core = CompanionTrunkCore::new(200_000, 5_000, 500);
        let mut ep: McuTrunkEndpoint = McuTrunkEndpoint::new();
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let mut tx_ping = [0u8; MAX_WIRE_FRAME_LEN];

        // Lock ClockSync on CompanionTrunkCore.
        let h = encode_mcu_frame(
            &McuFrame::Hello(HelloFrame {
                wire_version: bbwire::WIRE_PROTOCOL_VERSION,
                schema_hash: bbwire::WIRE_SCHEMA_HASH,
                build_id: 1,
                session_nonce: ep.session_nonce(),
                last_arm_seq: None,
            }),
            &mut wire,
        )
        .unwrap();
        core.ingest_rx_bytes(10_000, h);
        for k in 0..4u64 {
            let t1 = 20_000 + k * 10_000;
            let ping = core.encode_ping(t1, &mut tx_ping).unwrap();
            let _ = ep.ingest_rx_bytes(500_000_000 + t1 + 100, ping);
            let pong = ep
                .encode_next_pong(500_000_000 + t1 + 200, &mut wire)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(t1 + 300, pong);
        }

        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        // Clean disarmed -> armed -> CompanionActive.
        let d_bytes = encode_mcu_frame(
            &McuFrame::Telemetry(make_biped_telem(
                500_100_000,
                false,
                ControlAuthority::CompanionAutonomous,
            )),
            &mut wire,
        )
        .unwrap();
        core.ingest_rx_bytes(100_000, d_bytes);
        let obs0 = core.observe_state(100_000);
        let _ = ctrl.step(
            100_000,
            &obs0,
            None,
            &make_joint_bus_telem(100_000, 0.0, 0.0, 11_200),
            false,
        );

        let a_bytes = encode_mcu_frame(
            &McuFrame::Telemetry(make_biped_telem(
                500_110_000,
                true,
                ControlAuthority::CompanionAutonomous,
            )),
            &mut wire,
        )
        .unwrap();
        core.ingest_rx_bytes(110_000, a_bytes);
        let obs1 = core.observe_state(110_000);
        let s1 = ctrl.step(
            110_000,
            &obs1,
            None,
            &make_joint_bus_telem(110_000, 0.0, 0.0, 11_200),
            false,
        );
        assert!(s1.mux_armed_after);

        let a2_bytes = encode_mcu_frame(
            &McuFrame::Telemetry(make_biped_telem(
                500_120_000,
                true,
                ControlAuthority::CompanionAutonomous,
            )),
            &mut wire,
        )
        .unwrap();
        core.ingest_rx_bytes(120_000, a2_bytes);
        let obs2 = core.observe_state(120_000);
        let s2 = ctrl.step(
            120_000,
            &obs2,
            Some(staged_snap(120_000, active_biped_targets(q_active))),
            &make_joint_bus_telem(120_000, q_active, 0.0, 11_200),
            false,
        );
        assert_eq!(s2.supervisor_out.phase, LeggedPosturePhase::CompanionActive);

        // Coalesce TWO consecutive ARK frames 4 ms apart BEFORE the next 100 Hz tick:
        // transient stop at 124 ms, then recovered healthy armed CompanionAutonomous at 128 ms!
        let tr_bytes = encode_mcu_frame(&McuFrame::Telemetry(transient), &mut wire).unwrap();
        core.ingest_rx_bytes(124_000, tr_bytes);
        let rec_bytes = encode_mcu_frame(
            &McuFrame::Telemetry(make_biped_telem(
                500_208_000,
                true,
                ControlAuthority::CompanionAutonomous,
            )),
            &mut wire,
        )
        .unwrap();
        core.ingest_rx_bytes(128_000, rec_bytes);

        // At 130 ms tick, obs.telemetry is ALREADY back to armed CompanionAutonomous,
        // yet the latched stop MUST immediately lock a 700 ms descent with zero intervening motion!
        let obs_stop = core.observe_state(130_000);
        assert_eq!(
            obs_stop.telemetry.unwrap().0.active_authority,
            ControlAuthority::CompanionAutonomous
        );
        assert!(obs_stop.telemetry.unwrap().0.armed);
        let s_stop = ctrl.step(
            130_000,
            &obs_stop,
            Some(staged_snap(130_000, active_biped_targets(0.9))),
            &make_joint_bus_telem(130_000, q_active, 0.0, 11_200),
            false,
        );
        assert!(
            matches!(
                s_stop.supervisor_out.phase,
                LeggedPosturePhase::Crouching {
                    start_us: 130_000,
                    lock_until_disarm: true
                }
            ),
            "coalesced transient ARK stop must lock descent, got {:?}",
            s_stop.supervisor_out.phase
        );
        let s_done = ctrl.step(
            130_000 + LEGGED_CROUCH_DURATION_US,
            &obs_stop,
            Some(staged_snap(
                130_000 + LEGGED_CROUCH_DURATION_US,
                active_biped_targets(0.9),
            )),
            &make_joint_bus_telem(130_000 + LEGGED_CROUCH_DURATION_US, -0.6, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_done.supervisor_out.command.mode,
            JointOutputMode::TorqueOff
        );
        assert!(!s_done.mux_armed_after);
    }

    // 2. Back-to-back IPC stops overwritten before the 100 Hz tick:
    //    CrouchSafe -> Stand, Hold -> Stand, LinkState::Unavailable -> MeshHighRate + Stand.
    for case in [
        "crouch_then_stand",
        "hold_then_stand",
        "unavailable_then_stand",
    ] {
        let (comp, mut mcu) = tokio::io::duplex(16_384);
        let (rx, tx) = tokio::io::split(comp);
        let handle = spawn_companion_trunk_io(rx, tx, TrunkConfig::default()).unwrap();
        let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;
        let cmd = handle.command_handle();
        let (pcfg, onnx) = fixture_4dof_policy();
        let sup = PolicySupervisor::new(
            PolicyRunner::from_onnx_path(&onnx, pcfg).unwrap(),
            cmd.clone(),
        );
        let mut arbiter = BblinkTeleopArbiter::new(1, cmd.clone(), Some(sup)).unwrap();
        arbiter.set_u2d2_deadman_crouch(true);
        assert!(arbiter.handle_link_state([0xBB; 16], 2));

        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        // Disarmed observation -> Armed observation -> Stand -> CompanionActive.
        let t0 = cmd.now_companion_us();
        let _ = ctrl.step(
            t0,
            &handle.observe_state(),
            cmd.latest_staged_command(),
            &make_joint_bus_telem(t0, 0.0, 0.0, 11_200),
            false,
        );
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            20,
        )
        .await;
        let t1 = cmd.now_companion_us();
        let s1 = ctrl.step(
            t1,
            &handle.observe_state(),
            cmd.latest_staged_command(),
            &make_joint_bus_telem(t1, 0.0, 0.0, 11_200),
            false,
        );
        assert!(s1.mux_armed_after);

        // Enter Stand and run one policy tick so controller enters CompanionActive.
        let t_stand = cmd.now_companion_us();
        let local_jt = JointTelemetry::from_physical(
            t_stand,
            0x000F,
            &[q_active; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            [11_200, 0],
            [30; MAX_JOINTS],
            [0; MAX_JOINTS],
        )
        .unwrap();
        cmd.update_local_joint_telemetry(local_jt, t_stand);
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_stand,
                    deadline_mono_us: t_stand + 1_000_000,
                    raw_cmd: 7,
                    param: 0.0,
                },
                t_stand,
                t_stand,
            ),
            None
        );
        let _ = arbiter.step_tick(t_stand);
        let s2 = ctrl.step(
            t_stand,
            &handle.observe_state(),
            cmd.latest_staged_command(),
            &make_joint_bus_telem(t_stand, q_active, 0.0, 11_200),
            false,
        );
        assert_eq!(s2.supervisor_out.phase, LeggedPosturePhase::CompanionActive);

        // Now deliver stop THEN recovery + Stand + policy tick BEFORE next 100 Hz bus tick!
        tokio::time::advance(Duration::from_millis(4)).await;
        let t_stop = cmd.now_companion_us();
        match case {
            "crouch_then_stand" => {
                assert_eq!(
                    arbiter.handle_supervisory_cmd_at(
                        BblinkSupervisoryCmd {
                            sysid: 1,
                            created_mono_us: t_stop,
                            deadline_mono_us: t_stop + 1_000_000,
                            raw_cmd: 9, // CrouchSafe
                            param: 0.0,
                        },
                        t_stop,
                        t_stop,
                    ),
                    None
                );
            }
            "hold_then_stand" => {
                assert_eq!(
                    arbiter.handle_supervisory_cmd_at(
                        BblinkSupervisoryCmd {
                            sysid: 1,
                            created_mono_us: t_stop,
                            deadline_mono_us: t_stop + 1_000_000,
                            raw_cmd: 3, // Hold
                            param: 0.0,
                        },
                        t_stop,
                        t_stop,
                    ),
                    None
                );
            }
            "unavailable_then_stand" => {
                assert!(arbiter.handle_link_state([0xBB; 16], 0xFF));
                assert!(arbiter.handle_link_state([0xBB; 16], 2));
            }
            _ => unreachable!(),
        }
        // Immediately overwrite staging with Stand + LeggedJointTargets before the 100 Hz tick!
        tokio::time::advance(Duration::from_millis(2)).await;
        let t_rec = cmd.now_companion_us();
        let rec_jt = JointTelemetry::from_physical(
            t_rec,
            0x000F,
            &[q_active; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            [11_200, 0],
            [30; MAX_JOINTS],
            [0; MAX_JOINTS],
        )
        .unwrap();
        cmd.update_local_joint_telemetry(rec_jt, t_rec);
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_rec,
                    deadline_mono_us: t_rec + 1_000_000,
                    raw_cmd: 7, // Stand
                    param: 0.0,
                },
                t_rec,
                t_rec,
            ),
            None
        );
        let _ = arbiter.step_tick(t_rec);
        assert!(matches!(
            cmd.latest_staged_command(),
            Some(StagedCommandSnapshot {
                mode: CompanionMode::LeggedJointTargets(_),
                ..
            })
        ));

        // On the next 100 Hz tick, the latched posture stop MUST still lock descent with zero
        // intervening Stand motion!
        tokio::time::advance(Duration::from_millis(4)).await;
        let t_bus = cmd.now_companion_us();
        let s_bus = ctrl.step(
            t_bus,
            &handle.observe_state(),
            cmd.latest_staged_command(),
            &make_joint_bus_telem(t_bus, q_active, 0.0, 11_200),
            false,
        );
        assert!(
            matches!(
                s_bus.supervisor_out.phase,
                LeggedPosturePhase::Crouching {
                    start_us,
                    lock_until_disarm: true
                } if start_us == t_bus
            ),
            "{case}: back-to-back stop + Stand must lock descent, got {:?}",
            s_bus.supervisor_out.phase
        );
        assert_eq!(s_bus.supervisor_out.command.active_mask, 0x000F);
        let _ = handle.shutdown().await;
    }
}

// spec: policy-runner / Companion-clock local `U2D2` `JointTelemetry` fusion into `50 Hz` `PolicySupervisor` and `U2D2` `Biped` deadman crouch
#[tokio::test(start_paused = true)]
async fn u2d2_walk_expiry_source_age_and_offset_bus_dispatch() {
    let make_local_jt = |sample_c_us: u64| {
        JointTelemetry::from_physical(
            sample_c_us,
            0x000F,
            &[0.1; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            [11_200, 0],
            [30; MAX_JOINTS],
            [0; MAX_JOINTS],
        )
        .unwrap()
    };

    let (comp, mut mcu) = tokio::io::duplex(16_384);
    let (rx, tx) = tokio::io::split(comp);
    let handle = spawn_companion_trunk_io(rx, tx, TrunkConfig::default()).unwrap();
    let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;
    pump_duplex_biped_mcu(
        &handle,
        &mut mcu,
        &mut ep,
        500_000_000,
        true,
        ControlAuthority::CompanionAutonomous,
        40,
    )
    .await;
    let cmd = handle.command_handle();
    let (pcfg, onnx) = fixture_4dof_policy();
    let sup = PolicySupervisor::new(
        PolicyRunner::from_onnx_path(&onnx, pcfg).unwrap(),
        cmd.clone(),
    );
    let mut arbiter = BblinkTeleopArbiter::new(1, cmd.clone(), Some(sup)).unwrap();
    arbiter.set_u2d2_deadman_crouch(true);
    assert!(arbiter.handle_link_state([0xCC; 16], 2));

    // 1. First-packet silence + repeated Walk at +200 ms MUST NOT extend the 300 ms deadline,
    //    and staging during Walk before first velocity MUST carry the absolute deadline!
    let t_w1 = cmd.now_companion_us();
    assert_eq!(
        arbiter.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: t_w1,
                deadline_mono_us: t_w1 + 1_000_000,
                raw_cmd: 8,
                param: 0.0,
            },
            t_w1,
            t_w1,
        ),
        None
    );
    cmd.update_local_joint_telemetry(make_local_jt(t_w1), t_w1);
    let _ = arbiter.step_tick(t_w1);
    assert_eq!(
        cmd.latest_staged_command().unwrap().expires_at_companion_us,
        Some(t_w1 + 300_000),
        "Walk waiting for first velocity must carry absolute 300 ms deadline"
    );

    // Repeated Walk at +200 ms keeps original deadline t_w1 + 300_000 (no extension!).
    pump_duplex_biped_mcu(
        &handle,
        &mut mcu,
        &mut ep,
        500_000_000,
        true,
        ControlAuthority::CompanionAutonomous,
        200,
    )
    .await;
    let t_rep = cmd.now_companion_us();
    assert_eq!(
        arbiter.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: t_rep,
                deadline_mono_us: t_rep + 1_000_000,
                raw_cmd: 8,
                param: 0.0,
            },
            t_rep,
            t_rep,
        ),
        None
    );
    cmd.update_local_joint_telemetry(make_local_jt(t_rep), t_rep);
    let _ = arbiter.step_tick(t_rep);
    assert_eq!(
        cmd.latest_staged_command().unwrap().expires_at_companion_us,
        Some(t_w1 + 300_000)
    );

    // Advance to exact t_w1 + 300_000: a repeated Walk arriving BEFORE step_tick MUST be rejected
    // with PendingStop and transition to CrouchSafe!
    pump_duplex_biped_mcu(
        &handle,
        &mut mcu,
        &mut ep,
        500_000_000,
        true,
        ControlAuthority::CompanionAutonomous,
        100,
    )
    .await;
    let t_exp1 = cmd.now_companion_us();
    assert_eq!(t_exp1, t_w1 + 300_000);
    let rep_late = arbiter.handle_supervisory_cmd_at(
        BblinkSupervisoryCmd {
            sysid: 1,
            created_mono_us: t_exp1,
            deadline_mono_us: t_exp1 + 1_000_000,
            raw_cmd: 8,
            param: 0.0,
        },
        t_exp1,
        t_exp1,
    );
    assert_eq!(
        rep_late.map(|r| r.reason),
        Some(BblinkRejectReason::PendingStop)
    );
    assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::CrouchSafe);

    // 2. Late velocity refresh at exact +300_000 us BEFORE step_tick MUST fail with PendingStop
    //    and enter CrouchSafe, whereas +299_999 us succeeds; AND zero twist (0, 0, 0) preserves
    //    the absolute deadline!
    let t_w2 = cmd.now_companion_us();
    assert_eq!(
        arbiter.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: t_w2,
                deadline_mono_us: t_w2 + 1_000_000,
                raw_cmd: 8,
                param: 0.0,
            },
            t_w2,
            t_w2,
        ),
        None
    );
    // Send explicit ZERO twist (0, 0, 0) with 300 ms deadline.
    assert_eq!(
        arbiter.handle_teleop_velocity_at(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: t_w2,
                deadline_mono_us: t_w2 + 300_000,
                frame: 8,
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            t_w2,
            t_w2,
        ),
        None
    );
    cmd.update_local_joint_telemetry(make_local_jt(t_w2), t_w2);
    let _ = arbiter.step_tick(t_w2);
    assert_eq!(
        cmd.latest_staged_command().unwrap().expires_at_companion_us,
        Some(t_w2 + 300_000),
        "zero twist in U2D2 Walk must preserve absolute deadline"
    );

    // Refresh at +299_999 us succeeds and sets new deadline t_ok + 300_000.
    pump_duplex_biped_mcu(
        &handle,
        &mut mcu,
        &mut ep,
        500_000_000,
        true,
        ControlAuthority::CompanionAutonomous,
        250,
    )
    .await;
    let rem_ok = (t_w2 + 299_999)
        .checked_sub(cmd.now_companion_us())
        .unwrap();
    tokio::time::advance(Duration::from_micros(rem_ok)).await;
    let t_ok = cmd.now_companion_us();
    assert_eq!(t_ok, t_w2 + 299_999);
    assert_eq!(
        arbiter.handle_teleop_velocity_at(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: t_ok,
                deadline_mono_us: t_ok + 300_000,
                frame: 8,
                vx_m_s: 0.2,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            t_ok,
            t_ok,
        ),
        None
    );
    assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::Walk);

    // Advance exact 300_000 us and deliver a late velocity BEFORE step_tick -> PendingStop + CrouchSafe!
    pump_duplex_biped_mcu(
        &handle,
        &mut mcu,
        &mut ep,
        500_000_000,
        true,
        ControlAuthority::CompanionAutonomous,
        250,
    )
    .await;
    let rem_late = (t_ok + 300_000)
        .checked_sub(cmd.now_companion_us())
        .unwrap();
    tokio::time::advance(Duration::from_micros(rem_late)).await;
    let t_late = cmd.now_companion_us();
    assert_eq!(t_late, t_ok + 300_000);
    let late_rej = arbiter.handle_teleop_velocity_at(
        BblinkVelocityCmd {
            sysid: 1,
            created_mono_us: t_late,
            deadline_mono_us: t_late + 300_000,
            frame: 8,
            vx_m_s: 0.2,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        },
        t_late,
        t_late,
    );
    assert_eq!(
        late_rej.map(|r| r.reason),
        Some(BblinkRejectReason::PendingStop)
    );
    assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::CrouchSafe);

    // 3. Delayed inference crossing the Walk deadline fails closed into CrouchSafe instead of
    //    staging zero-twist targets past expiry!
    let t_w3 = cmd.now_companion_us();
    assert_eq!(
        arbiter.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: t_w3,
                deadline_mono_us: t_w3 + 1_000_000,
                raw_cmd: 8,
                param: 0.0,
            },
            t_w3,
            t_w3,
        ),
        None
    );
    assert_eq!(
        arbiter.handle_teleop_velocity_at(
            BblinkVelocityCmd {
                sysid: 1,
                created_mono_us: t_w3,
                deadline_mono_us: t_w3 + 20_000,
                frame: 8,
                vx_m_s: 0.3,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            t_w3,
            t_w3,
        ),
        None
    );
    pump_duplex_biped_mcu(
        &handle,
        &mut mcu,
        &mut ep,
        500_000_000,
        true,
        ControlAuthority::CompanionAutonomous,
        10,
    )
    .await;
    let t_inf = cmd.now_companion_us();
    cmd.update_local_joint_telemetry(make_local_jt(t_inf), t_inf);
    let _ = arbiter.step_tick_with_post_infer_hook(|| {
        // Simulate 10 ms inference pushing clock right onto t_w3 + 20_000 deadline!
        advance_paused_sync(Duration::from_millis(10));
    });
    assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::CrouchSafe);
    assert!(matches!(
        cmd.latest_staged_command(),
        Some(StagedCommandSnapshot {
            mode: CompanionMode::BellyFlopPerch,
            ..
        })
    ));

    // 4. Source age preservation & offset 50/100 Hz bus dispatch:
    //    (a) Staged command whose source_companion_us is already > 200 ms old despite recent
    //        staged_at_companion_us MUST fail safe in BipedU2d2Controller!
    {
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_act = bring_controller_to_active(&mut ctrl, 500_000, 0.5);
        let t_stale = t_act + 10_000;
        let armed_obs = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        let stale_source_snap = StagedCommandSnapshot {
            revision: 9,
            staged_at_companion_us: t_stale,
            source_companion_us: t_stale - 200_001,
            boot_session_epoch: Some(1),
            expires_at_companion_us: None,
            mode: active_biped_targets(0.5),
        };
        let s_age = ctrl.step(
            t_stale,
            &armed_obs,
            Some(stale_source_snap),
            &make_joint_bus_telem(t_stale, 0.5, 0.0, 11_200),
            false,
        );
        assert!(
            matches!(
                s_age.supervisor_out.phase,
                LeggedPosturePhase::Crouching {
                    lock_until_disarm: true,
                    ..
                }
            ),
            "source_age > 200 ms must trigger failsafe crouch, got {:?}",
            s_age.supervisor_out.phase
        );
    }

    //    (b) Active duplex bus with 25 ms staged deadline and NO refresh: writes target before
    //        expiry, then at >= 25 ms IMMEDIATELY enters locked crouch -> Torque Enable = 0 with
    //        ZERO stale 0.5 rad (2374 ticks) goals written after expiry!
    {
        let (comp2, mut mcu2) = tokio::io::duplex(16_384);
        let (r2, w2) = tokio::io::split(comp2);
        let h2 = spawn_companion_trunk_io(r2, w2, TrunkConfig::default()).unwrap();
        let mut ep2 = lock_duplex_biped_trunk_disarmed(&h2, &mut mcu2, 500_000_000).await;
        let (dxl_host, dxl_bus) = tokio::io::duplex(16_384);
        let (dxl_rx, dxl_tx) = tokio::io::split(dxl_host);
        let torque_log = Arc::new(Mutex::new(Vec::new()));
        let goal_log = Arc::new(Mutex::new(Vec::new()));
        let mock_task = tokio::spawn(run_mock_xl430_bus(
            dxl_bus,
            Arc::clone(&torque_log),
            Arc::clone(&goal_log),
            112,
            34,
        ));
        let dxl_task = spawn_u2d2_jointbus_io(dxl_rx, dxl_tx, &h2, 1, non_trivial_biped_cfg());
        let cmd2 = h2.command_handle();

        pump_duplex_biped_mcu(
            &h2,
            &mut mcu2,
            &mut ep2,
            500_000_000,
            false,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        pump_duplex_biped_mcu(
            &h2,
            &mut mcu2,
            &mut ep2,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;

        let boot2 = h2.observe_state().boot_session_epoch;
        let t_stage = cmd2.now_companion_us();
        cmd2.set_walk_liveness_deadline(boot2, Some(t_stage + 25_000));
        assert!(cmd2.set_command_mode_for_boot_before(
            boot2,
            t_stage,
            t_stage + 25_000,
            active_masked_targets(0x000F, 0.5),
        ));
        // Advance 20 ms (< 25 ms): bus writes 0.5 rad (2374 ticks) on IDs 1..=4.
        pump_duplex_biped_mcu(
            &h2,
            &mut mcu2,
            &mut ep2,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            20,
        )
        .await;
        let pre_expiry_goals = goal_log.lock().unwrap().len();
        assert!(
            pre_expiry_goals >= 1,
            "expected active goal write before 25 ms expiry"
        );
        assert!(
            goal_log.lock().unwrap()[0]
                .iter()
                .all(|&(_, ticks)| ticks == 2374)
        );

        // Advance past 25 ms expiry + 50 ms (no refresh): the VERY FIRST post-expiry goal write
        // MUST immediately start crouching from measured 0.0 rad (2048 ticks) toward -0.6 rad
        // (1657 ticks), with ZERO stale 2374-tick goals written after expiry!
        pump_duplex_biped_mcu(
            &h2,
            &mut mcu2,
            &mut ep2,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            750,
        )
        .await;
        {
            let goals = goal_log.lock().unwrap();
            let post_expiry = &goals[pre_expiry_goals..];
            assert!(
                !post_expiry.is_empty(),
                "expected post-expiry crouch goal writes"
            );
            assert!(
                post_expiry[0].iter().all(|&(_, ticks)| ticks <= 2048),
                "very first post-expiry goal must immediately crouch from 2048, not hold 2374: {:?}",
                post_expiry[0]
            );
            assert!(
                post_expiry
                    .iter()
                    .all(|b| b.iter().all(|&(_, ticks)| ticks != 2374)),
                "no post-expiry goal may repeat expired 2374 ticks"
            );
            assert!(
                post_expiry.iter().any(|b| b.iter().all(|&(_, t)| t < 2000)),
                "post-expiry ticks must crouch toward rest rather than holding 2374"
            );
            // Every post-expiry crouch goal write must stay strictly on IDs 1..=4.
            for batch in post_expiry {
                let ids: Vec<u8> = batch.iter().map(|&(id, _)| id).collect();
                assert_eq!(ids, vec![1, 2, 3, 4]);
            }
            let torques = torque_log.lock().unwrap();
            assert!(
                torques.last().unwrap().iter().all(|&(_, en)| !en),
                "post-expiry crouch must finish in Torque Enable = 0"
            );
        }
        dxl_task.stop_graceful().await.unwrap();
        mock_task.abort();
        let _ = h2.shutdown().await;
    }

    // 5. Non-U2D2 parity (`u2d2_deadman_crouch = false`): Walk past 300 ms stays in Walk with
    //    zero-twist fallback (preserving #168 behavior). Re-lock `handle` after `h2` advanced paused time.
    let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;
    pump_duplex_biped_mcu(
        &handle,
        &mut mcu,
        &mut ep,
        500_000_000,
        true,
        ControlAuthority::CompanionAutonomous,
        30,
    )
    .await;
    let (pcfg_n, onnx_n) = fixture_4dof_policy();
    let sup_n = PolicySupervisor::new(
        PolicyRunner::from_onnx_path(&onnx_n, pcfg_n).unwrap(),
        cmd.clone(),
    );
    let mut non_u2d2 = BblinkTeleopArbiter::new(1, cmd.clone(), Some(sup_n)).unwrap();
    assert!(non_u2d2.handle_link_state([0xDD; 16], 2));
    let t_n = cmd.now_companion_us();
    assert_eq!(
        non_u2d2.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: t_n,
                deadline_mono_us: t_n + 1_000_000,
                raw_cmd: 8,
                param: 0.0,
            },
            t_n,
            t_n,
        ),
        None
    );
    pump_duplex_biped_mcu(
        &handle,
        &mut mcu,
        &mut ep,
        500_000_000,
        true,
        ControlAuthority::CompanionAutonomous,
        350,
    )
    .await;
    let t_n2 = cmd.now_companion_us();
    cmd.update_local_joint_telemetry(make_local_jt(t_n2), t_n2);
    let _ = non_u2d2.step_tick(t_n2);
    assert_eq!(non_u2d2.legged_posture(), LeggedTeleopPosture::Walk);

    let _ = handle.shutdown().await;
}

// spec: policy-runner / Companion-clock local `U2D2` `JointTelemetry` fusion into `50 Hz` `PolicySupervisor` and `U2D2` `Biped` deadman crouch
// spec: dxl-bus / Single-process Linux `U2D2` `100 Hz` `Biped` `JointBus` runner and FTDI `1 ms` latency (`crates/bbnav`)
#[tokio::test(start_paused = true)]
async fn u2d2_active_policy_to_bus_staging_boundary_and_bounded_shutdown() {
    let (comp, mut mcu) = tokio::io::duplex(16_384);
    let (trunk_rx, trunk_tx) = tokio::io::split(comp);
    let handle = spawn_companion_trunk_io(trunk_rx, trunk_tx, TrunkConfig::default()).unwrap();
    let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;

    // Active 13-servo mock XL430 bus driven by spawn_u2d2_jointbus_io.
    let (dxl_host, dxl_bus) = tokio::io::duplex(16_384);
    let (dxl_rx, dxl_tx) = tokio::io::split(dxl_host);
    let torque_log = Arc::new(Mutex::new(Vec::new()));
    let goal_log = Arc::new(Mutex::new(Vec::new()));
    let mock_task = tokio::spawn(run_mock_xl430_bus(
        dxl_bus,
        Arc::clone(&torque_log),
        Arc::clone(&goal_log),
        112,
        35,
    ));
    let dxl_task = spawn_u2d2_jointbus_io(dxl_rx, dxl_tx, &handle, 1, non_trivial_biped_cfg());
    let cmd = handle.command_handle();

    // Let U2D2 runner observe clean disarmed ARK + local XL430 replies, then arm ARK.
    pump_duplex_biped_mcu(
        &handle,
        &mut mcu,
        &mut ep,
        500_000_000,
        false,
        ControlAuthority::CompanionAutonomous,
        40,
    )
    .await;
    pump_duplex_biped_mcu(
        &handle,
        &mut mcu,
        &mut ep,
        500_000_000,
        true,
        ControlAuthority::CompanionAutonomous,
        40,
    )
    .await;

    let (pcfg, onnx_path) = fixture_4dof_policy();
    let mut sup = PolicySupervisor::new(
        PolicyRunner::from_onnx_path(&onnx_path, pcfg).unwrap(),
        cmd.clone(),
    );

    let make_local_jt = |sample_c_us: u64, pos: f32| {
        JointTelemetry::from_physical(
            sample_c_us,
            0x000F,
            &[pos; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            [11_200, 0],
            [35; MAX_JOINTS],
            [0; MAX_JOINTS],
        )
        .unwrap()
    };

    // Independent hand-derived literal expectations for `mlp_4dof.onnx` with level gravity
    // `[0, 0, -1]`, all other inputs zero, `action_scale = 0.25`, wire `i16` quantization
    // `round(pos * 32767 / (2*pi))`, and XL430 ticks `round(pos * 4096 / (2*pi)) + 2048`
    // (derived independently from `crates/bbpolicy/tests/golden_policy.rs:123-148`).
    const GOLDEN_4DOF_POS_CODES: [i16; 4] = [-79, -285, 551, 18];
    const GOLDEN_4DOF_XL430_TICKS: [u32; 4] = [2038, 2012, 2117, 2050];

    // 1. Exact 49_995 us raw elapsed (50_000 us bounded at 100 ppm) at staging PASSES and stages
    //    exact literal golden targets onto the active mock XL430 bus!
    let t_pass_entry = cmd.now_companion_us();
    let jt_pass = make_local_jt(t_pass_entry - 45_000, 0.0);
    cmd.update_local_joint_telemetry(jt_pass, t_pass_entry);

    let pass_outcome = sup.step_tick_with_post_infer_hook(None, || {
        // Advance 4_995 us during inference -> original local sample is exactly 49_995 us raw old
        // (50_000 us bounded) at staging!
        advance_paused_sync(Duration::from_micros(4_995));
    });
    let golden_targets = match pass_outcome {
        PolicyTickOutcome::Applied { output, .. } => output.targets,
        other => panic!("expected Applied at 49_995 us raw / 50_000 us bounded, got {other:?}"),
    };
    let pos_codes = bbwire::unpack_i16_slab_le(&golden_targets.pos_le);
    assert_eq!(
        &pos_codes[..4],
        &GOLDEN_4DOF_POS_CODES,
        "staged wire position codes must match independent literal oracle"
    );
    assert_eq!(&pos_codes[4..], &[0i16; MAX_JOINTS - 4]);
    assert!(
        sup.runner().prev_action().iter().any(|&v| v.abs() > 1e-6),
        "applied golden step must populate non-zero prev_action"
    );

    // Let the active 100 Hz U2D2 bus pick up the staged golden targets and write them!
    pump_duplex_biped_mcu(
        &handle,
        &mut mcu,
        &mut ep,
        500_000_000,
        true,
        ControlAuthority::CompanionAutonomous,
        30,
    )
    .await;
    {
        let goals = goal_log.lock().unwrap();
        assert!(
            !goals.is_empty(),
            "expected active mock bus to write golden Goal Position"
        );
        let last_goal = goals.last().unwrap();
        let goal_ids: Vec<u8> = last_goal.iter().map(|&(id, _)| id).collect();
        assert_eq!(
            goal_ids,
            vec![1, 2, 3, 4],
            "only 4 active policy axes may be written"
        );
        let goal_ticks: Vec<u32> = last_goal.iter().map(|&(_, ticks)| ticks).collect();
        assert_eq!(
            goal_ticks,
            GOLDEN_4DOF_XL430_TICKS.to_vec(),
            "mock XL430 bus Goal Position ticks must match independent literal oracle"
        );
        let torques = torque_log.lock().unwrap();
        let last_torque = torques.last().unwrap();
        assert!(
            last_torque.iter().all(|&(id, en)| en == (id <= 4)),
            "only active policy axes 1..=4 may have Torque Enable = 1"
        );
    }

    // 2. Exact 49_996 us raw elapsed (50_001 us bounded) at staging FAILS CLOSED even when a
    //    newer healthy local JointTelemetry sample arrives before staging, AND resets prev_action!
    let t_fail_entry = cmd.now_companion_us();
    let jt_fail_orig = make_local_jt(t_fail_entry - 45_000, 0.0);
    cmd.update_local_joint_telemetry(jt_fail_orig, t_fail_entry);
    let cmd_hook = cmd.clone();
    let fail_outcome = sup.step_tick_with_post_infer_hook(None, move || {
        // Advance 4_996 us -> original sample is 49_996 us raw (50_001 us bounded), AND publish a
        // brand-new healthy local sample at `now` that MUST NOT rescue the stale inference inputs!
        advance_paused_sync(Duration::from_micros(4_996));
        let now_h = cmd_hook.now_companion_us();
        cmd_hook.update_local_joint_telemetry(make_local_jt(now_h, 0.0), now_h);
    });
    assert_eq!(
        fail_outcome,
        PolicyTickOutcome::Rejected(PolicyTickReject::StaleJointTelemetry),
        "49_996 us raw / 50_001 us bounded at staging must fail closed despite newer healthy sample"
    );
    assert!(
        sup.runner().prev_action().iter().all(|&v| v == 0.0),
        "rejected staging tick must reset PolicyRunner prev_action to zero"
    );

    // 3. Active mock-bus bounded shutdown (`stop_graceful`): completes 700 ms cosine descent ONLY
    //    on active axes 1..=4 (never energizing IDs 5..=13) and ends with all-13 Torque Enable = 0!
    let pre_shutdown_goals = goal_log.lock().unwrap().len();
    dxl_task.stop_graceful().await.unwrap();
    {
        let goals = goal_log.lock().unwrap();
        let shutdown_goals = &goals[pre_shutdown_goals..];
        assert!(
            shutdown_goals.len() >= 10,
            "expected multi-tick 700 ms crouch trajectory writes during active shutdown, got {}",
            shutdown_goals.len()
        );
        for batch in shutdown_goals {
            let ids: Vec<u8> = batch.iter().map(|&(id, _)| id).collect();
            assert_eq!(
                ids,
                vec![1, 2, 3, 4],
                "active shutdown crouch must never newly energize inactive IDs 5..=13"
            );
        }
        let torques = torque_log.lock().unwrap();
        for batch in torques.iter() {
            assert!(
                batch.iter().filter(|&&(id, _)| id > 4).all(|&(_, en)| !en),
                "inactive IDs 5..=13 must stay Torque Enable = 0 throughout active run and shutdown"
            );
        }
        let final_torque = torques.last().unwrap();
        assert!(
            final_torque.iter().all(|&(_, en)| !en),
            "final shutdown torque frame must disable all 13 servos"
        );
    }

    mock_task.abort();
    let _ = handle.shutdown().await;
}

// ---------------------------------------------------------------------------
// Round 2 review regression tests (Findings 1, 2, 3, 4, 5)
// ---------------------------------------------------------------------------

// spec: dxl-bus / `U2D2` `Biped` active-stop crouch outcomes and crash boundary (`crates/bbnav`)
#[test]
fn u2d2_relock_cannot_reuse_cached_pre_relock_disarm_and_accepts_fresh_post_relock_disarm() {
    let lock_core = |core: &mut CompanionTrunkCore, ep: &mut McuTrunkEndpoint, base_t: u64| {
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let mut ping_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let h = encode_mcu_frame(
            &McuFrame::Hello(HelloFrame {
                wire_version: bbwire::WIRE_PROTOCOL_VERSION,
                schema_hash: bbwire::WIRE_SCHEMA_HASH,
                build_id: 1,
                session_nonce: ep.session_nonce(),
                last_arm_seq: None,
            }),
            &mut wire,
        )
        .unwrap();
        core.ingest_rx_bytes(base_t, h);
        for k in 0..4u64 {
            let t1 = base_t + 1_000 + k * 2_000;
            let ping = core.encode_ping(t1, &mut ping_buf).unwrap();
            let _ = ep.ingest_rx_bytes(500_000_000 + t1 + 100, ping);
            let pong = ep
                .encode_next_pong(500_000_000 + t1 + 200, &mut wire)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(t1 + 300, pong);
        }
    };

    // 1. Exact reviewer probe: disarmed at 30 ms -> stale at 240 ms -> same-boot Hello/Pong
    //    relock at 250 ms (cached 30 ms disarm still in core) -> first new telemetry at 260 ms is
    //    armed=true -> MUST NOT arm into ArmedIdle or CompanionActive!
    for with_fresh_disarm_after_relock in [false, true] {
        let mut core = CompanionTrunkCore::new(200_000, 5_000, 500);
        let mut ep: McuTrunkEndpoint = McuTrunkEndpoint::new();
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());

        // Lock session 1 at 10..20 ms, receive clean disarmed at 30 ms.
        lock_core(&mut core, &mut ep, 10_000);
        let t_disarm = encode_mcu_frame(
            &McuFrame::Telemetry(make_biped_telem(
                500_030_000,
                false,
                ControlAuthority::CompanionAutonomous,
            )),
            &mut wire,
        )
        .unwrap();
        core.ingest_rx_bytes(30_000, t_disarm);
        let obs30 = core.observe_state(30_000);
        assert!(obs30.telemetry_in_current_lock_session);
        let _ = ctrl.step(
            30_000,
            &obs30,
            None,
            &make_joint_bus_telem(30_000, 0.0, 0.0, 11_200),
            false,
        );

        // Stale at 240 ms (210 ms since last RX > 200 ms timeout).
        core.expire_if_stale(240_000);
        let obs240 = core.observe_state(240_000);
        assert_eq!(obs240.health.state, LinkHealthState::Stale);
        assert!(!obs240.telemetry_in_current_lock_session);
        let _ = ctrl.step(
            240_000,
            &obs240,
            None,
            &make_joint_bus_telem(240_000, 0.0, 0.0, 11_200),
            false,
        );

        // Same-boot Hello/Pong relock at 250 ms with NO new McuTelemetry yet!
        lock_core(&mut core, &mut ep, 242_000);
        let obs250 = core.observe_state(250_000);
        assert_eq!(obs250.health.state, LinkHealthState::Healthy);
        assert!(obs250.health.clock_locked);
        assert!(
            !obs250.telemetry_in_current_lock_session,
            "cached pre-relock disarm must not count as telemetry in the new lock session"
        );
        let _ = ctrl.step(
            250_000,
            &obs250,
            Some(staged_snap(250_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(250_000, 0.0, 0.0, 11_200),
            false,
        );

        let mut next_t = 260_000u64;
        if with_fresh_disarm_after_relock {
            let fresh_d = encode_mcu_frame(
                &McuFrame::Telemetry(make_biped_telem(
                    500_260_000,
                    false,
                    ControlAuthority::CompanionAutonomous,
                )),
                &mut wire,
            )
            .unwrap();
            core.ingest_rx_bytes(next_t, fresh_d);
            let obs_fd = core.observe_state(next_t);
            assert!(obs_fd.telemetry_in_current_lock_session);
            let _ = ctrl.step(
                next_t,
                &obs_fd,
                Some(staged_snap(next_t, CompanionMode::BellyFlopPerch)),
                &make_joint_bus_telem(next_t, 0.0, 0.0, 11_200),
                false,
            );
            next_t += 10_000;
        }

        // First armed observation in the recovered lock session.
        let armed_f = encode_mcu_frame(
            &McuFrame::Telemetry(make_biped_telem(
                500_000_000 + next_t,
                true,
                ControlAuthority::CompanionAutonomous,
            )),
            &mut wire,
        )
        .unwrap();
        core.ingest_rx_bytes(next_t, armed_f);
        let obs_a = core.observe_state(next_t);
        assert!(obs_a.telemetry_in_current_lock_session);
        let s_a = ctrl.step(
            next_t,
            &obs_a,
            Some(staged_snap(next_t, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(next_t, 0.0, 0.0, 11_200),
            false,
        );
        if with_fresh_disarm_after_relock {
            assert!(s_a.mux_armed_after);
            assert_eq!(s_a.supervisor_out.phase, LeggedPosturePhase::ArmedIdle);
        } else {
            assert!(
                !s_a.mux_armed_after,
                "without fresh post-relock disarm, armed frame must stay Disarmed"
            );
            let s_tgt = ctrl.step(
                next_t + 10_000,
                &obs_a,
                Some(staged_snap(next_t + 10_000, active_biped_targets(0.4))),
                &make_joint_bus_telem(next_t + 10_000, 0.0, 0.0, 11_200),
                false,
            );
            assert!(!s_tgt.mux_armed_after);
            assert_eq!(s_tgt.supervisor_out.phase, LeggedPosturePhase::Disarmed);
        }
    }

    // 2. Sync-age expiry (> 1_000_000 us without Pong while telemetry kept RX alive) + relock
    //    without fresh post-relock disarmed telemetry MUST also refuse arming.
    {
        let mut core = CompanionTrunkCore::new(200_000, 5_000, 500);
        let mut ep: McuTrunkEndpoint = McuTrunkEndpoint::new();
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        lock_core(&mut core, &mut ep, 10_000);
        let d1 = encode_mcu_frame(
            &McuFrame::Telemetry(make_biped_telem(
                500_030_000,
                false,
                ControlAuthority::CompanionAutonomous,
            )),
            &mut wire,
        )
        .unwrap();
        core.ingest_rx_bytes(30_000, d1);
        let _ = ctrl.step(
            30_000,
            &core.observe_state(30_000),
            None,
            &make_joint_bus_telem(30_000, 0.0, 0.0, 11_200),
            false,
        );
        // Keep RX alive past > 1 s sync-age expiry with no Pong, then relock without new disarm.
        for k in 1..=7u64 {
            let t = 30_000 + k * 150_000;
            let keep = encode_mcu_frame(
                &McuFrame::Telemetry(make_biped_telem(
                    500_000_000 + t,
                    false,
                    ControlAuthority::CompanionAutonomous,
                )),
                &mut wire,
            )
            .unwrap();
            core.ingest_rx_bytes(t, keep);
        }
        assert!(!core.observe_state(1_080_000).health.clock_locked);
        lock_core(&mut core, &mut ep, 1_090_000);
        let obs_relocked = core.observe_state(1_100_000);
        assert!(obs_relocked.health.clock_locked);
        assert!(!obs_relocked.telemetry_in_current_lock_session);
        let _ = ctrl.step(
            1_100_000,
            &obs_relocked,
            None,
            &make_joint_bus_telem(1_100_000, 0.0, 0.0, 11_200),
            false,
        );
        let arm_after = encode_mcu_frame(
            &McuFrame::Telemetry(make_biped_telem(
                501_110_000,
                true,
                ControlAuthority::CompanionAutonomous,
            )),
            &mut wire,
        )
        .unwrap();
        core.ingest_rx_bytes(1_110_000, arm_after);
        let s_ref = ctrl.step(
            1_110_000,
            &core.observe_state(1_110_000),
            Some(staged_snap(1_110_000, CompanionMode::BellyFlopPerch)),
            &make_joint_bus_telem(1_110_000, 0.0, 0.0, 11_200),
            false,
        );
        assert!(
            !s_ref.mux_armed_after,
            "sync-age relock must require fresh disarmed telemetry in the new lock session"
        );
    }
}

// spec: dxl-bus / Single-process Linux `U2D2` `100 Hz` `Biped` `JointBus` runner and FTDI `1 ms` latency (`crates/bbnav`)
// spec: dxl-bus / `U2D2` `Biped` active-stop crouch outcomes and crash boundary (`crates/bbnav`)
#[tokio::test(start_paused = true)]
async fn u2d2_mask_shrink_failed_goals_and_first_write_failure_never_energize_excluded_axes() {
    let make_id2_rejected_targets = || {
        let mut pos = [0.4f32; MAX_JOINTS];
        // 3.5 rad is valid in wire/policy range (±2pi) but rejected by XL430 planner (> pi).
        pos[1] = 3.5;
        CompanionMode::LeggedJointTargets(
            LeggedJointTargets::from_physical(
                0x000F,
                &pos,
                &[0.0; MAX_JOINTS],
                &[0.0; MAX_JOINTS],
                &[1.0; MAX_JOINTS],
                &[1.0; MAX_JOINTS],
            )
            .unwrap(),
        )
    };

    // Case A (Finding 2): IDs 1..=4 enabled -> ID 2 becomes 3.5 rad AND Goal Position writes
    // time out for 50 ms -> mock bus MUST receive Torque Enable disabling ID 2 (keeping 1,3,4 on)
    // rather than leaving all 4 enabled!
    {
        let (comp, mut mcu) = tokio::io::duplex(16_384);
        let (trunk_rx, trunk_tx) = tokio::io::split(comp);
        let handle = spawn_companion_trunk_io(trunk_rx, trunk_tx, TrunkConfig::default()).unwrap();
        let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;

        let (dxl_host, dxl_bus) = tokio::io::duplex(16_384);
        let (dxl_rx, dxl_tx_raw) = tokio::io::split(dxl_host);
        let torque_log = Arc::new(Mutex::new(Vec::new()));
        let goal_log = Arc::new(Mutex::new(Vec::new()));
        let mock_task = tokio::spawn(run_mock_xl430_bus(
            dxl_bus,
            Arc::clone(&torque_log),
            Arc::clone(&goal_log),
            112,
            34,
        ));

        let fail_goals = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let fail_goals_w = Arc::clone(&fail_goals);
        let dxl_tx = FaultInjectingWriter::new(dxl_tx_raw, move |buf| {
            if classify_dxl_sync_write(buf) == Some(XL430_ADDR_GOAL_POSITION)
                && fail_goals_w.load(std::sync::atomic::Ordering::SeqCst)
            {
                WriteFaultAction::FailTimedOut
            } else {
                WriteFaultAction::Allow
            }
        });
        let dxl_task = spawn_u2d2_jointbus_io(dxl_rx, dxl_tx, &handle, 1, non_trivial_biped_cfg());
        let cmd = handle.command_handle();

        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            false,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        let boot = handle.observe_state().boot_session_epoch;
        let now = cmd.now_companion_us();
        assert!(cmd.set_command_mode_for_boot(boot, now, active_masked_targets(0x000F, 0.4)));
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        assert!(
            torque_log
                .lock()
                .unwrap()
                .last()
                .unwrap()
                .iter()
                .all(|&(id, en)| en == (id <= 4)),
            "precondition: IDs 1..=4 enabled"
        );

        // Now reject ID 2 (3.5 rad) AND fail Goal Position writes for 50 ms!
        fail_goals.store(true, std::sync::atomic::Ordering::SeqCst);
        let t_shrink = cmd.now_companion_us();
        assert!(cmd.set_command_mode_for_boot(boot, t_shrink, make_id2_rejected_targets()));
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            50,
        )
        .await;
        {
            let torques = torque_log.lock().unwrap();
            let last = torques.last().unwrap();
            let enabled_ids: Vec<u8> = last
                .iter()
                .filter_map(|&(id, en)| en.then_some(id))
                .collect();
            assert_eq!(
                enabled_ids,
                vec![1, 3, 4],
                "ID 2 disable must still be transmitted despite Goal Position timeouts"
            );
        }

        // Shutdown crouch MUST touch ONLY IDs [1, 3, 4], never re-enabling ID 2!
        fail_goals.store(false, std::sync::atomic::Ordering::SeqCst);
        let pre_stop_goals = goal_log.lock().unwrap().len();
        dxl_task.stop_graceful().await.unwrap();
        {
            let goals = goal_log.lock().unwrap();
            assert!(goals.len() > pre_stop_goals);
            for batch in &goals[pre_stop_goals..] {
                let ids: Vec<u8> = batch.iter().map(|&(id, _)| id).collect();
                assert_eq!(ids, vec![1, 3, 4], "crouch must not re-enable dropped ID 2");
            }
            assert!(
                torque_log
                    .lock()
                    .unwrap()
                    .last()
                    .unwrap()
                    .iter()
                    .all(|&(_, en)| !en)
            );
        }
        mock_task.abort();
        let _ = handle.shutdown().await;
    }

    // Case B (Finding 5): First Goal Position write fails when starting from none enabled, then
    // shutdown is requested before any goal succeeds -> ZERO axes may be energized during shutdown!
    {
        let (comp, mut mcu) = tokio::io::duplex(16_384);
        let (trunk_rx, trunk_tx) = tokio::io::split(comp);
        let handle = spawn_companion_trunk_io(trunk_rx, trunk_tx, TrunkConfig::default()).unwrap();
        let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;

        let (dxl_host, dxl_bus) = tokio::io::duplex(16_384);
        let (dxl_rx, dxl_tx_raw) = tokio::io::split(dxl_host);
        let torque_log = Arc::new(Mutex::new(Vec::new()));
        let goal_log = Arc::new(Mutex::new(Vec::new()));
        let mock_task = tokio::spawn(run_mock_xl430_bus(
            dxl_bus,
            Arc::clone(&torque_log),
            Arc::clone(&goal_log),
            112,
            34,
        ));

        let fail_first_goal = Arc::new(std::sync::atomic::AtomicBool::new(true));
        let fail_w = Arc::clone(&fail_first_goal);
        let dxl_tx = FaultInjectingWriter::new(dxl_tx_raw, move |buf| {
            if classify_dxl_sync_write(buf) == Some(XL430_ADDR_GOAL_POSITION)
                && fail_w.swap(false, std::sync::atomic::Ordering::SeqCst)
            {
                WriteFaultAction::FailTimedOut
            } else {
                WriteFaultAction::Allow
            }
        });
        let dxl_task = spawn_u2d2_jointbus_io(dxl_rx, dxl_tx, &handle, 1, non_trivial_biped_cfg());
        let cmd = handle.command_handle();

        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            false,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        let boot = handle.observe_state().boot_session_epoch;
        let now = cmd.now_companion_us();
        assert!(cmd.set_command_mode_for_boot(boot, now, active_masked_targets(0x000F, 0.4)));
        // Run exactly 10 ms so the first Goal Position write fires and fails, then shut down!
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            10,
        )
        .await;
        dxl_task.stop_graceful().await.unwrap();
        {
            assert!(
                goal_log.lock().unwrap().is_empty(),
                "failed first goal + immediate shutdown must never emit crouch Goal Positions"
            );
            for batch in torque_log.lock().unwrap().iter() {
                assert!(
                    batch.iter().all(|&(_, en)| !en),
                    "no axis may ever be enabled after failed first goal + shutdown: {batch:?}"
                );
            }
        }
        mock_task.abort();
        let _ = handle.shutdown().await;
    }

    // Case C (Finding 2 persistent mixed torque failure): shrinking mask while mixed torque fails
    // preserves pending disable across subsequent ticks and fails shutdown if disable never succeeds.
    {
        let (comp, mut mcu) = tokio::io::duplex(16_384);
        let (trunk_rx, trunk_tx) = tokio::io::split(comp);
        let handle = spawn_companion_trunk_io(trunk_rx, trunk_tx, TrunkConfig::default()).unwrap();
        let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;

        let (dxl_host, dxl_bus) = tokio::io::duplex(16_384);
        let (dxl_rx, dxl_tx_raw) = tokio::io::split(dxl_host);
        let torque_log = Arc::new(Mutex::new(Vec::new()));
        let goal_log = Arc::new(Mutex::new(Vec::new()));
        let mock_task = tokio::spawn(run_mock_xl430_bus(
            dxl_bus,
            Arc::clone(&torque_log),
            Arc::clone(&goal_log),
            112,
            34,
        ));

        let fail_all_torques = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let fail_tw = Arc::clone(&fail_all_torques);
        let dxl_tx = FaultInjectingWriter::new(dxl_tx_raw, move |buf| {
            if classify_dxl_sync_write(buf) == Some(XL430_ADDR_TORQUE_ENABLE)
                && fail_tw.load(std::sync::atomic::Ordering::SeqCst)
            {
                WriteFaultAction::FailTimedOut
            } else {
                WriteFaultAction::Allow
            }
        });
        let dxl_task = spawn_u2d2_jointbus_io(dxl_rx, dxl_tx, &handle, 1, non_trivial_biped_cfg());
        let cmd = handle.command_handle();

        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            false,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        let boot = handle.observe_state().boot_session_epoch;
        let now = cmd.now_companion_us();
        assert!(cmd.set_command_mode_for_boot(boot, now, active_masked_targets(0x000F, 0.4)));
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;

        // Fail torque writes while shrinking mask (ID 2 = 3.5 rad), then request valid 0x000F again:
        // pending disable for ID 2 MUST keep ID 2 out of Goal Positions while disable is unconfirmed,
        // and shutdown MUST return Err(ShutdownDisableFailed).
        fail_all_torques.store(true, std::sync::atomic::Ordering::SeqCst);
        let t_s = cmd.now_companion_us();
        assert!(cmd.set_command_mode_for_boot(boot, t_s, make_id2_rejected_targets()));
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            20,
        )
        .await;
        let pre_reapply = goal_log.lock().unwrap().len();
        let t_r = cmd.now_companion_us();
        assert!(cmd.set_command_mode_for_boot(boot, t_r, active_masked_targets(0x000F, 0.4)));
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            20,
        )
        .await;
        {
            let goals = goal_log.lock().unwrap();
            for batch in &goals[pre_reapply..] {
                let ids: Vec<u8> = batch.iter().map(|&(id, _)| id).collect();
                assert_eq!(
                    ids,
                    vec![1, 3, 4],
                    "pending disable on ID 2 must prevent re-enabling ID 2 before disable confirms"
                );
            }
        }
        let res = dxl_task.stop_graceful().await;
        assert!(
            matches!(res, Err(U2d2Error::ShutdownDisableFailed { .. })),
            "persistent disable failure must fail shutdown, got {res:?}"
        );
        mock_task.abort();
        let _ = handle.shutdown().await;
    }
}

// spec: policy-runner / Companion-clock local `U2D2` `JointTelemetry` fusion into `50 Hz` `PolicySupervisor` and `U2D2` `Biped` deadman crouch
// spec: dxl-bus / `U2D2` `Biped` active-stop crouch outcomes and crash boundary (`crates/bbnav`)
#[tokio::test(start_paused = true)]
async fn u2d2_walk_liveness_single_rule_atomic_snapshot_stand_orders_and_dropped_reply() {
    // Independent literal oracles:
    // - 0.75 rad -> quantized i16 3911 -> 2048 + round(0.749948 * 4096 / 2pi) = 2537 ticks
    // - 0.35 rad -> quantized i16 1825 -> 2048 + round(0.349950 * 4096 / 2pi) = 2276 ticks
    // - 4-DoF golden policy first Stand step -> [2038, 2012, 2117, 2050] ticks
    const GOAL_075_TICKS: [(u8, u32); 4] = [(1, 2537), (2, 2537), (3, 2537), (4, 2537)];
    const GOAL_035_TICKS: [(u8, u32); 4] = [(1, 2276), (2, 2276), (3, 2276), (4, 2276)];
    const GOLDEN_STAND_TICKS: [(u8, u32); 4] = [(1, 2038), (2, 2012), (3, 2117), (4, 2050)];

    let decode_goals = |step: &bbcore::LeggedReflexStep| -> Vec<(u8, u32)> {
        let bus_cmd = &step.supervisor_out.command;
        let mut pos_arr = [0.0f32; MAX_JOINTS];
        for (dst, src) in pos_arr.iter_mut().zip(bus_cmd.targets.iter()) {
            *dst = src.pos_rad;
        }
        let plan = bbdxl::plan_xl430_writes(
            &bbnav::dxl_u2d2::BIPED_SERVO_IDS,
            bus_cmd.mode != bbcore::JointOutputMode::TorqueOff,
            bus_cmd.active_mask,
            &pos_arr,
        );
        plan.goal_entries[..plan.goal_count]
            .iter()
            .map(|&(id, ticks)| (id, ticks))
            .collect()
    };
    let make_local_jt = |sample_c_us: u64, pos: f32| {
        JointTelemetry::from_physical(
            sample_c_us,
            0x000F,
            &[pos; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            [11_200, 0],
            [30; MAX_JOINTS],
            [0; MAX_JOINTS],
        )
        .unwrap()
    };

    // 1. Atomic observe_state_and_staged: CrouchSafe -> Stand -> policy tick never produces a
    //    snapshot where Stand targets are visible with stale stop_seq == 0.
    {
        let (comp, mut mcu) = tokio::io::duplex(16_384);
        let (rx, tx) = tokio::io::split(comp);
        let handle = spawn_companion_trunk_io(rx, tx, TrunkConfig::default()).unwrap();
        let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;
        let cmd = handle.command_handle();
        let (pcfg, onnx) = fixture_4dof_policy();
        let sup = PolicySupervisor::new(
            PolicyRunner::from_onnx_path(&onnx, pcfg).unwrap(),
            cmd.clone(),
        );
        let mut arbiter = BblinkTeleopArbiter::new(1, cmd.clone(), Some(sup)).unwrap();
        arbiter.set_u2d2_deadman_crouch(true);
        assert!(arbiter.handle_link_state([0xEE; 16], 2));

        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let (t0, obs0, st0) = cmd.observe_state_and_staged();
        let _ = ctrl.step(
            t0,
            &obs0,
            st0,
            &make_joint_bus_telem(t0, 0.0, 0.0, 11_200),
            false,
        );
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            20,
        )
        .await;
        let (t1, obs1, st1) = cmd.observe_state_and_staged();
        assert!(
            ctrl.step(
                t1,
                &obs1,
                st1,
                &make_joint_bus_telem(t1, 0.0, 0.0, 11_200),
                false
            )
            .mux_armed_after
        );

        let boot = obs1.boot_session_epoch;
        assert!(cmd.set_command_mode_for_boot(boot, t1, active_masked_targets(0x000F, 0.75)));
        let (t2, obs2, st2) = cmd.observe_state_and_staged();
        let s2 = ctrl.step(
            t2,
            &obs2,
            st2,
            &make_joint_bus_telem(t2, 0.75, 0.0, 11_200),
            false,
        );
        assert_eq!(s2.supervisor_out.phase, LeggedPosturePhase::CompanionActive);
        assert_eq!(decode_goals(&s2), GOAL_075_TICKS);

        tokio::time::advance(Duration::from_millis(2)).await;
        let t_cs = cmd.now_companion_us();
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_cs,
                    deadline_mono_us: t_cs + 1_000_000,
                    raw_cmd: 9,
                    param: 0.0,
                },
                t_cs,
                t_cs,
            ),
            None
        );
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_cs,
                    deadline_mono_us: t_cs + 1_000_000,
                    raw_cmd: 7,
                    param: 0.0,
                },
                t_cs,
                t_cs,
            ),
            None
        );
        cmd.update_local_joint_telemetry(make_local_jt(t_cs, 0.75), t_cs);
        let _ = arbiter.step_tick(t_cs);
        let (t3, obs3, st3) = cmd.observe_state_and_staged();
        assert!(obs3.local_posture_stop_seq > obs2.local_posture_stop_seq);
        assert!(matches!(
            st3,
            Some(StagedCommandSnapshot {
                mode: CompanionMode::LeggedJointTargets(_),
                ..
            })
        ));
        let s3 = ctrl.step(
            t3,
            &obs3,
            st3,
            &make_joint_bus_telem(t3, 0.75, 0.0, 11_200),
            false,
        );
        assert!(matches!(
            s3.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: true,
                ..
            }
        ));
        let _ = handle.shutdown().await;
    }

    // 2. Bus tick at dl - 1 and dl (plus direct dl + 1) with NO refresh, LONGER refresh, and
    //    SHORTER refresh (even while an older staged target's expires_at_companion_us is unexpired).
    {
        // (a) No refresh: dl - 1 keeps [2537; 4], exact dl locks crouch; fresh controller jumping
        //     directly to dl + 1 also locks crouch.
        let mut ctrl_no_ref = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_a = bring_controller_to_active(&mut ctrl_no_ref, 100_000, 0.75);
        let dl_a = t_a + 100_000;
        let mut obs_a = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        obs_a.walk_liveness_deadline_us = Some(dl_a);
        let snap_a = StagedCommandSnapshot {
            revision: 10,
            staged_at_companion_us: dl_a - 20_000,
            source_companion_us: dl_a - 20_000,
            boot_session_epoch: Some(1),
            expires_at_companion_us: Some(dl_a),
            mode: active_masked_targets(0x000F, 0.75),
        };
        let s_before = ctrl_no_ref.step(
            dl_a - 1,
            &obs_a,
            Some(snap_a),
            &make_joint_bus_telem(dl_a - 1, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_before.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&s_before), GOAL_075_TICKS);

        let s_at_dl = ctrl_no_ref.step(
            dl_a,
            &obs_a,
            Some(snap_a),
            &make_joint_bus_telem(dl_a, 0.2, 0.0, 11_200),
            false,
        );
        assert!(matches!(
            s_at_dl.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: true,
                ..
            }
        ));

        let mut ctrl_gt = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_g = bring_controller_to_active(&mut ctrl_gt, 100_000, 0.75);
        let dl_g = t_g + 100_000;
        let mut obs_g = obs_a;
        obs_g.walk_liveness_deadline_us = Some(dl_g);
        let s_after = ctrl_gt.step(
            dl_g + 1,
            &obs_g,
            Some(staged_snap(
                dl_g - 10_000,
                active_masked_targets(0x000F, 0.75),
            )),
            &make_joint_bus_telem(dl_g + 1, 0.2, 0.0, 11_200),
            false,
        );
        assert!(matches!(
            s_after.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: true,
                ..
            }
        ));

        // (b) Longer refresh via arbiter: velocity at dl1 - 1 extends walk_liveness_deadline_us to
        //     dl2 > dl1; bus tick at dl1 BEFORE next policy tick keeps last goal [2537; 4] (no
        //     crouch, no measured-position hold); tracks refreshed 0.35 rad [2276; 4] at dl2 - 1,
        //     and locks crouch at exact dl2.
        let (comp, mut mcu) = tokio::io::duplex(16_384);
        let (rx, tx) = tokio::io::split(comp);
        let handle = spawn_companion_trunk_io(rx, tx, TrunkConfig::default()).unwrap();
        let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        let cmd = handle.command_handle();
        let (pcfg, onnx) = fixture_4dof_policy();
        let sup = PolicySupervisor::new(
            PolicyRunner::from_onnx_path(&onnx, pcfg).unwrap(),
            cmd.clone(),
        );
        let mut arbiter = BblinkTeleopArbiter::new(1, cmd.clone(), Some(sup)).unwrap();
        arbiter.set_u2d2_deadman_crouch(true);
        assert!(arbiter.handle_link_state([0xEF; 16], 2));

        let mut ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_base = cmd.now_companion_us();
        let (_, obs_armed, _) = cmd.observe_state_and_staged();
        let mut obs_disarmed = obs_armed;
        obs_disarmed.telemetry.as_mut().unwrap().0.armed = false;
        let _ = ctrl.step(
            t_base,
            &obs_disarmed,
            None,
            &make_joint_bus_telem(t_base, 0.2, 0.0, 11_200),
            false,
        );
        assert!(
            ctrl.step(
                t_base + 10_000,
                &obs_armed,
                None,
                &make_joint_bus_telem(t_base + 10_000, 0.2, 0.0, 11_200),
                false,
            )
            .mux_armed_after
        );

        let t_walk = cmd.now_companion_us();
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_walk,
                    deadline_mono_us: t_walk + 1_000_000,
                    raw_cmd: 8,
                    param: 0.0,
                },
                t_walk,
                t_walk,
            ),
            None
        );
        let boot = handle.observe_state().boot_session_epoch;
        let dl1 = t_walk + 300_000;
        let s_t1 = StagedCommandSnapshot {
            revision: 1,
            staged_at_companion_us: dl1 - 20_000,
            source_companion_us: dl1 - 20_000,
            boot_session_epoch: Some(boot),
            expires_at_companion_us: Some(dl1),
            mode: active_masked_targets(0x000F, 0.75),
        };
        let obs_w1 = handle.observe_state();
        assert_eq!(obs_w1.walk_liveness_deadline_us, Some(dl1));
        let step_pre = ctrl.step(
            dl1 - 10_000,
            &obs_w1,
            Some(s_t1),
            &make_joint_bus_telem(dl1 - 10_000, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(
            step_pre.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&step_pre), GOAL_075_TICKS);

        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            250,
        )
        .await;
        let rem_299 = (dl1 - 1).checked_sub(cmd.now_companion_us()).unwrap();
        tokio::time::advance(Duration::from_micros(rem_299)).await;
        let t_299 = cmd.now_companion_us();
        assert_eq!(t_299, dl1 - 1);
        assert_eq!(
            arbiter.handle_teleop_velocity_at(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: t_299,
                    deadline_mono_us: t_299 + 300_000,
                    frame: 8,
                    vx_m_s: 0.25,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                t_299,
                t_299,
            ),
            None
        );

        tokio::time::advance(Duration::from_micros(1)).await;
        let t_300 = cmd.now_companion_us();
        assert_eq!(t_300, dl1);
        let dl2 = t_299 + 300_000;
        let obs_300 = handle.observe_state();
        assert_eq!(obs_300.walk_liveness_deadline_us, Some(dl2));
        // Bus ticks at dl1 BEFORE next 50 Hz policy tick (s_t1 is expired at dl1):
        // forwards nothing and keeps last policy goal [2537; 4] (NO crouch, NO 0.2 rad hold!).
        let step_keep = ctrl.step(
            t_300,
            &obs_300,
            Some(s_t1),
            &make_joint_bus_telem(t_300, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(
            step_keep.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&step_keep), GOAL_075_TICKS);

        // Policy ticks with 0.35 rad ([2276; 4]) up to dl2 - 10_000 -> dl2 - 1 stays active,
        // exact dl2 locks crouch.
        let s_t2_mid = StagedCommandSnapshot {
            revision: 2,
            staged_at_companion_us: t_300 + 150_000,
            source_companion_us: t_300 + 150_000,
            boot_session_epoch: Some(boot),
            expires_at_companion_us: Some(dl2),
            mode: active_masked_targets(0x000F, 0.35),
        };
        let step_mid = ctrl.step(
            t_300 + 150_000,
            &obs_300,
            Some(s_t2_mid),
            &make_joint_bus_telem(t_300 + 150_000, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(
            step_mid.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&step_mid), GOAL_035_TICKS);

        let s_t2 = StagedCommandSnapshot {
            revision: 3,
            staged_at_companion_us: dl2 - 10_000,
            source_companion_us: dl2 - 10_000,
            boot_session_epoch: Some(boot),
            expires_at_companion_us: Some(dl2),
            mode: active_masked_targets(0x000F, 0.35),
        };
        let step_dl2_m1 = ctrl.step(
            dl2 - 1,
            &obs_300,
            Some(s_t2),
            &make_joint_bus_telem(dl2 - 1, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(
            step_dl2_m1.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&step_dl2_m1), GOAL_035_TICKS);

        let step_dl2 = ctrl.step(
            dl2,
            &obs_300,
            Some(s_t2),
            &make_joint_bus_telem(dl2, 0.2, 0.0, 11_200),
            false,
        );
        assert!(matches!(
            step_dl2.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: true,
                ..
            }
        ));

        // (c) Shorter refresh via arbiter: Walk entered with dl_init = t_w + 300_000 and an older
        //     staged target expiring at dl_init, then a fresh velocity packet arrives with a
        //     SHORTER deadline dl_short = t_v + 100_000 < dl_init. Bus tick at dl_short - 1 stays
        //     active [2537; 4]; bus tick at dl_short IMMEDIATELY locks crouch even though the
        //     older staged target's expires_at_companion_us (dl_init) has not been reached!
        let t_ws = cmd.now_companion_us();
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_ws,
                    deadline_mono_us: t_ws + 1_000_000,
                    raw_cmd: 8,
                    param: 0.0,
                },
                t_ws,
                t_ws,
            ),
            None
        );
        let dl_init = t_ws + 300_000;
        let mut ctrl_short = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let mut obs_s0 = handle.observe_state();
        obs_s0.telemetry.as_mut().unwrap().0.armed = false;
        obs_s0.walk_liveness_deadline_us = None;
        let _ = ctrl_short.step(
            t_ws,
            &obs_s0,
            None,
            &make_joint_bus_telem(t_ws, 0.2, 0.0, 11_200),
            false,
        );
        let obs_s1 = handle.observe_state();
        assert!(
            ctrl_short
                .step(
                    t_ws + 10_000,
                    &obs_s1,
                    None,
                    &make_joint_bus_telem(t_ws + 10_000, 0.2, 0.0, 11_200),
                    false,
                )
                .mux_armed_after
        );
        let older_unexpired_staged = StagedCommandSnapshot {
            revision: 1,
            staged_at_companion_us: t_ws + 20_000,
            source_companion_us: t_ws + 20_000,
            boot_session_epoch: Some(boot),
            expires_at_companion_us: Some(dl_init),
            mode: active_masked_targets(0x000F, 0.75),
        };
        let step_s_init = ctrl_short.step(
            t_ws + 20_000,
            &obs_s1,
            Some(older_unexpired_staged),
            &make_joint_bus_telem(t_ws + 20_000, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(
            step_s_init.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&step_s_init), GOAL_075_TICKS);

        tokio::time::advance(Duration::from_millis(40)).await;
        let t_vshort = cmd.now_companion_us();
        let dl_short = t_vshort + 100_000;
        assert!(dl_short < dl_init);
        assert_eq!(
            arbiter.handle_teleop_velocity_at(
                BblinkVelocityCmd {
                    sysid: 1,
                    created_mono_us: t_vshort,
                    deadline_mono_us: dl_short,
                    frame: 8,
                    vx_m_s: 0.15,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                t_vshort,
                t_vshort,
            ),
            None
        );
        let obs_short = handle.observe_state();
        assert_eq!(obs_short.walk_liveness_deadline_us, Some(dl_short));
        let step_short_m1 = ctrl_short.step(
            dl_short - 1,
            &obs_short,
            Some(older_unexpired_staged),
            &make_joint_bus_telem(dl_short - 1, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(
            step_short_m1.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&step_short_m1), GOAL_075_TICKS);

        let step_short_at_dl = ctrl_short.step(
            dl_short,
            &obs_short,
            Some(older_unexpired_staged),
            &make_joint_bus_telem(dl_short, 0.2, 0.0, 11_200),
            false,
        );
        assert!(
            matches!(
                step_short_at_dl.supervisor_out.phase,
                LeggedPosturePhase::Crouching {
                    lock_until_disarm: true,
                    ..
                }
            ),
            "shorter refreshed live Walk deadline must crouch at dl_short even while older staged target expires at dl_init"
        );
        let _ = handle.shutdown().await;
    }

    // 3. Stand at +299,999 us and +300,000 us in BOTH tick orders (bus-before-policy/arbiter and
    //    policy/arbiter-before-bus).
    {
        let (comp, mut mcu) = tokio::io::duplex(16_384);
        let (rx, tx) = tokio::io::split(comp);
        let handle = spawn_companion_trunk_io(rx, tx, TrunkConfig::default()).unwrap();
        let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        let cmd = handle.command_handle();
        let (pcfg, onnx) = fixture_4dof_policy();
        let sup = PolicySupervisor::new(
            PolicyRunner::from_onnx_path(&onnx, pcfg).unwrap(),
            cmd.clone(),
        );
        let mut arbiter = BblinkTeleopArbiter::new(1, cmd.clone(), Some(sup)).unwrap();
        arbiter.set_u2d2_deadman_crouch(true);
        assert!(arbiter.handle_link_state([0xF1; 16], 2));

        let arm_active_controller =
            |cmd: &bbnav::trunk::TrunkCommandHandle, obs_now: &TrunkStateObservation| {
                let mut c = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
                let mut dis = *obs_now;
                dis.telemetry.as_mut().unwrap().0.armed = false;
                dis.walk_liveness_deadline_us = None;
                let t0 = cmd.now_companion_us();
                let _ = c.step(
                    t0,
                    &dis,
                    None,
                    &make_joint_bus_telem(t0, 0.2, 0.0, 11_200),
                    false,
                );
                let mut arm_o = *obs_now;
                arm_o.walk_liveness_deadline_us = None;
                assert!(
                    c.step(
                        t0 + 10_000,
                        &arm_o,
                        None,
                        &make_joint_bus_telem(t0 + 10_000, 0.2, 0.0, 11_200),
                        false,
                    )
                    .mux_armed_after
                );
                c
            };

        // (a) Timely Stand at +299,999 us, bus ticks at +300,000 us BEFORE first Stand policy tick:
        //     walk_liveness_deadline_us is cleared -> keeps last goal [2537; 4] (NO crouch!), then
        //     tracks first Stand policy output [2038, 2012, 2117, 2050].
        let t_w1 = cmd.now_companion_us();
        let dl_w1 = t_w1 + 300_000;
        let mut ctrl_s1 = arm_active_controller(&cmd, &handle.observe_state());
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_w1,
                    deadline_mono_us: t_w1 + 1_000_000,
                    raw_cmd: 8,
                    param: 0.0,
                },
                t_w1,
                t_w1,
            ),
            None
        );
        let boot = handle.observe_state().boot_session_epoch;
        let walk_snap = StagedCommandSnapshot {
            revision: 1,
            staged_at_companion_us: dl_w1 - 20_000,
            source_companion_us: dl_w1 - 20_000,
            boot_session_epoch: Some(boot),
            expires_at_companion_us: Some(dl_w1),
            mode: active_masked_targets(0x000F, 0.75),
        };
        let s_active1 = ctrl_s1.step(
            dl_w1 - 20_000,
            &handle.observe_state(),
            Some(walk_snap),
            &make_joint_bus_telem(dl_w1 - 20_000, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(decode_goals(&s_active1), GOAL_075_TICKS);

        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            250,
        )
        .await;
        let rem = (dl_w1 - 1).checked_sub(cmd.now_companion_us()).unwrap();
        tokio::time::advance(Duration::from_micros(rem)).await;
        let t_stand1 = cmd.now_companion_us();
        assert_eq!(t_stand1, dl_w1 - 1);
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_stand1,
                    deadline_mono_us: t_stand1 + 1_000_000,
                    raw_cmd: 7,
                    param: 0.0,
                },
                t_stand1,
                t_stand1,
            ),
            None
        );
        assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::Stand);
        tokio::time::advance(Duration::from_micros(1)).await;
        let (t_bus1, obs_bus1, st_bus1) = cmd.observe_state_and_staged();
        assert_eq!(t_bus1, dl_w1);
        assert_eq!(obs_bus1.walk_liveness_deadline_us, None);
        assert!(st_bus1.is_none());
        let s_stand_bus_first = ctrl_s1.step(
            t_bus1,
            &obs_bus1,
            st_bus1,
            &make_joint_bus_telem(t_bus1, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_stand_bus_first.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive,
            "timely Stand at +299,999 us must NEVER trigger locked crouch when bus ticks before policy"
        );
        assert_eq!(decode_goals(&s_stand_bus_first), GOAL_075_TICKS);

        // Policy then ticks in Stand (with fresh ARK telemetry + local joint feedback) and bus
        // tracks literal golden Stand ticks [2038, 2012, 2117, 2050].
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            10,
        )
        .await;
        let t_pol1 = cmd.now_companion_us();
        cmd.update_local_joint_telemetry(make_local_jt(t_pol1, 0.0), t_pol1);
        let _ = arbiter.step_tick(t_pol1);
        let (t_b1p, obs_b1p, st_b1p) = cmd.observe_state_and_staged();
        let s_stand_pol = ctrl_s1.step(
            t_b1p,
            &obs_b1p,
            st_b1p,
            &make_joint_bus_telem(t_b1p, 0.0, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_stand_pol.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&s_stand_pol), GOLDEN_STAND_TICKS);

        // (b) Timely Stand at +299,999 us, policy ticks BEFORE bus ticks at +300,000 us.
        //     Reset policy runner via CrouchSafe first so Stand step #1 matches GOLDEN_STAND_TICKS.
        let t_rst = cmd.now_companion_us();
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_rst,
                    deadline_mono_us: t_rst + 1_000_000,
                    raw_cmd: 9,
                    param: 0.0,
                },
                t_rst,
                t_rst,
            ),
            None
        );
        let t_w2 = cmd.now_companion_us();
        let dl_w2 = t_w2 + 300_000;
        let mut ctrl_s2 = arm_active_controller(&cmd, &handle.observe_state());
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_w2,
                    deadline_mono_us: t_w2 + 1_000_000,
                    raw_cmd: 8,
                    param: 0.0,
                },
                t_w2,
                t_w2,
            ),
            None
        );
        let _ = ctrl_s2.step(
            dl_w2 - 20_000,
            &handle.observe_state(),
            Some(StagedCommandSnapshot {
                revision: 2,
                staged_at_companion_us: dl_w2 - 20_000,
                source_companion_us: dl_w2 - 20_000,
                boot_session_epoch: Some(boot),
                expires_at_companion_us: Some(dl_w2),
                mode: active_masked_targets(0x000F, 0.75),
            }),
            &make_joint_bus_telem(dl_w2 - 20_000, 0.2, 0.0, 11_200),
            false,
        );
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            290,
        )
        .await;
        let rem2 = (dl_w2 - 1).checked_sub(cmd.now_companion_us()).unwrap();
        tokio::time::advance(Duration::from_micros(rem2)).await;
        let t_stand2 = cmd.now_companion_us();
        assert_eq!(t_stand2, dl_w2 - 1);
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_stand2,
                    deadline_mono_us: t_stand2 + 1_000_000,
                    raw_cmd: 7,
                    param: 0.0,
                },
                t_stand2,
                t_stand2,
            ),
            None
        );
        cmd.update_local_joint_telemetry(make_local_jt(t_stand2, 0.0), t_stand2);
        let _ = arbiter.step_tick(t_stand2);
        tokio::time::advance(Duration::from_micros(1)).await;
        let (t_bus2, obs_bus2, st_bus2) = cmd.observe_state_and_staged();
        assert_eq!(t_bus2, dl_w2);
        assert_eq!(obs_bus2.walk_liveness_deadline_us, None);
        assert!(matches!(
            st_bus2,
            Some(StagedCommandSnapshot {
                mode: CompanionMode::LeggedJointTargets(_),
                expires_at_companion_us: None,
                ..
            })
        ));
        let s_stand_pol_first = ctrl_s2.step(
            t_bus2,
            &obs_bus2,
            st_bus2,
            &make_joint_bus_telem(t_bus2, 0.0, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_stand_pol_first.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&s_stand_pol_first), GOLDEN_STAND_TICKS);

        // (c) Late Stand at +300,000 us, arbiter BEFORE bus tick -> PendingStop + CrouchSafe +
        //     bus locks crouch.
        let seq_before = handle.observe_state().local_posture_stop_seq;
        let t_w3 = cmd.now_companion_us();
        let dl_w3 = t_w3 + 300_000;
        let mut ctrl_s3 = arm_active_controller(&cmd, &handle.observe_state());
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_w3,
                    deadline_mono_us: t_w3 + 1_000_000,
                    raw_cmd: 8,
                    param: 0.0,
                },
                t_w3,
                t_w3,
            ),
            None
        );
        let _ = ctrl_s3.step(
            dl_w3 - 20_000,
            &handle.observe_state(),
            Some(StagedCommandSnapshot {
                revision: 3,
                staged_at_companion_us: dl_w3 - 20_000,
                source_companion_us: dl_w3 - 20_000,
                boot_session_epoch: Some(boot),
                expires_at_companion_us: Some(dl_w3),
                mode: active_masked_targets(0x000F, 0.75),
            }),
            &make_joint_bus_telem(dl_w3 - 20_000, 0.2, 0.0, 11_200),
            false,
        );
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            250,
        )
        .await;
        let rem3 = dl_w3.checked_sub(cmd.now_companion_us()).unwrap();
        tokio::time::advance(Duration::from_micros(rem3)).await;
        let t_late3 = cmd.now_companion_us();
        assert_eq!(t_late3, dl_w3);
        let rej3 = arbiter.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: t_late3,
                deadline_mono_us: t_late3 + 1_000_000,
                raw_cmd: 7,
                param: 0.0,
            },
            t_late3,
            t_late3,
        );
        assert_eq!(
            rej3.map(|r| r.reason),
            Some(BblinkRejectReason::PendingStop)
        );
        assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::CrouchSafe);
        assert!(handle.observe_state().local_posture_stop_seq > seq_before);
        let (t_b3, obs_b3, st_b3) = cmd.observe_state_and_staged();
        let s_late3 = ctrl_s3.step(
            t_b3,
            &obs_b3,
            st_b3,
            &make_joint_bus_telem(t_b3, 0.2, 0.0, 11_200),
            false,
        );
        assert!(matches!(
            s_late3.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: true,
                ..
            }
        ));

        // (d) Late Stand at +300,000 us, bus tick BEFORE arbiter -> bus locks crouch immediately
        //     on walk_liveness_deadline_us, and arbiter subsequently rejects Stand with PendingStop.
        let t_w4 = cmd.now_companion_us();
        let dl_w4 = t_w4 + 300_000;
        let mut ctrl_s4 = arm_active_controller(&cmd, &handle.observe_state());
        assert_eq!(
            arbiter.handle_supervisory_cmd_at(
                BblinkSupervisoryCmd {
                    sysid: 1,
                    created_mono_us: t_w4,
                    deadline_mono_us: t_w4 + 1_000_000,
                    raw_cmd: 8,
                    param: 0.0,
                },
                t_w4,
                t_w4,
            ),
            None
        );
        let _ = ctrl_s4.step(
            dl_w4 - 20_000,
            &handle.observe_state(),
            Some(StagedCommandSnapshot {
                revision: 4,
                staged_at_companion_us: dl_w4 - 20_000,
                source_companion_us: dl_w4 - 20_000,
                boot_session_epoch: Some(boot),
                expires_at_companion_us: Some(dl_w4),
                mode: active_masked_targets(0x000F, 0.75),
            }),
            &make_joint_bus_telem(dl_w4 - 20_000, 0.2, 0.0, 11_200),
            false,
        );
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            250,
        )
        .await;
        let rem4 = dl_w4.checked_sub(cmd.now_companion_us()).unwrap();
        tokio::time::advance(Duration::from_micros(rem4)).await;
        let (t_b4, obs_b4, st_b4) = cmd.observe_state_and_staged();
        assert_eq!(t_b4, dl_w4);
        assert_eq!(obs_b4.walk_liveness_deadline_us, Some(dl_w4));
        let s_late4 = ctrl_s4.step(
            t_b4,
            &obs_b4,
            st_b4,
            &make_joint_bus_telem(t_b4, 0.2, 0.0, 11_200),
            false,
        );
        assert!(matches!(
            s_late4.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: true,
                ..
            }
        ));
        let rej4 = arbiter.handle_supervisory_cmd_at(
            BblinkSupervisoryCmd {
                sysid: 1,
                created_mono_us: t_b4,
                deadline_mono_us: t_b4 + 1_000_000,
                raw_cmd: 7,
                param: 0.0,
            },
            t_b4,
            t_b4,
        );
        assert_eq!(
            rej4.map(|r| r.reason),
            Some(BblinkRejectReason::PendingStop)
        );
        assert_eq!(arbiter.legged_posture(), LeggedTeleopPosture::CrouchSafe);
        let _ = handle.shutdown().await;
    }

    // 4. One dropped reply during live Walk leaves decoded goals unchanged ([2537; 4], never
    //    commanding 0 rad / 2048 ticks on the missing ID), an expired/cleared staged slot without
    //    a Walk deadline is not a stop, policy stall still hits the 200 ms COMPANION_TIMEOUT_US
    //    watchdog, and clock-lock epoch bump while active immediately locks crouch.
    {
        let mut ctrl_drop = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t0 = bring_controller_to_active(&mut ctrl_drop, 100_000, 0.75);
        let mut obs_live = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        obs_live.walk_liveness_deadline_us = Some(t0 + 400_000);
        let s_norm = ctrl_drop.step(
            t0 + 10_000,
            &obs_live,
            Some(StagedCommandSnapshot {
                revision: 1,
                staged_at_companion_us: t0 + 10_000,
                source_companion_us: t0 + 10_000,
                boot_session_epoch: Some(1),
                expires_at_companion_us: Some(t0 + 20_000),
                mode: active_masked_targets(0x000F, 0.75),
            }),
            &make_joint_bus_telem(t0 + 10_000, 0.75, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_norm.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&s_norm), GOAL_075_TICKS);

        // Next bus tick: staged slot is expired (t0 + 20_000 <= t0 + 20_000), live Walk deadline
        // is still unexpired, and ID 2 dropped its reply (pos_rad[1] = 0.0, fault[1] = TIMEOUT).
        let mut dropped_telem = make_joint_bus_telem(t0 + 20_000, 0.75, 0.0, 11_200);
        dropped_telem.pos_rad[1] = 0.0;
        dropped_telem.fault[1] = bbdxl::DXL_FAULT_TIMEOUT_BIT;
        let s_drop = ctrl_drop.step(
            t0 + 20_000,
            &obs_live,
            Some(StagedCommandSnapshot {
                revision: 1,
                staged_at_companion_us: t0 + 10_000,
                source_companion_us: t0 + 10_000,
                boot_session_epoch: Some(1),
                expires_at_companion_us: Some(t0 + 20_000),
                mode: active_masked_targets(0x000F, 0.75),
            }),
            &dropped_telem,
            false,
        );
        assert_eq!(
            s_drop.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(
            decode_goals(&s_drop),
            GOAL_075_TICKS,
            "dropped reply during live Walk must keep decoded goals unchanged [2537; 4], never 2048 on missing ID"
        );

        // With no further staged policy targets while Walk stays live (dl = t0 + 400_000),
        // the unmodified 200 ms COMPANION_TIMEOUT_US producer watchdog locks crouch!
        let s_wd = ctrl_drop.step(
            t0 + 210_001,
            &obs_live,
            None,
            &make_joint_bus_telem(t0 + 210_001, 0.75, 0.0, 11_200),
            false,
        );
        assert!(
            matches!(
                s_wd.supervisor_out.phase,
                LeggedPosturePhase::Crouching {
                    lock_until_disarm: true,
                    ..
                }
            ),
            "policy stall past 200 ms while Walk stays live must trip producer-timeout crouch"
        );

        // Expired or cleared staged slot with walk_liveness_deadline_us == None forwards nothing
        // and is NOT a stop (keeps last accepted goal until next target or 200 ms watchdog).
        let mut ctrl_none_dl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let tn = bring_controller_to_active(&mut ctrl_none_dl, 100_000, 0.75);
        let obs_none_dl = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        let exp_snap_unexpired = StagedCommandSnapshot {
            revision: 1,
            staged_at_companion_us: tn + 10_000,
            source_companion_us: tn + 10_000,
            boot_session_epoch: Some(1),
            expires_at_companion_us: Some(tn + 25_000),
            mode: active_masked_targets(0x000F, 0.35),
        };
        let s_before_exp = ctrl_none_dl.step(
            tn + 24_999,
            &obs_none_dl,
            Some(exp_snap_unexpired),
            &make_joint_bus_telem(tn + 24_999, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_before_exp.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&s_before_exp), GOAL_035_TICKS);
        let exp_snap_at_dl = StagedCommandSnapshot {
            revision: 2,
            staged_at_companion_us: tn + 20_000,
            source_companion_us: tn + 20_000,
            boot_session_epoch: Some(1),
            expires_at_companion_us: Some(tn + 25_000),
            mode: active_masked_targets(0x000F, 0.75),
        };
        let s_expired_slot = ctrl_none_dl.step(
            tn + 25_000,
            &obs_none_dl,
            Some(exp_snap_at_dl),
            &make_joint_bus_telem(tn + 25_000, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_expired_slot.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(
            decode_goals(&s_expired_slot),
            GOAL_035_TICKS,
            "expired staged slot (now_us == exp) must forward nothing and keep prior [2276; 4] goal"
        );
        let s_cleared = ctrl_none_dl.step(
            tn + 35_000,
            &obs_none_dl,
            None,
            &make_joint_bus_telem(tn + 35_000, 0.2, 0.0, 11_200),
            false,
        );
        assert_eq!(
            s_cleared.supervisor_out.phase,
            LeggedPosturePhase::CompanionActive
        );
        assert_eq!(decode_goals(&s_cleared), GOAL_035_TICKS);

        // Clock-lock epoch bump alone while CompanionActive immediately locks crouch.
        let mut ctrl_lock = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
        let t_la = bring_controller_to_active(&mut ctrl_lock, 100_000, 0.4);
        let mut obs_relock = make_obs(
            1,
            LinkHealthState::Healthy,
            true,
            ControlAuthority::CompanionAutonomous,
        );
        obs_relock.clock_lock_epoch = 2;
        let step_relock = ctrl_lock.step(
            t_la + 10_000,
            &obs_relock,
            Some(staged_snap(t_la + 10_000, active_biped_targets(0.4))),
            &make_joint_bus_telem(t_la + 10_000, 0.4, 0.0, 11_200),
            false,
        );
        assert!(matches!(
            step_relock.supervisor_out.phase,
            LeggedPosturePhase::Crouching {
                lock_until_disarm: true,
                ..
            }
        ));
    }
}

// spec: policy-runner / Companion-clock local `U2D2` `JointTelemetry` fusion into `50 Hz` `PolicySupervisor` and `U2D2` `Biped` deadman crouch
// spec: dxl-bus / `U2D2` `Biped` active-stop crouch outcomes and crash boundary (`crates/bbnav`)
#[tokio::test(start_paused = true)]
async fn u2d2_stop_handoff_is_atomic_across_concurrent_snapshots_for_all_stop_transitions() {
    #[derive(Clone, Copy, Debug)]
    enum StopKind {
        WalkSilence,
        ShortenedWalkDeadline,
        LateStand,
        Disconnect,
        LinkUnavailable,
        Disarm,
        Hold,
        CrouchSafe,
    }

    let all_kinds = [
        StopKind::WalkSilence,
        StopKind::ShortenedWalkDeadline,
        StopKind::LateStand,
        StopKind::Disconnect,
        StopKind::LinkUnavailable,
        StopKind::Disarm,
        StopKind::Hold,
        StopKind::CrouchSafe,
    ];

    let rt = tokio::runtime::Handle::current();
    let (pcfg, onnx) = fixture_4dof_policy();

    for kind in all_kinds {
        let (comp, mut mcu) = tokio::io::duplex(16_384);
        let (rx, tx) = tokio::io::split(comp);
        let handle = spawn_companion_trunk_io(rx, tx, TrunkConfig::default()).unwrap();
        let mut ep = lock_duplex_biped_trunk_disarmed(&handle, &mut mcu, 500_000_000).await;
        pump_duplex_biped_mcu(
            &handle,
            &mut mcu,
            &mut ep,
            500_000_000,
            true,
            ControlAuthority::CompanionAutonomous,
            30,
        )
        .await;
        let cmd = handle.command_handle();
        let sup = PolicySupervisor::new(
            PolicyRunner::from_onnx_path(&onnx, pcfg.clone()).unwrap(),
            cmd.clone(),
        );
        let mut arbiter = BblinkTeleopArbiter::new(1, cmd.clone(), Some(sup)).unwrap();
        arbiter.set_u2d2_deadman_crouch(true);

        let iterations = if matches!(kind, StopKind::Disarm) {
            8
        } else {
            32
        };

        for iter in 0..iterations {
            assert!(arbiter.handle_link_state([0xAA; 16], 2));
            let t_walk = cmd.now_companion_us();
            assert_eq!(
                arbiter.handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: t_walk,
                        deadline_mono_us: t_walk + 1_000_000,
                        raw_cmd: 8,
                        param: 0.0,
                    },
                    t_walk,
                    t_walk,
                ),
                None
            );
            let boot = handle.observe_state().boot_session_epoch;
            let dl_orig = t_walk + 300_000;
            // Stage an active 0.75 rad (2537 ticks) target expiring at dl_orig.
            assert!(cmd.set_command_mode_for_boot_before(
                boot,
                t_walk,
                dl_orig,
                active_masked_targets(0x000F, 0.75),
            ));

            let dl_target = if matches!(kind, StopKind::ShortenedWalkDeadline) {
                // Exact Round 4 reproduction: velocity at +11 ms carrying 9 ms remaining against
                // an older +300 ms target, then raced at +20 ms (exact shortened deadline)!
                tokio::time::advance(Duration::from_millis(11)).await;
                let t_v = cmd.now_companion_us();
                let dl_short = t_v + 9_000;
                assert!(dl_short < dl_orig);
                assert_eq!(
                    arbiter.handle_teleop_velocity_at(
                        BblinkVelocityCmd {
                            sysid: 1,
                            created_mono_us: t_v,
                            deadline_mono_us: dl_short,
                            frame: 8,
                            vx_m_s: 0.2,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        },
                        t_v,
                        t_v,
                    ),
                    None
                );
                tokio::time::advance(Duration::from_millis(9)).await;
                dl_short
            } else {
                pump_duplex_biped_mcu(
                    &handle,
                    &mut mcu,
                    &mut ep,
                    500_000_000,
                    true,
                    ControlAuthority::CompanionAutonomous,
                    250,
                )
                .await;
                let rem = dl_orig.checked_sub(cmd.now_companion_us()).unwrap();
                tokio::time::advance(Duration::from_micros(rem)).await;
                dl_orig
            };

            let (t_due, pre_obs, pre_staged) = cmd.observe_state_and_staged();
            assert_eq!(t_due, dl_target);
            assert_eq!(
                pre_obs.walk_liveness_deadline_us,
                Some(dl_target),
                "{kind:?} iter {iter}: precondition must have live deadline == now"
            );
            let post_before = pre_obs.local_posture_stop_seq;
            let disarm_before = pre_obs.local_disarm_stop_seq;

            // Prime a fresh active controller at the exact pre-handoff stop sequences (10 ms prior)
            // tracking 0.75 rad (2537 ticks).
            let mut base_ctrl = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
            let mut dis_obs = pre_obs;
            dis_obs.telemetry.as_mut().unwrap().0.armed = false;
            dis_obs.walk_liveness_deadline_us = None;
            let t_p0 = t_due.saturating_sub(30_000);
            let _ = base_ctrl.step(
                t_p0,
                &dis_obs,
                None,
                &make_joint_bus_telem(t_p0, 0.75, 0.0, 11_200),
                false,
            );
            let mut arm_obs = pre_obs;
            arm_obs.walk_liveness_deadline_us = None;
            assert!(
                base_ctrl
                    .step(
                        t_p0 + 10_000,
                        &arm_obs,
                        None,
                        &make_joint_bus_telem(t_p0 + 10_000, 0.75, 0.0, 11_200),
                        false,
                    )
                    .mux_armed_after
            );
            let s_pre = base_ctrl.step(
                t_p0 + 20_000,
                &arm_obs,
                Some(StagedCommandSnapshot {
                    revision: pre_staged.map_or(1, |s| s.revision),
                    staged_at_companion_us: t_p0 + 20_000,
                    source_companion_us: t_p0 + 20_000,
                    boot_session_epoch: Some(boot),
                    expires_at_companion_us: Some(dl_orig),
                    mode: active_masked_targets(0x000F, 0.75),
                }),
                &make_joint_bus_telem(t_p0 + 20_000, 0.75, 0.0, 11_200),
                false,
            );
            assert_eq!(
                s_pre.supervisor_out.phase,
                LeggedPosturePhase::CompanionActive
            );

            // Race concurrent OS-thread `observe_state_and_staged()` snapshots against the arbiter's
            // stop transition across the exact handoff point!
            let barrier = std::sync::Barrier::new(2);
            let done = std::sync::atomic::AtomicBool::new(false);
            let snapshots = std::thread::scope(|s| {
                let observer = s.spawn(|| {
                    let _enter = rt.enter();
                    let mut samples = Vec::with_capacity(128);
                    barrier.wait();
                    while !done.load(std::sync::atomic::Ordering::Acquire) {
                        samples.push(cmd.observe_state_and_staged());
                        if samples.len() >= 4096 {
                            break;
                        }
                    }
                    samples.push(cmd.observe_state_and_staged());
                    samples
                });

                barrier.wait();
                match kind {
                    StopKind::WalkSilence | StopKind::ShortenedWalkDeadline => {
                        let _ = arbiter.step_tick(t_due);
                    }
                    StopKind::LateStand => {
                        let rej = arbiter.handle_supervisory_cmd_at(
                            BblinkSupervisoryCmd {
                                sysid: 1,
                                created_mono_us: t_due,
                                deadline_mono_us: t_due + 1_000_000,
                                raw_cmd: 7,
                                param: 0.0,
                            },
                            t_due,
                            t_due,
                        );
                        assert_eq!(rej.map(|r| r.reason), Some(BblinkRejectReason::PendingStop));
                    }
                    StopKind::Disconnect => {
                        arbiter.on_disconnect_or_reboot();
                    }
                    StopKind::LinkUnavailable => {
                        assert!(arbiter.handle_link_state([0xAA; 16], 0xFF));
                    }
                    StopKind::Disarm => {
                        assert_eq!(
                            arbiter.handle_supervisory_cmd_at(
                                BblinkSupervisoryCmd {
                                    sysid: 1,
                                    created_mono_us: t_due,
                                    deadline_mono_us: t_due + 1_000_000,
                                    raw_cmd: 2,
                                    param: 0.0,
                                },
                                t_due,
                                t_due,
                            ),
                            None
                        );
                    }
                    StopKind::Hold => {
                        assert_eq!(
                            arbiter.handle_supervisory_cmd_at(
                                BblinkSupervisoryCmd {
                                    sysid: 1,
                                    created_mono_us: t_due,
                                    deadline_mono_us: t_due + 1_000_000,
                                    raw_cmd: 3,
                                    param: 0.0,
                                },
                                t_due,
                                t_due,
                            ),
                            None
                        );
                    }
                    StopKind::CrouchSafe => {
                        assert_eq!(
                            arbiter.handle_supervisory_cmd_at(
                                BblinkSupervisoryCmd {
                                    sysid: 1,
                                    created_mono_us: t_due,
                                    deadline_mono_us: t_due + 1_000_000,
                                    raw_cmd: 9,
                                    param: 0.0,
                                },
                                t_due,
                                t_due,
                            ),
                            None
                        );
                    }
                }
                done.store(true, std::sync::atomic::Ordering::Release);
                observer.join().unwrap()
            });

            // Every single concurrent snapshot MUST observe either the reached Walk deadline OR
            // the incremented stop sequence (never both cleared and un-incremented!).
            let mut distinct_states = Vec::new();
            for (snap_now, snap_obs, snap_staged) in &snapshots {
                let deadline_reached = snap_obs
                    .walk_liveness_deadline_us
                    .is_some_and(|dl| *snap_now >= dl);
                let stop_latched = snap_obs.local_posture_stop_seq > post_before
                    || snap_obs.local_disarm_stop_seq > disarm_before;
                assert!(
                    deadline_reached || stop_latched,
                    "{kind:?} iter {iter}: concurrent snapshot missed BOTH reached Walk deadline ({:?} vs now {snap_now}) and stop latch (posture {} -> {}, disarm {} -> {})",
                    snap_obs.walk_liveness_deadline_us,
                    post_before,
                    snap_obs.local_posture_stop_seq,
                    disarm_before,
                    snap_obs.local_disarm_stop_seq,
                );
                let key = (
                    snap_obs.walk_liveness_deadline_us,
                    snap_obs.local_posture_stop_seq,
                    snap_obs.local_disarm_stop_seq,
                    snap_staged.map(|s| s.revision),
                );
                if !distinct_states.iter().any(|(k, _, _, _)| *k == key) {
                    distinct_states.push((key, *snap_now, *snap_obs, *snap_staged));
                }
            }

            // Feed EVERY distinct observed concurrent snapshot into a fresh active controller
            // at the first due 100 Hz tick: every one MUST immediately start one locked crouch!
            for (_, snap_now, snap_obs, snap_staged) in distinct_states {
                let mut c = BipedU2d2Controller::with_config(non_trivial_biped_cfg());
                let _ = c.step(
                    t_p0,
                    &dis_obs,
                    None,
                    &make_joint_bus_telem(t_p0, 0.75, 0.0, 11_200),
                    false,
                );
                let _ = c.step(
                    t_p0 + 10_000,
                    &arm_obs,
                    None,
                    &make_joint_bus_telem(t_p0 + 10_000, 0.75, 0.0, 11_200),
                    false,
                );
                let _ = c.step(
                    t_p0 + 20_000,
                    &arm_obs,
                    Some(StagedCommandSnapshot {
                        revision: 1,
                        staged_at_companion_us: t_p0 + 20_000,
                        source_companion_us: t_p0 + 20_000,
                        boot_session_epoch: Some(boot),
                        expires_at_companion_us: Some(dl_orig),
                        mode: active_masked_targets(0x000F, 0.75),
                    }),
                    &make_joint_bus_telem(t_p0 + 20_000, 0.75, 0.0, 11_200),
                    false,
                );
                let step_due = c.step(
                    snap_now,
                    &snap_obs,
                    snap_staged,
                    &make_joint_bus_telem(snap_now, 0.75, 0.0, 11_200),
                    false,
                );
                assert!(
                    matches!(
                        step_due.supervisor_out.phase,
                        LeggedPosturePhase::Crouching {
                            lock_until_disarm: true,
                            ..
                        }
                    ),
                    "{kind:?} iter {iter}: first due 100 Hz bus tick must immediately start locked crouch on raced snapshot, got {:?}",
                    step_due.supervisor_out.phase
                );
            }

            // Post-transition invariant: walk_liveness_deadline_us is cleared and the expected
            // stop sequence incremented.
            let post_obs = handle.observe_state();
            assert_eq!(
                post_obs.walk_liveness_deadline_us, None,
                "{kind:?} iter {iter}: completed stop must clear walk_liveness_deadline_us"
            );
            if matches!(kind, StopKind::Disarm) {
                assert!(post_obs.local_disarm_stop_seq > disarm_before);
                // Release disarm hold cleanly before the next iteration.
                pump_duplex_biped_mcu(
                    &handle,
                    &mut mcu,
                    &mut ep,
                    500_000_000,
                    false,
                    ControlAuthority::CompanionAutonomous,
                    250,
                )
                .await;
                let _ = arbiter.step_tick(cmd.now_companion_us());
                pump_duplex_biped_mcu(
                    &handle,
                    &mut mcu,
                    &mut ep,
                    500_000_000,
                    true,
                    ControlAuthority::CompanionAutonomous,
                    30,
                )
                .await;
            } else {
                assert!(post_obs.local_posture_stop_seq > post_before);
                if matches!(kind, StopKind::CrouchSafe) {
                    // CrouchSafe keepalive refresh (`cancel_arm == false`) must NOT repeatedly
                    // increment `local_posture_stop_seq`.
                    let _ = arbiter.step_tick(cmd.now_companion_us());
                    assert_eq!(
                        handle.observe_state().local_posture_stop_seq,
                        post_obs.local_posture_stop_seq
                    );
                }
            }
            pump_duplex_biped_mcu(
                &handle,
                &mut mcu,
                &mut ep,
                500_000_000,
                true,
                ControlAuthority::CompanionAutonomous,
                10,
            )
            .await;
        }

        // Also verify direct `record_local_posture_stop()` atomically latches stop AND clears
        // `walk_liveness_deadline_us`, while timely `Stand` clears the deadline without latching
        // a stop and live velocity refresh updates the deadline without latching a stop.
        if matches!(kind, StopKind::WalkSilence) {
            let boot = handle.observe_state().boot_session_epoch;
            let now = cmd.now_companion_us();
            cmd.set_walk_liveness_deadline(boot, Some(now + 100_000));
            let before = handle.observe_state();
            assert_eq!(before.walk_liveness_deadline_us, Some(now + 100_000));
            cmd.record_local_posture_stop();
            let after = handle.observe_state();
            assert_eq!(after.walk_liveness_deadline_us, None);
            assert!(after.local_posture_stop_seq > before.local_posture_stop_seq);

            // Timely Stand clears walk_liveness_deadline_us WITHOUT incrementing stop seqs;
            // live velocity refresh updates walk_liveness_deadline_us WITHOUT incrementing stop seqs.
            assert!(arbiter.handle_link_state([0xAA; 16], 2));
            let t_w = cmd.now_companion_us();
            assert_eq!(
                arbiter.handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: t_w,
                        deadline_mono_us: t_w + 1_000_000,
                        raw_cmd: 8,
                        param: 0.0,
                    },
                    t_w,
                    t_w,
                ),
                None
            );
            let s0 = handle.observe_state();
            tokio::time::advance(Duration::from_millis(50)).await;
            let t_v = cmd.now_companion_us();
            assert_eq!(
                arbiter.handle_teleop_velocity_at(
                    BblinkVelocityCmd {
                        sysid: 1,
                        created_mono_us: t_v,
                        deadline_mono_us: t_v + 300_000,
                        frame: 8,
                        vx_m_s: 0.2,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    t_v,
                    t_v,
                ),
                None
            );
            let s1 = handle.observe_state();
            assert_eq!(s1.walk_liveness_deadline_us, Some(t_v + 300_000));
            assert_eq!(s1.local_posture_stop_seq, s0.local_posture_stop_seq);
            assert_eq!(s1.local_disarm_stop_seq, s0.local_disarm_stop_seq);

            pump_duplex_biped_mcu(
                &handle,
                &mut mcu,
                &mut ep,
                500_000_000,
                true,
                ControlAuthority::CompanionAutonomous,
                250,
            )
            .await;
            let rem_st = (t_v + 299_999).checked_sub(cmd.now_companion_us()).unwrap();
            tokio::time::advance(Duration::from_micros(rem_st)).await;
            let t_st = cmd.now_companion_us();
            assert_eq!(t_st, t_v + 299_999);
            assert_eq!(
                arbiter.handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: t_st,
                        deadline_mono_us: t_st + 1_000_000,
                        raw_cmd: 7,
                        param: 0.0,
                    },
                    t_st,
                    t_st,
                ),
                None
            );
            let s2 = handle.observe_state();
            assert_eq!(s2.walk_liveness_deadline_us, None);
            assert_eq!(s2.local_posture_stop_seq, s1.local_posture_stop_seq);
            assert_eq!(s2.local_disarm_stop_seq, s1.local_disarm_stop_seq);

            // Disconnect while already in CrouchSafe (not Stand/Walk) clears staging without
            // latching a new posture stop, and disconnect with u2d2_deadman_crouch == false in
            // Stand/Walk also clears staging without latching a U2D2 posture stop.
            let t_cs2 = cmd.now_companion_us();
            assert_eq!(
                arbiter.handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: t_cs2,
                        deadline_mono_us: t_cs2 + 1_000_000,
                        raw_cmd: 9,
                        param: 0.0,
                    },
                    t_cs2,
                    t_cs2,
                ),
                None
            );
            let s_cs2 = handle.observe_state();
            arbiter.on_disconnect_or_reboot();
            assert!(cmd.latest_staged_command().is_none());
            assert_eq!(
                handle.observe_state().local_posture_stop_seq,
                s_cs2.local_posture_stop_seq
            );

            let sup_non_u2d2 = PolicySupervisor::new(
                PolicyRunner::from_onnx_path(&onnx, pcfg.clone()).unwrap(),
                cmd.clone(),
            );
            let mut arb_non_u2d2 =
                BblinkTeleopArbiter::new(1, cmd.clone(), Some(sup_non_u2d2)).unwrap();
            assert!(arb_non_u2d2.handle_link_state([0xAA; 16], 2));
            let t_nw = cmd.now_companion_us();
            assert_eq!(
                arb_non_u2d2.handle_supervisory_cmd_at(
                    BblinkSupervisoryCmd {
                        sysid: 1,
                        created_mono_us: t_nw,
                        deadline_mono_us: t_nw + 1_000_000,
                        raw_cmd: 8,
                        param: 0.0,
                    },
                    t_nw,
                    t_nw,
                ),
                None
            );
            let s_nw = handle.observe_state();
            arb_non_u2d2.on_disconnect_or_reboot();
            assert!(cmd.latest_staged_command().is_none());
            assert_eq!(
                handle.observe_state().local_posture_stop_seq,
                s_nw.local_posture_stop_seq
            );
        }

        let _ = handle.shutdown().await;
    }
}
