// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::path::PathBuf;

use bbpolicy::{
    CommandedTwist, PolicyConfig, PolicyConfigError, PolicyError, PolicyLoadError, PolicyRunner,
    QUAT_NORM_MIN_SQ, assemble_observation, decode_and_pack_action, frd_to_flu_vec3,
    project_gravity_flu,
};
use bbwire::{JOINT_GAIN_SCALE_MAX, JOINT_POS_MAX_RAD, JointTelemetry, MAX_JOINTS};

const SPARSE_MASK_4DOF: u16 = 0b0000_0000_0010_1101; // active joints: 0, 2, 3, 5
const ACTIVE_IDX_4DOF: [usize; 4] = [0, 2, 3, 5];

fn fixture_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("fixtures")
        .join(name)
}

fn sample_config_4dof() -> PolicyConfig {
    let mut q_default_rad = [0.0f32; MAX_JOINTS];
    let mut q_min_rad = [-1.5f32; MAX_JOINTS];
    let mut q_max_rad = [1.5f32; MAX_JOINTS];
    let mut action_scale = [0.0f32; MAX_JOINTS];
    let mut kp_scale = [0.0f32; MAX_JOINTS];
    let mut kd_scale = [0.0f32; MAX_JOINTS];

    // Joint 0: tight upper limit so tick 2 saturates finitely.
    q_default_rad[0] = 0.25;
    q_min_rad[0] = -0.5;
    q_max_rad[0] = 0.6;
    action_scale[0] = 0.5;
    kp_scale[0] = 1.0;
    kd_scale[0] = 0.5;

    // Joint 2
    q_default_rad[2] = -0.5;
    q_min_rad[2] = -1.25;
    q_max_rad[2] = 0.5;
    action_scale[2] = 0.75;
    kp_scale[2] = 1.25;
    kd_scale[2] = 0.75;

    // Joint 3: tight upper limit so finite saturation triggers cleanly.
    q_default_rad[3] = 0.5;
    q_min_rad[3] = -0.25;
    q_max_rad[3] = 0.625;
    action_scale[3] = 0.5;
    kp_scale[3] = 0.8;
    kd_scale[3] = 1.2;

    // Joint 5
    q_default_rad[5] = -0.125;
    q_min_rad[5] = -1.0;
    q_max_rad[5] = 1.0;
    action_scale[5] = 0.25;
    kp_scale[5] = 1.5;
    kd_scale[5] = 1.0;

    // Put non-zero values on inactive joint 1 to prove inactive slots are strictly zeroed in output.
    q_default_rad[1] = 0.9;
    action_scale[1] = 0.9;
    kp_scale[1] = 1.75;
    kd_scale[1] = 1.75;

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

fn sample_joint_telemetry(
    uptime_us: u64,
    active_mask: u16,
    pos_active: [f32; 4],
    vel_active: [f32; 4],
) -> JointTelemetry {
    let mut pos = [0.0f32; MAX_JOINTS];
    let mut vel = [0.0f32; MAX_JOINTS];
    let trq = [0.0f32; MAX_JOINTS];
    let kp = [1.0f32; MAX_JOINTS];
    let kd = [1.0f32; MAX_JOINTS];

    // Fill inactive joints with distinct non-zero values so any accidental read is caught.
    pos[1] = 1.75;
    vel[1] = -9.5;
    pos[4] = -2.25;
    vel[4] = 8.25;

    for (k, &idx) in ACTIVE_IDX_4DOF.iter().enumerate() {
        pos[idx] = pos_active[k];
        vel[idx] = vel_active[k];
    }

    let mut fault = [0u8; MAX_JOINTS];
    // Fault on an inactive joint must NOT fail closed.
    fault[1] = 0xAA;

    JointTelemetry::from_physical(
        uptime_us,
        active_mask,
        &pos,
        &vel,
        &trq,
        &kp,
        &kd,
        [20_400, 20_300],
        [32; MAX_JOINTS],
        fault,
    )
    .expect("valid sample JointTelemetry")
}

/// Independent pure-Rust `f64` reference forward pass matching the exact weights of `mlp_4dof.onnx`.
fn reference_mlp_4dof(obs: &[f32]) -> [f32; 4] {
    assert_eq!(obs.len(), 21);
    let b1 = [-0.125f64, 0.0625, -0.0625, 0.125, 0.0, -0.1875];
    let b2 = [0.125f64, -0.25, 0.5, -0.125];

    let mut h = [0.0f64; 6];
    for hi in 0..6 {
        let mut acc = b1[hi];
        for (j, &x) in obs.iter().enumerate() {
            let w = ((((hi * 7 + j * 5) % 9) as i32) - 4) as f64 / 16.0;
            acc += w * f64::from(x);
        }
        h[hi] = acc.tanh();
    }

    let mut out = [0.0f32; 4];
    for a in 0..4 {
        let mut acc = b2[a];
        for (hi, &hv) in h.iter().enumerate() {
            let w = ((((a * 5 + hi * 3) % 7) as i32) - 3) as f64 / 4.0;
            acc += w * hv;
        }
        out[a] = acc as f32;
    }
    out
}

/// Independent ZYX (yaw, pitch, roll) FRD->NED quaternion `[w, x, y, z]`.
fn quat_from_zyx_frd(roll: f64, pitch: f64, yaw: f64) -> [f32; 4] {
    let (sr, cr) = (roll * 0.5).sin_cos();
    let (sp, cp) = (pitch * 0.5).sin_cos();
    let (sy, cy) = (yaw * 0.5).sin_cos();
    [
        (cr * cp * cy + sr * sp * sy) as f32,
        (sr * cp * cy - cr * sp * sy) as f32,
        (cr * sp * cy + sr * cp * sy) as f32,
        (cr * cp * sy - sr * sp * cy) as f32,
    ]
}

// spec: policy-runner / Deterministic `bbpolicy` MJX-facing FLU observation assembly and `tract-onnx` inference
#[test]
fn gravity_projection_and_frd_to_flu_match_analytic_oracle() {
    // Level pose: FRD down [0, 0, +1] -> FLU [0, 0, -1].
    let g_level = project_gravity_flu([1.0, 0.0, 0.0, 0.0]).unwrap();
    assert!((g_level[0]).abs() <= 1e-6);
    assert!((g_level[1]).abs() <= 1e-6);
    assert!((g_level[2] - (-1.0)).abs() <= 1e-6);

    // Pure +90 deg yaw is gravity-invariant.
    let q_yaw = quat_from_zyx_frd(0.0, 0.0, std::f64::consts::FRAC_PI_2);
    let g_yaw = project_gravity_flu(q_yaw).unwrap();
    assert!((g_yaw[0]).abs() <= 1e-6);
    assert!((g_yaw[1]).abs() <= 1e-6);
    assert!((g_yaw[2] - (-1.0)).abs() <= 1e-6);

    // Pure +30 deg FRD pitch (nose up): FRD gravity = [-sin(30), 0, cos(30)], FLU = [-0.5, 0, -sqrt(3)/2].
    let angle = 30.0_f64.to_radians();
    let q_pitch = quat_from_zyx_frd(0.0, angle, 0.0);
    let g_pitch = project_gravity_flu(q_pitch).unwrap();
    assert!((g_pitch[0] - (-0.5)).abs() <= 1e-6);
    assert!(g_pitch[1].abs() <= 1e-6);
    assert!((g_pitch[2] - (-(3.0_f32.sqrt()) / 2.0)).abs() <= 1e-6);

    // Pure +30 deg FRD roll (right wing down): FRD gravity = [0, +sin(30), cos(30)], FLU = [0, -0.5, -sqrt(3)/2].
    let q_roll = quat_from_zyx_frd(angle, 0.0, 0.0);
    let g_roll = project_gravity_flu(q_roll).unwrap();
    assert!(g_roll[0].abs() <= 1e-6);
    assert!((g_roll[1] - (-0.5)).abs() <= 1e-6);
    assert!((g_roll[2] - (-(3.0_f32.sqrt()) / 2.0)).abs() <= 1e-6);

    // Unnormalized composite quaternion with all 4 components non-zero yields identical projection.
    let q_comp = quat_from_zyx_frd(
        20.0_f64.to_radians(),
        (-15.0_f64).to_radians(),
        35.0_f64.to_radians(),
    );
    assert!(q_comp.iter().all(|c| c.abs() > 0.05));
    let g_comp = project_gravity_flu(q_comp).unwrap();
    let q_scaled = [
        q_comp[0] * 3.5,
        q_comp[1] * 3.5,
        q_comp[2] * 3.5,
        q_comp[3] * 3.5,
    ];
    let g_scaled = project_gravity_flu(q_scaled).unwrap();
    for i in 0..3 {
        assert!((g_scaled[i] - g_comp[i]).abs() <= 1e-6);
    }

    // Exact minimum valid norm squared (1/1024)^2 = QUAT_NORM_MIN_SQ succeeds.
    let exact_min = 1.0_f32 / 1024.0;
    let g_min = project_gravity_flu([exact_min, 0.0, 0.0, 0.0]).unwrap();
    assert!((g_min[2] - (-1.0)).abs() <= 1e-6);

    // Single (+x, -y, -z) FRD->FLU sign conversion.
    assert_eq!(frd_to_flu_vec3([1.25, -2.5, 3.75]), [1.25, 2.5, -3.75]);
    assert_eq!(frd_to_flu_vec3([0.0, 0.0, 0.0]), [0.0, 0.0, 0.0]);
}

// spec: policy-runner / Deterministic `bbpolicy` MJX-facing FLU observation assembly and `tract-onnx` inference
#[test]
fn golden_onnx_forward_pass_matches_independent_oracle_across_poses_twist_and_saturation() {
    let cfg = sample_config_4dof();
    let mut runner = PolicyRunner::from_onnx_path(fixture_path("mlp_4dof.onnx"), cfg.clone())
        .expect("load mlp_4dof.onnx");

    // Tick 1: level pose, signed FRD gyro & signed FRD twist, zero prev_action.
    let jt1 = sample_joint_telemetry(
        100_000,
        SPARSE_MASK_4DOF | (1 << 1), // superset mask including an inactive joint
        [0.35, -0.40, 0.45, -0.05],
        [0.5, -0.75, 1.25, -0.25],
    );
    let gyro1 = [0.25, -0.5, 0.75];
    let twist1 = CommandedTwist {
        vx_m_s: 0.5,
        vy_m_s: -0.25,
        yaw_rate_rad_s: 0.375,
    };
    let out1 = runner
        .step([1.0, 0.0, 0.0, 0.0], gyro1, twist1, &jt1)
        .expect("tick 1 succeeds");

    // Independent oracle for Tick 1 observation:
    let q1_wire = jt1.pos_rad();
    let dq1_wire = jt1.vel_rad_s();
    let mut expected_obs1 = vec![
        0.0, 0.0, -1.0, // level gravity FLU
        0.25, 0.5, -0.75, // gyro FLU (+x, -y, -z)
        0.5, 0.25, -0.375, // twist FLU (+x, -y, -z)
    ];
    for &idx in &ACTIVE_IDX_4DOF {
        expected_obs1.push(q1_wire[idx] - cfg.q_default_rad[idx]);
    }
    for &idx in &ACTIVE_IDX_4DOF {
        expected_obs1.push(dq1_wire[idx]);
    }
    expected_obs1.extend_from_slice(&[0.0, 0.0, 0.0, 0.0]);

    assert_eq!(out1.observation.flat.len(), expected_obs1.len());
    for (a, b) in out1.observation.flat.iter().zip(&expected_obs1) {
        assert!((a - b).abs() <= 1e-5, "tick1 obs mismatch: {a} vs {b}");
    }

    let expected_raw1 = reference_mlp_4dof(&expected_obs1);
    for k in 0..4 {
        assert!(
            (out1.raw_action[k] - expected_raw1[k]).abs() <= 1e-5,
            "tick1 raw action[{k}] mismatch: {} vs {}",
            out1.raw_action[k],
            expected_raw1[k]
        );
        let expected_clamped = expected_raw1[k].clamp(-cfg.action_clip, cfg.action_clip);
        assert!((out1.clamped_action[k] - expected_clamped).abs() <= 1e-5);
        assert!((runner.prev_action()[k] - expected_clamped).abs() <= 1e-5);
    }

    // Verify wire targets: active joints match oracle within 1 quantization LSB; inactive strictly zero.
    let wire_pos1 = out1.targets.pos_rad();
    let wire_vel1 = out1.targets.vel_rad_s();
    let wire_trq1 = out1.targets.trq_nm();
    let wire_kp1 = out1.targets.kp_scale_f32();
    let wire_kd1 = out1.targets.kd_scale_f32();
    assert_eq!(out1.targets.active_mask, SPARSE_MASK_4DOF);
    assert_eq!(wire_vel1, [0.0; MAX_JOINTS]);
    assert_eq!(wire_trq1, [0.0; MAX_JOINTS]);
    for i in 0..MAX_JOINTS {
        if !cfg.is_joint_active(i) {
            assert_eq!(out1.q_target_rad[i], 0.0);
            assert_eq!(wire_pos1[i], 0.0);
            assert_eq!(wire_kp1[i], 0.0);
            assert_eq!(wire_kd1[i], 0.0);
        } else {
            let k = ACTIVE_IDX_4DOF.iter().position(|&idx| idx == i).unwrap();
            let unclamped = cfg.q_default_rad[i] + cfg.action_scale[i] * out1.clamped_action[k];
            let expected_target = unclamped.clamp(cfg.q_min_rad[i], cfg.q_max_rad[i]);
            assert!((out1.q_target_rad[i] - expected_target).abs() <= 1e-5);
            assert!((wire_pos1[i] - expected_target).abs() <= 2.5e-4);
            assert!((wire_kp1[i] - cfg.kp_scale[i]).abs() <= 0.01);
            assert!((wire_kd1[i] - cfg.kd_scale[i]).abs() <= 0.01);
        }
    }

    // Tick 2: composite tilted pose (roll +20 deg, pitch -15 deg, yaw +40 deg), signed opposite twist,
    // verifying prev_action feedback and finite joint-limit saturation on joint 3.
    let roll = 20.0_f64.to_radians();
    let pitch = (-15.0_f64).to_radians();
    let yaw = 40.0_f64.to_radians();
    let q2 = quat_from_zyx_frd(roll, pitch, yaw);
    let gyro2 = [-0.4, 0.3, -0.2];
    let twist2 = CommandedTwist {
        vx_m_s: -0.3,
        vy_m_s: 0.4,
        yaw_rate_rad_s: -0.6,
    };
    let jt2 = sample_joint_telemetry(
        120_000,
        SPARSE_MASK_4DOF,
        [0.5, -0.2, 0.6, 0.1],
        [-1.0, 2.0, -0.5, 0.75],
    );
    let out2 = runner
        .step(q2, gyro2, twist2, &jt2)
        .expect("tick 2 succeeds");

    // Independent analytic gravity in FLU for ZYX (roll, pitch):
    // FRD down projected into body = [-sin(pitch), cos(pitch)*sin(roll), cos(pitch)*cos(roll)]
    // FLU = (+x, -y, -z)
    let expected_g2 = [
        (-pitch.sin()) as f32,
        (-(pitch.cos() * roll.sin())) as f32,
        (-(pitch.cos() * roll.cos())) as f32,
    ];
    for i in 0..3 {
        assert!(
            (out2.observation.gravity_flu[i] - expected_g2[i]).abs() <= 1e-5,
            "tick2 gravity[{i}] mismatch"
        );
    }

    // Confirm prev_action in tick 2 equals tick 1's clamped_action.
    assert_eq!(out2.observation.prev_action, out1.clamped_action);
    let expected_raw2 = reference_mlp_4dof(&out2.observation.flat);
    for k in 0..4 {
        assert!(
            (out2.raw_action[k] - expected_raw2[k]).abs() <= 1e-5,
            "tick2 raw action[{k}] mismatch"
        );
    }

    // Confirm finite saturation hit joint 3's upper limit (q_default=0.5, q_max=0.625, action>0.25).
    let raw_j3 = out2.clamped_action[2];
    assert!(
        cfg.q_default_rad[3] + cfg.action_scale[3] * raw_j3 > cfg.q_max_rad[3],
        "expected joint 3 to saturate upper limit"
    );
    assert_eq!(out2.q_target_rad[3], cfg.q_max_rad[3]);
}

// spec: policy-runner / Deterministic `bbpolicy` MJX-facing FLU observation assembly and `tract-onnx` inference
#[test]
fn finite_saturation_and_finite_overflow_are_handled_separately() {
    let mut cfg = sample_config_4dof();
    cfg.action_clip = 2.0;
    cfg.action_scale[0] = 2.0; // finite saturation: 0.25 + 2.0 * 2.0 = 4.25 -> clamps to q_max = 0.6

    let sat =
        decode_and_pack_action(&cfg, &[2.5, 0.0, 0.0, 0.0]).expect("finite saturation passes");
    assert_eq!(sat.clamped_action[0], 2.0);
    assert_eq!(sat.q_target_rad[0], cfg.q_max_rad[0]);

    // Finite overflow: finite action_scale * finite clamped_action overflows f32 to +Inf -> fail closed!
    cfg.action_clip = 4.0;
    cfg.action_scale[0] = f32::MAX / 2.0;
    cfg.validate()
        .expect("large finite action_scale is valid config");
    let err = decode_and_pack_action(&cfg, &[3.0, 0.0, 0.0, 0.0]).unwrap_err();
    assert_eq!(err, PolicyError::NonFiniteScaledTarget { joint_index: 0 });

    // Also prove PolicyRunner::step resets prev_action when scaled target overflows via ONNX model!
    // Action channel 3 (joint 5) outputs -1.2139..., so action_scale[5] = f32::MAX overflows to -Inf.
    let mut overflow_cfg = sample_config_4dof();
    overflow_cfg.action_clip = 10.0;
    overflow_cfg.action_scale[5] = f32::MAX;
    let mut overflow_runner =
        PolicyRunner::from_onnx_path(fixture_path("mlp_4dof.onnx"), overflow_cfg).unwrap();
    let jt = sample_joint_telemetry(100_000, SPARSE_MASK_4DOF, [0.5, -0.5, 0.5, -0.5], [1.0; 4]);
    let fail = overflow_runner
        .step(
            [1.0, 0.0, 0.0, 0.0],
            [0.5, -0.5, 0.5],
            CommandedTwist {
                vx_m_s: 1.0,
                vy_m_s: -1.0,
                yaw_rate_rad_s: 1.0,
            },
            &jt,
        )
        .unwrap_err();
    assert!(matches!(
        fail.error,
        PolicyError::NonFiniteScaledTarget { .. }
    ));
    assert_eq!(overflow_runner.prev_action(), &[0.0; 4]);

    // Non-finite raw output rejected BEFORE clipping.
    let err_nan = decode_and_pack_action(&cfg, &[f32::NAN, 0.0, 0.0, 0.0]).unwrap_err();
    assert_eq!(err_nan, PolicyError::NonFiniteModelOutput);
    let err_inf = decode_and_pack_action(&cfg, &[f32::INFINITY, 0.0, 0.0, 0.0]).unwrap_err();
    assert_eq!(err_inf, PolicyError::NonFiniteModelOutput);
}

// spec: policy-runner / Deterministic `bbpolicy` MJX-facing FLU observation assembly and `tract-onnx` inference
#[test]
fn fail_closed_on_invalid_inputs_nan_model_output_and_resets_prev_action() {
    let cfg = sample_config_4dof();
    let jt = sample_joint_telemetry(100_000, SPARSE_MASK_4DOF, [0.1, -0.2, 0.3, -0.1], [0.0; 4]);

    // Degenerate / non-finite quaternion
    assert_eq!(
        project_gravity_flu([0.0, 0.0, 0.0, 0.0]),
        Err(PolicyError::DegenerateQuaternion)
    );
    let just_below = (QUAT_NORM_MIN_SQ * 0.5).sqrt() as f32;
    assert_eq!(
        project_gravity_flu([just_below, 0.0, 0.0, 0.0]),
        Err(PolicyError::DegenerateQuaternion)
    );
    assert_eq!(
        project_gravity_flu([f32::NAN, 0.0, 0.0, 0.0]),
        Err(PolicyError::NonFiniteAttitude)
    );
    assert_eq!(
        project_gravity_flu([1.0, f32::INFINITY, 0.0, 0.0]),
        Err(PolicyError::NonFiniteAttitude)
    );

    // Non-finite body rates, twist, prev_action, missing active bits, active joint fault
    assert_eq!(
        assemble_observation(
            &cfg,
            [1.0, 0.0, 0.0, 0.0],
            [f32::NAN, 0.0, 0.0],
            CommandedTwist::ZERO,
            &jt,
            &[0.0; 4]
        ),
        Err(PolicyError::NonFiniteBodyRates)
    );
    assert_eq!(
        assemble_observation(
            &cfg,
            [1.0, 0.0, 0.0, 0.0],
            [0.0; 3],
            CommandedTwist {
                vx_m_s: 0.0,
                vy_m_s: f32::NEG_INFINITY,
                yaw_rate_rad_s: 0.0
            },
            &jt,
            &[0.0; 4]
        ),
        Err(PolicyError::NonFiniteTwist)
    );
    assert_eq!(
        assemble_observation(
            &cfg,
            [1.0, 0.0, 0.0, 0.0],
            [0.0; 3],
            CommandedTwist::ZERO,
            &jt,
            &[0.0, f32::NAN, 0.0, 0.0]
        ),
        Err(PolicyError::NonFinitePreviousAction)
    );
    assert_eq!(
        assemble_observation(
            &cfg,
            [1.0, 0.0, 0.0, 0.0],
            [0.0; 3],
            CommandedTwist::ZERO,
            &jt,
            &[0.0; 3]
        ),
        Err(PolicyError::PreviousActionLengthMismatch {
            expected: 4,
            actual: 3
        })
    );

    let mut jt_missing = jt;
    jt_missing.active_mask = SPARSE_MASK_4DOF & !(1 << 3);
    assert_eq!(
        assemble_observation(
            &cfg,
            [1.0, 0.0, 0.0, 0.0],
            [0.0; 3],
            CommandedTwist::ZERO,
            &jt_missing,
            &[0.0; 4]
        ),
        Err(PolicyError::MissingActiveJoints {
            expected: SPARSE_MASK_4DOF,
            actual: jt_missing.active_mask
        })
    );

    let mut jt_fault = jt;
    jt_fault.fault[3] = 0x07;
    assert_eq!(
        assemble_observation(
            &cfg,
            [1.0, 0.0, 0.0, 0.0],
            [0.0; 3],
            CommandedTwist::ZERO,
            &jt_fault,
            &[0.0; 4]
        ),
        Err(PolicyError::ActiveJointFault {
            joint_index: 3,
            fault_code: 0x07
        })
    );

    let mut unvalidated_nan = cfg.clone();
    unvalidated_nan.q_default_rad[0] = f32::NAN;
    assert_eq!(
        assemble_observation(
            &unvalidated_nan,
            [1.0, 0.0, 0.0, 0.0],
            [0.0; 3],
            CommandedTwist::ZERO,
            &jt,
            &[0.0; 4]
        ),
        Err(PolicyError::NonFiniteJointFeedback { joint_index: 0 })
    );

    // PolicyRunner resets prev_action on input failure after a healthy step.
    let mut runner =
        PolicyRunner::from_onnx_path(fixture_path("mlp_4dof.onnx"), cfg.clone()).unwrap();
    runner
        .step(
            [1.0, 0.0, 0.0, 0.0],
            [0.1, -0.2, 0.3],
            CommandedTwist::ZERO,
            &jt,
        )
        .expect("healthy step");
    assert!(runner.prev_action().iter().any(|&v| v != 0.0));
    let fail = runner
        .step(
            [1.0, 0.0, 0.0, 0.0],
            [f32::NAN, 0.0, 0.0],
            CommandedTwist::ZERO,
            &jt,
        )
        .unwrap_err();
    assert_eq!(fail.error, PolicyError::NonFiniteBodyRates);
    assert_eq!(runner.prev_action(), &[0.0; 4]);

    // ONNX model emitting NaN fails closed, retains diagnostics, and leaves prev_action zeroed.
    let mut nan_runner =
        PolicyRunner::from_onnx_path(fixture_path("nan_out_4dof.onnx"), cfg).unwrap();
    let nan_fail = nan_runner
        .step([1.0, 0.0, 0.0, 0.0], [0.0; 3], CommandedTwist::ZERO, &jt)
        .unwrap_err();
    assert_eq!(nan_fail.error, PolicyError::NonFiniteModelOutput);
    assert!(nan_fail.observation.is_some());
    assert!(nan_fail.raw_action.as_ref().unwrap()[2].is_nan());
    assert_eq!(nan_runner.prev_action(), &[0.0; 4]);
}

// spec: policy-runner / Deterministic `bbpolicy` MJX-facing FLU observation assembly and `tract-onnx` inference
#[test]
fn config_and_model_load_validation_rejects_bad_configs_and_shapes() {
    let valid = sample_config_4dof();
    valid.validate().unwrap();

    // JSON round-trip
    let json = serde_json::to_string(&valid).unwrap();
    assert_eq!(PolicyConfig::from_json_str(&json).unwrap(), valid);

    let mut bad = valid.clone();
    bad.active_mask = 0;
    assert_eq!(bad.validate(), Err(PolicyConfigError::EmptyActiveMask));

    let mut bad = valid.clone();
    bad.action_clip = 0.0;
    assert_eq!(bad.validate(), Err(PolicyConfigError::InvalidActionClip));

    let mut bad = valid.clone();
    bad.action_clip = f32::NAN;
    assert_eq!(bad.validate(), Err(PolicyConfigError::InvalidActionClip));

    // Exact wire-range endpoints and zero action_scale are valid.
    let mut exact_bounds = valid.clone();
    exact_bounds.q_min_rad[0] = -JOINT_POS_MAX_RAD;
    exact_bounds.q_max_rad[0] = JOINT_POS_MAX_RAD;
    exact_bounds.action_scale[3] = 0.0;
    exact_bounds.validate().unwrap();

    let mut bad = valid.clone();
    bad.q_min_rad[0] = -JOINT_POS_MAX_RAD - 0.01;
    assert_eq!(
        bad.validate(),
        Err(PolicyConfigError::JointLimitOutOfWireRange { index: 0 })
    );

    let mut bad = valid.clone();
    bad.q_max_rad[0] = JOINT_POS_MAX_RAD + 0.01;
    assert_eq!(
        bad.validate(),
        Err(PolicyConfigError::JointLimitOutOfWireRange { index: 0 })
    );

    let mut bad = valid.clone();
    bad.q_default_rad[2] = bad.q_max_rad[2] + 0.1;
    assert_eq!(
        bad.validate(),
        Err(PolicyConfigError::InvalidJointLimitOrder { index: 2 })
    );

    let mut bad = valid.clone();
    bad.action_scale[3] = -0.01;
    assert_eq!(
        bad.validate(),
        Err(PolicyConfigError::NegativeActionScale { index: 3 })
    );

    let mut bad = valid.clone();
    bad.kp_scale[5] = JOINT_GAIN_SCALE_MAX + 0.01;
    assert_eq!(
        bad.validate(),
        Err(PolicyConfigError::GainScaleOutOfRange {
            field: "kp_scale",
            index: 5
        })
    );

    let mut bad = valid.clone();
    bad.kd_scale[5] = -0.1;
    assert_eq!(
        bad.validate(),
        Err(PolicyConfigError::GainScaleOutOfRange {
            field: "kd_scale",
            index: 5
        })
    );

    let mut bad = valid.clone();
    bad.q_default_rad[7] = f32::NAN;
    assert_eq!(
        bad.validate(),
        Err(PolicyConfigError::NonFiniteArrayField {
            field: "q_default_rad",
            index: 7
        })
    );

    // Corrupt ONNX bytes rejected cleanly
    assert!(matches!(
        PolicyRunner::from_onnx_bytes(b"not an onnx protobuf", valid.clone()),
        Err(PolicyLoadError::OnnxParse(_))
    ));

    // Wrong active joint count (3 joints vs 4-DoF model) rejected at load time
    let mut wrong_mask = valid.clone();
    wrong_mask.active_mask = 0b0000_0000_0000_1101; // 3 active joints -> obs_dim = 18 != 21
    assert!(PolicyRunner::from_onnx_path(fixture_path("mlp_4dof.onnx"), wrong_mask).is_err());

    // Declared ONNX input/output signatures MUST be checked BEFORE specialization/optimization:
    // test symbolic batch "B", wrong input width (21->22), wrong batch (1->2), wrong output width
    // (4->5), and DOUBLE (11) declared types on both input and output with the SAME valid 4-DoF config!
    #[derive(Clone, Copy)]
    enum DimSpec {
        Val(u64),
        Sym(&'static str),
    }

    fn pb_varint(mut n: u64, out: &mut Vec<u8>) {
        loop {
            let b = (n & 0x7F) as u8;
            n >>= 7;
            if n != 0 {
                out.push(b | 0x80);
            } else {
                out.push(b);
                break;
            }
        }
    }
    fn pb_field_varint(num: u64, val: u64, out: &mut Vec<u8>) {
        pb_varint(num << 3, out);
        pb_varint(val, out);
    }
    fn pb_field_bytes(num: u64, payload: &[u8], out: &mut Vec<u8>) {
        pb_varint((num << 3) | 2, out);
        pb_varint(payload.len() as u64, out);
        out.extend_from_slice(payload);
    }
    fn pb_value_info(name: &str, elem_type: u64, dims: &[DimSpec]) -> Vec<u8> {
        let mut shape = Vec::new();
        for &d in dims {
            let mut dim_msg = Vec::new();
            match d {
                DimSpec::Val(v) => pb_field_varint(1, v, &mut dim_msg),
                DimSpec::Sym(s) => pb_field_bytes(2, s.as_bytes(), &mut dim_msg),
            }
            pb_field_bytes(1, &dim_msg, &mut shape);
        }
        let mut tensor_type = Vec::new();
        pb_field_varint(1, elem_type, &mut tensor_type);
        pb_field_bytes(2, &shape, &mut tensor_type);
        let mut type_proto = Vec::new();
        pb_field_bytes(1, &tensor_type, &mut type_proto);
        let mut vi = Vec::new();
        pb_field_bytes(1, name.as_bytes(), &mut vi);
        pb_field_bytes(2, &type_proto, &mut vi);
        vi
    }
    fn pb_tensor(name: &str, dims: &[u64], vals: &[f32]) -> Vec<u8> {
        let mut t = Vec::new();
        for &d in dims {
            pb_field_varint(1, d, &mut t);
        }
        pb_field_varint(2, 1, &mut t); // FLOAT = 1
        pb_field_bytes(8, name.as_bytes(), &mut t);
        let mut raw = Vec::with_capacity(vals.len() * 4);
        for &v in vals {
            raw.extend_from_slice(&v.to_le_bytes());
        }
        pb_field_bytes(9, &raw, &mut t);
        t
    }
    fn pb_attr_int(name: &str, val: u64) -> Vec<u8> {
        let mut a = Vec::new();
        pb_field_bytes(1, name.as_bytes(), &mut a);
        pb_field_varint(3, val, &mut a);
        pb_field_varint(20, 2, &mut a); // INT = 2
        a
    }
    fn pb_node(
        op: &str,
        name: &str,
        inputs: &[&str],
        outputs: &[&str],
        attrs: &[Vec<u8>],
    ) -> Vec<u8> {
        let mut n = Vec::new();
        for &i in inputs {
            pb_field_bytes(1, i.as_bytes(), &mut n);
        }
        for &o in outputs {
            pb_field_bytes(2, o.as_bytes(), &mut n);
        }
        pb_field_bytes(3, name.as_bytes(), &mut n);
        pb_field_bytes(4, op.as_bytes(), &mut n);
        for a in attrs {
            pb_field_bytes(5, a, &mut n);
        }
        n
    }
    fn build_declared_onnx(
        in_elem: u64,
        in_dims: &[DimSpec],
        out_elem: u64,
        out_dims: &[DimSpec],
    ) -> Vec<u8> {
        // Keep internal Gemm weights valid [6, 21] -> [4, 6] so tract would otherwise accept
        // the graph if declarations were ignored or overwritten!
        let w1 = vec![0.125f32; 6 * 21];
        let b1 = vec![0.0f32; 6];
        let w2 = vec![0.25f32; 4 * 6];
        let b2 = vec![0.0f32; 4];

        let mut graph = Vec::new();
        let n1 = pb_node(
            "Gemm",
            "g1",
            &["obs", "w1", "b1"],
            &["h"],
            &[pb_attr_int("transB", 1)],
        );
        let n2 = pb_node(
            "Gemm",
            "g2",
            &["h", "w2", "b2"],
            &["act"],
            &[pb_attr_int("transB", 1)],
        );
        pb_field_bytes(1, &n1, &mut graph);
        pb_field_bytes(1, &n2, &mut graph);
        pb_field_bytes(2, b"decl_test", &mut graph);
        pb_field_bytes(5, &pb_tensor("w1", &[6, 21], &w1), &mut graph);
        pb_field_bytes(5, &pb_tensor("b1", &[6], &b1), &mut graph);
        pb_field_bytes(5, &pb_tensor("w2", &[4, 6], &w2), &mut graph);
        pb_field_bytes(5, &pb_tensor("b2", &[4], &b2), &mut graph);
        pb_field_bytes(11, &pb_value_info("obs", in_elem, in_dims), &mut graph);
        pb_field_bytes(12, &pb_value_info("act", out_elem, out_dims), &mut graph);

        let mut opset = Vec::new();
        pb_field_varint(2, 13, &mut opset);
        let mut model = Vec::new();
        pb_field_varint(1, 7, &mut model);
        pb_field_bytes(7, &graph, &mut model);
        pb_field_bytes(8, &opset, &mut model);
        model
    }

    // Control: matching static f32 [1, 21] -> [1, 4] loads cleanly.
    let good_decl = build_declared_onnx(
        1,
        &[DimSpec::Val(1), DimSpec::Val(21)],
        1,
        &[DimSpec::Val(1), DimSpec::Val(4)],
    );
    assert!(PolicyRunner::from_onnx_bytes(&good_decl, valid.clone()).is_ok());

    // Symbolic batch "B" on input or output rejected.
    let sym_in = build_declared_onnx(
        1,
        &[DimSpec::Sym("B"), DimSpec::Val(21)],
        1,
        &[DimSpec::Val(1), DimSpec::Val(4)],
    );
    assert!(matches!(
        PolicyRunner::from_onnx_bytes(&sym_in, valid.clone()),
        Err(PolicyLoadError::InputShapeMismatch { .. })
    ));
    let sym_out = build_declared_onnx(
        1,
        &[DimSpec::Val(1), DimSpec::Val(21)],
        1,
        &[DimSpec::Sym("B"), DimSpec::Val(4)],
    );
    assert!(matches!(
        PolicyRunner::from_onnx_bytes(&sym_out, valid.clone()),
        Err(PolicyLoadError::OutputShapeMismatch { .. })
    ));

    // Wrong static input width (21->22), input batch (1->2), output width (4->5), output batch (1->2).
    let in_w22 = build_declared_onnx(
        1,
        &[DimSpec::Val(1), DimSpec::Val(22)],
        1,
        &[DimSpec::Val(1), DimSpec::Val(4)],
    );
    assert!(matches!(
        PolicyRunner::from_onnx_bytes(&in_w22, valid.clone()),
        Err(PolicyLoadError::InputShapeMismatch { .. })
    ));
    let in_b2 = build_declared_onnx(
        1,
        &[DimSpec::Val(2), DimSpec::Val(21)],
        1,
        &[DimSpec::Val(1), DimSpec::Val(4)],
    );
    assert!(matches!(
        PolicyRunner::from_onnx_bytes(&in_b2, valid.clone()),
        Err(PolicyLoadError::InputShapeMismatch { .. })
    ));
    let out_w5 = build_declared_onnx(
        1,
        &[DimSpec::Val(1), DimSpec::Val(21)],
        1,
        &[DimSpec::Val(1), DimSpec::Val(5)],
    );
    assert!(matches!(
        PolicyRunner::from_onnx_bytes(&out_w5, valid.clone()),
        Err(PolicyLoadError::OutputShapeMismatch { .. })
    ));
    let out_b2 = build_declared_onnx(
        1,
        &[DimSpec::Val(1), DimSpec::Val(21)],
        1,
        &[DimSpec::Val(2), DimSpec::Val(4)],
    );
    assert!(matches!(
        PolicyRunner::from_onnx_bytes(&out_b2, valid.clone()),
        Err(PolicyLoadError::OutputShapeMismatch { .. })
    ));

    // Declared DOUBLE (11) instead of FLOAT (1) on input or output rejected.
    let in_f64 = build_declared_onnx(
        11,
        &[DimSpec::Val(1), DimSpec::Val(21)],
        1,
        &[DimSpec::Val(1), DimSpec::Val(4)],
    );
    assert!(matches!(
        PolicyRunner::from_onnx_bytes(&in_f64, valid.clone()),
        Err(PolicyLoadError::InputDatumTypeMismatch { .. })
    ));
    let out_f64 = build_declared_onnx(
        1,
        &[DimSpec::Val(1), DimSpec::Val(21)],
        11,
        &[DimSpec::Val(1), DimSpec::Val(4)],
    );
    assert!(matches!(
        PolicyRunner::from_onnx_bytes(&out_f64, valid),
        Err(PolicyLoadError::OutputDatumTypeMismatch { .. })
    ));
}
