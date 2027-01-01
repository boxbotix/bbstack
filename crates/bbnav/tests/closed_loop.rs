// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Closed SITL loop (#47): `CompanionTrunkCore` bytes -> `McuTrunkEndpoint` -> `CommandMux`
//! -> `mix_safe_envelope` -> `SitlVehicle`, and the MCU's bytes back into `CompanionTrunkCore`.

use bbcore::COMPANION_TIMEOUT_US;
use bbcrsf::{
    CRSF_MAX_PACKET_LEN, CRSF_TICKS_MID, CRSF_TICKS_MIN, LinkStatistics, encode_link_statistics,
};
use bbnav::CompanionTrunkCore;
use bbsim::{SitlConfig, VirtualReflexNode, crsf_rc_frame};
use bbwire::{
    CompanionFrame, CompanionFrameDecoder, CompanionMode, ControlAuthority, DEFAULT_MAX_RTT_US,
    DEFAULT_MAX_SLEW_US, MAX_COBS_BODY_LEN, MAX_WIRE_FRAME_LEN, VehicleDomain,
};

/// MCU clock minus companion clock.
const MCU_OFFSET_US: u64 = 250_000;
/// MCU -> companion wire delay.
const RETURN_DELAY_US: u64 = 100;

const NORTH_1_M_S: CompanionMode = CompanionMode::TeleopVelocity {
    vx_m_s: 1.0,
    vy_m_s: 0.0,
    vz_m_s: 0.0,
    yaw_rate_rad_s: 0.0,
};

fn rc_burst(arm_high: bool) -> Vec<u8> {
    let mut buf = [0u8; CRSF_MAX_PACKET_LEN];
    let stats = LinkStatistics {
        uplink_rssi_ant1: 45,
        uplink_rssi_ant2: 47,
        uplink_link_quality: 99,
        uplink_snr_db: 9,
        active_antenna: 0,
        rf_mode: 2,
        uplink_tx_power: 3,
        downlink_rssi: 50,
        downlink_link_quality: 98,
        downlink_snr_db: 8,
    };
    let mut bytes = encode_link_statistics(&stats, &mut buf).unwrap().to_vec();
    bytes.extend_from_slice(crsf_rc_frame(
        CRSF_TICKS_MID,
        CRSF_TICKS_MID,
        CRSF_TICKS_MIN,
        CRSF_TICKS_MID,
        arm_high,
        false,
        &mut buf,
    ));
    bytes
}

fn ground_speed(node: &VirtualReflexNode) -> f64 {
    let v = node.physics().unwrap().state().vel_ned_m_s;
    f64::from(v[0]).hypot(f64::from(v[1]))
}

// spec: sitl-physics / Firmware-faithful simulated MCU and closed companion-to-vehicle loop
#[test]
fn companion_teleop_moves_the_simulated_rover_and_a_command_blackout_brakes_it() {
    let mut node = VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default());
    let mut core = CompanionTrunkCore::new(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
    );
    let mut own_cmds = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let mut mcu_tx = Vec::new();

    let mut saw_neutral_cmd_ms: Option<u64> = None;
    let mut first_cmd_ms: Option<u64> = None;
    let mut last_cmd_producer_mcu_us: Option<u64> = None;
    let mut start_pos: Option<[f64; 2]> = None;
    let mut end_pos: Option<[f64; 2]> = None;
    let mut saw_teleop_telemetry = false;
    let mut failsafe_age_us: Option<u64> = None;
    let mut failsafe_ms: Option<u64> = None;
    let mut saw_failsafe_telemetry = false;
    let mut stopped_within_ms: Option<u64> = None;

    for ms in 1..=8_000u64 {
        let now_c = 1_000_000 + ms * 1_000;
        let now_m = now_c + MCU_OFFSET_US;
        let streaming = first_cmd_ms.is_none_or(|first| ms < first + 2_000);

        // Companion -> MCU, delivered within this tick.
        if ms == 1 {
            let hello = core.encode_hello(now_c, &mut wire_buf).unwrap();
            node.feed_companion_bytes(now_m, hello);
            core.note_hello_sent(now_c);
        }
        if ms.is_multiple_of(25) {
            let ping = core.encode_ping(now_c, &mut wire_buf).unwrap();
            node.feed_companion_bytes(now_m, ping);
            core.note_ping_sent();
        }
        if streaming && ms.is_multiple_of(20) {
            // Send neutral teleop until the RC switch arms the rover under companion authority (#85),
            // then stream 1 m/s north for 2 s before the blackout.
            let mode = if node.mux().is_armed() {
                NORTH_1_M_S
            } else {
                CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                }
            };
            if let Some(cmd_bytes) = core.encode_command(now_c, mode, &mut wire_buf).unwrap() {
                for &b in cmd_bytes {
                    if let Some(Ok(CompanionFrame::Command(cmd))) = own_cmds.push_byte(b) {
                        last_cmd_producer_mcu_us = Some(cmd.producer_mcu_us);
                    }
                }
                node.feed_companion_bytes(now_m, cmd_bytes);
                core.note_command_sent(now_c);
                saw_neutral_cmd_ms.get_or_insert(ms);
                if node.mux().is_armed() {
                    first_cmd_ms.get_or_insert(ms);
                }
            }
        }

        // 50 Hz safety pilot, override off. The arm switch goes up on a burst after the first
        // neutral command: the tick's RC is applied before its command, and arming needs a fresh one.
        if ms.is_multiple_of(20) {
            let arm_high = saw_neutral_cmd_ms.is_some_and(|first| ms > first);
            node.feed_rc_bytes(now_m, &rc_burst(arm_high));
        }

        let (out, _) = node.step_1khz(now_m);
        let pos = node.physics().unwrap().state().pos_ned_m;
        let pos = [f64::from(pos[0]), f64::from(pos[1])];

        if first_cmd_ms == Some(ms) {
            start_pos = Some(pos);
        }
        if first_cmd_ms.is_some_and(|first| ms == first + 2_000) {
            end_pos = Some(pos);
        }
        if !streaming && failsafe_age_us.is_none() {
            let age_us = now_m - last_cmd_producer_mcu_us.unwrap();
            if out.authority() == ControlAuthority::McuFailsafe {
                failsafe_age_us = Some(age_us);
                failsafe_ms = Some(ms);
            } else {
                assert!(age_us <= 200_000, "no failsafe at command age {age_us} us");
            }
        }
        if let Some(fs) = failsafe_ms
            && stopped_within_ms.is_none()
            && ground_speed(&node) < 0.05
        {
            stopped_within_ms = Some(ms - fs);
        }

        // MCU -> companion.
        mcu_tx.clear();
        node.poll_companion_tx(now_m, &mut mcu_tx);
        if let Some(t) = core.ingest_rx_bytes(now_c + RETURN_DELAY_US, &mcu_tx) {
            if streaming && first_cmd_ms.is_some_and(|first| ms > first + 100) {
                assert_eq!(t.active_authority, ControlAuthority::CompanionTeleop);
                saw_teleop_telemetry = true;
            }
            if failsafe_ms.is_some() && t.active_authority == ControlAuthority::McuFailsafe {
                saw_failsafe_telemetry = true;
            }
        }
    }

    assert!(core.snapshot(1_000_000 + 8_000_000).clock_locked);
    assert!(saw_teleop_telemetry);

    let (start, end) = (start_pos.unwrap(), end_pos.unwrap());
    let north_m = end[0] - start[0];
    let east_m = (end[1] - start[1]).abs();
    assert!(north_m > 0.5, "north travel {north_m} m in 2 s at 1 m/s");
    assert!(east_m < 0.1, "east drift {east_m} m");

    let age_us = failsafe_age_us.expect("failsafe after commands stop");
    assert!(
        age_us > 200_000 && age_us <= 201_000,
        "failsafe at command age {age_us} us"
    );
    assert!(saw_failsafe_telemetry);
    let stop_ms = stopped_within_ms.expect("rover stops after failsafe");
    assert!(stop_ms <= 3_000, "rover took {stop_ms} ms to stop");
}

fn rc_burst_sticks(
    roll: u16,
    pitch: u16,
    throttle: u16,
    yaw: u16,
    arm_high: bool,
    override_high: bool,
) -> Vec<u8> {
    let mut buf = [0u8; CRSF_MAX_PACKET_LEN];
    let stats = LinkStatistics {
        uplink_rssi_ant1: 45,
        uplink_rssi_ant2: 47,
        uplink_link_quality: 99,
        uplink_snr_db: 9,
        active_antenna: 0,
        rf_mode: 2,
        uplink_tx_power: 3,
        downlink_rssi: 50,
        downlink_link_quality: 98,
        downlink_snr_db: 8,
    };
    let mut bytes = encode_link_statistics(&stats, &mut buf).unwrap().to_vec();
    bytes.extend_from_slice(crsf_rc_frame(
        roll,
        pitch,
        throttle,
        yaw,
        arm_high,
        override_high,
        &mut buf,
    ));
    bytes
}

fn mix_node(node: &VirtualReflexNode, env: &bbcore::SafeEnvelope) -> bbcore::DomainMixOutput {
    let fb = node
        .physics()
        .map_or_else(bbcore::BodyFeedback::level_at_rest, |sim| {
            let s = sim.state();
            bbcore::BodyFeedback {
                quat_wxyz: s.quat_wxyz,
                body_rates_rad_s: s.body_rates_rad_s,
                vel_ned_m_s: s.vel_ned_m_s,
            }
        });
    bbcore::mix_safe_envelope(node.domain(), env, fb)
}

fn exchange_hello_and_pong(
    core: &mut CompanionTrunkCore,
    node: &mut VirtualReflexNode,
    t_comp_us: u64,
    t_mcu_us: u64,
) {
    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let mut mcu_tx = Vec::new();

    if core.is_hello_due(t_comp_us) {
        let hello = core.encode_hello(t_comp_us, &mut wire_buf).unwrap();
        node.feed_companion_bytes(t_mcu_us, hello);
        core.note_hello_sent(t_comp_us);
    }
    node.poll_companion_tx(t_mcu_us + 20, &mut mcu_tx);
    let _ = core.ingest_rx_bytes(t_comp_us + 50, &mcu_tx);
    mcu_tx.clear();

    let ping = core.encode_ping(t_comp_us + 100, &mut wire_buf).unwrap();
    node.feed_companion_bytes(t_mcu_us + 150, ping);
    core.note_ping_sent();
    node.poll_companion_tx(t_mcu_us + 170, &mut mcu_tx);
    let _ = core.ingest_rx_bytes(t_comp_us + 200, &mcu_tx);
}

fn send_companion_cmd(
    core: &mut CompanionTrunkCore,
    node: &mut VirtualReflexNode,
    t_comp_us: u64,
    t_mcu_us: u64,
    mode: CompanionMode,
) {
    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let bytes = core
        .encode_command(t_comp_us, mode, &mut wire_buf)
        .unwrap()
        .expect("companion must be locked to send command");
    node.feed_companion_bytes(t_mcu_us, bytes);
    core.note_command_sent(t_comp_us);
}

fn dwell_stationary_510ms(node: &mut VirtualReflexNode) {
    for ms in 1..=510u64 {
        let _ = node.step_1khz(ms * 1_000);
    }
    assert!(node.is_stationary(510_000));
}

// spec: crsf-mux / Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
// spec: wire-link / Intent-preserving companion one-shot ArmRequest encoding and restart recovery
#[test]
fn closed_loop_network_arm_override_expiry_and_lock_epoch_regressions() {
    use bbcore::{DomainMixOutput, NetworkArmReject, RcPolicy};
    use bbwire::{ArmRequestFrame, decode_companion_frame, encode_companion_frame};

    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

    // 1. Finding 1: Raw-byte CompanionTrunkCore -> physics-backed VirtualReflexNode across all
    //    three rigid domains with active RC override sticks (no independent low->high RC arm
    //    cycle) MUST refuse network arming and emit nine literal zeros on both the request tick
    //    and the next tick with the same held sticks, while preserving no-RC control, independent
    //    RC arming, and already-armed P1 takeover.
    let override_cases = [
        (
            VehicleDomain::Quadcopter,
            (1811u16, CRSF_TICKS_MID, CRSF_TICKS_MIN, CRSF_TICKS_MID),
            false,
        ),
        (
            VehicleDomain::Quadcopter,
            (
                CRSF_TICKS_MID,
                CRSF_TICKS_MID,
                CRSF_TICKS_MIN,
                CRSF_TICKS_MID,
            ),
            true, // tilted ground -> attitude correction would spin motors if P1 armed
        ),
        (
            VehicleDomain::Rover,
            (CRSF_TICKS_MID, 1024u16, CRSF_TICKS_MIN, CRSF_TICKS_MID),
            false,
        ),
        (
            VehicleDomain::SurfaceBoat,
            (CRSF_TICKS_MID, 1024u16, CRSF_TICKS_MIN, CRSF_TICKS_MID),
            false,
        ),
    ];

    for (domain, (r, p, thr, y), tilt_quad) in override_cases {
        let mut node = VirtualReflexNode::with_physics_and_rc_policy(
            domain,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        let mut core = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        dwell_stationary_510ms(&mut node);
        exchange_hello_and_pong(&mut core, &mut node, 515_000, 515_000);
        for ms in 511..=516u64 {
            let _ = node.step_1khz(ms * 1_000);
        }
        send_companion_cmd(
            &mut core,
            &mut node,
            517_000,
            517_000,
            CompanionMode::Disarmed,
        );
        let _ = node.step_1khz(517_000);
        send_companion_cmd(
            &mut core,
            &mut node,
            518_000,
            518_000,
            CompanionMode::HoldPosition,
        );
        let _ = node.step_1khz(518_000);
        let _ = node.step_1khz(519_000);

        // Supply first healthy CRSF burst with arm=true, override=true (no low->high cycle).
        let burst = rc_burst_sticks(r, p, thr, y, true, true);
        node.feed_rc_bytes(519_300, &burst);

        let intent = core.begin_arm_request(519_400).unwrap();
        let arm_wire = core
            .encode_arm_request(519_400, intent, &mut wire_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        node.feed_companion_bytes(519_600, &arm_wire);

        let (out, env) = node.step_1khz(520_000);
        assert_eq!(
            node.take_last_arm_outcome(),
            Some(Err(NetworkArmReject::SetpointNotNeutral)),
            "{domain:?} active RC override must refuse network arm"
        );
        assert!(!out.armed);
        let mixed = if tilt_quad {
            bbcore::mix_safe_envelope(
                domain,
                &env,
                bbcore::BodyFeedback {
                    quat_wxyz: [0.996_194_7, 0.087_155_74, 0.0, 0.0],
                    body_rates_rad_s: [0.0; 3],
                    vel_ned_m_s: [0.0; 3],
                },
            )
        } else {
            mix_node(&node, &env)
        };
        assert_eq!(mixed, DomainMixOutput::disarmed());
        assert_eq!(mixed.actuators, [0.0; 9]);

        // Next tick with the exact same held override sticks must remain disarmed ([0.0; 9]).
        node.feed_rc_bytes(520_500, &burst);
        let (next_out, next_env) = node.step_1khz(521_000);
        assert!(!next_out.armed);
        assert_eq!(mix_node(&node, &next_env), DomainMixOutput::disarmed());

        // Control: no-RC network arming on the same domain arms cleanly into nine literal zeros,
        // and subsequent RC override takes over P1 immediately without breaking AlreadyArmed.
        let mut ctrl_node = VirtualReflexNode::with_physics_and_rc_policy(
            domain,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        let mut ctrl_core = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        dwell_stationary_510ms(&mut ctrl_node);
        exchange_hello_and_pong(&mut ctrl_core, &mut ctrl_node, 515_000, 515_000);
        for ms in 511..=516u64 {
            let _ = ctrl_node.step_1khz(ms * 1_000);
        }
        send_companion_cmd(
            &mut ctrl_core,
            &mut ctrl_node,
            517_000,
            517_000,
            CompanionMode::Disarmed,
        );
        let _ = ctrl_node.step_1khz(517_000);
        send_companion_cmd(
            &mut ctrl_core,
            &mut ctrl_node,
            518_000,
            518_000,
            CompanionMode::HoldPosition,
        );
        let _ = ctrl_node.step_1khz(518_000);
        let _ = ctrl_node.step_1khz(519_000);
        let ctrl_intent = ctrl_core.begin_arm_request(519_400).unwrap();
        let ctrl_arm = ctrl_core
            .encode_arm_request(519_400, ctrl_intent, &mut wire_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        ctrl_node.feed_companion_bytes(519_600, &ctrl_arm);
        let (ctrl_out, ctrl_env) = ctrl_node.step_1khz(520_000);
        assert_eq!(ctrl_node.take_last_arm_outcome(), Some(Ok(())));
        assert!(ctrl_out.armed);
        assert_eq!(
            mix_node(&ctrl_node, &ctrl_env),
            DomainMixOutput::armed_idle()
        );

        // Already-armed P1 takeover on the next tick immediately yields DirectCrsfOverride.
        ctrl_node.feed_rc_bytes(520_500, &burst);
        let (p1_out, _) = ctrl_node.step_1khz(521_000);
        assert!(p1_out.armed);
        assert_eq!(p1_out.authority(), ControlAuthority::DirectCrsfOverride);
    }

    // Independent RC arming (clean arm_low -> arm_high with idle throttle & override=true) works.
    let mut rc_node = VirtualReflexNode::with_physics_and_rc_policy(
        VehicleDomain::Quadcopter,
        RcPolicy::Optional,
        SitlConfig::default(),
    );
    rc_node.feed_rc_bytes(
        10_000,
        &rc_burst_sticks(
            CRSF_TICKS_MID,
            CRSF_TICKS_MID,
            CRSF_TICKS_MIN,
            CRSF_TICKS_MID,
            false,
            true,
        ),
    );
    assert!(!rc_node.step_1khz(10_000).0.armed);
    rc_node.feed_rc_bytes(
        20_000,
        &rc_burst_sticks(
            CRSF_TICKS_MID,
            CRSF_TICKS_MID,
            CRSF_TICKS_MIN,
            CRSF_TICKS_MID,
            true,
            true,
        ),
    );
    let (rc_armed_out, _) = rc_node.step_1khz(20_000);
    assert!(rc_armed_out.armed);
    assert_eq!(
        rc_armed_out.authority(),
        ControlAuthority::DirectCrsfOverride
    );

    // 2. Finding 2: Intent expiring between RX (519_600) and reflex tick (520_000) MUST fail
    //    closed, while exact 200_000 at step and #88 RX+2_000 / RX+2_001 boundaries hold!
    let mut exp_node = VirtualReflexNode::with_physics_and_rc_policy(
        VehicleDomain::Quadcopter,
        RcPolicy::Optional,
        SitlConfig::default(),
    );
    let mut exp_core = CompanionTrunkCore::new(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
    );
    dwell_stationary_510ms(&mut exp_node);
    // Lock early (at 315_000 -> wait: establish lock at 315_000 on 1:1 clock, capture intent at
    // 319_800, keep RX alive through 519_400, encode at 519_400 -> timestamp <= 319_800,
    // RX at 519_600 (< 200_000 old), step at 520_000 (> 200_000 old)!).
    let mut exp2_node = VirtualReflexNode::with_physics_and_rc_policy(
        VehicleDomain::Quadcopter,
        RcPolicy::Optional,
        SitlConfig::default(),
    );
    let mut exp2_core = CompanionTrunkCore::new(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
    );
    for ms in 1..=315u64 {
        let _ = exp2_node.step_1khz(ms * 1_000);
    }
    exchange_hello_and_pong(&mut exp2_core, &mut exp2_node, 315_000, 315_000);
    let stale_at_step_intent = exp2_core.begin_arm_request(319_800).unwrap();
    for ms in 316..=519u64 {
        let _ = exp2_node.step_1khz(ms * 1_000);
        if ms == 400 || ms == 500 {
            let mut mcu_tx = Vec::new();
            exp2_node.poll_companion_tx(ms * 1_000, &mut mcu_tx);
            let _ = exp2_core.ingest_rx_bytes(ms * 1_000 + 50, &mcu_tx);
        }
    }
    send_companion_cmd(
        &mut exp2_core,
        &mut exp2_node,
        517_000,
        517_000,
        CompanionMode::Disarmed,
    );
    let _ = exp2_node.step_1khz(517_000);
    send_companion_cmd(
        &mut exp2_core,
        &mut exp2_node,
        518_000,
        518_000,
        CompanionMode::HoldPosition,
    );
    let _ = exp2_node.step_1khz(518_000);
    let _ = exp2_node.step_1khz(519_000);

    // Encode at 519_400: companion age = 199_600 (scaled 199_620 <= 200_000) -> emits wire frame!
    let exp_wire = exp2_core
        .encode_arm_request(519_400, stale_at_step_intent, &mut wire_buf)
        .unwrap()
        .expect("companion still within 200 ms at 519_400")
        .to_vec();
    let CompanionFrame::ArmRequest(decoded_exp) = decode_companion_frame(&exp_wire).unwrap() else {
        panic!("expected ArmRequest");
    };
    assert!(
        519_600 - decoded_exp.timestamp_us <= COMPANION_TIMEOUT_US,
        "fresh at RX 519_600"
    );
    assert!(
        520_000 - decoded_exp.timestamp_us > COMPANION_TIMEOUT_US,
        "expired by reflex step 520_000"
    );
    exp2_node.feed_companion_bytes(519_600, &exp_wire);
    let (exp_out, exp_env) = exp2_node.step_1khz(520_000);
    assert_eq!(
        exp2_node.take_last_arm_outcome(),
        Some(Err(NetworkArmReject::ReplayOrStaleRequest))
    );
    assert!(!exp_out.armed);
    assert_eq!(mix_node(&exp2_node, &exp_env), DomainMixOutput::disarmed());

    // Exact 200_001 vs 200_000 at step 520_000 with RX 519_600, plus #88 RX+2_001 vs RX+2_000:
    exchange_hello_and_pong(&mut exp_core, &mut exp_node, 515_000, 515_000);
    for ms in 511..=516u64 {
        let _ = exp_node.step_1khz(ms * 1_000);
    }
    send_companion_cmd(
        &mut exp_core,
        &mut exp_node,
        517_000,
        517_000,
        CompanionMode::Disarmed,
    );
    let _ = exp_node.step_1khz(517_000);
    send_companion_cmd(
        &mut exp_core,
        &mut exp_node,
        518_000,
        518_000,
        CompanionMode::HoldPosition,
    );
    let _ = exp_node.step_1khz(518_000);
    let _ = exp_node.step_1khz(519_000);
    let valid_intent = exp_core.begin_arm_request(519_400).unwrap();
    let sample_wire = exp_core
        .encode_arm_request(519_400, valid_intent, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    let CompanionFrame::ArmRequest(base_frame) = decode_companion_frame(&sample_wire).unwrap()
    else {
        panic!("expected ArmRequest");
    };

    for (seq, ts, expected) in [
        (
            2u32,
            319_999u64,
            Err(NetworkArmReject::ReplayOrStaleRequest),
        ),
        (
            3u32,
            521_601u64,
            Err(NetworkArmReject::ReplayOrStaleRequest),
        ), // rx_us + 2_001
        (4u32, 320_000u64, Ok(())), // exact 200_000 at step
    ] {
        let frame = ArmRequestFrame {
            seq,
            timestamp_us: ts,
            ..base_frame
        };
        let bytes = encode_companion_frame(&CompanionFrame::ArmRequest(frame), &mut wire_buf)
            .unwrap()
            .to_vec();
        exp_node.feed_companion_bytes(519_600, &bytes);
        let (o, e) = exp_node.step_1khz(520_000);
        assert_eq!(exp_node.take_last_arm_outcome(), Some(expected));
        assert_eq!(o.armed, expected.is_ok());
        assert_eq!(mix_node(&exp_node, &e).actuators, [0.0; 9]);
    }
    // Disarm then verify exact #88 RX+2_000 (521_600 at RX 519_600 -> step 520_000) succeeds:
    send_companion_cmd(
        &mut exp_core,
        &mut exp_node,
        521_000,
        521_000,
        CompanionMode::Disarmed,
    );
    assert!(!exp_node.step_1khz(521_000).0.armed);
    send_companion_cmd(
        &mut exp_core,
        &mut exp_node,
        522_000,
        522_000,
        CompanionMode::HoldPosition,
    );
    let _ = exp_node.step_1khz(522_000);
    let skew_ok_frame = ArmRequestFrame {
        seq: 5,
        timestamp_us: 524_600, // rx_us (522_600) + 2_000
        ..base_frame
    };
    let skew_ok_bytes =
        encode_companion_frame(&CompanionFrame::ArmRequest(skew_ok_frame), &mut wire_buf)
            .unwrap()
            .to_vec();
    exp_node.feed_companion_bytes(522_600, &skew_ok_bytes);
    let (skew_out, skew_env) = exp_node.step_1khz(523_000);
    assert_eq!(exp_node.take_last_arm_outcome(), Some(Ok(())));
    assert!(skew_out.armed);
    assert_eq!(
        mix_node(&exp_node, &skew_env),
        DomainMixOutput::armed_idle()
    );

    // 3. Finding 3: Pre-lock and pre-relock intents cannot be revived in CompanionTrunkCore,
    //    while later Pongs within the same continuous lock preserve an earlier valid intent.
    let mut lock_node = VirtualReflexNode::with_physics_and_rc_policy(
        VehicleDomain::Rover,
        RcPolicy::Optional,
        SitlConfig::default(),
    );
    let mut lock_core = CompanionTrunkCore::new(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
    );
    dwell_stationary_510ms(&mut lock_node);
    // Before first lock (510_000): begin_arm_request returns None.
    assert!(!lock_core.has_fresh_accepted_sync(510_000));
    assert_eq!(lock_core.begin_arm_request(510_000), None);
    // Establish first lock at 515_200.
    exchange_hello_and_pong(&mut lock_core, &mut lock_node, 515_000, 515_000);
    // Backdated pre-lock timestamp (510_000 < 515_200) is still rejected!
    assert_eq!(lock_core.begin_arm_request(510_000), None);
    // Valid epoch-1 intent at 516_000 survives a second Pong at 518_000 in the same lock!
    let same_lock_intent = lock_core.begin_arm_request(516_000).unwrap();
    exchange_hello_and_pong(&mut lock_core, &mut lock_node, 518_000, 518_000);
    for ms in 511..=516u64 {
        let _ = lock_node.step_1khz(ms * 1_000);
    }
    send_companion_cmd(
        &mut lock_core,
        &mut lock_node,
        517_000,
        517_000,
        CompanionMode::Disarmed,
    );
    let _ = lock_node.step_1khz(517_000);
    send_companion_cmd(
        &mut lock_core,
        &mut lock_node,
        518_500,
        518_500,
        CompanionMode::HoldPosition,
    );
    let _ = lock_node.step_1khz(518_500);
    let same_lock_wire = lock_core
        .encode_arm_request(519_400, same_lock_intent, &mut wire_buf)
        .unwrap()
        .expect("later Pong in continuous lock preserves intent")
        .to_vec();
    lock_node.feed_companion_bytes(519_600, &same_lock_wire);
    let (sl_out, sl_env) = lock_node.step_1khz(520_000);
    assert_eq!(lock_node.take_last_arm_outcome(), Some(Ok(())));
    assert!(sl_out.armed);
    assert_eq!(mix_node(&lock_node, &sl_env), DomainMixOutput::armed_idle());

    // Disarm, capture an epoch-1 intent, let lock lapse past 1 s (telemetry-only RX), re-lock
    // into epoch 2 -> epoch-1 intent MUST return Ok(None) while fresh epoch-2 intent arms!
    send_companion_cmd(
        &mut lock_core,
        &mut lock_node,
        521_000,
        521_000,
        CompanionMode::Disarmed,
    );
    assert!(!lock_node.step_1khz(521_000).0.armed);
    let mut mcu_tx = Vec::new();
    for ms in 522..=1_515u64 {
        let _ = lock_node.step_1khz(ms * 1_000);
        if ms % 100 == 0 {
            mcu_tx.clear();
            lock_node.poll_companion_tx(ms * 1_000, &mut mcu_tx);
            let _ = lock_core.ingest_rx_bytes(ms * 1_000 + 50, &mcu_tx);
        }
    }
    let pre_relock_intent = lock_core.begin_arm_request(1_515_000).unwrap();
    for ms in 1_516..=1_525u64 {
        let _ = lock_node.step_1khz(ms * 1_000);
    }
    mcu_tx.clear();
    lock_node.poll_companion_tx(1_525_000, &mut mcu_tx);
    let _ = lock_core.ingest_rx_bytes(1_525_050, &mcu_tx);
    assert!(!lock_core.has_fresh_accepted_sync(1_525_050));

    // Re-lock into epoch 2 at 1_530_200.
    exchange_hello_and_pong(&mut lock_core, &mut lock_node, 1_530_000, 1_530_000);
    assert_eq!(
        lock_core.encode_arm_request(1_530_500, pre_relock_intent, &mut wire_buf),
        Ok(None),
        "pre-relock epoch-1 intent must never revive in epoch 2"
    );
    for ms in 1_526..=1_532u64 {
        let _ = lock_node.step_1khz(ms * 1_000);
    }
    send_companion_cmd(
        &mut lock_core,
        &mut lock_node,
        1_533_000,
        1_533_000,
        CompanionMode::Disarmed,
    );
    let _ = lock_node.step_1khz(1_533_000);
    send_companion_cmd(
        &mut lock_core,
        &mut lock_node,
        1_534_000,
        1_534_000,
        CompanionMode::HoldPosition,
    );
    let _ = lock_node.step_1khz(1_534_000);
    let fresh_e2 = lock_core.begin_arm_request(1_534_500).unwrap();
    let e2_wire = lock_core
        .encode_arm_request(1_534_600, fresh_e2, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    lock_node.feed_companion_bytes(1_534_700, &e2_wire);
    let (e2_out, e2_env) = lock_node.step_1khz(1_535_000);
    assert_eq!(lock_node.take_last_arm_outcome(), Some(Ok(())));
    assert!(e2_out.armed);
    assert_eq!(mix_node(&lock_node, &e2_env), DomainMixOutput::armed_idle());
}

// spec: crsf-mux / Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
// spec: wire-link / Wire v7 one-shot ArmRequest frame, MCU Pong echo check, and wrapping Hello arm-seq floor
// spec: wire-link / Intent-preserving companion one-shot ArmRequest encoding and restart recovery
#[test]
fn closed_loop_network_arm_task_4_2_precondition_matrix_restart_and_in_flight() {
    use bbcore::{DomainMixOutput, NetworkArmReject, RcPolicy};
    use bbwire::{ArmRequestFrame, decode_companion_frame, encode_companion_frame};

    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let mut mcu_tx = Vec::new();

    // 1. RcPolicy::Required refuses network arming across rigid and legged domains, while
    //    Biped/Quadruped with RcPolicy::Optional enforce full preconditions (no UnsupportedDomain).
    for (domain, policy, expected_reject) in [
        (
            VehicleDomain::Rover,
            RcPolicy::Required,
            NetworkArmReject::RcPolicyRequired,
        ),
        (
            VehicleDomain::Biped,
            RcPolicy::Required,
            NetworkArmReject::RcPolicyRequired,
        ),
        (
            VehicleDomain::Quadruped,
            RcPolicy::Required,
            NetworkArmReject::RcPolicyRequired,
        ),
        (
            VehicleDomain::Biped,
            RcPolicy::Optional,
            NetworkArmReject::CompanionUnhealthyOrUnlocked,
        ),
        (
            VehicleDomain::Quadruped,
            RcPolicy::Optional,
            NetworkArmReject::CompanionUnhealthyOrUnlocked,
        ),
    ] {
        let mut node = VirtualReflexNode::with_rc_policy(domain, policy);
        let mut core = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        exchange_hello_and_pong(&mut core, &mut node, 10_000, 10_000);
        let intent = core.begin_arm_request(11_000).unwrap();
        let arm_w = core
            .encode_arm_request(11_000, intent, &mut wire_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        node.feed_companion_bytes(11_100, &arm_w);
        let (out, env) = node.step_1khz(12_000);
        assert_eq!(node.take_last_arm_outcome(), Some(Err(expected_reject)));
        assert!(!out.armed);
        assert_eq!(mix_node(&node, &env), DomainMixOutput::disarmed());
    }

    // 1b. Biped and Quadruped with RcPolicy::Optional arm cleanly when stationary + Disarmed + BellyFlopPerch.
    for domain in [VehicleDomain::Biped, VehicleDomain::Quadruped] {
        let mut lnode = VirtualReflexNode::with_physics_and_rc_policy(
            domain,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        let mut lcore = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        dwell_stationary_510ms(&mut lnode);
        exchange_hello_and_pong(&mut lcore, &mut lnode, 515_000, 515_000);
        send_companion_cmd(
            &mut lcore,
            &mut lnode,
            516_000,
            516_000,
            CompanionMode::Disarmed,
        );
        let _ = lnode.step_1khz(516_000);
        send_companion_cmd(
            &mut lcore,
            &mut lnode,
            517_000,
            517_000,
            CompanionMode::BellyFlopPerch,
        );
        let _ = lnode.step_1khz(517_000);
        let intent = lcore.begin_arm_request(518_000).unwrap();
        let arm_w = lcore
            .encode_arm_request(518_000, intent, &mut wire_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        lnode.feed_companion_bytes(518_100, &arm_w);
        let (out, env) = lnode.step_1khz(519_000);
        assert_eq!(lnode.take_last_arm_outcome(), Some(Ok(())));
        assert!(out.armed);
        assert_eq!(mix_node(&lnode, &env), DomainMixOutput::disarmed());
    }

    // 2. Absent IMU (no physics) and stale IMU (> 20 ms gap) both fail closed with VehicleNotStationary.
    let mut no_imu_node =
        VirtualReflexNode::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
    let mut no_imu_core = CompanionTrunkCore::new(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
    );
    for ms in 1..=510u64 {
        let _ = no_imu_node.step_1khz(ms * 1_000);
    }
    exchange_hello_and_pong(&mut no_imu_core, &mut no_imu_node, 515_000, 515_000);
    send_companion_cmd(
        &mut no_imu_core,
        &mut no_imu_node,
        516_000,
        516_000,
        CompanionMode::Disarmed,
    );
    let _ = no_imu_node.step_1khz(516_000);
    send_companion_cmd(
        &mut no_imu_core,
        &mut no_imu_node,
        517_000,
        517_000,
        CompanionMode::HoldPosition,
    );
    let _ = no_imu_node.step_1khz(517_000);
    let ni_intent = no_imu_core.begin_arm_request(518_000).unwrap();
    let ni_wire = no_imu_core
        .encode_arm_request(518_000, ni_intent, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    no_imu_node.feed_companion_bytes(518_100, &ni_wire);
    let (ni_out, ni_env) = no_imu_node.step_1khz(519_000);
    assert_eq!(
        no_imu_node.take_last_arm_outcome(),
        Some(Err(NetworkArmReject::VehicleNotStationary))
    );
    assert!(!ni_out.armed);
    assert_eq!(mix_node(&no_imu_node, &ni_env), DomainMixOutput::disarmed());

    // 3. Full physics-backed node matrix: Pong loss/over-RTT with & without valid Pong A,
    //    Pong eviction (> 48 Pongs), Pong expiry (> 1 s), wrong nonce, replay, missing Disarmed,
    //    non-neutral setpoint, RC arm-low veto, moving IMU, stale IMU, restart at floor 16 &
    //    wrap at u32::MAX through CommandMux, and AlreadyArmed in flight!
    let mut node = VirtualReflexNode::with_physics_and_rc_policy(
        VehicleDomain::SurfaceBoat,
        RcPolicy::Optional,
        SitlConfig::default(),
    );
    let mut core = CompanionTrunkCore::with_session_nonce(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
        0xCAFE_9001,
    );
    dwell_stationary_510ms(&mut node);

    // 3a. Dropped Pong and over-RTT Pong without prior valid Pong A -> companion discards.
    let hello = core.encode_hello(511_000, &mut wire_buf).unwrap().to_vec();
    node.feed_companion_bytes(511_000, &hello);
    core.note_hello_sent(511_000);
    mcu_tx.clear();
    node.poll_companion_tx(511_050, &mut mcu_tx);
    let _ = core.ingest_rx_bytes(511_100, &mcu_tx);

    let p_drop = core.encode_ping(512_000, &mut wire_buf).unwrap().to_vec();
    node.feed_companion_bytes(512_050, &p_drop);
    core.note_ping_sent();
    mcu_tx.clear();
    node.poll_companion_tx(512_070, &mut mcu_tx); // dropped!
    assert_eq!(core.begin_arm_request(512_500), None);

    let p_slow = core.encode_ping(513_000, &mut wire_buf).unwrap().to_vec();
    node.feed_companion_bytes(513_050, &p_slow);
    core.note_ping_sent();
    mcu_tx.clear();
    node.poll_companion_tx(513_070, &mut mcu_tx);
    let _ = core.ingest_rx_bytes(519_000, &mcu_tx); // rtt = 5_980 > 5_000
    assert_eq!(core.begin_arm_request(519_000), None);

    // 3b. Valid Pong A locks ClockSync; subsequent dropped Pong B + over-RTT Pong C do NOT
    //     break valid Pong A.
    for ms in 511..=520u64 {
        let _ = node.step_1khz(ms * 1_000);
    }
    exchange_hello_and_pong(&mut core, &mut node, 520_000, 520_000);
    let p_b = core.encode_ping(525_000, &mut wire_buf).unwrap().to_vec();
    node.feed_companion_bytes(525_050, &p_b);
    core.note_ping_sent();
    mcu_tx.clear();
    node.poll_companion_tx(525_070, &mut mcu_tx); // Pong B dropped
    let p_c = core.encode_ping(530_000, &mut wire_buf).unwrap().to_vec();
    node.feed_companion_bytes(530_050, &p_c);
    core.note_ping_sent();
    mcu_tx.clear();
    node.poll_companion_tx(530_070, &mut mcu_tx);
    let _ = core.ingest_rx_bytes(536_500, &mcu_tx); // Pong C over-RTT
    assert!(core.has_fresh_accepted_sync(536_500));

    // 3c. Missing prior Disarmed, non-neutral setpoint, RC arm-low veto, wrong boot nonce, replay:
    for ms in 521..=540u64 {
        let _ = node.step_1khz(ms * 1_000);
    }
    send_companion_cmd(
        &mut core,
        &mut node,
        539_000,
        539_000,
        CompanionMode::HoldPosition,
    );
    let i_no_disarm = core.begin_arm_request(539_500).unwrap();
    let w_no_disarm = core
        .encode_arm_request(539_500, i_no_disarm, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    node.feed_companion_bytes(539_600, &w_no_disarm);
    let (o1, e1) = node.step_1khz(540_000);
    assert_eq!(
        node.take_last_arm_outcome(),
        Some(Err(NetworkArmReject::MissingPriorDisarmCommand))
    );
    assert!(!o1.armed && mix_node(&node, &e1) == DomainMixOutput::disarmed());

    // Exact replay of w_no_disarm is silently dropped by McuTrunkEndpoint (last_arm_outcome = None).
    node.feed_companion_bytes(540_500, &w_no_disarm);
    let _ = node.step_1khz(541_000);
    assert_eq!(node.take_last_arm_outcome(), None);
    assert!(node.replayed_arm_requests() >= 1);

    // Wrong boot nonce is silently dropped by McuTrunkEndpoint (last_arm_outcome = None).
    let CompanionFrame::ArmRequest(sample_req) = decode_companion_frame(&w_no_disarm).unwrap()
    else {
        panic!("expected ArmRequest");
    };
    let bad_nonce_w = encode_companion_frame(
        &CompanionFrame::ArmRequest(ArmRequestFrame {
            seq: 2,
            mcu_session_nonce: sample_req.mcu_session_nonce.wrapping_add(1),
            ..sample_req
        }),
        &mut wire_buf,
    )
    .unwrap()
    .to_vec();
    node.feed_companion_bytes(541_500, &bad_nonce_w);
    let _ = node.step_1khz(542_000);
    assert_eq!(node.take_last_arm_outcome(), None);

    // Non-neutral setpoint rejected after Disarmed:
    send_companion_cmd(
        &mut core,
        &mut node,
        542_500,
        542_500,
        CompanionMode::Disarmed,
    );
    let _ = node.step_1khz(543_000);
    send_companion_cmd(
        &mut core,
        &mut node,
        543_500,
        543_500,
        CompanionMode::AutonomousVelocity {
            vx_m_s: 1.5,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        },
    );
    let i_non_neut = core.begin_arm_request(543_600).unwrap();
    let w_non_neut = core
        .encode_arm_request(543_600, i_non_neut, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    node.feed_companion_bytes(543_700, &w_non_neut);
    let (o2, e2) = node.step_1khz(544_000);
    assert_eq!(
        node.take_last_arm_outcome(),
        Some(Err(NetworkArmReject::SetpointNotNeutral))
    );
    assert!(!o2.armed && mix_node(&node, &e2) == DomainMixOutput::disarmed());

    // RC arm-low veto rejected:
    send_companion_cmd(
        &mut core,
        &mut node,
        544_500,
        544_500,
        CompanionMode::HoldPosition,
    );
    node.feed_rc_bytes(
        544_600,
        &rc_burst_sticks(
            CRSF_TICKS_MID,
            CRSF_TICKS_MID,
            CRSF_TICKS_MIN,
            CRSF_TICKS_MID,
            false,
            false,
        ),
    );
    let i_veto = core.begin_arm_request(544_700).unwrap();
    let w_veto = core
        .encode_arm_request(544_700, i_veto, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    node.feed_companion_bytes(544_800, &w_veto);
    let (o3, e3) = node.step_1khz(545_000);
    assert_eq!(
        node.take_last_arm_outcome(),
        Some(Err(NetworkArmReject::RcSwitchVeto))
    );
    assert!(!o3.armed && mix_node(&node, &e3) == DomainMixOutput::disarmed());

    // Let RC expire (> 150 ms) while keeping IMU stationary.
    for ms in 546..=700u64 {
        let _ = node.step_1khz(ms * 1_000);
    }

    // 3d. Evicted Pong echo (> 48 subsequent Pings on MCU evicting Pong A while still < 1 s)
    //     fails closed with CompanionUnhealthyOrUnlocked!
    send_companion_cmd(
        &mut core,
        &mut node,
        698_000,
        698_000,
        CompanionMode::Disarmed,
    );
    let _ = node.step_1khz(701_000);
    send_companion_cmd(
        &mut core,
        &mut node,
        699_000,
        699_000,
        CompanionMode::HoldPosition,
    );
    let i_evict = core.begin_arm_request(701_500).unwrap();
    let w_evict = core
        .encode_arm_request(701_500, i_evict, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    // Flood 50 Ping/Pong turns on MCU without delivering Pongs back so Pong A is evicted!
    for k in 0..50u64 {
        let t = 702_000 + k * 200;
        let ping_w = core.encode_ping(t, &mut wire_buf).unwrap().to_vec();
        node.feed_companion_bytes(t + 50, &ping_w);
        core.note_ping_sent();
        mcu_tx.clear();
        node.poll_companion_tx(t + 100, &mut mcu_tx);
    }
    for ms in 702..=713u64 {
        let _ = node.step_1khz(ms * 1_000);
    }
    node.feed_companion_bytes(713_500, &w_evict);
    let (o_ev, e_ev) = node.step_1khz(714_000);
    assert_eq!(
        node.take_last_arm_outcome(),
        Some(Err(NetworkArmReject::CompanionUnhealthyOrUnlocked))
    );
    assert!(!o_ev.armed && mix_node(&node, &e_ev) == DomainMixOutput::disarmed());

    // 3e. Moving IMU (real hydrodynamic surge acceleration from 3 m/s water current) and stale
    //     IMU (> 20 ms step gap) -> VehicleNotStationary:
    exchange_hello_and_pong(&mut core, &mut node, 715_000, 715_000);
    send_companion_cmd(
        &mut core,
        &mut node,
        716_000,
        716_000,
        CompanionMode::Disarmed,
    );
    let _ = node.step_1khz(716_000);
    send_companion_cmd(
        &mut core,
        &mut node,
        717_000,
        717_000,
        CompanionMode::HoldPosition,
    );
    node.physics_mut().unwrap().set_current_ned_m_s([4.0, 0.0]);
    let _ = node.step_1khz(717_000);
    let i_mov = core.begin_arm_request(717_500).unwrap();
    let w_mov = core
        .encode_arm_request(717_500, i_mov, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    node.feed_companion_bytes(717_600, &w_mov);
    let (o_mov, e_mov) = node.step_1khz(718_000);
    assert_eq!(
        node.take_last_arm_outcome(),
        Some(Err(NetworkArmReject::VehicleNotStationary))
    );
    assert!(!o_mov.armed && mix_node(&node, &e_mov) == DomainMixOutput::disarmed());

    // Stop current and let boat damp & settle back to stationary (> 500 ms quiet dwell), then
    // inject a 25 ms step gap (> 20 ms stale IMU):
    node.physics_mut().unwrap().set_current_ned_m_s([0.0, 0.0]);
    for ms in 719..=3_000u64 {
        let _ = node.step_1khz(ms * 1_000);
    }
    assert!(node.is_stationary(3_000_000));
    exchange_hello_and_pong(&mut core, &mut node, 3_000_000, 3_000_000);
    send_companion_cmd(
        &mut core,
        &mut node,
        3_024_000,
        3_024_000,
        CompanionMode::HoldPosition,
    );
    let i_gap = core.begin_arm_request(3_024_500).unwrap();
    let w_gap = core
        .encode_arm_request(3_024_500, i_gap, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    node.feed_companion_bytes(3_024_600, &w_gap);
    let (o_gap, e_gap) = node.step_1khz(3_025_000); // 25 ms > 20 ms gap resets StationaryDetector!
    assert_eq!(
        node.take_last_arm_outcome(),
        Some(Err(NetworkArmReject::VehicleNotStationary))
    );
    assert!(!o_gap.armed && mix_node(&node, &e_gap) == DomainMixOutput::disarmed());

    // Re-settle 510 ms for restart & in-flight tests.
    for ms in 3_026..=3_540u64 {
        let _ = node.step_1khz(ms * 1_000);
    }
    assert!(node.is_stationary(3_540_000));

    // 3f. Companion restart recovery at MCU floor 16 through FULL CommandMux acceptance!
    exchange_hello_and_pong(&mut core, &mut node, 3_540_000, 3_540_000);
    let nonce = node.wire_trunk().session_nonce();
    // Advance MCU endpoint & mux floor to 16 (rejected for missing HoldPosition -> Disarmed).
    send_companion_cmd(
        &mut core,
        &mut node,
        3_541_000,
        3_541_000,
        CompanionMode::Disarmed,
    );
    let _ = node.step_1khz(3_541_000);
    let i_tmp = core.begin_arm_request(3_541_200).unwrap();
    let w_tmp = core
        .encode_arm_request(3_541_200, i_tmp, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    let CompanionFrame::ArmRequest(tmp_arm) = decode_companion_frame(&w_tmp).unwrap() else {
        panic!("expected ArmRequest");
    };
    let arm_16 = ArmRequestFrame {
        seq: 16,
        mcu_session_nonce: nonce,
        ..tmp_arm
    };
    let w_16 = encode_companion_frame(&CompanionFrame::ArmRequest(arm_16), &mut wire_buf)
        .unwrap()
        .to_vec();
    node.feed_companion_bytes(3_541_500, &w_16);
    let _ = node.step_1khz(3_542_000);
    assert_eq!(node.wire_trunk().last_arm_seq(), Some(16));
    assert!(!node.mux().is_armed());

    // Brand-new restarted CompanionTrunkCore (next_arm_seq = None) discovers floor 16 via Hello
    // and arms VirtualReflexNode through CommandMux with seq = 17!
    let mut restarted = CompanionTrunkCore::with_session_nonce(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
        0xCAFE_9002,
    );
    exchange_hello_and_pong(&mut restarted, &mut node, 3_545_000, 3_545_000);
    for ms in 3_543..=3_546u64 {
        let _ = node.step_1khz(ms * 1_000);
    }
    send_companion_cmd(
        &mut restarted,
        &mut node,
        3_547_000,
        3_547_000,
        CompanionMode::Disarmed,
    );
    let _ = node.step_1khz(3_547_500);
    send_companion_cmd(
        &mut restarted,
        &mut node,
        3_548_000,
        3_548_000,
        CompanionMode::HoldPosition,
    );
    let i_17 = restarted.begin_arm_request(3_548_500).unwrap();
    let w_17 = restarted
        .encode_arm_request(3_548_500, i_17, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    let CompanionFrame::ArmRequest(a17) = decode_companion_frame(&w_17).unwrap() else {
        panic!("expected ArmRequest");
    };
    assert_eq!(a17.seq, 17);
    node.feed_companion_bytes(3_548_600, &w_17);
    let (o17, e17) = node.step_1khz(3_549_000);
    assert_eq!(node.take_last_arm_outcome(), Some(Ok(())));
    assert!(o17.armed);
    assert_eq!(mix_node(&node, &e17), DomainMixOutput::armed_idle());

    // 3g. Wrap at u32::MAX through FULL CommandMux acceptance:
    send_companion_cmd(
        &mut restarted,
        &mut node,
        3_550_000,
        3_550_000,
        CompanionMode::Disarmed,
    );
    assert!(!node.step_1khz(3_550_000).0.armed);
    for target_seq in [0x8000_0000u32, u32::MAX] {
        let w = encode_companion_frame(
            &CompanionFrame::ArmRequest(ArmRequestFrame {
                seq: target_seq,
                mcu_session_nonce: nonce,
                timestamp_us: 3_550_500,
                sync_ping_seq: a17.sync_ping_seq,
                sync_t3_mcu_us: a17.sync_t3_mcu_us,
            }),
            &mut wire_buf,
        )
        .unwrap()
        .to_vec();
        node.feed_companion_bytes(3_550_600, &w);
        let _ = node.step_1khz(3_551_000);
    }
    assert_eq!(node.wire_trunk().last_arm_seq(), Some(u32::MAX));
    assert!(!node.mux().is_armed());

    let mut wrap_comp = CompanionTrunkCore::with_session_nonce(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
        0xCAFE_9003,
    );
    exchange_hello_and_pong(&mut wrap_comp, &mut node, 3_552_000, 3_552_000);
    send_companion_cmd(
        &mut wrap_comp,
        &mut node,
        3_553_000,
        3_553_000,
        CompanionMode::Disarmed,
    );
    let _ = node.step_1khz(3_553_000);
    send_companion_cmd(
        &mut wrap_comp,
        &mut node,
        3_554_000,
        3_554_000,
        CompanionMode::HoldPosition,
    );
    let i_0 = wrap_comp.begin_arm_request(3_554_500).unwrap();
    let w_0 = wrap_comp
        .encode_arm_request(3_554_500, i_0, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    let CompanionFrame::ArmRequest(a0) = decode_companion_frame(&w_0).unwrap() else {
        panic!("expected ArmRequest");
    };
    assert_eq!(a0.seq, 0);
    node.feed_companion_bytes(3_554_600, &w_0);
    let (o0, e0) = node.step_1khz(3_555_000);
    assert_eq!(node.take_last_arm_outcome(), Some(Ok(())));
    assert!(o0.armed);
    assert_eq!(mix_node(&node, &e0), DomainMixOutput::armed_idle());

    // Disarm, confirm duplicate 0 and prior u32::MAX are rejected, then fresh 1 arms cleanly!
    send_companion_cmd(
        &mut wrap_comp,
        &mut node,
        3_556_000,
        3_556_000,
        CompanionMode::Disarmed,
    );
    assert!(!node.step_1khz(3_556_000).0.armed);
    send_companion_cmd(
        &mut wrap_comp,
        &mut node,
        3_557_000,
        3_557_000,
        CompanionMode::HoldPosition,
    );
    node.feed_companion_bytes(3_557_200, &w_0); // duplicate 0
    let _ = node.step_1khz(3_557_500);
    assert_eq!(node.take_last_arm_outcome(), None);
    assert!(!node.mux().is_armed());
    let prior_max_w = encode_companion_frame(
        &CompanionFrame::ArmRequest(ArmRequestFrame {
            seq: u32::MAX,
            ..a0
        }),
        &mut wire_buf,
    )
    .unwrap()
    .to_vec();
    node.feed_companion_bytes(3_557_700, &prior_max_w); // prior MAX
    let _ = node.step_1khz(3_558_000);
    assert_eq!(node.take_last_arm_outcome(), None);
    assert!(!node.mux().is_armed());

    let i_1 = wrap_comp.begin_arm_request(3_558_500).unwrap();
    let w_1 = wrap_comp
        .encode_arm_request(3_558_500, i_1, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    let CompanionFrame::ArmRequest(a1) = decode_companion_frame(&w_1).unwrap() else {
        panic!("expected ArmRequest");
    };
    assert_eq!(a1.seq, 1);
    node.feed_companion_bytes(3_558_600, &w_1);
    let (o1_ok, e1_ok) = node.step_1khz(3_559_000);
    assert_eq!(node.take_last_arm_outcome(), Some(Ok(())));
    assert!(o1_ok.armed);
    assert_eq!(mix_node(&node, &e1_ok), DomainMixOutput::armed_idle());

    // 3h. AlreadyArmed in motion NEVER cuts propulsion!
    let mut t_us = 3_560_000u64;
    for k in 0..60u64 {
        if k % 2 == 0 {
            send_companion_cmd(
                &mut wrap_comp,
                &mut node,
                t_us,
                t_us,
                CompanionMode::AutonomousVelocity {
                    vx_m_s: 2.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            );
        }
        let _ = node.step_1khz(t_us);
        if k % 10 == 0 {
            mcu_tx.clear();
            node.poll_companion_tx(t_us, &mut mcu_tx);
            let _ = wrap_comp.ingest_rx_bytes(t_us + 50, &mcu_tx);
        }
        t_us += 10_000;
    }
    send_companion_cmd(
        &mut wrap_comp,
        &mut node,
        t_us,
        t_us,
        CompanionMode::AutonomousVelocity {
            vx_m_s: 2.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        },
    );
    let (base_out, base_env) = node.step_1khz(t_us);
    assert!(base_out.armed && base_out.has_launched);
    let base_mix = mix_node(&node, &base_env);
    assert!(base_mix.actuators[0] > 0.1 && base_mix.actuators[1] > 0.1);

    t_us += 1_000;
    exchange_hello_and_pong(&mut wrap_comp, &mut node, t_us, t_us);
    let i_air = wrap_comp.begin_arm_request(t_us + 200).unwrap();
    let w_air = wrap_comp
        .encode_arm_request(t_us + 200, i_air, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    node.feed_companion_bytes(t_us + 300, &w_air);
    let (air_out, air_env) = node.step_1khz(t_us + 500);
    assert_eq!(
        node.take_last_arm_outcome(),
        Some(Err(NetworkArmReject::AlreadyArmed))
    );
    assert!(air_out.armed && air_out.has_launched);
    let air_mix = mix_node(&node, &air_env);
    assert!(
        air_mix.actuators[0] > 0.1 && air_mix.actuators[1] > 0.1,
        "AlreadyArmed must never cut propulsion: {air_mix:?}"
    );
}

// spec: wire-link / Intent-preserving companion one-shot ArmRequest encoding and restart recovery
// spec: crsf-mux / Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
#[test]
fn closed_loop_cross_core_intent_and_resident_pong_mcu_expiry() {
    use bbcore::{DomainMixOutput, NetworkArmReject, RcPolicy};
    use bbwire::{McuTrunkEndpoint, decode_companion_frame};

    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

    // 1. Finding 3 closed-loop: Core A (MCU nonce 8888, epochs (1, 1)) captures an intent at
    //    510_000 and closes; Core B (MCU nonce 1, first lock 515_200, ALSO epochs (1, 1)) wired
    //    to a stationary physics-backed optional-RC quad MUST reject Core A's intent (both before
    //    and after B creates its own intent), leaving the vehicle disarmed with nine zeros.
    let mut core_a = CompanionTrunkCore::with_session_nonce(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
        0xCAFE_AA01,
    );
    let mut ep_a = McuTrunkEndpoint::<4>::with_session_nonce(8888);
    let ha = ep_a.encode_hello(500_000, &mut mcu_buf).unwrap().to_vec();
    let _ = core_a.ingest_rx_bytes(500_000, &ha);
    let pa = core_a.encode_ping(500_100, &mut wire_buf).unwrap().to_vec();
    let _ = ep_a.ingest_rx_bytes(500_140, &pa);
    let ponga = ep_a
        .encode_next_pong(500_160, &mut mcu_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    let _ = core_a.ingest_rx_bytes(500_200, &ponga);
    let intent_a = core_a.begin_arm_request(510_000).unwrap();
    assert_eq!(intent_a.clock_lock_epoch(), 1);
    assert_eq!(intent_a.boot_session_epoch(), 1);
    core_a.note_stream_closed();

    let mut node_b = VirtualReflexNode::with_physics_and_rc_policy(
        VehicleDomain::Quadcopter,
        RcPolicy::Optional,
        SitlConfig::default(),
    );
    dwell_stationary_510ms(&mut node_b);
    let mut core_b = CompanionTrunkCore::with_session_nonce(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
        0xCAFE_BB01,
    );
    exchange_hello_and_pong(&mut core_b, &mut node_b, 515_000, 515_000);
    send_companion_cmd(
        &mut core_b,
        &mut node_b,
        517_000,
        517_000,
        CompanionMode::Disarmed,
    );
    let _ = node_b.step_1khz(518_000);
    send_companion_cmd(
        &mut core_b,
        &mut node_b,
        518_500,
        518_500,
        CompanionMode::HoldPosition,
    );
    let _ = node_b.step_1khz(519_000);

    assert!(!core_b.is_arm_intent_valid(519_400, &intent_a));
    assert_eq!(
        core_b.encode_arm_request(519_400, intent_a, &mut wire_buf),
        Ok(None),
        "Core B must reject Core A's intent despite equal (1, 1) epochs"
    );
    let (out_b0, env_b0) = node_b.step_1khz(520_000);
    assert!(!out_b0.armed);
    assert_eq!(mix_node(&node_b, &env_b0), DomainMixOutput::disarmed());

    // Two intents begun on Core B before any encode: the older intent still encodes once
    // (seq 1) and arms the quad into idle; after Disarmed + HoldPosition, a new submission
    // encodes with seq 2 (continuous-lock newer-Pong control).
    let valid_b1 = core_b.begin_arm_request(520_100).unwrap();
    let unused_b_extra = core_b.begin_arm_request(520_200).unwrap();
    assert!(core_b.is_arm_intent_valid(520_300, &valid_b1));
    let w_b1 = core_b
        .encode_arm_request(520_300, valid_b1, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    let CompanionFrame::ArmRequest(a_b1) = decode_companion_frame(&w_b1).unwrap() else {
        panic!("expected ArmRequest");
    };
    assert_eq!(a_b1.seq, 1);
    drop(unused_b_extra);
    node_b.feed_companion_bytes(520_400, &w_b1);
    let (out_b1, env_b1) = node_b.step_1khz(520_500);
    assert_eq!(node_b.take_last_arm_outcome(), Some(Ok(())));
    assert!(out_b1.armed);
    assert_eq!(mix_node(&node_b, &env_b1), DomainMixOutput::armed_idle());

    send_companion_cmd(
        &mut core_b,
        &mut node_b,
        521_000,
        521_000,
        CompanionMode::Disarmed,
    );
    let (out_dis, _) = node_b.step_1khz(521_500);
    assert!(!out_dis.armed);
    send_companion_cmd(
        &mut core_b,
        &mut node_b,
        522_000,
        522_000,
        CompanionMode::HoldPosition,
    );
    let _ = node_b.step_1khz(522_500);
    // A brand-new submission succeeds with seq 2 (continuous-lock newer-Pong control).
    exchange_hello_and_pong(&mut core_b, &mut node_b, 522_600, 522_600);
    let valid_b2 = core_b.begin_arm_request(522_900).unwrap();
    let w_b2 = core_b
        .encode_arm_request(522_900, valid_b2, &mut wire_buf)
        .unwrap()
        .unwrap()
        .to_vec();
    let CompanionFrame::ArmRequest(a_b2) = decode_companion_frame(&w_b2).unwrap() else {
        panic!("expected ArmRequest");
    };
    assert_eq!(a_b2.seq, 2);
    node_b.feed_companion_bytes(523_000, &w_b2);
    let (out_b2, env_b2) = node_b.step_1khz(523_100);
    assert_eq!(node_b.take_last_arm_outcome(), Some(Ok(())));
    assert!(out_b2.armed);
    assert_eq!(mix_node(&node_b, &env_b2), DomainMixOutput::armed_idle());

    // 2. Finding 5 closed-loop: Resident-Pong MCU expiry boundary on TWO separate runs!
    //    Keep Pong A (t3_mcu_us = 520_170, t4_comp_us = 520_200) resident in McuTrunkEndpoint
    //    with NO additional Pings/Pongs while keeping IMU stationary, companion Disarmed +
    //    HoldPosition fresh, and ArmRequest intent fresh. Assert armed idle at exact
    //    1_000_000 us MCU Pong age (1_520_170) and CompanionUnhealthyOrUnlocked with nine zeros
    //    at 1_000_001 us MCU Pong age (1_520_171).
    let mut run_resident_pong_age = |mcu_pong_age_us: u64| {
        let mut node = VirtualReflexNode::with_physics_and_rc_policy(
            VehicleDomain::Quadcopter,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        dwell_stationary_510ms(&mut node);

        let mut core = CompanionTrunkCore::with_session_nonce(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
            0xCAFE_EE01,
        );
        // Single Hello + single Pong A -> t3_mcu_us = 520_170, t4_comp_us = 520_200.
        exchange_hello_and_pong(&mut core, &mut node, 520_000, 520_000);
        let t3_mcu_us = 520_170u64;
        let target_step_mcu_us = t3_mcu_us + mcu_pong_age_us;

        // Keep transport RX alive via MCU telemetry only (NO extra Pings/Pongs, so Pong A stays
        // resident in McuTrunkEndpoint's sent-Pong ring) and keep physics IMU stepped at 1 kHz.
        let mut mcu_tx = Vec::new();
        for ms in 521..=1_520u64 {
            let t_us = ms * 1_000;
            if ms == 1_517 {
                send_companion_cmd(&mut core, &mut node, t_us, t_us, CompanionMode::Disarmed);
            } else if ms == 1_519 {
                send_companion_cmd(
                    &mut core,
                    &mut node,
                    t_us,
                    t_us,
                    CompanionMode::HoldPosition,
                );
            }
            let _ = node.step_1khz(t_us);
            if ms % 50 == 0 {
                mcu_tx.clear();
                node.poll_companion_tx(t_us, &mut mcu_tx);
                let _ = core.ingest_rx_bytes(t_us + 50, &mcu_tx);
            }
        }
        assert!(node.is_stationary(1_520_000));

        // At comp_t = 1_519_900 (< t4_comp_us + 1_000_000 = 1_520_200), companion is still locked
        // on Pong A and encodes a real ArmRequestFrame echoing (ping_seq=1, t3_mcu_us=520_170).
        let intent = core
            .begin_arm_request(1_519_900)
            .expect("companion must still be locked on resident Pong A at 1_519_900");
        let arm_wire = core
            .encode_arm_request(1_519_900, intent, &mut wire_buf)
            .unwrap()
            .expect("ArmRequestFrame must encode from resident Pong A")
            .to_vec();
        let CompanionFrame::ArmRequest(decoded_arm) = decode_companion_frame(&arm_wire).unwrap()
        else {
            panic!("expected ArmRequest");
        };
        assert_eq!(decoded_arm.sync_t3_mcu_us, t3_mcu_us);

        node.feed_companion_bytes(target_step_mcu_us - 50, &arm_wire);
        let (out, env) = node.step_1khz(target_step_mcu_us);
        let outcome = node.take_last_arm_outcome();
        let mix = mix_node(&node, &env);
        (outcome, out.armed, mix)
    };

    let (ok_outcome, ok_armed, ok_mix) = run_resident_pong_age(1_000_000);
    assert_eq!(ok_outcome, Some(Ok(())));
    assert!(ok_armed);
    assert_eq!(ok_mix, DomainMixOutput::armed_idle());

    let (exp_outcome, exp_armed, exp_mix) = run_resident_pong_age(1_000_001);
    assert_eq!(
        exp_outcome,
        Some(Err(NetworkArmReject::CompanionUnhealthyOrUnlocked))
    );
    assert!(!exp_armed);
    assert_eq!(exp_mix, DomainMixOutput::disarmed());
}
