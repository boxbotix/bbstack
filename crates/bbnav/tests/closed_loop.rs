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
