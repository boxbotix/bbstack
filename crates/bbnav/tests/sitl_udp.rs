// SPDX-License-Identifier: Apache-2.0 OR MIT

//! `bbnav sitl` over real loopback UDP (#24): three simulated vehicles behind one ephemeral
//! MAVLink socket, driven by a test GCS. Bounds are on the simulated MCU clock.

use bbnav::mavlink::{
    AutopilotVersionMsg, CommandAckMsg, CommandLongMsg, HeartbeatMsg, MAV_PARAM_TYPE_REAL32,
    MAV_PARAM_TYPE_UINT8, MAV_PARAM_TYPE_UINT16, MAV_SEVERITY_WARNING, ParamRequestListMsg,
    ParamRequestReadMsg, ParamSetMsg, ParamValueMsg, SetPositionTargetLocalNedMsg,
};
use bbnav::sitl::{SimObservation, SitlRunConfig, SitlRunner, Transition, start_sitl};
use bbnav::{
    LinkHealthState, MAV_CMD_NAV_LOITER_UNLIM, MAV_CMD_REQUEST_MESSAGE, MAV_CMD_USER_1,
    MAV_FRAME_LOCAL_NED, MAV_PROTOCOL_CAPABILITY_MAVLINK2, MAV_PROTOCOL_CAPABILITY_MISSION_INT,
    MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST,
    MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED,
    MAV_RESULT_UNSUPPORTED, MAV_TYPE_GCS, MavlinkFrame, MavlinkMessage, MavlinkStreamParser,
    POSITION_TARGET_VELOCITY_YAW_RATE_MASK, decode_vehicle_heartbeat, encode_frame,
};
use bbwire::{ControlAuthority, VehicleDomain, WIRE_BUILD_ID};
use std::collections::BTreeMap;
use std::net::SocketAddr;
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::net::UdpSocket;
use tokio::sync::watch;

const QUAD: usize = 0;
const ROVER: usize = 1;
const BOAT: usize = 2;
const WAIT: Duration = Duration::from_secs(5);

#[derive(Default)]
struct Seen {
    /// sysid -> domain from the `0xB1` custom mode of its `HEARTBEAT`.
    heartbeats: BTreeMap<u8, VehicleDomain>,
    /// `(sysid, command, result)` of every `COMMAND_ACK`.
    acks: Vec<(u8, u16, u8)>,
    /// `(sysid, msg)` of every `AUTOPILOT_VERSION`.
    versions: Vec<(u8, AutopilotVersionMsg)>,
    /// sysid -> each change of the advertised companion-trunk-healthy flag.
    trunk_healthy: BTreeMap<u8, Vec<bool>>,
}

struct Gcs {
    socket: Arc<UdpSocket>,
    target: SocketAddr,
    seen: Arc<Mutex<Seen>>,
    seq: u8,
}

impl Gcs {
    async fn new(target: SocketAddr) -> Self {
        let socket = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());
        let seen = Arc::new(Mutex::new(Seen::default()));
        let (rx, rx_seen) = (socket.clone(), seen.clone());
        tokio::spawn(async move {
            let mut buf = vec![0u8; 65_536];
            while let Ok((n, _)) = rx.recv_from(&mut buf).await {
                for frame in MavlinkStreamParser::new()
                    .push_bytes(&buf[..n])
                    .into_iter()
                    .flatten()
                {
                    let mut seen = rx_seen.lock().unwrap();
                    match frame.message {
                        MavlinkMessage::Heartbeat(hb) => {
                            if let Ok(v) = decode_vehicle_heartbeat(hb) {
                                seen.heartbeats.insert(frame.system_id, v.custom.domain);
                                let healthy = v.custom.health_flags.companion_trunk_healthy;
                                let changes =
                                    seen.trunk_healthy.entry(frame.system_id).or_default();
                                if changes.last() != Some(&healthy) {
                                    changes.push(healthy);
                                }
                            }
                        }
                        MavlinkMessage::CommandAck(CommandAckMsg {
                            command, result, ..
                        }) => seen.acks.push((frame.system_id, command, result)),
                        MavlinkMessage::AutopilotVersion(ver) => {
                            seen.versions.push((frame.system_id, ver));
                        }
                        _ => {}
                    }
                }
            }
        });
        Self {
            socket,
            target,
            seen,
            seq: 0,
        }
    }

    async fn send(&mut self, message: MavlinkMessage) {
        let frame = MavlinkFrame {
            sequence: self.seq,
            system_id: 255,
            component_id: 190,
            message,
        };
        self.seq = self.seq.wrapping_add(1);
        self.socket
            .send_to(&encode_frame(&frame).unwrap(), self.target)
            .await
            .unwrap();
    }

    async fn heartbeat(&mut self) {
        self.send(MavlinkMessage::Heartbeat(HeartbeatMsg {
            custom_mode: 0,
            mav_type: MAV_TYPE_GCS,
            autopilot: 8,
            base_mode: 0,
            system_status: 4,
            mavlink_version: 3,
        }))
        .await;
    }

    async fn command(&mut self, sysid: u8, command: u16, params: [f32; 5]) {
        self.command_all(
            sysid,
            command,
            [
                params[0], params[1], params[2], params[3], params[4], 0.0, 0.0,
            ],
        )
        .await;
    }

    async fn command_all(&mut self, sysid: u8, command: u16, params: [f32; 7]) {
        self.send(MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: sysid,
            target_component: 1,
            command,
            confirmation: 0,
            param1: params[0],
            param2: params[1],
            param3: params[2],
            param4: params[3],
            param5: params[4],
            param6: params[5],
            param7: params[6],
        }))
        .await;
    }

    /// `MAV_CMD_USER_1`: blackout ms, override, drift north/east, arm switch.
    async fn user_1(&mut self, sysid: u8, params: [f32; 5]) {
        self.command(sysid, MAV_CMD_USER_1, params).await;
    }

    async fn velocity(&mut self, sysid: u8, vx: f32) {
        self.send(MavlinkMessage::SetPositionTargetLocalNed(
            SetPositionTargetLocalNedMsg {
                time_boot_ms: 0,
                target_system: sysid,
                target_component: 1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            },
        ))
        .await;
    }

    fn acks(&self) -> Vec<(u8, u16, u8)> {
        self.seen.lock().unwrap().acks.clone()
    }
}

/// Waits for the first observation matching `pred` and returns it.
async fn wait_for(
    rx: &mut watch::Receiver<SimObservation>,
    what: &str,
    pred: impl Fn(&SimObservation) -> bool,
) -> SimObservation {
    tokio::time::timeout(WAIT, async {
        loop {
            let obs = *rx.borrow_and_update();
            if pred(&obs) {
                return obs;
            }
            rx.changed().await.unwrap();
        }
    })
    .await
    .unwrap_or_else(|_| panic!("timed out waiting for {what}: {:?}", *rx.borrow()))
}

/// Mode command, then the synthetic arm switch, then wait until armed under companion authority.
async fn arm_on_hold(gcs: &mut Gcs, runner: &SitlRunner, index: usize) {
    let sysid = runner.sysids()[index];
    let mut obs = runner.observation(index);
    gcs.command(sysid, MAV_CMD_NAV_LOITER_UNLIM, [0.0; 5]).await;
    wait_for(&mut obs, "companion hold authority", |o| {
        o.authority == ControlAuthority::CompanionAutonomous
    })
    .await;
    gcs.user_1(sysid, [0.0, -1.0, 0.0, 0.0, 1.0]).await;
    wait_for(&mut obs, "armed", |o| o.armed).await;
}

/// Inclusive `sitl-runner` scenario limits on the simulated MCU clock.
const STOP_LIMIT_US: u64 = 304_000;
const FAILSAFE_LIMIT_US: u64 = 204_000;
const OVERRIDE_LIMIT_US: u64 = 6_000;
/// `bbcore::COMPANION_TIMEOUT_US`: a failsafe at or before this effective age
/// (`elapsed + source_age_us`, where `elapsed` is measured from the mux-clamped liveness stamp)
/// would be early.
const COMPANION_TIMEOUT_US: u64 = 200_000;
/// `bbcore::TELEOP_DEADMAN_US`: a stop well before this would be early.
const TELEOP_DEADMAN_US: u64 = 300_000;
/// The companion clamps teleop to zero after its own 300 ms on the companion clock, and the
/// anchor is that receipt mapped onto the MCU clock by `ClockSync`, so the zero command can
/// land a clock-sync error (measured up to ~240 us under load) before the MCU's deadman.
/// `CommandMux::update_companion_command` also accepts positive future-timestamp skew up to
/// `2_000 us` (`COMPANION_FUTURE_TIMESTAMP_TOLERANCE_US`) and clamps the stored liveness stamp
/// to `producer_mcu_us.min(rx_us)`.
const CLOCK_SYNC_TOLERANCE_US: u64 = 2_000;

/// `event` happened at or after `anchor_us` and no more than `limit_us` after it, judged on
/// the event's own stamp, whatever the tick or sample before it.
fn within(anchor_us: u64, event: &Transition, limit_us: u64) -> bool {
    event.at_mcu_us >= anchor_us && event.at_mcu_us - anchor_us <= limit_us
}

/// Rover stop: not before the 300 ms deadman (less the clock-sync tolerance) and no later than
/// 304 ms after the setpoint's receipt.
fn teleop_stop_ok(stop: &Transition, setpoint_rx_us: u64) -> bool {
    stop.at_mcu_us > setpoint_rx_us + TELEOP_DEADMAN_US - CLOCK_SYNC_TOLERANCE_US
        && within(setpoint_rx_us, stop, STOP_LIMIT_US)
}

/// Telemetry reports `McuFailsafe` no later than 204 ms after the last delivered command.
fn failsafe_report_ok(report: &Transition, last_command_rx_us: u64) -> bool {
    within(last_command_rx_us, report, FAILSAFE_LIMIT_US)
}

/// Failsafe authority transition is not early: `CommandMux::update_companion_command` accepts
/// positive `ClockSync` skew up to `CLOCK_SYNC_TOLERANCE_US` (`2_000 us`), clamps the stored
/// liveness timestamp to `producer_us.min(last_command_rx_us)`, and keeps autonomous
/// `HoldPosition` fresh inclusively while `elapsed + source_age_us <= COMPANION_TIMEOUT_US`
/// (`200_000 us`), where `source_age_us` is recovered from `producer_us` and
/// `last_command_source_mcu_us`.
fn failsafe_liveness_ok(
    failsafe: &Transition,
    producer_us: u64,
    source_us: u64,
    last_command_rx_us: u64,
) -> bool {
    if producer_us > last_command_rx_us.saturating_add(CLOCK_SYNC_TOLERANCE_US) {
        return false;
    }
    let Some(source_age_us) = producer_us.checked_sub(source_us) else {
        return false;
    };
    let clamped_us = producer_us.min(last_command_rx_us);
    failsafe
        .at_mcu_us
        .checked_sub(clamped_us)
        .is_some_and(|elapsed_us| elapsed_us.saturating_add(source_age_us) > COMPANION_TIMEOUT_US)
}

/// Telemetry reports `DirectCrsfOverride` no later than 6 ms after the switch was applied.
fn override_report_ok(report: &Transition, switched_us: u64) -> bool {
    within(switched_us, report, OVERRIDE_LIMIT_US)
}

const fn at(prev_tick_mcu_us: u64, at_mcu_us: u64) -> Transition {
    Transition {
        at_mcu_us,
        prev_tick_mcu_us,
    }
}

// spec: sitl-runner / Live loopback MAVLink UDP multi-vehicle SITL runner
#[test]
fn teleop_stop_limit_is_inclusive_and_judged_on_the_stop_itself() {
    let rx = 1_000_000;
    assert!(
        teleop_stop_ok(&at(rx + 303_000, rx + 304_000), rx),
        "on the limit"
    );
    assert!(teleop_stop_ok(&at(rx + 300_000, rx + 300_001), rx));
    // Gap across the limit: the tick before was in time, the stop itself was not.
    assert!(!teleop_stop_ok(&at(rx + 299_000, rx + 313_000), rx));
    assert!(!teleop_stop_ok(&at(rx + 303_999, rx + 304_001), rx));
    assert!(
        teleop_stop_ok(&at(rx + 297_801, rx + 298_001), rx),
        "within clock-sync error"
    );
    assert!(
        !teleop_stop_ok(&at(rx + 297_000, rx + 298_000), rx),
        "before the deadman"
    );
}

// spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
#[test]
fn failsafe_report_limit_is_inclusive_and_judged_on_the_report_itself() {
    let rx = 1_000_000;
    assert!(
        failsafe_report_ok(&at(rx + 200_000, rx + 204_000), rx),
        "on the limit"
    );
    assert!(!failsafe_report_ok(&at(rx + 199_000, rx + 208_600), rx));
    assert!(!failsafe_report_ok(&at(rx + 203_999, rx + 204_001), rx));
    assert!(
        !failsafe_report_ok(&at(rx - 2_000, rx - 1_000), rx),
        "before the command"
    );
}

// spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
#[test]
fn failsafe_liveness_lower_bound_anchors_to_mux_clamped_timestamp() {
    // Positive ClockSync skew (+325 us on the 1 ms tick grid from CI run 50534453197):
    // last_cmd_us = 3_456_586, producer_us = 3_456_911 -> clamped_us = 3_456_586.
    // With source_age_us = 2 (source_us = 3_456_909):
    //   at 3_656_586 -> elapsed 200_000 + source_age 2 = 200_002 (> 200_000) accepted
    //   at 3_656_585 -> elapsed 199_999 + source_age 2 = 200_001 (> 200_000) accepted
    //   at 3_656_584 -> elapsed 199_998 + source_age 2 = 200_000 (<= 200_000) rejected
    assert!(
        failsafe_liveness_ok(&at(3_655_586, 3_656_586), 3_456_911, 3_456_909, 3_456_586),
        "run 50534453197 tick at elapsed 200_000 + source_age 2 = 200_002 us"
    );
    assert!(
        failsafe_liveness_ok(&at(3_655_585, 3_656_585), 3_456_911, 3_456_909, 3_456_586),
        "positive skew + source_age_us = 2 accepted at exact effective age 200_001 us"
    );
    assert!(
        !failsafe_liveness_ok(&at(3_655_584, 3_656_584), 3_456_911, 3_456_909, 3_456_586),
        "positive skew + source_age_us = 2 rejected at exact effective age 200_000 us"
    );
    // Same positive skew with zero source_age_us (source_us == producer_us == 3_456_911):
    //   at 3_656_587 -> effective age 200_001 accepted
    //   at 3_656_586 -> effective age 200_000 rejected
    assert!(
        failsafe_liveness_ok(&at(3_655_587, 3_656_587), 3_456_911, 3_456_911, 3_456_586),
        "positive skew + source_age_us = 0 accepted at exact effective age 200_001 us"
    );
    assert!(
        !failsafe_liveness_ok(&at(3_655_586, 3_656_586), 3_456_911, 3_456_911, 3_456_586),
        "positive skew + source_age_us = 0 rejected at exact effective age 200_000 us"
    );
    // Exact +2_000 us future skew boundary with source_age_us = 2 (clamped to 3_456_586):
    // +2_000 us accepted at effective age 200_001, rejected at 200_000; +2_001 us always rejected.
    assert!(
        failsafe_liveness_ok(&at(3_655_585, 3_656_585), 3_458_586, 3_458_584, 3_456_586),
        "exact +2_000 us future skew accepted at effective age 200_001 us"
    );
    assert!(
        !failsafe_liveness_ok(&at(3_655_584, 3_656_584), 3_458_586, 3_458_584, 3_456_586),
        "exact +2_000 us future skew rejected at effective age 200_000 us"
    );
    assert!(
        !failsafe_liveness_ok(&at(3_658_000, 3_659_000), 3_458_587, 3_458_585, 3_456_586),
        "+2_001 us future skew exceeds CommandMux tolerance"
    );

    // Zero skew (producer_us == last_cmd_us == 1_000_000): exact effective age 200_000 rejected,
    // 200_001 accepted for both source_age_us = 0 and source_age_us = 2.
    assert!(
        failsafe_liveness_ok(&at(1_199_001, 1_200_001), 1_000_000, 1_000_000, 1_000_000),
        "zero skew + source_age_us = 0 accepted at 200_001 us"
    );
    assert!(
        !failsafe_liveness_ok(&at(1_199_000, 1_200_000), 1_000_000, 1_000_000, 1_000_000),
        "zero skew + source_age_us = 0 rejected at 200_000 us"
    );
    assert!(
        failsafe_liveness_ok(&at(1_198_999, 1_199_999), 1_000_000, 999_998, 1_000_000),
        "zero skew + source_age_us = 2 accepted at effective age 200_001 us"
    );
    assert!(
        !failsafe_liveness_ok(&at(1_198_998, 1_199_998), 1_000_000, 999_998, 1_000_000),
        "zero skew + source_age_us = 2 rejected at effective age 200_000 us"
    );

    // Negative skew (producer_us = 999_500 < last_cmd_us = 1_000_000): clamped to producer_us,
    // exact effective age 200_000 rejected and 200_001 accepted for source_age_us = 0 and 2.
    assert!(
        failsafe_liveness_ok(&at(1_198_501, 1_199_501), 999_500, 999_500, 1_000_000),
        "negative skew + source_age_us = 0 accepted at 200_001 us"
    );
    assert!(
        !failsafe_liveness_ok(&at(1_198_500, 1_199_500), 999_500, 999_500, 1_000_000),
        "negative skew + source_age_us = 0 rejected at 200_000 us"
    );
    assert!(
        failsafe_liveness_ok(&at(1_198_499, 1_199_499), 999_500, 999_498, 1_000_000),
        "negative skew + source_age_us = 2 accepted at effective age 200_001 us"
    );
    assert!(
        !failsafe_liveness_ok(&at(1_198_498, 1_199_498), 999_500, 999_498, 1_000_000),
        "negative skew + source_age_us = 2 rejected at effective age 200_000 us"
    );

    // Genuinely early failsafe, pre-command timestamps, invalid source_us > producer_us,
    // and u64::MAX saturation safety.
    assert!(
        !failsafe_liveness_ok(&at(3_599_000, 3_600_000), 3_456_911, 3_456_909, 3_456_586),
        "genuinely early failsafe rejected"
    );
    assert!(
        !failsafe_liveness_ok(&at(3_455_000, 3_456_000), 3_456_911, 3_456_909, 3_456_586),
        "failsafe before clamped command timestamp rejected"
    );
    assert!(
        !failsafe_liveness_ok(&at(3_455_000, 3_456_000), 3_456_911, 2_900_000, 3_456_586),
        "pre-command timestamp rejected even when source_age_us exceeds 200_000 us"
    );
    assert!(
        !failsafe_liveness_ok(&at(3_656_000, 3_657_000), 3_456_911, 3_456_912, 3_456_586),
        "source timestamp strictly after producer timestamp fails closed"
    );
    assert!(
        !failsafe_liveness_ok(
            &at(u64::MAX - 1, u64::MAX),
            u64::MAX,
            u64::MAX - 2,
            u64::MAX - 1_000
        ),
        "u64::MAX near-saturation does not overflow skew check"
    );
    assert!(
        failsafe_liveness_ok(&at(u64::MAX - 1, u64::MAX), 1_000_000, 0, 1_000_000),
        "elapsed + source_age_us saturates cleanly above COMPANION_TIMEOUT_US"
    );
}

// spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
#[test]
fn override_report_limit_is_inclusive_and_judged_on_the_report_itself() {
    let switched = 1_000_000;
    assert!(
        override_report_ok(&at(switched + 2_000, switched + 6_000), switched),
        "on the limit"
    );
    assert!(!override_report_ok(
        &at(switched + 5_000, switched + 7_000),
        switched
    ));
    assert!(!override_report_ok(
        &at(switched + 5_999, switched + 6_001),
        switched
    ));
}

async fn start(vehicles: &[VehicleDomain], bind: &str, allow_network: bool) -> SitlRunner {
    start_sitl(&SitlRunConfig {
        vehicles: vehicles.to_vec(),
        sysid_base: 1,
        mavlink_udp: bind.to_string(),
        allow_network_bind: allow_network,
        ..SitlRunConfig::default()
    })
    .await
    .unwrap()
}

// spec: sitl-runner / Live loopback MAVLink UDP multi-vehicle SITL runner
// spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn three_vehicle_swarm_discovery_teleop_deadman_blackout_and_override_over_loopback_udp() {
    let runner = start(
        &[
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ],
        "127.0.0.1:0",
        false,
    )
    .await;
    assert_eq!(runner.sysids(), [1, 2, 3]);
    let mut gcs = Gcs::new(runner.local_addr()).await;

    // Discovery: nothing is sent until the GCS speaks, then every vehicle's HEARTBEAT arrives.
    gcs.heartbeat().await;
    tokio::time::timeout(WAIT, async {
        loop {
            if gcs.seen.lock().unwrap().heartbeats.len() == 3 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    })
    .await
    .expect("three vehicles discovered");
    assert_eq!(
        gcs.seen.lock().unwrap().heartbeats,
        BTreeMap::from([
            (1, VehicleDomain::Quadcopter),
            (2, VehicleDomain::Rover),
            (3, VehicleDomain::SurfaceBoat),
        ])
    );

    // Rover: #84 teleop moves it north; 300 ms after the last setpoint it is commanded to stop.
    let rover = runner.sysids()[ROVER];
    let mut rover_obs = runner.observation(ROVER);
    arm_on_hold(&mut gcs, &runner, ROVER).await;
    let start_north = rover_obs.borrow().state.pos_ned_m[0];
    let mut last_send_mcu_us = 0;
    for _ in 0..100 {
        gcs.velocity(rover, 1.0).await;
        last_send_mcu_us = rover_obs.borrow().mcu_us;
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    let moving = *rover_obs.borrow();
    assert_eq!(moving.authority, ControlAuthority::CompanionTeleop);
    assert!(!moving.zero_motion);
    let north_m = moving.state.pos_ned_m[0] - start_north;
    let east_m = moving.state.pos_ned_m[1].abs();
    assert!(
        north_m > 0.5,
        "rover moved {north_m} m north in 2 s at 1 m/s"
    );
    assert!(east_m < 0.1, "rover drifted {east_m} m east");
    let stopped = wait_for(&mut rover_obs, "teleop deadman", |o| o.zero_motion).await;
    // Anchor: the last setpoint's receipt, as the source time of the command the simulated MCU
    // held on the stop tick (a later command maps it through a newer clock-sync offset).
    let setpoint_rx_us = stopped.zero_motion_command_source_mcu_us.unwrap();
    assert!(
        setpoint_rx_us + 2_000 >= last_send_mcu_us,
        "setpoint receipt {setpoint_rx_us} us precedes its send at {last_send_mcu_us} us"
    );
    assert!(
        teleop_stop_ok(&stopped.zero_motion_since, setpoint_rx_us),
        "teleop stopped at {:?}, {} us after the setpoint's receipt",
        stopped.zero_motion_since,
        stopped.zero_motion_since.at_mcu_us - setpoint_rx_us
    );

    // Boat: synthetic safety-pilot override preempts teleop, and releasing it hands back.
    let boat = runner.sysids()[BOAT];
    let mut boat_obs = runner.observation(BOAT);
    arm_on_hold(&mut gcs, &runner, BOAT).await;
    let teleop = {
        let socket = gcs.socket.clone();
        let target = gcs.target;
        tokio::spawn(async move {
            let mut g = Gcs {
                socket,
                target,
                seen: Arc::default(),
                seq: 100,
            };
            loop {
                g.velocity(boat, 0.5).await;
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        })
    };
    wait_for(&mut boat_obs, "boat teleop", |o| {
        o.authority == ControlAuthority::CompanionTeleop
    })
    .await;
    gcs.user_1(boat, [0.0, 1.0, 0.0, 0.0, -1.0]).await;
    let preempted = wait_for(&mut boat_obs, "override reported", |o| {
        o.reported_authority == ControlAuthority::DirectCrsfOverride
    })
    .await;
    let switched_us = preempted.faults.override_changed_us.unwrap();
    assert!(
        override_report_ok(&preempted.reported_authority_since, switched_us),
        "override reported at {:?}, {} us after the switch",
        preempted.reported_authority_since,
        preempted.reported_authority_since.at_mcu_us - switched_us
    );
    assert!(preempted.armed);
    gcs.user_1(boat, [0.0, 0.0, 0.0, 0.0, -1.0]).await;
    wait_for(&mut boat_obs, "teleop after override release", |o| {
        !o.faults.override_high && o.authority == ControlAuthority::CompanionTeleop
    })
    .await;
    teleop.abort();

    // Quad: a 350 ms blackout fails it safe within 200 ms of the last delivered command; it has
    // not launched, so it disarms; the trunk is healthy again once the blackout ends.
    let quad = runner.sysids()[QUAD];
    let mut quad_obs = runner.observation(QUAD);
    arm_on_hold(&mut gcs, &runner, QUAD).await;
    gcs.user_1(quad, [350.0, -1.0, 0.0, 0.0, -1.0]).await;
    let blackout = wait_for(&mut quad_obs, "blackout applied", |o| {
        o.faults.blackout_until_us.is_some()
    })
    .await;
    let failsafe = wait_for(&mut quad_obs, "quad failsafe reported", |o| {
        o.reported_authority == ControlAuthority::McuFailsafe
    })
    .await;
    let last_cmd_us = failsafe.last_command_rx_mcu_us.unwrap();
    assert!(
        last_cmd_us <= blackout.mcu_us,
        "a command arrived during the blackout"
    );
    assert!(
        failsafe_report_ok(&failsafe.reported_authority_since, last_cmd_us),
        "failsafe reported at {:?}, {} us after the last delivered command",
        failsafe.reported_authority_since,
        failsafe.reported_authority_since.at_mcu_us - last_cmd_us
    );
    // Not early either: the mux clamps up to 2 ms of positive ClockSync skew to rx_us and times
    // out HoldPosition strictly past 200 ms of effective age (`elapsed + source_age_us`).
    let producer_us = failsafe.last_command_producer_mcu_us.unwrap();
    let source_us = failsafe.last_command_source_mcu_us.unwrap();
    assert!(
        failsafe_liveness_ok(
            &failsafe.authority_since,
            producer_us,
            source_us,
            last_cmd_us
        ),
        "failsafe at {:?}, producer {producer_us} us, source {source_us} us, last_cmd_rx {last_cmd_us} us",
        failsafe.authority_since
    );
    assert!(!failsafe.has_launched);
    wait_for(&mut quad_obs, "pre-launch failsafe disarm", |o| !o.armed).await;
    let blackout_end_us = blackout.faults.blackout_until_us.unwrap();
    wait_for(&mut quad_obs, "blackout over", |o| {
        o.mcu_us > blackout_end_us
    })
    .await;
    let mut health = runner.trunk_health(QUAD);
    tokio::time::timeout(
        WAIT,
        health.wait_for(|h| h.state == LinkHealthState::Healthy),
    )
    .await
    .expect("trunk healthy after the blackout")
    .unwrap();

    // The quad's HEARTBEAT reports its trunk unhealthy during the blackout and healthy after.
    tokio::time::timeout(WAIT, async {
        loop {
            let changes = gcs.seen.lock().unwrap().trunk_healthy[&quad].clone();
            if changes.windows(3).any(|w| w == [true, false, true]) {
                break;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    })
    .await
    .unwrap_or_else(|_| {
        panic!(
            "quad trunk health: {:?}",
            gcs.seen.lock().unwrap().trunk_healthy
        )
    });

    let acks = gcs.acks();
    for sysid in [quad, rover, boat] {
        assert!(
            acks.contains(&(sysid, MAV_CMD_USER_1, MAV_RESULT_ACCEPTED)),
            "{sysid}: {acks:?}"
        );
    }
    let addr = runner.local_addr();
    runner.shutdown().await;
    // Shutdown has stopped the edge loop, so its port is free again.
    UdpSocket::bind(addr)
        .await
        .expect("port released by shutdown");
}

// spec: sitl-runner / Live loopback MAVLink UDP multi-vehicle SITL runner
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn network_bind_is_telemetry_only_and_leaves_the_simulation_untouched() {
    let runner = start(&[VehicleDomain::Rover], "0.0.0.0:0", true).await;
    let port = runner.local_addr().port();
    let mut gcs = Gcs::new(SocketAddr::from(([127, 0, 0, 1], port))).await;
    let mut obs = runner.observation(0);
    let before = *obs.borrow();

    gcs.heartbeat().await;
    gcs.command(1, MAV_CMD_NAV_LOITER_UNLIM, [0.0; 5]).await;
    gcs.user_1(1, [350.0, 1.0, 0.5, 0.5, 1.0]).await;
    for _ in 0..25 {
        gcs.velocity(1, 1.0).await;
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    tokio::time::timeout(WAIT, async {
        while gcs.seen.lock().unwrap().heartbeats.is_empty() {
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    })
    .await
    .expect("telemetry still flows on a network bind");

    let after = *obs.borrow_and_update();
    assert!(after.mcu_us > before.mcu_us + 400_000);
    assert_eq!(after.authority, ControlAuthority::McuFailsafe);
    assert!(!after.armed);
    assert_eq!(after.faults, before.faults);
    assert_eq!(after.state.pos_ned_m, before.state.pos_ned_m);
    assert!(after.last_command_rx_mcu_us.is_none());
    let acks = gcs.acks();
    assert_eq!(
        acks,
        [
            (1, MAV_CMD_NAV_LOITER_UNLIM, MAV_RESULT_DENIED),
            (1, MAV_CMD_USER_1, MAV_RESULT_DENIED)
        ]
    );
    runner.shutdown().await;
}

// spec: mavlink-edge / Runtime #148 AUTOPILOT_VERSION discovery via MAV_CMD_REQUEST_MESSAGE (512)
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sitl_udp_serves_autopilot_version_pre_and_post_hello_and_denies_untrusted() {
    // 1. Live multi-vehicle loopback SITL: post-Hello -> blackout-cleared ([0; 8]) -> recovered,
    //    plus unsupported 512(300), deprecated 519, and denied param7=2.0 broadcast reply selection.
    let runner = start(
        &[VehicleDomain::Quadcopter, VehicleDomain::Rover],
        "127.0.0.1:0",
        false,
    )
    .await;
    let mut gcs = Gcs::new(runner.local_addr()).await;
    let quad = runner.sysids()[0];
    let rover = runner.sysids()[1];

    // Wait for both trunks to receive HelloFrame (peer_build_id == Some(WIRE_BUILD_ID)).
    for idx in [0, 1] {
        let mut health = runner.trunk_health(idx);
        tokio::time::timeout(
            WAIT,
            health.wait_for(|h| h.peer_build_id == Some(WIRE_BUILD_ID)),
        )
        .await
        .expect("SITL trunk must observe HelloFrame.build_id")
        .unwrap();
    }

    let expected_caps = MAV_PROTOCOL_CAPABILITY_MAVLINK2
        | MAV_PROTOCOL_CAPABILITY_MISSION_INT
        | MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST
        | MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED;

    for sysid in [quad, rover] {
        let before_len = gcs.seen.lock().unwrap().versions.len();
        gcs.command_all(
            sysid,
            MAV_CMD_REQUEST_MESSAGE,
            [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
        .await;
        let ver = tokio::time::timeout(WAIT, async {
            loop {
                let versions = gcs.seen.lock().unwrap().versions.clone();
                if let Some((_, v)) = versions[before_len..].iter().find(|(s, _)| *s == sysid) {
                    return *v;
                }
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .expect("post-Hello #148 AUTOPILOT_VERSION");
        assert_eq!(ver.flight_sw_version, 0x0001_0000);
        assert_eq!(ver.middleware_sw_version, 0x0001_0000);
        assert_eq!(ver.flight_custom_version, WIRE_BUILD_ID.to_le_bytes());
        assert_eq!(ver.middleware_custom_version, WIRE_BUILD_ID.to_le_bytes());
        assert_eq!(ver.capabilities, expected_caps);
        assert!(
            gcs.acks()
                .contains(&(sysid, MAV_CMD_REQUEST_MESSAGE, MAV_RESULT_ACCEPTED))
        );
    }

    // Trigger a 400 ms trunk blackout on Quad so peer_build_id clears to None (> 200 ms stale),
    // verify #148 returns all-zero flight_custom_version while peer_build_id is absent, then wait
    // for recovery and confirm WIRE_BUILD_ID returns.
    gcs.user_1(quad, [400.0, -1.0, 0.0, 0.0, -1.0]).await;
    let mut quad_health = runner.trunk_health(0);
    tokio::time::timeout(WAIT, quad_health.wait_for(|h| h.peer_build_id.is_none()))
        .await
        .expect("blackout must clear peer_build_id")
        .unwrap();
    let before_zero = gcs.seen.lock().unwrap().versions.len();
    gcs.command_all(
        quad,
        MAV_CMD_REQUEST_MESSAGE,
        [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
    )
    .await;
    let ver_zero = tokio::time::timeout(WAIT, async {
        loop {
            let versions = gcs.seen.lock().unwrap().versions.clone();
            if let Some((_, v)) = versions[before_zero..].iter().find(|(s, _)| *s == quad) {
                return *v;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .expect("blackout-cleared #148 AUTOPILOT_VERSION");
    assert_eq!(ver_zero.flight_custom_version, [0u8; 8]);
    assert_eq!(
        ver_zero.middleware_custom_version,
        WIRE_BUILD_ID.to_le_bytes()
    );

    tokio::time::timeout(
        WAIT,
        quad_health.wait_for(|h| h.peer_build_id == Some(WIRE_BUILD_ID)),
    )
    .await
    .expect("trunk must recover HelloFrame.build_id after blackout")
    .unwrap();
    let before_rec = gcs.seen.lock().unwrap().versions.len();
    gcs.command_all(
        quad,
        MAV_CMD_REQUEST_MESSAGE,
        [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )
    .await;
    let ver_rec = tokio::time::timeout(WAIT, async {
        loop {
            let versions = gcs.seen.lock().unwrap().versions.clone();
            if let Some((_, v)) = versions[before_rec..].iter().find(|(s, _)| *s == quad) {
                return *v;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .expect("post-recovery #148 AUTOPILOT_VERSION");
    assert_eq!(ver_rec.flight_custom_version, WIRE_BUILD_ID.to_le_bytes());

    // Unsupported 512(300), deprecated 519, and denied broadcast reply selection (param7 = 2.0).
    let versions_before_neg = gcs.seen.lock().unwrap().versions.len();
    gcs.command_all(
        rover,
        MAV_CMD_REQUEST_MESSAGE,
        [300.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )
    .await;
    gcs.command_all(rover, 519, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        .await;
    gcs.command_all(
        rover,
        MAV_CMD_REQUEST_MESSAGE,
        [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0],
    )
    .await;
    tokio::time::timeout(WAIT, async {
        loop {
            let acks = gcs.acks();
            if acks.contains(&(rover, MAV_CMD_REQUEST_MESSAGE, MAV_RESULT_UNSUPPORTED))
                && acks.contains(&(rover, 519, MAV_RESULT_UNSUPPORTED))
                && acks.contains(&(rover, MAV_CMD_REQUEST_MESSAGE, MAV_RESULT_DENIED))
            {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .expect("expected UNSUPPORTED/DENIED acks");
    assert_eq!(
        gcs.seen.lock().unwrap().versions.len(),
        versions_before_neg,
        "unsupported/denied 512 and deprecated 519 must not emit #148"
    );
    runner.shutdown().await;

    // 2. Untrusted network bind denies 512(148) with zero #148 emitted.
    let net_runner = start(&[VehicleDomain::Rover], "0.0.0.0:0", true).await;
    let net_port = net_runner.local_addr().port();
    let mut net_gcs = Gcs::new(SocketAddr::from(([127, 0, 0, 1], net_port))).await;
    net_gcs
        .command_all(
            1,
            MAV_CMD_REQUEST_MESSAGE,
            [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
        .await;
    tokio::time::timeout(WAIT, async {
        while !net_gcs
            .acks()
            .contains(&(1, MAV_CMD_REQUEST_MESSAGE, MAV_RESULT_DENIED))
        {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .expect("untrusted network bind must deny 512(148)");
    tokio::time::sleep(Duration::from_millis(60)).await;
    assert!(
        net_gcs.seen.lock().unwrap().versions.is_empty(),
        "untrusted network bind must never emit #148"
    );
    net_runner.shutdown().await;
}

// spec: mavlink-edge / Runtime read-only 0xB1 MAVLink PARAM_* list/read service and permanent safety fence
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sitl_udp_serves_read_only_params_across_vehicles_blackout_multi_socket_and_untrusted() {
    let runner = start(
        &[VehicleDomain::Quadcopter, VehicleDomain::Rover],
        "127.0.0.1:0",
        false,
    )
    .await;
    let quad = runner.sysids()[0];
    let rover = runner.sysids()[1];
    let edge_addr = runner.local_addr();

    // Wait for both SITL vehicles' trunks to observe HelloFrame (ParamSnapshot follows immediately).
    for idx in [0, 1] {
        let mut health = runner.trunk_health(idx);
        tokio::time::timeout(
            WAIT,
            health.wait_for(|h| h.peer_build_id == Some(WIRE_BUILD_ID)),
        )
        .await
        .expect("SITL trunk must observe HelloFrame")
        .unwrap();
    }

    // Primary GCS claims periodic telemetry; secondary socket queries PARAM_* directly so we prove
    // requester-only routing with zero periodic telemetry redirection.
    let mut gcs = Gcs::new(edge_addr).await;
    gcs.heartbeat().await;
    tokio::time::timeout(WAIT, async {
        while gcs.seen.lock().unwrap().heartbeats.len() < 2 {
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
    })
    .await
    .expect("primary GCS must receive heartbeats from both vehicles");

    let query_sock = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    let mut rx_buf = [0u8; 4096];

    async fn fetch_all_35(
        query_sock: &UdpSocket,
        edge_addr: SocketAddr,
        sysid: u8,
    ) -> BTreeMap<u16, ParamValueMsg> {
        let mut buf = [0u8; 4096];
        let pkt = encode_frame(&MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestList(ParamRequestListMsg {
                target_system: sysid,
                target_component: 1,
            }),
        })
        .unwrap();
        let deadline = tokio::time::Instant::now() + WAIT;
        loop {
            query_sock.send_to(&pkt, edge_addr).await.unwrap();
            let mut by_idx: BTreeMap<u16, ParamValueMsg> = BTreeMap::new();
            let window = tokio::time::Instant::now() + Duration::from_millis(300);
            while by_idx.len() < 35 && tokio::time::Instant::now() < window {
                let rem = window.saturating_duration_since(tokio::time::Instant::now());
                let Ok(Ok((n, _))) =
                    tokio::time::timeout(rem, query_sock.recv_from(&mut buf)).await
                else {
                    break;
                };
                for f in MavlinkStreamParser::new()
                    .push_bytes(&buf[..n])
                    .into_iter()
                    .flatten()
                {
                    if f.system_id == sysid
                        && let MavlinkMessage::ParamValue(pv) = f.message
                    {
                        by_idx.insert(pv.param_index, pv);
                    }
                }
            }
            if by_idx.len() == 35 {
                return by_idx;
            }
            assert!(
                tokio::time::Instant::now() < deadline,
                "timed out waiting for 35 #22 PARAM_VALUE frames for sysid={sysid}"
            );
            tokio::time::sleep(Duration::from_millis(25)).await;
        }
    }

    // 1. Both vehicles return all 35 real BootParamState parameters matching their domain.
    let quad_params = fetch_all_35(&query_sock, edge_addr, quad).await;
    let rover_params = fetch_all_35(&query_sock, edge_addr, rover).await;
    assert_eq!(quad_params[&10].param_id, *b"SYS_VEH_DOMAIN\0\0");
    assert_eq!(quad_params[&10].param_type, MAV_PARAM_TYPE_UINT8);
    assert_eq!(quad_params[&10].param_value, 0.0);
    assert_eq!(quad_params[&11].param_id, *b"SYS_ACT_PWM_HZ\0\0");
    assert_eq!(quad_params[&11].param_type, MAV_PARAM_TYPE_UINT16);
    assert_eq!(quad_params[&11].param_value, 400.0);
    assert_eq!(quad_params[&15].param_id, *b"QUAD_HOVER_THR\0\0");
    assert_eq!(
        quad_params[&15].param_value,
        bbcore::QUAD_HOVER_THROTTLE_NORM
    );
    assert_eq!(quad_params[&24].param_id, *b"QUAD_RATE_YAW_KP");
    assert_eq!(
        quad_params[&24].param_value,
        bbcore::DomainGains::SEED_DEFAULTS.quad_rate_yaw_kp
    );
    assert_eq!(rover_params[&10].param_value, 1.0);
    assert_eq!(rover_params[&11].param_value, 50.0);
    assert_eq!(rover_params[&34].param_id, *b"BOAT_LAT_TRIM_KP");
    assert_eq!(rover_params[&34].param_value, bbcore::BOAT_LAT_TRIM_KP);

    // 2. #20 PARAM_REQUEST_READ by 16 B param_id and by param_index on secondary socket.
    let read_name = encode_frame(&MavlinkFrame {
        sequence: 2,
        system_id: 255,
        component_id: 190,
        message: MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
            param_index: -1,
            target_system: rover,
            target_component: 1,
            param_id: *b"BOAT_LAT_TRIM_KP",
        }),
    })
    .unwrap();
    query_sock.send_to(&read_name, edge_addr).await.unwrap();
    let (n, _) = tokio::time::timeout(WAIT, query_sock.recv_from(&mut rx_buf))
        .await
        .expect("single #20 by name")
        .unwrap();
    let dec: Vec<_> = MavlinkStreamParser::new()
        .push_bytes(&rx_buf[..n])
        .into_iter()
        .flatten()
        .collect();
    assert_eq!(dec.len(), 1);
    assert_eq!(dec[0].system_id, rover);
    assert_eq!(
        dec[0].message,
        MavlinkMessage::ParamValue(rover_params[&34])
    );

    let read_idx = encode_frame(&MavlinkFrame {
        sequence: 3,
        system_id: 255,
        component_id: 190,
        message: MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
            param_index: 10,
            target_system: quad,
            target_component: 1,
            param_id: [0xFF; 16],
        }),
    })
    .unwrap();
    query_sock.send_to(&read_idx, edge_addr).await.unwrap();
    let (n2, _) = tokio::time::timeout(WAIT, query_sock.recv_from(&mut rx_buf))
        .await
        .expect("single #20 by index")
        .unwrap();
    let dec2: Vec<_> = MavlinkStreamParser::new()
        .push_bytes(&rx_buf[..n2])
        .into_iter()
        .flatten()
        .collect();
    assert_eq!(dec2.len(), 1);
    assert_eq!(dec2[0].system_id, quad);
    assert_eq!(
        dec2[0].message,
        MavlinkMessage::ParamValue(quad_params[&10])
    );

    // 3. #23 PARAM_SET on fenced, non-fenced, and unknown IDs: zero mutation, unchanged #22 (when
    //    known) + fixed PARAM: read-only WARNING routed strictly to query_sock.
    for (id, val, ptype, expected_echo) in [
        (
            *b"SYS_RC_POLICY\0\0\0",
            1.0,
            MAV_PARAM_TYPE_UINT8,
            Some(rover_params[&13]),
        ),
        (
            *b"QUAD_HOVER_THR\0\0",
            0.9,
            MAV_PARAM_TYPE_REAL32,
            Some(rover_params[&15]),
        ),
        (
            *b"ROVER_MAX_SPD\0\0\0",
            9.0,
            MAV_PARAM_TYPE_REAL32,
            Some(rover_params[&25]),
        ),
        (*b"NO_SUCH_PARAM\0\0\0", 1.0, MAV_PARAM_TYPE_REAL32, None),
    ] {
        let pkt = encode_frame(&MavlinkFrame {
            sequence: 4,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamSet(ParamSetMsg {
                param_value: val,
                target_system: rover,
                target_component: 1,
                param_id: id,
                param_type: ptype,
            }),
        })
        .unwrap();
        query_sock.send_to(&pkt, edge_addr).await.unwrap();
        let mut saw_echo = expected_echo.is_none();
        let mut saw_warn = false;
        let dl = tokio::time::Instant::now() + WAIT;
        while !(saw_echo && saw_warn) && tokio::time::Instant::now() < dl {
            let rem = dl.saturating_duration_since(tokio::time::Instant::now());
            let (nr, _) = tokio::time::timeout(rem, query_sock.recv_from(&mut rx_buf))
                .await
                .expect("expected #23 refusal replies")
                .unwrap();
            for f in MavlinkStreamParser::new()
                .push_bytes(&rx_buf[..nr])
                .into_iter()
                .flatten()
            {
                match f.message {
                    MavlinkMessage::ParamValue(pv) => {
                        assert_eq!(Some(pv), expected_echo);
                        saw_echo = true;
                    }
                    MavlinkMessage::StatusText(st) => {
                        assert_eq!(st.severity, MAV_SEVERITY_WARNING);
                        assert_eq!(st.text, "PARAM: read-only");
                        saw_warn = true;
                    }
                    other => panic!("unexpected frame on query_sock: {other:?}"),
                }
            }
        }
        assert!(saw_echo && saw_warn);
    }
    // Re-read Rover list to confirm zero state mutation.
    assert_eq!(
        fetch_all_35(&query_sock, edge_addr, rover).await,
        rover_params
    );

    // 4. 400 ms trunk blackout on Quad clears cached ParamSnapshot -> #21/#20 withhold #22 and
    //    #23 emits only PARAM: read-only without #22; recovery restores all 35 parameters.
    gcs.user_1(quad, [400.0, -1.0, 0.0, 0.0, -1.0]).await;
    let mut quad_health = runner.trunk_health(0);
    tokio::time::timeout(WAIT, quad_health.wait_for(|h| h.peer_build_id.is_none()))
        .await
        .expect("blackout must clear peer_build_id and param_snapshot")
        .unwrap();
    let list_quad = encode_frame(&MavlinkFrame {
        sequence: 5,
        system_id: 255,
        component_id: 190,
        message: MavlinkMessage::ParamRequestList(ParamRequestListMsg {
            target_system: quad,
            target_component: 1,
        }),
    })
    .unwrap();
    query_sock.send_to(&list_quad, edge_addr).await.unwrap();
    assert!(
        tokio::time::timeout(Duration::from_millis(80), query_sock.recv_from(&mut rx_buf))
            .await
            .is_err(),
        "blackout-cleared Quad must withhold #22 on #21"
    );
    let set_quad = encode_frame(&MavlinkFrame {
        sequence: 6,
        system_id: 255,
        component_id: 190,
        message: MavlinkMessage::ParamSet(ParamSetMsg {
            param_value: 0.9,
            target_system: quad,
            target_component: 1,
            param_id: *b"QUAD_HOVER_THR\0\0",
            param_type: MAV_PARAM_TYPE_REAL32,
        }),
    })
    .unwrap();
    query_sock.send_to(&set_quad, edge_addr).await.unwrap();
    let (nb, _) = tokio::time::timeout(WAIT, query_sock.recv_from(&mut rx_buf))
        .await
        .expect("blackout-cleared #23 must still emit PARAM: read-only")
        .unwrap();
    let b_frames: Vec<_> = MavlinkStreamParser::new()
        .push_bytes(&rx_buf[..nb])
        .into_iter()
        .flatten()
        .collect();
    assert_eq!(b_frames.len(), 1);
    assert!(matches!(
        &b_frames[0].message,
        MavlinkMessage::StatusText(st)
            if st.severity == MAV_SEVERITY_WARNING && st.text == "PARAM: read-only"
    ));

    tokio::time::timeout(
        WAIT,
        quad_health.wait_for(|h| h.peer_build_id == Some(WIRE_BUILD_ID)),
    )
    .await
    .expect("Quad trunk must recover after blackout")
    .unwrap();
    assert_eq!(
        fetch_all_35(&query_sock, edge_addr, quad).await,
        quad_params
    );
    runner.shutdown().await;

    // 5. Untrusted network bind silently drops #21, #20, and #23 with zero frames.
    let net_runner = start(&[VehicleDomain::Rover], "0.0.0.0:0", true).await;
    let mut net_health = net_runner.trunk_health(0);
    tokio::time::timeout(
        WAIT,
        net_health.wait_for(|h| h.peer_build_id == Some(WIRE_BUILD_ID)),
    )
    .await
    .unwrap()
    .unwrap();
    let net_addr = SocketAddr::from(([127, 0, 0, 1], net_runner.local_addr().port()));
    let probe = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    for msg in [
        MavlinkMessage::ParamRequestList(ParamRequestListMsg {
            target_system: 1,
            target_component: 1,
        }),
        MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
            param_index: -1,
            target_system: 1,
            target_component: 1,
            param_id: *b"SYS_VEH_DOMAIN\0\0",
        }),
        MavlinkMessage::ParamSet(ParamSetMsg {
            param_value: 0.0,
            target_system: 1,
            target_component: 1,
            param_id: *b"SYS_RC_POLICY\0\0\0",
            param_type: MAV_PARAM_TYPE_UINT8,
        }),
    ] {
        let wire = encode_frame(&MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: msg,
        })
        .unwrap();
        probe.send_to(&wire, net_addr).await.unwrap();
    }
    assert!(
        tokio::time::timeout(Duration::from_millis(150), probe.recv_from(&mut rx_buf))
            .await
            .is_err(),
        "untrusted network bind must emit zero frames for #20/#21/#23"
    );
    net_runner.shutdown().await;
}
