// SPDX-License-Identifier: Apache-2.0 OR MIT

//! `bbnav sitl` over real loopback UDP (#24): three simulated vehicles behind one ephemeral
//! MAVLink socket, driven by a test GCS. Bounds are on the simulated MCU clock.

use bbnav::mavlink::{CommandAckMsg, CommandLongMsg, HeartbeatMsg, SetPositionTargetLocalNedMsg};
use bbnav::sitl::{FaultState, SimObservation, SitlRunConfig, SitlRunner, Transition, start_sitl};
use bbnav::{
    LinkHealthState, MAV_CMD_NAV_LOITER_UNLIM, MAV_CMD_USER_1, MAV_FRAME_LOCAL_NED,
    MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED, MAV_TYPE_GCS, MavlinkFrame, MavlinkMessage,
    MavlinkStreamParser, POSITION_TARGET_VELOCITY_YAW_RATE_MASK, decode_vehicle_heartbeat,
    encode_frame,
};
use bbwire::{ControlAuthority, VehicleDomain};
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
            param6: 0.0,
            param7: 0.0,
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

/// Asserts that `obs` is under `DirectCrsfOverride` and that the simulated MCU took it before
/// `bound_us` had passed since the override switch went high: the last tick before the change
/// came earlier than that. Both stamps are recorded by the simulated MCU at the transitions, so
/// an observer that wakes late cannot shrink the delay, and a stalled tick cannot stretch it.
fn assert_override_preempted_within(obs: &SimObservation, bound_us: u64) {
    assert_eq!(obs.authority, ControlAuthority::DirectCrsfOverride);
    assert!(obs.faults.override_high);
    let switched_us = obs
        .faults
        .override_changed_us
        .expect("override switch stamped");
    let since = obs.authority_since;
    assert!(
        since.prev_tick_mcu_us < switched_us + bound_us,
        "override still not in authority {} us after the switch (took {} us)",
        since.prev_tick_mcu_us - switched_us,
        since.at_mcu_us - switched_us
    );
}

// spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
#[test]
fn late_observer_still_sees_a_preemption_slower_than_the_bound() {
    // The observer wakes at 1_020_000 us, after both transitions; the MCU was still not under
    // override at its 1_006_000 us tick, 6 ms after the switch, and took it at 1_007_000 us.
    let vehicle = bbsim::SitlVehicle::new(VehicleDomain::SurfaceBoat, bbsim::SitlConfig::default());
    let late = SimObservation {
        mcu_us: 1_020_000,
        authority: ControlAuthority::DirectCrsfOverride,
        authority_since: Transition {
            at_mcu_us: 1_007_000,
            prev_tick_mcu_us: 1_006_000,
        },
        armed: true,
        has_launched: false,
        zero_motion: true,
        zero_motion_since: Transition::default(),
        state: *vehicle.state(),
        pose: vehicle.wgs84_pose(),
        last_command_rx_mcu_us: None,
        last_command_source_mcu_us: None,
        last_command_producer_mcu_us: None,
        faults: FaultState {
            blackout_until_us: None,
            override_high: true,
            override_changed_us: Some(1_000_000),
            arm_high: true,
        },
    };
    let slow = std::panic::catch_unwind(|| assert_override_preempted_within(&late, 6_000));
    assert!(slow.is_err(), "a 7 ms preemption passed a 6 ms bound");
    assert_override_preempted_within(&late, 7_000);
}

async fn start(vehicles: &[VehicleDomain], bind: &str, allow_network: bool) -> SitlRunner {
    start_sitl(&SitlRunConfig {
        vehicles: vehicles.to_vec(),
        sysid_base: 1,
        mavlink_udp: bind.to_string(),
        allow_network_bind: allow_network,
        duration_ms: None,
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
    // The deadline is the last setpoint's source time as the simulated MCU received it: the
    // rover must stop on the first tick after source + 300 ms.
    let source_us = stopped.last_command_source_mcu_us.unwrap();
    assert!(
        source_us + 2_000 >= last_send_mcu_us,
        "setpoint source {source_us} us precedes its send at {last_send_mcu_us} us"
    );
    assert!(
        stopped
            .zero_motion_since
            .first_tick_after(source_us + 300_000),
        "teleop stopped at {:?}, deadline {} us",
        stopped.zero_motion_since,
        source_us + 300_000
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
    let preempted = wait_for(&mut boat_obs, "override preemption", |o| {
        o.authority == ControlAuthority::DirectCrsfOverride
    })
    .await;
    assert_override_preempted_within(&preempted, 6_000);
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
    let failsafe = wait_for(&mut quad_obs, "quad failsafe", |o| {
        o.authority == ControlAuthority::McuFailsafe
    })
    .await;
    let last_cmd_us = failsafe.last_command_rx_mcu_us.unwrap();
    assert!(
        last_cmd_us <= blackout.mcu_us,
        "a command arrived during the blackout"
    );
    // The 200 ms liveness timeout runs from the last delivered command's producer stamp: the
    // failsafe must land on the first tick after it.
    let producer_us = failsafe.last_command_producer_mcu_us.unwrap();
    assert!(producer_us <= last_cmd_us + 2_000);
    assert!(
        failsafe
            .authority_since
            .first_tick_after(producer_us + 200_000),
        "failsafe at {:?}, deadline {} us",
        failsafe.authority_since,
        producer_us + 200_000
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
