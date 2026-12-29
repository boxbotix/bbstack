// SPDX-License-Identifier: Apache-2.0 OR MIT

//! End-to-end live loopback UDP `bbnav sitl` multi-domain (`Rover` & `SurfaceBoat`) `0xB1`
//! waypoint mission execution tests (`#224`).

use bbnav::mavlink::{
    CommandAckMsg, CommandLongMsg, HeartbeatMsg, MissionAckMsg, MissionClearAllMsg,
    MissionCountMsg, MissionCurrentMsg, MissionItemIntMsg, MissionItemReachedMsg,
    MissionRequestIntMsg, MissionRequestListMsg, SetPositionTargetLocalNedMsg,
};
use bbnav::sitl::{SimObservation, SitlRunConfig, SitlRunner, start_sitl};
use bbnav::{
    CompanionModeKind, MAV_CMD_DO_PAUSE_CONTINUE, MAV_CMD_DO_SET_MISSION_CURRENT,
    MAV_CMD_MISSION_START, MAV_CMD_NAV_LOITER_UNLIM, MAV_CMD_NAV_WAYPOINT, MAV_CMD_USER_1,
    MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, MAV_FRAME_LOCAL_NED, MAV_MISSION_ACCEPTED,
    MAV_MISSION_INVALID, MAV_MISSION_INVALID_PARAM2, MAV_MISSION_INVALID_PARAM5_X,
    MAV_MISSION_INVALID_SEQUENCE, MAV_MISSION_NO_SPACE, MAV_MISSION_OPERATION_CANCELLED,
    MAV_MISSION_TYPE_FENCE, MAV_MISSION_TYPE_MISSION, MAV_MISSION_UNSUPPORTED,
    MAV_MISSION_UNSUPPORTED_FRAME, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED, MAV_TYPE_GCS,
    MISSION_CURRENT_EMPTY_TOTAL, MISSION_STATE_ACTIVE, MISSION_STATE_COMPLETE,
    MISSION_STATE_NO_MISSION, MISSION_STATE_NOT_STARTED, MISSION_STATE_PAUSED, MavlinkFrame,
    MavlinkMessage, MavlinkStreamParser, POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
    decode_vehicle_heartbeat, encode_frame,
};
use bbsim::Wgs84Origin;
use bbwire::{ControlAuthority, VehicleDomain};
use std::collections::BTreeMap;
use std::net::SocketAddr;
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::net::UdpSocket;
use tokio::sync::watch;

const WAIT: Duration = Duration::from_secs(5);
const SWEEP_WAIT: Duration = Duration::from_secs(25);

#[derive(Default)]
struct Seen {
    heartbeats: BTreeMap<u8, (VehicleDomain, CompanionModeKind, ControlAuthority, bool)>,
    acks: Vec<(u8, CommandAckMsg)>,
    mission_acks: Vec<(u8, MissionAckMsg)>,
    mission_counts: Vec<(u8, MissionCountMsg)>,
    mission_requests: Vec<(u8, MissionRequestIntMsg)>,
    mission_items: Vec<(u8, MissionItemIntMsg)>,
    mission_currents: Vec<(u8, MissionCurrentMsg)>,
    mission_reached: Vec<(u8, u16)>,
}

struct MissionGcs {
    socket: Arc<UdpSocket>,
    target: SocketAddr,
    sysid: u8,
    compid: u8,
    seen: Arc<Mutex<Seen>>,
    seq: u8,
}

impl MissionGcs {
    async fn new(target: SocketAddr) -> Self {
        Self::new_with_ids(target, 255, 190).await
    }

    async fn new_with_ids(target: SocketAddr, sysid: u8, compid: u8) -> Self {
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
                                seen.heartbeats.insert(
                                    frame.system_id,
                                    (
                                        v.custom.domain,
                                        v.custom.companion_mode,
                                        v.custom.control_authority,
                                        v.armed,
                                    ),
                                );
                            }
                        }
                        MavlinkMessage::CommandAck(ack) => {
                            seen.acks.push((frame.system_id, ack));
                        }
                        MavlinkMessage::MissionAck(ack) => {
                            seen.mission_acks.push((frame.system_id, ack));
                        }
                        MavlinkMessage::MissionCount(cnt) => {
                            seen.mission_counts.push((frame.system_id, cnt));
                        }
                        MavlinkMessage::MissionRequestInt(req) => {
                            seen.mission_requests.push((frame.system_id, req));
                        }
                        MavlinkMessage::MissionItemInt(item) => {
                            seen.mission_items.push((frame.system_id, item));
                        }
                        MavlinkMessage::MissionCurrent(curr) => {
                            seen.mission_currents.push((frame.system_id, curr));
                        }
                        MavlinkMessage::MissionItemReached(MissionItemReachedMsg { seq }) => {
                            seen.mission_reached.push((frame.system_id, seq));
                        }
                        _ => {}
                    }
                }
            }
        });
        Self {
            socket,
            target,
            sysid,
            compid,
            seen,
            seq: 0,
        }
    }

    async fn send(&mut self, message: MavlinkMessage) {
        let frame = MavlinkFrame {
            sequence: self.seq,
            system_id: self.sysid,
            component_id: self.compid,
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

    async fn command(&mut self, sysid: u8, command: u16, params: [f32; 5]) -> u8 {
        let start_idx = self.seen.lock().unwrap().acks.len();
        let my_sys = self.sysid;
        let my_comp = self.compid;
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
        let ack = wait_until(WAIT, "command ack", || {
            let seen = self.seen.lock().unwrap();
            seen.acks[start_idx..]
                .iter()
                .find(|(s, a)| *s == sysid && a.command == command)
                .map(|(_, a)| *a)
        })
        .await;
        assert_eq!((ack.target_system, ack.target_component), (my_sys, my_comp));
        ack.result
    }

    async fn user_1(&mut self, sysid: u8, params: [f32; 5]) {
        let res = self.command(sysid, MAV_CMD_USER_1, params).await;
        assert_eq!(res, MAV_RESULT_ACCEPTED);
    }

    async fn send_user_1_raw(&mut self, sysid: u8, params: [f32; 5]) {
        self.send(MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: sysid,
            target_component: 1,
            command: MAV_CMD_USER_1,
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

    async fn velocity(&mut self, sysid: u8, vx: f32, vy: f32) {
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
                vy,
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

    async fn upload_mission(&mut self, sysid: u8, items: &[MissionItemIntMsg]) {
        let ack_start = self.seen.lock().unwrap().mission_acks.len();
        let mut req_idx = self.seen.lock().unwrap().mission_requests.len();
        let my_sys = self.sysid;
        let my_comp = self.compid;
        self.send(MavlinkMessage::MissionCount(MissionCountMsg {
            count: items.len() as u16,
            target_system: sysid,
            target_component: 1,
            mission_type: MAV_MISSION_TYPE_MISSION,
            opaque_id: 0,
        }))
        .await;
        for expected_seq in 0..items.len() as u16 {
            let req = wait_until(WAIT, "MISSION_REQUEST_INT", || {
                let seen = self.seen.lock().unwrap();
                seen.mission_requests[req_idx..]
                    .iter()
                    .find(|(s, r)| *s == sysid && r.seq == expected_seq)
                    .map(|(_, r)| *r)
            })
            .await;
            assert_eq!(
                (req.target_system, req.target_component, req.mission_type),
                (my_sys, my_comp, MAV_MISSION_TYPE_MISSION)
            );
            req_idx = self.seen.lock().unwrap().mission_requests.len();
            self.send(MavlinkMessage::MissionItemInt(
                items[usize::from(expected_seq)],
            ))
            .await;
        }
        let ack = wait_until(WAIT, "MISSION_ACK(ACCEPTED)", || {
            let seen = self.seen.lock().unwrap();
            seen.mission_acks[ack_start..]
                .iter()
                .find(|(s, _)| *s == sysid)
                .map(|(_, a)| *a)
        })
        .await;
        assert_eq!(
            (
                ack.target_system,
                ack.target_component,
                ack.ack_type,
                ack.mission_type,
                ack.opaque_id
            ),
            (
                my_sys,
                my_comp,
                MAV_MISSION_ACCEPTED,
                MAV_MISSION_TYPE_MISSION,
                0
            )
        );
    }

    async fn download_mission(&mut self, sysid: u8) -> Vec<MissionItemIntMsg> {
        let cnt_start = self.seen.lock().unwrap().mission_counts.len();
        let my_sys = self.sysid;
        let my_comp = self.compid;
        self.send(MavlinkMessage::MissionRequestList(MissionRequestListMsg {
            target_system: sysid,
            target_component: 1,
            mission_type: MAV_MISSION_TYPE_MISSION,
        }))
        .await;
        let cnt = wait_until(WAIT, "MISSION_COUNT", || {
            let seen = self.seen.lock().unwrap();
            seen.mission_counts[cnt_start..]
                .iter()
                .find(|(s, _)| *s == sysid)
                .map(|(_, c)| *c)
        })
        .await;
        assert_eq!(
            (
                cnt.target_system,
                cnt.target_component,
                cnt.mission_type,
                cnt.opaque_id
            ),
            (my_sys, my_comp, MAV_MISSION_TYPE_MISSION, 0)
        );
        let mut out = Vec::with_capacity(usize::from(cnt.count));
        for seq in 0..cnt.count {
            let item_start = self.seen.lock().unwrap().mission_items.len();
            self.send(MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
                seq,
                target_system: sysid,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
            }))
            .await;
            let item = wait_until(WAIT, "MISSION_ITEM_INT", || {
                let seen = self.seen.lock().unwrap();
                seen.mission_items[item_start..]
                    .iter()
                    .find(|(s, it)| *s == sysid && it.seq == seq)
                    .map(|(_, it)| *it)
            })
            .await;
            assert_eq!(
                (item.target_system, item.target_component, item.current),
                (my_sys, my_comp, 0)
            );
            out.push(item);
        }
        self.send(MavlinkMessage::MissionAck(MissionAckMsg {
            target_system: sysid,
            target_component: 1,
            ack_type: MAV_MISSION_ACCEPTED,
            mission_type: MAV_MISSION_TYPE_MISSION,
            opaque_id: 0,
        }))
        .await;
        out
    }

    fn reached_seqs(&self, sysid: u8) -> Vec<u16> {
        self.seen
            .lock()
            .unwrap()
            .mission_reached
            .iter()
            .filter_map(|&(s, q)| (s == sysid).then_some(q))
            .collect()
    }

    fn latest_current(&self, sysid: u8) -> Option<MissionCurrentMsg> {
        self.seen
            .lock()
            .unwrap()
            .mission_currents
            .iter()
            .rev()
            .find_map(|(s, c)| (*s == sysid).then_some(*c))
    }

    fn latest_hb(
        &self,
        sysid: u8,
    ) -> Option<(VehicleDomain, CompanionModeKind, ControlAuthority, bool)> {
        self.seen.lock().unwrap().heartbeats.get(&sysid).copied()
    }
}

fn waypoint(sysid: u8, seq: u16, north_m: f64, east_m: f64, param2: f32) -> MissionItemIntMsg {
    let pose = Wgs84Origin::default().project_ned_f64([north_m, east_m, 0.0], 0.0);
    MissionItemIntMsg {
        param1: 0.0,
        param2,
        param3: 0.0,
        param4: f32::NAN,
        x: pose.lat_deg_e7,
        y: pose.lon_deg_e7,
        z: 0.0,
        seq,
        command: MAV_CMD_NAV_WAYPOINT,
        target_system: sysid,
        target_component: 1,
        frame: MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        current: 0,
        autocontinue: 1,
        mission_type: MAV_MISSION_TYPE_MISSION,
    }
}

async fn wait_until<T>(limit: Duration, what: &str, mut f: impl FnMut() -> Option<T>) -> T {
    tokio::time::timeout(limit, async {
        loop {
            if let Some(v) = f() {
                return v;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap_or_else(|_| panic!("timed out waiting for {what}"))
}

async fn wait_obs(
    rx: &mut watch::Receiver<SimObservation>,
    limit: Duration,
    what: &str,
    pred: impl Fn(&SimObservation) -> bool,
) -> SimObservation {
    tokio::time::timeout(limit, async {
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

async fn arm_on_hold(gcs: &mut MissionGcs, runner: &SitlRunner, index: usize) {
    let sysid = runner.sysids()[index];
    let mut obs = runner.observation(index);
    let res = gcs.command(sysid, MAV_CMD_NAV_LOITER_UNLIM, [0.0; 5]).await;
    assert_eq!(res, MAV_RESULT_ACCEPTED);
    wait_obs(&mut obs, WAIT, "companion hold authority", |o| {
        o.authority == ControlAuthority::CompanionAutonomous
    })
    .await;
    gcs.user_1(sysid, [0.0, -1.0, 0.0, 0.0, 1.0]).await;
    wait_obs(&mut obs, WAIT, "armed", |o| o.armed).await;
    wait_until(WAIT, "armed CompanionAutonomous heartbeat", || {
        gcs.latest_hb(sysid)
            .filter(|(_, _, auth, armed)| *armed && *auth == ControlAuthority::CompanionAutonomous)
    })
    .await;
}

// spec: sitl-runner / Multi-domain 2D waypoint mission execution over `bbnav sitl` UDP
// spec: mavlink-edge / Bounded sans-I/O 0xB1 mission transfer, candidate staging, and progress telemetry
#[tokio::test]
async fn sitl_mission_upload_download_clear_rejections_and_quad_denial_over_udp() {
    let runner = start_sitl(&SitlRunConfig {
        vehicles: vec![
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ],
        mavlink_udp: "127.0.0.1:0".to_string(),
        ..SitlRunConfig::default()
    })
    .await
    .unwrap();
    let mut gcs = MissionGcs::new(runner.local_addr()).await;
    gcs.heartbeat().await;

    let quad = runner.sysids()[0];
    let rover = runner.sysids()[1];

    // Wait for initial empty MISSION_CURRENT from Rover (total = 65535, NO_MISSION).
    wait_until(WAIT, "initial empty MISSION_CURRENT", || {
        gcs.latest_current(rover).filter(|c| {
            c.total == MISSION_CURRENT_EMPTY_TOTAL && c.mission_state == MISSION_STATE_NO_MISSION
        })
    })
    .await;

    // Empty download replies count = 0.
    assert!(gcs.download_mission(rover).await.is_empty());

    // Rejection codes over live UDP: count == 0, count > 128, non-zero mission_type.
    for (count, mtype, expected) in [
        (0u16, MAV_MISSION_TYPE_MISSION, MAV_MISSION_INVALID),
        (129u16, MAV_MISSION_TYPE_MISSION, MAV_MISSION_NO_SPACE),
        (1u16, MAV_MISSION_TYPE_FENCE, MAV_MISSION_UNSUPPORTED),
    ] {
        let start = gcs.seen.lock().unwrap().mission_acks.len();
        gcs.send(MavlinkMessage::MissionCount(MissionCountMsg {
            count,
            target_system: rover,
            target_component: 1,
            mission_type: mtype,
            opaque_id: 0,
        }))
        .await;
        let ack = wait_until(WAIT, "rejection MISSION_ACK", || {
            let seen = gcs.seen.lock().unwrap();
            seen.mission_acks[start..]
                .iter()
                .find(|(s, _)| *s == rover)
                .map(|(_, a)| *a)
        })
        .await;
        assert_eq!(
            (
                ack.target_system,
                ack.target_component,
                ack.ack_type,
                ack.mission_type,
                ack.opaque_id
            ),
            (255, 190, expected, MAV_MISSION_TYPE_MISSION, 0)
        );
    }

    // Per-item rejections: bad frame, out-of-range lat, bad param2, out-of-order seq.
    let bad_items = [
        (
            {
                let mut w = waypoint(rover, 0, 5.0, 0.0, 0.0);
                w.frame = 3;
                w
            },
            MAV_MISSION_UNSUPPORTED_FRAME,
        ),
        (
            {
                let mut w = waypoint(rover, 0, 5.0, 0.0, 0.0);
                w.x = 900_000_001;
                w
            },
            MAV_MISSION_INVALID_PARAM5_X,
        ),
        (
            waypoint(rover, 0, 5.0, 0.0, 0.25),
            MAV_MISSION_INVALID_PARAM2,
        ),
        (
            waypoint(rover, 1, 5.0, 0.0, 0.0),
            MAV_MISSION_INVALID_SEQUENCE,
        ),
    ];
    for (bad_item, expected) in bad_items {
        let req_start = gcs.seen.lock().unwrap().mission_requests.len();
        let ack_start = gcs.seen.lock().unwrap().mission_acks.len();
        gcs.send(MavlinkMessage::MissionCount(MissionCountMsg {
            count: 2,
            target_system: rover,
            target_component: 1,
            mission_type: MAV_MISSION_TYPE_MISSION,
            opaque_id: 0,
        }))
        .await;
        wait_until(WAIT, "REQUEST_INT(0)", || {
            let seen = gcs.seen.lock().unwrap();
            seen.mission_requests[req_start..]
                .iter()
                .any(|(s, r)| {
                    *s == rover && r.seq == 0 && r.target_system == 255 && r.target_component == 190
                })
                .then_some(())
        })
        .await;
        gcs.send(MavlinkMessage::MissionItemInt(bad_item)).await;
        let ack = wait_until(WAIT, "item reject ACK", || {
            let seen = gcs.seen.lock().unwrap();
            seen.mission_acks[ack_start..]
                .iter()
                .find(|(s, _)| *s == rover)
                .map(|(_, a)| *a)
        })
        .await;
        assert_eq!(
            (ack.target_system, ack.target_component, ack.ack_type),
            (255, 190, expected)
        );
    }

    // Valid upload + full download round-trip + clear.
    let plan = vec![
        waypoint(rover, 0, 6.0, 0.0, 2.0),
        waypoint(rover, 1, 6.0, 6.0, 0.0),
        waypoint(rover, 2, 0.0, 6.0, 3.5),
    ];
    gcs.upload_mission(rover, &plan).await;
    let downloaded = gcs.download_mission(rover).await;
    assert_eq!(downloaded.len(), 3);
    for (got, exp) in downloaded.iter().zip(&plan) {
        assert_eq!(
            (got.seq, got.x, got.y, got.frame),
            (exp.seq, exp.x, exp.y, exp.frame)
        );
        assert_eq!(got.param2.to_bits(), exp.param2.to_bits());
        assert_eq!(got.current, 0);
    }

    let ack_start = gcs.seen.lock().unwrap().mission_acks.len();
    gcs.send(MavlinkMessage::MissionClearAll(MissionClearAllMsg {
        target_system: rover,
        target_component: 1,
        mission_type: MAV_MISSION_TYPE_MISSION,
    }))
    .await;
    let clear_ack = wait_until(WAIT, "clear ACK", || {
        let seen = gcs.seen.lock().unwrap();
        seen.mission_acks[ack_start..]
            .iter()
            .find(|(s, _)| *s == rover)
            .map(|(_, a)| *a)
    })
    .await;
    assert_eq!(
        (
            clear_ack.target_system,
            clear_ack.target_component,
            clear_ack.ack_type
        ),
        (255, 190, MAV_MISSION_ACCEPTED)
    );
    assert!(gcs.download_mission(rover).await.is_empty());

    // Quadcopter denies execution commands (300/193/224) even when armed.
    arm_on_hold(&mut gcs, &runner, 0).await;
    let q_plan = vec![waypoint(quad, 0, 5.0, 0.0, 2.0)];
    gcs.upload_mission(quad, &q_plan).await;
    assert_eq!(
        gcs.command(quad, MAV_CMD_MISSION_START, [0.0; 5]).await,
        MAV_RESULT_DENIED
    );
    assert_eq!(
        gcs.command(quad, MAV_CMD_DO_PAUSE_CONTINUE, [0.0; 5]).await,
        MAV_RESULT_DENIED
    );
    assert_eq!(
        gcs.command(quad, MAV_CMD_DO_SET_MISSION_CURRENT, [0.0; 5])
            .await,
        MAV_RESULT_DENIED
    );

    runner.shutdown().await;
}

// spec: sitl-runner / Multi-domain 2D waypoint mission execution over `bbnav sitl` UDP
// spec: mavlink-edge / Clean-room 2D Pure Pursuit waypoint follower over WGS84 local-NED projection
#[tokio::test]
async fn sitl_rover_boustrophedon_hairpin_and_surface_boat_cross_current_sweeps_complete_to_hold() {
    let runner = start_sitl(&SitlRunConfig {
        vehicles: vec![VehicleDomain::Rover, VehicleDomain::SurfaceBoat],
        mavlink_udp: "127.0.0.1:0".to_string(),
        ..SitlRunConfig::default()
    })
    .await
    .unwrap();
    let mut gcs = MissionGcs::new(runner.local_addr()).await;
    gcs.heartbeat().await;

    let rover = runner.sysids()[0];
    let boat = runner.sysids()[1];
    arm_on_hold(&mut gcs, &runner, 0).await;
    arm_on_hold(&mut gcs, &runner, 1).await;

    // Rover boustrophedon (lawnmower) sweep with 180-deg hairpin reversal:
    // Lane spacing 7.0 m > 2 * 3.0 m Rover Ackermann min turn radius.
    let rover_plan = vec![
        waypoint(rover, 0, 7.0, 0.0, 2.0),
        waypoint(rover, 1, 7.0, 7.0, 2.0),
        waypoint(rover, 2, 0.0, 7.0, 2.0),
        waypoint(rover, 3, 0.0, 14.0, 2.0),
    ];
    gcs.upload_mission(rover, &rover_plan).await;

    // SurfaceBoat sweep under 0.45 m/s East cross-current drift via MAV_CMD_USER_1.
    gcs.user_1(boat, [0.0, -1.0, 0.0, 0.45, -1.0]).await;
    let boat_plan = vec![
        waypoint(boat, 0, 7.0, 0.0, 2.5),
        waypoint(boat, 1, 7.0, 6.0, 2.5),
        waypoint(boat, 2, 0.0, 6.0, 2.5),
    ];
    gcs.upload_mission(boat, &boat_plan).await;

    assert_eq!(
        gcs.command(rover, MAV_CMD_MISSION_START, [0.0; 5]).await,
        MAV_RESULT_ACCEPTED
    );
    assert_eq!(
        gcs.command(boat, MAV_CMD_MISSION_START, [0.0; 5]).await,
        MAV_RESULT_ACCEPTED
    );

    // Confirm both report 0xB1 AutonomousVelocity under CompanionAutonomous while Running.
    wait_until(WAIT, "rover 0xB1 AutonomousVelocity", || {
        gcs.latest_hb(rover).filter(|&(d, m, a, armed)| {
            d == VehicleDomain::Rover
                && m == CompanionModeKind::AutonomousVelocity
                && a == ControlAuthority::CompanionAutonomous
                && armed
        })
    })
    .await;
    wait_until(WAIT, "boat 0xB1 AutonomousVelocity", || {
        gcs.latest_hb(boat).filter(|&(d, m, a, armed)| {
            d == VehicleDomain::SurfaceBoat
                && m == CompanionModeKind::AutonomousVelocity
                && a == ControlAuthority::CompanionAutonomous
                && armed
        })
    })
    .await;

    // Wait for both sweeps to complete (including 180-deg Rover hairpin & Boat cross-current).
    wait_until(SWEEP_WAIT, "rover sweep complete", || {
        gcs.latest_current(rover)
            .filter(|c| c.mission_state == MISSION_STATE_COMPLETE && c.seq == 3)
    })
    .await;
    wait_until(SWEEP_WAIT, "boat sweep complete", || {
        gcs.latest_current(boat)
            .filter(|c| c.mission_state == MISSION_STATE_COMPLETE && c.seq == 2)
    })
    .await;

    assert_eq!(gcs.reached_seqs(rover), vec![0, 1, 2, 3]);
    assert_eq!(gcs.reached_seqs(boat), vec![0, 1, 2]);

    // Both transition to HoldPosition on completion and reach final waypoints within acceptance.
    wait_until(WAIT, "rover completion HoldPosition", || {
        gcs.latest_hb(rover)
            .filter(|&(_, m, _, _)| m == CompanionModeKind::HoldPosition)
    })
    .await;
    wait_until(WAIT, "boat completion HoldPosition", || {
        gcs.latest_hb(boat)
            .filter(|&(_, m, _, _)| m == CompanionModeKind::HoldPosition)
    })
    .await;

    let mut rover_obs = runner.observation(0);
    let r_final = wait_obs(&mut rover_obs, WAIT, "rover braked at final WP", |o| {
        let speed = o.state.vel_ned_m_s[0].hypot(o.state.vel_ned_m_s[1]);
        speed < 0.25
    })
    .await;
    let r_err = (f64::from(r_final.state.pos_ned_m[0]) - 0.0)
        .hypot(f64::from(r_final.state.pos_ned_m[1]) - 14.0);
    assert!(r_err <= 3.0, "rover final error too large: {r_err:.2} m");

    let boat_obs = *runner.observation(1).borrow();
    let b_err = (f64::from(boat_obs.state.pos_ned_m[0]) - 0.0)
        .hypot(f64::from(boat_obs.state.pos_ned_m[1]) - 6.0);
    assert!(b_err <= 4.0, "boat final error too large: {b_err:.2} m");

    runner.shutdown().await;
}

// spec: sitl-runner / Multi-domain 2D waypoint mission execution over `bbnav sitl` UDP
// spec: mavlink-edge / Single-shot mission execution commands, 0xB1 reporting, and fail-closed authority takeover
#[tokio::test]
async fn sitl_mission_pause_resume_set_current_takeovers_disarm_and_gcs_silence_completion() {
    let runner = start_sitl(&SitlRunConfig {
        vehicles: vec![VehicleDomain::Rover],
        mavlink_udp: "127.0.0.1:0".to_string(),
        ..SitlRunConfig::default()
    })
    .await
    .unwrap();
    let mut gcs = MissionGcs::new(runner.local_addr()).await;
    gcs.heartbeat().await;

    let rover = runner.sysids()[0];
    let mut obs = runner.observation(0);
    arm_on_hold(&mut gcs, &runner, 0).await;

    let plan = vec![
        waypoint(rover, 0, 15.0, 0.0, 2.0),
        waypoint(rover, 1, 30.0, 0.0, 2.0),
        waypoint(rover, 2, 45.0, 0.0, 2.0),
    ];
    gcs.upload_mission(rover, &plan).await;
    assert_eq!(
        gcs.command(rover, MAV_CMD_MISSION_START, [0.0; 5]).await,
        MAV_RESULT_ACCEPTED
    );
    wait_obs(&mut obs, WAIT, "rover launched and moving North", |o| {
        o.has_launched && o.state.vel_ned_m_s[0] > 0.5
    })
    .await;

    // 1. Pause -> SetCurrent(1) while Paused (no motion!) -> Resume.
    assert_eq!(
        gcs.command(rover, MAV_CMD_DO_PAUSE_CONTINUE, [0.0; 5])
            .await,
        MAV_RESULT_ACCEPTED
    );
    wait_until(WAIT, "PAUSED seq 0", || {
        gcs.latest_current(rover)
            .filter(|c| c.mission_state == MISSION_STATE_PAUSED && c.seq == 0)
    })
    .await;
    wait_obs(&mut obs, WAIT, "rover stopped on pause", |o| {
        o.state.vel_ned_m_s[0].hypot(o.state.vel_ned_m_s[1]) < 0.2
    })
    .await;
    assert_eq!(
        gcs.command(
            rover,
            MAV_CMD_DO_SET_MISSION_CURRENT,
            [1.0, 0.0, 0.0, 0.0, 0.0]
        )
        .await,
        MAV_RESULT_ACCEPTED
    );
    wait_until(WAIT, "PAUSED seq 1", || {
        gcs.latest_current(rover)
            .filter(|c| c.mission_state == MISSION_STATE_PAUSED && c.seq == 1)
    })
    .await;
    tokio::time::sleep(Duration::from_millis(120)).await;
    assert!(obs.borrow().state.vel_ned_m_s[0].abs() < 0.2);

    assert_eq!(
        gcs.command(rover, MAV_CMD_DO_PAUSE_CONTINUE, [1.0, 0.0, 0.0, 0.0, 0.0])
            .await,
        MAV_RESULT_ACCEPTED
    );
    wait_obs(&mut obs, WAIT, "rover resumed moving", |o| {
        o.state.vel_ned_m_s[0] > 0.5
    })
    .await;

    // 2. DirectCrsfOverride pre-emption -> releasing RC holds position without auto-resume!
    gcs.user_1(rover, [0.0, 1.0, 0.0, 0.0, -1.0]).await;
    wait_obs(&mut obs, WAIT, "DirectCrsfOverride active", |o| {
        o.authority == ControlAuthority::DirectCrsfOverride
    })
    .await;
    wait_until(WAIT, "PAUSED after RC override", || {
        gcs.latest_current(rover)
            .filter(|c| c.mission_state == MISSION_STATE_PAUSED && c.seq == 1)
    })
    .await;
    gcs.user_1(rover, [0.0, 0.0, 0.0, 0.0, -1.0]).await;
    wait_obs(&mut obs, WAIT, "RC released to HoldPosition", |o| {
        o.authority == ControlAuthority::CompanionAutonomous
            && o.state.vel_ned_m_s[0].hypot(o.state.vel_ned_m_s[1]) < 0.2
    })
    .await;
    tokio::time::sleep(Duration::from_millis(150)).await;
    assert_eq!(
        gcs.latest_current(rover).unwrap().mission_state,
        MISSION_STATE_PAUSED
    );
    assert_eq!(
        gcs.latest_hb(rover).unwrap().1,
        CompanionModeKind::HoldPosition
    );

    // 3. #84 teleop takeover (OPEN-Q-3 Option 1): live P2 steering, then > 300 ms release -> P3 HoldPosition!
    assert_eq!(
        gcs.command(rover, MAV_CMD_DO_PAUSE_CONTINUE, [1.0, 0.0, 0.0, 0.0, 0.0])
            .await,
        MAV_RESULT_ACCEPTED
    );
    wait_until(WAIT, "ACTIVE before teleop takeover", || {
        gcs.latest_current(rover)
            .filter(|c| c.mission_state == MISSION_STATE_ACTIVE && c.seq == 1)
    })
    .await;
    gcs.velocity(rover, 1.5, 0.0).await;
    wait_obs(&mut obs, WAIT, "live P2 CompanionTeleop", |o| {
        o.authority == ControlAuthority::CompanionTeleop
    })
    .await;
    wait_until(WAIT, "PAUSED after #84 takeover", || {
        gcs.latest_current(rover)
            .filter(|c| c.mission_state == MISSION_STATE_PAUSED && c.seq == 1)
    })
    .await;
    // Stop sending #84 -> past 300 ms deadman, companion stages P3 HoldPosition (no auto-resume!).
    wait_until(WAIT, "HoldPosition after teleop takeover release", || {
        gcs.latest_hb(rover).filter(|&(_, m, a, _)| {
            m == CompanionModeKind::HoldPosition && a == ControlAuthority::CompanionAutonomous
        })
    })
    .await;
    assert_eq!(
        gcs.latest_current(rover).unwrap().mission_state,
        MISSION_STATE_PAUSED
    );
    assert_eq!(gcs.latest_current(rover).unwrap().seq, 1);

    // 4. 350 ms trunk blackout -> McuFailsafe -> trunk recovery holds position without auto-resume!
    assert_eq!(
        gcs.command(rover, MAV_CMD_DO_PAUSE_CONTINUE, [1.0, 0.0, 0.0, 0.0, 0.0])
            .await,
        MAV_RESULT_ACCEPTED
    );
    wait_until(WAIT, "ACTIVE before blackout", || {
        gcs.latest_current(rover)
            .filter(|c| c.mission_state == MISSION_STATE_ACTIVE)
    })
    .await;
    gcs.user_1(rover, [350.0, -1.0, 0.0, 0.0, -1.0]).await;
    wait_obs(&mut obs, WAIT, "McuFailsafe during blackout", |o| {
        o.authority == ControlAuthority::McuFailsafe
    })
    .await;
    wait_obs(&mut obs, WAIT, "recovered to HoldPosition", |o| {
        o.authority == ControlAuthority::CompanionAutonomous
            && o.state.vel_ned_m_s[0].hypot(o.state.vel_ned_m_s[1]) < 0.2
    })
    .await;
    wait_until(WAIT, "PAUSED after blackout recovery", || {
        gcs.latest_current(rover)
            .filter(|c| c.mission_state == MISSION_STATE_PAUSED && c.seq == 1)
    })
    .await;
    assert_eq!(
        gcs.latest_hb(rover).unwrap().1,
        CompanionModeKind::HoldPosition
    );

    // 5. Disarm transitions runner to Idle (preserving waypoints); re-arm denies Continue.
    gcs.user_1(rover, [0.0, -1.0, 0.0, 0.0, 0.0]).await;
    wait_obs(&mut obs, WAIT, "disarmed", |o| !o.armed).await;
    wait_until(WAIT, "NOT_STARTED after disarm", || {
        gcs.latest_current(rover)
            .filter(|c| c.mission_state == MISSION_STATE_NOT_STARTED && c.seq == 0 && c.total == 3)
    })
    .await;
    gcs.user_1(rover, [0.0, -1.0, 0.0, 0.0, 1.0]).await;
    wait_obs(&mut obs, WAIT, "re-armed", |o| o.armed).await;
    assert_eq!(
        gcs.command(rover, MAV_CMD_DO_PAUSE_CONTINUE, [1.0, 0.0, 0.0, 0.0, 0.0])
            .await,
        MAV_RESULT_DENIED
    );

    // 6. GCS heartbeat silence continues active mission to Completed -> HoldPosition!
    let pos = obs.borrow().state.pos_ned_m;
    let short_plan = vec![waypoint(
        rover,
        0,
        f64::from(pos[0]) + 5.0,
        f64::from(pos[1]),
        2.0,
    )];
    gcs.upload_mission(rover, &short_plan).await;
    assert_eq!(
        gcs.command(rover, MAV_CMD_MISSION_START, [0.0; 5]).await,
        MAV_RESULT_ACCEPTED
    );
    // Send ZERO GCS heartbeats while Rover finishes the 5 m leg (~2-3 s) and enters HoldPosition.
    wait_until(
        Duration::from_secs(10),
        "GCS-silence mission complete",
        || {
            gcs.latest_current(rover)
                .filter(|c| c.mission_state == MISSION_STATE_COMPLETE && c.seq == 0)
        },
    )
    .await;
    wait_until(WAIT, "HoldPosition after GCS-silence completion", || {
        gcs.latest_hb(rover).filter(|&(_, m, a, _)| {
            m == CompanionModeKind::HoldPosition && a == ControlAuthority::CompanionAutonomous
        })
    })
    .await;
    assert!(!gcs.reached_seqs(rover).is_empty());

    runner.shutdown().await;
}

// spec: sitl-runner / Multi-domain 2D waypoint mission execution over `bbnav sitl` UDP
// spec: mavlink-edge / Single-shot mission execution commands, 0xB1 reporting, and fail-closed authority takeover
#[tokio::test]
async fn sitl_brief_rc_override_pulse_never_resumes_mission() {
    let runner = start_sitl(&SitlRunConfig {
        vehicles: vec![VehicleDomain::Rover],
        mavlink_udp: "127.0.0.1:0".to_string(),
        ..SitlRunConfig::default()
    })
    .await
    .unwrap();
    let mut gcs = MissionGcs::new(runner.local_addr()).await;
    gcs.heartbeat().await;

    let rover = runner.sysids()[0];
    let mut obs = runner.observation(0);
    arm_on_hold(&mut gcs, &runner, 0).await;

    let plan = vec![waypoint(rover, 0, 100.0, 0.0, 2.0)];
    gcs.upload_mission(rover, &plan).await;
    assert_eq!(
        gcs.command(rover, MAV_CMD_MISSION_START, [0.0; 5]).await,
        MAV_RESULT_ACCEPTED
    );
    wait_obs(&mut obs, WAIT, "rover launched on 100m leg", |o| {
        o.has_launched && o.state.vel_ned_m_s[0] > 0.5
    })
    .await;

    // 1. Exact Round 2 Finding 1a reproducer: raw USER_1 override ON, wait ONLY for actual 1 kHz
    //    `SimObservation.authority == DirectCrsfOverride` (not reported_authority or #42 PAUSED),
    //    then immediately send raw USER_1 override OFF without waiting for ACK!
    let p1_ticks_before = obs.borrow_and_update().stop_counters.p1_override_ticks;
    gcs.send_user_1_raw(rover, [0.0, 1.0, 0.0, 0.0, -1.0]).await;
    wait_obs(&mut obs, WAIT, "1 kHz DirectCrsfOverride", |o| {
        o.authority == ControlAuthority::DirectCrsfOverride
    })
    .await;
    gcs.send_user_1_raw(rover, [0.0, 0.0, 0.0, 0.0, -1.0]).await;

    // Rover MUST pause to HoldPosition and stay stopped without auto-resuming even if the P1
    // pulse lived wholly between 4 ms telemetry reports.
    wait_until(WAIT, "PAUSED after 1 kHz RC pulse", || {
        gcs.latest_current(rover)
            .filter(|c| c.mission_state == MISSION_STATE_PAUSED && c.seq == 0)
    })
    .await;
    wait_obs(&mut obs, WAIT, "zero_motion after 1 kHz RC pulse", |o| {
        o.authority == ControlAuthority::CompanionAutonomous && o.zero_motion
    })
    .await;
    tokio::time::sleep(Duration::from_millis(1_150)).await;
    let settled = *obs.borrow_and_update();
    assert!(
        settled.stop_counters.p1_override_ticks > p1_ticks_before,
        "1 kHz P1 latch must have recorded the pulse"
    );
    assert!(
        settled.zero_motion,
        "rover resumed motion after 1 kHz RC pulse: {settled:?}"
    );
    assert_eq!(
        gcs.latest_current(rover).unwrap().mission_state,
        MISSION_STATE_PAUSED
    );
    assert_eq!(
        gcs.latest_hb(rover).unwrap().1,
        CompanionModeKind::HoldPosition
    );

    // 2. Exact Round 2 Finding 1b reproducer: resume running leg, apply P1, wait for reported P1,
    //    send Continue and Start while override is STILL ON -> BOTH MUST return DENIED with zero
    //    #42 ACTIVE burst, and releasing override MUST remain PAUSED and stopped until an explicit
    //    new Continue after recovery.
    assert_eq!(
        gcs.command(rover, MAV_CMD_DO_PAUSE_CONTINUE, [1.0, 0.0, 0.0, 0.0, 0.0])
            .await,
        MAV_RESULT_ACCEPTED
    );
    wait_obs(&mut obs, WAIT, "rover resumed on 100m leg", |o| {
        !o.zero_motion && o.state.vel_ned_m_s[0] > 0.5
    })
    .await;

    gcs.user_1(rover, [0.0, 1.0, 0.0, 0.0, -1.0]).await;
    wait_obs(&mut obs, WAIT, "reported DirectCrsfOverride", |o| {
        o.reported_authority == ControlAuthority::DirectCrsfOverride
    })
    .await;
    let cur_idx_before_deny = gcs.seen.lock().unwrap().mission_currents.len();
    assert_eq!(
        gcs.command(rover, MAV_CMD_DO_PAUSE_CONTINUE, [1.0, 0.0, 0.0, 0.0, 0.0])
            .await,
        MAV_RESULT_DENIED,
        "Continue during active P1 must return DENIED"
    );
    assert_eq!(
        gcs.command(rover, MAV_CMD_MISSION_START, [0.0; 5]).await,
        MAV_RESULT_DENIED,
        "Start during active P1 must return DENIED"
    );
    gcs.heartbeat().await;
    assert_eq!(
        gcs.command(rover, MAV_CMD_DO_PAUSE_CONTINUE, [1.0, 0.0, 0.0, 0.0, 0.0])
            .await,
        MAV_RESULT_DENIED,
        "Continue after Heartbeat drain during active P1 must return DENIED"
    );
    gcs.user_1(rover, [0.0, 0.0, 0.0, 0.0, -1.0]).await;
    wait_obs(
        &mut obs,
        WAIT,
        "zero_motion after denied Continue/Start",
        |o| o.authority == ControlAuthority::CompanionAutonomous && o.zero_motion,
    )
    .await;
    tokio::time::sleep(Duration::from_millis(1_150)).await;
    let denied_currents = gcs.seen.lock().unwrap().mission_currents[cur_idx_before_deny..].to_vec();
    assert!(
        !denied_currents
            .iter()
            .any(|(s, c)| *s == rover && c.mission_state == MISSION_STATE_ACTIVE),
        "denied Continue/Start during P1 must emit zero ACTIVE bursts: {denied_currents:?}"
    );
    assert!(obs.borrow_and_update().zero_motion);
    assert_eq!(
        gcs.latest_current(rover).unwrap().mission_state,
        MISSION_STATE_PAUSED
    );
    // Explicit new Continue AFTER recovery succeeds and resumes motion.
    assert_eq!(
        gcs.command(rover, MAV_CMD_DO_PAUSE_CONTINUE, [1.0, 0.0, 0.0, 0.0, 0.0])
            .await,
        MAV_RESULT_ACCEPTED
    );
    wait_obs(
        &mut obs,
        WAIT,
        "rover resumed after recovery Continue",
        |o| !o.zero_motion && o.state.vel_ned_m_s[0] > 0.5,
    )
    .await;

    // 3. Exact Round 2 Finding 2 reproducer: send #84 at 1.5 m/s -> wait for live P2 -> apply P1
    //    -> send Heartbeat after P1 report -> wait 5 ms -> release P1 -> must NOT revert to the
    //    stale pre-P1 nonzero P2 command!
    gcs.velocity(rover, 1.5, 0.0).await;
    wait_obs(&mut obs, WAIT, "live P2 teleop motion", |o| {
        o.authority == ControlAuthority::CompanionTeleop && !o.zero_motion
    })
    .await;
    let pre_p1_source_us = obs.borrow_and_update().last_command_source_mcu_us;
    gcs.user_1(rover, [0.0, 1.0, 0.0, 0.0, -1.0]).await;
    wait_obs(&mut obs, WAIT, "reported P1 during teleop", |o| {
        o.reported_authority == ControlAuthority::DirectCrsfOverride
    })
    .await;
    gcs.heartbeat().await;
    tokio::time::sleep(Duration::from_millis(5)).await;
    gcs.user_1(rover, [0.0, 0.0, 0.0, 0.0, -1.0]).await;
    wait_obs(&mut obs, WAIT, "released from P1 to HoldPosition", |o| {
        o.authority != ControlAuthority::DirectCrsfOverride
    })
    .await;
    for _ in 0..20 {
        let cur = *obs.borrow_and_update();
        assert!(
            !(cur.authority == ControlAuthority::CompanionTeleop
                && !cur.zero_motion
                && cur.last_command_source_mcu_us == pre_p1_source_us),
            "released P1 reverted to stale pre-P1 nonzero P2 command: {cur:?}"
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(obs.borrow_and_update().zero_motion);

    runner.shutdown().await;
}

// spec: sitl-runner / Multi-domain 2D waypoint mission execution over `bbnav sitl` UDP
// spec: mavlink-edge / Bounded sans-I/O 0xB1 mission transfer, candidate staging, and progress telemetry
#[tokio::test]
async fn sitl_two_socket_upload_routing_over_live_udp() {
    let runner = start_sitl(&SitlRunConfig {
        vehicles: vec![VehicleDomain::Rover],
        mavlink_udp: "127.0.0.1:0".to_string(),
        ..SitlRunConfig::default()
    })
    .await
    .unwrap();
    let rover = runner.sysids()[0];
    let mut gcs_a = MissionGcs::new_with_ids(runner.local_addr(), 255, 190).await;
    let mut gcs_b = MissionGcs::new_with_ids(runner.local_addr(), 254, 190).await;

    // 1. Socket A initiates COUNT(1), Socket B sends HEARTBEAT -> A gets retries & timeout
    //    OPERATION_CANCELLED, while B receives zero REQUEST_INT and zero OPERATION_CANCELLED.
    gcs_a
        .send(MavlinkMessage::MissionCount(MissionCountMsg {
            count: 1,
            target_system: rover,
            target_component: 1,
            mission_type: MAV_MISSION_TYPE_MISSION,
            opaque_id: 0,
        }))
        .await;
    wait_until(WAIT, "A initial REQUEST_INT(0)", || {
        let seen = gcs_a.seen.lock().unwrap();
        seen.mission_requests
            .iter()
            .any(|(s, r)| *s == rover && r.seq == 0 && r.target_system == 255)
            .then_some(())
    })
    .await;
    gcs_b.heartbeat().await;

    wait_until(WAIT, "A receives OPERATION_CANCELLED timeout", || {
        let seen = gcs_a.seen.lock().unwrap();
        seen.mission_acks
            .iter()
            .any(|(s, a)| {
                *s == rover
                    && a.ack_type == MAV_MISSION_OPERATION_CANCELLED
                    && a.target_system == 255
                    && a.target_component == 190
            })
            .then_some(())
    })
    .await;
    assert!(
        gcs_a.seen.lock().unwrap().mission_requests.len() >= 2,
        "A must receive retries despite B heartbeat"
    );
    assert!(
        gcs_b.seen.lock().unwrap().mission_requests.is_empty(),
        "B must not receive A's upload retries"
    );
    assert!(
        gcs_b.seen.lock().unwrap().mission_acks.is_empty(),
        "B must not receive A's timeout ACK"
    );

    // 2. Arm and upload via B, then A starts COUNT(1), then B sends MISSION_START ->
    //    B receives COMMAND_ACK(ACCEPTED), A receives OPERATION_CANCELLED!
    arm_on_hold(&mut gcs_b, &runner, 0).await;
    let plan = vec![waypoint(rover, 0, 20.0, 0.0, 2.0)];
    gcs_b.upload_mission(rover, &plan).await;

    let a_req_start = gcs_a.seen.lock().unwrap().mission_requests.len();
    let a_ack_start = gcs_a.seen.lock().unwrap().mission_acks.len();
    let b_ack_start = gcs_b.seen.lock().unwrap().mission_acks.len();
    gcs_a
        .send(MavlinkMessage::MissionCount(MissionCountMsg {
            count: 1,
            target_system: rover,
            target_component: 1,
            mission_type: MAV_MISSION_TYPE_MISSION,
            opaque_id: 0,
        }))
        .await;
    wait_until(WAIT, "A staging REQUEST_INT(0)", || {
        let seen = gcs_a.seen.lock().unwrap();
        seen.mission_requests[a_req_start..]
            .iter()
            .any(|(s, r)| {
                *s == rover && r.seq == 0 && r.target_system == 255 && r.target_component == 190
            })
            .then_some(())
    })
    .await;
    assert_eq!(
        gcs_b.command(rover, MAV_CMD_MISSION_START, [0.0; 5]).await,
        MAV_RESULT_ACCEPTED
    );
    wait_until(
        WAIT,
        "A receives Start-triggered OPERATION_CANCELLED",
        || {
            let seen = gcs_a.seen.lock().unwrap();
            seen.mission_acks[a_ack_start..]
                .iter()
                .any(|(s, a)| {
                    *s == rover
                        && a.ack_type == MAV_MISSION_OPERATION_CANCELLED
                        && a.target_system == 255
                        && a.target_component == 190
                })
                .then_some(())
        },
    )
    .await;
    assert!(
        gcs_b.seen.lock().unwrap().mission_acks[b_ack_start..].is_empty(),
        "B must not receive A's cancellation ACK"
    );

    runner.shutdown().await;
}
