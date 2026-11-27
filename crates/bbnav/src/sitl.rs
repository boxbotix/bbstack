// SPDX-License-Identifier: Apache-2.0 OR MIT

//! `bbnav sitl` (#24): simulated vehicles behind one MAVLink v2 UDP socket.
//!
//! Each vehicle is a [`VirtualReflexNode`] with physics, joined to its own companion trunk
//! ([`spawn_companion_trunk_io`]) over a [`tokio::io::duplex`] byte stream. One edge loop owns the
//! UDP socket and one [`MavlinkEdgeAdapter`] per vehicle at [`LinkTier::SitlLocal`]; accepted
//! `MAV_CMD_USER_1` directives reach the vehicle's node as trunk blackouts, synthetic CRSF
//! receiver switches and drift.

use crate::mavlink::{
    AttitudeObservation, EdgeIngress, EdgeStateInput, GlobalPositionSample, GroundContact,
    LinkTier, LocalPositionSample, MAV_COMP_ID_AUTOPILOT1, MainloopLoad, MavlinkEdgeAdapter,
    MavlinkStreamParser, MavlinkUdpBind, SitlFaultDirective, bind_mavlink_udp, encode_frame,
};
use crate::trunk::{
    CompanionTrunkHandle, LinkHealthState, TrunkConfig, TrunkHealthSnapshot,
    spawn_companion_trunk_io,
};
use bbcrsf::{
    CRSF_MAX_PACKET_LEN, CRSF_TICKS_MID, CRSF_TICKS_MIN, LinkStatistics, encode_link_statistics,
};
use bbsim::{SitlConfig, SitlVehicle, VehicleState, VirtualReflexNode, Wgs84Pose, crsf_rc_frame};
use bbwire::{CompanionMode, ControlAuthority, McuTelemetry, VehicleDomain};
use std::net::SocketAddr;
use std::time::Duration;
use tokio::io::{AsyncReadExt, AsyncWriteExt, DuplexStream};
use tokio::net::UdpSocket;
use tokio::sync::{mpsc, watch};
use tokio::task::JoinHandle;
use tokio::time::{Instant, MissedTickBehavior};

/// Synthetic CRSF receiver burst period (link statistics + channels every `2_000 us`).
pub const SITL_RC_PERIOD_US: u64 = 2_000;
/// Edge loop period: adapter modes are restaged and telemetry scheduled every `20 ms`.
pub const SITL_EDGE_PERIOD_US: u64 = 20_000;
/// MCU clock offset step: vehicle `i` runs its MCU clock `(i + 1) s` ahead of the companion.
pub const SITL_MCU_OFFSET_STEP_US: u64 = 1_000_000;

/// `bbnav sitl` configuration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SitlRunConfig {
    pub vehicles: Vec<VehicleDomain>,
    pub sysid_base: u8,
    pub mavlink_udp: String,
    pub allow_network_bind: bool,
    pub duration_ms: Option<u64>,
}

impl Default for SitlRunConfig {
    fn default() -> Self {
        Self {
            vehicles: Vec::new(),
            sysid_base: 1,
            mavlink_udp: crate::mavlink::DEFAULT_MAVLINK_UDP_BIND.to_string(),
            allow_network_bind: false,
            duration_ms: None,
        }
    }
}

fn parse_domain(name: &str) -> Result<VehicleDomain, String> {
    match name {
        "quad" => Ok(VehicleDomain::Quadcopter),
        "rover" => Ok(VehicleDomain::Rover),
        "boat" => Ok(VehicleDomain::SurfaceBoat),
        other => Err(format!(
            "unknown vehicle '{other}' (expected quad, rover or boat)"
        )),
    }
}

/// Parses `bbnav sitl --vehicles <quad|rover|boat>[,..] [--sysid-base <1..=254>]
/// [--mavlink-udp <ip:port>] [--mavlink-allow-network-bind] [--duration-ms <N>]`.
pub fn parse_sitl_args(args: &[String]) -> Result<SitlRunConfig, String> {
    let mut cfg = SitlRunConfig::default();
    let mut iter = args.iter();
    while let Some(flag) = iter.next() {
        let mut value = || {
            iter.next()
                .ok_or_else(|| format!("missing value for {flag}"))
        };
        match flag.as_str() {
            "--vehicles" => {
                cfg.vehicles = value()?
                    .split(',')
                    .map(parse_domain)
                    .collect::<Result<_, _>>()?;
            }
            "--sysid-base" => {
                let val = value()?;
                cfg.sysid_base = val
                    .parse::<u8>()
                    .map_err(|e| format!("invalid --sysid-base '{val}': {e}"))?;
            }
            "--mavlink-udp" => cfg.mavlink_udp.clone_from(value()?),
            crate::mavlink::MAVLINK_NETWORK_BIND_FLAG => cfg.allow_network_bind = true,
            "--duration-ms" => {
                let val = value()?;
                let ms = val
                    .parse::<u64>()
                    .map_err(|e| format!("invalid --duration-ms '{val}': {e}"))?;
                if ms == 0 {
                    return Err("--duration-ms must be > 0".to_string());
                }
                cfg.duration_ms = Some(ms);
            }
            unknown => return Err(format!("unknown argument '{unknown}'")),
        }
    }
    if cfg.vehicles.is_empty() {
        return Err("--vehicles needs at least one of quad, rover, boat".to_string());
    }
    let last = u16::from(cfg.sysid_base) + cfg.vehicles.len() as u16 - 1;
    if cfg.sysid_base == 0 || last > 254 {
        return Err(format!(
            "system ids {}..={last} must lie in 1..=254",
            cfg.sysid_base
        ));
    }
    Ok(cfg)
}

/// Fault-lab switch state for one vehicle, on its MCU clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FaultState {
    /// Companion trunk bytes are dropped both ways while `now < blackout_until_us`.
    pub blackout_until_us: Option<u64>,
    pub override_high: bool,
    pub arm_high: bool,
}

impl FaultState {
    /// Applies a directive received at MCU time `now_us`: a positive blackout replaces any active
    /// one, `0` leaves it unchanged; `None` switches stay as they are.
    pub fn apply(&mut self, now_us: u64, directive: &SitlFaultDirective) {
        if directive.trunk_blackout_ms > 0 {
            self.blackout_until_us =
                Some(now_us.saturating_add(u64::from(directive.trunk_blackout_ms) * 1_000));
        }
        if let Some(on) = directive.crsf_override_active {
            self.override_high = on;
        }
        if let Some(on) = directive.arm_switch_high {
            self.arm_high = on;
        }
    }

    #[must_use]
    pub fn blackout_active(&self, now_us: u64) -> bool {
        self.blackout_until_us.is_some_and(|until| now_us < until)
    }
}

/// Routes `param3, param4` drift: water current on a boat, horizontal wind on a quad, nothing on
/// a rover.
pub fn apply_drift(domain: VehicleDomain, physics: &mut SitlVehicle, drift_ned_m_s: [f32; 2]) {
    match domain {
        VehicleDomain::SurfaceBoat => physics.set_current_ned_m_s(drift_ned_m_s),
        VehicleDomain::Quadcopter => {
            physics.set_wind_ned_m_s([drift_ned_m_s[0], drift_ned_m_s[1], 0.0]);
        }
        VehicleDomain::Rover => {}
    }
}

/// One synthetic receiver burst: `0x14` link statistics then centred, idle-throttle channels.
fn synthetic_rc_burst(arm_high: bool, override_high: bool) -> Vec<u8> {
    let mut buf = [0u8; CRSF_MAX_PACKET_LEN];
    let stats = LinkStatistics {
        uplink_rssi_ant1: 40,
        uplink_rssi_ant2: 40,
        uplink_link_quality: 100,
        uplink_snr_db: 10,
        active_antenna: 0,
        rf_mode: 2,
        uplink_tx_power: 3,
        downlink_rssi: 40,
        downlink_link_quality: 100,
        downlink_snr_db: 10,
    };
    let mut bytes = encode_link_statistics(&stats, &mut buf)
        .expect("valid link statistics")
        .to_vec();
    bytes.extend_from_slice(crsf_rc_frame(
        CRSF_TICKS_MID,
        CRSF_TICKS_MID,
        CRSF_TICKS_MIN,
        CRSF_TICKS_MID,
        arm_high,
        override_high,
        &mut buf,
    ));
    bytes
}

/// What the simulated MCU and its physics look like after one tick, stamped on the MCU clock.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimObservation {
    pub mcu_us: u64,
    pub authority: ControlAuthority,
    pub armed: bool,
    pub has_launched: bool,
    /// The tick's safe envelope commands no motion.
    pub zero_motion: bool,
    pub state: VehicleState,
    pub pose: Wgs84Pose,
    pub last_command_rx_mcu_us: Option<u64>,
    pub faults: FaultState,
}

fn observe(
    node: &VirtualReflexNode,
    mcu_us: u64,
    zero_motion: bool,
    faults: FaultState,
) -> SimObservation {
    let mux = node.mux();
    let physics = node.physics().expect("SITL nodes carry physics");
    SimObservation {
        mcu_us,
        authority: mux.active_authority(),
        armed: mux.is_armed(),
        has_launched: mux.has_launched(),
        zero_motion,
        state: *physics.state(),
        pose: physics.wgs84_pose(),
        last_command_rx_mcu_us: node.last_command_rx_us(),
        faults,
    }
}

/// The simulated MCU of one vehicle: a 1 ms loop over its end of the trunk duplex.
async fn run_vehicle_node(
    domain: VehicleDomain,
    base: Instant,
    mcu_offset_us: u64,
    mcu_io: DuplexStream,
    mut faults_rx: mpsc::UnboundedReceiver<SitlFaultDirective>,
    obs_tx: watch::Sender<SimObservation>,
    mut stop: watch::Receiver<bool>,
) {
    let mcu_now = || mcu_offset_us + u64::try_from(base.elapsed().as_micros()).unwrap_or(u64::MAX);
    let mut node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
    let mut faults = FaultState::default();
    let (mut rd, mut wr) = tokio::io::split(mcu_io);
    let (chunk_tx, mut chunk_rx) = mpsc::unbounded_channel::<Vec<u8>>();
    let reader = tokio::spawn(async move {
        let mut buf = [0u8; 1024];
        while let Ok(n) = rd.read(&mut buf).await {
            if n == 0 || chunk_tx.send(buf[..n].to_vec()).is_err() {
                break;
            }
        }
    });

    let mut tick = tokio::time::interval(Duration::from_millis(1));
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut next_rc_us = 0u64;
    let mut tx = Vec::new();
    loop {
        tokio::select! {
            _ = stop.changed() => break,
            _ = tick.tick() => {}
        }
        let now = mcu_now();
        while let Ok(directive) = faults_rx.try_recv() {
            faults.apply(now, &directive);
            if let Some(physics) = node.physics_mut() {
                apply_drift(domain, physics, directive.drift_ned_m_s);
            }
        }
        let blackout = faults.blackout_active(now);
        while let Ok(chunk) = chunk_rx.try_recv() {
            if !blackout {
                node.feed_companion_bytes(now, &chunk);
            }
        }
        if now >= next_rc_us {
            node.feed_rc_bytes(
                now,
                &synthetic_rc_burst(faults.arm_high, faults.override_high),
            );
            next_rc_us = now + SITL_RC_PERIOD_US;
        }
        let (_, env) = node.step_1khz(now);
        tx.clear();
        node.poll_companion_tx(now, &mut tx);
        if !blackout && !tx.is_empty() && wr.write_all(&tx).await.is_err() {
            break;
        }
        let _ = obs_tx.send(observe(&node, now, env.is_zero_motion(), faults));
    }
    reader.abort();
}

/// Ground contact from simulator ground truth: only a quad above the `z == 0` plane is airborne.
fn ground_contact(domain: VehicleDomain, state: &VehicleState, now_us: u64) -> GroundContact {
    if domain == VehicleDomain::Quadcopter && state.pos_ned_m[2] < 0.0 {
        GroundContact::Airborne {
            observed_us: now_us,
        }
    } else {
        GroundContact::OnGround {
            observed_us: now_us,
        }
    }
}

/// One vehicle as the edge loop sees it.
struct EdgeVehicle {
    adapter: MavlinkEdgeAdapter,
    trunk: CompanionTrunkHandle,
    faults_tx: mpsc::UnboundedSender<SitlFaultDirective>,
    truth: watch::Receiver<SimObservation>,
    telemetry: watch::Receiver<Option<McuTelemetry>>,
    telemetry_rx_us: u64,
    last_teleop_rx_us: Option<u64>,
}

impl EdgeVehicle {
    /// Stages the adapter's current mode on the trunk; teleop carries its setpoint's receive time
    /// as source time so the simulated MCU enforces the `300 ms` deadman too.
    fn stage(&mut self, now_us: u64) {
        let Some(mode) = self.adapter.current_companion_mode(now_us) else {
            return;
        };
        let source_us = match mode {
            CompanionMode::TeleopVelocity { .. } => self.last_teleop_rx_us.unwrap_or(now_us),
            _ => now_us,
        };
        let _ = self.trunk.set_command_mode_at(source_us.min(now_us), mode);
    }

    fn edge_input(&mut self, now_us: u64) -> Option<EdgeStateInput> {
        // Telemetry is noted on the 20 ms edge tick it is first seen, at most one tick late.
        if self.telemetry.has_changed().unwrap_or(false) {
            self.telemetry_rx_us = now_us;
        }
        let telemetry = (*self.telemetry.borrow_and_update())?;
        let health = self.trunk.latest_health();
        let truth = *self.truth.borrow();
        let s = truth.state;
        // shortcut: SITL feeds ground-truth position to the edge, replace with trunk EKF position when it crosses bbwire
        Some(EdgeStateInput {
            link_tier: LinkTier::SitlLocal,
            telemetry,
            telemetry_rx_us: self.telemetry_rx_us,
            attitude: AttitudeObservation::Valid {
                observed_us: self.telemetry_rx_us,
                quat_wxyz: telemetry.quat_wxyz,
            },
            mainloop_load: MainloopLoad::UNAVAILABLE,
            ground_contact: ground_contact(telemetry.domain, &s, now_us),
            clock_sync_locked: health.clock_locked,
            crsf_link_healthy: true,
            companion_trunk_healthy: health.state == LinkHealthState::Healthy,
            last_rtt_us: health.last_rtt_us,
            local_position: Some(LocalPositionSample {
                pos_ned_m: s.pos_ned_m,
                vel_ned_m_s: s.vel_ned_m_s,
            }),
            global_position: Some(GlobalPositionSample {
                lat_deg_e7: truth.pose.lat_deg_e7,
                lon_deg_e7: truth.pose.lon_deg_e7,
                alt_mm: truth.pose.alt_mm,
                relative_alt_mm: truth.pose.relative_alt_mm,
                vel_ned_m_s: s.vel_ned_m_s,
                hdg_cdeg: truth.pose.hdg_cdeg,
            }),
        })
    }
}

async fn send_frames(
    socket: &UdpSocket,
    peer: SocketAddr,
    frames: &[crate::mavlink::MavlinkFrame],
) {
    for frame in frames {
        if let Ok(bytes) = encode_frame(frame) {
            let _ = socket.send_to(&bytes, peer).await;
        }
    }
}

/// The edge loop: inbound frames go to every vehicle's adapter; outbound telemetry goes to the
/// source address of the most recent decoded inbound frame.
async fn run_edge(
    socket: UdpSocket,
    mut vehicles: Vec<EdgeVehicle>,
    mut stop: watch::Receiver<bool>,
) {
    let mut last_peer: Option<SocketAddr> = None;
    let mut buf = vec![0u8; 65_536];
    let mut tick = tokio::time::interval(Duration::from_micros(SITL_EDGE_PERIOD_US));
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    loop {
        tokio::select! {
            _ = stop.changed() => break,
            recv = socket.recv_from(&mut buf) => {
                let Ok((n, src)) = recv else { continue };
                // UDP datagrams are self-contained: a fresh parser per datagram keeps a corrupt
                // tail from prefixing the next sender's frame.
                let frames = MavlinkStreamParser::new().push_bytes(&buf[..n]);
                for frame in frames.into_iter().flatten() {
                    last_peer = Some(src);
                    for v in &mut vehicles {
                        let now = v.trunk.now_companion_us();
                        let out = v.adapter.handle_inbound_frame(now, &frame);
                        send_frames(&socket, src, &out.outbound_frames).await;
                        if let Some(directive) = out.sitl_fault {
                            let _ = v.faults_tx.send(directive);
                        }
                        if let Some(cmd) = out.command {
                            if matches!(cmd.mode, CompanionMode::TeleopVelocity { .. }) {
                                v.last_teleop_rx_us = Some(now);
                            }
                            v.stage(now);
                        }
                    }
                }
            }
            _ = tick.tick() => {
                for v in &mut vehicles {
                    let now = v.trunk.now_companion_us();
                    v.stage(now);
                    if let Some(input) = v.edge_input(now) {
                        let frames = v.adapter.poll_outbound(now, &input);
                        if let Some(peer) = last_peer {
                            send_frames(&socket, peer, &frames).await;
                        }
                    }
                }
            }
        }
    }
    for v in vehicles {
        let _ = v.trunk.shutdown().await;
    }
}

/// A running `bbnav sitl`.
pub struct SitlRunner {
    local_addr: SocketAddr,
    sysids: Vec<u8>,
    observations: Vec<watch::Receiver<SimObservation>>,
    health: Vec<watch::Receiver<TrunkHealthSnapshot>>,
    stop: watch::Sender<bool>,
    tasks: Vec<JoinHandle<()>>,
}

impl SitlRunner {
    #[must_use]
    pub const fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }

    #[must_use]
    pub fn sysids(&self) -> &[u8] {
        &self.sysids
    }

    /// Per-tick simulated MCU and physics observation of vehicle `index`.
    #[must_use]
    pub fn observation(&self, index: usize) -> watch::Receiver<SimObservation> {
        self.observations[index].clone()
    }

    /// Companion trunk health of vehicle `index`.
    #[must_use]
    pub fn trunk_health(&self, index: usize) -> watch::Receiver<TrunkHealthSnapshot> {
        self.health[index].clone()
    }

    /// Stops every task and closes every trunk.
    pub async fn shutdown(self) {
        let _ = self.stop.send(true);
        for task in self.tasks {
            let _ = task.await;
        }
    }
}

/// Resolves and binds the MAVLink socket (`#41` policy), prints a network bind's warning to
/// stderr, and starts every vehicle.
pub async fn start_sitl(cfg: &SitlRunConfig) -> Result<SitlRunner, String> {
    let bind = MavlinkUdpBind::resolve(&cfg.mavlink_udp, cfg.allow_network_bind)
        .map_err(|e| e.to_string())?;
    let (socket, ingress): (UdpSocket, EdgeIngress) = bind_mavlink_udp(&bind)
        .await
        .map_err(|e| format!("MAVLink UDP bind {}: {e}", bind.addr()))?;
    if let Some(warning) = bind.startup_warning() {
        eprintln!("{warning}");
    }
    let local_addr = socket.local_addr().map_err(|e| e.to_string())?;
    let (stop, stop_rx) = watch::channel(false);
    let base = Instant::now();
    let mut runner = SitlRunner {
        local_addr,
        sysids: Vec::new(),
        observations: Vec::new(),
        health: Vec::new(),
        stop,
        tasks: Vec::new(),
    };
    let mut edge_vehicles = Vec::new();
    for (i, &domain) in cfg.vehicles.iter().enumerate() {
        let sysid = cfg.sysid_base + u8::try_from(i).map_err(|e| e.to_string())?;
        let adapter = MavlinkEdgeAdapter::new(
            sysid,
            MAV_COMP_ID_AUTOPILOT1,
            domain,
            LinkTier::SitlLocal,
            ingress,
        )
        .map_err(|e| format!("{e:?}"))?;
        let (comp_io, mcu_io) = tokio::io::duplex(8192);
        let (comp_rd, comp_wr) = tokio::io::split(comp_io);
        let trunk = spawn_companion_trunk_io(comp_rd, comp_wr, TrunkConfig::default())
            .map_err(|e| e.to_string())?;
        let mcu_offset_us = SITL_MCU_OFFSET_STEP_US * (i as u64 + 1);
        let probe = VirtualReflexNode::with_physics(domain, SitlConfig::default());
        let initial = observe(&probe, mcu_offset_us, true, FaultState::default());
        let (obs_tx, obs_rx) = watch::channel(initial);
        let (faults_tx, faults_rx) = mpsc::unbounded_channel();
        runner.tasks.push(tokio::spawn(run_vehicle_node(
            domain,
            base,
            mcu_offset_us,
            mcu_io,
            faults_rx,
            obs_tx,
            stop_rx.clone(),
        )));
        runner.sysids.push(sysid);
        runner.observations.push(obs_rx.clone());
        runner.health.push(trunk.health_receiver());
        edge_vehicles.push(EdgeVehicle {
            adapter,
            telemetry: trunk.telemetry_receiver(),
            trunk,
            faults_tx,
            truth: obs_rx,
            telemetry_rx_us: 0,
            last_teleop_rx_us: None,
        });
    }
    runner
        .tasks
        .push(tokio::spawn(run_edge(socket, edge_vehicles, stop_rx)));
    Ok(runner)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(list: &[&str]) -> Vec<String> {
        list.iter().map(|s| (*s).to_string()).collect()
    }

    fn directive(ms: u32, over: Option<bool>, arm: Option<bool>) -> SitlFaultDirective {
        SitlFaultDirective {
            trunk_blackout_ms: ms,
            crsf_override_active: over,
            drift_ned_m_s: [0.0, 0.0],
            arm_switch_high: arm,
        }
    }

    // spec: sitl-runner / Live loopback MAVLink UDP multi-vehicle SITL runner
    #[test]
    fn sitl_args_parse_and_reject_bad_vehicle_lists_and_sysid_ranges() {
        let cfg = parse_sitl_args(&args(&[
            "--vehicles",
            "quad,rover,boat",
            "--sysid-base",
            "7",
        ]))
        .unwrap();
        assert_eq!(
            cfg.vehicles,
            [
                VehicleDomain::Quadcopter,
                VehicleDomain::Rover,
                VehicleDomain::SurfaceBoat
            ]
        );
        assert_eq!(cfg.sysid_base, 7);
        assert_eq!(cfg.mavlink_udp, "127.0.0.1:14550");
        assert!(!cfg.allow_network_bind);

        let net = parse_sitl_args(&args(&[
            "--vehicles",
            "rover",
            "--mavlink-udp",
            "0.0.0.0:14550",
            "--mavlink-allow-network-bind",
            "--duration-ms",
            "500",
        ]))
        .unwrap();
        assert!(net.allow_network_bind);
        assert_eq!(net.duration_ms, Some(500));

        // 252 + 3 vehicles reaches 254 exactly; 253 + 3 would need sysid 255.
        assert!(
            parse_sitl_args(&args(&[
                "--vehicles",
                "quad,rover,boat",
                "--sysid-base",
                "252"
            ]))
            .is_ok()
        );
        for bad in [
            &["--sysid-base", "1"][..],
            &["--vehicles", ""],
            &["--vehicles", "quad,plane"],
            &["--vehicles", "quad,rover,boat", "--sysid-base", "253"],
            &["--vehicles", "rover", "--sysid-base", "0"],
            &["--vehicles", "rover", "--duration-ms", "0"],
            &["--vehicles", "rover", "--bogus"],
            &["--vehicles"],
        ] {
            assert!(parse_sitl_args(&args(bad)).is_err(), "{bad:?} accepted");
        }
    }

    // spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
    #[test]
    fn blackout_replaces_on_positive_ms_and_zero_leaves_it_unchanged() {
        let mut f = FaultState::default();
        f.apply(1_000_000, &directive(350, None, None));
        assert_eq!(f.blackout_until_us, Some(1_350_000));
        assert!(f.blackout_active(1_349_999));
        assert!(!f.blackout_active(1_350_000));

        // param1 = 0 with a switch change leaves the active blackout as it was.
        f.apply(1_100_000, &directive(0, Some(true), Some(true)));
        assert_eq!(f.blackout_until_us, Some(1_350_000));
        assert!(f.override_high && f.arm_high);

        // A new positive blackout replaces the old one, even when it ends sooner.
        f.apply(1_200_000, &directive(50, None, None));
        assert_eq!(f.blackout_until_us, Some(1_250_000));
        assert!(
            f.override_high && f.arm_high,
            "None switches stay unchanged"
        );

        f.apply(1_300_000, &directive(0, Some(false), Some(false)));
        assert!(!f.override_high && !f.arm_high);
    }

    // spec: sitl-runner / Live loopback MAVLink UDP multi-vehicle SITL runner
    #[test]
    fn only_a_quad_above_the_ground_plane_is_airborne() {
        let mut state = *SitlVehicle::new(VehicleDomain::Quadcopter, SitlConfig::default()).state();
        let on_ground = GroundContact::OnGround { observed_us: 7 };
        assert_eq!(
            ground_contact(VehicleDomain::Quadcopter, &state, 7),
            on_ground
        );
        state.pos_ned_m[2] = -0.01;
        assert_eq!(
            ground_contact(VehicleDomain::Quadcopter, &state, 7),
            GroundContact::Airborne { observed_us: 7 }
        );
        assert_eq!(ground_contact(VehicleDomain::Rover, &state, 7), on_ground);
        assert_eq!(
            ground_contact(VehicleDomain::SurfaceBoat, &state, 7),
            on_ground
        );
        state.pos_ned_m[2] = 0.01;
        assert_eq!(
            ground_contact(VehicleDomain::Quadcopter, &state, 7),
            on_ground
        );
    }

    // spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
    #[test]
    fn drift_is_water_current_on_a_boat_wind_on_a_quad_and_nothing_on_a_rover() {
        let drift = [0.75, -0.5];
        let mut boat = SitlVehicle::new(VehicleDomain::SurfaceBoat, SitlConfig::default());
        apply_drift(VehicleDomain::SurfaceBoat, &mut boat, drift);
        assert_eq!(boat.config().current_ned_m_s, [0.75, -0.5]);
        assert_eq!(boat.config().wind_ned_m_s, [0.0, 0.0, 0.0]);

        let mut quad = SitlVehicle::new(VehicleDomain::Quadcopter, SitlConfig::default());
        apply_drift(VehicleDomain::Quadcopter, &mut quad, drift);
        assert_eq!(quad.config().wind_ned_m_s, [0.75, -0.5, 0.0]);
        assert_eq!(quad.config().current_ned_m_s, [0.0, 0.0]);

        let mut rover = SitlVehicle::new(VehicleDomain::Rover, SitlConfig::default());
        apply_drift(VehicleDomain::Rover, &mut rover, drift);
        assert_eq!(rover.config().current_ned_m_s, [0.0, 0.0]);
        assert_eq!(rover.config().wind_ned_m_s, [0.0, 0.0, 0.0]);
    }
}
