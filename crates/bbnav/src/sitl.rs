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
    MavlinkFrame, MavlinkStreamParser, MavlinkUdpBind, SitlFaultDirective, bind_mavlink_udp,
    encode_frame,
};
use crate::trunk::{
    CompanionTrunkHandle, DEFAULT_TAP_CAPACITY, LinkHealthState, TrunkConfig, TrunkHealthSnapshot,
    TrunkTapEvent, spawn_companion_trunk_io,
};
use bbcrsf::{
    CRSF_MAX_PACKET_LEN, CRSF_TICKS_MID, CRSF_TICKS_MIN, LinkStatistics, encode_link_statistics,
};
use bbsim::{SitlConfig, SitlVehicle, VehicleState, VirtualReflexNode, Wgs84Pose, crsf_rc_frame};
use bbwire::{CompanionMode, ControlAuthority, McuTelemetry, VehicleDomain};
use std::collections::VecDeque;
use std::net::SocketAddr;
use std::time::Duration;
use tokio::io::{AsyncReadExt, AsyncWriteExt, DuplexStream};
use tokio::net::UdpSocket;
use tokio::sync::{broadcast, mpsc, watch};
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
    validate_sitl_config(&cfg)?;
    Ok(cfg)
}

/// Rejects an empty vehicle list and system ids outside `1..=254`; shared by the CLI parser and
/// [`start_sitl`], which checks before binding any socket.
pub fn validate_sitl_config(cfg: &SitlRunConfig) -> Result<(), String> {
    if cfg.vehicles.is_empty() {
        return Err("--vehicles needs at least one of quad, rover, boat".to_string());
    }
    let last = usize::from(cfg.sysid_base) + cfg.vehicles.len() - 1;
    if cfg.sysid_base == 0 || last > 254 {
        return Err(format!(
            "system ids {}..={last} must lie in 1..=254",
            cfg.sysid_base
        ));
    }
    Ok(())
}

/// Fault-lab switch state for one vehicle, on its MCU clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FaultState {
    /// Companion trunk bytes are dropped both ways while `now < blackout_until_us`.
    pub blackout_until_us: Option<u64>,
    pub override_high: bool,
    /// MCU time the override switch last changed position.
    pub override_changed_us: Option<u64>,
    pub arm_high: bool,
}

impl FaultState {
    /// Applies a directive that arrived at MCU time `arrive_us` on the tick at `tick_us`: a
    /// positive blackout replaces any active one and runs from the arrival, so its expiry does not
    /// depend on which tick applied it; `0` leaves it unchanged. Switches change on the tick, and
    /// `None` switches stay as they are.
    pub fn apply(&mut self, arrive_us: u64, tick_us: u64, directive: &SitlFaultDirective) {
        if directive.trunk_blackout_ms > 0 {
            self.blackout_until_us =
                Some(arrive_us.saturating_add(u64::from(directive.trunk_blackout_ms) * 1_000));
        }
        if let Some(on) = directive.crsf_override_active
            && on != self.override_high
        {
            self.override_high = on;
            self.override_changed_us = Some(tick_us);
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
    /// First tick under the current `authority`, and the tick before it.
    pub authority_since: Transition,
    /// Authority in the newest `McuTelemetry` sample the simulated MCU generated.
    pub reported_authority: ControlAuthority,
    /// `uptime_us` of the first sample reporting `reported_authority`, and of the sample before.
    /// Stamped at generation, so neither observer lag nor a wire blackout moves it.
    pub reported_authority_since: Transition,
    pub armed: bool,
    pub has_launched: bool,
    /// The tick's safe envelope commands no motion.
    pub zero_motion: bool,
    /// First tick with the current `zero_motion`, and the tick before it.
    pub zero_motion_since: Transition,
    /// Source time of the command in force on the `zero_motion_since` tick.
    pub zero_motion_command_source_mcu_us: Option<u64>,
    pub state: VehicleState,
    pub pose: Wgs84Pose,
    pub last_command_rx_mcu_us: Option<u64>,
    /// Source time (`producer_mcu_us - source_age_us`) of the newest delivered command.
    pub last_command_source_mcu_us: Option<u64>,
    /// Producer stamp of the newest delivered command, which the 200 ms liveness timeout uses.
    pub last_command_producer_mcu_us: Option<u64>,
    pub faults: FaultState,
}

/// MCU times of the tick (or telemetry sample) on which a value changed and of the one before
/// it, recorded when it happened so an observer that wakes late still reads the real time.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Transition {
    pub at_mcu_us: u64,
    pub prev_tick_mcu_us: u64,
}

/// Source time (`producer_mcu_us - source_age_us`) of the newest command the node was fed.
fn command_source_mcu_us(node: &VirtualReflexNode) -> Option<u64> {
    node.last_command()
        .map(|(_, c)| c.producer_mcu_us.saturating_sub(c.source_age_us))
}

fn observe(
    node: &VirtualReflexNode,
    mcu_us: u64,
    transitions: &Transitions,
    faults: FaultState,
) -> SimObservation {
    let mux = node.mux();
    let physics = node.physics().expect("SITL nodes carry physics");
    SimObservation {
        mcu_us,
        authority: mux.active_authority(),
        authority_since: transitions.authority.1,
        reported_authority: transitions.reported.0,
        reported_authority_since: transitions.reported.1,
        armed: mux.is_armed(),
        has_launched: mux.has_launched(),
        zero_motion: transitions.motion.0,
        zero_motion_since: transitions.motion.1,
        zero_motion_command_source_mcu_us: transitions.motion_command_source_mcu_us,
        state: *physics.state(),
        pose: physics.wgs84_pose(),
        last_command_rx_mcu_us: node.last_command().map(|(rx, _)| rx),
        last_command_source_mcu_us: command_source_mcu_us(node),
        last_command_producer_mcu_us: node.last_command().map(|(_, c)| c.producer_mcu_us),
        faults,
    }
}

/// Per-tick tracker of when authority and zero motion last changed.
#[derive(Debug, Clone, Copy)]
struct Transitions {
    prev_tick_mcu_us: u64,
    authority: (ControlAuthority, Transition),
    motion: (bool, Transition),
    motion_command_source_mcu_us: Option<u64>,
    prev_report_mcu_us: u64,
    reported: (ControlAuthority, Transition),
}

impl Transitions {
    const fn new(start_mcu_us: u64, authority: ControlAuthority) -> Self {
        let initial = Transition {
            at_mcu_us: start_mcu_us,
            prev_tick_mcu_us: start_mcu_us,
        };
        Self {
            prev_tick_mcu_us: start_mcu_us,
            authority: (authority, initial),
            motion: (true, initial),
            motion_command_source_mcu_us: None,
            prev_report_mcu_us: start_mcu_us,
            reported: (authority, initial),
        }
    }

    /// Records a telemetry sample at its generation time `uptime_us`.
    fn record_report(&mut self, uptime_us: u64, authority: ControlAuthority) {
        if authority != self.reported.0 {
            self.reported = (
                authority,
                Transition {
                    at_mcu_us: uptime_us,
                    prev_tick_mcu_us: self.prev_report_mcu_us,
                },
            );
        }
        self.prev_report_mcu_us = uptime_us;
    }

    fn record(
        &mut self,
        now_mcu_us: u64,
        authority: ControlAuthority,
        zero_motion: bool,
        command_source_mcu_us: Option<u64>,
    ) {
        let changed = Transition {
            at_mcu_us: now_mcu_us,
            prev_tick_mcu_us: self.prev_tick_mcu_us,
        };
        if authority != self.authority.0 {
            self.authority = (authority, changed);
        }
        if zero_motion != self.motion.0 {
            self.motion = (zero_motion, changed);
            self.motion_command_source_mcu_us = command_source_mcu_us;
        }
        self.prev_tick_mcu_us = now_mcu_us;
    }
}

/// Most fixed 1 ms ticks one batch runs before the node yields to the executor.
pub const SITL_MAX_TICKS_PER_BATCH: u64 = 100;

/// One simulated MCU on a fixed 1 kHz timeline: every tick is stepped in order, and external
/// input (companion bytes, lab directives) waits in arrival order for the tick its arrival falls
/// in, so a host that wakes the node late delays the work, never the simulated timeline.
struct SimMcu {
    domain: VehicleDomain,
    node: VirtualReflexNode,
    faults: FaultState,
    transitions: Transitions,
    next_rc_us: u64,
    last_tick_us: u64,
    directives: VecDeque<(u64, SitlFaultDirective)>,
    chunks: VecDeque<(u64, Vec<u8>)>,
}

impl SimMcu {
    fn new(domain: VehicleDomain, start_us: u64) -> Self {
        let node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
        let transitions = Transitions::new(start_us, node.mux().active_authority());
        Self {
            domain,
            node,
            faults: FaultState::default(),
            transitions,
            next_rc_us: 0,
            last_tick_us: start_us,
            directives: VecDeque::new(),
            chunks: VecDeque::new(),
        }
    }

    /// Queues companion bytes that arrived at MCU time `arrive_us`.
    fn queue_bytes(&mut self, arrive_us: u64, bytes: Vec<u8>) {
        self.chunks.push_back((arrive_us, bytes));
    }

    /// Queues a lab directive that arrived at MCU time `arrive_us`.
    fn queue_directive(&mut self, arrive_us: u64, directive: SitlFaultDirective) {
        self.directives.push_back((arrive_us, directive));
    }

    /// Steps the due 1 ms ticks up to `now_us` in order, at most `max` of them, and returns how
    /// many ran; the rest stay due for the next call.
    fn run_due(&mut self, now_us: u64, max: u64) -> u64 {
        let due = now_us.saturating_sub(self.last_tick_us) / 1_000;
        let ran = due.min(max);
        for _ in 0..ran {
            self.tick(self.last_tick_us + 1_000);
        }
        ran
    }

    /// One tick at `t`: input that arrived before `t + 1 ms` (so on this tick's slot or earlier)
    /// is delivered in arrival order, a directive first on a tie, and bytes are dropped when a
    /// blackout covers their arrival time, so bytes that arrived in a slot that had already run
    /// are still judged by when they arrived; then the synthetic receiver sends on its own 2 ms
    /// schedule and the reflex loop steps.
    fn tick(&mut self, t: u64) {
        let due = |arrive_us: u64| arrive_us < t + 1_000;
        loop {
            let directive_us = self.directives.front().map(|&(a, _)| a).filter(|&a| due(a));
            let chunk_us = self.chunks.front().map(|(a, _)| *a).filter(|&a| due(a));
            match (directive_us, chunk_us) {
                (Some(d), c) if c.is_none_or(|c| d <= c) => {
                    let (_, directive) = self.directives.pop_front().expect("front checked");
                    self.faults.apply(d, t, &directive);
                    if let Some(physics) = self.node.physics_mut() {
                        apply_drift(self.domain, physics, directive.drift_ned_m_s);
                    }
                }
                (_, Some(arrive_us)) => {
                    let (_, chunk) = self.chunks.pop_front().expect("front checked");
                    if !self.faults.blackout_active(arrive_us) {
                        self.node.feed_companion_bytes(t, &chunk);
                    }
                }
                _ => break,
            }
        }
        if t >= self.next_rc_us {
            self.node.feed_rc_bytes(
                t,
                &synthetic_rc_burst(self.faults.arm_high, self.faults.override_high),
            );
            self.next_rc_us = t + SITL_RC_PERIOD_US;
        }
        let (_, env) = self.node.step_1khz(t);
        if let Some(sample) = self.node.pending_telemetry()
            && sample.uptime_us == t
        {
            self.transitions.record_report(t, sample.active_authority);
        }
        self.transitions.record(
            t,
            self.node.mux().active_authority(),
            env.is_zero_motion(),
            command_source_mcu_us(&self.node),
        );
        self.last_tick_us = t;
    }

    fn observe(&self) -> SimObservation {
        observe(
            &self.node,
            self.last_tick_us,
            &self.transitions,
            self.faults,
        )
    }
}

/// The simulated MCU of one vehicle: a 1 ms loop over its end of the trunk duplex.
async fn run_vehicle_node(
    domain: VehicleDomain,
    base: Instant,
    mcu_offset_us: u64,
    mcu_io: DuplexStream,
    mut faults_rx: mpsc::UnboundedReceiver<(Instant, SitlFaultDirective)>,
    obs_tx: watch::Sender<SimObservation>,
    mut stop: watch::Receiver<bool>,
) {
    let mcu_at = |at: Instant| {
        mcu_offset_us
            + u64::try_from(at.saturating_duration_since(base).as_micros()).unwrap_or(u64::MAX)
    };
    let mut mcu = SimMcu::new(domain, mcu_at(Instant::now()));
    let (mut rd, mut wr) = tokio::io::split(mcu_io);
    // Bytes carry the instant the read returned, so a late MCU wake still delivers them on the
    // tick their arrival falls in.
    let (chunk_tx, mut chunk_rx) = mpsc::unbounded_channel::<(Instant, Vec<u8>)>();
    let reader = tokio::spawn(async move {
        let mut buf = [0u8; 1024];
        while let Ok(n) = rd.read(&mut buf).await {
            if n == 0 || chunk_tx.send((Instant::now(), buf[..n].to_vec())).is_err() {
                break;
            }
        }
    });

    let mut tick = tokio::time::interval(Duration::from_millis(1));
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut tx = Vec::new();
    'wakes: loop {
        tokio::select! {
            _ = stop.changed() => break,
            _ = tick.tick() => {}
        }
        let now = mcu_at(Instant::now());
        while let Ok((at, directive)) = faults_rx.try_recv() {
            mcu.queue_directive(mcu_at(at), directive);
        }
        while let Ok((at, chunk)) = chunk_rx.try_recv() {
            mcu.queue_bytes(mcu_at(at), chunk);
        }
        // Catch up in bounded batches, yielding between them, until every due tick has run.
        while mcu.run_due(now, SITL_MAX_TICKS_PER_BATCH) == SITL_MAX_TICKS_PER_BATCH {
            tokio::task::yield_now().await;
            if *stop.borrow() {
                break 'wakes;
            }
        }
        let last = mcu.last_tick_us;
        tx.clear();
        mcu.node.poll_companion_tx(last, &mut tx);
        if !mcu.faults.blackout_active(last) && !tx.is_empty() && wr.write_all(&tx).await.is_err() {
            break;
        }
        let _ = obs_tx.send(mcu.observe());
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
    faults_tx: mpsc::UnboundedSender<(Instant, SitlFaultDirective)>,
    truth: watch::Receiver<SimObservation>,
    tap: broadcast::Receiver<TrunkTapEvent>,
    /// Newest MCU telemetry with the companion time the trunk received it.
    latest_telemetry: Option<(McuTelemetry, u64)>,
    last_teleop_rx_us: Option<u64>,
}

impl EdgeVehicle {
    fn new(
        adapter: MavlinkEdgeAdapter,
        trunk: CompanionTrunkHandle,
        faults_tx: mpsc::UnboundedSender<(Instant, SitlFaultDirective)>,
        truth: watch::Receiver<SimObservation>,
    ) -> Self {
        let tap = trunk
            .tap_receiver()
            .expect("SITL trunks are spawned with a tap");
        Self {
            adapter,
            trunk,
            faults_tx,
            truth,
            tap,
            latest_telemetry: None,
            last_teleop_rx_us: None,
        }
    }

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

    fn edge_input(&mut self, now_us: u64, health: &TrunkHealthSnapshot) -> Option<EdgeStateInput> {
        drain_telemetry_tap(&mut self.tap, &mut self.latest_telemetry);
        let (telemetry, rx_us) = self.latest_telemetry?;
        Some(edge_state_input(
            telemetry,
            rx_us,
            health,
            &self.truth.borrow(),
            now_us,
        ))
    }
}

/// Keeps the newest telemetry from the trunk tap together with the trunk's own receive time, so a
/// late consumer never makes a sample look younger than it is. A lagged tap skips ahead.
fn drain_telemetry_tap(
    tap: &mut broadcast::Receiver<TrunkTapEvent>,
    latest: &mut Option<(McuTelemetry, u64)>,
) {
    loop {
        match tap.try_recv() {
            Ok(TrunkTapEvent::Telemetry {
                rx_companion_us,
                telemetry,
                ..
            }) => *latest = Some((telemetry, rx_companion_us)),
            Ok(_) | Err(broadcast::error::TryRecvError::Lagged(_)) => {}
            Err(_) => break,
        }
    }
}

fn edge_state_input(
    telemetry: McuTelemetry,
    telemetry_rx_us: u64,
    health: &TrunkHealthSnapshot,
    truth: &SimObservation,
    now_us: u64,
) -> EdgeStateInput {
    let s = truth.state;
    // shortcut: SITL feeds ground-truth position to the edge, replace with trunk EKF position when it crosses bbwire
    EdgeStateInput {
        link_tier: LinkTier::SitlLocal,
        telemetry,
        telemetry_rx_us,
        attitude: AttitudeObservation::Valid {
            observed_us: telemetry_rx_us,
            quat_wxyz: telemetry.quat_wxyz,
        },
        mainloop_load: MainloopLoad::UNAVAILABLE,
        ground_contact: if telemetry.param_status == bbwire::ParamLoadStatus::Loaded {
            telemetry
                .domain
                .map_or(GroundContact::Unknown, |d| ground_contact(d, &s, now_us))
        } else {
            GroundContact::Unknown
        },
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
    }
}

/// Offers every frame of one datagram to every vehicle, stamping inbound frames and teleop source
/// time with the datagram's arrival `rx_at`, never with dispatch time. Returns whether any frame
/// decoded and the replies to send back to the sender.
fn dispatch_datagram(
    vehicles: &mut [EdgeVehicle],
    datagram: &[u8],
    rx_at: Instant,
) -> (bool, Vec<MavlinkFrame>) {
    // UDP datagrams are self-contained: a fresh parser per datagram keeps a corrupt tail from
    // prefixing the next sender's frame.
    let frames = MavlinkStreamParser::new().push_bytes(datagram);
    let rx_us: Vec<u64> = vehicles
        .iter()
        .map(|v| v.trunk.companion_us_at(rx_at).unwrap_or(0))
        .collect();
    let mut decoded = false;
    let mut replies = Vec::new();
    for frame in frames.into_iter().flatten() {
        decoded = true;
        for (v, &rx_us) in vehicles.iter_mut().zip(&rx_us) {
            let out = v.adapter.handle_inbound_frame(rx_us, &frame);
            replies.extend(out.outbound_frames);
            if let Some(directive) = out.sitl_fault {
                let _ = v.faults_tx.send((rx_at, directive));
            }
            if let Some(cmd) = out.command {
                if matches!(cmd.mode, CompanionMode::TeleopVelocity { .. }) {
                    v.last_teleop_rx_us = Some(rx_us);
                }
                let now = v.trunk.now_companion_us();
                v.stage(now);
            }
        }
    }
    (decoded, replies)
}

async fn send_frames(socket: &UdpSocket, peer: SocketAddr, frames: &[MavlinkFrame]) {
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
                let rx_at = Instant::now();
                let (decoded, replies) = dispatch_datagram(&mut vehicles, &buf[..n], rx_at);
                if decoded {
                    last_peer = Some(src);
                }
                send_frames(&socket, src, &replies).await;
            }
            _ = tick.tick() => {
                for v in &mut vehicles {
                    let now = v.trunk.now_companion_us();
                    v.stage(now);
                    if let Some(input) = v.edge_input(now, &v.trunk.latest_health()) {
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
    validate_sitl_config(cfg)?;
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
        let trunk_cfg = TrunkConfig {
            tap_capacity: Some(DEFAULT_TAP_CAPACITY),
            ..TrunkConfig::default()
        };
        let trunk =
            spawn_companion_trunk_io(comp_rd, comp_wr, trunk_cfg).map_err(|e| e.to_string())?;
        let mcu_offset_us = SITL_MCU_OFFSET_STEP_US * (i as u64 + 1);
        let probe = VirtualReflexNode::with_physics(domain, SitlConfig::default());
        let initial = observe(
            &probe,
            mcu_offset_us,
            &Transitions::new(mcu_offset_us, probe.mux().active_authority()),
            FaultState::default(),
        );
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
        edge_vehicles.push(EdgeVehicle::new(adapter, trunk, faults_tx, obs_rx));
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
    fn transitions_record_the_change_tick_and_the_tick_before_it() {
        let mut t = Transitions::new(1_000, ControlAuthority::McuFailsafe);
        t.record(2_000, ControlAuthority::McuFailsafe, true, None);
        t.record(3_500, ControlAuthority::McuFailsafe, false, Some(3_400));
        t.record(4_000, ControlAuthority::CompanionTeleop, false, Some(3_900));
        t.record(9_000, ControlAuthority::CompanionTeleop, false, Some(8_900));
        assert_eq!(
            t.authority,
            (
                ControlAuthority::CompanionTeleop,
                Transition {
                    at_mcu_us: 4_000,
                    prev_tick_mcu_us: 3_500
                }
            )
        );
        assert_eq!(
            t.motion,
            (
                false,
                Transition {
                    at_mcu_us: 3_500,
                    prev_tick_mcu_us: 2_000
                }
            )
        );
        // The command source is the one in force on the change tick, not a later one.
        assert_eq!(t.motion_command_source_mcu_us, Some(3_400));
        t.record_report(4_000, ControlAuthority::McuFailsafe);
        t.record_report(8_000, ControlAuthority::CompanionTeleop);
        t.record_report(12_000, ControlAuthority::CompanionTeleop);
        assert_eq!(
            t.reported,
            (
                ControlAuthority::CompanionTeleop,
                Transition {
                    at_mcu_us: 8_000,
                    prev_tick_mcu_us: 4_000
                }
            )
        );
    }

    fn hold_bytes(seq: u32, producer_mcu_us: u64) -> Vec<u8> {
        let mut buf = [0u8; bbwire::MAX_WIRE_FRAME_LEN];
        let frame = bbwire::CompanionFrame::Command(bbwire::CompanionCommand {
            seq,
            mcu_session_nonce: 1,
            producer_mcu_us,
            source_age_us: 0,
            mode: CompanionMode::HoldPosition,
        });
        bbwire::encode_companion_frame(&frame, &mut buf)
            .unwrap()
            .to_vec()
    }

    fn last_rx(mcu: &SimMcu) -> Option<u64> {
        mcu.node.last_command().map(|(rx, _)| rx)
    }

    // spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
    #[test]
    fn a_late_wake_runs_every_due_tick_in_order_across_bounded_batches() {
        let mut mcu = SimMcu::new(VehicleDomain::Rover, 10_000);
        assert_eq!(mcu.run_due(10_999, 100), 0, "early wake");
        assert_eq!(mcu.run_due(11_000, 100), 1);
        // 13.4 ms late: all 13 due ticks.
        assert_eq!(mcu.run_due(24_400, 100), 13);
        assert_eq!(mcu.last_tick_us, 24_000);
        // 115 due with a 100-tick batch: 100 now, the other 15 next, none dropped.
        assert_eq!(mcu.run_due(139_000, 100), 100);
        assert_eq!(mcu.last_tick_us, 124_000);
        assert_eq!(mcu.run_due(139_000, 100), 15);
        assert_eq!(mcu.last_tick_us, 139_000);
        assert_eq!(mcu.run_due(139_000, 100), 0);
        // The reflex loop itself never saw a step longer than 1 ms.
        assert_eq!(mcu.node.max_loop_dt_us(), 1_000);
    }

    // spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
    #[test]
    fn a_115_tick_late_wake_still_reports_failsafe_within_204_ms_of_the_last_command() {
        let mut mcu = SimMcu::new(VehicleDomain::Quadcopter, 0);
        // Arm cleanly: a hold command and the receiver's arm switch low, then the switch high.
        mcu.queue_bytes(1_000, hold_bytes(1, 1_000));
        mcu.queue_directive(3_000, directive(0, None, Some(true)));
        mcu.queue_bytes(10_000, hold_bytes(2, 10_000));
        for t in (1_000..=209_000).step_by(1_000) {
            assert_eq!(mcu.run_due(t, 100), 1);
        }
        let before = mcu.observe();
        assert!(before.armed, "{before:?}");
        assert_eq!(before.authority, ControlAuthority::CompanionAutonomous);
        assert_eq!(last_rx(&mcu), Some(10_000));

        // The host wakes the node 115 ticks late; it catches up in two batches.
        assert_eq!(mcu.run_due(324_000, 100), 100);
        assert_eq!(mcu.run_due(324_000, 100), 15);
        let after = mcu.observe();
        assert_eq!(after.reported_authority, ControlAuthority::McuFailsafe);
        let elapsed_us = after.reported_authority_since.at_mcu_us - 10_000;
        assert!(
            elapsed_us > 200_000 && elapsed_us <= 204_000,
            "failsafe reported {elapsed_us} us after the last command"
        );
    }

    // spec: sitl-runner / Live loopback MAVLink UDP multi-vehicle SITL runner
    #[test]
    fn queued_input_lands_on_the_tick_its_arrival_falls_in() {
        let mut mcu = SimMcu::new(VehicleDomain::Rover, 10_000);
        // One tick due: the input that arrived by it is delivered on it.
        mcu.queue_bytes(11_000, hold_bytes(1, 11_000));
        assert_eq!(mcu.run_due(11_000, 100), 1);
        assert_eq!(last_rx(&mcu), Some(11_000));

        // During a catch-up, input waits for its own tick, not the batch's first or last.
        mcu.queue_bytes(15_000, hold_bytes(2, 15_000));
        mcu.queue_bytes(17_400, hold_bytes(3, 17_400));
        assert_eq!(mcu.run_due(14_000, 100), 3);
        assert_eq!(last_rx(&mcu), Some(11_000), "not before its arrival");
        assert_eq!(mcu.run_due(16_000, 100), 2);
        assert_eq!(last_rx(&mcu), Some(15_000));
        assert_eq!(mcu.run_due(20_000, 100), 4);
        assert_eq!(last_rx(&mcu), Some(17_000));
        assert!(mcu.chunks.is_empty());
    }

    // spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
    #[test]
    fn queued_bytes_and_directives_apply_in_arrival_order_against_the_blackout() {
        let mut mcu = SimMcu::new(VehicleDomain::Rover, 0);
        mcu.queue_directive(1_000, directive(20, None, None));
        assert_eq!(mcu.run_due(20_000, 100), 20);
        assert_eq!(mcu.faults.blackout_until_us, Some(21_000));
        // Read at 20.5 ms, inside the blackout, after the 20 ms tick had already run: it is
        // delivered on the 21 ms tick but judged by its arrival, so it stays dropped.
        mcu.queue_bytes(20_500, hold_bytes(1, 20_500));
        assert_eq!(mcu.run_due(21_000, 100), 1);
        assert_eq!(last_rx(&mcu), None);

        // One wake holds bytes before, inside and after a 5 ms blackout that starts at 31 ms.
        mcu.queue_bytes(30_000, hold_bytes(2, 30_000));
        mcu.queue_directive(31_000, directive(5, None, None));
        mcu.queue_bytes(32_000, hold_bytes(3, 32_000));
        mcu.queue_bytes(36_000, hold_bytes(4, 36_000));
        assert_eq!(mcu.run_due(35_000, 100), 14);
        assert_eq!(
            last_rx(&mcu),
            Some(30_000),
            "the 32 ms bytes fell in the blackout"
        );
        assert_eq!(mcu.run_due(36_000, 100), 1);
        assert_eq!(last_rx(&mcu), Some(36_000));

        // Within one slot, bytes read before the directive still land; bytes after it do not.
        mcu.queue_bytes(50_200, hold_bytes(5, 50_200));
        mcu.queue_directive(50_600, directive(5, None, None));
        mcu.queue_bytes(50_800, hold_bytes(6, 50_800));
        assert_eq!(mcu.run_due(50_000, 100), 14);
        let (rx, cmd) = mcu.node.last_command().expect("the 50.2 ms bytes landed");
        assert_eq!((rx, cmd.seq), (50_000, 5));
    }

    /// Polls the node until it parks on its next tick, letting the duplex reader and the
    /// companion-side drain run between polls.
    async fn settle<F: std::future::Future<Output = ()>>(node: &mut std::pin::Pin<&mut F>) {
        for _ in 0..32 {
            std::future::poll_fn(|cx| {
                assert!(node.as_mut().poll(cx).is_pending(), "the node exited");
                std::task::Poll::Ready(())
            })
            .await;
            tokio::task::yield_now().await;
        }
    }

    /// Writes one frame into a duplex that holds exactly one frame and returns once the reader
    /// has taken the whole frame off it in a single read.
    async fn write_consumed(to_mcu: &mut tokio::io::WriteHalf<DuplexStream>, frame: &[u8]) {
        to_mcu.write_all(frame).await.unwrap();
        // This extra COBS delimiter only fits once the reader has read the frame; it decodes as
        // an empty frame whenever the reader gets to it.
        tokio::time::timeout(Duration::from_millis(1), to_mcu.write_all(&[0x00]))
            .await
            .expect("the duplex reader consumed the frame")
            .unwrap();
    }

    // spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
    #[tokio::test(start_paused = true)]
    async fn a_blackout_expires_at_its_arrival_plus_duration_whichever_tick_applies_it() {
        // A 20 ms blackout read at 1.8 ms expires at 21.8 ms: a frame read 1 us before that is
        // dropped and one read on it lands, whether the node ran its 1 ms tick before the
        // directive arrived or only during the 22 ms catch-up.
        for ran_1_ms_tick_first in [false, true] {
            for (frame_us, delivered) in [(21_799_u64, false), (21_800, true)] {
                let case = format!("tick first {ran_1_ms_tick_first}, frame at {frame_us} us");
                let base = Instant::now();
                let advance_to = |us: u64| {
                    tokio::time::advance((base + Duration::from_micros(us)) - Instant::now())
                };
                let frame = hold_bytes(1, frame_us);
                let (companion, mcu_io) = tokio::io::duplex(frame.len());
                let (mut from_mcu, mut to_mcu) = tokio::io::split(companion);
                let drain = tokio::spawn(async move {
                    let mut buf = [0u8; 256];
                    while from_mcu.read(&mut buf).await.is_ok_and(|n| n > 0) {}
                });
                let probe =
                    VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default());
                let initial = observe(
                    &probe,
                    0,
                    &Transitions::new(0, probe.mux().active_authority()),
                    FaultState::default(),
                );
                let (obs_tx, obs_rx) = watch::channel(initial);
                let (faults_tx, faults_rx) = mpsc::unbounded_channel();
                let (_stop_tx, stop_rx) = watch::channel(false);
                let node = run_vehicle_node(
                    VehicleDomain::Rover,
                    base,
                    0,
                    mcu_io,
                    faults_rx,
                    obs_tx,
                    stop_rx,
                );
                let mut node = std::pin::pin!(node);
                settle(&mut node).await;

                advance_to(1_000).await;
                if ran_1_ms_tick_first {
                    settle(&mut node).await;
                    assert_eq!(obs_rx.borrow().mcu_us, 1_000, "{case}");
                }
                advance_to(1_800).await;
                faults_tx
                    .send((Instant::now(), directive(20, None, None)))
                    .unwrap();
                advance_to(frame_us).await;
                write_consumed(&mut to_mcu, &frame).await;

                advance_to(22_000).await;
                settle(&mut node).await;
                let at_22 = obs_rx.borrow().clone();
                assert_eq!(at_22.mcu_us, 22_000, "{case}");
                assert_eq!(at_22.faults.blackout_until_us, Some(21_800), "{case}");
                let expected = delivered.then_some(21_000);
                assert_eq!(at_22.last_command_rx_mcu_us, expected, "{case}");
                drain.abort();
            }
        }
    }

    // spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
    #[tokio::test(start_paused = true)]
    async fn bytes_read_during_a_blackout_stay_dropped_however_late_the_node_wakes() {
        for poll_at_10_ms in [true, false] {
            let base = Instant::now();
            let advance_to =
                |ms: u64| tokio::time::advance((base + Duration::from_millis(ms)) - Instant::now());
            let frame = hold_bytes(1, 10_000);
            // Producer stamps of the same varint width keep both frames the duplex's size.
            let fresh = hold_bytes(2, 16_000);
            assert_eq!(fresh.len(), frame.len());
            let (companion, mcu_io) = tokio::io::duplex(frame.len());
            let (mut from_mcu, mut to_mcu) = tokio::io::split(companion);
            let drain = tokio::spawn(async move {
                let mut buf = [0u8; 256];
                while from_mcu.read(&mut buf).await.is_ok_and(|n| n > 0) {}
            });
            let probe =
                VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default());
            let initial = observe(
                &probe,
                0,
                &Transitions::new(0, probe.mux().active_authority()),
                FaultState::default(),
            );
            let (obs_tx, obs_rx) = watch::channel(initial);
            let (faults_tx, faults_rx) = mpsc::unbounded_channel();
            let (_stop_tx, stop_rx) = watch::channel(false);
            let node = run_vehicle_node(
                VehicleDomain::Rover,
                base,
                0,
                mcu_io,
                faults_rx,
                obs_tx,
                stop_rx,
            );
            let mut node = std::pin::pin!(node);
            settle(&mut node).await;

            advance_to(1).await;
            faults_tx
                .send((Instant::now(), directive(20, None, None)))
                .unwrap();
            advance_to(10).await;
            if poll_at_10_ms {
                // The node runs its 10 ms tick before the reader sees the frame.
                settle(&mut node).await;
                assert_eq!(obs_rx.borrow().faults.blackout_until_us, Some(21_000));
            }
            write_consumed(&mut to_mcu, &frame).await;

            advance_to(22).await;
            settle(&mut node).await;
            let at_22 = obs_rx.borrow().clone();
            assert_eq!(at_22.mcu_us, 22_000);
            assert_eq!(
                at_22.faults.blackout_until_us,
                Some(21_000),
                "{poll_at_10_ms}"
            );
            assert_eq!(at_22.last_command_rx_mcu_us, None, "{poll_at_10_ms}");

            // A command read after the blackout lands on its own tick even when the node wakes
            // 7 ms later.
            advance_to(23).await;
            write_consumed(&mut to_mcu, &fresh).await;
            advance_to(30).await;
            settle(&mut node).await;
            assert_eq!(
                obs_rx.borrow().last_command_rx_mcu_us,
                Some(23_000),
                "{poll_at_10_ms}"
            );
            drain.abort();
        }
    }

    // spec: sitl-runner / SitlLocal fault lab directives applied to the simulated vehicles
    #[test]
    fn blackout_replaces_on_positive_ms_and_zero_leaves_it_unchanged() {
        let mut f = FaultState::default();
        f.apply(1_000_000, 1_000_000, &directive(350, None, None));
        assert_eq!(f.blackout_until_us, Some(1_350_000));
        assert!(f.blackout_active(1_349_999));
        assert!(!f.blackout_active(1_350_000));

        // param1 = 0 with a switch change leaves the active blackout as it was.
        f.apply(1_100_000, 1_100_000, &directive(0, Some(true), Some(true)));
        assert_eq!(f.blackout_until_us, Some(1_350_000));
        assert!(f.override_high && f.arm_high);

        // A new positive blackout replaces the old one, even when it ends sooner.
        f.apply(1_200_000, 1_200_000, &directive(50, None, None));
        assert_eq!(f.blackout_until_us, Some(1_250_000));
        assert!(
            f.override_high && f.arm_high,
            "None switches stay unchanged"
        );

        f.apply(
            1_300_000,
            1_300_000,
            &directive(0, Some(false), Some(false)),
        );
        assert!(!f.override_high && !f.arm_high);
    }

    use crate::mavlink::{
        CommandLongMsg, EdgeIngress, MAV_CMD_USER_1, MAV_FRAME_LOCAL_NED, MavlinkMessage,
        POSITION_TARGET_VELOCITY_YAW_RATE_MASK, SetPositionTargetLocalNedMsg,
    };
    use crate::trunk::CompanionTrunkCore;
    use bbwire::{DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US, ImuTelemetry};

    fn rover_truth() -> SimObservation {
        let node = VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default());
        observe(
            &node,
            0,
            &Transitions::new(0, node.mux().active_authority()),
            FaultState::default(),
        )
    }

    fn adapter(sysid: u8) -> MavlinkEdgeAdapter {
        MavlinkEdgeAdapter::new(
            sysid,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap()
    }

    fn sitl_trunk() -> (CompanionTrunkHandle, DuplexStream) {
        let (comp, mcu) = tokio::io::duplex(8192);
        let (rd, wr) = tokio::io::split(comp);
        let cfg = TrunkConfig {
            tap_capacity: Some(64),
            ..TrunkConfig::default()
        };
        (spawn_companion_trunk_io(rd, wr, cfg).unwrap(), mcu)
    }

    fn edge_vehicle(sysid: u8) -> (EdgeVehicle, DuplexStream) {
        let (trunk, mcu) = sitl_trunk();
        let (faults_tx, _) = mpsc::unbounded_channel();
        let (_, truth) = watch::channel(rover_truth());
        (
            EdgeVehicle::new(adapter(sysid), trunk, faults_tx, truth),
            mcu,
        )
    }

    // spec: sitl-runner / Live loopback MAVLink UDP multi-vehicle SITL runner
    #[tokio::test(start_paused = true)]
    async fn late_tap_consumption_keeps_the_trunk_receipt_time_for_attitude_freshness() {
        // A sample whose IMU reading is 0 us old when sent, received by the trunk at 1_000 us.
        let telemetry = McuTelemetry {
            uptime_us: 5_000_000,
            domain: Some(VehicleDomain::Rover),
            param_status: bbwire::ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Sample {
                sample_mcu_us: 5_000_000,
                latest_read_ok: true,
                body_rates_rad_s: [0.1, 0.2, 0.3],
                accel_body_m_s2: [0.0, 0.0, -9.80665],
                temp_c: 25.0,
            },
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_000,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };
        let mut health =
            CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US).snapshot(0);
        let (mut v, _mcu) = edge_vehicle(1);
        let (tap_tx, tap_rx) = broadcast::channel(8);
        v.tap = tap_rx;
        tap_tx
            .send(TrunkTapEvent::Telemetry {
                rx_companion_us: 1_000,
                clock_offset_us: None,
                telemetry,
            })
            .unwrap();
        tap_tx
            .send(TrunkTapEvent::Health {
                companion_us: 2_000,
                health,
            })
            .unwrap();
        health.state = LinkHealthState::Healthy;
        health.clock_locked = true;

        // The edge drains the tap long after receipt. #31 is due on a fresh adapter, and its
        // 50 ms age limit is measured from the trunk's 1_000 us receipt, not from the drain.
        for (now_us, sent) in [(51_000, true), (51_001, false)] {
            v.adapter = adapter(1);
            let input = v.edge_input(now_us, &health).unwrap();
            assert_eq!(input.telemetry_rx_us, 1_000);
            let has_31 = v
                .adapter
                .poll_outbound(now_us, &input)
                .iter()
                .any(|f| matches!(f.message, MavlinkMessage::AttitudeQuaternion(_)));
            assert_eq!(has_31, sent, "now = {now_us} us");
        }

        // Faulted parameter status must report GroundContact::Unknown even if domain were populated.
        let mut fault_telem = telemetry;
        fault_telem.param_status = bbwire::ParamLoadStatus::CorruptUnrecovered;
        let truth = *v.truth.borrow();
        assert_eq!(
            edge_state_input(fault_telem, 1_000, &health, &truth, 52_000).ground_contact,
            GroundContact::Unknown
        );
        fault_telem.domain = None;
        assert_eq!(
            edge_state_input(fault_telem, 1_000, &health, &truth, 52_000).ground_contact,
            GroundContact::Unknown
        );
    }

    fn frame_bytes(message: MavlinkMessage) -> Vec<u8> {
        encode_frame(&MavlinkFrame {
            sequence: 0,
            system_id: 255,
            component_id: 190,
            message,
        })
        .unwrap()
    }

    // spec: sitl-runner / Live loopback MAVLink UDP multi-vehicle SITL runner
    #[tokio::test(start_paused = true)]
    async fn setpoint_source_time_and_deadman_follow_datagram_arrival_not_dispatch() {
        let (v1, _mcu1) = edge_vehicle(1);
        let (v2, _mcu2) = edge_vehicle(2);
        let mut vehicles = vec![v1, v2];
        // One datagram: a command for vehicle 1 that is ACKed, then a setpoint for vehicle 2.
        let mut datagram = frame_bytes(MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: 1,
            target_component: 1,
            command: MAV_CMD_USER_1,
            confirmation: 0,
            param1: 0.0,
            param2: -1.0,
            param3: 0.0,
            param4: 0.0,
            param5: -1.0,
            param6: 0.0,
            param7: 0.0,
        }));
        datagram.extend(frame_bytes(MavlinkMessage::SetPositionTargetLocalNed(
            SetPositionTargetLocalNedMsg {
                time_boot_ms: 0,
                target_system: 2,
                target_component: 1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 1.0,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            },
        )));

        // The datagram arrives, then dispatch is delayed by 30 ms.
        let rx_at = Instant::now();
        tokio::time::advance(Duration::from_millis(30)).await;
        let (decoded, replies) = dispatch_datagram(&mut vehicles, &datagram, rx_at);
        assert!(decoded);
        assert_eq!(replies.len(), 1, "one COMMAND_ACK for vehicle 1");

        let v = &mut vehicles[1];
        let arrival_us = v.trunk.companion_us_at(rx_at).unwrap();
        assert!(v.trunk.now_companion_us() >= arrival_us + 30_000);
        assert_eq!(v.last_teleop_rx_us, Some(arrival_us));
        let vx_at = |v: &mut EdgeVehicle, t: u64| match v.adapter.current_companion_mode(t) {
            Some(CompanionMode::TeleopVelocity { vx_m_s, .. }) => vx_m_s,
            other => panic!("expected teleop, got {other:?}"),
        };
        assert_eq!(vx_at(v, arrival_us + 300_000), 1.0);
        assert_eq!(
            vx_at(v, arrival_us + 300_001),
            0.0,
            "deadman runs from arrival"
        );
        assert_eq!(vehicles[0].last_teleop_rx_us, None);
    }

    // spec: sitl-runner / Live loopback MAVLink UDP multi-vehicle SITL runner
    #[tokio::test]
    async fn start_sitl_rejects_an_invalid_config_before_binding() {
        // An occupied port would fail a bind; validation must answer first.
        let occupied = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let addr = occupied.local_addr().unwrap().to_string();
        for cfg in [
            SitlRunConfig {
                mavlink_udp: addr.clone(),
                ..SitlRunConfig::default()
            },
            SitlRunConfig {
                vehicles: vec![VehicleDomain::Rover; 2],
                sysid_base: 254,
                mavlink_udp: addr.clone(),
                ..SitlRunConfig::default()
            },
        ] {
            let err = start_sitl(&cfg)
                .await
                .err()
                .expect("invalid config accepted");
            assert!(!err.contains("bind"), "bound before validating: {err}");
        }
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
