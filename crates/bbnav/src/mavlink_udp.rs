// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Shared async MAVLink v2 UDP edge loop backing both `bbnav sitl` (`LinkTier::SitlLocal`) and
//! `bbnav trunk` (`LinkTier::DirectBench`, `#106`).
//!
//! One UDP socket owns one or more [`EdgeVehicle`] entries. Outbound telemetry goes to
//! `initial_peer` (`--mavlink-peer`) when supplied, or to the source address of the most recent
//! decoded inbound frame. On [`EdgeIngress::UntrustedNetworkTelemetryOnly`], an explicit
//! `initial_peer` stays pinned against redirection by unauthenticated LAN packets while immediate
//! `#77 COMMAND_ACK` replies still return to each sender.

use crate::mavlink::{
    AttitudeObservation, EdgeIngress, EdgeStateInput, GroundContact, InterveningStopEvents,
    LinkTier, MAV_COMP_ID_AUTOPILOT1, MAV_MISSION_OPERATION_CANCELLED, MainloopLoad,
    MavlinkEdgeAdapter, MavlinkFrame, MavlinkMessage, MavlinkStreamParser, MavlinkUdpBind,
    SitlFaultDirective, bind_mavlink_udp, encode_frame,
};
use crate::sitl::{SimObservation, sitl_edge_state_input};
use crate::trunk::{
    CompanionTrunkHandle, LinkHealthState, TrunkCommandHandle, TrunkConfig, TrunkHealthSnapshot,
    TrunkStateObservation, TrunkTapEvent,
};
use bbwire::{CompanionMode, ControlAuthority, McuTelemetry, ParamLoadStatus, VehicleDomain};
use std::net::SocketAddr;
use std::time::Duration;
use tokio::net::UdpSocket;
use tokio::sync::{broadcast, mpsc, watch};
use tokio::task::JoinHandle;
use tokio::time::{Instant, MissedTickBehavior};

/// Edge loop period: adapter modes are restaged and telemetry scheduled every `20 ms`.
pub const MAVLINK_EDGE_PERIOD_US: u64 = 20_000;

/// SITL-specific per-vehicle state boxed inside [`EdgeVehicleSource::Sitl`].
pub(crate) struct SitlVehicleSource {
    trunk: CompanionTrunkHandle,
    faults_tx: mpsc::UnboundedSender<(Instant, SitlFaultDirective)>,
    truth: watch::Receiver<SimObservation>,
    tap: broadcast::Receiver<TrunkTapEvent>,
    latest_telemetry: Option<(McuTelemetry, u64)>,
}

/// Per-vehicle state source plugged into the shared UDP edge loop.
pub(crate) enum EdgeVehicleSource {
    /// Simulated vehicle (`bbnav sitl`) supplying ground-truth pose and fault sink.
    Sitl(Box<SitlVehicleSource>),
    /// Real companion trunk (`bbnav trunk --mavlink-udp`) reading the trunk's current-boot
    /// telemetry snapshot directly under the trunk lock (no tap needed solely for `DirectBench`).
    DirectBench { observed_boot_epoch: u64 },
}

/// Outbound frame paired with an optional explicit UDP destination (`None` routes to the active
/// telemetry peer `last_peer`).
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct RoutedFrame {
    pub(crate) dest: Option<SocketAddr>,
    pub(crate) frame: MavlinkFrame,
}

/// One vehicle as the shared UDP edge loop sees it.
pub(crate) struct EdgeVehicle {
    pub(crate) adapter: MavlinkEdgeAdapter,
    cmd: TrunkCommandHandle,
    last_teleop_rx_us: Option<u64>,
    /// Active mission upload owner `((system_id, component_id), udp_socket)` for routing retries,
    /// expiry ACKs, and start/continue cancellation ACKs back to the upload initiator.
    active_upload_owner: Option<((u8, u8), SocketAddr)>,
    source: EdgeVehicleSource,
}

impl EdgeVehicle {
    pub(crate) fn new_sitl(
        adapter: MavlinkEdgeAdapter,
        trunk: CompanionTrunkHandle,
        faults_tx: mpsc::UnboundedSender<(Instant, SitlFaultDirective)>,
        truth: watch::Receiver<SimObservation>,
    ) -> Self {
        let cmd = trunk.command_handle();
        let tap = trunk
            .tap_receiver()
            .expect("SITL trunks are spawned with a tap");
        Self {
            adapter,
            cmd,
            last_teleop_rx_us: None,
            active_upload_owner: None,
            source: EdgeVehicleSource::Sitl(Box::new(SitlVehicleSource {
                trunk,
                faults_tx,
                truth,
                tap,
                latest_telemetry: None,
            })),
        }
    }

    pub(crate) fn new_direct_bench(adapter: MavlinkEdgeAdapter, cmd: TrunkCommandHandle) -> Self {
        let observed_boot_epoch = cmd.observe_state().boot_session_epoch;
        Self {
            adapter,
            cmd,
            last_teleop_rx_us: None,
            active_upload_owner: None,
            source: EdgeVehicleSource::DirectBench {
                observed_boot_epoch,
            },
        }
    }

    /// Synchronizes `DirectBench` with the trunk's current `boot_session_epoch` and newest
    /// telemetry snapshot under one trunk lock. On an epoch change, discards old staged mode,
    /// teleop receipt time, and trunk staged command before any dispatch or refresh.
    fn sync_direct_bench(&mut self) -> (TrunkStateObservation, bool) {
        let EdgeVehicleSource::DirectBench {
            observed_boot_epoch,
        } = &mut self.source
        else {
            unreachable!("sync_direct_bench called on non-DirectBench vehicle");
        };
        let obs = self.cmd.observe_state();
        if obs.boot_session_epoch != *observed_boot_epoch {
            *observed_boot_epoch = obs.boot_session_epoch;
            self.adapter.clear_staged_mode();
            self.last_teleop_rx_us = None;
            self.active_upload_owner = None;
            self.cmd.clear_command_mode();
        }
        let loaded_domain = match obs.telemetry {
            Some((telem, _)) if telem.param_status == ParamLoadStatus::Loaded => telem.domain,
            _ => None,
        };
        if let Some(domain) = loaded_domain {
            self.adapter.set_domain(domain);
        }
        (obs, loaded_domain.is_some())
    }

    /// Stages the adapter's current mode on the trunk; teleop carries its setpoint's receive time
    /// as source time so the MCU enforces the `300 ms` deadman too.
    fn stage_mode(&mut self, now_us: u64, boot_epoch: Option<u64>) {
        let Some(mode) = self.adapter.current_companion_mode(now_us) else {
            return;
        };
        let source_us = match mode {
            CompanionMode::TeleopVelocity { .. } => self.last_teleop_rx_us.unwrap_or(now_us),
            _ => now_us,
        };
        let clamped_source = source_us.min(now_us);
        match boot_epoch {
            Some(epoch) => {
                let _ = self
                    .cmd
                    .set_command_mode_for_boot(epoch, clamped_source, mode);
            }
            None => {
                let _ = self.cmd.set_command_mode_at(clamped_source, mode);
            }
        }
    }

    fn update_upload_owner_after_inbound(
        &mut self,
        src: SocketAddr,
        inbound: &MavlinkFrame,
        outbound: &[MavlinkFrame],
    ) {
        let started_upload = matches!(inbound.message, MavlinkMessage::MissionCount(_))
            && outbound.iter().any(|f| {
                matches!(
                    f.message,
                    MavlinkMessage::MissionRequestInt(req)
                        if req.seq == 0
                            && (req.target_system, req.target_component)
                                == (inbound.system_id, inbound.component_id)
                )
            });
        if started_upload {
            self.active_upload_owner = Some(((inbound.system_id, inbound.component_id), src));
        } else if self.adapter.active_upload_peer().is_none() {
            self.active_upload_owner = None;
        }
    }

    fn route_inbound_replies(
        prev_owner: Option<((u8, u8), SocketAddr)>,
        src: SocketAddr,
        frames: Vec<MavlinkFrame>,
    ) -> Vec<RoutedFrame> {
        frames
            .into_iter()
            .map(|frame| {
                let dest = match (&frame.message, prev_owner) {
                    (MavlinkMessage::MissionAck(ack), Some((owner_peer, owner_sock)))
                        if ack.ack_type == MAV_MISSION_OPERATION_CANCELLED
                            && (ack.target_system, ack.target_component) == owner_peer =>
                    {
                        Some(owner_sock)
                    }
                    _ => Some(src),
                };
                RoutedFrame { dest, frame }
            })
            .collect()
    }

    fn route_tick_frames(
        prev_owner: Option<((u8, u8), SocketAddr)>,
        frames: Vec<MavlinkFrame>,
    ) -> Vec<RoutedFrame> {
        frames
            .into_iter()
            .map(|frame| {
                let dest = match (&frame.message, prev_owner) {
                    (MavlinkMessage::MissionRequestInt(req), Some((owner_peer, owner_sock)))
                        if (req.target_system, req.target_component) == owner_peer =>
                    {
                        Some(owner_sock)
                    }
                    (MavlinkMessage::MissionAck(ack), Some((owner_peer, owner_sock)))
                        if ack.ack_type == MAV_MISSION_OPERATION_CANCELLED
                            && (ack.target_system, ack.target_component) == owner_peer =>
                    {
                        Some(owner_sock)
                    }
                    _ => None,
                };
                RoutedFrame { dest, frame }
            })
            .collect()
    }

    /// Processes one decoded inbound frame stamped with datagram arrival `rx_at` / `rx_us` and
    /// sender socket `src`.
    fn handle_inbound(
        &mut self,
        rx_at: Instant,
        rx_us: Option<u64>,
        src: SocketAddr,
        frame: &MavlinkFrame,
    ) -> Vec<RoutedFrame> {
        match self.source {
            EdgeVehicleSource::DirectBench { .. } => {
                let (obs, boot_confirmed) = self.sync_direct_bench();
                // Command eligibility is bound to datagram receipt time against the current boot's
                // first Loaded known-domain confirmation timestamp. Both timestamps are truncated
                // to whole companion microseconds by `TrunkCommandHandle`, so require strict
                // `rx > confirmed_us` to decline ambiguous same-microsecond ties (e.g. a
                // pre-confirmation datagram received sub-microsecond before confirmation) without
                // mutating adapter state.
                let eligible_at_rx = boot_confirmed
                    && matches!(
                        (rx_us, obs.boot_loaded_confirmed_us),
                        (Some(rx), Some(confirmed_us)) if rx > confirmed_us
                    );
                if !eligible_at_rx {
                    // On `LoopbackTrusted` before current-boot `Loaded` confirmation (or for a
                    // delayed pre-confirmation datagram), allow GCS `HEARTBEAT` liveness without
                    // staging commands; deny addressed `#76` and drop `#84`. On
                    // `UntrustedNetworkTelemetryOnly`, `deny_if_addressed` matches
                    // `handle_inbound_frame` identically.
                    if self.adapter.ingress() == EdgeIngress::LoopbackTrusted
                        && matches!(frame.message, MavlinkMessage::Heartbeat(_))
                    {
                        let frames = self
                            .adapter
                            .handle_inbound_frame(rx_us.unwrap_or(0), frame)
                            .outbound_frames;
                        return Self::route_inbound_replies(None, src, frames);
                    }
                    let frames = self.adapter.deny_if_addressed(frame).outbound_frames;
                    return Self::route_inbound_replies(None, src, frames);
                }
                let rx_us = rx_us.expect("eligible_at_rx requires Some(rx_us)");
                let prev_owner = self.active_upload_owner;
                let out = self.adapter.handle_inbound_frame(rx_us, frame);
                self.update_upload_owner_after_inbound(src, frame, &out.outbound_frames);
                if let Some(cmd) = out.command {
                    if matches!(cmd.mode, CompanionMode::TeleopVelocity { .. }) {
                        self.last_teleop_rx_us = Some(rx_us);
                    }
                    let now = self.cmd.now_companion_us();
                    self.stage_mode(now, Some(obs.boot_session_epoch));
                }
                Self::route_inbound_replies(prev_owner, src, out.outbound_frames)
            }
            EdgeVehicleSource::Sitl(_) => {
                // Drain any pending telemetry first so intervening disarm / P1 / P4 pulses are
                // applied before handling inbound commands or mission frames.
                let events = match &mut self.source {
                    EdgeVehicleSource::Sitl(sitl) => {
                        drain_telemetry_tap(&mut sitl.tap, &mut sitl.latest_telemetry)
                    }
                    EdgeVehicleSource::DirectBench { .. } => unreachable!(),
                };
                let rx_us = rx_us.unwrap_or(0);
                let stop_frames = self.adapter.apply_intervening_stop_events(rx_us, events);
                let prev_owner = self.active_upload_owner;
                let out = self.adapter.handle_inbound_frame(rx_us, frame);
                self.update_upload_owner_after_inbound(src, frame, &out.outbound_frames);
                if let Some(directive) = out.sitl_fault
                    && let EdgeVehicleSource::Sitl(sitl) = &self.source
                {
                    let _ = sitl.faults_tx.send((rx_at, directive));
                }
                if out.command.is_some() || !stop_frames.is_empty() {
                    if out
                        .command
                        .as_ref()
                        .is_some_and(|c| matches!(c.mode, CompanionMode::TeleopVelocity { .. }))
                    {
                        self.last_teleop_rx_us = Some(rx_us);
                    }
                    let now = self.cmd.now_companion_us();
                    self.stage_mode(now, None);
                }
                let mut routed: Vec<RoutedFrame> = stop_frames
                    .into_iter()
                    .map(|f| RoutedFrame {
                        dest: None,
                        frame: f,
                    })
                    .collect();
                routed.extend(Self::route_inbound_replies(
                    prev_owner,
                    src,
                    out.outbound_frames,
                ));
                routed
            }
        }
    }

    /// Runs one periodic `20 ms` edge tick: restages active mode and polls outbound telemetry.
    pub(crate) fn tick(&mut self) -> Vec<RoutedFrame> {
        let prev_owner = self.active_upload_owner;
        match self.source {
            EdgeVehicleSource::DirectBench { .. } => {
                let (obs, boot_confirmed) = self.sync_direct_bench();
                let now = self.cmd.now_companion_us();
                if boot_confirmed {
                    self.stage_mode(now, Some(obs.boot_session_epoch));
                }
                let Some((telemetry, telemetry_rx_us)) = obs.telemetry else {
                    return Vec::new();
                };
                let input = direct_bench_edge_state_input(telemetry, telemetry_rx_us, &obs.health);
                let frames = self.adapter.poll_outbound(now, &input);
                if self.adapter.active_upload_peer().is_none() {
                    self.active_upload_owner = None;
                }
                Self::route_tick_frames(prev_owner, frames)
            }
            EdgeVehicleSource::Sitl(_) => {
                let (events, latest, health, truth) = match &mut self.source {
                    EdgeVehicleSource::Sitl(sitl) => {
                        let events = drain_telemetry_tap(&mut sitl.tap, &mut sitl.latest_telemetry);
                        (
                            events,
                            sitl.latest_telemetry,
                            sitl.trunk.latest_health(),
                            *sitl.truth.borrow(),
                        )
                    }
                    EdgeVehicleSource::DirectBench { .. } => unreachable!(),
                };
                // Sample companion time AFTER draining the telemetry tap (matching DirectBench's
                // observe-then-now order) so a sample received concurrently on the trunk reader
                // thread never appears future-dated relative to `now`.
                let now = self.cmd.now_companion_us();
                let mut frames = self.adapter.apply_intervening_stop_events(now, events);
                if let Some((telemetry, rx_us)) = latest {
                    let input = sitl_edge_state_input(telemetry, rx_us, &health, &truth, now);
                    frames.extend(self.adapter.poll_outbound(now, &input));
                }
                if self.adapter.active_upload_peer().is_none() {
                    self.active_upload_owner = None;
                }
                // Stage after polling so Pure Pursuit velocity updates, completion HoldPosition,
                // and intervening or current stop transitions reach the trunk on the same tick.
                self.stage_mode(now, None);
                Self::route_tick_frames(prev_owner, frames)
            }
        }
    }

    pub(crate) async fn shutdown(self) {
        if let EdgeVehicleSource::Sitl(sitl) = self.source {
            let _ = sitl.trunk.shutdown().await;
        }
    }

    #[cfg(test)]
    pub(crate) fn cmd(&self) -> &TrunkCommandHandle {
        &self.cmd
    }

    #[cfg(test)]
    pub(crate) const fn last_teleop_rx_us(&self) -> Option<u64> {
        self.last_teleop_rx_us
    }

    #[cfg(test)]
    pub(crate) fn replace_sitl_tap(&mut self, new_tap: broadcast::Receiver<TrunkTapEvent>) {
        if let EdgeVehicleSource::Sitl(sitl) = &mut self.source {
            sitl.tap = new_tap;
        }
    }

    #[cfg(test)]
    pub(crate) fn sitl_truth(&self) -> Option<SimObservation> {
        match &self.source {
            EdgeVehicleSource::Sitl(sitl) => Some(*sitl.truth.borrow()),
            EdgeVehicleSource::DirectBench { .. } => None,
        }
    }

    #[cfg(test)]
    pub(crate) fn sitl_edge_input(
        &mut self,
        now_us: u64,
        health: &TrunkHealthSnapshot,
    ) -> Option<EdgeStateInput> {
        let EdgeVehicleSource::Sitl(sitl) = &mut self.source else {
            return None;
        };
        drain_telemetry_tap(&mut sitl.tap, &mut sitl.latest_telemetry);
        let (telemetry, rx_us) = sitl.latest_telemetry?;
        Some(sitl_edge_state_input(
            telemetry,
            rx_us,
            health,
            &sitl.truth.borrow(),
            now_us,
        ))
    }
}

/// Builds pre-EKF `LinkTier::DirectBench` [`EdgeStateInput`] from live MCU telemetry and trunk
/// health.
#[must_use]
pub(crate) fn direct_bench_edge_state_input(
    telemetry: McuTelemetry,
    telemetry_rx_us: u64,
    health: &TrunkHealthSnapshot,
) -> EdgeStateInput {
    // shortcut: DirectBench passes AttitudeObservation::Unavailable while firmware/bbpilot
    // streams placeholder quat_wxyz = [1, 0, 0, 0], switch to AttitudeObservation::Valid once
    // M2.1 EKF attitude fusion lands.
    // shortcut: McuTelemetry carries no RC link-health bit, so DirectBench sets crsf_link_healthy
    // only from positive DirectCrsfOverride evidence until the wire schema carries RC link health.
    EdgeStateInput {
        link_tier: LinkTier::DirectBench,
        telemetry,
        telemetry_rx_us,
        attitude: AttitudeObservation::Unavailable,
        mainloop_load: MainloopLoad::UNAVAILABLE,
        ground_contact: GroundContact::Unknown,
        clock_sync_locked: health.clock_locked,
        crsf_link_healthy: telemetry.active_authority == ControlAuthority::DirectCrsfOverride,
        companion_trunk_healthy: health.state == LinkHealthState::Healthy,
        last_rtt_us: health.last_rtt_us,
        local_position: None,
        global_position: None,
    }
}

/// Keeps the newest telemetry from the trunk tap together with the trunk's own receive time,
/// while preserving any intervening disarm, P1 override, or P4 failsafe sample (or tap lag) so a
/// brief stop pulse between 50 Hz edge polls is never overwritten before mission/teleop handling.
fn drain_telemetry_tap(
    tap: &mut broadcast::Receiver<TrunkTapEvent>,
    latest: &mut Option<(McuTelemetry, u64)>,
) -> InterveningStopEvents {
    let mut events = InterveningStopEvents::default();
    loop {
        match tap.try_recv() {
            Ok(TrunkTapEvent::Telemetry {
                rx_companion_us,
                telemetry,
                ..
            }) => {
                if !telemetry.armed {
                    events.saw_disarm = true;
                }
                if matches!(
                    telemetry.active_authority,
                    ControlAuthority::DirectCrsfOverride | ControlAuthority::McuFailsafe
                ) {
                    events.saw_override_or_failsafe = true;
                }
                *latest = Some((telemetry, rx_companion_us));
            }
            Ok(_) => {}
            Err(broadcast::error::TryRecvError::Lagged(_)) => {
                events.saw_override_or_failsafe = true;
            }
            Err(_) => break,
        }
    }
    events
}

/// Offers every frame of one datagram from `src` to every vehicle, stamping inbound frames and
/// teleop source time with the datagram's arrival `rx_at`, never with dispatch time. Returns
/// whether any frame decoded and the routed replies.
pub(crate) fn dispatch_datagram_from(
    vehicles: &mut [EdgeVehicle],
    datagram: &[u8],
    rx_at: Instant,
    src: SocketAddr,
) -> (bool, Vec<RoutedFrame>) {
    // UDP datagrams are self-contained: a fresh parser per datagram keeps a corrupt tail from
    // prefixing the next sender's frame.
    let frames = MavlinkStreamParser::new().push_bytes(datagram);
    let rx_us: Vec<Option<u64>> = vehicles
        .iter()
        .map(|v| v.cmd.companion_us_at(rx_at))
        .collect();
    let mut decoded = false;
    let mut replies = Vec::new();
    for frame in frames.into_iter().flatten() {
        decoded = true;
        for (v, &rx_us) in vehicles.iter_mut().zip(&rx_us) {
            replies.extend(v.handle_inbound(rx_at, rx_us, src, &frame));
        }
    }
    (decoded, replies)
}

/// Test helper preserving the single-peer `dispatch_datagram` signature.
#[cfg(test)]
pub(crate) fn dispatch_datagram(
    vehicles: &mut [EdgeVehicle],
    datagram: &[u8],
    rx_at: Instant,
) -> (bool, Vec<MavlinkFrame>) {
    let dummy_src: SocketAddr = "127.0.0.1:14550".parse().expect("literal socket addr");
    let (decoded, routed) = dispatch_datagram_from(vehicles, datagram, rx_at, dummy_src);
    (decoded, routed.into_iter().map(|r| r.frame).collect())
}

async fn send_frame(socket: &UdpSocket, peer: SocketAddr, frame: &MavlinkFrame) {
    if let Ok(bytes) = encode_frame(frame) {
        let _ = socket.send_to(&bytes, peer).await;
    }
}

/// Shared async MAVLink v2 UDP edge loop used by both `bbnav sitl` and `bbnav trunk`.
///
/// Outbound telemetry starts at `initial_peer` (`--mavlink-peer`). On
/// [`EdgeIngress::UntrustedNetworkTelemetryOnly`], an explicit `initial_peer` stays pinned so
/// unauthenticated LAN frames cannot redirect telemetry away from the configured ground station
/// (immediate replies still return to each sender); on [`EdgeIngress::LoopbackTrusted`] or when
/// `initial_peer` is `None`, any decoded inbound frame updates the telemetry destination to `src`.
/// Active mission upload retries, expiry ACKs, and cancellation ACKs route to the upload owner's
/// socket per vehicle.
pub(crate) async fn run_mavlink_udp_edge(
    socket: UdpSocket,
    ingress: EdgeIngress,
    initial_peer: Option<SocketAddr>,
    mut vehicles: Vec<EdgeVehicle>,
    mut stop: watch::Receiver<bool>,
) {
    let pin_peer = ingress == EdgeIngress::UntrustedNetworkTelemetryOnly && initial_peer.is_some();
    let mut last_peer = initial_peer;
    let mut buf = vec![0u8; 65_536];
    let mut tick = tokio::time::interval(Duration::from_micros(MAVLINK_EDGE_PERIOD_US));
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    loop {
        tokio::select! {
            _ = stop.changed() => break,
            recv = socket.recv_from(&mut buf) => {
                let Ok((n, src)) = recv else { continue };
                let rx_at = Instant::now();
                let (decoded, replies) = dispatch_datagram_from(&mut vehicles, &buf[..n], rx_at, src);
                if decoded && !pin_peer {
                    last_peer = Some(src);
                }
                for rf in &replies {
                    let target = rf.dest.or(last_peer).unwrap_or(src);
                    send_frame(&socket, target, &rf.frame).await;
                }
            }
            _ = tick.tick() => {
                for v in &mut vehicles {
                    let frames = v.tick();
                    for rf in &frames {
                        if let Some(target) = rf.dest.or(last_peer) {
                            send_frame(&socket, target, &rf.frame).await;
                        }
                    }
                }
            }
        }
    }
    for v in vehicles {
        v.shutdown().await;
    }
}

/// Running `bbnav trunk --mavlink-udp` (`LinkTier::DirectBench`) UDP edge handle.
pub struct TrunkMavlinkEdge {
    local_addr: SocketAddr,
    ingress: EdgeIngress,
    stop: watch::Sender<bool>,
    task: JoinHandle<()>,
}

impl TrunkMavlinkEdge {
    #[must_use]
    pub const fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }

    #[must_use]
    pub const fn ingress(&self) -> EdgeIngress {
        self.ingress
    }

    /// Signals the UDP edge task to stop and awaits its clean shutdown.
    pub async fn stop(self) {
        let _ = self.stop.send(true);
        let _ = self.task.await;
    }
}

/// Validates `cfg`, resolves and binds `--mavlink-udp` under the `#41` keyless bind policy, prints
/// any network-bind startup warning to stderr, and spawns the shared MAVLink v2 UDP edge loop at
/// [`LinkTier::DirectBench`] against `handle`.
pub async fn start_trunk_mavlink_udp(
    cfg: &TrunkConfig,
    handle: &CompanionTrunkHandle,
) -> Result<TrunkMavlinkEdge, String> {
    cfg.validate()?;
    let udp_addr = cfg
        .mavlink_udp
        .as_deref()
        .ok_or_else(|| "--mavlink-udp must be configured".to_string())?;
    let bind = MavlinkUdpBind::resolve(udp_addr, cfg.mavlink_allow_network_bind)
        .map_err(|e| e.to_string())?;
    let (socket, ingress) = bind_mavlink_udp(&bind)
        .await
        .map_err(|e| format!("MAVLink UDP bind {}: {e}", bind.addr()))?;
    if let Some(warning) = bind.startup_warning() {
        eprintln!("{warning}");
    }
    let local_addr = socket.local_addr().map_err(|e| e.to_string())?;
    // Placeholder domain is never exposed before current-boot telemetry arrives: outbound waits for
    // `obs.telemetry.is_some()`, and trusted inbound commands are gated on `Loaded` + `Some(domain)`
    // (which syncs `adapter.set_domain(domain)` before dispatch).
    let adapter = MavlinkEdgeAdapter::new(
        cfg.sysid,
        MAV_COMP_ID_AUTOPILOT1,
        VehicleDomain::Quadcopter,
        LinkTier::DirectBench,
        ingress,
    )
    .map_err(|e| format!("{e:?}"))?;
    let vehicle = EdgeVehicle::new_direct_bench(adapter, handle.command_handle());
    let (stop, stop_rx) = watch::channel(false);
    let task = tokio::spawn(run_mavlink_udp_edge(
        socket,
        ingress,
        cfg.mavlink_peer,
        vec![vehicle],
        stop_rx,
    ));
    Ok(TrunkMavlinkEdge {
        local_addr,
        ingress,
        stop,
        task,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trunk::CompanionTrunkCore;
    use bbwire::{DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US, ImuTelemetry};

    // spec: mavlink-edge / Trunk MAVLink CLI validation and pre-EKF DirectBench inputs
    #[test]
    fn direct_bench_edge_state_input_withholds_pre_ekf_fields_and_gates_crsf_health_on_override() {
        let mut health =
            CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US).snapshot(0);
        health.state = LinkHealthState::Healthy;
        health.clock_locked = true;
        health.last_rtt_us = Some(820);

        for (authority, expected_crsf_healthy) in [
            (ControlAuthority::DirectCrsfOverride, true),
            (ControlAuthority::CompanionTeleop, false),
            (ControlAuthority::CompanionAutonomous, false),
            (ControlAuthority::McuFailsafe, false),
        ] {
            let telemetry = McuTelemetry {
                uptime_us: 100_000,
                domain: Some(VehicleDomain::Rover),
                param_status: ParamLoadStatus::Loaded,
                active_authority: authority,
                armed: false,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: ImuTelemetry::Unavailable,
                imu_fault_count: 0,
                loop_dt_us: 1_000,
                max_loop_dt_us: 1_020,
                failsafe_count: 0,
                crc_error_count: 0,
                schema_mismatch_count: 0,
            };
            let input = direct_bench_edge_state_input(telemetry, 42_000, &health);
            assert_eq!(input.link_tier, LinkTier::DirectBench);
            assert_eq!(input.telemetry_rx_us, 42_000);
            assert_eq!(input.attitude, AttitudeObservation::Unavailable);
            assert_eq!(input.mainloop_load, MainloopLoad::UNAVAILABLE);
            assert_eq!(input.ground_contact, GroundContact::Unknown);
            assert_eq!(input.local_position, None);
            assert_eq!(input.global_position, None);
            assert!(input.clock_sync_locked);
            assert!(input.companion_trunk_healthy);
            assert_eq!(input.last_rtt_us, Some(820));
            assert_eq!(
                input.crsf_link_healthy, expected_crsf_healthy,
                "authority={authority:?}"
            );
        }
    }

    // spec: mavlink-edge / DirectBench current-boot domain and guarded-write epoch gating
    #[tokio::test(start_paused = true)]
    async fn direct_bench_delayed_and_multiframe_datagrams_before_boot_confirmation_are_denied() {
        use crate::mavlink::{
            CommandLongMsg, MAV_CMD_DO_SET_MODE, MAV_CMD_NAV_LOITER_UNLIM, MAV_FRAME_LOCAL_NED,
            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED,
            POSITION_TARGET_VELOCITY_YAW_RATE_MASK, SetPositionTargetLocalNedMsg,
        };
        use crate::trunk::spawn_companion_trunk_io;
        use bbwire::{
            CompanionFrame, CompanionFrameDecoder, HelloFrame, MAX_COBS_BODY_LEN,
            MAX_WIRE_FRAME_LEN, McuFrame, McuTrunkEndpoint, encode_mcu_frame,
        };
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        const ROVER_HOLD_WORD: f32 = 0xB100_1300_u32 as f32;

        let gcs_bytes = |msg: MavlinkMessage| -> Vec<u8> {
            encode_frame(&MavlinkFrame {
                sequence: 0,
                system_id: 255,
                component_id: 190,
                message: msg,
            })
            .unwrap()
        };
        let do_set_mode = gcs_bytes(MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: 1,
            target_component: MAV_COMP_ID_AUTOPILOT1,
            command: MAV_CMD_DO_SET_MODE,
            confirmation: 0,
            param1: f32::from(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
            param2: ROVER_HOLD_WORD,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
        }));
        let nav_loiter = gcs_bytes(MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: 1,
            target_component: MAV_COMP_ID_AUTOPILOT1,
            command: MAV_CMD_NAV_LOITER_UNLIM,
            confirmation: 0,
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
        }));
        let local_ned = gcs_bytes(MavlinkMessage::SetPositionTargetLocalNed(
            SetPositionTargetLocalNedMsg {
                time_boot_ms: 0,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 1.25,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            },
        ));
        let mut multiframe = Vec::new();
        multiframe.extend_from_slice(&do_set_mode);
        multiframe.extend_from_slice(&nav_loiter);
        multiframe.extend_from_slice(&local_ned);

        let rover_telem = |uptime_us: u64| McuTelemetry {
            uptime_us,
            domain: Some(VehicleDomain::Rover),
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Unavailable,
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_000,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };

        let (comp_io, mcu_io) = tokio::io::duplex(16_384);
        let (comp_rd, comp_wr) = tokio::io::split(comp_io);
        let (mut mcu_rd, mut mcu_wr) = tokio::io::split(mcu_io);
        let cfg = TrunkConfig {
            ping_interval_us: 25_000,
            command_interval_us: 20_000,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg).unwrap();
        let adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        let mut vehicles = vec![EdgeVehicle::new_direct_bench(
            adapter,
            handle.command_handle(),
        )];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut rx_buf = [0u8; 512];

        // 1. Capture pre-first-confirmation receipt time at t = 500 us, then confirm Boot 1 at t = 1_000 us.
        tokio::time::advance(Duration::from_micros(500)).await;
        let pre_boot1_rx_at = Instant::now();
        tokio::time::advance(Duration::from_micros(500)).await;
        let h1 = encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(1)), &mut wire_buf)
            .unwrap()
            .to_vec();
        let t1 = encode_mcu_frame(&McuFrame::Telemetry(rover_telem(1_000_000)), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_wr.write_all(&h1).await.unwrap();
        mcu_wr.write_all(&t1).await.unwrap();
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        let obs1 = handle.observe_state();
        assert_eq!(obs1.boot_loaded_confirmed_us, Some(1_000));
        let _ = vehicles[0].tick();

        // Pre-first-confirmation delayed datagrams (DO_SET_MODE, NAV_LOITER_UNLIM, #84) are all denied/dropped.
        let (_, pre_replies) = dispatch_datagram(&mut vehicles, &multiframe, pre_boot1_rx_at);
        assert_eq!(pre_replies.len(), 2);
        for reply in &pre_replies {
            match &reply.message {
                MavlinkMessage::CommandAck(ack) => assert_eq!(ack.result, MAV_RESULT_DENIED),
                other => panic!("expected COMMAND_ACK(DENIED), got {other:?}"),
            }
        }
        assert_eq!(
            vehicles[0]
                .adapter
                .current_companion_mode(handle.now_companion_us()),
            None
        );
        assert_eq!(vehicles[0].last_teleop_rx_us(), None);

        // 2. Capture delayed datagrams during Boot 1 at t = 1_500 us, then reboot to Boot 2 (Hello 2 +
        //    Loaded Rover telemetry) at t = 2_500 us before dispatch.
        tokio::time::advance(Duration::from_micros(500)).await;
        let boot1_delayed_rx_at = Instant::now();
        assert_eq!(handle.companion_us_at(boot1_delayed_rx_at), Some(1_500));

        tokio::time::advance(Duration::from_micros(1_000)).await;
        let mut ep2 = McuTrunkEndpoint::<8>::with_session_nonce(2);
        let h2 = encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(2)), &mut wire_buf)
            .unwrap()
            .to_vec();
        let t2 = encode_mcu_frame(&McuFrame::Telemetry(rover_telem(500_000)), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_wr.write_all(&h2).await.unwrap();
        mcu_wr.write_all(&t2).await.unwrap();
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        let obs2 = handle.observe_state();
        assert!(obs2.boot_session_epoch > obs1.boot_session_epoch);
        assert_eq!(obs2.boot_loaded_confirmed_us, Some(2_500));

        // Answer Boot 2 Ping so ClockSync locks on Boot 2.
        tokio::time::advance(Duration::from_millis(25)).await;
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        let mut raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut boot2_raw_cmds = 0u64;
        while let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(1), mcu_rd.read(&mut rx_buf)).await
        {
            if n == 0 {
                break;
            }
            for &b in &rx_buf[..n] {
                if let Some(Ok(CompanionFrame::Command(_))) = raw_dec.push_byte(b) {
                    boot2_raw_cmds += 1;
                }
            }
            let _ = ep2.ingest_rx_bytes(525_000, &rx_buf[..n]);
            while let Ok(Some(pong)) = ep2.encode_next_pong(525_000, &mut wire_buf) {
                mcu_wr.write_all(pong).await.unwrap();
            }
        }
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        assert!(handle.observe_state().health.clock_locked);

        // Dispatch delayed Boot 1 datagrams (DO_SET_MODE, NAV_LOITER_UNLIM, LOCAL_NED #84, and
        // multi-frame combined): every #76 gets DENIED, #84 dropped, zero adapter mutation or wire commands.
        for datagram in [&do_set_mode, &nav_loiter, &local_ned, &multiframe] {
            let (decoded, replies) =
                dispatch_datagram(&mut vehicles, datagram, boot1_delayed_rx_at);
            assert!(decoded);
            for reply in &replies {
                match &reply.message {
                    MavlinkMessage::CommandAck(ack) => assert_eq!(ack.result, MAV_RESULT_DENIED),
                    other => panic!("expected COMMAND_ACK(DENIED), got {other:?}"),
                }
            }
            assert_eq!(
                vehicles[0]
                    .adapter
                    .current_companion_mode(handle.now_companion_us()),
                None,
                "delayed pre-reboot datagram must never mutate adapter staged_mode"
            );
            assert_eq!(vehicles[0].last_teleop_rx_us(), None);
        }
        let _ = vehicles[0].tick();
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        while let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(1), mcu_rd.read(&mut rx_buf)).await
        {
            if n == 0 {
                break;
            }
            for &b in &rx_buf[..n] {
                if let Some(Ok(CompanionFrame::Command(_))) = raw_dec.push_byte(b) {
                    boot2_raw_cmds += 1;
                }
            }
        }
        assert_eq!(boot2_raw_cmds, 0);
        assert_eq!(handle.observe_state().health.tx_commands_sent, 0);

        // 3. Positive control: capture a fresh post-confirmation datagram at t_post, THEN feed a
        //    newer Boot 2 telemetry sample before dispatch -> MUST still be ACCEPTED (uses FIRST
        //    Loaded confirmation timestamp, not latest telemetry timestamp!).
        tokio::time::advance(Duration::from_micros(500)).await;
        let post_confirm_rx_at = Instant::now();
        tokio::time::advance(Duration::from_micros(1_000)).await;
        let t2_newer = encode_mcu_frame(&McuFrame::Telemetry(rover_telem(526_500)), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_wr.write_all(&t2_newer).await.unwrap();
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        assert_eq!(
            handle.observe_state().boot_loaded_confirmed_us,
            Some(2_500),
            "newer telemetry must not overwrite first confirmation timestamp"
        );

        // Both NAV_LOITER_UNLIM and DO_SET_MODE and LOCAL_NED #84 succeed after confirmation.
        let (_, loiter_replies) = dispatch_datagram(&mut vehicles, &nav_loiter, post_confirm_rx_at);
        assert_eq!(loiter_replies.len(), 1);
        match &loiter_replies[0].message {
            MavlinkMessage::CommandAck(ack) => assert_eq!(ack.result, MAV_RESULT_ACCEPTED),
            other => panic!("expected ACCEPTED for post-confirm NAV_LOITER_UNLIM, got {other:?}"),
        }
        assert_eq!(
            vehicles[0]
                .adapter
                .current_companion_mode(handle.now_companion_us()),
            Some(CompanionMode::HoldPosition)
        );

        let (_, mode_replies) = dispatch_datagram(&mut vehicles, &do_set_mode, post_confirm_rx_at);
        assert_eq!(mode_replies.len(), 1);
        match &mode_replies[0].message {
            MavlinkMessage::CommandAck(ack) => assert_eq!(ack.result, MAV_RESULT_ACCEPTED),
            other => panic!("expected ACCEPTED for post-confirm DO_SET_MODE, got {other:?}"),
        }

        let (_, sp_replies) = dispatch_datagram(&mut vehicles, &local_ned, post_confirm_rx_at);
        assert!(sp_replies.is_empty());
        assert!(matches!(
            vehicles[0]
                .adapter
                .current_companion_mode(handle.now_companion_us()),
            Some(CompanionMode::TeleopVelocity { vx_m_s, .. }) if (vx_m_s - 1.25).abs() < 1e-6
        ));

        let _ = handle.shutdown().await;
    }

    // spec: mavlink-edge / DirectBench current-boot domain and guarded-write epoch gating
    #[tokio::test(start_paused = true)]
    async fn direct_bench_same_microsecond_tie_before_boot_confirmation_is_denied() {
        use crate::mavlink::{
            CommandLongMsg, MAV_CMD_DO_SET_MODE, MAV_CMD_NAV_LOITER_UNLIM, MAV_FRAME_LOCAL_NED,
            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED,
            POSITION_TARGET_VELOCITY_YAW_RATE_MASK, SetPositionTargetLocalNedMsg,
        };
        use crate::trunk::spawn_companion_trunk_io;
        use bbcore::{CommandMux, RcPolicy};
        use bbwire::{
            CompanionFrame, CompanionFrameDecoder, HelloFrame, MAX_COBS_BODY_LEN,
            MAX_WIRE_FRAME_LEN, McuFrame, McuTrunkEndpoint, encode_mcu_frame,
        };
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        const ROVER_HOLD_WORD: f32 = 0xB100_1300_u32 as f32;

        let gcs_bytes = |msg: MavlinkMessage| -> Vec<u8> {
            encode_frame(&MavlinkFrame {
                sequence: 0,
                system_id: 255,
                component_id: 190,
                message: msg,
            })
            .unwrap()
        };
        let do_set_mode = gcs_bytes(MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: 1,
            target_component: MAV_COMP_ID_AUTOPILOT1,
            command: MAV_CMD_DO_SET_MODE,
            confirmation: 0,
            param1: f32::from(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
            param2: ROVER_HOLD_WORD,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
        }));
        let nav_loiter = gcs_bytes(MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: 1,
            target_component: MAV_COMP_ID_AUTOPILOT1,
            command: MAV_CMD_NAV_LOITER_UNLIM,
            confirmation: 0,
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
        }));
        let local_ned = gcs_bytes(MavlinkMessage::SetPositionTargetLocalNed(
            SetPositionTargetLocalNedMsg {
                time_boot_ms: 0,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 1.25,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            },
        ));
        let mut multiframe = Vec::new();
        multiframe.extend_from_slice(&do_set_mode);
        multiframe.extend_from_slice(&nav_loiter);
        multiframe.extend_from_slice(&local_ned);

        let rover_telem = |uptime_us: u64| McuTelemetry {
            uptime_us,
            domain: Some(VehicleDomain::Rover),
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Unavailable,
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_020,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };

        let (comp_io, mcu_io) = tokio::io::duplex(16_384);
        let (comp_rd, comp_wr) = tokio::io::split(comp_io);
        let (mut mcu_rd, mut mcu_wr) = tokio::io::split(mcu_io);
        let cfg = TrunkConfig {
            ping_interval_us: 25_000,
            command_interval_us: 20_000,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg).unwrap();
        let adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Quadcopter,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        let mut vehicles = vec![EdgeVehicle::new_direct_bench(
            adapter,
            handle.command_handle(),
        )];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut rx_buf = [0u8; 512];

        // 1. Bring up Boot 1 (nonce 1) at t = 1_000 us.
        tokio::time::advance(Duration::from_micros(1_000)).await;
        let h1 = encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(1)), &mut wire_buf)
            .unwrap()
            .to_vec();
        let t1 = encode_mcu_frame(&McuFrame::Telemetry(rover_telem(1_000_000)), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_wr.write_all(&h1).await.unwrap();
        mcu_wr.write_all(&t1).await.unwrap();
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        let obs1 = handle.observe_state();
        assert_eq!(obs1.boot_loaded_confirmed_us, Some(1_000));
        let _ = vehicles[0].tick();

        // 2. Capture a pre-reboot datagram at t = 1_500.0 us, then advance ONLY 500 ns
        //    (1_500.5 us -> still truncates to 1_500 us!) and confirm Boot 2 (Hello 2 + Loaded).
        tokio::time::advance(Duration::from_micros(500)).await;
        let tie_rx_at = Instant::now();
        assert_eq!(handle.companion_us_at(tie_rx_at), Some(1_500));

        tokio::time::advance(Duration::from_nanos(500)).await;
        let mut ep2 = McuTrunkEndpoint::<8>::with_session_nonce(2);
        let mut mux2 = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
        let h2 = encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(2)), &mut wire_buf)
            .unwrap()
            .to_vec();
        let t2 = encode_mcu_frame(&McuFrame::Telemetry(rover_telem(500_000)), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_wr.write_all(&h2).await.unwrap();
        mcu_wr.write_all(&t2).await.unwrap();
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        let obs2 = handle.observe_state();
        assert!(obs2.boot_session_epoch > obs1.boot_session_epoch);
        assert_eq!(
            obs2.boot_loaded_confirmed_us,
            Some(1_500),
            "500 ns later truncates to the exact same 1_500 us microsecond"
        );

        // Lock ClockSync on Boot 2 so any mistakenly staged command would emit on the wire.
        tokio::time::advance(Duration::from_millis(25)).await;
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        let mut raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut boot2_raw_cmds = 0u64;
        let boot2_base_us = 500_000u64;
        while let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(1), mcu_rd.read(&mut rx_buf)).await
        {
            if n == 0 {
                break;
            }
            let mcu_us = boot2_base_us + handle.now_companion_us();
            for &b in &rx_buf[..n] {
                if let Some(Ok(CompanionFrame::Command(_))) = raw_dec.push_byte(b) {
                    boot2_raw_cmds += 1;
                }
            }
            let _ = ep2.ingest_rx_bytes(mcu_us, &rx_buf[..n]);
            while let Ok(Some(pong)) = ep2.encode_next_pong(mcu_us, &mut wire_buf) {
                mcu_wr.write_all(pong).await.unwrap();
            }
        }
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        assert!(handle.observe_state().health.clock_locked);

        // 3. Dispatch every command variant (DO_SET_MODE, NAV_LOITER_UNLIM, LOCAL_NED #84, and
        //    multi-frame combined) stamped with the 500 ns earlier `tie_rx_at` (1_500 us == 1_500 us):
        //    every #76 must return DENIED, #84 must drop, zero commands emitted, mux stays failsafe.
        for datagram in [&do_set_mode, &nav_loiter, &local_ned, &multiframe] {
            let (decoded, replies) = dispatch_datagram(&mut vehicles, datagram, tie_rx_at);
            assert!(decoded);
            for reply in &replies {
                match &reply.message {
                    MavlinkMessage::CommandAck(ack) => assert_eq!(
                        ack.result, MAV_RESULT_DENIED,
                        "same-microsecond tie must fail closed with DENIED"
                    ),
                    other => panic!("expected COMMAND_ACK(DENIED), got {other:?}"),
                }
            }
            assert_eq!(
                vehicles[0]
                    .adapter
                    .current_companion_mode(handle.now_companion_us()),
                None
            );
            assert_eq!(vehicles[0].last_teleop_rx_us(), None);
        }
        let _ = vehicles[0].tick();
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        let mcu_us_after_tie = boot2_base_us + handle.now_companion_us();
        while let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(1), mcu_rd.read(&mut rx_buf)).await
        {
            if n == 0 {
                break;
            }
            for &b in &rx_buf[..n] {
                if let Some(Ok(CompanionFrame::Command(_))) = raw_dec.push_byte(b) {
                    boot2_raw_cmds += 1;
                }
            }
            let rx = ep2.ingest_rx_bytes(mcu_us_after_tie, &rx_buf[..n]);
            assert!(rx.latest_command.is_none());
        }
        assert_eq!(boot2_raw_cmds, 0);
        assert_eq!(handle.observe_state().health.tx_commands_sent, 0);
        assert_eq!(
            mux2.step(mcu_us_after_tie).authority(),
            ControlAuthority::McuFailsafe
        );

        // 4. Positive control: a later post-confirmation command (`rx > confirmed_us`) on Boot 2
        //    is accepted, transmitted with Boot 2's nonce and seq == 1, and drives CommandMux.
        let post_rx_at = Instant::now();
        assert!(handle.companion_us_at(post_rx_at).unwrap() > 1_500);
        let (_, mode_replies) = dispatch_datagram(&mut vehicles, &do_set_mode, post_rx_at);
        assert_eq!(mode_replies.len(), 1);
        match &mode_replies[0].message {
            MavlinkMessage::CommandAck(ack) => assert_eq!(ack.result, MAV_RESULT_ACCEPTED),
            other => panic!("expected ACCEPTED for post-confirm DO_SET_MODE, got {other:?}"),
        }
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        let mcu_us_post = boot2_base_us + handle.now_companion_us();
        let mut delivered = None;
        while let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(1), mcu_rd.read(&mut rx_buf)).await
        {
            if n == 0 {
                break;
            }
            let rx = ep2.ingest_rx_bytes(mcu_us_post, &rx_buf[..n]);
            if rx.latest_command.is_some() {
                delivered = rx.latest_command;
            }
        }
        let (rx_us, cmd) = delivered.expect("post-confirm Boot 2 Hold must be delivered");
        assert_eq!(cmd.mcu_session_nonce, 2);
        assert_eq!(cmd.seq, 1);
        assert_eq!(cmd.mode, CompanionMode::HoldPosition);
        mux2.update_companion_command(rx_us, cmd);
        assert_eq!(
            mux2.step(mcu_us_post).authority(),
            ControlAuthority::CompanionAutonomous
        );

        let (_, loiter_replies) = dispatch_datagram(&mut vehicles, &nav_loiter, post_rx_at);
        assert_eq!(loiter_replies.len(), 1);
        match &loiter_replies[0].message {
            MavlinkMessage::CommandAck(ack) => assert_eq!(ack.result, MAV_RESULT_ACCEPTED),
            other => panic!("expected ACCEPTED for post-confirm NAV_LOITER_UNLIM, got {other:?}"),
        }
        let (_, sp_replies) = dispatch_datagram(&mut vehicles, &local_ned, post_rx_at);
        assert!(sp_replies.is_empty());
        assert!(matches!(
            vehicles[0]
                .adapter
                .current_companion_mode(handle.now_companion_us()),
            Some(CompanionMode::TeleopVelocity { vx_m_s, .. }) if (vx_m_s - 1.25).abs() < 1e-6
        ));

        let _ = handle.shutdown().await;
    }

    // spec: mavlink-edge / Single-shot mission execution commands, 0xB1 reporting, and fail-closed authority takeover
    // spec: sitl-runner / Multi-domain 2D waypoint mission execution over `bbnav sitl` UDP
    #[tokio::test(start_paused = true)]
    async fn sitl_tick_preserves_intervening_stop_events_and_samples_clock_after_drain() {
        use crate::mavlink::{
            CommandLongMsg, MAV_CMD_DO_PAUSE_CONTINUE, MAV_CMD_MISSION_START, MAV_CMD_NAV_WAYPOINT,
            MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, MAV_MISSION_TYPE_MISSION, MAV_RESULT_ACCEPTED,
            MISSION_STATE_NOT_STARTED, MISSION_STATE_PAUSED, MissionCountMsg, MissionCurrentMsg,
            MissionItemIntMsg,
        };
        use crate::mission::MissionRunnerState;
        use crate::sitl::{FaultState, SimObservation, Transition};
        use crate::trunk::spawn_companion_trunk_io;
        use bbsim::{VehicleState, Wgs84Origin};
        use bbwire::{
            CompanionFrame, CompanionFrameDecoder, HelloFrame, ImuTelemetry, MAX_COBS_BODY_LEN,
            MAX_WIRE_FRAME_LEN, McuFrame, ParamLoadStatus, PongFrame, encode_mcu_frame,
        };
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let (comp_io, mut mcu_io) = tokio::io::duplex(8192);
        let (comp_rd, comp_wr) = tokio::io::split(comp_io);
        let cfg = TrunkConfig {
            tap_capacity: Some(64),
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg).unwrap();
        let (faults_tx, _faults_rx) = mpsc::unbounded_channel();
        let obs = SimObservation {
            mcu_us: 0,
            authority: ControlAuthority::CompanionAutonomous,
            authority_since: Transition::default(),
            reported_authority: ControlAuthority::CompanionAutonomous,
            reported_authority_since: Transition::default(),
            armed: true,
            has_launched: true,
            zero_motion: true,
            zero_motion_since: Transition::default(),
            zero_motion_command_source_mcu_us: None,
            state: VehicleState::at_origin_rest(),
            pose: Wgs84Origin::default().project_ned([0.0; 3], 0.0),
            last_command_rx_mcu_us: None,
            last_command_source_mcu_us: None,
            last_command_producer_mcu_us: None,
            faults: FaultState::default(),
        };
        let (_truth_tx, truth_rx) = watch::channel(obs);
        let adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();

        let telem = |armed: bool, authority: ControlAuthority| McuTelemetry {
            uptime_us: 1_000_000,
            domain: Some(VehicleDomain::Rover),
            param_status: ParamLoadStatus::Loaded,
            active_authority: authority,
            armed,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Unavailable,
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_000,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };
        // Bring the SITL trunk genuinely Healthy (Hello + Ping/Pong clock lock + Telemetry) over
        // the duplex so `EdgeVehicle::tick()` runs with `companion_trunk_healthy == true` (making
        // every intervening-stop pause/idle check a true positive and verifying healthy ticks stay
        // Running).
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let h1 = encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(1)), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_io.write_all(&h1).await.unwrap();
        let mut decoder: CompanionFrameDecoder<MAX_COBS_BODY_LEN> = CompanionFrameDecoder::new();
        let mut rx_buf = [0u8; 512];
        for _ in 0..32 {
            let mut pongs = Vec::new();
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(25), mcu_io.read(&mut rx_buf)).await
            {
                for &b in &rx_buf[..n] {
                    if let Some(Ok(CompanionFrame::Ping(ping))) = decoder.push_byte(b) {
                        let mcu_t = 1_000_000 + ping.t1_companion_tx_us;
                        let pong = encode_mcu_frame(
                            &McuFrame::Pong(PongFrame {
                                ping_seq: ping.ping_seq,
                                t1_companion_tx_us: ping.t1_companion_tx_us,
                                t2_mcu_rx_us: mcu_t,
                                t3_mcu_tx_us: mcu_t,
                            }),
                            &mut wire_buf,
                        )
                        .unwrap()
                        .to_vec();
                        pongs.push(pong);
                    }
                }
            }
            for pong in pongs {
                mcu_io.write_all(&pong).await.unwrap();
            }
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            if handle.latest_health().clock_locked {
                break;
            }
            tokio::time::advance(Duration::from_millis(10)).await;
        }
        let mut locked_telem = telem(true, ControlAuthority::CompanionAutonomous);
        locked_telem.uptime_us = 1_000_000 + handle.now_companion_us() + 100;
        let t1 = encode_mcu_frame(&McuFrame::Telemetry(locked_telem), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_io.write_all(&t1).await.unwrap();
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        assert_eq!(handle.latest_health().state, LinkHealthState::Healthy);

        let mut vehicle = EdgeVehicle::new_sitl(adapter, handle, faults_tx, truth_rx);
        let (tap_tx, tap_rx) = broadcast::channel(32);
        vehicle.replace_sitl_tap(tap_rx);
        let push_telem = |rx_us: u64, armed: bool, authority: ControlAuthority| {
            tap_tx
                .send(TrunkTapEvent::Telemetry {
                    rx_companion_us: rx_us,
                    clock_offset_us: None,
                    telemetry: telem(armed, authority),
                })
                .unwrap();
        };

        // Mark trunk healthy so sitl_edge_state_input reports companion_trunk_healthy == true.
        // Wait: TrunkHealthSnapshot on a duplex with no peer starts Unhealthy; seed adapter via
        // direct upload & test both intervening stop events and controlled-clock ordering!
        let sock_a: SocketAddr = "127.0.0.1:41001".parse().unwrap();
        let pose20 = Wgs84Origin::default().project_ned_f64([20.0, 0.0, 0.0], 0.0);
        let wp_msg = MavlinkMessage::MissionItemInt(MissionItemIntMsg {
            param1: 0.0,
            param2: 2.0,
            param3: 0.0,
            param4: f32::NAN,
            x: pose20.lat_deg_e7,
            y: pose20.lon_deg_e7,
            z: 0.0,
            seq: 0,
            command: MAV_CMD_NAV_WAYPOINT,
            target_system: 1,
            target_component: 1,
            frame: MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            current: 0,
            autocontinue: 1,
            mission_type: MAV_MISSION_TYPE_MISSION,
        });
        let make_frame = |msg: MavlinkMessage| {
            encode_frame(&MavlinkFrame {
                sequence: 0,
                system_id: 255,
                component_id: 190,
                message: msg,
            })
            .unwrap()
        };

        tokio::time::advance(Duration::from_millis(20)).await;
        let now_us = vehicle.cmd().now_companion_us();
        let seed_input = EdgeStateInput {
            link_tier: LinkTier::SitlLocal,
            telemetry: telem(true, ControlAuthority::CompanionAutonomous),
            telemetry_rx_us: now_us,
            attitude: AttitudeObservation::Valid {
                observed_us: now_us,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            },
            mainloop_load: MainloopLoad::UNAVAILABLE,
            ground_contact: GroundContact::OnGround {
                observed_us: now_us,
            },
            clock_sync_locked: true,
            crsf_link_healthy: true,
            companion_trunk_healthy: true,
            last_rtt_us: Some(500),
            local_position: Some(crate::mavlink::LocalPositionSample {
                pos_ned_m: [0.0, 0.0, 0.0],
                vel_ned_m_s: [0.0, 0.0, 0.0],
            }),
            global_position: None,
        };
        let _ = vehicle.adapter.poll_outbound(now_us, &seed_input);

        let mut vehicles = vec![vehicle];
        let _ = dispatch_datagram_from(
            &mut vehicles,
            &make_frame(MavlinkMessage::MissionCount(MissionCountMsg {
                count: 1,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
                opaque_id: 0,
            })),
            Instant::now(),
            sock_a,
        );
        let _ = dispatch_datagram_from(&mut vehicles, &make_frame(wp_msg), Instant::now(), sock_a);

        let start_bytes = make_frame(MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: 1,
            target_component: 1,
            command: MAV_CMD_MISSION_START,
            confirmation: 0,
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
        }));
        let resume_bytes = make_frame(MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: 1,
            target_component: 1,
            command: MAV_CMD_DO_PAUSE_CONTINUE,
            confirmation: 0,
            param1: 1.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
        }));

        // Finding 1: intervening P1 override, P4 failsafe, disarm, and (P1 + disarm) each followed
        // by healthy armed CompanionAutonomous telemetry in ONE drain.
        for (idx, (intervening, expected_state, expected_wire_state)) in [
            (
                vec![(true, ControlAuthority::DirectCrsfOverride)],
                MissionRunnerState::Paused,
                MISSION_STATE_PAUSED,
            ),
            (
                vec![(true, ControlAuthority::McuFailsafe)],
                MissionRunnerState::Paused,
                MISSION_STATE_PAUSED,
            ),
            (
                vec![(false, ControlAuthority::CompanionAutonomous)],
                MissionRunnerState::Idle,
                MISSION_STATE_NOT_STARTED,
            ),
            (
                vec![
                    (true, ControlAuthority::DirectCrsfOverride),
                    (false, ControlAuthority::McuFailsafe),
                ],
                MissionRunnerState::Idle,
                MISSION_STATE_NOT_STARTED,
            ),
        ]
        .into_iter()
        .enumerate()
        {
            let now_us = vehicles[0].cmd().now_companion_us();
            let mut s = seed_input;
            s.telemetry_rx_us = now_us;
            let _ = vehicles[0].adapter.poll_outbound(now_us, &s);
            let cmd = if idx == 0
                || vehicles[0].adapter.mission_runner_state() == MissionRunnerState::Idle
            {
                &start_bytes
            } else {
                &resume_bytes
            };
            let (_, r) = dispatch_datagram_from(&mut vehicles, cmd, Instant::now(), sock_a);
            assert!(matches!(
                r[0].frame.message,
                MavlinkMessage::CommandAck(a) if a.result == MAV_RESULT_ACCEPTED
            ));
            assert_eq!(
                vehicles[0].adapter.mission_runner_state(),
                MissionRunnerState::Running
            );

            for (armed, auth) in intervening {
                push_telem(now_us, armed, auth);
            }
            // Trailing healthy armed sample overwrites `latest_telemetry` in the same drain!
            push_telem(now_us, true, ControlAuthority::CompanionAutonomous);

            let tick_frames = vehicles[0].tick();
            assert_eq!(
                vehicles[0].adapter.mission_runner_state(),
                expected_state,
                "case {idx} must preserve intervening stop event"
            );
            assert_eq!(
                vehicles[0].adapter.current_companion_mode(now_us),
                Some(CompanionMode::HoldPosition)
            );
            assert!(tick_frames.iter().any(|rf| matches!(
                rf.frame.message,
                MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                    mission_state,
                    ..
                }) if mission_state == expected_wire_state
            )));
        }

        // Finding 1b: tap overflow (`TryRecvError::Lagged`) fails closed to Paused + HoldPosition.
        let t_lag = vehicles[0].cmd().now_companion_us();
        let mut s_lag = seed_input;
        s_lag.telemetry_rx_us = t_lag;
        let _ = vehicles[0].adapter.poll_outbound(t_lag, &s_lag);
        let _ = dispatch_datagram_from(&mut vehicles, &start_bytes, Instant::now(), sock_a);
        assert_eq!(
            vehicles[0].adapter.mission_runner_state(),
            MissionRunnerState::Running
        );
        for _ in 0..40 {
            push_telem(t_lag, true, ControlAuthority::CompanionAutonomous);
        }
        let lag_frames = vehicles[0].tick();
        assert_eq!(
            vehicles[0].adapter.mission_runner_state(),
            MissionRunnerState::Paused
        );
        assert_eq!(
            vehicles[0].adapter.current_companion_mode(t_lag),
            Some(CompanionMode::HoldPosition)
        );
        assert!(lag_frames.iter().any(|rf| matches!(
            rf.frame.message,
            MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                mission_state: MISSION_STATE_PAUSED,
                ..
            })
        )));

        // Finding 3: controlled-clock check — sample stamped at exact `now` (after drain) keeps
        // a healthy run active through `EdgeVehicle::tick()`, while genuinely future-dated
        // (`now + 10_000`) or stale (`> 200_000`) pose still pauses to HoldPosition.
        let t_ok = vehicles[0].cmd().now_companion_us();
        let mut s = seed_input;
        s.telemetry_rx_us = t_ok;
        let _ = vehicles[0].adapter.poll_outbound(t_ok, &s);
        let _ = dispatch_datagram_from(&mut vehicles, &resume_bytes, Instant::now(), sock_a);
        assert_eq!(
            vehicles[0].adapter.mission_runner_state(),
            MissionRunnerState::Running
        );
        // Same-microsecond sample (`telemetry_rx_us == now_us`) drained inside `EdgeVehicle::tick()`
        // stays Running (observe-then-now clock ordering)!
        tokio::time::advance(Duration::from_millis(20)).await;
        let t_tick = vehicles[0].cmd().now_companion_us();
        push_telem(t_tick, true, ControlAuthority::CompanionAutonomous);
        let _ = vehicles[0].tick();
        assert_eq!(
            vehicles[0].adapter.mission_runner_state(),
            MissionRunnerState::Running
        );
        // Genuinely future-dated sample (`telemetry_rx_us == now_us + 10_000`) pauses!
        let mut s_future = s;
        s_future.telemetry_rx_us = t_tick + 10_000;
        let _ = vehicles[0].adapter.poll_outbound(t_tick, &s_future);
        assert_eq!(
            vehicles[0].adapter.mission_runner_state(),
            MissionRunnerState::Paused
        );
        assert_eq!(
            vehicles[0].adapter.current_companion_mode(t_tick),
            Some(CompanionMode::HoldPosition)
        );
        // Resume, then stale sample (`> 200_000 us` old) pauses!
        let mut s_now = s;
        s_now.telemetry_rx_us = t_tick;
        let _ = vehicles[0].adapter.poll_outbound(t_tick, &s_now);
        let _ = dispatch_datagram_from(&mut vehicles, &resume_bytes, Instant::now(), sock_a);
        assert_eq!(
            vehicles[0].adapter.mission_runner_state(),
            MissionRunnerState::Running
        );
        let _ = vehicles[0].adapter.poll_outbound(t_tick + 200_001, &s_now);
        assert_eq!(
            vehicles[0].adapter.mission_runner_state(),
            MissionRunnerState::Paused
        );

        vehicles.remove(0).shutdown().await;
    }

    // spec: mavlink-edge / Bounded sans-I/O 0xB1 mission transfer, candidate staging, and progress telemetry
    // spec: sitl-runner / Multi-domain 2D waypoint mission execution over `bbnav sitl` UDP
    #[tokio::test(start_paused = true)]
    async fn two_socket_upload_routing_preserves_owner_across_heartbeats_start_cancel_replace_and_clear()
     {
        use crate::mavlink::{
            CommandLongMsg, HeartbeatMsg, MAV_CMD_MISSION_START, MAV_CMD_NAV_WAYPOINT,
            MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, MAV_MISSION_ACCEPTED, MAV_MISSION_TYPE_MISSION,
            MAV_RESULT_ACCEPTED, MAV_TYPE_GCS, MissionAckMsg, MissionClearAllMsg, MissionCountMsg,
            MissionItemIntMsg, MissionRequestIntMsg,
        };
        use crate::sitl::{FaultState, SimObservation, Transition};
        use crate::trunk::spawn_companion_trunk_io;
        use bbsim::{VehicleState, Wgs84Origin};
        use bbwire::{ImuTelemetry, ParamLoadStatus};

        let (comp_io, _mcu_io) = tokio::io::duplex(4096);
        let (comp_rd, comp_wr) = tokio::io::split(comp_io);
        let cfg = TrunkConfig {
            tap_capacity: Some(32),
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg).unwrap();
        let (faults_tx, _faults_rx) = mpsc::unbounded_channel();
        let obs = SimObservation {
            mcu_us: 0,
            authority: ControlAuthority::CompanionAutonomous,
            authority_since: Transition::default(),
            reported_authority: ControlAuthority::CompanionAutonomous,
            reported_authority_since: Transition::default(),
            armed: true,
            has_launched: true,
            zero_motion: true,
            zero_motion_since: Transition::default(),
            zero_motion_command_source_mcu_us: None,
            state: VehicleState::at_origin_rest(),
            pose: Wgs84Origin::default().project_ned([0.0; 3], 0.0),
            last_command_rx_mcu_us: None,
            last_command_source_mcu_us: None,
            last_command_producer_mcu_us: None,
            faults: FaultState::default(),
        };
        let (_truth_tx, truth_rx) = watch::channel(obs);
        let adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
        let mut vehicle = EdgeVehicle::new_sitl(adapter, handle, faults_tx, truth_rx);
        let (tap_tx, tap_rx) = broadcast::channel(32);
        vehicle.replace_sitl_tap(tap_rx);

        let sock_a: SocketAddr = "127.0.0.1:41010".parse().unwrap();
        let sock_b: SocketAddr = "127.0.0.1:41020".parse().unwrap();
        let mk = |sysid: u8, compid: u8, msg: MavlinkMessage| {
            encode_frame(&MavlinkFrame {
                sequence: 0,
                system_id: sysid,
                component_id: compid,
                message: msg,
            })
            .unwrap()
        };
        let push_telem = |rx_us: u64| {
            tap_tx
                .send(TrunkTapEvent::Telemetry {
                    rx_companion_us: rx_us,
                    clock_offset_us: None,
                    telemetry: McuTelemetry {
                        uptime_us: rx_us,
                        domain: Some(VehicleDomain::Rover),
                        param_status: ParamLoadStatus::Loaded,
                        active_authority: ControlAuthority::CompanionAutonomous,
                        armed: true,
                        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                        imu: ImuTelemetry::Unavailable,
                        imu_fault_count: 0,
                        loop_dt_us: 1_000,
                        max_loop_dt_us: 1_000,
                        failsafe_count: 0,
                        crc_error_count: 0,
                        schema_mismatch_count: 0,
                    },
                })
                .unwrap();
        };

        let mut vehicles = vec![vehicle];

        // 1. Socket A (255, 190) starts COUNT(1); Socket B (254, 190) sends HEARTBEAT;
        //    tick retries at +500 ms/+1000 ms and timeout at +1500 ms ALL route to Some(sock_a)
        //    while ordinary telemetry stays dest: None!
        let count_a = mk(
            255,
            190,
            MavlinkMessage::MissionCount(MissionCountMsg {
                count: 1,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
                opaque_id: 0,
            }),
        );
        let (_, r0) = dispatch_datagram_from(&mut vehicles, &count_a, Instant::now(), sock_a);
        assert_eq!(r0.len(), 1);
        assert_eq!(r0[0].dest, Some(sock_a));
        assert!(matches!(
            r0[0].frame.message,
            MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
                seq: 0,
                target_system: 255,
                target_component: 190,
                ..
            })
        ));
        let hb_b = mk(
            254,
            190,
            MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0,
                mav_type: MAV_TYPE_GCS,
                autopilot: 8,
                base_mode: 0,
                system_status: 4,
                mavlink_version: 3,
            }),
        );
        let _ = dispatch_datagram_from(&mut vehicles, &hb_b, Instant::now(), sock_b);

        tokio::time::advance(Duration::from_millis(500)).await;
        push_telem(vehicles[0].cmd().now_companion_us());
        let t1 = vehicles[0].tick();
        assert!(t1.iter().any(|rf| rf.dest == Some(sock_a)
            && matches!(
                rf.frame.message,
                MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
                    seq: 0,
                    target_system: 255,
                    target_component: 190,
                    ..
                })
            )));
        assert!(t1.iter().any(
            |rf| rf.dest.is_none() && matches!(rf.frame.message, MavlinkMessage::Heartbeat(_))
        ));

        tokio::time::advance(Duration::from_millis(1000)).await;
        push_telem(vehicles[0].cmd().now_companion_us());
        let t2 = vehicles[0].tick();
        assert!(t2.iter().any(|rf| rf.dest == Some(sock_a)
            && matches!(
                rf.frame.message,
                MavlinkMessage::MissionAck(MissionAckMsg {
                    target_system: 255,
                    target_component: 190,
                    ack_type: MAV_MISSION_OPERATION_CANCELLED,
                    ..
                })
            )));

        // 2. Inbound expiry routing: A starts COUNT(1), 1500 ms elapse, B sends COUNT(2) ->
        //    A's OPERATION_CANCELLED routes to Some(sock_a), B's REQUEST_INT(0) routes to Some(sock_b)!
        let _ = dispatch_datagram_from(&mut vehicles, &count_a, Instant::now(), sock_a);
        tokio::time::advance(Duration::from_millis(1500)).await;
        let count_b = mk(
            254,
            190,
            MavlinkMessage::MissionCount(MissionCountMsg {
                count: 2,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
                opaque_id: 0,
            }),
        );
        let (_, r_rep) = dispatch_datagram_from(&mut vehicles, &count_b, Instant::now(), sock_b);
        assert!(r_rep.iter().any(|rf| rf.dest == Some(sock_a)
            && matches!(
                rf.frame.message,
                MavlinkMessage::MissionAck(MissionAckMsg {
                    target_system: 255,
                    target_component: 190,
                    ack_type: MAV_MISSION_OPERATION_CANCELLED,
                    ..
                })
            )));
        assert!(r_rep.iter().any(|rf| rf.dest == Some(sock_b)
            && matches!(
                rf.frame.message,
                MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
                    seq: 0,
                    target_system: 254,
                    target_component: 190,
                    ..
                })
            )));

        // 3. Replacement retry routes to sock_b, then CLEAR_ALL from B clears active owner.
        tokio::time::advance(Duration::from_millis(500)).await;
        push_telem(vehicles[0].cmd().now_companion_us());
        let t_b = vehicles[0].tick();
        assert!(t_b.iter().any(|rf| rf.dest == Some(sock_b)
            && matches!(
                rf.frame.message,
                MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
                    seq: 0,
                    target_system: 254,
                    target_component: 190,
                    ..
                })
            )));
        let clear_b = mk(
            254,
            190,
            MavlinkMessage::MissionClearAll(MissionClearAllMsg {
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
            }),
        );
        let (_, r_clr) = dispatch_datagram_from(&mut vehicles, &clear_b, Instant::now(), sock_b);
        assert!(r_clr.iter().any(|rf| rf.dest == Some(sock_b)
            && matches!(
                rf.frame.message,
                MavlinkMessage::MissionAck(MissionAckMsg {
                    ack_type: MAV_MISSION_ACCEPTED,
                    ..
                })
            )));
        assert!(vehicles[0].active_upload_owner.is_none());

        // 4. Commit a 1-item mission via B, then A starts staging COUNT(1), then B sends
        //    MISSION_START -> B gets COMMAND_ACK(ACCEPTED), A gets OPERATION_CANCELLED!
        let pose10 = Wgs84Origin::default().project_ned_f64([10.0, 0.0, 0.0], 0.0);
        let count_b1 = mk(
            254,
            190,
            MavlinkMessage::MissionCount(MissionCountMsg {
                count: 1,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
                opaque_id: 0,
            }),
        );
        let item_b0 = mk(
            254,
            190,
            MavlinkMessage::MissionItemInt(MissionItemIntMsg {
                param1: 0.0,
                param2: 2.0,
                param3: 0.0,
                param4: f32::NAN,
                x: pose10.lat_deg_e7,
                y: pose10.lon_deg_e7,
                z: 0.0,
                seq: 0,
                command: MAV_CMD_NAV_WAYPOINT,
                target_system: 1,
                target_component: 1,
                frame: MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                current: 0,
                autocontinue: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
            }),
        );
        let _ = dispatch_datagram_from(&mut vehicles, &count_b1, Instant::now(), sock_b);
        let _ = dispatch_datagram_from(&mut vehicles, &item_b0, Instant::now(), sock_b);
        let now_us = vehicles[0].cmd().now_companion_us();
        let _ = vehicles[0].adapter.poll_outbound(
            now_us,
            &EdgeStateInput {
                link_tier: LinkTier::SitlLocal,
                telemetry: McuTelemetry {
                    uptime_us: now_us,
                    domain: Some(VehicleDomain::Rover),
                    param_status: ParamLoadStatus::Loaded,
                    active_authority: ControlAuthority::CompanionAutonomous,
                    armed: true,
                    quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                    imu: ImuTelemetry::Unavailable,
                    imu_fault_count: 0,
                    loop_dt_us: 1_000,
                    max_loop_dt_us: 1_000,
                    failsafe_count: 0,
                    crc_error_count: 0,
                    schema_mismatch_count: 0,
                },
                telemetry_rx_us: now_us,
                attitude: AttitudeObservation::Valid {
                    observed_us: now_us,
                    quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                },
                mainloop_load: MainloopLoad::UNAVAILABLE,
                ground_contact: GroundContact::OnGround {
                    observed_us: now_us,
                },
                clock_sync_locked: true,
                crsf_link_healthy: true,
                companion_trunk_healthy: true,
                last_rtt_us: Some(500),
                local_position: Some(crate::mavlink::LocalPositionSample {
                    pos_ned_m: [0.0, 0.0, 0.0],
                    vel_ned_m_s: [0.0, 0.0, 0.0],
                }),
                global_position: None,
            },
        );
        let _ = dispatch_datagram_from(&mut vehicles, &count_a, Instant::now(), sock_a);
        let start_b = mk(
            254,
            190,
            MavlinkMessage::CommandLong(CommandLongMsg {
                target_system: 1,
                target_component: 1,
                command: MAV_CMD_MISSION_START,
                confirmation: 0,
                param1: 0.0,
                param2: 0.0,
                param3: 0.0,
                param4: 0.0,
                param5: 0.0,
                param6: 0.0,
                param7: 0.0,
            }),
        );
        let (_, r_start) = dispatch_datagram_from(&mut vehicles, &start_b, Instant::now(), sock_b);
        assert!(r_start.iter().any(|rf| rf.dest == Some(sock_b)
            && matches!(
                rf.frame.message,
                MavlinkMessage::CommandAck(a)
                    if a.command == MAV_CMD_MISSION_START
                        && a.result == MAV_RESULT_ACCEPTED
                        && a.target_system == 254
                        && a.target_component == 190
            )));
        assert!(r_start.iter().any(|rf| rf.dest == Some(sock_a)
            && matches!(
                rf.frame.message,
                MavlinkMessage::MissionAck(MissionAckMsg {
                    target_system: 255,
                    target_component: 190,
                    ack_type: MAV_MISSION_OPERATION_CANCELLED,
                    ..
                })
            )));

        vehicles.remove(0).shutdown().await;
    }
}
