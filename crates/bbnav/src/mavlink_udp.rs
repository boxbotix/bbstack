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
    AttitudeObservation, EdgeIngress, EdgeStateInput, GroundContact, LinkTier,
    MAV_COMP_ID_AUTOPILOT1, MainloopLoad, MavlinkEdgeAdapter, MavlinkFrame, MavlinkMessage,
    MavlinkStreamParser, MavlinkUdpBind, SitlFaultDirective, bind_mavlink_udp, encode_frame,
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

/// One vehicle as the shared UDP edge loop sees it.
pub(crate) struct EdgeVehicle {
    pub(crate) adapter: MavlinkEdgeAdapter,
    cmd: TrunkCommandHandle,
    last_teleop_rx_us: Option<u64>,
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

    /// Processes one decoded inbound frame stamped with datagram arrival `rx_at` / `rx_us`.
    fn handle_inbound(
        &mut self,
        rx_at: Instant,
        rx_us: u64,
        frame: &MavlinkFrame,
    ) -> Vec<MavlinkFrame> {
        match self.source {
            EdgeVehicleSource::DirectBench { .. } => {
                let (obs, boot_confirmed) = self.sync_direct_bench();
                if !boot_confirmed {
                    // On `LoopbackTrusted` before current-boot `Loaded` confirmation, allow GCS
                    // `HEARTBEAT` liveness without staging commands; deny addressed `#76` and
                    // drop `#84`. On `UntrustedNetworkTelemetryOnly`, `deny_if_addressed` matches
                    // `handle_inbound_frame` identically.
                    if self.adapter.ingress() == EdgeIngress::LoopbackTrusted
                        && matches!(frame.message, MavlinkMessage::Heartbeat(_))
                    {
                        return self
                            .adapter
                            .handle_inbound_frame(rx_us, frame)
                            .outbound_frames;
                    }
                    return self.adapter.deny_if_addressed(frame).outbound_frames;
                }
                let out = self.adapter.handle_inbound_frame(rx_us, frame);
                if let Some(cmd) = out.command {
                    if matches!(cmd.mode, CompanionMode::TeleopVelocity { .. }) {
                        self.last_teleop_rx_us = Some(rx_us);
                    }
                    let now = self.cmd.now_companion_us();
                    self.stage_mode(now, Some(obs.boot_session_epoch));
                }
                out.outbound_frames
            }
            EdgeVehicleSource::Sitl(ref sitl) => {
                let out = self.adapter.handle_inbound_frame(rx_us, frame);
                if let Some(directive) = out.sitl_fault {
                    let _ = sitl.faults_tx.send((rx_at, directive));
                }
                if let Some(cmd) = out.command {
                    if matches!(cmd.mode, CompanionMode::TeleopVelocity { .. }) {
                        self.last_teleop_rx_us = Some(rx_us);
                    }
                    let now = self.cmd.now_companion_us();
                    self.stage_mode(now, None);
                }
                out.outbound_frames
            }
        }
    }

    /// Runs one periodic `20 ms` edge tick: restages active mode and polls outbound telemetry.
    fn tick(&mut self) -> Vec<MavlinkFrame> {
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
                self.adapter.poll_outbound(now, &input)
            }
            EdgeVehicleSource::Sitl(_) => {
                let now = self.cmd.now_companion_us();
                self.stage_mode(now, None);
                let input = match &mut self.source {
                    EdgeVehicleSource::Sitl(sitl) => {
                        drain_telemetry_tap(&mut sitl.tap, &mut sitl.latest_telemetry);
                        sitl.latest_telemetry.map(|(telemetry, rx_us)| {
                            sitl_edge_state_input(
                                telemetry,
                                rx_us,
                                &sitl.trunk.latest_health(),
                                &sitl.truth.borrow(),
                                now,
                            )
                        })
                    }
                    EdgeVehicleSource::DirectBench { .. } => None,
                };
                input.map_or_else(Vec::new, |input| self.adapter.poll_outbound(now, &input))
            }
        }
    }

    async fn shutdown(self) {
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

/// Offers every frame of one datagram to every vehicle, stamping inbound frames and teleop source
/// time with the datagram's arrival `rx_at`, never with dispatch time. Returns whether any frame
/// decoded and the replies to send back to the sender.
pub(crate) fn dispatch_datagram(
    vehicles: &mut [EdgeVehicle],
    datagram: &[u8],
    rx_at: Instant,
) -> (bool, Vec<MavlinkFrame>) {
    // UDP datagrams are self-contained: a fresh parser per datagram keeps a corrupt tail from
    // prefixing the next sender's frame.
    let frames = MavlinkStreamParser::new().push_bytes(datagram);
    let rx_us: Vec<u64> = vehicles
        .iter()
        .map(|v| v.cmd.companion_us_at(rx_at).unwrap_or(0))
        .collect();
    let mut decoded = false;
    let mut replies = Vec::new();
    for frame in frames.into_iter().flatten() {
        decoded = true;
        for (v, &rx_us) in vehicles.iter_mut().zip(&rx_us) {
            replies.extend(v.handle_inbound(rx_at, rx_us, &frame));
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

/// Shared async MAVLink v2 UDP edge loop used by both `bbnav sitl` and `bbnav trunk`.
///
/// Outbound telemetry starts at `initial_peer` (`--mavlink-peer`). On
/// [`EdgeIngress::UntrustedNetworkTelemetryOnly`], an explicit `initial_peer` stays pinned so
/// unauthenticated LAN frames cannot redirect telemetry away from the configured ground station
/// (immediate replies still return to each sender); on [`EdgeIngress::LoopbackTrusted`] or when
/// `initial_peer` is `None`, any decoded inbound frame updates the telemetry destination to `src`.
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
                let (decoded, replies) = dispatch_datagram(&mut vehicles, &buf[..n], rx_at);
                if decoded && !pin_peer {
                    last_peer = Some(src);
                }
                send_frames(&socket, src, &replies).await;
            }
            _ = tick.tick() => {
                for v in &mut vehicles {
                    let frames = v.tick();
                    if let Some(peer) = last_peer {
                        send_frames(&socket, peer, &frames).await;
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
}
