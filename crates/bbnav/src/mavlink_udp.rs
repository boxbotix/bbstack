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
        rx_us: Option<u64>,
        frame: &MavlinkFrame,
    ) -> Vec<MavlinkFrame> {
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
                        return self
                            .adapter
                            .handle_inbound_frame(rx_us.unwrap_or(0), frame)
                            .outbound_frames;
                    }
                    return self.adapter.deny_if_addressed(frame).outbound_frames;
                }
                let rx_us = rx_us.expect("eligible_at_rx requires Some(rx_us)");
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
                let rx_us = rx_us.unwrap_or(0);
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
                let frames =
                    input.map_or_else(Vec::new, |input| self.adapter.poll_outbound(now, &input));
                // Stage after polling so Pure Pursuit velocity updates, completion HoldPosition,
                // and authority/deadman pause-to-hold transitions reach the trunk on the same tick.
                self.stage_mode(now, None);
                frames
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
    let rx_us: Vec<Option<u64>> = vehicles
        .iter()
        .map(|v| v.cmd.companion_us_at(rx_at))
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
}
