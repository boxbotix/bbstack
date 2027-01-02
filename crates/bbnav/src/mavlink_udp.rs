// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Shared async MAVLink v2 UDP edge loop backing both `bbnav sitl` (`LinkTier::SitlLocal`) and
//! `bbnav trunk` (`LinkTier::DirectBench`, `#106`).
//!
//! One UDP socket owns one or more [`EdgeVehicle`] entries. Outbound telemetry goes to
//! `initial_peer` (`--mavlink-peer`) when supplied, or to the source address of the most recent
//! decoded inbound frame. On [`EdgeIngress::UntrustedNetworkTelemetryOnly`], an explicit
//! `initial_peer` stays pinned against redirection by unauthenticated LAN packets while immediate
//! `#77 COMMAND_ACK` replies still return to each sender.

#[cfg(test)]
use crate::mavlink::encode_frame;
use crate::mavlink::{
    AttitudeObservation, EdgeIngress, EdgeStateInput, GroundContact, InterveningStopEvents,
    LinkTier, MAV_COMP_ID_AUTOPILOT1, MAV_MISSION_OPERATION_CANCELLED, MainloopLoad,
    MavlinkEdgeAdapter, MavlinkFrame, MavlinkMessage, MavlinkStreamParser, MavlinkUdpBind,
    ReceivedFrame, SIGNING_CLOCK_UNSET, SitlFaultDirective, bind_mavlink_udp,
    signing_timestamp_from_unix_us,
};
use crate::sitl::{SimObservation, SitlStopCounters, sitl_edge_state_input};
use crate::trunk::{
    CompanionTrunkHandle, LinkHealthState, TrunkCommandHandle, TrunkConfig, TrunkHealthSnapshot,
    TrunkStateObservation, TrunkTapEvent,
};
use bbwire::{
    CompanionMode, ControlAuthority, McuTelemetry, ParamLoadStatus, ParamSnapshot, VehicleDomain,
};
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
    seen_stop_counters: SitlStopCounters,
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
/// telemetry peer `last_peer`) and its adapter-encoded wire bytes (signed on `NetworkSigned`).
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct RoutedFrame {
    pub(crate) dest: Option<SocketAddr>,
    pub(crate) frame: MavlinkFrame,
    pub(crate) wire: Vec<u8>,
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
        let seen_stop_counters = truth.borrow().stop_counters;
        Self {
            adapter,
            cmd,
            last_teleop_rx_us: None,
            active_upload_owner: None,
            source: EdgeVehicleSource::Sitl(Box::new(SitlVehicleSource {
                trunk,
                faults_tx,
                truth,
                seen_stop_counters,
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
        self.adapter.set_mcu_build_id(obs.health.peer_build_id);
        self.adapter
            .set_param_snapshot(current_boot_param_snapshot(&obs));
        (obs, loaded_domain.is_some())
    }

    /// Stages the adapter's current mode on the trunk; teleop carries its setpoint's receive time
    /// as source time so the MCU enforces the `300 ms` deadman too.
    fn stage_mode(&mut self, now_us: u64, boot_epoch: Option<u64>) {
        let Some(mode) = self.adapter.current_companion_mode(now_us) else {
            return;
        };
        let source_us = match mode {
            CompanionMode::TeleopVelocity { .. } => self
                .adapter
                .last_teleop_rx_us()
                .and(self.last_teleop_rx_us)
                .unwrap_or(now_us),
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
        adapter: &mut MavlinkEdgeAdapter,
        now_signing_ts: u64,
        prev_owner: Option<((u8, u8), SocketAddr)>,
        src: SocketAddr,
        frames: Vec<MavlinkFrame>,
    ) -> Vec<RoutedFrame> {
        frames
            .into_iter()
            .filter_map(|frame| {
                let wire = adapter.encode_outbound(&frame, now_signing_ts).ok()?;
                let dest = match (&frame.message, prev_owner) {
                    (MavlinkMessage::MissionAck(ack), Some((owner_peer, owner_sock)))
                        if ack.ack_type == MAV_MISSION_OPERATION_CANCELLED
                            && (ack.target_system, ack.target_component) == owner_peer =>
                    {
                        Some(owner_sock)
                    }
                    _ => Some(src),
                };
                Some(RoutedFrame { dest, frame, wire })
            })
            .collect()
    }

    fn route_tick_frames(
        adapter: &mut MavlinkEdgeAdapter,
        now_signing_ts: u64,
        prev_owner: Option<((u8, u8), SocketAddr)>,
        frames: Vec<MavlinkFrame>,
    ) -> Vec<RoutedFrame> {
        frames
            .into_iter()
            .filter_map(|frame| {
                let wire = adapter.encode_outbound(&frame, now_signing_ts).ok()?;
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
                Some(RoutedFrame { dest, frame, wire })
            })
            .collect()
    }

    /// Processes one decoded inbound frame (signed or unsigned) stamped with datagram arrival
    /// `rx_at` / `rx_us`, local signing time `now_signing_ts`, and sender socket `src`. Returns
    /// `(admitted, routed_replies)`.
    fn handle_inbound(
        &mut self,
        rx_at: Instant,
        rx_us: Option<u64>,
        now_signing_ts: u64,
        src: SocketAddr,
        rx: &ReceivedFrame,
    ) -> (bool, Vec<RoutedFrame>) {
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
                    if self.adapter.ingress() == EdgeIngress::NetworkSigned || rx.signed().is_some()
                    {
                        return (false, Vec::new());
                    }
                    // On `LoopbackTrusted` before current-boot `Loaded` confirmation (or for a
                    // delayed pre-confirmation datagram), allow GCS `HEARTBEAT` liveness without
                    // staging commands; deny addressed `#76` and drop `#84`. On
                    // `UntrustedNetworkTelemetryOnly`, `deny_if_addressed` matches
                    // `handle_inbound_frame` identically.
                    if self.adapter.ingress() == EdgeIngress::LoopbackTrusted
                        && matches!(rx.frame().message, MavlinkMessage::Heartbeat(_))
                    {
                        let (admitted, out) = self.adapter.handle_inbound_received_checked(
                            rx_us.unwrap_or(0),
                            now_signing_ts,
                            rx,
                        );
                        let routed = Self::route_inbound_replies(
                            &mut self.adapter,
                            now_signing_ts,
                            None,
                            src,
                            out.outbound_frames,
                        );
                        return (admitted, routed);
                    }
                    let frames = self.adapter.deny_if_addressed(rx.frame()).outbound_frames;
                    let routed = Self::route_inbound_replies(
                        &mut self.adapter,
                        now_signing_ts,
                        None,
                        src,
                        frames,
                    );
                    return (true, routed);
                }
                let rx_us = rx_us.expect("eligible_at_rx requires Some(rx_us)");
                let prev_owner = self.active_upload_owner;
                let (admitted, out) =
                    self.adapter
                        .handle_inbound_received_checked(rx_us, now_signing_ts, rx);
                self.update_upload_owner_after_inbound(src, rx.frame(), &out.outbound_frames);
                if let Some(cmd) = out.command {
                    if matches!(cmd.mode, CompanionMode::TeleopVelocity { .. }) {
                        self.last_teleop_rx_us = Some(rx_us);
                    }
                    let now = self.cmd.now_companion_us();
                    self.stage_mode(now, Some(obs.boot_session_epoch));
                }
                (
                    admitted,
                    Self::route_inbound_replies(
                        &mut self.adapter,
                        now_signing_ts,
                        prev_owner,
                        src,
                        out.outbound_frames,
                    ),
                )
            }
            EdgeVehicleSource::Sitl(_) => {
                // Drain tap telemetry AND 1 kHz SITL stop latches first so even a brief
                // sub-telemetry-period disarm / P1 / P4 pulse is applied before evaluating any
                // inbound commands or mission frames.
                let obs = self.cmd.observe_state();
                let (events, latest, truth) = match &mut self.source {
                    EdgeVehicleSource::Sitl(sitl) => {
                        let tap_events =
                            drain_telemetry_tap(&mut sitl.tap, &mut sitl.latest_telemetry);
                        let truth = *sitl.truth.borrow();
                        let events = merge_sitl_stop_events(
                            tap_events,
                            &truth,
                            &mut sitl.seen_stop_counters,
                        );
                        (events, sitl.latest_telemetry, truth)
                    }
                    EdgeVehicleSource::DirectBench { .. } => unreachable!(),
                };
                let health = obs.health;
                let param_snapshot = current_boot_param_snapshot(&obs);
                self.adapter.set_mcu_build_id(health.peer_build_id);
                self.adapter.set_param_snapshot(param_snapshot);
                let rx_us = rx_us.unwrap_or(0);
                let mode_before_stop = self.adapter.staged_mode();
                let stop_frames = self.adapter.apply_intervening_stop_events(rx_us, events);
                let stop_mode_changed = self.adapter.staged_mode() != mode_before_stop;
                if stop_mode_changed {
                    self.last_teleop_rx_us = None;
                }
                if !events.saw_override_or_failsafe
                    && !events.saw_disarm
                    && let Some((telemetry, telem_rx_us)) = latest
                {
                    if telemetry_supersedes_sitl_stops(&truth, telemetry) {
                        if telem_rx_us <= rx_us {
                            let input = sitl_edge_state_input(
                                telemetry,
                                telem_rx_us,
                                &health,
                                param_snapshot,
                                &truth,
                                rx_us,
                            );
                            self.adapter.refresh_run_eligibility(rx_us, &input);
                        }
                    } else {
                        self.adapter.invalidate_run_eligibility();
                    }
                }
                let prev_owner = self.active_upload_owner;
                let (admitted, out) =
                    self.adapter
                        .handle_inbound_received_checked(rx_us, now_signing_ts, rx);
                self.update_upload_owner_after_inbound(src, rx.frame(), &out.outbound_frames);
                if let Some(directive) = out.sitl_fault
                    && let EdgeVehicleSource::Sitl(sitl) = &self.source
                {
                    let _ = sitl.faults_tx.send((rx_at, directive));
                }
                if out.command.is_some() || stop_mode_changed || !stop_frames.is_empty() {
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
                    .filter_map(|frame| {
                        let wire = self.adapter.encode_outbound(&frame, now_signing_ts).ok()?;
                        Some(RoutedFrame {
                            dest: None,
                            frame,
                            wire,
                        })
                    })
                    .collect();
                routed.extend(Self::route_inbound_replies(
                    &mut self.adapter,
                    now_signing_ts,
                    prev_owner,
                    src,
                    out.outbound_frames,
                ));
                (admitted, routed)
            }
        }
    }

    /// Runs one periodic `20 ms` edge tick: restages active mode and polls outbound telemetry.
    pub(crate) fn tick(&mut self) -> Vec<RoutedFrame> {
        self.tick_at_signing_ts(current_signing_timestamp())
    }

    pub(crate) fn tick_at_signing_ts(&mut self, now_signing_ts: u64) -> Vec<RoutedFrame> {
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
                let mode_before_poll = self.adapter.staged_mode();
                let input = direct_bench_edge_state_input(
                    telemetry,
                    telemetry_rx_us,
                    &obs.health,
                    current_boot_param_snapshot(&obs),
                );
                let frames = self.adapter.poll_outbound(now, &input);
                if boot_confirmed && self.adapter.staged_mode() != mode_before_poll {
                    if self.adapter.last_teleop_rx_us().is_none() {
                        self.last_teleop_rx_us = None;
                    }
                    self.stage_mode(now, Some(obs.boot_session_epoch));
                }
                if self.adapter.active_upload_peer().is_none() {
                    self.active_upload_owner = None;
                }
                Self::route_tick_frames(&mut self.adapter, now_signing_ts, prev_owner, frames)
            }
            EdgeVehicleSource::Sitl(_) => {
                let obs = self.cmd.observe_state();
                let (events, latest, truth) = match &mut self.source {
                    EdgeVehicleSource::Sitl(sitl) => {
                        let tap_events =
                            drain_telemetry_tap(&mut sitl.tap, &mut sitl.latest_telemetry);
                        let truth = *sitl.truth.borrow();
                        let events = merge_sitl_stop_events(
                            tap_events,
                            &truth,
                            &mut sitl.seen_stop_counters,
                        );
                        (events, sitl.latest_telemetry, truth)
                    }
                    EdgeVehicleSource::DirectBench { .. } => unreachable!(),
                };
                let health = obs.health;
                let param_snapshot = current_boot_param_snapshot(&obs);
                self.adapter.set_mcu_build_id(health.peer_build_id);
                self.adapter.set_param_snapshot(param_snapshot);
                // Sample companion time AFTER draining the telemetry tap (matching DirectBench's
                // observe-then-now order) so a sample received concurrently on the trunk reader
                // thread never appears future-dated relative to `now`.
                let now = self.cmd.now_companion_us();
                let mode_before_stop = self.adapter.staged_mode();
                let mut frames = self.adapter.apply_intervening_stop_events(now, events);
                if self.adapter.staged_mode() != mode_before_stop {
                    self.last_teleop_rx_us = None;
                }
                if let Some((telemetry, rx_us)) = latest {
                    let input = sitl_edge_state_input(
                        telemetry,
                        rx_us,
                        &health,
                        param_snapshot,
                        &truth,
                        now,
                    );
                    frames.extend(self.adapter.poll_outbound(now, &input));
                    if !telemetry_supersedes_sitl_stops(&truth, telemetry) {
                        self.adapter.invalidate_run_eligibility();
                    }
                }
                if self.adapter.active_upload_peer().is_none() {
                    self.active_upload_owner = None;
                }
                // Stage after polling so Pure Pursuit velocity updates, completion HoldPosition,
                // and intervening or current stop transitions reach the trunk on the same tick.
                self.stage_mode(now, None);
                Self::route_tick_frames(&mut self.adapter, now_signing_ts, prev_owner, frames)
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
        let param_snapshot = current_boot_param_snapshot(&self.cmd.observe_state());
        let EdgeVehicleSource::Sitl(sitl) = &mut self.source else {
            return None;
        };
        drain_telemetry_tap(&mut sitl.tap, &mut sitl.latest_telemetry);
        let (telemetry, rx_us) = sitl.latest_telemetry?;
        Some(sitl_edge_state_input(
            telemetry,
            rx_us,
            health,
            param_snapshot,
            &sitl.truth.borrow(),
            now_us,
        ))
    }
}

/// Returns the current-boot [`ParamSnapshot`] iff the trunk has confirmed a live `HelloFrame`
/// (`peer_build_id.is_some()`) and is not [`LinkHealthState::Stale`], keeping fresh
/// [`LinkHealthState::Syncing`] and [`LinkHealthState::Healthy`] eligible while withholding values
/// immediately upon staleness (even before `expire_if_stale` clears `peer_hello`).
#[must_use]
pub(crate) fn current_boot_param_snapshot(obs: &TrunkStateObservation) -> Option<ParamSnapshot> {
    if obs.health.state == LinkHealthState::Stale || obs.health.peer_build_id.is_none() {
        return None;
    }
    obs.param_snapshot.map(|(s, _)| s)
}

/// Builds pre-EKF `LinkTier::DirectBench` [`EdgeStateInput`] from live MCU telemetry and trunk
/// health.
#[must_use]
pub(crate) fn direct_bench_edge_state_input(
    telemetry: McuTelemetry,
    telemetry_rx_us: u64,
    health: &TrunkHealthSnapshot,
    param_snapshot: Option<ParamSnapshot>,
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
        mcu_build_id: health.peer_build_id,
        param_snapshot,
        local_position: None,
        global_position: None,
    }
}

/// Merges 1 kHz SITL stop latches (`SimObservation.stop_counters` and current authority/arm)
/// into tap-drained stop events, preserving disarm separately from P1/P4 so even a 2 ms pulse
/// wholly between 4 ms telemetry reports is never missed.
fn merge_sitl_stop_events(
    mut events: InterveningStopEvents,
    truth: &SimObservation,
    seen: &mut SitlStopCounters,
) -> InterveningStopEvents {
    if truth.stop_counters.p1_override_ticks > seen.p1_override_ticks
        || truth.stop_counters.p4_failsafe_ticks > seen.p4_failsafe_ticks
        || matches!(
            truth.authority,
            ControlAuthority::DirectCrsfOverride | ControlAuthority::McuFailsafe
        )
    {
        events.saw_override_or_failsafe = true;
    }
    if truth.stop_counters.disarm_ticks > seen.disarm_ticks || !truth.armed {
        events.saw_disarm = true;
    }
    *seen = truth.stop_counters;
    events
}

/// Returns `true` iff live SITL truth is armed in non-stop authority AND `telemetry` is an
/// armed non-stop report stamped strictly after the newest 1 kHz P1, P4, or disarm tick.
fn telemetry_supersedes_sitl_stops(truth: &SimObservation, telemetry: McuTelemetry) -> bool {
    if !truth.armed
        || matches!(
            truth.authority,
            ControlAuthority::DirectCrsfOverride | ControlAuthority::McuFailsafe
        )
        || !telemetry.armed
        || matches!(
            telemetry.active_authority,
            ControlAuthority::DirectCrsfOverride | ControlAuthority::McuFailsafe
        )
    {
        return false;
    }
    if truth
        .stop_counters
        .last_override_or_failsafe_mcu_us
        .is_some_and(|t| telemetry.uptime_us <= t)
    {
        return false;
    }
    if truth
        .stop_counters
        .last_disarm_mcu_us
        .is_some_and(|t| telemetry.uptime_us <= t)
    {
        return false;
    }
    true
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

/// Returns the current host wall-clock MAVLink v2 signing timestamp (10 us ticks since
/// 2015-01-01 UTC), or `SIGNING_CLOCK_UNSET` (`0`) if the host clock is before the signing epoch.
pub(crate) fn current_signing_timestamp() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .ok()
        .map_or(SIGNING_CLOCK_UNSET, |d| {
            signing_timestamp_from_unix_us(u64::try_from(d.as_micros()).unwrap_or(u64::MAX))
        })
}

/// Returns `true` when `msg` is eligible to select/update `last_peer` on an unpinned UDP socket.
///
/// `#20`/`#21`/`#23` parameter requests reply strictly to their requesting socket `Some(src)`
/// without redirecting periodic telemetry `last_peer` (and stay silent on
/// `UntrustedNetworkTelemetryOnly`), while inbound `#22 PARAM_VALUE` and `#148 AUTOPILOT_VERSION`
/// remain permanently vehicle-ignored.
const fn is_peer_selecting_message(msg: &MavlinkMessage) -> bool {
    !matches!(
        msg,
        MavlinkMessage::ParamRequestRead(_)
            | MavlinkMessage::ParamRequestList(_)
            | MavlinkMessage::ParamValue(_)
            | MavlinkMessage::ParamSet(_)
            | MavlinkMessage::AutopilotVersion(_)
    )
}

/// Offers every frame of one datagram from `src` to every vehicle, stamping inbound frames and
/// teleop source time with the datagram's arrival `rx_at`, never with dispatch time. Returns
/// whether any admitted peer-selecting (non-deferred) frame decoded and the routed replies.
pub(crate) fn dispatch_datagram_from(
    vehicles: &mut [EdgeVehicle],
    datagram: &[u8],
    rx_at: Instant,
    src: SocketAddr,
) -> (bool, Vec<RoutedFrame>) {
    dispatch_datagram_from_at(vehicles, datagram, rx_at, current_signing_timestamp(), src)
}

/// Deterministic [`dispatch_datagram_from`] entrypoint accepting an explicit local signing
/// timestamp `now_signing_ts` (used directly by unit tests and via `current_signing_timestamp()`).
pub(crate) fn dispatch_datagram_from_at(
    vehicles: &mut [EdgeVehicle],
    datagram: &[u8],
    rx_at: Instant,
    now_signing_ts: u64,
    src: SocketAddr,
) -> (bool, Vec<RoutedFrame>) {
    // UDP datagrams are self-contained: a fresh parser per datagram keeps a corrupt tail from
    // prefixing the next sender's frame.
    let frames = MavlinkStreamParser::new().push_received(datagram);
    let rx_us: Vec<Option<u64>> = vehicles
        .iter()
        .map(|v| v.cmd.companion_us_at(rx_at))
        .collect();
    let mut selects_peer = false;
    let mut replies = Vec::new();
    for rx in frames.into_iter().flatten() {
        let peer_msg = is_peer_selecting_message(&rx.frame().message);
        for (v, &rx_us) in vehicles.iter_mut().zip(&rx_us) {
            let (admitted, routed) = v.handle_inbound(rx_at, rx_us, now_signing_ts, src, &rx);
            if admitted && peer_msg {
                selects_peer = true;
            }
            replies.extend(routed);
        }
    }
    (selects_peer, replies)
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

/// Shared async MAVLink v2 UDP edge loop used by both `bbnav sitl` and `bbnav trunk`.
///
/// Outbound telemetry starts at `initial_peer` (`--mavlink-peer`). On
/// [`EdgeIngress::UntrustedNetworkTelemetryOnly`], an explicit `initial_peer` stays pinned so
/// unauthenticated LAN frames cannot redirect telemetry away from the configured ground station
/// (immediate replies still return to each sender); on [`EdgeIngress::LoopbackTrusted`] or when
/// `initial_peer` is `None`, any admitted peer-selecting (non-deferred) inbound frame updates the
/// telemetry destination to `src`. On [`EdgeIngress::NetworkSigned`], inbound frames are verified
/// against each adapter's key and replay table before admitting replies or updating `last_peer`,
/// and every outbound frame is signed via [`MavlinkEdgeAdapter::encode_outbound`].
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
                let (selects_peer, replies) = dispatch_datagram_from(&mut vehicles, &buf[..n], rx_at, src);
                if selects_peer && !pin_peer {
                    last_peer = Some(src);
                }
                for rf in &replies {
                    let target = rf.dest.or(last_peer).unwrap_or(src);
                    let _ = socket.send_to(&rf.wire, target).await;
                }
            }
            _ = tick.tick() => {
                for v in &mut vehicles {
                    let frames = v.tick();
                    for rf in &frames {
                        if let Some(target) = rf.dest.or(last_peer) {
                            let _ = socket.send_to(&rf.wire, target).await;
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
                arm_blockers: 0,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: ImuTelemetry::Unavailable,
                imu_fault_count: 0,
                loop_dt_us: 1_000,
                max_loop_dt_us: 1_020,
                failsafe_count: 0,
                crc_error_count: 0,
                schema_mismatch_count: 0,
            };
            let input = direct_bench_edge_state_input(telemetry, 42_000, &health, None);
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
            assert_eq!(input.mcu_build_id, None);
            assert_eq!(
                input.crsf_link_healthy, expected_crsf_healthy,
                "authority={authority:?}"
            );
        }
        health.peer_build_id = Some(0x1122_3344_5566_7788);
        let telem = McuTelemetry {
            uptime_us: 100_000,
            domain: Some(VehicleDomain::Rover),
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            arm_blockers: 0,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Unavailable,
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_020,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };
        assert_eq!(
            direct_bench_edge_state_input(telem, 43_000, &health, None).mcu_build_id,
            Some(0x1122_3344_5566_7788)
        );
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
            arm_blockers: 0,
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
            arm_blockers: 0,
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
            stop_counters: SitlStopCounters::default(),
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
            arm_blockers: 0,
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
            mcu_build_id: None,
            param_snapshot: None,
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
        use bbwire::{
            CompanionFrame, CompanionFrameDecoder, HelloFrame, ImuTelemetry, MAX_COBS_BODY_LEN,
            MAX_WIRE_FRAME_LEN, McuFrame, ParamLoadStatus, PongFrame, encode_mcu_frame,
        };
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let (comp_io, mut mcu_io) = tokio::io::duplex(8192);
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
            stop_counters: SitlStopCounters::default(),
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
                        arm_blockers: 0,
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
        // Bring the SITL trunk genuinely Healthy (Hello + Ping/Pong clock lock + Telemetry) before
        // dispatching MISSION_START from Socket B.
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
            if vehicles[0].cmd().observe_state().health.clock_locked {
                break;
            }
            tokio::time::advance(Duration::from_millis(10)).await;
        }
        let t_lock_us = vehicles[0].cmd().now_companion_us();
        let t_lock = encode_mcu_frame(
            &McuFrame::Telemetry(McuTelemetry {
                uptime_us: 1_000_000 + t_lock_us + 100,
                domain: Some(VehicleDomain::Rover),
                param_status: ParamLoadStatus::Loaded,
                active_authority: ControlAuthority::CompanionAutonomous,
                armed: true,
                arm_blockers: 0,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: ImuTelemetry::Unavailable,
                imu_fault_count: 0,
                loop_dt_us: 1_000,
                max_loop_dt_us: 1_000,
                failsafe_count: 0,
                crc_error_count: 0,
                schema_mismatch_count: 0,
            }),
            &mut wire_buf,
        )
        .unwrap()
        .to_vec();
        mcu_io.write_all(&t_lock).await.unwrap();
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        assert_eq!(
            vehicles[0].cmd().observe_state().health.state,
            LinkHealthState::Healthy
        );
        push_telem(vehicles[0].cmd().now_companion_us());
        let _ = vehicles[0].tick();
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

    // spec: mavlink-edge / Single-shot mission execution commands, 0xB1 reporting, and fail-closed authority takeover
    // spec: sitl-runner / Multi-domain 2D waypoint mission execution over `bbnav sitl` UDP
    #[tokio::test(start_paused = true)]
    async fn sitl_1khz_stop_latches_command_admission_denial_and_immediate_trunk_staging_before_tick()
     {
        use crate::mavlink::{
            CommandLongMsg, HeartbeatMsg, MAV_CMD_DO_PAUSE_CONTINUE, MAV_CMD_MISSION_START,
            MAV_CMD_NAV_WAYPOINT, MAV_CMD_USER_1, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            MAV_FRAME_LOCAL_NED, MAV_MISSION_TYPE_MISSION, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED,
            MAV_TYPE_GCS, MISSION_STATE_ACTIVE, MISSION_STATE_NOT_STARTED, MISSION_STATE_PAUSED,
            MissionCountMsg, MissionCurrentMsg, MissionItemIntMsg,
            POSITION_TARGET_VELOCITY_YAW_RATE_MASK, SetPositionTargetLocalNedMsg,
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

        let telem_at = |uptime_us: u64, armed: bool, authority: ControlAuthority| McuTelemetry {
            uptime_us,
            domain: Some(VehicleDomain::Rover),
            param_status: ParamLoadStatus::Loaded,
            active_authority: authority,
            armed,
            arm_blockers: 0,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Unavailable,
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_000,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };
        let make_obs = |armed: bool,
                        authority: ControlAuthority,
                        stop_counters: SitlStopCounters| SimObservation {
            mcu_us: 1_000_000,
            authority,
            authority_since: Transition::default(),
            reported_authority: authority,
            reported_authority_since: Transition::default(),
            armed,
            has_launched: true,
            zero_motion: true,
            zero_motion_since: Transition::default(),
            zero_motion_command_source_mcu_us: None,
            state: VehicleState::at_origin_rest(),
            pose: Wgs84Origin::default().project_ned([0.0; 3], 0.0),
            last_command_rx_mcu_us: None,
            last_command_source_mcu_us: None,
            last_command_producer_mcu_us: None,
            stop_counters,
            faults: FaultState::default(),
        };

        // 0. Exact boundary unit checks on `merge_sitl_stop_events` and
        //    `telemetry_supersedes_sitl_stops` (every stop kind and `<=` vs `>` timestamp edge).
        {
            let mut seen = SitlStopCounters::default();
            let o_clean = make_obs(true, ControlAuthority::CompanionAutonomous, seen);
            assert_eq!(
                merge_sitl_stop_events(InterveningStopEvents::default(), &o_clean, &mut seen),
                InterveningStopEvents::default()
            );
            let o_p1 = make_obs(
                true,
                ControlAuthority::CompanionAutonomous,
                SitlStopCounters {
                    p1_override_ticks: 2,
                    last_override_or_failsafe_mcu_us: Some(2_000),
                    ..SitlStopCounters::default()
                },
            );
            let ev_p1 = merge_sitl_stop_events(InterveningStopEvents::default(), &o_p1, &mut seen);
            assert!(ev_p1.saw_override_or_failsafe && !ev_p1.saw_disarm);
            assert!(!telemetry_supersedes_sitl_stops(
                &o_p1,
                telem_at(2_000, true, ControlAuthority::CompanionAutonomous)
            ));
            assert!(telemetry_supersedes_sitl_stops(
                &o_p1,
                telem_at(2_001, true, ControlAuthority::CompanionAutonomous)
            ));
            let o_p4 = make_obs(
                true,
                ControlAuthority::CompanionAutonomous,
                SitlStopCounters {
                    p1_override_ticks: 2,
                    p4_failsafe_ticks: 1,
                    last_override_or_failsafe_mcu_us: Some(3_000),
                    ..SitlStopCounters::default()
                },
            );
            let ev_p4 = merge_sitl_stop_events(InterveningStopEvents::default(), &o_p4, &mut seen);
            assert!(ev_p4.saw_override_or_failsafe && !ev_p4.saw_disarm);
            let o_dis = make_obs(
                true,
                ControlAuthority::CompanionAutonomous,
                SitlStopCounters {
                    p1_override_ticks: 2,
                    p4_failsafe_ticks: 1,
                    disarm_ticks: 2,
                    last_override_or_failsafe_mcu_us: Some(3_000),
                    last_disarm_mcu_us: Some(4_000),
                },
            );
            let ev_dis =
                merge_sitl_stop_events(InterveningStopEvents::default(), &o_dis, &mut seen);
            assert!(!ev_dis.saw_override_or_failsafe && ev_dis.saw_disarm);
            assert!(!telemetry_supersedes_sitl_stops(
                &o_dis,
                telem_at(4_000, true, ControlAuthority::CompanionAutonomous)
            ));
            assert!(telemetry_supersedes_sitl_stops(
                &o_dis,
                telem_at(4_001, true, ControlAuthority::CompanionAutonomous)
            ));
            assert!(!telemetry_supersedes_sitl_stops(
                &make_obs(false, ControlAuthority::CompanionAutonomous, seen),
                telem_at(5_000, true, ControlAuthority::CompanionAutonomous)
            ));
            assert!(!telemetry_supersedes_sitl_stops(
                &make_obs(true, ControlAuthority::DirectCrsfOverride, seen),
                telem_at(5_000, true, ControlAuthority::CompanionAutonomous)
            ));
            assert!(!telemetry_supersedes_sitl_stops(
                &make_obs(true, ControlAuthority::McuFailsafe, seen),
                telem_at(5_000, true, ControlAuthority::CompanionAutonomous)
            ));
            assert!(!telemetry_supersedes_sitl_stops(
                &o_dis,
                telem_at(5_000, false, ControlAuthority::CompanionAutonomous)
            ));
            assert!(!telemetry_supersedes_sitl_stops(
                &o_dis,
                telem_at(5_000, true, ControlAuthority::DirectCrsfOverride)
            ));
            assert!(!telemetry_supersedes_sitl_stops(
                &o_dis,
                telem_at(5_000, true, ControlAuthority::McuFailsafe)
            ));
        }

        // Bring a healthy clock-locked SITL trunk up over duplex.
        let (comp_io, mut mcu_io) = tokio::io::duplex(8192);
        let (comp_rd, comp_wr) = tokio::io::split(comp_io);
        let cfg = TrunkConfig {
            tap_capacity: Some(64),
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg).unwrap();
        let (faults_tx, _faults_rx) = mpsc::unbounded_channel();
        let mut counters = SitlStopCounters::default();
        let (truth_tx, truth_rx) = watch::channel(make_obs(
            true,
            ControlAuthority::CompanionAutonomous,
            counters,
        ));
        let adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();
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
        let t_lock = encode_mcu_frame(
            &McuFrame::Telemetry(telem_at(
                1_000_000 + handle.now_companion_us() + 100,
                true,
                ControlAuthority::CompanionAutonomous,
            )),
            &mut wire_buf,
        )
        .unwrap()
        .to_vec();
        mcu_io.write_all(&t_lock).await.unwrap();
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        assert_eq!(handle.latest_health().state, LinkHealthState::Healthy);

        let mut vehicle = EdgeVehicle::new_sitl(adapter, handle, faults_tx, truth_rx);
        let (tap_tx, tap_rx) = broadcast::channel(64);
        vehicle.replace_sitl_tap(tap_rx);
        let mut vehicles = vec![vehicle];

        let sock: SocketAddr = "127.0.0.1:41030".parse().unwrap();
        let mk = |msg: MavlinkMessage| {
            encode_frame(&MavlinkFrame {
                sequence: 0,
                system_id: 255,
                component_id: 190,
                message: msg,
            })
            .unwrap()
        };
        let hb_bytes = mk(MavlinkMessage::Heartbeat(HeartbeatMsg {
            custom_mode: 0,
            mav_type: MAV_TYPE_GCS,
            autopilot: 8,
            base_mode: 0,
            system_status: 4,
            mavlink_version: 3,
        }));
        let start_bytes = mk(MavlinkMessage::CommandLong(CommandLongMsg {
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
        let cont_bytes = mk(MavlinkMessage::CommandLong(CommandLongMsg {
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
        let teleop_bytes = mk(MavlinkMessage::SetPositionTargetLocalNed(
            SetPositionTargetLocalNedMsg {
                time_boot_ms: 0,
                vx: 1.5,
                vy: 0.0,
                vz: 0.0,
                yaw_rate: 0.0,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                target_system: 1,
                target_component: 1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
            },
        ));
        let user1_release_bytes = mk(MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: 1,
            target_component: 1,
            command: MAV_CMD_USER_1,
            confirmation: 0,
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: -1.0,
            param6: 0.0,
            param7: 0.0,
        }));

        let mut mcu_uptime_us = 2_000_000_u64;
        let push_healthy = |tap: &broadcast::Sender<TrunkTapEvent>, rx_us: u64, uptime: u64| {
            tap.send(TrunkTapEvent::Telemetry {
                rx_companion_us: rx_us,
                clock_offset_us: None,
                telemetry: telem_at(uptime, true, ControlAuthority::CompanionAutonomous),
            })
            .unwrap();
        };

        // Upload 1 waypoint 100 m North and seed healthy tick.
        let pose100 = Wgs84Origin::default().project_ned_f64([100.0, 0.0, 0.0], 0.0);
        let _ = dispatch_datagram_from(
            &mut vehicles,
            &mk(MavlinkMessage::MissionCount(MissionCountMsg {
                count: 1,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
                opaque_id: 0,
            })),
            Instant::now(),
            sock,
        );
        let _ = dispatch_datagram_from(
            &mut vehicles,
            &mk(MavlinkMessage::MissionItemInt(MissionItemIntMsg {
                param1: 0.0,
                param2: 2.0,
                param3: 0.0,
                param4: f32::NAN,
                x: pose100.lat_deg_e7,
                y: pose100.lon_deg_e7,
                z: 0.0,
                seq: 0,
                command: MAV_CMD_NAV_WAYPOINT,
                target_system: 1,
                target_component: 1,
                frame: MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                current: 0,
                autocontinue: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
            })),
            Instant::now(),
            sock,
        );

        // 1a. Sub-telemetry-period 2 ms P1, P4, and disarm pulses latched ONLY in 1 kHz
        //     `stop_counters` (ZERO stop telemetry samples in the tap!): consumed on `tick()`.
        for (kind, expected_state, expected_wire) in [
            ("p1", MissionRunnerState::Paused, MISSION_STATE_PAUSED),
            ("p4", MissionRunnerState::Paused, MISSION_STATE_PAUSED),
            (
                "disarm",
                MissionRunnerState::Idle,
                MISSION_STATE_NOT_STARTED,
            ),
        ] {
            let now = vehicles[0].cmd().now_companion_us();
            mcu_uptime_us += 10_000;
            let _ = truth_tx.send(make_obs(
                true,
                ControlAuthority::CompanionAutonomous,
                counters,
            ));
            push_healthy(&tap_tx, now, mcu_uptime_us);
            let _ = vehicles[0].tick();
            let cmd = if vehicles[0].adapter.mission_runner_state() == MissionRunnerState::Paused {
                &cont_bytes
            } else {
                &start_bytes
            };
            let (_, r) = dispatch_datagram_from(&mut vehicles, cmd, Instant::now(), sock);
            assert!(matches!(
                r[0].frame.message,
                MavlinkMessage::CommandAck(a) if a.result == MAV_RESULT_ACCEPTED
            ));
            assert_eq!(
                vehicles[0].adapter.mission_runner_state(),
                MissionRunnerState::Running
            );

            // Simulate a 2 ms pulse wholly between 4 ms telemetry reports: truth is ALREADY back
            // to armed CompanionAutonomous, and ONLY a healthy telemetry sample arrives on the tap!
            mcu_uptime_us += 2_000;
            match kind {
                "p1" => {
                    counters.p1_override_ticks += 2;
                    counters.last_override_or_failsafe_mcu_us = Some(mcu_uptime_us);
                }
                "p4" => {
                    counters.p4_failsafe_ticks += 2;
                    counters.last_override_or_failsafe_mcu_us = Some(mcu_uptime_us);
                }
                "disarm" => {
                    counters.disarm_ticks += 2;
                    counters.last_disarm_mcu_us = Some(mcu_uptime_us);
                }
                _ => unreachable!(),
            }
            let _ = truth_tx.send(make_obs(
                true,
                ControlAuthority::CompanionAutonomous,
                counters,
            ));
            mcu_uptime_us += 2_000;
            push_healthy(&tap_tx, vehicles[0].cmd().now_companion_us(), mcu_uptime_us);

            let tick_frames = vehicles[0].tick();
            assert_eq!(
                vehicles[0].adapter.mission_runner_state(),
                expected_state,
                "1 kHz {kind} pulse between telemetry reports must transition to {expected_state:?}"
            );
            assert_eq!(
                vehicles[0].cmd().latest_staged_command().map(|s| s.mode),
                Some(CompanionMode::HoldPosition)
            );
            assert!(tick_frames.iter().any(|rf| matches!(
                rf.frame.message,
                MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                    mission_state,
                    ..
                }) if mission_state == expected_wire
            )));
        }

        // 1b. Command admission on pending stop, after Heartbeat drains it, and packed multi-frame
        //     datagram before next periodic tick: Start and Continue MUST return DENIED with zero
        //     ACTIVE burst, and only a new command after recovery succeeds.
        for stop_kind in ["p1", "p4", "disarm"] {
            let now = vehicles[0].cmd().now_companion_us();
            mcu_uptime_us += 10_000;
            let _ = truth_tx.send(make_obs(
                true,
                ControlAuthority::CompanionAutonomous,
                counters,
            ));
            push_healthy(&tap_tx, now, mcu_uptime_us);
            let _ = vehicles[0].tick();
            let start_cmd =
                if vehicles[0].adapter.mission_runner_state() == MissionRunnerState::Paused {
                    &cont_bytes
                } else {
                    &start_bytes
                };
            let (_, r_run) = dispatch_datagram_from(&mut vehicles, start_cmd, Instant::now(), sock);
            assert!(matches!(
                r_run[0].frame.message,
                MavlinkMessage::CommandAck(a) if a.result == MAV_RESULT_ACCEPTED
            ));
            assert_eq!(
                vehicles[0].adapter.mission_runner_state(),
                MissionRunnerState::Running
            );

            // Inject active stop into both tap & truth WITHOUT ticking.
            mcu_uptime_us += 4_000;
            let (armed_stop, auth_stop) = match stop_kind {
                "p1" => {
                    counters.p1_override_ticks += 4;
                    counters.last_override_or_failsafe_mcu_us = Some(mcu_uptime_us);
                    (true, ControlAuthority::DirectCrsfOverride)
                }
                "p4" => {
                    counters.p4_failsafe_ticks += 4;
                    counters.last_override_or_failsafe_mcu_us = Some(mcu_uptime_us);
                    (true, ControlAuthority::McuFailsafe)
                }
                "disarm" => {
                    counters.disarm_ticks += 4;
                    counters.last_disarm_mcu_us = Some(mcu_uptime_us);
                    (false, ControlAuthority::CompanionAutonomous)
                }
                _ => unreachable!(),
            };
            let _ = truth_tx.send(make_obs(armed_stop, auth_stop, counters));
            tap_tx
                .send(TrunkTapEvent::Telemetry {
                    rx_companion_us: vehicles[0].cmd().now_companion_us(),
                    clock_offset_us: None,
                    telemetry: telem_at(mcu_uptime_us, armed_stop, auth_stop),
                })
                .unwrap();

            // Continue sent directly while stop is pending -> DENIED, zero ACTIVE burst, HoldPosition!
            let (_, r_cont) =
                dispatch_datagram_from(&mut vehicles, &cont_bytes, Instant::now(), sock);
            assert!(r_cont.iter().any(|rf| matches!(
                rf.frame.message,
                MavlinkMessage::CommandAck(a)
                    if a.command == MAV_CMD_DO_PAUSE_CONTINUE && a.result == MAV_RESULT_DENIED
            )));
            assert!(!r_cont.iter().any(|rf| matches!(
                rf.frame.message,
                MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                    mission_state: MISSION_STATE_ACTIVE,
                    ..
                })
            )));
            assert_eq!(
                vehicles[0].cmd().latest_staged_command().map(|s| s.mode),
                Some(CompanionMode::HoldPosition)
            );

            // Start sent right after (before next periodic tick) -> ALSO DENIED!
            let (_, r_start) =
                dispatch_datagram_from(&mut vehicles, &start_bytes, Instant::now(), sock);
            assert!(r_start.iter().any(|rf| matches!(
                rf.frame.message,
                MavlinkMessage::CommandAck(a)
                    if a.command == MAV_CMD_MISSION_START && a.result == MAV_RESULT_DENIED
            )));

            // Heartbeat drains first, then packed [Heartbeat, Continue, Start] in one datagram
            // before next tick -> BOTH commands DENIED, zero ACTIVE!
            let _ = dispatch_datagram_from(&mut vehicles, &hb_bytes, Instant::now(), sock);
            let mut packed = Vec::new();
            packed.extend_from_slice(&hb_bytes);
            packed.extend_from_slice(&cont_bytes);
            packed.extend_from_slice(&start_bytes);
            let (_, r_packed) =
                dispatch_datagram_from(&mut vehicles, &packed, Instant::now(), sock);
            assert_eq!(
                r_packed
                    .iter()
                    .filter(|rf| matches!(
                        rf.frame.message,
                        MavlinkMessage::CommandAck(a) if a.result == MAV_RESULT_DENIED
                    ))
                    .count(),
                2,
                "packed [HB, Continue, Start] during {stop_kind} must deny both commands"
            );
            assert!(!r_packed.iter().any(|rf| matches!(
                rf.frame.message,
                MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                    mission_state: MISSION_STATE_ACTIVE,
                    ..
                })
            )));

            // Genuine recovery WITHOUT waiting for a periodic tick: once truth is armed
            // CompanionAutonomous and a strictly post-stop healthy telemetry sample arrives on the
            // tap (`uptime_us > last_stop_mcu_us` and `telem_rx_us <= rx_us`), an explicit new
            // Start/Continue on `handle_inbound` refreshes run eligibility and returns ACCEPTED!
            tokio::time::advance(Duration::from_millis(5)).await;
            mcu_uptime_us += 5_000;
            let _ = truth_tx.send(make_obs(
                true,
                ControlAuthority::CompanionAutonomous,
                counters,
            ));
            push_healthy(&tap_tx, vehicles[0].cmd().now_companion_us(), mcu_uptime_us);
            let recover_cmd =
                if vehicles[0].adapter.mission_runner_state() == MissionRunnerState::Paused {
                    &cont_bytes
                } else {
                    &start_bytes
                };
            let (_, r_rec) =
                dispatch_datagram_from(&mut vehicles, recover_cmd, Instant::now(), sock);
            assert!(
                r_rec.iter().any(|rf| matches!(
                    rf.frame.message,
                    MavlinkMessage::CommandAck(a) if a.result == MAV_RESULT_ACCEPTED
                )),
                "post-stop healthy telemetry must refresh run eligibility before next tick ({stop_kind})"
            );
            assert_eq!(
                vehicles[0].adapter.mission_runner_state(),
                MissionRunnerState::Running
            );
        }

        // 2. Immediate trunk propagation on non-command drain BEFORE periodic tick, even when
        //    `stop_frames` is empty and `out.command` is None!
        //    Case 2A: Running -> #84 (1.5 m/s) -> Paused (mission_teleop_takeover) -> P1 ->
        //             Heartbeat drains P1 -> `cmd().latest_staged_command()` is IMMEDIATELY
        //             HoldPosition before any `tick()`!
        let now = vehicles[0].cmd().now_companion_us();
        mcu_uptime_us += 10_000;
        let _ = truth_tx.send(make_obs(
            true,
            ControlAuthority::CompanionAutonomous,
            counters,
        ));
        push_healthy(&tap_tx, now, mcu_uptime_us);
        let _ = vehicles[0].tick();
        let (_, r_s) = dispatch_datagram_from(&mut vehicles, &start_bytes, Instant::now(), sock);
        assert!(matches!(
            r_s[0].frame.message,
            MavlinkMessage::CommandAck(a) if a.result == MAV_RESULT_ACCEPTED
        ));
        let _ = dispatch_datagram_from(&mut vehicles, &teleop_bytes, Instant::now(), sock);
        assert_eq!(
            vehicles[0].adapter.mission_runner_state(),
            MissionRunnerState::Paused
        );
        assert!(matches!(
            vehicles[0].cmd().latest_staged_command().map(|s| s.mode),
            Some(CompanionMode::TeleopVelocity { vx_m_s, .. }) if (vx_m_s - 1.5).abs() < 1e-6
        ));

        // Inject P1 on tap + truth, then drain with a Heartbeat (non-command frame, empty stop_frames!).
        tokio::time::advance(Duration::from_millis(5)).await;
        mcu_uptime_us += 5_000;
        counters.p1_override_ticks += 2;
        counters.last_override_or_failsafe_mcu_us = Some(mcu_uptime_us);
        let _ = truth_tx.send(make_obs(
            true,
            ControlAuthority::DirectCrsfOverride,
            counters,
        ));
        tap_tx
            .send(TrunkTapEvent::Telemetry {
                rx_companion_us: vehicles[0].cmd().now_companion_us(),
                clock_offset_us: None,
                telemetry: telem_at(mcu_uptime_us, true, ControlAuthority::DirectCrsfOverride),
            })
            .unwrap();
        let (_, r_hb) = dispatch_datagram_from(&mut vehicles, &hb_bytes, Instant::now(), sock);
        assert!(
            r_hb.is_empty(),
            "mission was already Paused so Heartbeat produces no stop_frames"
        );
        assert_eq!(
            vehicles[0].cmd().latest_staged_command().map(|s| s.mode),
            Some(CompanionMode::HoldPosition),
            "Running -> #84 -> Paused -> P1 drained by Heartbeat MUST stage HoldPosition on trunk immediately before tick"
        );

        //    Case 2B: Running -> #84 (1.5 m/s) -> Paused -> P1 -> USER_1 release drains P1 ->
        //             `cmd().latest_staged_command()` is IMMEDIATELY HoldPosition before tick!
        tokio::time::advance(Duration::from_millis(5)).await;
        mcu_uptime_us += 5_000;
        let _ = truth_tx.send(make_obs(
            true,
            ControlAuthority::CompanionAutonomous,
            counters,
        ));
        push_healthy(&tap_tx, vehicles[0].cmd().now_companion_us(), mcu_uptime_us);
        let _ = vehicles[0].tick();
        let (_, r_c) = dispatch_datagram_from(&mut vehicles, &cont_bytes, Instant::now(), sock);
        assert!(matches!(
            r_c[0].frame.message,
            MavlinkMessage::CommandAck(a) if a.result == MAV_RESULT_ACCEPTED
        ));
        let _ = dispatch_datagram_from(&mut vehicles, &teleop_bytes, Instant::now(), sock);
        tokio::time::advance(Duration::from_millis(5)).await;
        mcu_uptime_us += 5_000;
        counters.p1_override_ticks += 2;
        counters.last_override_or_failsafe_mcu_us = Some(mcu_uptime_us);
        let _ = truth_tx.send(make_obs(
            true,
            ControlAuthority::DirectCrsfOverride,
            counters,
        ));
        let _ = dispatch_datagram_from(&mut vehicles, &user1_release_bytes, Instant::now(), sock);
        assert_eq!(
            vehicles[0].cmd().latest_staged_command().map(|s| s.mode),
            Some(CompanionMode::HoldPosition),
            "USER_1 release draining P1 MUST stage HoldPosition on trunk immediately before tick"
        );

        //    Case 2C: Standalone #84 (1.5 m/s, mission Idle/Paused without takeover) -> P1 and P4
        //             each drained by Heartbeat -> `cmd().latest_staged_command()` is IMMEDIATELY
        //             zeroed TeleopVelocity stamped at `now` (not stale pre-P1 teleop source time)!
        for auth in [
            ControlAuthority::DirectCrsfOverride,
            ControlAuthority::McuFailsafe,
        ] {
            tokio::time::advance(Duration::from_millis(5)).await;
            mcu_uptime_us += 5_000;
            let _ = truth_tx.send(make_obs(
                true,
                ControlAuthority::CompanionAutonomous,
                counters,
            ));
            push_healthy(&tap_tx, vehicles[0].cmd().now_companion_us(), mcu_uptime_us);
            let _ = vehicles[0].tick();
            let teleop_rx_us = vehicles[0].cmd().now_companion_us();
            let _ = dispatch_datagram_from(&mut vehicles, &teleop_bytes, Instant::now(), sock);
            let pre_stop_staged = vehicles[0].cmd().latest_staged_command().unwrap();
            assert!(matches!(
                pre_stop_staged.mode,
                CompanionMode::TeleopVelocity { vx_m_s, .. } if (vx_m_s - 1.5).abs() < 1e-6
            ));
            assert_eq!(pre_stop_staged.source_companion_us, teleop_rx_us);

            tokio::time::advance(Duration::from_millis(6)).await;
            let now_drain = vehicles[0].cmd().now_companion_us();
            assert!(now_drain > teleop_rx_us);
            mcu_uptime_us += 6_000;
            if auth == ControlAuthority::DirectCrsfOverride {
                counters.p1_override_ticks += 2;
            } else {
                counters.p4_failsafe_ticks += 2;
            }
            counters.last_override_or_failsafe_mcu_us = Some(mcu_uptime_us);
            let _ = truth_tx.send(make_obs(true, auth, counters));
            tap_tx
                .send(TrunkTapEvent::Telemetry {
                    rx_companion_us: now_drain,
                    clock_offset_us: None,
                    telemetry: telem_at(mcu_uptime_us, true, auth),
                })
                .unwrap();

            let (_, r_hb) = dispatch_datagram_from(&mut vehicles, &hb_bytes, Instant::now(), sock);
            assert!(r_hb.is_empty());
            let post_stop_staged = vehicles[0].cmd().latest_staged_command().unwrap();
            assert_eq!(
                post_stop_staged.mode,
                CompanionMode::TeleopVelocity {
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
                "standalone #84 -> {auth:?} drained by Heartbeat MUST zero trunk command immediately before tick"
            );
            assert_eq!(
                post_stop_staged.source_companion_us, now_drain,
                "zeroed trunk command must not retain stale pre-stop teleop source timestamp"
            );
        }

        vehicles.remove(0).shutdown().await;
    }

    // spec: mavlink-edge / Sans-I/O PARAM_* and AUTOPILOT_VERSION wire codecs and Slice-1 ignored-message deferral
    #[tokio::test]
    async fn setup_only_datagrams_do_not_select_or_redirect_udp_last_peer_while_mixed_datagrams_do()
    {
        use crate::mavlink::{
            AutopilotVersionMsg, HeartbeatMsg, MAV_PARAM_TYPE_REAL32, MAV_PARAM_TYPE_UINT8,
            MAV_PROTOCOL_CAPABILITY_MAVLINK2, MAV_TYPE_GCS, MAVLINK_VERSION_V2,
            ParamRequestListMsg, ParamRequestReadMsg, ParamSetMsg, ParamValueMsg,
        };
        use crate::sitl::{FaultState, SimObservation, Transition};
        use crate::trunk::spawn_companion_trunk_io;
        use bbsim::{VehicleState, Wgs84Origin};
        use bbwire::{HelloFrame, MAX_WIRE_FRAME_LEN, McuFrame, encode_mcu_frame};
        use tokio::io::AsyncWriteExt;

        let make_wire = |msg: MavlinkMessage| -> Vec<u8> {
            encode_frame(&MavlinkFrame {
                sequence: 1,
                system_id: 255,
                component_id: 190,
                message: msg,
            })
            .unwrap()
        };

        let gcs_hb = make_wire(MavlinkMessage::Heartbeat(HeartbeatMsg {
            custom_mode: 0,
            mav_type: MAV_TYPE_GCS,
            autopilot: 8,
            base_mode: 0,
            system_status: 4,
            mavlink_version: MAVLINK_VERSION_V2,
        }));
        let setup_datagrams: [(&str, Vec<u8>); 5] = [
            (
                "#20 PARAM_REQUEST_READ",
                make_wire(MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
                    param_index: -1,
                    target_system: 1,
                    target_component: MAV_COMP_ID_AUTOPILOT1,
                    param_id: *b"SYS_RC_POLICY\0\0\0",
                })),
            ),
            (
                "#21 PARAM_REQUEST_LIST",
                make_wire(MavlinkMessage::ParamRequestList(ParamRequestListMsg {
                    target_system: 1,
                    target_component: MAV_COMP_ID_AUTOPILOT1,
                })),
            ),
            (
                "#22 PARAM_VALUE",
                make_wire(MavlinkMessage::ParamValue(ParamValueMsg {
                    param_value: 1.0,
                    param_count: 35,
                    param_index: 10,
                    param_id: *b"SYS_VEH_DOMAIN\0\0",
                    param_type: MAV_PARAM_TYPE_UINT8,
                })),
            ),
            (
                "#23 PARAM_SET",
                make_wire(MavlinkMessage::ParamSet(ParamSetMsg {
                    param_value: 0.5,
                    target_system: 1,
                    target_component: MAV_COMP_ID_AUTOPILOT1,
                    param_id: *b"QUAD_HOVER_THR\0\0",
                    param_type: MAV_PARAM_TYPE_REAL32,
                })),
            ),
            (
                "#148 AUTOPILOT_VERSION",
                make_wire(MavlinkMessage::AutopilotVersion(AutopilotVersionMsg {
                    capabilities: MAV_PROTOCOL_CAPABILITY_MAVLINK2,
                    uid: 0,
                    flight_sw_version: 0,
                    middleware_sw_version: 0,
                    os_sw_version: 0,
                    board_version: 0,
                    vendor_id: 0,
                    product_id: 0,
                    flight_custom_version: [0; 8],
                    middleware_custom_version: [0; 8],
                    os_custom_version: [0; 8],
                    uid2: [0; 18],
                })),
            ),
        ];
        let mut all_setup_batch = Vec::new();
        for (_, d) in &setup_datagrams {
            all_setup_batch.extend_from_slice(d);
        }
        let mut mixed_setup_then_hb = setup_datagrams[1].1.clone();
        mixed_setup_then_hb.extend_from_slice(&gcs_hb);
        let mut mixed_hb_then_setup = gcs_hb.clone();
        mixed_hb_then_setup.extend_from_slice(&setup_datagrams[4].1);

        // 1. Direct dispatch_datagram_from unit assertions (kills any single-variant mutant in
        //    is_peer_selecting_message across all 5 deferred setup IDs + mixed datagrams).
        {
            let (comp_io, _mcu_io) = tokio::io::duplex(4096);
            let (comp_rd, comp_wr) = tokio::io::split(comp_io);
            let handle =
                spawn_companion_trunk_io(comp_rd, comp_wr, TrunkConfig::default()).unwrap();
            let adapter = MavlinkEdgeAdapter::new(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                VehicleDomain::Rover,
                LinkTier::DirectBench,
                EdgeIngress::LoopbackTrusted,
            )
            .unwrap();
            let mut vehicles = vec![EdgeVehicle::new_direct_bench(
                adapter,
                handle.command_handle(),
            )];
            let src: SocketAddr = "127.0.0.1:42001".parse().unwrap();
            let now = Instant::now();
            for (label, d) in &setup_datagrams {
                let (selects_peer, replies) = dispatch_datagram_from(&mut vehicles, d, now, src);
                assert!(!selects_peer, "{label} alone must not select last_peer");
                assert!(replies.is_empty(), "{label} alone must emit no replies");
            }
            let (selects_batch, replies_batch) =
                dispatch_datagram_from(&mut vehicles, &all_setup_batch, now, src);
            assert!(!selects_batch, "setup-only batch must not select last_peer");
            assert!(replies_batch.is_empty());

            let (selects_hb, _) = dispatch_datagram_from(&mut vehicles, &gcs_hb, now, src);
            assert!(selects_hb, "GCS heartbeat must select last_peer");
            let (selects_m1, _) =
                dispatch_datagram_from(&mut vehicles, &mixed_setup_then_hb, now, src);
            assert!(
                selects_m1,
                "setup + heartbeat mixed datagram must select last_peer"
            );
            let (selects_m2, _) =
                dispatch_datagram_from(&mut vehicles, &mixed_hb_then_setup, now, src);
            assert!(
                selects_m2,
                "heartbeat + setup mixed datagram must select last_peer"
            );

            vehicles.remove(0).shutdown().await;
            let _ = handle.shutdown().await;
        }

        // 2. Live two-socket loopback UDP regression across BOTH unpinned SitlLocal and unpinned
        //    DirectBench:
        //    (a) no prior peer -> all 5 setup-only datagrams produce zero telemetry to socket B;
        //    (b) socket A active -> all 5 setup-only datagrams from socket B never redirect telemetry;
        //    (c) mixed datagram (setup + heartbeat) from socket B DOES select socket B.
        for is_sitl in [true, false] {
            let (comp_io, mut mcu_io) = tokio::io::duplex(8192);
            let (comp_rd, comp_wr) = tokio::io::split(comp_io);
            let cfg = TrunkConfig {
                tap_capacity: Some(64),
                ..TrunkConfig::default()
            };
            let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg).unwrap();
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let hello = encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(7)), &mut wire_buf)
                .unwrap()
                .to_vec();
            let telem = McuTelemetry {
                uptime_us: 100_000,
                domain: Some(VehicleDomain::Rover),
                param_status: ParamLoadStatus::Loaded,
                active_authority: ControlAuthority::McuFailsafe,
                armed: false,
                arm_blockers: 0,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: bbwire::ImuTelemetry::Unavailable,
                imu_fault_count: 0,
                loop_dt_us: 1_000,
                max_loop_dt_us: 1_000,
                failsafe_count: 0,
                crc_error_count: 0,
                schema_mismatch_count: 0,
            };
            let telem_bytes = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut wire_buf)
                .unwrap()
                .to_vec();
            mcu_io.write_all(&hello).await.unwrap();
            mcu_io.write_all(&telem_bytes).await.unwrap();
            tokio::time::sleep(Duration::from_millis(20)).await;

            let (vehicle, bench_handle) = if is_sitl {
                let (faults_tx, _faults_rx) = mpsc::unbounded_channel();
                let obs = SimObservation {
                    mcu_us: 100_000,
                    authority: ControlAuthority::McuFailsafe,
                    authority_since: Transition::default(),
                    reported_authority: ControlAuthority::McuFailsafe,
                    reported_authority_since: Transition::default(),
                    armed: false,
                    has_launched: false,
                    zero_motion: true,
                    zero_motion_since: Transition::default(),
                    zero_motion_command_source_mcu_us: None,
                    state: VehicleState::at_origin_rest(),
                    pose: Wgs84Origin::default().project_ned([0.0; 3], 0.0),
                    last_command_rx_mcu_us: None,
                    last_command_source_mcu_us: None,
                    last_command_producer_mcu_us: None,
                    stop_counters: SitlStopCounters::default(),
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
                (
                    EdgeVehicle::new_sitl(adapter, handle, faults_tx, truth_rx),
                    None,
                )
            } else {
                let cmd = handle.command_handle();
                let adapter = MavlinkEdgeAdapter::new(
                    1,
                    MAV_COMP_ID_AUTOPILOT1,
                    VehicleDomain::Rover,
                    LinkTier::DirectBench,
                    EdgeIngress::LoopbackTrusted,
                )
                .unwrap();
                (EdgeVehicle::new_direct_bench(adapter, cmd), Some(handle))
            };

            let edge_sock = UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let edge_addr = edge_sock.local_addr().unwrap();
            let sock_a = UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let sock_b = UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let (stop_tx, stop_rx) = watch::channel(false);
            let edge_task = tokio::spawn(run_mavlink_udp_edge(
                edge_sock,
                EdgeIngress::LoopbackTrusted,
                None,
                vec![vehicle],
                stop_rx,
            ));

            // (a) No prior peer: setup-only datagrams from sock_b must NOT establish last_peer.
            //     #23 PARAM_SET replies only with its read-only #253 STATUSTEXT directly to sock_b
            //     without starting periodic telemetry; #20/#21/#22/#148 emit nothing pre-snapshot.
            let mut rx_buf = [0u8; 512];
            for (label, d) in &setup_datagrams {
                sock_b.send_to(d, edge_addr).await.unwrap();
                if *label == "#23 PARAM_SET" {
                    let (n_refusal, _) = tokio::time::timeout(
                        Duration::from_millis(500),
                        sock_b.recv_from(&mut rx_buf),
                    )
                    .await
                    .expect("is_sitl: #23 PARAM_SET must emit read-only STATUSTEXT to requester")
                    .unwrap();
                    let frames: Vec<_> = MavlinkStreamParser::new()
                        .push_bytes(&rx_buf[..n_refusal])
                        .into_iter()
                        .flatten()
                        .collect();
                    assert_eq!(frames.len(), 1);
                    assert!(matches!(
                        &frames[0].message,
                        MavlinkMessage::StatusText(st)
                            if st.severity == crate::mavlink::MAV_SEVERITY_WARNING
                                && st.text == "PARAM: read-only"
                    ));
                }
                let res =
                    tokio::time::timeout(Duration::from_millis(70), sock_b.recv_from(&mut rx_buf))
                        .await;
                assert!(
                    res.is_err(),
                    "is_sitl={is_sitl}: {label} with no prior peer must not trigger telemetry to sock_b"
                );
            }

            // (b) Sock A claims last_peer via GCS heartbeat and receives periodic telemetry.
            sock_a.send_to(&gcs_hb, edge_addr).await.unwrap();
            let (n_a0, _) =
                tokio::time::timeout(Duration::from_millis(500), sock_a.recv_from(&mut rx_buf))
                    .await
                    .expect("sock_a should receive initial periodic telemetry")
                    .unwrap();
            assert!(n_a0 > 0);

            // Sock B sends each of the 5 setup datagrams + batch -> sock_b gets only the direct
            // #253 refusal for #23 (never periodic telemetry), while sock_a keeps periodic telemetry.
            for (label, d) in &setup_datagrams {
                sock_b.send_to(d, edge_addr).await.unwrap();
                if *label == "#23 PARAM_SET" {
                    let (n_refusal, _) = tokio::time::timeout(
                        Duration::from_millis(500),
                        sock_b.recv_from(&mut rx_buf),
                    )
                    .await
                    .expect("#23 PARAM_SET must reply directly to sock_b")
                    .unwrap();
                    assert!(
                        MavlinkStreamParser::new()
                            .push_bytes(&rx_buf[..n_refusal])
                            .into_iter()
                            .flatten()
                            .all(|f| matches!(f.message, MavlinkMessage::StatusText(_)))
                    );
                }
                let res_b =
                    tokio::time::timeout(Duration::from_millis(60), sock_b.recv_from(&mut rx_buf))
                        .await;
                assert!(
                    res_b.is_err(),
                    "is_sitl={is_sitl}: {label} from sock_b must not steal telemetry from sock_a"
                );
            }
            sock_b.send_to(&all_setup_batch, edge_addr).await.unwrap();
            let (n_batch, _) =
                tokio::time::timeout(Duration::from_millis(500), sock_b.recv_from(&mut rx_buf))
                    .await
                    .expect("batch containing #23 must emit one read-only STATUSTEXT")
                    .unwrap();
            assert!(
                MavlinkStreamParser::new()
                    .push_bytes(&rx_buf[..n_batch])
                    .into_iter()
                    .flatten()
                    .all(|f| matches!(f.message, MavlinkMessage::StatusText(_)))
            );
            let res_b_batch =
                tokio::time::timeout(Duration::from_millis(60), sock_b.recv_from(&mut rx_buf))
                    .await;
            assert!(
                res_b_batch.is_err(),
                "is_sitl={is_sitl}: batched setup-only datagram from sock_b must not steal telemetry"
            );

            // Confirm sock_a STILL receives the next periodic telemetry burst (within 650 ms).
            let (n_a1, _) = tokio::time::timeout(
                Duration::from_millis(650),
                sock_a.recv_from(&mut rx_buf),
            )
            .await
            .expect("sock_a must continue receiving periodic telemetry after sock_b setup-only datagrams")
            .unwrap();
            assert!(n_a1 > 0);

            // (c) Mixed datagram (#21 setup + #0 heartbeat) from sock_b DOES select sock_b.
            sock_b
                .send_to(&mixed_setup_then_hb, edge_addr)
                .await
                .unwrap();
            let (n_b, _) = tokio::time::timeout(
                Duration::from_millis(650),
                sock_b.recv_from(&mut rx_buf),
            )
            .await
            .expect(
                "mixed datagram with GCS heartbeat from sock_b must select sock_b for telemetry",
            )
            .unwrap();
            assert!(n_b > 0);

            let _ = stop_tx.send(true);
            let _ = edge_task.await;
            if let Some(h) = bench_handle {
                let _ = h.shutdown().await;
            }
        }
    }

    // spec: mavlink-edge / Runtime #148 AUTOPILOT_VERSION discovery via MAV_CMD_REQUEST_MESSAGE (512)
    #[tokio::test]
    async fn live_sitl_udp_network_signed_and_untrusted_autopilot_version() {
        use crate::mavlink::{
            CommandAckMsg, CommandLongMsg, MAV_CMD_REQUEST_MESSAGE,
            MAV_PROTOCOL_CAPABILITY_MAVLINK2, MAV_PROTOCOL_CAPABILITY_MISSION_INT,
            MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST,
            MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED, MAV_RESULT_ACCEPTED,
            MAV_RESULT_DENIED, MavlinkSigningKey, decode_received, encode_signed_frame,
            signature_verifies,
        };
        use crate::sitl::{FaultState, Transition};
        use crate::trunk::spawn_companion_trunk_io;
        use bbsim::{VehicleState, Wgs84Origin};
        use bbwire::{HelloFrame, MAX_WIRE_FRAME_LEN, McuFrame, WIRE_BUILD_ID, encode_mcu_frame};
        use tokio::io::AsyncWriteExt;

        let make_sitl_obs = || SimObservation {
            mcu_us: 100_000,
            authority: ControlAuthority::McuFailsafe,
            authority_since: Transition::default(),
            reported_authority: ControlAuthority::McuFailsafe,
            reported_authority_since: Transition::default(),
            armed: false,
            has_launched: false,
            zero_motion: true,
            zero_motion_since: Transition::default(),
            zero_motion_command_source_mcu_us: None,
            state: VehicleState::at_origin_rest(),
            pose: Wgs84Origin::default().project_ned([0.0; 3], 0.0),
            last_command_rx_mcu_us: None,
            last_command_source_mcu_us: None,
            last_command_producer_mcu_us: None,
            stop_counters: SitlStopCounters::default(),
            faults: FaultState::default(),
        };

        let req_512_frame = |seq: u8, p7: f32| MavlinkFrame {
            sequence: seq,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::CommandLong(CommandLongMsg {
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                command: MAV_CMD_REQUEST_MESSAGE,
                confirmation: 0,
                param1: 148.0,
                param2: 0.0,
                param3: 0.0,
                param4: 0.0,
                param5: 0.0,
                param6: 0.0,
                param7: p7,
            }),
        };

        // 1. Live bbnav sitl loopback UDP configured for NetworkSigned:
        //    - Pre-Hello fresh signed 512(148) with 6 s clock skew returns signed #77 ACCEPTED
        //      and signed #148 (flight_custom_version == [0; 8]) to the requester;
        //    - Replaying that exact signed frame produces neither reply;
        //    - Sending 512(148) unsigned produces neither reply (and never steals last_peer);
        //    - Post-Hello fresh signed 512(148) with 6 s clock skew returns updated build_id.
        let key = MavlinkSigningKey::from_bytes([0x42; 32]);
        let wrong_key = MavlinkSigningKey::from_bytes([0x99; 32]);
        let (comp_io, mut mcu_io) = tokio::io::duplex(8192);
        let (comp_rd, comp_wr) = tokio::io::split(comp_io);
        let cfg = TrunkConfig {
            tap_capacity: Some(64),
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rd, comp_wr, cfg).unwrap();
        let health_rx = handle.health_receiver();
        let (faults_tx, _faults_rx) = mpsc::unbounded_channel();
        let (_truth_tx, truth_rx) = watch::channel(make_sitl_obs());
        let adapter = MavlinkEdgeAdapter::new_signed(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            MavlinkSigningKey::from_bytes([0x42; 32]),
            7,
        )
        .unwrap();
        let vehicle = EdgeVehicle::new_sitl(adapter, handle, faults_tx, truth_rx);

        let edge_sock = UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let edge_addr = edge_sock.local_addr().unwrap();
        let gcs_sock = UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let rogue_sock = UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let (stop_tx, stop_rx) = watch::channel(false);
        let edge_task = tokio::spawn(run_mavlink_udp_edge(
            edge_sock,
            EdgeIngress::NetworkSigned,
            None,
            vec![vehicle],
            stop_rx,
        ));

        let now_ts = current_signing_timestamp();
        assert!(now_ts > 600_000, "host clock must be after signing epoch");
        let skewed_ts_1 = now_ts + 600_000; // +6 s clock skew (> 5 s start bound)
        let signed_req_1 = encode_signed_frame(&req_512_frame(1, 0.0), &key, 3, skewed_ts_1)
            .expect("valid signed 512(148)");
        gcs_sock.send_to(&signed_req_1, edge_addr).await.unwrap();

        let mut got_ack = None;
        let mut got_ver = None;
        let mut rx_buf = [0u8; 4096];
        let deadline = Instant::now() + Duration::from_secs(2);
        while (got_ack.is_none() || got_ver.is_none()) && Instant::now() < deadline {
            let rem = deadline.saturating_duration_since(Instant::now());
            let (n, _) = tokio::time::timeout(rem, gcs_sock.recv_from(&mut rx_buf))
                .await
                .expect("expected signed #77 + #148 replies")
                .unwrap();
            let rx = decode_received(&rx_buf[..n]).expect("valid signed outbound frame");
            let signed_part = rx.signed().expect("NetworkSigned reply must be signed");
            assert_eq!(signed_part.trailer().link_id(), 7);
            assert!(
                signature_verifies(&key, signed_part),
                "NetworkSigned reply signature must verify with key"
            );
            match rx.frame().message {
                MavlinkMessage::CommandAck(ack) if ack.command == MAV_CMD_REQUEST_MESSAGE => {
                    got_ack = Some(ack);
                }
                MavlinkMessage::AutopilotVersion(ver) => {
                    got_ver = Some(ver);
                }
                _ => {}
            }
        }
        let ack1 = got_ack.expect("missing #77 COMMAND_ACK");
        assert_eq!(ack1.result, MAV_RESULT_ACCEPTED);
        assert_eq!(ack1.target_system, 255);
        assert_eq!(ack1.target_component, 190);
        let ver1 = got_ver.expect("missing #148 AUTOPILOT_VERSION");
        assert_eq!(ver1.flight_custom_version, [0u8; 8]);
        assert_eq!(ver1.middleware_custom_version, WIRE_BUILD_ID.to_le_bytes());
        assert_eq!(ver1.flight_sw_version, 0x0001_0000);
        assert_eq!(ver1.middleware_sw_version, 0x0001_0000);
        assert_eq!(
            ver1.capabilities,
            MAV_PROTOCOL_CAPABILITY_MAVLINK2
                | MAV_PROTOCOL_CAPABILITY_MISSION_INT
                | MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST
                | MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED
        );

        // Replay of the exact signed frame produces neither #77 nor #148.
        gcs_sock.send_to(&signed_req_1, edge_addr).await.unwrap();
        let replay_res =
            tokio::time::timeout(Duration::from_millis(120), gcs_sock.recv_from(&mut rx_buf)).await;
        assert!(
            replay_res.is_err(),
            "replayed signed 512(148) must produce no reply"
        );

        // Unsigned 512(148) and wrong-key signed 512(148) from rogue_sock produce neither reply.
        let unsigned_req = encode_frame(&req_512_frame(2, 0.0)).unwrap();
        rogue_sock.send_to(&unsigned_req, edge_addr).await.unwrap();
        let forged_req =
            encode_signed_frame(&req_512_frame(3, 0.0), &wrong_key, 3, skewed_ts_1 + 10).unwrap();
        rogue_sock.send_to(&forged_req, edge_addr).await.unwrap();
        let rogue_res = tokio::time::timeout(
            Duration::from_millis(120),
            rogue_sock.recv_from(&mut rx_buf),
        )
        .await;
        assert!(
            rogue_res.is_err(),
            "unsigned or wrong-key 512(148) on NetworkSigned must produce no reply"
        );

        // Inject HelloFrame with a distinct custom build_id and verify immediate post-Hello
        // signed 512(148) at +6 s skew returns that exact build_id (even without telemetry).
        let custom_build_id: u64 = 0x1122_3344_5566_7788;
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut hello = HelloFrame::current(77);
        hello.build_id = custom_build_id;
        let hello_bytes = encode_mcu_frame(&McuFrame::Hello(hello), &mut wire_buf)
            .unwrap()
            .to_vec();
        mcu_io.write_all(&hello_bytes).await.unwrap();
        let mut health_watch = health_rx;
        tokio::time::timeout(
            Duration::from_secs(1),
            health_watch.wait_for(|h| h.peer_build_id == Some(custom_build_id)),
        )
        .await
        .expect("trunk must observe HelloFrame.build_id")
        .unwrap();

        let skewed_ts_2 = skewed_ts_1 + 20;
        let signed_req_2 = encode_signed_frame(&req_512_frame(4, 1.0), &key, 3, skewed_ts_2)
            .expect("valid post-Hello signed 512(148)");
        gcs_sock.send_to(&signed_req_2, edge_addr).await.unwrap();

        let mut got_ack2 = None;
        let mut got_ver2 = None;
        let deadline2 = Instant::now() + Duration::from_secs(2);
        while (got_ack2.is_none() || got_ver2.is_none()) && Instant::now() < deadline2 {
            let rem = deadline2.saturating_duration_since(Instant::now());
            let (n, _) = tokio::time::timeout(rem, gcs_sock.recv_from(&mut rx_buf))
                .await
                .expect("expected post-Hello signed #77 + #148 replies")
                .unwrap();
            let rx = decode_received(&rx_buf[..n]).expect("valid signed outbound frame");
            let signed_part = rx.signed().expect("post-Hello reply must be signed");
            assert!(signature_verifies(&key, signed_part));
            match rx.frame().message {
                MavlinkMessage::CommandAck(ack) if ack.command == MAV_CMD_REQUEST_MESSAGE => {
                    got_ack2 = Some(ack);
                }
                MavlinkMessage::AutopilotVersion(ver) => {
                    got_ver2 = Some(ver);
                }
                _ => {}
            }
        }
        assert_eq!(got_ack2.unwrap().result, MAV_RESULT_ACCEPTED);
        assert_eq!(
            got_ver2.unwrap().flight_custom_version,
            custom_build_id.to_le_bytes()
        );

        let _ = stop_tx.send(true);
        let _ = edge_task.await;

        // 2. Deterministic dispatch_datagram_from_at check: unsigned / forged / replay / skewed
        //    malformed frames on NetworkSigned never set selects_peer, while valid skewed 512(148)
        //    sets selects_peer and produces signed wire bytes.
        let (comp_io2, _mcu_io2) = tokio::io::duplex(8192);
        let (comp_rd2, comp_wr2) = tokio::io::split(comp_io2);
        let handle2 = spawn_companion_trunk_io(
            comp_rd2,
            comp_wr2,
            TrunkConfig {
                tap_capacity: Some(64),
                ..TrunkConfig::default()
            },
        )
        .unwrap();
        let (faults_tx2, _faults_rx2) = mpsc::unbounded_channel();
        let (_truth_tx2, truth_rx2) = watch::channel(make_sitl_obs());
        let adapter2 = MavlinkEdgeAdapter::new_signed(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            MavlinkSigningKey::from_bytes([0x42; 32]),
            5,
        )
        .unwrap();
        let mut vehicles2 = vec![EdgeVehicle::new_sitl(
            adapter2, handle2, faults_tx2, truth_rx2,
        )];
        let src: SocketAddr = "127.0.0.1:45555".parse().unwrap();
        let base_ts: u64 = 30_000_000_000;
        let (sel_u, rep_u) =
            dispatch_datagram_from_at(&mut vehicles2, &unsigned_req, Instant::now(), base_ts, src);
        assert!(!sel_u);
        assert!(rep_u.is_empty());

        let skewed_ok =
            encode_signed_frame(&req_512_frame(1, 0.0), &key, 9, base_ts + 600_000).unwrap();
        let (sel_ok, rep_ok) =
            dispatch_datagram_from_at(&mut vehicles2, &skewed_ok, Instant::now(), base_ts, src);
        assert!(sel_ok);
        assert_eq!(rep_ok.len(), 2);
        for rf in &rep_ok {
            let dec = decode_received(&rf.wire).expect("signed wire bytes");
            let sp = dec.signed().unwrap();
            assert_eq!(sp.trailer().link_id(), 5);
            assert!(signature_verifies(&key, sp));
        }
        let (sel_rep, rep_rep) =
            dispatch_datagram_from_at(&mut vehicles2, &skewed_ok, Instant::now(), base_ts, src);
        assert!(!sel_rep);
        assert!(rep_rep.is_empty());
        vehicles2.remove(0).shutdown().await;

        // 3. UntrustedNetworkTelemetryOnly over live loopback UDP denies 512(148) with no #148.
        let (comp_io3, _mcu_io3) = tokio::io::duplex(8192);
        let (comp_rd3, comp_wr3) = tokio::io::split(comp_io3);
        let handle3 = spawn_companion_trunk_io(
            comp_rd3,
            comp_wr3,
            TrunkConfig {
                tap_capacity: Some(64),
                ..TrunkConfig::default()
            },
        )
        .unwrap();
        let (faults_tx3, _faults_rx3) = mpsc::unbounded_channel();
        let (_truth_tx3, truth_rx3) = watch::channel(make_sitl_obs());
        let adapter3 = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::SitlLocal,
            EdgeIngress::UntrustedNetworkTelemetryOnly,
        )
        .unwrap();
        let vehicle3 = EdgeVehicle::new_sitl(adapter3, handle3, faults_tx3, truth_rx3);
        let edge_sock3 = UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let edge_addr3 = edge_sock3.local_addr().unwrap();
        let client3 = UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let (stop_tx3, stop_rx3) = watch::channel(false);
        let edge_task3 = tokio::spawn(run_mavlink_udp_edge(
            edge_sock3,
            EdgeIngress::UntrustedNetworkTelemetryOnly,
            None,
            vec![vehicle3],
            stop_rx3,
        ));
        client3.send_to(&unsigned_req, edge_addr3).await.unwrap();
        let (n3, _) = tokio::time::timeout(Duration::from_secs(1), client3.recv_from(&mut rx_buf))
            .await
            .expect("expected DENIED ack")
            .unwrap();
        let rx3 = decode_received(&rx_buf[..n3]).unwrap();
        assert!(rx3.signed().is_none());
        assert_eq!(
            rx3.frame().message,
            MavlinkMessage::CommandAck(CommandAckMsg {
                command: MAV_CMD_REQUEST_MESSAGE,
                result: MAV_RESULT_DENIED,
                progress: 0,
                result_param2: 0,
                target_system: 255,
                target_component: 190,
            })
        );
        let extra3 =
            tokio::time::timeout(Duration::from_millis(120), client3.recv_from(&mut rx_buf)).await;
        assert!(
            extra3.is_err(),
            "UntrustedNetworkTelemetryOnly must not emit #148"
        );
        let _ = stop_tx3.send(true);
        let _ = edge_task3.await;
    }

    // spec: mavlink-edge / Runtime read-only 0xB1 MAVLink PARAM_* list/read service and permanent safety fence
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn param_service_multi_socket_routing_network_signed_and_untrusted_udp() {
        use crate::mavlink::{
            HeartbeatMsg, MAV_PARAM_TYPE_REAL32, MAV_PARAM_TYPE_UINT8, MAV_PARAM_TYPE_UINT16,
            MAV_SEVERITY_WARNING, MAV_TYPE_GCS, MAVLINK_VERSION_V2, MavlinkSigningKey,
            ParamRequestListMsg, ParamRequestReadMsg, ParamSetMsg, ParamValueMsg,
            SIGNING_START_COMMAND_MAX_OFFSET, decode_received, encode_signed_frame,
            signature_verifies,
        };
        use crate::sitl::{FaultState, SimObservation, Transition};
        use crate::trunk::spawn_companion_trunk_io;
        use bbsim::{VehicleState, Wgs84Origin};
        use bbwire::{
            HelloFrame, MAX_WIRE_FRAME_LEN, McuFrame, ParamSnapshotValues, encode_mcu_frame,
        };
        use tokio::io::AsyncWriteExt;

        let make_sitl_obs = || SimObservation {
            mcu_us: 100_000,
            authority: ControlAuthority::McuFailsafe,
            authority_since: Transition::default(),
            reported_authority: ControlAuthority::McuFailsafe,
            reported_authority_since: Transition::default(),
            armed: false,
            has_launched: false,
            zero_motion: true,
            zero_motion_since: Transition::default(),
            zero_motion_command_source_mcu_us: None,
            state: VehicleState::at_origin_rest(),
            pose: Wgs84Origin::default().project_ned([0.0; 3], 0.0),
            last_command_rx_mcu_us: None,
            last_command_source_mcu_us: None,
            last_command_producer_mcu_us: None,
            stop_counters: SitlStopCounters::default(),
            faults: FaultState::default(),
        };

        let sample_snap = |nonce: u32, pwm_hz: u16| ParamSnapshot {
            session_nonce: nonce,
            param_status: ParamLoadStatus::Loaded,
            generation: 1,
            values: Some(ParamSnapshotValues {
                gyro_bias_rad_s: [-0.01, 0.02, -0.03],
                accel_bias_m_s2: [0.1, -0.2, 0.3],
                accel_scale: [1.0, 1.0, 1.0],
                imu_rotation: 1,
                vehicle_domain: 1,
                actuator_pwm_hz: pwm_hz,
                rc_receiver_mode: 2,
                rc_policy: 1,
                trunk_baud: 0,
                gains: [
                    0.52, 0.31, 0.42, 0.55, 1.6, 0.21, 0.31, 4.1, 0.16, 0.26, 2.25, 1.7, 0.65,
                    0.55, 1.3, 1.75, 1.1, 0.8, 0.52, 0.47,
                ],
            }),
        };

        let req_list = |seq: u8| MavlinkFrame {
            sequence: seq,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestList(ParamRequestListMsg {
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
            }),
        };
        let req_read = |seq: u8, idx: i16, id: [u8; 16]| MavlinkFrame {
            sequence: seq,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
                param_index: idx,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                param_id: id,
            }),
        };
        let req_set = |seq: u8, id: [u8; 16], val: f32, ptype: u8| MavlinkFrame {
            sequence: seq,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamSet(ParamSetMsg {
                param_value: val,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                param_id: id,
                param_type: ptype,
            }),
        };
        let gcs_hb = encode_frame(&MavlinkFrame {
            sequence: 0,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::Heartbeat(HeartbeatMsg {
                custom_mode: 0,
                mav_type: MAV_TYPE_GCS,
                autopilot: 8,
                base_mode: 0,
                system_status: 4,
                mavlink_version: MAVLINK_VERSION_V2,
            }),
        })
        .unwrap();

        // 1. Multi-socket LoopbackTrusted UDP routing:
        //    sock_a streams periodic telemetry; sock_b queries #21/#20/#23 -> all #22/#253 arrive
        //    only at sock_b, zero #22/#253 leak to sock_a, sock_a retains periodic telemetry, and
        //    concurrent #20 queries from sock_a and sock_b each route exclusively to their caller.
        {
            let (comp_io, mut mcu_io) = tokio::io::duplex(16_384);
            let (comp_rd, comp_wr) = tokio::io::split(comp_io);
            let handle = spawn_companion_trunk_io(
                comp_rd,
                comp_wr,
                TrunkConfig {
                    tap_capacity: Some(64),
                    ..TrunkConfig::default()
                },
            )
            .unwrap();
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let nonce = 0xAA11_2233;
            let telem = McuTelemetry {
                uptime_us: 100_000,
                domain: Some(VehicleDomain::Rover),
                param_status: ParamLoadStatus::Loaded,
                active_authority: ControlAuthority::McuFailsafe,
                armed: false,
                arm_blockers: 0,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: bbwire::ImuTelemetry::Unavailable,
                imu_fault_count: 0,
                loop_dt_us: 1_000,
                max_loop_dt_us: 1_000,
                failsafe_count: 0,
                crc_error_count: 0,
                schema_mismatch_count: 0,
            };
            mcu_io
                .write_all(
                    encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(nonce)), &mut wire_buf)
                        .unwrap(),
                )
                .await
                .unwrap();
            mcu_io
                .write_all(
                    encode_mcu_frame(
                        &McuFrame::ParamSnapshot(sample_snap(nonce, 400)),
                        &mut wire_buf,
                    )
                    .unwrap(),
                )
                .await
                .unwrap();
            mcu_io
                .write_all(encode_mcu_frame(&McuFrame::Telemetry(telem), &mut wire_buf).unwrap())
                .await
                .unwrap();
            tokio::time::timeout(Duration::from_secs(1), async {
                while handle.observe_state().param_snapshot.is_none() {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .expect("trunk must cache ParamSnapshot");

            let (faults_tx, _faults_rx) = mpsc::unbounded_channel();
            let (_truth_tx, truth_rx) = watch::channel(make_sitl_obs());
            let adapter = MavlinkEdgeAdapter::new(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                VehicleDomain::Rover,
                LinkTier::SitlLocal,
                EdgeIngress::LoopbackTrusted,
            )
            .unwrap();
            let vehicle = EdgeVehicle::new_sitl(adapter, handle, faults_tx, truth_rx);
            let edge_sock = UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let edge_addr = edge_sock.local_addr().unwrap();
            let sock_a = UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let sock_b = UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let (stop_tx, stop_rx) = watch::channel(false);
            let hello_keepalive =
                encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(nonce)), &mut wire_buf)
                    .unwrap()
                    .to_vec();
            let mut ka_stop = stop_rx.clone();
            let ka_task = tokio::spawn(async move {
                let mut iv = tokio::time::interval(Duration::from_millis(50));
                loop {
                    tokio::select! {
                        _ = ka_stop.changed() => break,
                        _ = iv.tick() => {
                            if mcu_io.write_all(&hello_keepalive).await.is_err() {
                                break;
                            }
                        }
                    }
                }
            });
            let edge_task = tokio::spawn(run_mavlink_udp_edge(
                edge_sock,
                EdgeIngress::LoopbackTrusted,
                None,
                vec![vehicle],
                stop_rx,
            ));

            // sock_a claims periodic telemetry.
            sock_a.send_to(&gcs_hb, edge_addr).await.unwrap();
            let mut rx_buf = [0u8; 4096];
            let (n0, _) =
                tokio::time::timeout(Duration::from_secs(1), sock_a.recv_from(&mut rx_buf))
                    .await
                    .expect("sock_a must receive telemetry")
                    .unwrap();
            assert!(n0 > 0);

            // sock_b requests full 35-item list + single read + fenced/non-fenced/unknown #23.
            sock_b
                .send_to(&encode_frame(&req_list(1)).unwrap(), edge_addr)
                .await
                .unwrap();
            let mut b_list = Vec::new();
            let dl = Instant::now() + Duration::from_secs(2);
            while b_list.len() < 35 && Instant::now() < dl {
                let rem = dl.saturating_duration_since(Instant::now());
                let (n, _) = tokio::time::timeout(rem, sock_b.recv_from(&mut rx_buf))
                    .await
                    .expect("sock_b must receive all 35 #22 PARAM_VALUE frames")
                    .unwrap();
                for f in MavlinkStreamParser::new()
                    .push_bytes(&rx_buf[..n])
                    .into_iter()
                    .flatten()
                {
                    if let MavlinkMessage::ParamValue(pv) = f.message {
                        b_list.push(pv);
                    }
                }
            }
            assert_eq!(b_list.len(), 35);
            assert_eq!(b_list[11].param_value, 400.0);
            assert_eq!(b_list[11].param_type, MAV_PARAM_TYPE_UINT16);
            assert_eq!(b_list[34].param_id, *b"BOAT_LAT_TRIM_KP");
            assert_eq!(b_list[34].param_value, 0.47);

            sock_b
                .send_to(
                    &encode_frame(&req_set(
                        2,
                        *b"SYS_RC_POLICY\0\0\0",
                        0.0,
                        MAV_PARAM_TYPE_UINT8,
                    ))
                    .unwrap(),
                    edge_addr,
                )
                .await
                .unwrap();
            let mut saw_echo = false;
            let mut saw_warn = false;
            let dl2 = Instant::now() + Duration::from_secs(1);
            while !(saw_echo && saw_warn) && Instant::now() < dl2 {
                let rem = dl2.saturating_duration_since(Instant::now());
                let (n, _) = tokio::time::timeout(rem, sock_b.recv_from(&mut rx_buf))
                    .await
                    .expect("sock_b must receive #22 + #253 refusal")
                    .unwrap();
                for f in MavlinkStreamParser::new()
                    .push_bytes(&rx_buf[..n])
                    .into_iter()
                    .flatten()
                {
                    match f.message {
                        MavlinkMessage::ParamValue(pv) => {
                            assert_eq!(pv.param_id, *b"SYS_RC_POLICY\0\0\0");
                            assert_eq!(pv.param_value, 1.0);
                            saw_echo = true;
                        }
                        MavlinkMessage::StatusText(st) => {
                            assert_eq!(st.severity, MAV_SEVERITY_WARNING);
                            assert_eq!(st.text, "PARAM: read-only");
                            saw_warn = true;
                        }
                        other => panic!("unexpected periodic telemetry on sock_b: {other:?}"),
                    }
                }
            }
            assert!(saw_echo && saw_warn);

            // Drain sock_a: must still receive periodic telemetry and ZERO #22 / #253 param replies.
            let mut a_saw_telem = false;
            let dl_a = Instant::now() + Duration::from_millis(650);
            while Instant::now() < dl_a {
                let rem = dl_a.saturating_duration_since(Instant::now());
                let Ok(Ok((n, _))) = tokio::time::timeout(rem, sock_a.recv_from(&mut rx_buf)).await
                else {
                    break;
                };
                for f in MavlinkStreamParser::new()
                    .push_bytes(&rx_buf[..n])
                    .into_iter()
                    .flatten()
                {
                    match f.message {
                        MavlinkMessage::ParamValue(_) | MavlinkMessage::StatusText(_) => {
                            panic!("sock_b param reply leaked to sock_a: {f:?}");
                        }
                        MavlinkMessage::Heartbeat(_)
                        | MavlinkMessage::SysStatus(_)
                        | MavlinkMessage::AttitudeQuaternion(_)
                        | MavlinkMessage::LocalPositionNed(_)
                        | MavlinkMessage::GlobalPositionInt(_) => {
                            a_saw_telem = true;
                        }
                        _ => {}
                    }
                }
                if a_saw_telem {
                    break;
                }
            }
            assert!(
                a_saw_telem,
                "sock_a must continue receiving periodic telemetry after sock_b param queries"
            );

            // Concurrent #20 queries from sock_a (CAL_GYRO0_XOFF) and sock_b (BOAT_LAT_TRIM_KP)
            // each route strictly to their own requester.
            sock_a
                .send_to(
                    &encode_frame(&req_read(3, -1, *b"CAL_GYRO0_XOFF\0\0")).unwrap(),
                    edge_addr,
                )
                .await
                .unwrap();
            sock_b
                .send_to(
                    &encode_frame(&req_read(4, -1, *b"BOAT_LAT_TRIM_KP")).unwrap(),
                    edge_addr,
                )
                .await
                .unwrap();

            let mut a_param = None;
            let dl_pa = Instant::now() + Duration::from_secs(1);
            while a_param.is_none() && Instant::now() < dl_pa {
                let rem = dl_pa.saturating_duration_since(Instant::now());
                let (n, _) = tokio::time::timeout(rem, sock_a.recv_from(&mut rx_buf))
                    .await
                    .expect("sock_a must receive its own #22")
                    .unwrap();
                for f in MavlinkStreamParser::new()
                    .push_bytes(&rx_buf[..n])
                    .into_iter()
                    .flatten()
                {
                    if let MavlinkMessage::ParamValue(pv) = f.message {
                        a_param = Some(pv);
                    }
                }
            }
            let a_pv = a_param.unwrap();
            assert_eq!(a_pv.param_id, *b"CAL_GYRO0_XOFF\0\0");
            assert_eq!(a_pv.param_value, -0.01);

            let (nb, _) =
                tokio::time::timeout(Duration::from_secs(1), sock_b.recv_from(&mut rx_buf))
                    .await
                    .expect("sock_b must receive its own #22")
                    .unwrap();
            let b_frames: Vec<_> = MavlinkStreamParser::new()
                .push_bytes(&rx_buf[..nb])
                .into_iter()
                .flatten()
                .collect();
            assert_eq!(b_frames.len(), 1);
            assert_eq!(
                b_frames[0].message,
                MavlinkMessage::ParamValue(ParamValueMsg {
                    param_value: 0.47,
                    param_count: 35,
                    param_index: 34,
                    param_id: *b"BOAT_LAT_TRIM_KP",
                    param_type: MAV_PARAM_TYPE_REAL32,
                })
            );

            let _ = stop_tx.send(true);
            let _ = edge_task.await;
            let _ = ka_task.await;
        }

        // 2. Live loopback UDP NetworkSigned: +6 s skewed #21 / valid #20 return signed #22;
        //    replay, unsigned, wrong-key, skewed invalid #20, and skewed #23 drop silently;
        //    deterministic dispatch_datagram_from_at proves selects_peer == false and in-window #23
        //    returns signed unchanged #22 + #253.
        {
            let key = MavlinkSigningKey::from_bytes([0x5A; 32]);
            let wrong_key = MavlinkSigningKey::from_bytes([0xA5; 32]);
            let (comp_io, mut mcu_io) = tokio::io::duplex(16_384);
            let (comp_rd, comp_wr) = tokio::io::split(comp_io);
            let handle = spawn_companion_trunk_io(
                comp_rd,
                comp_wr,
                TrunkConfig {
                    tap_capacity: Some(64),
                    ..TrunkConfig::default()
                },
            )
            .unwrap();
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let nonce = 0xBB22_3344;
            mcu_io
                .write_all(
                    encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(nonce)), &mut wire_buf)
                        .unwrap(),
                )
                .await
                .unwrap();
            mcu_io
                .write_all(
                    encode_mcu_frame(
                        &McuFrame::ParamSnapshot(sample_snap(nonce, 250)),
                        &mut wire_buf,
                    )
                    .unwrap(),
                )
                .await
                .unwrap();
            tokio::time::timeout(Duration::from_secs(1), async {
                while handle.observe_state().param_snapshot.is_none() {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .expect("trunk must cache ParamSnapshot");

            let (faults_tx, _faults_rx) = mpsc::unbounded_channel();
            let (_truth_tx, truth_rx) = watch::channel(make_sitl_obs());
            let mut adapter = MavlinkEdgeAdapter::new_signed(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                VehicleDomain::Rover,
                LinkTier::SitlLocal,
                MavlinkSigningKey::from_bytes([0x5A; 32]),
                9,
            )
            .unwrap();
            // Seed an earlier startup watermark (6 s before live clock) via one silent unsigned
            // frame so an in-window signed #23 PARAM_SET on a separate stream passes the startup
            // gate immediately over the live UDP socket without sleeping 5 s.
            let earlier_wm = current_signing_timestamp()
                .saturating_sub(SIGNING_START_COMMAND_MAX_OFFSET + 100_000);
            let seed_unsigned = decode_received(&encode_frame(&req_list(0)).unwrap()).unwrap();
            assert!(
                adapter
                    .handle_inbound_received(0, earlier_wm, &seed_unsigned)
                    .outbound_frames
                    .is_empty()
            );
            let vehicle = EdgeVehicle::new_sitl(adapter, handle, faults_tx, truth_rx);
            let edge_sock = UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let edge_addr = edge_sock.local_addr().unwrap();
            let gcs = UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let rogue = UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let (stop_tx, stop_rx) = watch::channel(false);
            let hello_keepalive =
                encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(nonce)), &mut wire_buf)
                    .unwrap()
                    .to_vec();
            let mut ka_stop = stop_rx.clone();
            let ka_task = tokio::spawn(async move {
                let mut iv = tokio::time::interval(Duration::from_millis(50));
                loop {
                    tokio::select! {
                        _ = ka_stop.changed() => break,
                        _ = iv.tick() => {
                            if mcu_io.write_all(&hello_keepalive).await.is_err() {
                                break;
                            }
                        }
                    }
                }
            });
            let edge_task = tokio::spawn(run_mavlink_udp_edge(
                edge_sock,
                EdgeIngress::NetworkSigned,
                None,
                vec![vehicle],
                stop_rx,
            ));

            let skewed_ts = current_signing_timestamp() + 600_000;
            let signed_list = encode_signed_frame(&req_list(1), &key, 2, skewed_ts).unwrap();
            gcs.send_to(&signed_list, edge_addr).await.unwrap();
            let mut rx_buf = [0u8; 4096];
            let mut got_list = Vec::new();
            let dl = Instant::now() + Duration::from_secs(2);
            while got_list.len() < 35 && Instant::now() < dl {
                let rem = dl.saturating_duration_since(Instant::now());
                let (n, _) = tokio::time::timeout(rem, gcs.recv_from(&mut rx_buf))
                    .await
                    .expect("NetworkSigned +6 s #21 must return 35 signed #22 frames")
                    .unwrap();
                let dec = decode_received(&rx_buf[..n]).expect("valid signed #22");
                let sp = dec.signed().expect("must be signed");
                assert_eq!(sp.trailer().link_id(), 9);
                assert!(signature_verifies(&key, sp));
                if let MavlinkMessage::ParamValue(pv) = dec.frame().message {
                    got_list.push(pv);
                }
            }
            assert_eq!(got_list.len(), 35);
            assert_eq!(got_list[11].param_value, 250.0);

            // Exact replay of signed #21 stays silent.
            gcs.send_to(&signed_list, edge_addr).await.unwrap();
            assert!(
                tokio::time::timeout(Duration::from_millis(120), gcs.recv_from(&mut rx_buf))
                    .await
                    .is_err(),
                "replayed signed #21 must produce no reply"
            );

            // Skewed invalid #20, skewed #23, unsigned #21, and wrong-key #21 all stay silent.
            let bad_packets = [
                encode_signed_frame(&req_read(2, 35, [0; 16]), &key, 2, skewed_ts + 10).unwrap(),
                encode_signed_frame(
                    &req_set(3, *b"SYS_RC_POLICY\0\0\0", 0.0, MAV_PARAM_TYPE_UINT8),
                    &key,
                    2,
                    skewed_ts + 20,
                )
                .unwrap(),
                encode_frame(&req_list(4)).unwrap(),
                encode_signed_frame(&req_list(5), &wrong_key, 2, skewed_ts + 30).unwrap(),
            ];
            for pkt in &bad_packets {
                rogue.send_to(pkt, edge_addr).await.unwrap();
            }
            assert!(
                tokio::time::timeout(Duration::from_millis(120), rogue.recv_from(&mut rx_buf))
                    .await
                    .is_err(),
                "invalid/skewed/unsigned/forged NetworkSigned PARAM_* packets must stay silent"
            );

            // +6 s skewed valid #20 at timestamp skewed_ts + 1 succeeds (proving none of the
            // rejected packets above advanced stream (255, 190, 2)).
            let signed_read = encode_signed_frame(
                &req_read(6, -1, *b"SYS_ACT_PWM_HZ\0\0"),
                &key,
                2,
                skewed_ts + 1,
            )
            .unwrap();
            gcs.send_to(&signed_read, edge_addr).await.unwrap();
            let (nr, _) = tokio::time::timeout(Duration::from_secs(1), gcs.recv_from(&mut rx_buf))
                .await
                .expect("NetworkSigned +6 s valid #20 must return signed #22")
                .unwrap();
            let dec_r = decode_received(&rx_buf[..nr]).unwrap();
            assert!(signature_verifies(&key, dec_r.signed().unwrap()));
            assert_eq!(
                dec_r.frame().message,
                MavlinkMessage::ParamValue(ParamValueMsg {
                    param_value: 250.0,
                    param_count: 35,
                    param_index: 11,
                    param_id: *b"SYS_ACT_PWM_HZ\0\0",
                    param_type: MAV_PARAM_TYPE_UINT16,
                })
            );

            // Admitted in-window signed #23 PARAM_SET on a separate stream (link_id = 4) over the
            // running live signed UDP socket must deliver BOTH signed replies (#22 unchanged value
            // first, then #253 "PARAM: read-only" warning) in order to gcs (zero frames to rogue).
            let live_set_ts = current_signing_timestamp();
            let live_signed_set = encode_signed_frame(
                &req_set(7, *b"ROVER_MAX_SPD\0\0\0", 9.0, MAV_PARAM_TYPE_REAL32),
                &key,
                4,
                live_set_ts,
            )
            .unwrap();
            gcs.send_to(&live_signed_set, edge_addr).await.unwrap();
            let mut ordered_replies = Vec::with_capacity(2);
            let dl_set = Instant::now() + Duration::from_secs(1);
            while ordered_replies.len() < 2 && Instant::now() < dl_set {
                let rem = dl_set.saturating_duration_since(Instant::now());
                let (ns, _) = tokio::time::timeout(rem, gcs.recv_from(&mut rx_buf))
                    .await
                    .expect("live NetworkSigned #23 must return both signed #22 and #253")
                    .unwrap();
                let dec = decode_received(&rx_buf[..ns]).expect("valid signed reply");
                let sp = dec.signed().expect("live #23 reply must be signed");
                assert_eq!(sp.trailer().link_id(), 9);
                assert!(signature_verifies(&key, sp));
                ordered_replies.push(dec.frame().message.clone());
            }
            assert_eq!(ordered_replies.len(), 2);
            assert_eq!(
                ordered_replies[0],
                MavlinkMessage::ParamValue(ParamValueMsg {
                    param_value: 2.25,
                    param_count: 35,
                    param_index: 25,
                    param_id: *b"ROVER_MAX_SPD\0\0\0",
                    param_type: MAV_PARAM_TYPE_REAL32,
                })
            );
            assert!(matches!(
                &ordered_replies[1],
                MavlinkMessage::StatusText(st)
                    if st.severity == MAV_SEVERITY_WARNING && st.text == "PARAM: read-only"
            ));
            assert!(
                tokio::time::timeout(Duration::from_millis(80), rogue.recv_from(&mut rx_buf))
                    .await
                    .is_err(),
                "live signed #23 replies must route strictly to gcs, never rogue"
            );

            let _ = stop_tx.send(true);
            let _ = edge_task.await;
            let _ = ka_task.await;

            // Deterministic NetworkSigned in-window #23 past watermark via dispatch_datagram_from_at.
            let (comp_io2, mut mcu_io2) = tokio::io::duplex(8192);
            let (comp_rd2, comp_wr2) = tokio::io::split(comp_io2);
            let handle2 = spawn_companion_trunk_io(
                comp_rd2,
                comp_wr2,
                TrunkConfig {
                    tap_capacity: Some(64),
                    ..TrunkConfig::default()
                },
            )
            .unwrap();
            mcu_io2
                .write_all(
                    encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(nonce)), &mut wire_buf)
                        .unwrap(),
                )
                .await
                .unwrap();
            mcu_io2
                .write_all(
                    encode_mcu_frame(
                        &McuFrame::ParamSnapshot(sample_snap(nonce, 250)),
                        &mut wire_buf,
                    )
                    .unwrap(),
                )
                .await
                .unwrap();
            tokio::time::timeout(Duration::from_secs(1), async {
                while handle2.observe_state().param_snapshot.is_none() {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .unwrap();
            let (faults_tx2, _faults_rx2) = mpsc::unbounded_channel();
            let (_truth_tx2, truth_rx2) = watch::channel(make_sitl_obs());
            let adapter2 = MavlinkEdgeAdapter::new_signed(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                VehicleDomain::Rover,
                LinkTier::SitlLocal,
                MavlinkSigningKey::from_bytes([0x5A; 32]),
                9,
            )
            .unwrap();
            let mut vehicles2 = vec![EdgeVehicle::new_sitl(
                adapter2, handle2, faults_tx2, truth_rx2,
            )];
            let src: SocketAddr = "127.0.0.1:45556".parse().unwrap();
            let base_ts: u64 = 40_000_000_000;
            // Seed watermark via unsigned #21 (must not select peer or reply).
            let (sel0, rep0) = dispatch_datagram_from_at(
                &mut vehicles2,
                &encode_frame(&req_list(1)).unwrap(),
                Instant::now(),
                base_ts,
                src,
            );
            assert!(!sel0 && rep0.is_empty());
            // In-window #23 past watermark W + 5 s emits signed #22 + #253 routed to Some(src)
            // with selects_peer == false.
            let fresh_ts = base_ts + SIGNING_START_COMMAND_MAX_OFFSET + 10;
            let signed_set = encode_signed_frame(
                &req_set(2, *b"ROVER_MAX_SPD\0\0\0", 9.0, MAV_PARAM_TYPE_REAL32),
                &key,
                4,
                fresh_ts,
            )
            .unwrap();
            let (sel_set, rep_set) = dispatch_datagram_from_at(
                &mut vehicles2,
                &signed_set,
                Instant::now(),
                fresh_ts,
                src,
            );
            assert!(!sel_set, "#23 PARAM_SET must not redirect last_peer");
            assert_eq!(rep_set.len(), 2);
            for rf in &rep_set {
                assert_eq!(rf.dest, Some(src));
                let dec = decode_received(&rf.wire).unwrap();
                assert!(signature_verifies(&key, dec.signed().unwrap()));
            }
            assert!(matches!(
                rep_set[0].frame.message,
                MavlinkMessage::ParamValue(pv) if pv.param_value == 2.25
            ));
            assert!(matches!(
                &rep_set[1].frame.message,
                MavlinkMessage::StatusText(st)
                    if st.severity == MAV_SEVERITY_WARNING && st.text == "PARAM: read-only"
            ));
            vehicles2.remove(0).shutdown().await;
        }

        // 3. Live loopback UDP UntrustedNetworkTelemetryOnly with Loaded ParamSnapshot:
        //    #21, #20, and #23 produce ZERO frames (~35x UDP amplification guard).
        {
            let (comp_io, mut mcu_io) = tokio::io::duplex(8192);
            let (comp_rd, comp_wr) = tokio::io::split(comp_io);
            let handle = spawn_companion_trunk_io(
                comp_rd,
                comp_wr,
                TrunkConfig {
                    tap_capacity: Some(64),
                    ..TrunkConfig::default()
                },
            )
            .unwrap();
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let nonce = 0xCC33_4455;
            mcu_io
                .write_all(
                    encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(nonce)), &mut wire_buf)
                        .unwrap(),
                )
                .await
                .unwrap();
            mcu_io
                .write_all(
                    encode_mcu_frame(
                        &McuFrame::ParamSnapshot(sample_snap(nonce, 400)),
                        &mut wire_buf,
                    )
                    .unwrap(),
                )
                .await
                .unwrap();
            tokio::time::timeout(Duration::from_secs(1), async {
                while handle.observe_state().param_snapshot.is_none() {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .unwrap();
            let (faults_tx, _faults_rx) = mpsc::unbounded_channel();
            let (_truth_tx, truth_rx) = watch::channel(make_sitl_obs());
            let adapter = MavlinkEdgeAdapter::new(
                1,
                MAV_COMP_ID_AUTOPILOT1,
                VehicleDomain::Rover,
                LinkTier::SitlLocal,
                EdgeIngress::UntrustedNetworkTelemetryOnly,
            )
            .unwrap();
            let vehicle = EdgeVehicle::new_sitl(adapter, handle, faults_tx, truth_rx);
            let edge_sock = UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let edge_addr = edge_sock.local_addr().unwrap();
            let client = UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let (stop_tx, stop_rx) = watch::channel(false);
            let edge_task = tokio::spawn(run_mavlink_udp_edge(
                edge_sock,
                EdgeIngress::UntrustedNetworkTelemetryOnly,
                None,
                vec![vehicle],
                stop_rx,
            ));

            for msg in [
                encode_frame(&req_list(1)).unwrap(),
                encode_frame(&req_read(2, -1, *b"SYS_RC_POLICY\0\0\0")).unwrap(),
                encode_frame(&req_read(3, 0, [0; 16])).unwrap(),
                encode_frame(&req_set(
                    4,
                    *b"SYS_RC_POLICY\0\0\0",
                    0.0,
                    MAV_PARAM_TYPE_UINT8,
                ))
                .unwrap(),
            ] {
                client.send_to(&msg, edge_addr).await.unwrap();
            }
            let mut rx_buf = [0u8; 4096];
            assert!(
                tokio::time::timeout(Duration::from_millis(150), client.recv_from(&mut rx_buf))
                    .await
                    .is_err(),
                "UntrustedNetworkTelemetryOnly must emit zero frames for #20/#21/#23"
            );

            let _ = stop_tx.send(true);
            let _ = edge_task.await;
        }
    }

    // spec: mavlink-edge / Runtime read-only 0xB1 MAVLink PARAM_* list/read service and permanent safety fence
    #[test]
    fn current_boot_param_snapshot_withholds_on_stale_before_expire_if_stale_and_recovers() {
        use crate::mavlink::{
            MAV_PARAM_TYPE_UINT16, MAV_SEVERITY_WARNING, ParamRequestListMsg, ParamRequestReadMsg,
            ParamSetMsg, ParamValueMsg,
        };
        use crate::trunk::CompanionTrunkCore;
        use bbwire::{
            HelloFrame, ImuTelemetry, MAX_WIRE_FRAME_LEN, McuFrame, ParamSnapshotValues,
            encode_mcu_frame,
        };

        let cfg = TrunkConfig::default();
        let stale_timeout_us = cfg.stale_timeout_us;
        let mut core =
            CompanionTrunkCore::new(cfg.stale_timeout_us, cfg.max_rtt_us, cfg.max_slew_us);
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let nonce = 0xDEAD_1001;
        let snap = ParamSnapshot {
            session_nonce: nonce,
            param_status: ParamLoadStatus::Loaded,
            generation: 1,
            values: Some(ParamSnapshotValues {
                gyro_bias_rad_s: [0.0; 3],
                accel_bias_m_s2: [0.0; 3],
                accel_scale: [1.0; 3],
                imu_rotation: 0,
                vehicle_domain: 1,
                actuator_pwm_hz: 400,
                rc_receiver_mode: 0,
                rc_policy: 0,
                trunk_baud: 0,
                gains: [
                    0.5, 0.3, 0.4, 0.5, 1.5, 0.2, 0.3, 4.0, 0.15, 0.25, 2.0, 1.5, 0.6, 0.5, 1.2,
                    1.5, 1.0, 0.7, 0.5, 0.4,
                ],
            }),
        };
        let telem = McuTelemetry {
            uptime_us: 100_000,
            domain: Some(VehicleDomain::Rover),
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            arm_blockers: 0,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Unavailable,
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_000,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };
        let last_rx = 100_000u64;
        for frame in [
            McuFrame::Hello(HelloFrame::current(nonce)),
            McuFrame::Telemetry(telem),
            McuFrame::ParamSnapshot(snap),
        ] {
            let wire = encode_mcu_frame(&frame, &mut wire_buf).unwrap();
            let _ = core.ingest_rx_bytes(last_rx, wire);
        }

        let req_list = MavlinkFrame {
            sequence: 1,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestList(ParamRequestListMsg {
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
            }),
        };
        let req_read = MavlinkFrame {
            sequence: 2,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamRequestRead(ParamRequestReadMsg {
                param_index: -1,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                param_id: *b"SYS_ACT_PWM_HZ\0\0",
            }),
        };
        let req_set = MavlinkFrame {
            sequence: 3,
            system_id: 255,
            component_id: 190,
            message: MavlinkMessage::ParamSet(ParamSetMsg {
                param_value: 50.0,
                target_system: 1,
                target_component: MAV_COMP_ID_AUTOPILOT1,
                param_id: *b"SYS_ACT_PWM_HZ\0\0",
                param_type: MAV_PARAM_TYPE_UINT16,
            }),
        };

        let mut adapter = MavlinkEdgeAdapter::new(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            VehicleDomain::Rover,
            LinkTier::DirectBench,
            EdgeIngress::LoopbackTrusted,
        )
        .unwrap();

        // 1. Fresh Syncing at exact stale deadline (last_rx + stale_timeout_us) remains eligible.
        let obs_fresh = core.observe_state(last_rx + stale_timeout_us);
        assert_eq!(obs_fresh.health.state, LinkHealthState::Syncing);
        assert!(obs_fresh.health.peer_build_id.is_some());
        assert_eq!(current_boot_param_snapshot(&obs_fresh), Some(snap));
        adapter.set_param_snapshot(current_boot_param_snapshot(&obs_fresh));
        assert_eq!(
            adapter
                .handle_inbound_frame(last_rx + stale_timeout_us, &req_list)
                .outbound_frames
                .len(),
            35
        );

        // 2. Just beyond stale deadline (last_rx + stale_timeout_us + 1) BEFORE expire_if_stale
        //    runs: trunk reports Stale while peer_build_id is STILL Some(...). All three requests
        //    must emit zero #22 frames and #23 must emit only "PARAM: read-only".
        let stale_us = last_rx + stale_timeout_us + 1;
        let obs_stale = core.observe_state(stale_us);
        assert_eq!(obs_stale.health.state, LinkHealthState::Stale);
        assert!(
            obs_stale.health.peer_build_id.is_some(),
            "peer_build_id survives until expire_if_stale runs"
        );
        assert!(obs_stale.param_snapshot.is_some());
        assert_eq!(current_boot_param_snapshot(&obs_stale), None);

        adapter.set_param_snapshot(current_boot_param_snapshot(&obs_stale));
        assert!(
            adapter
                .handle_inbound_frame(stale_us, &req_list)
                .outbound_frames
                .is_empty()
        );
        assert!(
            adapter
                .handle_inbound_frame(stale_us, &req_read)
                .outbound_frames
                .is_empty()
        );
        let stale_set = adapter.handle_inbound_frame(stale_us, &req_set);
        assert_eq!(stale_set.outbound_frames.len(), 1);
        assert!(matches!(
            &stale_set.outbound_frames[0].message,
            MavlinkMessage::StatusText(st)
                if st.severity == MAV_SEVERITY_WARNING && st.text == "PARAM: read-only"
        ));

        // 3. Recovery after fresh same-boot Hello + Telemetry restores Syncing and normal replies.
        let rec_us = stale_us + 10_000;
        let _ = core.expire_if_stale(stale_us + 1_000);
        let obs_expired = core.observe_state(stale_us + 2_000);
        assert_eq!(obs_expired.health.state, LinkHealthState::Stale);
        assert_eq!(obs_expired.health.peer_build_id, None);
        assert_eq!(current_boot_param_snapshot(&obs_expired), None);

        let wire_h =
            encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(nonce)), &mut wire_buf).unwrap();
        let _ = core.ingest_rx_bytes(rec_us, wire_h);
        let obs_rec = core.observe_state(rec_us);
        assert_eq!(obs_rec.health.state, LinkHealthState::Syncing);
        assert_eq!(current_boot_param_snapshot(&obs_rec), Some(snap));

        adapter.set_param_snapshot(current_boot_param_snapshot(&obs_rec));
        assert_eq!(
            adapter
                .handle_inbound_frame(rec_us, &req_list)
                .outbound_frames
                .len(),
            35
        );
        let rec_read = adapter.handle_inbound_frame(rec_us, &req_read);
        assert_eq!(
            rec_read.outbound_frames[0].message,
            MavlinkMessage::ParamValue(ParamValueMsg {
                param_value: 400.0,
                param_count: 35,
                param_index: 11,
                param_id: *b"SYS_ACT_PWM_HZ\0\0",
                param_type: MAV_PARAM_TYPE_UINT16,
            })
        );
        let rec_set = adapter.handle_inbound_frame(rec_us, &req_set);
        assert_eq!(rec_set.outbound_frames.len(), 2);
        assert!(matches!(
            rec_set.outbound_frames[0].message,
            MavlinkMessage::ParamValue(pv) if pv.param_value == 400.0
        ));
        assert!(matches!(
            &rec_set.outbound_frames[1].message,
            MavlinkMessage::StatusText(st)
                if st.severity == MAV_SEVERITY_WARNING && st.text == "PARAM: read-only"
        ));
    }
}
