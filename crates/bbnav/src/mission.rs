// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Sans-I/O `0xB1` integer waypoint mission store, upload/download transfer state machine,
//! execution runner, and clean-room 2D planar line-segment Pure Pursuit follower (`#224`).
//!
//! Provenance:
//! - Wire enums and message rules follow MIT-licensed `mavlink/mavlink` `common.xml` @
//!   `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` and `docs/architecture/mavlink-0xb1-mission-contract.md`.
//! - 2D planar line-segment Pure Pursuit geometry is derived from first principles (R. Craig
//!   Coulter, *Implementation of the Pure Pursuit Path Tracking Algorithm*, CMU-RI-TR-92-01, 1992).
//! - Geodetic local-tangent projection reuses [`bbsim::Wgs84Origin`] (`NIMA TR8350.2`).
//! - Zero GPLv3 sources; lives strictly in `crates/bbnav`.

use crate::mavlink::{
    MAV_CMD_NAV_WAYPOINT, MAV_FRAME_GLOBAL_INT, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
    MAV_MISSION_ACCEPTED, MAV_MISSION_DENIED, MAV_MISSION_INVALID, MAV_MISSION_INVALID_PARAM1,
    MAV_MISSION_INVALID_PARAM2, MAV_MISSION_INVALID_PARAM3, MAV_MISSION_INVALID_PARAM4,
    MAV_MISSION_INVALID_PARAM5_X, MAV_MISSION_INVALID_PARAM6_Y, MAV_MISSION_INVALID_PARAM7,
    MAV_MISSION_INVALID_SEQUENCE, MAV_MISSION_NO_SPACE, MAV_MISSION_OPERATION_CANCELLED,
    MAV_MISSION_TYPE_MISSION, MAV_MISSION_UNSUPPORTED, MAV_MISSION_UNSUPPORTED_FRAME,
    MAV_RESULT_DENIED, MAV_RESULT_FAILED, MISSION_STATE_ACTIVE, MISSION_STATE_COMPLETE,
    MISSION_STATE_NO_MISSION, MISSION_STATE_NOT_STARTED, MISSION_STATE_PAUSED, MavlinkMessage,
    MissionAckMsg, MissionClearAllMsg, MissionCountMsg, MissionCurrentMsg, MissionItemIntMsg,
    MissionItemReachedMsg, MissionRequestIntMsg, MissionRequestListMsg,
};
use bbsim::{Wgs84Origin, Wgs84Pose};
use bbwire::{CompanionMode, VehicleDomain};

/// Maximum number of stored waypoints in the bounded `0xB1` mission store (`1..=128`).
pub const MAX_MISSION_ITEMS: usize = 128;
/// Per-item upload deadline (`1_500 ms` -> `MAV_MISSION_OPERATION_CANCELLED`).
pub const MISSION_UPLOAD_TIMEOUT_US: u64 = 1_500_000;
/// Periodic `#51 MISSION_REQUEST_INT` retry interval inside the `1_500 ms` per-item window.
pub const MISSION_UPLOAD_RETRY_INTERVAL_US: u64 = 500_000;
/// Periodic `#42 MISSION_CURRENT` telemetry rate (`1 Hz`).
pub const MISSION_CURRENT_INTERVAL_US: u64 = 1_000_000;
/// `common.xml` L5476 sentinel for `#42 MISSION_CURRENT.total` when no mission is stored.
pub const MISSION_CURRENT_EMPTY_TOTAL: u16 = u16::MAX;

/// Default `Rover` cruise speed (`m/s`).
pub const ROVER_DEFAULT_CRUISE_SPEED_M_S: f64 = 2.0;
/// Default `Rover` waypoint acceptance radius (`m`).
pub const ROVER_DEFAULT_ACCEPT_RADIUS_M: f64 = 2.0;
/// Default `SurfaceBoat` cruise speed (`m/s`).
pub const BOAT_DEFAULT_CRUISE_SPEED_M_S: f64 = 1.5;
/// Default `SurfaceBoat` waypoint acceptance radius (`m`).
pub const BOAT_DEFAULT_ACCEPT_RADIUS_M: f64 = 3.0;
/// Minimum valid per-waypoint `param2` acceptance radius override (`m`).
pub const MIN_ACCEPT_RADIUS_OVERRIDE_M: f32 = 0.5;
/// Maximum valid per-waypoint `param2` acceptance radius override (`m`).
pub const MAX_ACCEPT_RADIUS_OVERRIDE_M: f32 = 50.0;

const MAX_LAT_DEG_E7: i32 = 900_000_000;
const MAX_LON_DEG_E7: i32 = 1_800_000_000;
const DEGENERATE_DIST_M: f64 = 1.0e-6;

/// Mission execution lifecycle state reported via `#42 MISSION_CURRENT.mission_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MissionRunnerState {
    Idle,
    Running,
    Paused,
    Completed,
}

/// Validated stored waypoint plus its pre-projected local North-East coordinates (`m`).
#[derive(Debug, Clone, PartialEq)]
pub struct StoredWaypoint {
    pub wire: MissionItemIntMsg,
    pub pos_ne_m: [f64; 2],
}

#[derive(Debug, Clone)]
struct UploadStaging {
    peer: (u8, u8),
    expected_count: u16,
    items: Vec<StoredWaypoint>,
    item_started_us: u64,
    last_request_us: u64,
}

/// Bounded sans-I/O mission store, transfer state machine, and 2D Pure Pursuit runner.
#[derive(Debug, Clone)]
pub struct MissionController {
    store: Vec<StoredWaypoint>,
    runner_state: MissionRunnerState,
    current_seq: u16,
    last_seq: u16,
    leg_start_ne_m: Option<[f64; 2]>,
    staging: Option<UploadStaging>,
    repeat_ack_peer: Option<(u8, u8)>,
    last_current_tx_us: Option<u64>,
    last_emitted_current: Option<(u16, u16, u8)>,
}

impl Default for MissionController {
    fn default() -> Self {
        Self::new()
    }
}

impl MissionController {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            store: Vec::new(),
            runner_state: MissionRunnerState::Idle,
            current_seq: 0,
            last_seq: 0,
            leg_start_ne_m: None,
            staging: None,
            repeat_ack_peer: None,
            last_current_tx_us: None,
            last_emitted_current: None,
        }
    }

    #[must_use]
    pub const fn runner_state(&self) -> MissionRunnerState {
        self.runner_state
    }

    #[must_use]
    pub fn len(&self) -> usize {
        self.store.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.store.is_empty()
    }

    #[must_use]
    pub const fn current_seq(&self) -> u16 {
        self.current_seq
    }

    #[must_use]
    pub const fn last_seq(&self) -> u16 {
        self.last_seq
    }

    #[must_use]
    pub fn items(&self) -> &[StoredWaypoint] {
        &self.store
    }

    #[must_use]
    pub const fn has_active_upload(&self) -> bool {
        self.staging.is_some()
    }

    #[must_use]
    pub(crate) fn active_upload_peer(&self) -> Option<(u8, u8)> {
        self.staging.as_ref().map(|s| s.peer)
    }

    pub(crate) fn clear_upload_staging(&mut self) {
        self.staging = None;
        self.repeat_ack_peer = None;
    }

    /// Builds the current `#42 MISSION_CURRENT` snapshot without updating periodic timers.
    #[must_use]
    pub fn mission_current_msg(&self) -> MissionCurrentMsg {
        if self.store.is_empty() {
            MissionCurrentMsg {
                seq: 0,
                total: MISSION_CURRENT_EMPTY_TOTAL,
                mission_state: MISSION_STATE_NO_MISSION,
                mission_mode: 0,
                mission_id: 0,
                fence_id: 0,
                rally_points_id: 0,
            }
        } else {
            let mission_state = match self.runner_state {
                MissionRunnerState::Idle => MISSION_STATE_NOT_STARTED,
                MissionRunnerState::Running => MISSION_STATE_ACTIVE,
                MissionRunnerState::Paused => MISSION_STATE_PAUSED,
                MissionRunnerState::Completed => MISSION_STATE_COMPLETE,
            };
            MissionCurrentMsg {
                seq: self.current_seq,
                total: self.store.len() as u16,
                mission_state,
                mission_mode: 0,
                mission_id: 0,
                fence_id: 0,
                rally_points_id: 0,
            }
        }
    }

    fn burst_mission_current(&mut self, now_us: u64) -> MavlinkMessage {
        let msg = self.mission_current_msg();
        self.last_emitted_current = Some((msg.seq, msg.total, msg.mission_state));
        self.last_current_tx_us = Some(now_us);
        MavlinkMessage::MissionCurrent(msg)
    }

    /// Emits periodic `1 Hz` `#42 MISSION_CURRENT` or an immediate burst if `(seq, total, state)`
    /// changed since the last emission.
    pub fn poll_periodic_current(&mut self, now_us: u64) -> Option<MavlinkMessage> {
        let msg = self.mission_current_msg();
        let key = (msg.seq, msg.total, msg.mission_state);
        let changed = self.last_emitted_current.is_some_and(|prev| prev != key);
        let periodic_due = match self.last_current_tx_us {
            None => true,
            Some(prev) => now_us.saturating_sub(prev) >= MISSION_CURRENT_INTERVAL_US,
        };
        if changed || periodic_due {
            self.last_emitted_current = Some(key);
            self.last_current_tx_us = Some(now_us);
            Some(MavlinkMessage::MissionCurrent(msg))
        } else {
            None
        }
    }

    /// Evaluates active upload staging retry (`500 ms`) and timeout (`1_500 ms`) timers.
    pub fn poll_upload_timers(&mut self, now_us: u64) -> Vec<MavlinkMessage> {
        let Some(staging) = self.staging.as_mut() else {
            return Vec::new();
        };
        if now_us.saturating_sub(staging.item_started_us) >= MISSION_UPLOAD_TIMEOUT_US {
            let peer = staging.peer;
            self.staging = None;
            return vec![mission_ack(peer, MAV_MISSION_OPERATION_CANCELLED)];
        }
        if now_us.saturating_sub(staging.last_request_us) >= MISSION_UPLOAD_RETRY_INTERVAL_US {
            staging.last_request_us = now_us;
            let next_seq = staging.items.len() as u16;
            return vec![mission_request_int(staging.peer, next_seq)];
        }
        Vec::new()
    }

    fn expire_upload_if_timed_out(&mut self, now_us: u64) -> Option<MavlinkMessage> {
        let timed_out = self
            .staging
            .as_ref()
            .is_some_and(|s| now_us.saturating_sub(s.item_started_us) >= MISSION_UPLOAD_TIMEOUT_US);
        if timed_out {
            let peer = self.staging.take().expect("checked Some").peer;
            Some(mission_ack(peer, MAV_MISSION_OPERATION_CANCELLED))
        } else {
            None
        }
    }

    /// Handles inbound `#44 MISSION_COUNT` (upload initiation).
    pub fn handle_mission_count(
        &mut self,
        now_us: u64,
        peer: (u8, u8),
        msg: &MissionCountMsg,
    ) -> Vec<MavlinkMessage> {
        let mut out = Vec::new();
        if let Some(cancel) = self.expire_upload_if_timed_out(now_us) {
            out.push(cancel);
        }
        if msg.mission_type != MAV_MISSION_TYPE_MISSION {
            out.push(mission_ack(peer, MAV_MISSION_UNSUPPORTED));
            return out;
        }
        if self.runner_state == MissionRunnerState::Running {
            out.push(mission_ack(peer, MAV_MISSION_DENIED));
            return out;
        }
        if msg.count == 0 {
            out.push(mission_ack(peer, MAV_MISSION_INVALID));
            return out;
        }
        if usize::from(msg.count) > MAX_MISSION_ITEMS {
            out.push(mission_ack(peer, MAV_MISSION_NO_SPACE));
            return out;
        }
        self.repeat_ack_peer = None;
        self.staging = Some(UploadStaging {
            peer,
            expected_count: msg.count,
            items: Vec::with_capacity(usize::from(msg.count)),
            item_started_us: now_us,
            last_request_us: now_us,
        });
        out.push(mission_request_int(peer, 0));
        out
    }

    /// Handles inbound `#73 MISSION_ITEM_INT` during upload staging or lost final ACK recovery.
    pub fn handle_mission_item_int(
        &mut self,
        now_us: u64,
        peer: (u8, u8),
        item: &MissionItemIntMsg,
    ) -> Vec<MavlinkMessage> {
        if let Some(cancel) = self.expire_upload_if_timed_out(now_us) {
            return vec![cancel];
        }
        if let Some(staging) = self.staging.as_mut() {
            if staging.peer != peer {
                return Vec::new();
            }
            if item.mission_type != MAV_MISSION_TYPE_MISSION {
                self.staging = None;
                return vec![mission_ack(peer, MAV_MISSION_UNSUPPORTED)];
            }
            let next_seq = staging.items.len() as u16;
            if item.seq < next_seq {
                // Idempotent duplicate of an already-accepted item: ignore silently while
                // preserving staged bytes and the existing 1_500 ms deadline for `next_seq`.
                return Vec::new();
            }
            if let Err(code) = validate_mission_item(next_seq, item) {
                self.staging = None;
                return vec![mission_ack(peer, code)];
            }
            let mut normalized = *item;
            normalized.current = 0;
            // Preserve original target_system and target_component verbatim so lost final
            // MISSION_ACK recovery (§3.1.3) requires an exact match on everything except `current`.
            let pos_ne_m = project_waypoint_ne_m(item.x, item.y);
            staging.items.push(StoredWaypoint {
                wire: normalized,
                pos_ne_m,
            });
            let new_next_seq = staging.items.len() as u16;
            if new_next_seq < staging.expected_count {
                staging.item_started_us = now_us;
                staging.last_request_us = now_us;
                return vec![mission_request_int(peer, new_next_seq)];
            }
            let finished = self.staging.take().expect("staging active");
            if self.runner_state == MissionRunnerState::Running {
                return vec![mission_ack(peer, MAV_MISSION_DENIED)];
            }
            self.store = finished.items;
            self.runner_state = MissionRunnerState::Idle;
            self.current_seq = 0;
            self.last_seq = (self.store.len() - 1) as u16;
            self.leg_start_ne_m = None;
            self.repeat_ack_peer = Some(peer);
            return vec![
                mission_ack(peer, MAV_MISSION_ACCEPTED),
                self.burst_mission_current(now_us),
            ];
        }

        // No active upload staging: check lost final MISSION_ACK(ACCEPTED) recovery for the
        // eligible peer while stopped.
        if self.runner_state != MissionRunnerState::Running
            && self.repeat_ack_peer == Some(peer)
            && item.mission_type == MAV_MISSION_TYPE_MISSION
            && self
                .store
                .last()
                .is_some_and(|last| mission_item_matches_committed(item, &last.wire))
        {
            return vec![mission_ack(peer, MAV_MISSION_ACCEPTED)];
        }
        Vec::new()
    }

    /// Handles inbound `#43 MISSION_REQUEST_LIST` (read-only download initiation).
    #[must_use]
    pub fn handle_mission_request_list(
        &self,
        peer: (u8, u8),
        msg: &MissionRequestListMsg,
    ) -> Vec<MavlinkMessage> {
        if msg.mission_type != MAV_MISSION_TYPE_MISSION {
            return vec![mission_ack(peer, MAV_MISSION_UNSUPPORTED)];
        }
        vec![MavlinkMessage::MissionCount(MissionCountMsg {
            count: self.store.len() as u16,
            target_system: peer.0,
            target_component: peer.1,
            mission_type: MAV_MISSION_TYPE_MISSION,
            opaque_id: 0,
        })]
    }

    /// Handles inbound `#51 MISSION_REQUEST_INT` (idempotent read-only item download).
    #[must_use]
    pub fn handle_mission_request_int(
        &self,
        peer: (u8, u8),
        msg: &MissionRequestIntMsg,
    ) -> Vec<MavlinkMessage> {
        if msg.mission_type != MAV_MISSION_TYPE_MISSION {
            return vec![mission_ack(peer, MAV_MISSION_UNSUPPORTED)];
        }
        let Some(wp) = self.store.get(usize::from(msg.seq)) else {
            return vec![mission_ack(peer, MAV_MISSION_INVALID_SEQUENCE)];
        };
        let mut wire = wp.wire;
        wire.target_system = peer.0;
        wire.target_component = peer.1;
        wire.current = 0;
        vec![MavlinkMessage::MissionItemInt(wire)]
    }

    /// Handles inbound `#45 MISSION_CLEAR_ALL`.
    pub fn handle_mission_clear_all(
        &mut self,
        now_us: u64,
        peer: (u8, u8),
        msg: &MissionClearAllMsg,
    ) -> Vec<MavlinkMessage> {
        if msg.mission_type != MAV_MISSION_TYPE_MISSION {
            return vec![mission_ack(peer, MAV_MISSION_UNSUPPORTED)];
        }
        if self.runner_state == MissionRunnerState::Running {
            return vec![mission_ack(peer, MAV_MISSION_DENIED)];
        }
        self.staging = None;
        self.repeat_ack_peer = None;
        self.store.clear();
        self.runner_state = MissionRunnerState::Idle;
        self.current_seq = 0;
        self.last_seq = 0;
        self.leg_start_ne_m = None;
        vec![
            mission_ack(peer, MAV_MISSION_ACCEPTED),
            self.burst_mission_current(now_us),
        ]
    }

    fn cancel_staging_for_run(&mut self) -> Option<MavlinkMessage> {
        self.repeat_ack_peer = None;
        self.staging
            .take()
            .map(|s| mission_ack(s.peer, MAV_MISSION_OPERATION_CANCELLED))
    }

    /// Executes `MAV_CMD_MISSION_START (300)` after domain/tier/ingress/run-precondition checks.
    pub fn start(
        &mut self,
        now_us: u64,
        first_param: f32,
        last_param: f32,
        extra_params: [f32; 5],
        pose_ne_m: [f64; 2],
        domain: VehicleDomain,
    ) -> Result<(CompanionMode, Vec<MavlinkMessage>), u8> {
        if !extra_params.into_iter().all(|p| p == 0.0) || self.store.is_empty() {
            return Err(MAV_RESULT_DENIED);
        }
        let count = self.store.len() as u16;
        let Some(first) = exact_u16(first_param) else {
            return Err(MAV_RESULT_DENIED);
        };
        if first >= count {
            return Err(MAV_RESULT_DENIED);
        }
        let last = if last_param == 0.0 {
            count - 1
        } else {
            let Some(l) = exact_u16(last_param) else {
                return Err(MAV_RESULT_DENIED);
            };
            if l < first || l >= count {
                return Err(MAV_RESULT_DENIED);
            }
            l
        };
        let mut extra = Vec::new();
        if let Some(cancel) = self.cancel_staging_for_run() {
            extra.push(cancel);
        }
        self.runner_state = MissionRunnerState::Running;
        self.current_seq = first;
        self.last_seq = last;
        self.leg_start_ne_m = Some(pose_ne_m);
        let mode = self.compute_initial_velocity(pose_ne_m, domain);
        extra.push(self.burst_mission_current(now_us));
        Ok((mode, extra))
    }

    /// Executes `MAV_CMD_DO_PAUSE_CONTINUE (193, param1 = 0.0)` (Pause).
    pub fn pause(&mut self, now_us: u64) -> Result<(CompanionMode, Vec<MavlinkMessage>), u8> {
        match self.runner_state {
            MissionRunnerState::Running => {
                self.runner_state = MissionRunnerState::Paused;
                Ok((
                    CompanionMode::HoldPosition,
                    vec![self.burst_mission_current(now_us)],
                ))
            }
            MissionRunnerState::Paused => Ok((CompanionMode::HoldPosition, Vec::new())),
            MissionRunnerState::Idle | MissionRunnerState::Completed => Err(MAV_RESULT_DENIED),
        }
    }

    /// Executes `MAV_CMD_DO_PAUSE_CONTINUE (193, param1 = 1.0)` (Continue) after run preconditions.
    pub fn resume(
        &mut self,
        now_us: u64,
        pose_ne_m: [f64; 2],
        domain: VehicleDomain,
    ) -> Result<(CompanionMode, Vec<MavlinkMessage>), u8> {
        if self.runner_state != MissionRunnerState::Paused || self.store.is_empty() {
            return Err(MAV_RESULT_DENIED);
        }
        let mut extra = Vec::new();
        if let Some(cancel) = self.cancel_staging_for_run() {
            extra.push(cancel);
        }
        self.runner_state = MissionRunnerState::Running;
        self.leg_start_ne_m = Some(pose_ne_m);
        let mode = self.compute_initial_velocity(pose_ne_m, domain);
        extra.push(self.burst_mission_current(now_us));
        Ok((mode, extra))
    }

    /// Executes `MAV_CMD_DO_SET_MISSION_CURRENT (224)`.
    ///
    /// Selects the requested stored waypoint and bursts `#42 MISSION_CURRENT`. If the selected
    /// index exceeds the active run's `last_seq`, that waypoint becomes the new final waypoint;
    /// otherwise `last_seq` is retained. Selection alone never starts or resumes motion.
    pub fn set_current(
        &mut self,
        now_us: u64,
        seq_param: f32,
        reset_param: f32,
        pose_ne_m: Option<[f64; 2]>,
        domain: VehicleDomain,
    ) -> Result<(Option<CompanionMode>, Vec<MavlinkMessage>), u8> {
        if !(reset_param == 0.0 || reset_param == 1.0) {
            return Err(MAV_RESULT_DENIED);
        }
        if !seq_param.is_finite() || seq_param.fract() != 0.0 {
            return Err(MAV_RESULT_DENIED);
        }
        let max_valid = self.store.len() as f32;
        if self.store.is_empty() || seq_param < -1.0 || seq_param >= max_valid {
            return Err(MAV_RESULT_FAILED);
        }
        let seq_i32 = seq_param as i32;
        if seq_i32 >= 0 {
            let selected = seq_i32 as u16;
            self.current_seq = selected;
            self.last_seq = self.last_seq.max(selected);
            self.leg_start_ne_m = pose_ne_m;
        }
        if reset_param == 1.0 && self.runner_state == MissionRunnerState::Completed {
            self.runner_state = MissionRunnerState::Paused;
        }
        let updated_mode = if self.runner_state == MissionRunnerState::Running {
            pose_ne_m.map(|pose| self.compute_initial_velocity(pose, domain))
        } else {
            None
        };
        Ok((updated_mode, vec![self.burst_mission_current(now_us)]))
    }

    /// Pauses an active `Running` mission on authority pre-emption / hold / trunk-or-pose loss.
    pub fn pause_from_takeover(&mut self, now_us: u64) -> Option<MavlinkMessage> {
        if self.runner_state == MissionRunnerState::Running {
            self.runner_state = MissionRunnerState::Paused;
            Some(self.burst_mission_current(now_us))
        } else {
            None
        }
    }

    /// Transitions the runner to `Idle` on vehicle disarm (`armed == false`), preserving stored
    /// waypoints. Returns `(was_running, optional_mission_current_burst)`.
    pub fn disarm_to_idle(&mut self, now_us: u64) -> (bool, Option<MavlinkMessage>) {
        let was_running = self.runner_state == MissionRunnerState::Running;
        if self.runner_state != MissionRunnerState::Idle {
            self.runner_state = MissionRunnerState::Idle;
            self.current_seq = 0;
            self.last_seq = self.store.len().saturating_sub(1) as u16;
            self.leg_start_ne_m = None;
            (was_running, Some(self.burst_mission_current(now_us)))
        } else {
            (false, None)
        }
    }

    /// Steps 2D Pure Pursuit arrival & velocity generation while `Running`.
    pub fn step_guidance(
        &mut self,
        now_us: u64,
        pose_ne_m: [f64; 2],
        domain: VehicleDomain,
    ) -> (Option<CompanionMode>, Vec<MavlinkMessage>) {
        if self.runner_state != MissionRunnerState::Running || self.store.is_empty() {
            return (None, Vec::new());
        }
        let Some((cruise_speed, default_accept_r)) = domain_guidance_defaults(domain) else {
            return (None, Vec::new());
        };
        let mut out = Vec::new();
        for _ in 0..=self.store.len() {
            let Some(wp) = self.store.get(usize::from(self.current_seq)) else {
                break;
            };
            let target_ne = wp.pos_ne_m;
            let accept_r = effective_accept_radius_m(default_accept_r, wp.wire.param2);
            let dist = (target_ne[0] - pose_ne_m[0]).hypot(target_ne[1] - pose_ne_m[1]);
            if dist <= accept_r {
                out.push(MavlinkMessage::MissionItemReached(MissionItemReachedMsg {
                    seq: self.current_seq,
                }));
                if self.current_seq >= self.last_seq {
                    self.runner_state = MissionRunnerState::Completed;
                    self.leg_start_ne_m = None;
                    out.push(self.burst_mission_current(now_us));
                    return (Some(CompanionMode::HoldPosition), out);
                }
                self.leg_start_ne_m = Some(target_ne);
                self.current_seq += 1;
                out.push(self.burst_mission_current(now_us));
                continue;
            }
            let leg_start = self.leg_start_ne_m.unwrap_or(pose_ne_m);
            let [vx_m_s, vy_m_s] =
                pure_pursuit_velocity_ne(leg_start, target_ne, pose_ne_m, cruise_speed, accept_r);
            return (
                Some(CompanionMode::AutonomousVelocity {
                    vx_m_s,
                    vy_m_s,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                }),
                out,
            );
        }
        (Some(CompanionMode::HoldPosition), out)
    }

    fn compute_initial_velocity(
        &self,
        pose_ne_m: [f64; 2],
        domain: VehicleDomain,
    ) -> CompanionMode {
        let Some((cruise_speed, default_accept_r)) = domain_guidance_defaults(domain) else {
            return CompanionMode::AutonomousVelocity {
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            };
        };
        let Some(wp) = self.store.get(usize::from(self.current_seq)) else {
            return CompanionMode::AutonomousVelocity {
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            };
        };
        let accept_r = effective_accept_radius_m(default_accept_r, wp.wire.param2);
        let dist = (wp.pos_ne_m[0] - pose_ne_m[0]).hypot(wp.pos_ne_m[1] - pose_ne_m[1]);
        if dist <= accept_r {
            // Already inside acceptance circle: hold zero velocity until next tick emits #46.
            return CompanionMode::AutonomousVelocity {
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            };
        }
        let leg_start = self.leg_start_ne_m.unwrap_or(pose_ne_m);
        let [vx_m_s, vy_m_s] =
            pure_pursuit_velocity_ne(leg_start, wp.pos_ne_m, pose_ne_m, cruise_speed, accept_r);
        CompanionMode::AutonomousVelocity {
            vx_m_s,
            vy_m_s,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        }
    }
}

/// Validates a `#73 MISSION_ITEM_INT` in exact contract § 2 field order.
pub fn validate_mission_item(expected_seq: u16, item: &MissionItemIntMsg) -> Result<(), u8> {
    if item.mission_type != MAV_MISSION_TYPE_MISSION {
        return Err(MAV_MISSION_UNSUPPORTED);
    }
    if item.seq != expected_seq {
        return Err(MAV_MISSION_INVALID_SEQUENCE);
    }
    if item.command != MAV_CMD_NAV_WAYPOINT {
        return Err(MAV_MISSION_UNSUPPORTED);
    }
    if item.frame != MAV_FRAME_GLOBAL_RELATIVE_ALT_INT && item.frame != MAV_FRAME_GLOBAL_INT {
        return Err(MAV_MISSION_UNSUPPORTED_FRAME);
    }
    if !(-MAX_LAT_DEG_E7..=MAX_LAT_DEG_E7).contains(&item.x) {
        return Err(MAV_MISSION_INVALID_PARAM5_X);
    }
    if !(-MAX_LON_DEG_E7..=MAX_LON_DEG_E7).contains(&item.y) {
        return Err(MAV_MISSION_INVALID_PARAM6_Y);
    }
    if !item.z.is_finite() {
        return Err(MAV_MISSION_INVALID_PARAM7);
    }
    if !(item.param1.is_finite() && item.param1 == 0.0) {
        return Err(MAV_MISSION_INVALID_PARAM1);
    }
    if !(item.param2.is_finite()
        && (item.param2 == 0.0
            || (MIN_ACCEPT_RADIUS_OVERRIDE_M..=MAX_ACCEPT_RADIUS_OVERRIDE_M)
                .contains(&item.param2)))
    {
        return Err(MAV_MISSION_INVALID_PARAM2);
    }
    if !(item.param3.is_finite() && item.param3 == 0.0) {
        return Err(MAV_MISSION_INVALID_PARAM3);
    }
    if item.param4.is_infinite() {
        return Err(MAV_MISSION_INVALID_PARAM4);
    }
    if item.autocontinue != 1 {
        return Err(MAV_MISSION_INVALID);
    }
    Ok(())
}

/// Projects integer WGS84 `(lat_deg_e7, lon_deg_e7)` into local North-East meters using the
/// default SITL [`Wgs84Origin`].
#[must_use]
pub fn project_waypoint_ne_m(lat_deg_e7: i32, lon_deg_e7: i32) -> [f64; 2] {
    let ned = Wgs84Origin::default().unproject_to_ned_f64(Wgs84Pose {
        lat_deg_e7,
        lon_deg_e7,
        alt_mm: 0,
        relative_alt_mm: 0,
        hdg_cdeg: 0,
    });
    [ned[0], ned[1]]
}

/// Returns `(cruise_speed_m_s, default_accept_radius_m)` for supported 2D mission domains.
#[must_use]
pub const fn domain_guidance_defaults(domain: VehicleDomain) -> Option<(f64, f64)> {
    match domain {
        VehicleDomain::Rover => Some((
            ROVER_DEFAULT_CRUISE_SPEED_M_S,
            ROVER_DEFAULT_ACCEPT_RADIUS_M,
        )),
        VehicleDomain::SurfaceBoat => {
            Some((BOAT_DEFAULT_CRUISE_SPEED_M_S, BOAT_DEFAULT_ACCEPT_RADIUS_M))
        }
        VehicleDomain::Quadcopter | VehicleDomain::Biped | VehicleDomain::Quadruped => None,
    }
}

/// Computes effective waypoint acceptance radius (`param2 > 0` override or domain default).
#[must_use]
pub fn effective_accept_radius_m(default_radius_m: f64, param2: f32) -> f64 {
    if param2 > 0.0 && param2.is_finite() {
        f64::from(param2)
    } else {
        default_radius_m
    }
}

/// First-principles 2D planar line-segment Pure Pursuit velocity generator (Coulter 1992).
///
/// Projects `pos_ne_m` onto the segment `leg_start_ne_m -> target_ne_m`, intersects the lookahead
/// circle `L_d = max(2 * cruise_speed_m_s, accept_radius_m)` forward along the segment (clamped
/// to `target_ne_m`; or aiming at the closest segment point when cross-track error `>= L_d`), and
/// returns a finite `[v_north_m_s, v_east_m_s]` vector at `cruise_speed_m_s`.
#[must_use]
pub fn pure_pursuit_velocity_ne(
    leg_start_ne_m: [f64; 2],
    target_ne_m: [f64; 2],
    pos_ne_m: [f64; 2],
    cruise_speed_m_s: f64,
    accept_radius_m: f64,
) -> [f32; 2] {
    if ![
        leg_start_ne_m[0],
        leg_start_ne_m[1],
        target_ne_m[0],
        target_ne_m[1],
        pos_ne_m[0],
        pos_ne_m[1],
        cruise_speed_m_s,
        accept_radius_m,
    ]
    .into_iter()
    .all(f64::is_finite)
        || cruise_speed_m_s <= 0.0
    {
        return [0.0, 0.0];
    }

    let lookahead_m = (2.0 * cruise_speed_m_s).max(accept_radius_m.max(0.5));
    let ab_n = target_ne_m[0] - leg_start_ne_m[0];
    let ab_e = target_ne_m[1] - leg_start_ne_m[1];
    let seg_len = ab_n.hypot(ab_e);

    let lookahead_pt = if seg_len <= DEGENERATE_DIST_M {
        target_ne_m
    } else {
        let u_n = ab_n / seg_len;
        let u_e = ab_e / seg_len;
        // Solve circle-line intersection using the UNCLAMPED signed projection along line AB,
        // then bound the forward intersection onto segment [0, seg_len] (falling back to the
        // closest segment point when perpendicular distance exceeds lookahead_m).
        let s_line =
            (pos_ne_m[0] - leg_start_ne_m[0]) * u_n + (pos_ne_m[1] - leg_start_ne_m[1]) * u_e;
        let foot_n = leg_start_ne_m[0] + s_line * u_n;
        let foot_e = leg_start_ne_m[1] + s_line * u_e;
        let e_perp = (pos_ne_m[0] - foot_n).hypot(pos_ne_m[1] - foot_e);
        if e_perp <= lookahead_m {
            let along = (lookahead_m * lookahead_m - e_perp * e_perp)
                .max(0.0)
                .sqrt();
            let s_look = (s_line + along).clamp(0.0, seg_len);
            [
                leg_start_ne_m[0] + s_look * u_n,
                leg_start_ne_m[1] + s_look * u_e,
            ]
        } else {
            let s_clamped = s_line.clamp(0.0, seg_len);
            [
                leg_start_ne_m[0] + s_clamped * u_n,
                leg_start_ne_m[1] + s_clamped * u_e,
            ]
        }
    };

    let d_n = lookahead_pt[0] - pos_ne_m[0];
    let d_e = lookahead_pt[1] - pos_ne_m[1];
    let d_norm = d_n.hypot(d_e);
    if d_norm > DEGENERATE_DIST_M {
        [
            clean_zero_f32((cruise_speed_m_s * d_n / d_norm) as f32),
            clean_zero_f32((cruise_speed_m_s * d_e / d_norm) as f32),
        ]
    } else {
        [0.0, 0.0]
    }
}

fn mission_ack(peer: (u8, u8), ack_type: u8) -> MavlinkMessage {
    MavlinkMessage::MissionAck(MissionAckMsg {
        target_system: peer.0,
        target_component: peer.1,
        ack_type,
        mission_type: MAV_MISSION_TYPE_MISSION,
        opaque_id: 0,
    })
}

fn mission_request_int(peer: (u8, u8), seq: u16) -> MavlinkMessage {
    MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
        seq,
        target_system: peer.0,
        target_component: peer.1,
        mission_type: MAV_MISSION_TYPE_MISSION,
    })
}

fn mission_item_matches_committed(
    incoming: &MissionItemIntMsg,
    committed: &MissionItemIntMsg,
) -> bool {
    incoming.seq == committed.seq
        && incoming.mission_type == committed.mission_type
        && incoming.command == committed.command
        && incoming.frame == committed.frame
        && incoming.target_system == committed.target_system
        && incoming.target_component == committed.target_component
        && incoming.autocontinue == committed.autocontinue
        && incoming.x == committed.x
        && incoming.y == committed.y
        && incoming.z.to_bits() == committed.z.to_bits()
        && incoming.param1.to_bits() == committed.param1.to_bits()
        && incoming.param2.to_bits() == committed.param2.to_bits()
        && incoming.param3.to_bits() == committed.param3.to_bits()
        && incoming.param4.to_bits() == committed.param4.to_bits()
}

fn exact_u16(val: f32) -> Option<u16> {
    ((0.0..=f32::from(u16::MAX)).contains(&val) && val.fract() == 0.0).then_some(val as u16)
}

#[inline]
fn clean_zero_f32(v: f32) -> f32 {
    if v == 0.0 { 0.0 } else { v }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mavlink::{MAV_MISSION_TYPE_FENCE, MAV_MISSION_TYPE_RALLY};

    const GCS: (u8, u8) = (255, 190);
    const OTHER_GCS: (u8, u8) = (254, 190);

    // Test-owned independent literal constructors (never reuse production helpers).
    fn lit_ack(peer: (u8, u8), ack_type: u8) -> MavlinkMessage {
        MavlinkMessage::MissionAck(MissionAckMsg {
            target_system: peer.0,
            target_component: peer.1,
            ack_type,
            mission_type: 0,
            opaque_id: 0,
        })
    }

    fn lit_req(peer: (u8, u8), seq: u16) -> MavlinkMessage {
        MavlinkMessage::MissionRequestInt(MissionRequestIntMsg {
            seq,
            target_system: peer.0,
            target_component: peer.1,
            mission_type: 0,
        })
    }

    fn lit_count(peer: (u8, u8), count: u16) -> MavlinkMessage {
        MavlinkMessage::MissionCount(MissionCountMsg {
            count,
            target_system: peer.0,
            target_component: peer.1,
            mission_type: 0,
            opaque_id: 0,
        })
    }

    fn lit_current(seq: u16, total: u16, mission_state: u8) -> MavlinkMessage {
        MavlinkMessage::MissionCurrent(MissionCurrentMsg {
            seq,
            total,
            mission_state,
            mission_mode: 0,
            mission_id: 0,
            fence_id: 0,
            rally_points_id: 0,
        })
    }

    fn lit_reached(seq: u16) -> MavlinkMessage {
        MavlinkMessage::MissionItemReached(MissionItemReachedMsg { seq })
    }

    /// Independent field-by-field literal comparison for downloaded `#73 MISSION_ITEM_INT`.
    fn assert_item_literal_eq(
        got: &MissionItemIntMsg,
        expected: &MissionItemIntMsg,
        exp_target_sys: u8,
        exp_target_comp: u8,
        exp_current: u8,
    ) {
        assert_eq!(got.target_system, exp_target_sys);
        assert_eq!(got.target_component, exp_target_comp);
        assert_eq!(got.current, exp_current);
        assert_eq!(got.seq, expected.seq);
        assert_eq!(got.command, expected.command);
        assert_eq!(got.frame, expected.frame);
        assert_eq!(got.autocontinue, expected.autocontinue);
        assert_eq!(got.mission_type, expected.mission_type);
        assert_eq!(got.x, expected.x);
        assert_eq!(got.y, expected.y);
        assert_eq!(got.z.to_bits(), expected.z.to_bits());
        assert_eq!(got.param1.to_bits(), expected.param1.to_bits());
        assert_eq!(got.param2.to_bits(), expected.param2.to_bits());
        assert_eq!(got.param3.to_bits(), expected.param3.to_bits());
        assert_eq!(got.param4.to_bits(), expected.param4.to_bits());
    }

    fn wp_item(seq: u16, north_m: f64, east_m: f64, param2: f32) -> MissionItemIntMsg {
        let pose = Wgs84Origin::default().project_ned_f64([north_m, east_m, 0.0], 0.0);
        MissionItemIntMsg {
            param1: 0.0,
            param2,
            param3: 0.0,
            param4: f32::from_bits(0x7fc0_0000),
            x: pose.lat_deg_e7,
            y: pose.lon_deg_e7,
            z: 0.0,
            seq,
            command: MAV_CMD_NAV_WAYPOINT,
            target_system: 1,
            target_component: 1,
            frame: MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            current: 0,
            autocontinue: 1,
            mission_type: MAV_MISSION_TYPE_MISSION,
        }
    }

    fn upload_items(ctrl: &mut MissionController, mut now_us: u64, items: &[MissionItemIntMsg]) {
        let r = ctrl.handle_mission_count(
            now_us,
            GCS,
            &MissionCountMsg {
                count: items.len() as u16,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
                opaque_id: 0,
            },
        );
        assert_eq!(r, vec![lit_req(GCS, 0)]);
        for (idx, item) in items.iter().enumerate() {
            now_us += 10_000;
            let res = ctrl.handle_mission_item_int(now_us, GCS, item);
            if idx + 1 < items.len() {
                assert_eq!(res, vec![lit_req(GCS, (idx + 1) as u16)]);
            } else {
                assert_eq!(
                    res,
                    vec![
                        lit_ack(GCS, MAV_MISSION_ACCEPTED),
                        lit_current(0, items.len() as u16, MISSION_STATE_NOT_STARTED),
                    ]
                );
            }
        }
    }

    // spec: mavlink-edge / Clean-room 2D Pure Pursuit waypoint follower over WGS84 local-NED projection
    #[test]
    fn pure_pursuit_and_wgs84_projection_match_independent_geometric_oracle() {
        // 1. WGS84 projection round-trip parity across default Austin origin (1e-7 deg ~ 0.011 m):
        for [n, e] in [[0.0, 0.0], [15.0, 0.0], [12.0, -8.5], [-25.0, 40.0]] {
            let wgs = Wgs84Origin::default().project_ned_f64([n, e, 0.0], 0.0);
            let proj = project_waypoint_ne_m(wgs.lat_deg_e7, wgs.lon_deg_e7);
            assert!(
                (proj[0] - n).abs() < 0.02 && (proj[1] - e).abs() < 0.02,
                "projected {proj:?} differed from [{n}, {e}]"
            );
        }

        // 2. On-track Rover along North segment [0,0] -> [20,0] from [5,0] (L_d = 4.0 m):
        //    Exact geometric oracle: lookahead point is [9,0], velocity = [2.0, 0.0].
        let v_on = pure_pursuit_velocity_ne([0.0, 0.0], [20.0, 0.0], [5.0, 0.0], 2.0, 2.0);
        assert!((v_on[0] - 2.0).abs() < 1e-5 && v_on[1].abs() < 1e-5);

        // 3. Off-track e_ct < L_d: segment [0,0] -> [20,0], pos = [5, 2.4] (e_ct = 2.4 < L_d = 4.0).
        //    Hand derivation: along = sqrt(4.0^2 - 2.4^2) = sqrt(16 - 5.76) = 3.2 m.
        //    Lookahead point L = [5 + 3.2, 0] = [8.2, 0]. d = [3.2, -2.4], ||d|| = 4.0.
        //    v = 2.0 * [3.2/4.0, -2.4/4.0] = [1.6, -1.2].
        let v_off_in = pure_pursuit_velocity_ne([0.0, 0.0], [20.0, 0.0], [5.0, 2.4], 2.0, 2.0);
        assert!(
            (v_off_in[0] - 1.6).abs() < 1e-5 && (v_off_in[1] - (-1.2)).abs() < 1e-5,
            "got {v_off_in:?}"
        );

        // 4. Off-track e_ct >= L_d: segment [0,0] -> [20,0], pos = [5, 6.0] (e_ct = 6.0 >= 4.0).
        //    Exact oracle: aims perpendicularly at Q = [5, 0], so d = [0, -6], v = [0.0, -2.0].
        let v_off_out = pure_pursuit_velocity_ne([0.0, 0.0], [20.0, 0.0], [5.0, 6.0], 2.0, 2.0);
        assert!(
            v_off_out[0].abs() < 1e-5 && (v_off_out[1] - (-2.0)).abs() < 1e-5,
            "got {v_off_out:?}"
        );

        // 5. Near-target clamp to B: segment [0,0] -> [10,0], pos = [8, 1.5] (SurfaceBoat 1.5 m/s,
        //    accept_r = 3.0 -> L_d = 3.0; s + along = 8 + sqrt(9 - 2.25) = 10.598 > 10 -> L = [10, 0]).
        //    Hand derivation: d = [2.0, -1.5], ||d|| = 2.5, v = 1.5 * [0.8, -0.6] = [1.2, -0.9].
        let v_clamp = pure_pursuit_velocity_ne([0.0, 0.0], [10.0, 0.0], [8.0, 1.5], 1.5, 3.0);
        assert!(
            (v_clamp[0] - 1.2).abs() < 1e-5 && (v_clamp[1] - (-0.9)).abs() < 1e-5,
            "got {v_clamp:?}"
        );

        // 6. Behind-start signed line-circle intersection for BOTH domains (Finding 6):
        //    Rover: A=[0,0], B=[20,0], P=[-1,1], L_d=4.0 m -> s_line=-1, e_perp=1 <= 4.
        //    Hand derivation: along=sqrt(15), L=[sqrt(15)-1, 0], d=[sqrt(15), -1], ||d||=4.0,
        //    v = 2.0 * [sqrt(15)/4, -1/4] = [sqrt(15)/2, -0.5].
        let v_behind_rover =
            pure_pursuit_velocity_ne([0.0, 0.0], [20.0, 0.0], [-1.0, 1.0], 2.0, 2.0);
        let exp_r_n = (15.0_f64.sqrt() / 2.0) as f32;
        assert!(
            (v_behind_rover[0] - exp_r_n).abs() < 1e-5 && (v_behind_rover[1] - (-0.5)).abs() < 1e-5,
            "rover behind-start got {v_behind_rover:?}, expected [{exp_r_n}, -0.5]"
        );
        //    Rover far behind start (no segment intersection): P=[-6,1], L_d=4 -> aims at A=[0,0].
        //    d = [6, -1], ||d|| = sqrt(37), v = 2.0 * [6/sqrt(37), -1/sqrt(37)].
        let v_far_behind_rover =
            pure_pursuit_velocity_ne([0.0, 0.0], [20.0, 0.0], [-6.0, 1.0], 2.0, 2.0);
        let norm37 = 37.0_f64.sqrt();
        assert!(
            (v_far_behind_rover[0] - (12.0 / norm37) as f32).abs() < 1e-5
                && (v_far_behind_rover[1] - (-2.0 / norm37) as f32).abs() < 1e-5,
            "rover far-behind got {v_far_behind_rover:?}"
        );
        //    SurfaceBoat: A=[0,0], B=[20,0], P=[-1,1], L_d=3.0 m, cruise=1.5 m/s -> s_line=-1, e_perp=1 <= 3.
        //    Hand derivation: along=sqrt(8), L=[sqrt(8)-1, 0], d=[sqrt(8), -1], ||d||=3.0,
        //    v = 1.5 * [sqrt(8)/3, -1/3] = [sqrt(2), -0.5].
        let v_behind_boat =
            pure_pursuit_velocity_ne([0.0, 0.0], [20.0, 0.0], [-1.0, 1.0], 1.5, 3.0);
        let exp_b_n = 2.0_f64.sqrt() as f32;
        assert!(
            (v_behind_boat[0] - exp_b_n).abs() < 1e-5 && (v_behind_boat[1] - (-0.5)).abs() < 1e-5,
            "boat behind-start got {v_behind_boat:?}, expected [{exp_b_n}, -0.5]"
        );
        //    SurfaceBoat far behind start: P=[-5,1], L_d=3 -> aims at A=[0,0], d=[5,-1], ||d||=sqrt(26).
        let v_far_behind_boat =
            pure_pursuit_velocity_ne([0.0, 0.0], [20.0, 0.0], [-5.0, 1.0], 1.5, 3.0);
        let norm26 = 26.0_f64.sqrt();
        assert!(
            (v_far_behind_boat[0] - (7.5 / norm26) as f32).abs() < 1e-5
                && (v_far_behind_boat[1] - (-1.5 / norm26) as f32).abs() < 1e-5,
            "boat far-behind got {v_far_behind_boat:?}"
        );

        // 7. Diagonal non-origin segment A=[3,4] -> B=[15,13] (len=15, u=[0.8, 0.6], L_d=4.0):
        //    7a. e_perp = 2.4 < L_d from pos=[8.44, 5.08] (foot=[7,7], s_line=5, along=3.2):
        //        L = [9.56, 8.92], d = [1.12, 3.84], ||d|| = 4.0, v = [0.56, 1.92].
        let v_diag_in = pure_pursuit_velocity_ne([3.0, 4.0], [15.0, 13.0], [8.44, 5.08], 2.0, 2.0);
        assert!(
            (v_diag_in[0] - 0.56).abs() < 1e-5 && (v_diag_in[1] - 1.92).abs() < 1e-5,
            "diagonal in-lookahead got {v_diag_in:?}"
        );
        //    7b. e_perp = 5.0 > L_d from pos=[4, 11] (foot=[7,7], s_line=5):
        //        L = [7, 7], d = [3, -4], ||d|| = 5.0, v = [1.2, -1.6].
        let v_diag_out = pure_pursuit_velocity_ne([3.0, 4.0], [15.0, 13.0], [4.0, 11.0], 2.0, 2.0);
        assert!(
            (v_diag_out[0] - 1.2).abs() < 1e-5 && (v_diag_out[1] - (-1.6)).abs() < 1e-5,
            "diagonal out-of-lookahead got {v_diag_out:?}"
        );

        // 8. Degenerate zero-length segment A == B = [3, 4] and exact DEGENERATE_DIST_M boundary:
        //    pos=[0,0]: d=[3,4], ||d||=5, v=[1.2, 1.6]; pos=[3-1e-6, 4]: d_norm == 1e-6 -> [0, 0].
        let v_deg = pure_pursuit_velocity_ne([3.0, 4.0], [3.0, 4.0], [0.0, 0.0], 2.0, 2.0);
        assert!(
            (v_deg[0] - 1.2).abs() < 1e-5 && (v_deg[1] - 1.6).abs() < 1e-5,
            "got {v_deg:?}"
        );
        assert_eq!(
            pure_pursuit_velocity_ne([1e-6, 0.0], [1e-6, 0.0], [0.0, 0.0], 2.0, 2.0),
            [0.0, 0.0]
        );
        let v_just_over = pure_pursuit_velocity_ne([2e-6, 0.0], [2e-6, 0.0], [0.0, 0.0], 2.0, 2.0);
        assert!((v_just_over[0] - 2.0).abs() < 1e-5 && v_just_over[1].abs() < 1e-5);

        // 8. Non-finite or zero speed -> [0.0, 0.0]; param2 acceptance override selection.
        assert_eq!(
            pure_pursuit_velocity_ne([0.0, 0.0], [f64::NAN, 0.0], [0.0, 0.0], 2.0, 2.0),
            [0.0, 0.0]
        );
        assert_eq!(effective_accept_radius_m(2.0, 0.0), 2.0);
        assert_eq!(effective_accept_radius_m(2.0, 5.0), 5.0);
        assert_eq!(
            domain_guidance_defaults(VehicleDomain::Rover),
            Some((2.0, 2.0))
        );
        assert_eq!(
            domain_guidance_defaults(VehicleDomain::SurfaceBoat),
            Some((1.5, 3.0))
        );
        assert_eq!(domain_guidance_defaults(VehicleDomain::Quadcopter), None);
    }

    // spec: mavlink-edge / Bounded sans-I/O 0xB1 mission transfer, candidate staging, and progress telemetry
    #[test]
    fn mission_item_validation_enforces_exact_contract_codes_and_order() {
        let base = wp_item(0, 10.0, 5.0, 0.0);
        assert_eq!(validate_mission_item(0, &base), Ok(()));

        // Frame 5 (GLOBAL_INT), finite param4, and boundary param2 overrides are valid.
        let mut alt_valid = base;
        alt_valid.frame = MAV_FRAME_GLOBAL_INT;
        alt_valid.param2 = 0.5;
        alt_valid.param4 = 90.0;
        assert_eq!(validate_mission_item(0, &alt_valid), Ok(()));
        alt_valid.param2 = 50.0;
        assert_eq!(validate_mission_item(0, &alt_valid), Ok(()));

        let mut bad = base;
        bad.mission_type = MAV_MISSION_TYPE_FENCE;
        assert_eq!(validate_mission_item(0, &bad), Err(MAV_MISSION_UNSUPPORTED));

        let mut bad = base;
        bad.seq = 1;
        assert_eq!(
            validate_mission_item(0, &bad),
            Err(MAV_MISSION_INVALID_SEQUENCE)
        );

        let mut bad = base;
        bad.command = 17;
        assert_eq!(validate_mission_item(0, &bad), Err(MAV_MISSION_UNSUPPORTED));

        let mut bad = base;
        bad.frame = 3;
        assert_eq!(
            validate_mission_item(0, &bad),
            Err(MAV_MISSION_UNSUPPORTED_FRAME)
        );

        for lat in [900_000_001, -900_000_001] {
            let mut bad = base;
            bad.x = lat;
            assert_eq!(
                validate_mission_item(0, &bad),
                Err(MAV_MISSION_INVALID_PARAM5_X)
            );
        }
        for lon in [1_800_000_001, -1_800_000_001] {
            let mut bad = base;
            bad.y = lon;
            assert_eq!(
                validate_mission_item(0, &bad),
                Err(MAV_MISSION_INVALID_PARAM6_Y)
            );
        }
        for z in [f32::NAN, f32::INFINITY] {
            let mut bad = base;
            bad.z = z;
            assert_eq!(
                validate_mission_item(0, &bad),
                Err(MAV_MISSION_INVALID_PARAM7)
            );
        }
        for p1 in [1.0, -0.1, f32::NAN] {
            let mut bad = base;
            bad.param1 = p1;
            assert_eq!(
                validate_mission_item(0, &bad),
                Err(MAV_MISSION_INVALID_PARAM1)
            );
        }
        for p2 in [-1.0, 0.49, 50.01, f32::NAN, f32::INFINITY] {
            let mut bad = base;
            bad.param2 = p2;
            assert_eq!(
                validate_mission_item(0, &bad),
                Err(MAV_MISSION_INVALID_PARAM2)
            );
        }
        for p3 in [1.0, -1.0, f32::NAN] {
            let mut bad = base;
            bad.param3 = p3;
            assert_eq!(
                validate_mission_item(0, &bad),
                Err(MAV_MISSION_INVALID_PARAM3)
            );
        }
        for p4 in [f32::INFINITY, f32::NEG_INFINITY] {
            let mut bad = base;
            bad.param4 = p4;
            assert_eq!(
                validate_mission_item(0, &bad),
                Err(MAV_MISSION_INVALID_PARAM4)
            );
        }
        let mut bad = base;
        bad.autocontinue = 0;
        assert_eq!(validate_mission_item(0, &bad), Err(MAV_MISSION_INVALID));
    }

    // spec: mavlink-edge / Bounded sans-I/O 0xB1 mission transfer, candidate staging, and progress telemetry
    #[test]
    fn upload_download_clear_retries_timeout_lost_ack_and_interleavings_match_reference_model() {
        let mut ctrl = MissionController::new();

        // 1 Hz periodic #42 MISSION_CURRENT boundary on empty store:
        assert_eq!(
            ctrl.poll_periodic_current(0),
            Some(lit_current(0, 65535, MISSION_STATE_NO_MISSION))
        );
        assert_eq!(ctrl.poll_periodic_current(999_999), None);
        assert_eq!(
            ctrl.poll_periodic_current(1_000_000),
            Some(lit_current(0, 65535, MISSION_STATE_NO_MISSION))
        );

        // Empty store download: #43 replies count = 0 targeting GCS; non-zero mission_type -> UNSUPPORTED.
        assert_eq!(
            ctrl.handle_mission_request_list(
                GCS,
                &MissionRequestListMsg {
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }
            ),
            vec![lit_count(GCS, 0)]
        );
        assert_eq!(
            ctrl.handle_mission_request_list(
                GCS,
                &MissionRequestListMsg {
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_RALLY,
                }
            ),
            vec![lit_ack(GCS, MAV_MISSION_UNSUPPORTED)]
        );

        // Zero-count upload -> INVALID; > 128 -> NO_SPACE; non-zero mission_type -> UNSUPPORTED.
        assert_eq!(
            ctrl.handle_mission_count(
                100_000,
                GCS,
                &MissionCountMsg {
                    count: 0,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }
            ),
            vec![lit_ack(GCS, MAV_MISSION_INVALID)]
        );
        assert_eq!(
            ctrl.handle_mission_count(
                100_000,
                GCS,
                &MissionCountMsg {
                    count: 129,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }
            ),
            vec![lit_ack(GCS, MAV_MISSION_NO_SPACE)]
        );
        assert_eq!(
            ctrl.handle_mission_count(
                100_000,
                GCS,
                &MissionCountMsg {
                    count: 2,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_FENCE,
                    opaque_id: 0,
                }
            ),
            vec![lit_ack(GCS, MAV_MISSION_UNSUPPORTED)]
        );

        // Upload 2 items with duplicate item 0, other-peer ignore, and exact 500 ms retry boundary.
        let wp0 = wp_item(0, 10.0, 0.0, 2.0);
        let wp1 = wp_item(1, 20.0, 5.0, 3.0);
        assert_eq!(
            ctrl.handle_mission_count(
                1_000_000,
                GCS,
                &MissionCountMsg {
                    count: 2,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }
            ),
            vec![lit_req(GCS, 0)]
        );
        assert_eq!(
            ctrl.handle_mission_item_int(1_100_000, OTHER_GCS, &wp0),
            vec![]
        );
        assert_eq!(
            ctrl.handle_mission_item_int(1_100_000, GCS, &wp0),
            vec![lit_req(GCS, 1)]
        );
        // Duplicate item 0 (with mutated coords) ignored silently without resetting deadline!
        let mut mutated_dup0 = wp0;
        mutated_dup0.x += 1000;
        assert_eq!(
            ctrl.handle_mission_item_int(1_500_000, GCS, &mutated_dup0),
            vec![]
        );
        // Exact 500 ms retry boundary from item 1 start (1_100_000).
        assert_eq!(ctrl.poll_upload_timers(1_599_999), vec![]);
        assert_eq!(ctrl.poll_upload_timers(1_600_000), vec![lit_req(GCS, 1)]);

        // Deliver item 1 addressed to (1, 1) with current = 1 -> normalized to 0, atomic swap commits!
        let mut wp1_with_current = wp1;
        wp1_with_current.current = 1;
        assert_eq!(
            ctrl.handle_mission_item_int(1_700_000, GCS, &wp1_with_current),
            vec![
                lit_ack(GCS, MAV_MISSION_ACCEPTED),
                lit_current(0, 2, MISSION_STATE_NOT_STARTED),
            ]
        );
        assert_eq!(ctrl.len(), 2);
        assert_eq!(ctrl.items()[0].wire.x, wp0.x);
        assert_eq!(ctrl.items()[1].wire.current, 0);
        // Commit burst resets 1 Hz timer:
        assert_eq!(ctrl.poll_periodic_current(2_699_999), None);
        assert_eq!(
            ctrl.poll_periodic_current(2_700_000),
            Some(lit_current(0, 2, MISSION_STATE_NOT_STARTED))
        );

        // Lost final ACK recovery (Finding 5): exact match on all fields except `current` replies
        // ACCEPTED; any target_system/target_component broadcast change, float-bit change, other
        // peer, or wrong item stays silent!
        assert_eq!(
            ctrl.handle_mission_item_int(1_800_000, GCS, &wp1_with_current),
            vec![lit_ack(GCS, MAV_MISSION_ACCEPTED)]
        );
        assert_eq!(
            ctrl.handle_mission_item_int(1_805_000, GCS, &wp1),
            vec![lit_ack(GCS, MAV_MISSION_ACCEPTED)]
        );
        for (tsys, tcomp) in [(0u8, 1u8), (1u8, 0u8), (0u8, 0u8)] {
            let mut broadcast_item = wp1;
            broadcast_item.target_system = tsys;
            broadcast_item.target_component = tcomp;
            assert_eq!(
                ctrl.handle_mission_item_int(1_806_000, GCS, &broadcast_item),
                vec![],
                "target ({tsys}, {tcomp}) change must stay silent"
            );
        }
        let mut neg_zero_z = wp1;
        neg_zero_z.z = -0.0;
        assert_eq!(
            ctrl.handle_mission_item_int(1_807_000, GCS, &neg_zero_z),
            vec![]
        );
        let mut diff_nan_p4 = wp1;
        diff_nan_p4.param4 = f32::from_bits(0x7fc0_0001);
        assert_eq!(
            ctrl.handle_mission_item_int(1_808_000, GCS, &diff_nan_p4),
            vec![]
        );
        assert_eq!(
            ctrl.handle_mission_item_int(1_810_000, OTHER_GCS, &wp1_with_current),
            vec![]
        );
        assert_eq!(ctrl.handle_mission_item_int(1_820_000, GCS, &wp0), vec![]);

        // Download round-trip: rewrites ONLY returned copy's target to peer (255, 190) and
        // preserves stored original (1, 1) target for lost-ACK matching; out-of-range -> INVALID_SEQUENCE.
        assert_eq!(
            ctrl.handle_mission_request_list(
                GCS,
                &MissionRequestListMsg {
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }
            ),
            vec![lit_count(GCS, 2)]
        );
        for (seq, exp) in [(0u16, &wp0), (1u16, &wp1)] {
            let dl = ctrl.handle_mission_request_int(
                GCS,
                &MissionRequestIntMsg {
                    seq,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                },
            );
            assert_eq!(dl.len(), 1);
            match &dl[0] {
                MavlinkMessage::MissionItemInt(got) => {
                    assert_item_literal_eq(got, exp, GCS.0, GCS.1, 0);
                }
                other => panic!("expected MissionItemInt, got {other:?}"),
            }
        }
        assert_eq!(
            ctrl.handle_mission_request_int(
                GCS,
                &MissionRequestIntMsg {
                    seq: 2,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }
            ),
            vec![lit_ack(GCS, MAV_MISSION_INVALID_SEQUENCE)]
        );
        // Download did not mutate stored original targets (1, 1):
        assert_eq!(
            ctrl.handle_mission_item_int(1_850_000, GCS, &wp1),
            vec![lit_ack(GCS, MAV_MISSION_ACCEPTED)]
        );

        // Timer upload timeout at exact 1_500 ms leaves active store untouched:
        assert_eq!(
            ctrl.handle_mission_count(
                2_000_000,
                GCS,
                &MissionCountMsg {
                    count: 1,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }
            ),
            vec![lit_req(GCS, 0)]
        );
        assert_eq!(ctrl.poll_upload_timers(2_499_999), vec![]);
        assert_eq!(ctrl.poll_upload_timers(2_500_000), vec![lit_req(GCS, 0)]);
        assert_eq!(ctrl.poll_upload_timers(2_999_999), vec![]);
        assert_eq!(ctrl.poll_upload_timers(3_000_000), vec![lit_req(GCS, 0)]);
        assert_eq!(ctrl.poll_upload_timers(3_499_999), vec![]);
        assert_eq!(
            ctrl.poll_upload_timers(3_500_000),
            vec![lit_ack(GCS, MAV_MISSION_OPERATION_CANCELLED)]
        );
        assert!(!ctrl.has_active_upload());
        assert_eq!(ctrl.len(), 2);

        // Inbound deadline expiry: item arriving at exact item_started_us + 1_500_000 cancels
        // staging without committing!
        let wp_b = wp_item(0, 99.0, 99.0, 0.0);
        assert_eq!(
            ctrl.handle_mission_count(
                3_600_000,
                OTHER_GCS,
                &MissionCountMsg {
                    count: 1,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }
            ),
            vec![lit_req(OTHER_GCS, 0)]
        );
        assert_eq!(
            ctrl.handle_mission_item_int(5_100_000, OTHER_GCS, &wp_b),
            vec![lit_ack(OTHER_GCS, MAV_MISSION_OPERATION_CANCELLED)]
        );
        assert!(!ctrl.has_active_upload());
        assert_eq!(ctrl.len(), 2);

        // Interleaving 1: Idle A -> COUNT B -> MISSION_START A -> late item B ignored, store stays A.
        assert_eq!(
            ctrl.handle_mission_count(
                6_000_000,
                OTHER_GCS,
                &MissionCountMsg {
                    count: 1,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }
            ),
            vec![lit_req(OTHER_GCS, 0)]
        );
        let (start_mode, start_out) = ctrl
            .start(
                6_100_000,
                0.0,
                0.0,
                [0.0; 5],
                [0.0, 0.0],
                VehicleDomain::Rover,
            )
            .expect("start succeeds");
        assert!(matches!(
            start_mode,
            CompanionMode::AutonomousVelocity { .. }
        ));
        assert_eq!(
            start_out,
            vec![
                lit_ack(OTHER_GCS, MAV_MISSION_OPERATION_CANCELLED),
                lit_current(0, 2, MISSION_STATE_ACTIVE),
            ]
        );
        assert_eq!(
            ctrl.handle_mission_item_int(6_200_000, OTHER_GCS, &wp_b),
            vec![]
        );
        assert_eq!(ctrl.len(), 2);
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Running);

        // While Running: upload COUNT and CLEAR_ALL are rejected with MAV_MISSION_DENIED.
        assert_eq!(
            ctrl.handle_mission_count(
                6_300_000,
                GCS,
                &MissionCountMsg {
                    count: 1,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }
            ),
            vec![lit_ack(GCS, MAV_MISSION_DENIED)]
        );
        assert_eq!(
            ctrl.handle_mission_clear_all(
                6_300_000,
                GCS,
                &MissionClearAllMsg {
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }
            ),
            vec![lit_ack(GCS, MAV_MISSION_DENIED)]
        );

        // Interleaving 2: Paused A -> COUNT B -> Continue A -> cancels B, late item B ignored.
        let (pause_mode, pause_out) = ctrl.pause(6_400_000).unwrap();
        assert_eq!(pause_mode, CompanionMode::HoldPosition);
        assert_eq!(pause_out, vec![lit_current(0, 2, MISSION_STATE_PAUSED)]);
        assert_eq!(
            ctrl.handle_mission_count(
                6_500_000,
                OTHER_GCS,
                &MissionCountMsg {
                    count: 1,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }
            ),
            vec![lit_req(OTHER_GCS, 0)]
        );
        let (cont_mode, cont_out) = ctrl
            .resume(6_600_000, [0.0, 0.0], VehicleDomain::Rover)
            .expect("continue succeeds");
        assert!(matches!(
            cont_mode,
            CompanionMode::AutonomousVelocity { .. }
        ));
        assert_eq!(
            cont_out,
            vec![
                lit_ack(OTHER_GCS, MAV_MISSION_OPERATION_CANCELLED),
                lit_current(0, 2, MISSION_STATE_ACTIVE),
            ]
        );
        assert_eq!(
            ctrl.handle_mission_item_int(6_700_000, OTHER_GCS, &wp_b),
            vec![]
        );
        assert_eq!(ctrl.len(), 2);
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Running);

        // Interleaving 3: Paused A -> COUNT B -> MISSION_CLEAR_ALL -> clears A & cancels B; late item B ignored.
        let (p2_mode, p2_out) = ctrl.pause(6_800_000).unwrap();
        assert_eq!(p2_mode, CompanionMode::HoldPosition);
        assert_eq!(p2_out, vec![lit_current(0, 2, MISSION_STATE_PAUSED)]);
        assert_eq!(
            ctrl.handle_mission_count(
                6_900_000,
                OTHER_GCS,
                &MissionCountMsg {
                    count: 1,
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                    opaque_id: 0,
                }
            ),
            vec![lit_req(OTHER_GCS, 0)]
        );
        assert_eq!(
            ctrl.handle_mission_clear_all(
                7_000_000,
                GCS,
                &MissionClearAllMsg {
                    target_system: 1,
                    target_component: 1,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                }
            ),
            vec![
                lit_ack(GCS, MAV_MISSION_ACCEPTED),
                lit_current(0, 65535, MISSION_STATE_NO_MISSION),
            ]
        );
        assert_eq!(
            ctrl.handle_mission_item_int(7_100_000, OTHER_GCS, &wp_b),
            vec![]
        );
        assert!(ctrl.is_empty());
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Idle);
    }

    // spec: mavlink-edge / Single-shot mission execution commands, 0xB1 reporting, and fail-closed authority takeover
    #[test]
    fn set_current_224_endpoint_histories_match_reference_model_running_paused_and_completed_reset()
    {
        // Test-owned reference model for the judge-approved §4 224 endpoint invariant:
        // Four stored waypoints [0, 1, 2, 3], START(first=0, last=1), then 224(seq=3, reset=0):
        // - If selected > last_seq, last_seq becomes selected (3); otherwise last_seq is retained.
        // - Selection bursts #42 and never starts or resumes motion alone.
        // - Reaching the final waypoint emits #46, reports Completed, and stages HoldPosition.
        let plan = [
            wp_item(0, 10.0, 0.0, 2.0),
            wp_item(1, 20.0, 0.0, 2.0),
            wp_item(2, 30.0, 0.0, 2.0),
            wp_item(3, 40.0, 0.0, 2.0),
        ];

        // History A: START(0, 1) -> 224(3, 0) while Running -> reaches WP 3 -> #46(3) + Completed + HoldPosition.
        let mut ctrl = MissionController::new();
        upload_items(&mut ctrl, 100_000, &plan);
        let _ = ctrl
            .start(
                200_000,
                0.0,
                1.0,
                [0.0; 5],
                [0.0, 0.0],
                VehicleDomain::Rover,
            )
            .unwrap();
        assert_eq!((ctrl.current_seq(), ctrl.last_seq()), (0, 1));
        let (mode_upd, burst) = ctrl
            .set_current(300_000, 3.0, 0.0, Some([5.0, 0.0]), VehicleDomain::Rover)
            .unwrap();
        assert!(matches!(
            mode_upd,
            Some(CompanionMode::AutonomousVelocity { .. })
        ));
        assert_eq!((ctrl.current_seq(), ctrl.last_seq()), (3, 3));
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Running);
        assert!(matches!(
            burst.as_slice(),
            [MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                seq: 3,
                total: 4,
                mission_state: MISSION_STATE_ACTIVE,
                ..
            })]
        ));
        // -1.0 keeps current_seq unchanged and bursts #42; reset=1.0 on Running does not pause;
        // reset=0.0 on Completed keeps Completed.
        let (_, keep_burst) = ctrl
            .set_current(310_000, -1.0, 1.0, Some([5.0, 0.0]), VehicleDomain::Rover)
            .unwrap();
        assert_eq!((ctrl.current_seq(), ctrl.last_seq()), (3, 3));
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Running);
        assert!(matches!(
            keep_burst.as_slice(),
            [MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                seq: 3,
                total: 4,
                mission_state: MISSION_STATE_ACTIVE,
                ..
            })]
        ));
        let (done_mode, done_msgs) = ctrl.step_guidance(400_000, [40.0, 0.0], VehicleDomain::Rover);
        assert_eq!(done_mode, Some(CompanionMode::HoldPosition));
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Completed);
        assert!(matches!(
            done_msgs.as_slice(),
            [
                MavlinkMessage::MissionItemReached(MissionItemReachedMsg { seq: 3 }),
                MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                    seq: 3,
                    total: 4,
                    mission_state: MISSION_STATE_COMPLETE,
                    ..
                })
            ]
        ));
        // On Completed with reset = 0.0, state stays Completed.
        let (stay_mode, _) = ctrl
            .set_current(410_000, 0.0, 0.0, Some([40.0, 0.0]), VehicleDomain::Rover)
            .unwrap();
        assert!(stay_mode.is_none());
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Completed);

        // History B: START(0, 1) -> Pause -> 224(3, 0) while Paused -> stays Paused (no motion!)
        // -> explicit Continue -> reaches WP 3 -> #46(3) + Completed + HoldPosition.
        let mut ctrl = MissionController::new();
        upload_items(&mut ctrl, 100_000, &plan);
        let _ = ctrl
            .start(
                200_000,
                0.0,
                1.0,
                [0.0; 5],
                [0.0, 0.0],
                VehicleDomain::Rover,
            )
            .unwrap();
        let _ = ctrl.pause(250_000).unwrap();
        let (mode_upd, burst) = ctrl
            .set_current(300_000, 3.0, 0.0, Some([5.0, 0.0]), VehicleDomain::Rover)
            .unwrap();
        assert!(mode_upd.is_none()); // selection alone never starts/resumes motion
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Paused);
        assert_eq!((ctrl.current_seq(), ctrl.last_seq()), (3, 3));
        assert!(matches!(
            burst.as_slice(),
            [MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                seq: 3,
                total: 4,
                mission_state: MISSION_STATE_PAUSED,
                ..
            })]
        ));
        let (step_while_paused, msgs_while_paused) =
            ctrl.step_guidance(320_000, [40.0, 0.0], VehicleDomain::Rover);
        assert!(step_while_paused.is_none() && msgs_while_paused.is_empty());
        // Selecting an earlier index (2 <= last_seq 3) retains last_seq == 3!
        let _ = ctrl
            .set_current(330_000, 2.0, 0.0, Some([5.0, 0.0]), VehicleDomain::Rover)
            .unwrap();
        assert_eq!((ctrl.current_seq(), ctrl.last_seq()), (2, 3));
        // Explicit Continue from Paused advances 2 -> 3 -> Completed + HoldPosition.
        let (cont_mode, _) = ctrl
            .resume(350_000, [25.0, 0.0], VehicleDomain::Rover)
            .unwrap();
        assert!(matches!(
            cont_mode,
            CompanionMode::AutonomousVelocity { .. }
        ));
        let (leg3_mode, leg3_msgs) = ctrl.step_guidance(400_000, [30.0, 0.0], VehicleDomain::Rover);
        assert!(matches!(
            leg3_mode,
            Some(CompanionMode::AutonomousVelocity { .. })
        ));
        assert!(matches!(
            leg3_msgs.as_slice(),
            [
                MavlinkMessage::MissionItemReached(MissionItemReachedMsg { seq: 2 }),
                MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                    seq: 3,
                    total: 4,
                    mission_state: MISSION_STATE_ACTIVE,
                    ..
                })
            ]
        ));
        let (end_mode, end_msgs) = ctrl.step_guidance(450_000, [40.0, 0.0], VehicleDomain::Rover);
        assert_eq!(end_mode, Some(CompanionMode::HoldPosition));
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Completed);
        assert!(matches!(
            end_msgs[0],
            MavlinkMessage::MissionItemReached(MissionItemReachedMsg { seq: 3 })
        ));

        // History C: START(0, 1) -> reaches WP 0 & WP 1 -> Completed -> 224(3, 1) reset ->
        // transitions Completed -> Paused at (3, 3) with no motion -> explicit Continue -> reaches WP 3 -> Completed + HoldPosition.
        let mut ctrl = MissionController::new();
        upload_items(&mut ctrl, 100_000, &plan);
        let _ = ctrl
            .start(
                200_000,
                0.0,
                1.0,
                [0.0; 5],
                [0.0, 0.0],
                VehicleDomain::Rover,
            )
            .unwrap();
        let _ = ctrl.step_guidance(250_000, [10.0, 0.0], VehicleDomain::Rover);
        let (fin1, _) = ctrl.step_guidance(300_000, [20.0, 0.0], VehicleDomain::Rover);
        assert_eq!(fin1, Some(CompanionMode::HoldPosition));
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Completed);
        assert_eq!((ctrl.current_seq(), ctrl.last_seq()), (1, 1));
        // Reset with 224(3, 1) -> Paused at (3, 3), no motion started!
        let (reset_mode, reset_burst) = ctrl
            .set_current(350_000, 3.0, 1.0, Some([20.0, 0.0]), VehicleDomain::Rover)
            .unwrap();
        assert!(reset_mode.is_none());
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Paused);
        assert_eq!((ctrl.current_seq(), ctrl.last_seq()), (3, 3));
        assert!(matches!(
            reset_burst.as_slice(),
            [MavlinkMessage::MissionCurrent(MissionCurrentMsg {
                seq: 3,
                total: 4,
                mission_state: MISSION_STATE_PAUSED,
                ..
            })]
        ));
        // Explicit Continue drives to WP 3 and completes cleanly.
        let _ = ctrl
            .resume(400_000, [20.0, 0.0], VehicleDomain::Rover)
            .unwrap();
        let (fin3, fin3_msgs) = ctrl.step_guidance(450_000, [40.0, 0.0], VehicleDomain::Rover);
        assert_eq!(fin3, Some(CompanionMode::HoldPosition));
        assert_eq!(ctrl.runner_state(), MissionRunnerState::Completed);
        assert_eq!(
            fin3_msgs,
            vec![lit_reached(3), lit_current(3, 4, MISSION_STATE_COMPLETE)]
        );

        // 224 error codes (Finding 7): ALL finite integral out-of-range indices (both signs,
        // including > 2^24 and f32::MAX/MIN) return MAV_RESULT_FAILED (4) on both empty and loaded
        // stores; non-finite / fractional / invalid reset return MAV_RESULT_DENIED (2).
        for out_of_range in [
            4.0,
            -2.0,
            16_777_218.0,
            -16_777_218.0,
            1.0e20,
            -1.0e20,
            f32::MAX,
            f32::MIN,
        ] {
            assert_eq!(
                ctrl.set_current(500_000, out_of_range, 0.0, None, VehicleDomain::Rover),
                Err(MAV_RESULT_FAILED),
                "loaded store 224({out_of_range}) must return MAV_RESULT_FAILED"
            );
        }
        let mut empty = MissionController::new();
        for empty_seq in [
            -1.0,
            0.0,
            -2.0,
            16_777_218.0,
            -16_777_218.0,
            f32::MAX,
            f32::MIN,
        ] {
            assert_eq!(
                empty.set_current(500_000, empty_seq, 0.0, None, VehicleDomain::Rover),
                Err(MAV_RESULT_FAILED),
                "empty store 224({empty_seq}) must return MAV_RESULT_FAILED"
            );
        }
        for bad_param in [1.5, -0.5, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                ctrl.set_current(500_000, bad_param, 0.0, None, VehicleDomain::Rover),
                Err(MAV_RESULT_DENIED)
            );
        }
        assert_eq!(
            ctrl.set_current(500_000, 1.0, 2.0, None, VehicleDomain::Rover),
            Err(MAV_RESULT_DENIED)
        );
    }
}
