// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Static route validation, initial/delta `LinkState` snapshots, single-slot stop-cancellation P0
//! command queues, ground-side `Walk` pre-entry velocity invalidation, bounded `P1`/`P2` COP
//! queues, and reserved-P0 `t_next_p0` full-datagram radio admission (`openspec/specs/bblink-ipc/spec.md`).

use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};

use bbwire::VehicleDomain;

use crate::fragment::{SINGLE_COP_MAX, encode_cop_rf_frames};
use crate::ipc::{
    COP_LINK_STATE_KEY, CmdRejectReason, CopPriority, IpcFrame, IpcLinkTier,
    MAX_SUPERVISORY_TTL_US, MAX_TELEOP_TTL_US, SupervisoryCommand, UXS_SUPERVISORY_CMD,
    UXS_TELEOP_VELOCITY, VEL_FRAME_BODY_NED, VEL_FRAME_LOCAL_NED,
};

/// Bounded `P1` COP queue limits (`4`/peer, `16` global, `10 s` TTL).
pub const P1_MAX_PER_PEER: usize = 4;
pub const P1_MAX_GLOBAL: usize = 16;
pub const P1_TTL_US: u64 = 10_000_000;

/// Bounded `P2` COP queue limits (`1`/peer latest-wins, `16` global, `1 s` TTL).
pub const P2_MAX_GLOBAL: usize = 16;
pub const P2_TTL_US: u64 = 1_000_000;

/// Static vehicle route configuration entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VehicleRoute {
    pub sysid: u8,
    pub dest_hash: [u8; 16],
    pub domain: VehicleDomain,
}

/// Validated startup table of individually unique vehicle routes and explicit COP peers.
#[derive(Debug, Clone)]
pub struct RouteTable {
    by_sysid: BTreeMap<u8, VehicleRoute>,
    by_dest: HashMap<[u8; 16], u8>,
    cop_peers: HashSet<[u8; 16]>,
}

impl RouteTable {
    /// Builds and validates static vehicle routes and explicit COP peers.
    /// Rejects `sysid` outside `1..=254`, `[0; 16]` hashes, duplicate `sysid` (even across
    /// domains), and duplicate `dest_hash`.
    pub fn new(vehicles: &[VehicleRoute], cop_peers: &[[u8; 16]]) -> Result<Self, String> {
        let mut by_sysid = BTreeMap::new();
        let mut by_dest = HashMap::new();
        for &v in vehicles {
            if v.sysid == 0 || v.sysid == u8::MAX {
                return Err(format!("vehicle sysid {} out of range 1..=254", v.sysid));
            }
            if v.dest_hash == COP_LINK_STATE_KEY {
                return Err("vehicle dest_hash [0; 16] is reserved for COP LinkState".to_string());
            }
            if by_sysid.insert(v.sysid, v).is_some() {
                return Err(format!("duplicate vehicle sysid {}", v.sysid));
            }
            if by_dest.insert(v.dest_hash, v.sysid).is_some() {
                return Err(format!("duplicate vehicle dest_hash {:02x?}", v.dest_hash));
            }
        }
        let mut peers = HashSet::new();
        for &peer in cop_peers {
            if peer == COP_LINK_STATE_KEY {
                return Err("COP peer dest_hash [0; 16] is forbidden".to_string());
            }
            if !peers.insert(peer) {
                return Err(format!("duplicate COP peer dest_hash {peer:02x?}"));
            }
        }
        Ok(Self {
            by_sysid,
            by_dest,
            cop_peers: peers,
        })
    }

    #[must_use]
    pub fn by_sysid(&self, sysid: u8) -> Option<VehicleRoute> {
        self.by_sysid.get(&sysid).copied()
    }

    #[must_use]
    pub fn sysid_for_dest(&self, dest_hash: &[u8; 16]) -> Option<u8> {
        self.by_dest.get(dest_hash).copied()
    }

    #[must_use]
    pub fn is_cop_peer(&self, peer_dest_hash: &[u8; 16]) -> bool {
        *peer_dest_hash != COP_LINK_STATE_KEY && self.cop_peers.contains(peer_dest_hash)
    }

    pub fn vehicles_ascending(&self) -> impl Iterator<Item = VehicleRoute> + '_ {
        self.by_sysid.values().copied()
    }
}

/// Queued P0 `TeleopVelocity` slot (depth 1 per vehicle).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QueuedVelocity {
    pub sysid: u8,
    pub created_mono_us: u64,
    pub deadline_mono_us: u64,
    pub frame: u8,
    pub vx_m_s: f32,
    pub vy_m_s: f32,
    pub vz_m_s: f32,
    pub yaw_rate_rad_s: f32,
}

impl QueuedVelocity {
    /// Encodes the normative `20 B` RF payload `[0x02, remaining_ttl_ms:u16, frame:u8, 4xf32]`
    /// using total flooring; returns `None` if expired or floored to `0 ms`.
    #[must_use]
    pub fn encode_rf(&self, tx_now_us: u64) -> Option<[u8; 20]> {
        let rem_us = self.deadline_mono_us.checked_sub(tx_now_us)?;
        let rem_ms = u16::try_from(rem_us / 1_000).ok()?;
        if rem_ms == 0 || rem_ms > 300 {
            return None;
        }
        let mut out = [0u8; 20];
        out[0] = UXS_TELEOP_VELOCITY;
        out[1..3].copy_from_slice(&rem_ms.to_le_bytes());
        out[3] = self.frame;
        out[4..8].copy_from_slice(&self.vx_m_s.to_le_bytes());
        out[8..12].copy_from_slice(&self.vy_m_s.to_le_bytes());
        out[12..16].copy_from_slice(&self.vz_m_s.to_le_bytes());
        out[16..20].copy_from_slice(&self.yaw_rate_rad_s.to_le_bytes());
        Some(out)
    }
}

/// Queued P0 `SupervisoryCmd` slot (depth 1 per vehicle).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QueuedSupervisory {
    pub sysid: u8,
    pub created_mono_us: u64,
    pub deadline_mono_us: u64,
    pub cmd: SupervisoryCommand,
    pub param: f32,
}

impl QueuedSupervisory {
    /// Encodes the normative `8 B` RF payload `[0x03, remaining_ttl_ms:u16, cmd:u8, param:f32]`
    /// using total flooring; returns `None` if expired or floored to `0 ms`.
    #[must_use]
    pub fn encode_rf(&self, tx_now_us: u64) -> Option<[u8; 8]> {
        let rem_us = self.deadline_mono_us.checked_sub(tx_now_us)?;
        let rem_ms = u16::try_from(rem_us / 1_000).ok()?;
        if rem_ms == 0 || rem_ms > 2_000 {
            return None;
        }
        let mut out = [0u8; 8];
        out[0] = UXS_SUPERVISORY_CMD;
        out[1..3].copy_from_slice(&rem_ms.to_le_bytes());
        out[3] = self.cmd as u8;
        out[4..8].copy_from_slice(&self.param.to_le_bytes());
        Some(out)
    }
}

struct VehicleQueueState {
    route: VehicleRoute,
    tier: IpcLinkTier,
    last_high_rate_entry_mono_us: u64,
    /// Ground-side `Walk` transition fence: any legged `TeleopVelocity` created before this instant
    /// is invalidated on `Walk` entry/exit so queued old velocity cannot move a re-entered `Walk`.
    last_walk_entry_mono_us: u64,
    velocity: Option<QueuedVelocity>,
    supervisory: Option<QueuedSupervisory>,
}

/// Queued COP outbound item (`P1` or `P2`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct QueuedCop {
    pub peer_dest_hash: [u8; 16],
    pub priority: CopPriority,
    pub enqueued_us: u64,
    pub expires_us: u64,
    pub payload: Vec<u8>,
}

/// Radio airtime & reserved-P0 admission parameters for one shared link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RadioAdmission {
    /// Earliest reserved C2 or health service time (even when P0 is empty); `None` if unknown.
    pub t_next_p0_us: Option<u64>,
    /// Effective link bitrate (`bits/s`) used to compute full occupied airtime; `None` if unknown.
    pub bitrate_bps: Option<u64>,
    /// Fixed per-datagram radio/MAC turnaround overhead (`us`); `None` if unknown.
    pub per_packet_overhead_us: Option<u64>,
}

impl RadioAdmission {
    /// Computes full occupied airtime in microseconds (rounded up) for a complete datagram of
    /// `complete_datagram_bytes`, returning `None` if bitrate or overhead is unknown or zero.
    #[must_use]
    pub fn airtime_us(&self, complete_datagram_bytes: usize) -> Option<u64> {
        let bps = self.bitrate_bps?;
        let overhead = self.per_packet_overhead_us?;
        if bps == 0 {
            return None;
        }
        let bits = u128::try_from(complete_datagram_bytes).ok()? * 8;
        let tx_us = (bits * 1_000_000).div_ceil(u128::from(bps));
        u64::try_from(tx_us)
            .ok()
            .and_then(|v| v.checked_add(overhead))
    }

    /// Returns `true` iff both `t_next_p0_us` and full occupied airtime are known and the packet
    /// completes at or before `t_next_p0_us`.
    #[must_use]
    pub fn can_admit_bulk(&self, now_us: u64, complete_datagram_bytes: usize) -> bool {
        let Some(t_next_p0) = self.t_next_p0_us else {
            return false;
        };
        let Some(t_air) = self.airtime_us(complete_datagram_bytes) else {
            return false;
        };
        now_us
            .checked_add(t_air)
            .is_some_and(|finish_us| finish_us <= t_next_p0)
    }
}

/// Pending outbound COP fragments for one in-flight HaLow object (discarded on cutover).
struct OutboundFragQueue {
    peer_dest_hash: [u8; 16],
    priority: CopPriority,
    expires_us: u64,
    remaining: VecDeque<Vec<u8>>,
}

/// Next RF inner payload selected by the scheduler (`P0 > P1 > P2`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ScheduledRfTx {
    UxsVelocity {
        dest_hash: [u8; 16],
        sysid: u8,
        payload: [u8; 20],
    },
    UxsSupervisory {
        dest_hash: [u8; 16],
        sysid: u8,
        payload: [u8; 8],
    },
    CopFrame {
        peer_dest_hash: [u8; 16],
        priority: CopPriority,
        payload: Vec<u8>,
    },
}

/// Ground-node P0/P1/P2 scheduler enforcing `#128` + `#168` admission, cancellation, and cutover.
pub struct GroundScheduler {
    routes: RouteTable,
    cop_tier: IpcLinkTier,
    cop_budget_bps: u32,
    vehicles: BTreeMap<u8, VehicleQueueState>,
    p1: VecDeque<QueuedCop>,
    p2: VecDeque<QueuedCop>,
    active_frags: Option<OutboundFragQueue>,
}

impl GroundScheduler {
    #[must_use]
    pub fn new(
        routes: RouteTable,
        initial_cop_tier: IpcLinkTier,
        initial_vehicle_tiers: &HashMap<u8, IpcLinkTier>,
        now_us: u64,
    ) -> Self {
        let mut vehicles = BTreeMap::new();
        for route in routes.vehicles_ascending() {
            let tier = initial_vehicle_tiers
                .get(&route.sysid)
                .copied()
                .unwrap_or(initial_cop_tier);
            vehicles.insert(
                route.sysid,
                VehicleQueueState {
                    route,
                    tier,
                    last_high_rate_entry_mono_us: if tier == IpcLinkTier::MeshHighRate {
                        now_us
                    } else {
                        0
                    },
                    last_walk_entry_mono_us: 0,
                    velocity: None,
                    supervisory: None,
                },
            );
        }
        Self {
            routes,
            cop_tier: initial_cop_tier,
            cop_budget_bps: 0,
            vehicles,
            p1: VecDeque::new(),
            p2: VecDeque::new(),
            active_frags: None,
        }
    }

    #[must_use]
    pub const fn routes(&self) -> &RouteTable {
        &self.routes
    }

    #[must_use]
    pub const fn cop_tier(&self) -> IpcLinkTier {
        self.cop_tier
    }

    #[must_use]
    pub fn vehicle_tier(&self, sysid: u8) -> Option<IpcLinkTier> {
        self.vehicles.get(&sysid).map(|v| v.tier)
    }

    /// Builds the full per-key initial `LinkState` snapshot emitted after every `Ready`:
    /// `[0; 16]` (COP) first, then every configured vehicle ascending by `sysid`.
    #[must_use]
    pub fn initial_link_state_snapshot(&self) -> Vec<IpcFrame> {
        let mut out = Vec::with_capacity(1 + self.vehicles.len());
        out.push(self.cop_link_state_frame());
        for v in self.vehicles.values() {
            out.push(IpcFrame::LinkState {
                dest_hash: v.route.dest_hash,
                link_tier: v.tier,
                pli_suppressed: false,
                max_cop_payload: 0,
                cop_budget_bps: 0,
            });
        }
        out
    }

    #[must_use]
    pub const fn cop_link_state_frame(&self) -> IpcFrame {
        IpcFrame::LinkState {
            dest_hash: COP_LINK_STATE_KEY,
            link_tier: self.cop_tier,
            pli_suppressed: self.cop_tier.pli_suppressed(),
            max_cop_payload: self.cop_tier.max_cop_payload(),
            cop_budget_bps: if matches!(self.cop_tier, IpcLinkTier::Unavailable) {
                0
            } else {
                self.cop_budget_bps
            },
        }
    }

    /// Updates COP tier and budget; discards unsent outbound fragments and P2 items on cutover to
    /// LoRa/`Unavailable`. Returns `Some(LinkState)` only when the `[0; 16]` record changed.
    pub fn set_cop_state(&mut self, tier: IpcLinkTier, cop_budget_bps: u32) -> Option<IpcFrame> {
        let effective_budget = if tier == IpcLinkTier::Unavailable {
            0
        } else {
            cop_budget_bps
        };
        if self.cop_tier == tier && self.cop_budget_bps == effective_budget {
            return None;
        }
        self.cop_tier = tier;
        self.cop_budget_bps = effective_budget;
        if tier != IpcLinkTier::MeshHighRate {
            self.active_frags = None;
            self.p2.clear();
            if tier == IpcLinkTier::Unavailable {
                self.p1.clear();
            } else {
                // On LoRa, drop any queued P1 objects exceeding single-packet 382 B limit.
                self.p1.retain(|item| item.payload.len() <= SINGLE_COP_MAX);
            }
        }
        Some(self.cop_link_state_frame())
    }

    /// Updates a vehicle's link tier; records `last_high_rate_entry_mono_us` on entry into
    /// `MeshHighRate` and clears queued velocity on drop to LoRa/`Unavailable`.
    /// Returns `Some(LinkState)` only when that vehicle's tier changed.
    pub fn set_vehicle_tier(
        &mut self,
        sysid: u8,
        tier: IpcLinkTier,
        now_us: u64,
    ) -> Option<IpcFrame> {
        let v = self.vehicles.get_mut(&sysid)?;
        if v.tier == tier {
            return None;
        }
        v.tier = tier;
        if tier == IpcLinkTier::MeshHighRate {
            v.last_high_rate_entry_mono_us = now_us;
        } else {
            v.velocity = None;
        }
        Some(IpcFrame::LinkState {
            dest_hash: v.route.dest_hash,
            link_tier: v.tier,
            pli_suppressed: false,
            max_cop_payload: 0,
            cop_budget_bps: 0,
        })
    }

    /// Enqueues an inbound `0x02 TeleopVelocity` from IPC, returning `Err(Box<CmdReject>)` on refusal.
    #[allow(clippy::too_many_arguments)]
    pub fn enqueue_velocity(
        &mut self,
        sysid: u8,
        created_mono_us: u64,
        deadline_mono_us: u64,
        frame: u8,
        vx_m_s: f32,
        vy_m_s: f32,
        vz_m_s: f32,
        yaw_rate_rad_s: f32,
        read_mono_us: u64,
    ) -> Result<(), Box<IpcFrame>> {
        let reject = |reason: CmdRejectReason| {
            Box::new(IpcFrame::CmdReject {
                sysid,
                rejected_type: UXS_TELEOP_VELOCITY,
                rejected_cmd: 0x00,
                reason,
            })
        };
        let Some(v) = self.vehicles.get_mut(&sysid) else {
            return Err(reject(CmdRejectReason::UnmappedSysid));
        };
        if (frame != VEL_FRAME_LOCAL_NED && frame != VEL_FRAME_BODY_NED)
            || !vx_m_s.is_finite()
            || !vy_m_s.is_finite()
            || !vz_m_s.is_finite()
            || !yaw_rate_rad_s.is_finite()
        {
            return Err(reject(CmdRejectReason::InvalidFields));
        }
        let Some(span) = deadline_mono_us.checked_sub(created_mono_us) else {
            return Err(reject(CmdRejectReason::ExpiredOrFuture));
        };
        if span == 0
            || span > MAX_TELEOP_TTL_US
            || created_mono_us > read_mono_us
            || deadline_mono_us <= read_mono_us
        {
            return Err(reject(CmdRejectReason::ExpiredOrFuture));
        }
        if v.tier != IpcLinkTier::MeshHighRate {
            return Err(reject(CmdRejectReason::VelocityUnavailableTier));
        }
        if created_mono_us < v.last_high_rate_entry_mono_us {
            return Err(reject(CmdRejectReason::ExpiredOrFuture));
        }
        let is_legged = matches!(
            v.route.domain,
            VehicleDomain::Biped | VehicleDomain::Quadruped
        );
        if is_legged && created_mono_us < v.last_walk_entry_mono_us {
            return Err(reject(CmdRejectReason::ExpiredOrFuture));
        }
        v.velocity = Some(QueuedVelocity {
            sysid,
            created_mono_us,
            deadline_mono_us,
            frame,
            vx_m_s,
            vy_m_s,
            vz_m_s,
            yaw_rate_rad_s,
        });
        Ok(())
    }

    /// Enqueues an inbound `0x03 SupervisoryCmd` from IPC enforcing single-slot stop cancellation
    /// and ground-side `Walk` pre-entry velocity invalidation.
    pub fn enqueue_supervisory(
        &mut self,
        sysid: u8,
        created_mono_us: u64,
        deadline_mono_us: u64,
        raw_cmd: u8,
        param: f32,
        read_mono_us: u64,
    ) -> Result<(), Box<IpcFrame>> {
        let reject = |reason: CmdRejectReason| {
            Box::new(IpcFrame::CmdReject {
                sysid,
                rejected_type: UXS_SUPERVISORY_CMD,
                rejected_cmd: raw_cmd,
                reason,
            })
        };
        let Some(v) = self.vehicles.get_mut(&sysid) else {
            return Err(reject(CmdRejectReason::UnmappedSysid));
        };
        let Some(cmd) = SupervisoryCommand::from_byte(raw_cmd) else {
            return Err(reject(CmdRejectReason::InvalidFields));
        };
        if !cmd.validate_for_domain(param, v.route.domain) {
            return Err(reject(CmdRejectReason::InvalidFields));
        }
        let Some(span) = deadline_mono_us.checked_sub(created_mono_us) else {
            return Err(reject(CmdRejectReason::ExpiredOrFuture));
        };
        if span == 0
            || span > MAX_SUPERVISORY_TTL_US
            || created_mono_us > read_mono_us
            || deadline_mono_us <= read_mono_us
        {
            return Err(reject(CmdRejectReason::ExpiredOrFuture));
        }

        // Purge any already-expired slot before collision checks.
        if v.supervisory
            .is_some_and(|existing| existing.deadline_mono_us <= read_mono_us)
        {
            v.supervisory = None;
        }

        if let Some(existing) = v.supervisory {
            if cmd.is_stop() {
                let new_rank = cmd.stop_rank();
                let old_rank = existing.cmd.stop_rank();
                if new_rank < old_rank {
                    return Err(reject(CmdRejectReason::PendingStop));
                }
                // Higher or equal stop rank cancels pending non-stop/lower stop or refreshes same stop.
            } else if existing.cmd.is_stop() {
                return Err(reject(CmdRejectReason::PendingStop));
            } else {
                return Err(reject(CmdRejectReason::SlotFull));
            }
        }

        // Ground-side Walk transition hygiene (ruling 2): invalidate queued pre-entry velocity on
        // Walk entry AND on leaving Walk (Stand/CrouchSafe/Hold/Disarm) so a queued old velocity
        // created before Walk exit can never be signed/sent after Walk re-entry.
        let is_legged = matches!(
            v.route.domain,
            VehicleDomain::Biped | VehicleDomain::Quadruped
        );
        if is_legged
            && matches!(
                cmd,
                SupervisoryCommand::Walk
                    | SupervisoryCommand::Stand
                    | SupervisoryCommand::CrouchSafe
                    | SupervisoryCommand::Hold
                    | SupervisoryCommand::Disarm
            )
        {
            let fence = v.last_walk_entry_mono_us.max(created_mono_us);
            v.last_walk_entry_mono_us = fence;
            if v.velocity
                .is_some_and(|vel| vel.created_mono_us < fence || cmd != SupervisoryCommand::Walk)
            {
                v.velocity = None;
            }
        }

        v.supervisory = Some(QueuedSupervisory {
            sysid,
            created_mono_us,
            deadline_mono_us,
            cmd,
            param,
        });
        Ok(())
    }

    /// Enqueues an inbound `0x01 CopEnvelope` silently (never emits `CmdReject`).
    pub fn enqueue_cop(
        &mut self,
        priority: CopPriority,
        peer_dest_hash: [u8; 16],
        payload: Vec<u8>,
        now_us: u64,
    ) {
        if !self.routes.is_cop_peer(&peer_dest_hash) || payload.is_empty() || payload.len() > 4096 {
            return;
        }
        self.prune_cop(now_us);
        match priority {
            CopPriority::P1 => {
                if self.cop_tier == IpcLinkTier::Unavailable {
                    return;
                }
                if self.cop_tier == IpcLinkTier::MeshSupervisory && payload.len() > SINGLE_COP_MAX {
                    return;
                }
                // Enforce per-peer cap (4) dropping oldest for that peer.
                let peer_count = self
                    .p1
                    .iter()
                    .filter(|item| item.peer_dest_hash == peer_dest_hash)
                    .count();
                if peer_count >= P1_MAX_PER_PEER
                    && let Some(pos) = self
                        .p1
                        .iter()
                        .position(|item| item.peer_dest_hash == peer_dest_hash)
                {
                    self.p1.remove(pos);
                }
                // Enforce global cap (16) dropping oldest globally.
                while self.p1.len() >= P1_MAX_GLOBAL {
                    self.p1.pop_front();
                }
                self.p1.push_back(QueuedCop {
                    peer_dest_hash,
                    priority,
                    enqueued_us: now_us,
                    expires_us: now_us.saturating_add(P1_TTL_US),
                    payload,
                });
            }
            CopPriority::P2 => {
                if self.cop_tier.pli_suppressed() {
                    return;
                }
                if let Some(pos) = self
                    .p2
                    .iter()
                    .position(|item| item.peer_dest_hash == peer_dest_hash)
                {
                    self.p2.remove(pos);
                } else if self.p2.len() >= P2_MAX_GLOBAL {
                    // Evict oldest-arrived peer at cap.
                    self.p2.pop_front();
                }
                self.p2.push_back(QueuedCop {
                    peer_dest_hash,
                    priority,
                    enqueued_us: now_us,
                    expires_us: now_us.saturating_add(P2_TTL_US),
                    payload,
                });
            }
        }
    }

    pub fn prune_cop(&mut self, now_us: u64) {
        self.p1.retain(|item| item.expires_us > now_us);
        self.p2.retain(|item| item.expires_us > now_us);
        if self
            .active_frags
            .as_ref()
            .is_some_and(|f| f.expires_us <= now_us)
        {
            self.active_frags = None;
        }
    }

    #[must_use]
    pub fn p1_len(&self) -> usize {
        self.p1.len()
    }

    #[must_use]
    pub fn p2_len(&self) -> usize {
        self.p2.len()
    }

    #[must_use]
    pub fn has_active_fragments(&self) -> bool {
        self.active_frags
            .as_ref()
            .is_some_and(|f| !f.remaining.is_empty())
    }

    /// Selects the next RF packet to transmit at `tx_now_us`, serving ready P0 (`SupervisoryCmd`
    /// then `TeleopVelocity`) strictly ahead of `P1`/`P2`, and admitting `P1`/`P2` only when the
    /// **complete** datagram (`outer_datagram_overhead_bytes + inner_len`) finishes at or before
    /// `admission.t_next_p0_us`.
    pub fn pop_next_tx(
        &mut self,
        tx_now_us: u64,
        admission: RadioAdmission,
        outer_datagram_overhead_bytes: usize,
    ) -> Option<ScheduledRfTx> {
        // 1. P0 SupervisoryCmd (highest priority; drops expired / 0 ms floored).
        for v in self.vehicles.values_mut() {
            if let Some(sup) = v.supervisory.take() {
                if v.tier == IpcLinkTier::Unavailable {
                    continue;
                }
                if let Some(payload) = sup.encode_rf(tx_now_us) {
                    return Some(ScheduledRfTx::UxsSupervisory {
                        dest_hash: v.route.dest_hash,
                        sysid: v.route.sysid,
                        payload,
                    });
                }
            }
        }

        // 2. P0 TeleopVelocity (HaLow only; drops expired / pre-recovery / pre-walk / 0 ms floored).
        for v in self.vehicles.values_mut() {
            if let Some(vel) = v.velocity.take() {
                if v.tier != IpcLinkTier::MeshHighRate {
                    continue;
                }
                if vel.created_mono_us < v.last_high_rate_entry_mono_us {
                    continue;
                }
                let is_legged = matches!(
                    v.route.domain,
                    VehicleDomain::Biped | VehicleDomain::Quadruped
                );
                if is_legged && vel.created_mono_us < v.last_walk_entry_mono_us {
                    continue;
                }
                if let Some(payload) = vel.encode_rf(tx_now_us) {
                    return Some(ScheduledRfTx::UxsVelocity {
                        dest_hash: v.route.dest_hash,
                        sysid: v.route.sysid,
                        payload,
                    });
                }
            }
        }

        // 3. Bulk COP (`P1` ahead of `P2`), gated on full-datagram `t_next_p0` admission.
        self.prune_cop(tx_now_us);
        if self.cop_tier == IpcLinkTier::Unavailable {
            return None;
        }

        // Continue active fragmented object if its next fragment fits before `t_next_p0`.
        if let Some(frags) = self.active_frags.as_mut() {
            if let Some(next_inner) = frags.remaining.front() {
                let complete_len = outer_datagram_overhead_bytes + next_inner.len();
                if !admission.can_admit_bulk(tx_now_us, complete_len) {
                    return None;
                }
                let payload = frags.remaining.pop_front().unwrap();
                let peer_dest_hash = frags.peer_dest_hash;
                let priority = frags.priority;
                if frags.remaining.is_empty() {
                    self.active_frags = None;
                }
                return Some(ScheduledRfTx::CopFrame {
                    peer_dest_hash,
                    priority,
                    payload,
                });
            }
            self.active_frags = None;
        }

        // Otherwise inspect head of P1, then head of P2.
        let from_p1 = !self.p1.is_empty();
        let next_item = if from_p1 {
            self.p1.front()
        } else if !self.cop_tier.pli_suppressed() {
            self.p2.front()
        } else {
            None
        }?;
        let first_inner_len = if next_item.payload.len() <= SINGLE_COP_MAX {
            1 + next_item.payload.len()
        } else {
            crate::fragment::ENCRYPTED_MDU
        };
        if !admission.can_admit_bulk(tx_now_us, outer_datagram_overhead_bytes + first_inner_len) {
            return None;
        }

        let item = if from_p1 {
            self.p1.pop_front().unwrap()
        } else {
            self.p2.pop_front().unwrap()
        };
        let Ok(mut frames) = encode_cop_rf_frames(item.priority, self.cop_tier, &item.payload)
        else {
            return None;
        };
        let first = frames.remove(0);
        if !frames.is_empty() {
            self.active_frags = Some(OutboundFragQueue {
                peer_dest_hash: item.peer_dest_hash,
                priority: item.priority,
                expires_us: item.expires_us,
                remaining: frames.into(),
            });
        }
        Some(ScheduledRfTx::CopFrame {
            peer_dest_hash: item.peer_dest_hash,
            priority: item.priority,
            payload: first,
        })
    }
}
