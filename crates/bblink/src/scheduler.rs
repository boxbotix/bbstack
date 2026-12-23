// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Static vehicle route validation, per-vehicle initial/delta `17 B` `LinkState` snapshots,
//! single-slot stop-cancellation P0 command queues, and ground-side `Walk` pre-entry velocity
//! invalidation (`openspec/specs/bblink-ipc/spec.md`, amended by `comms-pivot-ip-mesh`).

use std::collections::{BTreeMap, HashMap};

use bbwire::VehicleDomain;

use crate::ipc::{
    CmdRejectReason, IpcFrame, IpcLinkTier, MAX_SUPERVISORY_TTL_US, MAX_TELEOP_TTL_US,
    SupervisoryCommand, UXS_SUPERVISORY_CMD, UXS_TELEOP_VELOCITY, VEL_FRAME_BODY_NED,
    VEL_FRAME_LOCAL_NED, ZERO_DEST_HASH,
};

/// Static vehicle route configuration entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VehicleRoute {
    pub sysid: u8,
    pub dest_hash: [u8; 16],
    pub domain: VehicleDomain,
}

/// Validated startup table of individually unique static vehicle routes.
#[derive(Debug, Clone)]
pub struct RouteTable {
    by_sysid: BTreeMap<u8, VehicleRoute>,
    by_dest: HashMap<[u8; 16], u8>,
}

impl RouteTable {
    /// Builds and validates static vehicle routes. Rejects `sysid` outside `1..=254`,
    /// `[0; 16]` hashes, duplicate `sysid` (even across domains), and duplicate `dest_hash`.
    pub fn new(vehicles: &[VehicleRoute]) -> Result<Self, String> {
        let mut by_sysid = BTreeMap::new();
        let mut by_dest = HashMap::new();
        for &v in vehicles {
            if v.sysid == 0 || v.sysid == u8::MAX {
                return Err(format!("vehicle sysid {} out of range 1..=254", v.sysid));
            }
            if v.dest_hash == ZERO_DEST_HASH {
                return Err("vehicle dest_hash [0; 16] is forbidden".to_string());
            }
            if by_sysid.insert(v.sysid, v).is_some() {
                return Err(format!("duplicate vehicle sysid {}", v.sysid));
            }
            if by_dest.insert(v.dest_hash, v.sysid).is_some() {
                return Err(format!("duplicate vehicle dest_hash {:02x?}", v.dest_hash));
            }
        }
        Ok(Self { by_sysid, by_dest })
    }

    #[must_use]
    pub fn by_sysid(&self, sysid: u8) -> Option<VehicleRoute> {
        self.by_sysid.get(&sysid).copied()
    }

    #[must_use]
    pub fn sysid_for_dest(&self, dest_hash: &[u8; 16]) -> Option<u8> {
        self.by_dest.get(dest_hash).copied()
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
    /// Ground-side motion fence across ALL domains: any `TeleopVelocity` created before a stop
    /// (`Disarm`/`Hold`/`CrouchSafe`) or legged posture transition (`Walk`/`Stand`) is invalidated
    /// so older queued motion can never outrace or trail a superseding stop or Walk re-entry.
    last_motion_fence_mono_us: u64,
    velocity: Option<QueuedVelocity>,
    supervisory: Option<QueuedSupervisory>,
}

/// Next RF inner payload selected by the scheduler (`SupervisoryCmd` ahead of `TeleopVelocity`).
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
}

/// Ground-node C2 scheduler enforcing single-slot stop cancellation, creation-time deadlines,
/// pre-recovery velocity discard, and ground-side `Walk` pre-entry velocity invalidation.
pub struct GroundScheduler {
    routes: RouteTable,
    vehicles: BTreeMap<u8, VehicleQueueState>,
}

impl GroundScheduler {
    #[must_use]
    pub fn new(
        routes: RouteTable,
        initial_vehicle_tiers: &HashMap<u8, IpcLinkTier>,
        now_us: u64,
    ) -> Self {
        let mut vehicles = BTreeMap::new();
        for route in routes.vehicles_ascending() {
            let tier = initial_vehicle_tiers
                .get(&route.sysid)
                .copied()
                .unwrap_or(IpcLinkTier::Unavailable);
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
                    last_motion_fence_mono_us: 0,
                    velocity: None,
                    supervisory: None,
                },
            );
        }
        Self { routes, vehicles }
    }

    #[must_use]
    pub const fn routes(&self) -> &RouteTable {
        &self.routes
    }

    #[must_use]
    pub fn vehicle_tier(&self, sysid: u8) -> Option<IpcLinkTier> {
        self.vehicles.get(&sysid).map(|v| v.tier)
    }

    /// Builds the full per-vehicle initial `17 B` `LinkState` snapshot emitted after every `Ready`
    /// in ascending `sysid` order.
    #[must_use]
    pub fn initial_link_state_snapshot(&self) -> Vec<IpcFrame> {
        self.vehicles
            .values()
            .map(|v| IpcFrame::LinkState {
                dest_hash: v.route.dest_hash,
                link_tier: v.tier,
            })
            .collect()
    }

    /// Updates a vehicle's link tier; records `last_high_rate_entry_mono_us` on entry into
    /// `MeshHighRate` and clears queued velocity on drop to `Unavailable`.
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
        })
    }

    /// Advances the recovery fence and clears any queued velocity when a vehicle commits a fresh
    /// RF session (including fast `< 1 s` restarts that did not trip the liveness timeout).
    pub fn fence_vehicle_reconnect(&mut self, sysid: u8, now_us: u64) {
        if let Some(v) = self.vehicles.get_mut(&sysid) {
            v.last_high_rate_entry_mono_us = v.last_high_rate_entry_mono_us.max(now_us);
            v.velocity = None;
        }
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
        if v.supervisory
            .is_some_and(|existing| existing.deadline_mono_us <= read_mono_us)
        {
            v.supervisory = None;
        }
        if v.supervisory.is_some_and(|existing| existing.cmd.is_stop()) {
            return Err(reject(CmdRejectReason::PendingStop));
        }
        if created_mono_us < v.last_motion_fence_mono_us {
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
            } else if existing.cmd.is_stop() {
                return Err(reject(CmdRejectReason::PendingStop));
            } else {
                return Err(reject(CmdRejectReason::SlotFull));
            }
        }

        // Ground-side stop & Walk transition hygiene: on ALL domains, any stop (Disarm/Hold/
        // CrouchSafe) purges queued motion and advances the motion fence so older velocity can
        // never trail a stop; on legged domains, Stand/Walk also fence pre-entry velocity.
        let is_legged = matches!(
            v.route.domain,
            VehicleDomain::Biped | VehicleDomain::Quadruped
        );
        if cmd.is_stop()
            || (is_legged && matches!(cmd, SupervisoryCommand::Walk | SupervisoryCommand::Stand))
        {
            let fence = v.last_motion_fence_mono_us.max(created_mono_us);
            v.last_motion_fence_mono_us = fence;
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

    /// Selects the next RF C2 packet to transmit at `tx_now_us`, serving `SupervisoryCmd` strictly
    /// ahead of `TeleopVelocity` and dropping expired, pre-recovery, pre-walk, or `0 ms`-floored
    /// commands before transmission.
    pub fn pop_next_tx(&mut self, tx_now_us: u64) -> Option<ScheduledRfTx> {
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

        // 2. P0 TeleopVelocity (`MeshHighRate` only; drops expired / pre-recovery / pre-walk / 0 ms floored).
        for v in self.vehicles.values_mut() {
            if let Some(vel) = v.velocity.take() {
                if v.tier != IpcLinkTier::MeshHighRate {
                    continue;
                }
                if vel.created_mono_us < v.last_high_rate_entry_mono_us
                    || vel.created_mono_us < v.last_motion_fence_mono_us
                {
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

        None
    }
}
