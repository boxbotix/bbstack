// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]`, zero-allocation MCU RC link state machine (`CRSF` + `GHST`).
//!
//! Shared between bare-metal `firmware/bbpilot` (`ARK FPV` `USART6` `420,000`-baud RC port) and
//! deterministic host unit / mutation tests (`crates/bbcrsf`) without coupling `bbcrsf` to `bbcore`.
//!
//! Responsibilities:
//! 1. [`CrsfLinkTracker`] brings 2-wire `CRSF` (`0x14` `LINK_STATISTICS` + `0x16` `RC_CHANNELS_PACKED`)
//!    to full pre-arm safety parity with [`GhstLinkTracker`](crate::ghst::GhstLinkTracker):
//!    - Rejects out-of-range `uplink_link_quality > 100`.
//!    - Ignores `0x08` / `0x02` / `0x21` downlink telemetry frames on `last_uplink_us`.
//!    - Withholds healthy `CommandMux`-ready snapshots until a healthy `0x14` (`1..=100`) has been
//!      established in the current connection window AND a post-health `0x16` (`RcChannels`) arrives
//!      within their freshness windows (`300_000 us` for `10 Hz` `0x14` link statistics and
//!      `150_000 us` for `0x16` RC channels).
//!    - Computes a synthetic `last_frame_us` bounded so `CommandMux` (`150_000 us` timeout) expires
//!      at `min(last_rc_channels_us + 150_000, last_link_stats_us + 300_000)`.
//!    - Emits an immediate one-shot `link_quality == 0` disconnect snapshot upon `uplink_link_quality == 0`
//!      or backward-clock rollback (`now_us < last_uplink_us`) whenever the consumer held a healthy
//!      snapshot, and resets state across overall uplink gaps `> 150_000 us`.
//! 2. [`McuRcEndpoint`] unifies streaming `CrsfParser` + `CrsfLinkTracker` and `GhstParser` +
//!    `GhstLinkTracker`, tracks active physical bus topology / `Auto` passive scan windows (`250 ms`
//!    per slot, `1_000 ms` lock-loss re-scan), and resets parser windows while counting cumulative
//!    errors on hardware UART RX transport errors (`Overrun`, `Framing`, `Noise`).

use crate::ghst::{
    GHST_NUM_CHANNELS, GhstError, GhstLinkTracker, GhstMuxSnapshot, GhstPacket, GhstParser,
};
use crate::{
    CRSF_NUM_CHANNELS, CRSF_TICKS_MID, CrsfError, CrsfPacket, CrsfParser, LinkStatistics,
    ticks_to_bipolar, ticks_to_switch_active, ticks_to_unipolar,
};

/// Maximum inter-frame gap (`150 ms`) for `CRSF` `0x16` `RC_CHANNELS_PACKED`, matching `bbcore::CRSF_TIMEOUT_US`.
pub const CRSF_RC_TIMEOUT_US: u64 = 150_000;

/// Maximum age (`300 ms` = `3x` standard `10 Hz` `0x14` cadence) for `CRSF` `LINK_STATISTICS`
/// before [`CrsfLinkTracker`] invalidates link readiness even if `0x16` frames continue.
pub const CRSF_LINK_STATS_TIMEOUT_US: u64 = 300_000;

/// Maximum valid `CRSF` `uplink_link_quality` percentage (`100` %).
pub const CRSF_MAX_LINK_QUALITY: u8 = 100;

/// Passive listen dwell (`250 ms`) per physical pin topology during `Auto` receiver scanning.
pub const RC_AUTO_SCAN_DWELL_US: u64 = 250_000;

/// Silence threshold (`1_000 ms`) after which an `Auto`-locked receiver unlocks and resumes scanning.
pub const RC_AUTO_UNLOCK_SILENCE_US: u64 = 1_000_000;

/// Active physical `USART6` bus configuration selected on the MCU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RcPhysicalBus {
    /// 1-wire half-duplex `GHST` on Pin 3 (`PC6` `USART6_TX`).
    GhstHalfDuplexPc6,
    /// 2-wire full-duplex `CRSF` on Pin 3 (`PC6` `USART6_TX`) + Pin 2 (`PC7` `USART6_RX`).
    CrsfFullDuplexPc6Pc7,
    /// 1-wire half-duplex `GHST` remapped onto Pin 2 (`PC7` `USART6_RX` via `USART_CR2.SWAP`).
    GhstHalfDuplexPc7,
}

impl RcPhysicalBus {
    /// Alternates between the two standard `ARK FPV` connector topologies (`PC6` 1-wire `GHST` <-> `PC6`/`PC7` 2-wire `CRSF`).
    #[inline]
    #[must_use]
    pub const fn next_auto_candidate(self) -> Self {
        match self {
            Self::GhstHalfDuplexPc6 => Self::CrsfFullDuplexPc6Pc7,
            Self::CrsfFullDuplexPc6Pc7 | Self::GhstHalfDuplexPc7 => Self::GhstHalfDuplexPc6,
        }
    }

    /// Wire protocol decoded on this physical bus.
    #[inline]
    #[must_use]
    pub const fn protocol(self) -> RcWireProtocol {
        match self {
            Self::GhstHalfDuplexPc6 | Self::GhstHalfDuplexPc7 => RcWireProtocol::Ghst,
            Self::CrsfFullDuplexPc6Pc7 => RcWireProtocol::Crsf,
        }
    }
}

/// Decoded RC wire protocol (`GHST` vs `CRSF`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RcWireProtocol {
    Ghst,
    Crsf,
}

/// Protocol-neutral, pre-arm-safe normalized RC snapshot ready for `bbcore::CommandMux::update_crsf`.
///
/// Uses the workspace-wide AETR + Aux1/Aux2 convention:
/// - `channels[0]` = Roll (`[-1.0, 1.0]`)
/// - `channels[1]` = Pitch (`[-1.0, 1.0]`)
/// - `channels[2]` = Throttle (`[0.0, 1.0]`)
/// - `channels[3]` = Yaw (`[-1.0, 1.0]`)
/// - `channels[4]` = Arm switch (`>= 1500` ticks)
/// - `channels[5]` = Hardware override switch (`>= 1500` ticks)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RcMuxSnapshot {
    pub protocol: RcWireProtocol,
    pub last_frame_us: u64,
    pub link_quality: u8,
    pub arm_switch_active: bool,
    pub override_switch_active: bool,
    pub roll_norm: f32,
    pub pitch_norm: f32,
    pub yaw_norm: f32,
    pub throttle_norm: f32,
    pub channels: [u16; CRSF_NUM_CHANNELS],
}

impl RcMuxSnapshot {
    /// The one mapping from an RC snapshot to the [`bbcore::CrsfInput`] fed to `CommandMux`,
    /// used by `firmware/bbpilot` and `bbsim`.
    #[inline]
    #[must_use]
    pub const fn to_crsf_input(&self) -> bbcore::CrsfInput {
        bbcore::CrsfInput {
            last_frame_us: self.last_frame_us,
            link_quality: self.link_quality,
            arm_switch_active: self.arm_switch_active,
            override_switch_active: self.override_switch_active,
            roll_norm: self.roll_norm,
            pitch_norm: self.pitch_norm,
            yaw_norm: self.yaw_norm,
            throttle_norm: self.throttle_norm,
        }
    }

    /// Synthetic `link_quality == 0` disconnect/reset snapshot that clears `CommandMux`'s
    /// `armed` and `seen_clean_disarm` latches at `last_frame_us`.
    #[inline]
    #[must_use]
    pub const fn disconnect(protocol: RcWireProtocol, last_frame_us: u64) -> Self {
        Self {
            protocol,
            last_frame_us,
            link_quality: 0,
            arm_switch_active: false,
            override_switch_active: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
            channels: [CRSF_TICKS_MID; CRSF_NUM_CHANNELS],
        }
    }

    /// Projects a [`GhstMuxSnapshot`] onto [`RcMuxSnapshot`].
    #[must_use]
    pub fn from_ghst(snap: &GhstMuxSnapshot) -> Self {
        const {
            assert!(GHST_NUM_CHANNELS == CRSF_NUM_CHANNELS);
        }
        Self {
            protocol: RcWireProtocol::Ghst,
            last_frame_us: snap.last_frame_us,
            link_quality: snap.stats.link_quality,
            arm_switch_active: snap.arm_switch_active(),
            override_switch_active: snap.override_switch_active(),
            roll_norm: snap.roll_norm(),
            pitch_norm: snap.pitch_norm(),
            yaw_norm: snap.yaw_norm(),
            throttle_norm: snap.throttle_norm(),
            channels: snap.channels,
        }
    }

    #[must_use]
    fn from_crsf_channels(
        last_frame_us: u64,
        link_quality: u8,
        channels: [u16; CRSF_NUM_CHANNELS],
    ) -> Self {
        Self {
            protocol: RcWireProtocol::Crsf,
            last_frame_us,
            link_quality,
            arm_switch_active: ticks_to_switch_active(channels[4]),
            override_switch_active: ticks_to_switch_active(channels[5]),
            roll_norm: ticks_to_bipolar(channels[0]),
            pitch_norm: ticks_to_bipolar(channels[1]),
            yaw_norm: ticks_to_bipolar(channels[3]),
            throttle_norm: ticks_to_unipolar(channels[2]),
            channels,
        }
    }
}

#[inline]
const fn is_fresh_age(now_us: u64, stamp_us: u64, timeout_us: u64) -> bool {
    matches!(now_us.checked_sub(stamp_us), Some(age_us) if age_us <= timeout_us)
}

/// Computes the effective `last_frame_us` reported to `bbcore::CommandMux` (`150_000 us` timeout)
/// for `CRSF` so that whichever freshness deadline arrives first — `rc_us + 150_000` or
/// `ls_us + 300_000` — expires in `CommandMux::step` at the exact microsecond boundary.
#[inline]
fn effective_crsf_frame_stamp(rc_us: u64, ls_us: u64) -> u64 {
    rc_us.min(ls_us.saturating_add(CRSF_LINK_STATS_TIMEOUT_US - CRSF_RC_TIMEOUT_US))
}

/// Stateful `CRSF` (`0x14` + `0x16`) link-readiness and pre-arm safety tracker.
#[derive(Debug, Clone)]
pub struct CrsfLinkTracker {
    channels: [u16; CRSF_NUM_CHANNELS],
    last_uplink_us: Option<u64>,
    link_stats: Option<LinkStatistics>,
    last_link_stats_us: Option<u64>,
    last_rc_channels_us: Option<u64>,
    consumer_has_healthy_snapshot: bool,
}

impl Default for CrsfLinkTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl CrsfLinkTracker {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            channels: [CRSF_TICKS_MID; CRSF_NUM_CHANNELS],
            last_uplink_us: None,
            link_stats: None,
            last_link_stats_us: None,
            last_rc_channels_us: None,
            consumer_has_healthy_snapshot: false,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    const fn has_healthy_link(&self) -> bool {
        self.last_link_stats_us.is_some()
    }

    #[must_use]
    pub const fn is_ready(&self) -> bool {
        self.last_rc_channels_us.is_some() && self.has_healthy_link()
    }

    #[must_use]
    pub const fn last_uplink_us(&self) -> Option<u64> {
        self.last_uplink_us
    }

    #[must_use]
    pub const fn last_link_stats_us(&self) -> Option<u64> {
        self.last_link_stats_us
    }

    #[must_use]
    pub const fn last_rc_channels_us(&self) -> Option<u64> {
        self.last_rc_channels_us
    }

    #[must_use]
    pub const fn link_statistics(&self) -> Option<LinkStatistics> {
        self.link_stats
    }

    fn clear_readiness(&mut self) {
        self.channels = [CRSF_TICKS_MID; CRSF_NUM_CHANNELS];
        self.link_stats = None;
        self.last_link_stats_us = None;
        self.last_rc_channels_us = None;
    }

    /// Clears cached `0x16` channel values and readiness timestamp after a consumer queue overflow
    /// while preserving valid `0x14` link-statistics liveness, requiring a fresh post-drain `0x16`
    /// channel frame before another [`RcMuxSnapshot`] can be emitted.
    pub fn invalidate_cached_channels(&mut self) {
        self.channels = [CRSF_TICKS_MID; CRSF_NUM_CHANNELS];
        self.last_rc_channels_us = None;
        self.consumer_has_healthy_snapshot = false;
    }

    /// Applies one decoded [`CrsfPacket`] received at MCU monotonic timestamp `now_us`.
    pub fn push_packet(&mut self, now_us: u64, packet: &CrsfPacket) -> Option<RcMuxSnapshot> {
        if matches!(
            packet,
            CrsfPacket::BatterySensor(_) | CrsfPacket::Gps(_) | CrsfPacket::FlightMode(_)
        ) {
            return None;
        }
        if let CrsfPacket::LinkStatistics(stats) = packet
            && stats.uplink_link_quality > CRSF_MAX_LINK_QUALITY
        {
            return None;
        }

        if let Some(prev_us) = self.last_uplink_us {
            if now_us < prev_us {
                let emit_disconnect = self.consumer_has_healthy_snapshot;
                self.reset();
                self.last_uplink_us = Some(now_us);
                return emit_disconnect
                    .then(|| RcMuxSnapshot::from_crsf_channels(now_us, 0, self.channels));
            }
            if now_us - prev_us > CRSF_RC_TIMEOUT_US {
                let preserve_disconnect_flag = self.consumer_has_healthy_snapshot;
                self.reset();
                self.consumer_has_healthy_snapshot = preserve_disconnect_flag;
            }
        }

        let ls_expired = matches!(
            self.last_link_stats_us,
            Some(ls_us) if !is_fresh_age(now_us, ls_us, CRSF_LINK_STATS_TIMEOUT_US)
        );
        let rc_expired = matches!(
            self.last_rc_channels_us,
            Some(rc_us) if !is_fresh_age(now_us, rc_us, CRSF_RC_TIMEOUT_US)
        );
        if ls_expired || rc_expired {
            self.clear_readiness();
        }

        self.last_uplink_us = Some(now_us);

        match packet {
            CrsfPacket::LinkStatistics(stats) => {
                if stats.uplink_link_quality == 0 {
                    let emit_disconnect = self.consumer_has_healthy_snapshot;
                    let ch = self.channels;
                    self.clear_readiness();
                    self.link_stats = Some(*stats);
                    self.consumer_has_healthy_snapshot = false;
                    return emit_disconnect
                        .then(|| RcMuxSnapshot::from_crsf_channels(now_us, 0, ch));
                }
                self.link_stats = Some(*stats);
                self.last_link_stats_us = Some(now_us);
            }
            CrsfPacket::RcChannels(channels) => {
                if self.has_healthy_link() {
                    self.channels = *channels;
                    self.last_rc_channels_us = Some(now_us);
                }
            }
            CrsfPacket::BatterySensor(_) | CrsfPacket::Gps(_) | CrsfPacket::FlightMode(_) => {
                unreachable!()
            }
        }

        match (
            self.link_stats,
            self.last_link_stats_us,
            self.last_rc_channels_us,
        ) {
            (Some(stats), Some(ls_us), Some(rc_us)) => {
                self.consumer_has_healthy_snapshot = true;
                let stamp_us = effective_crsf_frame_stamp(rc_us, ls_us);
                Some(RcMuxSnapshot::from_crsf_channels(
                    stamp_us,
                    stats.uplink_link_quality,
                    self.channels,
                ))
            }
            _ => None,
        }
    }
}

/// Maximum ordered [`RcMuxSnapshot`] events buffered per [`RcRxStep`] or [`RcPendingBridge`]
/// drain window (`16` snapshots; zero heap allocation).
///
/// On a `420,000`-baud `USART6` bus (`>= 10` bytes / `238 us` per valid RC frame), a `32`-byte DMA
/// ring read (`<= 3` frames) and `< 2 ms` `CommandMux` drain interval (`<= 8` frames) remain well
/// within `16` entries. If a burst or stalled consumer ever exceeds `16` snapshots before a drain,
/// [`RcRxStep`] and [`RcPendingBridge`] fail closed (`overflowed = true`), collapsing the undrained
/// window into a `link_quality == 0` reset snapshot so `CommandMux` disarms and requires a fresh
/// post-drain clean disarm (`arm_switch_active == false` at idle throttle) before arming.
pub const RC_MAX_QUEUED_SNAPSHOTS: usize = 16;

const EMPTY_MUX_SNAPSHOT: RcMuxSnapshot = RcMuxSnapshot::disconnect(RcWireProtocol::Ghst, 0);

/// Summary of a single UART byte chunk ingested by [`McuRcEndpoint::ingest_rx_bytes`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RcRxStep {
    snapshots: [RcMuxSnapshot; RC_MAX_QUEUED_SNAPSHOTS],
    snapshot_len: usize,
    /// `true` if more than [`RC_MAX_QUEUED_SNAPSHOTS`] snapshots were produced in this single
    /// `ingest_rx_bytes` call, collapsing [`Self::snapshots`] into a single `link_quality == 0`
    /// reset snapshot at the latest frame timestamp.
    pub overflowed: bool,
    /// Number of valid uplink frames (`0x82` `GHST` or `0x14`/`0x16` `CRSF`) decoded in this chunk.
    pub valid_uplink_frames: u32,
    /// Number of framing, checksum, payload, or unsupported-packet errors observed in this chunk.
    pub decode_errors: u32,
}

impl Default for RcRxStep {
    fn default() -> Self {
        Self::new()
    }
}

impl RcRxStep {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            snapshots: [EMPTY_MUX_SNAPSHOT; RC_MAX_QUEUED_SNAPSHOTS],
            snapshot_len: 0,
            overflowed: false,
            valid_uplink_frames: 0,
            decode_errors: 0,
        }
    }

    /// Ordered [`RcMuxSnapshot`] sequence emitted during this chunk (or a single `link_quality == 0`
    /// reset snapshot when [`Self::overflowed`] is `true`).
    #[inline]
    #[must_use]
    pub fn snapshots(&self) -> &[RcMuxSnapshot] {
        &self.snapshots[..self.snapshot_len]
    }

    /// `true` if any snapshot in this chunk carries `link_quality == 0` (including overflow reset).
    #[inline]
    #[must_use]
    pub fn saw_disconnect(&self) -> bool {
        self.snapshots().iter().any(|s| s.link_quality == 0)
    }

    /// Final [`RcMuxSnapshot`] emitted in this chunk (healthy or `link_quality == 0`), if any.
    #[inline]
    #[must_use]
    pub fn last_snapshot(&self) -> Option<RcMuxSnapshot> {
        self.snapshots().last().copied()
    }

    /// Final snapshot emitted in this chunk if and only if its `link_quality > 0`.
    #[inline]
    #[must_use]
    pub fn latest_healthy_snapshot(&self) -> Option<RcMuxSnapshot> {
        self.last_snapshot().filter(|s| s.link_quality > 0)
    }

    #[inline]
    fn record_snapshot(&mut self, snap: RcMuxSnapshot) {
        if self.overflowed {
            self.snapshots[0] = RcMuxSnapshot::disconnect(snap.protocol, snap.last_frame_us);
            return;
        }
        if self.snapshot_len < RC_MAX_QUEUED_SNAPSHOTS {
            self.snapshots[self.snapshot_len] = snap;
            self.snapshot_len += 1;
        } else {
            self.overflowed = true;
            self.snapshots = [EMPTY_MUX_SNAPSHOT; RC_MAX_QUEUED_SNAPSHOTS];
            self.snapshots[0] = RcMuxSnapshot::disconnect(snap.protocol, snap.last_frame_us);
            self.snapshot_len = 1;
        }
    }
}

/// Ordered RC snapshot batch drained atomically by the `1 kHz` `CommandMux` consumer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RcPendingDrain {
    snapshots: [RcMuxSnapshot; RC_MAX_QUEUED_SNAPSHOTS],
    len: usize,
    /// `true` if bounded storage overflowed before this drain, collapsing [`Self::snapshots`] into
    /// a single `link_quality == 0` reset so `CommandMux` requires a fresh clean disarm.
    pub overflowed: bool,
}

impl Default for RcPendingDrain {
    fn default() -> Self {
        Self::empty()
    }
}

impl RcPendingDrain {
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            snapshots: [EMPTY_MUX_SNAPSHOT; RC_MAX_QUEUED_SNAPSHOTS],
            len: 0,
            overflowed: false,
        }
    }

    /// Ordered [`RcMuxSnapshot`] slice to feed sequentially into `CommandMux::update_crsf`.
    #[inline]
    #[must_use]
    pub fn snapshots(&self) -> &[RcMuxSnapshot] {
        &self.snapshots[..self.len]
    }

    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// Lossless bounded inter-task bridge between the `USART6` DMA RX task and the `1 kHz` `CommandMux` loop.
///
/// Preserves the exact wire and publication order of up to [`RC_MAX_QUEUED_SNAPSHOTS`] healthy and
/// disconnect [`RcMuxSnapshot`] events so multi-frame DMA reads and multi-publication windows match
/// per-frame `CommandMux::update_crsf` semantics (including raised-throttle arm rejection, brief
/// disarm toggles, and `link_quality == 0` / `Auto` bus-reset disconnects). If more than
/// [`RC_MAX_QUEUED_SNAPSHOTS`] snapshots accumulate before [`Self::drain`], the bridge fails closed
/// into a `link_quality == 0` reset snapshot, requiring a new post-drain clean disarm cycle.
#[derive(Debug, Clone)]
pub struct RcPendingBridge {
    snapshots: [RcMuxSnapshot; RC_MAX_QUEUED_SNAPSHOTS],
    len: usize,
    overflowed: bool,
}

impl Default for RcPendingBridge {
    fn default() -> Self {
        Self::new()
    }
}

impl RcPendingBridge {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            snapshots: [EMPTY_MUX_SNAPSHOT; RC_MAX_QUEUED_SNAPSHOTS],
            len: 0,
            overflowed: false,
        }
    }

    fn latch_overflow(&mut self, protocol: RcWireProtocol, last_frame_us: u64) {
        self.overflowed = true;
        self.snapshots = [EMPTY_MUX_SNAPSHOT; RC_MAX_QUEUED_SNAPSHOTS];
        self.snapshots[0] = RcMuxSnapshot::disconnect(protocol, last_frame_us);
        self.len = 1;
    }

    fn push_snapshot(&mut self, snap: RcMuxSnapshot) {
        if self.overflowed {
            self.snapshots[0] = RcMuxSnapshot::disconnect(snap.protocol, snap.last_frame_us);
            return;
        }
        if self.len < RC_MAX_QUEUED_SNAPSHOTS {
            self.snapshots[self.len] = snap;
            self.len += 1;
        } else {
            self.latch_overflow(snap.protocol, snap.last_frame_us);
        }
    }

    /// Appends an [`RcRxStep`]'s ordered snapshots into the bridge and returns `true` if new state
    /// awaits `CommandMux`.
    pub fn record_step(&mut self, step: &RcRxStep) -> bool {
        let items = step.snapshots();
        if items.is_empty() {
            return false;
        }
        if step.overflowed {
            let disc = items[0];
            self.latch_overflow(disc.protocol, disc.last_frame_us);
            return true;
        }
        for &snap in items {
            self.push_snapshot(snap);
        }
        true
    }

    /// Returns `true` if bounded storage has overflowed in the current undrained window.
    #[inline]
    #[must_use]
    pub const fn is_overflowed(&self) -> bool {
        self.overflowed
    }

    /// Appends an explicit link-continuity break (e.g. `Auto` bus switch) at `now_us`.
    pub fn record_bus_reset(&mut self, protocol: RcWireProtocol, now_us: u64) {
        self.push_snapshot(RcMuxSnapshot::disconnect(protocol, now_us));
    }

    /// Atomically drains all pending ordered snapshots (or a single `link_quality == 0` reset if
    /// bounded storage overflowed, invalidating `endpoint`'s cached channel/arming state under the
    /// same lock so post-drain `LinkStatistics` cannot replay pre-overflow channels) and clears
    /// the bridge.
    #[must_use]
    pub fn drain(&mut self, endpoint: &mut McuRcEndpoint) -> RcPendingDrain {
        if self.overflowed {
            endpoint.invalidate_cached_channels();
        }
        let out = RcPendingDrain {
            snapshots: core::mem::replace(
                &mut self.snapshots,
                [EMPTY_MUX_SNAPSHOT; RC_MAX_QUEUED_SNAPSHOTS],
            ),
            len: self.len,
            overflowed: self.overflowed,
        };
        self.len = 0;
        self.overflowed = false;
        out
    }
}

/// Circular DMA RX ring size (`32` bytes -> `16`-byte half-transfer / full-transfer IRQ stride =
/// `381 us` at `420,000` baud 8N1) bounding modeled wire-plus-circular-DMA `RingBufferedUartRx`
/// wakeup latency (`eager_reads: None`, zero per-byte `RXNE` interrupts) across all supported
/// channel frame lengths (`10..=18`-byte `GHST` and `26..=64`-byte `CRSF`, worst modeled phase
/// `64 + 15 = 79` bytes = `1,881 us < 2,000 us` from frame start, leaving `~119 us` margin for
/// on-board DMA ISR and executor dispatch).
pub const RC_USART6_DMA_RING_BYTES: usize = 32;

/// Unified zero-allocation `#![no_std]` MCU RC link endpoint (`GHST` + `CRSF` + `Auto` bus scan).
#[derive(Debug)]
pub struct McuRcEndpoint {
    auto_scan: bool,
    active_bus: RcPhysicalBus,
    locked: bool,
    window_started_us: Option<u64>,
    last_valid_uplink_us: Option<u64>,
    ghst_parser: GhstParser,
    ghst_tracker: GhstLinkTracker,
    crsf_parser: CrsfParser,
    crsf_tracker: CrsfLinkTracker,
    rx_uplink_frames_ok: u32,
    rx_error_count: u32,
}

impl Default for McuRcEndpoint {
    fn default() -> Self {
        Self::new_auto()
    }
}

impl McuRcEndpoint {
    /// Creates an endpoint in passive `Auto` scan mode starting on `ARK FPV` Pin 3 (`PC6` 1-wire `GHST`).
    #[must_use]
    pub const fn new_auto() -> Self {
        Self {
            auto_scan: true,
            active_bus: RcPhysicalBus::GhstHalfDuplexPc6,
            locked: false,
            window_started_us: None,
            last_valid_uplink_us: None,
            ghst_parser: GhstParser::new(),
            ghst_tracker: GhstLinkTracker::new(),
            crsf_parser: CrsfParser::new(),
            crsf_tracker: CrsfLinkTracker::new(),
            rx_uplink_frames_ok: 0,
            rx_error_count: 0,
        }
    }

    /// Creates an endpoint pinned to a fixed [`RcPhysicalBus`] (`locked = true`, no `Auto` switching).
    #[must_use]
    pub const fn new_fixed(bus: RcPhysicalBus) -> Self {
        Self {
            auto_scan: false,
            active_bus: bus,
            locked: true,
            window_started_us: None,
            last_valid_uplink_us: None,
            ghst_parser: GhstParser::new(),
            ghst_tracker: GhstLinkTracker::new(),
            crsf_parser: CrsfParser::new(),
            crsf_tracker: CrsfLinkTracker::new(),
            rx_uplink_frames_ok: 0,
            rx_error_count: 0,
        }
    }

    #[inline]
    #[must_use]
    pub const fn active_bus(&self) -> RcPhysicalBus {
        self.active_bus
    }

    #[inline]
    #[must_use]
    pub const fn is_auto_scan(&self) -> bool {
        self.auto_scan
    }

    #[inline]
    #[must_use]
    pub const fn is_locked(&self) -> bool {
        self.locked
    }

    #[inline]
    #[must_use]
    pub const fn rx_uplink_frames_ok(&self) -> u32 {
        self.rx_uplink_frames_ok
    }

    #[inline]
    #[must_use]
    pub const fn rx_error_count(&self) -> u32 {
        self.rx_error_count
    }

    /// Invalidates cached channel and arming state in both protocol trackers (`GHST` `Ch 5–16` and
    /// `CRSF` `0x16` channels) while preserving active bus lock and link-statistics liveness so
    /// post-overflow `LinkStatistics` (or `GHST` `Ch 9–16` / primary-only) frames cannot replay
    /// pre-overflow `Ch 5` arm-low evidence into `CommandMux`.
    pub fn invalidate_cached_channels(&mut self) {
        self.ghst_tracker.invalidate_cached_channels();
        self.crsf_tracker.invalidate_cached_channels();
    }

    /// Records a hardware UART RX transport error (`Overrun`, `Framing`, `Noise`, `Parity`),
    /// clearing partial parser sliding windows so torn pre-error and post-error bytes never splice
    /// into a 1-in-256 CRC-8 collision, and increments `rx_error_count`.
    pub fn note_hardware_rx_error(&mut self) {
        self.ghst_parser.reset();
        self.crsf_parser.reset();
        self.rx_error_count = self.rx_error_count.saturating_add(1);
    }

    /// Evaluates `Auto` bus scan dwell (`250 ms`) and lock-loss silence (`> 1_000 ms`) timers at
    /// `now_us`, returning `Some(new_bus)` whenever the MCU `USART6` driver should reconfigure
    /// onto the alternate physical bus.
    pub fn poll_bus_switch(&mut self, now_us: u64) -> Option<RcPhysicalBus> {
        if !self.auto_scan {
            return None;
        }

        if self.locked {
            if let Some(last_ok_us) = self.last_valid_uplink_us
                && matches!(now_us.checked_sub(last_ok_us), Some(silence) if silence > RC_AUTO_UNLOCK_SILENCE_US)
            {
                self.locked = false;
                let next_bus = self.active_bus.next_auto_candidate();
                self.switch_bus_internal(now_us, next_bus);
                return Some(next_bus);
            }
            return None;
        }

        let Some(started_us) = self.window_started_us else {
            self.window_started_us = Some(now_us);
            return None;
        };

        if matches!(now_us.checked_sub(started_us), Some(dwell) if dwell >= RC_AUTO_SCAN_DWELL_US) {
            let next_bus = self.active_bus.next_auto_candidate();
            self.switch_bus_internal(now_us, next_bus);
            return Some(next_bus);
        }

        None
    }

    fn switch_bus_internal(&mut self, now_us: u64, next_bus: RcPhysicalBus) {
        self.active_bus = next_bus;
        self.window_started_us = Some(now_us);
        self.ghst_parser.reset();
        self.ghst_tracker.reset();
        self.crsf_parser.reset();
        self.crsf_tracker.reset();
    }

    /// Ingests raw `420,000`-baud UART bytes received at MCU monotonic timestamp `rx_mcu_us`.
    pub fn ingest_rx_bytes(&mut self, rx_mcu_us: u64, bytes: &[u8]) -> RcRxStep {
        if self.window_started_us.is_none() {
            self.window_started_us = Some(rx_mcu_us);
        }

        let mut step = RcRxStep::default();
        match self.active_bus.protocol() {
            RcWireProtocol::Ghst => {
                for &byte in bytes {
                    let mut next = self.ghst_parser.push_byte(byte);
                    while let Some(res) = next {
                        self.handle_ghst_result(rx_mcu_us, res, &mut step);
                        next = self.ghst_parser.poll();
                    }
                }
            }
            RcWireProtocol::Crsf => {
                for &byte in bytes {
                    let mut next = self.crsf_parser.push_byte(byte);
                    while let Some(res) = next {
                        self.handle_crsf_result(rx_mcu_us, res, &mut step);
                        next = self.crsf_parser.poll();
                    }
                }
            }
        }
        if step.overflowed {
            self.invalidate_cached_channels();
        }
        step
    }

    fn record_uplink_lock(&mut self, rx_mcu_us: u64, step: &mut RcRxStep) {
        self.rx_uplink_frames_ok = self.rx_uplink_frames_ok.saturating_add(1);
        step.valid_uplink_frames = step.valid_uplink_frames.saturating_add(1);
        self.last_valid_uplink_us = Some(rx_mcu_us);
        if self.auto_scan {
            self.locked = true;
        }
    }

    fn record_decode_error(&mut self, step: &mut RcRxStep) {
        self.rx_error_count = self.rx_error_count.saturating_add(1);
        step.decode_errors = step.decode_errors.saturating_add(1);
    }

    fn handle_ghst_result(
        &mut self,
        rx_mcu_us: u64,
        res: Result<GhstPacket, GhstError>,
        step: &mut RcRxStep,
    ) {
        match res {
            Ok(pkt) => {
                let is_uplink = matches!(
                    pkt,
                    GhstPacket::RcChannels { .. }
                        | GhstPacket::LinkStatistics { .. }
                        | GhstPacket::RcPrimaryOnly { .. }
                );
                if is_uplink {
                    self.record_uplink_lock(rx_mcu_us, step);
                }
                if let Some(ghst_snap) = self.ghst_tracker.push_packet(rx_mcu_us, &pkt) {
                    step.record_snapshot(RcMuxSnapshot::from_ghst(&ghst_snap));
                }
            }
            Err(_) => {
                self.record_decode_error(step);
            }
        }
    }

    fn handle_crsf_result(
        &mut self,
        rx_mcu_us: u64,
        res: Result<CrsfPacket, CrsfError>,
        step: &mut RcRxStep,
    ) {
        match res {
            Ok(pkt) => {
                if let CrsfPacket::LinkStatistics(stats) = &pkt
                    && stats.uplink_link_quality > CRSF_MAX_LINK_QUALITY
                {
                    self.record_decode_error(step);
                    return;
                }
                let is_uplink = matches!(
                    pkt,
                    CrsfPacket::RcChannels(_) | CrsfPacket::LinkStatistics(_)
                );
                if is_uplink {
                    self.record_uplink_lock(rx_mcu_us, step);
                }
                if let Some(crsf_snap) = self.crsf_tracker.push_packet(rx_mcu_us, &pkt) {
                    step.record_snapshot(crsf_snap);
                }
            }
            Err(_) => {
                self.record_decode_error(step);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ghst::{
        GHST_TICKS_MID, GhstAuxBank, GhstBatteryPack, GhstLinkStatistics, encode_ghst_battery_pack,
        encode_ghst_link_statistics, encode_ghst_rc_channels,
    };
    use crate::{
        BatterySensor, CRSF_MAX_PACKET_LEN, CRSF_TICKS_MAX, CRSF_TICKS_MIN, encode_battery_sensor,
        encode_link_statistics, encode_rc_channels,
    };
    use bbcore::{CommandMux, CrsfInput};
    use bbwire::ControlAuthority;

    fn to_mux_input(snap: &RcMuxSnapshot) -> CrsfInput {
        CrsfInput {
            last_frame_us: snap.last_frame_us,
            link_quality: snap.link_quality,
            arm_switch_active: snap.arm_switch_active,
            override_switch_active: snap.override_switch_active,
            roll_norm: snap.roll_norm,
            pitch_norm: snap.pitch_norm,
            yaw_norm: snap.yaw_norm,
            throttle_norm: snap.throttle_norm,
        }
    }

    fn sample_crsf_stats(lq: u8) -> LinkStatistics {
        LinkStatistics {
            uplink_rssi_ant1: 48,
            uplink_rssi_ant2: 50,
            uplink_link_quality: lq,
            uplink_snr_db: 8,
            active_antenna: 0,
            rf_mode: 2,
            uplink_tx_power: 3,
            downlink_rssi: 52,
            downlink_link_quality: 98,
            downlink_snr_db: 9,
        }
    }

    fn crsf_channels(throttle: u16, arm_high: bool, override_high: bool) -> [u16; 16] {
        let mut ch = [CRSF_TICKS_MID; 16];
        ch[0] = CRSF_TICKS_MAX; // roll = +1.0
        ch[1] = CRSF_TICKS_MIN; // pitch = -1.0
        ch[2] = throttle;
        ch[3] = CRSF_TICKS_MID; // yaw = 0.0
        ch[4] = if arm_high { 1811 } else { 172 };
        ch[5] = if override_high { 1811 } else { 172 };
        ch
    }

    // spec: crsf-mux / Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
    #[test]
    fn crsf_link_tracker_enforces_prearm_health_stats_expiry_disconnect_and_rollback() {
        let mut tracker = CrsfLinkTracker::new();
        let mut mux = CommandMux::new();

        // 1. Pre-health 0x16 frames (including disarmed idle-throttle) MUST NOT satisfy pre-arm
        //    or emit a snapshot before healthy 0x14 arrives:
        let clean_disarm_ch = crsf_channels(CRSF_TICKS_MIN, false, true);
        let hot_arm_ch = crsf_channels(CRSF_TICKS_MIN, true, true);
        assert_eq!(
            tracker.push_packet(10_000, &CrsfPacket::RcChannels(clean_disarm_ch)),
            None
        );
        assert!(!tracker.is_ready());
        assert_eq!(tracker.last_rc_channels_us(), None);

        // 2. Out-of-range `uplink_link_quality > 100` (`101`, `255`) is rejected BEFORE updating `last_uplink_us`:
        for bad_lq in [101_u8, 255_u8] {
            assert_eq!(
                tracker.push_packet(
                    12_000,
                    &CrsfPacket::LinkStatistics(sample_crsf_stats(bad_lq))
                ),
                None
            );
            assert_eq!(tracker.link_statistics(), None);
            assert_eq!(tracker.last_link_stats_us(), None);
            assert_eq!(tracker.last_uplink_us(), Some(10_000));
        }

        // 3. Downlink telemetry packets (`0x08` Battery) do NOT advance `last_uplink_us`:
        let prev_uplink = tracker.last_uplink_us();
        assert_eq!(
            tracker.push_packet(
                500_000,
                &CrsfPacket::BatterySensor(BatterySensor {
                    voltage_dv: 168,
                    current_da: 10,
                    capacity_mah: 100,
                    remaining_pct: 90,
                })
            ),
            None
        );
        assert_eq!(prev_uplink, Some(10_000));
        assert_eq!(tracker.last_uplink_us(), Some(10_000));

        // 4. Healthy `0x14` (`lq = 1` boundary and `lq = 100` boundary) establishes link health,
        //    but withholds snapshot until a post-health `0x16` arrives:
        assert_eq!(
            tracker.push_packet(20_000, &CrsfPacket::LinkStatistics(sample_crsf_stats(1))),
            None
        );
        assert!(!tracker.is_ready());
        assert_eq!(tracker.last_link_stats_us(), Some(20_000));
        assert_eq!(tracker.link_statistics(), Some(sample_crsf_stats(1)));

        // Hot-switch `Ch 5` high arriving right after `0x14` emits snapshot, yet `CommandMux`
        // stays disarmed because pre-health `clean_disarm_ch` was ignored!
        let hot_snap = tracker
            .push_packet(24_000, &CrsfPacket::RcChannels(hot_arm_ch))
            .expect("ready once 0x14 + post-health 0x16 arrive");
        assert!(tracker.is_ready());
        assert_eq!(tracker.last_rc_channels_us(), Some(24_000));
        assert_eq!(hot_snap.link_quality, 1);
        assert_eq!(hot_snap.last_frame_us, 24_000);
        mux.update_crsf(to_mux_input(&hot_snap));
        let out_hot = mux.step(24_500);
        assert!(!out_hot.armed);
        assert_eq!(out_hot.authority(), ControlAuthority::DirectCrsfOverride);

        // Clean disarm (`Ch 5` low at idle throttle) -> arm (`Ch 5` high at idle throttle) arms `CommandMux`:
        let disarm_snap = tracker
            .push_packet(28_000, &CrsfPacket::RcChannels(clean_disarm_ch))
            .unwrap();
        mux.update_crsf(to_mux_input(&disarm_snap));
        let arm_snap = tracker
            .push_packet(32_000, &CrsfPacket::RcChannels(hot_arm_ch))
            .unwrap();
        mux.update_crsf(to_mux_input(&arm_snap));
        let out_armed = mux.step(32_500);
        assert!(out_armed.armed);
        assert_eq!(out_armed.authority(), ControlAuthority::DirectCrsfOverride);
        assert!((arm_snap.roll_norm - 1.0).abs() <= 1e-5);
        assert!((arm_snap.pitch_norm - (-1.0)).abs() <= 1e-5);
        assert!((arm_snap.yaw_norm - 0.0).abs() <= 1e-5);
        assert!((arm_snap.throttle_norm - 0.0).abs() <= 1e-5);

        // 5. Verify exact `300_000 us` `0x14` `LINK_STATISTICS` freshness boundary even while `0x16`
        //    arrives every `100_000 us`:
        //    `last_link_stats_us == 20_000`, so `ls` is fresh through `320_000` and expires at `320_001`.
        let s1 = tracker
            .push_packet(120_000, &CrsfPacket::RcChannels(hot_arm_ch))
            .unwrap();
        assert_eq!(s1.last_frame_us, 120_000); // min(120_000, 20_000 + 150_000 = 170_000)
        let s2 = tracker
            .push_packet(220_000, &CrsfPacket::RcChannels(hot_arm_ch))
            .unwrap();
        // Because `ls` expires at `320_000`, `effective_crsf_frame_stamp` clamps `last_frame_us` to `170_000`
        // so `CommandMux::step(320_001)` (`320_001 - 170_000 = 150_001 > 150_000`) expires on time!
        assert_eq!(s2.last_frame_us, 170_000);
        let s_boundary = tracker
            .push_packet(320_000, &CrsfPacket::RcChannels(hot_arm_ch))
            .unwrap();
        assert_eq!(s_boundary.last_frame_us, 170_000);
        mux.update_crsf(to_mux_input(&s_boundary));
        assert!(mux.step(320_000).armed);
        assert!(!mux.step(320_001).armed);

        // At `320_001`, `0x14` is `300_001 us` old -> readiness clears and `0x16` returns `None`:
        assert_eq!(
            tracker.push_packet(320_001, &CrsfPacket::RcChannels(hot_arm_ch)),
            None
        );
        assert!(!tracker.is_ready());

        // 6. Re-establish at `lq = 100` (`400_000 us`), verify exact `150_000 us` `0x16` expiry boundary:
        assert_eq!(
            tracker.push_packet(400_000, &CrsfPacket::LinkStatistics(sample_crsf_stats(100))),
            None
        );
        let s_100 = tracker
            .push_packet(404_000, &CrsfPacket::RcChannels(clean_disarm_ch))
            .unwrap();
        assert_eq!(s_100.link_quality, 100);
        // Refresh `0x14` at `554_000` (`150_000 us` after `404_000`) -> still ready!
        let s_rc_edge = tracker
            .push_packet(554_000, &CrsfPacket::LinkStatistics(sample_crsf_stats(95)))
            .unwrap();
        assert_eq!(s_rc_edge.last_frame_us, 404_000);
        // At `554_001`, `last_rc_channels_us` (`404_000`) is `150_001 us` old -> clears readiness:
        assert_eq!(
            tracker.push_packet(554_001, &CrsfPacket::LinkStatistics(sample_crsf_stats(95))),
            None
        );
        assert_eq!(tracker.last_rc_channels_us(), None);

        // 7. Re-establish healthy snapshot, then test `lq == 0` one-shot immediate disconnect:
        tracker.push_packet(560_000, &CrsfPacket::LinkStatistics(sample_crsf_stats(90)));
        let live = tracker
            .push_packet(564_000, &CrsfPacket::RcChannels(clean_disarm_ch))
            .unwrap();
        mux.update_crsf(to_mux_input(&live));
        let arm2 = tracker
            .push_packet(568_000, &CrsfPacket::RcChannels(hot_arm_ch))
            .unwrap();
        mux.update_crsf(to_mux_input(&arm2));
        assert!(mux.step(568_500).armed);

        let disc = tracker
            .push_packet(570_000, &CrsfPacket::LinkStatistics(sample_crsf_stats(0)))
            .expect("one-shot lq==0 disconnect snapshot");
        assert_eq!(disc.link_quality, 0);
        assert_eq!(disc.last_frame_us, 570_000);
        mux.update_crsf(to_mux_input(&disc));
        assert!(!mux.step(570_100).armed);
        // Second consecutive `lq == 0` does not spam duplicate disconnect snapshots:
        assert_eq!(
            tracker.push_packet(574_000, &CrsfPacket::LinkStatistics(sample_crsf_stats(0))),
            None
        );

        // 8. Verify standalone `0x14`-only `> 150_000 us` overall uplink gap reset (even though `0x14`
        //    alone is `< 300_000 us` old): `0x14` at `600_000`, dead air until `750_001` (`150_001 us` gap)
        //    MUST invalidate `0x14` so `0x16` at `750_001` returns `None`:
        tracker.push_packet(600_000, &CrsfPacket::LinkStatistics(sample_crsf_stats(80)));
        assert_eq!(
            tracker.push_packet(750_001, &CrsfPacket::RcChannels(clean_disarm_ch)),
            None
        );
        assert_eq!(tracker.last_link_stats_us(), None);

        // Whereas `0x14` at `800_000` followed by `0x16` at exact `950_000` (`150_000 us` gap) succeeds:
        tracker.push_packet(800_000, &CrsfPacket::LinkStatistics(sample_crsf_stats(80)));
        assert!(
            tracker
                .push_packet(950_000, &CrsfPacket::RcChannels(clean_disarm_ch))
                .is_some()
        );
        // Overall gap `1_100_001 - 950_000 = 150_001 > 150_000` resets link stats, so `0x16` alone returns `None`,
        // while preserving `consumer_has_healthy_snapshot` for subsequent `lq == 0` or rollback!
        assert_eq!(
            tracker.push_packet(1_100_001, &CrsfPacket::RcChannels(clean_disarm_ch)),
            None
        );
        // Backward-clock rollback (`1_099_999 < 1_100_001`) emits immediate disconnect:
        let rb_disc = tracker
            .push_packet(
                1_099_999,
                &CrsfPacket::LinkStatistics(sample_crsf_stats(80)),
            )
            .expect("backward-clock rollback emits disconnect");
        assert_eq!(rb_disc.link_quality, 0);
        assert_eq!(rb_disc.last_frame_us, 1_099_999);
        // Second rollback with `consumer_has_healthy_snapshot == false` emits `None`:
        assert_eq!(
            tracker.push_packet(
                1_099_000,
                &CrsfPacket::LinkStatistics(sample_crsf_stats(80))
            ),
            None
        );
    }

    // spec: crsf-mux / Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
    #[test]
    fn mcu_rc_endpoint_auto_scan_lock_unlock_uart_error_recovery_and_sub_2ms_override() {
        let mut ep = McuRcEndpoint::new_auto();
        assert!(ep.is_auto_scan());
        assert!(!ep.is_locked());
        assert_eq!(ep.active_bus(), RcPhysicalBus::GhstHalfDuplexPc6);
        assert_eq!(ep.rx_uplink_frames_ok(), 0);
        assert_eq!(ep.rx_error_count(), 0);

        // Initial poll records window start at `t = 1_000` without switching:
        assert_eq!(ep.poll_bus_switch(1_000), None);
        // At `250_999` (`dwell = 249_999 < 250_000`), stays on `GhstHalfDuplexPc6`:
        assert_eq!(ep.poll_bus_switch(250_999), None);
        // At `251_000` (`dwell = 250_000`), switches to `CrsfFullDuplexPc6Pc7`:
        assert_eq!(
            ep.poll_bus_switch(251_000),
            Some(RcPhysicalBus::CrsfFullDuplexPc6Pc7)
        );
        assert_eq!(ep.active_bus(), RcPhysicalBus::CrsfFullDuplexPc6Pc7);

        // Simulate partial garbage + hardware UART overrun before valid 2-wire CRSF frames:
        let mut ls_wire = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_len = encode_link_statistics(&sample_crsf_stats(99), &mut ls_wire)
            .unwrap()
            .len();
        let mut rc_disarm_wire = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_disarm_len = encode_rc_channels(
            &crsf_channels(CRSF_TICKS_MIN, false, false),
            &mut rc_disarm_wire,
        )
        .unwrap()
        .len();
        let mut rc_override_wire = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_ovr_len = encode_rc_channels(
            &crsf_channels(CRSF_TICKS_MIN, true, true),
            &mut rc_override_wire,
        )
        .unwrap()
        .len();

        // Feed torn prefix `[0xC8, 0x18, 0x16, 0xAA]` then trigger `note_hardware_rx_error()`:
        let _ = ep.ingest_rx_bytes(252_000, &[0xC8, 0x18, 0x16, 0xAA]);
        ep.note_hardware_rx_error();
        assert_eq!(ep.rx_error_count(), 1);

        // Immediately feed valid `0x14` + `0x16` (fragmented 3 bytes at a time): must decode cleanly
        // without torn prefix poisoning it, and lock `Auto` onto `CrsfFullDuplexPc6Pc7`!
        let step_ls = ep.ingest_rx_bytes(253_000, &ls_wire[..ls_len]);
        assert_eq!(step_ls.valid_uplink_frames, 1);
        assert_eq!(step_ls.decode_errors, 0);
        assert!(ep.is_locked());
        assert_eq!(ep.rx_uplink_frames_ok(), 1);

        let mut mux = CommandMux::new();
        mux.update_companion_command(
            253_500,
            bbwire::CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 253_500,
                source_age_us: 0,
                mode: bbwire::CompanionMode::AutonomousVelocity {
                    vx_m_s: 2.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert_eq!(
            mux.step(254_000).authority(),
            ControlAuthority::CompanionAutonomous
        );

        // Clean disarm frame at `254_200 us`:
        let mut disarm_snap = None;
        for chunk in rc_disarm_wire[..rc_disarm_len].chunks(3) {
            let st = ep.ingest_rx_bytes(254_200, chunk);
            if st.latest_healthy_snapshot().is_some() {
                disarm_snap = st.latest_healthy_snapshot();
            }
        }
        mux.update_crsf(to_mux_input(&disarm_snap.unwrap()));
        assert_eq!(
            mux.step(255_000).authority(),
            ControlAuthority::CompanionAutonomous
        );

        // Hardware override + arm frame completes at `255_619 us` (`26` bytes @ `420,000` baud = `619 us`),
        // and next `1 kHz` tick at `256_000 us` (`381 us` later, total `1_000 us < 2_000 us`) preempts
        // `CompanionAutonomous` into `DirectCrsfOverride`!
        let ovr_step = ep.ingest_rx_bytes(255_619, &rc_override_wire[..rc_ovr_len]);
        let ovr_snap = ovr_step
            .latest_healthy_snapshot()
            .expect("override snapshot");
        assert_eq!(ovr_snap.protocol, RcWireProtocol::Crsf);
        mux.update_crsf(to_mux_input(&ovr_snap));
        let mux_out = mux.step(256_000);
        assert_eq!(mux_out.authority(), ControlAuthority::DirectCrsfOverride);
        assert!(mux_out.armed);

        // While locked, `poll_bus_switch` does NOT switch at `250 ms`, nor at exact `1_000_000 us` silence (`1_255_619`):
        assert_eq!(ep.poll_bus_switch(600_000), None);
        assert_eq!(ep.poll_bus_switch(1_255_619), None);
        assert!(ep.is_locked());

        // At `1_255_620` (`1_000_001 us > 1_000_000 us` silence), `Auto` unlocks and switches back to `GhstHalfDuplexPc6`:
        assert_eq!(
            ep.poll_bus_switch(1_255_620),
            Some(RcPhysicalBus::GhstHalfDuplexPc6)
        );
        assert!(!ep.is_locked());
        assert_eq!(ep.active_bus(), RcPhysicalBus::GhstHalfDuplexPc6);

        // Verify `GHST` uplink + `0x89` half-duplex telemetry echo handling on `GhstHalfDuplexPc6`
        // (including false `0x82` sync byte followed immediately by valid frame via inner `poll()` loop):
        let mut echo_buf = [0u8; 18];
        let echo_slice = encode_ghst_battery_pack(
            &GhstBatteryPack {
                voltage_10mv: 1680,
                current_10ma: 100,
                consumed_10mah: 50,
                reserved: [0; 4],
            },
            &mut echo_buf,
        )
        .unwrap();
        // Echo alone MUST NOT lock `Auto` scan or increment `valid_uplink_frames`:
        let echo_step = ep.ingest_rx_bytes(1_260_000, echo_slice);
        assert_eq!(echo_step.valid_uplink_frames, 0);
        assert!(!ep.is_locked());

        let primary = [GHST_TICKS_MID; 4];
        let mut ghst_ls_buf = [0u8; 18];
        let ghst_ls = encode_ghst_link_statistics(
            &primary,
            &GhstLinkStatistics {
                link_quality: 99,
                rssi_neg_dbm: 40,
                rf_mode: 5,
                tx_power_dbm: 20,
            },
            &mut ghst_ls_buf,
        )
        .unwrap();
        let mut ghst_rc_buf = [0u8; 18];
        let ghst_rc = encode_ghst_rc_channels(
            GhstAuxBank::Ch5To8,
            &primary,
            &[172, 1811, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut ghst_rc_buf,
        )
        .unwrap();

        // Prepend false `0x82, 0x10` sync+len (`total_len = 18`) ahead of 14-byte `ghst_ls` + `ghst_rc`
        // so `push_byte` rejects the false candidate on CRC mismatch and drains `ghst_ls` inside `poll()`:
        let mut stream = [0u8; 34];
        stream[0] = 0x82;
        stream[1] = 0x10;
        stream[2..16].copy_from_slice(ghst_ls);
        stream[16..30].copy_from_slice(ghst_rc);
        let ghst_step = ep.ingest_rx_bytes(1_264_000, &stream[..30]);
        assert!(ghst_step.decode_errors >= 1);
        assert_eq!(ghst_step.valid_uplink_frames, 2);
        assert!(ep.is_locked());
        let ghst_snap = ghst_step.latest_healthy_snapshot().expect("GHST snapshot");
        assert_eq!(ghst_snap.protocol, RcWireProtocol::Ghst);
        assert_eq!(ghst_snap.link_quality, 99);
        assert!(!ghst_snap.arm_switch_active);
        assert!(ghst_snap.override_switch_active);

        // Fixed-bus endpoint (`RcPhysicalBus::GhstHalfDuplexPc7`) never switches on `poll_bus_switch`:
        let mut fixed = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplexPc7);
        assert!(!fixed.is_auto_scan());
        assert!(fixed.is_locked());
        assert_eq!(fixed.active_bus(), RcPhysicalBus::GhstHalfDuplexPc7);
        assert_eq!(fixed.poll_bus_switch(10_000_000), None);
        assert_eq!(
            RcPhysicalBus::GhstHalfDuplexPc7.next_auto_candidate(),
            RcPhysicalBus::GhstHalfDuplexPc6
        );

        // Also verify CRSF inner `poll()` drain after a long false-sync `0xC8, 0x20` (`total_len = 34`)
        // wrapping a 14-byte `LINK_STATISTICS` packet + 26-byte `RC_CHANNELS_PACKED`:
        let mut crsf_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplexPc6Pc7);
        let mut crsf_stream = [0u8; 42];
        crsf_stream[0] = 0xC8;
        crsf_stream[1] = 0x20; // 34-byte false candidate
        crsf_stream[2..2 + ls_len].copy_from_slice(&ls_wire[..ls_len]);
        crsf_stream[2 + ls_len..2 + ls_len + rc_disarm_len]
            .copy_from_slice(&rc_disarm_wire[..rc_disarm_len]);
        let c_step = crsf_ep.ingest_rx_bytes(50_000, &crsf_stream[..2 + ls_len + rc_disarm_len]);
        assert!(c_step.decode_errors >= 1);
        assert_eq!(c_step.valid_uplink_frames, 2);
        assert!(c_step.latest_healthy_snapshot().is_some());

        // Downlink CRSF packet (`0x08` Battery) does NOT count as an uplink frame or lock an unlocked Auto scan:
        let mut auto_crsf = McuRcEndpoint::new_auto();
        assert_eq!(auto_crsf.poll_bus_switch(0), None);
        assert_eq!(
            auto_crsf.poll_bus_switch(RC_AUTO_SCAN_DWELL_US),
            Some(RcPhysicalBus::CrsfFullDuplexPc6Pc7)
        );
        let mut bat_wire = [0u8; CRSF_MAX_PACKET_LEN];
        let bat_slice = encode_battery_sensor(
            &BatterySensor {
                voltage_dv: 168,
                current_da: 12,
                capacity_mah: 250,
                remaining_pct: 85,
            },
            &mut bat_wire,
        )
        .unwrap();
        let bat_step = auto_crsf.ingest_rx_bytes(260_000, bat_slice);
        assert_eq!(bat_step.valid_uplink_frames, 0);
        assert!(!auto_crsf.is_locked());
    }

    fn apply_drain(mux: &mut CommandMux, drain: &RcPendingDrain) {
        for snap in drain.snapshots() {
            mux.update_crsf(to_mux_input(snap));
        }
    }

    fn arm_crsf_endpoint_and_mux(
        ep: &mut McuRcEndpoint,
        bridge: &mut RcPendingBridge,
        mux: &mut CommandMux,
    ) {
        let mut ls_ok = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_ok_slice = encode_link_statistics(&sample_crsf_stats(99), &mut ls_ok).unwrap();
        let mut rc_disarm = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_disarm_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, false, true), &mut rc_disarm)
                .unwrap();
        let mut rc_arm = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_arm_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, true, true), &mut rc_arm).unwrap();

        let s1 = ep.ingest_rx_bytes(10_000, ls_ok_slice);
        assert!(!bridge.record_step(&s1));
        let s2 = ep.ingest_rx_bytes(14_000, rc_disarm_slice);
        assert!(bridge.record_step(&s2));
        apply_drain(mux, &bridge.drain(ep));
        assert!(!mux.step(14_500).armed);

        let s3 = ep.ingest_rx_bytes(18_000, rc_arm_slice);
        assert!(bridge.record_step(&s3));
        apply_drain(mux, &bridge.drain(ep));
        assert!(mux.step(18_500).armed);
    }

    // spec: crsf-mux / Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
    #[test]
    fn disconnect_preserved_across_single_dma_chunk_and_multiple_bridge_publications() {
        let mut ls_zero = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_zero_slice = encode_link_statistics(&sample_crsf_stats(0), &mut ls_zero).unwrap();
        let mut ls_ok = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_ok_slice = encode_link_statistics(&sample_crsf_stats(99), &mut ls_ok).unwrap();
        let mut ls_77 = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_77_slice = encode_link_statistics(&sample_crsf_stats(77), &mut ls_77).unwrap();
        let mut rc_arm = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_arm_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, true, true), &mut rc_arm).unwrap();
        let mut rc_disarm = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_disarm_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, false, true), &mut rc_disarm)
                .unwrap();

        // 1. Exact 54-byte sequence `[zero-LQ stats (14B), healthy stats (14B), arm-high idle channels (26B)]`
        //    delivered in ONE read: MUST disarm `CommandMux` and require a clean re-arm cycle!
        let mut burst_54 = [0u8; 54];
        assert_eq!(
            ls_zero_slice.len() + ls_ok_slice.len() + rc_arm_slice.len(),
            54
        );
        burst_54[..14].copy_from_slice(ls_zero_slice);
        burst_54[14..28].copy_from_slice(ls_ok_slice);
        burst_54[28..54].copy_from_slice(rc_arm_slice);

        let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplexPc6Pc7);
        let mut bridge = RcPendingBridge::default();
        let mut mux = CommandMux::new();
        arm_crsf_endpoint_and_mux(&mut ep, &mut bridge, &mut mux);

        // Normal non-overflowing drain preserves cached channels so standalone `0x14` updates LQ:
        let normal_ls = ep.ingest_rx_bytes(20_000, ls_77_slice);
        assert_eq!(
            normal_ls.latest_healthy_snapshot().unwrap().link_quality,
            77
        );
        assert!(bridge.record_step(&normal_ls));
        apply_drain(&mut mux, &bridge.drain(&mut ep));
        assert!(mux.step(20_500).armed);

        let step = ep.ingest_rx_bytes(22_000, &burst_54);
        assert!(step.saw_disconnect());
        assert_eq!(step.snapshots().len(), 2);
        assert_eq!(step.snapshots()[0].link_quality, 0);
        assert_eq!(step.snapshots()[0].last_frame_us, 22_000);
        assert_eq!(step.latest_healthy_snapshot().unwrap().link_quality, 99);
        assert!(bridge.record_step(&step));

        let drain = bridge.drain(&mut ep);
        assert!(!drain.is_empty());
        assert!(!drain.overflowed);
        assert_eq!(drain.snapshots().len(), 2);
        assert_eq!(drain.snapshots()[0].link_quality, 0);
        assert_eq!(drain.snapshots()[0].last_frame_us, 22_000);
        assert_eq!(drain.snapshots()[1].link_quality, 99);
        apply_drain(&mut mux, &drain);
        assert!(!mux.step(22_500).armed);
        assert!(!mux.seen_clean_disarm());

        // Subsequent `arm_high` frames alone keep `mux` disarmed until a fresh `arm_low -> arm_high` cycle:
        let keep_hot = ep.ingest_rx_bytes(26_000, rc_arm_slice);
        let _ = bridge.record_step(&keep_hot);
        apply_drain(&mut mux, &bridge.drain(&mut ep));
        assert!(!mux.step(26_500).armed);

        let clean_low = ep.ingest_rx_bytes(30_000, rc_disarm_slice);
        let _ = bridge.record_step(&clean_low);
        apply_drain(&mut mux, &bridge.drain(&mut ep));
        assert!(!mux.step(30_500).armed);

        let clean_high = ep.ingest_rx_bytes(34_000, rc_arm_slice);
        let _ = bridge.record_step(&clean_high);
        apply_drain(&mut mux, &bridge.drain(&mut ep));
        assert!(mux.step(34_500).armed);

        // 2. Across MULTIPLE `RcPendingBridge` publications before ONE `CommandMux` tick:
        //    Publication A: `lq == 0` disconnect @ `38_000`
        //    Publication B: healthy `0x14` + `arm_high` `0x16` @ `40_000`
        //    Publication C: empty/noise byte chunk (`changed == false`) @ `40_500`
        let pub_a = ep.ingest_rx_bytes(38_000, ls_zero_slice);
        assert!(pub_a.saw_disconnect());
        assert_eq!(pub_a.latest_healthy_snapshot(), None);
        assert_eq!(pub_a.last_snapshot().unwrap().link_quality, 0);
        assert!(bridge.record_step(&pub_a));

        let mut rec_40 = [0u8; 40];
        rec_40[..14].copy_from_slice(ls_ok_slice);
        rec_40[14..40].copy_from_slice(rc_arm_slice);
        let pub_b = ep.ingest_rx_bytes(40_000, &rec_40);
        assert!(!pub_b.saw_disconnect());
        assert!(pub_b.latest_healthy_snapshot().is_some());
        assert!(bridge.record_step(&pub_b));

        let pub_empty = ep.ingest_rx_bytes(40_500, &[]);
        assert_eq!(pub_empty, RcRxStep::default());
        assert!(!bridge.record_step(&pub_empty));

        let multi_drain = bridge.drain(&mut ep);
        assert_eq!(multi_drain.snapshots().len(), 2);
        assert_eq!(multi_drain.snapshots()[0].last_frame_us, 38_000);
        assert_eq!(multi_drain.snapshots()[1].last_frame_us, 40_000);
        apply_drain(&mut mux, &multi_drain);
        assert!(!mux.step(40_500).armed);
        assert!(!mux.seen_clean_disarm());

        // Second `drain()` with no new events is empty:
        let empty_drain = bridge.drain(&mut ep);
        assert!(empty_drain.is_empty());
        assert_eq!(empty_drain, RcPendingDrain::default());
        assert_ne!(multi_drain, empty_drain);

        // Re-arm cleanly across two ticks, then verify trailing disconnect (`[healthy arm_high, zero-LQ stats]`)
        // preserves both snapshots in order so trailing `lq == 0` disarms `mux`!
        let s_low = ep.ingest_rx_bytes(44_000, rc_disarm_slice);
        let _ = bridge.record_step(&s_low);
        apply_drain(&mut mux, &bridge.drain(&mut ep));
        let s_high = ep.ingest_rx_bytes(48_000, rc_arm_slice);
        let _ = bridge.record_step(&s_high);
        apply_drain(&mut mux, &bridge.drain(&mut ep));
        assert!(mux.step(48_500).armed);

        let mut trailing_disc_40 = [0u8; 40];
        trailing_disc_40[..26].copy_from_slice(rc_arm_slice);
        trailing_disc_40[26..40].copy_from_slice(ls_zero_slice);
        let trailing_step = ep.ingest_rx_bytes(52_000, &trailing_disc_40);
        assert!(trailing_step.saw_disconnect());
        assert_eq!(trailing_step.latest_healthy_snapshot(), None);
        assert_eq!(trailing_step.snapshots().len(), 2);
        assert!(bridge.record_step(&trailing_step));
        let trailing_drain = bridge.drain(&mut ep);
        assert_eq!(trailing_drain.snapshots().len(), 2);
        assert_eq!(trailing_drain.snapshots()[1].link_quality, 0);
        apply_drain(&mut mux, &trailing_drain);
        assert!(!mux.step(52_500).armed);

        // Re-arm, then test `record_bus_reset` followed by `GHST` `[0x13 lq=0, 0x13 lq=99, 0x10 arm_high]`!
        let mut ghst_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplexPc6);
        let primary = [GHST_TICKS_MID; 4];
        let mut g_ls_ok = [0u8; 14];
        encode_ghst_link_statistics(
            &primary,
            &GhstLinkStatistics {
                link_quality: 99,
                rssi_neg_dbm: 42,
                rf_mode: 5,
                tx_power_dbm: 20,
            },
            &mut g_ls_ok,
        )
        .unwrap();
        let mut g_ls_zero = [0u8; 14];
        encode_ghst_link_statistics(
            &primary,
            &GhstLinkStatistics {
                link_quality: 0,
                rssi_neg_dbm: 120,
                rf_mode: 5,
                tx_power_dbm: 20,
            },
            &mut g_ls_zero,
        )
        .unwrap();
        let mut g_disarm = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch5To8,
            &[GHST_TICKS_MID, GHST_TICKS_MID, 172, GHST_TICKS_MID],
            &[176, 1808, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut g_disarm,
        )
        .unwrap();
        let mut g_arm = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch5To8,
            &[GHST_TICKS_MID, GHST_TICKS_MID, 172, GHST_TICKS_MID],
            &[1808, 1808, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut g_arm,
        )
        .unwrap();

        let _ = bridge.record_step(&ghst_ep.ingest_rx_bytes(60_000, &g_ls_ok));
        let _ = bridge.record_step(&ghst_ep.ingest_rx_bytes(62_000, &g_disarm));
        apply_drain(&mut mux, &bridge.drain(&mut ghst_ep));
        let _ = bridge.record_step(&ghst_ep.ingest_rx_bytes(64_000, &g_arm));
        apply_drain(&mut mux, &bridge.drain(&mut ghst_ep));
        assert!(mux.step(64_500).armed);
        // Normal non-overflowing GHST drain preserves cached `Ch 5–8` so standalone `0x13` updates LQ:
        let normal_g_ls = ghst_ep.ingest_rx_bytes(64_800, &g_ls_ok);
        assert_eq!(
            normal_g_ls.latest_healthy_snapshot().unwrap().link_quality,
            99
        );
        assert!(bridge.record_step(&normal_g_ls));
        apply_drain(&mut mux, &bridge.drain(&mut ghst_ep));

        // `record_bus_reset` + hot `g_ls_ok` + `g_arm` before `drain()` MUST disarm `mux`:
        bridge.record_bus_reset(RcWireProtocol::Ghst, 65_000);
        let mut g_hot_28 = [0u8; 28];
        g_hot_28[..14].copy_from_slice(&g_ls_ok);
        g_hot_28[14..28].copy_from_slice(&g_arm);
        let _ = bridge.record_step(&ghst_ep.ingest_rx_bytes(66_000, &g_hot_28));
        let bus_reset_drain = bridge.drain(&mut ghst_ep);
        assert_eq!(
            bus_reset_drain.snapshots()[0].protocol,
            RcWireProtocol::Ghst
        );
        assert_eq!(bus_reset_drain.snapshots()[0].last_frame_us, 65_000);
        assert_eq!(bus_reset_drain.snapshots()[0].link_quality, 0);
        apply_drain(&mut mux, &bus_reset_drain);
        assert!(!mux.step(66_500).armed);

        // Re-arm GHST across two drains, then feed 42-byte `[0x13 lq=0, 0x13 lq=99, 0x10 arm_high]` in ONE read:
        let _ = bridge.record_step(&ghst_ep.ingest_rx_bytes(68_000, &g_disarm));
        apply_drain(&mut mux, &bridge.drain(&mut ghst_ep));
        let _ = bridge.record_step(&ghst_ep.ingest_rx_bytes(70_000, &g_arm));
        apply_drain(&mut mux, &bridge.drain(&mut ghst_ep));
        assert!(mux.step(70_500).armed);

        let mut g_burst_42 = [0u8; 42];
        g_burst_42[..14].copy_from_slice(&g_ls_zero);
        g_burst_42[14..28].copy_from_slice(&g_ls_ok);
        g_burst_42[28..42].copy_from_slice(&g_arm);
        let g_step = ghst_ep.ingest_rx_bytes(72_000, &g_burst_42);
        assert!(g_step.saw_disconnect());
        assert!(g_step.latest_healthy_snapshot().is_some());
        let _ = bridge.record_step(&g_step);
        apply_drain(&mut mux, &bridge.drain(&mut ghst_ep));
        assert!(!mux.step(72_500).armed);
    }

    // spec: crsf-mux / Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn batched_healthy_frames_match_per_frame_mux_oracle_and_overflow_fails_closed() {
        let mut ls_zero = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_zero_slice = encode_link_statistics(&sample_crsf_stats(0), &mut ls_zero).unwrap();
        let mut ls_ok = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_ok_slice = encode_link_statistics(&sample_crsf_stats(99), &mut ls_ok).unwrap();
        let mut rc_disarm_idle = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_disarm_idle_slice = encode_rc_channels(
            &crsf_channels(CRSF_TICKS_MIN, false, true),
            &mut rc_disarm_idle,
        )
        .unwrap();
        let mut rc_arm_raised = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_arm_raised_slice = encode_rc_channels(
            &crsf_channels(CRSF_TICKS_MID, true, true),
            &mut rc_arm_raised,
        )
        .unwrap();
        let mut rc_arm_idle = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_arm_idle_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, true, true), &mut rc_arm_idle)
                .unwrap();
        let mut rc_disarm_raised = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_disarm_raised_slice = encode_rc_channels(
            &crsf_channels(CRSF_TICKS_MID, false, true),
            &mut rc_disarm_raised,
        )
        .unwrap();

        // Three independent pipelines:
        // - `oracle_*`: per-frame `ingest_rx_bytes` -> `bridge` -> `drain` -> `CommandMux`
        // - `chunk_*`: single multi-frame `ingest_rx_bytes` read -> `bridge` -> `drain` -> `CommandMux`
        // - `multi_*`: separate per-frame `record_step` publications -> ONE `drain` -> `CommandMux`
        let mut oracle_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplexPc6Pc7);
        let mut oracle_bridge = RcPendingBridge::new();
        let mut oracle_mux = CommandMux::new();

        let mut chunk_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplexPc6Pc7);
        let mut chunk_bridge = RcPendingBridge::new();
        let mut chunk_mux = CommandMux::new();

        let mut multi_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplexPc6Pc7);
        let mut multi_bridge = RcPendingBridge::new();
        let mut multi_mux = CommandMux::new();

        for (ep, br, mux) in [
            (&mut oracle_ep, &mut oracle_bridge, &mut oracle_mux),
            (&mut chunk_ep, &mut chunk_bridge, &mut chunk_mux),
            (&mut multi_ep, &mut multi_bridge, &mut multi_mux),
        ] {
            let _ = br.record_step(&ep.ingest_rx_bytes(10_000, ls_ok_slice));
            let _ = br.record_step(&ep.ingest_rx_bytes(14_000, rc_disarm_idle_slice));
            apply_drain(mux, &br.drain(ep));
            assert!(!mux.step(14_500).armed);
            assert!(mux.seen_clean_disarm());
        }

        // 1. Raised-throttle arm attempt (`arm_high + throttle=0.5`) followed by lowered throttle
        //    (`arm_high + throttle=0.0`) with switch still high: MUST consume `seen_clean_disarm`
        //    and keep `armed == false` across all three delivery modes!
        let _ = oracle_bridge.record_step(&oracle_ep.ingest_rx_bytes(18_000, rc_arm_raised_slice));
        apply_drain(&mut oracle_mux, &oracle_bridge.drain(&mut oracle_ep));
        let _ = oracle_bridge.record_step(&oracle_ep.ingest_rx_bytes(22_000, rc_arm_idle_slice));
        apply_drain(&mut oracle_mux, &oracle_bridge.drain(&mut oracle_ep));
        let o1 = oracle_mux.step(22_500);
        assert!(!o1.armed);
        assert!(!oracle_mux.seen_clean_disarm());

        let mut burst_52 = [0u8; 52];
        burst_52[..26].copy_from_slice(rc_arm_raised_slice);
        burst_52[26..52].copy_from_slice(rc_arm_idle_slice);
        let st_52 = chunk_ep.ingest_rx_bytes(22_000, &burst_52);
        assert_eq!(st_52.snapshots().len(), 2);
        assert!(chunk_bridge.record_step(&st_52));
        apply_drain(&mut chunk_mux, &chunk_bridge.drain(&mut chunk_ep));
        let c1 = chunk_mux.step(22_500);
        assert_eq!(
            (c1.armed, chunk_mux.seen_clean_disarm(), c1.authority()),
            (o1.armed, oracle_mux.seen_clean_disarm(), o1.authority()),
            "52-byte single read must match per-frame mux oracle"
        );

        assert!(multi_bridge.record_step(&multi_ep.ingest_rx_bytes(18_000, rc_arm_raised_slice)));
        assert!(multi_bridge.record_step(&multi_ep.ingest_rx_bytes(22_000, rc_arm_idle_slice)));
        apply_drain(&mut multi_mux, &multi_bridge.drain(&mut multi_ep));
        let m1 = multi_mux.step(22_500);
        assert_eq!(
            (m1.armed, multi_mux.seen_clean_disarm(), m1.authority()),
            (o1.armed, oracle_mux.seen_clean_disarm(), o1.authority()),
            "multi-publication bridge drain must match per-frame mux oracle"
        );

        // 2. Subsequent valid clean cycle `[arm_low + idle, arm_high + idle]` MUST arm all three!
        let _ = oracle_bridge.record_step(&oracle_ep.ingest_rx_bytes(26_000, rc_disarm_idle_slice));
        apply_drain(&mut oracle_mux, &oracle_bridge.drain(&mut oracle_ep));
        let _ = oracle_bridge.record_step(&oracle_ep.ingest_rx_bytes(30_000, rc_arm_idle_slice));
        apply_drain(&mut oracle_mux, &oracle_bridge.drain(&mut oracle_ep));
        let o2 = oracle_mux.step(30_500);
        assert!(o2.armed);

        let mut clean_52 = [0u8; 52];
        clean_52[..26].copy_from_slice(rc_disarm_idle_slice);
        clean_52[26..52].copy_from_slice(rc_arm_idle_slice);
        let _ = chunk_bridge.record_step(&chunk_ep.ingest_rx_bytes(30_000, &clean_52));
        apply_drain(&mut chunk_mux, &chunk_bridge.drain(&mut chunk_ep));
        let c2 = chunk_mux.step(30_500);
        assert_eq!(
            (c2.armed, chunk_mux.seen_clean_disarm()),
            (o2.armed, oracle_mux.seen_clean_disarm())
        );

        let _ = multi_bridge.record_step(&multi_ep.ingest_rx_bytes(26_000, rc_disarm_idle_slice));
        let _ = multi_bridge.record_step(&multi_ep.ingest_rx_bytes(30_000, rc_arm_idle_slice));
        apply_drain(&mut multi_mux, &multi_bridge.drain(&mut multi_ep));
        let m2 = multi_mux.step(30_500);
        assert_eq!(
            (m2.armed, multi_mux.seen_clean_disarm()),
            (o2.armed, oracle_mux.seen_clean_disarm())
        );

        // 3. While armed, `[arm_low + raised_throttle, arm_high + idle]` MUST disarm and clear
        //    `seen_clean_disarm` across all three (never staying armed due to trailing `arm_high`)!
        let _ =
            oracle_bridge.record_step(&oracle_ep.ingest_rx_bytes(34_000, rc_disarm_raised_slice));
        apply_drain(&mut oracle_mux, &oracle_bridge.drain(&mut oracle_ep));
        let _ = oracle_bridge.record_step(&oracle_ep.ingest_rx_bytes(38_000, rc_arm_idle_slice));
        apply_drain(&mut oracle_mux, &oracle_bridge.drain(&mut oracle_ep));
        let o3 = oracle_mux.step(38_500);
        assert!(!o3.armed);
        assert!(!oracle_mux.seen_clean_disarm());

        let mut toggle_52 = [0u8; 52];
        toggle_52[..26].copy_from_slice(rc_disarm_raised_slice);
        toggle_52[26..52].copy_from_slice(rc_arm_idle_slice);
        let _ = chunk_bridge.record_step(&chunk_ep.ingest_rx_bytes(38_000, &toggle_52));
        apply_drain(&mut chunk_mux, &chunk_bridge.drain(&mut chunk_ep));
        assert_eq!(
            (chunk_mux.step(38_500).armed, chunk_mux.seen_clean_disarm()),
            (o3.armed, oracle_mux.seen_clean_disarm())
        );

        let _ = multi_bridge.record_step(&multi_ep.ingest_rx_bytes(34_000, rc_disarm_raised_slice));
        let _ = multi_bridge.record_step(&multi_ep.ingest_rx_bytes(38_000, rc_arm_idle_slice));
        apply_drain(&mut multi_mux, &multi_bridge.drain(&mut multi_ep));
        assert_eq!(
            (multi_mux.step(38_500).armed, multi_mux.seen_clean_disarm()),
            (o3.armed, oracle_mux.seen_clean_disarm())
        );

        // 4. GHST parity: 28-byte `[0x10 arm_high+raised_throttle, 0x10 arm_high+idle]` after clean disarm!
        let mut ghst_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplexPc6);
        let mut ghst_br = RcPendingBridge::new();
        let mut ghst_mux = CommandMux::new();
        let mut g_ls = [0u8; 14];
        encode_ghst_link_statistics(
            &[GHST_TICKS_MID, GHST_TICKS_MID, 172, GHST_TICKS_MID],
            &GhstLinkStatistics {
                link_quality: 99,
                rssi_neg_dbm: 42,
                rf_mode: 5,
                tx_power_dbm: 20,
            },
            &mut g_ls,
        )
        .unwrap();
        let mut g_ls_zero = [0u8; 14];
        encode_ghst_link_statistics(
            &[GHST_TICKS_MID, GHST_TICKS_MID, 172, GHST_TICKS_MID],
            &GhstLinkStatistics {
                link_quality: 0,
                rssi_neg_dbm: 120,
                rf_mode: 5,
                tx_power_dbm: 20,
            },
            &mut g_ls_zero,
        )
        .unwrap();
        let mut g_disarm_idle = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch5To8,
            &[GHST_TICKS_MID, GHST_TICKS_MID, 172, GHST_TICKS_MID],
            &[176, 1808, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut g_disarm_idle,
        )
        .unwrap();
        let mut g_arm_raised = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch5To8,
            &[
                GHST_TICKS_MID,
                GHST_TICKS_MID,
                GHST_TICKS_MID,
                GHST_TICKS_MID,
            ],
            &[1808, 1808, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut g_arm_raised,
        )
        .unwrap();
        let mut g_arm_idle = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch5To8,
            &[GHST_TICKS_MID, GHST_TICKS_MID, 172, GHST_TICKS_MID],
            &[1808, 1808, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut g_arm_idle,
        )
        .unwrap();
        let mut g_ch9_idle = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch9To12,
            &[GHST_TICKS_MID, GHST_TICKS_MID, 172, GHST_TICKS_MID],
            &[GHST_TICKS_MID; 4],
            &mut g_ch9_idle,
        )
        .unwrap();
        let mut g_ch13_idle = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch13To16,
            &[GHST_TICKS_MID, GHST_TICKS_MID, 172, GHST_TICKS_MID],
            &[GHST_TICKS_MID; 4],
            &mut g_ch13_idle,
        )
        .unwrap();
        let mut g_primary_only_idle = g_ch9_idle;
        g_primary_only_idle[2] = 0x14;
        g_primary_only_idle[13] = crate::crsf_crc8(&g_primary_only_idle[2..13]);

        let _ = ghst_br.record_step(&ghst_ep.ingest_rx_bytes(10_000, &g_ls));
        let _ = ghst_br.record_step(&ghst_ep.ingest_rx_bytes(12_000, &g_disarm_idle));
        apply_drain(&mut ghst_mux, &ghst_br.drain(&mut ghst_ep));
        assert!(ghst_mux.seen_clean_disarm());

        let mut g_28 = [0u8; 28];
        g_28[..14].copy_from_slice(&g_arm_raised);
        g_28[14..28].copy_from_slice(&g_arm_idle);
        let _ = ghst_br.record_step(&ghst_ep.ingest_rx_bytes(14_000, &g_28));
        apply_drain(&mut ghst_mux, &ghst_br.drain(&mut ghst_ep));
        assert!(!ghst_mux.step(14_500).armed);
        assert!(!ghst_mux.seen_clean_disarm());

        // 5. Exact capacity (`RC_MAX_QUEUED_SNAPSHOTS == 16`) succeeds without overflow, while `17`
        //    and `18` snapshots fail closed (`overflowed = true` -> `link_quality == 0` reset AND
        //    invalidated endpoint channel state) across BOTH single-chunk `ingest_rx_bytes` and
        //    multi-publication `RcPendingBridge` on BOTH `CRSF` and `GHST`!
        let mut exact_16_bytes = [0u8; 26 * RC_MAX_QUEUED_SNAPSHOTS];
        for i in 0..RC_MAX_QUEUED_SNAPSHOTS {
            let src = if i + 1 == RC_MAX_QUEUED_SNAPSHOTS {
                rc_arm_idle_slice
            } else {
                rc_disarm_idle_slice
            };
            exact_16_bytes[i * 26..(i + 1) * 26].copy_from_slice(src);
        }
        let step_16 = chunk_ep.ingest_rx_bytes(50_000, &exact_16_bytes);
        assert!(!step_16.overflowed);
        assert_eq!(step_16.snapshots().len(), RC_MAX_QUEUED_SNAPSHOTS);
        assert!(chunk_bridge.record_step(&step_16));
        assert!(!chunk_bridge.is_overflowed());
        let drain_16 = chunk_bridge.drain(&mut chunk_ep);
        assert!(!drain_16.overflowed);
        assert_eq!(drain_16.snapshots().len(), RC_MAX_QUEUED_SNAPSHOTS);
        apply_drain(&mut chunk_mux, &drain_16);
        assert!(chunk_mux.step(50_500).armed);

        // 5a. CRSF single-read overflow (18 `arm_low + idle` frames) + pre-drain `clean_52`:
        let mut over_18_bytes = [0u8; 26 * (RC_MAX_QUEUED_SNAPSHOTS + 2)];
        for i in 0..(RC_MAX_QUEUED_SNAPSHOTS + 2) {
            over_18_bytes[i * 26..(i + 1) * 26].copy_from_slice(rc_disarm_idle_slice);
        }
        let step_18 = chunk_ep.ingest_rx_bytes(54_000, &over_18_bytes);
        assert!(step_18.overflowed);
        assert!(step_18.saw_disconnect());
        assert_eq!(step_18.snapshots().len(), 1);
        assert_eq!(step_18.snapshots()[0].link_quality, 0);
        assert_eq!(step_18.snapshots()[0].last_frame_us, 54_000);
        // `ingest_rx_bytes` itself invalidated cached channels on `step_18.overflowed`:
        assert!(
            chunk_ep
                .ingest_rx_bytes(54_500, ls_ok_slice)
                .snapshots()
                .is_empty()
        );
        // Verify canonical `PartialEq` invariance on `RcRxStep` regardless of pre-overflow contents:
        let mut alt_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplexPc6Pc7);
        let _ = alt_ep.ingest_rx_bytes(0, ls_ok_slice);
        let mut over_18_alt_bytes = [0u8; 26 * (RC_MAX_QUEUED_SNAPSHOTS + 2)];
        for i in 0..(RC_MAX_QUEUED_SNAPSHOTS + 2) {
            over_18_alt_bytes[i * 26..(i + 1) * 26].copy_from_slice(rc_arm_raised_slice);
        }
        let step_18_alt = alt_ep.ingest_rx_bytes(54_000, &over_18_alt_bytes);
        assert_eq!(step_18, step_18_alt);

        assert!(chunk_bridge.record_step(&step_18));
        assert!(chunk_bridge.is_overflowed());
        // Even if a clean `[arm_low+idle, arm_high+idle]` arrives BEFORE `drain(&mut chunk_ep)`,
        // the tainted undrained window stays collapsed to `[disconnect @ 56_000]` AND `drain`
        // invalidates `chunk_ep`'s cached pre-drain channels:
        assert!(chunk_bridge.record_step(&chunk_ep.ingest_rx_bytes(56_000, &clean_52)));
        let over_drain = chunk_bridge.drain(&mut chunk_ep);
        assert!(!chunk_bridge.is_overflowed());
        assert_eq!(chunk_bridge.drain(&mut chunk_ep), RcPendingDrain::empty());
        assert!(over_drain.overflowed);
        assert_eq!(over_drain.snapshots().len(), 1);
        assert_eq!(over_drain.snapshots()[0].link_quality, 0);
        assert_eq!(over_drain.snapshots()[0].last_frame_us, 56_000);
        apply_drain(&mut chunk_mux, &over_drain);
        assert!(!chunk_mux.step(56_500).armed);
        assert!(!chunk_mux.seen_clean_disarm());

        // `lq == 0` and healthy `0x14` stats alone after overflow drain leave `snapshots()` empty
        // and `seen_clean_disarm == false`; first `arm_high + idle` stays disarmed; live cycle arms:
        assert!(
            chunk_ep
                .ingest_rx_bytes(56_800, ls_zero_slice)
                .snapshots()
                .is_empty()
        );
        let post_over_ls = chunk_ep.ingest_rx_bytes(57_000, ls_ok_slice);
        assert!(post_over_ls.snapshots().is_empty());
        assert!(!chunk_bridge.record_step(&post_over_ls));
        apply_drain(&mut chunk_mux, &chunk_bridge.drain(&mut chunk_ep));
        assert!(!chunk_mux.seen_clean_disarm());

        let _ = chunk_bridge.record_step(&chunk_ep.ingest_rx_bytes(58_000, rc_arm_idle_slice));
        apply_drain(&mut chunk_mux, &chunk_bridge.drain(&mut chunk_ep));
        assert!(!chunk_mux.step(58_500).armed);
        assert!(!chunk_mux.seen_clean_disarm());

        let _ = chunk_bridge.record_step(&chunk_ep.ingest_rx_bytes(60_000, rc_disarm_idle_slice));
        let _ = chunk_bridge.record_step(&chunk_ep.ingest_rx_bytes(62_000, rc_arm_idle_slice));
        apply_drain(&mut chunk_mux, &chunk_bridge.drain(&mut chunk_ep));
        assert!(chunk_mux.step(62_500).armed);

        // 5b. CRSF multi-publication overflow (`17` idle-throttle `arm_low` channel updates -> drain
        //     -> healthy `0x14` stats -> `0x16` `arm_high + idle` -> live `arm_low -> arm_high`):
        for i in 0..=RC_MAX_QUEUED_SNAPSHOTS {
            let t = 70_000 + (i as u64) * 1_000;
            assert!(multi_bridge.record_step(&multi_ep.ingest_rx_bytes(t, rc_disarm_idle_slice)));
        }
        assert!(multi_bridge.is_overflowed());
        let multi_over = multi_bridge.drain(&mut multi_ep);
        assert!(!multi_bridge.is_overflowed());
        assert_eq!(multi_bridge.drain(&mut multi_ep), RcPendingDrain::empty());
        let mut alt_bridge = RcPendingBridge::new();
        for i in 0..=RC_MAX_QUEUED_SNAPSHOTS {
            let t = 70_000 + (i as u64) * 1_000;
            assert!(alt_bridge.record_step(&alt_ep.ingest_rx_bytes(t, rc_arm_raised_slice)));
        }
        assert_eq!(multi_over, alt_bridge.drain(&mut alt_ep));
        assert!(multi_over.overflowed);
        assert_eq!(multi_over.snapshots().len(), 1);
        assert_eq!(multi_over.snapshots()[0].link_quality, 0);
        assert_eq!(multi_over.snapshots()[0].last_frame_us, 86_000);
        apply_drain(&mut multi_mux, &multi_over);
        assert!(!multi_mux.step(86_500).armed);
        assert!(!multi_mux.seen_clean_disarm());

        // Healthy `0x14` stats packet after CRSF multi-publication overflow drain MUST NOT restore
        // pre-overflow `arm_low` channels or set `seen_clean_disarm`:
        let crsf_stats_after_over = multi_ep.ingest_rx_bytes(87_000, ls_ok_slice);
        assert!(
            crsf_stats_after_over.snapshots().is_empty(),
            "post-overflow CRSF 0x14 stats must not emit cached pre-overflow arm_low channels"
        );
        assert!(!multi_bridge.record_step(&crsf_stats_after_over));
        apply_drain(&mut multi_mux, &multi_bridge.drain(&mut multi_ep));
        assert!(!multi_mux.seen_clean_disarm());
        assert!(!multi_mux.step(87_500).armed);

        // First `0x16` `arm_high + idle` after stats MUST stay disarmed (`seen_clean_disarm == false`):
        assert!(multi_bridge.record_step(&multi_ep.ingest_rx_bytes(88_000, rc_arm_idle_slice)));
        apply_drain(&mut multi_mux, &multi_bridge.drain(&mut multi_ep));
        assert!(!multi_mux.step(88_500).armed);
        assert!(!multi_mux.seen_clean_disarm());

        // Subsequent live post-drain `arm_low -> arm_high` cycle MUST arm:
        assert!(multi_bridge.record_step(&multi_ep.ingest_rx_bytes(89_000, rc_disarm_idle_slice)));
        assert!(multi_bridge.record_step(&multi_ep.ingest_rx_bytes(90_000, rc_arm_idle_slice)));
        apply_drain(&mut multi_mux, &multi_bridge.drain(&mut multi_ep));
        assert!(multi_mux.step(90_500).armed);

        // 5c. GHST multi-publication AND single-read overflow (`17` idle-throttle `arm_low` `0x10`
        //     updates -> drain -> `0x13` stats + `0x11`/`0x12`/`0x14` -> `0x10` `arm_high` -> live cycle):
        for i in 0..=RC_MAX_QUEUED_SNAPSHOTS {
            let t = 20_000 + (i as u64) * 1_000;
            assert!(ghst_br.record_step(&ghst_ep.ingest_rx_bytes(t, &g_disarm_idle)));
        }
        assert!(ghst_br.is_overflowed());
        let ghst_over = ghst_br.drain(&mut ghst_ep);
        assert!(ghst_over.overflowed);
        apply_drain(&mut ghst_mux, &ghst_over);
        assert!(!ghst_mux.step(36_500).armed);
        assert!(!ghst_mux.seen_clean_disarm());

        // `lq == 0`, healthy `0x13` stats, `0x11` (`Ch 9–12`), `0x12` (`Ch 13–16`), and `0x14`
        // (`RcPrimaryOnly`) MUST all leave `snapshots()` empty and `seen_clean_disarm == false`:
        assert!(
            ghst_ep
                .ingest_rx_bytes(36_800, &g_ls_zero)
                .snapshots()
                .is_empty()
        );
        for (idx, frame) in [&g_ls, &g_ch9_idle, &g_ch13_idle, &g_primary_only_idle]
            .iter()
            .enumerate()
        {
            let st = ghst_ep.ingest_rx_bytes(37_000 + (idx as u64) * 200, *frame);
            assert!(
                st.snapshots().is_empty(),
                "post-overflow GHST non-Ch5 frame #{idx} must not emit cached arm_low state"
            );
            assert!(!ghst_br.record_step(&st));
        }
        apply_drain(&mut ghst_mux, &ghst_br.drain(&mut ghst_ep));
        assert!(!ghst_mux.seen_clean_disarm());
        assert!(!ghst_mux.step(38_000).armed);

        // First `0x10` (`Ch 5–8`) `arm_high + idle` MUST stay disarmed (`seen_clean_disarm == false`):
        assert!(ghst_br.record_step(&ghst_ep.ingest_rx_bytes(39_000, &g_arm_idle)));
        apply_drain(&mut ghst_mux, &ghst_br.drain(&mut ghst_ep));
        assert!(!ghst_mux.step(39_500).armed);
        assert!(!ghst_mux.seen_clean_disarm());

        // Subsequent live post-drain `0x10` `arm_low -> arm_high` cycle MUST arm:
        assert!(ghst_br.record_step(&ghst_ep.ingest_rx_bytes(40_000, &g_disarm_idle)));
        assert!(ghst_br.record_step(&ghst_ep.ingest_rx_bytes(41_000, &g_arm_idle)));
        apply_drain(&mut ghst_mux, &ghst_br.drain(&mut ghst_ep));
        assert!(ghst_mux.step(41_500).armed);

        // Single-read GHST overflow (`18` `0x10` `arm_low + idle` frames in one read):
        let mut over_ghst_18 = [0u8; 14 * (RC_MAX_QUEUED_SNAPSHOTS + 2)];
        for i in 0..(RC_MAX_QUEUED_SNAPSHOTS + 2) {
            over_ghst_18[i * 14..(i + 1) * 14].copy_from_slice(&g_disarm_idle);
        }
        let g_step_18 = ghst_ep.ingest_rx_bytes(45_000, &over_ghst_18);
        assert!(g_step_18.overflowed);
        assert!(
            ghst_ep
                .ingest_rx_bytes(45_500, &g_ls)
                .snapshots()
                .is_empty()
        );
        assert!(ghst_br.record_step(&g_step_18));
        apply_drain(&mut ghst_mux, &ghst_br.drain(&mut ghst_ep));
        assert!(!ghst_mux.step(46_000).armed);
        assert!(!ghst_mux.seen_clean_disarm());
        assert!(ghst_br.record_step(&ghst_ep.ingest_rx_bytes(47_000, &g_arm_idle)));
        apply_drain(&mut ghst_mux, &ghst_br.drain(&mut ghst_ep));
        assert!(!ghst_mux.step(47_500).armed);
        assert!(ghst_br.record_step(&ghst_ep.ingest_rx_bytes(48_000, &g_disarm_idle)));
        assert!(ghst_br.record_step(&ghst_ep.ingest_rx_bytes(49_000, &g_arm_idle)));
        apply_drain(&mut ghst_mux, &ghst_br.drain(&mut ghst_ep));
        assert!(ghst_mux.step(49_500).armed);
    }

    /// Encodes a CRC-8-valid `CRSF` `0x16` (`RC_CHANNELS_PACKED`) frame of any supported wire length
    /// `total_len` in `26..=64` (`CRSF_MAX_PACKET_LEN`), filling trailing extension bytes with `0xA5`.
    fn encode_extended_crsf_rc_channels<'a>(
        channels: &[u16; 16],
        total_len: usize,
        out: &'a mut [u8; CRSF_MAX_PACKET_LEN],
    ) -> &'a [u8] {
        assert!((26..=CRSF_MAX_PACKET_LEN).contains(&total_len));
        let mut base = [0u8; CRSF_MAX_PACKET_LEN];
        let base_slice = encode_rc_channels(channels, &mut base).unwrap();
        out.fill(0xA5);
        out[0] = base_slice[0];
        out[1] = (total_len - 2) as u8;
        out[2..25].copy_from_slice(&base_slice[2..25]);
        out[total_len - 1] = crate::crsf_crc8(&out[2..total_len - 1]);
        &out[..total_len]
    }

    /// Encodes a CRC-8-valid `GHST` `0x82` `0x10` (`Ch 5–8`) frame of any supported wire length
    /// `total_len` in `14..=18` (`GHST_MAX_PACKET_LEN`), filling trailing extension bytes with `0x5A`.
    fn encode_extended_ghst_rc_channels<'a>(
        primary: &[u16; 4],
        aux: &[u16; 4],
        total_len: usize,
        out: &'a mut [u8; 18],
    ) -> &'a [u8] {
        assert!((14..=18).contains(&total_len));
        let mut base = [0u8; 18];
        let base_slice =
            encode_ghst_rc_channels(GhstAuxBank::Ch5To8, primary, aux, &mut base).unwrap();
        out.fill(0x5A);
        out[0] = base_slice[0];
        out[1] = (total_len - 2) as u8;
        out[2..13].copy_from_slice(&base_slice[2..13]);
        out[total_len - 1] = crate::crsf_crc8(&out[2..total_len - 1]);
        &out[..total_len]
    }

    /// Modeled continuous-stream wire + circular-DMA ring wakeup simulator matching
    /// `embassy-stm32 0.6.0` `RingBufferedUartRx` (`eager_reads: None`) at `420,000` baud 8N1
    /// (`10` bit times/byte, zero UART idle gaps: reader wakes ONLY when the DMA write index crosses
    /// `RING_BYTES / 2` or `RING_BYTES`). Models wire serialization + DMA half/full IRQ batching
    /// independently of on-board Cortex-M7 ISR/executor dispatch latency.
    fn measure_modeled_dma_override_latency_us<const RING_BYTES: usize>(
        bus: RcPhysicalBus,
        prime_packets: &[&[u8]],
        override_packet: &[u8],
        start_phase: usize,
    ) -> (u64, u64) {
        let half = RING_BYTES / 2;
        assert!(half > 0 && RING_BYTES.is_multiple_of(2));

        let mut ep = McuRcEndpoint::new_fixed(bus);
        let mut bridge = RcPendingBridge::new();
        let mut mux = CommandMux::new();

        for (idx, pkt) in prime_packets.iter().enumerate() {
            let st = ep.ingest_rx_bytes(48_000 + (idx as u64) * 1_000, pkt);
            let _ = bridge.record_step(&st);
        }
        apply_drain(&mut mux, &bridge.drain(&mut ep));
        mux.update_companion_command(
            50_000,
            bbwire::CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 50_000,
                source_age_us: 0,
                mode: bbwire::CompanionMode::AutonomousVelocity {
                    vx_m_s: 2.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert_eq!(
            mux.step(50_000).authority(),
            ControlAuthority::CompanionAutonomous
        );

        let mut ring = [0u8; RING_BYTES];
        let mut write_pos = start_phase % RING_BYTES;
        let mut read_pos = write_pos;
        let mut unread = 0usize;

        let override_start_us: u64 = 100_000;
        let mut stream = [0u8; 384];
        let ovr_len = override_packet.len();
        let mut cursor = 0usize;
        while cursor + ovr_len <= stream.len() {
            stream[cursor..cursor + ovr_len].copy_from_slice(override_packet);
            cursor += ovr_len;
        }

        let override_last_bit_us =
            override_start_us + ((ovr_len as u64) * 10 * 1_000_000).div_ceil(420_000);

        for (i, &byte) in stream[..cursor].iter().enumerate() {
            ring[write_pos] = byte;
            write_pos = (write_pos + 1) % RING_BYTES;
            unread += 1;
            let byte_done_us =
                override_start_us + (((i + 1) as u64) * 10 * 1_000_000).div_ceil(420_000);

            if write_pos == 0 || write_pos == half {
                let mut chunk = [0u8; 64];
                while unread > 0 {
                    let take = unread.min(chunk.len());
                    for slot in &mut chunk[..take] {
                        *slot = ring[read_pos];
                        read_pos = (read_pos + 1) % RING_BYTES;
                    }
                    unread -= take;
                    let step = ep.ingest_rx_bytes(byte_done_us, &chunk[..take]);
                    if bridge.record_step(&step) {
                        apply_drain(&mut mux, &bridge.drain(&mut ep));
                        let out = mux.step(byte_done_us);
                        if out.authority() == ControlAuthority::DirectCrsfOverride {
                            return (
                                byte_done_us - override_start_us,
                                byte_done_us.saturating_sub(override_last_bit_us),
                            );
                        }
                    }
                }
            }
        }
        panic!("override frame never woke circular DMA reader");
    }

    // spec: crsf-mux / Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
    #[test]
    fn circular_dma_32b_ring_bounds_modeled_wakeup_under_2ms_for_all_frame_lengths_and_phases() {
        assert_eq!(RC_USART6_DMA_RING_BYTES, 32);

        let mut ls_wire = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_slice = encode_link_statistics(&sample_crsf_stats(99), &mut ls_wire).unwrap();
        let mut rc_normal = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_normal_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, false, false), &mut rc_normal)
                .unwrap();
        let ovr_ch = crsf_channels(CRSF_TICKS_MIN, true, true);

        let mut rc_26_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_26 = encode_extended_crsf_rc_channels(&ovr_ch, 26, &mut rc_26_buf);
        let mut rc_64_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_64 = encode_extended_crsf_rc_channels(&ovr_ch, 64, &mut rc_64_buf);

        // 1. Prove the modeled-latency oracle catches BOTH oversized ring failure modes:
        //    - `256`-byte ring (`128`-byte stride) on standard `26`-byte CRSF at `phase = 0` (`3_048 us > 2_000 us`)
        //    - `64`-byte ring (`32`-byte stride) on maximal `64`-byte extended CRSF at `phase = 1` (`95` bytes = `2_262 us > 2_000 us`)
        let (ring256_e2e, ring256_post) = measure_modeled_dma_override_latency_us::<256>(
            RcPhysicalBus::CrsfFullDuplexPc6Pc7,
            &[ls_slice, rc_normal_slice],
            rc_26,
            0,
        );
        assert_eq!((ring256_e2e, ring256_post), (3_048, 2_428));

        let (ring64_ext_e2e, _ring64_ext_post) = measure_modeled_dma_override_latency_us::<64>(
            RcPhysicalBus::CrsfFullDuplexPc6Pc7,
            &[ls_slice, rc_normal_slice],
            rc_64,
            1,
        );
        assert_eq!(ring64_ext_e2e, 2_262);
        assert!(ring64_ext_e2e > 2_000);

        // 2. Sweep ALL supported CRSF `0x16` channel frame lengths `26..=64` across ALL `32` ring
        //    phases (`39 * 32 = 1_248` combinations): worst modeled wire+DMA latency is `79` bytes
        //    (`1_881 us < 2_000 us`, `358 us` post-stop-bit), leaving `~119 us` headroom for ISR + executor!
        let mut crsf_max_e2e_us = 0_u64;
        let mut crsf_max_post_rx_us = 0_u64;
        for frame_len in 26..=CRSF_MAX_PACKET_LEN {
            let mut ext_buf = [0u8; CRSF_MAX_PACKET_LEN];
            let ext_pkt = encode_extended_crsf_rc_channels(&ovr_ch, frame_len, &mut ext_buf);
            for phase in 0..RC_USART6_DMA_RING_BYTES {
                let (e2e_us, post_rx_us) =
                    measure_modeled_dma_override_latency_us::<RC_USART6_DMA_RING_BYTES>(
                        RcPhysicalBus::CrsfFullDuplexPc6Pc7,
                        &[ls_slice, rc_normal_slice],
                        ext_pkt,
                        phase,
                    );
                crsf_max_e2e_us = crsf_max_e2e_us.max(e2e_us);
                crsf_max_post_rx_us = crsf_max_post_rx_us.max(post_rx_us);
                assert!(
                    e2e_us < 2_000,
                    "CRSF len={frame_len} phase={phase} exceeded 2_000 us modeled budget: {e2e_us} us"
                );
            }
        }
        assert_eq!(crsf_max_e2e_us, 1_881);
        assert!(crsf_max_post_rx_us <= 358);

        // 3. Sweep ALL supported GHST `0x10` (`Ch 5–8`) channel frame lengths `14..=18` across ALL
        //    `32` ring phases (`5 * 32 = 160` combinations): worst modeled wire+DMA latency is `33`
        //    bytes (`786 us < 2_000 us`)!
        let primary_idle = [GHST_TICKS_MID, GHST_TICKS_MID, 172, GHST_TICKS_MID];
        let mut g_ls = [0u8; 14];
        encode_ghst_link_statistics(
            &primary_idle,
            &GhstLinkStatistics {
                link_quality: 99,
                rssi_neg_dbm: 40,
                rf_mode: 5,
                tx_power_dbm: 20,
            },
            &mut g_ls,
        )
        .unwrap();
        let mut g_norm = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch5To8,
            &primary_idle,
            &[176, 176, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut g_norm,
        )
        .unwrap();

        let mut ghst_max_e2e_us = 0_u64;
        for frame_len in 14..=18 {
            let mut g_ext_buf = [0u8; 18];
            let g_ext_pkt = encode_extended_ghst_rc_channels(
                &primary_idle,
                &[1808, 1808, GHST_TICKS_MID, GHST_TICKS_MID],
                frame_len,
                &mut g_ext_buf,
            );
            for phase in 0..RC_USART6_DMA_RING_BYTES {
                let (e2e_us, _post_rx_us) =
                    measure_modeled_dma_override_latency_us::<RC_USART6_DMA_RING_BYTES>(
                        RcPhysicalBus::GhstHalfDuplexPc6,
                        &[&g_ls, &g_norm],
                        g_ext_pkt,
                        phase,
                    );
                ghst_max_e2e_us = ghst_max_e2e_us.max(e2e_us);
                assert!(
                    e2e_us < 2_000,
                    "GHST len={frame_len} phase={phase} exceeded 2_000 us modeled budget: {e2e_us} us"
                );
            }
        }
        assert_eq!(ghst_max_e2e_us, 786);
    }

    // spec: crsf-mux / Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
    #[test]
    fn malformed_link_stats_rejected_before_updating_liveness_or_auto_lock() {
        // 1. `CrsfLinkTracker`: `[healthy 0x14 @ 0 us, malformed 0x14 (lq=101) @ 100_000 us, 0x16 @ 200_000 us]`
        //    MUST NOT bridge the `200_000 us > 150_000 us` gap in valid uplink!
        let mut tracker = CrsfLinkTracker::new();
        assert_eq!(
            tracker.push_packet(0, &CrsfPacket::LinkStatistics(sample_crsf_stats(95))),
            None
        );
        assert_eq!(tracker.last_uplink_us(), Some(0));
        assert_eq!(
            tracker.push_packet(100_000, &CrsfPacket::LinkStatistics(sample_crsf_stats(101))),
            None
        );
        assert_eq!(
            tracker.last_uplink_us(),
            Some(0),
            "malformed LQ>100 must not refresh last_uplink_us"
        );
        assert_eq!(
            tracker.push_packet(
                200_000,
                &CrsfPacket::RcChannels(crsf_channels(CRSF_TICKS_MIN, false, false))
            ),
            None,
            "200 ms gap since valid 0x14 @ 0 us must reset readiness"
        );
        assert_eq!(tracker.last_link_stats_us(), None);

        // 2. Wire-level `McuRcEndpoint` (CRC-valid `0x14` with `lq = 101` at `100_000 us`):
        let mut ls_valid = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_valid_slice =
            encode_link_statistics(&sample_crsf_stats(100), &mut ls_valid).unwrap();
        let mut ls_bad = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_bad_slice = encode_link_statistics(&sample_crsf_stats(101), &mut ls_bad).unwrap();
        let mut rc_wire = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, false, false), &mut rc_wire).unwrap();

        let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplexPc6Pc7);
        assert_eq!(ep.ingest_rx_bytes(0, ls_valid_slice).valid_uplink_frames, 1);
        let bad_step = ep.ingest_rx_bytes(100_000, ls_bad_slice);
        assert_eq!(bad_step.valid_uplink_frames, 0);
        assert_eq!(bad_step.decode_errors, 1);
        assert_eq!(bad_step.latest_healthy_snapshot(), None);
        let bridged_step = ep.ingest_rx_bytes(200_000, rc_slice);
        assert_eq!(
            bridged_step.latest_healthy_snapshot(),
            None,
            "CRC-valid LQ>100 frame at 100 ms must not bridge 0 ms -> 200 ms uplink gap"
        );

        // 3. Unlocked `Auto` `McuRcEndpoint` receiving CRC-valid malformed `CRSF` (`lq = 101`) or
        //    CRC-valid malformed `GHST` (`0x13` `lq = 101`) MUST NOT lock or increment `rx_uplink_frames_ok`:
        let mut auto_ep = McuRcEndpoint::new_auto();
        // Hand-craft CRC-valid 14-byte GHST `0x82` `0x13` frame with `link_quality = 101`:
        let mut bad_ghst = [
            0x82, 0x0C, 0x13, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 101, 45, 5, 20, 0x00,
        ];
        bad_ghst[13] = crate::crsf_crc8(&bad_ghst[2..13]);
        let g_bad = auto_ep.ingest_rx_bytes(10_000, &bad_ghst);
        assert!(!auto_ep.is_locked());
        assert_eq!(g_bad.valid_uplink_frames, 0);
        assert_eq!(g_bad.decode_errors, 1);
        assert_eq!(auto_ep.rx_uplink_frames_ok(), 0);
        assert_eq!(auto_ep.rx_error_count(), 1);

        // Switch `Auto` onto `CrsfFullDuplexPc6Pc7` at `260_000 us` (`250_000 us` dwell) and verify
        // CRC-valid `CRSF` `0x14` with `lq = 101` ALSO fails to lock and allows `Auto` to rotate back!
        assert_eq!(
            auto_ep.poll_bus_switch(260_000),
            Some(RcPhysicalBus::CrsfFullDuplexPc6Pc7)
        );
        let c_bad = auto_ep.ingest_rx_bytes(300_000, ls_bad_slice);
        assert!(!auto_ep.is_locked());
        assert_eq!(c_bad.valid_uplink_frames, 0);
        assert_eq!(c_bad.decode_errors, 1);
        assert_eq!(auto_ep.rx_uplink_frames_ok(), 0);
        assert_eq!(auto_ep.rx_error_count(), 2);
        assert_eq!(
            auto_ep.poll_bus_switch(510_000),
            Some(RcPhysicalBus::GhstHalfDuplexPc6)
        );

        // Also verify locked `Auto` endpoint does NOT refresh `last_valid_uplink_us` on `lq = 101`:
        assert_eq!(
            auto_ep.poll_bus_switch(760_000),
            Some(RcPhysicalBus::CrsfFullDuplexPc6Pc7)
        );
        let lock_ok = auto_ep.ingest_rx_bytes(800_000, ls_valid_slice);
        assert_eq!(lock_ok.valid_uplink_frames, 1);
        assert!(auto_ep.is_locked());
        // Feed malformed `lq = 101` every `400 ms` (`1_200_000`, `1_600_000`): must still unlock at `1_800_001`!
        let _ = auto_ep.ingest_rx_bytes(1_200_000, ls_bad_slice);
        let _ = auto_ep.ingest_rx_bytes(1_600_000, ls_bad_slice);
        assert_eq!(auto_ep.poll_bus_switch(1_800_000), None);
        assert_eq!(
            auto_ep.poll_bus_switch(1_800_001),
            Some(RcPhysicalBus::GhstHalfDuplexPc6)
        );
        assert!(!auto_ep.is_locked());
    }
}
