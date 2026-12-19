// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]`, zero-allocation MCU RC link state machine (`CRSF` + `GHST`).
//!
//! Shared between bare-metal `firmware/bbpilot` and deterministic host unit / mutation tests
//! (`crates/bbcrsf`), sharing authoritative timeout constants with `bbcore`.
//!
//! Responsibilities:
//! 1. [`CrsfLinkTracker`] brings 2-wire `CRSF` (`0x14` `LINK_STATISTICS` + `0x16` `RC_CHANNELS_PACKED`)
//!    to full pre-arm safety parity with [`GhstLinkTracker`](crate::ghst::GhstLinkTracker) on the
//!    shared explicit 3-state [`LinkState`](crate::LinkState) machine:
//!    - Rejects out-of-range `uplink_link_quality > 100` before updating uplink liveness or lock.
//!    - Ignores `0x08` / `0x02` / `0x21` downlink telemetry frames on `last_uplink_us`.
//!    - Withholds healthy `CommandMux`-ready snapshots until a healthy `0x14` (`1..=100`) has been
//!      established in the current connection window AND a post-health `0x16` (`RcChannels`) arrives
//!      within their freshness windows (`300_000 us` for `10 Hz` `0x14` link statistics and
//!      `150_000 us` for `0x16` RC channels).
//!    - Reports exact real `last_frame_us` (`0x16` time) and `last_link_stats_us` (`0x14` time)
//!      without fabricating timestamps; [`CommandMux`](bbcore::CommandMux) enforces both ages explicitly.
//!    - Emits an immediate one-shot `link_quality == 0` disconnect snapshot upon `uplink_link_quality == 0`
//!      or backward-clock rollback (`now_us < last_uplink_us`) whenever a disconnect is owed, and
//!      resets readiness across overall uplink gaps `> 150_000 us`.
//! 2. [`McuRcEndpoint`] unifies streaming `CrsfParser` + `CrsfLinkTracker` and `GhstParser` +
//!    `GhstLinkTracker`, delivers every decoded [`RcMuxSnapshot`] directly to a caller-supplied
//!    sink in wire arrival order (zero pending queue or overflow disconnect), inhibits `Auto` bus
//!    switching whenever armed or arm-staged, and resets parser windows while counting cumulative
//!    errors on hardware UART RX transport errors (`Overrun`, `Framing`, `Noise`).

use crate::ghst::{
    GHST_NUM_CHANNELS, GhstError, GhstLinkTracker, GhstMuxSnapshot, GhstPacket, GhstParser,
};
use crate::{
    CRSF_NUM_CHANNELS, CRSF_SWITCH_HIGH_TICKS, CRSF_TICKS_MAX, CRSF_TICKS_MID, CrsfError,
    CrsfPacket, CrsfParser, LinkState, LinkStatistics, ticks_to_bipolar, ticks_to_switch_active,
    ticks_to_unipolar,
};

/// Maximum inter-frame gap (`150 ms`) for `CRSF` `0x16` `RC_CHANNELS_PACKED`, aliased directly
/// from [`bbcore::CRSF_TIMEOUT_US`].
pub const CRSF_RC_TIMEOUT_US: u64 = bbcore::CRSF_TIMEOUT_US;

/// Maximum age (`300 ms` = `3x` standard `10 Hz` `0x14` cadence) for `CRSF` `LINK_STATISTICS`,
/// aliased directly from [`bbcore::CRSF_LINK_STATS_TIMEOUT_US`].
pub const CRSF_LINK_STATS_TIMEOUT_US: u64 = bbcore::CRSF_LINK_STATS_TIMEOUT_US;

/// Maximum valid `CRSF` `uplink_link_quality` percentage (`100` %).
pub const CRSF_MAX_LINK_QUALITY: u8 = 100;

/// Passive listen dwell (`250 ms`) per physical pin topology during `Auto` receiver scanning.
pub const RC_AUTO_SCAN_DWELL_US: u64 = 250_000;

/// Silence threshold (`1_000 ms`) after which an `Auto`-locked receiver unlocks and resumes scanning.
pub const RC_AUTO_UNLOCK_SILENCE_US: u64 = 1_000_000;

/// Active physical RC receiver bus wiring configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RcPhysicalBus {
    /// 1-wire half-duplex `GHST` on the primary TX pin.
    GhstHalfDuplex,
    /// 2-wire full-duplex `CRSF` on dedicated TX and RX pins.
    CrsfFullDuplex,
    /// 1-wire half-duplex `GHST` remapped onto the swapped RX pin.
    GhstHalfDuplexSwapped,
}

impl RcPhysicalBus {
    /// Alternates between the two primary wiring topologies (1-wire half-duplex `GHST` <-> 2-wire full-duplex `CRSF`).
    #[inline]
    #[must_use]
    pub const fn next_auto_candidate(self) -> Self {
        match self {
            Self::GhstHalfDuplex => Self::CrsfFullDuplex,
            Self::CrsfFullDuplex | Self::GhstHalfDuplexSwapped => Self::GhstHalfDuplex,
        }
    }

    /// Wire protocol decoded on this physical bus.
    #[inline]
    #[must_use]
    pub const fn protocol(self) -> RcWireProtocol {
        match self {
            Self::GhstHalfDuplex | Self::GhstHalfDuplexSwapped => RcWireProtocol::Ghst,
            Self::CrsfFullDuplex => RcWireProtocol::Crsf,
        }
    }
}

/// Decoded RC wire protocol (`GHST` vs `CRSF`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RcWireProtocol {
    Ghst,
    Crsf,
}

/// Validation error returned by [`RcChannelMap::new`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RcChannelMapError {
    /// A zero-based channel index was `>= CRSF_NUM_CHANNELS` (`16`).
    ChannelIndexOutOfRange { channel: u8 },
    /// Two or more mapped roles referenced the same channel index.
    DuplicateChannel { channel: u8 },
    /// A switch threshold fell outside `(CRSF_TICKS_MID + 1)..=CRSF_TICKS_MAX` (`993..=1811`).
    InvalidSwitchThreshold { threshold_ticks: u16 },
}

/// Validated zero-based channel mapping and inclusive switch thresholds projecting raw
/// [`RcMuxSnapshot`] channels onto [`bbcore::CrsfInput`].
///
/// Thresholds compare inclusively (`ticks >= threshold_ticks`) against decoded 11-bit ticks.
/// Callers should choose a threshold no higher than the receiver's decoded switch high
/// (for `GHST` `Ch 5–16`, `byte << 3` reaches `1808` within nominal range, so `1808` will not
/// engage at `1811`; `CRSF` 11-bit switches reach `1811`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RcChannelMap {
    roll: u8,
    pitch: u8,
    throttle: u8,
    yaw: u8,
    arm: u8,
    override_sw: u8,
    used_mask: u16,
    arm_threshold_ticks: u16,
    override_threshold_ticks: u16,
}

impl Default for RcChannelMap {
    fn default() -> Self {
        Self::AETR_DEFAULT
    }
}

impl RcChannelMap {
    /// Default workspace AETR + Aux1/Aux2 map (`roll = 0`, `pitch = 1`, `throttle = 2`, `yaw = 3`,
    /// `arm = 4`, `override_sw = 5`, both switch thresholds = `1500` ticks).
    pub const AETR_DEFAULT: Self = Self {
        roll: 0,
        pitch: 1,
        throttle: 2,
        yaw: 3,
        arm: 4,
        override_sw: 5,
        used_mask: 0x003F,
        arm_threshold_ticks: CRSF_SWITCH_HIGH_TICKS,
        override_threshold_ticks: CRSF_SWITCH_HIGH_TICKS,
    };

    /// Constructs a validated [`RcChannelMap`] with six pairwise-distinct channel indices in
    /// `0..16` and inclusive switch thresholds in `(CRSF_TICKS_MID + 1)..=CRSF_TICKS_MAX` (`993..=1811`).
    #[allow(clippy::too_many_arguments)]
    pub const fn new(
        roll: u8,
        pitch: u8,
        throttle: u8,
        yaw: u8,
        arm: u8,
        override_sw: u8,
        arm_threshold_ticks: u16,
        override_threshold_ticks: u16,
    ) -> Result<Self, RcChannelMapError> {
        let channels = [roll, pitch, throttle, yaw, arm, override_sw];
        let mut used_mask: u16 = 0;
        let mut i = 0;
        while i < channels.len() {
            let ch = channels[i];
            if ch as usize >= CRSF_NUM_CHANNELS {
                return Err(RcChannelMapError::ChannelIndexOutOfRange { channel: ch });
            }
            let bit = 1u16 << ch;
            if (used_mask & bit) != 0 {
                return Err(RcChannelMapError::DuplicateChannel { channel: ch });
            }
            used_mask |= bit;
            i += 1;
        }
        if arm_threshold_ticks <= CRSF_TICKS_MID || arm_threshold_ticks > CRSF_TICKS_MAX {
            return Err(RcChannelMapError::InvalidSwitchThreshold {
                threshold_ticks: arm_threshold_ticks,
            });
        }
        if override_threshold_ticks <= CRSF_TICKS_MID || override_threshold_ticks > CRSF_TICKS_MAX {
            return Err(RcChannelMapError::InvalidSwitchThreshold {
                threshold_ticks: override_threshold_ticks,
            });
        }
        Ok(Self {
            roll,
            pitch,
            throttle,
            yaw,
            arm,
            override_sw,
            used_mask,
            arm_threshold_ticks,
            override_threshold_ticks,
        })
    }

    #[inline]
    #[must_use]
    pub const fn roll(&self) -> usize {
        self.roll as usize
    }

    #[inline]
    #[must_use]
    pub const fn pitch(&self) -> usize {
        self.pitch as usize
    }

    #[inline]
    #[must_use]
    pub const fn throttle(&self) -> usize {
        self.throttle as usize
    }

    #[inline]
    #[must_use]
    pub const fn yaw(&self) -> usize {
        self.yaw as usize
    }

    #[inline]
    #[must_use]
    pub const fn arm(&self) -> usize {
        self.arm as usize
    }

    #[inline]
    #[must_use]
    pub const fn override_sw(&self) -> usize {
        self.override_sw as usize
    }

    #[inline]
    #[must_use]
    pub const fn arm_threshold_ticks(&self) -> u16 {
        self.arm_threshold_ticks
    }

    #[inline]
    #[must_use]
    pub const fn override_threshold_ticks(&self) -> u16 {
        self.override_threshold_ticks
    }

    #[inline]
    const fn uses_bank_ch9_to_12(&self) -> bool {
        (self.used_mask & 0x0F00) != 0
    }

    #[inline]
    const fn uses_bank_ch13_to_16(&self) -> bool {
        (self.used_mask & 0xF000) != 0
    }
}

/// Protocol-neutral, pre-arm-safe raw RC channel snapshot projected onto [`bbcore::CrsfInput`]
/// via [`Self::to_crsf_input`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RcMuxSnapshot {
    pub protocol: RcWireProtocol,
    /// Actual MCU receive timestamp of the packet that emitted this snapshot.
    pub last_rx_us: u64,
    /// Real MCU receive timestamp of the required RC channel frame (`0x16` CRSF / `0x10` GHST) or disconnect.
    pub last_frame_us: u64,
    /// Real MCU receive timestamp of the required link-statistics frame (`0x14` CRSF / `0x13` GHST) or disconnect.
    pub last_link_stats_us: u64,
    /// Real MCU receive timestamp of `Ch 9–12` (`Some(last_frame_us)` for healthy CRSF; `0x11` bank time for GHST; `None` if unseen, expired, or disconnected).
    pub last_ch9_to_12_us: Option<u64>,
    /// Real MCU receive timestamp of `Ch 13–16` (`Some(last_frame_us)` for healthy CRSF; `0x12` bank time for GHST; `None` if unseen, expired, or disconnected).
    pub last_ch13_to_16_us: Option<u64>,
    pub link_quality: u8,
    pub channels: [u16; CRSF_NUM_CHANNELS],
}

impl RcMuxSnapshot {
    #[inline]
    const fn disconnected_crsf_input(
        &self,
        link_stats_timeout: bbcore::RcLinkStatsTimeout,
    ) -> bbcore::CrsfInput {
        bbcore::CrsfInput {
            rx_us: self.last_rx_us,
            last_frame_us: self.last_frame_us,
            last_link_stats_us: self.last_link_stats_us,
            pre_arm_sample_us: self.last_frame_us,
            link_stats_timeout,
            link_quality: 0,
            arm_switch_active: false,
            override_switch_active: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        }
    }

    /// The one mapping from a raw RC snapshot to the [`bbcore::CrsfInput`] fed to `CommandMux`,
    /// parameterized by `map`. Derives `link_stats_timeout` from `self.protocol`, preserves the
    /// actual packet receive time in `rx_us`, fails closed (`link_quality = 0`, switches `false`,
    /// zeroed sticks) whenever `self.link_quality == 0` or any mapped `Ch 9–16` bank is
    /// unseen/expired, sets `last_frame_us` to the oldest required bank timestamp so inter-packet
    /// expiry covers every mapped channel, and sets `pre_arm_sample_us` to the oldest mapped arm
    /// or stick sample timestamp so cached pre-loss samples cannot re-establish `seen_clean_disarm`.
    #[inline]
    #[must_use]
    pub fn to_crsf_input(&self, map: &RcChannelMap) -> bbcore::CrsfInput {
        let link_stats_timeout = match self.protocol {
            RcWireProtocol::Ghst => bbcore::RcLinkStatsTimeout::Standard150Ms,
            RcWireProtocol::Crsf => bbcore::RcLinkStatsTimeout::Crsf300Ms,
        };
        if self.link_quality == 0 {
            return self.disconnected_crsf_input(link_stats_timeout);
        }

        let mut effective_frame_us = self.last_frame_us;
        let ch9_12_us = if map.uses_bank_ch9_to_12() {
            let Some(bank_us) = self.last_ch9_to_12_us else {
                return self.disconnected_crsf_input(link_stats_timeout);
            };
            effective_frame_us = effective_frame_us.min(bank_us);
            bank_us
        } else {
            self.last_frame_us
        };
        let ch13_16_us = if map.uses_bank_ch13_to_16() {
            let Some(bank_us) = self.last_ch13_to_16_us else {
                return self.disconnected_crsf_input(link_stats_timeout);
            };
            effective_frame_us = effective_frame_us.min(bank_us);
            bank_us
        } else {
            self.last_frame_us
        };

        let channel_sample_us = |ch: usize| -> u64 {
            match self.protocol {
                RcWireProtocol::Crsf => self.last_frame_us,
                RcWireProtocol::Ghst => match ch >> 2 {
                    0 => self.last_rx_us,
                    1 => self.last_frame_us,
                    2 => ch9_12_us,
                    _ => ch13_16_us,
                },
            }
        };
        let pre_arm_sample_us = channel_sample_us(map.arm())
            .min(channel_sample_us(map.roll()))
            .min(channel_sample_us(map.pitch()))
            .min(channel_sample_us(map.throttle()))
            .min(channel_sample_us(map.yaw()));

        bbcore::CrsfInput {
            rx_us: self.last_rx_us,
            last_frame_us: effective_frame_us,
            last_link_stats_us: self.last_link_stats_us,
            pre_arm_sample_us,
            link_stats_timeout,
            link_quality: self.link_quality,
            arm_switch_active: ticks_to_switch_active(
                self.channels[map.arm()],
                map.arm_threshold_ticks(),
            ),
            override_switch_active: ticks_to_switch_active(
                self.channels[map.override_sw()],
                map.override_threshold_ticks(),
            ),
            roll_norm: ticks_to_bipolar(self.channels[map.roll()]),
            pitch_norm: ticks_to_bipolar(self.channels[map.pitch()]),
            yaw_norm: ticks_to_bipolar(self.channels[map.yaw()]),
            throttle_norm: ticks_to_unipolar(self.channels[map.throttle()]),
        }
    }

    /// Synthetic `link_quality == 0` disconnect/reset snapshot stamped at `now_us` (used on disarmed
    /// bus reconfiguration). Sets raw `channels` to `[CRSF_TICKS_MID; 16]` and clears auxiliary
    /// bank timestamps; projecting through [`Self::to_crsf_input`] always produces `link_quality == 0`,
    /// inactive switches, and zeroed stick/throttle demand.
    #[inline]
    #[must_use]
    pub const fn disconnect(protocol: RcWireProtocol, now_us: u64) -> Self {
        Self {
            protocol,
            last_rx_us: now_us,
            last_frame_us: now_us,
            last_link_stats_us: now_us,
            last_ch9_to_12_us: None,
            last_ch13_to_16_us: None,
            link_quality: 0,
            channels: [CRSF_TICKS_MID; CRSF_NUM_CHANNELS],
        }
    }

    /// Converts a [`GhstMuxSnapshot`] into [`RcMuxSnapshot`], preserving the tracker's packet
    /// receive timestamp (`last_rx_us`) and optional auxiliary bank timestamps
    /// (`last_ch9_to_12_us`, `last_ch13_to_16_us`).
    #[must_use]
    pub const fn from_ghst(snap: &GhstMuxSnapshot) -> Self {
        const {
            assert!(GHST_NUM_CHANNELS == CRSF_NUM_CHANNELS);
        }
        Self {
            protocol: RcWireProtocol::Ghst,
            last_rx_us: snap.last_rx_us,
            last_frame_us: snap.last_frame_us,
            last_link_stats_us: snap.last_link_stats_us,
            last_ch9_to_12_us: snap.last_ch9_to_12_us,
            last_ch13_to_16_us: snap.last_ch13_to_16_us,
            link_quality: snap.stats.link_quality,
            channels: snap.channels,
        }
    }

    #[must_use]
    const fn from_crsf_channels(
        last_rx_us: u64,
        last_frame_us: u64,
        last_link_stats_us: u64,
        link_quality: u8,
        channels: [u16; CRSF_NUM_CHANNELS],
    ) -> Self {
        let aux_us = if link_quality > 0 {
            Some(last_frame_us)
        } else {
            None
        };
        Self {
            protocol: RcWireProtocol::Crsf,
            last_rx_us,
            last_frame_us,
            last_link_stats_us,
            last_ch9_to_12_us: aux_us,
            last_ch13_to_16_us: aux_us,
            link_quality,
            channels,
        }
    }
}

/// Stateful `CRSF` (`0x14` + `0x16`) link-readiness and pre-arm safety tracker built on the
/// shared explicit 3-state [`LinkState`] machine.
#[derive(Debug, Clone)]
pub struct CrsfLinkTracker {
    channels: [u16; CRSF_NUM_CHANNELS],
    last_uplink_us: Option<u64>,
    state: LinkState<LinkStatistics>,
    last_link_stats: Option<LinkStatistics>,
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
            state: LinkState::new(),
            last_link_stats: None,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    #[must_use]
    pub const fn is_ready(&self) -> bool {
        self.state.is_ready()
    }

    #[must_use]
    pub const fn last_uplink_us(&self) -> Option<u64> {
        self.last_uplink_us
    }

    #[must_use]
    pub const fn last_link_stats_us(&self) -> Option<u64> {
        self.state.stats_us()
    }

    #[must_use]
    pub const fn last_rc_channels_us(&self) -> Option<u64> {
        self.state.channels_us()
    }

    #[must_use]
    pub const fn link_statistics(&self) -> Option<LinkStatistics> {
        self.last_link_stats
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
                let emit_disconnect = self.state.disconnect_owed();
                self.reset();
                self.last_uplink_us = Some(now_us);
                // Rollback emits reset raw-midpoint channels (`[CRSF_TICKS_MID; 16]`: bipolar axes
                // `0.0`, switches `false`, unipolar midpoint throttle `0.5`) with `link_quality == 0`
                // so `CommandMux` treats it as immediate RC link loss and never commands motion.
                return emit_disconnect.then(|| {
                    RcMuxSnapshot::from_crsf_channels(now_us, now_us, now_us, 0, self.channels)
                });
            }
            if now_us - prev_us > CRSF_RC_TIMEOUT_US {
                let disconnect_owed = self.state.disconnect_owed();
                self.reset();
                self.state = LinkState::WaitingForLinkStats { disconnect_owed };
            }
        }

        if self
            .state
            .expire_if_stale(now_us, CRSF_LINK_STATS_TIMEOUT_US, CRSF_RC_TIMEOUT_US)
        {
            self.channels = [CRSF_TICKS_MID; CRSF_NUM_CHANNELS];
            self.last_link_stats = None;
        }

        self.last_uplink_us = Some(now_us);

        match packet {
            CrsfPacket::LinkStatistics(stats) => {
                if stats.uplink_link_quality == 0 {
                    let emit_disconnect = self.state.disconnect_owed();
                    let ch = self.channels;
                    self.channels = [CRSF_TICKS_MID; CRSF_NUM_CHANNELS];
                    self.last_link_stats = Some(*stats);
                    self.state.clear_on_disconnect_emitted();
                    return emit_disconnect
                        .then(|| RcMuxSnapshot::from_crsf_channels(now_us, now_us, now_us, 0, ch));
                }
                self.last_link_stats = Some(*stats);
                self.state.on_healthy_stats(*stats, now_us);
            }
            CrsfPacket::RcChannels(channels) => {
                if self.state.has_healthy_link() {
                    self.channels = *channels;
                    self.state.on_channels(now_us);
                }
            }
            CrsfPacket::BatterySensor(_) | CrsfPacket::Gps(_) | CrsfPacket::FlightMode(_) => {
                unreachable!()
            }
        }

        match self.state {
            LinkState::Ready {
                stats,
                stats_us,
                channels_us,
            } => Some(RcMuxSnapshot::from_crsf_channels(
                now_us,
                channels_us,
                stats_us,
                stats.uplink_link_quality,
                self.channels,
            )),
            LinkState::WaitingForLinkStats { .. }
            | LinkState::LinkHealthyAwaitingChannels { .. } => None,
        }
    }
}

/// Summary of a single UART byte chunk ingested by [`McuRcEndpoint::ingest_rx_bytes`].
///
/// Every decoded snapshot is delivered directly to the caller's sink in wire arrival order without
/// fixed-slot buffering or overflow disconnects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RcRxStep {
    /// Final [`RcMuxSnapshot`] emitted during this chunk (healthy or `link_quality == 0`), if any.
    pub last_snapshot: Option<RcMuxSnapshot>,
    /// `true` if any snapshot emitted during this chunk carried `link_quality == 0`.
    pub saw_disconnect: bool,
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
            last_snapshot: None,
            saw_disconnect: false,
            valid_uplink_frames: 0,
            decode_errors: 0,
        }
    }

    /// `true` if any snapshot in this chunk carried `link_quality == 0`.
    #[inline]
    #[must_use]
    pub const fn saw_disconnect(&self) -> bool {
        self.saw_disconnect
    }

    /// `true` if at least one snapshot (healthy or disconnect) was emitted in this chunk.
    #[inline]
    #[must_use]
    pub const fn emitted_any(&self) -> bool {
        self.last_snapshot.is_some()
    }

    /// Final [`RcMuxSnapshot`] emitted in this chunk (healthy or `link_quality == 0`), if any.
    #[inline]
    #[must_use]
    pub const fn last_snapshot(&self) -> Option<RcMuxSnapshot> {
        self.last_snapshot
    }

    /// Final snapshot emitted in this chunk if and only if its `link_quality > 0`.
    #[inline]
    #[must_use]
    pub const fn latest_healthy_snapshot(&self) -> Option<RcMuxSnapshot> {
        match self.last_snapshot {
            Some(s) if s.link_quality > 0 => Some(s),
            _ => None,
        }
    }

    #[inline]
    fn record_snapshot(&mut self, snap: RcMuxSnapshot) {
        if snap.link_quality == 0 {
            self.saw_disconnect = true;
        }
        self.last_snapshot = Some(snap);
    }
}

/// Unified zero-allocation `#![no_std]` MCU RC link endpoint (`GHST` + `CRSF` + disarmed-only `Auto` scan).
#[derive(Debug)]
pub struct McuRcEndpoint {
    auto_scan: bool,
    active_bus: RcPhysicalBus,
    locked: bool,
    window_started_us: Option<u64>,
    last_valid_uplink_us: Option<u64>,
    scan_was_inhibited: bool,
    unlock_anchor_us: Option<u64>,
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
    /// Creates an endpoint in passive `Auto` scan mode starting on 1-wire half-duplex `GHST`.
    #[must_use]
    pub const fn new_auto() -> Self {
        Self {
            auto_scan: true,
            active_bus: RcPhysicalBus::GhstHalfDuplex,
            locked: false,
            window_started_us: None,
            last_valid_uplink_us: None,
            scan_was_inhibited: false,
            unlock_anchor_us: None,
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
            scan_was_inhibited: false,
            unlock_anchor_us: None,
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
    pub const fn last_valid_uplink_us(&self) -> Option<u64> {
        self.last_valid_uplink_us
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

    /// Records a hardware UART RX transport error (`Overrun`, `Framing`, `Noise`, `Parity`),
    /// clearing partial parser sliding windows so torn pre-error and post-error bytes never splice
    /// into a 1-in-256 CRC-8 collision, and increments `rx_error_count`.
    pub fn note_hardware_rx_error(&mut self) {
        self.ghst_parser.reset();
        self.crsf_parser.reset();
        self.rx_error_count = self.rx_error_count.saturating_add(1);
    }

    /// Updates armed/arm-staging scan inhibition so a disarm transition restarts `Auto` scan and
    /// unlock silence timers from `now_us` without inventing a synthetic `last_valid_uplink_us`.
    pub fn note_scan_inhibit(&mut self, inhibited: bool, now_us: u64) {
        if !self.auto_scan {
            return;
        }
        if inhibited {
            self.scan_was_inhibited = true;
            self.window_started_us = None;
            self.unlock_anchor_us = None;
        } else if self.scan_was_inhibited {
            self.scan_was_inhibited = false;
            self.window_started_us = Some(now_us);
            self.unlock_anchor_us = Some(now_us);
        }
    }

    /// Evaluates `Auto` bus scan dwell (`250 ms`) and lock-loss silence (`> 1_000 ms`) timers at
    /// `now_us`, returning `Some(new_bus)` whenever the MCU UART driver should reconfigure onto the
    /// alternate physical bus.
    ///
    /// When `inhibited` is `true` (vehicle armed or arm-staging), unlock and bus switching are
    /// unconditionally inhibited so an active physical port stays pinned across RF fades. On the
    /// subsequent disarmed call (`inhibited == false`), scan timing restarts from `now_us` without
    /// inventing a valid uplink timestamp.
    pub fn poll_bus_switch(&mut self, now_us: u64, inhibited: bool) -> Option<RcPhysicalBus> {
        if !self.auto_scan {
            return None;
        }

        if inhibited {
            self.note_scan_inhibit(true, now_us);
            return None;
        }

        if self.scan_was_inhibited {
            self.note_scan_inhibit(false, now_us);
            return None;
        }

        if self.locked {
            let silence_start_us = match (self.last_valid_uplink_us, self.unlock_anchor_us) {
                (Some(uplink_us), Some(anchor_us)) => uplink_us.max(anchor_us),
                (Some(uplink_us), None) => uplink_us,
                (None, _) => return None,
            };
            if matches!(now_us.checked_sub(silence_start_us), Some(silence) if silence > RC_AUTO_UNLOCK_SILENCE_US)
            {
                self.locked = false;
                self.unlock_anchor_us = None;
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
        self.last_valid_uplink_us = None;
        self.ghst_parser.reset();
        self.ghst_tracker.reset();
        self.crsf_parser.reset();
        self.crsf_tracker.reset();
    }

    /// Ingests raw `420,000`-baud UART bytes received at MCU monotonic timestamp `rx_mcu_us`,
    /// delivering each decoded [`RcMuxSnapshot`] directly to `on_snapshot` in wire arrival order.
    pub fn ingest_rx_bytes(
        &mut self,
        rx_mcu_us: u64,
        bytes: &[u8],
        mut on_snapshot: impl FnMut(RcMuxSnapshot),
    ) -> RcRxStep {
        if self.window_started_us.is_none() && !self.scan_was_inhibited {
            self.window_started_us = Some(rx_mcu_us);
        }

        let mut step = RcRxStep::default();
        match self.active_bus.protocol() {
            RcWireProtocol::Ghst => {
                for &byte in bytes {
                    let mut next = self.ghst_parser.push_byte(byte);
                    while let Some(res) = next {
                        self.handle_ghst_result(rx_mcu_us, res, &mut step, &mut on_snapshot);
                        next = self.ghst_parser.poll();
                    }
                }
            }
            RcWireProtocol::Crsf => {
                for &byte in bytes {
                    let mut next = self.crsf_parser.push_byte(byte);
                    while let Some(res) = next {
                        self.handle_crsf_result(rx_mcu_us, res, &mut step, &mut on_snapshot);
                        next = self.crsf_parser.poll();
                    }
                }
            }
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
        on_snapshot: &mut impl FnMut(RcMuxSnapshot),
    ) {
        match res {
            Ok(pkt) => {
                if let GhstPacket::LinkStatistics { stats, .. } = &pkt
                    && !stats.is_valid_percentage()
                {
                    self.record_decode_error(step);
                    return;
                }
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
                    let snap = RcMuxSnapshot::from_ghst(&ghst_snap);
                    step.record_snapshot(snap);
                    on_snapshot(snap);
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
        on_snapshot: &mut impl FnMut(RcMuxSnapshot),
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
                    on_snapshot(crsf_snap);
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
    use bbcore::{CommandMux, CrsfInput, FailsafeAction, MuxCommand, RcLinkStatsTimeout};
    use bbwire::ControlAuthority;

    fn to_mux_input(snap: &RcMuxSnapshot) -> CrsfInput {
        snap.to_crsf_input(&RcChannelMap::AETR_DEFAULT)
    }

    fn new_crsf_ep() -> McuRcEndpoint {
        McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex)
    }

    fn new_ghst_ep() -> McuRcEndpoint {
        McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex)
    }

    fn ingest_to_mux(
        ep: &mut McuRcEndpoint,
        mux: &mut CommandMux,
        rx_mcu_us: u64,
        bytes: &[u8],
    ) -> RcRxStep {
        ep.ingest_rx_bytes(rx_mcu_us, bytes, |snap| {
            mux.update_crsf(snap.to_crsf_input(&RcChannelMap::AETR_DEFAULT));
        })
    }

    fn ingest_collect(
        ep: &mut McuRcEndpoint,
        rx_mcu_us: u64,
        bytes: &[u8],
    ) -> (RcRxStep, [Option<RcMuxSnapshot>; 32], usize) {
        let mut out = [None; 32];
        let mut count = 0usize;
        let step = ep.ingest_rx_bytes(rx_mcu_us, bytes, |snap| {
            assert!(count < out.len(), "test collector overflowed");
            out[count] = Some(snap);
            count += 1;
        });
        (step, out, count)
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
        assert_eq!(hot_snap.last_link_stats_us, 20_000);
        let hot_input = hot_snap.to_crsf_input(&RcChannelMap::AETR_DEFAULT);
        assert_eq!(hot_input.link_stats_timeout, RcLinkStatsTimeout::Crsf300Ms);
        mux.update_crsf(hot_input);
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
        let arm_input = to_mux_input(&arm_snap);
        mux.update_crsf(arm_input);
        let out_armed = mux.step(32_500);
        assert!(out_armed.armed);
        assert_eq!(out_armed.authority(), ControlAuthority::DirectCrsfOverride);
        assert!((arm_input.roll_norm - 1.0).abs() <= 1e-5);
        assert!((arm_input.pitch_norm - (-1.0)).abs() <= 1e-5);
        assert!((arm_input.yaw_norm - 0.0).abs() <= 1e-5);
        assert!((arm_input.throttle_norm - 0.0).abs() <= 1e-5);

        // 5. Verify exact `300_000 us` `0x14` `LINK_STATISTICS` freshness boundary even while `0x16`
        //    arrives every `100_000 us`, carrying real un-fabricated `last_frame_us` and `last_link_stats_us`:
        //    `last_link_stats_us == 20_000`, so `ls` is fresh through `320_000` and expires at `320_001`.
        let s1 = tracker
            .push_packet(120_000, &CrsfPacket::RcChannels(hot_arm_ch))
            .unwrap();
        assert_eq!(s1.last_frame_us, 120_000);
        assert_eq!(s1.last_link_stats_us, 20_000);
        mux.update_crsf(to_mux_input(&s1));
        assert!(mux.step(120_000).armed);

        let s2 = tracker
            .push_packet(220_000, &CrsfPacket::RcChannels(hot_arm_ch))
            .unwrap();
        assert_eq!(s2.last_frame_us, 220_000);
        assert_eq!(s2.last_link_stats_us, 20_000);
        mux.update_crsf(to_mux_input(&s2));
        assert!(mux.step(220_000).armed);

        let s_boundary = tracker
            .push_packet(320_000, &CrsfPacket::RcChannels(hot_arm_ch))
            .unwrap();
        assert_eq!(s_boundary.last_frame_us, 320_000);
        assert_eq!(s_boundary.last_link_stats_us, 20_000);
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
        assert_eq!(s_100.last_frame_us, 404_000);
        assert_eq!(s_100.last_link_stats_us, 400_000);
        // Refresh `0x14` at `554_000` (`150_000 us` after `404_000`) -> still ready!
        let s_rc_edge = tracker
            .push_packet(554_000, &CrsfPacket::LinkStatistics(sample_crsf_stats(95)))
            .unwrap();
        assert_eq!(s_rc_edge.last_frame_us, 404_000);
        assert_eq!(s_rc_edge.last_link_stats_us, 554_000);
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
        assert_eq!(disc.last_link_stats_us, 570_000);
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
        // while preserving `disconnect_owed` for subsequent `lq == 0` or rollback!
        assert_eq!(
            tracker.push_packet(1_100_001, &CrsfPacket::RcChannels(clean_disarm_ch)),
            None
        );
        // Backward-clock rollback (`1_099_999 < 1_100_001`) emits immediate disconnect carrying
        // reset raw-midpoint ticks (`[CRSF_TICKS_MID; 16]`) with `link_quality == 0`, which
        // projects fail-closed to zeroed sticks and inactive switches:
        let rb_disc = tracker
            .push_packet(
                1_099_999,
                &CrsfPacket::LinkStatistics(sample_crsf_stats(80)),
            )
            .expect("backward-clock rollback emits disconnect");
        assert_eq!(rb_disc.link_quality, 0);
        assert_eq!(rb_disc.last_frame_us, 1_099_999);
        assert_eq!(rb_disc.last_link_stats_us, 1_099_999);
        assert_eq!(rb_disc.last_ch9_to_12_us, None);
        assert_eq!(rb_disc.last_ch13_to_16_us, None);
        assert_eq!(rb_disc.channels, [CRSF_TICKS_MID; CRSF_NUM_CHANNELS]);
        let rb_input = to_mux_input(&rb_disc);
        assert_eq!(rb_input.link_quality, 0);
        assert!(!rb_input.arm_switch_active);
        assert!(!rb_input.override_switch_active);
        assert!((rb_input.roll_norm - 0.0).abs() <= 1e-5);
        assert!((rb_input.pitch_norm - 0.0).abs() <= 1e-5);
        assert!((rb_input.yaw_norm - 0.0).abs() <= 1e-5);
        assert!((rb_input.throttle_norm - 0.0).abs() <= 1e-5);
        mux.update_crsf(rb_input);
        let rb_out = mux.step(1_099_999);
        assert_eq!(rb_out.authority(), ControlAuthority::McuFailsafe);
        assert!(rb_out.safe_envelope().is_zero_motion());
        // Synthetic `RcMuxSnapshot::disconnect` carries zeroed normalized demand alongside raw midpoints:
        let synth_disc = RcMuxSnapshot::disconnect(RcWireProtocol::Crsf, 1_099_999);
        assert_eq!(synth_disc.link_quality, 0);
        assert_eq!(synth_disc.channels, [CRSF_TICKS_MID; CRSF_NUM_CHANNELS]);
        let synth_input = to_mux_input(&synth_disc);
        assert_eq!(synth_input.throttle_norm, 0.0);
        assert!(!synth_input.arm_switch_active && !synth_input.override_switch_active);
        // Second rollback with `disconnect_owed == false` emits `None`:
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
    fn mcu_rc_endpoint_auto_scan_lock_unlock_inhibit_uart_error_recovery_and_sub_2ms_override() {
        let mut ep = McuRcEndpoint::new_auto();
        assert!(ep.is_auto_scan());
        assert!(!ep.is_locked());
        assert_eq!(ep.active_bus(), RcPhysicalBus::GhstHalfDuplex);
        assert_eq!(ep.rx_uplink_frames_ok(), 0);
        assert_eq!(ep.rx_error_count(), 0);
        assert_eq!(ep.last_valid_uplink_us(), None);

        // Initial poll records window start at `t = 1_000` without switching:
        assert_eq!(ep.poll_bus_switch(1_000, false), None);
        // At `250_999` (`dwell = 249_999 < 250_000`), stays on `GhstHalfDuplex`:
        assert_eq!(ep.poll_bus_switch(250_999, false), None);
        // While `inhibited == true`, unlocked scan MUST NOT rotate even past `250_000 us`:
        assert_eq!(ep.poll_bus_switch(400_000, true), None);
        assert_eq!(ep.active_bus(), RcPhysicalBus::GhstHalfDuplex);
        assert_eq!(ep.last_valid_uplink_us(), None);
        // Disarming (`inhibited = false` at `400_000`) restarts the dwell window at `400_000` without
        // inventing `last_valid_uplink_us`!
        assert_eq!(ep.poll_bus_switch(400_000, false), None);
        assert_eq!(ep.last_valid_uplink_us(), None);
        assert_eq!(ep.poll_bus_switch(649_999, false), None);
        assert_eq!(
            ep.poll_bus_switch(650_000, false),
            Some(RcPhysicalBus::CrsfFullDuplex)
        );
        assert_eq!(ep.active_bus(), RcPhysicalBus::CrsfFullDuplex);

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

        let mut mux = CommandMux::new();

        // Feed torn prefix `[0xC8, 0x18, 0x16, 0xAA]` then trigger `note_hardware_rx_error()`:
        let _ = ingest_to_mux(&mut ep, &mut mux, 652_000, &[0xC8, 0x18, 0x16, 0xAA]);
        ep.note_hardware_rx_error();
        assert_eq!(ep.rx_error_count(), 1);

        // Immediately feed valid `0x14` + `0x16` (fragmented 3 bytes at a time): must decode cleanly
        // without torn prefix poisoning it, and lock `Auto` onto `CrsfFullDuplex`!
        let step_ls = ingest_to_mux(&mut ep, &mut mux, 653_000, &ls_wire[..ls_len]);
        assert_eq!(step_ls.valid_uplink_frames, 1);
        assert_eq!(step_ls.decode_errors, 0);
        assert!(ep.is_locked());
        assert_eq!(ep.rx_uplink_frames_ok(), 1);
        assert_eq!(ep.last_valid_uplink_us(), Some(653_000));

        mux.update_companion_command(
            653_500,
            bbwire::CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 653_500,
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
            mux.step(654_000).authority(),
            ControlAuthority::CompanionAutonomous
        );

        // Clean disarm frame at `654_200 us` fed 3 bytes at a time directly into `CommandMux`:
        let mut saw_disarm = false;
        for chunk in rc_disarm_wire[..rc_disarm_len].chunks(3) {
            let st = ingest_to_mux(&mut ep, &mut mux, 654_200, chunk);
            if st.latest_healthy_snapshot().is_some() {
                saw_disarm = true;
            }
        }
        assert!(saw_disarm);
        assert_eq!(
            mux.step(655_000).authority(),
            ControlAuthority::CompanionAutonomous
        );

        // Modelled timing (unmeasured on hardware): override + arm frame completes at `655_619 us`
        // (`26` bytes @ `420,000` baud = `619 us`), and next modelled `1 kHz` tick at `656_000 us`
        // (`381 us` later, total `1_000 us < 2_000 us`) preempts `CompanionAutonomous` into
        // `DirectCrsfOverride`.
        let ovr_step = ingest_to_mux(&mut ep, &mut mux, 655_619, &rc_override_wire[..rc_ovr_len]);
        let ovr_snap = ovr_step
            .latest_healthy_snapshot()
            .expect("override snapshot");
        assert_eq!(ovr_snap.protocol, RcWireProtocol::Crsf);
        assert_eq!(ovr_snap.last_frame_us, 655_619);
        assert_eq!(ovr_snap.last_link_stats_us, 653_000);
        let mux_out = mux.step(656_000);
        assert_eq!(mux_out.authority(), ControlAuthority::DirectCrsfOverride);
        assert!(mux_out.armed);

        // While armed (`inhibited == true`), even a `> 1 s` RF fade (e.g., `2_500_000 us` after
        // `655_619`) MUST NOT unlock or switch buses, AND MUST NOT mutate `last_valid_uplink_us`!
        assert_eq!(ep.poll_bus_switch(1_655_620, true), None);
        assert_eq!(ep.poll_bus_switch(3_155_619, true), None);
        assert!(ep.is_locked());
        assert_eq!(ep.active_bus(), RcPhysicalBus::CrsfFullDuplex);
        assert_eq!(ep.last_valid_uplink_us(), Some(655_619));

        // Disarming (`note_scan_inhibit(false, 3_200_000)` + `poll_bus_switch(..., false)`)
        // restarts the `1 s` unlock grace from `3_200_000` WITHOUT inventing `last_valid_uplink_us`!
        ep.note_scan_inhibit(false, 3_200_000);
        assert_eq!(ep.last_valid_uplink_us(), Some(655_619));
        assert_eq!(ep.poll_bus_switch(3_200_000, false), None);
        assert_eq!(ep.poll_bus_switch(4_200_000, false), None);
        assert!(ep.is_locked());
        assert_eq!(
            ep.poll_bus_switch(4_200_001, false),
            Some(RcPhysicalBus::GhstHalfDuplex)
        );
        assert!(!ep.is_locked());
        assert_eq!(ep.active_bus(), RcPhysicalBus::GhstHalfDuplex);
        assert_eq!(ep.last_valid_uplink_us(), None);

        // Verify `GHST` uplink + `0x89` half-duplex telemetry echo handling on `GhstHalfDuplex`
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
        let (echo_step, _, echo_count) = ingest_collect(&mut ep, 4_260_000, echo_slice);
        assert_eq!(echo_step.valid_uplink_frames, 0);
        assert_eq!(echo_count, 0);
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
        let (ghst_step, _, ghst_count) = ingest_collect(&mut ep, 4_264_000, &stream[..30]);
        assert!(ghst_step.decode_errors >= 1);
        assert_eq!(ghst_step.valid_uplink_frames, 2);
        assert_eq!(ghst_count, 1);
        assert!(ep.is_locked());
        let ghst_snap = ghst_step.latest_healthy_snapshot().expect("GHST snapshot");
        assert_eq!(ghst_snap.protocol, RcWireProtocol::Ghst);
        let ghst_input = to_mux_input(&ghst_snap);
        assert_eq!(
            ghst_input.link_stats_timeout,
            RcLinkStatsTimeout::Standard150Ms
        );
        assert_eq!(ghst_snap.link_quality, 99);
        assert_eq!(ghst_snap.last_frame_us, 4_264_000);
        assert_eq!(ghst_snap.last_link_stats_us, 4_264_000);
        assert!(!ghst_input.arm_switch_active);
        assert!(ghst_input.override_switch_active);

        // Normal locked `Auto` unlock at exact `1_000_000 us` vs `1_000_001 us` while disarmed:
        assert_eq!(ep.poll_bus_switch(5_264_000, false), None);
        assert!(ep.is_locked());
        assert_eq!(
            ep.poll_bus_switch(5_264_001, false),
            Some(RcPhysicalBus::CrsfFullDuplex)
        );
        assert!(!ep.is_locked());

        // Fixed-bus endpoint (`RcPhysicalBus::GhstHalfDuplexSwapped`) never switches on `poll_bus_switch`:
        let mut fixed = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplexSwapped);
        assert!(!fixed.is_auto_scan());
        assert!(fixed.is_locked());
        assert_eq!(fixed.active_bus(), RcPhysicalBus::GhstHalfDuplexSwapped);
        assert_eq!(fixed.poll_bus_switch(10_000_000, false), None);
        assert_eq!(
            RcPhysicalBus::GhstHalfDuplexSwapped.next_auto_candidate(),
            RcPhysicalBus::GhstHalfDuplex
        );

        // Also verify CRSF inner `poll()` drain after a long false-sync `0xC8, 0x20` (`total_len = 34`)
        // wrapping a 14-byte `LINK_STATISTICS` packet + 26-byte `RC_CHANNELS_PACKED`:
        let mut crsf_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex);
        let mut crsf_stream = [0u8; 42];
        crsf_stream[0] = 0xC8;
        crsf_stream[1] = 0x20; // 34-byte false candidate
        crsf_stream[2..2 + ls_len].copy_from_slice(&ls_wire[..ls_len]);
        crsf_stream[2 + ls_len..2 + ls_len + rc_disarm_len]
            .copy_from_slice(&rc_disarm_wire[..rc_disarm_len]);
        let (c_step, _, c_count) = ingest_collect(
            &mut crsf_ep,
            50_000,
            &crsf_stream[..2 + ls_len + rc_disarm_len],
        );
        assert!(c_step.decode_errors >= 1);
        assert_eq!(c_step.valid_uplink_frames, 2);
        assert_eq!(c_count, 1);
        assert!(c_step.latest_healthy_snapshot().is_some());

        // Downlink CRSF packet (`0x08` Battery) does NOT count as an uplink frame or lock an unlocked Auto scan:
        let mut auto_crsf = McuRcEndpoint::new_auto();
        assert_eq!(auto_crsf.poll_bus_switch(0, false), None);
        assert_eq!(
            auto_crsf.poll_bus_switch(RC_AUTO_SCAN_DWELL_US, false),
            Some(RcPhysicalBus::CrsfFullDuplex)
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
        let (bat_step, _, bat_count) = ingest_collect(&mut auto_crsf, 260_000, bat_slice);
        assert_eq!(bat_step.valid_uplink_frames, 0);
        assert_eq!(bat_count, 0);
        assert!(!auto_crsf.is_locked());
    }

    fn arm_crsf_endpoint_and_mux(ep: &mut McuRcEndpoint, mux: &mut CommandMux) {
        let mut ls_ok = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_ok_slice = encode_link_statistics(&sample_crsf_stats(99), &mut ls_ok).unwrap();
        let mut rc_disarm = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_disarm_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, false, true), &mut rc_disarm)
                .unwrap();
        let mut rc_arm = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_arm_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, true, true), &mut rc_arm).unwrap();

        let s1 = ingest_to_mux(ep, mux, 10_000, ls_ok_slice);
        assert!(!s1.emitted_any());
        let s2 = ingest_to_mux(ep, mux, 14_000, rc_disarm_slice);
        assert!(s2.emitted_any());
        assert!(!mux.step(14_500).armed);

        let s3 = ingest_to_mux(ep, mux, 18_000, rc_arm_slice);
        assert!(s3.emitted_any());
        assert!(mux.step(18_500).armed);
    }

    // spec: crsf-mux / Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn direct_sink_preserves_disconnects_arrival_order_and_gapless_bursts_without_overflow() {
        let mut ls_zero = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_zero_slice = encode_link_statistics(&sample_crsf_stats(0), &mut ls_zero).unwrap();
        let mut ls_ok = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_ok_slice = encode_link_statistics(&sample_crsf_stats(99), &mut ls_ok).unwrap();
        let mut ls_77 = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_77_slice = encode_link_statistics(&sample_crsf_stats(77), &mut ls_77).unwrap();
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
        let mut rc_ovr_low = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_ovr_low_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, true, false), &mut rc_ovr_low)
                .unwrap();
        let mut rc_ovr_high = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_ovr_high_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, true, true), &mut rc_ovr_high)
                .unwrap();

        // 1. Exact 54-byte `[zero-LQ stats (14B), healthy stats (14B), arm-high idle channels (26B)]`
        //    delivered in ONE read: MUST disarm `CommandMux` and require a clean re-arm cycle!
        let mut burst_54 = [0u8; 54];
        assert_eq!(
            ls_zero_slice.len() + ls_ok_slice.len() + rc_arm_idle_slice.len(),
            54
        );
        burst_54[..14].copy_from_slice(ls_zero_slice);
        burst_54[14..28].copy_from_slice(ls_ok_slice);
        burst_54[28..54].copy_from_slice(rc_arm_idle_slice);

        let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex);
        let mut mux = CommandMux::new();
        arm_crsf_endpoint_and_mux(&mut ep, &mut mux);

        let normal_ls = ingest_to_mux(&mut ep, &mut mux, 20_000, ls_77_slice);
        assert_eq!(
            normal_ls.latest_healthy_snapshot().unwrap().link_quality,
            77
        );
        assert!(mux.step(20_500).armed);

        let step = ingest_to_mux(&mut ep, &mut mux, 22_000, &burst_54);
        assert!(step.saw_disconnect());
        assert_eq!(step.latest_healthy_snapshot().unwrap().link_quality, 99);
        assert!(!mux.step(22_500).armed);
        assert!(!mux.seen_clean_disarm());

        // Subsequent `arm_high` frames alone keep `mux` disarmed until a fresh `arm_low -> arm_high` cycle:
        let _ = ingest_to_mux(&mut ep, &mut mux, 26_000, rc_arm_idle_slice);
        assert!(!mux.step(26_500).armed);
        let _ = ingest_to_mux(&mut ep, &mut mux, 30_000, rc_disarm_idle_slice);
        assert!(!mux.step(30_500).armed);
        let _ = ingest_to_mux(&mut ep, &mut mux, 34_000, rc_arm_idle_slice);
        assert!(mux.step(34_500).armed);

        // 2. Trailing disconnect (`[healthy arm_high, zero-LQ stats]`) and `[disarm, zero-LQ stats]`:
        let mut trailing_disc_40 = [0u8; 40];
        trailing_disc_40[..26].copy_from_slice(rc_arm_idle_slice);
        trailing_disc_40[26..40].copy_from_slice(ls_zero_slice);
        let trailing_step = ingest_to_mux(&mut ep, &mut mux, 38_000, &trailing_disc_40);
        assert!(trailing_step.saw_disconnect());
        assert_eq!(trailing_step.latest_healthy_snapshot(), None);
        assert_eq!(trailing_step.last_snapshot().unwrap().link_quality, 0);
        assert!(!mux.step(38_500).armed);
        assert!(!mux.seen_clean_disarm());

        // Re-arm and test `[disarm_idle, zero-LQ stats]` in one chunk: MUST disarm AND clear `seen_clean_disarm`:
        let _ = ingest_to_mux(&mut ep, &mut mux, 40_000, ls_ok_slice);
        let _ = ingest_to_mux(&mut ep, &mut mux, 42_000, rc_disarm_idle_slice);
        let _ = ingest_to_mux(&mut ep, &mut mux, 44_000, rc_arm_idle_slice);
        assert!(mux.step(44_500).armed);
        let mut disarm_then_disc_40 = [0u8; 40];
        disarm_then_disc_40[..26].copy_from_slice(rc_disarm_idle_slice);
        disarm_then_disc_40[26..40].copy_from_slice(ls_zero_slice);
        let dd_step = ingest_to_mux(&mut ep, &mut mux, 46_000, &disarm_then_disc_40);
        assert!(dd_step.saw_disconnect());
        assert!(!mux.step(46_500).armed);
        assert!(!mux.seen_clean_disarm());

        // 3. Arrival-order oracle equivalence across:
        //    (a) `[clean_low, arm_raised, arm_idle]` -> MUST stay disarmed (`seen_clean_disarm == false`)
        //    (b) reverse `[clean_low, arm_idle, arm_raised]` -> MUST arm!
        //    (c) while armed, `[disarm_raised, arm_idle]` -> MUST disarm (`seen_clean_disarm == false`)
        let run_crsf_oracle = |frames: &[(&[u8], u64)], step_at: u64| {
            let mut ep_per = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex);
            let mut mux_per = CommandMux::new();
            let _ = ingest_to_mux(&mut ep_per, &mut mux_per, 10_000, ls_ok_slice);
            for &(frame, t) in frames {
                let _ = ingest_to_mux(&mut ep_per, &mut mux_per, t, frame);
            }
            let out_per = mux_per.step(step_at);

            let mut ep_chunk = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex);
            let mut mux_chunk = CommandMux::new();
            let _ = ingest_to_mux(&mut ep_chunk, &mut mux_chunk, 10_000, ls_ok_slice);
            let mut combined = [0u8; 256];
            let mut len = 0usize;
            for &(frame, _) in frames {
                combined[len..len + frame.len()].copy_from_slice(frame);
                len += frame.len();
            }
            let chunk_t = frames.last().unwrap().1;
            let _ = ingest_to_mux(&mut ep_chunk, &mut mux_chunk, chunk_t, &combined[..len]);
            let out_chunk = mux_chunk.step(step_at);

            assert_eq!(
                (
                    out_chunk.armed,
                    mux_chunk.seen_clean_disarm(),
                    out_chunk.authority(),
                    mux_chunk.has_launched(),
                ),
                (
                    out_per.armed,
                    mux_per.seen_clean_disarm(),
                    out_per.authority(),
                    mux_per.has_launched(),
                ),
                "chunked direct-sink delivery must match per-frame CommandMux oracle exactly"
            );
            (
                out_per.armed,
                mux_per.seen_clean_disarm(),
                out_per.authority(),
            )
        };

        // (a) `[clean_low, arm_raised, arm_idle]`: raised-throttle arm attempt consumes `seen_clean_disarm`!
        let (a_armed, a_clean, _) = run_crsf_oracle(
            &[
                (rc_disarm_idle_slice, 14_000),
                (rc_arm_raised_slice, 18_000),
                (rc_arm_idle_slice, 22_000),
            ],
            22_500,
        );
        assert!(!a_armed);
        assert!(!a_clean);

        // (b) Reverse `[clean_low, arm_idle, arm_raised]`: arms on `arm_idle`, stays armed on `arm_raised`!
        let (b_armed, _, b_auth) = run_crsf_oracle(
            &[
                (rc_disarm_idle_slice, 14_000),
                (rc_arm_idle_slice, 18_000),
                (rc_arm_raised_slice, 22_000),
            ],
            22_500,
        );
        assert!(b_armed);
        assert_eq!(b_auth, ControlAuthority::DirectCrsfOverride);

        // (c) `[clean_low, arm_idle, disarm_raised, arm_idle]`: disarms and clears `seen_clean_disarm`!
        let (c_armed, c_clean, _) = run_crsf_oracle(
            &[
                (rc_disarm_idle_slice, 14_000),
                (rc_arm_idle_slice, 18_000),
                (rc_disarm_raised_slice, 22_000),
                (rc_arm_idle_slice, 26_000),
            ],
            26_500,
        );
        assert!(!c_armed);
        assert!(!c_clean);

        // 4. `13` alternating Ch 6 override frames over `60 ms` (`24_000` .. `84_000` stalled without
        //    intermediate `mux.step` calls vs stepped-every-frame oracle) + `24`-frame (`>= 17`)
        //    gapless CRSF bursts (both single-chunk AND split-chunk reads) asserting exact callback
        //    count (`24`) and per-frame ordered values!
        let mut burst_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex);
        let mut burst_mux = CommandMux::new();
        let mut oracle_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex);
        let mut oracle_mux = CommandMux::new();
        arm_crsf_endpoint_and_mux(&mut burst_ep, &mut burst_mux);
        arm_crsf_endpoint_and_mux(&mut oracle_ep, &mut oracle_mux);

        let comp_cmd = bbwire::CompanionCommand {
            seq: 1,
            mcu_session_nonce: 1,
            producer_mcu_us: 20_000,
            source_age_us: 0,
            mode: bbwire::CompanionMode::AutonomousVelocity {
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        };
        burst_mux.update_companion_command(20_000, comp_cmd);
        oracle_mux.update_companion_command(20_000, comp_cmd);

        let mut alt_seen = [false; 13];
        let mut alt_callbacks = 0usize;
        for i in 0..13usize {
            let t = 24_000 + (i as u64) * 5_000; // spans 60 ms (`24_000` .. `84_000`)
            let expect_ovr = i % 2 == 1;
            let frame = if expect_ovr {
                rc_ovr_high_slice
            } else {
                rc_ovr_low_slice
            };
            // Stalled pipeline: delivers all 13 reads with ZERO intermediate `mux.step` calls:
            let st_b = burst_ep.ingest_rx_bytes(t, frame, |snap| {
                let input = to_mux_input(&snap);
                alt_seen[alt_callbacks] = input.override_switch_active;
                alt_callbacks += 1;
                burst_mux.update_crsf(input);
            });
            assert!(!st_b.saw_disconnect());

            // Stepped-per-frame reference oracle: steps `oracle_mux` on EVERY frame and verifies authority:
            let st_o = ingest_to_mux(&mut oracle_ep, &mut oracle_mux, t, frame);
            assert!(!st_o.saw_disconnect());
            let step_o = oracle_mux.step(t + 500);
            assert!(step_o.armed);
            assert_eq!(
                step_o.authority(),
                if expect_ovr {
                    ControlAuthority::DirectCrsfOverride
                } else {
                    ControlAuthority::CompanionAutonomous
                }
            );
        }
        assert_eq!(alt_callbacks, 13);
        for (i, &ovr) in alt_seen.iter().enumerate() {
            assert_eq!(ovr, i % 2 == 1, "13-override callback #{i} out of order");
        }
        // Final frame (`i = 12`, even) is `override_high == false`, so authority is `CompanionAutonomous`
        // and armed state stays intact with zero spurious disconnect:
        let alt_out = burst_mux.step(84_500);
        let alt_oracle = oracle_mux.step(84_500);
        assert_eq!(
            (
                alt_out.armed,
                alt_out.authority(),
                burst_mux.seen_clean_disarm()
            ),
            (
                alt_oracle.armed,
                alt_oracle.authority(),
                oracle_mux.seen_clean_disarm()
            )
        );
        assert!(alt_out.armed);
        assert_eq!(alt_out.authority(), ControlAuthority::CompanionAutonomous);

        // Gapless `24`-frame (`>= 17`) CRSF burst with unique per-frame roll ticks (`200 + i * 60`)
        // and override toggles at indices `16` (high), `17` (low), `23` (high), tested on BOTH a
        // single contiguous chunk AND an irregular `19`-byte split read!
        let mut crsf_24 = [0u8; 26 * 24];
        for i in 0..24usize {
            let mut ch = crsf_channels(CRSF_TICKS_MIN, true, i == 16 || i == 23);
            ch[0] = 200 + (i as u16) * 60;
            let mut enc = [0u8; CRSF_MAX_PACKET_LEN];
            let wire = encode_rc_channels(&ch, &mut enc).unwrap();
            crsf_24[i * 26..(i + 1) * 26].copy_from_slice(wire);
        }
        let mut crsf_cb_rolls = [0u16; 24];
        let mut crsf_cb_ovrs = [false; 24];
        let mut crsf_cb_count = 0usize;
        let step_24 = burst_ep.ingest_rx_bytes(144_000, &crsf_24, |snap| {
            assert!(crsf_cb_count < 24);
            let input = to_mux_input(&snap);
            crsf_cb_rolls[crsf_cb_count] = snap.channels[0];
            crsf_cb_ovrs[crsf_cb_count] = input.override_switch_active;
            crsf_cb_count += 1;
            burst_mux.update_crsf(input);
        });
        assert!(!step_24.saw_disconnect());
        assert_eq!(step_24.valid_uplink_frames, 24);
        assert_eq!(crsf_cb_count, 24, "all 24 CRSF callbacks must fire");
        for i in 0..24usize {
            assert_eq!(crsf_cb_rolls[i], 200 + (i as u16) * 60);
            assert_eq!(crsf_cb_ovrs[i], i == 16 || i == 23);
        }
        let out_24 = burst_mux.step(144_500);
        assert!(out_24.armed);
        assert_eq!(out_24.authority(), ControlAuthority::DirectCrsfOverride);

        // Same `24`-frame CRSF burst delivered across irregular `19`-byte split reads:
        let mut split_crsf_ep = new_crsf_ep();
        let mut split_crsf_mux = CommandMux::new();
        arm_crsf_endpoint_and_mux(&mut split_crsf_ep, &mut split_crsf_mux);
        let mut split_crsf_rolls = [0u16; 24];
        let mut split_crsf_ovrs = [false; 24];
        let mut split_crsf_count = 0usize;
        for (idx, chunk) in crsf_24.chunks(19).enumerate() {
            let st = split_crsf_ep.ingest_rx_bytes(24_000 + (idx as u64) * 500, chunk, |snap| {
                assert!(split_crsf_count < 24);
                let input = to_mux_input(&snap);
                split_crsf_rolls[split_crsf_count] = snap.channels[0];
                split_crsf_ovrs[split_crsf_count] = input.override_switch_active;
                split_crsf_count += 1;
                split_crsf_mux.update_crsf(input);
            });
            assert!(!st.saw_disconnect());
        }
        assert_eq!(
            split_crsf_count, 24,
            "split-read CRSF must fire all 24 callbacks"
        );
        assert_eq!(split_crsf_rolls, crsf_cb_rolls);
        assert_eq!(split_crsf_ovrs, crsf_cb_ovrs);
        assert!(split_crsf_mux.step(42_000).armed);

        // 5. `Required` pre-launch `idle arm -> disconnect -> fresh low` trace with the FIRST
        //    successful arm INSIDE the burst (never armed beforehand!):
        //    Start clean-low and disarmed (`seen_clean_disarm == true`, `armed == false`), then
        //    deliver `[idle arm, lq=0, healthy stats, fresh low]` in ONE burst before `step`.
        //    Because the first arm succeeded inside the burst before `lq=0`, `Required` ground-P4
        //    MUST fire `MuxCommand::McuFailsafe(FailsafeAction::Disarm)` while preserving
        //    `seen_clean_disarm == true` from the trailing fresh low.
        let mut req_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex);
        let mut req_mux = CommandMux::new();
        let _ = ingest_to_mux(&mut req_ep, &mut req_mux, 10_000, ls_ok_slice);
        let _ = ingest_to_mux(&mut req_ep, &mut req_mux, 14_000, rc_disarm_idle_slice);
        let pre_out = req_mux.step(14_500);
        assert!(!pre_out.armed);
        assert!(req_mux.seen_clean_disarm());
        assert_eq!(pre_out.authority(), ControlAuthority::DirectCrsfOverride);
        let pre_fs = req_mux.transitions().to_mcu_failsafe;

        let mut pre_launch_trace = [0u8; 26 + 14 + 14 + 26];
        pre_launch_trace[0..26].copy_from_slice(rc_arm_idle_slice);
        pre_launch_trace[26..40].copy_from_slice(ls_zero_slice);
        pre_launch_trace[40..54].copy_from_slice(ls_ok_slice);
        pre_launch_trace[54..80].copy_from_slice(rc_disarm_idle_slice);
        let pl_step = ingest_to_mux(&mut req_ep, &mut req_mux, 22_000, &pre_launch_trace);
        assert!(pl_step.saw_disconnect());
        let pl_out = req_mux.step(22_500);
        assert!(!pl_out.armed);
        assert!(!req_mux.has_launched());
        assert!(req_mux.seen_clean_disarm());
        assert_eq!(
            pl_out.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm),
            "first arm inside burst followed by Required disconnect + fresh low must emit ground McuFailsafe(Disarm)"
        );
        assert_eq!(req_mux.transitions().to_mcu_failsafe, pre_fs + 1);

        // Negative control: omitting the first `idle arm` from the burst leaves the mux disarmed
        // throughout, so the trailing fresh low returns `DirectCrsfOverride` rather than `McuFailsafe(Disarm)`!
        let mut no_arm_ep = new_crsf_ep();
        let mut no_arm_mux = CommandMux::new();
        let _ = ingest_to_mux(&mut no_arm_ep, &mut no_arm_mux, 10_000, ls_ok_slice);
        let _ = ingest_to_mux(
            &mut no_arm_ep,
            &mut no_arm_mux,
            14_000,
            rc_disarm_idle_slice,
        );
        assert!(!no_arm_mux.step(14_500).armed);
        let _ = ingest_to_mux(
            &mut no_arm_ep,
            &mut no_arm_mux,
            22_000,
            &pre_launch_trace[26..],
        );
        let no_arm_out = no_arm_mux.step(22_500);
        assert!(!no_arm_out.armed);
        assert!(no_arm_mux.seen_clean_disarm());
        assert_eq!(no_arm_out.authority(), ControlAuthority::DirectCrsfOverride);

        // 5b. Manual RC `500 ms` (`LAUNCH_DWELL_US = 500_000 us`) launch-dwell interruption across
        //     fresh stats + channel clocks, contrasted against an uninterrupted control that launches,
        //     plus single-chunk shared-timestamp equivalence:
        let mut rc_ctrl_ep = new_crsf_ep();
        let mut rc_ctrl_mux = CommandMux::new();
        let mut rc_intr_ep = new_crsf_ep();
        let mut rc_intr_mux = CommandMux::new();
        let mut rc_single_ep = new_crsf_ep();
        let mut rc_single_mux = CommandMux::new();
        let mut rc_single_oracle_ep = new_crsf_ep();
        let mut rc_single_oracle_mux = CommandMux::new();
        for (ep_i, mux_i) in [
            (&mut rc_ctrl_ep, &mut rc_ctrl_mux),
            (&mut rc_intr_ep, &mut rc_intr_mux),
            (&mut rc_single_ep, &mut rc_single_mux),
            (&mut rc_single_oracle_ep, &mut rc_single_oracle_mux),
        ] {
            arm_crsf_endpoint_and_mux(ep_i, mux_i);
            for k in 0..=11u64 {
                let t = 20_000 + k * 40_000; // 20_000 ..= 460_000 (`440 ms < 500 ms`)
                if k % 3 == 0 {
                    let _ = ingest_to_mux(ep_i, mux_i, t, ls_ok_slice);
                }
                let _ = ingest_to_mux(ep_i, mux_i, t, rc_arm_raised_slice);
                let out = mux_i.step(t + 500);
                assert!(out.armed);
                assert!(!mux_i.has_launched());
            }
            let _ = ingest_to_mux(ep_i, mux_i, 480_000, ls_ok_slice);
            let _ = ingest_to_mux(ep_i, mux_i, 480_000, rc_arm_raised_slice);
            assert!(!mux_i.step(480_500).has_launched);
        }
        // Uninterrupted control crosses `500_000 us` (`530_000 - 20_000 = 510_000 >= 500_000`) -> LAUNCHED!
        let _ = ingest_to_mux(
            &mut rc_ctrl_ep,
            &mut rc_ctrl_mux,
            500_000,
            rc_arm_raised_slice,
        );
        let _ = ingest_to_mux(
            &mut rc_ctrl_ep,
            &mut rc_ctrl_mux,
            510_000,
            rc_arm_raised_slice,
        );
        assert!(
            rc_ctrl_mux.step(530_000).has_launched,
            "uninterrupted 510 ms raised-throttle control must launch"
        );
        // Interrupted across reads in one unstepped window (`500_000` idle -> `510_000` raised) -> NOT launched!
        let _ = ingest_to_mux(
            &mut rc_intr_ep,
            &mut rc_intr_mux,
            500_000,
            rc_arm_idle_slice,
        );
        let _ = ingest_to_mux(
            &mut rc_intr_ep,
            &mut rc_intr_mux,
            510_000,
            rc_arm_raised_slice,
        );
        let intr_out = rc_intr_mux.step(530_000);
        assert!(intr_out.armed);
        assert!(
            !intr_out.has_launched,
            "idle-throttle dip inside unstepped window must reset 500 ms launch dwell"
        );
        // Single-chunk `[idle, raised]` delivered at one shared timestamp (`510_000`) matches
        // per-frame ordered delivery at that same shared timestamp (`510_000`)!
        let mut dip_52 = [0u8; 52];
        dip_52[..26].copy_from_slice(rc_arm_idle_slice);
        dip_52[26..52].copy_from_slice(rc_arm_raised_slice);
        let _ = ingest_to_mux(&mut rc_single_ep, &mut rc_single_mux, 510_000, &dip_52);
        let _ = ingest_to_mux(
            &mut rc_single_oracle_ep,
            &mut rc_single_oracle_mux,
            510_000,
            rc_arm_idle_slice,
        );
        let _ = ingest_to_mux(
            &mut rc_single_oracle_ep,
            &mut rc_single_oracle_mux,
            510_000,
            rc_arm_raised_slice,
        );
        let single_out = rc_single_mux.step(530_000);
        let single_oracle_out = rc_single_oracle_mux.step(530_000);
        assert_eq!(
            (
                single_out.armed,
                single_out.has_launched,
                single_out.authority(),
            ),
            (
                single_oracle_out.armed,
                single_oracle_out.has_launched,
                single_oracle_out.authority(),
            ),
            "single-read delivery must match per-frame ordered delivery at its shared timestamp"
        );

        // 5c. Design trace: `485 ms` companion launch dwell followed by `[off, on, off, off]` at
        //     `+5/+10/+15/+20 ms` across reads, then `Required` RC loss (`lq == 0`) -> ground
        //     `McuFailsafe(Disarm)` (whereas uninterrupted companion launches -> `LevelDescent`)!
        let mut comp_ctrl_ep = new_crsf_ep();
        let mut comp_ctrl_mux = CommandMux::new();
        let mut comp_intr_ep = new_crsf_ep();
        let mut comp_intr_mux = CommandMux::new();
        let make_climb_cmd = |seq: u32, t_us: u64| bbwire::CompanionCommand {
            seq,
            mcu_session_nonce: 1,
            producer_mcu_us: t_us,
            source_age_us: 0,
            mode: bbwire::CompanionMode::AutonomousVelocity {
                vx_m_s: 0.0,
                vy_m_s: 0.0,
                vz_m_s: -1.5, // upward climb > quad launch threshold
                yaw_rate_rad_s: 0.0,
            },
        };
        let mut rc_disarm_ovr_low = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_disarm_ovr_low_slice = encode_rc_channels(
            &crsf_channels(CRSF_TICKS_MIN, false, false),
            &mut rc_disarm_ovr_low,
        )
        .unwrap();
        for (ep_i, mux_i) in [
            (&mut comp_ctrl_ep, &mut comp_ctrl_mux),
            (&mut comp_intr_ep, &mut comp_intr_mux),
        ] {
            mux_i.update_companion_command(10_000, make_climb_cmd(1, 10_000));
            let _ = ingest_to_mux(ep_i, mux_i, 10_000, ls_ok_slice);
            let _ = ingest_to_mux(ep_i, mux_i, 14_000, rc_disarm_ovr_low_slice);
            let _ = mux_i.step(14_500);
            let _ = ingest_to_mux(ep_i, mux_i, 18_000, rc_ovr_low_slice);
            mux_i.update_companion_command(18_000, make_climb_cmd(2, 18_000));
            let out0 = mux_i.step(18_000);
            assert!(out0.armed);
            assert_eq!(out0.authority(), ControlAuthority::CompanionAutonomous);
            // Advance 485 ms (`18_000` .. `503_000`):
            let mut seq = 3u32;
            for step_t in (68_000u64..=468_000).step_by(50_000) {
                mux_i.update_companion_command(step_t, make_climb_cmd(seq, step_t));
                seq += 1;
                let _ = ingest_to_mux(ep_i, mux_i, step_t, ls_ok_slice);
                let _ = ingest_to_mux(ep_i, mux_i, step_t, rc_ovr_low_slice);
                let o = mux_i.step(step_t);
                assert!(o.armed && !o.has_launched);
            }
            mux_i.update_companion_command(503_000, make_climb_cmd(seq, 503_000));
            let _ = ingest_to_mux(ep_i, mux_i, 503_000, ls_ok_slice);
            let _ = ingest_to_mux(ep_i, mux_i, 503_000, rc_ovr_low_slice);
            let at_485 = mux_i.step(503_000);
            assert!(at_485.armed && !at_485.has_launched);
        }
        // Feed `+5/+10/+15/+20 ms` CRSF reads (`[off, on, off, off]` on interrupted vs `[off, off, off, off]`
        // on control) in chronological order before stepping at `523_000` (`505 ms`):
        for &(dt_ms, intr_ovr_on) in &[(5u64, false), (10, true), (15, false), (20, false)] {
            let t = 503_000 + dt_ms * 1_000;
            if dt_ms == 15 {
                comp_ctrl_mux.update_companion_command(t, make_climb_cmd(20, t));
                comp_intr_mux.update_companion_command(t, make_climb_cmd(20, t));
            }
            let _ = ingest_to_mux(&mut comp_ctrl_ep, &mut comp_ctrl_mux, t, rc_ovr_low_slice);
            let intr_frame = if intr_ovr_on {
                rc_ovr_high_slice // idle throttle + Ch 6 override ON interrupts companion launch dwell
            } else {
                rc_ovr_low_slice
            };
            let _ = ingest_to_mux(&mut comp_intr_ep, &mut comp_intr_mux, t, intr_frame);
        }
        let ctrl_505 = comp_ctrl_mux.step(523_000);
        let intr_505 = comp_intr_mux.step(523_000);
        assert!(ctrl_505.armed && ctrl_505.has_launched);
        assert!(intr_505.armed && !intr_505.has_launched);

        // Next `Required` RC loss (`lq == 0` at `525_000`): interrupted mux executes ground Disarm,
        // while launched control stays armed in post-launch `LevelDescent`!
        let _ = ingest_to_mux(
            &mut comp_ctrl_ep,
            &mut comp_ctrl_mux,
            525_000,
            ls_zero_slice,
        );
        let _ = ingest_to_mux(
            &mut comp_intr_ep,
            &mut comp_intr_mux,
            525_000,
            ls_zero_slice,
        );
        let ctrl_loss = comp_ctrl_mux.step(525_500);
        let intr_loss = comp_intr_mux.step(525_500);
        assert!(ctrl_loss.armed);
        assert_eq!(
            ctrl_loss.command,
            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
        );
        assert!(!intr_loss.armed);
        assert_eq!(
            intr_loss.command,
            MuxCommand::McuFailsafe(FailsafeAction::Disarm)
        );

        // 6. GHST parity: 42-byte `[0x13 lq=0, 0x13 lq=99, 0x10 arm_high]`, 28-byte `[arm_raised, arm_idle]`,
        //    and gapless `24`-frame (`>= 17`) GHST bursts (both single-chunk AND split-chunk reads)
        //    asserting exact callback count (`24`) and per-frame ordered values!
        let mut ghst_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex);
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

        let _ = ingest_to_mux(&mut ghst_ep, &mut ghst_mux, 10_000, &g_ls);
        let _ = ingest_to_mux(&mut ghst_ep, &mut ghst_mux, 12_000, &g_disarm_idle);
        assert!(ghst_mux.seen_clean_disarm());

        let mut g_28 = [0u8; 28];
        g_28[..14].copy_from_slice(&g_arm_raised);
        g_28[14..28].copy_from_slice(&g_arm_idle);
        let _ = ingest_to_mux(&mut ghst_ep, &mut ghst_mux, 14_000, &g_28);
        assert!(!ghst_mux.step(14_500).armed);
        assert!(!ghst_mux.seen_clean_disarm());

        // Arm cleanly, then feed 42-byte `[0x13 lq=0, 0x13 lq=99, 0x10 arm_high]` in ONE read:
        let _ = ingest_to_mux(&mut ghst_ep, &mut ghst_mux, 18_000, &g_disarm_idle);
        let _ = ingest_to_mux(&mut ghst_ep, &mut ghst_mux, 20_000, &g_arm_idle);
        assert!(ghst_mux.step(20_500).armed);

        let mut g_burst_42 = [0u8; 42];
        g_burst_42[..14].copy_from_slice(&g_ls_zero);
        g_burst_42[14..28].copy_from_slice(&g_ls);
        g_burst_42[28..42].copy_from_slice(&g_arm_idle);
        let g_step = ingest_to_mux(&mut ghst_ep, &mut ghst_mux, 24_000, &g_burst_42);
        assert!(g_step.saw_disconnect());
        assert!(g_step.latest_healthy_snapshot().is_some());
        assert!(!ghst_mux.step(24_500).armed);

        // Re-arm and deliver a `24`-frame (`>= 17`) gapless GHST burst with distinct per-frame roll
        // ticks (`200 + i * 60`) and override toggles at `16`, `17`, `23` across BOTH single-chunk
        // AND irregular `11`-byte split reads!
        let _ = ingest_to_mux(&mut ghst_ep, &mut ghst_mux, 28_000, &g_disarm_idle);
        let _ = ingest_to_mux(&mut ghst_ep, &mut ghst_mux, 30_000, &g_arm_idle);
        assert!(ghst_mux.step(30_500).armed);

        let mut ghst_24 = [0u8; 14 * 24];
        for i in 0..24usize {
            let roll = 200 + (i as u16) * 60;
            let ovr = if i == 16 || i == 23 { 1808 } else { 176 };
            let mut frame = [0u8; 14];
            encode_ghst_rc_channels(
                GhstAuxBank::Ch5To8,
                &[roll, GHST_TICKS_MID, 172, GHST_TICKS_MID],
                &[1808, ovr, GHST_TICKS_MID, GHST_TICKS_MID],
                &mut frame,
            )
            .unwrap();
            ghst_24[i * 14..(i + 1) * 14].copy_from_slice(&frame);
        }
        let mut ghst_cb_rolls = [0u16; 24];
        let mut ghst_cb_ovrs = [false; 24];
        let mut ghst_cb_count = 0usize;
        let g_step_24 = ghst_ep.ingest_rx_bytes(80_000, &ghst_24, |snap| {
            assert!(ghst_cb_count < 24);
            let input = to_mux_input(&snap);
            ghst_cb_rolls[ghst_cb_count] = snap.channels[0];
            ghst_cb_ovrs[ghst_cb_count] = input.override_switch_active;
            ghst_cb_count += 1;
            ghst_mux.update_crsf(input);
        });
        assert!(!g_step_24.saw_disconnect());
        assert_eq!(g_step_24.valid_uplink_frames, 24);
        assert_eq!(ghst_cb_count, 24, "all 24 GHST callbacks must fire");
        for i in 0..24usize {
            assert_eq!(ghst_cb_rolls[i], 200 + (i as u16) * 60);
            assert_eq!(ghst_cb_ovrs[i], i == 16 || i == 23);
        }
        let g_out_24 = ghst_mux.step(80_500);
        assert!(g_out_24.armed);
        assert_eq!(g_out_24.authority(), ControlAuthority::DirectCrsfOverride);

        // Irregular `11`-byte split-read GHST `24`-frame burst:
        let mut split_ghst_ep = new_ghst_ep();
        let mut split_ghst_mux = CommandMux::new();
        let _ = ingest_to_mux(&mut split_ghst_ep, &mut split_ghst_mux, 10_000, &g_ls);
        let _ = ingest_to_mux(
            &mut split_ghst_ep,
            &mut split_ghst_mux,
            12_000,
            &g_disarm_idle,
        );
        let _ = ingest_to_mux(&mut split_ghst_ep, &mut split_ghst_mux, 14_000, &g_arm_idle);
        assert!(split_ghst_mux.step(14_500).armed);
        let mut split_ghst_rolls = [0u16; 24];
        let mut split_ghst_ovrs = [false; 24];
        let mut split_ghst_count = 0usize;
        for (idx, chunk) in ghst_24.chunks(11).enumerate() {
            let st = split_ghst_ep.ingest_rx_bytes(16_000 + (idx as u64) * 500, chunk, |snap| {
                assert!(split_ghst_count < 24);
                let input = to_mux_input(&snap);
                split_ghst_rolls[split_ghst_count] = snap.channels[0];
                split_ghst_ovrs[split_ghst_count] = input.override_switch_active;
                split_ghst_count += 1;
                split_ghst_mux.update_crsf(input);
            });
            assert!(!st.saw_disconnect());
        }
        assert_eq!(
            split_ghst_count, 24,
            "split-read GHST must fire all 24 callbacks"
        );
        assert_eq!(split_ghst_rolls, ghst_cb_rolls);
        assert_eq!(split_ghst_ovrs, ghst_cb_ovrs);
        assert!(split_ghst_mux.step(34_000).armed);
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

    /// Primes an armed `McuRcEndpoint` + `CommandMux` into `CompanionAutonomous` (arm HIGH, override OFF).
    fn prime_companion_autonomous_endpoint(
        bus: RcPhysicalBus,
        disarm_packets: &[&[u8]],
        arm_idle_packet: &[u8],
    ) -> (McuRcEndpoint, CommandMux) {
        let mut ep = McuRcEndpoint::new_fixed(bus);
        let mut mux = CommandMux::new();
        for (idx, pkt) in disarm_packets.iter().enumerate() {
            let _ = ingest_to_mux(&mut ep, &mut mux, 48_000 + (idx as u64) * 1_000, pkt);
        }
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
        let _ = ingest_to_mux(&mut ep, &mut mux, 50_000, arm_idle_packet);
        let out = mux.step(50_000);
        assert!(out.armed, "primed endpoint must be armed before override");
        assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
        (ep, mux)
    }

    // spec: crsf-mux / Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
    #[test]
    fn half_ring_chunk_split_and_idle_delimited_override_frames_preempt_on_final_chunk() {
        const TEST_RX_RING_BYTES: usize = 32;
        const HALF_RING: usize = TEST_RX_RING_BYTES / 2;

        let mut ls_wire = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_slice = encode_link_statistics(&sample_crsf_stats(99), &mut ls_wire).unwrap();
        let mut rc_normal = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_normal_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, false, false), &mut rc_normal)
                .unwrap();
        let mut rc_arm_idle = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_arm_idle_slice = encode_rc_channels(
            &crsf_channels(CRSF_TICKS_MIN, true, false),
            &mut rc_arm_idle,
        )
        .unwrap();
        let ovr_ch = crsf_channels(CRSF_TICKS_MIN, true, true);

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
        let mut g_arm_idle = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch5To8,
            &primary_idle,
            &[1808, 176, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut g_arm_idle,
        )
        .unwrap();

        let assert_delivery_on_final_chunk =
            |bus: RcPhysicalBus, disarm_prime: &[&[u8]], arm_idle: &[u8], ovr_pkt: &[u8]| {
                // 1. Idle-delimited whole-frame delivery (hardware IDLE interrupt on intermittent frame):
                let (mut idle_ep, mut idle_mux) =
                    prime_companion_autonomous_endpoint(bus, disarm_prime, arm_idle);
                let step = ingest_to_mux(&mut idle_ep, &mut idle_mux, 100_000, ovr_pkt);
                assert!(step.emitted_any());
                let idle_out = idle_mux.step(100_000);
                assert!(idle_out.armed);
                assert_eq!(idle_out.authority(), ControlAuthority::DirectCrsfOverride);

                // 2. Continuous 16-byte half-ring chunk-split delivery across all 32 ring phases:
                //    non-sync 0x55 bytes pad the initial ring phase before `ovr_pkt`, and chunks
                //    drain strictly at half-ring boundaries (`phase % 16 == 0`); override must stay
                //    inactive until the exact chunk containing the final byte of `ovr_pkt`.
                for start_phase in 0..TEST_RX_RING_BYTES {
                    let (mut ep, mut mux) =
                        prime_companion_autonomous_endpoint(bus, disarm_prime, arm_idle);
                    let mut buf = [0x55u8; TEST_RX_RING_BYTES + CRSF_MAX_PACKET_LEN + HALF_RING];
                    let frame_end = start_phase + ovr_pkt.len();
                    buf[start_phase..frame_end].copy_from_slice(ovr_pkt);
                    // Pad through the next half-ring boundary after `frame_end`:
                    let total_end = frame_end.div_ceil(HALF_RING) * HALF_RING;

                    let mut pos = start_phase;
                    let mut t_us = 100_000_u64;
                    let mut preempted_at = None;
                    while pos < total_end {
                        let next_boundary = ((pos / HALF_RING) + 1) * HALF_RING;
                        let chunk = &buf[pos..next_boundary];
                        let chunk_contains_final_byte =
                            pos < frame_end && frame_end <= next_boundary;
                        let st = ingest_to_mux(&mut ep, &mut mux, t_us, chunk);
                        let out = mux.step(t_us);
                        assert!(out.armed);
                        if chunk_contains_final_byte {
                            assert!(st.emitted_any());
                            assert_eq!(
                                out.authority(),
                                ControlAuthority::DirectCrsfOverride,
                                "override must engage on the half-ring chunk delivering final byte (len={}, phase={start_phase})",
                                ovr_pkt.len()
                            );
                            preempted_at = Some(next_boundary);
                            break;
                        }
                        assert_eq!(
                            out.authority(),
                            ControlAuthority::CompanionAutonomous,
                            "override engaged before final byte (len={}, phase={start_phase})",
                            ovr_pkt.len()
                        );
                        pos = next_boundary;
                        t_us += 400;
                    }
                    assert_eq!(preempted_at, Some(total_end));
                }
            };

        // Sweep every supported CRSF frame length (26..=64 B) and GHST frame length (14..=18 B):
        for frame_len in 26..=CRSF_MAX_PACKET_LEN {
            let mut ext_buf = [0u8; CRSF_MAX_PACKET_LEN];
            let ext_pkt = encode_extended_crsf_rc_channels(&ovr_ch, frame_len, &mut ext_buf);
            assert_delivery_on_final_chunk(
                RcPhysicalBus::CrsfFullDuplex,
                &[ls_slice, rc_normal_slice],
                rc_arm_idle_slice,
                ext_pkt,
            );
        }
        for frame_len in 14..=18 {
            let mut g_ext_buf = [0u8; 18];
            let g_ext_pkt = encode_extended_ghst_rc_channels(
                &primary_idle,
                &[1808, 1808, GHST_TICKS_MID, GHST_TICKS_MID],
                frame_len,
                &mut g_ext_buf,
            );
            assert_delivery_on_final_chunk(
                RcPhysicalBus::GhstHalfDuplex,
                &[&g_ls, &g_norm],
                &g_arm_idle,
                g_ext_pkt,
            );
        }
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

        let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex);
        assert_eq!(
            ingest_collect(&mut ep, 0, ls_valid_slice)
                .0
                .valid_uplink_frames,
            1
        );
        let (bad_step, _, _) = ingest_collect(&mut ep, 100_000, ls_bad_slice);
        assert_eq!(bad_step.valid_uplink_frames, 0);
        assert_eq!(bad_step.decode_errors, 1);
        assert_eq!(bad_step.latest_healthy_snapshot(), None);
        let (bridged_step, _, _) = ingest_collect(&mut ep, 200_000, rc_slice);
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
        let (g_bad, _, _) = ingest_collect(&mut auto_ep, 10_000, &bad_ghst);
        assert!(!auto_ep.is_locked());
        assert_eq!(g_bad.valid_uplink_frames, 0);
        assert_eq!(g_bad.decode_errors, 1);
        assert_eq!(auto_ep.rx_uplink_frames_ok(), 0);
        assert_eq!(auto_ep.rx_error_count(), 1);

        // Switch `Auto` onto `CrsfFullDuplex` at `260_000 us` (`250_000 us` dwell) and verify
        // CRC-valid `CRSF` `0x14` with `lq = 101` ALSO fails to lock and allows `Auto` to rotate back!
        assert_eq!(
            auto_ep.poll_bus_switch(260_000, false),
            Some(RcPhysicalBus::CrsfFullDuplex)
        );
        let (c_bad, _, _) = ingest_collect(&mut auto_ep, 300_000, ls_bad_slice);
        assert!(!auto_ep.is_locked());
        assert_eq!(c_bad.valid_uplink_frames, 0);
        assert_eq!(c_bad.decode_errors, 1);
        assert_eq!(auto_ep.rx_uplink_frames_ok(), 0);
        assert_eq!(auto_ep.rx_error_count(), 2);
        assert_eq!(
            auto_ep.poll_bus_switch(510_000, false),
            Some(RcPhysicalBus::GhstHalfDuplex)
        );

        // Also verify locked `Auto` endpoint does NOT refresh `last_valid_uplink_us` on `lq = 101`:
        assert_eq!(
            auto_ep.poll_bus_switch(760_000, false),
            Some(RcPhysicalBus::CrsfFullDuplex)
        );
        let (lock_ok, _, _) = ingest_collect(&mut auto_ep, 800_000, ls_valid_slice);
        assert_eq!(lock_ok.valid_uplink_frames, 1);
        assert!(auto_ep.is_locked());
        // Feed malformed `lq = 101` every `400 ms` (`1_200_000`, `1_600_000`): must still unlock at `1_800_001`!
        let _ = ingest_collect(&mut auto_ep, 1_200_000, ls_bad_slice);
        let _ = ingest_collect(&mut auto_ep, 1_600_000, ls_bad_slice);
        assert_eq!(auto_ep.poll_bus_switch(1_800_000, false), None);
        assert_eq!(
            auto_ep.poll_bus_switch(1_800_001, false),
            Some(RcPhysicalBus::GhstHalfDuplex)
        );
        assert!(!auto_ep.is_locked());
    }

    // spec: crsf-mux / Configurable board-neutral RC channel mapping and wiring topology API
    #[test]
    fn rc_channel_map_validation_rejects_out_of_range_duplicates_and_unsafe_thresholds() {
        let def = RcChannelMap::default();
        assert_eq!(def, RcChannelMap::AETR_DEFAULT);
        assert_eq!(def.roll(), 0);
        assert_eq!(def.pitch(), 1);
        assert_eq!(def.throttle(), 2);
        assert_eq!(def.yaw(), 3);
        assert_eq!(def.arm(), 4);
        assert_eq!(def.override_sw(), 5);
        assert_eq!(def.arm_threshold_ticks(), 1500);
        assert_eq!(def.override_threshold_ticks(), 1500);

        // Upper boundary index 15 and threshold boundaries 993 / 1811 are valid:
        let edge_map = RcChannelMap::new(15, 14, 13, 12, 11, 10, 993, 1811).unwrap();
        assert_eq!(edge_map.roll(), 15);
        assert_eq!(edge_map.pitch(), 14);
        assert_eq!(edge_map.throttle(), 13);
        assert_eq!(edge_map.yaw(), 12);
        assert_eq!(edge_map.arm(), 11);
        assert_eq!(edge_map.override_sw(), 10);
        assert_eq!(edge_map.arm_threshold_ticks(), 993);
        assert_eq!(edge_map.override_threshold_ticks(), 1811);

        // Out-of-range channel index (>= 16) rejected in every role slot:
        assert_eq!(
            RcChannelMap::new(16, 1, 2, 3, 4, 5, 1500, 1500),
            Err(RcChannelMapError::ChannelIndexOutOfRange { channel: 16 })
        );
        assert_eq!(
            RcChannelMap::new(0, 16, 2, 3, 4, 5, 1500, 1500),
            Err(RcChannelMapError::ChannelIndexOutOfRange { channel: 16 })
        );
        assert_eq!(
            RcChannelMap::new(0, 1, 16, 3, 4, 5, 1500, 1500),
            Err(RcChannelMapError::ChannelIndexOutOfRange { channel: 16 })
        );
        assert_eq!(
            RcChannelMap::new(0, 1, 2, 16, 4, 5, 1500, 1500),
            Err(RcChannelMapError::ChannelIndexOutOfRange { channel: 16 })
        );
        assert_eq!(
            RcChannelMap::new(0, 1, 2, 3, 16, 5, 1500, 1500),
            Err(RcChannelMapError::ChannelIndexOutOfRange { channel: 16 })
        );
        assert_eq!(
            RcChannelMap::new(0, 1, 2, 3, 4, 16, 1500, 1500),
            Err(RcChannelMapError::ChannelIndexOutOfRange { channel: 16 })
        );

        // Duplicate channel indices rejected across distinct role pairs:
        assert_eq!(
            RcChannelMap::new(0, 0, 2, 3, 4, 5, 1500, 1500),
            Err(RcChannelMapError::DuplicateChannel { channel: 0 })
        );
        assert_eq!(
            RcChannelMap::new(0, 1, 2, 3, 2, 5, 1500, 1500),
            Err(RcChannelMapError::DuplicateChannel { channel: 2 })
        );
        assert_eq!(
            RcChannelMap::new(0, 1, 2, 3, 4, 4, 1500, 1500),
            Err(RcChannelMapError::DuplicateChannel { channel: 4 })
        );

        // Thresholds <= 992 (midpoint/reset) or > 1811 rejected on both arm and override:
        for bad_thresh in [0_u16, 172, 992, 1812, u16::MAX] {
            assert_eq!(
                RcChannelMap::new(0, 1, 2, 3, 4, 5, bad_thresh, 1500),
                Err(RcChannelMapError::InvalidSwitchThreshold {
                    threshold_ticks: bad_thresh,
                })
            );
            assert_eq!(
                RcChannelMap::new(0, 1, 2, 3, 4, 5, 1500, bad_thresh),
                Err(RcChannelMapError::InvalidSwitchThreshold {
                    threshold_ticks: bad_thresh,
                })
            );
        }

        // Wiring-topology bus enum has zero pin names and exact protocol/auto mappings:
        assert_eq!(
            RcPhysicalBus::GhstHalfDuplex.protocol(),
            RcWireProtocol::Ghst
        );
        assert_eq!(
            RcPhysicalBus::CrsfFullDuplex.protocol(),
            RcWireProtocol::Crsf
        );
        assert_eq!(
            RcPhysicalBus::GhstHalfDuplexSwapped.protocol(),
            RcWireProtocol::Ghst
        );
        assert_eq!(
            RcPhysicalBus::GhstHalfDuplex.next_auto_candidate(),
            RcPhysicalBus::CrsfFullDuplex
        );
        assert_eq!(
            RcPhysicalBus::CrsfFullDuplex.next_auto_candidate(),
            RcPhysicalBus::GhstHalfDuplex
        );
        assert_eq!(
            RcPhysicalBus::GhstHalfDuplexSwapped.next_auto_candidate(),
            RcPhysicalBus::GhstHalfDuplex
        );
    }

    // spec: crsf-mux / Configurable board-neutral RC channel mapping and wiring topology API
    #[test]
    fn non_aetr_channel_map_and_inclusive_thresholds_on_crsf_and_ghst() {
        // TAER stick order (throttle=0, roll=1, pitch=2, yaw=3), moved arm=Ch7 (6), override=Ch8 (7),
        // custom thresholds: arm >= 1200, override >= 1808 (inclusive).
        let taer_map = RcChannelMap::new(1, 2, 0, 3, 6, 7, 1200, 1808).unwrap();

        let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex);
        let mut mux = CommandMux::new();
        let mut ls_wire = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_slice = encode_link_statistics(&sample_crsf_stats(99), &mut ls_wire).unwrap();

        let mut taer_disarm = [CRSF_TICKS_MID; CRSF_NUM_CHANNELS];
        taer_disarm[0] = CRSF_TICKS_MIN; // Ch1 = throttle idle (0.0)
        taer_disarm[1] = CRSF_TICKS_MAX; // Ch2 = roll +1.0
        taer_disarm[2] = CRSF_TICKS_MIN; // Ch3 = pitch -1.0
        taer_disarm[3] = 1401; // Ch4 = yaw ~ +0.49939
        taer_disarm[4] = CRSF_TICKS_MAX; // Ch5 (old AETR arm) held HIGH: must be ignored!
        taer_disarm[5] = CRSF_TICKS_MAX; // Ch6 (old AETR ovr) held HIGH: must be ignored!
        taer_disarm[6] = 1199; // Ch7 = TAER arm (just below 1200 -> inactive)
        taer_disarm[7] = 1807; // Ch8 = TAER override (just below 1808 -> inactive)

        let mut rc_wire = [0u8; CRSF_MAX_PACKET_LEN];
        let disarm_slice = encode_rc_channels(&taer_disarm, &mut rc_wire).unwrap();
        let _ = ep.ingest_rx_bytes(10_000, ls_slice, |snap| {
            mux.update_crsf(snap.to_crsf_input(&taer_map));
        });
        let mut projected_disarm = None;
        let _ = ep.ingest_rx_bytes(14_000, disarm_slice, |snap| {
            let input = snap.to_crsf_input(&taer_map);
            projected_disarm = Some(input);
            mux.update_crsf(input);
        });
        let d_in = projected_disarm.expect("projected TAER disarm");
        assert!((d_in.throttle_norm - 0.0).abs() <= 1e-5);
        assert!((d_in.roll_norm - 1.0).abs() <= 1e-5);
        assert!((d_in.pitch_norm - (-1.0)).abs() <= 1e-5);
        assert!((d_in.yaw_norm - (409.0 / 819.0)).abs() <= 1e-5);
        assert!(!d_in.arm_switch_active);
        assert!(!d_in.override_switch_active);
        assert!(!mux.step(14_500).armed);
        assert!(mux.seen_clean_disarm());

        // Raise Ch7 to exact 1200 (arm active) and Ch8 to exact 1808 (override active) -> arms in P1!
        let mut taer_arm = taer_disarm;
        taer_arm[6] = 1200;
        taer_arm[7] = 1808;
        let arm_slice = encode_rc_channels(&taer_arm, &mut rc_wire).unwrap();
        let mut projected_arm = None;
        let _ = ep.ingest_rx_bytes(18_000, arm_slice, |snap| {
            let input = snap.to_crsf_input(&taer_map);
            projected_arm = Some(input);
            mux.update_crsf(input);
        });
        let a_in = projected_arm.expect("projected TAER arm");
        assert!(a_in.arm_switch_active);
        assert!(a_in.override_switch_active);
        let armed_out = mux.step(18_500);
        assert!(armed_out.armed);
        assert_eq!(armed_out.authority(), ControlAuthority::DirectCrsfOverride);

        // Inclusive upper-boundary comparison:
        // - GHST auxiliary high of 1808 (226 << 3) against 1808 (active) and 1811 (inactive)
        // - CRSF switch high of 1811 against 1811 (active) and 1810 against 1811 (inactive)
        let map_1808 = RcChannelMap::new(1, 2, 0, 3, 6, 7, 1808, 1808).unwrap();
        let map_1811 = RcChannelMap::new(1, 2, 0, 3, 6, 7, 1811, 1811).unwrap();

        let mut ghst_tracker = GhstLinkTracker::new();
        let ghst_primary_taer = [
            CRSF_TICKS_MIN,
            CRSF_TICKS_MAX,
            CRSF_TICKS_MIN,
            CRSF_TICKS_MID,
        ];
        assert_eq!(
            ghst_tracker.push_packet(
                20_000,
                &GhstPacket::LinkStatistics {
                    primary: ghst_primary_taer,
                    stats: GhstLinkStatistics {
                        link_quality: 99,
                        rssi_neg_dbm: 40,
                        rf_mode: 5,
                        tx_power_dbm: 20,
                    },
                },
            ),
            None
        );
        // Decode from wire bytes so `byte << 3` (`226 << 3 = 1808`) is exercised end-to-end:
        let mut g_wire = [0u8; 14];
        let g_slice = encode_ghst_rc_channels(
            GhstAuxBank::Ch5To8,
            &ghst_primary_taer,
            &[176, 176, 1808, 1808],
            &mut g_wire,
        )
        .unwrap();
        let decoded_ghst = crate::ghst::decode_ghst_packet(g_slice).unwrap();
        let ghst_snap = ghst_tracker.push_packet(24_000, &decoded_ghst).unwrap();
        assert_eq!(ghst_snap.channels[6], 1808);
        assert_eq!(ghst_snap.channels[7], 1808);
        let common_ghst = RcMuxSnapshot::from_ghst(&ghst_snap);

        let ghst_at_1808 = common_ghst.to_crsf_input(&map_1808);
        assert!((ghst_at_1808.throttle_norm - 0.0).abs() <= 1e-5);
        assert!((ghst_at_1808.roll_norm - 1.0).abs() <= 1e-5);
        assert!((ghst_at_1808.pitch_norm - (-1.0)).abs() <= 1e-5);
        assert!((ghst_at_1808.yaw_norm - 0.0).abs() <= 1e-5);
        assert!(ghst_at_1808.arm_switch_active);
        assert!(ghst_at_1808.override_switch_active);

        let ghst_at_1811 = common_ghst.to_crsf_input(&map_1811);
        assert!(!ghst_at_1811.arm_switch_active);
        assert!(!ghst_at_1811.override_switch_active);

        // CRSF 1811 vs 1811 -> active; 1810 vs 1811 -> inactive; and CRSF upper channels (Ch 9–16)
        // stay populated whenever `link_quality > 0`:
        let mut crsf_1811 = taer_disarm;
        crsf_1811[6] = 1811;
        crsf_1811[7] = 1810;
        crsf_1811[8] = 1811;
        crsf_1811[12] = 1811;
        let crsf_snap = RcMuxSnapshot::from_crsf_channels(30_000, 30_000, 30_000, 99, crsf_1811);
        let crsf_at_1811 = crsf_snap.to_crsf_input(&map_1811);
        assert!(crsf_at_1811.arm_switch_active);
        assert!(!crsf_at_1811.override_switch_active);
        let crsf_upper_map = RcChannelMap::new(1, 2, 0, 3, 8, 12, 1811, 1811).unwrap();
        let crsf_upper = crsf_snap.to_crsf_input(&crsf_upper_map);
        assert_eq!(crsf_upper.link_quality, 99);
        assert_eq!(crsf_upper.last_frame_us, 30_000);
        assert!(crsf_upper.arm_switch_active);
        assert!(crsf_upper.override_switch_active);
    }

    // spec: crsf-mux / Configurable board-neutral RC channel mapping and wiring topology API
    #[test]
    fn ghst_upper_aux_bank_mapped_channels_fail_closed_and_preserve_oldest_timestamp() {
        // Map arm -> Ch9 (index 8, bank 0x11) and override -> Ch13 (index 12, bank 0x12).
        let upper_map = RcChannelMap::new(0, 1, 2, 3, 8, 12, 1500, 1500).unwrap();
        let ch9_only_map = RcChannelMap::new(0, 1, 2, 3, 8, 5, 1500, 1500).unwrap();
        let ch13_only_map = RcChannelMap::new(0, 1, 2, 3, 4, 12, 1500, 1500).unwrap();

        let primary_idle = [
            GHST_TICKS_MID,
            GHST_TICKS_MID,
            CRSF_TICKS_MIN,
            GHST_TICKS_MID,
        ];
        let stats_ok = GhstLinkStatistics {
            link_quality: 98,
            rssi_neg_dbm: 42,
            rf_mode: 5,
            tx_power_dbm: 20,
        };
        let pkt_ls = GhstPacket::LinkStatistics {
            primary: primary_idle,
            stats: stats_ok,
        };
        let pkt_ch5_8 = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch5To8,
            primary: primary_idle,
            aux: [176, 176, GHST_TICKS_MID, GHST_TICKS_MID],
        };
        let pkt_ch9_arm_high = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch9To12,
            primary: primary_idle,
            aux: [1808, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID],
        };
        let pkt_ch9_arm_low = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch9To12,
            primary: primary_idle,
            aux: [200, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID],
        };
        let pkt_ch13_ovr_high = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch13To16,
            primary: primary_idle,
            aux: [1808, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID],
        };
        let pkt_ch13_ovr_low = GhstPacket::RcChannels {
            bank: GhstAuxBank::Ch13To16,
            primary: primary_idle,
            aux: [200, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID],
        };

        let mut tracker = GhstLinkTracker::new();
        let mut req_quad = CommandMux::with_rc_policy(
            bbwire::VehicleDomain::Quadcopter,
            bbcore::RcPolicy::Required,
        );
        let mut opt_rover =
            CommandMux::with_rc_policy(bbwire::VehicleDomain::Rover, bbcore::RcPolicy::Optional);

        // 1. Boot hot-switch protection: 0x13 + 0x10 arrive BEFORE 0x11 and 0x12.
        //    Without 0x11/0x12, projecting with `upper_map` MUST fail closed (`lq = 0`) so
        //    neither mux mistakes unseen midpoint 992 for a live arm-low!
        assert_eq!(tracker.push_packet(10_000, &pkt_ls), None);
        let snap_no_upper =
            RcMuxSnapshot::from_ghst(&tracker.push_packet(14_000, &pkt_ch5_8).unwrap());
        let in_no_upper = snap_no_upper.to_crsf_input(&upper_map);
        assert_eq!(in_no_upper.link_quality, 0);
        assert!(!in_no_upper.arm_switch_active);
        assert!(!in_no_upper.override_switch_active);
        assert_eq!(snap_no_upper.to_crsf_input(&ch9_only_map).link_quality, 0);
        assert_eq!(snap_no_upper.to_crsf_input(&ch13_only_map).link_quality, 0);
        req_quad.update_crsf(in_no_upper);
        opt_rover.update_crsf(in_no_upper);
        assert!(!req_quad.step(14_000).armed && !req_quad.seen_clean_disarm());
        assert!(!opt_rover.step(14_000).armed && !opt_rover.seen_clean_disarm());

        // 0x11 arrives (Ch9 = 1808 hot arm), 0x12 still missing -> `upper_map` and `ch13_only_map`
        // STILL fail closed (`lq = 0`), while `ch9_only_map` becomes healthy with `last_frame_us = 14_000`:
        let snap_only_ch9 =
            RcMuxSnapshot::from_ghst(&tracker.push_packet(18_000, &pkt_ch9_arm_high).unwrap());
        assert_eq!(snap_only_ch9.to_crsf_input(&upper_map).link_quality, 0);
        assert_eq!(snap_only_ch9.to_crsf_input(&ch13_only_map).link_quality, 0);
        let ch9_in = snap_only_ch9.to_crsf_input(&ch9_only_map);
        assert_eq!(ch9_in.link_quality, 98);
        assert!(ch9_in.arm_switch_active);
        assert_eq!(ch9_in.last_frame_us, 14_000);
        req_quad.update_crsf(snap_only_ch9.to_crsf_input(&upper_map));
        assert!(!req_quad.step(18_000).armed && !req_quad.seen_clean_disarm());

        // 0x12 arrives at 22_000 (Ch13 = 1808): now all required banks are present with
        // `last_frame_us = min(14_000, 18_000, 22_000) = 14_000`, and hot-switch boot stays disarmed!
        let snap_hot =
            RcMuxSnapshot::from_ghst(&tracker.push_packet(22_000, &pkt_ch13_ovr_high).unwrap());
        let hot_in = snap_hot.to_crsf_input(&upper_map);
        assert_eq!(hot_in.link_quality, 98);
        assert!(hot_in.arm_switch_active);
        assert!(hot_in.override_switch_active);
        assert_eq!(hot_in.last_frame_us, 14_000);
        req_quad.update_crsf(hot_in);
        opt_rover.update_crsf(hot_in);
        assert!(!req_quad.step(22_000).armed && !req_quad.seen_clean_disarm());
        assert!(!opt_rover.step(22_000).armed && !opt_rover.seen_clean_disarm());

        // 2. Clean Ch9 low -> high arms both vehicles, then launch via companion command (> 500 ms):
        let snap_low =
            RcMuxSnapshot::from_ghst(&tracker.push_packet(26_000, &pkt_ch9_arm_low).unwrap());
        req_quad.update_crsf(snap_low.to_crsf_input(&upper_map));
        opt_rover.update_crsf(snap_low.to_crsf_input(&upper_map));
        let snap_ovr_off =
            RcMuxSnapshot::from_ghst(&tracker.push_packet(28_000, &pkt_ch13_ovr_low).unwrap());
        req_quad.update_crsf(snap_ovr_off.to_crsf_input(&upper_map));
        opt_rover.update_crsf(snap_ovr_off.to_crsf_input(&upper_map));
        let mut comp_seq = 1_u32;
        let send_mode = |mux: &mut CommandMux, t: u64, seq: u32, mode: bbwire::CompanionMode| {
            mux.update_companion_command(
                t,
                bbwire::CompanionCommand {
                    seq,
                    mcu_session_nonce: 1,
                    producer_mcu_us: t,
                    source_age_us: 0,
                    mode,
                },
            );
        };
        send_mode(
            &mut req_quad,
            30_000,
            comp_seq,
            bbwire::CompanionMode::HoldPosition,
        );
        send_mode(
            &mut opt_rover,
            30_000,
            comp_seq,
            bbwire::CompanionMode::HoldPosition,
        );
        let _ = tracker.push_packet(30_000, &pkt_ls).unwrap();
        let _ = tracker.push_packet(30_000, &pkt_ch5_8).unwrap();
        let snap_arm =
            RcMuxSnapshot::from_ghst(&tracker.push_packet(30_000, &pkt_ch9_arm_high).unwrap());
        req_quad.update_crsf(snap_arm.to_crsf_input(&upper_map));
        opt_rover.update_crsf(snap_arm.to_crsf_input(&upper_map));
        assert!(req_quad.step(30_000).armed);
        assert!(opt_rover.step(30_000).armed);

        // Keep all banks and companion fresh across 600 ms so both latch `has_launched == true`:
        let launch_vel = bbwire::CompanionMode::AutonomousVelocity {
            vx_m_s: 1.5,
            vy_m_s: 0.0,
            vz_m_s: -0.5,
            yaw_rate_rad_s: 0.0,
        };
        let mut t = 100_000_u64;
        while t <= 600_000 {
            comp_seq += 1;
            send_mode(&mut req_quad, t, comp_seq, launch_vel);
            send_mode(&mut opt_rover, t, comp_seq, launch_vel);
            for pkt in [&pkt_ls, &pkt_ch5_8, &pkt_ch9_arm_high, &pkt_ch13_ovr_low] {
                let s = RcMuxSnapshot::from_ghst(&tracker.push_packet(t, pkt).unwrap());
                req_quad.update_crsf(s.to_crsf_input(&upper_map));
                opt_rover.update_crsf(s.to_crsf_input(&upper_map));
            }
            let _ = req_quad.step(t);
            let _ = opt_rover.step(t);
            t += 100_000;
        }
        assert!(req_quad.has_launched() && opt_rover.has_launched());

        // 3. Armed 0x11 dropout (> 150_000 us past 600_000 while 0x10, 0x12, 0x13 keep arriving):
        //    At 750_001, `last_ch9_to_12_us` expires to `None` and `channels[8..12]` reset to 992.
        //    `to_crsf_input(&upper_map)` MUST emit `link_quality = 0` (RC loss) rather than a
        //    healthy `arm_switch_active = false`, so neither launched vehicle hard-disarms!
        for ts in [700_000_u64, 750_001_u64] {
            comp_seq += 1;
            send_mode(&mut req_quad, ts, comp_seq, launch_vel);
            send_mode(&mut opt_rover, ts, comp_seq, launch_vel);
            for pkt in [&pkt_ls, &pkt_ch5_8, &pkt_ch13_ovr_low] {
                let s = RcMuxSnapshot::from_ghst(&tracker.push_packet(ts, pkt).unwrap());
                let inp = s.to_crsf_input(&upper_map);
                if ts == 750_001 {
                    assert_eq!(inp.link_quality, 0);
                    assert!(!inp.arm_switch_active);
                }
                req_quad.update_crsf(inp);
                opt_rover.update_crsf(inp);
            }
        }
        let quad_drop = req_quad.step(750_001);
        assert!(
            quad_drop.armed,
            "launched Required quad must enter P4 failsafe on 0x11 dropout, never hard-disarm"
        );
        assert_eq!(
            quad_drop.command,
            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
        );
        let rover_drop = opt_rover.step(750_001);
        assert!(
            rover_drop.armed,
            "launched Optional rover must stay armed under companion on 0x11 dropout"
        );
        assert_eq!(
            rover_drop.authority(),
            ControlAuthority::CompanionAutonomous
        );

        // 4. Oldest required bank timestamp between packets:
        //    `0x11` arrives at 800_000 (oldest), `0x12` at 820_000, `0x13` at 840_000, `0x10` at 860_000.
        //    If all packets stop at 860_000, `upper_map` carries `last_frame_us = 800_000`, so
        //    CommandMux holds P1 through 950_000 and expires at exact 950_001 (NOT 1_010_001),
        //    while `AETR_DEFAULT` (Ch1-6 only) carries `last_frame_us = 860_000`!
        let _ = tracker.push_packet(800_000, &pkt_ch9_arm_high).unwrap();
        let _ = tracker.push_packet(820_000, &pkt_ch13_ovr_high).unwrap();
        let _ = tracker.push_packet(840_000, &pkt_ls).unwrap();
        let skew_snap =
            RcMuxSnapshot::from_ghst(&tracker.push_packet(860_000, &pkt_ch5_8).unwrap());
        let skew_upper = skew_snap.to_crsf_input(&upper_map);
        assert_eq!(skew_upper.link_quality, 98);
        assert_eq!(skew_upper.last_frame_us, 800_000);
        assert_eq!(skew_upper.last_link_stats_us, 840_000);
        assert_eq!(
            skew_snap
                .to_crsf_input(&RcChannelMap::AETR_DEFAULT)
                .last_frame_us,
            860_000
        );
        req_quad.update_crsf(skew_upper);
        assert_eq!(
            req_quad.step(950_000).authority(),
            ControlAuthority::DirectCrsfOverride
        );
        assert_eq!(
            req_quad.step(950_001).authority(),
            ControlAuthority::McuFailsafe
        );

        // Symmetric check when `0x12` (`Ch 13–16`) is the oldest bank (`820_000` < `860_000` < `870_000`):
        let _ = tracker.push_packet(870_000, &pkt_ch9_arm_high).unwrap();
        let skew_ch13_snap =
            RcMuxSnapshot::from_ghst(&tracker.push_packet(880_000, &pkt_ch5_8).unwrap());
        assert_eq!(
            skew_ch13_snap.to_crsf_input(&upper_map).last_frame_us,
            820_000
        );
        assert_eq!(
            skew_ch13_snap.to_crsf_input(&ch13_only_map).last_frame_us,
            820_000
        );
        assert_eq!(
            skew_ch13_snap.to_crsf_input(&ch9_only_map).last_frame_us,
            870_000
        );
    }

    // spec: crsf-mux / Configurable board-neutral RC channel mapping and wiring topology API
    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn custom_ghst_map_returning_arm_high_after_bank_loss_blocks_hot_arm_and_preserves_post_launch_and_aetr()
     {
        let primary = [
            GHST_TICKS_MID,
            GHST_TICKS_MID,
            CRSF_TICKS_MIN,
            GHST_TICKS_MID,
        ];
        let stats = GhstLinkStatistics {
            link_quality: 99,
            rssi_neg_dbm: 40,
            rf_mode: 5,
            tx_power_dbm: 20,
        };
        let encode_ls = || {
            let mut b = [0u8; 14];
            encode_ghst_link_statistics(&primary, &stats, &mut b).unwrap();
            b
        };
        let encode_bank = |bank: GhstAuxBank, aux: [u16; 4]| {
            let mut b = [0u8; 14];
            encode_ghst_rc_channels(bank, &primary, &aux, &mut b).unwrap();
            b
        };

        let ls_pkt = encode_ls();
        let ch5_8_ovr_high = encode_bank(
            GhstAuxBank::Ch5To8,
            [176, 1808, GHST_TICKS_MID, GHST_TICKS_MID],
        );

        let run_case = |bank: GhstAuxBank,
                        arm_ch: u8,
                        return_us: u64,
                        step_through_us: Option<u64>|
         -> (bool, bool) {
            let map = RcChannelMap::new(0, 1, 2, 3, arm_ch, 5, 1500, 1500).unwrap();
            let arm_low = encode_bank(bank, [176, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID]);
            let arm_high =
                encode_bank(bank, [1808, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID]);

            let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex);
            let mut mux = CommandMux::new();
            let feed = |ep: &mut McuRcEndpoint, mux: &mut CommandMux, t: u64, pkt: &[u8]| {
                let _ = ep.ingest_rx_bytes(t, pkt, |snap| {
                    mux.update_crsf(snap.to_crsf_input(&map));
                });
            };

            feed(&mut ep, &mut mux, 1_000, &ls_pkt);
            feed(&mut ep, &mut mux, 5_000, &ch5_8_ovr_high);
            feed(&mut ep, &mut mux, 10_000, &arm_low);
            assert!(mux.seen_clean_disarm());
            if let Some(end_step) = step_through_us {
                for t in (11_000..=100_000).step_by(1_000) {
                    let _ = mux.step(t);
                }
                feed(&mut ep, &mut mux, 100_000, &ls_pkt);
                for t in (101_000..=110_000).step_by(1_000) {
                    let _ = mux.step(t);
                }
                feed(&mut ep, &mut mux, 110_000, &ch5_8_ovr_high);
                for t in (111_000..=end_step).step_by(1_000) {
                    let _ = mux.step(t);
                }
            } else {
                feed(&mut ep, &mut mux, 100_000, &ls_pkt);
                feed(&mut ep, &mut mux, 110_000, &ch5_8_ovr_high);
            }

            feed(&mut ep, &mut mux, return_us, &arm_high);
            let at_return = mux.step(return_us);
            let after_step = mux.step(return_us.max(161_000));
            (at_return.armed && after_step.armed, mux.seen_clean_disarm())
        };

        for (bank, arm_ch) in [(GhstAuxBank::Ch9To12, 8_u8), (GhstAuxBank::Ch13To16, 12_u8)] {
            // Inclusive 150,000 us gap (10_000 -> 160_000) allows arming:
            let (armed_inclusive, _) = run_case(bank, arm_ch, 160_000, Some(160_000));
            assert!(
                armed_inclusive,
                "inclusive 150_000 us gap on {bank:?} must arm"
            );

            // First-expired 150,001 us gap (10_000 -> 160_001) after stepping only through 160_000
            // MUST block hot-arming and clear `seen_clean_disarm`:
            let (armed_expired, clean_after_expired) =
                run_case(bank, arm_ch, 160_001, Some(160_000));
            assert!(
                !armed_expired && !clean_after_expired,
                "150_001 us gap on {bank:?} must block arming and require a new clean cycle"
            );

            // Unstepped burst (no intermediate step() calls) at 160_001 MUST also block arming:
            let (armed_unstepped, clean_unstepped) = run_case(bank, arm_ch, 160_001, None);
            assert!(
                !armed_unstepped && !clean_unstepped,
                "unstepped 150_001 us gap on {bank:?} must block arming"
            );

            // Post-step expiry (step at 161_000 observes expiry before return at 161_001) blocks:
            let (armed_post_step, clean_post_step) = run_case(bank, arm_ch, 161_001, Some(161_000));
            assert!(!armed_post_step && !clean_post_step);

            // Post-launch #31 recovery: an already-launched quad experiencing the same 150,001 us
            // gap on `bank` stays armed and immediately regains DirectCrsfOverride on return:
            let map = RcChannelMap::new(0, 1, 2, 3, arm_ch, 5, 1500, 1500).unwrap();
            let arm_low = encode_bank(bank, [176, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID]);
            let arm_high =
                encode_bank(bank, [1808, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID]);
            let primary_climb = [GHST_TICKS_MID, GHST_TICKS_MID, 1400, GHST_TICKS_MID];
            let mut climb_ls = [0u8; 14];
            encode_ghst_link_statistics(&primary_climb, &stats, &mut climb_ls).unwrap();
            let mut climb_ch5_8 = [0u8; 14];
            encode_ghst_rc_channels(
                GhstAuxBank::Ch5To8,
                &primary_climb,
                &[176, 1808, GHST_TICKS_MID, GHST_TICKS_MID],
                &mut climb_ch5_8,
            )
            .unwrap();
            let mut climb_arm_high = [0u8; 14];
            encode_ghst_rc_channels(
                bank,
                &primary_climb,
                &[1808, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID],
                &mut climb_arm_high,
            )
            .unwrap();
            let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex);
            let mut mux = CommandMux::new();
            let feed_m = |ep: &mut McuRcEndpoint, mux: &mut CommandMux, t: u64, pkt: &[u8]| {
                let _ = ep.ingest_rx_bytes(t, pkt, |snap| {
                    mux.update_crsf(snap.to_crsf_input(&map));
                });
            };
            feed_m(&mut ep, &mut mux, 1_000, &ls_pkt);
            feed_m(&mut ep, &mut mux, 5_000, &ch5_8_ovr_high);
            feed_m(&mut ep, &mut mux, 10_000, &arm_low);
            feed_m(&mut ep, &mut mux, 12_000, &arm_high);
            assert!(mux.step(12_000).armed);
            for t in (100_000..=600_000).step_by(100_000) {
                feed_m(&mut ep, &mut mux, t, &climb_ls);
                feed_m(&mut ep, &mut mux, t, &climb_ch5_8);
                feed_m(&mut ep, &mut mux, t, &climb_arm_high);
                let _ = mux.step(t);
            }
            assert!(mux.has_launched());
            // Keep stats & Ch5-8 fresh through 710_000, step through 750_000, return `bank` at 750_001:
            feed_m(&mut ep, &mut mux, 700_000, &ls_pkt);
            feed_m(&mut ep, &mut mux, 710_000, &ch5_8_ovr_high);
            assert_eq!(
                mux.step(750_000).authority(),
                ControlAuthority::DirectCrsfOverride
            );
            feed_m(&mut ep, &mut mux, 750_001, &arm_high);
            let rec_out = mux.step(750_001);
            assert!(
                rec_out.armed,
                "#31 launched vehicle must stay armed on return"
            );
            assert_eq!(
                rec_out.authority(),
                ControlAuthority::DirectCrsfOverride,
                "#31 launched vehicle must recover P1 immediately without switch cycle"
            );
        }

        // Unmapped bank loss (0x11 and 0x12 absent for 150_001 us) MUST leave AETR_DEFAULT unaffected:
        let ch5_8_arm_low = encode_bank(
            GhstAuxBank::Ch5To8,
            [176, 1808, GHST_TICKS_MID, GHST_TICKS_MID],
        );
        let ch5_8_arm_high = encode_bank(
            GhstAuxBank::Ch5To8,
            [1808, 1808, GHST_TICKS_MID, GHST_TICKS_MID],
        );
        let unmapped_ch9 = encode_bank(
            GhstAuxBank::Ch9To12,
            [1808, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID],
        );
        let unmapped_ch13 = encode_bank(
            GhstAuxBank::Ch13To16,
            [1808, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID],
        );
        let mut aetr_ep = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex);
        let mut aetr_mux = CommandMux::new();
        let feed_aetr = |ep: &mut McuRcEndpoint, mux: &mut CommandMux, t: u64, pkt: &[u8]| {
            let _ = ep.ingest_rx_bytes(t, pkt, |snap| {
                mux.update_crsf(snap.to_crsf_input(&RcChannelMap::AETR_DEFAULT));
            });
        };
        feed_aetr(&mut aetr_ep, &mut aetr_mux, 1_000, &ls_pkt);
        feed_aetr(&mut aetr_ep, &mut aetr_mux, 5_000, &ch5_8_arm_low);
        feed_aetr(&mut aetr_ep, &mut aetr_mux, 10_000, &unmapped_ch9);
        feed_aetr(&mut aetr_ep, &mut aetr_mux, 10_000, &unmapped_ch13);
        feed_aetr(&mut aetr_ep, &mut aetr_mux, 100_000, &ls_pkt);
        feed_aetr(&mut aetr_ep, &mut aetr_mux, 110_000, &ch5_8_arm_low);
        let _ = aetr_mux.step(160_000);
        // Both unmapped banks return after 150,001 us gap -> AETR stays connected and arms on Ch5 high:
        feed_aetr(&mut aetr_ep, &mut aetr_mux, 160_001, &unmapped_ch9);
        feed_aetr(&mut aetr_ep, &mut aetr_mux, 160_001, &unmapped_ch13);
        assert!(aetr_mux.seen_clean_disarm());
        feed_aetr(&mut aetr_ep, &mut aetr_mux, 160_500, &ch5_8_arm_high);
        assert!(aetr_mux.step(161_000).armed);
    }

    // spec: crsf-mux / Configurable board-neutral RC channel mapping and wiring topology API
    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn custom_ghst_map_arm_edge_rejects_expired_companion_command_at_200_001_us_and_allows_200_000_us()
     {
        let primary = [
            GHST_TICKS_MID,
            GHST_TICKS_MID,
            CRSF_TICKS_MIN,
            GHST_TICKS_MID,
        ];
        let stats = GhstLinkStatistics {
            link_quality: 99,
            rssi_neg_dbm: 40,
            rf_mode: 5,
            tx_power_dbm: 20,
        };
        let mut ls_pkt = [0u8; 14];
        encode_ghst_link_statistics(&primary, &stats, &mut ls_pkt).unwrap();
        let mut ch5_8_low = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch5To8,
            &primary,
            &[176, 176, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut ch5_8_low,
        )
        .unwrap();
        let mut ch5_8_arm_high = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch5To8,
            &primary,
            &[1808, 176, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut ch5_8_arm_high,
        )
        .unwrap();
        let mut ch9_12_low = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch9To12,
            &primary,
            &[176, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut ch9_12_low,
        )
        .unwrap();
        let mut ch13_16_low = [0u8; 14];
        encode_ghst_rc_channels(
            GhstAuxBank::Ch13To16,
            &primary,
            &[176, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID],
            &mut ch13_16_low,
        )
        .unwrap();

        let maps = [
            RcChannelMap::AETR_DEFAULT,
            RcChannelMap::new(0, 1, 2, 3, 4, 8, 1500, 1500).unwrap(),
            RcChannelMap::new(0, 1, 2, 3, 4, 12, 1500, 1500).unwrap(),
        ];

        let run_arm_edge = |map: RcChannelMap, arm_us: u64| -> (bool, bool) {
            let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex);
            let mut mux = CommandMux::new();
            let feed = |ep: &mut McuRcEndpoint, mux: &mut CommandMux, t: u64, pkt: &[u8]| {
                let _ = ep.ingest_rx_bytes(t, pkt, |snap| {
                    mux.update_crsf(snap.to_crsf_input(&map));
                });
            };
            mux.update_companion_command(
                1_000,
                bbwire::CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 1_000,
                    source_age_us: 0,
                    mode: bbwire::CompanionMode::HoldPosition,
                },
            );
            for t in (2_000..=100_000).step_by(1_000) {
                let _ = mux.step(t);
            }
            feed(&mut ep, &mut mux, 100_000, &ls_pkt);
            for t in (101_000..=105_000).step_by(1_000) {
                let _ = mux.step(t);
            }
            feed(&mut ep, &mut mux, 105_000, &ch5_8_low);
            for t in (106_000..=110_000).step_by(1_000) {
                let _ = mux.step(t);
            }
            feed(&mut ep, &mut mux, 110_000, &ch9_12_low);
            for t in (111_000..=115_000).step_by(1_000) {
                let _ = mux.step(t);
            }
            feed(&mut ep, &mut mux, 115_000, &ch13_16_low);
            for t in (116_000..=120_000).step_by(1_000) {
                let _ = mux.step(t);
            }
            // Live post-connect Ch5 arm-low establishes clean disarm while keeping Ch9 (110_000)
            // and Ch13 (115_000) older than Ch5 (120_000) for the skewed arm-edge check below:
            feed(&mut ep, &mut mux, 120_000, &ch5_8_low);
            for t in (121_000..=201_000).step_by(1_000) {
                let _ = mux.step(t);
            }

            // Raise Ch5 arm at `arm_us` with override OFF:
            feed(&mut ep, &mut mux, arm_us, &ch5_8_arm_high);
            let armed_immediately = mux.is_armed();
            // Follow with a fresh HoldPosition at 201_750 and step at 202_000:
            mux.update_companion_command(
                201_750,
                bbwire::CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 201_750,
                    source_age_us: 0,
                    mode: bbwire::CompanionMode::HoldPosition,
                },
            );
            let out_202 = mux.step(202_000);
            (armed_immediately, out_202.armed)
        };

        for map in maps {
            // Exact 200,000 us command age (1_000 -> 201_000) allows arming:
            let (armed_ok, stayed_armed) = run_arm_edge(map, 201_000);
            assert!(
                armed_ok && stayed_armed,
                "inclusive 200_000 us command age must arm for override ch {}",
                map.override_sw()
            );

            // First-expired 200,001 us command age (1_000 -> 201_001) MUST reject arming and stay
            // disarmed even after a subsequent HoldPosition at 201_750:
            let (armed_bad, armed_after_new_cmd) = run_arm_edge(map, 201_001);
            assert!(
                !armed_bad && !armed_after_new_cmd,
                "expired 200_001 us command must not arm for override ch {}",
                map.override_sw()
            );
        }
    }

    // spec: crsf-mux / Configurable board-neutral RC channel mapping and wiring topology API
    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn custom_ghst_cross_bank_dropout_blocks_cached_arm_and_stick_latch_across_all_pairs_and_preserves_recovery()
     {
        use bbcore::RcPolicy;
        use bbwire::VehicleDomain;

        let primary_idle = [
            GHST_TICKS_MID,
            GHST_TICKS_MID,
            CRSF_TICKS_MIN,
            GHST_TICKS_MID,
        ];
        let stats = GhstLinkStatistics {
            link_quality: 99,
            rssi_neg_dbm: 40,
            rf_mode: 5,
            tx_power_dbm: 20,
        };
        let encode_ls = |primary: &[u16; 4]| {
            let mut b = [0u8; 14];
            encode_ghst_link_statistics(primary, &stats, &mut b).unwrap();
            b
        };
        let encode_bank = |bank: GhstAuxBank, primary: &[u16; 4], aux: [u16; 4]| {
            let mut b = [0u8; 14];
            encode_ghst_rc_channels(bank, primary, &aux, &mut b).unwrap();
            b
        };
        let bank_for_ch = |ch: u8| -> (GhstAuxBank, usize) {
            match ch {
                4..=7 => (GhstAuxBank::Ch5To8, (ch - 4) as usize),
                8..=11 => (GhstAuxBank::Ch9To12, (ch - 8) as usize),
                12..=15 => (GhstAuxBank::Ch13To16, (ch - 12) as usize),
                _ => unreachable!("aux channel expected"),
            }
        };
        let bank_pkt = |ch: u8, val: u16| {
            let (bank, slot) = bank_for_ch(ch);
            let mut aux = [GHST_TICKS_MID; 4];
            aux[slot] = val;
            encode_bank(bank, &primary_idle, aux)
        };

        let ls_idle = encode_ls(&primary_idle);
        let ch5_8_neutral = encode_bank(GhstAuxBank::Ch5To8, &primary_idle, [176, 176, 992, 992]);

        // 1. All four cross-bank (arm, override) pairs across BOTH RcPolicy::Required and RcPolicy::Optional:
        //    (Ch5, Ch9), (Ch5, Ch13), (Ch9, Ch13), (Ch13, Ch9)
        for (arm_ch, ovr_ch) in [(4_u8, 8_u8), (4_u8, 12_u8), (8_u8, 12_u8), (12_u8, 8_u8)] {
            let map = RcChannelMap::new(0, 1, 2, 3, arm_ch, ovr_ch, 1500, 1500).unwrap();
            let arm_low = bank_pkt(arm_ch, 176);
            let arm_high = bank_pkt(arm_ch, 1808);
            let ovr_high = bank_pkt(ovr_ch, 1808);
            let refresh_ch5_8_at_110 = arm_ch >= 8 && ovr_ch >= 8;

            for policy in [RcPolicy::Required, RcPolicy::Optional] {
                let setup = |step_1khz: bool| -> (McuRcEndpoint, CommandMux) {
                    let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex);
                    let mut mux = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, policy);
                    let feed =
                        |ep: &mut McuRcEndpoint, mux: &mut CommandMux, t: u64, pkt: &[u8]| {
                            let _ = ep.ingest_rx_bytes(t, pkt, |snap| {
                                mux.update_crsf(snap.to_crsf_input(&map));
                            });
                        };
                    let step_to = |mux: &mut CommandMux, from_us: u64, to_us: u64| {
                        if step_1khz {
                            for t in (from_us..=to_us).step_by(1_000) {
                                let _ = mux.step(t);
                            }
                        }
                    };

                    feed(&mut ep, &mut mux, 1_000, &ls_idle);
                    step_to(&mut mux, 1_000, 4_000);
                    feed(
                        &mut ep,
                        &mut mux,
                        5_000,
                        if arm_ch == 4 {
                            &arm_low
                        } else {
                            &ch5_8_neutral
                        },
                    );
                    step_to(&mut mux, 5_000, 9_000);
                    feed(&mut ep, &mut mux, 10_000, &ovr_high);
                    step_to(&mut mux, 10_000, 19_000);
                    feed(&mut ep, &mut mux, 20_000, &arm_low);
                    assert!(
                        mux.seen_clean_disarm(),
                        "pair ({arm_ch},{ovr_ch}) {policy:?} must establish clean disarm at 20_000"
                    );
                    step_to(&mut mux, 20_000, 99_000);
                    feed(&mut ep, &mut mux, 100_000, &ls_idle);
                    if refresh_ch5_8_at_110 {
                        step_to(&mut mux, 100_000, 109_000);
                        feed(&mut ep, &mut mux, 110_000, &ch5_8_neutral);
                    }
                    (ep, mux)
                };

                let feed_map =
                    |ep: &mut McuRcEndpoint, mux: &mut CommandMux, t: u64, pkt: &[u8]| {
                        let _ = ep.ingest_rx_bytes(t, pkt, |snap| {
                            mux.update_crsf(snap.to_crsf_input(&map));
                        });
                    };

                // (a) Stepped loss path (161_000 Stats expires override -> LQ 0; 162_000 override
                //     returns high; 164_000 Stats; 166_000 arm high MUST stay disarmed):
                let (mut ep, mut mux) = setup(true);
                let start_step = if refresh_ch5_8_at_110 {
                    110_000
                } else {
                    100_000
                };
                for t in (start_step..=160_000).step_by(1_000) {
                    let _ = mux.step(t);
                }
                feed_map(&mut ep, &mut mux, 161_000, &ls_idle);
                assert!(!mux.seen_clean_disarm());
                let _ = mux.step(161_000);
                feed_map(&mut ep, &mut mux, 162_000, &ovr_high);
                assert!(
                    !mux.seen_clean_disarm(),
                    "returning override at 162_000 must not reinstate cached 20_000 arm-low for ({arm_ch},{ovr_ch}) {policy:?}"
                );
                let _ = mux.step(162_000);
                let _ = mux.step(163_000);
                feed_map(&mut ep, &mut mux, 164_000, &ls_idle);
                assert!(
                    !mux.seen_clean_disarm(),
                    "stats at 164_000 must not requalify cached 20_000 arm-low for ({arm_ch},{ovr_ch}) {policy:?}"
                );
                let _ = mux.step(164_000);
                let _ = mux.step(165_000);
                feed_map(&mut ep, &mut mux, 166_000, &arm_high);
                assert!(
                    !mux.step(166_000).armed && !mux.seen_clean_disarm(),
                    "first post-recovery arm high at 166_000 must NOT arm after stepped loss for ({arm_ch},{ovr_ch}) {policy:?}"
                );

                // (b) Arm-low received DURING loss (161_000 while override expired -> LQ 0)
                //     followed by override return at 162_000 MUST NOT qualify seen_clean_disarm:
                let (mut ep_during, mut mux_during) = setup(true);
                for t in (start_step..=160_000).step_by(1_000) {
                    let _ = mux_during.step(t);
                }
                feed_map(&mut ep_during, &mut mux_during, 161_000, &arm_low);
                assert!(!mux_during.seen_clean_disarm());
                let _ = mux_during.step(161_000);
                feed_map(&mut ep_during, &mut mux_during, 162_000, &ovr_high);
                assert!(!mux_during.seen_clean_disarm());
                feed_map(&mut ep_during, &mut mux_during, 166_000, &arm_high);
                assert!(!mux_during.step(166_000).armed);

                // (c) Unstepped gap path (override returns at 160_001 before any step observes
                //     expiry, then 164_000 Stats, then 166_000 arm high MUST stay disarmed):
                let (mut ep_un, mut mux_un) = setup(false);
                feed_map(&mut ep_un, &mut mux_un, 160_001, &ovr_high);
                assert!(
                    !mux_un.seen_clean_disarm(),
                    "unstepped 160_001 override return must clear clean latch for ({arm_ch},{ovr_ch}) {policy:?}"
                );
                feed_map(&mut ep_un, &mut mux_un, 164_000, &ls_idle);
                assert!(!mux_un.seen_clean_disarm());
                feed_map(&mut ep_un, &mut mux_un, 166_000, &arm_high);
                assert!(
                    !mux_un.step(166_000).armed && !mux_un.seen_clean_disarm(),
                    "unstepped 160_001 gap + arm high must NOT arm for ({arm_ch},{ovr_ch}) {policy:?}"
                );

                // (d) Step-only expiry without Stats (step(160_001) expires link, 162_000 override
                //     returns, 164_000 Stats, 166_000 arm high MUST stay disarmed):
                let (mut ep_st, mut mux_st) = setup(true);
                for t in (start_step..=160_000).step_by(1_000) {
                    let _ = mux_st.step(t);
                }
                let _ = mux_st.step(160_001);
                assert!(!mux_st.seen_clean_disarm());
                feed_map(&mut ep_st, &mut mux_st, 162_000, &ovr_high);
                assert!(!mux_st.seen_clean_disarm());
                feed_map(&mut ep_st, &mut mux_st, 164_000, &ls_idle);
                assert!(!mux_st.seen_clean_disarm());
                feed_map(&mut ep_st, &mut mux_st, 166_000, &arm_high);
                assert!(!mux_st.step(166_000).armed);

                // (e) Exact inclusive 160_000 boundary preserves continuity and arms cleanly,
                //     and real arm-low at 168_000 disarms immediately:
                let (mut ep_inc, mut mux_inc) = setup(true);
                for t in (start_step..=160_000).step_by(1_000) {
                    let _ = mux_inc.step(t);
                }
                feed_map(&mut ep_inc, &mut mux_inc, 160_000, &ovr_high);
                assert!(mux_inc.seen_clean_disarm());
                feed_map(&mut ep_inc, &mut mux_inc, 164_000, &ls_idle);
                assert!(mux_inc.seen_clean_disarm());
                feed_map(&mut ep_inc, &mut mux_inc, 166_000, &arm_high);
                assert!(
                    mux_inc.step(166_000).armed,
                    "inclusive 160_000 continuity must arm for ({arm_ch},{ovr_ch}) {policy:?}"
                );
                feed_map(&mut ep_inc, &mut mux_inc, 168_000, &arm_low);
                assert!(
                    !mux_inc.step(168_000).armed,
                    "real arm-low must hard-disarm immediately for ({arm_ch},{ovr_ch}) {policy:?}"
                );

                // (f) Genuine post-recovery neutral arm-low then arm-high arms cleanly after BOTH
                //     stepped loss (161_000) and unstepped gap (160_001) — without needing unmapped
                //     Ch5-8 to refresh on (9,13)/(13,9):
                for stepped in [true, false] {
                    let (mut ep_rec, mut mux_rec) = setup(stepped);
                    if stepped {
                        for t in (start_step..=160_000).step_by(1_000) {
                            let _ = mux_rec.step(t);
                        }
                        feed_map(&mut ep_rec, &mut mux_rec, 161_000, &ls_idle);
                        let _ = mux_rec.step(161_000);
                        feed_map(&mut ep_rec, &mut mux_rec, 162_000, &ovr_high);
                    } else {
                        feed_map(&mut ep_rec, &mut mux_rec, 160_001, &ovr_high);
                    }
                    assert!(!mux_rec.seen_clean_disarm());
                    feed_map(&mut ep_rec, &mut mux_rec, 164_000, &ls_idle);
                    assert!(!mux_rec.seen_clean_disarm());
                    feed_map(&mut ep_rec, &mut mux_rec, 166_000, &arm_low);
                    assert!(
                        mux_rec.seen_clean_disarm(),
                        "live post-recovery arm-low at 166_000 must establish latch for ({arm_ch},{ovr_ch}) {policy:?}"
                    );
                    feed_map(&mut ep_rec, &mut mux_rec, 168_000, &arm_high);
                    assert!(
                        mux_rec.step(168_000).armed,
                        "genuine post-recovery low->high must arm for ({arm_ch},{ovr_ch}) {policy:?}"
                    );
                }
            }
        }

        // 2A. Mapped-stick bank dropout (throttle on Ch9 or Ch13; arm on Ch5, override on Ch6):
        //     returning throttle bank MUST NOT reinstate cached pre-loss Ch5 arm-low; inclusive
        //     160_000 arms; genuine post-recovery Ch5 low->high arms.
        let ch5_low_ch6_high =
            encode_bank(GhstAuxBank::Ch5To8, &primary_idle, [176, 1808, 992, 992]);
        let ch5_high_ch6_high =
            encode_bank(GhstAuxBank::Ch5To8, &primary_idle, [1808, 1808, 992, 992]);
        for thr_ch in [8_u8, 12_u8] {
            let map = RcChannelMap::new(0, 1, thr_ch, 3, 4, 5, 1500, 1500).unwrap();
            let thr_idle = bank_pkt(thr_ch, 176);
            let setup_stick = |stepped: bool| -> (McuRcEndpoint, CommandMux) {
                let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex);
                let mut mux = CommandMux::new();
                let feed = |ep: &mut McuRcEndpoint, mux: &mut CommandMux, t: u64, pkt: &[u8]| {
                    let _ = ep.ingest_rx_bytes(t, pkt, |snap| {
                        mux.update_crsf(snap.to_crsf_input(&map));
                    });
                };
                feed(&mut ep, &mut mux, 1_000, &ls_idle);
                feed(&mut ep, &mut mux, 5_000, &ch5_low_ch6_high);
                feed(&mut ep, &mut mux, 10_000, &thr_idle);
                feed(&mut ep, &mut mux, 20_000, &ch5_low_ch6_high);
                assert!(mux.seen_clean_disarm());
                if stepped {
                    for t in (21_000..=100_000).step_by(1_000) {
                        let _ = mux.step(t);
                    }
                }
                feed(&mut ep, &mut mux, 100_000, &ls_idle);
                if stepped {
                    for t in (101_000..=160_000).step_by(1_000) {
                        let _ = mux.step(t);
                    }
                }
                (ep, mux)
            };
            let feed_s = |ep: &mut McuRcEndpoint, mux: &mut CommandMux, t: u64, pkt: &[u8]| {
                let _ = ep.ingest_rx_bytes(t, pkt, |snap| {
                    mux.update_crsf(snap.to_crsf_input(&map));
                });
            };

            // Stepped loss on mapped throttle bank:
            let (mut ep, mut mux) = setup_stick(true);
            feed_s(&mut ep, &mut mux, 161_000, &ls_idle);
            assert!(!mux.seen_clean_disarm());
            feed_s(&mut ep, &mut mux, 162_000, &thr_idle);
            assert!(!mux.seen_clean_disarm());
            feed_s(&mut ep, &mut mux, 164_000, &ls_idle);
            assert!(!mux.seen_clean_disarm());
            feed_s(&mut ep, &mut mux, 166_000, &ch5_high_ch6_high);
            assert!(!mux.step(166_000).armed);

            // Unstepped 160_001 gap on mapped throttle bank:
            let (mut ep_u, mut mux_u) = setup_stick(false);
            feed_s(&mut ep_u, &mut mux_u, 160_001, &thr_idle);
            assert!(!mux_u.seen_clean_disarm());
            feed_s(&mut ep_u, &mut mux_u, 164_000, &ls_idle);
            assert!(!mux_u.seen_clean_disarm());
            feed_s(&mut ep_u, &mut mux_u, 166_000, &ch5_high_ch6_high);
            assert!(!mux_u.step(166_000).armed);

            // Inclusive 160_000 return on mapped throttle bank arms cleanly:
            let (mut ep_i, mut mux_i) = setup_stick(true);
            feed_s(&mut ep_i, &mut mux_i, 160_000, &thr_idle);
            assert!(mux_i.seen_clean_disarm());
            feed_s(&mut ep_i, &mut mux_i, 166_000, &ch5_high_ch6_high);
            assert!(mux_i.step(166_000).armed);

            // Genuine post-recovery Ch5 low -> high after mapped throttle bank recovery arms:
            let (mut ep_r, mut mux_r) = setup_stick(true);
            feed_s(&mut ep_r, &mut mux_r, 161_000, &ls_idle);
            feed_s(&mut ep_r, &mut mux_r, 162_000, &thr_idle);
            feed_s(&mut ep_r, &mut mux_r, 166_000, &ch5_low_ch6_high);
            assert!(mux_r.seen_clean_disarm());
            feed_s(&mut ep_r, &mut mux_r, 168_000, &ch5_high_ch6_high);
            assert!(mux_r.step(168_000).armed);
        }

        // 2B. Pre-loss cached mapped stick sample (arm=Ch5, override=Ch9, throttle=Ch13):
        //     after Ch9 drops and returns, a live Ch5 arm-low at 163_000 STILL MUST NOT qualify
        //     while Ch13 (mapped throttle) is cached from 20_000 pre-loss; once Ch13 also arrives
        //     idle post-recovery, seen_clean_disarm qualifies and Ch5 high arms!
        {
            let map = RcChannelMap::new(0, 1, 12, 3, 4, 8, 1500, 1500).unwrap();
            let ch5_low = bank_pkt(4, 176);
            let ch5_high = bank_pkt(4, 1808);
            let ch9_ovr_high = bank_pkt(8, 1808);
            let ch13_thr_idle = bank_pkt(12, 176);
            let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex);
            let mut mux = CommandMux::new();
            let feed = |ep: &mut McuRcEndpoint, mux: &mut CommandMux, t: u64, pkt: &[u8]| {
                let _ = ep.ingest_rx_bytes(t, pkt, |snap| {
                    mux.update_crsf(snap.to_crsf_input(&map));
                });
            };
            feed(&mut ep, &mut mux, 1_000, &ls_idle);
            feed(&mut ep, &mut mux, 5_000, &ch5_low);
            feed(&mut ep, &mut mux, 10_000, &ch9_ovr_high);
            feed(&mut ep, &mut mux, 20_000, &ch13_thr_idle);
            feed(&mut ep, &mut mux, 30_000, &ch5_low);
            assert!(mux.seen_clean_disarm());
            feed(&mut ep, &mut mux, 100_000, &ls_idle);
            // Ch9 expires at 161_000 -> LQ 0:
            feed(&mut ep, &mut mux, 161_000, &ls_idle);
            assert!(!mux.seen_clean_disarm());
            // Ch9 returns at 162_000, then Ch5 arm-low arrives at 163_000 while Ch13 throttle
            // is STILL cached from 20_000 (pre-loss):
            feed(&mut ep, &mut mux, 162_000, &ch9_ovr_high);
            feed(&mut ep, &mut mux, 163_000, &ch5_low);
            assert!(
                !mux.seen_clean_disarm(),
                "cached pre-loss mapped throttle stick must block clean disarm even after live arm-low"
            );
            feed(&mut ep, &mut mux, 164_000, &ch5_high);
            assert!(!mux.step(164_000).armed);
            // Now both live Ch5 arm-low (165_000) and live Ch13 idle throttle (166_000) arrive:
            feed(&mut ep, &mut mux, 165_000, &ch5_low);
            assert!(!mux.seen_clean_disarm());
            feed(&mut ep, &mut mux, 166_000, &ch13_thr_idle);
            assert!(mux.seen_clean_disarm());
            feed(&mut ep, &mut mux, 168_000, &ch5_high);
            assert!(mux.step(168_000).armed);
        }

        // 3. #31 post-launch recovery and real arm-low disarm on cross-bank (arm=Ch5, override=Ch9):
        {
            let map = RcChannelMap::new(0, 1, 2, 3, 4, 8, 1500, 1500).unwrap();
            let primary_climb = [GHST_TICKS_MID, GHST_TICKS_MID, 1400, GHST_TICKS_MID];
            let ls_climb = encode_ls(&primary_climb);
            let ch5_low = bank_pkt(4, 176);
            let ch5_high = bank_pkt(4, 1808);
            let ch5_high_climb = encode_bank(
                GhstAuxBank::Ch5To8,
                &primary_climb,
                [1808, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID],
            );
            let ch9_ovr_high = bank_pkt(8, 1808);
            let ch9_ovr_high_climb = encode_bank(
                GhstAuxBank::Ch9To12,
                &primary_climb,
                [1808, GHST_TICKS_MID, GHST_TICKS_MID, GHST_TICKS_MID],
            );
            let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex);
            let mut mux = CommandMux::new();
            let feed = |ep: &mut McuRcEndpoint, mux: &mut CommandMux, t: u64, pkt: &[u8]| {
                let _ = ep.ingest_rx_bytes(t, pkt, |snap| {
                    mux.update_crsf(snap.to_crsf_input(&map));
                });
            };
            feed(&mut ep, &mut mux, 1_000, &ls_idle);
            feed(&mut ep, &mut mux, 5_000, &ch5_low);
            feed(&mut ep, &mut mux, 10_000, &ch9_ovr_high);
            feed(&mut ep, &mut mux, 15_000, &ch5_low);
            feed(&mut ep, &mut mux, 20_000, &ch5_high);
            assert!(mux.step(20_000).armed);
            for t in (100_000..=600_000).step_by(100_000) {
                feed(&mut ep, &mut mux, t, &ls_climb);
                feed(&mut ep, &mut mux, t, &ch5_high_climb);
                feed(&mut ep, &mut mux, t, &ch9_ovr_high_climb);
                let _ = mux.step(t);
            }
            assert!(mux.has_launched());
            // Keep Stats + Ch5 fresh through 751_000 while Ch9 expires -> P4 LevelDescent, stays armed:
            feed(&mut ep, &mut mux, 700_000, &ls_idle);
            feed(&mut ep, &mut mux, 710_000, &ch5_high);
            feed(&mut ep, &mut mux, 751_000, &ls_idle);
            let drop_out = mux.step(751_000);
            assert!(drop_out.armed);
            assert_eq!(
                drop_out.command,
                MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
            );
            // Ch9 returns at 752_000 with cached Ch5=high -> immediate #31 P1 recovery:
            feed(&mut ep, &mut mux, 752_000, &ch9_ovr_high);
            let rec_out = mux.step(752_000);
            assert!(rec_out.armed);
            assert_eq!(rec_out.authority(), ControlAuthority::DirectCrsfOverride);
            // Real Ch5 arm-low at 754_000 immediately hard-disarms:
            feed(&mut ep, &mut mux, 754_000, &ch5_low);
            assert!(!mux.step(754_000).armed);
        }

        // 4. Direct `to_crsf_input` `pre_arm_sample_us` oracle across every role (arm, roll,
        //    pitch, throttle, yaw) and every GHST bank (Ch1-4, Ch5-8, Ch9-12, Ch13-16) plus CRSF:
        let ghst_snap = RcMuxSnapshot {
            protocol: RcWireProtocol::Ghst,
            last_rx_us: 400_000,
            last_frame_us: 300_000,
            last_link_stats_us: 350_000,
            last_ch9_to_12_us: Some(200_000),
            last_ch13_to_16_us: Some(100_000),
            link_quality: 99,
            channels: [CRSF_TICKS_MID; CRSF_NUM_CHANNELS],
        };
        // All five roles in Ch1-4/Ch5-8: arm=Ch1 (400k), sticks=Ch2..4+Ch5 -> wait: roll=0, pitch=1,
        // thr=2, yaw=3 (all 400k), arm=4 (300k), ovr=8 (200k) => pre_arm = 300k (override ignored):
        let m_arm_ch5_ovr_ch9 = RcChannelMap::new(0, 1, 2, 3, 4, 8, 1500, 1500).unwrap();
        let in_arm_ch5 = ghst_snap.to_crsf_input(&m_arm_ch5_ovr_ch9);
        assert_eq!(in_arm_ch5.last_frame_us, 200_000);
        assert_eq!(in_arm_ch5.pre_arm_sample_us, 300_000);
        // All five pre-arm roles on Ch1-4 (0,1,2,3 + arm impossible without Ch5? Move roll=4? No,
        // put arm=0, roll=1, pitch=2, thr=3, yaw=4 (300k) vs put yaw on Ch9 (200k), Ch13 (100k)):
        assert_eq!(
            ghst_snap
                .to_crsf_input(&RcChannelMap::new(0, 1, 2, 3, 8, 12, 1500, 1500).unwrap())
                .pre_arm_sample_us,
            200_000
        );
        assert_eq!(
            ghst_snap
                .to_crsf_input(&RcChannelMap::new(0, 1, 2, 3, 12, 8, 1500, 1500).unwrap())
                .pre_arm_sample_us,
            100_000
        );
        // Each individual stick role on Ch13 (100k) pulls `pre_arm_sample_us` down to 100k:
        for map in [
            RcChannelMap::new(12, 1, 2, 3, 4, 5, 1500, 1500).unwrap(),
            RcChannelMap::new(0, 12, 2, 3, 4, 5, 1500, 1500).unwrap(),
            RcChannelMap::new(0, 1, 12, 3, 4, 5, 1500, 1500).unwrap(),
            RcChannelMap::new(0, 1, 2, 12, 4, 5, 1500, 1500).unwrap(),
        ] {
            assert_eq!(ghst_snap.to_crsf_input(&map).pre_arm_sample_us, 100_000);
        }
        // When all sticks are on Ch1-4 and arm is on Ch1 (e.g. roll=1, pitch=2, thr=3, yaw=8 [200k]
        // vs yaw=4 [300k] and arm=0 [400k]): verify bank 0 returns last_rx_us (400_000) when no
        // older bank is used by pre-arm roles! Note 5 distinct pre-arm roles cannot all fit in
        // 4 primary channels, so test bank 0 vs bank 1 directly:
        let snap_rx_older_frame = RcMuxSnapshot {
            protocol: RcWireProtocol::Ghst,
            last_rx_us: 250_000,
            last_frame_us: 300_000,
            last_link_stats_us: 300_000,
            last_ch9_to_12_us: Some(300_000),
            last_ch13_to_16_us: Some(300_000),
            link_quality: 99,
            channels: [CRSF_TICKS_MID; CRSF_NUM_CHANNELS],
        };
        assert_eq!(
            snap_rx_older_frame
                .to_crsf_input(&RcChannelMap::AETR_DEFAULT)
                .pre_arm_sample_us,
            250_000
        );
        // CRSF always uses `last_frame_us` (never `last_rx_us` on a newer stats packet):
        let crsf_snap = RcMuxSnapshot::from_crsf_channels(
            400_000,
            300_000,
            400_000,
            99,
            [CRSF_TICKS_MID; CRSF_NUM_CHANNELS],
        );
        assert_eq!(
            crsf_snap
                .to_crsf_input(&RcChannelMap::AETR_DEFAULT)
                .pre_arm_sample_us,
            300_000
        );
    }
}
