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

/// Summary of a single UART byte chunk ingested by [`McuRcEndpoint::ingest_rx_bytes`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RcRxStep {
    /// `true` if any packet inside this chunk broke link continuity (`link_quality == 0`,
    /// backward-clock rollback, or `Auto` bus reset) BEFORE or without a subsequent healthy
    /// snapshot, requiring the consumer (`CommandMux`) to reset its arm/pre-arm latch before
    /// applying [`Self::latest_snapshot`].
    pub saw_disconnect: bool,
    /// Disconnect timestamp (`rx_mcu_us`) carried when [`Self::saw_disconnect`] is `true`.
    pub disconnect_us: u64,
    /// Latest pre-arm-safe [`RcMuxSnapshot`] produced during this chunk, if any.
    pub latest_snapshot: Option<RcMuxSnapshot>,
    /// Number of valid uplink frames (`0x82` `GHST` or `0x14`/`0x16` `CRSF`) decoded in this chunk.
    pub valid_uplink_frames: u32,
    /// Number of framing, checksum, payload, or unsupported-packet errors observed in this chunk.
    pub decode_errors: u32,
}

impl RcRxStep {
    #[inline]
    fn record_snapshot(&mut self, snap: RcMuxSnapshot) {
        if snap.link_quality == 0 {
            self.saw_disconnect = true;
            self.disconnect_us = snap.last_frame_us;
            self.latest_snapshot = None;
        } else {
            self.latest_snapshot = Some(snap);
        }
    }
}

/// Coalesced RC update drained atomically by the `1 kHz` `CommandMux` consumer.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RcPendingDrain {
    /// Disconnect snapshot (`link_quality == 0`) that MUST be fed into `CommandMux::update_crsf`
    /// BEFORE [`Self::latest_snapshot`] whenever continuity was lost between consumer drains.
    pub disconnect_snapshot: Option<RcMuxSnapshot>,
    /// Latest healthy snapshot (`link_quality > 0`) received since the last drain, if any.
    pub latest_snapshot: Option<RcMuxSnapshot>,
}

/// Lossless inter-task bridge between the `USART6` DMA RX task and the `1 kHz` `CommandMux` loop.
///
/// Unlike a plain overwrite-only `Watch<RcMuxSnapshot>`, [`RcPendingBridge`] latches any
/// `link_quality == 0` disconnect (or `Auto` bus switch reset) into a sticky flag until the consumer
/// drains it, guaranteeing that a rapid `lq == 0` -> `lq > 0` + `arm_high` recovery across either a
/// single DMA read OR multiple `USART6` publications before the next `CommandMux` tick always resets
/// `CommandMux`'s arm and pre-arm latches first.
#[derive(Debug, Clone)]
pub struct RcPendingBridge {
    pending_disconnect_us: Option<u64>,
    disconnect_protocol: RcWireProtocol,
    latest_healthy: Option<RcMuxSnapshot>,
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
            pending_disconnect_us: None,
            disconnect_protocol: RcWireProtocol::Ghst,
            latest_healthy: None,
        }
    }

    /// Publishes an [`RcRxStep`] into the bridge and returns `true` if new state awaits the mux.
    pub fn record_step(&mut self, protocol: RcWireProtocol, step: &RcRxStep) -> bool {
        if step.saw_disconnect {
            self.pending_disconnect_us = Some(step.disconnect_us);
            self.disconnect_protocol = protocol;
            self.latest_healthy = None;
        }
        if let Some(snap) = step.latest_snapshot {
            self.latest_healthy = Some(snap);
        }
        step.saw_disconnect || step.latest_snapshot.is_some()
    }

    /// Latches an explicit link-continuity break (e.g. `Auto` bus switch) at `now_us`.
    pub fn record_bus_reset(&mut self, protocol: RcWireProtocol, now_us: u64) {
        self.pending_disconnect_us = Some(now_us);
        self.disconnect_protocol = protocol;
        self.latest_healthy = None;
    }

    /// Atomically drains any pending disconnect and/or healthy snapshot in strict causal order.
    #[must_use]
    pub fn drain(&mut self) -> RcPendingDrain {
        let disconnect_snapshot = self.pending_disconnect_us.take().map(|us| RcMuxSnapshot {
            protocol: self.disconnect_protocol,
            last_frame_us: us,
            link_quality: 0,
            arm_switch_active: false,
            override_switch_active: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
            channels: [CRSF_TICKS_MID; CRSF_NUM_CHANNELS],
        });
        let latest_snapshot = self.latest_healthy.take();
        RcPendingDrain {
            disconnect_snapshot,
            latest_snapshot,
        }
    }
}

/// Circular DMA RX ring size (`64` bytes -> `32`-byte half-transfer / full-transfer IRQ stride =
/// `762 us` at `420,000` baud 8N1) bounding continuous-stream `RingBufferedUartRx` wakeup latency
/// without enabling per-byte `RXNE` interrupts (`eager_reads: None`), so complete `14`-byte `GHST`
/// / `26`-byte `CRSF` override frames reach `CommandMux` well inside `< 2_000 us` even with zero
/// inter-frame UART idle gaps.
pub const RC_USART6_DMA_RING_BYTES: usize = 64;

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
        assert_eq!(out_hot.authority, ControlAuthority::DirectCrsfOverride);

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
        assert_eq!(out_armed.authority, ControlAuthority::DirectCrsfOverride);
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
                timestamp_us: 253_500,
                mode: bbwire::CompanionMode::AutonomousVelocity {
                    vx_m_s: 2.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert_eq!(
            mux.step(254_000).authority,
            ControlAuthority::CompanionAutonomous
        );

        // Clean disarm frame at `254_200 us`:
        let mut disarm_snap = None;
        for chunk in rc_disarm_wire[..rc_disarm_len].chunks(3) {
            let st = ep.ingest_rx_bytes(254_200, chunk);
            if st.latest_snapshot.is_some() {
                disarm_snap = st.latest_snapshot;
            }
        }
        mux.update_crsf(to_mux_input(&disarm_snap.unwrap()));
        assert_eq!(
            mux.step(255_000).authority,
            ControlAuthority::CompanionAutonomous
        );

        // Hardware override + arm frame completes at `255_619 us` (`26` bytes @ `420_000` baud = `619 us`),
        // and next `1 kHz` tick at `256_000 us` (`381 us` later, total `1_000 us < 2_000 us`) preempts
        // `CompanionAutonomous` into `DirectCrsfOverride`!
        let ovr_step = ep.ingest_rx_bytes(255_619, &rc_override_wire[..rc_ovr_len]);
        let ovr_snap = ovr_step.latest_snapshot.expect("override snapshot");
        assert_eq!(ovr_snap.protocol, RcWireProtocol::Crsf);
        mux.update_crsf(to_mux_input(&ovr_snap));
        let mux_out = mux.step(256_000);
        assert_eq!(mux_out.authority, ControlAuthority::DirectCrsfOverride);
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
        let ghst_snap = ghst_step.latest_snapshot.expect("GHST snapshot");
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

        //Also verify CRSF inner `poll()` drain after a long false-sync `0xC8, 0x20` (`total_len = 34`)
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
        assert!(c_step.latest_snapshot.is_some());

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
        if let Some(disc) = &drain.disconnect_snapshot {
            mux.update_crsf(to_mux_input(disc));
        }
        if let Some(snap) = &drain.latest_snapshot {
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
        let _ = bridge.record_step(ep.active_bus().protocol(), &s1);
        let s2 = ep.ingest_rx_bytes(14_000, rc_disarm_slice);
        assert!(bridge.record_step(ep.active_bus().protocol(), &s2));
        apply_drain(mux, &bridge.drain());
        assert!(!mux.step(14_500).armed);

        let s3 = ep.ingest_rx_bytes(18_000, rc_arm_slice);
        assert!(bridge.record_step(ep.active_bus().protocol(), &s3));
        apply_drain(mux, &bridge.drain());
        assert!(mux.step(18_500).armed);
    }

    // spec: crsf-mux / Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
    #[test]
    fn disconnect_preserved_across_single_dma_chunk_and_multiple_bridge_publications() {
        let mut ls_zero = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_zero_slice = encode_link_statistics(&sample_crsf_stats(0), &mut ls_zero).unwrap();
        let mut ls_ok = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_ok_slice = encode_link_statistics(&sample_crsf_stats(99), &mut ls_ok).unwrap();
        let mut rc_arm = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_arm_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, true, true), &mut rc_arm).unwrap();
        let mut rc_disarm = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_disarm_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, false, true), &mut rc_disarm)
                .unwrap();

        // 1. Exact 54-byte sequence `[zero-LQ stats (14B), healthy stats (14B), arm-high idle channels (26B)]`
        //    delivered in ONE `<= 64B` DMA read: MUST disarm `CommandMux` and require a clean re-arm cycle!
        let mut burst_54 = [0u8; 54];
        assert_eq!(
            ls_zero_slice.len() + ls_ok_slice.len() + rc_arm_slice.len(),
            54
        );
        assert!(burst_54.len() <= RC_USART6_DMA_RING_BYTES);
        burst_54[..14].copy_from_slice(ls_zero_slice);
        burst_54[14..28].copy_from_slice(ls_ok_slice);
        burst_54[28..54].copy_from_slice(rc_arm_slice);

        let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplexPc6Pc7);
        let mut bridge = RcPendingBridge::default();
        let mut mux = CommandMux::new();
        arm_crsf_endpoint_and_mux(&mut ep, &mut bridge, &mut mux);

        let step = ep.ingest_rx_bytes(22_000, &burst_54);
        assert!(step.saw_disconnect);
        assert_eq!(step.disconnect_us, 22_000);
        assert!(step.latest_snapshot.is_some());
        assert!(bridge.record_step(ep.active_bus().protocol(), &step));

        let drain = bridge.drain();
        assert_eq!(drain.disconnect_snapshot.unwrap().link_quality, 0);
        assert_eq!(drain.disconnect_snapshot.unwrap().last_frame_us, 22_000);
        assert_eq!(drain.latest_snapshot.unwrap().link_quality, 99);
        apply_drain(&mut mux, &drain);
        assert!(!mux.step(22_500).armed);
        assert!(!mux.seen_clean_disarm());

        // Subsequent `arm_high` frames alone keep `mux` disarmed until a fresh `arm_low -> arm_high` cycle:
        let keep_hot = ep.ingest_rx_bytes(26_000, rc_arm_slice);
        let _ = bridge.record_step(ep.active_bus().protocol(), &keep_hot);
        apply_drain(&mut mux, &bridge.drain());
        assert!(!mux.step(26_500).armed);

        let clean_low = ep.ingest_rx_bytes(30_000, rc_disarm_slice);
        let _ = bridge.record_step(ep.active_bus().protocol(), &clean_low);
        apply_drain(&mut mux, &bridge.drain());
        assert!(!mux.step(30_500).armed);

        let clean_high = ep.ingest_rx_bytes(34_000, rc_arm_slice);
        let _ = bridge.record_step(ep.active_bus().protocol(), &clean_high);
        apply_drain(&mut mux, &bridge.drain());
        assert!(mux.step(34_500).armed);

        // 2. Across MULTIPLE `RcPendingBridge` publications before ONE `CommandMux` tick:
        //    Publication A: `lq == 0` disconnect @ `38_000`
        //    Publication B: healthy `0x14` + `arm_high` `0x16` @ `40_000`
        //    Publication C: empty/noise byte chunk (`changed == false`) @ `40_500`
        let pub_a = ep.ingest_rx_bytes(38_000, ls_zero_slice);
        assert!(pub_a.saw_disconnect);
        assert_eq!(pub_a.latest_snapshot, None);
        assert!(bridge.record_step(ep.active_bus().protocol(), &pub_a));

        let mut rec_40 = [0u8; 40];
        rec_40[..14].copy_from_slice(ls_ok_slice);
        rec_40[14..40].copy_from_slice(rc_arm_slice);
        let pub_b = ep.ingest_rx_bytes(40_000, &rec_40);
        assert!(!pub_b.saw_disconnect);
        assert!(pub_b.latest_snapshot.is_some());
        assert!(bridge.record_step(ep.active_bus().protocol(), &pub_b));

        let pub_empty = ep.ingest_rx_bytes(40_500, &[]);
        assert!(!bridge.record_step(ep.active_bus().protocol(), &pub_empty));

        let multi_drain = bridge.drain();
        assert_eq!(
            multi_drain.disconnect_snapshot.unwrap().last_frame_us,
            38_000
        );
        assert_eq!(multi_drain.latest_snapshot.unwrap().last_frame_us, 40_000);
        apply_drain(&mut mux, &multi_drain);
        assert!(!mux.step(40_500).armed);
        assert!(!mux.seen_clean_disarm());

        // Second `drain()` with no new events is empty:
        assert_eq!(bridge.drain(), RcPendingDrain::default());

        // Re-arm cleanly across two ticks, then verify trailing disconnect (`[healthy arm_high, zero-LQ stats]`)
        // clears `latest_snapshot` to `None`!
        let s_low = ep.ingest_rx_bytes(44_000, rc_disarm_slice);
        let _ = bridge.record_step(ep.active_bus().protocol(), &s_low);
        apply_drain(&mut mux, &bridge.drain());
        let s_high = ep.ingest_rx_bytes(48_000, rc_arm_slice);
        let _ = bridge.record_step(ep.active_bus().protocol(), &s_high);
        apply_drain(&mut mux, &bridge.drain());
        assert!(mux.step(48_500).armed);

        let mut trailing_disc_40 = [0u8; 40];
        trailing_disc_40[..26].copy_from_slice(rc_arm_slice);
        trailing_disc_40[26..40].copy_from_slice(ls_zero_slice);
        let trailing_step = ep.ingest_rx_bytes(52_000, &trailing_disc_40);
        assert!(trailing_step.saw_disconnect);
        assert_eq!(trailing_step.latest_snapshot, None);
        assert!(bridge.record_step(ep.active_bus().protocol(), &trailing_step));
        let trailing_drain = bridge.drain();
        assert!(trailing_drain.disconnect_snapshot.is_some());
        assert_eq!(trailing_drain.latest_snapshot, None);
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

        let _ = bridge.record_step(
            RcWireProtocol::Ghst,
            &ghst_ep.ingest_rx_bytes(60_000, &g_ls_ok),
        );
        let _ = bridge.record_step(
            RcWireProtocol::Ghst,
            &ghst_ep.ingest_rx_bytes(62_000, &g_disarm),
        );
        apply_drain(&mut mux, &bridge.drain());
        let _ = bridge.record_step(
            RcWireProtocol::Ghst,
            &ghst_ep.ingest_rx_bytes(64_000, &g_arm),
        );
        apply_drain(&mut mux, &bridge.drain());
        assert!(mux.step(64_500).armed);

        // `record_bus_reset` + hot `g_ls_ok` + `g_arm` before `drain()` MUST disarm `mux`:
        bridge.record_bus_reset(RcWireProtocol::Ghst, 65_000);
        let mut g_hot_28 = [0u8; 28];
        g_hot_28[..14].copy_from_slice(&g_ls_ok);
        g_hot_28[14..28].copy_from_slice(&g_arm);
        let _ = bridge.record_step(
            RcWireProtocol::Ghst,
            &ghst_ep.ingest_rx_bytes(66_000, &g_hot_28),
        );
        let bus_reset_drain = bridge.drain();
        assert_eq!(
            bus_reset_drain.disconnect_snapshot.unwrap().protocol,
            RcWireProtocol::Ghst
        );
        assert_eq!(
            bus_reset_drain.disconnect_snapshot.unwrap().last_frame_us,
            65_000
        );
        apply_drain(&mut mux, &bus_reset_drain);
        assert!(!mux.step(66_500).armed);

        // Re-arm GHST across two drains, then feed 42-byte `[0x13 lq=0, 0x13 lq=99, 0x10 arm_high]` in ONE read:
        let _ = bridge.record_step(
            RcWireProtocol::Ghst,
            &ghst_ep.ingest_rx_bytes(68_000, &g_disarm),
        );
        apply_drain(&mut mux, &bridge.drain());
        let _ = bridge.record_step(
            RcWireProtocol::Ghst,
            &ghst_ep.ingest_rx_bytes(70_000, &g_arm),
        );
        apply_drain(&mut mux, &bridge.drain());
        assert!(mux.step(70_500).armed);

        let mut g_burst_42 = [0u8; 42];
        g_burst_42[..14].copy_from_slice(&g_ls_zero);
        g_burst_42[14..28].copy_from_slice(&g_ls_ok);
        g_burst_42[28..42].copy_from_slice(&g_arm);
        let g_step = ghst_ep.ingest_rx_bytes(72_000, &g_burst_42);
        assert!(g_step.saw_disconnect);
        assert!(g_step.latest_snapshot.is_some());
        let _ = bridge.record_step(RcWireProtocol::Ghst, &g_step);
        apply_drain(&mut mux, &bridge.drain());
        assert!(!mux.step(72_500).armed);
    }

    /// Faithful continuous-stream circular DMA ring model matching `embassy-stm32 0.6.0`
    /// `RingBufferedUartRx` (`eager_reads: None`) at `420,000` baud 8N1 (`10` bit times/byte):
    /// with zero UART idle gaps, the reader wakes ONLY when the DMA write index crosses the half
    /// (`RING_BYTES / 2`) or full (`RING_BYTES`) circular buffer boundary.
    fn measure_continuous_dma_override_latency_us<const RING_BYTES: usize>(
        start_phase: usize,
    ) -> (u64, u64) {
        let half = RING_BYTES / 2;
        assert!(half > 0 && RING_BYTES.is_multiple_of(2));

        let mut ls_wire = [0u8; CRSF_MAX_PACKET_LEN];
        let ls_slice = encode_link_statistics(&sample_crsf_stats(99), &mut ls_wire).unwrap();
        let mut rc_normal = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_normal_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, false, false), &mut rc_normal)
                .unwrap();
        let mut rc_override = [0u8; CRSF_MAX_PACKET_LEN];
        let rc_ovr_slice =
            encode_rc_channels(&crsf_channels(CRSF_TICKS_MIN, true, true), &mut rc_override)
                .unwrap();

        let mut ep = McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplexPc6Pc7);
        let mut bridge = RcPendingBridge::new();
        let mut mux = CommandMux::new();

        // Prime healthy link + clean disarm + active CompanionAutonomous at `t = 50_000 us`:
        let st_ls = ep.ingest_rx_bytes(48_000, ls_slice);
        let _ = bridge.record_step(RcWireProtocol::Crsf, &st_ls);
        let st_rc = ep.ingest_rx_bytes(49_000, rc_normal_slice);
        let _ = bridge.record_step(RcWireProtocol::Crsf, &st_rc);
        apply_drain(&mut mux, &bridge.drain());
        mux.update_companion_command(
            50_000,
            bbwire::CompanionCommand {
                seq: 1,
                timestamp_us: 50_000,
                mode: bbwire::CompanionMode::AutonomousVelocity {
                    vx_m_s: 2.0,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            },
        );
        assert_eq!(
            mux.step(50_000).authority,
            ControlAuthority::CompanionAutonomous
        );

        // Advance continuous stream padding (`0x00` non-sync idle filler bytes on wire without UART
        // idle frames) so the circular DMA write pointer sits at `start_phase % RING_BYTES` right
        // when the 26-byte `rc_ovr_slice` begins arriving at `override_start_us = 100_000`:
        let mut ring = [0u8; RING_BYTES];
        let mut write_pos = start_phase % RING_BYTES;
        let mut read_pos = write_pos;
        let mut unread = 0usize;

        let override_start_us: u64 = 100_000;
        let mut stream = [0u8; 320];
        let ovr_len = rc_ovr_slice.len();
        stream[..ovr_len].copy_from_slice(rc_ovr_slice);
        // Back-to-back continuous CRSF frames follow immediately with ZERO UART idle gap:
        let mut cursor = ovr_len;
        while cursor + rc_ovr_slice.len() <= stream.len() {
            stream[cursor..cursor + ovr_len].copy_from_slice(rc_ovr_slice);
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

            // `RingBufferedUartRx` (`eager_reads: None`) wakes ONLY on half/full DMA boundaries:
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
                    if bridge.record_step(RcWireProtocol::Crsf, &step) {
                        apply_drain(&mut mux, &bridge.drain());
                        let out = mux.step(byte_done_us);
                        if out.authority == ControlAuthority::DirectCrsfOverride {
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
    fn circular_dma_64b_ring_bounds_continuous_stream_wakeup_under_2ms_across_all_phases() {
        assert_eq!(RC_USART6_DMA_RING_BYTES, 64);

        // 1. Prove the independent oracle catches the old `256`-byte ring (`128`-byte = `3_048 us`
        //    half-transfer boundary) phased immediately after a DMA boundary (`phase = 0` or `128`):
        let (old_e2e_us, old_post_rx_us) = measure_continuous_dma_override_latency_us::<256>(0);
        assert!(
            old_e2e_us > 2_000,
            "oracle check: 256B ring must exceed 2_000 us at phase 0 (got {old_e2e_us} us)"
        );
        assert!(old_post_rx_us > 2_000);

        // 2. Verify `phase = 0` and `phase = 32` immediately after a DMA boundary (`32` bytes = `762 us`),
        //    AND verify ALL 64 phases `0..64` (including worst-case `phase = 7` / `39` where byte 25
        //    hits the `32`-byte boundary and byte 26 waits `31` bytes = `57` bytes = `1_358 us` total)
        //    stay well inside `< 2_000 us`!
        assert_eq!(
            measure_continuous_dma_override_latency_us::<RC_USART6_DMA_RING_BYTES>(0),
            (762, 142)
        );
        assert_eq!(
            measure_continuous_dma_override_latency_us::<RC_USART6_DMA_RING_BYTES>(32),
            (762, 142)
        );

        let mut max_e2e_us = 0_u64;
        let mut max_post_rx_us = 0_u64;
        for phase in 0..RC_USART6_DMA_RING_BYTES {
            let (e2e_us, post_rx_us) =
                measure_continuous_dma_override_latency_us::<RC_USART6_DMA_RING_BYTES>(phase);
            max_e2e_us = max_e2e_us.max(e2e_us);
            max_post_rx_us = max_post_rx_us.max(post_rx_us);
            assert!(
                e2e_us < 2_000,
                "phase {phase} exceeded 2_000 us budget: e2e={e2e_us} us"
            );
        }
        assert_eq!(max_e2e_us, 1_358);
        assert_eq!(max_post_rx_us, 738);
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
        assert_eq!(bad_step.latest_snapshot, None);
        let bridged_step = ep.ingest_rx_bytes(200_000, rc_slice);
        assert_eq!(
            bridged_step.latest_snapshot, None,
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
