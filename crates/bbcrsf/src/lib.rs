// SPDX-License-Identifier: Apache-2.0 OR MIT
//
// Provenance (test captures): Hardware CRSF UART capture vectors in `mod tests` are taken from
// Tier-1 permissive PX4-Autopilot (BSD-3-Clause).
// Upstream Repository: PX4/PX4-Autopilot
// Upstream Path:
//   - test_data/crsf_rc_channels.txt
// Upstream Commit:
//   - 1fb5353a6026b13282b281559142fa25395b1926 (Crossfire UART RC channel captures & decoded PWM)
//
// Copyright (c) 2018 PX4 Development Team. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name PX4 nor the names of its contributors may be used to
//    endorse or promote products derived from this software without specific
//    prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#![no_std]
#![forbid(unsafe_code)]

pub mod ghst;
pub mod parser;
pub mod rc_link;
pub mod telemetry;

pub use parser::{
    BATTERY_SENSOR_PAYLOAD_LEN, CrsfError, CrsfPacket, CrsfParser, GPS_PAYLOAD_LEN,
    LINK_STATISTICS_PAYLOAD_LEN, LinkStatistics, RC_CHANNELS_PAYLOAD_LEN, decode_packet,
    unpack_rc_channels,
};
pub use rc_link::{
    CRSF_LINK_STATS_TIMEOUT_US, CRSF_MAX_LINK_QUALITY, CRSF_RC_TIMEOUT_US, CrsfLinkTracker,
    McuRcEndpoint, RC_AUTO_SCAN_DWELL_US, RC_AUTO_UNLOCK_SILENCE_US, RcChannelMap,
    RcChannelMapError, RcMuxSnapshot, RcPhysicalBus, RcRxStep, RcWireProtocol,
};
pub use telemetry::{
    BatterySensor, EncodeError, FlightMode, GpsTelemetry, MAX_BATTERY_CAPACITY_MAH,
    MAX_FLIGHT_MODE_STR_LEN, encode_battery_sensor, encode_flight_mode, encode_gps,
    encode_link_statistics, encode_rc_channels, pack_rc_channels,
};

use crc::{CRC_8_DVB_S2, Crc};

const CRSF_CRC8: Crc<u8> = Crc::<u8>::new(&CRC_8_DVB_S2);

pub const CRSF_BAUDRATE: u32 = 420_000;
pub const CRSF_MAX_PACKET_LEN: usize = 64;
pub const CRSF_MIN_FRAME_LEN_FIELD: u8 = 2;
pub const CRSF_MAX_FRAME_LEN_FIELD: u8 = 62;

pub const CRSF_SYNC_BYTE: u8 = 0xC8;
pub const CRSF_ADDR_BROADCAST: u8 = 0x00;
pub const CRSF_ADDR_FLIGHT_CONTROLLER: u8 = 0xC8;
pub const CRSF_ADDR_RADIO_TRANSMITTER: u8 = 0xEA;
pub const CRSF_ADDR_CRSF_RECEIVER: u8 = 0xEC;
pub const CRSF_ADDR_CRSF_TRANSMITTER: u8 = 0xEE;

pub const PACKET_TYPE_GPS: u8 = 0x02;
pub const PACKET_TYPE_BATTERY_SENSOR: u8 = 0x08;
pub const PACKET_TYPE_LINK_STATISTICS: u8 = 0x14;
pub const PACKET_TYPE_RC_CHANNELS_PACKED: u8 = 0x16;
pub const PACKET_TYPE_FLIGHT_MODE: u8 = 0x21;

pub const CRSF_NUM_CHANNELS: usize = 16;
pub const CRSF_CHANNEL_MAX_RAW: u16 = 0x07FF;
pub const CRSF_TICKS_MIN: u16 = 172;
pub const CRSF_TICKS_MID: u16 = 992;
pub const CRSF_TICKS_MAX: u16 = 1811;
pub const CRSF_SWITCH_HIGH_TICKS: u16 = 1500;

/// Computes the CRSF DVB-S2 CRC-8 (`poly = 0xD5`, `init = 0x00`) over `bytes`.
pub const fn crsf_crc8(bytes: &[u8]) -> u8 {
    CRSF_CRC8.checksum(bytes)
}

/// Returns `true` if `byte` is a valid CRSF sync / destination device address
/// (`0x00` general-call broadcast, `0xC8`, `0xEA`, `0xEC`, or `0xEE`).
pub const fn is_valid_sync_addr(byte: u8) -> bool {
    matches!(
        byte,
        CRSF_ADDR_BROADCAST
            | CRSF_ADDR_FLIGHT_CONTROLLER
            | CRSF_ADDR_RADIO_TRANSMITTER
            | CRSF_ADDR_CRSF_RECEIVER
            | CRSF_ADDR_CRSF_TRANSMITTER
    )
}

/// Maps 11-bit CRSF channel ticks (`172..=1811`, center `992`) onto clamped bipolar `[-1.0, 1.0]`.
///
/// Accounts for the standard 1-tick CRSF span asymmetry (`992 - 172 = 820` below center vs
/// `1811 - 992 = 819` above center) so `172 -> -1.0`, `992 -> 0.0`, and `1811 -> +1.0` exact.
pub fn ticks_to_bipolar(ticks: u16) -> f32 {
    if ticks <= CRSF_TICKS_MID {
        ((f32::from(ticks) - f32::from(CRSF_TICKS_MID))
            / f32::from(CRSF_TICKS_MID - CRSF_TICKS_MIN))
        .clamp(-1.0, 0.0)
    } else {
        ((f32::from(ticks) - f32::from(CRSF_TICKS_MID))
            / f32::from(CRSF_TICKS_MAX - CRSF_TICKS_MID))
        .clamp(0.0, 1.0)
    }
}

/// Maps 11-bit CRSF channel ticks (`172..=1811`, center `992`) onto clamped unipolar `[0.0, 1.0]`,
/// preserving exact midpoint `992 -> 0.5`, minimum `172 -> 0.0`, and maximum `1811 -> 1.0`.
pub fn ticks_to_unipolar(ticks: u16) -> f32 {
    (0.5 * (ticks_to_bipolar(ticks) + 1.0)).clamp(0.0, 1.0)
}

/// Returns `true` when 11-bit RC switch ticks are at or above `threshold_ticks` (inclusive).
pub const fn ticks_to_switch_active(ticks: u16, threshold_ticks: u16) -> bool {
    ticks >= threshold_ticks
}

#[inline]
pub(crate) const fn is_fresh_age(now_us: u64, stamp_us: u64, timeout_us: u64) -> bool {
    matches!(now_us.checked_sub(stamp_us), Some(age_us) if age_us <= timeout_us)
}

/// Shared internal zero-allocation sliding-window DVB-S2 CRC-8 framing engine used by
/// [`CrsfParser`] (`64` bytes) and [`ghst::GhstParser`] (`18` bytes).
#[derive(Debug)]
pub(crate) struct SlidingFrameWindow<const MAX_LEN: usize> {
    buf: [u8; MAX_LEN],
    len: usize,
}

impl<const MAX_LEN: usize> SlidingFrameWindow<MAX_LEN> {
    pub(crate) const fn new() -> Self {
        Self {
            buf: [0u8; MAX_LEN],
            len: 0,
        }
    }

    pub(crate) fn reset(&mut self) {
        self.len = 0;
    }

    pub(crate) const fn buffered_len(&self) -> usize {
        self.len
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn push_byte<P, E>(
        &mut self,
        byte: u8,
        min_len_field: u8,
        max_len_field: u8,
        is_sync: fn(u8) -> bool,
        invalid_len: fn(u8) -> E,
        crc_mismatch: fn(u8, u8) -> E,
        is_unsupported: fn(&E) -> bool,
        decode_body: fn(u8, u8, &[u8]) -> Result<P, E>,
    ) -> Option<Result<P, E>> {
        if self.len == 0 && !is_sync(byte) {
            return None;
        }
        debug_assert!(self.len < MAX_LEN);
        self.buf[self.len] = byte;
        self.len += 1;
        self.poll(
            min_len_field,
            max_len_field,
            is_sync,
            invalid_len,
            crc_mismatch,
            is_unsupported,
            decode_body,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn poll<P, E>(
        &mut self,
        min_len_field: u8,
        max_len_field: u8,
        is_sync: fn(u8) -> bool,
        invalid_len: fn(u8) -> E,
        crc_mismatch: fn(u8, u8) -> E,
        is_unsupported: fn(&E) -> bool,
        decode_body: fn(u8, u8, &[u8]) -> Result<P, E>,
    ) -> Option<Result<P, E>> {
        self.strip_leading_non_sync(is_sync);
        if self.len < 2 {
            return None;
        }

        let frame_len = self.buf[1];
        if !(min_len_field..=max_len_field).contains(&frame_len) {
            self.consume_front(1);
            self.strip_leading_non_sync(is_sync);
            return Some(Err(invalid_len(frame_len)));
        }

        let total_len = usize::from(frame_len) + 2;
        if self.len < total_len {
            return None;
        }

        let expected = self.buf[total_len - 1];
        let computed = crsf_crc8(&self.buf[2..total_len - 1]);
        if computed != expected {
            self.consume_front(1);
            self.strip_leading_non_sync(is_sync);
            return Some(Err(crc_mismatch(expected, computed)));
        }

        match decode_body(self.buf[0], self.buf[2], &self.buf[3..total_len - 1]) {
            Ok(packet) => {
                self.consume_front(total_len);
                self.strip_leading_non_sync(is_sync);
                Some(Ok(packet))
            }
            Err(err) if is_unsupported(&err) => {
                // Valid CRC-8 on an unhandled packet type: consume the entire frame so interior
                // payload bytes cannot falsely match sync markers.
                self.consume_front(total_len);
                self.strip_leading_non_sync(is_sync);
                Some(Err(err))
            }
            Err(err) => {
                // Known packet type with mismatched payload length/schema (e.g. 1-in-256 CRC
                // collision on a false sync byte): slide 1 byte to preserve any real frame inside.
                self.consume_front(1);
                self.strip_leading_non_sync(is_sync);
                Some(Err(err))
            }
        }
    }

    fn strip_leading_non_sync(&mut self, is_sync: fn(u8) -> bool) {
        let mut idx = 0usize;
        while idx < self.len && !is_sync(self.buf[idx]) {
            idx += 1;
        }
        if idx > 0 {
            self.consume_front(idx);
        }
    }

    fn consume_front(&mut self, count: usize) {
        if count >= self.len {
            self.len = 0;
            return;
        }
        self.buf.copy_within(count..self.len, 0);
        self.len -= count;
    }
}

/// Shared explicit 3-state RC link readiness machine used by [`CrsfLinkTracker`] and
/// [`ghst::GhstLinkTracker`].
///
/// Unrepresentable combinations (channels ready without healthy link statistics, or a ready flag
/// disagreeing with whether a disconnect is owed to the consumer) are excluded by construction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LinkState<S> {
    /// No healthy link statistics established in the current connection window.
    WaitingForLinkStats { disconnect_owed: bool },
    /// Healthy link statistics (`1..=100`) established at `stats_us`; waiting for post-health
    /// required RC channels (`0x16` for CRSF, `0x10` `Ch 5–8` for GHST).
    LinkHealthyAwaitingChannels {
        stats: S,
        stats_us: u64,
        disconnect_owed: bool,
    },
    /// Both healthy link statistics and post-health required RC channels are fresh; consumer holds
    /// a healthy snapshot, so a disconnect is implicitly owed on loss or rollback.
    Ready {
        stats: S,
        stats_us: u64,
        channels_us: u64,
    },
}

impl<S: Copy> LinkState<S> {
    pub(crate) const fn new() -> Self {
        Self::WaitingForLinkStats {
            disconnect_owed: false,
        }
    }

    pub(crate) const fn is_ready(&self) -> bool {
        matches!(self, Self::Ready { .. })
    }

    pub(crate) const fn has_healthy_link(&self) -> bool {
        matches!(
            self,
            Self::LinkHealthyAwaitingChannels { .. } | Self::Ready { .. }
        )
    }

    pub(crate) const fn disconnect_owed(&self) -> bool {
        match *self {
            Self::WaitingForLinkStats { disconnect_owed }
            | Self::LinkHealthyAwaitingChannels {
                disconnect_owed, ..
            } => disconnect_owed,
            Self::Ready { .. } => true,
        }
    }

    pub(crate) const fn stats_us(&self) -> Option<u64> {
        match *self {
            Self::WaitingForLinkStats { .. } => None,
            Self::LinkHealthyAwaitingChannels { stats_us, .. } | Self::Ready { stats_us, .. } => {
                Some(stats_us)
            }
        }
    }

    pub(crate) const fn channels_us(&self) -> Option<u64> {
        match *self {
            Self::Ready { channels_us, .. } => Some(channels_us),
            Self::WaitingForLinkStats { .. } | Self::LinkHealthyAwaitingChannels { .. } => None,
        }
    }

    pub(crate) fn clear_readiness_preserving_disconnect(&mut self) {
        let disconnect_owed = self.disconnect_owed();
        *self = Self::WaitingForLinkStats { disconnect_owed };
    }

    pub(crate) fn clear_on_disconnect_emitted(&mut self) {
        *self = Self::WaitingForLinkStats {
            disconnect_owed: false,
        };
    }

    pub(crate) fn expire_if_stale(
        &mut self,
        now_us: u64,
        stats_timeout_us: u64,
        channels_timeout_us: u64,
    ) -> bool {
        let expired = match *self {
            Self::WaitingForLinkStats { .. } => false,
            Self::LinkHealthyAwaitingChannels { stats_us, .. } => {
                !is_fresh_age(now_us, stats_us, stats_timeout_us)
            }
            Self::Ready {
                stats_us,
                channels_us,
                ..
            } => {
                !is_fresh_age(now_us, stats_us, stats_timeout_us)
                    || !is_fresh_age(now_us, channels_us, channels_timeout_us)
            }
        };
        if expired {
            self.clear_readiness_preserving_disconnect();
        }
        expired
    }

    pub(crate) fn on_healthy_stats(&mut self, stats: S, now_us: u64) {
        *self = match *self {
            Self::WaitingForLinkStats { disconnect_owed }
            | Self::LinkHealthyAwaitingChannels {
                disconnect_owed, ..
            } => Self::LinkHealthyAwaitingChannels {
                stats,
                stats_us: now_us,
                disconnect_owed,
            },
            Self::Ready { channels_us, .. } => Self::Ready {
                stats,
                stats_us: now_us,
                channels_us,
            },
        };
    }

    pub(crate) fn on_channels(&mut self, now_us: u64) {
        if let Self::LinkHealthyAwaitingChannels {
            stats, stats_us, ..
        }
        | Self::Ready {
            stats, stats_us, ..
        } = *self
        {
            *self = Self::Ready {
                stats,
                stats_us,
                channels_us: now_us,
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Independent Golden Wire Packets (hand-verified & bit-level CRC-8 0xD5 oracle):
    const GOLDEN_RC_FRAME: [u8; 26] = [
        0xC8, 0x18, 0x16, 0xAC, 0x00, 0xDF, 0xC4, 0x59, 0x31, 0x71, 0xF0, 0x81, 0x0F, 0x7C, 0xE0,
        0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xDF,
    ];
    const GOLDEN_RC_BROADCAST_FRAME: [u8; 26] = [
        0x00, 0x18, 0x16, 0xAC, 0x00, 0xDF, 0xC4, 0x59, 0x31, 0x71, 0xF0, 0x81, 0x0F, 0x7C, 0xE0,
        0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xDF,
    ];
    const GOLDEN_RC_EXTENDED_FRAME: [u8; 27] = [
        0xC8, 0x19, 0x16, 0xAC, 0x00, 0xDF, 0xC4, 0x59, 0x31, 0x71, 0xF0, 0x81, 0x0F, 0x7C, 0xE0,
        0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xA5, 0x3D,
    ];
    const SHORT_RC_FRAME: [u8; 25] = [
        0xC8, 0x17, 0x16, 0xAC, 0x00, 0xDF, 0xC4, 0x59, 0x31, 0x71, 0xF0, 0x81, 0x0F, 0x7C, 0xE0,
        0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x44,
    ];
    const GOLDEN_LINK_STATS_FRAME: [u8; 14] = [
        0xC8, 0x0C, 0x14, 0x30, 0x34, 0x63, 0xFD, 0x01, 0x02, 0x03, 0x37, 0x62, 0x08, 0xBA,
    ];
    const GOLDEN_LINK_STATS_EXTENDED_FRAME: [u8; 16] = [
        0xC8, 0x0E, 0x14, 0x30, 0x34, 0x63, 0xFD, 0x01, 0x02, 0x03, 0x37, 0x62, 0x08, 0x11, 0x22,
        0x80,
    ];
    const SHORT_LINK_STATS_FRAME: [u8; 13] = [
        0xC8, 0x0B, 0x14, 0x30, 0x34, 0x63, 0xFD, 0x01, 0x02, 0x03, 0x37, 0x62, 0x63,
    ];
    const GOLDEN_BATTERY_FRAME: [u8; 12] = [
        0xC8, 0x0A, 0x08, 0x00, 0xA8, 0x00, 0x7D, 0x00, 0x09, 0x92, 0x4E, 0x54,
    ];
    const GOLDEN_GPS_FRAME: [u8; 19] = [
        0xC8, 0x11, 0x02, 0x16, 0x83, 0xFE, 0x08, 0xB7, 0x08, 0x48, 0x30, 0x00, 0x36, 0x46, 0x69,
        0x04, 0x12, 0x0E, 0x34,
    ];
    const GOLDEN_FLIGHT_MODE_FRAME: [u8; 13] = [
        0xC8, 0x0B, 0x21, 0x43, 0x52, 0x53, 0x46, 0x5F, 0x4F, 0x56, 0x52, 0x00, 0x26,
    ];

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation CRSF streaming decode, channel unpacking, and telemetry encoding
    #[test]
    fn golden_rc_channels_packed_decode_encode_and_normalization_parity() {
        let mut expected_channels = [CRSF_TICKS_MID; CRSF_NUM_CHANNELS];
        expected_channels[0] = CRSF_TICKS_MIN; // 172
        expected_channels[1] = CRSF_TICKS_MID; // 992
        expected_channels[2] = CRSF_TICKS_MAX; // 1811
        expected_channels[3] = CRSF_TICKS_MIN; // 172
        expected_channels[4] = CRSF_TICKS_MAX; // 1811

        for frame in [
            GOLDEN_RC_FRAME.as_slice(),
            GOLDEN_RC_BROADCAST_FRAME.as_slice(),
            GOLDEN_RC_EXTENDED_FRAME.as_slice(),
        ] {
            let mut parser = CrsfParser::new();
            let mut decoded = None;
            for (idx, &b) in frame.iter().enumerate() {
                let out = parser.push_byte(b);
                if idx < frame.len() - 1 {
                    assert_eq!(out, None);
                } else {
                    decoded = out;
                }
            }
            assert_eq!(decoded, Some(Ok(CrsfPacket::RcChannels(expected_channels))));
            assert_eq!(parser.buffered_len(), 0);
            assert_eq!(
                decode_packet(frame),
                Ok(CrsfPacket::RcChannels(expected_channels))
            );
        }

        // Short RC payload (21 bytes, CRC-valid) must fail InvalidPayload via both entry points
        assert_eq!(
            decode_packet(&SHORT_RC_FRAME),
            Err(CrsfError::InvalidPayload)
        );
        let mut short_parser = CrsfParser::new();
        let mut short_stream_res = None;
        for &b in &SHORT_RC_FRAME {
            if let Some(res) = short_parser.push_byte(b) {
                short_stream_res = Some(res);
            }
        }
        assert_eq!(short_stream_res, Some(Err(CrsfError::InvalidPayload)));

        let mut encoded_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let encoded = encode_rc_channels(&expected_channels, &mut encoded_buf).expect("encode rc");
        assert_eq!(encoded, &GOLDEN_RC_FRAME);

        // Exact <= 1e-5 boundary normalization checks + out-of-range clamping
        assert!((ticks_to_bipolar(172) - (-1.0)).abs() <= 1e-5);
        assert!((ticks_to_bipolar(992) - 0.0).abs() <= 1e-5);
        assert!((ticks_to_bipolar(1811) - 1.0).abs() <= 1e-5);
        assert_eq!(ticks_to_bipolar(0), -1.0);
        assert_eq!(ticks_to_bipolar(2047), 1.0);

        assert!((ticks_to_unipolar(172) - 0.0).abs() <= 1e-5);
        assert!((ticks_to_unipolar(992) - 0.5).abs() <= 1e-5);
        assert!((ticks_to_unipolar(1811) - 1.0).abs() <= 1e-5);
        assert_eq!(ticks_to_unipolar(0), 0.0);
        assert_eq!(ticks_to_unipolar(2047), 1.0);

        assert!(!ticks_to_switch_active(992, CRSF_SWITCH_HIGH_TICKS));
        assert!(!ticks_to_switch_active(1499, CRSF_SWITCH_HIGH_TICKS));
        assert!(ticks_to_switch_active(1500, CRSF_SWITCH_HIGH_TICKS));
        assert!(ticks_to_switch_active(1811, CRSF_SWITCH_HIGH_TICKS));
        assert!(!ticks_to_switch_active(1807, 1808));
        assert!(ticks_to_switch_active(1808, 1808));
        assert!(!ticks_to_switch_active(1808, 1811));
        assert!(ticks_to_switch_active(1811, 1811));
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation CRSF streaming decode, channel unpacking, and telemetry encoding
    #[test]
    fn px4_hardware_crsf_captures_decode_raw_ticks_and_match_pwm_oracle() {
        // Curated hardware UART captures from Tier-1 BSD-3-Clause PX4/PX4-Autopilot
        // `test_data/crsf_rc_channels.txt` (`1fb5353a6026b13282b281559142fa25395b1926`),
        // retaining captured chunk splits (`chunk_lens`), independently unpacked 11-bit raw ticks,
        // and PX4's `DECODED` PWM microsecond oracle (`src/lib/rc/crsf.cpp:244-255`, tolerance
        // `<= 10 us` per `src/lib/rc/rc_tests/RCTest.cpp:115`).
        struct Px4CrsfCapture {
            label: &'static str,
            wire: [u8; 26],
            chunk_lens: &'static [usize],
            expected_ticks: [u16; CRSF_NUM_CHANNELS],
            expected_px4_pwm_us: [u16; CRSF_NUM_CHANNELS],
        }

        const CAPTURES: [Px4CrsfCapture; 6] = [
            Px4CrsfCapture {
                label: "lines 5-6 single-read baseline",
                wire: [
                    0xC8, 0x18, 0x16, 0xAC, 0x00, 0x1F, 0xFA, 0xDA, 0x07, 0x3E, 0x56, 0xB0, 0x02,
                    0x7C, 0xAC, 0x00, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0x67,
                ],
                chunk_lens: &[26],
                expected_ticks: [
                    172, 992, 1000, 1005, 992, 172, 172, 992, 172, 992, 992, 992, 992, 992, 992,
                    992,
                ],
                expected_px4_pwm_us: [
                    988, 1500, 1505, 1508, 1500, 988, 988, 1500, 988, 1500, 1500, 1500, 1500, 1500,
                    1500, 1500,
                ],
            },
            Px4CrsfCapture {
                label: "lines 13-15 two-chunk split [20, 6]",
                wire: [
                    0xC8, 0x18, 0x16, 0xAC, 0x08, 0x1F, 0xFA, 0xDA, 0x07, 0x3E, 0x56, 0xB0, 0x02,
                    0x7C, 0xAC, 0x00, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xA5,
                ],
                chunk_lens: &[20, 6],
                expected_ticks: [
                    172, 993, 1000, 1005, 992, 172, 172, 992, 172, 992, 992, 992, 992, 992, 992,
                    992,
                ],
                expected_px4_pwm_us: [
                    988, 1500, 1505, 1508, 1500, 988, 988, 1500, 988, 1500, 1500, 1500, 1500, 1500,
                    1500, 1500,
                ],
            },
            Px4CrsfCapture {
                label: "lines 20-23 three-chunk split [1, 19, 6] starting with solo sync byte",
                wire: [
                    0xC8, 0x18, 0x16, 0xAC, 0x08, 0xDF, 0xFA, 0xD6, 0x07, 0x3E, 0x56, 0xB0, 0x02,
                    0x7C, 0xAC, 0x00, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xCA,
                ],
                chunk_lens: &[1, 19, 6],
                expected_ticks: [
                    172, 993, 1003, 1003, 992, 172, 172, 992, 172, 992, 992, 992, 992, 992, 992,
                    992,
                ],
                expected_px4_pwm_us: [
                    988, 1500, 1507, 1507, 1500, 988, 988, 1500, 988, 1500, 1500, 1500, 1500, 1500,
                    1500, 1500,
                ],
            },
            Px4CrsfCapture {
                label: "lines 3370-3371 ch0 high excursion (1809 ticks / 2010 us)",
                wire: [
                    0xC8, 0x18, 0x16, 0x11, 0x0F, 0x1F, 0xFC, 0xD0, 0x07, 0x3E, 0x56, 0xB0, 0x02,
                    0x7C, 0xAC, 0x00, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0x1F,
                ],
                chunk_lens: &[26],
                expected_ticks: [
                    1809, 993, 1008, 1000, 992, 172, 172, 992, 172, 992, 992, 992, 992, 992, 992,
                    992,
                ],
                expected_px4_pwm_us: [
                    2010, 1500, 1510, 1505, 1500, 988, 988, 1500, 988, 1500, 1500, 1500, 1500,
                    1500, 1500, 1500,
                ],
            },
            Px4CrsfCapture {
                label: "lines 2559-2561 split [23, 3] ch1 high + ch2 low excursion",
                wire: [
                    0xC8, 0x18, 0x16, 0xAC, 0x08, 0x72, 0x53, 0xD6, 0x07, 0x3E, 0x56, 0xB0, 0x02,
                    0x7C, 0xAC, 0x00, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xD6,
                ],
                chunk_lens: &[23, 3],
                expected_ticks: [
                    172, 1601, 333, 1003, 992, 172, 172, 992, 172, 992, 992, 992, 992, 992, 992,
                    992,
                ],
                expected_px4_pwm_us: [
                    988, 1880, 1088, 1507, 1500, 988, 988, 1500, 988, 1500, 1500, 1500, 1500, 1500,
                    1500, 1500,
                ],
            },
            Px4CrsfCapture {
                label: "lines 3988-3989 ch6 + ch7 high switches (1809 ticks / 2010 us)",
                wire: [
                    0xC8, 0x18, 0x16, 0xAC, 0x08, 0x1F, 0xFC, 0xD6, 0x07, 0x3E, 0x56, 0x44, 0x3C,
                    0xE2, 0xAC, 0x00, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xD5,
                ],
                chunk_lens: &[26],
                expected_ticks: [
                    172, 993, 1008, 1003, 992, 172, 1809, 1809, 172, 992, 992, 992, 992, 992, 992,
                    992,
                ],
                expected_px4_pwm_us: [
                    988, 1500, 1510, 1507, 1500, 988, 2010, 2010, 988, 1500, 1500, 1500, 1500,
                    1500, 1500, 1500,
                ],
            },
        ];

        // PX4 linear PWM scaling (`crsf.cpp:244-255`: [172, 1811] -> [988, 2012] us, truncated):
        let px4_scale = (2012.0_f32 - 988.0) / (1811.0 - 172.0);
        let px4_offset = 988.0_f32 - 172.0 * px4_scale;
        let mut parser = CrsfParser::new();

        for cap in &CAPTURES {
            // 1. Exact single-frame decode + encoder round-trip parity on captured hardware bytes:
            assert_eq!(
                decode_packet(&cap.wire),
                Ok(CrsfPacket::RcChannels(cap.expected_ticks)),
                "decode_packet mismatch on PX4 capture '{}'",
                cap.label
            );
            let mut reencoded = [0u8; CRSF_MAX_PACKET_LEN];
            assert_eq!(
                encode_rc_channels(&cap.expected_ticks, &mut reencoded).unwrap(),
                &cap.wire,
                "encode_rc_channels round-trip mismatch on PX4 capture '{}'",
                cap.label
            );

            // 2. Streaming CrsfParser decode across the exact captured UART chunk boundaries:
            let mut offset = 0usize;
            let mut decoded = None;
            for (chunk_idx, &len) in cap.chunk_lens.iter().enumerate() {
                let chunk = &cap.wire[offset..offset + len];
                offset += len;
                let is_last_chunk = chunk_idx + 1 == cap.chunk_lens.len();
                for (b_idx, &b) in chunk.iter().enumerate() {
                    let res = parser.push_byte(b);
                    if is_last_chunk && b_idx + 1 == chunk.len() {
                        decoded = res;
                    } else {
                        assert_eq!(
                            res, None,
                            "premature emit in PX4 capture '{}' chunk {chunk_idx} byte {b_idx}",
                            cap.label
                        );
                    }
                }
            }
            assert_eq!(offset, cap.wire.len());
            assert_eq!(
                decoded,
                Some(Ok(CrsfPacket::RcChannels(cap.expected_ticks))),
                "streaming CrsfParser mismatch on PX4 capture '{}'",
                cap.label
            );
            assert_eq!(parser.buffered_len(), 0);

            // 3. Independent PX4 DECODED PWM microsecond comparison (<= 10 us tolerance per
            //    PX4 RCTest.cpp:115), kept separate from clamped [-1, 1] / [0, 1] normalization:
            for (ch_idx, (&ticks, &exp_us)) in cap
                .expected_ticks
                .iter()
                .zip(cap.expected_px4_pwm_us.iter())
                .enumerate()
            {
                let scaled_us = (px4_scale * f32::from(ticks) + px4_offset) as u16;
                assert!(
                    scaled_us.abs_diff(exp_us) <= 10,
                    "PX4 capture '{}' ch {ch_idx}: ticks={ticks} scaled={scaled_us} us vs DECODED={exp_us} us",
                    cap.label
                );
            }
        }
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation CRSF streaming decode, channel unpacking, and telemetry encoding
    #[test]
    fn golden_telemetry_and_link_statistics_wire_literals_and_validation() {
        // 1. LINK_STATISTICS (0x14)
        let expected_ls = LinkStatistics {
            uplink_rssi_ant1: 48,
            uplink_rssi_ant2: 52,
            uplink_link_quality: 99,
            uplink_snr_db: -3,
            active_antenna: 1,
            rf_mode: 2,
            uplink_tx_power: 3,
            downlink_rssi: 55,
            downlink_link_quality: 98,
            downlink_snr_db: 8,
        };
        for ls_frame in [
            GOLDEN_LINK_STATS_FRAME.as_slice(),
            GOLDEN_LINK_STATS_EXTENDED_FRAME.as_slice(),
        ] {
            assert_eq!(
                decode_packet(ls_frame),
                Ok(CrsfPacket::LinkStatistics(expected_ls))
            );
            let mut ls_parser = CrsfParser::new();
            let mut ls_stream = None;
            for &b in ls_frame {
                if let Some(res) = ls_parser.push_byte(b) {
                    ls_stream = Some(res);
                }
            }
            assert_eq!(ls_stream, Some(Ok(CrsfPacket::LinkStatistics(expected_ls))));
            assert_eq!(ls_parser.buffered_len(), 0);
        }
        assert_eq!(
            decode_packet(&SHORT_LINK_STATS_FRAME),
            Err(CrsfError::InvalidPayload)
        );
        let mut short_ls_parser = CrsfParser::new();
        let mut short_ls_stream = None;
        for &b in &SHORT_LINK_STATS_FRAME {
            if let Some(res) = short_ls_parser.push_byte(b) {
                short_ls_stream = Some(res);
            }
        }
        assert_eq!(short_ls_stream, Some(Err(CrsfError::InvalidPayload)));

        let mut buf = [0u8; CRSF_MAX_PACKET_LEN];
        assert_eq!(
            encode_link_statistics(&expected_ls, &mut buf).unwrap(),
            &GOLDEN_LINK_STATS_FRAME
        );

        // 2. BATTERY_SENSOR (0x08)
        let bat = BatterySensor {
            voltage_dv: 168,
            current_da: 125,
            capacity_mah: 2_450,
            remaining_pct: 78,
        };
        assert_eq!(
            encode_battery_sensor(&bat, &mut buf).unwrap(),
            &GOLDEN_BATTERY_FRAME
        );
        assert_eq!(
            decode_packet(&GOLDEN_BATTERY_FRAME),
            Ok(CrsfPacket::BatterySensor(bat))
        );
        assert_eq!(
            encode_battery_sensor(
                &BatterySensor {
                    remaining_pct: 101,
                    ..bat
                },
                &mut buf
            ),
            Err(EncodeError::ValueOutOfRange)
        );

        // 3. GPS (0x02)
        let gps = GpsTelemetry {
            latitude_deg_e7: 377_749_000,
            longitude_deg_e7: -1_224_194_000,
            groundspeed_d_kmh: 54,
            heading_cdeg: 18_025,
            altitude_m: 42,
            satellites: 14,
        };
        assert_eq!(encode_gps(&gps, &mut buf).unwrap(), &GOLDEN_GPS_FRAME);
        assert_eq!(decode_packet(&GOLDEN_GPS_FRAME), Ok(CrsfPacket::Gps(gps)));
        assert_eq!(
            encode_gps(
                &GpsTelemetry {
                    altitude_m: -1_001,
                    ..gps
                },
                &mut buf
            ),
            Err(EncodeError::ValueOutOfRange)
        );

        // 4. FLIGHT_MODE (0x21)
        assert_eq!(
            encode_flight_mode("CRSF_OVR", &mut buf).unwrap(),
            &GOLDEN_FLIGHT_MODE_FRAME
        );
        let CrsfPacket::FlightMode(fm) = decode_packet(&GOLDEN_FLIGHT_MODE_FRAME).unwrap() else {
            panic!("expected FlightMode packet");
        };
        assert_eq!(fm.as_str(), "CRSF_OVR");
        assert_eq!(
            encode_flight_mode("BAD\0MODE", &mut buf),
            Err(EncodeError::InvalidFlightMode)
        );
        let mut tiny = [0u8; 4];
        assert_eq!(
            encode_battery_sensor(&bat, &mut tiny),
            Err(EncodeError::OutputBufferTooSmall)
        );
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation CRSF streaming decode, channel unpacking, and telemetry encoding
    #[test]
    fn bad_crc_trailing_bytes_and_false_sync_sliding_resync() {
        // Single-bit flips across the entire GOLDEN_RC_FRAME payload/type/crc must fail decode_packet
        for idx in 2..GOLDEN_RC_FRAME.len() {
            for bit in 0..8u8 {
                let mut corrupted = GOLDEN_RC_FRAME;
                corrupted[idx] ^= 1u8 << bit;
                assert!(
                    decode_packet(&corrupted).is_err(),
                    "corrupted byte {idx} bit {bit} must be rejected"
                );
            }
        }

        // Single-frame decode_packet must reject bytes outside the declared frame length,
        // both on standard frames and on frames carrying in-frame extension bytes.
        let mut trailing_std = [0u8; 27];
        trailing_std[..26].copy_from_slice(&GOLDEN_RC_FRAME);
        trailing_std[26] = 0xC8;
        assert_eq!(decode_packet(&trailing_std), Err(CrsfError::TrailingBytes));

        let mut trailing_ext = [0u8; 28];
        trailing_ext[..27].copy_from_slice(&GOLDEN_RC_EXTENDED_FRAME);
        trailing_ext[27] = 0x55;
        assert_eq!(decode_packet(&trailing_ext), Err(CrsfError::TrailingBytes));

        // Non-allowlisted sync bytes remain rejected
        let mut bad_sync = GOLDEN_RC_FRAME;
        bad_sync[0] = 0x01;
        assert_eq!(
            decode_packet(&bad_sync),
            Err(CrsfError::InvalidSyncByte(0x01))
        );

        // Stream resynchronization across:
        //  (a) mid-frame startup non-sync garbage `[0x55, 0xAA, 0x13]`
        //  (b) back-to-back false sync `[0xC8]` (`0xC8` as length = 200 -> InvalidFrameLength) + `GOLDEN_LINK_STATS_EXTENDED_FRAME`
        //  (c) false sync with plausible length `[0xC8, 0x18, 0x99]` immediately preceding `GOLDEN_RC_BROADCAST_FRAME`
        //  (d) long 64-byte false sync `[0xC8, 0x3E, ...]` wrapping `GOLDEN_BATTERY_FRAME` inside it!
        let mut stream = [0u8; 256];
        let mut n = 0usize;

        stream[n..n + 3].copy_from_slice(&[0x55, 0xAA, 0x13]);
        n += 3;

        stream[n] = 0xC8;
        n += 1;
        stream[n..n + GOLDEN_LINK_STATS_EXTENDED_FRAME.len()]
            .copy_from_slice(&GOLDEN_LINK_STATS_EXTENDED_FRAME);
        n += GOLDEN_LINK_STATS_EXTENDED_FRAME.len();

        stream[n..n + 3].copy_from_slice(&[0xC8, 0x18, 0x99]);
        n += 3;
        stream[n..n + GOLDEN_RC_BROADCAST_FRAME.len()].copy_from_slice(&GOLDEN_RC_BROADCAST_FRAME);
        n += GOLDEN_RC_BROADCAST_FRAME.len();

        stream[n..n + 2].copy_from_slice(&[0xC8, 0x3E]);
        n += 2;
        stream[n..n + GOLDEN_BATTERY_FRAME.len()].copy_from_slice(&GOLDEN_BATTERY_FRAME);
        n += GOLDEN_BATTERY_FRAME.len();
        let pad_len = 62 - GOLDEN_BATTERY_FRAME.len();
        for b in &mut stream[n..n + pad_len] {
            *b = 0x55;
        }
        n += pad_len;

        let mut parser = CrsfParser::new();
        let mut good_packets = [None; 3];
        let mut good_count = 0usize;
        let mut err_count = 0usize;

        for &b in &stream[..n] {
            let mut next = parser.push_byte(b);
            while let Some(res) = next {
                match res {
                    Ok(pkt) => {
                        good_packets[good_count] = Some(pkt);
                        good_count += 1;
                    }
                    Err(_) => {
                        err_count += 1;
                    }
                }
                next = parser.poll();
            }
        }

        assert_eq!(err_count, 3);
        assert_eq!(good_count, 3);
        assert!(matches!(
            good_packets[0],
            Some(CrsfPacket::LinkStatistics(_))
        ));
        assert!(matches!(good_packets[1], Some(CrsfPacket::RcChannels(_))));
        assert!(matches!(
            good_packets[2],
            Some(CrsfPacket::BatterySensor(_))
        ));
    }

    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Zero-allocation CRSF streaming decode, channel unpacking, and telemetry encoding
    #[test]
    fn deterministic_prng_channel_roundtrip_and_adversarial_stream_never_panics() {
        let mut state: u64 = 0x9E37_79B9_7F4A_7C15;
        let mut next_u64 = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        };

        let mut parser = CrsfParser::new();
        for round in 0..128usize {
            let mut ch = [0u16; CRSF_NUM_CHANNELS];
            for slot in &mut ch {
                *slot = (next_u64() as u16) & CRSF_CHANNEL_MAX_RAW;
            }

            // Inject 0..5 random noise bytes (including occasional sync bytes) before valid frame
            let noise_len = round % 6;
            for _ in 0..noise_len {
                let mut next = parser.push_byte(next_u64() as u8);
                while next.is_some() {
                    next = parser.poll();
                }
            }

            let mut wire = [0u8; CRSF_MAX_PACKET_LEN];
            let len = encode_rc_channels(&ch, &mut wire).unwrap().len();
            if round % 2 == 1 {
                wire[0] = CRSF_ADDR_BROADCAST;
            }
            let encoded = &wire[..len];
            let mut recovered = None;
            for &b in encoded {
                let mut next = parser.push_byte(b);
                while let Some(res) = next {
                    if let Ok(CrsfPacket::RcChannels(decoded_ch)) = res {
                        recovered = Some(decoded_ch);
                    }
                    next = parser.poll();
                }
            }
            // Even if random noise contained a valid sync header extending into `encoded`, draining a
            // trailing pad of non-sync bytes (`0x01`) guarantees the sliding window unwinds and recovers `ch`.
            if recovered.is_none() {
                for _ in 0..CRSF_MAX_PACKET_LEN {
                    let mut next = parser.push_byte(0x01);
                    while let Some(res) = next {
                        if let Ok(CrsfPacket::RcChannels(decoded_ch)) = res {
                            recovered = Some(decoded_ch);
                        }
                        next = parser.poll();
                    }
                }
            }
            assert_eq!(
                recovered,
                Some(ch),
                "round {round}: failed to recover RC channels"
            );
        }
    }
}
