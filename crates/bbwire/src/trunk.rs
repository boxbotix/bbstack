// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]`, zero-allocation MCU wire trunk responder state machine.
//!
//! Shared between bare-metal `firmware/bbpilot` (`ARK FPV` `UART7` `RTS`/`CTS` DMA trunk) and
//! deterministic host `tokio::io::duplex` loopback harnesses (`crates/bbnav`) so byte-stream
//! framing, hardware UART error poisoning, `crc_error_count` accounting, and priority `Pong`
//! (`t2_mcu_rx_us` / `t3_mcu_tx_us`) serialization share a single mutation-verified implementation.

use crate::frame::{DecodeError, EncodeError, FrameDecoder, MAX_WIRE_FRAME_LEN, encode_frame};
use crate::{CompanionCommand, McuTelemetry, PingFrame, PongFrame, WireEnvelope, WireFrame};

/// Default board-to-board trunk baud rate (`921,600` bps).
///
/// On `STM32H743` (`120 MHz` `APB1`), `120_000_000 / 130 = 923,076.9` bps (`+0.16%` baud error),
/// portable out-of-the-box across `ARK Just A Pi` (`/dev/ttyAMA3`), `ARK Just A Jetson`
/// (`/dev/ttyTHS*`), and POSIX USB-UART bench adapters.
pub const DEFAULT_TRUNK_BAUD: u32 = 921_600;

/// Minimum supported companion trunk baud rate (`921,600` bps).
pub const MIN_TRUNK_BAUD: u32 = 921_600;

/// Maximum supported companion trunk baud rate (`3,000,000` bps; exact `/40` divider on `120 MHz` `APB1`).
pub const MAX_TRUNK_BAUD: u32 = 3_000_000;

/// Default bounded capacity of in-flight `Ping` observations awaiting `Pong` TX dispatch.
pub const DEFAULT_PENDING_PONGS: usize = 8;

/// Validates that `baud` lies within `[MIN_TRUNK_BAUD, MAX_TRUNK_BAUD]` (`921_600..=3_000_000`).
#[inline]
#[must_use]
pub const fn is_valid_trunk_baud(baud: u32) -> bool {
    baud >= MIN_TRUNK_BAUD && baud <= MAX_TRUNK_BAUD
}

/// Summary of a single byte chunk ingested by [`McuTrunkEndpoint::ingest_rx_bytes`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TrunkRxStep {
    /// Latest valid [`CompanionCommand`] decoded during this chunk, stamped with `(rx_mcu_us, cmd)`.
    pub latest_command: Option<(u64, CompanionCommand)>,
    /// Monotonic MCU RX timestamp (`rx_mcu_us`) of the latest valid companion frame (`Ping`,
    /// `CompanionCommand`, `LinkStatus`, etc.) observed in this chunk.
    pub latest_heartbeat_mcu_us: Option<u64>,
    /// Number of valid `WireEnvelope` frames decoded in this chunk.
    pub valid_frames: u32,
    /// Number of `Ping` frames queued for priority `Pong` reply in this chunk.
    pub pongs_queued: u32,
    /// Number of corrupted, overflowed, empty, or poisoned frames rejected in this chunk.
    pub decode_errors: u32,
}

/// Captured `Ping` observation awaiting `Pong` serialization at actual TX dispatch time (`t3`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PendingPongSlot {
    ping_seq: u32,
    t1_companion_tx_us: u64,
    t2_mcu_rx_us: u64,
}

/// Zero-allocation `#![no_std]` MCU companion-trunk state machine.
///
/// Responsibilities:
/// 1. Decodes arbitrary COBS byte chunks stamped with `rx_mcu_us` (`t2_mcu_rx_us`).
/// 2. Poisons any in-progress un-delimited frame upon [`Self::note_hardware_rx_error`] (`Overrun`,
///    `Framing`, `Noise`) until the next `0x00` delimiter so pre-error and post-error half-frames
///    can never splice together.
/// 3. Tracks cumulative wire/CRC/transport errors (`crc_error_count`) and valid RX frames (`rx_frames_ok`).
/// 4. Buffers up to `MAX_PONGS` `Ping` observations (overwriting oldest if companion floods while
///    `CTS` holds TX) and prioritizes `Pong` encoding ahead of `McuTelemetry`, stamping
///    `t3_mcu_tx_us` at actual TX serialization time.
#[derive(Debug)]
pub struct McuTrunkEndpoint<const MAX_PONGS: usize = DEFAULT_PENDING_PONGS> {
    decoder: FrameDecoder<MAX_WIRE_FRAME_LEN>,
    poisoned_until_delimiter: bool,
    pending_pongs: [Option<PendingPongSlot>; MAX_PONGS],
    pong_head: usize,
    pong_len: usize,
    tx_seq: u32,
    rx_frames_ok: u32,
    crc_error_count: u32,
    rx_overflows: u32,
}

impl Default for McuTrunkEndpoint<DEFAULT_PENDING_PONGS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_PONGS: usize> McuTrunkEndpoint<MAX_PONGS> {
    #[must_use]
    pub const fn new() -> Self {
        const {
            assert!(MAX_PONGS > 0, "MAX_PONGS must be >= 1");
        }
        Self {
            decoder: FrameDecoder::new(),
            poisoned_until_delimiter: false,
            pending_pongs: [None; MAX_PONGS],
            pong_head: 0,
            pong_len: 0,
            tx_seq: 0,
            rx_frames_ok: 0,
            crc_error_count: 0,
            rx_overflows: 0,
        }
    }

    /// Resets decoder state, pending `Pong` queue, and counters.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Cumulative valid wire frames decoded since boot/reset.
    #[inline]
    #[must_use]
    pub const fn rx_frames_ok(&self) -> u32 {
        self.rx_frames_ok
    }

    /// Cumulative COBS/CRC-32C/version/overflow and hardware UART RX errors since boot/reset.
    #[inline]
    #[must_use]
    pub const fn crc_error_count(&self) -> u32 {
        self.crc_error_count
    }

    /// Cumulative oversized COBS bursts (`DecodeError::FrameOverflow`) since boot/reset.
    #[inline]
    #[must_use]
    pub const fn rx_overflows(&self) -> u32 {
        self.rx_overflows
    }

    /// Number of queued `Ping` observations awaiting `Pong` TX serialization.
    #[inline]
    #[must_use]
    pub const fn pending_pong_count(&self) -> usize {
        self.pong_len
    }

    /// Returns `true` when at least one `Ping` awaits `Pong` transmission.
    #[inline]
    #[must_use]
    pub const fn has_pending_pong(&self) -> bool {
        self.pong_len > 0
    }

    /// Last outbound `WireEnvelope::seq` emitted by [`Self::encode_next_pong`] or
    /// [`Self::encode_telemetry`].
    #[inline]
    #[must_use]
    pub const fn last_tx_seq(&self) -> u32 {
        self.tx_seq
    }

    /// Records a hardware UART RX transport error (`Overrun`, `Framing`, `Noise`, `Parity`).
    ///
    /// Increments `crc_error_count` immediately, resets partial decoder bytes, and discards all
    /// subsequent non-delimiter bytes until the next `0x00` frame boundary so dropped interior
    /// bytes can never splice two partial frames together.
    pub fn note_hardware_rx_error(&mut self) {
        self.decoder.reset();
        self.poisoned_until_delimiter = true;
        self.crc_error_count = self.crc_error_count.saturating_add(1);
    }

    /// Feeds a received UART byte slice stamped with monotonic MCU receive time `rx_mcu_us`.
    pub fn ingest_rx_bytes(&mut self, rx_mcu_us: u64, bytes: &[u8]) -> TrunkRxStep {
        let mut step = TrunkRxStep::default();

        for &byte in bytes {
            if self.poisoned_until_delimiter {
                if byte == 0x00 {
                    self.poisoned_until_delimiter = false;
                }
                continue;
            }

            let Some(outcome) = self.decoder.push_byte(byte) else {
                continue;
            };

            match outcome {
                Ok(env) => {
                    self.rx_frames_ok = self.rx_frames_ok.saturating_add(1);
                    step.valid_frames = step.valid_frames.saturating_add(1);
                    step.latest_heartbeat_mcu_us = Some(rx_mcu_us);

                    match env.frame {
                        WireFrame::Ping(PingFrame {
                            ping_seq,
                            t1_companion_tx_us,
                        }) => {
                            self.push_pending_pong(PendingPongSlot {
                                ping_seq,
                                t1_companion_tx_us,
                                t2_mcu_rx_us: rx_mcu_us,
                            });
                            step.pongs_queued = step.pongs_queued.saturating_add(1);
                        }
                        WireFrame::CompanionCommand(cmd) => {
                            step.latest_command = Some((rx_mcu_us, cmd));
                        }
                        WireFrame::LinkStatus(_)
                        | WireFrame::McuTelemetry(_)
                        | WireFrame::Pong(_) => {}
                    }
                }
                Err(err) => {
                    if matches!(err, DecodeError::FrameOverflow) {
                        self.rx_overflows = self.rx_overflows.saturating_add(1);
                    }
                    self.crc_error_count = self.crc_error_count.saturating_add(1);
                    step.decode_errors = step.decode_errors.saturating_add(1);
                }
            }
        }

        step
    }

    fn push_pending_pong(&mut self, slot: PendingPongSlot) {
        if self.pong_len < MAX_PONGS {
            let tail = (self.pong_head + self.pong_len) % MAX_PONGS;
            self.pending_pongs[tail] = Some(slot);
            self.pong_len += 1;
        } else {
            // Bounded ring full (e.g. prolonged CTS stall while Ping arrives): overwrite oldest
            // so the freshest Ping observation responds first once CTS clears.
            self.pending_pongs[self.pong_head] = Some(slot);
            self.pong_head = (self.pong_head + 1) % MAX_PONGS;
        }
    }

    fn pop_pending_pong(&mut self) -> Option<PendingPongSlot> {
        if self.pong_len == 0 {
            return None;
        }
        let slot = self.pending_pongs[self.pong_head].take();
        self.pong_head = (self.pong_head + 1) % MAX_PONGS;
        self.pong_len -= 1;
        slot
    }

    /// Pops the oldest queued `Ping` observation (if any) and encodes a COBS-delimited `Pong`
    /// stamped with `t3_mcu_tx_us = tx_mcu_us.max(t2_mcu_rx_us)` into `out`.
    pub fn encode_next_pong<'a>(
        &mut self,
        tx_mcu_us: u64,
        out: &'a mut [u8],
    ) -> Result<Option<&'a [u8]>, EncodeError> {
        let Some(slot) = self.pending_pongs[self.pong_head] else {
            return Ok(None);
        };
        let t3_mcu_tx_us = tx_mcu_us.max(slot.t2_mcu_rx_us);
        let next_seq = self.tx_seq.wrapping_add(1);
        let env = WireEnvelope::new(
            next_seq,
            t3_mcu_tx_us,
            WireFrame::Pong(PongFrame {
                ping_seq: slot.ping_seq,
                t1_companion_tx_us: slot.t1_companion_tx_us,
                t2_mcu_rx_us: slot.t2_mcu_rx_us,
                t3_mcu_tx_us,
            }),
        );
        let wire = encode_frame(&env, out)?;
        let _ = self.pop_pending_pong();
        self.tx_seq = next_seq;
        Ok(Some(wire))
    }

    /// Encodes a `McuTelemetry` frame into `out`, stamping `crc_error_count` with the latest
    /// cumulative [`Self::crc_error_count`] (or whichever of `telemetry.crc_error_count` and
    /// `self.crc_error_count` is higher if additional external RC errors were merged).
    pub fn encode_telemetry<'a>(
        &mut self,
        mut telemetry: McuTelemetry,
        out: &'a mut [u8],
    ) -> Result<&'a [u8], EncodeError> {
        telemetry.crc_error_count = telemetry.crc_error_count.max(self.crc_error_count);
        let next_seq = self.tx_seq.wrapping_add(1);
        let env = WireEnvelope::new(
            next_seq,
            telemetry.uptime_us,
            WireFrame::McuTelemetry(telemetry),
        );
        let wire = encode_frame(&env, out)?;
        self.tx_seq = next_seq;
        Ok(wire)
    }

    /// Encodes the next highest-priority outbound frame (`Pong` strictly ahead of `telemetry`)
    /// into `out`.
    pub fn encode_next_outbound<'a>(
        &mut self,
        tx_mcu_us: u64,
        pending_telemetry: Option<McuTelemetry>,
        out: &'a mut [u8],
    ) -> Result<(Option<&'a [u8]>, bool), EncodeError> {
        if self.has_pending_pong() {
            let wire = self.encode_next_pong(tx_mcu_us, out)?;
            return Ok((wire, false));
        }
        if let Some(telem) = pending_telemetry {
            let wire = self.encode_telemetry(telem, out)?;
            return Ok((Some(wire), true));
        }
        Ok((None, false))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::decode_frame;
    use crate::{CompanionMode, ControlAuthority, LinkStatus, VehicleDomain};

    fn sample_telemetry(uptime_us: u64, crc_error_count: u32) -> McuTelemetry {
        McuTelemetry {
            uptime_us,
            domain: VehicleDomain::Quadcopter,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            body_rates_rad_s: [0.01, -0.02, 0.03],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_050,
            failsafe_count: 0,
            crc_error_count,
        }
    }

    // spec: wire-link / Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn trunk_baud_validator_enforces_exact_inclusive_bounds() {
        assert!(!is_valid_trunk_baud(0));
        assert!(!is_valid_trunk_baud(115_200));
        assert!(!is_valid_trunk_baud(MIN_TRUNK_BAUD - 1));
        assert!(is_valid_trunk_baud(MIN_TRUNK_BAUD));
        assert!(is_valid_trunk_baud(DEFAULT_TRUNK_BAUD));
        assert!(is_valid_trunk_baud(1_000_000));
        assert!(is_valid_trunk_baud(2_000_000));
        assert!(is_valid_trunk_baud(MAX_TRUNK_BAUD));
        assert!(!is_valid_trunk_baud(MAX_TRUNK_BAUD + 1));
        assert!(!is_valid_trunk_baud(u32::MAX));
    }

    // spec: wire-link / Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn hardware_rx_error_poisons_spliced_half_frames_and_recovers_on_next_delimiter() {
        let mut ep = McuTrunkEndpoint::<4>::new();
        assert_eq!(ep.rx_frames_ok(), 0);
        assert_eq!(ep.crc_error_count(), 0);
        assert_eq!(ep.rx_overflows(), 0);
        assert_eq!(ep.pending_pong_count(), 0);
        assert!(!ep.has_pending_pong());
        assert_eq!(ep.last_tx_seq(), 0);

        let cmd_a = CompanionCommand {
            seq: 11,
            timestamp_us: 500_000,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 1.5,
                vy_m_s: -0.25,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.2,
            },
        };
        let cmd_b = CompanionCommand {
            seq: 12,
            timestamp_us: 520_000,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 0.75,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: -0.1,
            },
        };
        let ping = PingFrame {
            ping_seq: 42,
            t1_companion_tx_us: 100_000,
        };

        let mut buf_a = [0u8; MAX_WIRE_FRAME_LEN];
        let mut buf_b = [0u8; MAX_WIRE_FRAME_LEN];
        let mut buf_p = [0u8; MAX_WIRE_FRAME_LEN];
        let wire_a = encode_frame(
            &WireEnvelope::new(1, 500_000, WireFrame::CompanionCommand(cmd_a)),
            &mut buf_a,
        )
        .unwrap();
        let wire_b = encode_frame(
            &WireEnvelope::new(2, 520_000, WireFrame::CompanionCommand(cmd_b)),
            &mut buf_b,
        )
        .unwrap();
        let wire_p = encode_frame(
            &WireEnvelope::new(3, 100_000, WireFrame::Ping(ping)),
            &mut buf_p,
        )
        .unwrap();

        // 1. Feed first half of wire_a, then inject a simulated UART Overrun before its 0x00,
        //    then feed the second half of wire_a (including its trailing 0x00).
        //    Wrong behavior caught: if `note_hardware_rx_error` only reset `decoder` without
        //    poisoning until `0x00` (or if it failed to clear `decoder`), either the trailing tail
        //    would trigger a second spurious decode error or splice with `wire_a`'s prefix!
        let split = wire_a.len() / 2;
        let s1 = ep.ingest_rx_bytes(600_100, &wire_a[..split]);
        assert_eq!(s1, TrunkRxStep::default());

        ep.note_hardware_rx_error();
        assert_eq!(ep.crc_error_count(), 1);

        // Even feeding the COMPLETE `wire_p` bytes WITHOUT a preceding `0x00` must be discarded
        // up through its terminating `0x00` because the stream is poisoned until the first `0x00`!
        let poisoned_tail = ep.ingest_rx_bytes(600_150, wire_p);
        assert_eq!(poisoned_tail, TrunkRxStep::default());
        assert_eq!(ep.crc_error_count(), 1);
        assert_eq!(ep.rx_frames_ok(), 0);
        assert!(!ep.has_pending_pong());

        // 2. Now that `wire_p`'s `0x00` cleared the poison state, fragmented `wire_p` + corrupted
        //    frame + `wire_b` must decode `wire_p` and `wire_b` while counting the CRC error once.
        let mut corrupted = [0u8; MAX_WIRE_FRAME_LEN];
        corrupted[..wire_a.len()].copy_from_slice(wire_a);
        corrupted[2] ^= 0x01;
        if corrupted[2] == 0x00 {
            corrupted[2] = 0x7F;
        }
        let corrupt_slice = &corrupted[..wire_a.len()];

        for (idx, chunk) in wire_p.chunks(3).enumerate() {
            let rx_t = 610_000 + (idx as u64) * 10;
            let step = ep.ingest_rx_bytes(rx_t, chunk);
            if idx + 1 < wire_p.chunks(3).len() {
                assert_eq!(step.valid_frames, 0);
            } else {
                assert_eq!(step.valid_frames, 1);
                assert_eq!(step.pongs_queued, 1);
                assert_eq!(step.latest_heartbeat_mcu_us, Some(rx_t));
            }
        }
        let expected_t2 = 610_000 + ((wire_p.chunks(3).len() - 1) as u64) * 10;

        let bad_step = ep.ingest_rx_bytes(615_000, corrupt_slice);
        assert_eq!(bad_step.decode_errors, 1);
        assert_eq!(bad_step.valid_frames, 0);
        assert_eq!(bad_step.latest_command, None);
        assert_eq!(ep.crc_error_count(), 2);

        let good_step = ep.ingest_rx_bytes(620_000, wire_b);
        assert_eq!(good_step.valid_frames, 1);
        assert_eq!(good_step.latest_command, Some((620_000, cmd_b)));
        assert_eq!(good_step.latest_heartbeat_mcu_us, Some(620_000));
        assert_eq!(ep.rx_frames_ok(), 2);

        // 3. `encode_next_outbound` MUST emit `Pong` BEFORE `McuTelemetry`, stamping exact `t2` & `t3`.
        let telem = sample_telemetry(620_500, 0);
        let mut out = [0u8; MAX_WIRE_FRAME_LEN];
        let (first_wire, used_telem_1) = ep
            .encode_next_outbound(620_550, Some(telem), &mut out)
            .expect("encode pong first");
        assert!(!used_telem_1);
        let decoded_pong = decode_frame(first_wire.expect("pong bytes")).expect("decode pong");
        assert_eq!(decoded_pong.seq, 1);
        assert_eq!(decoded_pong.timestamp_us, 620_550);
        assert_eq!(
            decoded_pong.frame,
            WireFrame::Pong(PongFrame {
                ping_seq: 42,
                t1_companion_tx_us: 100_000,
                t2_mcu_rx_us: expected_t2,
                t3_mcu_tx_us: 620_550,
            })
        );
        assert!(!ep.has_pending_pong());
        assert_eq!(ep.last_tx_seq(), 1);

        // 4. Next `encode_next_outbound` emits `McuTelemetry` with merged `crc_error_count == 2`.
        let (second_wire, used_telem_2) = ep
            .encode_next_outbound(620_600, Some(telem), &mut out)
            .expect("encode telemetry second");
        assert!(used_telem_2);
        let decoded_telem = decode_frame(second_wire.expect("telem bytes")).expect("decode telem");
        assert_eq!(decoded_telem.seq, 2);
        assert_eq!(decoded_telem.timestamp_us, 620_500);
        match decoded_telem.frame {
            WireFrame::McuTelemetry(t) => {
                assert_eq!(t.crc_error_count, 2);
                assert_eq!(t.uptime_us, 620_500);
            }
            other => panic!("expected McuTelemetry, got {other:?}"),
        }
        assert_eq!(ep.last_tx_seq(), 2);

        // 5. With neither pending Pong nor pending telemetry, `encode_next_outbound` returns `(None, false)`.
        assert_eq!(
            ep.encode_next_outbound(621_000, None, &mut out),
            Ok((None, false))
        );
    }

    // spec: wire-link / Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn pong_ring_saturation_clamps_t3_preserve_on_tiny_buffer_and_tracks_overflows() {
        let mut ep = McuTrunkEndpoint::<2>::new();

        // Enqueue 3 Pings into a capacity-2 ring: seq 1 should be evicted, leaving seq 2 then seq 3.
        for seq in 1..=3u32 {
            let mut pbuf = [0u8; MAX_WIRE_FRAME_LEN];
            let wire = encode_frame(
                &WireEnvelope::new(
                    seq,
                    u64::from(seq) * 1_000,
                    WireFrame::Ping(PingFrame {
                        ping_seq: seq,
                        t1_companion_tx_us: u64::from(seq) * 1_000,
                    }),
                ),
                &mut pbuf,
            )
            .unwrap();
            let step = ep.ingest_rx_bytes(u64::from(seq) * 10_000, wire);
            assert_eq!(step.pongs_queued, 1);
        }
        assert_eq!(ep.pending_pong_count(), 2);

        // Undersized output buffer must NOT drop the queued Pong or advance `tx_seq`!
        let mut tiny = [0u8; 4];
        assert_eq!(
            ep.encode_next_pong(25_000, &mut tiny),
            Err(EncodeError::OutputBufferTooSmall)
        );
        assert_eq!(ep.pending_pong_count(), 2);
        assert_eq!(ep.last_tx_seq(), 0);

        // If caller passes `tx_mcu_us < t2_mcu_rx_us`, `t3_mcu_tx_us` clamps to `t2_mcu_rx_us` (`20_000`).
        let mut out = [0u8; MAX_WIRE_FRAME_LEN];
        let p2_wire = ep.encode_next_pong(19_500, &mut out).unwrap().unwrap();
        let p2 = decode_frame(p2_wire).unwrap();
        assert_eq!(
            p2.frame,
            WireFrame::Pong(PongFrame {
                ping_seq: 2,
                t1_companion_tx_us: 2_000,
                t2_mcu_rx_us: 20_000,
                t3_mcu_tx_us: 20_000,
            })
        );
        assert_eq!(ep.pending_pong_count(), 1);

        let p3_wire = ep.encode_next_pong(30_045, &mut out).unwrap().unwrap();
        let p3 = decode_frame(p3_wire).unwrap();
        assert_eq!(
            p3.frame,
            WireFrame::Pong(PongFrame {
                ping_seq: 3,
                t1_companion_tx_us: 3_000,
                t2_mcu_rx_us: 30_000,
                t3_mcu_tx_us: 30_045,
            })
        );
        assert_eq!(ep.pending_pong_count(), 0);
        assert_eq!(ep.encode_next_pong(31_000, &mut out), Ok(None));

        // Oversized burst (> 256 non-zero bytes) increments both `rx_overflows` and `crc_error_count`.
        let burst = [0x42u8; MAX_WIRE_FRAME_LEN + 16];
        assert_eq!(ep.ingest_rx_bytes(40_000, &burst), TrunkRxStep::default());
        let delim_step = ep.ingest_rx_bytes(40_010, &[0x00]);
        assert_eq!(delim_step.decode_errors, 1);
        assert_eq!(ep.rx_overflows(), 1);
        assert_eq!(ep.crc_error_count(), 1);

        // External higher `crc_error_count` passed in telemetry (e.g. merged RC CRC errors) is preserved.
        let merged_wire = ep
            .encode_telemetry(sample_telemetry(41_000, 9), &mut out)
            .unwrap();
        let merged = decode_frame(merged_wire).unwrap();
        match merged.frame {
            WireFrame::McuTelemetry(t) => assert_eq!(t.crc_error_count, 9),
            other => panic!("unexpected frame {other:?}"),
        }

        // `LinkStatus` frame refreshes companion heartbeat without queueing a Pong or command.
        let mut ls_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let ls_wire = encode_frame(
            &WireEnvelope::new(
                9,
                42_000,
                WireFrame::LinkStatus(LinkStatus {
                    rx_frames_ok: 10,
                    rx_crc_errors: 0,
                    rx_overflows: 0,
                    last_rtt_us: 300,
                }),
            ),
            &mut ls_buf,
        )
        .unwrap();
        let ls_step = ep.ingest_rx_bytes(42_500, ls_wire);
        assert_eq!(ls_step.valid_frames, 1);
        assert_eq!(ls_step.latest_heartbeat_mcu_us, Some(42_500));
        assert_eq!(ls_step.latest_command, None);
        assert_eq!(ls_step.pongs_queued, 0);

        ep.reset();
        assert_eq!(ep.rx_frames_ok(), 0);
        assert_eq!(ep.crc_error_count(), 0);
        assert_eq!(ep.rx_overflows(), 0);
        assert_eq!(ep.last_tx_seq(), 0);
    }
}
