// SPDX-License-Identifier: Apache-2.0 OR MIT
#![no_std]
#![forbid(unsafe_code)]

pub mod clock_sync;
pub mod frame;
pub mod trunk;

pub use clock_sync::{
    ClockSync, ClockSyncReject, ClockSyncSample, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US,
};
pub use frame::{
    DecodeError, EncodeError, FrameDecoder, MAX_WIRE_FRAME_LEN, decode_frame, encode_frame,
};
pub use trunk::{
    DEFAULT_PENDING_PONGS, DEFAULT_TRUNK_BAUD, MAX_TRUNK_BAUD, MIN_TRUNK_BAUD, McuTrunkEndpoint,
    TrunkRxStep, is_valid_trunk_baud,
};

use serde::{Deserialize, Serialize};

pub const WIRE_PROTOCOL_VERSION: u8 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum VehicleDomain {
    Quadcopter,
    Rover,
    SurfaceBoat,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CompanionCommand {
    pub seq: u32,
    pub timestamp_us: u64,
    pub mode: CompanionMode,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum CompanionMode {
    Disarmed,
    TeleopVelocity {
        vx_m_s: f32,
        vy_m_s: f32,
        vz_m_s: f32,
        yaw_rate_rad_s: f32,
    },
    AutonomousVelocity {
        vx_m_s: f32,
        vy_m_s: f32,
        vz_m_s: f32,
        yaw_rate_rad_s: f32,
    },
    HoldPosition,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ControlAuthority {
    DirectCrsfOverride,
    CompanionTeleop,
    CompanionAutonomous,
    McuFailsafe,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct McuTelemetry {
    pub uptime_us: u64,
    pub domain: VehicleDomain,
    pub active_authority: ControlAuthority,
    pub armed: bool,
    pub quat_wxyz: [f32; 4],
    pub body_rates_rad_s: [f32; 3],
    pub accel_body_m_s2: [f32; 3],
    pub loop_dt_us: u16,
    pub max_loop_dt_us: u16,
    pub failsafe_count: u32,
    pub crc_error_count: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PingFrame {
    pub ping_seq: u32,
    pub t1_companion_tx_us: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PongFrame {
    pub ping_seq: u32,
    pub t1_companion_tx_us: u64,
    pub t2_mcu_rx_us: u64,
    pub t3_mcu_tx_us: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LinkStatus {
    pub rx_frames_ok: u32,
    pub rx_crc_errors: u32,
    pub rx_overflows: u32,
    pub last_rtt_us: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum WireFrame {
    CompanionCommand(CompanionCommand),
    McuTelemetry(McuTelemetry),
    Ping(PingFrame),
    Pong(PongFrame),
    LinkStatus(LinkStatus),
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct WireEnvelope {
    pub version: u8,
    pub seq: u32,
    pub timestamp_us: u64,
    pub frame: WireFrame,
}

impl WireEnvelope {
    pub const fn new(seq: u32, timestamp_us: u64, frame: WireFrame) -> Self {
        Self {
            version: WIRE_PROTOCOL_VERSION,
            seq,
            timestamp_us,
            frame,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_envelopes() -> [WireEnvelope; 5] {
        [
            WireEnvelope::new(
                1,
                100_000,
                WireFrame::CompanionCommand(CompanionCommand {
                    seq: 1,
                    timestamp_us: 100_000,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 1.25,
                        vy_m_s: -0.5,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.35,
                    },
                }),
            ),
            WireEnvelope::new(
                2,
                104_000,
                WireFrame::McuTelemetry(McuTelemetry {
                    uptime_us: 104_000,
                    domain: VehicleDomain::SurfaceBoat,
                    active_authority: ControlAuthority::CompanionTeleop,
                    armed: true,
                    quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                    body_rates_rad_s: [0.01, -0.02, 0.15],
                    accel_body_m_s2: [0.1, 0.0, -9.806_65],
                    loop_dt_us: 1_000,
                    max_loop_dt_us: 1_120,
                    failsafe_count: 1,
                    crc_error_count: 3,
                }),
            ),
            WireEnvelope::new(
                3,
                110_000,
                WireFrame::Ping(PingFrame {
                    ping_seq: 7,
                    t1_companion_tx_us: 110_000,
                }),
            ),
            WireEnvelope::new(
                4,
                110_250,
                WireFrame::Pong(PongFrame {
                    ping_seq: 7,
                    t1_companion_tx_us: 110_000,
                    t2_mcu_rx_us: 610_180,
                    t3_mcu_tx_us: 610_210,
                }),
            ),
            WireEnvelope::new(
                5,
                120_000,
                WireFrame::LinkStatus(LinkStatus {
                    rx_frames_ok: 1_024,
                    rx_crc_errors: 2,
                    rx_overflows: 0,
                    last_rtt_us: 390,
                }),
            ),
        ]
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: COBS-delimited CRC32 wire framing
    #[test]
    fn round_trip_all_wire_frame_variants_and_golden_ping_bytes() {
        for env in sample_envelopes() {
            let mut buf = [0xAAu8; MAX_WIRE_FRAME_LEN];
            let wire = encode_frame(&env, &mut buf).expect("encode should succeed");

            assert_eq!(wire.last(), Some(&0x00));
            assert!(
                !wire[..wire.len() - 1].contains(&0x00),
                "COBS payload must not contain interior 0x00 bytes"
            );

            let decoded = decode_frame(wire).expect("decode should succeed");
            assert_eq!(decoded, env);
        }

        // Independent golden-byte oracle for a deterministic Ping envelope:
        // version = 1 (0x01), seq = 0 (varint 0x00), timestamp_us = 0 (varint 0x00),
        // WireFrame::Ping discriminant = 2 (varint 0x02), ping_seq = 1 (varint 0x01),
        // t1_companion_tx_us = 2 (varint 0x02) -> postcard payload [0x01, 0x00, 0x00, 0x02, 0x01, 0x02],
        // Castagnoli CRC-32C = 0x05ec_ad1e -> fixed 4-byte LE trailer [0x1e, 0xad, 0xec, 0x05],
        // COBS + 0x00 delimiter -> [0x02, 0x01, 0x01, 0x08, 0x02, 0x01, 0x02, 0x1e, 0xad, 0xec, 0x05, 0x00].
        let ping_env = WireEnvelope::new(
            0,
            0,
            WireFrame::Ping(PingFrame {
                ping_seq: 1,
                t1_companion_tx_us: 2,
            }),
        );
        let expected_unstuffed: [u8; 10] =
            [0x01, 0x00, 0x00, 0x02, 0x01, 0x02, 0x1e, 0xad, 0xec, 0x05];
        let expected_wire: [u8; 12] = [
            0x02, 0x01, 0x01, 0x08, 0x02, 0x01, 0x02, 0x1e, 0xad, 0xec, 0x05, 0x00,
        ];

        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let encoded = encode_frame(&ping_env, &mut wire_buf).expect("ping encode");
        assert_eq!(encoded, &expected_wire);

        let mut unstuffed = [0u8; 32];
        let unstuffed_len =
            cobs::decode(&encoded[..encoded.len() - 1], &mut unstuffed).expect("cobs decode");
        assert_eq!(&unstuffed[..unstuffed_len], &expected_unstuffed);
        assert_eq!(decode_frame(&expected_wire), Ok(ping_env));
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: COBS-delimited CRC32 wire framing
    #[test]
    fn every_single_bit_flip_in_encoded_frame_is_rejected() {
        let env = sample_envelopes()[1];
        let mut orig_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let orig_len = encode_frame(&env, &mut orig_buf).expect("encode").len();

        for byte_idx in 0..(orig_len - 1) {
            for bit in 0..8u8 {
                let mut mutated = [0u8; MAX_WIRE_FRAME_LEN];
                mutated[..orig_len].copy_from_slice(&orig_buf[..orig_len]);
                mutated[byte_idx] ^= 1u8 << bit;

                if mutated[byte_idx] == 0x00 {
                    // Mutating a payload byte into an early 0x00 truncates the frame
                    assert!(decode_frame(&mutated[..=byte_idx]).is_err());
                } else {
                    assert!(
                        decode_frame(&mutated[..orig_len]).is_err(),
                        "bit flip at byte {byte_idx} bit {bit} must be rejected"
                    );
                }
            }
        }
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: COBS-delimited CRC32 wire framing
    #[test]
    fn unsupported_protocol_version_is_rejected_even_with_valid_crc() {
        let mut bad_version_env = sample_envelopes()[0];
        bad_version_env.version = WIRE_PROTOCOL_VERSION + 1;

        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        let wire = encode_frame(&bad_version_env, &mut buf).expect("encode");

        assert_eq!(
            decode_frame(wire),
            Err(DecodeError::UnsupportedVersion(WIRE_PROTOCOL_VERSION + 1))
        );
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: COBS-delimited CRC32 wire framing
    #[test]
    fn undersized_output_buffer_returns_typed_error() {
        let env = sample_envelopes()[0];
        let mut tiny = [0u8; 4];
        assert_eq!(
            encode_frame(&env, &mut tiny),
            Err(EncodeError::OutputBufferTooSmall)
        );
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: Self-healing byte-stream resynchronization
    #[test]
    fn streaming_decoder_recovers_after_truncation_corruption_and_arbitrary_chunks() {
        let frames = sample_envelopes();
        let mut stream = [0u8; 1024];
        let mut cursor = 0usize;

        // 1. Leading empty delimiter (`0x00`)
        stream[cursor] = 0x00;
        cursor += 1;

        // 2. Valid frame #0
        let f0 = encode_frame(&frames[0], &mut stream[cursor..])
            .expect("f0")
            .len();
        cursor += f0;

        // 3. Truncated mid-frame garbage followed by delimiter
        let mut scratch = [0u8; MAX_WIRE_FRAME_LEN];
        let f1_wire = encode_frame(&frames[1], &mut scratch).expect("f1");
        let half = f1_wire.len() / 2;
        stream[cursor..cursor + half].copy_from_slice(&f1_wire[..half]);
        cursor += half;
        stream[cursor] = 0x00;
        cursor += 1;

        // 4. Valid frame #2
        let f2 = encode_frame(&frames[2], &mut stream[cursor..])
            .expect("f2")
            .len();
        cursor += f2;

        // 5. Corrupted byte inside frame #3 followed by valid frame #4
        let f3_len = encode_frame(&frames[3], &mut stream[cursor..])
            .expect("f3")
            .len();
        stream[cursor + 2] ^= 0x04;
        if stream[cursor + 2] == 0x00 {
            stream[cursor + 2] = 0x7F;
        }
        cursor += f3_len;

        let f4 = encode_frame(&frames[4], &mut stream[cursor..])
            .expect("f4")
            .len();
        cursor += f4;

        // Feed across varying chunk sizes (1, 3, 7, 19 bytes) and assert identical history
        for chunk_size in [1usize, 3, 7, 19, cursor] {
            let mut decoder = FrameDecoder::<MAX_WIRE_FRAME_LEN>::new();
            let mut ok_frames = [None; 3];
            let mut ok_count = 0usize;
            let mut err_count = 0usize;

            for chunk in stream[..cursor].chunks(chunk_size) {
                for &b in chunk {
                    if let Some(res) = decoder.push_byte(b) {
                        match res {
                            Ok(env) => {
                                ok_frames[ok_count] = Some(env);
                                ok_count += 1;
                            }
                            Err(_) => {
                                err_count += 1;
                            }
                        }
                    }
                }
            }

            assert_eq!(
                err_count, 3,
                "chunk_size={chunk_size}: expected 3 bad segments"
            );
            assert_eq!(
                ok_count, 3,
                "chunk_size={chunk_size}: expected 3 recovered frames"
            );
            assert_eq!(ok_frames[0], Some(frames[0]));
            assert_eq!(ok_frames[1], Some(frames[2]));
            assert_eq!(ok_frames[2], Some(frames[4]));
        }
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: Self-healing byte-stream resynchronization
    #[test]
    fn streaming_decoder_recovers_cleanly_after_sticky_buffer_overflow() {
        let mut decoder = FrameDecoder::<64>::new();

        // Feed 100 non-zero bytes (> 64 capacity) before 0x00 delimiter
        for _ in 0..100 {
            assert_eq!(decoder.push_byte(0x55), None);
        }
        assert_eq!(
            decoder.push_byte(0x00),
            Some(Err(DecodeError::FrameOverflow))
        );

        // Immediately feed a valid Ping frame (< 64 bytes) without calling reset()
        let ping = sample_envelopes()[2];
        let mut wire = [0u8; 64];
        let encoded = encode_frame(&ping, &mut wire).expect("encode ping");
        let mut recovered = None;
        for &b in encoded {
            if let Some(res) = decoder.push_byte(b) {
                recovered = Some(res);
            }
        }
        assert_eq!(recovered, Some(Ok(ping)));
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: Four-timestamp ping-pong microsecond clock synchronization
    #[test]
    fn clock_sync_converges_within_50us_at_multi_hour_timestamps_without_float_loss() {
        // True MCU clock leads 10-hour companion uptime by +1_234_567_891 us.
        // Note: 10 hours = 36_000_000_000 us (> 2^35), where f32 precision is ~4_096 us!
        let true_offset_us: i64 = 1_234_567_891;
        let base_companion_us: u64 = 36_000_000_000;
        let mut sync = ClockSync::new(5_000, 500);

        // Deterministic bounded asymmetric link delays (forward ~180..220 us, reverse ~170..210 us)
        // Asymmetry |(d_fwd - d_rev) / 2| <= 25 us (< 50 us requirement).
        let fwd_delays_us: [u64; 16] = [
            220, 185, 210, 195, 205, 190, 215, 180, 200, 212, 188, 204, 196, 208, 192, 200,
        ];
        let rev_delays_us: [u64; 16] = [
            180, 205, 190, 200, 185, 210, 195, 205, 196, 188, 208, 192, 204, 190, 206, 198,
        ];

        for i in 0..16 {
            let t1 = base_companion_us + (i as u64) * 20_000;
            let t2 =
                ((t1 as i128) + i128::from(true_offset_us) + i128::from(fwd_delays_us[i])) as u64;
            let t3 = t2 + 35; // 35 us MCU turnaround
            let t4 =
                ((t3 as i128) - i128::from(true_offset_us) + i128::from(rev_delays_us[i])) as u64;

            let sample = sync.observe(t1, t2, t3, t4).expect("valid sample");
            assert_eq!(sample.rtt_us, fwd_delays_us[i] + rev_delays_us[i]);
            assert!(
                (sample.offset_us - true_offset_us).abs() <= 50,
                "sample {i}: offset error {} us exceeded 50 us",
                (sample.offset_us - true_offset_us).abs()
            );
        }

        assert!(sync.is_locked());
        assert_eq!(sync.valid_samples(), 16);
        assert_eq!(sync.rejected_samples(), 0);

        let query_companion_us = base_companion_us + 500_000 + 17;
        let expected_mcu_us =
            (query_companion_us as i128 + i128::from(sync.offset_us().unwrap())) as u64;
        assert_eq!(
            sync.companion_to_mcu_us(query_companion_us),
            Some(expected_mcu_us)
        );
        // Exact microsecond LSB preservation check (+1 us input -> +1 us output)
        assert_eq!(
            sync.companion_to_mcu_us(query_companion_us + 1),
            Some(expected_mcu_us + 1)
        );
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: Four-timestamp ping-pong microsecond clock synchronization
    #[test]
    fn clock_sync_rejects_high_rtt_and_non_monotonic_spikes_and_clamps_slew() {
        let mut sync = ClockSync::new(5_000, 500);
        assert_eq!(sync.companion_to_mcu_us(1_000_000), None);

        // Initial lock: t1=10_000, t2=50_200, t3=50_250, t4=10_450
        // rtt = 450 - 50 = 400 us; offset = ((40_200) + (39_800)) / 2 = +40_000 us
        let first = sync.observe(10_000, 50_200, 50_250, 10_450).unwrap();
        assert_eq!(first.offset_us, 40_000);
        assert_eq!(first.rtt_us, 400);

        // 1. Reject high RTT spike (rtt = 5_001 us > 5_000 us max)
        assert_eq!(
            sync.observe(20_000, 65_000, 65_010, 25_011),
            Err(ClockSyncReject::RttTooHigh {
                rtt_us: 5_001,
                max_rtt_us: 5_000,
            })
        );
        assert_eq!(sync.offset_us(), Some(40_000));

        // 2. Reject non-monotonic timestamps (t4 < t1, t3 < t2, turnaround > elapsed)
        assert_eq!(
            sync.observe(30_000, 70_200, 70_250, 29_999),
            Err(ClockSyncReject::NonMonotonicTimestamps)
        );
        assert_eq!(
            sync.observe(30_000, 70_250, 70_200, 30_450),
            Err(ClockSyncReject::NonMonotonicTimestamps)
        );
        assert_eq!(
            sync.observe(30_000, 70_200, 70_800, 30_450),
            Err(ClockSyncReject::NonMonotonicTimestamps)
        );
        assert_eq!(sync.offset_us(), Some(40_000));
        assert_eq!(sync.rejected_samples(), 4);

        // 3. Valid low-RTT sample with +2_000 us step -> clamped by +500 us max_slew_us
        // t1=40_000, t2=82_200, t3=82_250, t4=40_450 -> raw_offset = +42_000 us, rtt = 400 us
        let slewed_up = sync.observe(40_000, 82_200, 82_250, 40_450).unwrap();
        assert_eq!(slewed_up.offset_us, 40_500);

        // 4. Valid low-RTT sample with -2_000 us step -> clamped by -500 us max_slew_us
        // t1=50_000, t2=88_700, t3=88_750, t4=50_450 -> raw_offset = +38_500 us, rtt = 400 us
        let slewed_down = sync.observe(50_000, 88_700, 88_750, 50_450).unwrap();
        assert_eq!(slewed_down.offset_us, 40_000);
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: COBS-delimited CRC32 wire framing
    // spec: openspec/specs/wire-link/spec.md#Requirement: Self-healing byte-stream resynchronization
    #[test]
    fn decoder_rejects_joined_frames_and_surplus_payload_bytes_then_recovers() {
        let ping = sample_envelopes()[2];
        let pong = sample_envelopes()[3];

        let mut f1_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut f2_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let f1 = encode_frame(&ping, &mut f1_buf).expect("encode ping");
        let f2 = encode_frame(&pong, &mut f2_buf).expect("encode pong");

        // 1. Two delimited frames passed into single-frame decode_frame must fail (interior 0x00).
        let mut joined = [0u8; MAX_WIRE_FRAME_LEN];
        joined[..f1.len()].copy_from_slice(f1);
        joined[f1.len()..f1.len() + f2.len()].copy_from_slice(f2);
        assert_eq!(
            decode_frame(&joined[..f1.len() + f2.len()]),
            Err(DecodeError::CobsFailure)
        );

        // 2. Surplus decoded bytes after a valid postcard + CRC-32C envelope must fail at both
        //    single-frame and streaming layers, and the streaming decoder must recover on the next packet.
        let mut unstuffed = [0u8; 64];
        let unstuffed_len =
            cobs::decode(&f1[..f1.len() - 1], &mut unstuffed).expect("unstuff ping");
        unstuffed[unstuffed_len] = 0xDE;
        unstuffed[unstuffed_len + 1] = 0xAD;

        let mut extended_wire = [0u8; 64];
        let ext_cobs_len = cobs::encode(&unstuffed[..unstuffed_len + 2], &mut extended_wire);
        extended_wire[ext_cobs_len] = 0x00;
        let ext_packet = &extended_wire[..ext_cobs_len + 1];

        assert_eq!(
            decode_frame(ext_packet),
            Err(DecodeError::IntegrityOrDeserializeFailure)
        );

        let mut stream_decoder = FrameDecoder::<MAX_WIRE_FRAME_LEN>::new();
        let mut first_outcome = None;
        for &b in ext_packet {
            if let Some(res) = stream_decoder.push_byte(b) {
                first_outcome = Some(res);
            }
        }
        assert_eq!(
            first_outcome,
            Some(Err(DecodeError::IntegrityOrDeserializeFailure))
        );

        let mut second_outcome = None;
        for &b in f2 {
            if let Some(res) = stream_decoder.push_byte(b) {
                second_outcome = Some(res);
            }
        }
        assert_eq!(second_outcome, Some(Ok(pong)));
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: Four-timestamp ping-pong microsecond clock synchronization
    #[test]
    fn clock_sync_enforces_100us_asymmetry_boundary_and_counts_offset_overflow_rejections() {
        let true_offset_us: i64 = 250_000;
        let t1: u64 = 1_000_000;

        // +100 us directional asymmetry (d_fwd = 250 us, d_rev = 150 us -> +50 us offset error)
        let mut sync_pos = ClockSync::new(5_000, 500);
        let t2_pos = (i128::from(t1) + i128::from(true_offset_us) + 250) as u64;
        let t3_pos = t2_pos + 40;
        let t4_pos = (i128::from(t3_pos) - i128::from(true_offset_us) + 150) as u64;
        let sample_pos = sync_pos.observe(t1, t2_pos, t3_pos, t4_pos).unwrap();
        assert_eq!(sample_pos.rtt_us, 400);
        assert_eq!(sample_pos.offset_us - true_offset_us, 50);

        // -100 us directional asymmetry (d_fwd = 150 us, d_rev = 250 us -> -50 us offset error)
        let mut sync_neg = ClockSync::new(5_000, 500);
        let t2_neg = (i128::from(t1) + i128::from(true_offset_us) + 150) as u64;
        let t3_neg = t2_neg + 40;
        let t4_neg = (i128::from(t3_neg) - i128::from(true_offset_us) + 250) as u64;
        let sample_neg = sync_neg.observe(t1, t2_neg, t3_neg, t4_neg).unwrap();
        assert_eq!(sample_neg.rtt_us, 400);
        assert_eq!(sample_neg.offset_us - true_offset_us, -50);

        // Unrepresentable raw offset (t1=0, t2=u64::MAX, t3=u64::MAX, t4=0 -> rtt=0, offset > i64::MAX)
        // must increment rejected_samples and preserve last good offset, RTT, and valid_samples.
        assert_eq!(
            sync_pos.observe(0, u64::MAX, u64::MAX, 0),
            Err(ClockSyncReject::OffsetOverflow)
        );
        assert_eq!(sync_pos.offset_us(), Some(true_offset_us + 50));
        assert_eq!(sync_pos.last_rtt_us(), Some(400));
        assert_eq!(sync_pos.valid_samples(), 1);
        assert_eq!(sync_pos.rejected_samples(), 1);
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: MCU health and watchdog telemetry diagnostics
    #[test]
    fn mcu_telemetry_watchdog_diagnostics_round_trip_and_worst_case_bounds() {
        // Worst-case varint width envelope (u64::MAX / u32::MAX / u16::MAX) must still fit well
        // inside MAX_WIRE_FRAME_LEN (256 bytes) and preserve distinct field ordering.
        let worst_case_telem = McuTelemetry {
            uptime_us: u64::MAX,
            domain: VehicleDomain::Quadcopter,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            quat_wxyz: [0.5, -0.5, 0.5, -0.5],
            body_rates_rad_s: [-3.5, 2.25, 1.125],
            accel_body_m_s2: [0.25, -0.75, -9.806_65],
            loop_dt_us: 1_000,
            max_loop_dt_us: u16::MAX,
            failsafe_count: u32::MAX - 1,
            crc_error_count: u32::MAX,
        };
        let env = WireEnvelope::new(
            u32::MAX,
            u64::MAX,
            WireFrame::McuTelemetry(worst_case_telem),
        );

        let mut buf = [0xFFu8; MAX_WIRE_FRAME_LEN];
        let wire = encode_frame(&env, &mut buf).expect("worst-case McuTelemetry must encode");
        assert!(
            wire.len() <= 128,
            "worst-case McuTelemetry wire frame ({}) should remain compact inside 256B budget",
            wire.len()
        );
        assert_eq!(wire.last(), Some(&0x00));
        assert!(!wire[..wire.len() - 1].contains(&0x00));

        let decoded = decode_frame(wire).expect("decode worst-case McuTelemetry");
        assert_eq!(decoded, env);
        match decoded.frame {
            WireFrame::McuTelemetry(t) => {
                assert_eq!(t.loop_dt_us, 1_000);
                assert_eq!(t.max_loop_dt_us, u16::MAX);
                assert_eq!(t.failsafe_count, u32::MAX - 1);
                assert_eq!(t.crc_error_count, u32::MAX);
            }
            other => panic!("unexpected frame variant: {other:?}"),
        }
    }
}
