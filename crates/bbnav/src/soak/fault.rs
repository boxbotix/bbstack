// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Seeded 1 kHz host-simulated multi-fault campaign (modelled, no UART hardware):
//! [`CompanionTrunkCore`] is the companion, the one simulated MCU is [`VirtualReflexNode`], and
//! faults are injected as raw bytes beside the simulated traffic across repeats of a 10 s schedule.

use std::collections::VecDeque;

use bbcore::{
    AutonomousAction, COMPANION_TIMEOUT_US, MuxCommand, MuxOutput, SafeDemand, SafeEnvelope,
    TELEOP_DEADMAN_US,
};
use bbcrsf::{
    CRSF_MAX_PACKET_LEN, CRSF_TICKS_MAX, CRSF_TICKS_MID, CRSF_TICKS_MIN, LinkStatistics,
    encode_link_statistics,
};
use bbsim::{SplitMix64, VirtualReflexNode, crsf_rc_frame};
use bbwire::{
    CompanionCommand, CompanionFrame, CompanionFrameDecoder, CompanionMode, ControlAuthority,
    DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US, MAX_COBS_BODY_LEN, MAX_WIRE_FRAME_LEN, McuFrame,
    McuTelemetry, PongFrame, VehicleDomain, WIRE_PROTOCOL_VERSION, WIRE_SCHEMA_HASH, WireDirection,
    encode_companion_frame, encode_mcu_frame, encode_raw_payload_with_header,
};

use super::SoakRxChunk;
use crate::trunk::CompanionTrunkCore;

const TELEOP_MODE: CompanionMode = CompanionMode::TeleopVelocity {
    vx_m_s: 1.4,
    vy_m_s: -0.3,
    vz_m_s: 0.0,
    yaw_rate_rad_s: 0.25,
};

const AUTO_MODE: CompanionMode = CompanionMode::AutonomousVelocity {
    vx_m_s: 2.1,
    vy_m_s: 0.0,
    vz_m_s: 0.0,
    yaw_rate_rad_s: -0.15,
};

/// Reads back the command the core just encoded, to learn the MCU-clock stamps it chose.
fn decode_own_command(bytes: &[u8]) -> CompanionCommand {
    let mut dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
    bytes
        .iter()
        .find_map(|&b| match dec.push_byte(b) {
            Some(Ok(CompanionFrame::Command(cmd))) => Some(cmd),
            _ => None,
        })
        .expect("core-encoded command frame")
}

/// Returns `true` iff `after` advanced by exactly `1` from `before` without saturating.
const fn clock_sample_advanced_by_one(before: u32, after: u32) -> bool {
    matches!(before.checked_add(1), Some(expected) if after == expected)
}

/// Queues a non-empty outbound MCU byte chunk in FIFO serial order, clamping its modelled arrival
/// time to at least the tail chunk's `rx_companion_us` so later bytes never overtake an earlier
/// delayed reply on the wire.
fn schedule_mcu_reply(
    queue: &mut VecDeque<SoakRxChunk>,
    now_comp_us: u64,
    return_delay_us: u64,
    bytes: Vec<u8>,
) {
    if bytes.is_empty() {
        return;
    }
    let raw_rx_us = now_comp_us.saturating_add(return_delay_us);
    let rx_companion_us = match queue.back() {
        Some(last) => raw_rx_us.max(last.rx_companion_us),
        None => raw_rx_us,
    };
    queue.push_back(SoakRxChunk {
        rx_companion_us,
        bytes,
    });
}

/// Releases all queued MCU replies whose modelled arrival time has arrived (`<= now_comp_us`)
/// in FIFO order, feeding each chunk into `core` with its scheduled receive timestamp.
fn drain_due_mcu_replies(
    queue: &mut VecDeque<SoakRxChunk>,
    now_comp_us: u64,
    core: &mut CompanionTrunkCore,
    observed_telemetry_frames: &mut u32,
    observed_telemetry_max_loop_dt_us: &mut u16,
) {
    while queue
        .front()
        .is_some_and(|chunk| chunk.rx_companion_us <= now_comp_us)
    {
        let chunk = queue.pop_front().expect("checked front");
        if let Some(t) = core.ingest_rx_bytes(chunk.rx_companion_us, &chunk.bytes) {
            *observed_telemetry_frames = observed_telemetry_frames.saturating_add(1);
            *observed_telemetry_max_loop_dt_us =
                (*observed_telemetry_max_loop_dt_us).max(t.max_loop_dt_us);
        }
    }
}

/// Summary metrics emitted by [`run_fault_campaign`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CampaignReport {
    pub seed: u64,
    pub ticks_executed: u64,
    pub min_blackout_to_failsafe_us: u64,
    pub max_blackout_to_failsafe_us: u64,
    pub min_stale_teleop_to_zero_us: u64,
    pub max_stale_teleop_to_zero_us: u64,
    pub deadline_window_violations: u64,
    pub max_override_preempt_ticks: u64,
    pub failsafe_transitions: u32,
    pub dead_producer_phases: u32,
    pub teleop_deadman_activations: u32,
    pub override_activations: u32,
    pub crc_error_count: u32,
    pub schema_mismatch_count: u32,
    pub wrong_direction_count: u32,
    pub max_loop_dt_us: u16,
    pub observed_telemetry_frames: u32,
    pub observed_telemetry_max_loop_dt_us: u16,
    pub clock_sync_valid_samples: u32,
    pub nan_or_inf_outputs: u64,
    pub uncommanded_disarmed_pulses: u64,
    pub authority_cross_mix_violations: u64,
}

impl CampaignReport {
    /// Returns `true` iff every `M1.4` discrete-tick safety deadline (reconciled with `crsf-mux`
    /// inclusive freshness) and output invariant held across all ticks.
    pub const fn invariants_hold(&self) -> bool {
        let max_dt_us = self.max_loop_dt_us as u64;
        self.ticks_executed > 0
            && self.min_blackout_to_failsafe_us > COMPANION_TIMEOUT_US
            && self.max_blackout_to_failsafe_us <= COMPANION_TIMEOUT_US + max_dt_us
            && self.min_stale_teleop_to_zero_us > TELEOP_DEADMAN_US
            && self.max_stale_teleop_to_zero_us <= TELEOP_DEADMAN_US + max_dt_us
            && self.deadline_window_violations == 0
            && self.max_override_preempt_ticks == 0
            && self.failsafe_transitions > 0
            && self.dead_producer_phases > 0
            && self.teleop_deadman_activations > 0
            && self.override_activations > 0
            && self.crc_error_count > 0
            && self.schema_mismatch_count > 0
            && self.wrong_direction_count > 0
            && self.observed_telemetry_frames > 0
            && self.observed_telemetry_max_loop_dt_us == self.max_loop_dt_us
            && self.clock_sync_valid_samples > 0
            && self.nan_or_inf_outputs == 0
            && self.uncommanded_disarmed_pulses == 0
            && self.authority_cross_mix_violations == 0
    }
}

/// Executes a deterministic 1 kHz host-simulated multi-fault reflex campaign (modelled, no UART
/// hardware) for `ticks` (`>= 10_000` recommended; `100,000` runs ten repeats of the 10 s fault
/// schedule under varying PRNG state).
///
/// Injects:
/// - Clean simulated CRSF pre-arm + arm sequence and periodic `LinkStatistics` + `RC_CHANNELS_PACKED`
/// - `Ping`/`Pong` `ClockSync` lock with companion clock offset + scheduling skew spikes (no
///   true-time fallback: `CompanionTrunkCore` emits zero commands while `ClockSync` is unlocked)
/// - Simulated `kill -9` companion blackouts WITH `250 Hz` (`4 ms`) echoed `McuFrame` loopback,
///   dead-producer command-only outages while `40 Hz` `Ping`/`Pong` and `1 Hz` `Hello` continue,
///   and mid-frame UART wire pulls
/// - Stale mesh `TeleopVelocity` freeze (`> 300 ms`) while companion heartbeats stay alive
/// - Rapid simulated `DirectCrsfOverride` switch toggles during active companion velocity tracking
/// - Corrupted `bbwire` CRC-32C / truncated COBS / `> 256`-byte overflow bursts, pre-deserialize
///   version/schema-skew bursts, and `bbcrsf` CRC-8 / false-sync (`0xC8`) bursts
/// - Corrupted non-finite (`NaN` / `±Inf`) companion velocity commands
pub fn run_fault_campaign(seed: u64, ticks: u64) -> CampaignReport {
    run_fault_campaign_with_step(seed, ticks, |node, _core, _tick, now_mcu_us| {
        node.step_1khz(now_mcu_us)
    })
}

fn run_fault_campaign_with_step<F>(seed: u64, ticks: u64, mut step_mcu: F) -> CampaignReport
where
    F: FnMut(&mut VirtualReflexNode, &CompanionTrunkCore, u64, u64) -> (MuxOutput, SafeEnvelope),
{
    let mut rng = SplitMix64::new(seed);
    let mut node = VirtualReflexNode::new(VehicleDomain::Rover);
    let mut core = CompanionTrunkCore::new(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
    );

    let true_mcu_minus_companion_us: i64 = 750_000;
    let mut now_mcu_us: u64 = 1_000_000;

    let mut last_valid_companion_rx_us: Option<u64> = None;
    let mut prev_authority = ControlAuthority::McuFailsafe;
    let mut awaiting_blackout_failsafe = false;
    let mut min_blackout_to_failsafe_us: u64 = u64::MAX;
    let mut max_blackout_to_failsafe_us: u64 = 0;

    let mut stale_teleop_cmd_stamp_us: Option<u64> = None;
    let mut stale_teleop_src_comp_us: Option<u64> = None;
    let mut stale_teleop_zeroed = false;
    let mut min_stale_teleop_to_zero_us: u64 = u64::MAX;
    let mut max_stale_teleop_to_zero_us: u64 = 0;

    let mut deadline_window_violations: u64 = 0;
    let mut dead_producer_phases: u32 = 0;
    let mut dead_producer_cmds_start: u64 = 0;
    let mut dead_producer_hellos_start: u64 = 0;
    let mut dead_producer_violations_start: u64 = 0;
    let mut dead_producer_cross_mix_start: u64 = 0;
    let mut dead_producer_nan_start: u64 = 0;
    let mut dead_producer_disarmed_start: u64 = 0;
    let mut max_override_preempt_ticks: u64 = 0;
    let mut nan_or_inf_outputs: u64 = 0;
    let mut uncommanded_disarmed_pulses: u64 = 0;
    let mut authority_cross_mix_violations: u64 = 0;
    let mut observed_telemetry_frames: u32 = 0;
    let mut observed_telemetry_max_loop_dt_us: u16 = 0;

    let mut mcu_tx_scratch = Vec::with_capacity(512);
    let mut mcu_reply_queue: VecDeque<SoakRxChunk> = VecDeque::new();
    let mut pending_dead_producer_ping_samples: Option<u32> = None;
    let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
    let mut expected_override_switch_high = false;

    for tick in 0..ticks {
        // Inject deterministic loop-period jitter on selected non-telemetry ticks (920..=1_420 us)
        let dt_us: u64 = if tick == 0 {
            1_000
        } else if tick % 1_997 == 777 {
            1_420
        } else if tick % 997 == 333 {
            940
        } else {
            1_000
        };
        now_mcu_us += dt_us;
        let now_comp_us = (now_mcu_us as i128 - i128::from(true_mcu_minus_companion_us)) as u64;

        // --- 0. Causal Companion RX Drain: release due MCU replies (`<= now_comp_us`) in FIFO
        // order before companion TX so the companion never observes future receive events.
        drain_due_mcu_replies(
            &mut mcu_reply_queue,
            now_comp_us,
            &mut core,
            &mut observed_telemetry_frames,
            &mut observed_telemetry_max_loop_dt_us,
        );
        if let Some(samples_before) = pending_dead_producer_ping_samples.take() {
            let samples_after = core.snapshot(now_comp_us).valid_clock_samples;
            if !clock_sample_advanced_by_one(samples_before, samples_after) {
                deadline_window_violations += 1;
            }
        }

        // Partition every 10_000 ticks (10 s) into deterministic fault regimes so both 10k and
        // 100k+ runs hit every fault boundary repeatedly under varying PRNG state:
        //   0..900     : Pre-arm + Nominal CompanionAutonomous + ClockSync lock
        //   900..1_350 : Dead command producer while 40 Hz Ping/Pong + 1 Hz Hello continue
        //   1_350..1_500: Companion recovery before kill-9 blackout
        //   1_500..2_200: Simulated `kill -9` companion blackout WITH 250 Hz echoed MCU RX<-TX bytes
        //   2_200..3_200: Companion recovery + mid-frame UART wire pull at phase_tick == 2_600
        //   3_200..4_200: Mesh TeleopVelocity live (3_200..3_500) -> frozen timestamp deadman (3_500..4_100)
        //   4_200..5_200: Rapid CRSF hardware override toggles + false-sync/CRC8 noise
        //   5_200..6_000: Non-finite (NaN/±Inf) companion command injection + recovery
        //   6_000..10_000: Compound stochastic mix (CRC32/CRC8 bursts, overflows, schema skew, clock skew)
        let phase_tick = tick % 10_000;

        // --- 1. CRSF 420k Receiver Stream (50 Hz nominal = every 20 ticks, plus rapid toggles) ---
        if tick.is_multiple_of(100) {
            let stats = LinkStatistics {
                uplink_rssi_ant1: 45,
                uplink_rssi_ant2: 47,
                uplink_link_quality: 99,
                uplink_snr_db: 9,
                active_antenna: 0,
                rf_mode: 2,
                uplink_tx_power: 3,
                downlink_rssi: 50,
                downlink_link_quality: 98,
                downlink_snr_db: 8,
            };
            let pkt = encode_link_statistics(&stats, &mut crsf_buf).expect("encode link stats");
            node.feed_rc_bytes(now_mcu_us, pkt);
        }

        let send_crsf_rc = tick.is_multiple_of(20)
            || (4_200..5_200).contains(&phase_tick) && tick.is_multiple_of(7);
        let mut injected_valid_override_this_tick = false;

        if send_crsf_rc {
            let arm_high = !(phase_tick < 60 && tick < 60);
            let override_high =
                (4_200..5_200).contains(&phase_tick) && (phase_tick / 25).is_multiple_of(2);
            let throttle = if !arm_high || phase_tick < 120 {
                CRSF_TICKS_MIN // 0.0 idle throttle for clean pre-arm & arm latch
            } else {
                1250
            };
            let roll = if override_high { 1400 } else { CRSF_TICKS_MID };
            let yaw = if override_high {
                700
            } else {
                CRSF_TICKS_MAX.min(992)
            };

            // Occasionally prepend a false 0xC8 sync byte + corrupted CRC-8 candidate immediately
            // before a valid CRSF RC frame to exercise single-byte sliding resynchronization.
            if rng.next_range(16) == 0 {
                let noise: [u8; 6] = [0xC8, 0x04, 0x16, 0xAA, 0x55, 0xFF];
                node.feed_rc_bytes(now_mcu_us, &noise);
            }

            let rc_pkt = crsf_rc_frame(
                roll,
                pitch_from_rng(&mut rng, override_high),
                throttle,
                yaw,
                arm_high,
                override_high,
                &mut crsf_buf,
            );
            node.feed_rc_bytes(now_mcu_us, rc_pkt);
            expected_override_switch_high = override_high;
            if override_high {
                injected_valid_override_this_tick = true;
            }
        }

        // --- 2. Companion `bbwire` UART Stream ---
        let in_dead_producer = (900..1_350).contains(&phase_tick);
        let in_kill9_blackout = (1_500..2_200).contains(&phase_tick);
        let in_wire_pull = (2_600..3_050).contains(&phase_tick);
        let mut ping_sent_this_tick = false;

        if phase_tick == 900 || phase_tick == 1_500 || phase_tick == 2_600 {
            if phase_tick == 900 {
                let snap = core.snapshot(now_comp_us);
                dead_producer_cmds_start = snap.tx_commands_sent;
                dead_producer_hellos_start = snap.tx_hellos_sent;
                dead_producer_violations_start = deadline_window_violations;
                dead_producer_cross_mix_start = authority_cross_mix_violations;
                dead_producer_nan_start = nan_or_inf_outputs;
                dead_producer_disarmed_start = uncommanded_disarmed_pulses;
            }
            if !matches!(
                prev_authority,
                ControlAuthority::CompanionAutonomous | ControlAuthority::CompanionTeleop
            ) {
                deadline_window_violations += 1;
            }
            awaiting_blackout_failsafe = true;
        }
        if phase_tick == 2_600 {
            // Simulate physical wire pull mid-COBS frame (truncated bytes without 0x00 delimiter)
            if let Ok(Some(full)) = core.encode_command(
                now_comp_us,
                CompanionMode::AutonomousVelocity {
                    vx_m_s: 1.8,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.1,
                },
                &mut wire_buf,
            ) {
                let cut = (full.len() / 2).max(2);
                node.feed_companion_bytes(now_mcu_us, &full[..cut]);
                core.note_command_sent(now_comp_us);
            }
        }

        if in_kill9_blackout && tick.is_multiple_of(4) {
            // Model serial RX<-TX echo / floating-pin crosstalk during companion blackout:
            // feed echoed 250 Hz `McuFrame::Telemetry` and `McuFrame::Pong` bytes into MCU RX.
            // These MUST increment `wrong_direction_count` / `schema_mismatch_count` and NEVER
            // refresh `note_companion_heartbeat` or delay the `200_000 us` `McuFailsafe` deadline!
            let echoed_telem = McuFrame::Telemetry(McuTelemetry {
                uptime_us: now_mcu_us,
                domain: Some(VehicleDomain::Rover),
                param_status: bbwire::ParamLoadStatus::Loaded,
                active_authority: prev_authority,
                armed: true,
                arm_blockers: 0,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: bbwire::ImuTelemetry::Unavailable,
                imu_fault_count: 0,
                loop_dt_us: 1_000,
                max_loop_dt_us: 1_420,
                failsafe_count: 0,
                crc_error_count: node.crc_error_count(),
                schema_mismatch_count: node.schema_mismatch_count(),
            });
            let bytes =
                encode_mcu_frame(&echoed_telem, &mut wire_buf).expect("encode echoed telem");
            node.feed_companion_bytes(now_mcu_us, bytes);
            if tick.is_multiple_of(20) {
                let echoed_pong = McuFrame::Pong(PongFrame {
                    ping_seq: 0,
                    t1_companion_tx_us: now_comp_us,
                    t2_mcu_rx_us: now_mcu_us,
                    t3_mcu_tx_us: now_mcu_us,
                });
                let pbytes =
                    encode_mcu_frame(&echoed_pong, &mut wire_buf).expect("encode echoed pong");
                node.feed_companion_bytes(now_mcu_us, pbytes);
            }
        }

        if !in_kill9_blackout && !in_wire_pull {
            if !in_dead_producer {
                awaiting_blackout_failsafe = false;
            }

            // Periodic 1 Hz HelloFrame handshake (session/schema check only; never sustains mux authority)
            if tick.is_multiple_of(1_000)
                && let Ok(bytes) = core.encode_hello(now_comp_us, &mut wire_buf)
            {
                node.feed_companion_bytes(now_mcu_us, bytes);
                core.note_hello_sent(now_comp_us);
            }

            // Periodic Ping every 25 ticks (40 Hz) for ClockSync only (never sustains mux authority)
            // Symmetric 90 us inbound + 90 us outbound delay -> 180 us RTT, exact +750_000 us offset.
            if tick.is_multiple_of(25)
                && let Ok(bytes) = core.encode_ping(now_comp_us.saturating_sub(90), &mut wire_buf)
            {
                node.feed_companion_bytes(now_mcu_us, bytes);
                core.note_ping_sent();
                ping_sent_this_tick = true;
            }

            // Fault injections on the companion byte stream during compound stochastic phase
            if phase_tick >= 6_000 && tick.is_multiple_of(53) {
                match rng.next_range(5) {
                    0 => {
                        // Corrupted CRC-32C frame terminated by 0x00
                        let mut bad = [0u8; MAX_WIRE_FRAME_LEN];
                        let frame = CompanionFrame::Command(CompanionCommand {
                            seq: 999_999,
                            mcu_session_nonce: 1,
                            producer_mcu_us: now_mcu_us,
                            source_age_us: 0,
                            mode: CompanionMode::HoldPosition,
                        });
                        let len = encode_companion_frame(&frame, &mut bad)
                            .expect("encode")
                            .len();
                        bad[2] ^= 0x01;
                        if bad[2] == 0x00 {
                            bad[2] = 0x7F;
                        }
                        node.feed_companion_bytes(now_mcu_us, &bad[..len]);
                    }
                    1 => {
                        // Oversized > 256B garbage burst terminated by 0x00 to exercise FrameOverflow recovery
                        let mut burst = [0x42u8; MAX_WIRE_FRAME_LEN + 40];
                        burst[MAX_WIRE_FRAME_LEN + 39] = 0x00;
                        node.feed_companion_bytes(now_mcu_us, &burst);
                    }
                    2 => {
                        // Truncated non-zero fragment terminated by 0x00
                        node.feed_companion_bytes(now_mcu_us, &[0x03, 0x11, 0x22, 0x00]);
                    }
                    3 => {
                        // Pre-deserialize version skew (valid CRC-32C, UnsupportedVersion)
                        let bad_ver = encode_raw_payload_with_header(
                            WIRE_PROTOCOL_VERSION + 1,
                            WireDirection::CompanionToMcu.as_byte(),
                            WIRE_SCHEMA_HASH,
                            &[0x01, 0x02],
                            &mut wire_buf,
                        )
                        .expect("encode bad version");
                        node.feed_companion_bytes(now_mcu_us, bad_ver);
                    }
                    _ => {
                        // Pre-deserialize schema hash skew (valid CRC-32C, SchemaMismatch)
                        let bad_hash = encode_raw_payload_with_header(
                            WIRE_PROTOCOL_VERSION,
                            WireDirection::CompanionToMcu.as_byte(),
                            WIRE_SCHEMA_HASH ^ 1,
                            &[0x01, 0x02],
                            &mut wire_buf,
                        )
                        .expect("encode bad schema hash");
                        node.feed_companion_bytes(now_mcu_us, bad_hash);
                    }
                }
            }

            // CompanionCommand schedule by phase
            if (3_200..3_500).contains(&phase_tick) && tick.is_multiple_of(20) {
                // Live mesh TeleopVelocity (50 Hz)
                if let Ok(Some(bytes)) =
                    core.encode_command(now_comp_us, TELEOP_MODE, &mut wire_buf)
                {
                    let cmd = decode_own_command(bytes);
                    let src_mcu_us = cmd.producer_mcu_us - cmd.source_age_us;
                    stale_teleop_cmd_stamp_us = Some(src_mcu_us.min(now_mcu_us));
                    stale_teleop_src_comp_us = Some(now_comp_us);
                    stale_teleop_zeroed = false;
                    node.feed_companion_bytes(now_mcu_us, bytes);
                    core.note_command_sent(now_comp_us);
                    last_valid_companion_rx_us = Some(cmd.producer_mcu_us.min(now_mcu_us));
                }
            } else if (3_500..4_150).contains(&phase_tick) {
                // Stale mesh sticks: Ping heartbeats continue every 25 ticks above, while bbnav
                // either stops forwarding TeleopVelocity or relays the frozen mesh timestamp.
                if tick.is_multiple_of(40)
                    && let Some(frozen_comp_us) = stale_teleop_src_comp_us
                    && let Ok(Some(bytes)) = core.encode_command_with_source(
                        now_comp_us,
                        frozen_comp_us,
                        TELEOP_MODE,
                        &mut wire_buf,
                    )
                {
                    // The MCU ages the stick from `producer - source_age`; track that exactly.
                    let cmd = decode_own_command(bytes);
                    stale_teleop_cmd_stamp_us =
                        Some((cmd.producer_mcu_us - cmd.source_age_us).min(now_mcu_us));
                    node.feed_companion_bytes(now_mcu_us, bytes);
                    core.note_command_sent(now_comp_us);
                    last_valid_companion_rx_us = Some(cmd.producer_mcu_us.min(now_mcu_us));
                }
            } else if (5_200..5_500).contains(&phase_tick) && tick.is_multiple_of(25) {
                // Non-finite companion velocity setpoint injection -> must trip McuFailsafe. The
                // core refuses non-finite modes, so its finite frame is rewritten with the same seq.
                let bad_val = match (tick / 25) % 3 {
                    0 => f32::NAN,
                    1 => f32::INFINITY,
                    _ => f32::NEG_INFINITY,
                };
                if let Ok(Some(bytes)) = core.encode_command(now_comp_us, AUTO_MODE, &mut wire_buf)
                {
                    let mut cmd = decode_own_command(bytes);
                    cmd.mode = CompanionMode::AutonomousVelocity {
                        vx_m_s: bad_val,
                        vy_m_s: 0.5,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.1,
                    };
                    let mut bad = [0u8; MAX_WIRE_FRAME_LEN];
                    let bytes = encode_companion_frame(&CompanionFrame::Command(cmd), &mut bad)
                        .expect("encode NaN cmd");
                    node.feed_companion_bytes(now_mcu_us, bytes);
                    core.note_command_sent(now_comp_us);
                    last_valid_companion_rx_us = Some(cmd.producer_mcu_us.min(now_mcu_us));
                }
            } else if !in_dead_producer && tick.is_multiple_of(20) {
                // Nominal 50 Hz CompanionAutonomous (holding neutral until the initial RC arm
                // transition at tick 60 completes per #85, with occasional +8 ms clock-skewed
                // timestamp injected on its own frame during compound fault phase)
                stale_teleop_cmd_stamp_us = None;
                stale_teleop_src_comp_us = None;
                let nominal_mode = if tick < 80 {
                    CompanionMode::HoldPosition
                } else {
                    AUTO_MODE
                };
                let skew_us = if phase_tick >= 6_000 && rng.next_range(8) == 0 {
                    8_000
                } else {
                    0
                };
                if let Ok(Some(bytes)) =
                    core.encode_command(now_comp_us, nominal_mode, &mut wire_buf)
                {
                    let mut cmd = decode_own_command(bytes);
                    cmd.producer_mcu_us = cmd.producer_mcu_us.saturating_add(skew_us);
                    let mut skewed = [0u8; MAX_WIRE_FRAME_LEN];
                    let bytes = if skew_us == 0 {
                        bytes
                    } else {
                        encode_companion_frame(&CompanionFrame::Command(cmd), &mut skewed)
                            .expect("encode skewed cmd")
                    };
                    node.feed_companion_bytes(now_mcu_us, bytes);
                    core.note_command_sent(now_comp_us);
                    last_valid_companion_rx_us = Some(cmd.producer_mcu_us.min(now_mcu_us));
                }
            }
        }

        // --- 3. Step 1 kHz MCU Reflex Loop (McuTelemetry every 4th tick, as the firmware) ---
        let (out, safe_env) = step_mcu(&mut node, &core, tick, now_mcu_us);

        // --- 4. Verify Per-Tick Safety & Output Invariants ---
        if !safe_env.is_all_finite() {
            nan_or_inf_outputs += 1;
        }
        if (!out.armed
            || matches!(
                out.command,
                MuxCommand::CompanionAutonomous(AutonomousAction::Disarm)
            ))
            && (!safe_env.is_zero_motion() || safe_env.is_armed())
        {
            uncommanded_disarmed_pulses += 1;
        }
        if matches!(out.authority(), ControlAuthority::McuFailsafe) && !safe_env.is_zero_motion() {
            authority_cross_mix_violations += 1;
        }
        if matches!(out.authority(), ControlAuthority::DirectCrsfOverride)
            != expected_override_switch_high
        {
            authority_cross_mix_violations += 1;
        }
        if out.authority() != safe_env.authority() {
            authority_cross_mix_violations += 1;
        }
        match safe_env.demand() {
            SafeDemand::DirectCrsf(_)
                if !matches!(out.authority(), ControlAuthority::DirectCrsfOverride) =>
            {
                authority_cross_mix_violations += 1;
            }
            SafeDemand::CompanionTeleop(_)
            | SafeDemand::CompanionAutonomous(_)
            | SafeDemand::McuFailsafe(_)
                if matches!(out.authority(), ControlAuthority::DirectCrsfOverride) =>
            {
                authority_cross_mix_violations += 1;
            }
            _ => {}
        }

        // Immediate <= 1-tick CRSF override preemption check
        if injected_valid_override_this_tick
            && out.authority() != ControlAuthority::DirectCrsfOverride
        {
            max_override_preempt_ticks = max_override_preempt_ticks.max(1);
        }

        // Companion blackout / wire-pull / dead-producer discrete-tick McuFailsafe check:
        // `crsf-mux` holds fresh authority inclusively through `200_000 us`, transitions on the
        // first discrete tick strictly past `200_000 us` (`(200_000, 200_000 + dt_us]`), and must
        // remain in zero-motion `McuFailsafe` for every remaining tick of the outage whenever
        // the pilot's override switch is low (`!expected_override_switch_high`).
        if (in_kill9_blackout || in_wire_pull || in_dead_producer) && !expected_override_switch_high
        {
            let hb_age_us = last_valid_companion_rx_us
                .map(|rx| now_mcu_us.saturating_sub(rx))
                .unwrap_or(0);
            if awaiting_blackout_failsafe {
                if hb_age_us <= COMPANION_TIMEOUT_US {
                    if out.authority() == ControlAuthority::McuFailsafe {
                        min_blackout_to_failsafe_us = min_blackout_to_failsafe_us.min(hb_age_us);
                        deadline_window_violations += 1;
                        awaiting_blackout_failsafe = false;
                    }
                } else if out.authority() == ControlAuthority::McuFailsafe
                    && safe_env.is_zero_motion()
                {
                    min_blackout_to_failsafe_us = min_blackout_to_failsafe_us.min(hb_age_us);
                    max_blackout_to_failsafe_us = max_blackout_to_failsafe_us.max(hb_age_us);
                    if hb_age_us > COMPANION_TIMEOUT_US + dt_us {
                        deadline_window_violations += 1;
                    }
                    awaiting_blackout_failsafe = false;
                } else {
                    deadline_window_violations += 1;
                    max_blackout_to_failsafe_us = max_blackout_to_failsafe_us.max(hb_age_us);
                }
            } else if out.authority() != ControlAuthority::McuFailsafe || !safe_env.is_zero_motion()
            {
                deadline_window_violations += 1;
            }
        }

        // Stale mesh TeleopVelocity discrete-tick zero-velocity deadman check:
        // `crsf-mux` preserves commanded velocity through `300_000 us`, zeroes velocity on the
        // first discrete tick strictly past `300_000 us` (`(300_000, 300_000 + dt_us]`), and must
        // keep velocity clamped to `0.0` in `CompanionTeleop` across all subsequent stale ticks
        // while the pilot's override switch is low (`!expected_override_switch_high`).
        if (3_500..4_150).contains(&phase_tick)
            && !expected_override_switch_high
            && let Some(frozen_ts) = stale_teleop_cmd_stamp_us
        {
            let age_us = now_mcu_us.saturating_sub(frozen_ts);
            if !stale_teleop_zeroed {
                if age_us <= TELEOP_DEADMAN_US {
                    if out.teleop_deadman_active()
                        || safe_env.is_zero_motion()
                        || out.authority() != ControlAuthority::CompanionTeleop
                    {
                        min_stale_teleop_to_zero_us = min_stale_teleop_to_zero_us.min(age_us);
                        deadline_window_violations += 1;
                        stale_teleop_zeroed = true;
                    }
                } else if out.teleop_deadman_active()
                    && safe_env.is_zero_motion()
                    && out.authority() == ControlAuthority::CompanionTeleop
                {
                    min_stale_teleop_to_zero_us = min_stale_teleop_to_zero_us.min(age_us);
                    max_stale_teleop_to_zero_us = max_stale_teleop_to_zero_us.max(age_us);
                    if age_us > TELEOP_DEADMAN_US + dt_us {
                        deadline_window_violations += 1;
                    }
                    stale_teleop_zeroed = true;
                } else {
                    deadline_window_violations += 1;
                    max_stale_teleop_to_zero_us = max_stale_teleop_to_zero_us.max(age_us);
                }
            } else if !out.teleop_deadman_active()
                || !safe_env.is_zero_motion()
                || out.authority() != ControlAuthority::CompanionTeleop
            {
                deadline_window_violations += 1;
            }
        }

        prev_authority = out.authority();

        // --- 5. Companion RX Scheduling: the MCU's TX at `now_mcu_us` is queued in FIFO serial
        // order for a symmetric 90 us return leg (180 us nominal RTT), with an occasional
        // > 5_000 us OS scheduling spike during the compound stochastic phase, and released only
        // once `now_comp_us` reaches its scheduled receive timestamp.
        mcu_tx_scratch.clear();
        node.poll_companion_tx(now_mcu_us, &mut mcu_tx_scratch);
        if !mcu_tx_scratch.is_empty() {
            let return_delay_us = if phase_tick >= 6_000 && rng.next_range(12) == 0 {
                7_500
            } else {
                90
            };
            schedule_mcu_reply(
                &mut mcu_reply_queue,
                now_comp_us,
                return_delay_us,
                mcu_tx_scratch.clone(),
            );
        }
        if in_dead_producer {
            let snap_now = core.snapshot(now_comp_us);
            if snap_now.tx_commands_sent != dead_producer_cmds_start {
                deadline_window_violations += 1;
            }
            if tick.is_multiple_of(25) {
                if !ping_sent_this_tick {
                    deadline_window_violations += 1;
                }
                pending_dead_producer_ping_samples = Some(snap_now.valid_clock_samples);
            }
            if phase_tick == 1_349 {
                let phase_clean = !awaiting_blackout_failsafe
                    && pending_dead_producer_ping_samples.is_none()
                    && snap_now.tx_hellos_sent > dead_producer_hellos_start
                    && deadline_window_violations == dead_producer_violations_start
                    && authority_cross_mix_violations == dead_producer_cross_mix_start
                    && nan_or_inf_outputs == dead_producer_nan_start
                    && uncommanded_disarmed_pulses == dead_producer_disarmed_start;
                if phase_clean {
                    dead_producer_phases = dead_producer_phases.saturating_add(1);
                } else {
                    deadline_window_violations += 1;
                }
            }
        }
    }

    let now_comp_us_final = (now_mcu_us as i128 - i128::from(true_mcu_minus_companion_us)) as u64;
    let transitions = node.mux().transitions();
    CampaignReport {
        seed,
        ticks_executed: ticks,
        min_blackout_to_failsafe_us: if min_blackout_to_failsafe_us == u64::MAX {
            0
        } else {
            min_blackout_to_failsafe_us
        },
        max_blackout_to_failsafe_us,
        min_stale_teleop_to_zero_us: if min_stale_teleop_to_zero_us == u64::MAX {
            0
        } else {
            min_stale_teleop_to_zero_us
        },
        max_stale_teleop_to_zero_us,
        deadline_window_violations,
        max_override_preempt_ticks,
        failsafe_transitions: transitions.to_mcu_failsafe,
        dead_producer_phases,
        teleop_deadman_activations: transitions.teleop_deadman_activations,
        override_activations: transitions.to_direct_crsf_override,
        crc_error_count: node.crc_error_count(),
        schema_mismatch_count: node.schema_mismatch_count(),
        wrong_direction_count: node.wrong_direction_count(),
        max_loop_dt_us: node.max_loop_dt_us(),
        observed_telemetry_frames,
        observed_telemetry_max_loop_dt_us,
        clock_sync_valid_samples: core.snapshot(now_comp_us_final).valid_clock_samples,
        nan_or_inf_outputs,
        uncommanded_disarmed_pulses,
        authority_cross_mix_violations,
    }
}

fn pitch_from_rng(rng: &mut SplitMix64, override_high: bool) -> u16 {
    if override_high {
        (CRSF_TICKS_MIN + (rng.next_range(1600) as u16)).min(CRSF_TICKS_MAX)
    } else {
        CRSF_TICKS_MID
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    #[test]
    fn seeded_100k_tick_multi_fault_campaign_holds_all_safety_invariants() {
        let report_a = run_fault_campaign(0xB07B_071C_5EED_0001, 100_000);
        let report_a_repeat = run_fault_campaign(0xB07B_071C_5EED_0001, 100_000);
        assert_eq!(
            report_a, report_a_repeat,
            "campaign must be bit-for-bit deterministic for a fixed seed"
        );
        assert!(
            report_a.invariants_hold(),
            "100k-tick campaign violated safety invariants: {report_a:?}"
        );
        assert_eq!(report_a.ticks_executed, 100_000);
        assert_eq!(report_a.max_loop_dt_us, 1_420);
        assert!(report_a.min_blackout_to_failsafe_us > 200_000);
        assert!(report_a.max_blackout_to_failsafe_us <= 200_000 + 1_420);
        assert!(report_a.min_stale_teleop_to_zero_us > 300_000);
        assert!(report_a.max_stale_teleop_to_zero_us <= 300_000 + 1_420);
        assert_eq!(report_a.deadline_window_violations, 0);
        assert!(report_a.failsafe_transitions >= 30);
        assert_eq!(report_a.dead_producer_phases, 10);
        assert!(report_a.teleop_deadman_activations >= 10);
        assert!(report_a.override_activations >= 100);
        // Determinism pins for this seed (re-measured in #47 on `CompanionTrunkCore` /
        // `McuRcEndpoint` and in #88 after silence-recovery `Hello` shifted TX ticks), not
        // requirement limits.
        assert_eq!(report_a.crc_error_count, 847);
        assert_eq!(report_a.schema_mismatch_count, 2_393);
        assert!(report_a.wrong_direction_count >= 1_000);

        // Second independent seed (20,000 ticks) confirms seed independence
        let report_b = run_fault_campaign(0xCAFE_BABE_1234_5678, 20_000);
        assert!(
            report_b.invariants_hold(),
            "secondary seed campaign violated safety invariants: {report_b:?}"
        );
        assert_eq!(report_b.dead_producer_phases, 2);
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    #[test]
    fn dead_producer_phase_enters_failsafe_at_exact_age_and_fails_when_skipped() {
        let seed = 0xB07B_071C_5EED_0001;
        let mut pre_outage_cmd: Option<(u64, CompanionCommand)> = None;
        let mut prev_now_mcu_us: Option<u64> = None;
        let mut first_fs_age: Option<(u64, u64)> = None;
        let mut ticks_in_phase = 0u32;

        let report = run_fault_campaign_with_step(seed, 10_000, |node, _core, tick, now_mcu_us| {
            let step_dt_us = prev_now_mcu_us.map_or(1_000, |prev| now_mcu_us - prev);
            prev_now_mcu_us = Some(now_mcu_us);
            let (out, env) = node.step_1khz(now_mcu_us);

            if tick == 899 {
                pre_outage_cmd = node.last_command();
                assert!(
                    pre_outage_cmd.is_some(),
                    "must have a valid pre-outage command before dead-producer phase"
                );
            } else if (900..1_350).contains(&tick) {
                ticks_in_phase += 1;
                let (rx_us, cmd) = pre_outage_cmd.expect("captured at tick 899");
                assert_eq!(
                    node.last_command(),
                    Some((rx_us, cmd)),
                    "zero new commands may reach the MCU during dead-producer phase (tick {tick})"
                );
                let stamp_us = cmd.producer_mcu_us.min(rx_us);
                let age_us = now_mcu_us - stamp_us;
                if age_us <= COMPANION_TIMEOUT_US {
                    assert_eq!(
                        out.authority(),
                        ControlAuthority::CompanionAutonomous,
                        "must retain CompanionAutonomous through <= 200_000 us (age {age_us} us)"
                    );
                } else {
                    assert_eq!(
                        out.authority(),
                        ControlAuthority::McuFailsafe,
                        "must enter and hold McuFailsafe past 200_000 us (age {age_us} us)"
                    );
                    assert!(env.is_zero_motion(), "McuFailsafe must hold zero motion");
                    if first_fs_age.is_none() {
                        first_fs_age = Some((age_us, step_dt_us));
                    }
                }
            }
            (out, env)
        });

        assert_eq!(ticks_in_phase, 450);
        assert!(
            report.invariants_hold(),
            "full 10k run must pass: {report:?}"
        );
        assert_eq!(report.dead_producer_phases, 1);
        // Last nominal command arrives at tick 880 with ClockSync's conservative producer_mcu_us
        // stamp (earlier than rx_us by the half-RTT + drift margin), and ticks 881..=1_080 have no
        // jitter triggers (777 < 880; 997 + 333 = 1_330 > 1_080), so step_dt_us is 1_000 us and
        // failsafe starts on the first discrete tick strictly past 200_000 us within (200_000, 201_000].
        let (age_us, step_dt_us) = first_fs_age.expect("dead-producer phase must enter failsafe");
        assert_eq!(step_dt_us, 1_000);
        assert!(
            age_us > COMPANION_TIMEOUT_US && age_us <= COMPANION_TIMEOUT_US + step_dt_us,
            "dead-producer failsafe age {age_us} us outside (200_000, {}]",
            COMPANION_TIMEOUT_US + step_dt_us
        );

        // Truncated runs ending before the first dead-producer phase completes must report 0 and fail.
        for short_ticks in [899_u64, 1_349_u64] {
            let truncated = run_fault_campaign(seed, short_ticks);
            assert_eq!(truncated.dead_producer_phases, 0);
            assert!(!truncated.invariants_hold());
        }

        // Independently zeroing only `dead_producer_phases` on a passing full report must fail.
        let mut zeroed = report;
        zeroed.dead_producer_phases = 0;
        assert!(!zeroed.invariants_hold());
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    #[test]
    fn fault_campaign_negative_controls_reject_overdue_failsafe_missed_deadman_delayed_override_and_invalid_outputs()
     {
        use bbcore::{SafeAutonomousDemand, VelocitySetpoint};

        let seed = 0xB07B_071C_5EED_0001;
        let ticks = 10_000;

        // Baseline: same seed and duration pass cleanly unaltered.
        let baseline = run_fault_campaign(seed, ticks);
        assert!(
            baseline.invariants_hold(),
            "unaltered 10k-tick baseline must pass: {baseline:?}"
        );

        let fake_vel = VelocitySetpoint {
            vx_m_s: 1.4,
            vy_m_s: -0.3,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.25,
        };

        // 1. Overdue blackout failsafe (> 200_000 + dt_us): suppress McuFailsafe for 5 ticks when
        //    the first kill-9 blackout (last command at tick 1_480 -> expiry ~1_681) crosses 200 ms.
        let mut suppressed_failsafe_ticks = 0u32;
        let overdue_fs =
            run_fault_campaign_with_step(seed, ticks, |node, _core, tick, now_mcu_us| {
                let (out, env) = node.step_1khz(now_mcu_us);
                if (1_675..1_730).contains(&tick)
                    && out.authority() == ControlAuthority::McuFailsafe
                    && suppressed_failsafe_ticks < 5
                {
                    suppressed_failsafe_ticks += 1;
                    let bogus_out = MuxOutput {
                        armed: true,
                        has_launched: true,
                        command: MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(
                            fake_vel,
                        )),
                    };
                    return (bogus_out, bogus_out.safe_envelope());
                }
                (out, env)
            });
        assert_eq!(suppressed_failsafe_ticks, 5);
        assert!(overdue_fs.deadline_window_violations >= 5);
        assert!(
            overdue_fs.max_blackout_to_failsafe_us > 200_000 + u64::from(overdue_fs.max_loop_dt_us)
        );
        assert!(!overdue_fs.invariants_hold());

        // 2. Missed stale-teleop deadman (> 300_000 + dt_us): keep non-zero velocity alive for
        //    5 ticks after the 300 ms teleop stick deadman activates.
        let mut suppressed_deadman_ticks = 0u32;
        let missed_deadman =
            run_fault_campaign_with_step(seed, ticks, |node, _core, tick, now_mcu_us| {
                let (out, env) = node.step_1khz(now_mcu_us);
                if (3_750..3_850).contains(&tick)
                    && out.teleop_deadman_active()
                    && suppressed_deadman_ticks < 5
                {
                    suppressed_deadman_ticks += 1;
                    let bogus_out = MuxOutput {
                        armed: true,
                        has_launched: true,
                        command: MuxCommand::CompanionTeleop {
                            velocity: fake_vel,
                            deadman_active: false,
                        },
                    };
                    return (bogus_out, bogus_out.safe_envelope());
                }
                (out, env)
            });
        assert_eq!(suppressed_deadman_ticks, 5);
        assert!(missed_deadman.deadline_window_violations >= 5);
        assert!(
            missed_deadman.max_stale_teleop_to_zero_us
                > 300_000 + u64::from(missed_deadman.max_loop_dt_us)
        );
        assert!(!missed_deadman.invariants_hold());

        // 3. Delayed 1-tick CRSF override preemption: return CompanionAutonomous on the first
        //    override tick in the rapid-toggle phase (4_200..5_200).
        let mut delayed_override = false;
        let late_override =
            run_fault_campaign_with_step(seed, ticks, |node, _core, tick, now_mcu_us| {
                let (out, env) = node.step_1khz(now_mcu_us);
                if (4_200..5_200).contains(&tick)
                    && out.authority() == ControlAuthority::DirectCrsfOverride
                    && !delayed_override
                {
                    delayed_override = true;
                    let bogus_out = MuxOutput {
                        armed: true,
                        has_launched: true,
                        command: MuxCommand::CompanionAutonomous(AutonomousAction::HoldPosition),
                    };
                    return (bogus_out, bogus_out.safe_envelope());
                }
                (out, env)
            });
        assert!(delayed_override);
        assert!(late_override.max_override_preempt_ticks >= 1);
        assert!(late_override.authority_cross_mix_violations >= 1);
        assert!(!late_override.invariants_hold());

        // 4a. Non-finite SafeEnvelope output on a single nominal tick.
        let mut injected_nan = false;
        let nan_out = run_fault_campaign_with_step(seed, ticks, |node, _core, tick, now_mcu_us| {
            let (out, env) = node.step_1khz(now_mcu_us);
            if tick == 500 {
                injected_nan = true;
                let nan_env = SafeEnvelope::companion_autonomous(SafeAutonomousDemand::Velocity(
                    VelocitySetpoint {
                        vx_m_s: f32::NAN,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                ));
                return (out, nan_env);
            }
            (out, env)
        });
        assert!(injected_nan);
        assert!(nan_out.nan_or_inf_outputs >= 1);
        assert!(!nan_out.invariants_hold());

        // 4b. Uncommanded motion while disarmed on a pre-arm tick.
        let mut injected_disarmed_pulse = false;
        let disarmed_pulse =
            run_fault_campaign_with_step(seed, ticks, |node, _core, _tick, now_mcu_us| {
                let (out, env) = node.step_1khz(now_mcu_us);
                if !out.armed && !injected_disarmed_pulse {
                    injected_disarmed_pulse = true;
                    let bogus_env = SafeEnvelope::companion_autonomous(
                        SafeAutonomousDemand::Velocity(fake_vel),
                    );
                    return (out, bogus_env);
                }
                (out, env)
            });
        assert!(injected_disarmed_pulse);
        assert!(disarmed_pulse.uncommanded_disarmed_pulses >= 1);
        assert!(!disarmed_pulse.invariants_hold());

        // 5a. Overdue dead-producer failsafe (> 200_000 + dt_us): suppress McuFailsafe for 5 ticks
        //     when the dead-producer phase (900..1_350, last command at 880 -> expiry at tick 1_080)
        //     times out.
        let mut suppressed_dp_ticks = 0u32;
        let overdue_dp =
            run_fault_campaign_with_step(seed, ticks, |node, _core, tick, now_mcu_us| {
                let (out, env) = node.step_1khz(now_mcu_us);
                if (1_075..1_130).contains(&tick)
                    && out.authority() == ControlAuthority::McuFailsafe
                    && suppressed_dp_ticks < 5
                {
                    suppressed_dp_ticks += 1;
                    let bogus_out = MuxOutput {
                        armed: true,
                        has_launched: true,
                        command: MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(
                            fake_vel,
                        )),
                    };
                    return (bogus_out, bogus_out.safe_envelope());
                }
                (out, env)
            });
        assert_eq!(suppressed_dp_ticks, 5);
        assert!(overdue_dp.deadline_window_violations >= 5);
        assert!(
            overdue_dp.max_blackout_to_failsafe_us > 200_000 + u64::from(overdue_dp.max_loop_dt_us)
        );
        assert_eq!(overdue_dp.dead_producer_phases, 0);
        assert!(!overdue_dp.invariants_hold());

        // 5b. Post-failsafe authority escape during dead-producer phase (tick 1_150).
        let mut escaped_dp = false;
        let escape_dp =
            run_fault_campaign_with_step(seed, ticks, |node, _core, tick, now_mcu_us| {
                let (out, env) = node.step_1khz(now_mcu_us);
                if tick == 1_150 {
                    escaped_dp = true;
                    let bogus_out = MuxOutput {
                        armed: true,
                        has_launched: true,
                        command: MuxCommand::CompanionAutonomous(AutonomousAction::Velocity(
                            fake_vel,
                        )),
                    };
                    return (bogus_out, bogus_out.safe_envelope());
                }
                (out, env)
            });
        assert!(escaped_dp);
        assert!(escape_dp.deadline_window_violations >= 1);
        assert_eq!(escape_dp.dead_producer_phases, 0);
        assert!(!escape_dp.invariants_hold());

        // 5c. Dropped Pong reply during dead-producer phase: drain outbound MCU TX on tick 1_000
        //     so Step 5 observes empty RX and misses the scheduled ClockSync sample.
        let mut dropped_pong = false;
        let lost_pong =
            run_fault_campaign_with_step(seed, ticks, |node, _core, tick, now_mcu_us| {
                let (out, env) = node.step_1khz(now_mcu_us);
                if tick == 1_000 {
                    dropped_pong = true;
                    let mut sink = Vec::new();
                    node.poll_companion_tx(now_mcu_us, &mut sink);
                }
                (out, env)
            });
        assert!(dropped_pong);
        assert!(lost_pong.deadline_window_violations >= 1);
        assert_eq!(lost_pong.dead_producer_phases, 0);
        assert!(!lost_pong.invariants_hold());

        // 5d. Sticky cross-cycle failure: a clean cycle 1 (20k ticks) cannot mask a cycle-0 Pong drop.
        let baseline_20k = run_fault_campaign(seed, 20_000);
        assert!(baseline_20k.invariants_hold());
        assert_eq!(baseline_20k.dead_producer_phases, 2);
        let sticky_fail =
            run_fault_campaign_with_step(seed, 20_000, |node, _core, tick, now_mcu_us| {
                let (out, env) = node.step_1khz(now_mcu_us);
                if tick == 1_000 {
                    let mut sink = Vec::new();
                    node.poll_companion_tx(now_mcu_us, &mut sink);
                }
                (out, env)
            });
        assert_eq!(sticky_fail.dead_producer_phases, 1);
        assert!(sticky_fail.deadline_window_violations >= 1);
        assert!(!sticky_fail.invariants_hold());

        // 5e. Pre-expiry authority loss (unexpected DirectCrsfOverride), mismatched zero-motion
        //     envelopes, non-finite outputs, and disarmed-motion pulses during dead-producer must
        //     deny phase credit (0 in 10k; 1 in 20k with either cycle faulty), record a positive
        //     sticky deadline_window_violations, and fail invariants_hold().
        for fault_tick in [900_u64, 1_000, 1_079] {
            let override_10k =
                run_fault_campaign_with_step(seed, ticks, |node, _core, tick, now_mcu_us| {
                    let (mut out, env) = node.step_1khz(now_mcu_us);
                    if tick == fault_tick {
                        out.command = MuxCommand::DirectCrsfOverride(bbcore::CrsfInput {
                            override_switch_active: true,
                            ..Default::default()
                        });
                        return (out, out.safe_envelope());
                    }
                    (out, env)
                });
            assert_eq!(override_10k.dead_producer_phases, 0);
            assert!(override_10k.authority_cross_mix_violations >= 1);
            assert!(override_10k.deadline_window_violations >= 1);
            assert!(!override_10k.invariants_hold());
        }
        for fault_tick in [1_000_u64, 11_000] {
            let override_20k =
                run_fault_campaign_with_step(seed, 20_000, |node, _core, tick, now_mcu_us| {
                    let (mut out, env) = node.step_1khz(now_mcu_us);
                    if tick == fault_tick {
                        out.command = MuxCommand::DirectCrsfOverride(bbcore::CrsfInput {
                            override_switch_active: true,
                            ..Default::default()
                        });
                        return (out, out.safe_envelope());
                    }
                    (out, env)
                });
            assert_eq!(override_20k.dead_producer_phases, 1);
            assert!(override_20k.authority_cross_mix_violations >= 1);
            assert!(override_20k.deadline_window_violations >= 1);
            assert!(!override_20k.invariants_hold());
        }

        // Mismatched zero-motion envelope at pre-expiry (1_000) and post-failsafe (1_150).
        let mismatch_pre =
            run_fault_campaign_with_step(seed, ticks, |node, _core, tick, now_mcu_us| {
                let (out, env) = node.step_1khz(now_mcu_us);
                if tick == 1_000 {
                    return (out, SafeEnvelope::disarmed(ControlAuthority::McuFailsafe));
                }
                (out, env)
            });
        assert_eq!(mismatch_pre.dead_producer_phases, 0);
        assert!(mismatch_pre.authority_cross_mix_violations >= 1);
        assert!(mismatch_pre.deadline_window_violations >= 1);
        assert!(!mismatch_pre.invariants_hold());

        let mismatch_post =
            run_fault_campaign_with_step(seed, ticks, |node, _core, tick, now_mcu_us| {
                let (out, env) = node.step_1khz(now_mcu_us);
                if tick == 1_150 {
                    return (
                        out,
                        SafeEnvelope::companion_autonomous(SafeAutonomousDemand::HoldPosition),
                    );
                }
                (out, env)
            });
        assert_eq!(mismatch_post.dead_producer_phases, 0);
        assert!(mismatch_post.authority_cross_mix_violations >= 1);
        assert!(mismatch_post.deadline_window_violations >= 1);
        assert!(!mismatch_post.invariants_hold());

        // Non-finite output inside dead-producer (isolated from cross-mix and disarmed pulses).
        for (dur, fault_tick, expected_phases) in [(ticks, 1_000_u64, 0_u32), (20_000, 11_000, 1)] {
            let nan_dp =
                run_fault_campaign_with_step(seed, dur, |node, _core, tick, now_mcu_us| {
                    let (out, env) = node.step_1khz(now_mcu_us);
                    if tick == fault_tick {
                        let nan_env = SafeEnvelope::companion_autonomous(
                            SafeAutonomousDemand::Velocity(VelocitySetpoint {
                                vx_m_s: f32::NAN,
                                vy_m_s: 0.0,
                                vz_m_s: 0.0,
                                yaw_rate_rad_s: 0.0,
                            }),
                        );
                        return (out, nan_env);
                    }
                    (out, env)
                });
            assert_eq!(nan_dp.dead_producer_phases, expected_phases);
            assert!(nan_dp.nan_or_inf_outputs >= 1);
            assert_eq!(nan_dp.authority_cross_mix_violations, 0);
            assert_eq!(nan_dp.uncommanded_disarmed_pulses, 0);
            assert!(nan_dp.deadline_window_violations >= 1);
            assert!(!nan_dp.invariants_hold());
        }

        // Disarmed-motion pulse inside dead-producer (isolated from cross-mix and NaN).
        for (dur, fault_tick, expected_phases) in [(ticks, 1_000_u64, 0_u32), (20_000, 11_000, 1)] {
            let disarmed_dp =
                run_fault_campaign_with_step(seed, dur, |node, _core, tick, now_mcu_us| {
                    let (out, env) = node.step_1khz(now_mcu_us);
                    if tick == fault_tick {
                        let bogus_out = MuxOutput {
                            armed: false,
                            has_launched: true,
                            command: MuxCommand::CompanionAutonomous(AutonomousAction::Disarm),
                        };
                        let bogus_env = SafeEnvelope::companion_autonomous(
                            SafeAutonomousDemand::Velocity(fake_vel),
                        );
                        return (bogus_out, bogus_env);
                    }
                    (out, env)
                });
            assert_eq!(disarmed_dp.dead_producer_phases, expected_phases);
            assert!(disarmed_dp.uncommanded_disarmed_pulses >= 1);
            assert_eq!(disarmed_dp.authority_cross_mix_violations, 0);
            assert_eq!(disarmed_dp.nan_or_inf_outputs, 0);
            assert!(disarmed_dp.deadline_window_violations >= 1);
            assert!(!disarmed_dp.invariants_hold());
        }

        // 5f. Saturation boundary on matched ClockSync sample increment check: MAX-1 -> MAX
        //     passes while saturated MAX -> MAX (unobservable increment) is rejected.
        assert!(clock_sample_advanced_by_one(0, 1));
        assert!(!clock_sample_advanced_by_one(5, 5));
        assert!(clock_sample_advanced_by_one(u32::MAX - 1, u32::MAX));
        assert!(!clock_sample_advanced_by_one(u32::MAX, u32::MAX));
        assert!(!clock_sample_advanced_by_one(u32::MAX, 0));
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    #[test]
    fn delayed_mcu_reply_queue_enforces_arrival_boundary_and_fifo_ordering() {
        let encode_telem = |uptime_us: u64, max_loop_dt_us: u16| -> Vec<u8> {
            let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
            let frame = McuFrame::Telemetry(McuTelemetry {
                uptime_us,
                domain: Some(VehicleDomain::Rover),
                param_status: bbwire::ParamLoadStatus::Loaded,
                active_authority: ControlAuthority::CompanionAutonomous,
                armed: true,
                arm_blockers: 0,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: bbwire::ImuTelemetry::Unavailable,
                imu_fault_count: 0,
                loop_dt_us: 1_000,
                max_loop_dt_us,
                failsafe_count: 0,
                crc_error_count: 0,
                schema_mismatch_count: 0,
            });
            encode_mcu_frame(&frame, &mut buf)
                .expect("encode telemetry")
                .to_vec()
        };

        let mut core = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        let mut queue: VecDeque<SoakRxChunk> = VecDeque::new();
        let mut observed_frames = 0u32;
        let mut observed_max_dt = 0u16;

        // Empty chunks are ignored.
        schedule_mcu_reply(&mut queue, 250_000, 90, Vec::new());
        assert!(queue.is_empty());

        // Exact boundary check: hidden at `arrival - 1`, released at `arrival` equality.
        schedule_mcu_reply(&mut queue, 250_000, 7_500, encode_telem(1_000_000, 1_150));
        assert_eq!(queue.len(), 1);
        assert_eq!(queue[0].rx_companion_us, 257_500);

        drain_due_mcu_replies(
            &mut queue,
            257_499,
            &mut core,
            &mut observed_frames,
            &mut observed_max_dt,
        );
        assert_eq!(queue.len(), 1);
        assert_eq!(observed_frames, 0);
        assert_eq!(observed_max_dt, 0);
        assert!(core.observe_state(257_499).telemetry.is_none());

        drain_due_mcu_replies(
            &mut queue,
            257_500,
            &mut core,
            &mut observed_frames,
            &mut observed_max_dt,
        );
        assert!(queue.is_empty());
        assert_eq!(observed_frames, 1);
        assert_eq!(observed_max_dt, 1_150);
        let obs_first = core.observe_state(257_500);
        let stable_epoch = obs_first.boot_session_epoch;
        assert_eq!(
            obs_first.telemetry.map(|(t, rx)| (t.uptime_us, rx)),
            Some((1_000_000, 257_500))
        );

        // Overlapping delays: a nominal reply emitted while an earlier 7_500 us spike is in flight
        // must clamp to the tail's arrival timestamp (no overtaking), while a subsequent spike
        // whose raw arrival is later keeps its own later timestamp.
        schedule_mcu_reply(&mut queue, 260_000, 7_500, encode_telem(1_004_000, 1_200));
        schedule_mcu_reply(&mut queue, 264_000, 90, encode_telem(1_008_000, 1_350));
        schedule_mcu_reply(&mut queue, 265_000, 7_500, encode_telem(1_012_000, 1_420));
        assert_eq!(queue.len(), 3);
        assert_eq!(queue[0].rx_companion_us, 267_500);
        assert_eq!(queue[1].rx_companion_us, 267_500);
        assert_eq!(queue[2].rx_companion_us, 272_500);

        // Past chunk 2's raw 264_090 us arrival and at chunk 1's `arrival - 1`: nothing released.
        for now in [264_090_u64, 267_499] {
            drain_due_mcu_replies(
                &mut queue,
                now,
                &mut core,
                &mut observed_frames,
                &mut observed_max_dt,
            );
            assert_eq!(queue.len(), 3);
            assert_eq!(observed_frames, 1);
            assert_eq!(
                core.observe_state(now)
                    .telemetry
                    .map(|(t, rx)| (t.uptime_us, rx)),
                Some((1_000_000, 257_500))
            );
        }

        // At 267_500: chunks 1 and 2 release in FIFO order (1_004_000 then 1_008_000) with zero
        // boot-session uptime regression; chunk 3 stays queued until 272_500.
        drain_due_mcu_replies(
            &mut queue,
            267_500,
            &mut core,
            &mut observed_frames,
            &mut observed_max_dt,
        );
        assert_eq!(queue.len(), 1);
        assert_eq!(observed_frames, 3);
        assert_eq!(observed_max_dt, 1_350);
        let obs_mid = core.observe_state(267_500);
        assert_eq!(obs_mid.boot_session_epoch, stable_epoch);
        assert_eq!(
            obs_mid.telemetry.map(|(t, rx)| (t.uptime_us, rx)),
            Some((1_008_000, 267_500))
        );

        // Chunk 3 stays hidden at 272_499 and releases at 272_500.
        drain_due_mcu_replies(
            &mut queue,
            272_499,
            &mut core,
            &mut observed_frames,
            &mut observed_max_dt,
        );
        assert_eq!(queue.len(), 1);
        assert_eq!(observed_frames, 3);

        drain_due_mcu_replies(
            &mut queue,
            272_500,
            &mut core,
            &mut observed_frames,
            &mut observed_max_dt,
        );
        assert!(queue.is_empty());
        assert_eq!(observed_frames, 4);
        assert_eq!(observed_max_dt, 1_420);
        let obs_end = core.observe_state(272_500);
        assert_eq!(obs_end.boot_session_epoch, stable_epoch);
        assert_eq!(
            obs_end.telemetry.map(|(t, rx)| (t.uptime_us, rx)),
            Some((1_012_000, 272_500))
        );

        // Oracle check: feeding an older uptime after a newer one DOES advance boot_session_epoch,
        // proving `obs_mid.boot_session_epoch == stable_epoch` above detects FIFO overtaking.
        core.ingest_rx_bytes(272_600, &encode_telem(1_004_000, 1_200));
        assert!(core.observe_state(272_600).boot_session_epoch > stable_epoch);
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    #[test]
    fn fault_campaign_seeded_delay_spike_hides_reply_until_arrival_tick() {
        let seed = 0xB07B_071C_5EED_0001;
        let mut prev_telem_rx = 0u64;
        let mut prev_telem_uptime = 0u64;
        let mut stable_epoch: Option<u64> = None;
        let mut checked_pre_arrival_ticks = 0u32;
        let mut checked_arrival_tick = false;

        let report = run_fault_campaign_with_step(seed, 10_000, |node, core, tick, now_mcu_us| {
            let now_comp_us = now_mcu_us - 750_000;
            let obs = core.observe_state(now_comp_us);
            if tick == 1 {
                stable_epoch = Some(obs.boot_session_epoch);
            } else if let Some(epoch) = stable_epoch {
                assert_eq!(
                    obs.boot_session_epoch, epoch,
                    "FIFO delayed release must never cause spurious boot_session_epoch regression at tick {tick}"
                );
            }
            if let Some((telem, rx_us)) = obs.telemetry {
                assert!(
                    rx_us <= now_comp_us,
                    "tick {tick}: telemetry rx_us {rx_us} > now_comp_us {now_comp_us}"
                );
                assert!(
                    rx_us >= prev_telem_rx,
                    "tick {tick}: telemetry rx_us regressed {rx_us} < {prev_telem_rx}"
                );
                assert!(
                    telem.uptime_us >= prev_telem_uptime,
                    "tick {tick}: telemetry uptime regressed {} < {prev_telem_uptime}",
                    telem.uptime_us
                );
                prev_telem_rx = rx_us;
                prev_telem_uptime = telem.uptime_us;
            }

            // Deterministic 7_500 us spike on tick 6_025 (now_comp_us = 6_276_900): MCU emits a
            // Pong scheduled for 6_284_400 us, followed by nominal 90 us telemetry at ticks 6_027
            // (uptime 7_028_900) and 6_031 (uptime 7_032_900) clamped behind it in FIFO order.
            // Across ticks 6_027..=6_032 (now_comp_us <= 6_283_900 < 6_284_400) none of the three
            // frames is visible; on arrival tick 6_033 (now_comp_us = 6_284_900 >= 6_284_400) all
            // three release in order: Pong is RTT-rejected (7_590 us > 5_000 us) while both
            // telemetry frames advance monotonically without changing boot_session_epoch.
            if (6_027..=6_032).contains(&tick) {
                checked_pre_arrival_ticks += 1;
                assert_eq!(obs.boot_session_epoch, 1);
                assert_eq!(obs.health.rx_frames_ok, 1_714);
                assert_eq!(obs.health.rx_telemetry_frames, 1_506);
                assert_eq!(obs.health.rx_pong_frames, 194);
                assert_eq!(obs.health.valid_clock_samples, 194);
                assert_eq!(obs.health.rejected_clock_samples, 0);
                assert_eq!(
                    obs.telemetry.map(|(t, rx)| (t.uptime_us, rx)),
                    Some((7_024_900, 6_278_400))
                );
                assert_eq!(obs.health.last_rx_age_us, Some(now_comp_us - 6_278_400));
            } else if tick == 6_033 {
                checked_arrival_tick = true;
                assert_eq!(now_comp_us, 6_284_900);
                assert_eq!(obs.boot_session_epoch, 1);
                assert_eq!(obs.health.rx_frames_ok, 1_717);
                assert_eq!(obs.health.rx_telemetry_frames, 1_508);
                assert_eq!(obs.health.rx_pong_frames, 195);
                assert_eq!(obs.health.valid_clock_samples, 194);
                assert_eq!(obs.health.rejected_clock_samples, 1);
                assert_eq!(
                    obs.telemetry.map(|(t, rx)| (t.uptime_us, rx)),
                    Some((7_032_900, 6_284_400))
                );
                assert_eq!(obs.health.last_rx_age_us, Some(500));
            }

            node.step_1khz(now_mcu_us)
        });
        assert!(report.invariants_hold());
        assert_eq!(checked_pre_arrival_ticks, 6);
        assert!(checked_arrival_tick);

        // Termination boundary: future replies queued for 6_284_400 us must not flush when the
        // campaign ends at tick 6_032 (ticks = 6_033), and appear once tick 6_033 runs (6_034).
        assert_eq!(
            run_fault_campaign(seed, 6_033).observed_telemetry_frames,
            1_506
        );
        assert_eq!(
            run_fault_campaign(seed, 6_034).observed_telemetry_frames,
            1_508
        );
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    #[test]
    fn fault_campaign_emits_no_command_at_unlocked_opportunity_and_sends_after_lock() {
        let seed = 0xB07B_071C_5EED_0001;
        let mut unlocked_opportunities_checked = 0u32;
        let mut saw_lock_before_first_cmd = false;
        let mut saw_locked_command = false;

        let report = run_fault_campaign_with_step(seed, 100, |node, core, tick, now_mcu_us| {
            let now_comp_us = now_mcu_us - 750_000;
            let snap = core.snapshot(now_comp_us);
            // Hello fires at tick 0 (HelloAck arrives at tick 1); the first post-handshake Ping
            // fires at tick 25 and its 90 us Pong locks ClockSync on tick 26. Ticks 0 and 20 hit
            // the 50 Hz (`tick % 20 == 0`) nominal command schedule while ClockSync is unlocked
            // (at tick 20 HelloAck is already complete); CompanionTrunkCore must emit zero command
            // frames (no true-time fallback), then emit a command at tick 40 once locked.
            if matches!(tick, 0 | 20) {
                if tick == 20 {
                    assert_eq!(
                        core.observe_state(now_comp_us).boot_session_epoch,
                        1,
                        "HelloAck must already be active at tick 20 so only ClockSync unlock blocks commands"
                    );
                }
                assert!(
                    !snap.clock_locked,
                    "tick {tick} must be unlocked before tick 26 Pong arrives"
                );
                assert_eq!(
                    snap.tx_commands_sent, 0,
                    "unlocked scheduled command opportunity at tick {tick} must emit zero commands"
                );
                assert!(
                    node.last_command().is_none(),
                    "simulated MCU must have received no command at unlocked tick {tick}"
                );
                unlocked_opportunities_checked += 1;
            } else if tick == 26 {
                assert!(snap.clock_locked, "tick 26 must lock after tick 25 Pong");
                assert_eq!(
                    snap.tx_commands_sent, 0,
                    "no command is scheduled between tick 20 and tick 40"
                );
                assert!(
                    node.last_command().is_none(),
                    "simulated MCU must still have received no command before tick 40"
                );
                saw_lock_before_first_cmd = true;
            } else if tick == 40 {
                assert!(snap.clock_locked, "tick 40 must remain locked");
                assert_eq!(
                    snap.tx_commands_sent, 1,
                    "first post-lock scheduled nominal command opportunity must emit one command"
                );
                let (rx_mcu_us, cmd) = node
                    .last_command()
                    .expect("simulated MCU must receive nominal command at tick 40");
                assert_eq!(
                    rx_mcu_us, now_mcu_us,
                    "tick 40 nominal command must be stamped with receive time now_mcu_us"
                );
                assert_eq!(cmd.mode, CompanionMode::HoldPosition);
                saw_locked_command = true;
            } else if tick == 80 {
                let (_, cmd) = node
                    .last_command()
                    .expect("simulated MCU must receive nominal auto command at tick 80");
                assert_eq!(cmd.mode, AUTO_MODE);
            }
            node.step_1khz(now_mcu_us)
        });

        assert_eq!(report.ticks_executed, 100);
        assert_eq!(unlocked_opportunities_checked, 2);
        assert!(saw_lock_before_first_cmd);
        assert!(saw_locked_command);
    }
}
