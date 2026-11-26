// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::physics::{SitlConfig, SitlVehicle};
use bbcore::{
    AutonomousAction, COMPANION_TIMEOUT_US, CommandMux, CrsfInput, MuxCommand, MuxOutput, RcPolicy,
    SafeDemand, SafeEnvelope, TELEOP_DEADMAN_US,
};
use bbcrsf::{
    CRSF_MAX_PACKET_LEN, CRSF_NUM_CHANNELS, CRSF_TICKS_MAX, CRSF_TICKS_MID, CRSF_TICKS_MIN,
    CrsfPacket, CrsfParser, LinkStatistics, encode_link_statistics, encode_rc_channels,
    ticks_to_bipolar, ticks_to_switch_active, ticks_to_unipolar,
};
use bbwire::{
    ClockSync, CompanionCommand, CompanionFrame, CompanionMode, ControlAuthority,
    DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US, DEFAULT_PENDING_PONGS, HelloFrame, MAX_COBS_BODY_LEN,
    MAX_WIRE_FRAME_LEN, McuFrame, McuFrameDecoder, McuTelemetry, McuTrunkEndpoint, PingFrame,
    PongFrame, VehicleDomain, WIRE_PROTOCOL_VERSION, WIRE_SCHEMA_HASH, WireDirection,
    encode_companion_frame, encode_mcu_frame, encode_raw_payload_with_header,
};

/// Deterministic `SplitMix64` PRNG for reproducible multi-seed fault campaigns without extra deps.
#[derive(Debug, Clone, Copy)]
pub struct SplitMix64 {
    state: u64,
}

impl SplitMix64 {
    pub const fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    pub fn next_range(&mut self, upper_exclusive: u64) -> u64 {
        if upper_exclusive <= 1 {
            0
        } else {
            self.next_u64() % upper_exclusive
        }
    }
}

/// Virtual 1 kHz STM32 reflex loop coupling `bbwire::McuTrunkEndpoint`, `bbcrsf::CrsfParser`,
/// `bbcore::CommandMux`, and optional [`SitlVehicle`] 6-DOF physics over raw byte streams.
#[derive(Debug)]
pub struct VirtualReflexNode {
    domain: VehicleDomain,
    wire_trunk: McuTrunkEndpoint<DEFAULT_PENDING_PONGS>,
    crsf_rx: CrsfParser,
    mux: CommandMux,
    physics: Option<SitlVehicle>,
    crsf_link_quality: u8,
    last_crsf_channels: [u16; CRSF_NUM_CHANNELS],
    crsf_crc_error_count: u32,
    last_step_us: Option<u64>,
    last_loop_dt_us: u16,
    max_loop_dt_us: u16,
    tx_wire_bytes: Vec<u8>,
}

impl VirtualReflexNode {
    pub fn new(domain: VehicleDomain) -> Self {
        Self::with_rc_policy(domain, RcPolicy::Required)
    }

    pub fn with_rc_policy(domain: VehicleDomain, rc_policy: RcPolicy) -> Self {
        Self {
            domain,
            wire_trunk: McuTrunkEndpoint::new(),
            crsf_rx: CrsfParser::new(),
            mux: CommandMux::with_rc_policy(domain, rc_policy),
            physics: None,
            crsf_link_quality: 0,
            last_crsf_channels: [CRSF_TICKS_MID; CRSF_NUM_CHANNELS],
            crsf_crc_error_count: 0,
            last_step_us: None,
            last_loop_dt_us: 1_000,
            max_loop_dt_us: 0,
            tx_wire_bytes: Vec::with_capacity(512),
        }
    }

    /// Creates a [`VirtualReflexNode`] coupled to a deterministic 6-DOF [`SitlVehicle`] so
    /// [`Self::step_1khz`] integrates multi-domain dynamics and populates live `McuTelemetry`
    /// attitude, angular rates, and specific-force acceleration.
    pub fn with_physics(domain: VehicleDomain, config: SitlConfig) -> Self {
        Self::with_physics_and_rc_policy(domain, RcPolicy::Required, config)
    }

    pub fn with_physics_and_rc_policy(
        domain: VehicleDomain,
        rc_policy: RcPolicy,
        config: SitlConfig,
    ) -> Self {
        let mut node = Self::with_rc_policy(domain, rc_policy);
        node.physics = Some(SitlVehicle::new(domain, config));
        node
    }

    pub const fn domain(&self) -> VehicleDomain {
        self.domain
    }

    pub const fn physics(&self) -> Option<&SitlVehicle> {
        self.physics.as_ref()
    }

    pub fn physics_mut(&mut self) -> Option<&mut SitlVehicle> {
        self.physics.as_mut()
    }

    pub const fn mux(&self) -> &CommandMux {
        &self.mux
    }

    pub fn mux_mut(&mut self) -> &mut CommandMux {
        &mut self.mux
    }

    pub const fn crc_error_count(&self) -> u32 {
        self.wire_trunk
            .crc_error_count()
            .saturating_add(self.crsf_crc_error_count)
    }

    pub const fn schema_mismatch_count(&self) -> u32 {
        self.wire_trunk.schema_mismatch_count()
    }

    pub const fn wrong_direction_count(&self) -> u32 {
        self.wire_trunk.wrong_direction_count()
    }

    pub const fn replayed_commands(&self) -> u32 {
        self.wire_trunk.replayed_commands()
    }

    pub const fn max_loop_dt_us(&self) -> u16 {
        self.max_loop_dt_us
    }

    pub const fn rx_wire_ok(&self) -> u32 {
        self.wire_trunk.rx_frames_ok()
    }

    pub const fn rx_wire_overflows(&self) -> u32 {
        self.wire_trunk.rx_overflows()
    }

    fn queue_wire_frame(&mut self, frame: McuFrame) {
        let mut scratch = [0u8; MAX_WIRE_FRAME_LEN];
        if let Ok(encoded) = encode_mcu_frame(&frame, &mut scratch) {
            self.tx_wire_bytes.extend_from_slice(encoded);
        }
    }

    fn apply_crsf_snapshot(&mut self, rx_us: u64) {
        let ch = self.last_crsf_channels;
        let rc = CrsfInput {
            last_frame_us: rx_us,
            link_quality: self.crsf_link_quality,
            arm_switch_active: ticks_to_switch_active(ch[4]),
            override_switch_active: ticks_to_switch_active(ch[5]),
            roll_norm: ticks_to_bipolar(ch[0]),
            pitch_norm: ticks_to_bipolar(ch[1]),
            throttle_norm: ticks_to_unipolar(ch[2]),
            yaw_norm: ticks_to_bipolar(ch[3]),
        };
        self.mux.update_crsf(rc);
    }

    /// Feeds raw companion UART bytes received at MCU monotonic timestamp `rx_us`.
    pub fn feed_companion_bytes(&mut self, rx_us: u64, bytes: &[u8]) {
        let mut scratch = [0u8; MAX_WIRE_FRAME_LEN];
        for &b in bytes {
            let step = self
                .wire_trunk
                .ingest_rx_bytes(rx_us, core::slice::from_ref(&b));
            if let Some((cmd_rx_us, cmd)) = step.latest_command {
                self.mux.update_companion_command(cmd_rx_us, cmd);
            }
            while self.wire_trunk.has_pending_pong() {
                if let Ok(Some(encoded)) = self
                    .wire_trunk
                    .encode_next_pong(rx_us.saturating_add(25), &mut scratch)
                {
                    self.tx_wire_bytes.extend_from_slice(encoded);
                } else {
                    break;
                }
            }
        }
    }

    fn handle_crsf_result(
        &mut self,
        rx_us: u64,
        res: Result<CrsfPacket, bbcrsf::CrsfError>,
    ) -> bool {
        match res {
            Ok(CrsfPacket::LinkStatistics(stats)) => {
                self.crsf_link_quality = stats.uplink_link_quality;
                if stats.uplink_link_quality == 0 {
                    self.apply_crsf_snapshot(rx_us);
                }
                false
            }
            Ok(CrsfPacket::RcChannels(channels)) => {
                self.last_crsf_channels = channels;
                self.apply_crsf_snapshot(rx_us);
                false
            }
            Ok(_) => false,
            Err(_) => {
                self.crsf_crc_error_count = self.crsf_crc_error_count.saturating_add(1);
                true
            }
        }
    }

    /// Feeds raw 420k CRSF receiver bytes received at MCU monotonic timestamp `rx_us`.
    pub fn feed_crsf_bytes(&mut self, rx_us: u64, bytes: &[u8]) {
        for &b in bytes {
            if let Some(res) = self.crsf_rx.push_byte(b) {
                let had_err = self.handle_crsf_result(rx_us, res);
                if had_err {
                    while let Some(inner) = self.crsf_rx.poll() {
                        if !self.handle_crsf_result(rx_us, inner) {
                            break;
                        }
                    }
                }
            }
        }
    }

    /// Advances the 1 kHz reflex loop to MCU monotonic timestamp `now_us`, optionally queuing
    /// an [`McuFrame::Telemetry`] packet into the outbound companion byte buffer.
    pub fn step_1khz(&mut self, now_us: u64, emit_telemetry: bool) -> (MuxOutput, SafeEnvelope) {
        let dt_u64 = self
            .last_step_us
            .and_then(|prev| now_us.checked_sub(prev))
            .unwrap_or(1_000);
        let dt_u16 = u16::try_from(dt_u64).unwrap_or(u16::MAX);
        self.last_step_us = Some(now_us);
        self.last_loop_dt_us = dt_u16;
        self.max_loop_dt_us = self.max_loop_dt_us.max(dt_u16);

        let out = self.mux.step(now_us);
        let env = out.safe_envelope();

        let (quat_wxyz, imu) = if let Some(sim) = &mut self.physics {
            let was_airborne =
                self.domain == VehicleDomain::Quadcopter && sim.state().pos_ned_m[2] < 0.0;
            let _ = sim.step(dt_u64, &env);
            let s = sim.state();
            if was_airborne && s.pos_ned_m[2] >= 0.0 && s.vel_ned_m_s[2] >= 0.0 {
                self.mux.note_touchdown();
            }
            (
                s.quat_wxyz,
                bbwire::ImuTelemetry::Sample {
                    sample_mcu_us: now_us,
                    latest_read_ok: true,
                    body_rates_rad_s: s.body_rates_rad_s,
                    accel_body_m_s2: s.accel_body_m_s2,
                    temp_c: 25.0,
                },
            )
        } else {
            ([1.0, 0.0, 0.0, 0.0], bbwire::ImuTelemetry::Unavailable)
        };

        if emit_telemetry {
            let telem = McuTelemetry {
                uptime_us: now_us,
                domain: self.domain,
                active_authority: out.authority(),
                armed: self.mux.is_armed(),
                quat_wxyz,
                imu,
                imu_fault_count: 0,
                loop_dt_us: self.last_loop_dt_us,
                max_loop_dt_us: self.max_loop_dt_us,
                failsafe_count: self.mux.transitions().to_mcu_failsafe,
                crc_error_count: self.crc_error_count(),
                schema_mismatch_count: self.schema_mismatch_count(),
            };
            self.queue_wire_frame(McuFrame::Telemetry(telem));
        }

        (out, env)
    }

    /// Drains encoded outbound `bbwire` bytes (`Pong`, `Telemetry`) queued by the MCU.
    pub fn drain_companion_tx(&mut self, dest: &mut Vec<u8>) {
        dest.extend_from_slice(&self.tx_wire_bytes);
        self.tx_wire_bytes.clear();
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

fn build_crsf_rc_bytes(
    roll: u16,
    pitch: u16,
    throttle: u16,
    yaw: u16,
    arm_high: bool,
    override_high: bool,
    out: &mut [u8; CRSF_MAX_PACKET_LEN],
) -> &[u8] {
    let mut ch = [CRSF_TICKS_MID; CRSF_NUM_CHANNELS];
    ch[0] = roll;
    ch[1] = pitch;
    ch[2] = throttle;
    ch[3] = yaw;
    ch[4] = if arm_high { 1811 } else { 172 };
    ch[5] = if override_high { 1811 } else { 172 };
    encode_rc_channels(&ch, out).expect("valid CRSF RC channels")
}

/// Executes a deterministic 1 kHz multi-fault reflex campaign for `ticks` (`>= 10_000` recommended;
/// `100,000+` for full `M1.4a` soak).
///
/// Injects:
/// - Clean CRSF pre-arm + arm sequence and periodic `LinkStatistics` + `RC_CHANNELS_PACKED`
/// - `Ping`/`Pong` `ClockSync` lock with companion clock offset + scheduling skew spikes
/// - Simulated `kill -9` companion blackouts WITH `250 Hz` (`4 ms`) echoed `McuFrame` loopback
///   and mid-frame UART wire pulls
/// - Stale mesh `TeleopVelocity` freeze (`> 300 ms`) while companion heartbeats stay alive
/// - Rapid hardware `DirectCrsfOverride` switch toggles during active companion velocity tracking
/// - Corrupted `bbwire` CRC-32C / truncated COBS / `> 256`-byte overflow bursts, pre-deserialize
///   version/schema-skew bursts, and `bbcrsf` CRC-8 / false-sync (`0xC8`) bursts
/// - Corrupted non-finite (`NaN` / `±Inf`) companion velocity commands
pub fn run_fault_campaign(seed: u64, ticks: u64) -> CampaignReport {
    let mut rng = SplitMix64::new(seed);
    let mut node = VirtualReflexNode::new(VehicleDomain::Rover);
    let mut companion_rx_decoder = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
    let mut clock_sync = ClockSync::new(DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);

    let true_mcu_minus_companion_us: i64 = 750_000;
    let mut now_mcu_us: u64 = 1_000_000;
    let mut companion_seq: u32 = 0;
    let mut ping_seq: u32 = 0;

    let mut last_valid_companion_rx_us: Option<u64> = None;
    let mut prev_authority = ControlAuthority::McuFailsafe;
    let mut awaiting_blackout_failsafe = false;
    let mut min_blackout_to_failsafe_us: u64 = u64::MAX;
    let mut max_blackout_to_failsafe_us: u64 = 0;

    let mut stale_teleop_cmd_stamp_us: Option<u64> = None;
    let mut stale_teleop_zeroed = false;
    let mut min_stale_teleop_to_zero_us: u64 = u64::MAX;
    let mut max_stale_teleop_to_zero_us: u64 = 0;

    let mut deadline_window_violations: u64 = 0;
    let mut max_override_preempt_ticks: u64 = 0;
    let mut nan_or_inf_outputs: u64 = 0;
    let mut uncommanded_disarmed_pulses: u64 = 0;
    let mut authority_cross_mix_violations: u64 = 0;
    let mut observed_telemetry_frames: u32 = 0;
    let mut observed_telemetry_max_loop_dt_us: u16 = 0;

    let mut mcu_tx_scratch = Vec::with_capacity(512);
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

        // Partition every 10_000 ticks (10 s) into deterministic fault regimes so both 10k and
        // 100k+ runs hit every fault boundary repeatedly under varying PRNG state:
        //   0..1_500   : Pre-arm + Nominal CompanionAutonomous + ClockSync lock + CRC noise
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
            node.feed_crsf_bytes(now_mcu_us, pkt);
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
                node.feed_crsf_bytes(now_mcu_us, &noise);
            }

            let rc_pkt = build_crsf_rc_bytes(
                roll,
                pitch_from_rng(&mut rng, override_high),
                throttle,
                yaw,
                arm_high,
                override_high,
                &mut crsf_buf,
            );
            node.feed_crsf_bytes(now_mcu_us, rc_pkt);
            expected_override_switch_high = override_high;
            if override_high {
                injected_valid_override_this_tick = true;
            }
        }

        // --- 2. Companion `bbwire` UART Stream ---
        let in_kill9_blackout = (1_500..2_200).contains(&phase_tick);
        let in_wire_pull = (2_600..3_050).contains(&phase_tick);

        if phase_tick == 1_500 || phase_tick == 2_600 {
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
            companion_seq = companion_seq.wrapping_add(1);
            let frame = CompanionFrame::Command(CompanionCommand {
                seq: companion_seq,
                producer_mcu_us: now_mcu_us,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 1.8,
                    vy_m_s: 0.0,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.1,
                },
            });
            let full =
                encode_companion_frame(&frame, &mut wire_buf).expect("encode truncated source");
            let cut = (full.len() / 2).max(2);
            node.feed_companion_bytes(now_mcu_us, &full[..cut]);
        }

        if in_kill9_blackout && tick.is_multiple_of(4) {
            // Model serial RX<-TX echo / floating-pin crosstalk during companion blackout:
            // feed echoed 250 Hz `McuFrame::Telemetry` and `McuFrame::Pong` bytes into MCU RX.
            // These MUST increment `wrong_direction_count` / `schema_mismatch_count` and NEVER
            // refresh `note_companion_heartbeat` or delay the `200_000 us` `McuFailsafe` deadline!
            let echoed_telem = McuFrame::Telemetry(McuTelemetry {
                uptime_us: now_mcu_us,
                domain: VehicleDomain::Rover,
                active_authority: prev_authority,
                armed: true,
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
                    ping_seq,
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
            awaiting_blackout_failsafe = false;

            // Periodic 1 Hz HelloFrame handshake (session/schema check only; never sustains mux authority)
            if tick.is_multiple_of(1_000) {
                let hello = CompanionFrame::Hello(HelloFrame::current(0xCAFE_0001));
                let bytes = encode_companion_frame(&hello, &mut wire_buf).expect("encode hello");
                node.feed_companion_bytes(now_mcu_us, bytes);
            }

            // Periodic Ping every 25 ticks (40 Hz) for ClockSync only (never sustains mux authority)
            // Symmetric 90 us inbound + 90 us outbound delay -> 180 us RTT, exact +750_000 us offset.
            if tick.is_multiple_of(25) {
                ping_seq = ping_seq.wrapping_add(1);
                let ping_tx_comp_us = now_comp_us.saturating_sub(90);
                let ping = CompanionFrame::Ping(PingFrame {
                    ping_seq,
                    t1_companion_tx_us: ping_tx_comp_us,
                });
                let bytes = encode_companion_frame(&ping, &mut wire_buf).expect("encode ping");
                node.feed_companion_bytes(now_mcu_us, bytes);
            }

            // Fault injections on the companion byte stream during compound stochastic phase
            if phase_tick >= 6_000 && tick.is_multiple_of(53) {
                match rng.next_range(5) {
                    0 => {
                        // Corrupted CRC-32C frame terminated by 0x00
                        let mut bad = [0u8; MAX_WIRE_FRAME_LEN];
                        let frame = CompanionFrame::Command(CompanionCommand {
                            seq: 999_999,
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
                companion_seq = companion_seq.wrapping_add(1);
                let cmd_ts = clock_sync
                    .companion_to_mcu_us(now_comp_us)
                    .unwrap_or(now_mcu_us);
                stale_teleop_cmd_stamp_us = Some(cmd_ts.min(now_mcu_us));
                stale_teleop_zeroed = false;
                let frame = CompanionFrame::Command(CompanionCommand {
                    seq: companion_seq,
                    producer_mcu_us: cmd_ts,
                    source_age_us: 0,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 1.4,
                        vy_m_s: -0.3,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.25,
                    },
                });
                let bytes = encode_companion_frame(&frame, &mut wire_buf).expect("encode teleop");
                node.feed_companion_bytes(now_mcu_us, bytes);
                last_valid_companion_rx_us = Some(cmd_ts.min(now_mcu_us));
            } else if (3_500..4_150).contains(&phase_tick) {
                // Stale mesh sticks: Ping heartbeats continue every 25 ticks above, while bbnav
                // either stops forwarding TeleopVelocity or relays the frozen mesh timestamp.
                if tick.is_multiple_of(40)
                    && let Some(frozen_ts) = stale_teleop_cmd_stamp_us
                {
                    companion_seq = companion_seq.wrapping_add(1);
                    let relay_ts = clock_sync
                        .companion_to_mcu_us(now_comp_us)
                        .unwrap_or(now_mcu_us);
                    let frame = CompanionFrame::Command(CompanionCommand {
                        seq: companion_seq,
                        producer_mcu_us: relay_ts,
                        source_age_us: relay_ts.saturating_sub(frozen_ts),
                        mode: CompanionMode::TeleopVelocity {
                            vx_m_s: 1.4,
                            vy_m_s: -0.3,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.25,
                        },
                    });
                    let bytes = encode_companion_frame(&frame, &mut wire_buf)
                        .expect("encode frozen teleop");
                    node.feed_companion_bytes(now_mcu_us, bytes);
                    last_valid_companion_rx_us = Some(relay_ts.min(now_mcu_us));
                }
            } else if (5_200..5_500).contains(&phase_tick) && tick.is_multiple_of(25) {
                // Non-finite companion velocity setpoint injection -> must trip McuFailsafe
                companion_seq = companion_seq.wrapping_add(1);
                let bad_val = match (tick / 25) % 3 {
                    0 => f32::NAN,
                    1 => f32::INFINITY,
                    _ => f32::NEG_INFINITY,
                };
                let frame = CompanionFrame::Command(CompanionCommand {
                    seq: companion_seq,
                    producer_mcu_us: now_mcu_us,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: bad_val,
                        vy_m_s: 0.5,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.1,
                    },
                });
                let bytes = encode_companion_frame(&frame, &mut wire_buf).expect("encode NaN cmd");
                node.feed_companion_bytes(now_mcu_us, bytes);
                last_valid_companion_rx_us = Some(now_mcu_us);
            } else if tick.is_multiple_of(20) {
                // Nominal 50 Hz CompanionAutonomous (with occasional +8 ms clock-skewed timestamp)
                stale_teleop_cmd_stamp_us = None;
                companion_seq = companion_seq.wrapping_add(1);
                let skew_us = if phase_tick >= 6_000 && rng.next_range(8) == 0 {
                    8_000
                } else {
                    0
                };
                let cmd_ts = clock_sync
                    .companion_to_mcu_us(now_comp_us)
                    .unwrap_or(now_mcu_us)
                    .saturating_add(skew_us);
                let frame = CompanionFrame::Command(CompanionCommand {
                    seq: companion_seq,
                    producer_mcu_us: cmd_ts,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 2.1,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: -0.15,
                    },
                });
                let bytes = encode_companion_frame(&frame, &mut wire_buf).expect("encode auto cmd");
                node.feed_companion_bytes(now_mcu_us, bytes);
                last_valid_companion_rx_us = Some(cmd_ts.min(now_mcu_us));
            }
        }

        // --- 3. Step 1 kHz MCU Reflex Loop (emit McuTelemetry at 50 Hz = every 20 ticks) ---
        let emit_telemetry = tick.is_multiple_of(20);
        let (out, safe_env) = node.step_1khz(now_mcu_us, emit_telemetry);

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

        // Companion blackout / wire-pull discrete-tick McuFailsafe check:
        // `crsf-mux` holds fresh authority inclusively through `200_000 us`, transitions on the
        // first discrete tick strictly past `200_000 us` (`(200_000, 200_000 + dt_us]`), and must
        // remain in zero-motion `McuFailsafe` for every remaining tick of the blackout whenever
        // the pilot's override switch is low (`!expected_override_switch_high`).
        if (in_kill9_blackout || in_wire_pull) && !expected_override_switch_high {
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

        // --- 5. Companion RX Drain (`Pong` -> `ClockSync`, `Telemetry` -> health audit) ---
        mcu_tx_scratch.clear();
        node.drain_companion_tx(&mut mcu_tx_scratch);
        for &b in &mcu_tx_scratch {
            if let Some(Ok(frame)) = companion_rx_decoder.push_byte(b) {
                match frame {
                    McuFrame::Pong(pong) => {
                        // Symmetric 90 us return leg (180 us nominal RTT), with occasional > 5_000 us
                        // OS scheduling spike during the compound stochastic phase.
                        let outbound_delay_us = if phase_tick >= 6_000 && rng.next_range(12) == 0 {
                            7_500
                        } else {
                            90
                        };
                        let t4_comp_us = ((pong.t3_mcu_tx_us as i128)
                            - i128::from(true_mcu_minus_companion_us))
                            as u64
                            + outbound_delay_us;
                        let _ = clock_sync.observe(
                            pong.t1_companion_tx_us,
                            pong.t2_mcu_rx_us,
                            pong.t3_mcu_tx_us,
                            t4_comp_us,
                        );
                    }
                    McuFrame::Telemetry(t) => {
                        observed_telemetry_frames = observed_telemetry_frames.saturating_add(1);
                        observed_telemetry_max_loop_dt_us =
                            observed_telemetry_max_loop_dt_us.max(t.max_loop_dt_us);
                    }
                    McuFrame::Hello(_) => {}
                }
            }
        }
    }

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
        teleop_deadman_activations: transitions.teleop_deadman_activations,
        override_activations: transitions.to_direct_crsf_override,
        crc_error_count: node.crc_error_count(),
        schema_mismatch_count: node.schema_mismatch_count(),
        wrong_direction_count: node.wrong_direction_count(),
        max_loop_dt_us: node.max_loop_dt_us(),
        observed_telemetry_frames,
        observed_telemetry_max_loop_dt_us,
        clock_sync_valid_samples: clock_sync.valid_samples(),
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
    use bbcore::{FailsafeAction, SafeAutonomousDemand};

    fn arm_node_cleanly(node: &mut VirtualReflexNode) {
        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let stats = LinkStatistics {
            uplink_rssi_ant1: 42,
            uplink_rssi_ant2: 44,
            uplink_link_quality: 100,
            uplink_snr_db: 10,
            active_antenna: 0,
            rf_mode: 2,
            uplink_tx_power: 3,
            downlink_rssi: 48,
            downlink_link_quality: 99,
            downlink_snr_db: 9,
        };
        let hold_frame = CompanionFrame::Command(CompanionCommand {
            seq: 0,
            producer_mcu_us: 1_000,
            source_age_us: 0,
            mode: CompanionMode::HoldPosition,
        });
        node.feed_companion_bytes(
            1_000,
            encode_companion_frame(&hold_frame, &mut wire_buf).unwrap(),
        );
        node.feed_crsf_bytes(
            1_000,
            encode_link_statistics(&stats, &mut crsf_buf).unwrap(),
        );
        node.feed_crsf_bytes(
            1_000,
            build_crsf_rc_bytes(992, 992, 172, 992, false, false, &mut crsf_buf),
        );
        let (_, env0) = node.step_1khz(1_000, false);
        assert!(!env0.is_armed());
        assert!(env0.is_zero_motion());

        node.feed_crsf_bytes(
            2_000,
            build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
        );
        let (_, env1) = node.step_1khz(2_000, false);
        assert!(env1.is_armed());
        for k in 3..=9u64 {
            let _ = node.step_1khz(k * 1_000, false);
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    #[test]
    fn aligned_1khz_blackout_200ms_and_teleop_300ms_boundaries_match_spec_literals() {
        let mut node = VirtualReflexNode::new(VehicleDomain::Quadcopter);
        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        arm_node_cleanly(&mut node);

        // 1. Aligned 1_000 us ticks: command at 10_000 us stays active through 210_000 us
        // (age == 200_000 us) and transitions at 211_000 us (actual age == 201_000 us).
        let auto_frame = CompanionFrame::Command(CompanionCommand {
            seq: 1,
            producer_mcu_us: 10_000,
            source_age_us: 0,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 2.5,
                vy_m_s: -0.5,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.2,
            },
        });
        node.feed_companion_bytes(
            10_000,
            encode_companion_frame(&auto_frame, &mut wire_buf).unwrap(),
        );

        let mut first_failsafe_elapsed_us = None;
        for step in 0..=205u64 {
            let now_us = 10_000 + step * 1_000;
            if step.is_multiple_of(20) {
                node.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let (out, safe) = node.step_1khz(now_us, false);
            let elapsed_us = now_us - 10_000;
            if elapsed_us <= 200_000 {
                assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
                assert!(matches!(
                    safe.demand(),
                    SafeDemand::CompanionAutonomous(SafeAutonomousDemand::Velocity(v))
                        if v.vx_m_s == 2.5
                ));
            } else {
                assert_eq!(out.authority(), ControlAuthority::McuFailsafe);
                assert!(!safe.is_armed());
                assert!(safe.is_zero_motion());
                if first_failsafe_elapsed_us.is_none() {
                    first_failsafe_elapsed_us = Some(elapsed_us);
                }
            }
        }
        let fs_elapsed = first_failsafe_elapsed_us.expect("must enter McuFailsafe");
        assert_eq!(fs_elapsed, 201_000);
        assert!(fs_elapsed > 200_000 && fs_elapsed <= 200_000 + 1_000);

        // 2. Aligned 1_000 us ticks: re-arm cleanly after on-ground P4 disarm, then verify
        // TeleopVelocity stamped at 300_000 us with live 50 ms Ping heartbeats stays active
        // through 600_000 us (age == 300_000 us), zeroes at 601_000 us (actual age == 301_000 us),
        // and stays zeroed through 750_000 us (age == 450_000 us) even as frozen-timestamp
        // TeleopVelocity frames continue arriving.
        for now_us in (216_000u64..=299_000).step_by(1_000) {
            if now_us == 260_000 {
                let hold = CompanionFrame::Command(CompanionCommand {
                    seq: 2,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                });
                node.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&hold, &mut wire_buf).unwrap(),
                );
                node.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, false, false, &mut crsf_buf),
                );
            } else if (now_us / 1_000).is_multiple_of(20) {
                node.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let _ = node.step_1khz(now_us, false);
        }
        let teleop_frame = CompanionFrame::Command(CompanionCommand {
            seq: 3,
            producer_mcu_us: 300_000,
            source_age_us: 0,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: -0.1,
            },
        });
        node.feed_companion_bytes(
            300_000,
            encode_companion_frame(&teleop_frame, &mut wire_buf).unwrap(),
        );

        let mut first_deadman_elapsed_us = None;
        for step in 0..=450u64 {
            let now_us = 300_000 + step * 1_000;
            if step.is_multiple_of(20) {
                node.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            if step > 0 && step.is_multiple_of(50) {
                let ping = CompanionFrame::Ping(PingFrame {
                    ping_seq: step as u32,
                    t1_companion_tx_us: now_us,
                });
                node.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&ping, &mut wire_buf).unwrap(),
                );
            }
            if step > 0 && step.is_multiple_of(40) {
                let frozen_teleop = CompanionFrame::Command(CompanionCommand {
                    seq: 500 + step as u32,
                    producer_mcu_us: now_us,
                    source_age_us: now_us - 300_000,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 1.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: -0.1,
                    },
                });
                node.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&frozen_teleop, &mut wire_buf).unwrap(),
                );
            }
            let (out, safe) = node.step_1khz(now_us, false);
            let elapsed_us = now_us - 300_000;
            assert_eq!(out.authority(), ControlAuthority::CompanionTeleop);
            if elapsed_us <= 300_000 {
                assert!(!out.teleop_deadman_active());
                assert!(matches!(
                    safe.demand(),
                    SafeDemand::CompanionTeleop(v) if v.vx_m_s == 1.5
                ));
            } else {
                assert!(out.teleop_deadman_active());
                assert!(safe.is_zero_motion());
                if first_deadman_elapsed_us.is_none() {
                    first_deadman_elapsed_us = Some(elapsed_us);
                }
            }
        }
        let dm_elapsed = first_deadman_elapsed_us.expect("must activate teleop deadman");
        assert_eq!(dm_elapsed, 301_000);
        assert!(dm_elapsed > 300_000 && dm_elapsed <= 300_000 + 1_000);
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    // spec: openspec/specs/wire-link/spec.md#Requirement: MCU health and watchdog telemetry diagnostics
    #[test]
    fn jittered_tick_crossing_200ms_and_300ms_deadlines_and_1tick_override() {
        let mut node = VirtualReflexNode::new(VehicleDomain::Quadcopter);
        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut tx_bytes = Vec::new();
        let mut rx_dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        arm_node_cleanly(&mut node);

        // 1. Jittered crossing over 200_000 us: step to 209_500 us (age 199_500 us <= 200_000 us),
        // then inject a 1_750 us jitter tick landing at 211_250 us (actual age 201_250 us),
        // followed by a nominal 1_000 us telemetry tick at 212_250 us.
        let auto_frame = CompanionFrame::Command(CompanionCommand {
            seq: 1,
            producer_mcu_us: 10_000,
            source_age_us: 0,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 2.5,
                vy_m_s: -0.5,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.2,
            },
        });
        node.feed_companion_bytes(
            10_000,
            encode_companion_frame(&auto_frame, &mut wire_buf).unwrap(),
        );

        let mut now_us = 9_000u64;
        let mut first_failsafe_elapsed_us = None;
        for tick in 0..=202u64 {
            let step_dt_us = if tick == 1 {
                500
            } else if tick == 201 {
                1_750
            } else {
                1_000
            };
            now_us += step_dt_us;
            if tick.is_multiple_of(20) {
                node.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let (out, safe) = node.step_1khz(now_us, tick == 202);
            let elapsed_us = now_us - 10_000;
            assert!(safe.is_all_finite());
            if elapsed_us <= 200_000 {
                assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
                assert!(matches!(
                    safe.demand(),
                    SafeDemand::CompanionAutonomous(SafeAutonomousDemand::Velocity(v))
                        if v.vx_m_s == 2.5
                ));
            } else {
                assert_eq!(out.authority(), ControlAuthority::McuFailsafe);
                assert!(!safe.is_armed());
                assert!(safe.is_zero_motion());
                if first_failsafe_elapsed_us.is_none() {
                    assert!(elapsed_us > 200_000 && elapsed_us <= 200_000 + step_dt_us);
                    first_failsafe_elapsed_us = Some(elapsed_us);
                }
            }
        }
        assert_eq!(first_failsafe_elapsed_us, Some(201_250));

        // Downsampled McuTelemetry at 212_250 us retains peak max_loop_dt_us == 1_750 while
        // instantaneous loop_dt_us == 1_000.
        node.drain_companion_tx(&mut tx_bytes);
        let mut telem = None;
        for &b in &tx_bytes {
            if let Some(Ok(McuFrame::Telemetry(t))) = rx_dec.push_byte(b) {
                telem = Some(t);
            }
        }
        let t = telem.expect("expected McuTelemetry frame");
        assert_eq!(t.loop_dt_us, 1_000);
        assert_eq!(t.max_loop_dt_us, 1_750);
        assert_eq!(t.failsafe_count, 1);

        // 2. Jittered crossing over 300_000 us teleop deadman: cycle arm=false then re-arm at
        // 300_000 us, step to 599_500 us (age 299_500 us <= 300_000 us), then a 1_750 us jitter
        // tick to 601_250 us (actual age 301_250 us), and hold zero motion on 602_250 us.
        let mut cycled_disarm = false;
        while now_us + 1_000 < 300_000 {
            now_us += 1_000;
            if !cycled_disarm && now_us >= 260_000 {
                cycled_disarm = true;
                node.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, false, false, &mut crsf_buf),
                );
            } else if !cycled_disarm && (now_us / 1_000).is_multiple_of(20) {
                node.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let _ = node.step_1khz(now_us, false);
        }
        now_us = 300_000;
        let teleop_frame = CompanionFrame::Command(CompanionCommand {
            seq: 2,
            producer_mcu_us: 300_000,
            source_age_us: 0,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        });
        node.feed_companion_bytes(
            300_000,
            encode_companion_frame(&teleop_frame, &mut wire_buf).unwrap(),
        );
        node.feed_crsf_bytes(
            300_000,
            build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
        );
        let (out0, safe0) = node.step_1khz(300_000, false);
        assert_eq!(out0.authority(), ControlAuthority::CompanionTeleop);
        assert!(matches!(
            safe0.demand(),
            SafeDemand::CompanionTeleop(v) if v.vx_m_s == 1.5
        ));

        let mut cmd_seq: u32 = 2;
        let mut first_deadman_elapsed_us = None;
        for tick in 1..=302u64 {
            let step_dt_us = if tick == 1 {
                500
            } else if tick == 301 {
                1_750
            } else {
                1_000
            };
            now_us += step_dt_us;
            if tick.is_multiple_of(20) {
                node.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            if tick.is_multiple_of(50) {
                cmd_seq = cmd_seq.wrapping_add(1);
                let relay_refresh = CompanionFrame::Command(CompanionCommand {
                    seq: cmd_seq,
                    producer_mcu_us: now_us,
                    source_age_us: now_us - 300_000,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 1.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                });
                node.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&relay_refresh, &mut wire_buf).unwrap(),
                );
            }
            let (out, safe) = node.step_1khz(now_us, false);
            let elapsed_us = now_us - 300_000;
            assert_eq!(out.authority(), ControlAuthority::CompanionTeleop);
            if elapsed_us <= 300_000 {
                assert!(!out.teleop_deadman_active());
                assert!(matches!(
                    safe.demand(),
                    SafeDemand::CompanionTeleop(v) if v.vx_m_s == 1.5
                ));
            } else {
                assert!(out.teleop_deadman_active());
                assert!(safe.is_zero_motion());
                if first_deadman_elapsed_us.is_none() {
                    assert!(elapsed_us > 300_000 && elapsed_us <= 300_000 + step_dt_us);
                    first_deadman_elapsed_us = Some(elapsed_us);
                }
            }
        }
        assert_eq!(first_deadman_elapsed_us, Some(301_250));

        // 3. Hardware DirectCrsfOverride preempts fresh CompanionAutonomous on the VERY SAME tick
        cmd_seq = cmd_seq.wrapping_add(1);
        let auto2 = CompanionFrame::Command(CompanionCommand {
            seq: cmd_seq,
            producer_mcu_us: 603_000,
            source_age_us: 0,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 3.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        });
        node.feed_companion_bytes(
            603_000,
            encode_companion_frame(&auto2, &mut wire_buf).unwrap(),
        );
        let (out_auto, _) = node.step_1khz(603_000, false);
        assert_eq!(out_auto.authority(), ControlAuthority::CompanionAutonomous);

        node.feed_crsf_bytes(
            604_000,
            build_crsf_rc_bytes(1811, 992, 992, 992, true, true, &mut crsf_buf),
        );
        let (out_ovr, env_ovr) = node.step_1khz(604_000, false);
        assert_eq!(out_ovr.authority(), ControlAuthority::DirectCrsfOverride);
        assert!(matches!(
            env_ovr.demand(),
            SafeDemand::DirectCrsf(sticks) if (sticks.roll_norm - 1.0).abs() <= 1e-5
        ));
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    #[test]
    fn echoed_mcu_frames_and_schema_skew_never_mask_200ms_blackout_failsafe_across_all_domains() {
        for domain in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            let mut node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
            let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            arm_node_cleanly(&mut node);

            // Command active forward motion at 10_000 us across all domains
            let auto_frame = CompanionFrame::Command(CompanionCommand {
                seq: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 2.0,
                    vy_m_s: 0.0,
                    vz_m_s: if domain == VehicleDomain::Quadcopter {
                        -1.5
                    } else {
                        0.0
                    },
                    yaw_rate_rad_s: 0.0,
                },
            });
            node.feed_companion_bytes(
                10_000,
                encode_companion_frame(&auto_frame, &mut wire_buf).unwrap(),
            );

            // Cut legitimate CompanionFrame traffic, while flooding UART RX at 250 Hz (every 4 ms)
            // with valid-CRC echoed McuFrame::Telemetry, McuFrame::Pong, McuFrame::Hello, plus
            // UnsupportedVersion and SchemaMismatch frames. None may refresh companion_alive!
            let mut first_failsafe_elapsed_us = None;
            for step in 0..=210u64 {
                let now_us = 10_000 + step * 1_000;
                if step.is_multiple_of(20) {
                    node.feed_crsf_bytes(
                        now_us,
                        build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                    );
                }
                if step > 0 && step.is_multiple_of(4) {
                    let echoed_telem = McuFrame::Telemetry(McuTelemetry {
                        uptime_us: now_us,
                        active_authority: ControlAuthority::CompanionAutonomous,
                        domain,
                        armed: true,
                        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                        imu: bbwire::ImuTelemetry::Unavailable,
                        imu_fault_count: 0,
                        loop_dt_us: 1_000,
                        max_loop_dt_us: 1_000,
                        failsafe_count: 0,
                        crc_error_count: 0,
                        schema_mismatch_count: 0,
                    });
                    node.feed_companion_bytes(
                        now_us,
                        encode_mcu_frame(&echoed_telem, &mut wire_buf).unwrap(),
                    );
                }
                if step > 0 && step.is_multiple_of(20) {
                    let echoed_pong = McuFrame::Pong(PongFrame {
                        ping_seq: step as u32,
                        t1_companion_tx_us: now_us,
                        t2_mcu_rx_us: now_us,
                        t3_mcu_tx_us: now_us,
                    });
                    node.feed_companion_bytes(
                        now_us,
                        encode_mcu_frame(&echoed_pong, &mut wire_buf).unwrap(),
                    );
                    let echoed_hello = McuFrame::Hello(HelloFrame::current(0xDEAD_BEEF));
                    node.feed_companion_bytes(
                        now_us,
                        encode_mcu_frame(&echoed_hello, &mut wire_buf).unwrap(),
                    );
                }
                if step > 0 && step.is_multiple_of(25) {
                    let bad_ver = encode_raw_payload_with_header(
                        WIRE_PROTOCOL_VERSION + 1,
                        WireDirection::CompanionToMcu.as_byte(),
                        WIRE_SCHEMA_HASH,
                        &[0xAA],
                        &mut wire_buf,
                    )
                    .unwrap();
                    node.feed_companion_bytes(now_us, bad_ver);
                    let bad_hash = encode_raw_payload_with_header(
                        WIRE_PROTOCOL_VERSION,
                        WireDirection::CompanionToMcu.as_byte(),
                        WIRE_SCHEMA_HASH ^ 0xDEAD_BEEF,
                        &[0xBB],
                        &mut wire_buf,
                    )
                    .unwrap();
                    node.feed_companion_bytes(now_us, bad_hash);
                }

                let (out, safe) = node.step_1khz(now_us, false);
                let elapsed_us = now_us - 10_000;
                if elapsed_us <= 200_000 {
                    assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
                } else {
                    assert_eq!(out.authority(), ControlAuthority::McuFailsafe);
                    assert!(safe.is_zero_motion());
                    if first_failsafe_elapsed_us.is_none() {
                        first_failsafe_elapsed_us = Some(elapsed_us);
                    }
                }
            }
            assert_eq!(
                first_failsafe_elapsed_us,
                Some(201_000),
                "{domain:?} must engage McuFailsafe at exact 201_000 us despite 250 Hz RX/TX echo and schema skew"
            );
            assert_eq!(
                node.crc_error_count(),
                0,
                "valid-CRC wrong-direction and schema-skew frames must not pollute crc_error_count"
            );
            assert!(node.wrong_direction_count() >= 70);
            assert!(node.schema_mismatch_count() >= 16);
        }
    }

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
        assert!(report_a.failsafe_transitions >= 20);
        assert!(report_a.teleop_deadman_activations >= 10);
        assert!(report_a.override_activations >= 100);
        assert_eq!(report_a.crc_error_count, 852);
        assert_eq!(report_a.schema_mismatch_count, 2_398);
        assert!(report_a.wrong_direction_count >= 1_000);

        // Second independent seed (20,000 ticks) confirms seed independence
        let report_b = run_fault_campaign(0xCAFE_BABE_1234_5678, 20_000);
        assert!(
            report_b.invariants_hold(),
            "secondary seed campaign violated safety invariants: {report_b:?}"
        );
    }

    // spec: sitl-physics / WGS84 local-tangent projection and VirtualReflexNode telemetry coupling
    #[test]
    fn virtual_reflex_node_with_physics_streams_live_telemetry_and_brakes_on_blackout() {
        let mut static_node = VirtualReflexNode::new(VehicleDomain::Rover);
        assert_eq!(static_node.domain(), VehicleDomain::Rover);
        assert!(static_node.physics().is_none());
        assert!(static_node.physics_mut().is_none());
        let _ = static_node.step_1khz(1_000, true);
        let mut static_tx = Vec::new();
        static_node.drain_companion_tx(&mut static_tx);
        let mut static_dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let static_telem = static_tx
            .iter()
            .find_map(|&b| match static_dec.push_byte(b) {
                Some(Ok(McuFrame::Telemetry(t))) => Some(t),
                _ => None,
            })
            .expect("static node must emit McuTelemetry");
        assert_eq!(static_telem.quat_wxyz, [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(static_telem.imu, bbwire::ImuTelemetry::Unavailable);

        let mut node =
            VirtualReflexNode::with_physics(VehicleDomain::SurfaceBoat, SitlConfig::default());
        assert_eq!(node.domain(), VehicleDomain::SurfaceBoat);
        assert!(node.physics().is_some());
        node.physics_mut().unwrap().set_current_ned_m_s([0.0, 0.8]);

        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut tx_bytes = Vec::new();
        let mut rx_dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        arm_node_cleanly(&mut node);

        // 1. Stream 2.0 s (`2_000` ticks) of active `CompanionTeleop` (`vx = 2.5 m/s`, `yaw_rate = 0.6 rad/s`):
        let mut last_active_telem = None;
        for step in 10..=2_010_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                node.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
                let cmd = CompanionFrame::Command(CompanionCommand {
                    seq: step as u32,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 2.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.6,
                    },
                });
                node.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&cmd, &mut wire_buf).unwrap(),
                );
            }
            let _ = node.step_1khz(now_us, step.is_multiple_of(50));
        }

        node.drain_companion_tx(&mut tx_bytes);
        for &b in &tx_bytes {
            if let Some(Ok(McuFrame::Telemetry(t))) = rx_dec.push_byte(b) {
                last_active_telem = Some(t);
            }
        }
        let active_t = last_active_telem.expect("expected live McuTelemetry during teleop");
        assert_eq!(active_t.domain, VehicleDomain::SurfaceBoat);
        assert_eq!(active_t.active_authority, ControlAuthority::CompanionTeleop);
        assert!(active_t.armed);
        assert!(
            active_t.quat_wxyz != [1.0, 0.0, 0.0, 0.0],
            "live physics must update quaternion away from static identity"
        );
        let bbwire::ImuTelemetry::Sample {
            sample_mcu_us: active_sample_us,
            latest_read_ok: active_ok,
            body_rates_rad_s: active_rates,
            accel_body_m_s2: active_accel,
            ..
        } = active_t.imu
        else {
            panic!("expected ImuTelemetry::Sample during live physics");
        };
        assert!(active_ok);
        assert_eq!(active_sample_us, active_t.uptime_us);
        assert!(
            active_rates[2].abs() > 0.2,
            "live physics must report yaw rate in McuTelemetry: {:?}",
            active_rates
        );
        assert!(
            active_accel[1].abs() > 0.2,
            "live physics must report lateral centripetal specific force in McuTelemetry: {:?}",
            active_accel
        );
        let wgs_active = node.physics().unwrap().wgs84_pose();
        assert!(wgs_active.hdg_cdeg > 0 && wgs_active.hdg_cdeg < 36_000);

        // 2. Halt companion traffic (`> 200 ms` blackout) while keeping RC alive (`override == false`)
        //    and keeping the `[0.0, 0.8] m/s` Eastward current active:
        //    `SurfaceBoat` enters `McuFailsafe(FailsafeAction::ZeroThrust)` on tick `2_201` (`201 ms`
        //    after last `2_000_000 us` command), outputs `[0.0; 9]` thrust through `3_201_000 us`,
        //    and auto-disarms (`FailsafeAction::Disarm`) on tick `3_202`, damping yaw rate to `< 0.02`
        //    while passively drifting toward the `[0.0, 0.8] m/s` current!
        tx_bytes.clear();
        let mut last_fs_telem = None;
        for step in 2_011..=7_500_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                node.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let (out, safe) = node.step_1khz(now_us, step == 7_500);
            if step == 2_500 {
                assert!(out.armed);
                assert_eq!(
                    out.command,
                    MuxCommand::McuFailsafe(FailsafeAction::ZeroThrust)
                );
                assert_eq!(node.physics().unwrap().state().actuators, [0.0; 9]);
                assert!(safe.is_armed());
            }
            if step == 3_202 {
                assert!(!out.armed);
                assert_eq!(out.command, MuxCommand::McuFailsafe(FailsafeAction::Disarm));
            }
        }
        node.drain_companion_tx(&mut tx_bytes);
        for &b in &tx_bytes {
            if let Some(Ok(McuFrame::Telemetry(t))) = rx_dec.push_byte(b) {
                last_fs_telem = Some(t);
            }
        }
        let fs_t = last_fs_telem.expect("expected McuTelemetry after blackout auto-disarm");
        assert_eq!(fs_t.active_authority, ControlAuthority::McuFailsafe);
        assert!(!fs_t.armed);
        assert_eq!(fs_t.failsafe_count, 1);
        let bbwire::ImuTelemetry::Sample {
            body_rates_rad_s: fs_rates,
            ..
        } = fs_t.imu
        else {
            panic!("expected ImuTelemetry::Sample after blackout");
        };
        assert!(
            fs_rates[2].abs() < 0.02,
            "expected damped yaw rate < 0.02 after ZeroThrust coast, got {}",
            fs_rates[2]
        );
        let fs_state = node.physics().unwrap().state();
        assert_eq!(fs_state.actuators, [0.0; 9]);
        assert!(
            (fs_state.vel_ned_m_s[1] - 0.8).abs() < 0.05,
            "SurfaceBoat ZeroThrust -> Disarm must coast passively toward 0.80 m/s East current, got {}",
            fs_state.vel_ned_m_s[1]
        );

        // 3. Adjacent raw CRSF pitch ticks (`990..=994`) around center (`992`) with throttle stick held
        //    at midpoint (`992 -> +0.5`) under `DirectCrsfOverride` on `Rover` and `SurfaceBoat`:
        //    surge/throttle must vary smoothly and monotonically (~`0.00122`/tick) with zero jump!
        for domain in [VehicleDomain::Rover, VehicleDomain::SurfaceBoat] {
            let mut prev_surge: Option<f32> = None;
            for pitch_tick in [990_u16, 991, 992, 993, 994] {
                let mut rc_node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
                arm_node_cleanly(&mut rc_node);
                rc_node.feed_crsf_bytes(
                    20_000,
                    build_crsf_rc_bytes(992, pitch_tick, 992, 992, true, true, &mut crsf_buf),
                );
                let (_, safe_env) = rc_node.step_1khz(20_000, false);
                assert_eq!(safe_env.authority(), ControlAuthority::DirectCrsfOverride);
                let st = rc_node.physics().unwrap().state();
                let surge = match domain {
                    VehicleDomain::Rover => st.actuators[1],
                    VehicleDomain::SurfaceBoat => 0.5 * (st.actuators[0] + st.actuators[1]),
                    VehicleDomain::Quadcopter => unreachable!(),
                };
                if pitch_tick == 992 {
                    assert_eq!(surge, 0.0);
                }
                if let Some(prev) = prev_surge {
                    let delta = surge - prev;
                    assert!(
                        delta > 0.000_5 && delta < 0.002_5,
                        "{domain:?} 1-tick CRSF pitch step must be smooth (~0.00122), got {prev} -> {surge} (delta {delta})"
                    );
                }
                prev_surge = Some(surge);
            }
        }

        // 4. Surface pre-arm latch over raw CRSF bytes (`CommandMux::for_domain` -> `SafeEnvelope` -> `SitlVehicle`):
        //    Even with `throttle = 172` (`0.0`), deflected forward (`1811`) or reverse (`172`) pitch on `Rover`
        //    and forward/reverse pitch or differential yaw/roll on `SurfaceBoat` MUST stay disarmed (`[0.0; 9]`
        //    actuators) until neutral (`992`) disarm -> neutral arm is cycled.
        let stats = LinkStatistics {
            uplink_rssi_ant1: 42,
            uplink_rssi_ant2: 44,
            uplink_link_quality: 100,
            uplink_snr_db: 10,
            active_antenna: 0,
            rf_mode: 2,
            uplink_tx_power: 3,
            downlink_rssi: 48,
            downlink_link_quality: 99,
            downlink_snr_db: 9,
        };
        for &(domain, roll_bad, pitch_bad, yaw_bad) in &[
            (VehicleDomain::Rover, 992_u16, 1811_u16, 992_u16),
            (VehicleDomain::Rover, 992, 172, 992),
            (VehicleDomain::SurfaceBoat, 992, 1811, 992),
            (VehicleDomain::SurfaceBoat, 992, 172, 992),
            (VehicleDomain::SurfaceBoat, 1811, 992, 992),
            (VehicleDomain::SurfaceBoat, 992, 992, 172),
        ] {
            let mut guard_node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
            guard_node.feed_crsf_bytes(
                1_000,
                encode_link_statistics(&stats, &mut crsf_buf).unwrap(),
            );
            // Clean disarm at `1_000 us`, then attempt to arm with deflected propulsion at `2_000 us`:
            guard_node.feed_crsf_bytes(
                1_000,
                build_crsf_rc_bytes(992, 992, 172, 992, false, true, &mut crsf_buf),
            );
            let _ = guard_node.step_1khz(1_000, false);
            guard_node.feed_crsf_bytes(
                2_000,
                build_crsf_rc_bytes(roll_bad, pitch_bad, 172, yaw_bad, true, true, &mut crsf_buf),
            );
            let (_, env_rej) = guard_node.step_1khz(2_000, false);
            assert!(
                !env_rej.is_armed(),
                "{domain:?} must reject arming with CRSF (roll={roll_bad}, pitch={pitch_bad}, yaw={yaw_bad})"
            );
            assert_eq!(guard_node.physics().unwrap().state().actuators, [0.0; 9]);

            // Cycling back through neutral disarm -> neutral arm succeeds with zero uncommanded thrust:
            guard_node.feed_crsf_bytes(
                3_000,
                build_crsf_rc_bytes(992, 992, 992, 992, false, true, &mut crsf_buf),
            );
            let _ = guard_node.step_1khz(3_000, false);
            guard_node.feed_crsf_bytes(
                4_000,
                build_crsf_rc_bytes(992, 992, 992, 992, true, true, &mut crsf_buf),
            );
            let (_, env_ok) = guard_node.step_1khz(4_000, false);
            assert!(env_ok.is_armed());
            assert_eq!(guard_node.physics().unwrap().state().actuators, [0.0; 9]);
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn airborne_rc_loss_rc_policy_and_quad_level_descent_touchdown_disarm() {
        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. Quadcopter under RcPolicy::Required: climb to altitude under CompanionAutonomous,
        //    cut CRSF while keeping companion healthy -> enters LevelDescent (> 150 ms) without
        //    midair motor cut, descends smoothly to z == 0.0, and disarms immediately on touchdown!
        let mut quad_req =
            VirtualReflexNode::with_physics(VehicleDomain::Quadcopter, SitlConfig::default());
        arm_node_cleanly(&mut quad_req);
        for step in 10..=1_500_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                quad_req.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
                let climb = CompanionFrame::Command(CompanionCommand {
                    seq: step as u32,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -2.0,
                        yaw_rate_rad_s: 0.0,
                    },
                });
                quad_req.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&climb, &mut wire_buf).unwrap(),
                );
            }
            let _ = quad_req.step_1khz(now_us, false);
        }
        assert!(quad_req.mux().has_launched());
        assert!(-quad_req.physics().unwrap().state().pos_ned_m[2] > 1.5);

        // Stop CRSF after 1_500_000 us while keeping companion AutonomousVelocity streaming:
        let mut entered_descent = false;
        let mut touched_down_disarmed = false;
        for step in 1_501..=7_000_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                let hold = CompanionFrame::Command(CompanionCommand {
                    seq: step as u32,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                });
                quad_req.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&hold, &mut wire_buf).unwrap(),
                );
            }
            let (out, _) = quad_req.step_1khz(now_us, false);
            if step == 1_651 {
                assert!(out.armed);
                assert_eq!(
                    out.command,
                    MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
                );
                entered_descent = true;
            }
            if !quad_req.mux().is_armed() {
                assert_eq!(quad_req.physics().unwrap().state().pos_ned_m[2], 0.0);
                touched_down_disarmed = true;
                break;
            }
        }
        assert!(entered_descent && touched_down_disarmed);

        // 2. Quadcopter under RcPolicy::Optional: retains healthy CompanionAutonomous across RC loss,
        //    and Rover under RcPolicy::Required brakes to rest via SurfaceBrake before 2 s auto-disarm!
        let mut quad_opt = VirtualReflexNode::with_physics_and_rc_policy(
            VehicleDomain::Quadcopter,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        arm_node_cleanly(&mut quad_opt);
        for step in 10..=2_000_u64 {
            let now_us = step * 1_000;
            if step <= 600 && step.is_multiple_of(20) {
                quad_opt.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            if step.is_multiple_of(20) {
                let climb = CompanionFrame::Command(CompanionCommand {
                    seq: step as u32,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -1.5,
                        yaw_rate_rad_s: 0.0,
                    },
                });
                quad_opt.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&climb, &mut wire_buf).unwrap(),
                );
            }
            let (out, _) = quad_opt.step_1khz(now_us, false);
            assert!(out.armed);
            assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
        }
        assert!(-quad_opt.physics().unwrap().state().pos_ned_m[2] > 1.5);

        let mut rover =
            VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default());
        arm_node_cleanly(&mut rover);
        for step in 10..=1_000_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                rover.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
                let drive = CompanionFrame::Command(CompanionCommand {
                    seq: step as u32,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 3.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                });
                rover.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&drive, &mut wire_buf).unwrap(),
                );
            }
            let _ = rover.step_1khz(now_us, false);
        }
        assert!(rover.physics().unwrap().state().vel_ned_m_s[0] > 1.5);
        for step in 1_001..=3_210_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                rover.feed_crsf_bytes(
                    now_us,
                    build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let (out, _) = rover.step_1khz(now_us, false);
            if step == 1_201 {
                assert_eq!(
                    out.command,
                    MuxCommand::McuFailsafe(FailsafeAction::SurfaceBrake)
                );
            }
            if step == 3_202 {
                assert!(!out.armed);
            }
        }
        assert!(rover.physics().unwrap().state().vel_ned_m_s[0].abs() < 0.05);
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    // spec: openspec/specs/wire-link/spec.md#Requirement: Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn replayed_companion_commands_never_refresh_heartbeat_and_expire_to_failsafe_at_201ms() {
        for domain in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            let mut node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
            let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            arm_node_cleanly(&mut node);

            // Accept fresh advancing `CompanionCommand(seq = 1)` at `10_000 us`.
            let fresh_auto = CompanionFrame::Command(CompanionCommand {
                seq: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 2.0,
                    vy_m_s: 0.0,
                    vz_m_s: if domain == VehicleDomain::Quadcopter {
                        -1.5
                    } else {
                        0.0
                    },
                    yaw_rate_rad_s: 0.0,
                },
            });
            node.feed_companion_bytes(
                10_000,
                encode_companion_frame(&fresh_auto, &mut wire_buf).unwrap(),
            );

            // Flood `50 Hz` (`every 20 ms`) duplicate (`seq = 1`, even with updated timestamps and
            // modes!) and out-of-order (`seq = 0`) commands with NO `Ping` or `Hello` traffic
            // through `300_000 us`. Replays MUST NOT refresh `note_companion_heartbeat` AND MUST
            // NOT trigger `SESSION_SEQ_RESET_US` (`> 200 ms` silence reset) to revive `seq = 1`.
            let mut first_failsafe_elapsed_us = None;
            for step in 0..=290_u64 {
                let now_us = 10_000 + step * 1_000;
                if step.is_multiple_of(20) {
                    node.feed_crsf_bytes(
                        now_us,
                        build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                    );
                }
                if step > 0 && step.is_multiple_of(20) {
                    let dup_cmd = CompanionFrame::Command(CompanionCommand {
                        seq: 1,
                        producer_mcu_us: now_us,
                        source_age_us: 0,
                        mode: CompanionMode::AutonomousVelocity {
                            vx_m_s: 4.0,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        },
                    });
                    node.feed_companion_bytes(
                        now_us,
                        encode_companion_frame(&dup_cmd, &mut wire_buf).unwrap(),
                    );

                    let stale_cmd = CompanionFrame::Command(CompanionCommand {
                        seq: 0,
                        producer_mcu_us: now_us,
                        source_age_us: 0,
                        mode: CompanionMode::HoldPosition,
                    });
                    node.feed_companion_bytes(
                        now_us,
                        encode_companion_frame(&stale_cmd, &mut wire_buf).unwrap(),
                    );
                }

                let (out, safe) = node.step_1khz(now_us, false);
                let elapsed_us = now_us - 10_000;
                if elapsed_us <= 200_000 {
                    assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
                } else {
                    assert_eq!(
                        out.authority(),
                        ControlAuthority::McuFailsafe,
                        "{domain:?} must remain in McuFailsafe at +{elapsed_us} us under continuous duplicate commands"
                    );
                    assert!(safe.is_zero_motion());
                    if first_failsafe_elapsed_us.is_none() {
                        first_failsafe_elapsed_us = Some(elapsed_us);
                    }
                }
            }

            assert_eq!(
                first_failsafe_elapsed_us,
                Some(201_000),
                "{domain:?} must engage McuFailsafe at exact 201_000 us when only duplicate/stale commands arrive"
            );
            assert_eq!(node.replayed_commands(), 28);
            assert_eq!(node.rx_wire_ok(), 2);
            assert_eq!(node.crc_error_count(), 0);

            // A genuinely advancing `seq = 2` command at `310_000 us` recovers companion authority cleanly.
            let recovery_cmd = CompanionFrame::Command(CompanionCommand {
                seq: 2,
                producer_mcu_us: 310_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            });
            node.feed_companion_bytes(
                310_000,
                encode_companion_frame(&recovery_cmd, &mut wire_buf).unwrap(),
            );
            node.feed_crsf_bytes(
                310_000,
                build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
            );
            let (out_rec, _) = node.step_1khz(310_000, false);
            assert_eq!(out_rec.authority(), ControlAuthority::CompanionAutonomous);
            assert_eq!(node.rx_wire_ok(), 3);
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn dead_producer_with_live_40hz_pings_and_1hz_hellos_enters_mcu_failsafe_at_exact_201ms() {
        for domain in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            for (mode, expected_auth) in [
                (
                    CompanionMode::AutonomousVelocity {
                        vx_m_s: 2.0,
                        vy_m_s: 0.0,
                        vz_m_s: if domain == VehicleDomain::Quadcopter {
                            -1.5
                        } else {
                            0.0
                        },
                        yaw_rate_rad_s: 0.0,
                    },
                    ControlAuthority::CompanionAutonomous,
                ),
                (
                    CompanionMode::HoldPosition,
                    ControlAuthority::CompanionAutonomous,
                ),
                (
                    CompanionMode::TeleopVelocity {
                        vx_m_s: 1.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.1,
                    },
                    ControlAuthority::CompanionTeleop,
                ),
            ] {
                let mut node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
                let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
                let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
                arm_node_cleanly(&mut node);

                // Producer delivers one valid `CompanionCommand(seq = 1)` at `10_000 us` and then
                // dies while `bbnav::trunk` continues sending `40 Hz` `Ping`s + `1 Hz` `Hello`s!
                let cmd_frame = CompanionFrame::Command(CompanionCommand {
                    seq: 1,
                    producer_mcu_us: 10_000,
                    source_age_us: 0,
                    mode,
                });
                node.feed_companion_bytes(
                    10_000,
                    encode_companion_frame(&cmd_frame, &mut wire_buf).unwrap(),
                );

                let mut ping_seq = 0u32;
                let mut first_failsafe_elapsed_us = None;
                for step in 0..=250_u64 {
                    let now_us = 10_000 + step * 1_000;
                    if step.is_multiple_of(20) {
                        node.feed_crsf_bytes(
                            now_us,
                            build_crsf_rc_bytes(992, 992, 172, 992, true, false, &mut crsf_buf),
                        );
                    }
                    if step.is_multiple_of(25) {
                        ping_seq = ping_seq.wrapping_add(1);
                        let ping = CompanionFrame::Ping(PingFrame {
                            ping_seq,
                            t1_companion_tx_us: now_us,
                        });
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&ping, &mut wire_buf).unwrap(),
                        );
                    }
                    if step == 0 || step == 100 || step == 200 {
                        let hello = CompanionFrame::Hello(HelloFrame::current(0xABCD_1234));
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&hello, &mut wire_buf).unwrap(),
                        );
                    }

                    let (out, safe) = node.step_1khz(now_us, false);
                    let elapsed_us = now_us - 10_000;
                    if elapsed_us <= COMPANION_TIMEOUT_US {
                        assert_eq!(
                            out.authority(),
                            expected_auth,
                            "{domain:?} {mode:?} must retain {expected_auth:?} at +{elapsed_us} us"
                        );
                    } else {
                        assert_eq!(
                            out.authority(),
                            ControlAuthority::McuFailsafe,
                            "{domain:?} {mode:?} must reach McuFailsafe at +{elapsed_us} us despite 40 Hz Pings"
                        );
                        assert!(safe.is_zero_motion());
                        if first_failsafe_elapsed_us.is_none() {
                            first_failsafe_elapsed_us = Some(elapsed_us);
                        }
                    }
                }

                assert_eq!(
                    first_failsafe_elapsed_us,
                    Some(201_000),
                    "{domain:?} {mode:?} must enter McuFailsafe at exact 201_000 us"
                );
            }
        }
    }
}
