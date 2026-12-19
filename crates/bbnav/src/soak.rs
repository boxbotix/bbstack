// SPDX-License-Identifier: Apache-2.0 OR MIT

pub mod fault;
pub mod hitl;

pub use fault::{CampaignReport, run_fault_campaign};
pub use hitl::{
    BlackoutCycleBracket, BracketRejectReason, DEFAULT_HITL_BLACKOUT_INTERVAL_S,
    DEFAULT_HITL_BLACKOUT_MS, DEFAULT_HITL_DURATION_S, DEFAULT_HITL_MAX_LOOP_DT_US,
    DEFAULT_HITL_RECOVERY_TIMEOUT_MS, DEFAULT_HITL_REPORT_INTERVAL_S, DEFAULT_HITL_WARMUP_S,
    HitlSoakConfig, HitlSoakSummary, MIN_HITL_BLACKOUT_MS, MIN_HITL_MAX_LOOP_DT_US,
    TELEMETRY_STALE_TIMEOUT_US, format_hitl_soak_summary, parse_hitl_soak_args, run_hitl_soak,
    validate_blackout_bracket,
};

use std::collections::VecDeque;

use bbcore::{COMPANION_TIMEOUT_US, mode_is_finite};
use bbcrsf::{CRSF_MAX_PACKET_LEN, CRSF_TICKS_MID, CRSF_TICKS_MIN, LinkStatistics};
use bbsim::{SitlConfig, SplitMix64, VirtualReflexNode, crsf_rc_frame};
use bbwire::{
    CompanionFrame, CompanionFrameDecoder, CompanionMode, ControlAuthority, DEFAULT_MAX_RTT_US,
    DEFAULT_MAX_SLEW_US, MAX_COBS_BODY_LEN, MAX_WIRE_FRAME_LEN, VehicleDomain,
};

use crate::trunk::CompanionTrunkCore;

/// `VirtualReflexNode` (like the firmware) queues `McuTelemetry` every fourth 1 kHz tick.
pub const MCU_TELEMETRY_TICKS: u64 = 4;

/// Timestamped byte chunk received by `bbnav` from the MCU link at monotonic companion
/// timestamp `rx_companion_us`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SoakRxChunk {
    pub rx_companion_us: u64,
    pub bytes: Vec<u8>,
}

/// Synchronous virtual-clock byte-stream fault-campaign seam for deterministic `CommandMux` soak
/// runs (live async `/dev/ttyAMA*` `RTS`/`CTS` burn-in orchestration lives in [`hitl`]).
pub trait SoakTransport {
    /// Advances the link to `companion_now_us`, transmitting `tx_bytes` sent at `companion_now_us`
    /// and appending any outbound MCU wire chunks that have arrived at or before `companion_now_us`
    /// into `rx_out`.
    fn exchange(&mut self, companion_now_us: u64, tx_bytes: &[u8], rx_out: &mut Vec<SoakRxChunk>);
}

/// Configuration for [`run_soak`] and the `bbnav soak` CLI subcommand.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SoakConfig {
    pub ticks: u64,
    pub seed: u64,
    pub blackout_ms: u64,
}

impl Default for SoakConfig {
    fn default() -> Self {
        Self {
            ticks: 5_000,
            seed: 0xB07B_071C_50A4_0001,
            blackout_ms: 350,
        }
    }
}

/// Structured link, clock-sync, and watchdog health summary produced by [`run_soak`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SoakSummary {
    pub ticks: u64,
    pub clock_locked: bool,
    pub last_rtt_us: Option<u64>,
    pub estimated_offset_us: Option<i64>,
    pub clock_sync_rejected_samples: u32,
    pub telemetry_frames: u32,
    pub pre_blackout_authority_confirmed: bool,
    pub pre_blackout_failsafe_count: u32,
    pub failsafe_count: u32,
    pub crc_error_count: u32,
    pub max_loop_dt_us: u16,
    pub observed_blackout_to_failsafe_us: Option<u64>,
    pub recovered_after_blackout: bool,
    pub decoder_errors_on_companion: u32,
    pub envelope_violations: u64,
}

impl SoakSummary {
    /// Returns `true` iff clock sync locked without RTT rejections, armed companion authority held
    /// cleanly in recent telemetry immediately prior to blackout (`<= MCU_TELEMETRY_TICKS *
    /// pre_blackout_max_loop_dt_us` before blackout start), blackout triggered a fresh
    /// `McuFailsafe` transition whose first report is bracketed within `<= MCU_TELEMETRY_TICKS *
    /// max_loop_dt_us` after its immediately preceding zero-failsafe companion-authority telemetry
    /// at an age in `(200_000, 200_000 + MCU_TELEMETRY_TICKS * max_loop_dt_us]` (the first tick
    /// past `200_000 us` plus at most one telemetry period, the resolution the companion can see),
    /// companion control recovered cleanly afterward, and zero wire/output safety violations
    /// occurred.
    pub const fn passed(&self) -> bool {
        let max_dt_us = self.max_loop_dt_us as u64;
        let blackout_ok = match self.observed_blackout_to_failsafe_us {
            Some(dt_us) => {
                dt_us > COMPANION_TIMEOUT_US
                    && dt_us <= COMPANION_TIMEOUT_US + MCU_TELEMETRY_TICKS * max_dt_us
            }
            None => false,
        };
        self.ticks > 0
            && self.clock_locked
            && self.clock_sync_rejected_samples == 0
            && self.telemetry_frames > 0
            && self.pre_blackout_authority_confirmed
            && self.pre_blackout_failsafe_count == 0
            && self.failsafe_count > self.pre_blackout_failsafe_count
            && blackout_ok
            && self.recovered_after_blackout
            && self.decoder_errors_on_companion == 0
            && self.envelope_violations == 0
    }
}

/// [`SoakTransport`] over the one simulated MCU, [`VirtualReflexNode`] (a `Rover` with physics),
/// with a fixed MCU-minus-companion clock offset and symmetric one-way wire delay. Each exchange
/// is one 1 kHz MCU tick: deliver arrived companion bytes, send a 50 Hz receiver burst, step,
/// then send what the MCU's TX task would.
#[derive(Debug)]
pub struct SimulatedLink {
    node: VirtualReflexNode,
    mcu_offset_us: i64,
    one_way_delay_us: u64,
    inbound_queue: VecDeque<(u64, Vec<u8>)>,
    outbound_queue: VecDeque<SoakRxChunk>,
    inbound_decoder: CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
    seen_rx_cmd: bool,
    last_rc_mcu_us: Option<u64>,
    envelope_violations: u64,
}

impl SimulatedLink {
    pub fn new(mcu_offset_us: i64, one_way_delay_us: u64) -> Self {
        Self {
            node: VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default()),
            mcu_offset_us,
            one_way_delay_us,
            inbound_queue: VecDeque::new(),
            outbound_queue: VecDeque::new(),
            inbound_decoder: CompanionFrameDecoder::new(),
            seen_rx_cmd: false,
            last_rc_mcu_us: None,
            envelope_violations: 0,
        }
    }

    pub const fn envelope_violations(&self) -> u64 {
        self.envelope_violations
    }

    pub const fn node(&self) -> &VirtualReflexNode {
        &self.node
    }

    fn companion_to_mcu(&self, companion_us: u64) -> u64 {
        ((companion_us as i128) + i128::from(self.mcu_offset_us)).max(0) as u64
    }

    fn mcu_to_companion(&self, mcu_us: u64) -> u64 {
        ((mcu_us as i128) - i128::from(self.mcu_offset_us)).max(0) as u64
    }
}

/// One receiver burst: `0x14` link statistics then `0x16` channels at neutral sticks, idle
/// throttle and override off.
fn rc_burst(arm_high: bool) -> Vec<u8> {
    let mut buf = [0u8; CRSF_MAX_PACKET_LEN];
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
    let mut bytes = bbcrsf::encode_link_statistics(&stats, &mut buf)
        .expect("encode link stats")
        .to_vec();
    bytes.extend_from_slice(crsf_rc_frame(
        CRSF_TICKS_MID,
        CRSF_TICKS_MID,
        CRSF_TICKS_MIN,
        CRSF_TICKS_MID,
        arm_high,
        false,
        &mut buf,
    ));
    bytes
}

impl SoakTransport for SimulatedLink {
    fn exchange(&mut self, companion_now_us: u64, tx_bytes: &[u8], rx_out: &mut Vec<SoakRxChunk>) {
        let mcu_now_us = self.companion_to_mcu(companion_now_us);
        // Arming needs a fresh command already in the mux, and a tick applies RC before its
        // command, so the switch goes up only once a command arrived on an earlier tick.
        let arm_high = self.seen_rx_cmd;
        if !tx_bytes.is_empty() {
            self.inbound_queue.push_back((
                mcu_now_us.saturating_add(self.one_way_delay_us),
                tx_bytes.to_vec(),
            ));
        }

        while self
            .inbound_queue
            .front()
            .is_some_and(|(arrival_mcu_us, _)| *arrival_mcu_us <= mcu_now_us)
        {
            let (rx_mcu_us, bytes) = self.inbound_queue.pop_front().expect("checked front");
            for &b in &bytes {
                if let Some(Ok(CompanionFrame::Command(cmd))) = self.inbound_decoder.push_byte(b)
                    && mode_is_finite(&cmd.mode)
                {
                    self.seen_rx_cmd = true;
                }
            }
            self.node.feed_companion_bytes(rx_mcu_us, &bytes);
        }

        // 50 Hz safety-pilot receiver (#32 active-command-source pre-arm gate, see `arm_high`).
        if self
            .last_rc_mcu_us
            .is_none_or(|t| mcu_now_us.saturating_sub(t) >= 20_000)
        {
            let burst = rc_burst(arm_high);
            self.node.feed_rc_bytes(mcu_now_us, &burst);
            self.last_rc_mcu_us = Some(mcu_now_us);
        }

        let (out, safe) = self.node.step_1khz(mcu_now_us);
        if !safe.is_all_finite()
            || (!out.armed && !safe.is_zero_motion())
            || (out.authority() == ControlAuthority::McuFailsafe && !safe.is_zero_motion())
        {
            self.envelope_violations += 1;
        }

        let mut bytes = Vec::new();
        self.node.poll_companion_tx(mcu_now_us, &mut bytes);
        if !bytes.is_empty() {
            self.outbound_queue.push_back(SoakRxChunk {
                rx_companion_us: self
                    .mcu_to_companion(mcu_now_us)
                    .saturating_add(self.one_way_delay_us),
                bytes,
            });
        }

        while self
            .outbound_queue
            .front()
            .is_some_and(|chunk| chunk.rx_companion_us <= companion_now_us)
        {
            rx_out.push(self.outbound_queue.pop_front().expect("checked front"));
        }
    }
}

/// Runs a deterministic companion soak campaign of `config.ticks` (1 kHz step resolution) with
/// [`CompanionTrunkCore`] as the companion over `transport`, injecting CRC corruption and a
/// `config.blackout_ms` companion blackout, and returning [`SoakSummary`].
pub fn run_soak(config: &SoakConfig, transport: &mut dyn SoakTransport) -> SoakSummary {
    let mut core = CompanionTrunkCore::new(
        COMPANION_TIMEOUT_US,
        DEFAULT_MAX_RTT_US,
        DEFAULT_MAX_SLEW_US,
    );
    let mut rng = SplitMix64::new(config.seed);
    let mut own_cmd_decoder = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();

    let blackout_start_tick = (config.ticks / 3).max(250);
    let blackout_end_tick = blackout_start_tick.saturating_add(config.blackout_ms);

    let mut companion_now_us: u64 = 10_000_000;

    let mut tx_bytes = Vec::with_capacity(512);
    let mut rx_chunks = Vec::with_capacity(8);
    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

    let mut blackout_start_mcu_us: Option<u64> = None;
    // MCU-clock instant the first post-blackout command can reach the MCU: until then the MCU
    // must stay in failsafe, and without it there is no recovery to judge.
    let mut first_resumed_cmd_mcu_us: Option<u64> = None;
    // Latest telemetry at or before `blackout_start_mcu_us`:
    // `(uptime_us, active_authority, armed, failsafe_count, pre_blackout_max_loop_dt_us)`.
    let mut last_pre_blackout_obs: Option<(u64, ControlAuthority, bool, u32, u16)> = None;
    let mut pre_blackout_max_loop_dt_us: u16 = 0;
    // Immediately preceding decoded telemetry before the first blackout `McuFailsafe` report:
    // `(uptime_us, active_authority, failsafe_count)`. Invalidated (`None`) on any MCU timestamp
    // regression until fresh ordered telemetry (`t.uptime_us >= max_seen_telem_mcu_us`) arrives.
    let mut max_seen_telem_mcu_us: Option<u64> = None;
    let mut last_pre_failsafe_obs: Option<(u64, ControlAuthority, u32)> = None;
    let mut last_pre_blackout_expiry_anchor_mcu_us: Option<u64> = None;

    let mut first_blackout_failsafe_seen = false;
    let mut observed_blackout_to_failsafe_us: Option<u64> = None;
    let mut failsafe_transition_mcu_us: Option<u64> = None;
    let mut recovered_after_blackout = false;
    let mut saw_armed_telemetry = false;

    let mut telemetry_frames: u32 = 0;
    let mut failsafe_count: u32 = 0;
    let mut crc_error_count: u32 = 0;
    let mut max_loop_dt_us: u16 = 0;
    let mut envelope_violations: u64 = 0;

    let is_pre_blackout_confirmed =
        |start_mcu: Option<u64>, pre_obs: Option<(u64, ControlAuthority, bool, u32, u16)>| {
            let (Some(start_mcu), Some((pre_us, auth, armed, fs_cnt, pre_max_dt_us))) =
                (start_mcu, pre_obs)
            else {
                return false;
            };
            let pre_window_us = MCU_TELEMETRY_TICKS * u64::from(pre_max_dt_us);
            pre_us <= start_mcu
                && start_mcu - pre_us <= pre_window_us
                && armed
                && matches!(
                    auth,
                    ControlAuthority::CompanionAutonomous | ControlAuthority::CompanionTeleop
                )
                && fs_cnt == 0
        };

    for tick in 0..config.ticks {
        // Inject occasional sub-millisecond loop jitter so max_loop_dt_us tracking is exercised
        let step_us = if tick > 0 && tick % 797 == 111 {
            1_310
        } else if tick > 0 && tick % 613 == 77 {
            950
        } else {
            1_000
        };
        companion_now_us += step_us;
        tx_bytes.clear();
        rx_chunks.clear();

        let companion_to_mcu = |snap_offset: Option<i64>| {
            snap_offset.map(|o| ((companion_now_us as i128) + i128::from(o)).max(0) as u64)
        };
        let in_blackout = (blackout_start_tick..blackout_end_tick).contains(&tick);
        if tick == blackout_start_tick {
            blackout_start_mcu_us = companion_to_mcu(core.snapshot(companion_now_us).offset_us);
        }
        if !in_blackout {
            if tick.is_multiple_of(1_000)
                && let Ok(encoded) = core.encode_hello(companion_now_us, &mut wire_buf)
            {
                tx_bytes.extend_from_slice(encoded);
                core.note_hello_sent(companion_now_us);
            }

            // 40 Hz Ping frames for ClockSync
            if tick.is_multiple_of(25)
                && let Ok(encoded) = core.encode_ping(companion_now_us, &mut wire_buf)
            {
                tx_bytes.extend_from_slice(encoded);
                core.note_ping_sent();
            }

            // Deterministically inject occasional corrupted wire frames before valid commands
            if tick > 50 && tick.is_multiple_of(211) && (rng.next_u64() & 1) == 0 {
                tx_bytes.extend_from_slice(&[0x04, 0xDE, 0xAD, 0xBE, 0x00]);
            }

            // 50 Hz CompanionCommand frames (plus exact blackout boundaries); the core sends
            // nothing until its clock is locked.
            if tick.is_multiple_of(20)
                || tick + 1 == blackout_start_tick
                || tick == blackout_end_tick
            {
                // Hold neutral until the vehicle confirms armed telemetry under companion authority
                // (#85), then drive alternating autonomous and teleop velocity setpoints.
                let mode = if !saw_armed_telemetry {
                    CompanionMode::HoldPosition
                } else if tick % 400 < 200 {
                    CompanionMode::AutonomousVelocity {
                        vx_m_s: 1.75,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.12,
                    }
                } else {
                    CompanionMode::TeleopVelocity {
                        vx_m_s: 1.1,
                        vy_m_s: -0.2,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: -0.08,
                    }
                };
                if let Ok(Some(encoded)) =
                    core.encode_command(companion_now_us, mode, &mut wire_buf)
                {
                    // The expiry anchor is the last command sent before the blackout starts, at
                    // its conservative (backdated) producer stamp.
                    if tick < blackout_start_tick {
                        for &b in encoded {
                            if let Some(Ok(CompanionFrame::Command(cmd))) =
                                own_cmd_decoder.push_byte(b)
                            {
                                last_pre_blackout_expiry_anchor_mcu_us = Some(cmd.producer_mcu_us);
                            }
                        }
                    }
                    // The recovery boundary is when the first command sent after the blackout can
                    // reach the MCU: its actual send instant on the MCU clock (the producer stamp
                    // is backdated) plus the one-way delay of the symmetric link.
                    if tick >= blackout_end_tick && first_resumed_cmd_mcu_us.is_none() {
                        let snap = core.snapshot(companion_now_us);
                        if let Some(offset_us) = snap.offset_us {
                            let sent_mcu_us =
                                ((companion_now_us as i128) + i128::from(offset_us)).max(0) as u64;
                            first_resumed_cmd_mcu_us =
                                Some(sent_mcu_us.saturating_add(snap.last_rtt_us.unwrap_or(0) / 2));
                        }
                    }
                    tx_bytes.extend_from_slice(encoded);
                    core.note_command_sent(companion_now_us);
                }
            }
        }

        transport.exchange(companion_now_us, &tx_bytes, &mut rx_chunks);

        // Feed the core one COBS frame at a time (a trailing partial frame stays buffered in its
        // decoder) so every telemetry frame in a chunk is checked, not only the last.
        let frames = rx_chunks.iter().flat_map(|chunk| {
            chunk
                .bytes
                .split_inclusive(|&b| b == 0x00)
                .map(move |frame| (chunk.rx_companion_us, frame))
        });
        for (rx_companion_us, frame) in frames {
            let Some(t) = core.ingest_rx_bytes(rx_companion_us, frame) else {
                continue;
            };
            telemetry_frames = telemetry_frames.saturating_add(1);
            if t.armed {
                saw_armed_telemetry = true;
            }
            failsafe_count = t.failsafe_count;
            crc_error_count = t.crc_error_count;
            max_loop_dt_us = max_loop_dt_us.max(t.max_loop_dt_us);

            if t.quat_wxyz.iter().any(|v| !v.is_finite())
                || !t.imu.is_finite_sample()
                || t.active_authority == ControlAuthority::DirectCrsfOverride
            {
                envelope_violations += 1;
            }

            if blackout_start_mcu_us.is_none_or(|start_mcu| t.uptime_us <= start_mcu)
                && (tick < blackout_start_tick || blackout_start_mcu_us.is_some())
            {
                pre_blackout_max_loop_dt_us = pre_blackout_max_loop_dt_us.max(t.max_loop_dt_us);
                if last_pre_blackout_obs.is_none_or(|(prev_us, ..)| t.uptime_us >= prev_us) {
                    last_pre_blackout_obs = Some((
                        t.uptime_us,
                        t.active_authority,
                        t.armed,
                        t.failsafe_count,
                        pre_blackout_max_loop_dt_us,
                    ));
                }
            }

            let before_legitimate_resume =
                first_resumed_cmd_mcu_us.is_none_or(|resume_mcu| t.uptime_us < resume_mcu);

            if let Some(start_mcu) = blackout_start_mcu_us
                && t.uptime_us > start_mcu
                && before_legitimate_resume
            {
                let pre_confirmed =
                    is_pre_blackout_confirmed(blackout_start_mcu_us, last_pre_blackout_obs);
                let pre_fs_cnt = last_pre_blackout_obs.map_or(0, |(_, _, _, c, _)| c);
                if !first_blackout_failsafe_seen {
                    if t.active_authority == ControlAuthority::McuFailsafe {
                        // Consume the first blackout McuFailsafe report regardless of count so no
                        // later report can replace it; award timing only when baseline, fresh
                        // increment, and ordered immediate predecessor all hold on this report.
                        first_blackout_failsafe_seen = true;
                        if pre_confirmed && t.failsafe_count > pre_fs_cnt {
                            failsafe_transition_mcu_us = Some(t.uptime_us);
                            let transition_window_us =
                                MCU_TELEMETRY_TICKS * u64::from(max_loop_dt_us);
                            let bracketed = last_pre_failsafe_obs.is_some_and(
                                |(prev_us, prev_auth, prev_fs_cnt)| {
                                    matches!(
                                        prev_auth,
                                        ControlAuthority::CompanionAutonomous
                                            | ControlAuthority::CompanionTeleop
                                    ) && prev_fs_cnt == 0
                                        && t.uptime_us > prev_us
                                        && t.uptime_us - prev_us <= transition_window_us
                                },
                            );
                            if bracketed
                                && let Some(anchor_mcu_us) = last_pre_blackout_expiry_anchor_mcu_us
                            {
                                observed_blackout_to_failsafe_us =
                                    Some(t.uptime_us.saturating_sub(anchor_mcu_us));
                            }
                        }
                    } else if pre_confirmed && t.failsafe_count > pre_fs_cnt {
                        // Failsafe counter incremented and left McuFailsafe before any
                        // resumed command could legitimately arrive across the link.
                        first_blackout_failsafe_seen = true;
                        failsafe_transition_mcu_us = Some(t.uptime_us);
                        envelope_violations += 1;
                    }
                } else if t.active_authority != ControlAuthority::McuFailsafe {
                    // MCU left McuFailsafe during blackout before recovery command could
                    // legitimately arrive across the link.
                    envelope_violations += 1;
                }
            }

            // Track the greatest MCU timestamp and immediately preceding telemetry across EVERY
            // decoded telemetry frame while waiting for the first blackout report (pre-blackout,
            // unlocked-clock, blackout non-failsafe, and post-resume frames alike) so a post-resume
            // sample decoded before a delayed blackout McuFailsafe invalidates ordering.
            if !first_blackout_failsafe_seen {
                if max_seen_telem_mcu_us.is_some_and(|max_us| t.uptime_us < max_us) {
                    last_pre_failsafe_obs = None;
                } else {
                    max_seen_telem_mcu_us = Some(t.uptime_us);
                    last_pre_failsafe_obs =
                        Some((t.uptime_us, t.active_authority, t.failsafe_count));
                }
            }

            if let Some(fs_mcu_us) = failsafe_transition_mcu_us
                && let Some(resume_mcu) = first_resumed_cmd_mcu_us
                && t.uptime_us > fs_mcu_us
                && t.uptime_us >= resume_mcu
            {
                if matches!(
                    t.active_authority,
                    ControlAuthority::CompanionAutonomous | ControlAuthority::CompanionTeleop
                ) {
                    recovered_after_blackout = true;
                } else if recovered_after_blackout {
                    envelope_violations += 1;
                }
            }
        }
    }

    let pre_blackout_authority_confirmed =
        is_pre_blackout_confirmed(blackout_start_mcu_us, last_pre_blackout_obs);
    let pre_blackout_failsafe_count = last_pre_blackout_obs.map_or(0, |(_, _, _, c, _)| c);
    let health = core.snapshot(companion_now_us);

    SoakSummary {
        ticks: config.ticks,
        clock_locked: health.clock_locked,
        last_rtt_us: health.last_rtt_us,
        estimated_offset_us: health.offset_us,
        clock_sync_rejected_samples: health.rejected_clock_samples,
        telemetry_frames,
        pre_blackout_authority_confirmed,
        pre_blackout_failsafe_count,
        failsafe_count,
        crc_error_count,
        max_loop_dt_us,
        observed_blackout_to_failsafe_us,
        recovered_after_blackout,
        decoder_errors_on_companion: u32::try_from(health.rx_decode_errors).unwrap_or(u32::MAX),
        envelope_violations,
    }
}

/// Parses CLI arguments after `bbnav soak` (`[--ticks N] [--seed N] [--blackout-ms N]`).
pub fn parse_soak_args(args: &[String]) -> Result<SoakConfig, String> {
    let mut cfg = SoakConfig::default();
    let mut idx = 0usize;
    while idx < args.len() {
        let flag = args[idx].as_str();
        let val = args
            .get(idx + 1)
            .ok_or_else(|| format!("missing value for flag '{flag}'"))?;
        match flag {
            "--ticks" => {
                cfg.ticks = parse_u64_arg(val)
                    .ok_or_else(|| format!("invalid integer for --ticks: '{val}'"))?;
                if cfg.ticks == 0 {
                    return Err("--ticks must be >= 1".to_string());
                }
            }
            "--seed" => {
                cfg.seed = parse_u64_arg(val)
                    .ok_or_else(|| format!("invalid integer for --seed: '{val}'"))?;
            }
            "--blackout-ms" => {
                cfg.blackout_ms = parse_u64_arg(val)
                    .ok_or_else(|| format!("invalid integer for --blackout-ms: '{val}'"))?;
            }
            other => return Err(format!("unknown soak flag '{other}'")),
        }
        idx += 2;
    }
    Ok(cfg)
}

fn parse_u64_arg(raw: &str) -> Option<u64> {
    if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
        u64::from_str_radix(hex, 16).ok()
    } else {
        raw.parse::<u64>().ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bbwire::{
        CompanionCommand, McuFrame, McuFrameDecoder, encode_companion_frame, encode_mcu_frame,
    };

    /// The companion sees the failsafe in the first telemetry after the first tick past
    /// `200_000 us`: age in `(200_000, 200_000 + MCU_TELEMETRY_TICKS * max_loop_dt_us]`.
    fn assert_failsafe_seen_within_one_telemetry_period(sum: &SoakSummary) {
        let age_us = sum
            .observed_blackout_to_failsafe_us
            .expect("blackout failsafe observed in telemetry");
        assert!(age_us > 200_000, "failsafe before 200 ms: {age_us}");
        assert!(
            age_us <= 200_000 + MCU_TELEMETRY_TICKS * u64::from(sum.max_loop_dt_us),
            "failsafe later than one telemetry period past 200 ms: {age_us}"
        );
    }

    struct PreBlackoutTxDropTransport<T> {
        inner: T,
        call_tick: u64,
        drop_range: std::ops::Range<u64>,
    }

    impl<T: SoakTransport> SoakTransport for PreBlackoutTxDropTransport<T> {
        fn exchange(
            &mut self,
            companion_now_us: u64,
            tx_bytes: &[u8],
            rx_out: &mut Vec<SoakRxChunk>,
        ) {
            let effective_tx = if self.drop_range.contains(&self.call_tick) {
                &[]
            } else {
                tx_bytes
            };
            self.call_tick += 1;
            self.inner.exchange(companion_now_us, effective_tx, rx_out);
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_runner_verifies_scheduled_rtt_across_delays_and_rejects_over_threshold_rtt() {
        let cfg = SoakConfig {
            ticks: 3_000,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 350,
        };

        // 1. 180 us one-way link delay -> true RTT 360 us, exact +420_000 us offset
        let mut ep_180 = SimulatedLink::new(420_000, 180);
        let sum_180 = run_soak(&cfg, &mut ep_180);
        assert!(sum_180.passed(), "180 us delay soak must pass: {sum_180:?}");
        assert!(
            ep_180.node().mux().transitions().to_mcu_failsafe >= 1
                && ep_180.node().mux().is_armed(),
            "soak vehicle must be armed under companion control after recovery"
        );
        assert_eq!(ep_180.envelope_violations(), 0);
        assert!(sum_180.clock_locked);
        assert_eq!(sum_180.last_rtt_us, Some(360));
        assert_eq!(sum_180.estimated_offset_us, Some(420_000));
        assert!(sum_180.pre_blackout_authority_confirmed);
        assert_eq!(sum_180.pre_blackout_failsafe_count, 0);
        assert_failsafe_seen_within_one_telemetry_period(&sum_180);
        assert_eq!(sum_180.failsafe_count, 1);
        assert!(sum_180.crc_error_count >= 1);
        assert_eq!(sum_180.max_loop_dt_us, 1_310);
        assert!(sum_180.recovered_after_blackout);

        // 2. 1_000 us one-way link delay -> true RTT 2_000 us, exact +420_000 us offset
        let mut ep_1000 = SimulatedLink::new(420_000, 1_000);
        let sum_1000 = run_soak(&cfg, &mut ep_1000);
        assert!(
            sum_1000.passed(),
            "1_000 us delay soak must pass: {sum_1000:?}"
        );
        assert_eq!(sum_1000.last_rtt_us, Some(2_000));
        assert_eq!(sum_1000.estimated_offset_us, Some(420_000));

        // 3. TeleopVelocity pre-blackout mode (ticks == 3_600 -> blackout_start_tick == 1_200,
        // tick 1_199 % 400 == 399 >= 200) also passes discrete-tick bounds
        let teleop_cfg = SoakConfig {
            ticks: 3_600,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 350,
        };
        let mut ep_teleop = SimulatedLink::new(-310_000, 450);
        let sum_teleop = run_soak(&teleop_cfg, &mut ep_teleop);
        assert!(
            sum_teleop.passed(),
            "TeleopVelocity pre-blackout soak must pass: {sum_teleop:?}"
        );
        assert_eq!(sum_teleop.last_rtt_us, Some(900));
        assert_eq!(sum_teleop.estimated_offset_us, Some(-310_000));

        // 4. 3_000 us one-way delay -> RTT 6_000 us > 5_000 us DEFAULT_MAX_RTT_US -> rejected!
        let mut ep_over_rtt = SimulatedLink::new(420_000, 3_000);
        let sum_over_rtt = run_soak(&cfg, &mut ep_over_rtt);
        assert!(!sum_over_rtt.clock_locked);
        assert_eq!(sum_over_rtt.last_rtt_us, None);
        assert!(sum_over_rtt.clock_sync_rejected_samples > 0);
        assert!(
            !sum_over_rtt.passed(),
            "over-threshold RTT link must fail soak"
        );
    }

    struct NthPongDelaySpikeTransport<T> {
        inner: T,
        spike_pong_index: u32,
        extra_delay_us: u64,
        pong_count: u32,
        pending_spiked_chunks: Vec<SoakRxChunk>,
    }

    impl<T: SoakTransport> SoakTransport for NthPongDelaySpikeTransport<T> {
        fn exchange(
            &mut self,
            companion_now_us: u64,
            tx_bytes: &[u8],
            rx_out: &mut Vec<SoakRxChunk>,
        ) {
            let mut raw_chunks = Vec::new();
            self.inner
                .exchange(companion_now_us, tx_bytes, &mut raw_chunks);

            for mut chunk in raw_chunks {
                let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                let mut contains_pong = false;
                for &b in &chunk.bytes {
                    if let Some(Ok(McuFrame::Pong(_))) = dec.push_byte(b) {
                        contains_pong = true;
                    }
                }
                if contains_pong {
                    self.pong_count += 1;
                    if self.pong_count == self.spike_pong_index {
                        chunk.rx_companion_us =
                            chunk.rx_companion_us.saturating_add(self.extra_delay_us);
                        self.pending_spiked_chunks.push(chunk);
                        continue;
                    }
                }
                rx_out.push(chunk);
            }

            let mut idx = 0usize;
            while idx < self.pending_spiked_chunks.len() {
                if self.pending_spiked_chunks[idx].rx_companion_us <= companion_now_us {
                    rx_out.push(self.pending_spiked_chunks.remove(idx));
                } else {
                    idx += 1;
                }
            }
            rx_out.sort_by_key(|c| c.rx_companion_us);
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_runner_captures_blackout_transition_telemetry_arriving_at_or_after_blackout_end() {
        // 1. AutonomousVelocity pre-blackout with blackout_ms == 202 and 2_000 us one-way delay:
        // MCU enters McuFailsafe inside blackout, and its transition telemetry arrives 2_000 us
        // later right on `blackout_end_tick` (in_blackout == false).
        let boundary_auto_cfg = SoakConfig {
            ticks: 3_000,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 202,
        };
        let mut ep_auto = SimulatedLink::new(420_000, 2_000);
        let sum_auto = run_soak(&boundary_auto_cfg, &mut ep_auto);
        assert!(
            sum_auto.passed(),
            "202 ms blackout with 2_000 us return delay must pass: {sum_auto:?}"
        );
        assert_eq!(sum_auto.last_rtt_us, Some(4_000));
        assert_failsafe_seen_within_one_telemetry_period(&sum_auto);
        assert!(sum_auto.recovered_after_blackout);

        // 2. TeleopVelocity pre-blackout with blackout_ms == 203 and 2_000 us one-way delay:
        // transition telemetry arrives strictly AFTER `blackout_end_tick`, across the 950 us jitter
        // step at tick 1_303 (`1_303 % 613 == 77`).
        let boundary_teleop_cfg = SoakConfig {
            ticks: 3_600,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 203,
        };
        let mut ep_teleop = SimulatedLink::new(420_000, 2_000);
        let sum_teleop = run_soak(&boundary_teleop_cfg, &mut ep_teleop);
        assert!(
            sum_teleop.passed(),
            "203 ms TeleopVelocity blackout with 2_000 us return delay must pass: {sum_teleop:?}"
        );
        assert_failsafe_seen_within_one_telemetry_period(&sum_teleop);
        assert!(sum_teleop.recovered_after_blackout);
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_runner_fails_when_post_lock_pong_spike_triggers_rtt_rejection() {
        let cfg = SoakConfig {
            ticks: 3_000,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 350,
        };
        // Good -> bad -> good: Pings 1..=9 lock ClockSync (RTT 360 us), Ping 10 spikes by +10_000 us
        // (RTT 10_360 us > 5_000 us), and Pings 11..N return to 360 us. ClockSync retains its prior
        // offset lock, while SoakSummary records the RTT rejection and fails `passed()`.
        let mut spiked_transport = NthPongDelaySpikeTransport {
            inner: SimulatedLink::new(420_000, 180),
            spike_pong_index: 10,
            extra_delay_us: 10_000,
            pong_count: 0,
            pending_spiked_chunks: Vec::new(),
        };
        let sum = run_soak(&cfg, &mut spiked_transport);
        assert!(sum.clock_locked);
        assert_eq!(sum.estimated_offset_us, Some(420_000));
        assert_eq!(sum.last_rtt_us, Some(360));
        assert_eq!(sum.clock_sync_rejected_samples, 1);
        assert!(
            !sum.passed(),
            "post-lock RTT rejection spike must fail soak: {sum:?}"
        );
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_runner_rejects_pre_blackout_failsafe_early_tx_drop_and_overdue_mcu() {
        let cfg = SoakConfig {
            ticks: 3_000,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 350,
        };

        // 1. Pre-blackout TX drop (ticks 700..1_000) puts MCU into McuFailsafe BEFORE
        // blackout_start_tick (1_000) -> must fail pre_blackout_authority_confirmed & fresh count!
        let mut early_failsafe_tx = PreBlackoutTxDropTransport {
            inner: SimulatedLink::new(420_000, 180),
            call_tick: 0,
            drop_range: 700..1_000,
        };
        let early_sum = run_soak(&cfg, &mut early_failsafe_tx);
        assert!(!early_sum.pre_blackout_authority_confirmed);
        assert!(early_sum.pre_blackout_failsafe_count >= 1);
        assert_eq!(early_sum.observed_blackout_to_failsafe_us, None);
        assert!(
            !early_sum.passed(),
            "MCU already in McuFailsafe prior to blackout must fail soak: {early_sum:?}"
        );

        // 2. Partial pre-blackout TX drop (ticks 850..1_000) keeps MCU in CompanionAutonomous at
        // tick 1_000, then trips McuFailsafe ~51 ms into blackout (<= 200_000 us from expected
        // pre-blackout command) -> must fail lower bound!
        let mut partial_drop_tx = PreBlackoutTxDropTransport {
            inner: SimulatedLink::new(420_000, 180),
            call_tick: 0,
            drop_range: 850..1_000,
        };
        let partial_sum = run_soak(&cfg, &mut partial_drop_tx);
        assert!(partial_sum.observed_blackout_to_failsafe_us.unwrap() <= 200_000);
        assert!(
            !partial_sum.passed(),
            "premature blackout failsafe from dropped pre-blackout TX must fail: {partial_sum:?}"
        );

        // 3. Overdue MCU: a test-only SoakTransport injects ONE fresh advancing CompanionCommand
        // ~30 ms into blackout (no production knob on SimulatedLink), pushing VirtualReflexNode's
        // genuine failsafe past `200_000 + 4 * max_loop_dt_us` -> must fail upper bound cleanly!
        struct SingleLateRefreshTransport {
            inner: SimulatedLink,
            mcu_offset_us: i64,
            call_tick: u64,
            inject_tick: u64,
            tx_decoder: CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
            last_cmd: Option<CompanionCommand>,
            injected: bool,
        }
        impl SoakTransport for SingleLateRefreshTransport {
            fn exchange(
                &mut self,
                companion_now_us: u64,
                tx_bytes: &[u8],
                rx_out: &mut Vec<SoakRxChunk>,
            ) {
                let tick = self.call_tick;
                self.call_tick += 1;
                for &b in tx_bytes {
                    if let Some(Ok(CompanionFrame::Command(cmd))) = self.tx_decoder.push_byte(b) {
                        self.last_cmd = Some(cmd);
                    }
                }
                if tick == self.inject_tick
                    && let Some(mut cmd) = self.last_cmd
                {
                    cmd.seq = cmd.seq.wrapping_add(1);
                    cmd.producer_mcu_us =
                        ((companion_now_us as i128) + i128::from(self.mcu_offset_us)).max(0) as u64;
                    cmd.source_age_us = 0;
                    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
                    let encoded = encode_companion_frame(&CompanionFrame::Command(cmd), &mut wire)
                        .expect("encode single late refresh");
                    self.injected = true;
                    self.inner.exchange(companion_now_us, encoded, rx_out);
                    return;
                }
                self.inner.exchange(companion_now_us, tx_bytes, rx_out);
            }
        }
        let mut lagging_endpoint = SingleLateRefreshTransport {
            inner: SimulatedLink::new(420_000, 180),
            mcu_offset_us: 420_000,
            call_tick: 0,
            inject_tick: 1_030, // 30 ms into blackout (blackout_start_tick == 1_000)
            tx_decoder: CompanionFrameDecoder::new(),
            last_cmd: None,
            injected: false,
        };
        let lagging_sum = run_soak(&cfg, &mut lagging_endpoint);
        assert!(lagging_endpoint.injected);
        assert!(lagging_sum.pre_blackout_authority_confirmed);
        assert_eq!(lagging_sum.envelope_violations, 0);
        assert!(lagging_sum.recovered_after_blackout);
        let overdue_age = lagging_sum
            .observed_blackout_to_failsafe_us
            .expect("bracketed overdue failsafe must still be observed");
        assert!(
            overdue_age > 200_000 + MCU_TELEMETRY_TICKS * u64::from(lagging_sum.max_loop_dt_us),
            "expected bracketed failsafe age > 200_000 + 4 * max_loop_dt_us, got {overdue_age}"
        );
        assert!(
            !lagging_sum.passed(),
            "overdue failsafe must fail soak verification"
        );
    }

    struct MidBlackoutAuthorityTamperTransport<T> {
        inner: T,
        injected_authority: ControlAuthority,
        saw_first_failsafe_telem: bool,
        tampered: bool,
    }

    impl<T: SoakTransport> SoakTransport for MidBlackoutAuthorityTamperTransport<T> {
        fn exchange(
            &mut self,
            companion_now_us: u64,
            tx_bytes: &[u8],
            rx_out: &mut Vec<SoakRxChunk>,
        ) {
            let mut raw = Vec::new();
            self.inner.exchange(companion_now_us, tx_bytes, &mut raw);
            let mut buf = [0u8; MAX_WIRE_FRAME_LEN];

            for mut chunk in raw {
                let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                let mut rewritten = Vec::new();
                let mut changed = false;
                for &b in &chunk.bytes {
                    if let Some(Ok(mut frame)) = dec.push_byte(b) {
                        if let McuFrame::Telemetry(ref mut t) = frame
                            && t.active_authority == ControlAuthority::McuFailsafe
                            && t.failsafe_count >= 1
                        {
                            if !self.saw_first_failsafe_telem {
                                self.saw_first_failsafe_telem = true;
                            } else if !self.tampered {
                                t.active_authority = self.injected_authority;
                                self.tampered = true;
                                changed = true;
                            }
                        }
                        if let Ok(enc) = encode_mcu_frame(&frame, &mut buf) {
                            rewritten.extend_from_slice(enc);
                        }
                    }
                }
                if changed {
                    chunk.bytes = rewritten;
                }
                rx_out.push(chunk);
            }
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_runner_rejects_intervening_override_or_authority_escape_during_blackout() {
        let cfg = SoakConfig {
            ticks: 3_000,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 350,
        };

        for bogus_auth in [
            ControlAuthority::DirectCrsfOverride,
            ControlAuthority::CompanionAutonomous,
        ] {
            let mut tampered_tx = MidBlackoutAuthorityTamperTransport {
                inner: SimulatedLink::new(420_000, 180),
                injected_authority: bogus_auth,
                saw_first_failsafe_telem: false,
                tampered: false,
            };
            let sum = run_soak(&cfg, &mut tampered_tx);
            assert!(tampered_tx.tampered);
            assert_failsafe_seen_within_one_telemetry_period(&sum);
            assert!(sum.recovered_after_blackout);
            assert!(sum.envelope_violations >= 1);
            assert!(
                !sum.passed(),
                "mid-blackout authority escape to {bogus_auth:?} must fail soak: {sum:?}"
            );
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn parse_soak_cli_flags_and_reject_malformed_inputs() {
        let args = vec![
            "--ticks".to_string(),
            "4000".to_string(),
            "--seed".to_string(),
            "0xCAFE".to_string(),
            "--blackout-ms".to_string(),
            "260".to_string(),
        ];
        let parsed = parse_soak_args(&args).expect("valid args");
        assert_eq!(
            parsed,
            SoakConfig {
                ticks: 4_000,
                seed: 0xCAFE,
                blackout_ms: 260,
            }
        );

        assert!(parse_soak_args(&["--ticks".to_string(), "0".to_string()]).is_err());
        assert!(parse_soak_args(&["--ticks".to_string()]).is_err());
        assert!(parse_soak_args(&["--unknown".to_string(), "1".to_string()]).is_err());
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_runner_verifies_ned_gravity_and_rejects_unavailable_imu_telemetry() {
        struct UnavailableImuTamperTransport<T> {
            inner: T,
            checked_ned_gravity: bool,
            injected_unavailable: bool,
        }

        impl<T: SoakTransport> SoakTransport for UnavailableImuTamperTransport<T> {
            fn exchange(
                &mut self,
                companion_now_us: u64,
                tx_bytes: &[u8],
                rx_out: &mut Vec<SoakRxChunk>,
            ) {
                let mut raw = Vec::new();
                self.inner.exchange(companion_now_us, tx_bytes, &mut raw);
                let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
                for mut chunk in raw {
                    let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                    let mut rewritten = Vec::new();
                    let mut changed = false;
                    for &b in &chunk.bytes {
                        if let Some(Ok(mut frame)) = dec.push_byte(b) {
                            if let McuFrame::Telemetry(ref mut t) = frame {
                                if !self.checked_ned_gravity {
                                    assert_eq!(
                                        t.imu,
                                        bbwire::ImuTelemetry::Sample {
                                            sample_mcu_us: t.uptime_us,
                                            latest_read_ok: true,
                                            body_rates_rad_s: [0.0; 3],
                                            accel_body_m_s2: [0.0, 0.0, -9.806_65],
                                            temp_c: 25.0,
                                        }
                                    );
                                    self.checked_ned_gravity = true;
                                } else if !self.injected_unavailable {
                                    t.imu = bbwire::ImuTelemetry::Unavailable;
                                    self.injected_unavailable = true;
                                    changed = true;
                                }
                            }
                            if let Ok(enc) = encode_mcu_frame(&frame, &mut buf) {
                                rewritten.extend_from_slice(enc);
                            }
                        }
                    }
                    if changed {
                        chunk.bytes = rewritten;
                    }
                    rx_out.push(chunk);
                }
            }
        }

        let cfg = SoakConfig {
            ticks: 1_500,
            seed: 0x55AA_1122,
            blackout_ms: 250,
        };
        let mut tx = UnavailableImuTamperTransport {
            inner: SimulatedLink::new(420_000, 80),
            checked_ned_gravity: false,
            injected_unavailable: false,
        };
        let sum = run_soak(&cfg, &mut tx);
        assert!(tx.checked_ned_gravity);
        assert!(tx.injected_unavailable);
        assert!(sum.envelope_violations >= 1);
        assert!(!sum.passed());
    }

    /// Forges one valid telemetry frame reporting direct RC override (a violation) from the first
    /// telemetry the MCU sends after `after_us`, delivered ahead of the real frame either in the
    /// same chunk or as its own chunk at the same RX instant.
    struct ForgedOverrideTelemetryTransport<T> {
        inner: T,
        after_us: u64,
        split: bool,
        forged: bool,
    }

    impl<T: SoakTransport> SoakTransport for ForgedOverrideTelemetryTransport<T> {
        fn exchange(
            &mut self,
            companion_now_us: u64,
            tx_bytes: &[u8],
            rx_out: &mut Vec<SoakRxChunk>,
        ) {
            let mut raw = Vec::new();
            self.inner.exchange(companion_now_us, tx_bytes, &mut raw);
            for chunk in raw {
                if !self.forged && chunk.rx_companion_us > self.after_us {
                    let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                    let telem = chunk.bytes.iter().find_map(|&b| match dec.push_byte(b) {
                        Some(Ok(McuFrame::Telemetry(t))) => Some(t),
                        _ => None,
                    });
                    if let Some(mut t) = telem {
                        t.active_authority = ControlAuthority::DirectCrsfOverride;
                        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
                        let forged = encode_mcu_frame(&McuFrame::Telemetry(t), &mut buf)
                            .unwrap()
                            .to_vec();
                        self.forged = true;
                        if self.split {
                            rx_out.push(SoakRxChunk {
                                rx_companion_us: chunk.rx_companion_us,
                                bytes: forged,
                            });
                            rx_out.push(chunk);
                        } else {
                            let mut bytes = forged;
                            bytes.extend_from_slice(&chunk.bytes);
                            rx_out.push(SoakRxChunk {
                                rx_companion_us: chunk.rx_companion_us,
                                bytes,
                            });
                        }
                        continue;
                    }
                }
                rx_out.push(chunk);
            }
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_checks_every_telemetry_frame_whether_chunks_are_coalesced_or_split() {
        let cfg = SoakConfig::default();
        let clean = run_soak(&cfg, &mut SimulatedLink::new(420_000, 180));
        assert!(clean.passed(), "{clean:?}");

        let mut runs = [false, true].map(|split| {
            let mut tx = ForgedOverrideTelemetryTransport {
                inner: SimulatedLink::new(420_000, 180),
                after_us: 10_600_000,
                split,
                forged: false,
            };
            let sum = run_soak(&cfg, &mut tx);
            assert!(tx.forged);
            sum
        });
        let [coalesced, split] = &mut runs;
        assert_eq!(coalesced.telemetry_frames, clean.telemetry_frames + 1);
        assert_eq!(coalesced.telemetry_frames, split.telemetry_frames);
        for sum in [&*coalesced, &*split] {
            assert_eq!(sum.envelope_violations, 1, "{sum:?}");
            assert!(
                !sum.passed(),
                "forged override telemetry must fail the soak: {sum:?}"
            );
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_recovers_after_a_blackout_longer_than_the_clock_sync_lifetime() {
        // 1.2 s of silence outlives the 1 s sync age, so the blackout ends with the clock
        // unlocked; recovery is judged once the lock and the companion's commands return.
        let cfg = SoakConfig {
            ticks: 6_000,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 1_200,
        };
        let sum = run_soak(&cfg, &mut SimulatedLink::new(420_000, 180));
        assert!(sum.clock_locked);
        assert_failsafe_seen_within_one_telemetry_period(&sum);
        assert!(sum.recovered_after_blackout, "{sum:?}");
        assert!(sum.passed(), "{sum:?}");
    }

    /// Rewrites every telemetry frame delivered on or after exchange `from_tick` to claim
    /// companion authority, as a faulty MCU would.
    struct LateAuthorityClaimTransport<T> {
        inner: T,
        call_tick: u64,
        from_tick: u64,
        rewritten: u32,
    }

    impl<T: SoakTransport> SoakTransport for LateAuthorityClaimTransport<T> {
        fn exchange(
            &mut self,
            companion_now_us: u64,
            tx_bytes: &[u8],
            rx_out: &mut Vec<SoakRxChunk>,
        ) {
            let mut raw = Vec::new();
            self.inner.exchange(companion_now_us, tx_bytes, &mut raw);
            let rewrite = self.call_tick >= self.from_tick;
            self.call_tick += 1;
            for mut chunk in raw {
                if rewrite {
                    let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                    let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
                    let mut bytes = Vec::new();
                    for &b in &chunk.bytes {
                        if let Some(Ok(mut frame)) = dec.push_byte(b) {
                            if let McuFrame::Telemetry(ref mut t) = frame {
                                t.active_authority = ControlAuthority::CompanionAutonomous;
                                self.rewritten += 1;
                            }
                            bytes.extend_from_slice(encode_mcu_frame(&frame, &mut buf).unwrap());
                        }
                    }
                    chunk.bytes = bytes;
                }
                rx_out.push(chunk);
            }
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_never_reports_recovery_before_a_resumed_command_reaches_the_mcu() {
        // The blackout (ticks 2_003..6_000) ends 10 ticks before the run does, before the
        // companion has relocked and sent a command: there is no recovery to observe.
        let cfg = SoakConfig {
            ticks: 6_010,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 3_997,
        };
        let clean = run_soak(&cfg, &mut SimulatedLink::new(420_000, 180));
        assert!(!clean.recovered_after_blackout, "{clean:?}");
        assert!(!clean.passed());

        // A faulty MCU claiming companion authority in that gap is caught, not counted as
        // recovery.
        let mut tx = LateAuthorityClaimTransport {
            inner: SimulatedLink::new(420_000, 180),
            call_tick: 0,
            from_tick: 6_000,
            rewritten: 0,
        };
        let forged = run_soak(&cfg, &mut tx);
        assert!(tx.rewritten > 0);
        assert!(!forged.recovered_after_blackout, "{forged:?}");
        assert!(forged.envelope_violations >= 1, "{forged:?}");
        assert!(!forged.passed());
    }

    /// Finds the first companion command sent on or after exchange `from_tick` and rewrites the
    /// telemetry sampled while it is still in flight (MCU time in `[sent, sent + delay)`) to
    /// claim companion authority, as a faulty MCU would.
    struct InFlightAuthorityClaimTransport {
        inner: SimulatedLink,
        mcu_offset_us: u64,
        one_way_delay_us: u64,
        call_tick: u64,
        from_tick: u64,
        tx_decoder: CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
        sent_mcu_us: Option<u64>,
        rewritten: u32,
    }

    impl SoakTransport for InFlightAuthorityClaimTransport {
        fn exchange(
            &mut self,
            companion_now_us: u64,
            tx_bytes: &[u8],
            rx_out: &mut Vec<SoakRxChunk>,
        ) {
            for &b in tx_bytes {
                if let Some(Ok(CompanionFrame::Command(_))) = self.tx_decoder.push_byte(b)
                    && self.call_tick >= self.from_tick
                    && self.sent_mcu_us.is_none()
                {
                    self.sent_mcu_us = Some(companion_now_us + self.mcu_offset_us);
                }
            }
            self.call_tick += 1;
            let mut raw = Vec::new();
            self.inner.exchange(companion_now_us, tx_bytes, &mut raw);
            let Some(sent_mcu_us) = self.sent_mcu_us else {
                rx_out.extend(raw);
                return;
            };
            let in_flight = sent_mcu_us..sent_mcu_us + self.one_way_delay_us;
            for mut chunk in raw {
                let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
                let mut bytes = Vec::new();
                for &b in &chunk.bytes {
                    if let Some(Ok(mut frame)) = dec.push_byte(b) {
                        if let McuFrame::Telemetry(ref mut t) = frame
                            && in_flight.contains(&t.uptime_us)
                        {
                            t.active_authority = ControlAuthority::CompanionTeleop;
                            self.rewritten += 1;
                        }
                        bytes.extend_from_slice(encode_mcu_frame(&frame, &mut buf).unwrap());
                    }
                }
                chunk.bytes = bytes;
                rx_out.push(chunk);
            }
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_rejects_recovery_claimed_while_the_first_resumed_command_is_in_flight() {
        // Blackout ticks 2_000..2_351 over a 2 ms one-way link: the first resumed command leaves
        // on tick 2_351 and reaches the MCU 2 ms later, so telemetry sampled in between must
        // still report failsafe.
        let cfg = SoakConfig {
            ticks: 6_000,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 351,
        };
        let clean = run_soak(&cfg, &mut SimulatedLink::new(420_000, 2_000));
        assert!(clean.recovered_after_blackout, "{clean:?}");
        assert!(clean.passed(), "{clean:?}");

        let mut tx = InFlightAuthorityClaimTransport {
            inner: SimulatedLink::new(420_000, 2_000),
            mcu_offset_us: 420_000,
            one_way_delay_us: 2_000,
            call_tick: 0,
            from_tick: 2_351,
            tx_decoder: CompanionFrameDecoder::new(),
            sent_mcu_us: None,
            rewritten: 0,
        };
        let forged = run_soak(&cfg, &mut tx);
        assert!(tx.sent_mcu_us.is_some());
        assert!(
            tx.rewritten > 0,
            "no telemetry sampled while the command was in flight"
        );
        assert!(forged.envelope_violations >= 1, "{forged:?}");
        assert!(!forged.passed(), "{forged:?}");
    }

    /// Selectively drops only outgoing `CompanionCommand` frames during `drop_cmd_ticks` and
    /// returning `McuTelemetry` frames during `drop_telem_ticks` while forwarding `Ping`/`Pong`
    /// and all other wire traffic intact against the real `SimulatedLink` / `VirtualReflexNode`.
    struct SelectiveFrameDropTransport {
        inner: SimulatedLink,
        call_tick: u64,
        drop_cmd_ticks: std::ops::Range<u64>,
        drop_telem_ticks: std::ops::Range<u64>,
        inspect_tick: Option<u64>,
        node_authority_at_inspect_tick: Option<ControlAuthority>,
        dropped_commands: u32,
        dropped_telemetry: u32,
    }

    impl SelectiveFrameDropTransport {
        fn new(
            inner: SimulatedLink,
            drop_cmd_ticks: std::ops::Range<u64>,
            drop_telem_ticks: std::ops::Range<u64>,
            inspect_tick: Option<u64>,
        ) -> Self {
            Self {
                inner,
                call_tick: 0,
                drop_cmd_ticks,
                drop_telem_ticks,
                inspect_tick,
                node_authority_at_inspect_tick: None,
                dropped_commands: 0,
                dropped_telemetry: 0,
            }
        }
    }

    impl SoakTransport for SelectiveFrameDropTransport {
        fn exchange(
            &mut self,
            companion_now_us: u64,
            tx_bytes: &[u8],
            rx_out: &mut Vec<SoakRxChunk>,
        ) {
            let tick = self.call_tick;
            self.call_tick += 1;

            let filtered_tx: Vec<u8> = if self.drop_cmd_ticks.contains(&tick) {
                let mut out = Vec::with_capacity(tx_bytes.len());
                for frame_bytes in tx_bytes.split_inclusive(|&b| b == 0x00) {
                    let mut dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                    let is_cmd = frame_bytes
                        .iter()
                        .any(|&b| matches!(dec.push_byte(b), Some(Ok(CompanionFrame::Command(_)))));
                    if is_cmd {
                        self.dropped_commands += 1;
                    } else {
                        out.extend_from_slice(frame_bytes);
                    }
                }
                out
            } else {
                tx_bytes.to_vec()
            };

            let mut raw = Vec::new();
            self.inner
                .exchange(companion_now_us, &filtered_tx, &mut raw);

            if self.inspect_tick == Some(tick) {
                self.node_authority_at_inspect_tick =
                    Some(self.inner.node().mux().active_authority());
            }

            for mut chunk in raw {
                if self.drop_telem_ticks.contains(&tick) {
                    let mut out = Vec::with_capacity(chunk.bytes.len());
                    for frame_bytes in chunk.bytes.split_inclusive(|&b| b == 0x00) {
                        let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                        let is_telem = frame_bytes
                            .iter()
                            .any(|&b| matches!(dec.push_byte(b), Some(Ok(McuFrame::Telemetry(_)))));
                        if is_telem {
                            self.dropped_telemetry += 1;
                        } else {
                            out.extend_from_slice(frame_bytes);
                        }
                    }
                    if out.is_empty() {
                        continue;
                    }
                    chunk.bytes = out;
                }
                rx_out.push(chunk);
            }
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_rejects_failsafe_timing_claims_across_missing_telemetry() {
        let cfg = SoakConfig {
            ticks: 3_000,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 350,
        };

        // 1. Exact #110 probe: omit outgoing Command on [700, 1000) and returning Telemetry on
        // [700, 1198) while preserving Ping/Pong. At tick 1000 (blackout start) VirtualReflexNode
        // is already in McuFailsafe, so stale pre-blackout state must not certify a pass.
        let mut probe_tx = SelectiveFrameDropTransport::new(
            SimulatedLink::new(420_000, 180),
            700..1_000,
            700..1_198,
            Some(1_000),
        );
        let probe_sum = run_soak(&cfg, &mut probe_tx);
        assert!(probe_tx.dropped_commands > 0);
        assert!(probe_tx.dropped_telemetry > 0);
        assert_eq!(
            probe_tx.node_authority_at_inspect_tick,
            Some(ControlAuthority::McuFailsafe),
            "node must already be in McuFailsafe at blackout start under #110 probe"
        );
        assert!(probe_sum.clock_locked);
        assert_eq!(probe_sum.clock_sync_rejected_samples, 0);
        assert!(!probe_sum.pre_blackout_authority_confirmed);
        assert_eq!(probe_sum.observed_blackout_to_failsafe_us, None);
        assert!(!probe_sum.recovered_after_blackout);
        assert!(
            !probe_sum.passed(),
            "#110 pre-blackout + transition telemetry gap must fail soak: {probe_sum:?}"
        );

        // 2. Mid-blackout telemetry gap hiding a premature failsafe: pre-blackout telemetry stays
        // intact up to tick 999 (node is genuinely in CompanionAutonomous at tick 1000), commands
        // drop on [850, 1000) so failsafe fires early inside blackout, and telemetry drops on
        // [1000, 1198) so the first visible McuFailsafe arrives near 200.2 ms.
        let mut hidden_early_tx = SelectiveFrameDropTransport::new(
            SimulatedLink::new(420_000, 180),
            850..1_000,
            1_000..1_198,
            Some(1_000),
        );
        let hidden_early_sum = run_soak(&cfg, &mut hidden_early_tx);
        assert_eq!(
            hidden_early_tx.node_authority_at_inspect_tick,
            Some(ControlAuthority::CompanionAutonomous)
        );
        assert!(hidden_early_sum.pre_blackout_authority_confirmed);
        assert_eq!(hidden_early_sum.pre_blackout_failsafe_count, 0);
        assert_eq!(hidden_early_sum.failsafe_count, 1);
        assert_eq!(hidden_early_sum.observed_blackout_to_failsafe_us, None);
        assert!(
            !hidden_early_sum.passed(),
            "unbracketed mid-blackout telemetry gap must fail soak: {hidden_early_sum:?}"
        );

        // 3. Narrow single-frame transition gap: zero commands dropped (node enters failsafe on
        // time), only the single immediately preceding telemetry frame at tick 1195 is dropped so
        // the predecessor is 8_000 us earlier (> 4 * 1_310 = 5_240 us).
        let mut single_miss_tx = SelectiveFrameDropTransport::new(
            SimulatedLink::new(420_000, 180),
            0..0,
            1_194..1_198,
            Some(1_000),
        );
        let single_miss_sum = run_soak(&cfg, &mut single_miss_tx);
        assert_eq!(
            single_miss_tx.dropped_telemetry, 1,
            "expected exactly one dropped transition-bracketing telemetry frame"
        );
        assert!(single_miss_sum.pre_blackout_authority_confirmed);
        assert_eq!(single_miss_sum.observed_blackout_to_failsafe_us, None);
        assert!(
            single_miss_sum.recovered_after_blackout,
            "unbracketed fresh blackout failsafe must still latch transition for post-blackout recovery: {single_miss_sum:?}"
        );
        assert!(
            !single_miss_sum.passed(),
            "single missed telemetry frame across transition must fail soak: {single_miss_sum:?}"
        );

        // 4. Isolated pre-blackout telemetry gap: commands are uninterrupted and blackout
        // telemetry from tick 1003 onward is intact, but returning telemetry drops on [990, 1001)
        // (including tick 999's sample arriving 180 us later on tick 1000), so the latest
        // pre-blackout observation predates tick 1000 by ~13_000 us (> 4 * 1_310 = 5_240 us).
        let mut stale_pre_tx = SelectiveFrameDropTransport::new(
            SimulatedLink::new(420_000, 180),
            0..0,
            990..1_001,
            Some(1_000),
        );
        let stale_pre_sum = run_soak(&cfg, &mut stale_pre_tx);
        assert_eq!(stale_pre_tx.dropped_telemetry, 3);
        assert!(!stale_pre_sum.pre_blackout_authority_confirmed);
        assert_eq!(stale_pre_sum.observed_blackout_to_failsafe_us, None);
        assert!(!stale_pre_sum.recovered_after_blackout);
        assert!(
            !stale_pre_sum.passed(),
            "stale pre-blackout observation must fail soak even with intact blackout telemetry: {stale_pre_sum:?}"
        );

        // 5. Unrelated mid-blackout telemetry drop ([1050, 1070)) that affects neither the
        // pre-blackout baseline nor the transition bracket still passes cleanly.
        let mut harmless_gap_tx = SelectiveFrameDropTransport::new(
            SimulatedLink::new(420_000, 180),
            0..0,
            1_050..1_070,
            Some(1_000),
        );
        let harmless_gap_sum = run_soak(&cfg, &mut harmless_gap_tx);
        assert!(harmless_gap_tx.dropped_telemetry > 0);
        assert!(harmless_gap_sum.pre_blackout_authority_confirmed);
        assert_failsafe_seen_within_one_telemetry_period(&harmless_gap_sum);
        assert!(
            harmless_gap_sum.passed(),
            "unrelated mid-blackout gap affecting neither observation check must pass: {harmless_gap_sum:?}"
        );

        // 6. Unbracketed blackout failsafe still latches failsafe_transition_mcu_us so a
        // subsequent premature authority escape during blackout counts as an envelope violation.
        let mut unbracketed_escape_tx = MidBlackoutAuthorityTamperTransport {
            inner: SelectiveFrameDropTransport::new(
                SimulatedLink::new(420_000, 180),
                0..0,
                1_000..1_198,
                Some(1_000),
            ),
            injected_authority: ControlAuthority::CompanionAutonomous,
            saw_first_failsafe_telem: false,
            tampered: false,
        };
        let unbracketed_escape_sum = run_soak(&cfg, &mut unbracketed_escape_tx);
        assert!(unbracketed_escape_tx.tampered);
        assert!(unbracketed_escape_sum.pre_blackout_authority_confirmed);
        assert_eq!(
            unbracketed_escape_sum.observed_blackout_to_failsafe_us,
            None
        );
        assert!(
            unbracketed_escape_sum.envelope_violations >= 1,
            "premature escape after unbracketed failsafe must still flag envelope violation: {unbracketed_escape_sum:?}"
        );
        assert!(!unbracketed_escape_sum.passed());

        // 7. First blackout McuFailsafe with stale/zero failsafe_count cannot be replaced, and a
        // non-companion immediate predecessor (`DirectCrsfOverride`) cannot bracket a transition:
        // test (a) adjacent `McuFailsafe/0` at tick 1196 -> `McuFailsafe/1` at 1200,
        // (b) non-adjacent `McuFailsafe/0` at tick 1192 -> `CompanionAutonomous/0` at 1196 ->
        // `McuFailsafe/1` at 1200 (must also flag the intervening escape at 1196), and
        // (c) adjacent `DirectCrsfOverride/0` at tick 1196 -> `McuFailsafe/1` at 1200 (must leave
        // `observed_blackout_to_failsafe_us == None` in addition to flagging override violation).
        struct NonCompanionPredecessorTransport {
            inner: SimulatedLink,
            call_tick: u64,
            target_tick: u64,
            injected_authority: ControlAuthority,
            rewritten: u32,
        }
        impl SoakTransport for NonCompanionPredecessorTransport {
            fn exchange(
                &mut self,
                companion_now_us: u64,
                tx_bytes: &[u8],
                rx_out: &mut Vec<SoakRxChunk>,
            ) {
                let tick = self.call_tick;
                self.call_tick += 1;
                let mut raw = Vec::new();
                self.inner.exchange(companion_now_us, tx_bytes, &mut raw);
                let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
                for mut chunk in raw {
                    if tick == self.target_tick {
                        let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                        let mut bytes = Vec::new();
                        for &b in &chunk.bytes {
                            if let Some(Ok(mut frame)) = dec.push_byte(b) {
                                if let McuFrame::Telemetry(ref mut t) = frame {
                                    t.active_authority = self.injected_authority;
                                    t.failsafe_count = 0;
                                    self.rewritten += 1;
                                }
                                bytes.extend_from_slice(
                                    encode_mcu_frame(&frame, &mut buf).expect("encode"),
                                );
                            }
                        }
                        chunk.bytes = bytes;
                    }
                    rx_out.push(chunk);
                }
            }
        }
        for (target_tick, injected_authority, expect_violation) in [
            (1_196, ControlAuthority::McuFailsafe, false),
            (1_192, ControlAuthority::McuFailsafe, true),
            (1_196, ControlAuthority::DirectCrsfOverride, true),
        ] {
            let mut non_comp_prev_tx = NonCompanionPredecessorTransport {
                inner: SimulatedLink::new(420_000, 180),
                call_tick: 0,
                target_tick,
                injected_authority,
                rewritten: 0,
            };
            let non_comp_prev_sum = run_soak(&cfg, &mut non_comp_prev_tx);
            assert_eq!(non_comp_prev_tx.rewritten, 1);
            assert!(non_comp_prev_sum.pre_blackout_authority_confirmed);
            if expect_violation {
                assert!(
                    non_comp_prev_sum.envelope_violations >= 1,
                    "expected violation for {injected_authority:?} at tick {target_tick}: {non_comp_prev_sum:?}"
                );
            } else {
                assert_eq!(non_comp_prev_sum.envelope_violations, 0);
            }
            assert_eq!(non_comp_prev_sum.observed_blackout_to_failsafe_us, None);
            assert!(
                !non_comp_prev_sum.passed(),
                "non-companion/zero-count {injected_authority:?} at tick {target_tick} must fail soak: {non_comp_prev_sum:?}"
            );
        }

        // 8. Delayed telemetry chunk causing MCU timestamp regression right before transition:
        // hold back only the genuine telemetry chunk returned on exchange `delay_tick` by
        // `extra_delay_us` and release it when due. Test both:
        // (a) blackout chunk at exchange 1192 delayed by 5_000 us -> released on exchange 1197
        //     (`11_616_520 -> 11_612_520 -> 11_620_520`, 8_000 us immediate gap > 5_240 us);
        // (b) pre-blackout chunk at exchange 996 delayed by 201_000 us -> released on exchange
        //     1197 (`11_616_520 -> T_995 -> 11_620_520`, pre-blackout update path regression);
        // (c) recovery-boundary delayed blackout McuFailsafe with `blackout_ms: 201`:
        //     exchange 1200 delayed by 5_000 us or 9_000 us (separate chunks) and 4_000 us
        //     (coalesced recovery-first on exchange 1204) delivers `11_624_520` (post-resume
        //     `CompanionAutonomous/1`) BEFORE `11_620_520` (`McuFailsafe/1`) -> `None`, `!passed()`;
        // (d) ordered-delay control with `blackout_ms: 201` and `(1_200, 3_000)` delivers
        //     `11_620_520` on exchange 1203 BEFORE `11_624_520` on 1204 -> passes cleanly.
        struct DelayedTelemetryChunkTransport {
            inner: SimulatedLink,
            call_tick: u64,
            delay_tick: u64,
            extra_delay_us: u64,
            coalesce_recovery_first: bool,
            delayed_chunks: Vec<SoakRxChunk>,
            delayed_count: u32,
            released_count: u32,
        }
        impl SoakTransport for DelayedTelemetryChunkTransport {
            fn exchange(
                &mut self,
                companion_now_us: u64,
                tx_bytes: &[u8],
                rx_out: &mut Vec<SoakRxChunk>,
            ) {
                let tick = self.call_tick;
                self.call_tick += 1;
                let mut raw = Vec::new();
                self.inner.exchange(companion_now_us, tx_bytes, &mut raw);

                for mut chunk in raw {
                    if tick == self.delay_tick {
                        let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                        let contains_telem = chunk
                            .bytes
                            .iter()
                            .any(|&b| matches!(dec.push_byte(b), Some(Ok(McuFrame::Telemetry(_)))));
                        if contains_telem {
                            chunk.rx_companion_us =
                                chunk.rx_companion_us.saturating_add(self.extra_delay_us);
                            self.delayed_chunks.push(chunk);
                            self.delayed_count += 1;
                            continue;
                        }
                    }
                    rx_out.push(chunk);
                }

                let mut idx = 0usize;
                while idx < self.delayed_chunks.len() {
                    if self.delayed_chunks[idx].rx_companion_us <= companion_now_us {
                        let delayed = self.delayed_chunks.remove(idx);
                        if self.coalesce_recovery_first
                            && let Some(last) = rx_out.last_mut()
                        {
                            last.bytes.extend_from_slice(&delayed.bytes);
                        } else {
                            rx_out.push(delayed);
                        }
                        self.released_count += 1;
                    } else {
                        idx += 1;
                    }
                }
                if !self.coalesce_recovery_first {
                    rx_out.sort_by_key(|c| c.rx_companion_us);
                }
            }
        }
        for (blackout_ms, delay_tick, extra_delay_us, coalesce_recovery_first, expect_pass) in [
            (cfg.blackout_ms, 1_192, 5_000, false, false),
            (cfg.blackout_ms, 996, 201_000, false, false),
            (201, 1_200, 5_000, false, false),
            (201, 1_200, 9_000, false, false),
            (201, 1_200, 4_000, true, false),
            (201, 1_200, 3_000, false, true),
        ] {
            let run_cfg = SoakConfig { blackout_ms, ..cfg };
            let mut delayed_tx = DelayedTelemetryChunkTransport {
                inner: SimulatedLink::new(420_000, 180),
                call_tick: 0,
                delay_tick,
                extra_delay_us,
                coalesce_recovery_first,
                delayed_chunks: Vec::new(),
                delayed_count: 0,
                released_count: 0,
            };
            let delayed_sum = run_soak(&run_cfg, &mut delayed_tx);
            assert_eq!(delayed_tx.delayed_count, 1);
            assert_eq!(delayed_tx.released_count, 1);
            assert!(delayed_sum.pre_blackout_authority_confirmed);
            if expect_pass {
                assert_failsafe_seen_within_one_telemetry_period(&delayed_sum);
                assert!(delayed_sum.recovered_after_blackout);
                assert!(
                    delayed_sum.passed(),
                    "ordered delayed chunk (blackout_ms={blackout_ms}, tick={delay_tick}, +{extra_delay_us} us) must pass: {delayed_sum:?}"
                );
            } else {
                assert_eq!(delayed_sum.observed_blackout_to_failsafe_us, None);
                assert!(
                    !delayed_sum.passed(),
                    "out-of-order delayed chunk (blackout_ms={blackout_ms}, tick={delay_tick}, +{extra_delay_us} us, coalesce={coalesce_recovery_first}) must fail soak: {delayed_sum:?}"
                );
            }
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_runner_arms_after_late_clock_lock_and_rejects_never_armed_run() {
        let cfg = SoakConfig {
            ticks: 3_000,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 350,
        };
        let blackout_start_tick = (cfg.ticks / 3).max(250);

        struct ArmedTrackingTransport {
            inner: PreBlackoutTxDropTransport<SimulatedLink>,
            call_tick: u64,
            blackout_start_tick: u64,
            tx_decoder: CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
            pre_blackout_armed_ticks: u64,
            post_arm_velocity_cmds_before_blackout: u32,
            total_armed_ticks: u64,
        }

        impl SoakTransport for ArmedTrackingTransport {
            fn exchange(
                &mut self,
                companion_now_us: u64,
                tx_bytes: &[u8],
                rx_out: &mut Vec<SoakRxChunk>,
            ) {
                let tick = self.call_tick;
                self.call_tick += 1;
                if tick >= self.inner.drop_range.end && tick < self.blackout_start_tick {
                    for &b in tx_bytes {
                        if let Some(Ok(CompanionFrame::Command(cmd))) = self.tx_decoder.push_byte(b)
                            && self.pre_blackout_armed_ticks > 0
                            && matches!(
                                cmd.mode,
                                CompanionMode::AutonomousVelocity { .. }
                                    | CompanionMode::TeleopVelocity { .. }
                            )
                        {
                            self.post_arm_velocity_cmds_before_blackout += 1;
                        }
                    }
                }
                self.inner.exchange(companion_now_us, tx_bytes, rx_out);
                if self.inner.inner.node().mux().is_armed() {
                    self.total_armed_ticks += 1;
                    if tick < self.blackout_start_tick {
                        self.pre_blackout_armed_ticks += 1;
                    }
                }
            }
        }

        // 1. Late lock / pre-blackout TX drop across 1..160: runner holds HoldPosition until armed
        //    telemetry arrives, arms cleanly, drives subsequent velocity before blackout, and passes.
        let mut late_lock = ArmedTrackingTransport {
            inner: PreBlackoutTxDropTransport {
                inner: SimulatedLink::new(420_000, 180),
                call_tick: 0,
                drop_range: 1..160,
            },
            call_tick: 0,
            blackout_start_tick,
            tx_decoder: CompanionFrameDecoder::new(),
            pre_blackout_armed_ticks: 0,
            post_arm_velocity_cmds_before_blackout: 0,
            total_armed_ticks: 0,
        };
        let late_sum = run_soak(&cfg, &mut late_lock);
        assert!(
            late_sum.passed(),
            "late-lock 1..160 TX drop soak must arm and pass: {late_sum:?}"
        );
        assert!(late_sum.pre_blackout_authority_confirmed);
        assert!(
            late_lock.pre_blackout_armed_ticks > 700,
            "vehicle must arm well before blackout after 1..160 drop (got {} armed ticks)",
            late_lock.pre_blackout_armed_ticks
        );
        assert!(
            late_lock.total_armed_ticks > 2_500,
            "vehicle must stay armed across blackout and recovery (got {} armed ticks)",
            late_lock.total_armed_ticks
        );
        assert!(
            late_lock.post_arm_velocity_cmds_before_blackout >= 30,
            "runner must transition to velocity commands after arming before blackout (got {})",
            late_lock.post_arm_velocity_cmds_before_blackout
        );
        assert!(late_lock.inner.inner.node().mux().is_armed());
        let pos = late_lock
            .inner
            .inner
            .node()
            .physics()
            .expect("rover physics")
            .state()
            .pos_ned_m;
        let travel_m = f64::from(pos[0]).hypot(f64::from(pos[1]));
        assert!(
            travel_m > 1.0,
            "armed rover must move under post-arm velocity commands (got {travel_m} m)"
        );

        // 2. Negative control: a run whose telemetry never reports armed cannot pass armed coverage
        //    and never leaves neutral HoldPosition.
        struct NeverArmedTelemetryTransport {
            inner: SimulatedLink,
            tx_decoder: CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
            non_neutral_cmds_sent: u32,
        }

        impl SoakTransport for NeverArmedTelemetryTransport {
            fn exchange(
                &mut self,
                companion_now_us: u64,
                tx_bytes: &[u8],
                rx_out: &mut Vec<SoakRxChunk>,
            ) {
                for &b in tx_bytes {
                    if let Some(Ok(CompanionFrame::Command(cmd))) = self.tx_decoder.push_byte(b)
                        && !matches!(cmd.mode, CompanionMode::HoldPosition)
                    {
                        self.non_neutral_cmds_sent += 1;
                    }
                }
                let mut raw = Vec::new();
                self.inner.exchange(companion_now_us, tx_bytes, &mut raw);
                let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
                for mut chunk in raw {
                    let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                    let mut rewritten = Vec::new();
                    for &b in &chunk.bytes {
                        if let Some(Ok(mut frame)) = dec.push_byte(b) {
                            if let McuFrame::Telemetry(ref mut t) = frame {
                                t.armed = false;
                            }
                            let enc = encode_mcu_frame(&frame, &mut buf).expect("re-encode frame");
                            rewritten.extend_from_slice(enc);
                        }
                    }
                    if !rewritten.is_empty() {
                        chunk.bytes = rewritten;
                    }
                    rx_out.push(chunk);
                }
            }
        }

        let mut never_armed = NeverArmedTelemetryTransport {
            inner: SimulatedLink::new(420_000, 180),
            tx_decoder: CompanionFrameDecoder::new(),
            non_neutral_cmds_sent: 0,
        };
        let never_armed_sum = run_soak(&cfg, &mut never_armed);
        assert!(
            !never_armed_sum.pre_blackout_authority_confirmed,
            "never-armed soak must not confirm pre-blackout armed authority: {never_armed_sum:?}"
        );
        assert!(
            !never_armed_sum.passed(),
            "never-armed soak must fail passed(): {never_armed_sum:?}"
        );
        assert_eq!(
            never_armed.non_neutral_cmds_sent, 0,
            "runner must keep holding HoldPosition when armed telemetry never arrives"
        );
    }
}
