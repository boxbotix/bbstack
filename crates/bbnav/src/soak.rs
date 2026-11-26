// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::collections::VecDeque;

use bbcore::{COMPANION_TIMEOUT_US, CommandMux, CrsfInput, mode_is_finite};
use bbwire::{
    ClockSync, CompanionCommand, CompanionFrame, CompanionMode, ControlAuthority,
    DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US, DEFAULT_PENDING_PONGS, MAX_COBS_BODY_LEN,
    MAX_WIRE_FRAME_LEN, McuFrame, McuFrameDecoder, McuTelemetry, McuTrunkEndpoint, PingFrame,
    VehicleDomain, encode_companion_frame, encode_mcu_frame,
};

/// Timestamped byte chunk received by `bbnav` from the MCU link at monotonic companion
/// timestamp `rx_companion_us`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SoakRxChunk {
    pub rx_companion_us: u64,
    pub bytes: Vec<u8>,
}

/// Synchronous byte-stream fault-campaign seam for deterministic `CommandMux` soak runs
/// (live async `/dev/ttyAMA*` `RTS`/`CTS` serial I/O lives in `crate::trunk`).
// shortcut: synchronous virtual-clock fault harness only, wire 24-hour live `/dev/ttyAMA3` burn-in orchestration on top of `crate::trunk` when `M1.4b` lands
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
    /// Returns `true` iff clock sync locked without RTT rejections, companion authority held
    /// cleanly prior to blackout, blackout triggered a fresh `McuFailsafe` transition on the first
    /// discrete tick strictly past `200_000 us` (`(200_000, 200_000 + max_loop_dt_us]`), companion
    /// control recovered cleanly afterward, and zero wire/output safety violations occurred.
    pub const fn passed(&self) -> bool {
        let max_dt_us = self.max_loop_dt_us as u64;
        let blackout_ok = match self.observed_blackout_to_failsafe_us {
            Some(dt_us) => {
                dt_us > COMPANION_TIMEOUT_US && dt_us <= COMPANION_TIMEOUT_US + max_dt_us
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

/// Deterministic in-process 1 kHz MCU reflex endpoint implementing [`SoakTransport`] with
/// scheduled inbound and outbound link propagation delays.
#[derive(Debug)]
pub struct SimulatedMcuEndpoint {
    mcu_offset_us: i64,
    one_way_delay_us: u64,
    inbound_queue: VecDeque<(u64, Vec<u8>)>,
    outbound_queue: VecDeque<SoakRxChunk>,
    trunk: McuTrunkEndpoint<DEFAULT_PENDING_PONGS>,
    mux: CommandMux,
    last_step_mcu_us: Option<u64>,
    max_loop_dt_us: u16,
    prev_authority: ControlAuthority,
    envelope_violations: u64,
    failsafe_delay_fault_us: u64,
    last_rx_cmd: Option<(u64, CompanionCommand)>,
}

impl SimulatedMcuEndpoint {
    pub fn new(mcu_offset_us: i64, one_way_delay_us: u64) -> Self {
        let mut mux = CommandMux::new();
        // Complete clean RC pre-arm -> arm sequence at boot with override OFF so companion
        // velocity tracking and safe-envelope invariants are exercised armed.
        mux.update_crsf(CrsfInput {
            last_frame_us: 0,
            link_quality: 99,
            arm_switch_active: false,
            override_switch_active: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });
        Self {
            mcu_offset_us,
            one_way_delay_us,
            inbound_queue: VecDeque::new(),
            outbound_queue: VecDeque::new(),
            trunk: McuTrunkEndpoint::new(),
            mux,
            last_step_mcu_us: None,
            max_loop_dt_us: 0,
            prev_authority: ControlAuthority::McuFailsafe,
            envelope_violations: 0,
            failsafe_delay_fault_us: 0,
            last_rx_cmd: None,
        }
    }

    /// Test-only fault knob that artificially extends companion command/heartbeat freshness by
    /// `extra_us` to prove [`run_soak`] catches `> 200 ms` failsafe deadline regressions.
    pub fn with_artificial_heartbeat_hold_us(mut self, extra_us: u64) -> Self {
        self.failsafe_delay_fault_us = extra_us;
        self
    }

    pub const fn envelope_violations(&self) -> u64 {
        self.envelope_violations
    }

    fn companion_to_mcu(&self, companion_us: u64) -> u64 {
        ((companion_us as i128) + i128::from(self.mcu_offset_us)).max(0) as u64
    }

    fn mcu_to_companion(&self, mcu_us: u64) -> u64 {
        ((mcu_us as i128) - i128::from(self.mcu_offset_us)).max(0) as u64
    }

    fn queue_outbound_frame(&mut self, tx_mcu_us: u64, frame: McuFrame) {
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        if let Ok(encoded) = encode_mcu_frame(&frame, &mut buf) {
            let arrival_companion_us = self
                .mcu_to_companion(tx_mcu_us)
                .saturating_add(self.one_way_delay_us);
            self.outbound_queue.push_back(SoakRxChunk {
                rx_companion_us: arrival_companion_us,
                bytes: encoded.to_vec(),
            });
        }
    }
}

impl SoakTransport for SimulatedMcuEndpoint {
    fn exchange(&mut self, companion_now_us: u64, tx_bytes: &[u8], rx_out: &mut Vec<SoakRxChunk>) {
        let mcu_step_us = self.companion_to_mcu(companion_now_us);
        if !tx_bytes.is_empty() {
            let arrival_mcu_us = mcu_step_us.saturating_add(self.one_way_delay_us);
            self.inbound_queue
                .push_back((arrival_mcu_us, tx_bytes.to_vec()));
        }

        // Drain all companion->MCU wire chunks that have arrived at or before `mcu_step_us`
        while let Some((arrival_mcu_us, _)) = self.inbound_queue.front() {
            if *arrival_mcu_us > mcu_step_us {
                break;
            }
            let (rx_mcu_us, bytes) = self.inbound_queue.pop_front().expect("checked front");
            for &b in &bytes {
                let step = self
                    .trunk
                    .ingest_rx_bytes(rx_mcu_us, core::slice::from_ref(&b));
                if let Some((cmd_rx_us, cmd)) = step.latest_command {
                    if mode_is_finite(&cmd.mode) {
                        self.last_rx_cmd = Some((cmd_rx_us, cmd));
                    }
                    self.mux.update_companion_command(cmd_rx_us, cmd);
                }
                while self.trunk.has_pending_pong() {
                    let pong_tx_us = rx_mcu_us.saturating_add(30);
                    let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
                    if let Ok(Some(encoded)) = self.trunk.encode_next_pong(pong_tx_us, &mut buf) {
                        let arrival_companion_us = self
                            .mcu_to_companion(pong_tx_us)
                            .saturating_add(self.one_way_delay_us);
                        self.outbound_queue.push_back(SoakRxChunk {
                            rx_companion_us: arrival_companion_us,
                            bytes: encoded.to_vec(),
                        });
                    } else {
                        break;
                    }
                }
            }
        }

        // Keep local 2.4 GHz safety pilot RC link healthy; arm once the first active companion
        // command has arrived so the #32 active-command-source pre-arm gate is satisfied cleanly.
        let arm_active = self.last_rx_cmd.is_some();
        self.mux.update_crsf(CrsfInput {
            last_frame_us: mcu_step_us,
            link_quality: 99,
            arm_switch_active: arm_active,
            override_switch_active: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: 0.0,
        });

        if self.failsafe_delay_fault_us > 0
            && let Some((rx_us, mut cached_cmd)) = self.last_rx_cmd
            && mcu_step_us > rx_us
            && mcu_step_us.saturating_sub(rx_us) <= self.failsafe_delay_fault_us
        {
            cached_cmd.producer_mcu_us = mcu_step_us;
            cached_cmd.source_age_us = 0;
            self.mux.update_companion_command(mcu_step_us, cached_cmd);
        }

        let dt_u64 = self
            .last_step_mcu_us
            .and_then(|prev| mcu_step_us.checked_sub(prev))
            .unwrap_or(1_000);
        let dt_u16 = u16::try_from(dt_u64).unwrap_or(u16::MAX);
        self.last_step_mcu_us = Some(mcu_step_us);
        self.max_loop_dt_us = self.max_loop_dt_us.max(dt_u16);

        let out = self.mux.step(mcu_step_us);
        let safe = out.safe_envelope();
        if !safe.is_all_finite()
            || (!out.armed && !safe.is_zero_motion())
            || (out.authority() == ControlAuthority::McuFailsafe && !safe.is_zero_motion())
        {
            self.envelope_violations += 1;
        }

        let authority_changed = out.authority() != self.prev_authority;
        self.prev_authority = out.authority();

        // Emit McuTelemetry at 50 Hz (every 20 ms) and immediately on any authority transition
        if authority_changed || (mcu_step_us / 1_000).is_multiple_of(20) {
            let telem = McuTelemetry {
                uptime_us: mcu_step_us,
                domain: VehicleDomain::SurfaceBoat,
                active_authority: out.authority(),
                armed: safe.is_armed(),
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: bbwire::ImuTelemetry::Sample {
                    sample_mcu_us: mcu_step_us,
                    latest_read_ok: true,
                    body_rates_rad_s: [0.0; 3],
                    accel_body_m_s2: [0.0, 0.0, -9.806_65],
                    temp_c: 25.0,
                },
                imu_fault_count: 0,
                loop_dt_us: dt_u16,
                max_loop_dt_us: self.max_loop_dt_us,
                failsafe_count: self.mux.transitions().to_mcu_failsafe,
                crc_error_count: self.trunk.crc_error_count(),
                schema_mismatch_count: self.trunk.schema_mismatch_count(),
            };
            self.queue_outbound_frame(mcu_step_us, McuFrame::Telemetry(telem));
        }

        // Release all MCU->companion chunks that have arrived at or before `companion_now_us`
        let start_idx = rx_out.len();
        let mut idx = 0usize;
        while idx < self.outbound_queue.len() {
            if self.outbound_queue[idx].rx_companion_us <= companion_now_us {
                let ready = self.outbound_queue.remove(idx).expect("valid queue index");
                rx_out.push(ready);
            } else {
                idx += 1;
            }
        }
        rx_out[start_idx..].sort_by_key(|c| c.rx_companion_us);
    }
}

/// Runs a deterministic companion soak campaign of `config.ticks` (1 kHz step resolution) over
/// `transport`, injecting CRC corruption and a `config.blackout_ms` companion blackout, and
/// returning [`SoakSummary`].
pub fn run_soak(config: &SoakConfig, transport: &mut dyn SoakTransport) -> SoakSummary {
    let mut clock_sync = ClockSync::new(DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
    let mut rx_decoder = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();

    let mut prng_state = config.seed ^ 0x9E37_79B9_7F4A_7C15;
    let mut next_u64 = || {
        prng_state = prng_state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = prng_state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    };

    let blackout_start_tick = (config.ticks / 3).max(250);
    let blackout_end_tick = blackout_start_tick.saturating_add(config.blackout_ms);

    let mut companion_now_us: u64 = 10_000_000;
    let mut cmd_seq: u32 = 0;
    let mut ping_seq: u32 = 0;

    let mut tx_bytes = Vec::with_capacity(512);
    let mut rx_chunks = Vec::with_capacity(8);
    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

    let mut blackout_start_mcu_us: Option<u64> = None;
    let mut blackout_end_mcu_us: Option<u64> = None;
    let mut last_pre_blackout_authority: Option<ControlAuthority> = None;
    let mut pre_blackout_failsafe_count: u32 = 0;
    let mut last_pre_blackout_expiry_anchor_mcu_us: Option<u64> = None;

    let mut observed_blackout_to_failsafe_us: Option<u64> = None;
    let mut failsafe_transition_mcu_us: Option<u64> = None;
    let mut recovered_after_blackout = false;

    let mut telemetry_frames: u32 = 0;
    let mut failsafe_count: u32 = 0;
    let mut crc_error_count: u32 = 0;
    let mut max_loop_dt_us: u16 = 0;
    let mut decoder_errors_on_companion: u32 = 0;
    let mut envelope_violations: u64 = 0;

    let is_pre_blackout_confirmed =
        |start_mcu: Option<u64>, auth: Option<ControlAuthority>, fs_cnt: u32| {
            start_mcu.is_some()
                && matches!(
                    auth,
                    Some(ControlAuthority::CompanionAutonomous | ControlAuthority::CompanionTeleop)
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

        let in_blackout = (blackout_start_tick..blackout_end_tick).contains(&tick);
        if tick == blackout_start_tick {
            blackout_start_mcu_us = clock_sync.companion_to_mcu_us(companion_now_us);
        }
        if tick == blackout_end_tick {
            blackout_end_mcu_us = clock_sync.companion_to_mcu_us(companion_now_us);
        }

        if !in_blackout {
            // 40 Hz Ping frames for ClockSync
            if tick.is_multiple_of(25) {
                ping_seq = ping_seq.wrapping_add(1);
                let ping = CompanionFrame::Ping(PingFrame {
                    ping_seq,
                    t1_companion_tx_us: companion_now_us,
                });
                if let Ok(encoded) = encode_companion_frame(&ping, &mut wire_buf) {
                    tx_bytes.extend_from_slice(encoded);
                }
            }

            // Deterministically inject occasional corrupted wire frames before valid commands
            if tick > 50 && tick.is_multiple_of(211) && (next_u64() & 1) == 0 {
                tx_bytes.extend_from_slice(&[0x04, 0xDE, 0xAD, 0xBE, 0x00]);
            }

            // 50 Hz CompanionCommand frames once ClockSync is locked (plus exact blackout boundaries)
            if (tick.is_multiple_of(20)
                || tick + 1 == blackout_start_tick
                || tick == blackout_end_tick)
                && let Some(stamped_mcu_us) = clock_sync.companion_to_mcu_us(companion_now_us)
            {
                cmd_seq = cmd_seq.wrapping_add(1);
                let is_auto = tick % 400 < 200;
                let mode = if is_auto {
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
                if blackout_end_mcu_us.is_none() {
                    last_pre_blackout_expiry_anchor_mcu_us = Some(stamped_mcu_us);
                }
                let cmd_frame = CompanionFrame::Command(CompanionCommand {
                    seq: cmd_seq,
                    producer_mcu_us: stamped_mcu_us,
                    source_age_us: 0,
                    mode,
                });
                if let Ok(encoded) = encode_companion_frame(&cmd_frame, &mut wire_buf) {
                    tx_bytes.extend_from_slice(encoded);
                }
            }
        }

        transport.exchange(companion_now_us, &tx_bytes, &mut rx_chunks);

        for chunk in &rx_chunks {
            for &b in &chunk.bytes {
                match rx_decoder.push_byte(b) {
                    None => {}
                    Some(Ok(frame)) => match frame {
                        McuFrame::Pong(pong) => {
                            let _ = clock_sync.observe(
                                pong.t1_companion_tx_us,
                                pong.t2_mcu_rx_us,
                                pong.t3_mcu_tx_us,
                                chunk.rx_companion_us,
                            );
                        }
                        McuFrame::Telemetry(t) => {
                            telemetry_frames = telemetry_frames.saturating_add(1);
                            failsafe_count = t.failsafe_count;
                            crc_error_count = t.crc_error_count;
                            max_loop_dt_us = max_loop_dt_us.max(t.max_loop_dt_us);

                            if t.quat_wxyz.iter().any(|v| !v.is_finite())
                                || !t.imu.is_finite_sample()
                                || t.active_authority == ControlAuthority::DirectCrsfOverride
                            {
                                envelope_violations += 1;
                            }

                            let one_way_est_us = clock_sync.last_rtt_us().unwrap_or(0) / 2;
                            if blackout_start_mcu_us
                                .is_none_or(|start_mcu| t.uptime_us <= start_mcu)
                                && (tick < blackout_start_tick || blackout_start_mcu_us.is_some())
                            {
                                last_pre_blackout_authority = Some(t.active_authority);
                                pre_blackout_failsafe_count = t.failsafe_count;
                            }

                            let before_legitimate_resume =
                                blackout_end_mcu_us.is_none_or(|end_mcu| {
                                    t.uptime_us < end_mcu.saturating_add(one_way_est_us)
                                });

                            if let Some(start_mcu) = blackout_start_mcu_us
                                && t.uptime_us > start_mcu
                                && before_legitimate_resume
                            {
                                if observed_blackout_to_failsafe_us.is_none() {
                                    if is_pre_blackout_confirmed(
                                        blackout_start_mcu_us,
                                        last_pre_blackout_authority,
                                        pre_blackout_failsafe_count,
                                    ) && t.active_authority == ControlAuthority::McuFailsafe
                                        && t.failsafe_count > pre_blackout_failsafe_count
                                        && let Some(anchor_mcu_us) =
                                            last_pre_blackout_expiry_anchor_mcu_us
                                    {
                                        observed_blackout_to_failsafe_us =
                                            Some(t.uptime_us.saturating_sub(anchor_mcu_us));
                                        failsafe_transition_mcu_us = Some(t.uptime_us);
                                    }
                                } else if t.active_authority != ControlAuthority::McuFailsafe {
                                    // MCU left McuFailsafe during blackout before recovery command
                                    // could legitimately arrive across the link.
                                    envelope_violations += 1;
                                }
                            }

                            if let Some(fs_mcu_us) = failsafe_transition_mcu_us
                                && let Some(end_mcu) = blackout_end_mcu_us
                                && t.uptime_us > fs_mcu_us
                                && t.uptime_us >= end_mcu.saturating_add(one_way_est_us)
                            {
                                if matches!(
                                    t.active_authority,
                                    ControlAuthority::CompanionAutonomous
                                        | ControlAuthority::CompanionTeleop
                                ) {
                                    recovered_after_blackout = true;
                                } else if recovered_after_blackout {
                                    envelope_violations += 1;
                                }
                            }
                        }
                        McuFrame::Hello(_) => {}
                    },
                    Some(Err(_)) => {
                        decoder_errors_on_companion = decoder_errors_on_companion.saturating_add(1);
                    }
                }
            }
        }
    }

    let pre_blackout_authority_confirmed = is_pre_blackout_confirmed(
        blackout_start_mcu_us,
        last_pre_blackout_authority,
        pre_blackout_failsafe_count,
    );

    SoakSummary {
        ticks: config.ticks,
        clock_locked: clock_sync.is_locked(),
        last_rtt_us: clock_sync.last_rtt_us(),
        estimated_offset_us: clock_sync.offset_us(),
        clock_sync_rejected_samples: clock_sync.rejected_samples(),
        telemetry_frames,
        pre_blackout_authority_confirmed,
        pre_blackout_failsafe_count,
        failsafe_count,
        crc_error_count,
        max_loop_dt_us,
        observed_blackout_to_failsafe_us,
        recovered_after_blackout,
        decoder_errors_on_companion,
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
        let mut ep_180 = SimulatedMcuEndpoint::new(420_000, 180);
        let sum_180 = run_soak(&cfg, &mut ep_180);
        assert!(sum_180.passed(), "180 us delay soak must pass: {sum_180:?}");
        assert_eq!(ep_180.envelope_violations(), 0);
        assert!(sum_180.clock_locked);
        assert_eq!(sum_180.last_rtt_us, Some(360));
        assert_eq!(sum_180.estimated_offset_us, Some(420_000));
        assert!(sum_180.pre_blackout_authority_confirmed);
        assert_eq!(sum_180.pre_blackout_failsafe_count, 0);
        let fs_dt_180 = sum_180.observed_blackout_to_failsafe_us.unwrap();
        assert!(
            fs_dt_180 > 200_000 && fs_dt_180 <= 200_000 + u64::from(sum_180.max_loop_dt_us),
            "expected (200_000, 200_000 + max_dt], got {fs_dt_180}"
        );
        assert_eq!(sum_180.failsafe_count, 1);
        assert!(sum_180.crc_error_count >= 1);
        assert_eq!(sum_180.max_loop_dt_us, 1_310);
        assert!(sum_180.recovered_after_blackout);

        // 2. 1_000 us one-way link delay -> true RTT 2_000 us, exact +420_000 us offset
        let mut ep_1000 = SimulatedMcuEndpoint::new(420_000, 1_000);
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
        let mut ep_teleop = SimulatedMcuEndpoint::new(-310_000, 450);
        let sum_teleop = run_soak(&teleop_cfg, &mut ep_teleop);
        assert!(
            sum_teleop.passed(),
            "TeleopVelocity pre-blackout soak must pass: {sum_teleop:?}"
        );
        assert_eq!(sum_teleop.last_rtt_us, Some(900));
        assert_eq!(sum_teleop.estimated_offset_us, Some(-310_000));

        // 4. 3_000 us one-way delay -> RTT 6_000 us > 5_000 us DEFAULT_MAX_RTT_US -> rejected!
        let mut ep_over_rtt = SimulatedMcuEndpoint::new(420_000, 3_000);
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
        let mut ep_auto = SimulatedMcuEndpoint::new(420_000, 2_000);
        let sum_auto = run_soak(&boundary_auto_cfg, &mut ep_auto);
        assert!(
            sum_auto.passed(),
            "202 ms blackout with 2_000 us return delay must pass: {sum_auto:?}"
        );
        assert_eq!(sum_auto.last_rtt_us, Some(4_000));
        assert_eq!(sum_auto.observed_blackout_to_failsafe_us, Some(201_000));
        assert!(sum_auto.recovered_after_blackout);

        // 2. TeleopVelocity pre-blackout with blackout_ms == 203 and 2_000 us one-way delay:
        // transition telemetry arrives strictly AFTER `blackout_end_tick`, with exact 200_950 us
        // age due to the 950 us jitter step at tick 1_303 (`1_303 % 613 == 77`).
        let boundary_teleop_cfg = SoakConfig {
            ticks: 3_600,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 203,
        };
        let mut ep_teleop = SimulatedMcuEndpoint::new(420_000, 2_000);
        let sum_teleop = run_soak(&boundary_teleop_cfg, &mut ep_teleop);
        assert!(
            sum_teleop.passed(),
            "203 ms TeleopVelocity blackout with 2_000 us return delay must pass: {sum_teleop:?}"
        );
        assert_eq!(sum_teleop.observed_blackout_to_failsafe_us, Some(200_950));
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
            inner: SimulatedMcuEndpoint::new(420_000, 180),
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
            inner: SimulatedMcuEndpoint::new(420_000, 180),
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
            inner: SimulatedMcuEndpoint::new(420_000, 180),
            call_tick: 0,
            drop_range: 850..1_000,
        };
        let partial_sum = run_soak(&cfg, &mut partial_drop_tx);
        assert!(partial_sum.observed_blackout_to_failsafe_us.unwrap() <= 200_000);
        assert!(
            !partial_sum.passed(),
            "premature blackout failsafe from dropped pre-blackout TX must fail: {partial_sum:?}"
        );

        // 3. Overdue MCU (+30_000 us artificial hold) enters McuFailsafe past 200_000 + max_dt
        // -> must fail upper bound!
        let mut lagging_endpoint =
            SimulatedMcuEndpoint::new(420_000, 180).with_artificial_heartbeat_hold_us(30_000);
        let lagging_sum = run_soak(&cfg, &mut lagging_endpoint);
        assert!(
            lagging_sum.observed_blackout_to_failsafe_us.unwrap()
                > 200_000 + u64::from(lagging_sum.max_loop_dt_us)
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
                inner: SimulatedMcuEndpoint::new(420_000, 180),
                injected_authority: bogus_auth,
                saw_first_failsafe_telem: false,
                tampered: false,
            };
            let sum = run_soak(&cfg, &mut tampered_tx);
            assert!(tampered_tx.tampered);
            assert_eq!(sum.observed_blackout_to_failsafe_us, Some(201_000));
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
            inner: SimulatedMcuEndpoint::new(420_000, 80),
            checked_ned_gravity: false,
            injected_unavailable: false,
        };
        let sum = run_soak(&cfg, &mut tx);
        assert!(tx.checked_ned_gravity);
        assert!(tx.injected_unavailable);
        assert!(sum.envelope_violations >= 1);
        assert!(!sum.passed());
    }
}
