// SPDX-License-Identifier: Apache-2.0 OR MIT

use bbcore::{COMPANION_TIMEOUT_US, CommandMux, CrsfInput, mode_is_finite};
use bbwire::{
    ClockSync, CompanionCommand, CompanionMode, ControlAuthority, DEFAULT_MAX_RTT_US,
    DEFAULT_MAX_SLEW_US, DecodeError, FrameDecoder, MAX_WIRE_FRAME_LEN, McuTelemetry, PingFrame,
    PongFrame, VehicleDomain, WireEnvelope, WireFrame, encode_frame,
};

/// Byte-stream link seam between `bbnav` and the STM32 reflex controller (`bbpilot`).
///
/// // shortcut: in-process deterministic endpoint only in M1.4a, add `/dev/ttyAMA*` RTS/CTS OS serial implementation when #7 (`M1.2b`) lands for the 24-hour M1.4b HITL burn-in
pub trait SoakTransport {
    /// Advances the link to `companion_now_us`, delivering `tx_bytes` from `bbnav` to the MCU
    /// and appending any outbound MCU wire bytes into `rx_out`.
    fn exchange(&mut self, companion_now_us: u64, tx_bytes: &[u8], rx_out: &mut Vec<u8>);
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
    pub telemetry_frames: u32,
    pub failsafe_count: u32,
    pub crc_error_count: u32,
    pub max_loop_dt_us: u16,
    pub observed_blackout_to_failsafe_us: Option<u64>,
    pub recovered_after_blackout: bool,
    pub decoder_errors_on_companion: u32,
    pub envelope_violations: u64,
}

impl SoakSummary {
    /// Returns `true` iff clock sync locked, blackout entered `McuFailsafe` within `<= 200_000 us`,
    /// companion control recovered cleanly afterward, and zero output safety violations occurred.
    pub const fn passed(&self) -> bool {
        let blackout_ok = match self.observed_blackout_to_failsafe_us {
            Some(dt_us) => dt_us <= COMPANION_TIMEOUT_US,
            None => false,
        };
        self.ticks > 0
            && self.clock_locked
            && self.telemetry_frames > 0
            && self.failsafe_count > 0
            && blackout_ok
            && self.recovered_after_blackout
            && self.envelope_violations == 0
    }
}

/// Deterministic in-process 1 kHz MCU reflex endpoint implementing [`SoakTransport`].
#[derive(Debug)]
pub struct SimulatedMcuEndpoint {
    mcu_offset_us: i64,
    one_way_delay_us: u64,
    wire_rx: FrameDecoder<MAX_WIRE_FRAME_LEN>,
    mux: CommandMux,
    tx_seq: u32,
    crc_error_count: u32,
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
            wire_rx: FrameDecoder::new(),
            mux,
            tx_seq: 0,
            crc_error_count: 0,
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

    fn emit_frame(&mut self, mcu_now_us: u64, frame: WireFrame, out: &mut Vec<u8>) {
        self.tx_seq = self.tx_seq.wrapping_add(1);
        let env = WireEnvelope::new(self.tx_seq, mcu_now_us, frame);
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        if let Ok(encoded) = encode_frame(&env, &mut buf) {
            out.extend_from_slice(encoded);
        }
    }
}

impl SoakTransport for SimulatedMcuEndpoint {
    fn exchange(&mut self, companion_now_us: u64, tx_bytes: &[u8], rx_out: &mut Vec<u8>) {
        let mcu_tx_equiv_us = self.companion_to_mcu(companion_now_us);
        let mcu_rx_us = mcu_tx_equiv_us.saturating_add(self.one_way_delay_us);
        // Causal 1 kHz MCU control tick runs after wire bytes arriving at mcu_rx_us are drained.
        let mcu_step_us = mcu_rx_us;

        // Keep local 2.4 GHz safety pilot RC link healthy (armed, override OFF)
        let arm_active = self.last_step_mcu_us.is_some();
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

        for &b in tx_bytes {
            match self.wire_rx.push_byte(b) {
                None => {}
                Some(Ok(env)) => match env.frame {
                    WireFrame::CompanionCommand(cmd) => {
                        if mode_is_finite(&cmd.mode) {
                            self.last_rx_cmd = Some((mcu_rx_us, cmd));
                        }
                        self.mux.update_companion_command(mcu_rx_us, cmd);
                    }
                    WireFrame::Ping(ping) => {
                        self.mux.note_companion_heartbeat(mcu_rx_us);
                        let pong = PongFrame {
                            ping_seq: ping.ping_seq,
                            t1_companion_tx_us: ping.t1_companion_tx_us,
                            t2_mcu_rx_us: mcu_rx_us,
                            t3_mcu_tx_us: mcu_rx_us.saturating_add(30),
                        };
                        self.emit_frame(pong.t3_mcu_tx_us, WireFrame::Pong(pong), rx_out);
                    }
                    WireFrame::LinkStatus(_) | WireFrame::McuTelemetry(_) | WireFrame::Pong(_) => {
                        self.mux.note_companion_heartbeat(mcu_rx_us);
                    }
                },
                Some(Err(err)) => {
                    let _ = matches!(err, DecodeError::FrameOverflow);
                    self.crc_error_count = self.crc_error_count.saturating_add(1);
                }
            }
        }

        if self.failsafe_delay_fault_us > 0
            && let Some((rx_us, mut cached_cmd)) = self.last_rx_cmd
            && mcu_step_us > rx_us
            && mcu_step_us.saturating_sub(rx_us) <= self.failsafe_delay_fault_us
        {
            cached_cmd.timestamp_us = mcu_step_us;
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
            || (out.authority == ControlAuthority::McuFailsafe && !safe.is_zero_motion())
        {
            self.envelope_violations += 1;
        }

        let authority_changed = out.authority != self.prev_authority;
        self.prev_authority = out.authority;

        // Emit McuTelemetry at 50 Hz (every 20 ms) and immediately on any authority transition
        if authority_changed || (mcu_step_us / 1_000).is_multiple_of(20) {
            let telem = McuTelemetry {
                uptime_us: mcu_step_us,
                domain: VehicleDomain::SurfaceBoat,
                active_authority: out.authority,
                armed: safe.armed,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                body_rates_rad_s: [0.0; 3],
                accel_body_m_s2: [0.0, 0.0, -9.806_65],
                loop_dt_us: dt_u16,
                max_loop_dt_us: self.max_loop_dt_us,
                failsafe_count: self.mux.transitions().to_mcu_failsafe,
                crc_error_count: self.crc_error_count,
            };
            self.emit_frame(mcu_step_us, WireFrame::McuTelemetry(telem), rx_out);
        }
    }
}

/// Runs a deterministic companion soak campaign of `config.ticks` (1 kHz step resolution) over
/// `transport`, injecting CRC corruption and a `config.blackout_ms` companion blackout, and
/// returning [`SoakSummary`].
pub fn run_soak(config: &SoakConfig, transport: &mut dyn SoakTransport) -> SoakSummary {
    let mut clock_sync = ClockSync::new(DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
    let mut rx_decoder = FrameDecoder::<MAX_WIRE_FRAME_LEN>::new();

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
    let mut tx_seq: u32 = 0;
    let mut ping_seq: u32 = 0;

    let mut tx_bytes = Vec::with_capacity(512);
    let mut rx_bytes = Vec::with_capacity(512);
    let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

    let mut blackout_onset_us: Option<u64> = None;
    let mut observed_blackout_to_failsafe_us: Option<u64> = None;
    let mut saw_failsafe_during_blackout = false;
    let mut recovered_after_blackout = false;

    let mut telemetry_frames: u32 = 0;
    let mut failsafe_count: u32 = 0;
    let mut crc_error_count: u32 = 0;
    let mut max_loop_dt_us: u16 = 0;
    let mut decoder_errors_on_companion: u32 = 0;
    let mut envelope_violations: u64 = 0;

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
        rx_bytes.clear();

        let in_blackout = (blackout_start_tick..blackout_end_tick).contains(&tick);
        if tick == blackout_start_tick {
            blackout_onset_us = Some(companion_now_us);
        }

        if !in_blackout {
            // 40 Hz Ping frames for ClockSync
            if tick.is_multiple_of(25) {
                ping_seq = ping_seq.wrapping_add(1);
                tx_seq = tx_seq.wrapping_add(1);
                let ping = WireEnvelope::new(
                    tx_seq,
                    companion_now_us,
                    WireFrame::Ping(PingFrame {
                        ping_seq,
                        t1_companion_tx_us: companion_now_us,
                    }),
                );
                if let Ok(encoded) = encode_frame(&ping, &mut wire_buf) {
                    tx_bytes.extend_from_slice(encoded);
                }
            }

            // Deterministically inject occasional corrupted wire frames before valid commands
            if tick > 50 && tick.is_multiple_of(211) && (next_u64() & 1) == 0 {
                tx_bytes.extend_from_slice(&[0x04, 0xDE, 0xAD, 0xBE, 0x00]);
            }

            // 50 Hz CompanionCommand frames (plus 1 tick before blackout onset to test worst-case 200 ms latency)
            if tick.is_multiple_of(20) || tick + 1 == blackout_start_tick {
                tx_seq = tx_seq.wrapping_add(1);
                let stamped_mcu_us = clock_sync
                    .companion_to_mcu_us(companion_now_us)
                    .unwrap_or(companion_now_us);
                let mode = if tick % 400 < 200 {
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
                let cmd_env = WireEnvelope::new(
                    tx_seq,
                    companion_now_us,
                    WireFrame::CompanionCommand(CompanionCommand {
                        seq: tx_seq,
                        timestamp_us: stamped_mcu_us,
                        mode,
                    }),
                );
                if let Ok(encoded) = encode_frame(&cmd_env, &mut wire_buf) {
                    tx_bytes.extend_from_slice(encoded);
                }
            }
        }

        transport.exchange(companion_now_us, &tx_bytes, &mut rx_bytes);

        for &b in &rx_bytes {
            match rx_decoder.push_byte(b) {
                None => {}
                Some(Ok(env)) => match env.frame {
                    WireFrame::Pong(pong) => {
                        // Turnaround + symmetric 180 us return link delay
                        let t4_us = companion_now_us.saturating_add(390);
                        let _ = clock_sync.observe(
                            pong.t1_companion_tx_us,
                            pong.t2_mcu_rx_us,
                            pong.t3_mcu_tx_us,
                            t4_us,
                        );
                    }
                    WireFrame::McuTelemetry(t) => {
                        telemetry_frames = telemetry_frames.saturating_add(1);
                        failsafe_count = t.failsafe_count;
                        crc_error_count = t.crc_error_count;
                        max_loop_dt_us = max_loop_dt_us.max(t.max_loop_dt_us);

                        if t.quat_wxyz.iter().any(|v| !v.is_finite())
                            || t.body_rates_rad_s.iter().any(|v| !v.is_finite())
                            || t.accel_body_m_s2.iter().any(|v| !v.is_finite())
                        {
                            envelope_violations += 1;
                        }

                        if in_blackout
                            && t.active_authority == ControlAuthority::McuFailsafe
                            && observed_blackout_to_failsafe_us.is_none()
                            && let Some(onset) = blackout_onset_us
                        {
                            observed_blackout_to_failsafe_us =
                                Some(companion_now_us.saturating_sub(onset));
                            saw_failsafe_during_blackout = true;
                        }

                        if tick > blackout_end_tick
                            && saw_failsafe_during_blackout
                            && matches!(
                                t.active_authority,
                                ControlAuthority::CompanionAutonomous
                                    | ControlAuthority::CompanionTeleop
                            )
                        {
                            recovered_after_blackout = true;
                        }
                    }
                    _ => {}
                },
                Some(Err(_)) => {
                    decoder_errors_on_companion = decoder_errors_on_companion.saturating_add(1);
                }
            }
        }
    }

    SoakSummary {
        ticks: config.ticks,
        clock_locked: clock_sync.is_locked(),
        last_rtt_us: clock_sync.last_rtt_us(),
        estimated_offset_us: clock_sync.offset_us(),
        telemetry_frames,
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

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
    #[test]
    fn soak_runner_verifies_clock_lock_200ms_blackout_failsafe_and_rejects_overdue_mcu() {
        let cfg = SoakConfig {
            ticks: 3_000,
            seed: 0x1234_5678_9ABC_DEF0,
            blackout_ms: 350,
        };
        let mut endpoint = SimulatedMcuEndpoint::new(420_000, 180);
        let summary = run_soak(&cfg, &mut endpoint);

        assert!(summary.passed(), "nominal soak must pass: {summary:?}");
        assert_eq!(endpoint.envelope_violations(), 0);
        assert!(summary.clock_locked);
        assert_eq!(summary.last_rtt_us, Some(360));
        // True offset is +420_000 us; t2 = t1 + 420_180, t3 = t1 + 420_210, t4 = t1 + 390
        // -> ((420_180) + (419_820)) / 2 = 420_000 exact!
        assert_eq!(summary.estimated_offset_us, Some(420_000));
        assert!(
            summary.observed_blackout_to_failsafe_us.unwrap() <= COMPANION_TIMEOUT_US,
            "blackout failsafe exceeded 200 ms: {:?}",
            summary.observed_blackout_to_failsafe_us
        );
        assert!(summary.failsafe_count >= 1);
        assert!(summary.crc_error_count >= 1);
        assert_eq!(summary.max_loop_dt_us, 1_310);
        assert!(summary.recovered_after_blackout);

        // Negative oracle: an MCU whose companion heartbeat holds for +30_000 us too long
        // enters McuFailsafe AFTER 200_000 us and MUST fail summary.passed()!
        let mut lagging_endpoint =
            SimulatedMcuEndpoint::new(420_000, 180).with_artificial_heartbeat_hold_us(30_000);
        let lagging_summary = run_soak(&cfg, &mut lagging_endpoint);
        assert!(
            lagging_summary.observed_blackout_to_failsafe_us.unwrap() > COMPANION_TIMEOUT_US,
            "expected overdue failsafe latency, got {:?}",
            lagging_summary.observed_blackout_to_failsafe_us
        );
        assert!(
            !lagging_summary.passed(),
            "overdue failsafe must fail soak verification"
        );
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
}
