// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Live serial-trunk HITL soak runner (`bbnav hitl-soak`) built directly on
//! [`CompanionTrunkHandle`] and [`TrunkTapEvent`].
//!
//! Exercises the production `#35` stale-producer path by driving `50 Hz`
//! [`CompanionMode::HoldPosition`] updates through [`CompanionTrunkHandle::set_command_mode`] and
//! periodically pausing the producer **without** calling
//! [`CompanionTrunkHandle::clear_command_mode`], while keeping `40 Hz` `Ping`/`Pong` and `250 Hz`
//! `McuTelemetry` live to bracket every `P3 -> P4` (`McuFailsafe`) transition on the MCU clock.

use std::fmt;
use std::future::Future;
use std::time::Duration;

use bbcore::COMPANION_TIMEOUT_US;
use bbwire::{
    CompanionMode, ControlAuthority, DEFAULT_TRUNK_BAUD, MAX_TRUNK_BAUD, MIN_TRUNK_BAUD,
    McuTelemetry, ParamLoadStatus, is_valid_trunk_baud,
};
use tokio::sync::broadcast::error::RecvError;
use tokio::time::{Instant, MissedTickBehavior};

use crate::soak::MCU_TELEMETRY_TICKS;
use crate::trunk::{
    CompanionTrunkHandle, DEFAULT_COMMAND_INTERVAL_US, DEFAULT_SERIAL_PORT, DEFAULT_TAP_CAPACITY,
    LinkHealthState, TrunkConfig, TrunkTapEvent,
};

/// Default 24-hour burn-in duration (`86_400 s`).
pub const DEFAULT_HITL_DURATION_S: u64 = 86_400;

/// Default interval between scheduled dead-producer blackout cycles (`600 s` = `10 min`).
pub const DEFAULT_HITL_BLACKOUT_INTERVAL_S: u64 = 600;

/// Default dead-producer blackout duration (`500 ms`).
pub const DEFAULT_HITL_BLACKOUT_MS: u64 = 500;

/// Minimum allowed blackout duration (`300 ms`) so the MCU crosses `200 ms` + `4 * max_loop_dt_us`.
pub const MIN_HITL_BLACKOUT_MS: u64 = 300;

/// Default warmup budget (`5 s`) to lock `ClockSync`, confirm `Loaded`, and enter `P3`.
pub const DEFAULT_HITL_WARMUP_S: u64 = 5;

/// Default upper bound on `McuTelemetry.max_loop_dt_us` (`2_500 us`).
pub const DEFAULT_HITL_MAX_LOOP_DT_US: u16 = 2_500;

/// Minimum configurable `max_loop_dt_us` bound (`1_000 us` = nominal `1 kHz` loop period).
pub const MIN_HITL_MAX_LOOP_DT_US: u16 = 1_000;

/// Default periodic stdout checkpoint cadence (`60 s`; `0` disables periodic checkpoints).
pub const DEFAULT_HITL_REPORT_INTERVAL_S: u64 = 60;

/// Default post-blackout recovery window (`500 ms`) to re-enter `P3 CompanionAutonomous`.
pub const DEFAULT_HITL_RECOVERY_TIMEOUT_MS: u64 = 500;

/// Maximum allowed post-warmup gap (`200_000 us` = `200 ms`, matching trunk stale timeout) without
/// decoded `McuTelemetry` even while `Ping`/`Pong` keep `LinkHealthState::Healthy`.
pub const TELEMETRY_STALE_TIMEOUT_US: u64 = COMPANION_TIMEOUT_US;

/// Configuration for [`run_hitl_soak`] and the `bbnav hitl-soak` CLI subcommand.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HitlSoakConfig {
    pub serial_port: String,
    pub baud_rate: u32,
    pub duration_ms: u64,
    pub blackout_interval_ms: u64,
    pub blackout_ms: u64,
    pub warmup_ms: u64,
    pub max_loop_dt_us: u16,
    pub report_interval_ms: u64,
    pub recovery_timeout_ms: u64,
    pub command_interval_us: u64,
}

impl Default for HitlSoakConfig {
    fn default() -> Self {
        Self {
            serial_port: DEFAULT_SERIAL_PORT.to_string(),
            baud_rate: DEFAULT_TRUNK_BAUD,
            duration_ms: DEFAULT_HITL_DURATION_S * 1_000,
            blackout_interval_ms: DEFAULT_HITL_BLACKOUT_INTERVAL_S * 1_000,
            blackout_ms: DEFAULT_HITL_BLACKOUT_MS,
            warmup_ms: DEFAULT_HITL_WARMUP_S * 1_000,
            max_loop_dt_us: DEFAULT_HITL_MAX_LOOP_DT_US,
            report_interval_ms: DEFAULT_HITL_REPORT_INTERVAL_S * 1_000,
            recovery_timeout_ms: DEFAULT_HITL_RECOVERY_TIMEOUT_MS,
            command_interval_us: DEFAULT_COMMAND_INTERVAL_US,
        }
    }
}

impl HitlSoakConfig {
    /// Validates serial, baud, duration, blackout, and loop-period bounds before opening any port.
    pub fn validate(&self) -> Result<(), String> {
        if self.serial_port.trim().is_empty() {
            return Err("serial_port must not be empty".to_string());
        }
        if !is_valid_trunk_baud(self.baud_rate) {
            return Err(format!(
                "baud_rate {} out of supported range [{MIN_TRUNK_BAUD}, {MAX_TRUNK_BAUD}]",
                self.baud_rate
            ));
        }
        if self.duration_ms == 0 {
            return Err("duration must be > 0".to_string());
        }
        if self.blackout_interval_ms == 0 {
            return Err("blackout_interval must be > 0".to_string());
        }
        if self.blackout_ms < MIN_HITL_BLACKOUT_MS {
            return Err(format!(
                "blackout_ms {} must be >= {MIN_HITL_BLACKOUT_MS}",
                self.blackout_ms
            ));
        }
        if self.warmup_ms == 0 {
            return Err("warmup must be > 0".to_string());
        }
        if self.max_loop_dt_us < MIN_HITL_MAX_LOOP_DT_US {
            return Err(format!(
                "max_loop_dt_us {} must be >= {MIN_HITL_MAX_LOOP_DT_US}",
                self.max_loop_dt_us
            ));
        }
        if self.recovery_timeout_ms == 0 {
            return Err("recovery_timeout_ms must be > 0".to_string());
        }
        if self.command_interval_us == 0 {
            return Err("command_interval_us must be > 0".to_string());
        }
        let min_cycle_ms = self
            .blackout_interval_ms
            .checked_add(self.blackout_ms)
            .and_then(|v| v.checked_add(self.recovery_timeout_ms))
            .ok_or_else(|| "soak timing parameters overflow u64".to_string())?;
        if self.duration_ms < min_cycle_ms {
            return Err(format!(
                "duration_ms ({}) must fit at least one blackout cycle (>= blackout_interval_ms + blackout_ms + recovery_timeout_ms = {min_cycle_ms})",
                self.duration_ms
            ));
        }
        Ok(())
    }

    /// Builds the matching [`TrunkConfig`] with tap enabled and `bench_hold: false`.
    #[must_use]
    pub fn trunk_config(&self) -> TrunkConfig {
        TrunkConfig {
            serial_port: self.serial_port.clone(),
            baud_rate: self.baud_rate,
            command_interval_us: self.command_interval_us,
            tap_capacity: Some(DEFAULT_TAP_CAPACITY),
            ..TrunkConfig::default()
        }
    }
}

/// Parses CLI arguments after `bbnav hitl-soak`:
/// `[--serial-port <path>] [--baud <bps>] [--duration-s <N>] [--blackout-interval-s <N>]
/// [--blackout-ms <N>] [--warmup-s <N>] [--max-loop-dt-us <N>] [--report-interval-s <N>]`.
pub fn parse_hitl_soak_args(args: &[String]) -> Result<HitlSoakConfig, String> {
    let mut cfg = HitlSoakConfig::default();
    let mut iter = args.iter();
    while let Some(flag) = iter.next() {
        let val = iter
            .next()
            .ok_or_else(|| format!("missing value for {flag}"))?;
        match flag.as_str() {
            "--serial-port" => cfg.serial_port.clone_from(val),
            "--baud" => {
                cfg.baud_rate = val
                    .parse::<u32>()
                    .map_err(|e| format!("invalid --baud '{val}': {e}"))?;
            }
            "--duration-s" => {
                let secs = val
                    .parse::<u64>()
                    .map_err(|e| format!("invalid --duration-s '{val}': {e}"))?;
                cfg.duration_ms = secs
                    .checked_mul(1_000)
                    .ok_or_else(|| format!("--duration-s '{val}' overflows milliseconds"))?;
            }
            "--blackout-interval-s" => {
                let secs = val
                    .parse::<u64>()
                    .map_err(|e| format!("invalid --blackout-interval-s '{val}': {e}"))?;
                cfg.blackout_interval_ms = secs.checked_mul(1_000).ok_or_else(|| {
                    format!("--blackout-interval-s '{val}' overflows milliseconds")
                })?;
            }
            "--blackout-ms" => {
                cfg.blackout_ms = val
                    .parse::<u64>()
                    .map_err(|e| format!("invalid --blackout-ms '{val}': {e}"))?;
            }
            "--warmup-s" => {
                let secs = val
                    .parse::<u64>()
                    .map_err(|e| format!("invalid --warmup-s '{val}': {e}"))?;
                cfg.warmup_ms = secs
                    .checked_mul(1_000)
                    .ok_or_else(|| format!("--warmup-s '{val}' overflows milliseconds"))?;
            }
            "--max-loop-dt-us" => {
                cfg.max_loop_dt_us = val
                    .parse::<u16>()
                    .map_err(|e| format!("invalid --max-loop-dt-us '{val}': {e}"))?;
            }
            "--report-interval-s" => {
                let secs = val
                    .parse::<u64>()
                    .map_err(|e| format!("invalid --report-interval-s '{val}': {e}"))?;
                cfg.report_interval_ms = secs
                    .checked_mul(1_000)
                    .ok_or_else(|| format!("--report-interval-s '{val}' overflows milliseconds"))?;
            }
            other => return Err(format!("unknown hitl-soak flag '{other}'")),
        }
    }
    cfg.validate()?;
    Ok(cfg)
}

/// Measured MCU-clock bracket for one blackout cycle (`P3 -> P4` transition).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BlackoutCycleBracket {
    pub cycle: u32,
    pub anchor_producer_mcu_us: u64,
    pub pre_p3_uptime_us: u64,
    pub first_p4_uptime_us: u64,
    pub pre_p3_age_us: u64,
    pub first_p4_age_us: u64,
    pub sample_gap_us: u64,
    pub max_loop_dt_us: u16,
    pub bracket_window_us: u64,
    pub failsafe_delta: u32,
}

/// Specific reason a blackout cycle's `P3 -> P4` bracket was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BracketRejectReason {
    FirstSampleNotFailsafe {
        authority: ControlAuthority,
    },
    MissingAnchor,
    LoopDtOutOfBounds {
        max_loop_dt_us: u16,
        limit_us: u16,
    },
    UnexpectedFailsafeDelta {
        expected: u32,
        got: u32,
    },
    MissingPreP3Sample,
    PreP3SampleNotAutonomous {
        authority: ControlAuthority,
        failsafe_count: u32,
    },
    NonMonotonicBracket {
        pre_uptime_us: u64,
        first_p4_uptime_us: u64,
    },
    SampleGapExceeded {
        gap_us: u64,
        window_us: u64,
    },
    PreP3BeforeAnchor {
        pre_uptime_us: u64,
        anchor_producer_mcu_us: u64,
    },
    LatePreP3 {
        pre_p3_age_us: u64,
    },
    EarlyFirstP4 {
        first_p4_age_us: u64,
    },
}

impl fmt::Display for BracketRejectReason {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::FirstSampleNotFailsafe { authority } => {
                write!(f, "first sample not McuFailsafe (authority={authority:?})")
            }
            Self::MissingAnchor => write!(f, "missing last transmitted command anchor"),
            Self::LoopDtOutOfBounds {
                max_loop_dt_us,
                limit_us,
            } => write!(f, "max_loop_dt_us={max_loop_dt_us} outside [1, {limit_us}]"),
            Self::UnexpectedFailsafeDelta { expected, got } => {
                write!(f, "failsafe_count={got} expected={expected}")
            }
            Self::MissingPreP3Sample => write!(f, "missing immediately preceding P3 sample"),
            Self::PreP3SampleNotAutonomous {
                authority,
                failsafe_count,
            } => write!(
                f,
                "preceding sample not baseline P3 (authority={authority:?} failsafe_count={failsafe_count})"
            ),
            Self::NonMonotonicBracket {
                pre_uptime_us,
                first_p4_uptime_us,
            } => write!(
                f,
                "non-monotonic bracket (pre={pre_uptime_us} p4={first_p4_uptime_us})"
            ),
            Self::SampleGapExceeded { gap_us, window_us } => {
                write!(f, "sample_gap_us={gap_us} > bracket_window_us={window_us}")
            }
            Self::PreP3BeforeAnchor {
                pre_uptime_us,
                anchor_producer_mcu_us,
            } => write!(
                f,
                "pre_p3_uptime_us={pre_uptime_us} < anchor_producer_mcu_us={anchor_producer_mcu_us}"
            ),
            Self::LatePreP3 { pre_p3_age_us } => write!(
                f,
                "late P3 sample: pre_p3_age_us={pre_p3_age_us} > {COMPANION_TIMEOUT_US}"
            ),
            Self::EarlyFirstP4 { first_p4_age_us } => write!(
                f,
                "early P4 sample: first_p4_age_us={first_p4_age_us} <= {COMPANION_TIMEOUT_US}"
            ),
        }
    }
}

/// Validates a blackout cycle's consecutive `P3 -> P4` MCU telemetry bracket against the final
/// transmitted command's `producer_mcu_us`.
///
/// Requires:
/// - `1 <= max_loop_dt_us <= max_allowed_loop_dt_us`
/// - `first_p4.failsafe_count == baseline_failsafe_count + 1` (exact single increment)
/// - consecutive `pre_p3` (`CompanionAutonomous`, `failsafe_count == baseline_failsafe_count`)
///   and `first_p4` with `0 < first_p4.uptime_us - pre_p3.uptime_us <= 4 * max_loop_dt_us`
/// - `pre_p3_age_us <= 200_000 us < first_p4_age_us <= 200_000 us + 4 * max_loop_dt_us`
///   (rejecting a late `P3` even when `P4` is in range).
pub fn validate_blackout_bracket(
    cycle: u32,
    anchor_producer_mcu_us: Option<u64>,
    pre_p3_obs: Option<(u64, ControlAuthority, u32)>,
    first_p4: &McuTelemetry,
    baseline_failsafe_count: u32,
    max_allowed_loop_dt_us: u16,
) -> Result<BlackoutCycleBracket, BracketRejectReason> {
    if first_p4.active_authority != ControlAuthority::McuFailsafe {
        return Err(BracketRejectReason::FirstSampleNotFailsafe {
            authority: first_p4.active_authority,
        });
    }
    let Some(anchor_producer_mcu_us) = anchor_producer_mcu_us else {
        return Err(BracketRejectReason::MissingAnchor);
    };
    if first_p4.max_loop_dt_us == 0 || first_p4.max_loop_dt_us > max_allowed_loop_dt_us {
        return Err(BracketRejectReason::LoopDtOutOfBounds {
            max_loop_dt_us: first_p4.max_loop_dt_us,
            limit_us: max_allowed_loop_dt_us,
        });
    }
    let Some(expected_fs) = baseline_failsafe_count.checked_add(1) else {
        return Err(BracketRejectReason::UnexpectedFailsafeDelta {
            expected: u32::MAX,
            got: first_p4.failsafe_count,
        });
    };
    if first_p4.failsafe_count != expected_fs {
        return Err(BracketRejectReason::UnexpectedFailsafeDelta {
            expected: expected_fs,
            got: first_p4.failsafe_count,
        });
    }
    let Some((pre_uptime_us, pre_auth, pre_fs)) = pre_p3_obs else {
        return Err(BracketRejectReason::MissingPreP3Sample);
    };
    if pre_auth != ControlAuthority::CompanionAutonomous || pre_fs != baseline_failsafe_count {
        return Err(BracketRejectReason::PreP3SampleNotAutonomous {
            authority: pre_auth,
            failsafe_count: pre_fs,
        });
    }
    if first_p4.uptime_us <= pre_uptime_us {
        return Err(BracketRejectReason::NonMonotonicBracket {
            pre_uptime_us,
            first_p4_uptime_us: first_p4.uptime_us,
        });
    }
    let bracket_window_us = MCU_TELEMETRY_TICKS * u64::from(first_p4.max_loop_dt_us);
    let sample_gap_us = first_p4.uptime_us - pre_uptime_us;
    if sample_gap_us > bracket_window_us {
        return Err(BracketRejectReason::SampleGapExceeded {
            gap_us: sample_gap_us,
            window_us: bracket_window_us,
        });
    }
    let Some(pre_p3_age_us) = pre_uptime_us.checked_sub(anchor_producer_mcu_us) else {
        return Err(BracketRejectReason::PreP3BeforeAnchor {
            pre_uptime_us,
            anchor_producer_mcu_us,
        });
    };
    if pre_p3_age_us > COMPANION_TIMEOUT_US {
        return Err(BracketRejectReason::LatePreP3 { pre_p3_age_us });
    }
    let first_p4_age_us = first_p4.uptime_us - anchor_producer_mcu_us;
    if first_p4_age_us <= COMPANION_TIMEOUT_US {
        return Err(BracketRejectReason::EarlyFirstP4 { first_p4_age_us });
    }
    // Note: `pre_p3_age_us <= COMPANION_TIMEOUT_US` and `sample_gap_us <= bracket_window_us`
    // already imply `first_p4_age_us <= COMPANION_TIMEOUT_US + bracket_window_us`.
    debug_assert!(first_p4_age_us <= COMPANION_TIMEOUT_US + bracket_window_us);

    Ok(BlackoutCycleBracket {
        cycle,
        anchor_producer_mcu_us,
        pre_p3_uptime_us: pre_uptime_us,
        first_p4_uptime_us: first_p4.uptime_us,
        pre_p3_age_us,
        first_p4_age_us,
        sample_gap_us,
        max_loop_dt_us: first_p4.max_loop_dt_us,
        bracket_window_us,
        failsafe_delta: 1,
    })
}

/// Complete diagnostic summary returned by [`run_hitl_soak`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HitlSoakSummary {
    pub elapsed_ms: u64,
    pub completed_full_duration: bool,
    pub warmup_succeeded: bool,
    pub telemetry_frames: u64,
    pub commands_sent: u64,
    pub blackout_cycles_attempted: u32,
    pub blackout_cycles_passed: u32,
    pub blackout_failures: u32,
    pub recovery_failures: u32,
    pub stale_command_violations: u32,
    pub unexpected_failsafes: u32,
    pub unexpected_overrides: u32,
    pub mcu_reboots: u32,
    pub envelope_violations: u64,
    pub tap_lagged_events: u64,
    pub telemetry_gaps: u32,
    pub clock_sync_losses: u32,
    pub rejected_clock_samples: u32,
    pub min_rtt_us: Option<u64>,
    pub max_rtt_us: Option<u64>,
    pub min_offset_us: Option<i64>,
    pub max_offset_us: Option<i64>,
    pub max_loop_dt_us: u16,
    pub max_allowed_loop_dt_us: u16,
    pub delta_crc_errors: u32,
    pub delta_schema_mismatches: u32,
    pub delta_imu_faults: u32,
    pub delta_rx_decode_errors: u64,
    pub delta_rx_schema_mismatches: u64,
    pub delta_tx_write_timeouts: u64,
    pub min_pre_p3_age_us: Option<u64>,
    pub max_pre_p3_age_us: Option<u64>,
    pub min_first_p4_age_us: Option<u64>,
    pub max_first_p4_age_us: Option<u64>,
    pub max_sample_gap_us: Option<u64>,
    pub cycle_brackets: Vec<BlackoutCycleBracket>,
    pub final_state: LinkHealthState,
    pub transport_closed: bool,
}

impl HitlSoakSummary {
    /// Returns `true` iff the soak completed its full configured duration, passed warmup and every
    /// scheduled blackout cycle's strict `P3 <= 200_000 us < P4 <= 200_000 us + 4 * max_loop_dt_us`
    /// bracket and recovery, observed zero stale commands, zero post-warmup wire/IMU/decode/TX
    /// error deltas, zero reboots/overrides/unexpected failsafes/lags/clock losses/envelope faults,
    /// bounded `max_loop_dt_us`, and ended in [`LinkHealthState::Healthy`].
    #[must_use]
    pub const fn passed(&self) -> bool {
        let bracket_window_us = MCU_TELEMETRY_TICKS * (self.max_loop_dt_us as u64);
        let p3_ok = match self.max_pre_p3_age_us {
            Some(age) => age <= COMPANION_TIMEOUT_US,
            None => false,
        };
        let p4_ok = match (self.min_first_p4_age_us, self.max_first_p4_age_us) {
            (Some(min_age), Some(max_age)) => {
                min_age > COMPANION_TIMEOUT_US
                    && max_age <= COMPANION_TIMEOUT_US + bracket_window_us
            }
            _ => false,
        };
        let gap_ok = match self.max_sample_gap_us {
            Some(gap) => gap > 0 && gap <= bracket_window_us,
            None => false,
        };
        self.completed_full_duration
            && self.warmup_succeeded
            && self.blackout_cycles_attempted > 0
            && self.blackout_cycles_passed == self.blackout_cycles_attempted
            && self.blackout_failures == 0
            && self.recovery_failures == 0
            && self.stale_command_violations == 0
            && self.unexpected_failsafes == 0
            && self.unexpected_overrides == 0
            && self.mcu_reboots == 0
            && self.envelope_violations == 0
            && self.tap_lagged_events == 0
            && self.telemetry_gaps == 0
            && self.clock_sync_losses == 0
            && self.delta_crc_errors == 0
            && self.delta_schema_mismatches == 0
            && self.delta_imu_faults == 0
            && self.delta_rx_decode_errors == 0
            && self.delta_rx_schema_mismatches == 0
            && self.delta_tx_write_timeouts == 0
            && self.max_loop_dt_us > 0
            && self.max_loop_dt_us <= self.max_allowed_loop_dt_us
            && p3_ok
            && p4_ok
            && gap_ok
            && matches!(self.final_state, LinkHealthState::Healthy)
            && !self.transport_closed
    }
}

#[derive(Debug, Clone, Copy)]
struct Baselines {
    boot_epoch: u64,
    crc_errors: u32,
    schema_mismatches: u32,
    imu_faults: u32,
    rx_decode_errors: u64,
    rx_schema_mismatches: u64,
    tx_write_timeouts: u64,
    rejected_clock_samples: u32,
}

#[derive(Debug, Clone, Copy)]
enum Phase {
    WarmingUp {
        deadline: Instant,
        deadline_companion_us: u64,
        staging_started: bool,
    },
    Steady {
        next_blackout_at: Instant,
    },
    Blackout {
        cycle: u32,
        ends_at: Instant,
        baseline_fs: u32,
        allow_one_inflight: bool,
        cmds_during_pause: u32,
        stale_violations_this_cycle: u32,
        first_failsafe_seen: bool,
        bracket: Option<BlackoutCycleBracket>,
    },
    Recovering {
        cycle: u32,
        deadline: Instant,
        deadline_companion_us: u64,
        expected_fs: u32,
        stale_violations_this_cycle: u32,
        bracket: Option<BlackoutCycleBracket>,
    },
}

/// Runs the live serial-trunk HITL soak campaign over a spawned [`CompanionTrunkHandle`] until
/// `cfg.duration_ms` elapses (after warmup), `stop` resolves (`SIGINT`/`SIGTERM`), or the
/// transport closes.
///
/// Diagnostic lines (per-cycle brackets, failures, and periodic checkpoints) are emitted via
/// `on_log` so CLI runs write directly to the bench log without adding a separate file recorder.
pub async fn run_hitl_soak<S, L>(
    handle: CompanionTrunkHandle,
    cfg: &HitlSoakConfig,
    stop: S,
    mut on_log: L,
) -> HitlSoakSummary
where
    S: Future<Output = ()>,
    L: FnMut(String),
{
    let mut summary = HitlSoakSummary {
        elapsed_ms: 0,
        completed_full_duration: false,
        warmup_succeeded: false,
        telemetry_frames: 0,
        commands_sent: 0,
        blackout_cycles_attempted: 0,
        blackout_cycles_passed: 0,
        blackout_failures: 0,
        recovery_failures: 0,
        stale_command_violations: 0,
        unexpected_failsafes: 0,
        unexpected_overrides: 0,
        mcu_reboots: 0,
        envelope_violations: 0,
        tap_lagged_events: 0,
        telemetry_gaps: 0,
        clock_sync_losses: 0,
        rejected_clock_samples: 0,
        min_rtt_us: None,
        max_rtt_us: None,
        min_offset_us: None,
        max_offset_us: None,
        max_loop_dt_us: 0,
        max_allowed_loop_dt_us: cfg.max_loop_dt_us,
        delta_crc_errors: 0,
        delta_schema_mismatches: 0,
        delta_imu_faults: 0,
        delta_rx_decode_errors: 0,
        delta_rx_schema_mismatches: 0,
        delta_tx_write_timeouts: 0,
        min_pre_p3_age_us: None,
        max_pre_p3_age_us: None,
        min_first_p4_age_us: None,
        max_first_p4_age_us: None,
        max_sample_gap_us: None,
        cycle_brackets: Vec::new(),
        final_state: LinkHealthState::Connecting,
        transport_closed: false,
    };

    let Some(mut tap_rx) = handle.tap_receiver() else {
        let final_snap = handle.shutdown().await;
        summary.final_state = final_snap.state;
        summary.transport_closed = final_snap.transport_closed;
        on_log("bbnav hitl-soak error: trunk handle spawned without tap_capacity".to_string());
        return summary;
    };

    let mut stop = std::pin::pin!(stop);
    let mut cmd_ticker = tokio::time::interval(Duration::from_micros(cfg.command_interval_us));
    cmd_ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);

    let warmup_start = Instant::now();
    let warmup_deadline = warmup_start + Duration::from_millis(cfg.warmup_ms);
    let mut phase = Phase::WarmingUp {
        deadline: warmup_deadline,
        deadline_companion_us: handle.companion_us_at(warmup_deadline).unwrap_or(0),
        staging_started: false,
    };
    let mut soak_started_at: Option<Instant> = None;
    let mut soak_ends_at: Option<Instant> = None;
    let mut next_report_at: Option<Instant> = None;

    let mut baselines: Option<Baselines> = None;
    let mut expected_failsafe_count: u32 = 0;
    let mut prev_clock_locked = false;
    let mut last_cmd_anchor: Option<u64> = None;
    let mut last_telem_uptime_us: Option<u64> = None;
    let mut last_telem_rx_companion_us: Option<u64> = None;
    let mut last_telem_rx_instant: Option<Instant> = None;
    let mut telemetry_stale_latched = false;
    let mut last_pre_failsafe_obs: Option<(u64, ControlAuthority, u32)> = None;
    let mut latest_health = handle.latest_health();
    let mut next_cycle_num: u32 = 1;
    let mut awaiting_staged_write = false;

    let blackout_dur = Duration::from_millis(cfg.blackout_ms);
    let blackout_interval = Duration::from_millis(cfg.blackout_interval_ms);
    let recovery_timeout = Duration::from_millis(cfg.recovery_timeout_ms);
    let telemetry_stale_dur = Duration::from_micros(TELEMETRY_STALE_TIMEOUT_US.saturating_add(1));
    let report_interval =
        (cfg.report_interval_ms > 0).then(|| Duration::from_millis(cfg.report_interval_ms));

    loop {
        let next_phase_deadline = match phase {
            Phase::WarmingUp { deadline, .. } | Phase::Recovering { deadline, .. } => {
                Some(deadline)
            }
            Phase::Steady { next_blackout_at } => Some(next_blackout_at),
            Phase::Blackout { ends_at, .. } => Some(ends_at),
        };
        let completion_timer = matches!(phase, Phase::Steady { .. })
            .then_some(soak_ends_at)
            .flatten();
        let telemetry_stale_at = if baselines.is_some() && !telemetry_stale_latched {
            last_telem_rx_instant.map(|ts| ts + telemetry_stale_dur)
        } else {
            None
        };
        let next_timer = [
            next_phase_deadline,
            completion_timer,
            next_report_at,
            telemetry_stale_at,
        ]
        .into_iter()
        .flatten()
        .min();

        let drive_producer = matches!(
            phase,
            Phase::WarmingUp {
                staging_started: true,
                ..
            } | Phase::Steady { .. }
                | Phase::Recovering { .. }
        );

        tokio::select! {
            biased;
            () = &mut stop => {
                break;
            }
            tap_res = tap_rx.recv() => {
                match tap_res {
                    Err(RecvError::Closed) => {
                        summary.transport_closed = true;
                        break;
                    }
                    Err(RecvError::Lagged(skipped)) => {
                        summary.tap_lagged_events = summary.tap_lagged_events.saturating_add(skipped);
                        last_pre_failsafe_obs = None;
                        on_log(format!(
                            "bbnav hitl-soak fault: tap lagged by {skipped} events (bracket invalidated)"
                        ));
                    }
                    Ok(TrunkTapEvent::CommandSent { command, .. }) => {
                        summary.commands_sent = summary.commands_sent.saturating_add(1);
                        awaiting_staged_write = false;
                        match &mut phase {
                            Phase::Blackout {
                                cycle,
                                allow_one_inflight,
                                cmds_during_pause,
                                stale_violations_this_cycle,
                                first_failsafe_seen,
                                ..
                            } => {
                                *cmds_during_pause = cmds_during_pause.saturating_add(1);
                                if *allow_one_inflight
                                    && *cmds_during_pause == 1
                                    && !*first_failsafe_seen
                                {
                                    last_cmd_anchor = Some(command.producer_mcu_us);
                                } else {
                                    *stale_violations_this_cycle =
                                        stale_violations_this_cycle.saturating_add(1);
                                    summary.stale_command_violations =
                                        summary.stale_command_violations.saturating_add(1);
                                    on_log(format!(
                                        "bbnav hitl-soak cycle={cycle} fault: stale staged input emitted CommandSent seq={} producer_mcu_us={} during pause (cmds_during_pause={})",
                                        command.seq, command.producer_mcu_us, *cmds_during_pause
                                    ));
                                }
                            }
                            _ => {
                                last_cmd_anchor = Some(command.producer_mcu_us);
                            }
                        }
                    }
                    Ok(TrunkTapEvent::Health { health, .. }) => {
                        latest_health = health;
                        if let Some(base) = baselines {
                            if prev_clock_locked && !health.clock_locked {
                                summary.clock_sync_losses =
                                    summary.clock_sync_losses.saturating_add(1);
                                on_log("bbnav hitl-soak fault: ClockSync lock lost".to_string());
                            }
                            if let Some(rtt) = health.last_rtt_us {
                                summary.min_rtt_us =
                                    Some(summary.min_rtt_us.map_or(rtt, |m| m.min(rtt)));
                                summary.max_rtt_us =
                                    Some(summary.max_rtt_us.map_or(rtt, |m| m.max(rtt)));
                            }
                            if let Some(off) = health.offset_us {
                                summary.min_offset_us =
                                    Some(summary.min_offset_us.map_or(off, |m| m.min(off)));
                                summary.max_offset_us =
                                    Some(summary.max_offset_us.map_or(off, |m| m.max(off)));
                            }
                            summary.rejected_clock_samples = health
                                .rejected_clock_samples
                                .saturating_sub(base.rejected_clock_samples);
                            summary.delta_rx_decode_errors = summary
                                .delta_rx_decode_errors
                                .max(health.rx_decode_errors.saturating_sub(base.rx_decode_errors));
                            summary.delta_rx_schema_mismatches = summary.delta_rx_schema_mismatches.max(
                                health
                                    .rx_schema_mismatches
                                    .saturating_sub(base.rx_schema_mismatches),
                            );
                            summary.delta_tx_write_timeouts = summary.delta_tx_write_timeouts.max(
                                health
                                    .tx_write_timeouts
                                    .saturating_sub(base.tx_write_timeouts),
                            );
                        }
                        prev_clock_locked = health.clock_locked;
                        if health.transport_closed {
                            summary.transport_closed = true;
                            break;
                        }
                    }
                    Ok(TrunkTapEvent::Telemetry {
                        rx_companion_us,
                        telemetry: t,
                        ..
                    }) => {
                        // Count P1 DirectCrsfOverride on every sample, including during warmup.
                        if t.active_authority == ControlAuthority::DirectCrsfOverride {
                            summary.unexpected_overrides =
                                summary.unexpected_overrides.saturating_add(1);
                        }

                        if let Phase::WarmingUp {
                            deadline_companion_us,
                            ref mut staging_started,
                            ..
                        } = phase
                        {
                            if rx_companion_us > deadline_companion_us {
                                on_log(format!(
                                    "bbnav hitl-soak warmup_fail: telemetry arrived at rx_companion_us={rx_companion_us} past deadline_companion_us={deadline_companion_us}"
                                ));
                                break;
                            }
                            let obs = handle.observe_state();
                            latest_health = obs.health;
                            if obs.health.clock_locked
                                && t.param_status == ParamLoadStatus::Loaded
                                && t.domain.is_some()
                                && !*staging_started
                            {
                                *staging_started = true;
                                if handle.set_command_mode(CompanionMode::HoldPosition) {
                                    awaiting_staged_write = true;
                                }
                            }
                            if *staging_started
                                && obs.health.clock_locked
                                && t.param_status == ParamLoadStatus::Loaded
                                && t.domain.is_some()
                                && t.active_authority == ControlAuthority::CompanionAutonomous
                                && last_cmd_anchor.is_some()
                            {
                                let now = Instant::now();
                                summary.warmup_succeeded = true;
                                summary.telemetry_frames = 1;
                                summary.max_loop_dt_us = t.max_loop_dt_us;
                                if let Some(rtt) = obs.health.last_rtt_us {
                                    summary.min_rtt_us = Some(rtt);
                                    summary.max_rtt_us = Some(rtt);
                                }
                                if let Some(off) = obs.health.offset_us {
                                    summary.min_offset_us = Some(off);
                                    summary.max_offset_us = Some(off);
                                }
                                baselines = Some(Baselines {
                                    boot_epoch: obs.boot_session_epoch,
                                    crc_errors: t.crc_error_count,
                                    schema_mismatches: t.schema_mismatch_count,
                                    imu_faults: t.imu_fault_count,
                                    rx_decode_errors: obs.health.rx_decode_errors,
                                    rx_schema_mismatches: obs.health.rx_schema_mismatches,
                                    tx_write_timeouts: obs.health.tx_write_timeouts,
                                    rejected_clock_samples: obs.health.rejected_clock_samples,
                                });
                                expected_failsafe_count = t.failsafe_count;
                                prev_clock_locked = obs.health.clock_locked;
                                last_telem_uptime_us = Some(t.uptime_us);
                                last_telem_rx_companion_us = Some(rx_companion_us);
                                last_telem_rx_instant = Some(now);
                                telemetry_stale_latched = false;
                                last_pre_failsafe_obs =
                                    Some((t.uptime_us, t.active_authority, t.failsafe_count));
                                soak_started_at = Some(now);
                                soak_ends_at = Some(now + Duration::from_millis(cfg.duration_ms));
                                next_report_at = report_interval.map(|iv| now + iv);
                                phase = Phase::Steady {
                                    next_blackout_at: now + blackout_interval,
                                };
                                on_log(format!(
                                    "bbnav hitl-soak warmup_ok: domain={:?} baseline_fs={} baseline_crc={} max_dt_us={} rtt_us={}",
                                    t.domain,
                                    t.failsafe_count,
                                    t.crc_error_count,
                                    t.max_loop_dt_us,
                                    obs.health.last_rtt_us.unwrap_or(0)
                                ));
                            } else {
                                last_telem_uptime_us = Some(t.uptime_us);
                            }
                            continue;
                        }

                        // Post-warmup telemetry processing
                        summary.telemetry_frames = summary.telemetry_frames.saturating_add(1);
                        summary.max_loop_dt_us = summary.max_loop_dt_us.max(t.max_loop_dt_us);

                        let obs_boot_epoch = handle.observe_state().boot_session_epoch;
                        let regressed = last_telem_uptime_us
                            .is_some_and(|prev_up| t.uptime_us < prev_up);
                        let boot_changed = baselines
                            .as_mut()
                            .is_some_and(|b| {
                                if obs_boot_epoch != b.boot_epoch {
                                    b.boot_epoch = obs_boot_epoch;
                                    true
                                } else {
                                    false
                                }
                            });
                        if regressed || boot_changed {
                            summary.mcu_reboots = summary.mcu_reboots.saturating_add(1);
                            last_pre_failsafe_obs = None;
                            on_log(format!(
                                "bbnav hitl-soak fault: MCU reboot detected (uptime_us={} prev={:?} boot_epoch={})",
                                t.uptime_us, last_telem_uptime_us, obs_boot_epoch
                            ));
                        }
                        let rx_gap_us = last_telem_rx_companion_us
                            .map(|prev_rx| rx_companion_us.saturating_sub(prev_rx));
                        let mcu_gap_us = if !regressed && !boot_changed {
                            last_telem_uptime_us
                                .map(|prev_up| t.uptime_us.saturating_sub(prev_up))
                        } else {
                            None
                        };
                        if !telemetry_stale_latched
                            && (rx_gap_us.is_some_and(|g| g > TELEMETRY_STALE_TIMEOUT_US)
                                || mcu_gap_us.is_some_and(|g| g > TELEMETRY_STALE_TIMEOUT_US))
                        {
                            summary.telemetry_gaps = summary.telemetry_gaps.saturating_add(1);
                            last_pre_failsafe_obs = None;
                            on_log(format!(
                                "bbnav hitl-soak fault: telemetry stream gap rx_gap_us={rx_gap_us:?} mcu_gap_us={mcu_gap_us:?} (> {TELEMETRY_STALE_TIMEOUT_US})"
                            ));
                        }
                        last_telem_uptime_us = Some(t.uptime_us);
                        last_telem_rx_companion_us = Some(rx_companion_us);
                        last_telem_rx_instant = Some(Instant::now());
                        telemetry_stale_latched = false;

                        if let Some(base) = baselines {
                            summary.delta_crc_errors = summary
                                .delta_crc_errors
                                .max(t.crc_error_count.saturating_sub(base.crc_errors));
                            summary.delta_schema_mismatches = summary.delta_schema_mismatches.max(
                                t.schema_mismatch_count.saturating_sub(base.schema_mismatches),
                            );
                            summary.delta_imu_faults = summary
                                .delta_imu_faults
                                .max(t.imu_fault_count.saturating_sub(base.imu_faults));
                        }

                        if t.quat_wxyz.iter().any(|v| !v.is_finite())
                            || !t.imu.is_finite_sample()
                            || t.param_status != ParamLoadStatus::Loaded
                            || t.domain.is_none()
                        {
                            summary.envelope_violations =
                                summary.envelope_violations.saturating_add(1);
                        }

                        match &mut phase {
                            Phase::WarmingUp { .. } => {}
                            Phase::Steady { .. } => {
                                if !regressed
                                    && !boot_changed
                                    && t.active_authority == ControlAuthority::CompanionAutonomous
                                    && t.failsafe_count == expected_failsafe_count
                                {
                                    last_pre_failsafe_obs =
                                        Some((t.uptime_us, t.active_authority, t.failsafe_count));
                                } else if !regressed && !boot_changed {
                                    if t.active_authority == ControlAuthority::McuFailsafe
                                        || t.failsafe_count != expected_failsafe_count
                                    {
                                        summary.unexpected_failsafes =
                                            summary.unexpected_failsafes.saturating_add(1);
                                        on_log(format!(
                                            "bbnav hitl-soak fault: unexpected authority={:?} failsafe_count={} (expected={}) during steady",
                                            t.active_authority,
                                            t.failsafe_count,
                                            expected_failsafe_count
                                        ));
                                        expected_failsafe_count = t.failsafe_count;
                                    }
                                    last_pre_failsafe_obs = None;
                                }
                            }
                            Phase::Blackout {
                                cycle,
                                baseline_fs,
                                first_failsafe_seen,
                                bracket,
                                ..
                            } => {
                                if !*first_failsafe_seen {
                                    if t.active_authority == ControlAuthority::McuFailsafe {
                                        *first_failsafe_seen = true;
                                        match validate_blackout_bracket(
                                            *cycle,
                                            last_cmd_anchor,
                                            last_pre_failsafe_obs,
                                            &t,
                                            *baseline_fs,
                                            cfg.max_loop_dt_us,
                                        ) {
                                            Ok(b) => {
                                                *bracket = Some(b);
                                                summary.min_pre_p3_age_us = Some(
                                                    summary
                                                        .min_pre_p3_age_us
                                                        .map_or(b.pre_p3_age_us, |m| {
                                                            m.min(b.pre_p3_age_us)
                                                        }),
                                                );
                                                summary.max_pre_p3_age_us = Some(
                                                    summary
                                                        .max_pre_p3_age_us
                                                        .map_or(b.pre_p3_age_us, |m| {
                                                            m.max(b.pre_p3_age_us)
                                                        }),
                                                );
                                                summary.min_first_p4_age_us = Some(
                                                    summary
                                                        .min_first_p4_age_us
                                                        .map_or(b.first_p4_age_us, |m| {
                                                            m.min(b.first_p4_age_us)
                                                        }),
                                                );
                                                summary.max_first_p4_age_us = Some(
                                                    summary
                                                        .max_first_p4_age_us
                                                        .map_or(b.first_p4_age_us, |m| {
                                                            m.max(b.first_p4_age_us)
                                                        }),
                                                );
                                                summary.max_sample_gap_us = Some(
                                                    summary
                                                        .max_sample_gap_us
                                                        .map_or(b.sample_gap_us, |m| {
                                                            m.max(b.sample_gap_us)
                                                        }),
                                                );
                                            }
                                            Err(reason) => {
                                                summary.blackout_failures =
                                                    summary.blackout_failures.saturating_add(1);
                                                on_log(format!(
                                                    "bbnav hitl-soak cycle={} bracket_fail: {reason}",
                                                    *cycle
                                                ));
                                            }
                                        }
                                    } else if t.failsafe_count != *baseline_fs {
                                        *first_failsafe_seen = true;
                                        summary.blackout_failures =
                                            summary.blackout_failures.saturating_add(1);
                                        summary.envelope_violations =
                                            summary.envelope_violations.saturating_add(1);
                                        on_log(format!(
                                            "bbnav hitl-soak cycle={} fault: failsafe_count jumped to {} without McuFailsafe observation",
                                            *cycle, t.failsafe_count
                                        ));
                                    } else if !regressed
                                        && !boot_changed
                                        && t.active_authority
                                            == ControlAuthority::CompanionAutonomous
                                    {
                                        last_pre_failsafe_obs = Some((
                                            t.uptime_us,
                                            t.active_authority,
                                            t.failsafe_count,
                                        ));
                                    } else {
                                        last_pre_failsafe_obs = None;
                                    }
                                } else {
                                    let expected_fs = baseline_fs.saturating_add(1);
                                    if t.active_authority != ControlAuthority::McuFailsafe
                                        || t.failsafe_count != expected_fs
                                    {
                                        summary.envelope_violations =
                                            summary.envelope_violations.saturating_add(1);
                                    }
                                }
                            }
                            Phase::Recovering {
                                cycle,
                                deadline_companion_us,
                                expected_fs,
                                stale_violations_this_cycle,
                                bracket,
                                ..
                            } => {
                                if rx_companion_us > *deadline_companion_us {
                                    let done_cycle = *cycle;
                                    let dl_us = *deadline_companion_us;
                                    summary.recovery_failures =
                                        summary.recovery_failures.saturating_add(1);
                                    expected_failsafe_count = t.failsafe_count;
                                    last_pre_failsafe_obs = if !regressed
                                        && !boot_changed
                                        && t.active_authority
                                            == ControlAuthority::CompanionAutonomous
                                    {
                                        Some((t.uptime_us, t.active_authority, t.failsafe_count))
                                    } else {
                                        None
                                    };
                                    on_log(format!(
                                        "bbnav hitl-soak cycle={done_cycle} recovery_fail: telemetry rx_companion_us={rx_companion_us} exceeded deadline_companion_us={dl_us}"
                                    ));
                                    let recovered_now = Instant::now();
                                    phase = Phase::Steady {
                                        next_blackout_at: recovered_now + blackout_interval,
                                    };
                                } else if t.active_authority
                                    == ControlAuthority::CompanionAutonomous
                                    && t.failsafe_count == *expected_fs
                                {
                                    let done_cycle = *cycle;
                                    let done_stale = *stale_violations_this_cycle;
                                    let done_bracket = *bracket;
                                    expected_failsafe_count = *expected_fs;
                                    last_pre_failsafe_obs =
                                        Some((t.uptime_us, t.active_authority, t.failsafe_count));
                                    if let Some(b) = done_bracket
                                        && done_stale == 0
                                    {
                                        summary.blackout_cycles_passed =
                                            summary.blackout_cycles_passed.saturating_add(1);
                                        summary.cycle_brackets.push(b);
                                        on_log(format!(
                                            "bbnav hitl-soak cycle={done_cycle} bracket_ok: anchor_mcu_us={} p3_age_us={} p4_age_us={} gap_us={} max_dt_us={} window_us={} fs_delta=+1 recovered=true",
                                            b.anchor_producer_mcu_us,
                                            b.pre_p3_age_us,
                                            b.first_p4_age_us,
                                            b.sample_gap_us,
                                            b.max_loop_dt_us,
                                            b.bracket_window_us
                                        ));
                                    }
                                    let recovered_now = Instant::now();
                                    phase = Phase::Steady {
                                        next_blackout_at: recovered_now + blackout_interval,
                                    };
                                } else if t.failsafe_count != *expected_fs
                                    && t.active_authority == ControlAuthority::CompanionAutonomous
                                {
                                    summary.recovery_failures =
                                        summary.recovery_failures.saturating_add(1);
                                    expected_failsafe_count = t.failsafe_count;
                                    last_pre_failsafe_obs =
                                        Some((t.uptime_us, t.active_authority, t.failsafe_count));
                                    on_log(format!(
                                        "bbnav hitl-soak cycle={} recovery_fail: failsafe_count={} expected={}",
                                        *cycle, t.failsafe_count, *expected_fs
                                    ));
                                    let recovered_now = Instant::now();
                                    phase = Phase::Steady {
                                        next_blackout_at: recovered_now + blackout_interval,
                                    };
                                }
                            }
                        }
                    }
                    Ok(
                        TrunkTapEvent::PolicyObservation(_)
                        | TrunkTapEvent::PolicyAction(_)
                        | TrunkTapEvent::JointTelemetry(_)
                        | TrunkTapEvent::ParamSnapshot { .. },
                    ) => {}
                }
            }
            _ = cmd_ticker.tick(), if drive_producer => {
                let snap = handle.latest_health();
                if snap.transport_closed {
                    summary.transport_closed = true;
                    break;
                }
                if snap.clock_locked
                    && handle.set_command_mode(CompanionMode::HoldPosition)
                {
                    awaiting_staged_write = true;
                }
            }
            () = async {
                match next_timer {
                    Some(deadline) => tokio::time::sleep_until(deadline).await,
                    None => std::future::pending().await,
                }
            } => {
                let now = Instant::now();

                if let Some(stale_due) = telemetry_stale_at
                    && now >= stale_due
                    && !telemetry_stale_latched
                {
                    let now_comp_us = handle.now_companion_us();
                    if last_telem_rx_companion_us
                        .is_some_and(|prev_rx| now_comp_us.saturating_sub(prev_rx) > TELEMETRY_STALE_TIMEOUT_US)
                    {
                        telemetry_stale_latched = true;
                        summary.telemetry_gaps = summary.telemetry_gaps.saturating_add(1);
                        last_pre_failsafe_obs = None;
                        on_log(format!(
                            "bbnav hitl-soak fault: telemetry stream silent past {TELEMETRY_STALE_TIMEOUT_US} us (now_comp_us={now_comp_us} last_rx_us={last_telem_rx_companion_us:?})"
                        ));
                    }
                }

                if let Some(rep_at) = next_report_at
                    && now >= rep_at
                {
                    let elapsed_s = soak_started_at
                        .map_or(0, |s| now.saturating_duration_since(s).as_secs());
                    on_log(format!(
                        "bbnav hitl-soak checkpoint: elapsed_s={elapsed_s} telem={} cmds={} cycles={}/{} max_dt_us={} rtt_us={:?}..{:?} delta_crc={} delta_rx_err={} telem_gaps={} reboots={} stale_viol={}",
                        summary.telemetry_frames,
                        summary.commands_sent,
                        summary.blackout_cycles_passed,
                        summary.blackout_cycles_attempted,
                        summary.max_loop_dt_us,
                        summary.min_rtt_us.unwrap_or(0),
                        summary.max_rtt_us.unwrap_or(0),
                        summary.delta_crc_errors,
                        summary.delta_rx_decode_errors,
                        summary.telemetry_gaps,
                        summary.mcu_reboots,
                        summary.stale_command_violations
                    ));
                    next_report_at = report_interval.map(|iv| rep_at + iv);
                }

                match phase {
                    Phase::WarmingUp { deadline, .. } if now >= deadline => {
                        on_log(format!(
                            "bbnav hitl-soak warmup_fail: timed out after {} ms (state={:?} clock_locked={})",
                            cfg.warmup_ms, latest_health.state, latest_health.clock_locked
                        ));
                        break;
                    }
                    Phase::Steady { next_blackout_at } if now >= next_blackout_at => {
                        let fits_before_end = soak_ends_at.is_some_and(|end| {
                            end.saturating_duration_since(next_blackout_at)
                                >= blackout_dur + recovery_timeout
                        });
                        if fits_before_end {
                            let cycle = next_cycle_num;
                            next_cycle_num = next_cycle_num.saturating_add(1);
                            summary.blackout_cycles_attempted =
                                summary.blackout_cycles_attempted.saturating_add(1);
                            // Intentionally pause the 50 Hz producer WITHOUT calling
                            // `clear_command_mode()` so the stale `StagedCommand` exercises #35.
                            phase = Phase::Blackout {
                                cycle,
                                ends_at: now + blackout_dur,
                                baseline_fs: expected_failsafe_count,
                                allow_one_inflight: awaiting_staged_write,
                                cmds_during_pause: 0,
                                stale_violations_this_cycle: 0,
                                first_failsafe_seen: false,
                                bracket: None,
                            };
                        } else if let Some(end) = soak_ends_at {
                            phase = Phase::Steady {
                                next_blackout_at: end,
                            };
                        }
                    }
                    Phase::Blackout {
                        cycle,
                        ends_at,
                        baseline_fs,
                        stale_violations_this_cycle,
                        first_failsafe_seen,
                        bracket,
                        ..
                    } if now >= ends_at => {
                        if !first_failsafe_seen {
                            summary.blackout_failures =
                                summary.blackout_failures.saturating_add(1);
                            on_log(format!(
                                "bbnav hitl-soak cycle={cycle} bracket_fail: no McuFailsafe observed within {} ms blackout",
                                cfg.blackout_ms
                            ));
                        }
                        // Resume the 50 Hz producer immediately for recovery.
                        if handle.set_command_mode(CompanionMode::HoldPosition) {
                            awaiting_staged_write = true;
                        }
                        let rec_deadline = now + recovery_timeout;
                        phase = Phase::Recovering {
                            cycle,
                            deadline: rec_deadline,
                            deadline_companion_us: handle.companion_us_at(rec_deadline).unwrap_or(0),
                            expected_fs: baseline_fs.saturating_add(1),
                            stale_violations_this_cycle,
                            bracket,
                        };
                    }
                    Phase::Recovering {
                        cycle,
                        deadline,
                        expected_fs,
                        ..
                    } if now >= deadline => {
                        summary.recovery_failures = summary.recovery_failures.saturating_add(1);
                        expected_failsafe_count = handle
                            .latest_telemetry()
                            .map_or(expected_fs, |t| t.failsafe_count);
                        on_log(format!(
                            "bbnav hitl-soak cycle={cycle} recovery_fail: did not return to CompanionAutonomous within {} ms",
                            cfg.recovery_timeout_ms
                        ));
                        phase = Phase::Steady {
                            next_blackout_at: now + blackout_interval,
                        };
                    }
                    _ => {}
                }

                if let Some(end) = soak_ends_at
                    && now >= end
                    && matches!(phase, Phase::Steady { .. })
                {
                    if !telemetry_stale_latched
                        && last_telem_rx_companion_us.is_some_and(|prev_rx| {
                            handle.now_companion_us().saturating_sub(prev_rx)
                                > TELEMETRY_STALE_TIMEOUT_US
                        })
                    {
                        summary.telemetry_gaps = summary.telemetry_gaps.saturating_add(1);
                        on_log(format!(
                            "bbnav hitl-soak fault: telemetry stream stale at completion (> {TELEMETRY_STALE_TIMEOUT_US} us)"
                        ));
                    }
                    summary.completed_full_duration = true;
                    break;
                }
            }
        }
    }

    summary.elapsed_ms = soak_started_at.map_or(0, |s| {
        u64::try_from(s.elapsed().as_millis()).unwrap_or(u64::MAX)
    });
    let final_snap = handle.shutdown().await;
    summary.final_state = final_snap.state;
    summary.transport_closed = final_snap.transport_closed;
    if let Some(base) = baselines {
        summary.delta_rx_decode_errors = summary.delta_rx_decode_errors.max(
            final_snap
                .rx_decode_errors
                .saturating_sub(base.rx_decode_errors),
        );
        summary.delta_rx_schema_mismatches = summary.delta_rx_schema_mismatches.max(
            final_snap
                .rx_schema_mismatches
                .saturating_sub(base.rx_schema_mismatches),
        );
        summary.delta_tx_write_timeouts = summary.delta_tx_write_timeouts.max(
            final_snap
                .tx_write_timeouts
                .saturating_sub(base.tx_write_timeouts),
        );
        summary.rejected_clock_samples = final_snap
            .rejected_clock_samples
            .saturating_sub(base.rejected_clock_samples);
    }

    let _ = baselines;
    summary
}

/// Formats the final structured summary line printed by `bbnav hitl-soak`.
#[must_use]
pub fn format_hitl_soak_summary(cfg: &HitlSoakConfig, s: &HitlSoakSummary) -> String {
    let bracket_window_us = MCU_TELEMETRY_TICKS * u64::from(s.max_loop_dt_us);
    let fmt_opt_u64 = |v: Option<u64>| v.map_or_else(|| "none".to_string(), |n| n.to_string());
    let fmt_opt_i64 = |v: Option<i64>| v.map_or_else(|| "none".to_string(), |n| n.to_string());
    format!(
        "bbnav hitl-soak: port={} baud={} elapsed_ms={} completed={} warmup={} state={:?} transport_closed={} telem={} cmds={} cycles={}/{} blackout_fail={} recovery_fail={} stale_cmd_viol={} unexp_fs={} unexp_ovr={} reboots={} env_viol={} tap_lag={} telem_gaps={} sync_loss={} rtt_rejects={} rtt_us={}..{} offset_us={}..{} max_dt_us={} limit_dt_us={} bracket_window_us={} p3_age_us={}..{} p4_age_us={}..{} max_gap_us={} delta_crc={} delta_schema={} delta_imu_faults={} delta_rx_err={} delta_rx_schema={} delta_tx_to={} passed={}",
        cfg.serial_port,
        cfg.baud_rate,
        s.elapsed_ms,
        s.completed_full_duration,
        s.warmup_succeeded,
        s.final_state,
        s.transport_closed,
        s.telemetry_frames,
        s.commands_sent,
        s.blackout_cycles_passed,
        s.blackout_cycles_attempted,
        s.blackout_failures,
        s.recovery_failures,
        s.stale_command_violations,
        s.unexpected_failsafes,
        s.unexpected_overrides,
        s.mcu_reboots,
        s.envelope_violations,
        s.tap_lagged_events,
        s.telemetry_gaps,
        s.clock_sync_losses,
        s.rejected_clock_samples,
        fmt_opt_u64(s.min_rtt_us),
        fmt_opt_u64(s.max_rtt_us),
        fmt_opt_i64(s.min_offset_us),
        fmt_opt_i64(s.max_offset_us),
        s.max_loop_dt_us,
        s.max_allowed_loop_dt_us,
        bracket_window_us,
        fmt_opt_u64(s.min_pre_p3_age_us),
        fmt_opt_u64(s.max_pre_p3_age_us),
        fmt_opt_u64(s.min_first_p4_age_us),
        fmt_opt_u64(s.max_first_p4_age_us),
        fmt_opt_u64(s.max_sample_gap_us),
        s.delta_crc_errors,
        s.delta_schema_mismatches,
        s.delta_imu_faults,
        s.delta_rx_decode_errors,
        s.delta_rx_schema_mismatches,
        s.delta_tx_write_timeouts,
        s.passed()
    )
}
