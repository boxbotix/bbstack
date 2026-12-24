// SPDX-License-Identifier: Apache-2.0 OR MIT

//! `50 Hz` (`20 ms`) companion policy supervisor driving [`bbpolicy::PolicyRunner`] against atomic
//! [`TrunkStateObservation`] snapshots and staging boot- and source-time-bound
//! [`CompanionMode::LeggedJointTargets`] commands (`openspec` capability `policy-runner`).

use std::fmt;
use std::path::Path;
use std::time::{Duration, Instant};

use bbcore::TELEOP_DEADMAN_US;
use bbpolicy::{
    CommandedTwist, PolicyConfig, PolicyError, PolicyLoadError, PolicyObservation, PolicyRunner,
    PolicyStepOutput, project_gravity_flu, validate_joint_telemetry,
};
use bbwire::{
    CLOCK_DRIFT_GUARD_US, CompanionMode, ImuTelemetry, JointTelemetry, MAX_JOINTS, McuTelemetry,
    ParamLoadStatus, VehicleDomain, scale_interval_upper_bound_us, skew_bound_us,
};
use tokio::sync::watch;
use tokio::task::JoinHandle;
use tokio::time::MissedTickBehavior;

use crate::trunk::{
    ClockSyncBounds, CompanionTrunkHandle, JointClockDomain, LinkHealthState, PolicyActionTap,
    PolicyObservationTap, TrunkCommandHandle,
};

/// Policy loop cadence (`20_000 us` = `50 Hz`).
pub const POLICY_PERIOD_US: u64 = 20_000;

/// Fixed combined feedback freshness budget (`50_000 us` = `50 ms`) covering MCU sample age,
/// companion elapsed receipt time, joint/telemetry clock alignment, and inference latency at
/// staging.
pub const POLICY_FEEDBACK_BUDGET_US: u64 = 50_000;

/// Direct per-tick commanded twist stamped in the trunk's companion monotonic microsecond domain.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StampedTwist {
    pub rx_companion_us: u64,
    pub twist: CommandedTwist,
}

/// Typed fail-closed rejection reason for a single policy supervisor tick.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PolicyTickReject {
    LinkNotHealthy,
    MissingTelemetry,
    MissingJointTelemetry,
    NonLeggedOrUnloadedDomain,
    ImuUnavailableOrReadFailed,
    StaleOrInvalidImu,
    StaleJointTelemetry,
    InvalidTwist,
    ExpiredTwist,
    BootSessionChangedDuringInference,
    StagingRejected,
    Policy(PolicyError),
}

impl PolicyTickReject {
    /// Stable short machine-readable rejection tag recorded in `.mcap` and Foxglove channels.
    #[must_use]
    pub const fn tag(&self) -> &'static str {
        match self {
            Self::LinkNotHealthy => "link_not_healthy",
            Self::MissingTelemetry => "missing_telemetry",
            Self::MissingJointTelemetry => "missing_joint_telemetry",
            Self::NonLeggedOrUnloadedDomain => "non_legged_or_unloaded_domain",
            Self::ImuUnavailableOrReadFailed => "imu_unavailable_or_read_failed",
            Self::StaleOrInvalidImu => "stale_or_invalid_imu",
            Self::StaleJointTelemetry => "stale_joint_telemetry",
            Self::InvalidTwist => "invalid_twist",
            Self::ExpiredTwist => "expired_twist",
            Self::BootSessionChangedDuringInference => "boot_session_changed_during_inference",
            Self::StagingRejected => "staging_rejected",
            Self::Policy(err) => err.tag(),
        }
    }
}

impl fmt::Display for PolicyTickReject {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Policy(err) => write!(f, "{err}"),
            other => write!(f, "{}", other.tag()),
        }
    }
}

/// Outcome of one [`PolicySupervisor`] tick.
#[derive(Debug, Clone, PartialEq)]
pub enum PolicyTickOutcome {
    Applied {
        output: Box<PolicyStepOutput>,
        source_companion_us: u64,
        inference_us: u32,
    },
    Rejected(PolicyTickReject),
}

#[inline]
fn finite_opt(v: f32) -> Option<f32> {
    v.is_finite().then_some(v)
}

#[inline]
const fn is_legged_domain(domain: Option<VehicleDomain>) -> bool {
    matches!(
        domain,
        Some(VehicleDomain::Biped | VehicleDomain::Quadruped)
    )
}

/// Resolves an optional per-tick stamped twist against `now_companion_us`:
/// - `None` or age `> TELEOP_DEADMAN_US` (`300 ms`) -> `Ok(CommandedTwist::ZERO)` (policy active).
/// - Non-finite values or future timestamp (`rx_companion_us > now_companion_us`) -> fail closed.
pub fn resolve_twist(
    now_companion_us: u64,
    twist: Option<StampedTwist>,
) -> Result<CommandedTwist, PolicyTickReject> {
    let Some(stamped) = twist else {
        return Ok(CommandedTwist::ZERO);
    };
    if !stamped.twist.is_finite() {
        return Err(PolicyTickReject::InvalidTwist);
    }
    let Some(age_us) = now_companion_us.checked_sub(stamped.rx_companion_us) else {
        return Err(PolicyTickReject::InvalidTwist);
    };
    if age_us > TELEOP_DEADMAN_US {
        return Ok(CommandedTwist::ZERO);
    }
    Ok(stamped.twist)
}

/// Maps an MCU monotonic microsecond timestamp onto a conservative lower bound in the companion
/// monotonic clock domain using the causal **upper** MCU-minus-companion offset bound:
/// `max(offset_us, sample_max_offset_us) + CLOCK_DRIFT_GUARD_US + skew_bound_us(span_from_t4_us)`.
///
/// Subtracting this upper offset bound guarantees asymmetric `Ping`/`Pong` delays (such as a slow
/// `Pong` return trip biasing the filtered midpoint low) and bounded differential crystal skew can
/// never make an MCU sensor sample appear younger than physical time. Returns `None` when the
/// conservative mapped timestamp precedes the companion epoch (`< 0`) or exceeds `u64::MAX`.
#[inline]
fn mcu_to_companion_lower_bound_us(
    mcu_us: u64,
    now_companion_us: u64,
    clock_bounds: ClockSyncBounds,
) -> Option<u64> {
    let base_upper_offset = clock_bounds
        .offset_us
        .max(clock_bounds.sample_offset_bounds_us.1);
    let prelim_companion = i128::from(mcu_us) - i128::from(base_upper_offset);
    let sample_span_us =
        u64::try_from(prelim_companion.abs_diff(i128::from(clock_bounds.last_accepted_t4_us)))
            .unwrap_or(u64::MAX);
    let span_from_t4_us = now_companion_us
        .abs_diff(clock_bounds.last_accepted_t4_us)
        .max(sample_span_us);
    let drift_guard_us = CLOCK_DRIFT_GUARD_US.saturating_add(skew_bound_us(span_from_t4_us));
    let upper_offset = i128::from(base_upper_offset) + i128::from(drift_guard_us);
    let mapped = i128::from(mcu_us) - upper_offset;
    u64::try_from(mapped).ok()
}

/// Validates domain, IMU readiness (`latest_read_ok` + `McuTelemetry::fresh_body_rates`), and the
/// fixed `50 ms` combined feedback budget at `now_companion_us` against the atomic locked
/// [`ClockSyncBounds`].
///
/// Derives each original sample's conservative companion-clock lower bound from the causal upper
/// MCU-minus-companion offset bound (with drift/skew guard from `last_accepted_t4_us`) combined
/// with causal receipt and cross-frame bounds without double counting overlapping intervals,
/// rejecting unrepresentable (pre-epoch) sources rather than saturating them younger. Enforces
/// skew-bounded elapsed age against `POLICY_FEEDBACK_BUDGET_US` and returns the oldest source
/// across IMU and joint feedback for wire staging.
pub fn validate_feedback_at(
    now_companion_us: u64,
    clock_bounds: ClockSyncBounds,
    telem: &McuTelemetry,
    telem_rx_us: u64,
    jt: &JointTelemetry,
    jt_rx_us: u64,
) -> Result<(u64, [f32; 3]), PolicyTickReject> {
    validate_feedback_with_clock_at(
        now_companion_us,
        clock_bounds,
        telem,
        telem_rx_us,
        jt,
        jt_rx_us,
        JointClockDomain::Mcu,
    )
}

/// Validates domain, IMU readiness (`latest_read_ok` + `McuTelemetry::fresh_body_rates`), and the
/// fixed `50_000 us` bounded feedback budget at `now_companion_us` for either MCU-clock
/// ([`JointClockDomain::Mcu`]) or local companion-clock ([`JointClockDomain::Companion`])
/// [`JointTelemetry`].
///
/// For [`JointClockDomain::Companion`], validates the original local monotonic sample timestamp
/// `jt.uptime_us` directly against `now_companion_us` with no synthetic MCU clock offset: under
/// `scale_interval_upper_bound_us` (`100 ppm`), `50_000 us` bounded age (`49_995 us` raw elapsed)
/// passes and `50_001 us` bounded age (`49_996 us` raw elapsed) fails closed.
pub fn validate_feedback_with_clock_at(
    now_companion_us: u64,
    clock_bounds: ClockSyncBounds,
    telem: &McuTelemetry,
    telem_rx_us: u64,
    jt: &JointTelemetry,
    jt_rx_us: u64,
    jt_clock: JointClockDomain,
) -> Result<(u64, [f32; 3]), PolicyTickReject> {
    if telem.param_status != ParamLoadStatus::Loaded || !is_legged_domain(telem.domain) {
        return Err(PolicyTickReject::NonLeggedOrUnloadedDomain);
    }
    if !matches!(
        telem.imu,
        ImuTelemetry::Sample {
            latest_read_ok: true,
            ..
        }
    ) {
        return Err(PolicyTickReject::ImuUnavailableOrReadFailed);
    }
    let Some((imu_mcu_age_us, body_rates_frd)) = telem.fresh_body_rates(POLICY_FEEDBACK_BUDGET_US)
    else {
        return Err(PolicyTickReject::StaleOrInvalidImu);
    };
    if telem_rx_us > now_companion_us {
        return Err(PolicyTickReject::StaleOrInvalidImu);
    }
    if jt_rx_us > now_companion_us {
        return Err(PolicyTickReject::StaleJointTelemetry);
    }

    let imu_sample_mcu_us = telem.uptime_us - imu_mcu_age_us;
    let Some(imu_mapped_us) =
        mcu_to_companion_lower_bound_us(imu_sample_mcu_us, now_companion_us, clock_bounds)
    else {
        return Err(PolicyTickReject::StaleOrInvalidImu);
    };

    // Causal receipt upper bounds: a sample cannot be younger than its own delivery receipt.
    let Some(imu_receipt_bound_us) = telem_rx_us.checked_sub(imu_mcu_age_us) else {
        return Err(PolicyTickReject::StaleOrInvalidImu);
    };
    let mut imu_source_us = imu_mapped_us.min(imu_receipt_bound_us);

    let jt_source_us = match jt_clock {
        JointClockDomain::Mcu => {
            let Some(jt_mapped_us) =
                mcu_to_companion_lower_bound_us(jt.uptime_us, now_companion_us, clock_bounds)
            else {
                return Err(PolicyTickReject::StaleJointTelemetry);
            };
            if jt.uptime_us >= imu_sample_mcu_us {
                let imu_lag_behind_jt_us = jt.uptime_us - imu_sample_mcu_us;
                let Some(imu_from_jt_bound_us) = jt_rx_us.checked_sub(imu_lag_behind_jt_us) else {
                    return Err(PolicyTickReject::StaleOrInvalidImu);
                };
                imu_source_us = imu_source_us.min(imu_from_jt_bound_us);
            }
            let mut source_us = jt_mapped_us.min(jt_rx_us);
            if telem.uptime_us >= jt.uptime_us {
                let jt_lag_behind_telem_us = telem.uptime_us - jt.uptime_us;
                let Some(jt_from_telem_bound_us) = telem_rx_us.checked_sub(jt_lag_behind_telem_us)
                else {
                    return Err(PolicyTickReject::StaleJointTelemetry);
                };
                source_us = source_us.min(jt_from_telem_bound_us);
            }
            source_us
        }
        JointClockDomain::Companion => {
            if jt.uptime_us > jt_rx_us {
                return Err(PolicyTickReject::StaleJointTelemetry);
            }
            jt.uptime_us
        }
    };

    if scale_interval_upper_bound_us(now_companion_us - imu_source_us) > POLICY_FEEDBACK_BUDGET_US {
        return Err(PolicyTickReject::StaleOrInvalidImu);
    }
    if scale_interval_upper_bound_us(now_companion_us - jt_source_us) > POLICY_FEEDBACK_BUDGET_US {
        return Err(PolicyTickReject::StaleJointTelemetry);
    }

    let source_companion_us = imu_source_us.min(jt_source_us);
    Ok((source_companion_us, body_rates_frd))
}

/// Stateful `50 Hz` policy supervisor coordinating [`PolicyRunner`] and [`TrunkCommandHandle`].
pub struct PolicySupervisor {
    runner: PolicyRunner,
    cmd: TrunkCommandHandle,
    observed_boot_epoch: u64,
    enforce_zero_twist_deadline: bool,
}

impl PolicySupervisor {
    #[must_use]
    pub fn new(runner: PolicyRunner, cmd: TrunkCommandHandle) -> Self {
        let observed_boot_epoch = cmd.observe_state().boot_session_epoch;
        Self {
            runner,
            cmd,
            observed_boot_epoch,
            enforce_zero_twist_deadline: false,
        }
    }

    /// When enabled (single-process `--dxl-serial` `U2D2` `Walk` mode), preserves any supplied
    /// `twist_deadline_companion_us` even for zero-twist / pre-first-velocity ticks and fails
    /// closed with [`PolicyTickReject::ExpiredTwist`] at or past the deadline instead of falling
    /// back to indefinite zero-twist staging.
    pub fn set_enforce_zero_twist_deadline(&mut self, enabled: bool) {
        self.enforce_zero_twist_deadline = enabled;
    }

    #[inline]
    #[must_use]
    pub const fn runner(&self) -> &PolicyRunner {
        &self.runner
    }

    /// Resets the underlying policy runner's previous-action history (used when pausing locomotion
    /// on `CrouchSafe` / `BellyFlopPerch`, `Disarm`, or disconnect).
    pub fn reset_runner(&mut self) {
        self.runner.reset();
    }

    /// Executes one `50 Hz` policy tick with an optional direct stamped twist.
    pub fn step_tick(&mut self, twist: Option<StampedTwist>) -> PolicyTickOutcome {
        self.step_tick_with_deadline_and_post_infer_hook(twist, None, || {})
    }

    /// Executes one `50 Hz` policy tick carrying an explicit absolute companion monotonic
    /// `twist_deadline_companion_us` (used by `bblink-ipc` `Walk` mode so a nonzero twist cannot
    /// dispatch past its 300 ms deadline even across inference or TX writer stalls).
    pub fn step_tick_with_deadline(
        &mut self,
        twist: Option<StampedTwist>,
        twist_deadline_companion_us: Option<u64>,
    ) -> PolicyTickOutcome {
        self.step_tick_with_deadline_and_post_infer_hook(twist, twist_deadline_companion_us, || {})
    }

    /// Executes one policy tick, invoking `post_infer_hook` immediately after ONNX inference and
    /// before staging validation (used by tests to inject deterministic inference latency and
    /// mid-inference telemetry updates).
    pub fn step_tick_with_post_infer_hook(
        &mut self,
        twist: Option<StampedTwist>,
        post_infer_hook: impl FnOnce(),
    ) -> PolicyTickOutcome {
        self.step_tick_with_deadline_and_post_infer_hook(twist, None, post_infer_hook)
    }

    /// Executes one policy tick with an explicit absolute `twist_deadline_companion_us` and
    /// `post_infer_hook`. If a nonzero twist expires during inference (`stage_us >= deadline`),
    /// suppresses the expired nonzero output, restores `prev_action`, and immediately supplies
    /// zero-twist targets at expiry (failing closed only if sensor feedback has also expired).
    pub fn step_tick_with_deadline_and_post_infer_hook(
        &mut self,
        twist: Option<StampedTwist>,
        twist_deadline_companion_us: Option<u64>,
        post_infer_hook: impl FnOnce(),
    ) -> PolicyTickOutcome {
        let obs = self.cmd.observe_state();
        let entry_us = self.cmd.now_companion_us();
        if obs.boot_session_epoch != self.observed_boot_epoch {
            self.observed_boot_epoch = obs.boot_session_epoch;
            self.runner.reset();
            self.cmd.clear_command_mode();
        }

        let mcu_uptime_us = obs.telemetry.map(|(t, _)| t.uptime_us);
        let jt_uptime_us = obs.joint_telemetry.map(|(jt, _)| jt.uptime_us);

        let Some(orig_clock_bounds) = obs.clock_sync_bounds else {
            return self.fail_closed(
                PolicyTickReject::LinkNotHealthy,
                mcu_uptime_us,
                jt_uptime_us,
                None,
                None,
                0,
            );
        };
        if obs.health.state != LinkHealthState::Healthy
            || !obs.health.clock_locked
            || obs.health.peer_build_id.is_none()
            || obs.health.transport_closed
        {
            return self.fail_closed(
                PolicyTickReject::LinkNotHealthy,
                mcu_uptime_us,
                jt_uptime_us,
                None,
                None,
                0,
            );
        }
        let Some((telem, telem_rx_us)) = obs.telemetry else {
            return self.fail_closed(
                PolicyTickReject::MissingTelemetry,
                mcu_uptime_us,
                jt_uptime_us,
                None,
                None,
                0,
            );
        };
        let Some((jt, jt_rx_us)) = obs.joint_telemetry else {
            return self.fail_closed(
                PolicyTickReject::MissingJointTelemetry,
                mcu_uptime_us,
                jt_uptime_us,
                None,
                None,
                0,
            );
        };
        let jt_clock = obs.joint_telemetry_clock.unwrap_or(JointClockDomain::Mcu);

        let (_entry_source_us, body_rates_frd) = match validate_feedback_with_clock_at(
            entry_us,
            orig_clock_bounds,
            &telem,
            telem_rx_us,
            &jt,
            jt_rx_us,
            jt_clock,
        ) {
            Ok(v) => v,
            Err(reject) => {
                return self.fail_closed(reject, mcu_uptime_us, jt_uptime_us, None, None, 0);
            }
        };

        let (resolved_twist, mut active_twist_deadline_us) = match twist_deadline_companion_us {
            Some(dl) if entry_us >= dl => {
                if self.enforce_zero_twist_deadline {
                    return self.fail_closed(
                        PolicyTickReject::ExpiredTwist,
                        mcu_uptime_us,
                        jt_uptime_us,
                        None,
                        None,
                        0,
                    );
                }
                (CommandedTwist::ZERO, None)
            }
            dl => match resolve_twist(entry_us, twist) {
                Ok(t) => {
                    let is_zero = t == CommandedTwist::ZERO;
                    (
                        t,
                        if is_zero && !self.enforce_zero_twist_deadline {
                            None
                        } else {
                            dl
                        },
                    )
                }
                Err(reject) => {
                    return self.fail_closed(reject, mcu_uptime_us, jt_uptime_us, None, None, 0);
                }
            },
        };

        let saved_prev_action =
            active_twist_deadline_us.map(|_| self.runner.prev_action().to_vec());
        let infer_start = Instant::now();
        let step_result = self
            .runner
            .step(telem.quat_wxyz, body_rates_frd, resolved_twist, &jt);
        let mut inference_us = u32::try_from(infer_start.elapsed().as_micros()).unwrap_or(u32::MAX);

        let mut step_out = match step_result {
            Ok(out) => out,
            Err(fail) => {
                return self.fail_closed(
                    PolicyTickReject::Policy(fail.error),
                    mcu_uptime_us,
                    jt_uptime_us,
                    fail.observation.as_deref(),
                    fail.raw_action.as_deref(),
                    inference_us,
                );
            }
        };

        post_infer_hook();

        // If a twist's absolute deadline elapsed during inference, suppress the expired targets:
        // in `U2D2` `Walk` mode (`enforce_zero_twist_deadline`), fail closed (`ExpiredTwist`) so
        // the caller immediately enters `CrouchSafe` without staging stale/zero-twist targets; in
        // non-U2D2 mode, restore pre-tick `prev_action` and compute zero-twist targets at expiry.
        if let Some(dl) = active_twist_deadline_us
            && self.cmd.now_companion_us() >= dl
        {
            if self.enforce_zero_twist_deadline {
                return self.fail_closed(
                    PolicyTickReject::ExpiredTwist,
                    mcu_uptime_us,
                    jt_uptime_us,
                    Some(&step_out.observation),
                    Some(&step_out.raw_action),
                    inference_us,
                );
            }
            if let Some(saved) = saved_prev_action.as_deref() {
                self.runner.restore_prev_action(saved);
            }
            let retry_start = Instant::now();
            match self
                .runner
                .step(telem.quat_wxyz, body_rates_frd, CommandedTwist::ZERO, &jt)
            {
                Ok(zero_out) => {
                    let retry_us =
                        u32::try_from(retry_start.elapsed().as_micros()).unwrap_or(u32::MAX);
                    inference_us = inference_us.saturating_add(retry_us);
                    step_out = zero_out;
                    active_twist_deadline_us = None;
                }
                Err(fail) => {
                    return self.fail_closed(
                        PolicyTickReject::Policy(fail.error),
                        mcu_uptime_us,
                        jt_uptime_us,
                        fail.observation.as_deref(),
                        fail.raw_action.as_deref(),
                        inference_us,
                    );
                }
            }
        }

        // Re-check boot epoch, link health, and the fixed 50 ms combined feedback budget on the
        // ORIGINAL inputs at staging time (newer frames arriving during inference cannot rescue
        // stale inference inputs), AND veto staging if newer current feedback already exhibits a
        // fault (IMU read fail/staleness, invalid attitude, lost joint mask, or active joint fault).
        let stage_obs = self.cmd.observe_state();
        let stage_us = self.cmd.now_companion_us();
        if stage_obs.boot_session_epoch != obs.boot_session_epoch {
            self.observed_boot_epoch = stage_obs.boot_session_epoch;
            return self.fail_closed(
                PolicyTickReject::BootSessionChangedDuringInference,
                mcu_uptime_us,
                jt_uptime_us,
                Some(&step_out.observation),
                Some(&step_out.raw_action),
                inference_us,
            );
        }
        if stage_obs.clock_sync_bounds.is_none()
            || stage_obs.health.state != LinkHealthState::Healthy
            || !stage_obs.health.clock_locked
            || stage_obs.health.peer_build_id.is_none()
            || stage_obs.health.transport_closed
        {
            return self.fail_closed(
                PolicyTickReject::LinkNotHealthy,
                mcu_uptime_us,
                jt_uptime_us,
                Some(&step_out.observation),
                Some(&step_out.raw_action),
                inference_us,
            );
        }

        // Original inputs must remain within the 50 ms budget at staging under the entry
        // conservative clock bounds; bind wire staging to the oldest source timestamp.
        let (source_companion_us, _) = match validate_feedback_with_clock_at(
            stage_us,
            orig_clock_bounds,
            &telem,
            telem_rx_us,
            &jt,
            jt_rx_us,
            jt_clock,
        ) {
            Ok(v) => v,
            Err(reject) => {
                return self.fail_closed(
                    reject,
                    mcu_uptime_us,
                    jt_uptime_us,
                    Some(&step_out.observation),
                    Some(&step_out.raw_action),
                    inference_us,
                );
            }
        };

        // Veto staging if newer feedback already visible in `stage_obs` fails entry checks.
        let Some((cur_telem, cur_telem_rx_us)) = stage_obs.telemetry else {
            return self.fail_closed(
                PolicyTickReject::MissingTelemetry,
                mcu_uptime_us,
                jt_uptime_us,
                Some(&step_out.observation),
                Some(&step_out.raw_action),
                inference_us,
            );
        };
        let Some((cur_jt, cur_jt_rx_us)) = stage_obs.joint_telemetry else {
            return self.fail_closed(
                PolicyTickReject::MissingJointTelemetry,
                mcu_uptime_us,
                jt_uptime_us,
                Some(&step_out.observation),
                Some(&step_out.raw_action),
                inference_us,
            );
        };
        let cur_jt_clock = stage_obs
            .joint_telemetry_clock
            .unwrap_or(JointClockDomain::Mcu);
        if let Err(reject) = validate_feedback_with_clock_at(
            stage_us,
            orig_clock_bounds,
            &cur_telem,
            cur_telem_rx_us,
            &cur_jt,
            cur_jt_rx_us,
            cur_jt_clock,
        ) {
            return self.fail_closed(
                reject,
                mcu_uptime_us,
                jt_uptime_us,
                Some(&step_out.observation),
                Some(&step_out.raw_action),
                inference_us,
            );
        }
        if let Err(err) = project_gravity_flu(cur_telem.quat_wxyz)
            .and_then(|_| validate_joint_telemetry(self.runner.config(), &cur_jt))
        {
            return self.fail_closed(
                PolicyTickReject::Policy(err),
                mcu_uptime_us,
                jt_uptime_us,
                Some(&step_out.observation),
                Some(&step_out.raw_action),
                inference_us,
            );
        }

        // Stage with the exact `stage_us` timestamp validated above so wire `source_age_us`
        // equals the skew-scaled `stage_us - source_companion_us` already bounded to 50,000 us,
        // and carry any nonzero twist deadline into guarded trunk dispatch so a writer stall
        // past expiry never transmits expired nonzero targets. A deadline-bounded target that
        // the trunk writer drops or aborts is treated as a lost frame (`R3`): PolicySupervisor
        // does not read delivery state and keeps the action history it computed.
        if !self.cmd.stage_command_with_deadline(
            stage_us,
            source_companion_us,
            Some(obs.boot_session_epoch),
            active_twist_deadline_us,
            CompanionMode::LeggedJointTargets(step_out.targets),
        ) {
            return self.fail_closed(
                PolicyTickReject::StagingRejected,
                mcu_uptime_us,
                jt_uptime_us,
                Some(&step_out.observation),
                Some(&step_out.raw_action),
                inference_us,
            );
        }

        self.publish_tap_applied(mcu_uptime_us, jt_uptime_us, &step_out, inference_us);
        PolicyTickOutcome::Applied {
            output: Box::new(step_out),
            source_companion_us,
            inference_us,
        }
    }

    fn fail_closed(
        &mut self,
        reject: PolicyTickReject,
        mcu_uptime_us: Option<u64>,
        jt_uptime_us: Option<u64>,
        observation: Option<&PolicyObservation>,
        raw_action: Option<&[f32]>,
        inference_us: u32,
    ) -> PolicyTickOutcome {
        self.runner.reset();
        self.cmd.clear_command_mode();
        let active_mask = self.runner.config().active_mask;
        let reason = reject.tag();
        self.cmd.publish_policy_observation(|tick_us, offset| {
            obs_to_tap(
                tick_us,
                offset,
                mcu_uptime_us,
                jt_uptime_us,
                active_mask,
                observation,
                Some(reason.to_string()),
            )
        });
        self.cmd
            .publish_policy_action(|tick_us, offset| PolicyActionTap {
                tick_companion_us: tick_us,
                clock_offset_us: offset,
                active_mask,
                raw_action: raw_action.map(|slice| slice.iter().copied().map(finite_opt).collect()),
                clamped_action: None,
                q_target_rad: None,
                inference_us,
                applied: false,
                reject_reason: Some(reason.to_string()),
            });
        PolicyTickOutcome::Rejected(reject)
    }

    fn publish_tap_applied(
        &self,
        mcu_uptime_us: Option<u64>,
        jt_uptime_us: Option<u64>,
        out: &PolicyStepOutput,
        inference_us: u32,
    ) {
        let active_mask = self.runner.config().active_mask;
        self.cmd.publish_policy_observation(|tick_us, offset| {
            obs_to_tap(
                tick_us,
                offset,
                mcu_uptime_us,
                jt_uptime_us,
                active_mask,
                Some(&out.observation),
                None,
            )
        });
        self.cmd
            .publish_policy_action(|tick_us, offset| PolicyActionTap {
                tick_companion_us: tick_us,
                clock_offset_us: offset,
                active_mask,
                raw_action: Some(out.raw_action.iter().copied().map(finite_opt).collect()),
                clamped_action: Some(out.clamped_action.iter().copied().map(finite_opt).collect()),
                q_target_rad: Some(out.q_target_rad.map(finite_opt)),
                inference_us,
                applied: true,
                reject_reason: None,
            });
    }
}

fn obs_to_tap(
    tick_companion_us: u64,
    clock_offset_us: Option<i64>,
    mcu_telemetry_uptime_us: Option<u64>,
    joint_telemetry_uptime_us: Option<u64>,
    active_mask: u16,
    obs: Option<&PolicyObservation>,
    reject_reason: Option<String>,
) -> PolicyObservationTap {
    match obs {
        Some(o) => PolicyObservationTap {
            tick_companion_us,
            clock_offset_us,
            mcu_telemetry_uptime_us,
            joint_telemetry_uptime_us,
            active_mask,
            gravity_flu: Some(o.gravity_flu.map(finite_opt)),
            body_rates_flu: Some(o.body_rates_flu.map(finite_opt)),
            twist_flu: Some(o.twist_flu.map(finite_opt)),
            q_delta_rad: Some(o.q_delta_rad.iter().copied().map(finite_opt).collect()),
            dq_rad_s: Some(o.dq_rad_s.iter().copied().map(finite_opt).collect()),
            prev_action: Some(o.prev_action.iter().copied().map(finite_opt).collect()),
            flat: Some(o.flat.iter().copied().map(finite_opt).collect()),
            reject_reason,
        },
        None => PolicyObservationTap {
            tick_companion_us,
            clock_offset_us,
            mcu_telemetry_uptime_us,
            joint_telemetry_uptime_us,
            active_mask,
            gravity_flu: None,
            body_rates_flu: None,
            twist_flu: None,
            q_delta_rad: None,
            dq_rad_s: None,
            prev_action: None,
            flat: None,
            reject_reason,
        },
    }
}

/// Running `bbnav trunk --policy-onnx ... --policy-config ...` background `50 Hz` task handle.
pub struct TrunkPolicyTask {
    stop: watch::Sender<bool>,
    task: JoinHandle<()>,
}

impl TrunkPolicyTask {
    /// Signals the `50 Hz` policy task to stop, clears any staged command, and awaits shutdown.
    pub async fn stop(self) {
        let _ = self.stop.send(true);
        let _ = self.task.await;
    }
}

/// Validates and loads the ONNX model and JSON configuration from disk, then spawns the `50 Hz`
/// policy supervisor task bound to `handle`. Returns `Err(PolicyLoadError)` before spawning if
/// either file is missing, malformed, or shape-mismatched (allowing callers like `run_trunk_session`
/// to abort before creating `.mcap` recordings).
pub fn start_trunk_policy(
    onnx_path: &Path,
    config_path: &Path,
    handle: &CompanionTrunkHandle,
) -> Result<TrunkPolicyTask, PolicyLoadError> {
    let config = PolicyConfig::from_json_path(config_path)?;
    let runner = PolicyRunner::from_onnx_path(onnx_path, config)?;
    let cmd = handle.command_handle();
    let mut supervisor = PolicySupervisor::new(runner, cmd.clone());
    let (stop_tx, mut stop_rx) = watch::channel(false);
    let task = tokio::spawn(async move {
        let mut ticker = tokio::time::interval(Duration::from_micros(POLICY_PERIOD_US));
        ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);
        loop {
            tokio::select! {
                biased;
                res = stop_rx.changed() => {
                    if res.is_err() || *stop_rx.borrow_and_update() {
                        break;
                    }
                }
                _ = ticker.tick() => {
                    let _ = supervisor.step_tick(None);
                }
            }
        }
        cmd.clear_command_mode();
    });
    Ok(TrunkPolicyTask {
        stop: stop_tx,
        task,
    })
}

/// Convenience helper for verifying `MAX_JOINTS` constant parity in downstream callers.
pub const POLICY_MAX_JOINTS: usize = MAX_JOINTS;
