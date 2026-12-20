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
    PolicyStepOutput,
};
use bbwire::{
    CompanionMode, ImuTelemetry, JointTelemetry, MAX_JOINTS, McuTelemetry, ParamLoadStatus,
    VehicleDomain,
};
use tokio::sync::watch;
use tokio::task::JoinHandle;
use tokio::time::MissedTickBehavior;

use crate::trunk::{
    CompanionTrunkHandle, LinkHealthState, PolicyActionTap, PolicyObservationTap,
    TrunkCommandHandle,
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

/// Validates domain, IMU readiness (`latest_read_ok` + `McuTelemetry::fresh_body_rates`), and the
/// fixed `50 ms` combined feedback budget (MCU sample age + elapsed time since receipt + joint
/// sample time against the same clock) at `now_companion_us`.
///
/// Returns `(source_companion_us, body_rates_frd)` where `source_companion_us` anchors staging to
/// the oldest sensor observation's companion-domain time.
pub fn validate_feedback_at(
    now_companion_us: u64,
    telem: &McuTelemetry,
    telem_rx_us: u64,
    jt: &JointTelemetry,
    jt_rx_us: u64,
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
    let Some(telem_rx_elapsed_us) = now_companion_us.checked_sub(telem_rx_us) else {
        return Err(PolicyTickReject::StaleOrInvalidImu);
    };
    let Some(jt_rx_elapsed_us) = now_companion_us.checked_sub(jt_rx_us) else {
        return Err(PolicyTickReject::StaleJointTelemetry);
    };
    let Some(imu_combined_age_us) = imu_mcu_age_us.checked_add(telem_rx_elapsed_us) else {
        return Err(PolicyTickReject::StaleOrInvalidImu);
    };
    if imu_combined_age_us > POLICY_FEEDBACK_BUDGET_US {
        return Err(PolicyTickReject::StaleOrInvalidImu);
    }
    if jt_rx_elapsed_us > POLICY_FEEDBACK_BUDGET_US {
        return Err(PolicyTickReject::StaleJointTelemetry);
    }
    let jt_combined_age_us = telem
        .uptime_us
        .saturating_sub(jt.uptime_us)
        .saturating_add(telem_rx_elapsed_us);
    if jt_combined_age_us > POLICY_FEEDBACK_BUDGET_US {
        return Err(PolicyTickReject::StaleJointTelemetry);
    }
    let imu_vs_jt_age_us = jt
        .uptime_us
        .saturating_sub(telem.uptime_us)
        .saturating_add(imu_mcu_age_us)
        .saturating_add(jt_rx_elapsed_us);
    if imu_vs_jt_age_us > POLICY_FEEDBACK_BUDGET_US {
        return Err(PolicyTickReject::StaleOrInvalidImu);
    }

    let imu_source_us = telem_rx_us.saturating_sub(imu_mcu_age_us);
    let jt_source_us =
        jt_rx_us.min(telem_rx_us.saturating_sub(telem.uptime_us.saturating_sub(jt.uptime_us)));
    let source_companion_us = imu_source_us.min(jt_source_us);
    Ok((source_companion_us, body_rates_frd))
}

/// Stateful `50 Hz` policy supervisor coordinating [`PolicyRunner`] and [`TrunkCommandHandle`].
pub struct PolicySupervisor {
    runner: PolicyRunner,
    cmd: TrunkCommandHandle,
    observed_boot_epoch: u64,
}

impl PolicySupervisor {
    #[must_use]
    pub fn new(runner: PolicyRunner, cmd: TrunkCommandHandle) -> Self {
        let observed_boot_epoch = cmd.observe_state().boot_session_epoch;
        Self {
            runner,
            cmd,
            observed_boot_epoch,
        }
    }

    #[inline]
    #[must_use]
    pub const fn runner(&self) -> &PolicyRunner {
        &self.runner
    }

    /// Executes one `50 Hz` policy tick with an optional direct stamped twist.
    pub fn step_tick(&mut self, twist: Option<StampedTwist>) -> PolicyTickOutcome {
        self.step_tick_with_post_infer_hook(twist, || {})
    }

    /// Executes one policy tick, invoking `post_infer_hook` immediately after ONNX inference and
    /// before staging validation (used by tests to inject deterministic inference latency and
    /// mid-inference telemetry updates).
    pub fn step_tick_with_post_infer_hook(
        &mut self,
        twist: Option<StampedTwist>,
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

        if obs.health.state != LinkHealthState::Healthy
            || !obs.health.clock_locked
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

        let (source_companion_us, body_rates_frd) =
            match validate_feedback_at(entry_us, &telem, telem_rx_us, &jt, jt_rx_us) {
                Ok(v) => v,
                Err(reject) => {
                    return self.fail_closed(reject, mcu_uptime_us, jt_uptime_us, None, None, 0);
                }
            };

        let resolved_twist = match resolve_twist(entry_us, twist) {
            Ok(t) => t,
            Err(reject) => {
                return self.fail_closed(reject, mcu_uptime_us, jt_uptime_us, None, None, 0);
            }
        };

        let infer_start = Instant::now();
        let step_result = self
            .runner
            .step(telem.quat_wxyz, body_rates_frd, resolved_twist, &jt);
        let inference_us = u32::try_from(infer_start.elapsed().as_micros()).unwrap_or(u32::MAX);

        let step_out = match step_result {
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

        // Re-check boot epoch, link health, and the fixed 50 ms combined feedback budget on the
        // ORIGINAL inputs at staging time (newer frames arriving during inference cannot rescue
        // stale inference inputs).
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
        if stage_obs.health.state != LinkHealthState::Healthy
            || !stage_obs.health.clock_locked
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
        if let Some((latest_telem, _)) = stage_obs.telemetry
            && (latest_telem.param_status != ParamLoadStatus::Loaded
                || !is_legged_domain(latest_telem.domain))
        {
            return self.fail_closed(
                PolicyTickReject::NonLeggedOrUnloadedDomain,
                mcu_uptime_us,
                jt_uptime_us,
                Some(&step_out.observation),
                Some(&step_out.raw_action),
                inference_us,
            );
        }
        if let Err(reject) = validate_feedback_at(stage_us, &telem, telem_rx_us, &jt, jt_rx_us) {
            return self.fail_closed(
                reject,
                mcu_uptime_us,
                jt_uptime_us,
                Some(&step_out.observation),
                Some(&step_out.raw_action),
                inference_us,
            );
        }

        let staged = self.cmd.set_command_mode_for_boot(
            obs.boot_session_epoch,
            source_companion_us,
            CompanionMode::LeggedJointTargets(step_out.targets),
        );
        if !staged {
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
