// SPDX-License-Identifier: Apache-2.0 OR MIT

//! The MCU's per-tick `CommandMux` input step, shared by `firmware/bbpilot` and `bbsim` so the
//! simulator runs the same input ordering as the board.

use bbwire::CompanionCommand;

use crate::legged::{
    JointBusTelemetry, LeggedPostureSupervisor, LeggedSupervisorOutput, step_legged_reflex_inner,
};
use crate::mux::{CommandMux, CrsfInput, MuxOutput, NetworkArmReject, NetworkArmRequest};

/// Combined per-tick output of [`step_inputs_with_legged`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReflexStepOutput {
    /// Post-supervisor multiplexer output (`mux_out.armed == mux.is_armed()` always holds).
    pub mux_out: MuxOutput,
    /// Preliminary pre-supervisor outcome of `CommandMux::request_network_arm_at`, if a one-shot
    /// network arm request ran on this tick. A same-tick post-mux legged supervisor fault (such as
    /// unmeasured/low `vbus_mv` or domain mismatch) can still disarm `mux_out` immediately after
    /// `Some(Ok(()))`, yielding `mux_out.armed == false` and `FaultLatchedTorqueOff`.
    pub arm_outcome: Option<Result<(), NetworkArmReject>>,
    pub legged: Option<LeggedSupervisorOutput>,
}

/// Feeds one tick's inputs into `mux` and steps it once at `now_us`.
///
/// Order: every pending RC snapshot in arrival order (an intermediate `link_quality == 0`
/// disconnect must reach the mux before a recovered frame), then at most one companion command
/// (the newest received since the previous step), then at most one one-shot [`NetworkArmRequest`]
/// via [`CommandMux::request_network_arm`], then [`CommandMux::step`].
///
/// A rejected arm request never changes arming state: a disarmed vehicle remains off absent
/// independent RC arming, and `AlreadyArmed` never cuts propulsion.
pub fn step_inputs(
    mux: &mut CommandMux,
    rc: impl IntoIterator<Item = CrsfInput>,
    latest_cmd: Option<(u64, CompanionCommand)>,
    latest_arm: Option<(u64, NetworkArmRequest)>,
    now_us: u64,
) -> (MuxOutput, Option<Result<(), NetworkArmReject>>) {
    for snapshot in rc {
        mux.update_crsf(snapshot);
    }
    if let Some((rx_us, cmd)) = latest_cmd {
        mux.update_companion_command(rx_us, cmd);
    }
    let arm_outcome = latest_arm.map(|(rx_us, req)| mux.request_network_arm_at(rx_us, now_us, req));
    (mux.step(now_us), arm_outcome)
}

/// Shared 4-step MCU input ordering plus post-mux [`LeggedPostureSupervisor`] reconciliation used
/// identically by `firmware/bbpilot` (1 kHz ticks and RC wakeups) and `bbsim::VirtualReflexNode`.
///
/// When `legged` is `Some((supervisor, telemetry))`, runs the single-owner legged posture
/// supervisor and applies both `request_mux_disarm` (T2/T4/T5/domain-mismatch) and effective
/// `10 s` idle auto-disarm BEFORE returning [`ReflexStepOutput`]. When `legged` is `None` and
/// `mux.domain()` is `Biped` or `Quadruped`, fails closed by disarming `mux` rather than running
/// a bare armed legged multiplexer without a posture supervisor.
pub fn step_inputs_with_legged(
    mux: &mut CommandMux,
    rc: impl IntoIterator<Item = CrsfInput>,
    latest_cmd: Option<(u64, CompanionCommand)>,
    latest_arm: Option<(u64, NetworkArmRequest)>,
    legged: Option<(&mut LeggedPostureSupervisor, &JointBusTelemetry)>,
    now_us: u64,
) -> ReflexStepOutput {
    for snapshot in rc {
        mux.update_crsf(snapshot);
    }
    if let Some((rx_us, cmd)) = latest_cmd {
        mux.update_companion_command(rx_us, cmd);
    }
    let arm_outcome = latest_arm.map(|(rx_us, req)| mux.request_network_arm_at(rx_us, now_us, req));
    match legged {
        Some((supervisor, telemetry)) => {
            let (mux_out, supervisor_out) =
                step_legged_reflex_inner(mux, supervisor, telemetry, now_us);
            ReflexStepOutput {
                mux_out,
                arm_outcome,
                legged: Some(supervisor_out),
            }
        }
        None => {
            let mut mux_out = mux.step(now_us);
            if matches!(
                mux.domain(),
                Some(bbwire::VehicleDomain::Biped | bbwire::VehicleDomain::Quadruped)
            ) && mux.is_armed()
            {
                mux.note_legged_crouch_disarm();
                mux_out = mux.disarmed_fault_output();
            }
            ReflexStepOutput {
                mux_out,
                arm_outcome,
                legged: None,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mux::{FailsafeAction, MuxCommand};
    use bbwire::{CompanionMode, ControlAuthority};

    fn rc(t_us: u64, lq: u8, arm: bool, override_on: bool, throttle: f32) -> CrsfInput {
        CrsfInput {
            last_frame_us: t_us,
            last_link_stats_us: t_us,
            link_stats_timeout: crate::mux::RcLinkStatsTimeout::Standard150Ms,
            link_quality: lq,
            arm_switch_active: arm,
            override_switch_active: override_on,
            aux_posture_stand: false,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            throttle_norm: throttle,
        }
    }

    /// Arms a quadcopter on RC and holds `0.5` throttle past the `500 ms` launch dwell, so a later
    /// RC loss runs the post-launch failsafe instead of the pre-launch disarm.
    fn launched_quad() -> (CommandMux, u64) {
        let mut mux = CommandMux::new();
        let mut t = 100_000;
        let _ = step_inputs(&mut mux, [rc(t, 99, false, true, 0.0)], None, None, t);
        t += 10_000;
        let _ = step_inputs(&mut mux, [rc(t, 99, true, true, 0.0)], None, None, t);
        for _ in 0..70 {
            t += 10_000;
            let _ = step_inputs(&mut mux, [rc(t, 99, true, true, 0.5)], None, None, t);
        }
        (mux, t)
    }

    // spec: crsf-mux / Shared MCU per-tick input ordering for firmware and SITL
    #[test]
    fn rc_snapshots_apply_in_arrival_order_before_the_step() {
        // Disconnect then recovery in one tick: an airborne quad with override on returns to
        // direct RC control (ARCHITECTURE §5, #31).
        let (mut mux, t) = launched_quad();
        assert!(mux.is_armed());
        let t = t + 1_000;
        let (out, arm_res) = step_inputs(
            &mut mux,
            [rc(t, 0, true, true, 0.5), rc(t, 99, true, true, 0.5)],
            None,
            None,
            t,
        );
        assert_eq!(arm_res, None);
        assert_eq!(out.authority(), ControlAuthority::DirectCrsfOverride);
        assert!(out.armed);

        // The same two snapshots in the opposite order leave the link lost: post-launch failsafe.
        let (mut mux, t) = launched_quad();
        let t = t + 1_000;
        let (out, _) = step_inputs(
            &mut mux,
            [rc(t, 99, true, true, 0.5), rc(t, 0, true, true, 0.5)],
            None,
            None,
            t,
        );
        assert_eq!(
            out.command,
            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
        );
    }

    // spec: crsf-mux / Shared MCU per-tick input ordering for firmware and SITL
    #[test]
    fn the_command_is_applied_before_the_step_that_judges_it() {
        // A fresh teleop command with RC override off gives the companion authority on the same
        // tick; if it were applied after the step, this tick would still show no companion.
        let mut mux = CommandMux::new();
        let t = 100_000;
        let _ = step_inputs(&mut mux, [rc(t, 99, false, false, 0.0)], None, None, t);
        let cmd = CompanionCommand {
            seq: 1,
            mcu_session_nonce: 1,
            producer_mcu_us: t + 1_000,
            source_age_us: 0,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 1.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        };
        let (out, _) = step_inputs(&mut mux, [], Some((t + 1_000, cmd)), None, t + 1_000);
        assert_eq!(out.authority(), ControlAuthority::CompanionTeleop);
    }

    // spec: crsf-mux / Neutral companion setpoint gate on RC-switch arming without override
    // spec: crsf-mux / Shared MCU per-tick input ordering for firmware and SITL
    #[test]
    fn pending_non_neutral_or_stale_companion_command_on_rc_arm_step_disarms_and_requires_switch_cycle()
     {
        use crate::mixer::{BodyFeedback, DomainMixOutput, DomainWrench, mix_safe_envelope};
        use bbwire::VehicleDomain;

        let expected_disarmed = DomainMixOutput {
            armed: false,
            wrench: DomainWrench {
                throttle_or_surge_norm: 0.0,
                roll_torque_norm: 0.0,
                pitch_torque_norm: 0.0,
                yaw_or_steer_norm: 0.0,
            },
            actuators: [0.0; 9],
        };
        let expected_armed_idle = DomainMixOutput {
            armed: true,
            wrench: DomainWrench {
                throttle_or_surge_norm: 0.0,
                roll_torque_norm: 0.0,
                pitch_torque_norm: 0.0,
                yaw_or_steer_norm: 0.0,
            },
            actuators: [0.0; 9],
        };
        let cmd = |seq: u32, producer_mcu_us: u64, source_age_us: u64, mode: CompanionMode| {
            CompanionCommand {
                seq,
                mcu_session_nonce: 1,
                producer_mcu_us,
                source_age_us,
                mode,
            }
        };

        let pending_reject_cases = [
            (
                "pending AutonomousVelocity (3, 0, -2, 0)",
                cmd(
                    2,
                    29_800,
                    0,
                    CompanionMode::AutonomousVelocity {
                        vx_m_s: 3.0,
                        vy_m_s: 0.0,
                        vz_m_s: -2.0,
                        yaw_rate_rad_s: 0.0,
                    },
                ),
            ),
            (
                "pending TeleopVelocity (3, 0, -2, 0)",
                cmd(
                    2,
                    29_800,
                    0,
                    CompanionMode::TeleopVelocity {
                        vx_m_s: 3.0,
                        vy_m_s: 0.0,
                        vz_m_s: -2.0,
                        yaw_rate_rad_s: 0.0,
                    },
                ),
            ),
            (
                "pending TeleopVelocity(ZERO) with source_age_us = 200_001",
                cmd(
                    2,
                    29_800,
                    200_001,
                    CompanionMode::TeleopVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                ),
            ),
        ];

        for domain in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            for (label, pending_cmd) in pending_reject_cases {
                let mut mux = CommandMux::for_domain(domain);
                // Idle RC low + override off + neutral HoldPosition at 10_000 us, stepped through 29_000 us.
                let (init, _) = step_inputs(
                    &mut mux,
                    [rc(10_000, 99, false, false, 0.0)],
                    Some((10_000, cmd(1, 10_000, 0, CompanionMode::HoldPosition))),
                    None,
                    10_000,
                );
                assert!(!init.armed);
                let (pre, _) = step_inputs(&mut mux, [], None, None, 29_000);
                assert!(!pre.armed && mux.seen_clean_disarm());

                // At 30_000 us: RC high (29_900, override off) arrives before pending companion
                // command (rx_us = 29_800, producer_mcu_us = 29_800) inside step_inputs.
                let (arm_step, _) = step_inputs(
                    &mut mux,
                    [rc(29_900, 99, true, false, 0.0)],
                    Some((29_800, pending_cmd)),
                    None,
                    30_000,
                );
                assert!(
                    !arm_step.armed && !mux.seen_clean_disarm(),
                    "{domain:?} {label}: must disarm and clear clean-disarm latch on arming step"
                );
                assert_eq!(
                    mix_safe_envelope(
                        domain,
                        &arm_step.safe_envelope(),
                        BodyFeedback::level_at_rest()
                    ),
                    expected_disarmed,
                    "{domain:?} {label}: arming step must emit literal zero disarmed output"
                );

                // Held-high refusal: companion returning to fresh HoldPosition while RC arm switch
                // stays high must NOT auto-arm.
                let (held_high, _) = step_inputs(
                    &mut mux,
                    [rc(31_000, 99, true, false, 0.0)],
                    Some((31_000, cmd(3, 31_000, 0, CompanionMode::HoldPosition))),
                    None,
                    31_000,
                );
                assert!(!held_high.armed && !mux.seen_clean_disarm());
                assert_eq!(
                    mix_safe_envelope(
                        domain,
                        &held_high.safe_envelope(),
                        BodyFeedback::level_at_rest()
                    ),
                    expected_disarmed
                );

                // Clean switch-cycle retry (arm low -> arm high) against fresh HoldPosition arms at idle.
                let (disarm_cycle, _) = step_inputs(
                    &mut mux,
                    [rc(32_000, 99, false, false, 0.0)],
                    Some((32_000, cmd(4, 32_000, 0, CompanionMode::HoldPosition))),
                    None,
                    32_000,
                );
                assert!(!disarm_cycle.armed && mux.seen_clean_disarm());

                let (clean_arm, _) = step_inputs(
                    &mut mux,
                    [rc(33_000, 99, true, false, 0.0)],
                    Some((33_000, cmd(5, 33_000, 0, CompanionMode::HoldPosition))),
                    None,
                    33_000,
                );
                assert!(clean_arm.armed && !clean_arm.has_launched);
                assert_eq!(
                    mix_safe_envelope(
                        domain,
                        &clean_arm.safe_envelope(),
                        BodyFeedback::level_at_rest()
                    ),
                    expected_armed_idle
                );

                // Ordinary post-arm motion on the NEXT step executes normally (first-step check consumed).
                let (post_arm, _) = step_inputs(
                    &mut mux,
                    [rc(34_000, 99, true, false, 0.0)],
                    Some((
                        34_000,
                        cmd(
                            6,
                            34_000,
                            0,
                            CompanionMode::AutonomousVelocity {
                                vx_m_s: 3.0,
                                vy_m_s: 0.0,
                                vz_m_s: -2.0,
                                yaw_rate_rad_s: 0.0,
                            },
                        ),
                    )),
                    None,
                    34_000,
                );
                assert!(post_arm.armed);
                let post_mix = mix_safe_envelope(
                    domain,
                    &post_arm.safe_envelope(),
                    BodyFeedback::level_at_rest(),
                );
                assert!(post_mix.armed && post_mix.wrench.throttle_or_surge_norm > 0.5);
            }

            // Override-on arming with a pending non-neutral companion command stays armed in P1,
            // and releasing override on a later step hands over cleanly to P3.
            let mut ovr_mux = CommandMux::for_domain(domain);
            let _ = step_inputs(
                &mut ovr_mux,
                [rc(10_000, 99, false, true, 0.0)],
                Some((10_000, cmd(1, 10_000, 0, CompanionMode::HoldPosition))),
                None,
                10_000,
            );
            let (ovr_arm, _) = step_inputs(
                &mut ovr_mux,
                [rc(29_900, 99, true, true, 0.0)],
                Some((
                    29_800,
                    cmd(
                        2,
                        29_800,
                        0,
                        CompanionMode::AutonomousVelocity {
                            vx_m_s: 3.0,
                            vy_m_s: 0.0,
                            vz_m_s: -2.0,
                            yaw_rate_rad_s: 0.0,
                        },
                    ),
                )),
                None,
                30_000,
            );
            assert!(ovr_arm.armed);
            assert_eq!(ovr_arm.authority(), ControlAuthority::DirectCrsfOverride);

            let (handover, _) = step_inputs(
                &mut ovr_mux,
                [rc(31_000, 99, true, false, 0.0)],
                None,
                None,
                31_000,
            );
            assert!(handover.armed);
            assert_eq!(handover.authority(), ControlAuthority::CompanionAutonomous);
        }
    }

    // spec: crsf-mux / Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
    #[test]
    fn step_inputs_enforces_4_step_order_preconditions_and_already_armed_propulsion_preservation() {
        use crate::mixer::{BodyFeedback, DomainMixOutput, mix_safe_envelope};
        use crate::param::{BootParamState, BootParamStatus, ParamBlock, RcPolicy};
        use bbwire::VehicleDomain;

        let mk_cmd = |seq: u32, t: u64, mode: CompanionMode| CompanionCommand {
            seq,
            mcu_session_nonce: 1,
            producer_mcu_us: t,
            source_age_us: 0,
            mode,
        };
        let mk_arm = |seq: u32, ts: u64, clock_locked: bool, stationary: bool| NetworkArmRequest {
            seq,
            timestamp_us: ts,
            clock_locked,
            vehicle_stationary: stationary,
        };

        // 1. ParamsNotLoaded and RcPolicyRequired fail closed, while Biped/Quadruped activate
        //    RcPolicy::Optional network arming subject to every #31 precondition and active RC override veto.
        let mut unloaded = CommandMux::from_boot_params(&BootParamState {
            active_params: ParamBlock::default(),
            actuator_config: crate::actuator::ActuatorConfig::all_zero_safe(),
            status: BootParamStatus::CorruptUnrecovered,
        });
        let (out, res) = step_inputs(
            &mut unloaded,
            [],
            None,
            Some((10_000, mk_arm(1, 10_000, true, true))),
            10_000,
        );
        assert_eq!(res, Some(Err(NetworkArmReject::ParamsNotLoaded)));
        assert!(!out.armed);

        for legged in [VehicleDomain::Biped, VehicleDomain::Quadruped] {
            let mut m = CommandMux::with_rc_policy(legged, RcPolicy::Optional);
            // Missing companion heartbeat fails closed before arming.
            let (out, res) = step_inputs(
                &mut m,
                [],
                None,
                Some((10_000, mk_arm(1, 10_000, true, true))),
                10_000,
            );
            assert_eq!(
                res,
                Some(Err(NetworkArmReject::CompanionUnhealthyOrUnlocked))
            );
            assert!(!out.armed);

            // Prior Disarmed + neutral BellyFlopPerch: active RC override (even centered) vetoes,
            // then without active override all #31 preconditions arm cleanly.
            let _ = step_inputs(
                &mut m,
                [],
                Some((20_000, mk_cmd(1, 20_000, CompanionMode::Disarmed))),
                None,
                20_000,
            );
            let (ovr_out, ovr_res) = step_inputs(
                &mut m,
                [rc(30_000, 99, true, true, 0.0)],
                Some((30_000, mk_cmd(2, 30_000, CompanionMode::BellyFlopPerch))),
                Some((30_000, mk_arm(2, 30_000, true, true))),
                30_000,
            );
            assert_eq!(ovr_res, Some(Err(NetworkArmReject::SetpointNotNeutral)));
            assert!(!ovr_out.armed);

            let (arm_out, arm_res) = step_inputs(
                &mut m,
                [rc(40_000, 99, true, false, 0.0)],
                Some((40_000, mk_cmd(3, 40_000, CompanionMode::BellyFlopPerch))),
                Some((40_000, mk_arm(3, 40_000, true, true))),
                40_000,
            );
            assert_eq!(arm_res, Some(Ok(())));
            assert!(arm_out.armed);
        }

        let mut rc_req = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Required);
        let (out, res) = step_inputs(
            &mut rc_req,
            [],
            None,
            Some((10_000, mk_arm(1, 10_000, true, true))),
            10_000,
        );
        assert_eq!(res, Some(Err(NetworkArmReject::RcPolicyRequired)));
        assert!(!out.armed);

        // 2. Same-tick ordering on RcPolicy::Optional:
        //    - RC arm-low veto applied BEFORE ArmRequest blocks arming.
        let mut mux = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        let _ = step_inputs(
            &mut mux,
            [],
            Some((10_000, mk_cmd(1, 10_000, CompanionMode::Disarmed))),
            None,
            10_000,
        );
        let (veto_out, veto_res) = step_inputs(
            &mut mux,
            [rc(20_000, 99, false, false, 0.0)],
            Some((20_000, mk_cmd(2, 20_000, CompanionMode::HoldPosition))),
            Some((20_000, mk_arm(1, 20_000, true, true))),
            20_000,
        );
        assert_eq!(veto_res, Some(Err(NetworkArmReject::RcSwitchVeto)));
        assert!(!veto_out.armed);
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Quadcopter,
                &veto_out.safe_envelope(),
                BodyFeedback::level_at_rest()
            ),
            DomainMixOutput::disarmed()
        );

        //    - Same-tick non-neutral CompanionCommand applied BEFORE ArmRequest blocks arming.
        let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
        let _ = step_inputs(
            &mut mux,
            [],
            Some((10_000, mk_cmd(1, 10_000, CompanionMode::Disarmed))),
            None,
            10_000,
        );
        let _ = step_inputs(
            &mut mux,
            [],
            Some((15_000, mk_cmd(2, 15_000, CompanionMode::HoldPosition))),
            None,
            15_000,
        );
        let (non_neut_out, non_neut_res) = step_inputs(
            &mut mux,
            [],
            Some((
                20_000,
                mk_cmd(
                    3,
                    20_000,
                    CompanionMode::AutonomousVelocity {
                        vx_m_s: 2.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                ),
            )),
            Some((20_000, mk_arm(1, 20_000, true, true))),
            20_000,
        );
        assert_eq!(
            non_neut_res,
            Some(Err(NetworkArmReject::SetpointNotNeutral))
        );
        assert!(!non_neut_out.armed);
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Rover,
                &non_neut_out.safe_envelope(),
                BodyFeedback::level_at_rest()
            ),
            DomainMixOutput::disarmed()
        );

        //    - Missing prior Disarmed, unlocked clock, not stationary, #88 +2_001 us future stamp,
        //      replay seq all fail closed without arming.
        let mut mux = CommandMux::with_rc_policy(VehicleDomain::SurfaceBoat, RcPolicy::Optional);
        let (out, res) = step_inputs(
            &mut mux,
            [],
            Some((10_000, mk_cmd(1, 10_000, CompanionMode::HoldPosition))),
            Some((10_000, mk_arm(1, 10_000, true, true))),
            10_000,
        );
        assert_eq!(res, Some(Err(NetworkArmReject::MissingPriorDisarmCommand)));
        assert!(!out.armed);

        let _ = step_inputs(
            &mut mux,
            [],
            Some((20_000, mk_cmd(2, 20_000, CompanionMode::Disarmed))),
            None,
            20_000,
        );
        let (out, res) = step_inputs(
            &mut mux,
            [],
            Some((30_000, mk_cmd(3, 30_000, CompanionMode::HoldPosition))),
            Some((30_000, mk_arm(2, 30_000, false, true))),
            30_000,
        );
        assert_eq!(
            res,
            Some(Err(NetworkArmReject::CompanionUnhealthyOrUnlocked))
        );
        assert!(!out.armed);

        let (out, res) = step_inputs(
            &mut mux,
            [],
            Some((40_000, mk_cmd(4, 40_000, CompanionMode::HoldPosition))),
            Some((40_000, mk_arm(3, 40_000, true, false))),
            40_000,
        );
        assert_eq!(res, Some(Err(NetworkArmReject::VehicleNotStationary)));
        assert!(!out.armed);

        let (out, res) = step_inputs(
            &mut mux,
            [],
            Some((50_000, mk_cmd(5, 50_000, CompanionMode::HoldPosition))),
            Some((50_000, mk_arm(4, 52_001, true, true))),
            50_000,
        );
        assert_eq!(res, Some(Err(NetworkArmReject::ReplayOrStaleRequest)));
        assert!(!out.armed);

        // Replay of seq 4 fails closed.
        let (out, res) = step_inputs(
            &mut mux,
            [],
            Some((55_000, mk_cmd(6, 55_000, CompanionMode::HoldPosition))),
            Some((55_000, mk_arm(4, 55_000, true, true))),
            55_000,
        );
        assert_eq!(res, Some(Err(NetworkArmReject::ReplayOrStaleRequest)));
        assert!(!out.armed);

        // Exact +2_000 us future tolerance arms cleanly into idle (0.0 actuators).
        let (armed_out, armed_res) = step_inputs(
            &mut mux,
            [],
            Some((60_000, mk_cmd(7, 60_000, CompanionMode::HoldPosition))),
            Some((60_000, mk_arm(5, 62_000, true, true))),
            60_000,
        );
        assert_eq!(armed_res, Some(Ok(())));
        assert!(armed_out.armed && !armed_out.has_launched);
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::SurfaceBoat,
                &armed_out.safe_envelope(),
                BodyFeedback::level_at_rest()
            ),
            DomainMixOutput::armed_idle()
        );

        // 3. AlreadyArmed in flight / motion NEVER cuts propulsion!
        let mut t = 70_000u64;
        let mut seq = 8u32;
        for _ in 0..60 {
            let _ = step_inputs(
                &mut mux,
                [],
                Some((
                    t,
                    mk_cmd(
                        seq,
                        t,
                        CompanionMode::AutonomousVelocity {
                            vx_m_s: 2.0,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        },
                    ),
                )),
                None,
                t,
            );
            t += 10_000;
            seq += 1;
        }
        let (baseline_out, _) = step_inputs(
            &mut mux,
            [],
            Some((
                t,
                mk_cmd(
                    seq,
                    t,
                    CompanionMode::AutonomousVelocity {
                        vx_m_s: 2.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                ),
            )),
            None,
            t,
        );
        assert!(baseline_out.armed && baseline_out.has_launched);
        let baseline_mix = mix_safe_envelope(
            VehicleDomain::SurfaceBoat,
            &baseline_out.safe_envelope(),
            BodyFeedback::level_at_rest(),
        );
        assert!(baseline_mix.actuators[0] > 0.5 && baseline_mix.actuators[1] > 0.5);

        t += 10_000;
        seq += 1;
        let (in_flight_out, in_flight_res) = step_inputs(
            &mut mux,
            [],
            Some((
                t,
                mk_cmd(
                    seq,
                    t,
                    CompanionMode::AutonomousVelocity {
                        vx_m_s: 2.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                ),
            )),
            Some((t, mk_arm(6, t, false, false))),
            t,
        );
        assert_eq!(in_flight_res, Some(Err(NetworkArmReject::AlreadyArmed)));
        assert!(in_flight_out.armed && in_flight_out.has_launched);
        let in_flight_mix = mix_safe_envelope(
            VehicleDomain::SurfaceBoat,
            &in_flight_out.safe_envelope(),
            BodyFeedback::level_at_rest(),
        );
        assert_eq!(in_flight_mix, baseline_mix);

        // 4. Independent valid RC arm cycle + rejected ArmRequest in the same tick stays armed by RC!
        let mut rc_mux = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        let _ = step_inputs(
            &mut rc_mux,
            [rc(10_000, 99, false, true, 0.0)],
            None,
            None,
            10_000,
        );
        let (rc_out, rc_arm_res) = step_inputs(
            &mut rc_mux,
            [rc(20_000, 99, true, true, 0.0)],
            None,
            Some((20_000, mk_arm(1, 20_000, false, false))),
            20_000,
        );
        assert_eq!(rc_arm_res, Some(Err(NetworkArmReject::AlreadyArmed)));
        assert!(rc_out.armed);
        assert_eq!(rc_out.authority(), ControlAuthority::DirectCrsfOverride);
    }

    // spec: crsf-mux / Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
    #[test]
    fn network_arm_refuses_active_rc_override_across_domains_and_enforces_consumption_time_expiry()
    {
        use crate::mixer::{BodyFeedback, DomainMixOutput, mix_safe_envelope};
        use crate::param::RcPolicy;
        use bbwire::VehicleDomain;

        let mk_cmd = |seq: u32, t: u64, mode: CompanionMode| CompanionCommand {
            seq,
            mcu_session_nonce: 1,
            producer_mcu_us: t,
            source_age_us: 0,
            mode,
        };
        let mk_arm = |seq: u32, ts: u64| NetworkArmRequest {
            seq,
            timestamp_us: ts,
            clock_locked: true,
            vehicle_stationary: true,
        };
        let mk_rc = |t_us: u64,
                     arm: bool,
                     override_on: bool,
                     roll: f32,
                     pitch: f32,
                     yaw: f32,
                     throttle: f32| CrsfInput {
            last_frame_us: t_us,
            last_link_stats_us: t_us,
            link_stats_timeout: crate::mux::RcLinkStatsTimeout::Standard150Ms,
            link_quality: 99,
            arm_switch_active: arm,
            override_switch_active: override_on,
            aux_posture_stand: false,
            roll_norm: roll,
            pitch_norm: pitch,
            yaw_norm: yaw,
            throttle_norm: throttle,
        };

        // 1. Finding 1: Active RC override with arm high (no low->high independent RC cycle) must
        //    NEVER allow network arming to drive motors across Quad/Rover/Boat, including full
        //    roll deflection (1811), sub-deadband pitch (1024 -> 0.03907), and centered sticks on
        //    a tilted slope — and the next tick with the same held sticks must stay disarmed.
        let tilted_rest = BodyFeedback {
            quat_wxyz: [0.996_194_7, 0.087_155_74, 0.0, 0.0], // ~10 deg roll
            body_rates_rad_s: [0.0; 3],
            vel_ned_m_s: [0.0; 3],
        };
        let cases = [
            (
                VehicleDomain::Quadcopter,
                mk_rc(519_300, true, true, 1.0, 0.0, 0.0, 0.0),
                BodyFeedback::level_at_rest(),
            ),
            (
                VehicleDomain::Quadcopter,
                mk_rc(519_300, true, true, 0.0, 0.0, 0.0, 0.0),
                tilted_rest,
            ),
            (
                VehicleDomain::Rover,
                mk_rc(519_300, true, true, 0.0, 0.039_072_04, 0.0, 0.0),
                BodyFeedback::level_at_rest(),
            ),
            (
                VehicleDomain::SurfaceBoat,
                mk_rc(519_300, true, true, 0.0, 0.039_072_04, 0.0, 0.0),
                BodyFeedback::level_at_rest(),
            ),
        ];
        for (domain, ovr_rc, fb) in cases {
            let mut mux = CommandMux::with_rc_policy(domain, RcPolicy::Optional);
            let _ = step_inputs(
                &mut mux,
                [],
                Some((517_000, mk_cmd(1, 517_000, CompanionMode::Disarmed))),
                None,
                517_000,
            );
            let _ = step_inputs(
                &mut mux,
                [],
                Some((518_000, mk_cmd(2, 518_000, CompanionMode::HoldPosition))),
                None,
                518_000,
            );
            let (out, res) = step_inputs(
                &mut mux,
                [ovr_rc],
                None,
                Some((519_600, mk_arm(1, 519_600))),
                520_000,
            );
            assert_eq!(
                res,
                Some(Err(NetworkArmReject::SetpointNotNeutral)),
                "{domain:?} must refuse network arm under active RC override"
            );
            assert!(!out.armed);
            assert_eq!(
                mix_safe_envelope(domain, &out.safe_envelope(), fb),
                DomainMixOutput::disarmed()
            );

            // Next tick with the same held override sticks must remain disarmed ([0.0; 9]).
            let held_next = CrsfInput {
                last_frame_us: 521_000,
                last_link_stats_us: 521_000,
                ..ovr_rc
            };
            let (next_out, next_res) = step_inputs(&mut mux, [held_next], None, None, 521_000);
            assert_eq!(next_res, None);
            assert!(!next_out.armed);
            assert_eq!(
                mix_safe_envelope(domain, &next_out.safe_envelope(), fb),
                DomainMixOutput::disarmed()
            );

            // Already-armed P1 takeover remains intact once armed cleanly without override:
            let mut p1_mux = CommandMux::with_rc_policy(domain, RcPolicy::Optional);
            let _ = step_inputs(
                &mut p1_mux,
                [],
                Some((517_000, mk_cmd(1, 517_000, CompanionMode::Disarmed))),
                None,
                517_000,
            );
            let _ = step_inputs(
                &mut p1_mux,
                [],
                Some((518_000, mk_cmd(2, 518_000, CompanionMode::HoldPosition))),
                None,
                518_000,
            );
            let (armed_out, armed_res) = step_inputs(
                &mut p1_mux,
                [],
                None,
                Some((519_600, mk_arm(1, 519_600))),
                520_000,
            );
            assert_eq!(armed_res, Some(Ok(())));
            assert!(armed_out.armed);
            assert_eq!(
                mix_safe_envelope(domain, &armed_out.safe_envelope(), fb),
                DomainMixOutput::armed_idle()
            );
            let (takeover_out, _) = step_inputs(&mut p1_mux, [held_next], None, None, 521_000);
            assert!(takeover_out.armed);
            assert_eq!(
                takeover_out.authority(),
                ControlAuthority::DirectCrsfOverride
            );
        }

        // 2. Finding 2: Freshness of request, heartbeat, neutral command, and RC is judged at
        //    reflex evaluation time `now_us` (520_000), while #88 future skew stays relative to
        //    actual `rx_us` (519_600).
        let setup_ready = || {
            let mut m = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            let _ = step_inputs(
                &mut m,
                [],
                Some((517_000, mk_cmd(1, 517_000, CompanionMode::Disarmed))),
                None,
                517_000,
            );
            let _ = step_inputs(
                &mut m,
                [],
                Some((518_000, mk_cmd(2, 518_000, CompanionMode::HoldPosition))),
                None,
                518_000,
            );
            m
        };

        // 2a. ts = 319_999 (199_601 us old at rx_us = 519_600, 200_001 us old at step 520_000) -> rejected!
        let mut m_exp = setup_ready();
        let (out_exp, res_exp) = step_inputs(
            &mut m_exp,
            [],
            None,
            Some((519_600, mk_arm(1, 319_999))),
            520_000,
        );
        assert_eq!(res_exp, Some(Err(NetworkArmReject::ReplayOrStaleRequest)));
        assert!(!out_exp.armed);

        // 2b. ts = 320_000 (exact 200_000 us old at step 520_000) -> accepted into idle!
        let (out_ok, res_ok) = step_inputs(
            &mut m_exp,
            [],
            None,
            Some((519_600, mk_arm(2, 320_000))),
            520_000,
        );
        assert_eq!(res_ok, Some(Ok(())));
        assert!(out_ok.armed);

        // 2c. #88 future skew stays relative to actual rx_us (519_600), not step (520_000):
        //     rx_us + 2_001 = 521_601 rejected; rx_us + 2_000 = 521_600 accepted!
        let mut m_skew = setup_ready();
        let (out_f1, res_f1) = step_inputs(
            &mut m_skew,
            [],
            None,
            Some((519_600, mk_arm(1, 521_601))),
            520_000,
        );
        assert_eq!(res_f1, Some(Err(NetworkArmReject::ReplayOrStaleRequest)));
        assert!(!out_f1.armed);
        let (out_f2, res_f2) = step_inputs(
            &mut m_skew,
            [],
            None,
            Some((519_600, mk_arm(2, 521_600))),
            520_000,
        );
        assert_eq!(res_f2, Some(Ok(())));
        assert!(out_f2.armed);

        // 2d. Companion heartbeat & neutral command fresh at rx_us (519_600) but expired at
        //     step now_us (520_000, age = 200_001 from 319_999) -> rejected!
        let mut m_hb = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
        let _ = step_inputs(
            &mut m_hb,
            [],
            Some((319_000, mk_cmd(1, 319_000, CompanionMode::Disarmed))),
            None,
            319_000,
        );
        let _ = step_inputs(
            &mut m_hb,
            [],
            Some((319_999, mk_cmd(2, 319_999, CompanionMode::HoldPosition))),
            None,
            319_999,
        );
        let (out_hb, res_hb) = step_inputs(
            &mut m_hb,
            [],
            None,
            Some((519_600, mk_arm(1, 519_600))),
            520_000,
        );
        assert_eq!(
            res_hb,
            Some(Err(NetworkArmReject::CompanionUnhealthyOrUnlocked))
        );
        assert!(!out_hb.armed);

        // 2e. Fresh heartbeat at 519_600, neutral command source_age expired at step 520_000
        //     (producer 319_999 -> age 200_001 at 520_000, 199_601 at rx_us 519_600) -> SetpointNotNeutral!
        let mut m_neut = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
        let _ = step_inputs(
            &mut m_neut,
            [],
            Some((319_000, mk_cmd(1, 319_000, CompanionMode::Disarmed))),
            None,
            319_000,
        );
        let _ = step_inputs(
            &mut m_neut,
            [],
            Some((319_999, mk_cmd(2, 319_999, CompanionMode::HoldPosition))),
            None,
            319_999,
        );
        m_neut.note_companion_heartbeat(519_600);
        let (out_neut, res_neut) = step_inputs(
            &mut m_neut,
            [],
            None,
            Some((519_600, mk_arm(1, 519_600))),
            520_000,
        );
        assert_eq!(res_neut, Some(Err(NetworkArmReject::SetpointNotNeutral)));
        assert!(!out_neut.armed);

        // 2f. RC arm-low veto fresh at rx_us (519_600) but expired at step now_us (520_000):
        //     RC at 369_999 (149_601 us old at rx_us 519_600, 150_001 us old at step 520_000)
        //     no longer vetoes at step 520_000.
        let mut m_rc = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
        let _ = step_inputs(
            &mut m_rc,
            [mk_rc(369_999, false, false, 0.0, 0.0, 0.0, 0.0)],
            None,
            None,
            369_999,
        );
        let _ = step_inputs(
            &mut m_rc,
            [],
            Some((517_000, mk_cmd(1, 517_000, CompanionMode::Disarmed))),
            None,
            517_000,
        );
        let _ = step_inputs(
            &mut m_rc,
            [],
            Some((518_000, mk_cmd(2, 518_000, CompanionMode::HoldPosition))),
            None,
            518_000,
        );
        let (out_rc, res_rc) = step_inputs(
            &mut m_rc,
            [],
            None,
            Some((519_600, mk_arm(1, 519_600))),
            520_000,
        );
        assert_eq!(res_rc, Some(Ok(())));
        assert!(out_rc.armed);
    }

    // spec: dxl-bus / `#![no_std]` `JointBus` trait and single-table `LeggedPostureSupervisor` (`crates/bbcore/src/legged.rs`)
    #[test]
    fn step_inputs_with_legged_fails_closed_without_supervisor_on_legged_domains_and_enforces_batched_t0()
     {
        use crate::legged::{
            JointBusTelemetry, JointOutputMode, LeggedPosturePhase, LeggedPostureSupervisor,
            LeggedSupervisorConfig,
        };
        use crate::param::RcPolicy;
        use bbwire::VehicleDomain;

        let mk_cmd = |seq: u32, t: u64, mode: CompanionMode| CompanionCommand {
            seq,
            mcu_session_nonce: 1,
            producer_mcu_us: t,
            source_age_us: 0,
            mode,
        };

        // 1. Both Biped and Quadruped with `legged: None` MUST fail closed and disarm `mux`
        //    rather than running a bare armed legged multiplexer.
        for domain in [VehicleDomain::Biped, VehicleDomain::Quadruped] {
            let mut mux = CommandMux::with_rc_policy(domain, RcPolicy::Optional);
            let _ = step_inputs_with_legged(
                &mut mux,
                [rc(1_000, 99, false, true, 0.0)],
                None,
                None,
                None,
                1_000,
            );
            let rc_arm = step_inputs_with_legged(
                &mut mux,
                [rc(2_000, 99, true, true, 0.0)],
                None,
                None,
                None,
                2_000,
            );
            assert!(!rc_arm.mux_out.armed);
            assert!(!mux.is_armed());
            assert_eq!(
                rc_arm.mux_out.command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );

            let mut net_mux = CommandMux::with_rc_policy(domain, RcPolicy::Optional);
            let _ = step_inputs_with_legged(
                &mut net_mux,
                [],
                Some((10_000, mk_cmd(1, 10_000, CompanionMode::Disarmed))),
                None,
                None,
                10_000,
            );
            let _ = step_inputs_with_legged(
                &mut net_mux,
                [],
                Some((11_000, mk_cmd(2, 11_000, CompanionMode::BellyFlopPerch))),
                None,
                None,
                11_000,
            );
            let net_arm = step_inputs_with_legged(
                &mut net_mux,
                [],
                None,
                Some((
                    12_000,
                    NetworkArmRequest {
                        seq: 1,
                        timestamp_us: 12_000,
                        clock_locked: true,
                        vehicle_stationary: true,
                    },
                )),
                None,
                12_000,
            );
            assert_eq!(net_arm.arm_outcome, Some(Ok(())));
            assert!(!net_arm.mux_out.armed);
            assert!(!net_mux.is_armed());
        }

        // 2. Batched [arm_low, arm_high] passed through `step_inputs_with_legged`'s `rc` iterator
        //    from CompanionActive MUST force T0 TorqueOff on the burst tick!
        let mut mux = CommandMux::for_domain(VehicleDomain::Biped);
        let mut sup =
            LeggedPostureSupervisor::new(LeggedSupervisorConfig::phonebot_biped_default());
        let healthy = JointBusTelemetry {
            uptime_us: 1_000,
            active_mask: 0x1FFF,
            vbus_mv: [11_400, 0],
            ..JointBusTelemetry::empty()
        };
        let _ = step_inputs_with_legged(
            &mut mux,
            [rc(1_000, 99, false, false, 0.0)],
            Some((1_000, mk_cmd(1, 1_000, CompanionMode::HoldPosition))),
            None,
            Some((&mut sup, &healthy)),
            1_000,
        );
        let _ = step_inputs_with_legged(
            &mut mux,
            [rc(2_000, 99, true, false, 0.0)],
            Some((2_000, mk_cmd(2, 2_000, CompanionMode::HoldPosition))),
            None,
            Some((&mut sup, &healthy)),
            2_000,
        );
        let targets = bbwire::LeggedJointTargets::from_physical(
            0x0001,
            &[0.2; bbwire::MAX_JOINTS],
            &[0.0; bbwire::MAX_JOINTS],
            &[0.0; bbwire::MAX_JOINTS],
            &[1.0; bbwire::MAX_JOINTS],
            &[0.5; bbwire::MAX_JOINTS],
        )
        .unwrap();
        let active = step_inputs_with_legged(
            &mut mux,
            [rc(3_000, 99, true, false, 0.0)],
            Some((
                3_000,
                mk_cmd(3, 3_000, CompanionMode::LeggedJointTargets(targets)),
            )),
            None,
            Some((&mut sup, &healthy)),
            3_000,
        );
        assert_eq!(
            active.legged.unwrap().phase,
            LeggedPosturePhase::CompanionActive
        );

        let burst = step_inputs_with_legged(
            &mut mux,
            [
                rc(5_000, 99, false, true, 0.0),
                rc(5_000, 99, true, true, 0.0),
            ],
            None,
            None,
            Some((&mut sup, &healthy)),
            5_000,
        );
        assert_eq!(burst.legged.unwrap().phase, LeggedPosturePhase::Disarmed);
        assert_eq!(
            burst.legged.unwrap().command.mode,
            JointOutputMode::TorqueOff
        );
    }
}
