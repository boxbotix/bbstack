// SPDX-License-Identifier: Apache-2.0 OR MIT

//! The MCU's per-tick `CommandMux` input step, shared by `firmware/bbpilot` and `bbsim` so the
//! simulator runs the same input ordering as the board.

use bbwire::CompanionCommand;

use crate::mux::{CommandMux, CrsfInput, MuxOutput};

/// Feeds one tick's inputs into `mux` and steps it once at `now_us`.
///
/// Order: every pending RC snapshot in arrival order (an intermediate `link_quality == 0`
/// disconnect must reach the mux before a recovered frame), then at most one companion command,
/// the newest received since the previous step, then [`CommandMux::step`]. The caller owns the
/// newest-only slot (an `embassy_sync::watch::Watch` on the board).
pub fn step_inputs(
    mux: &mut CommandMux,
    rc: impl IntoIterator<Item = CrsfInput>,
    latest_cmd: Option<(u64, CompanionCommand)>,
    now_us: u64,
) -> MuxOutput {
    for snapshot in rc {
        mux.update_crsf(snapshot);
    }
    if let Some((rx_us, cmd)) = latest_cmd {
        mux.update_companion_command(rx_us, cmd);
    }
    mux.step(now_us)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mux::{FailsafeAction, MuxCommand};
    use bbwire::{CompanionMode, ControlAuthority};

    fn rc(t_us: u64, lq: u8, arm: bool, override_on: bool, throttle: f32) -> CrsfInput {
        CrsfInput {
            rx_us: t_us,
            last_frame_us: t_us,
            last_link_stats_us: t_us,
            pre_arm_sample_us: t_us,
            link_stats_timeout: crate::mux::RcLinkStatsTimeout::Standard150Ms,
            link_quality: lq,
            arm_switch_active: arm,
            override_switch_active: override_on,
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
        step_inputs(&mut mux, [rc(t, 99, false, true, 0.0)], None, t);
        t += 10_000;
        step_inputs(&mut mux, [rc(t, 99, true, true, 0.0)], None, t);
        for _ in 0..70 {
            t += 10_000;
            step_inputs(&mut mux, [rc(t, 99, true, true, 0.5)], None, t);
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
        let out = step_inputs(
            &mut mux,
            [rc(t, 0, true, true, 0.5), rc(t, 99, true, true, 0.5)],
            None,
            t,
        );
        assert_eq!(out.authority(), ControlAuthority::DirectCrsfOverride);
        assert!(out.armed);

        // The same two snapshots in the opposite order leave the link lost: post-launch failsafe.
        let (mut mux, t) = launched_quad();
        let t = t + 1_000;
        let out = step_inputs(
            &mut mux,
            [rc(t, 99, true, true, 0.5), rc(t, 0, true, true, 0.5)],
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
        step_inputs(&mut mux, [rc(t, 99, false, false, 0.0)], None, t);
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
        let out = step_inputs(&mut mux, [], Some((t + 1_000, cmd)), t + 1_000);
        assert_eq!(out.authority(), ControlAuthority::CompanionTeleop);
    }
}
