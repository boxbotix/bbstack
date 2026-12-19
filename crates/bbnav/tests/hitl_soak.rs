// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

use bbcore::{COMPANION_TIMEOUT_US, CommandMux, CrsfInput, RcPolicy};
use bbnav::{
    BracketRejectReason, CompanionTrunkHandle, HitlSoakConfig, LinkHealthState,
    MCU_TELEMETRY_TICKS, TELEMETRY_STALE_TIMEOUT_US, format_hitl_soak_summary,
    parse_hitl_soak_args, run_hitl_soak, spawn_companion_trunk_io, validate_blackout_bracket,
};
use bbwire::{
    CompanionMode, ControlAuthority, ImuTelemetry, MAX_WIRE_FRAME_LEN, McuTelemetry,
    McuTrunkEndpoint, ParamLoadStatus, VehicleDomain,
};
use tokio::io::{AsyncReadExt, AsyncWriteExt, DuplexStream};
use tokio::sync::oneshot;

fn sample_telem(
    uptime_us: u64,
    authority: ControlAuthority,
    failsafe_count: u32,
    max_loop_dt_us: u16,
) -> McuTelemetry {
    McuTelemetry {
        uptime_us,
        domain: Some(VehicleDomain::Quadcopter),
        param_status: ParamLoadStatus::Loaded,
        active_authority: authority,
        armed: false,
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        imu: ImuTelemetry::Sample {
            sample_mcu_us: uptime_us,
            latest_read_ok: true,
            body_rates_rad_s: [0.01, -0.02, 0.03],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            temp_c: 31.0,
        },
        imu_fault_count: 0,
        loop_dt_us: 1_000,
        max_loop_dt_us,
        failsafe_count,
        crc_error_count: 0,
        schema_mismatch_count: 0,
    }
}

#[derive(Debug, Clone, Default)]
struct MockMcuFaults {
    /// Pre-seed `failsafe_count` with prior failures before the companion connects.
    initial_failsafes: u32,
    /// Override `max_loop_dt_us` reported in telemetry.
    report_max_loop_dt_us: Option<u16>,
    /// Drop outbound `McuTelemetry` when `mcu_us - last_cmd_producer_mcu_us` is in `[lo, hi]`.
    drop_telemetry_age_window_us: Option<(u64, u64)>,
    /// Artificially re-stamp the last command in the mux for `extra_us` past arrival (overdue P4).
    artificial_hold_us: u64,
    /// Force early `McuFailsafe` (`failsafe_count += 1`) once `mcu_us - last_cmd_producer_mcu_us`
    /// reaches this age (`<= 200_000 us`).
    force_early_failsafe_at_age_us: Option<u64>,
    /// Override the first blackout transition to emit exact consecutive `(pre_p3_age, first_p4_age)`
    /// relative to `last_cmd.producer_mcu_us` (used for the exact 200_000 us boundary and the
    /// 200_500 / 204_500 us late-P3 counterexample).
    exact_bracket_ages_us: Option<(u64, u64)>,
    /// Inject a `DirectCrsfOverride` pulse once post-warmup MCU time crosses this offset.
    inject_override_after_cmds: Option<u64>,
    /// Trigger an MCU reboot (new `session_nonce` and `uptime_us = 1_000`) after `N` commands.
    reboot_after_cmds: Option<u64>,
    /// Add `+1` to `crc_error_count` after `N` commands.
    bump_crc_after_cmds: Option<u64>,
    /// Add `+1` to `imu_fault_count` after `N` commands.
    bump_imu_fault_after_cmds: Option<u64>,
    /// Inject raw corrupt bytes on the MCU->companion wire after `N` commands.
    inject_corrupt_rx_after_cmds: Option<u64>,
    /// Drop the duplex stream after `N` commands to test `transport_closed`.
    close_stream_after_cmds: Option<u64>,
    /// Keep reporting `McuFailsafe` during warmup until `tick >= N` (tests warmup deadline vs delayed polling).
    hold_initial_failsafe_until_tick: Option<u64>,
    /// Suppress outbound `McuTelemetry` while `tick` is in `[lo, hi]` while still replying to `Ping` with `Pong`.
    suppress_telemetry_ticks: Option<(u64, u64)>,
    /// Hold reported authority in `McuFailsafe` for `ms` after the first post-blackout recovery command arrives.
    hold_recovery_failsafe_ms: Option<u64>,
    /// Inject a transient `DirectCrsfOverride` pulse while `tick` is in `[lo, hi]`, then release it cleanly.
    transient_override_ticks: Option<(u64, u64)>,
}

struct MockMcuStats {
    commands_received: AtomicU64,
}

fn spawn_mock_mcu(
    mut stream: DuplexStream,
    faults: MockMcuFaults,
) -> (Arc<MockMcuStats>, tokio::task::JoinHandle<()>) {
    let stats = Arc::new(MockMcuStats {
        commands_received: AtomicU64::new(0),
    });
    let stats_task = Arc::clone(&stats);

    let handle = tokio::spawn(async move {
        let mut ep = McuTrunkEndpoint::<8>::with_session_nonce(0x4242_0001);
        let mut mux = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
        let mut mcu_us: u64 = 5_000_000;

        // Pre-seed non-zero failsafe_count baseline if requested (enter P3 then expire > 200 ms).
        for seed_seq in 1..=faults.initial_failsafes {
            let cmd = bbwire::CompanionCommand {
                seq: seed_seq,
                mcu_session_nonce: 0x4242_0001,
                producer_mcu_us: mcu_us,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            };
            mux.update_companion_command(mcu_us, cmd);
            let _ = mux.step(mcu_us);
            mcu_us += COMPANION_TIMEOUT_US + 1_000;
            let _ = mux.step(mcu_us);
        }

        let mut tick: u64 = 0;
        let mut ticker = tokio::time::interval(Duration::from_millis(1));
        ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Burst);
        let mut rx_buf = [0u8; 512];
        let mut tx_buf = [0u8; MAX_WIRE_FRAME_LEN];

        let mut last_cmd: Option<(u64, bbwire::CompanionCommand)> = None;
        let mut cmds_seen: u64 = 0;
        let mut rebooted = false;
        let mut corrupt_injected = false;
        let mut early_fs_injected = false;
        let mut extra_fs_offset: u32 = 0;
        let mut exact_bracket_done = false;
        let mut exact_p3_emitted = false;
        let mut exact_min_next_mcu_us: u64 = 0;
        let mut saw_post_warmup_failsafe = false;
        let mut recovery_hold_until_tick: Option<u64> = None;

        loop {
            tokio::select! {
                biased;
                read_res = stream.read(&mut rx_buf) => {
                    match read_res {
                        Ok(0) | Err(_) => break,
                        Ok(n) => {
                            let step = ep.ingest_rx_bytes(mcu_us, &rx_buf[..n]);
                            if let Some((rx_us, cmd)) = step.latest_command {
                                cmds_seen += 1;
                                stats_task.commands_received.store(cmds_seen, Ordering::Relaxed);
                                last_cmd = Some((rx_us, cmd));
                                mux.update_companion_command(rx_us, cmd);
                                early_fs_injected = false;
                                if saw_post_warmup_failsafe
                                    && recovery_hold_until_tick.is_none()
                                    && let Some(hold_ms) = faults.hold_recovery_failsafe_ms
                                {
                                    recovery_hold_until_tick = Some(tick.saturating_add(hold_ms));
                                }
                                if faults.close_stream_after_cmds == Some(cmds_seen) {
                                    break;
                                }
                                if faults.reboot_after_cmds == Some(cmds_seen) && !rebooted {
                                    rebooted = true;
                                    ep = McuTrunkEndpoint::<8>::with_session_nonce(0x4242_9999);
                                    mux = CommandMux::with_rc_policy(
                                        VehicleDomain::Quadcopter,
                                        RcPolicy::Optional,
                                    );
                                    mcu_us = 1_000;
                                    last_cmd = None;
                                }
                            }
                            // Drain immediate control frames (`Hello`, `Pong`).
                            while ep.has_pending_hello() || ep.has_pending_pong() {
                                if let Ok((Some(wire), _)) =
                                    ep.encode_next_outbound(mcu_us, None, &mut tx_buf)
                                    && stream.write_all(wire).await.is_err()
                                {
                                    return;
                                }
                            }
                        }
                    }
                }
                _ = ticker.tick() => {
                    tick += 1;
                    mcu_us += 1_000;

                    if faults.inject_override_after_cmds.is_some_and(|n| cmds_seen >= n) {
                        mux.update_crsf(CrsfInput {
                            rx_us: mcu_us,
                            last_frame_us: mcu_us,
                            last_link_stats_us: mcu_us,
                            pre_arm_sample_us: mcu_us,
                            link_stats_timeout: bbcore::RcLinkStatsTimeout::Standard150Ms,
                            link_quality: 100,
                            roll_norm: 0.0,
                            pitch_norm: 0.0,
                            yaw_norm: 0.0,
                            throttle_norm: 0.0,
                            arm_switch_active: false,
                            override_switch_active: true,
                        });
                    }
                    if let Some((lo, hi)) = faults.transient_override_ticks {
                        if tick >= lo && tick <= hi {
                            mux.update_crsf(CrsfInput {
                                rx_us: mcu_us,
                                last_frame_us: mcu_us,
                                last_link_stats_us: mcu_us,
                                pre_arm_sample_us: mcu_us,
                                link_stats_timeout: bbcore::RcLinkStatsTimeout::Standard150Ms,
                                link_quality: 100,
                                roll_norm: 0.0,
                                pitch_norm: 0.0,
                                yaw_norm: 0.0,
                                throttle_norm: 0.0,
                                arm_switch_active: false,
                                override_switch_active: true,
                            });
                        } else if tick > hi && tick <= hi.saturating_add(5) {
                            mux.update_crsf(CrsfInput {
                                rx_us: mcu_us,
                                last_frame_us: mcu_us,
                                last_link_stats_us: mcu_us,
                                pre_arm_sample_us: mcu_us,
                                link_stats_timeout: bbcore::RcLinkStatsTimeout::Standard150Ms,
                                link_quality: 100,
                                roll_norm: 0.0,
                                pitch_norm: 0.0,
                                yaw_norm: 0.0,
                                throttle_norm: 0.0,
                                arm_switch_active: false,
                                override_switch_active: false,
                            });
                        }
                    }

                    if faults.artificial_hold_us > 0
                        && let Some((rx_us, mut cached)) = last_cmd
                        && mcu_us > rx_us
                        && mcu_us - rx_us <= faults.artificial_hold_us
                    {
                        cached.producer_mcu_us = mcu_us;
                        mux.update_companion_command(mcu_us, cached);
                    }

                    let out = mux.step(mcu_us);
                    let mut authority = out.authority();
                    let mut failsafe_count = mux
                        .transitions()
                        .to_mcu_failsafe
                        .saturating_add(extra_fs_offset);

                    if cmds_seen >= 10 && authority == ControlAuthority::McuFailsafe {
                        saw_post_warmup_failsafe = true;
                    }
                    if faults
                        .hold_initial_failsafe_until_tick
                        .is_some_and(|until| tick < until)
                    {
                        authority = ControlAuthority::McuFailsafe;
                    }
                    if recovery_hold_until_tick.is_some_and(|until| tick < until) {
                        authority = ControlAuthority::McuFailsafe;
                    }

                    // Optional scripted exact-bracket override on the first blackout.
                    if let Some((target_p3_age, target_p4_age)) = faults.exact_bracket_ages_us
                        && !exact_bracket_done
                        && let Some((_, cmd)) = last_cmd
                        && cmds_seen >= 10
                    {
                        let anchor = cmd.producer_mcu_us;
                        let age = mcu_us.saturating_sub(anchor);
                        if !exact_p3_emitted && age >= target_p3_age {
                            exact_p3_emitted = true;
                            let p3_uptime = anchor + target_p3_age;
                            let mut t = sample_telem(
                                p3_uptime,
                                ControlAuthority::CompanionAutonomous,
                                faults.initial_failsafes,
                                faults.report_max_loop_dt_us.unwrap_or(1_000),
                            );
                            t.crc_error_count = ep.crc_error_count();
                            if let Ok((Some(wire), _)) =
                                ep.encode_next_outbound(p3_uptime, Some(t), &mut tx_buf)
                                && stream.write_all(wire).await.is_err()
                            {
                                return;
                            }
                            continue;
                        }
                        if exact_p3_emitted && age >= target_p4_age {
                            exact_bracket_done = true;
                            let p4_uptime = anchor + target_p4_age;
                            exact_min_next_mcu_us = p4_uptime;
                            let mut t = sample_telem(
                                p4_uptime,
                                ControlAuthority::McuFailsafe,
                                faults.initial_failsafes + 1,
                                faults.report_max_loop_dt_us.unwrap_or(1_000),
                            );
                            t.crc_error_count = ep.crc_error_count();
                            if let Ok((Some(wire), _)) =
                                ep.encode_next_outbound(p4_uptime, Some(t), &mut tx_buf)
                                && stream.write_all(wire).await.is_err()
                            {
                                return;
                            }
                            continue;
                        }
                        if exact_p3_emitted || age >= 197_000 {
                            // Hold normal telemetry around the scripted bracket so no normal
                            // sample slips between or ahead of the scripted P3/P4 timestamps.
                            continue;
                        }
                    }
                    if exact_min_next_mcu_us > 0 && mcu_us <= exact_min_next_mcu_us {
                        continue;
                    }

                    if let Some(early_age) = faults.force_early_failsafe_at_age_us
                        && let Some((_, cmd)) = last_cmd
                        && cmds_seen >= 10
                    {
                        let age = mcu_us.saturating_sub(cmd.producer_mcu_us);
                        if age >= early_age && age <= COMPANION_TIMEOUT_US {
                            if !early_fs_injected {
                                early_fs_injected = true;
                                extra_fs_offset += 1;
                            }
                            authority = ControlAuthority::McuFailsafe;
                            failsafe_count = mux
                                .transitions()
                                .to_mcu_failsafe
                                .saturating_add(extra_fs_offset);
                        }
                    }

                    if faults.inject_corrupt_rx_after_cmds == Some(cmds_seen) && !corrupt_injected {
                        corrupt_injected = true;
                        let _ = stream.write_all(&[0x03, 0xDE, 0xAD, 0x00]).await;
                    }

                    if tick.is_multiple_of(4) {
                        let drop_for_age = faults.drop_telemetry_age_window_us.is_some_and(|(lo, hi)| {
                            last_cmd.is_some_and(|(_, cmd)| {
                                let age = mcu_us.saturating_sub(cmd.producer_mcu_us);
                                age >= lo && age <= hi
                            })
                        });
                        let drop_for_tick = faults
                            .suppress_telemetry_ticks
                            .is_some_and(|(lo, hi)| tick >= lo && tick <= hi);
                        if !drop_for_age && !drop_for_tick {
                            let mut t = sample_telem(
                                mcu_us,
                                authority,
                                failsafe_count,
                                faults.report_max_loop_dt_us.unwrap_or(1_000),
                            );
                            t.crc_error_count = ep.crc_error_count()
                                + u32::from(
                                    faults
                                        .bump_crc_after_cmds
                                        .is_some_and(|n| cmds_seen >= n),
                                );
                            t.schema_mismatch_count = ep.schema_mismatch_count();
                            t.imu_fault_count = u32::from(
                                faults
                                    .bump_imu_fault_after_cmds
                                    .is_some_and(|n| cmds_seen >= n),
                            );
                            if let Ok((Some(wire), _)) =
                                ep.encode_next_outbound(mcu_us, Some(t), &mut tx_buf)
                                && stream.write_all(wire).await.is_err()
                            {
                                return;
                            }
                        }
                    }
                    // Flush periodic Hello/Pong even on non-telemetry ticks.
                    while ep.has_pending_hello() || ep.has_pending_pong() {
                        if let Ok((Some(wire), _)) =
                            ep.encode_next_outbound(mcu_us, None, &mut tx_buf)
                            && stream.write_all(wire).await.is_err()
                        {
                            return;
                        }
                    }
                }
            }
        }
    });

    (stats, handle)
}

fn fast_cfg() -> HitlSoakConfig {
    HitlSoakConfig {
        serial_port: "/dev/ttyAMA3".to_string(),
        baud_rate: 921_600,
        duration_ms: 2_600,
        blackout_interval_ms: 400,
        blackout_ms: 350,
        warmup_ms: 1_000,
        max_loop_dt_us: 2_500,
        report_interval_ms: 500,
        recovery_timeout_ms: 400,
        command_interval_us: 20_000,
    }
}

fn spawn_duplex_pair(
    cfg: &HitlSoakConfig,
    faults: MockMcuFaults,
) -> (
    CompanionTrunkHandle,
    Arc<MockMcuStats>,
    tokio::task::JoinHandle<()>,
) {
    let (comp, mcu) = tokio::io::duplex(16_384);
    let (rx, tx) = tokio::io::split(comp);
    let handle = spawn_companion_trunk_io(rx, tx, cfg.trunk_config()).expect("spawn trunk");
    let (stats, mcu_task) = spawn_mock_mcu(mcu, faults);
    (handle, stats, mcu_task)
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[test]
fn validate_blackout_bracket_oracle_boundaries_and_late_p3_counterexample() {
    let anchor = 1_000_000u64;

    // 1. Valid exact P3 equality boundary (P3 age == 200_000 us, P4 age == 204_000 us, max_dt = 1_000 us).
    let p4_ok = sample_telem(anchor + 204_000, ControlAuthority::McuFailsafe, 8, 1_000);
    let bracket = validate_blackout_bracket(
        1,
        Some(anchor),
        Some((anchor + 200_000, ControlAuthority::CompanionAutonomous, 7)),
        &p4_ok,
        7,
        2_500,
    )
    .expect("P3 age == 200_000 us boundary must pass");
    assert_eq!(bracket.pre_p3_age_us, 200_000);
    assert_eq!(bracket.first_p4_age_us, 204_000);
    assert_eq!(bracket.sample_gap_us, 4_000);
    assert_eq!(bracket.bracket_window_us, 4_000);
    assert_eq!(bracket.failsafe_delta, 1);

    // 2. Judge counterexample: consecutive P3 at 200_500 us and P4 at 204_500 us with
    // max_loop_dt_us = 1_200 us (window = 4_800 us, gap = 4_000 us <= 4_800 us, P4 = 204_500 <= 204_800).
    // Must REJECT late P3 even though P4 and gap are in range!
    let p4_counterexample = sample_telem(anchor + 204_500, ControlAuthority::McuFailsafe, 8, 1_200);
    assert_eq!(
        validate_blackout_bracket(
            1,
            Some(anchor),
            Some((anchor + 200_500, ControlAuthority::CompanionAutonomous, 7)),
            &p4_counterexample,
            7,
            2_500,
        ),
        Err(BracketRejectReason::LatePreP3 {
            pre_p3_age_us: 200_500
        })
    );

    // 3. Exact 200_001 us late-P3 boundary must also fail.
    let p4_after_200001 = sample_telem(anchor + 204_001, ControlAuthority::McuFailsafe, 8, 1_200);
    assert_eq!(
        validate_blackout_bracket(
            1,
            Some(anchor),
            Some((anchor + 200_001, ControlAuthority::CompanionAutonomous, 7)),
            &p4_after_200001,
            7,
            2_500,
        ),
        Err(BracketRejectReason::LatePreP3 {
            pre_p3_age_us: 200_001
        })
    );

    // 4. Early P4 (age == 200_000 us <= COMPANION_TIMEOUT_US) rejected.
    let p4_early = sample_telem(anchor + 200_000, ControlAuthority::McuFailsafe, 8, 1_000);
    assert_eq!(
        validate_blackout_bracket(
            1,
            Some(anchor),
            Some((anchor + 196_000, ControlAuthority::CompanionAutonomous, 7)),
            &p4_early,
            7,
            2_500,
        ),
        Err(BracketRejectReason::EarlyFirstP4 {
            first_p4_age_us: 200_000
        })
    );

    // 5. Overdue P4 (age == 204_001 us > 200_000 + 4 * 1_000) with P3 at 200_000 us rejected.
    // Note: gap is 4_001 > 4_000 first; test gap <= 4_000 with max_dt=1_000 isn't possible if P3 <= 200_000,
    // so test SampleGapExceeded (4_001 > 4_000) explicitly.
    let p4_gap = sample_telem(anchor + 204_001, ControlAuthority::McuFailsafe, 8, 1_000);
    assert_eq!(
        validate_blackout_bracket(
            1,
            Some(anchor),
            Some((anchor + 200_000, ControlAuthority::CompanionAutonomous, 7)),
            &p4_gap,
            7,
            2_500,
        ),
        Err(BracketRejectReason::SampleGapExceeded {
            gap_us: 4_001,
            window_us: 4_000
        })
    );

    // 6. Wrong failsafe delta (+0 and +2), out-of-bounds max_loop_dt_us, missing anchor/pre-P3, wrong authority.
    let p4_dup_fs = sample_telem(anchor + 203_000, ControlAuthority::McuFailsafe, 7, 1_000);
    assert_eq!(
        validate_blackout_bracket(
            1,
            Some(anchor),
            Some((anchor + 199_000, ControlAuthority::CompanionAutonomous, 7)),
            &p4_dup_fs,
            7,
            2_500,
        ),
        Err(BracketRejectReason::UnexpectedFailsafeDelta {
            expected: 8,
            got: 7
        })
    );
    let p4_jump2_fs = sample_telem(anchor + 203_000, ControlAuthority::McuFailsafe, 9, 1_000);
    assert_eq!(
        validate_blackout_bracket(
            1,
            Some(anchor),
            Some((anchor + 199_000, ControlAuthority::CompanionAutonomous, 7)),
            &p4_jump2_fs,
            7,
            2_500,
        ),
        Err(BracketRejectReason::UnexpectedFailsafeDelta {
            expected: 8,
            got: 9
        })
    );
    let p4_at_limit = sample_telem(anchor + 204_000, ControlAuthority::McuFailsafe, 8, 2_500);
    assert!(
        validate_blackout_bracket(
            1,
            Some(anchor),
            Some((anchor + 200_000, ControlAuthority::CompanionAutonomous, 7)),
            &p4_at_limit,
            7,
            2_500,
        )
        .is_ok(),
        "exact max_loop_dt_us == limit boundary must pass"
    );
    let p4_slow = sample_telem(anchor + 203_000, ControlAuthority::McuFailsafe, 8, 2_501);
    assert_eq!(
        validate_blackout_bracket(
            1,
            Some(anchor),
            Some((anchor + 199_000, ControlAuthority::CompanionAutonomous, 7)),
            &p4_slow,
            7,
            2_500,
        ),
        Err(BracketRejectReason::LoopDtOutOfBounds {
            max_loop_dt_us: 2_501,
            limit_us: 2_500
        })
    );
    assert_eq!(
        validate_blackout_bracket(
            1,
            None,
            Some((anchor + 199_000, ControlAuthority::CompanionAutonomous, 7)),
            &p4_ok,
            7,
            2_500
        ),
        Err(BracketRejectReason::MissingAnchor)
    );
    assert_eq!(
        validate_blackout_bracket(1, Some(anchor), None, &p4_ok, 7, 2_500),
        Err(BracketRejectReason::MissingPreP3Sample)
    );
    assert_eq!(
        validate_blackout_bracket(
            1,
            Some(anchor),
            Some((anchor + 200_000, ControlAuthority::DirectCrsfOverride, 7)),
            &p4_ok,
            7,
            2_500,
        ),
        Err(BracketRejectReason::PreP3SampleNotAutonomous {
            authority: ControlAuthority::DirectCrsfOverride,
            failsafe_count: 7
        })
    );
    assert_eq!(
        validate_blackout_bracket(
            1,
            Some(anchor),
            Some((anchor - 1, ControlAuthority::CompanionAutonomous, 7)),
            &sample_telem(anchor + 1_000, ControlAuthority::McuFailsafe, 8, 1_000),
            7,
            2_500,
        ),
        Err(BracketRejectReason::PreP3BeforeAnchor {
            pre_uptime_us: anchor - 1,
            anchor_producer_mcu_us: anchor
        })
    );
    // 7. Non-P4 first_p4 sample rejected explicitly.
    let non_p4 = sample_telem(
        anchor + 204_000,
        ControlAuthority::CompanionAutonomous,
        8,
        1_000,
    );
    assert_eq!(
        validate_blackout_bracket(
            1,
            Some(anchor),
            Some((anchor + 200_000, ControlAuthority::CompanionAutonomous, 7)),
            &non_p4,
            7,
            2_500,
        ),
        Err(BracketRejectReason::FirstSampleNotFailsafe {
            authority: ControlAuthority::CompanionAutonomous,
        })
    );
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[test]
fn hitl_soak_arg_validation_matrix() {
    let default_cfg = parse_hitl_soak_args(&[]).expect("default args valid");
    assert_eq!(default_cfg.duration_ms, 86_400_000);
    assert_eq!(default_cfg.blackout_interval_ms, 600_000);
    assert_eq!(default_cfg.blackout_ms, 500);
    assert_eq!(default_cfg.max_loop_dt_us, 2_500);

    let custom = parse_hitl_soak_args(&[
        "--serial-port".into(),
        "/dev/ttyAMA2".into(),
        "--baud".into(),
        "1000000".into(),
        "--duration-s".into(),
        "300".into(),
        "--blackout-interval-s".into(),
        "60".into(),
        "--blackout-ms".into(),
        "450".into(),
        "--warmup-s".into(),
        "3".into(),
        "--max-loop-dt-us".into(),
        "2000".into(),
        "--report-interval-s".into(),
        "30".into(),
    ])
    .expect("valid custom args");
    assert_eq!(custom.serial_port, "/dev/ttyAMA2");
    assert_eq!(custom.baud_rate, 1_000_000);
    assert_eq!(custom.duration_ms, 300_000);
    assert_eq!(custom.blackout_interval_ms, 60_000);
    assert_eq!(custom.blackout_ms, 450);
    assert_eq!(custom.warmup_ms, 3_000);
    assert_eq!(custom.max_loop_dt_us, 2_000);
    assert_eq!(custom.report_interval_ms, 30_000);

    // Exact inclusive minimum boundaries in HitlSoakConfig::validate and trunk_config propagation.
    let min_cfg = HitlSoakConfig {
        serial_port: "/dev/ttyTHS0".to_string(),
        baud_rate: 1_500_000,
        duration_ms: 1_200,
        blackout_interval_ms: 400,
        blackout_ms: 300,
        warmup_ms: 1,
        max_loop_dt_us: 1_000,
        report_interval_ms: 0,
        recovery_timeout_ms: 500,
        command_interval_us: 10_000,
    };
    assert!(min_cfg.validate().is_ok());
    let tc = min_cfg.trunk_config();
    assert_eq!(tc.serial_port, "/dev/ttyTHS0");
    assert_eq!(tc.baud_rate, 1_500_000);
    assert_eq!(tc.command_interval_us, 10_000);
    assert!(!tc.bench_hold);
    assert!(tc.tap_capacity.is_some());

    // Every boundary rejection
    for bad in [
        vec!["--serial-port", "   "],
        vec!["--baud", "921599"],
        vec!["--baud", "3000001"],
        vec!["--duration-s", "0"],
        vec!["--blackout-interval-s", "0"],
        vec!["--blackout-ms", "299"],
        vec!["--warmup-s", "0"],
        vec!["--max-loop-dt-us", "999"],
        vec!["--duration-s", "10", "--blackout-interval-s", "10"],
        vec!["--mcap-out", "/tmp/no-mcap.mcap"],
        vec!["--bogus", "1"],
    ] {
        let args: Vec<String> = bad.into_iter().map(String::from).collect();
        assert!(
            parse_hitl_soak_args(&args).is_err(),
            "expected error for {args:?}"
        );
    }
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[tokio::test(start_paused = true)]
async fn hitl_soak_multi_cycle_duplex_passes_from_nonzero_baseline_and_verifies_stale_pause() {
    let cfg = fast_cfg();
    let (handle, stats, mcu_task) = spawn_duplex_pair(
        &cfg,
        MockMcuFaults {
            initial_failsafes: 3,
            ..MockMcuFaults::default()
        },
    );

    let mut logs = Vec::new();
    let summary = run_hitl_soak(handle, &cfg, std::future::pending(), |line| {
        logs.push(line);
    })
    .await;
    mcu_task.abort();

    let formatted = format_hitl_soak_summary(&cfg, &summary);
    assert!(
        summary.passed(),
        "expected passing multi-cycle hitl-soak, got: {formatted}\nlogs:\n{}",
        logs.join("\n")
    );
    assert!(summary.completed_full_duration);
    assert!(summary.warmup_succeeded);
    assert!(summary.blackout_cycles_attempted >= 2);
    assert_eq!(
        summary.blackout_cycles_passed,
        summary.blackout_cycles_attempted
    );
    assert_eq!(summary.stale_command_violations, 0);
    assert_eq!(summary.delta_crc_errors, 0);
    assert_eq!(summary.delta_rx_decode_errors, 0);
    assert_eq!(summary.mcu_reboots, 0);
    assert_eq!(summary.final_state, LinkHealthState::Healthy);
    assert!(stats.commands_received.load(Ordering::Relaxed) >= 40);

    for b in &summary.cycle_brackets {
        let win = MCU_TELEMETRY_TICKS * u64::from(b.max_loop_dt_us);
        assert!(b.pre_p3_age_us <= COMPANION_TIMEOUT_US);
        assert!(b.first_p4_age_us > COMPANION_TIMEOUT_US);
        assert!(b.first_p4_age_us <= COMPANION_TIMEOUT_US + win);
        assert!(b.sample_gap_us > 0 && b.sample_gap_us <= win);
        assert_eq!(b.failsafe_delta, 1);
    }
    assert!(logs.iter().any(|l| l.contains("warmup_ok:")));
    assert!(logs.iter().any(|l| l.contains("bracket_ok:")));
    assert!(logs.iter().any(|l| l.contains("checkpoint:")));
    assert!(formatted.contains("bracket_window_us=4000"));
    assert!(formatted.contains("passed=true"));
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[test]
fn hitl_soak_summary_passed_enforces_every_exact_boundary() {
    let base = bbnav::HitlSoakSummary {
        elapsed_ms: 2_600,
        completed_full_duration: true,
        warmup_succeeded: true,
        telemetry_frames: 600,
        commands_sent: 100,
        blackout_cycles_attempted: 1,
        blackout_cycles_passed: 1,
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
        min_rtt_us: Some(500),
        max_rtt_us: Some(900),
        min_offset_us: Some(1_000),
        max_offset_us: Some(1_100),
        max_loop_dt_us: 1_000,
        max_allowed_loop_dt_us: 2_500,
        delta_crc_errors: 0,
        delta_schema_mismatches: 0,
        delta_imu_faults: 0,
        delta_rx_decode_errors: 0,
        delta_rx_schema_mismatches: 0,
        delta_tx_write_timeouts: 0,
        min_pre_p3_age_us: Some(196_000),
        max_pre_p3_age_us: Some(200_000),
        min_first_p4_age_us: Some(200_001),
        max_first_p4_age_us: Some(204_000),
        max_sample_gap_us: Some(4_000),
        cycle_brackets: Vec::new(),
        final_state: LinkHealthState::Healthy,
        transport_closed: false,
    };
    assert!(base.passed());

    let mut late_p3 = base.clone();
    late_p3.max_pre_p3_age_us = Some(200_001);
    assert!(!late_p3.passed());

    let mut early_p4 = base.clone();
    early_p4.min_first_p4_age_us = Some(200_000);
    assert!(!early_p4.passed());

    let mut overdue_p4 = base.clone();
    overdue_p4.max_first_p4_age_us = Some(204_001);
    assert!(!overdue_p4.passed());

    let mut zero_gap = base.clone();
    zero_gap.max_sample_gap_us = Some(0);
    assert!(!zero_gap.passed());

    let mut big_gap = base.clone();
    big_gap.max_sample_gap_us = Some(4_001);
    assert!(!big_gap.passed());

    let mut zero_cycles = base.clone();
    zero_cycles.blackout_cycles_attempted = 0;
    zero_cycles.blackout_cycles_passed = 0;
    assert!(!zero_cycles.passed());

    let mut zero_dt = base.clone();
    zero_dt.max_loop_dt_us = 0;
    assert!(!zero_dt.passed());

    let mut over_dt = base.clone();
    over_dt.max_loop_dt_us = 2_501;
    assert!(!over_dt.passed());

    let mut telem_gap = base;
    telem_gap.telemetry_gaps = 1;
    assert!(!telem_gap.passed());
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[tokio::test(start_paused = true)]
async fn hitl_soak_duplex_accepts_exact_200ms_p3_equality_boundary() {
    let cfg = HitlSoakConfig {
        duration_ms: 1_400,
        blackout_interval_ms: 400,
        blackout_ms: 350,
        recovery_timeout_ms: 400,
        warmup_ms: 1_000,
        report_interval_ms: 0,
        ..fast_cfg()
    };
    let (handle, _stats, mcu_task) = spawn_duplex_pair(
        &cfg,
        MockMcuFaults {
            initial_failsafes: 2,
            exact_bracket_ages_us: Some((200_000, 204_000)),
            ..MockMcuFaults::default()
        },
    );

    let mut logs = Vec::new();
    let summary = run_hitl_soak(handle, &cfg, std::future::pending(), |line| {
        logs.push(line);
    })
    .await;
    mcu_task.abort();

    assert!(
        summary.passed(),
        "exact P3 == 200_000 us boundary must pass; got {}\nlogs:\n{}",
        format_hitl_soak_summary(&cfg, &summary),
        logs.join("\n")
    );
    assert_eq!(summary.cycle_brackets[0].pre_p3_age_us, 200_000);
    assert_eq!(summary.cycle_brackets[0].first_p4_age_us, 204_000);
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[tokio::test(start_paused = true)]
async fn hitl_soak_duplex_rejects_late_p3_counterexample_even_when_p4_in_range() {
    let cfg = HitlSoakConfig {
        duration_ms: 1_400,
        blackout_interval_ms: 400,
        blackout_ms: 350,
        recovery_timeout_ms: 400,
        warmup_ms: 1_000,
        report_interval_ms: 0,
        ..fast_cfg()
    };
    let (handle, _stats, mcu_task) = spawn_duplex_pair(
        &cfg,
        MockMcuFaults {
            initial_failsafes: 2,
            report_max_loop_dt_us: Some(1_200),
            exact_bracket_ages_us: Some((200_500, 204_500)),
            ..MockMcuFaults::default()
        },
    );

    let mut logs = Vec::new();
    let summary = run_hitl_soak(handle, &cfg, std::future::pending(), |line| {
        logs.push(line);
    })
    .await;
    mcu_task.abort();

    assert!(
        !summary.passed(),
        "late P3 (200_500 us) with P4 (204_500 us) at max_dt=1_200 us must fail"
    );
    assert!(summary.blackout_failures >= 1);
    assert_eq!(summary.blackout_cycles_passed, 0);
    assert!(
        logs.iter().any(|l| l.contains("late P3 sample")),
        "expected late P3 diagnostic in logs: {logs:?}"
    );
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[tokio::test(start_paused = true)]
async fn hitl_soak_duplex_fails_when_stale_command_emitted_during_pause() {
    let cfg = HitlSoakConfig {
        duration_ms: 1_400,
        blackout_interval_ms: 400,
        blackout_ms: 350,
        recovery_timeout_ms: 400,
        warmup_ms: 1_000,
        report_interval_ms: 0,
        ..fast_cfg()
    };
    let (handle, _stats, mcu_task) = spawn_duplex_pair(&cfg, MockMcuFaults::default());
    let rogue_cmd = handle.command_handle();

    // Simulate a broken trunk/producer emitting commands during the blackout pause window.
    let rogue_task = tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(520)).await;
        for _ in 0..8 {
            let _ = rogue_cmd
                .set_command_mode_at(rogue_cmd.now_companion_us(), CompanionMode::HoldPosition);
            tokio::time::sleep(Duration::from_millis(25)).await;
        }
    });

    let mut logs = Vec::new();
    let summary = run_hitl_soak(handle, &cfg, std::future::pending(), |line| {
        logs.push(line);
    })
    .await;
    rogue_task.abort();
    mcu_task.abort();

    assert!(!summary.passed());
    assert!(
        summary.stale_command_violations >= 1,
        "expected stale_command_violations >= 1, got summary: {}",
        format_hitl_soak_summary(&cfg, &summary)
    );
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[tokio::test(start_paused = true)]
async fn hitl_soak_duplex_fails_on_telemetry_gap_overdue_or_early_failsafe() {
    let short_cfg = HitlSoakConfig {
        duration_ms: 1_400,
        blackout_interval_ms: 400,
        blackout_ms: 350,
        recovery_timeout_ms: 400,
        warmup_ms: 1_000,
        report_interval_ms: 0,
        ..fast_cfg()
    };

    // 1. Telemetry gap across transition (> 4 * max_loop_dt_us).
    let (h1, _, m1) = spawn_duplex_pair(
        &short_cfg,
        MockMcuFaults {
            drop_telemetry_age_window_us: Some((190_000, 206_000)),
            ..MockMcuFaults::default()
        },
    );
    let s1 = run_hitl_soak(h1, &short_cfg, std::future::pending(), |_| {}).await;
    m1.abort();
    assert!(!s1.passed());
    assert!(s1.blackout_failures >= 1);

    // 2. Overdue failsafe (+50 ms artificial command hold on MCU).
    let (h2, _, m2) = spawn_duplex_pair(
        &short_cfg,
        MockMcuFaults {
            artificial_hold_us: 50_000,
            ..MockMcuFaults::default()
        },
    );
    let s2 = run_hitl_soak(h2, &short_cfg, std::future::pending(), |_| {}).await;
    m2.abort();
    assert!(!s2.passed());
    assert!(s2.blackout_failures >= 1);

    // 3. Early failsafe at 180_000 us (<= 200_000 us).
    let (h3, _, m3) = spawn_duplex_pair(
        &short_cfg,
        MockMcuFaults {
            force_early_failsafe_at_age_us: Some(180_000),
            ..MockMcuFaults::default()
        },
    );
    let s3 = run_hitl_soak(h3, &short_cfg, std::future::pending(), |_| {}).await;
    m3.abort();
    assert!(!s3.passed());
    assert!(s3.blackout_failures >= 1);
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[tokio::test(start_paused = true)]
async fn hitl_soak_duplex_fails_on_override_reboot_error_deltas_loop_dt_and_early_stop() {
    let short_cfg = HitlSoakConfig {
        duration_ms: 1_400,
        blackout_interval_ms: 400,
        blackout_ms: 350,
        recovery_timeout_ms: 400,
        warmup_ms: 1_000,
        report_interval_ms: 0,
        ..fast_cfg()
    };

    // 1. Unexpected DirectCrsfOverride
    let (h1, _, m1) = spawn_duplex_pair(
        &short_cfg,
        MockMcuFaults {
            inject_override_after_cmds: Some(10),
            ..MockMcuFaults::default()
        },
    );
    let s1 = run_hitl_soak(h1, &short_cfg, std::future::pending(), |_| {}).await;
    m1.abort();
    assert!(!s1.passed());
    assert!(s1.unexpected_overrides >= 1);

    // 2. MCU reboot mid-soak
    let (h2, _, m2) = spawn_duplex_pair(
        &short_cfg,
        MockMcuFaults {
            reboot_after_cmds: Some(12),
            ..MockMcuFaults::default()
        },
    );
    let s2 = run_hitl_soak(h2, &short_cfg, std::future::pending(), |_| {}).await;
    m2.abort();
    assert!(!s2.passed());
    assert!(s2.mcu_reboots >= 1);

    // 3. Post-warmup CRC error delta
    let (h3, _, m3) = spawn_duplex_pair(
        &short_cfg,
        MockMcuFaults {
            bump_crc_after_cmds: Some(12),
            ..MockMcuFaults::default()
        },
    );
    let s3 = run_hitl_soak(h3, &short_cfg, std::future::pending(), |_| {}).await;
    m3.abort();
    assert!(!s3.passed());
    assert_eq!(s3.delta_crc_errors, 1);

    // 4. Post-warmup IMU fault delta
    let (h4, _, m4) = spawn_duplex_pair(
        &short_cfg,
        MockMcuFaults {
            bump_imu_fault_after_cmds: Some(12),
            ..MockMcuFaults::default()
        },
    );
    let s4 = run_hitl_soak(h4, &short_cfg, std::future::pending(), |_| {}).await;
    m4.abort();
    assert!(!s4.passed());
    assert_eq!(s4.delta_imu_faults, 1);

    // 5. Companion RX decode error delta
    let (h5, _, m5) = spawn_duplex_pair(
        &short_cfg,
        MockMcuFaults {
            inject_corrupt_rx_after_cmds: Some(12),
            ..MockMcuFaults::default()
        },
    );
    let s5 = run_hitl_soak(h5, &short_cfg, std::future::pending(), |_| {}).await;
    m5.abort();
    assert!(!s5.passed());
    assert!(s5.delta_rx_decode_errors >= 1);

    // 6. Excessive max_loop_dt_us (> cfg.max_loop_dt_us)
    let (h6, _, m6) = spawn_duplex_pair(
        &short_cfg,
        MockMcuFaults {
            report_max_loop_dt_us: Some(2_600),
            ..MockMcuFaults::default()
        },
    );
    let s6 = run_hitl_soak(h6, &short_cfg, std::future::pending(), |_| {}).await;
    m6.abort();
    assert!(!s6.passed());
    assert_eq!(s6.max_loop_dt_us, 2_600);

    // 7. Early shutdown signal mid-soak
    let (h7, _, m7) = spawn_duplex_pair(&short_cfg, MockMcuFaults::default());
    let (tx_stop, rx_stop) = oneshot::channel::<()>();
    let stop_task = tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(300)).await;
        let _ = tx_stop.send(());
    });
    let s7 = run_hitl_soak(
        h7,
        &short_cfg,
        async move {
            let _ = rx_stop.await;
        },
        |_| {},
    )
    .await;
    stop_task.abort();
    m7.abort();
    assert!(!s7.passed());
    assert!(!s7.completed_full_duration);

    // 8. Transport closure mid-soak
    let (h8, _, m8) = spawn_duplex_pair(
        &short_cfg,
        MockMcuFaults {
            close_stream_after_cmds: Some(10),
            ..MockMcuFaults::default()
        },
    );
    let s8 = run_hitl_soak(h8, &short_cfg, std::future::pending(), |_| {}).await;
    m8.abort();
    assert!(!s8.passed());
    assert!(s8.transport_closed);
}

/// Polls `fut` normally until `block_start_ms`, then leaves `fut` unpolled until `block_end_ms`
/// while background trunk I/O and mock MCU tasks continue advancing on Tokio's virtual clock.
async fn poll_with_unpolled_window<F, T>(fut: F, block_start_ms: u64, block_end_ms: u64) -> T
where
    F: std::future::Future<Output = T>,
{
    tokio::pin!(fut);
    let start_sleep = tokio::time::sleep(Duration::from_millis(block_start_ms));
    tokio::pin!(start_sleep);
    tokio::select! {
        res = &mut fut => return res,
        _ = &mut start_sleep => {}
    }
    if block_end_ms > block_start_ms {
        tokio::time::sleep(Duration::from_millis(block_end_ms - block_start_ms)).await;
    }
    fut.await
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[tokio::test(start_paused = true)]
async fn hitl_soak_delayed_polling_enforces_recovery_and_warmup_rx_deadlines() {
    // 1. Recovery: late P3 arrival past recovery_timeout_ms must FAIL even when processed after an
    //    unpolled window so the queued P3 sample is already waiting in tap_rx.
    let rec_cfg = HitlSoakConfig {
        duration_ms: 1_500,
        blackout_interval_ms: 400,
        blackout_ms: 350,
        recovery_timeout_ms: 200,
        warmup_ms: 1_000,
        report_interval_ms: 0,
        ..fast_cfg()
    };
    let (h_late_rec, _, m_late_rec) = spawn_duplex_pair(
        &rec_cfg,
        MockMcuFaults {
            hold_recovery_failsafe_ms: Some(220),
            // Keep telemetry silent across the deadline boundary so the first post-deadline
            // queued sample is the late P3 sample itself.
            suppress_telemetry_ticks: Some((950, 1_005)),
            ..MockMcuFaults::default()
        },
    );
    let mut late_rec_logs = Vec::new();
    let s_late_rec = poll_with_unpolled_window(
        run_hitl_soak(h_late_rec, &rec_cfg, std::future::pending(), |l| {
            late_rec_logs.push(l);
        }),
        920,
        1_080,
    )
    .await;
    m_late_rec.abort();
    assert!(
        !s_late_rec.passed(),
        "late recovery sample must fail even under delayed polling: {}",
        format_hitl_soak_summary(&rec_cfg, &s_late_rec)
    );
    assert!(
        s_late_rec.recovery_failures >= 1,
        "expected recovery_failures >= 1, logs:\n{}",
        late_rec_logs.join("\n")
    );
    assert_eq!(s_late_rec.blackout_cycles_passed, 0);

    // 2. Recovery: on-time P3 arrival processed late (after deadline) must PASS.
    let (h_ontime_rec, _, m_ontime_rec) = spawn_duplex_pair(
        &rec_cfg,
        MockMcuFaults {
            hold_recovery_failsafe_ms: Some(150),
            ..MockMcuFaults::default()
        },
    );
    let mut ontime_rec_logs = Vec::new();
    let s_ontime_rec = poll_with_unpolled_window(
        run_hitl_soak(h_ontime_rec, &rec_cfg, std::future::pending(), |l| {
            ontime_rec_logs.push(l);
        }),
        920,
        1_080,
    )
    .await;
    m_ontime_rec.abort();
    assert!(
        s_ontime_rec.passed(),
        "on-time recovery sample processed after deadline must pass; got {}\nlogs:\n{}",
        format_hitl_soak_summary(&rec_cfg, &s_ontime_rec),
        ontime_rec_logs.join("\n")
    );
    assert_eq!(s_ontime_rec.recovery_failures, 0);
    assert!(s_ontime_rec.blackout_cycles_passed >= 1);

    // 3. Warmup: late P3 arrival past warmup_ms must FAIL even when already queued in tap_rx.
    let warmup_cfg = HitlSoakConfig {
        duration_ms: 1_400,
        blackout_interval_ms: 400,
        blackout_ms: 350,
        recovery_timeout_ms: 400,
        warmup_ms: 400,
        report_interval_ms: 0,
        ..fast_cfg()
    };
    let (h_late_wu, _, m_late_wu) = spawn_duplex_pair(
        &warmup_cfg,
        MockMcuFaults {
            hold_initial_failsafe_until_tick: Some(430),
            suppress_telemetry_ticks: Some((395, 429)),
            ..MockMcuFaults::default()
        },
    );
    let mut late_wu_logs = Vec::new();
    let s_late_wu = poll_with_unpolled_window(
        run_hitl_soak(h_late_wu, &warmup_cfg, std::future::pending(), |l| {
            late_wu_logs.push(l);
        }),
        350,
        470,
    )
    .await;
    m_late_wu.abort();
    assert!(
        !s_late_wu.passed() && !s_late_wu.warmup_succeeded,
        "late warmup sample must fail warmup; got {}\nlogs:\n{}",
        format_hitl_soak_summary(&warmup_cfg, &s_late_wu),
        late_wu_logs.join("\n")
    );

    // 4. Warmup: on-time P3 arrival processed late (after warmup_ms) must PASS.
    let (h_ontime_wu, _, m_ontime_wu) = spawn_duplex_pair(
        &warmup_cfg,
        MockMcuFaults {
            hold_initial_failsafe_until_tick: Some(370),
            ..MockMcuFaults::default()
        },
    );
    let mut ontime_wu_logs = Vec::new();
    let s_ontime_wu = poll_with_unpolled_window(
        run_hitl_soak(h_ontime_wu, &warmup_cfg, std::future::pending(), |l| {
            ontime_wu_logs.push(l);
        }),
        350,
        470,
    )
    .await;
    m_ontime_wu.abort();
    assert!(
        s_ontime_wu.passed() && s_ontime_wu.warmup_succeeded,
        "on-time warmup sample processed late must pass; got {}\nlogs:\n{}",
        format_hitl_soak_summary(&warmup_cfg, &s_ontime_wu),
        ontime_wu_logs.join("\n")
    );
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[tokio::test(start_paused = true)]
async fn hitl_soak_detects_telemetry_outage_and_silent_tail_even_while_pongs_continue() {
    let cfg = HitlSoakConfig {
        duration_ms: 1_800,
        blackout_interval_ms: 400,
        blackout_ms: 350,
        recovery_timeout_ms: 400,
        warmup_ms: 1_000,
        report_interval_ms: 0,
        ..fast_cfg()
    };

    // 1. Silent tail: MCU stops sending McuTelemetry after blackout recovery while continuing to
    //    reply to Ping with Pong (so LinkHealthState stays Healthy). Must fail via telemetry_gaps.
    let (h_tail, _, m_tail) = spawn_duplex_pair(
        &cfg,
        MockMcuFaults {
            suppress_telemetry_ticks: Some((1_050, u64::MAX)),
            ..MockMcuFaults::default()
        },
    );
    let mut tail_logs = Vec::new();
    let s_tail = run_hitl_soak(h_tail, &cfg, std::future::pending(), |l| {
        tail_logs.push(l);
    })
    .await;
    m_tail.abort();
    assert_eq!(
        s_tail.final_state,
        LinkHealthState::Healthy,
        "continuing Pongs keep trunk health Healthy, proving telemetry freshness is tracked separately"
    );
    assert!(
        !s_tail.passed() && s_tail.telemetry_gaps == 1,
        "silent tail (> {TELEMETRY_STALE_TIMEOUT_US} us) must fail once via telemetry_gaps; got {}\nlogs:\n{}",
        format_hitl_soak_summary(&cfg, &s_tail),
        tail_logs.join("\n")
    );
    assert!(
        tail_logs
            .iter()
            .any(|l| l.contains("telemetry stream silent past")),
        "live staleness timer must fire during silent tail before completion; logs:\n{}",
        tail_logs.join("\n")
    );

    // 1b. Live timer catches telemetry silence even if stopped before soak completion.
    let (h_abort, _, m_abort) = spawn_duplex_pair(
        &cfg,
        MockMcuFaults {
            suppress_telemetry_ticks: Some((200, u64::MAX)),
            ..MockMcuFaults::default()
        },
    );
    let (tx_stop, rx_stop) = oneshot::channel::<()>();
    let stop_task = tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(500)).await;
        let _ = tx_stop.send(());
    });
    let s_abort = run_hitl_soak(
        h_abort,
        &cfg,
        async move {
            let _ = rx_stop.await;
        },
        |_| {},
    )
    .await;
    stop_task.abort();
    m_abort.abort();
    assert_eq!(s_abort.telemetry_gaps, 1);
    assert!(!s_abort.passed());

    // 2. Mid-run telemetry outage (> 200 ms) followed by resumed telemetry while Pongs continue.
    let (h_mid, _, m_mid) = spawn_duplex_pair(
        &cfg,
        MockMcuFaults {
            suppress_telemetry_ticks: Some((1_050, 1_310)),
            ..MockMcuFaults::default()
        },
    );
    let mut mid_logs = Vec::new();
    let s_mid = run_hitl_soak(h_mid, &cfg, std::future::pending(), |l| {
        mid_logs.push(l);
    })
    .await;
    m_mid.abort();
    assert_eq!(s_mid.final_state, LinkHealthState::Healthy);
    assert!(
        !s_mid.passed() && s_mid.telemetry_gaps >= 1,
        "mid-run telemetry outage followed by resumed telemetry must fail; got {}\nlogs:\n{}",
        format_hitl_soak_summary(&cfg, &s_mid),
        mid_logs.join("\n")
    );

    // 3. Uninterrupted control with the same config passes with telemetry_gaps == 0.
    let (h_ctrl, _, m_ctrl) = spawn_duplex_pair(&cfg, MockMcuFaults::default());
    let s_ctrl = run_hitl_soak(h_ctrl, &cfg, std::future::pending(), |_| {}).await;
    m_ctrl.abort();
    assert!(
        s_ctrl.passed() && s_ctrl.telemetry_gaps == 0,
        "uninterrupted control must pass with telemetry_gaps=0; got {}",
        format_hitl_soak_summary(&cfg, &s_ctrl)
    );
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[tokio::test(start_paused = true)]
async fn hitl_soak_counts_transient_crsf_override_during_warmup() {
    let cfg = HitlSoakConfig {
        duration_ms: 1_400,
        blackout_interval_ms: 400,
        blackout_ms: 350,
        recovery_timeout_ms: 400,
        warmup_ms: 1_000,
        report_interval_ms: 0,
        ..fast_cfg()
    };
    let (handle, _, mcu_task) = spawn_duplex_pair(
        &cfg,
        MockMcuFaults {
            // Pulse DirectCrsfOverride during warmup before P3 warmup completes, then release it
            // cleanly so warmup still succeeds and the soak runs to completion.
            transient_override_ticks: Some((12, 80)),
            ..MockMcuFaults::default()
        },
    );
    let summary = run_hitl_soak(handle, &cfg, std::future::pending(), |_| {}).await;
    mcu_task.abort();
    assert!(
        summary.warmup_succeeded,
        "transient warmup override should release cleanly so warmup still succeeds"
    );
    assert!(
        summary.unexpected_overrides >= 1,
        "transient P1 override during warmup must be counted; got {}",
        format_hitl_soak_summary(&cfg, &summary)
    );
    assert!(!summary.passed());
}

// spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
#[tokio::test(start_paused = true)]
async fn hitl_soak_inclusive_minimum_duration_runs_cycle_even_with_late_wakeup() {
    let args: Vec<String> = [
        "--duration-s",
        "2",
        "--blackout-interval-s",
        "1",
        "--report-interval-s",
        "0",
    ]
    .into_iter()
    .map(String::from)
    .collect();
    let cfg = parse_hitl_soak_args(&args).expect("inclusive minimum duration must parse");
    assert_eq!(cfg.duration_ms, 2_000);
    assert_eq!(cfg.blackout_interval_ms, 1_000);
    assert_eq!(cfg.blackout_ms, 500);
    assert_eq!(cfg.recovery_timeout_ms, 500);

    // Delay wakeup across next_blackout_at (~1040 ms) AND hold recovery P3 until ~470 ms into
    // recovery (past soak_ends_at ~2040 ms, still within recovery_timeout_ms = 500 ms) so the
    // scheduled cycle both starts despite the late wakeup and completes past soak_ends_at.
    let (handle, _, mcu_task) = spawn_duplex_pair(
        &cfg,
        MockMcuFaults {
            hold_recovery_failsafe_ms: Some(460),
            ..MockMcuFaults::default()
        },
    );
    let mut logs = Vec::new();
    let summary = poll_with_unpolled_window(
        run_hitl_soak(handle, &cfg, std::future::pending(), |l| logs.push(l)),
        1_020,
        1_065,
    )
    .await;
    mcu_task.abort();
    assert!(
        summary.passed(),
        "inclusive minimum duration with late wakeup must complete its 1 scheduled cycle and pass; got {}\nlogs:\n{}",
        format_hitl_soak_summary(&cfg, &summary),
        logs.join("\n")
    );
    assert_eq!(summary.blackout_cycles_attempted, 1);
    assert_eq!(summary.blackout_cycles_passed, 1);
    assert!(summary.completed_full_duration);
}
