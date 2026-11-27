// SPDX-License-Identifier: Apache-2.0 OR MIT

use bbnav::mcap_log::{McapRecorder, run_mcap_recorder, start_foxglove_live};
use bbnav::{
    SimulatedMcuEndpoint, TrunkConfig, drive_trunk_until_exit, parse_soak_args, parse_trunk_args,
    run_soak, spawn_serial_trunk,
};
use std::fs::File;
use std::io::BufWriter;
use std::process::ExitCode;
use std::time::{SystemTime, UNIX_EPOCH};

fn run_trunk_cli(cfg: TrunkConfig) -> ExitCode {
    let runtime = match tokio::runtime::Builder::new_multi_thread()
        .enable_io()
        .enable_time()
        .build()
    {
        Ok(rt) => rt,
        Err(err) => {
            eprintln!("bbnav trunk runtime error: {err}");
            return ExitCode::FAILURE;
        }
    };

    // Open the recording before the trunk so a bad path fails before any link traffic.
    let mcap_file = match cfg.mcap_out.as_ref().map(File::create).transpose() {
        Ok(f) => f.map(BufWriter::new),
        Err(err) => {
            eprintln!("bbnav trunk --mcap-out error: {err}");
            return ExitCode::FAILURE;
        }
    };

    runtime.block_on(async move {
        let handle = match spawn_serial_trunk(cfg.clone()) {
            Ok(h) => h,
            Err(err) => {
                eprintln!(
                    "bbnav trunk open error ({} @ {} baud): {err}",
                    cfg.serial_port, cfg.baud_rate
                );
                return ExitCode::FAILURE;
            }
        };

        let recorder_task = match mcap_file {
            None => None,
            Some(file) => {
                let wall_clock_unix_ns = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map_or(0, |d| u64::try_from(d.as_nanos()).unwrap_or(u64::MAX));
                let recorder = match McapRecorder::new(
                    file,
                    cfg.sysid,
                    wall_clock_unix_ns,
                    handle.now_companion_us(),
                ) {
                    Ok(r) => r,
                    Err(err) => {
                        eprintln!("bbnav trunk --mcap-out error: {err}");
                        return ExitCode::FAILURE;
                    }
                };
                let rx = handle
                    .tap_receiver()
                    .expect("--mcap-out enables the trunk tap");
                Some(tokio::task::spawn_blocking(move || {
                    run_mcap_recorder(rx, recorder)
                }))
            }
        };
        let live = match cfg.foxglove_listen {
            None => None,
            Some(addr) => {
                let rx = handle
                    .tap_receiver()
                    .expect("--foxglove-listen enables the trunk tap");
                match start_foxglove_live(addr, rx).await {
                    Ok(live) => Some(live),
                    Err(err) => {
                        eprintln!("bbnav trunk --foxglove-listen {addr} error: {err}");
                        return ExitCode::FAILURE;
                    }
                }
            }
        };

        let outcome = drive_trunk_until_exit(handle, cfg.duration_ms).await;
        let mut recording_ok = true;
        if let Some(task) = recorder_task {
            match task.await {
                Ok(Ok((_, summary))) => println!(
                    "bbnav mcap: path={} messages={} dropped={}",
                    cfg.mcap_out.as_ref().map_or_else(String::new, |p| p.display().to_string()),
                    summary.messages,
                    summary.dropped
                ),
                Ok(Err(err)) => {
                    eprintln!("bbnav mcap recorder error: {err}");
                    recording_ok = false;
                }
                Err(err) => {
                    eprintln!("bbnav mcap recorder task error: {err}");
                    recording_ok = false;
                }
            }
        }
        if let Some(live) = live {
            let summary = live.stop().await;
            println!(
                "bbnav foxglove: messages={} dropped={}",
                summary.messages, summary.dropped
            );
        }
        let snap = outcome.snapshot;
        let imu_age_str = snap
            .mcu_imu_sample_age_us
            .map_or_else(|| "none".to_string(), |v| v.to_string());
        println!(
            "bbnav trunk: port={} baud={} bench_hold={} state={:?} transport_closed={} clock_locked={} offset_us={} rtt_us={} rx_ok={} rx_telem={} rx_err={} rx_mismatch={} tx_pings={} tx_hellos={} tx_cmds={} mcu_crc_err={} mcu_schema_err={} mcu_failsafes={} mcu_imu_avail={} mcu_imu_ok={} mcu_imu_age_us={} mcu_imu_faults={}",
            cfg.serial_port,
            cfg.baud_rate,
            cfg.bench_hold,
            snap.state,
            snap.transport_closed,
            snap.clock_locked,
            snap.offset_us.unwrap_or(0),
            snap.last_rtt_us.unwrap_or(0),
            snap.rx_frames_ok,
            snap.rx_telemetry_frames,
            snap.rx_decode_errors,
            snap.rx_schema_mismatches,
            snap.tx_pings_sent,
            snap.tx_hellos_sent,
            snap.tx_commands_sent,
            snap.mcu_crc_error_count,
            snap.mcu_schema_mismatch_count,
            snap.mcu_failsafe_count,
            snap.mcu_imu_available,
            snap.mcu_imu_latest_ok,
            imu_age_str,
            snap.mcu_imu_fault_count,
        );
        if outcome.healthy && recording_ok {
            ExitCode::SUCCESS
        } else {
            ExitCode::FAILURE
        }
    })
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("soak") => {
            let cfg = match parse_soak_args(&args[1..]) {
                Ok(cfg) => cfg,
                Err(err) => {
                    eprintln!("bbnav soak argument error: {err}");
                    return ExitCode::from(2);
                }
            };
            let mut endpoint = SimulatedMcuEndpoint::new(420_000, 180);
            let mut summary = run_soak(&cfg, &mut endpoint);
            summary.envelope_violations += endpoint.envelope_violations();

            println!(
                "bbnav soak: ticks={} clock_locked={} rtt_us={} offset_us={} rtt_rejects={} telemetry_frames={} failsafe_count={} crc_error_count={} max_loop_dt_us={} blackout_to_failsafe_us={} recovered={} passed={}",
                summary.ticks,
                summary.clock_locked,
                summary.last_rtt_us.unwrap_or(0),
                summary.estimated_offset_us.unwrap_or(0),
                summary.clock_sync_rejected_samples,
                summary.telemetry_frames,
                summary.failsafe_count,
                summary.crc_error_count,
                summary.max_loop_dt_us,
                summary.observed_blackout_to_failsafe_us.unwrap_or(u64::MAX),
                summary.recovered_after_blackout,
                summary.passed()
            );

            if summary.passed() {
                ExitCode::SUCCESS
            } else {
                ExitCode::FAILURE
            }
        }
        Some("trunk") => match parse_trunk_args(&args[1..]) {
            Ok(cfg) => run_trunk_cli(cfg),
            Err(err) => {
                eprintln!("bbnav trunk argument error: {err}");
                ExitCode::from(2)
            }
        },
        _ => {
            println!("bbnav v{} initialized", env!("CARGO_PKG_VERSION"));
            ExitCode::SUCCESS
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // spec: wire-link / Companion trunk exclusive port lock, Stale TX buffer purge, and opt-in Gate-3 bench producer
    #[test]
    fn run_trunk_cli_returns_failure_when_serial_port_cannot_open() {
        let cfg = TrunkConfig {
            serial_port: "/dev/bbstack-nonexistent-serial-port-test".to_string(),
            duration_ms: Some(10),
            ..TrunkConfig::default()
        };
        assert_eq!(run_trunk_cli(cfg), ExitCode::FAILURE);
    }
}
