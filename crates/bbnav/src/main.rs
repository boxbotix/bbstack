// SPDX-License-Identifier: Apache-2.0 OR MIT

use bbnav::{
    LinkHealthState, SimulatedMcuEndpoint, TrunkConfig, parse_soak_args, parse_trunk_args,
    run_soak, spawn_serial_trunk,
};
use std::process::ExitCode;
use std::time::Duration;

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

        if let Some(duration_ms) = cfg.duration_ms {
            tokio::time::sleep(Duration::from_millis(duration_ms)).await;
            let snap = handle.shutdown().await;
            println!(
                "bbnav trunk: port={} baud={} state={:?} clock_locked={} offset_us={} rtt_us={} rx_ok={} rx_telem={} rx_err={} tx_pings={} tx_cmds={} mcu_crc_err={} mcu_failsafes={}",
                cfg.serial_port,
                cfg.baud_rate,
                snap.state,
                snap.clock_locked,
                snap.offset_us.unwrap_or(0),
                snap.last_rtt_us.unwrap_or(0),
                snap.rx_frames_ok,
                snap.rx_telemetry_frames,
                snap.rx_decode_errors,
                snap.tx_pings_sent,
                snap.tx_commands_sent,
                snap.mcu_crc_error_count,
                snap.mcu_failsafe_count,
            );
            return if snap.state == LinkHealthState::Healthy {
                ExitCode::SUCCESS
            } else {
                ExitCode::FAILURE
            };
        }

        let mut health_rx = handle.health_receiver();
        while health_rx.changed().await.is_ok() {
            let snap = *health_rx.borrow();
            if snap.state == LinkHealthState::Stale && snap.rx_frames_ok == 0 {
                break;
            }
        }
        let snap = handle.shutdown().await;
        if snap.state == LinkHealthState::Healthy {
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
