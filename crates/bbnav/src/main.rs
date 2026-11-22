// SPDX-License-Identifier: Apache-2.0 OR MIT

use bbnav::{SimulatedMcuEndpoint, parse_soak_args, run_soak};
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("soak") {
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

        return if summary.passed() {
            ExitCode::SUCCESS
        } else {
            ExitCode::FAILURE
        };
    }

    println!("bbnav v{} initialized", env!("CARGO_PKG_VERSION"));
    ExitCode::SUCCESS
}
