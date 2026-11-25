// SPDX-License-Identifier: Apache-2.0 OR MIT

use bbsim::run_fault_campaign;
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("fault-soak") {
        let report = run_fault_campaign(0xB07B_071C_5EED_0001, 100_000);
        println!(
            "bbsim fault-soak: ticks={} max_blackout_us={} max_deadman_us={} failsafes={} crc_errs={} schema_errs={} max_dt_us={} ok={}",
            report.ticks_executed,
            report.max_blackout_to_failsafe_us,
            report.max_stale_teleop_to_zero_us,
            report.failsafe_transitions,
            report.crc_error_count,
            report.schema_mismatch_count,
            report.max_loop_dt_us,
            report.invariants_hold()
        );
        return if report.invariants_hold() {
            ExitCode::SUCCESS
        } else {
            ExitCode::FAILURE
        };
    }

    println!("bbsim v{} initialized", env!("CARGO_PKG_VERSION"));
    ExitCode::SUCCESS
}
