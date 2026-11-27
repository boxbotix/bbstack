// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        None => {
            println!("bbsim v{} initialized", env!("CARGO_PKG_VERSION"));
            ExitCode::SUCCESS
        }
        // Retired here so a caller checking the exit status never mistakes it for a passing run.
        Some("fault-soak") => {
            eprintln!("bbsim: `fault-soak` moved to `bbnav fault-soak` (#47)");
            ExitCode::from(2)
        }
        Some(other) => {
            eprintln!("bbsim: unknown command `{other}`");
            ExitCode::from(2)
        }
    }
}
