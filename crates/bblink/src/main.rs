// SPDX-License-Identifier: Apache-2.0 OR MIT
#![forbid(unsafe_code)]

//! `bblink` CLI entry point (opens zero IPC sockets unless `--ground-ipc` or `--vehicle-ipc` is
//! explicitly configured per `openspec/specs/bblink-ipc/spec.md`).

use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        println!(
            "bblink v{} initialized (no --ground-ipc or --vehicle-ipc configured; zero sockets opened)",
            env!("CARGO_PKG_VERSION")
        );
        return ExitCode::SUCCESS;
    }
    eprintln!(
        "bblink CLI accepts daemon configuration via library API or empty unconfigured invocation; unexpected args: {args:?}"
    );
    ExitCode::from(2)
}
