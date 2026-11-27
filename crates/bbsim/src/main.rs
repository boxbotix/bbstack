// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::process::ExitCode;

#[cfg(unix)]
use bbwire::VehicleDomain;

#[cfg(unix)]
const MCU_USAGE: &str = "usage: bbsim mcu --pty [--domain rover|quad|boat]";

/// Parses `mcu` arguments after the subcommand; `--pty` is required.
#[cfg(unix)]
fn parse_mcu_args(args: &[String]) -> Result<VehicleDomain, String> {
    let mut pty = false;
    let mut domain = VehicleDomain::Rover;
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--pty" => pty = true,
            "--domain" => {
                domain = match it.next().map(String::as_str) {
                    Some("rover") => VehicleDomain::Rover,
                    Some("quad") => VehicleDomain::Quadcopter,
                    Some("boat") => VehicleDomain::SurfaceBoat,
                    Some(other) => return Err(format!("unknown domain `{other}`")),
                    None => return Err("missing value for --domain".to_string()),
                };
            }
            other => return Err(format!("unknown argument `{other}`")),
        }
    }
    if !pty {
        return Err("`--pty` is required".to_string());
    }
    Ok(domain)
}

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
        #[cfg(unix)]
        Some("mcu") => match parse_mcu_args(&args[1..]) {
            Ok(domain) => match bbsim::pty_mcu::run_pty_mcu(domain, &mut std::io::stdout()) {
                Ok(()) => ExitCode::SUCCESS,
                Err(e) => {
                    eprintln!("bbsim mcu: {e}");
                    ExitCode::FAILURE
                }
            },
            Err(e) => {
                eprintln!("bbsim mcu: {e}\n{MCU_USAGE}");
                ExitCode::from(2)
            }
        },
        // The physics and reflex library builds everywhere; only the pty runner needs Unix.
        #[cfg(not(unix))]
        Some("mcu") => {
            eprintln!("bbsim mcu: pseudo-terminals need a Unix host");
            ExitCode::from(2)
        }
        Some(other) => {
            eprintln!("bbsim: unknown command `{other}`");
            ExitCode::from(2)
        }
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;

    fn parse(args: &[&str]) -> Result<VehicleDomain, String> {
        parse_mcu_args(&args.iter().map(ToString::to_string).collect::<Vec<_>>())
    }

    // spec: sitl-physics / Pseudo-terminal simulated MCU for the unchanged companion trunk binary
    #[test]
    fn mcu_args_require_pty_and_a_known_domain() {
        assert_eq!(parse(&["--pty"]), Ok(VehicleDomain::Rover));
        assert_eq!(
            parse(&["--pty", "--domain", "quad"]),
            Ok(VehicleDomain::Quadcopter)
        );
        assert_eq!(
            parse(&["--domain", "boat", "--pty"]),
            Ok(VehicleDomain::SurfaceBoat)
        );
        assert!(parse(&[]).is_err());
        assert!(parse(&["--pty", "--domain", "plane"]).is_err());
        assert!(parse(&["--pty", "--domain"]).is_err());
        assert!(parse(&["--pty", "--serial"]).is_err());
    }
}
