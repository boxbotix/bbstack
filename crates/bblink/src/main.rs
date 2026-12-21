// SPDX-License-Identifier: Apache-2.0 OR MIT
#![forbid(unsafe_code)]

//! `bblink` CLI entry point supporting passive unconfigured startup (zero sockets opened) and
//! opt-in `--ground-ipc` and `--vehicle-ipc` authenticated IP/UDP C2+telemetry daemons (`#168`).

use std::collections::HashMap;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::process::ExitCode;

use bblink::daemon::{
    GroundDaemonConfig, MonotonicClock, RfPeerConfig, VehicleDaemonConfig, start_ground_daemon,
    start_vehicle_daemon,
};
use bblink::ipc::{IpcLinkTier, RedactedSigningKey, parse_hex_bytes};
use bblink::scheduler::VehicleRoute;
use bbwire::VehicleDomain;

#[derive(Debug)]
enum CliMode {
    Passive,
    Help,
    Ground(GroundDaemonConfig),
    Vehicle(VehicleDaemonConfig),
}

fn parse_domain(raw: &str) -> Result<VehicleDomain, String> {
    match raw.to_ascii_lowercase().as_str() {
        "quad" | "quadcopter" => Ok(VehicleDomain::Quadcopter),
        "rover" => Ok(VehicleDomain::Rover),
        "boat" | "usv" | "surfaceboat" => Ok(VehicleDomain::SurfaceBoat),
        "biped" => Ok(VehicleDomain::Biped),
        "quadruped" => Ok(VehicleDomain::Quadruped),
        _ => Err(format!(
            "unknown vehicle domain '{raw}' (expected quad|rover|boat|biped|quadruped)"
        )),
    }
}

/// Parses a ground `--vehicle` spec: `<sysid>:<dest_hash_32hex>:<domain>:<pubkey_64hex>:<udp_addr>`.
fn parse_vehicle_spec(spec: &str) -> Result<(VehicleRoute, RfPeerConfig), String> {
    let mut parts = spec.splitn(5, ':');
    let sysid_str = parts
        .next()
        .ok_or_else(|| format!("--vehicle '{spec}' missing sysid"))?;
    let dest_hex = parts
        .next()
        .ok_or_else(|| format!("--vehicle '{spec}' missing dest_hash"))?;
    let domain_str = parts
        .next()
        .ok_or_else(|| format!("--vehicle '{spec}' missing domain"))?;
    let pubkey_hex = parts
        .next()
        .ok_or_else(|| format!("--vehicle '{spec}' missing pubkey"))?;
    let udp_str = parts
        .next()
        .ok_or_else(|| format!("--vehicle '{spec}' missing udp_addr"))?;

    let sysid: u8 = sysid_str
        .parse()
        .map_err(|_| format!("invalid --vehicle sysid '{sysid_str}'"))?;
    let dest_hash = parse_hex_bytes::<16>(dest_hex, "--vehicle dest_hash")?;
    let domain = parse_domain(domain_str)?;
    let pubkey = parse_hex_bytes::<32>(pubkey_hex, "--vehicle pubkey")?;
    let udp_addr: SocketAddr = udp_str
        .parse()
        .map_err(|e| format!("invalid --vehicle udp_addr '{udp_str}': {e}"))?;

    Ok((
        VehicleRoute {
            sysid,
            dest_hash,
            domain,
        },
        RfPeerConfig {
            dest_hash,
            pubkey,
            udp_addr,
        },
    ))
}

fn next_arg<'a>(args: &'a [String], i: &mut usize, flag: &str) -> Result<&'a str, String> {
    *i += 1;
    args.get(*i)
        .map(String::as_str)
        .ok_or_else(|| format!("{flag} requires a value"))
}

fn parse_cli_args(args: &[String]) -> Result<CliMode, String> {
    if args.is_empty() {
        return Ok(CliMode::Passive);
    }

    let mut ground_ipc: Option<PathBuf> = None;
    let mut vehicle_ipc: Option<PathBuf> = None;
    let mut local_dest_hash: Option<[u8; 16]> = None;
    let mut local_key_path: Option<PathBuf> = None;
    let mut udp_bind: Option<SocketAddr> = None;
    let mut authorized_client_pubkey: Option<[u8; 32]> = None;
    let mut vehicle_specs: Vec<(VehicleRoute, RfPeerConfig)> = Vec::new();

    // Vehicle-only fields.
    let mut sysid: Option<u8> = None;
    let mut domain: Option<VehicleDomain> = None;
    let mut ground_dest_hash: Option<[u8; 16]> = None;
    let mut ground_pubkey: Option<[u8; 32]> = None;
    let mut ground_udp: Option<SocketAddr> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => return Ok(CliMode::Help),
            "--ground-ipc" => {
                ground_ipc = Some(PathBuf::from(next_arg(args, &mut i, "--ground-ipc")?));
            }
            "--vehicle-ipc" => {
                vehicle_ipc = Some(PathBuf::from(next_arg(args, &mut i, "--vehicle-ipc")?));
            }
            "--local-dest-hash" => {
                let raw = next_arg(args, &mut i, "--local-dest-hash")?;
                local_dest_hash = Some(parse_hex_bytes::<16>(raw, "--local-dest-hash")?);
            }
            "--local-key" => {
                local_key_path = Some(PathBuf::from(next_arg(args, &mut i, "--local-key")?));
            }
            "--udp-bind" => {
                let raw = next_arg(args, &mut i, "--udp-bind")?;
                udp_bind = Some(
                    raw.parse()
                        .map_err(|e| format!("invalid --udp-bind '{raw}': {e}"))?,
                );
            }
            "--authorized-client-pubkey" => {
                let raw = next_arg(args, &mut i, "--authorized-client-pubkey")?;
                authorized_client_pubkey =
                    Some(parse_hex_bytes::<32>(raw, "--authorized-client-pubkey")?);
            }
            "--vehicle" => {
                let raw = next_arg(args, &mut i, "--vehicle")?;
                vehicle_specs.push(parse_vehicle_spec(raw)?);
            }
            "--sysid" => {
                let raw = next_arg(args, &mut i, "--sysid")?;
                sysid = Some(
                    raw.parse()
                        .map_err(|_| format!("invalid --sysid '{raw}'"))?,
                );
            }
            "--domain" => {
                let raw = next_arg(args, &mut i, "--domain")?;
                domain = Some(parse_domain(raw)?);
            }
            "--ground-dest-hash" => {
                let raw = next_arg(args, &mut i, "--ground-dest-hash")?;
                ground_dest_hash = Some(parse_hex_bytes::<16>(raw, "--ground-dest-hash")?);
            }
            "--ground-pubkey" => {
                let raw = next_arg(args, &mut i, "--ground-pubkey")?;
                ground_pubkey = Some(parse_hex_bytes::<32>(raw, "--ground-pubkey")?);
            }
            "--ground-udp" => {
                let raw = next_arg(args, &mut i, "--ground-udp")?;
                ground_udp = Some(
                    raw.parse()
                        .map_err(|e| format!("invalid --ground-udp '{raw}': {e}"))?,
                );
            }
            other => return Err(format!("unknown argument '{other}'")),
        }
        i += 1;
    }

    match (ground_ipc, vehicle_ipc) {
        (Some(_), Some(_)) => Err("--ground-ipc and --vehicle-ipc are mutually exclusive".into()),
        (None, None) => {
            Err("must specify either --ground-ipc <path> or --vehicle-ipc <path>".into())
        }
        (Some(ipc_path), None) => {
            if sysid.is_some()
                || domain.is_some()
                || ground_dest_hash.is_some()
                || ground_pubkey.is_some()
                || ground_udp.is_some()
            {
                return Err(
                    "--sysid/--domain/--ground-* flags are only valid with --vehicle-ipc".into(),
                );
            }
            let local_dest_hash =
                local_dest_hash.ok_or("--ground-ipc requires --local-dest-hash <32-hex>")?;
            let local_key_path =
                local_key_path.ok_or("--ground-ipc requires --local-key <0600-path>")?;
            let udp_bind = udp_bind.ok_or("--ground-ipc requires --udp-bind <addr:port>")?;
            let client_pub = authorized_client_pubkey
                .ok_or("--ground-ipc requires --authorized-client-pubkey <64-hex>")?;
            if vehicle_specs.is_empty() {
                return Err("--ground-ipc requires at least one --vehicle <sysid:dest_hash:domain:pubkey:udp_addr>".into());
            }
            let local_key = RedactedSigningKey::load_0600_file(&local_key_path)?;
            let mut vehicles = Vec::with_capacity(vehicle_specs.len());
            let mut rf_peers = Vec::with_capacity(vehicle_specs.len());
            let mut initial_vehicle_tiers = HashMap::with_capacity(vehicle_specs.len());
            for (route, peer) in vehicle_specs {
                initial_vehicle_tiers.insert(route.sysid, IpcLinkTier::Unavailable);
                vehicles.push(route);
                rf_peers.push(peer);
            }
            Ok(CliMode::Ground(GroundDaemonConfig {
                local_dest_hash,
                local_key,
                udp_bind,
                ground_ipc_path: Some(ipc_path),
                authorized_bbops_pubkey: Some(client_pub),
                vehicles,
                rf_peers,
                initial_vehicle_tiers,
                clock: MonotonicClock::host_monotonic(),
                test_tx_delay_ms: 0,
            }))
        }
        (None, Some(ipc_path)) => {
            if !vehicle_specs.is_empty() {
                return Err("--vehicle is only valid with --ground-ipc".into());
            }
            let sysid = sysid.ok_or("--vehicle-ipc requires --sysid <1..=254>")?;
            let domain = domain
                .ok_or("--vehicle-ipc requires --domain <quad|rover|boat|biped|quadruped>")?;
            let local_dest_hash =
                local_dest_hash.ok_or("--vehicle-ipc requires --local-dest-hash <32-hex>")?;
            let local_key_path =
                local_key_path.ok_or("--vehicle-ipc requires --local-key <0600-path>")?;
            let udp_bind = udp_bind.ok_or("--vehicle-ipc requires --udp-bind <addr:port>")?;
            let client_pub = authorized_client_pubkey
                .ok_or("--vehicle-ipc requires --authorized-client-pubkey <64-hex>")?;
            let ground_dest_hash =
                ground_dest_hash.ok_or("--vehicle-ipc requires --ground-dest-hash <32-hex>")?;
            let ground_pubkey =
                ground_pubkey.ok_or("--vehicle-ipc requires --ground-pubkey <64-hex>")?;
            let ground_udp = ground_udp.ok_or("--vehicle-ipc requires --ground-udp <addr:port>")?;
            let local_key = RedactedSigningKey::load_0600_file(&local_key_path)?;
            Ok(CliMode::Vehicle(VehicleDaemonConfig {
                vehicle_route: VehicleRoute {
                    sysid,
                    dest_hash: local_dest_hash,
                    domain,
                },
                local_key,
                udp_bind,
                ground_peer: RfPeerConfig {
                    dest_hash: ground_dest_hash,
                    pubkey: ground_pubkey,
                    udp_addr: ground_udp,
                },
                vehicle_ipc_path: Some(ipc_path),
                authorized_bbnav_pubkey: Some(client_pub),
                initial_link_tier: IpcLinkTier::Unavailable,
                clock: MonotonicClock::host_monotonic(),
            }))
        }
    }
}

fn print_usage() {
    println!(
        "bblink v{} — Gate-1 authenticated IP/UDP C2+telemetry daemon\n\n\
         Usage:\n\
         \tbblink                         (passive: opens zero sockets, exits 0)\n\
         \tbblink --ground-ipc <path> --local-dest-hash <32-hex> --local-key <0600-file> \\\n\
         \t       --udp-bind <addr:port> --authorized-client-pubkey <64-hex> \\\n\
         \t       --vehicle <sysid:dest_hash_32hex:domain:pubkey_64hex:udp_addr> [...]\n\
         \tbblink --vehicle-ipc <path> --sysid <1..=254> --domain <quad|rover|boat|biped|quadruped> \\\n\
         \t       --local-dest-hash <32-hex> --local-key <0600-file> --udp-bind <addr:port> \\\n\
         \t       --authorized-client-pubkey <64-hex> --ground-dest-hash <32-hex> \\\n\
         \t       --ground-pubkey <64-hex> --ground-udp <addr:port>",
        env!("CARGO_PKG_VERSION")
    );
}

async fn shutdown_signal() {
    #[cfg(unix)]
    {
        let Ok(mut term) =
            tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
        else {
            let _ = tokio::signal::ctrl_c().await;
            return;
        };
        tokio::select! {
            _ = tokio::signal::ctrl_c() => {}
            _ = term.recv() => {}
        }
    }
    #[cfg(not(unix))]
    {
        let _ = tokio::signal::ctrl_c().await;
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mode = match parse_cli_args(&args) {
        Ok(m) => m,
        Err(err) => {
            eprintln!("bblink argument error: {err}");
            return ExitCode::from(2);
        }
    };

    match mode {
        CliMode::Passive => {
            println!(
                "bblink v{} initialized (no --ground-ipc or --vehicle-ipc configured; zero sockets opened)",
                env!("CARGO_PKG_VERSION")
            );
            ExitCode::SUCCESS
        }
        CliMode::Help => {
            print_usage();
            ExitCode::SUCCESS
        }
        CliMode::Ground(cfg) => {
            let runtime = match tokio::runtime::Builder::new_multi_thread()
                .enable_io()
                .enable_time()
                .build()
            {
                Ok(rt) => rt,
                Err(err) => {
                    eprintln!("bblink runtime error: {err}");
                    return ExitCode::FAILURE;
                }
            };
            runtime.block_on(async move {
                let handle = match start_ground_daemon(cfg).await {
                    Ok(h) => h,
                    Err(err) => {
                        eprintln!("bblink ground start error: {err}");
                        return ExitCode::FAILURE;
                    }
                };
                println!("bblink ground ready: udp={}", handle.udp_addr());
                shutdown_signal().await;
                handle.stop().await;
                ExitCode::SUCCESS
            })
        }
        CliMode::Vehicle(cfg) => {
            let runtime = match tokio::runtime::Builder::new_multi_thread()
                .enable_io()
                .enable_time()
                .build()
            {
                Ok(rt) => rt,
                Err(err) => {
                    eprintln!("bblink runtime error: {err}");
                    return ExitCode::FAILURE;
                }
            };
            runtime.block_on(async move {
                let handle = match start_vehicle_daemon(cfg).await {
                    Ok(h) => h,
                    Err(err) => {
                        eprintln!("bblink vehicle start error: {err}");
                        return ExitCode::FAILURE;
                    }
                };
                println!("bblink vehicle ready: udp={}", handle.udp_addr());
                shutdown_signal().await;
                handle.stop().await;
                ExitCode::SUCCESS
            })
        }
    }
}
