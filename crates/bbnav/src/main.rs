// SPDX-License-Identifier: Apache-2.0 OR MIT

use bbnav::mcap_log::{McapRecorder, create_recording, spawn_mcap_recorder, start_foxglove_live};
use bbnav::sitl::{SitlRunConfig, parse_sitl_args, start_sitl};
use bbnav::{
    CompanionTrunkHandle, HitlSoakConfig, PowerTelemetry, SimulatedLink, TrunkConfig,
    drive_trunk_until_exit_with_pre_shutdown, format_hitl_soak_summary, parse_hitl_soak_args,
    parse_soak_args, parse_trunk_args, run_fault_campaign, run_hitl_soak, run_soak,
    spawn_serial_trunk, start_trunk_bblink_ipc, start_trunk_dxl_u2d2, start_trunk_mavlink_udp,
    start_trunk_policy,
};
use std::io::BufWriter;
use std::process::ExitCode;
use std::time::{SystemTime, UNIX_EPOCH};

/// Completes on `SIGINT` (Ctrl-C) or, on Unix, `SIGTERM`, so `bbnav trunk` shuts the trunk down
/// and the recorder finalizes its file instead of the process dying mid-chunk.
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
        run_trunk_session(&cfg, handle, shutdown_signal()).await
    })
}

/// Runs a spawned trunk with its optional recorder and live server until `stop`, the duration,
/// or transport closure. Every fallible setup step (live listener, recording file, recording
/// header) runs before the recorder thread starts, so a failed start leaves no partial file and
/// the same path can be retried.
async fn run_trunk_session<S>(cfg: &TrunkConfig, handle: CompanionTrunkHandle, stop: S) -> ExitCode
where
    S: std::future::Future<Output = ()>,
{
    run_trunk_session_with_dxl(cfg, handle, stop, None).await
}

async fn run_trunk_session_with_dxl<S>(
    cfg: &TrunkConfig,
    handle: CompanionTrunkHandle,
    stop: S,
    dxl_override: Option<bbnav::TrunkDxlU2d2Task>,
) -> ExitCode
where
    S: std::future::Future<Output = ()>,
{
    // Take the recorder's receiver first: the first one sees every tap event since spawn.
    let recorder_rx = cfg.mcap_out.as_ref().map(|_| {
        handle
            .tap_receiver()
            .expect("--mcap-out enables the trunk tap")
    });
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
                    if let Some(dxl) = dxl_override
                        && let Err(stop_err) = dxl.stop_graceful().await
                    {
                        eprintln!("bbnav dxl-u2d2 rollback error: {stop_err}");
                    }
                    let _ = handle.shutdown().await;
                    return ExitCode::FAILURE;
                }
            }
        }
    };
    let dxl_task = match dxl_override {
        Some(task) => Some(task),
        None => match &cfg.dxl_serial {
            Some(path) => match start_trunk_dxl_u2d2(path, &handle) {
                Ok(task) => Some(task),
                Err(err) => {
                    eprintln!("bbnav trunk --dxl-serial {path} error: {err}");
                    let _ = handle.shutdown().await;
                    if let Some(live) = live {
                        let _ = live.stop().await;
                    }
                    return ExitCode::FAILURE;
                }
            },
            None => None,
        },
    };
    let mavlink_edge = if cfg.mavlink_udp.is_some() {
        match start_trunk_mavlink_udp(cfg, &handle).await {
            Ok(edge) => Some(edge),
            Err(err) => {
                eprintln!("bbnav trunk --mavlink-udp error: {err}");
                if let Some(dxl) = dxl_task
                    && let Err(stop_err) = dxl.stop_graceful().await
                {
                    eprintln!("bbnav dxl-u2d2 rollback error: {stop_err}");
                }
                let _ = handle.shutdown().await;
                if let Some(live) = live {
                    let _ = live.stop().await;
                }
                return ExitCode::FAILURE;
            }
        }
    } else {
        None
    };
    let bblink_task = if cfg.bblink_ipc.is_some() {
        match start_trunk_bblink_ipc(cfg, &handle).await {
            Ok(task) => Some(task),
            Err(err) => {
                eprintln!("bbnav trunk --bblink-ipc error: {err}");
                if let Some(dxl) = dxl_task
                    && let Err(stop_err) = dxl.stop_graceful().await
                {
                    eprintln!("bbnav dxl-u2d2 rollback error: {stop_err}");
                }
                let _ = handle.shutdown().await;
                if let Some(edge) = mavlink_edge {
                    edge.stop().await;
                }
                if let Some(live) = live {
                    let _ = live.stop().await;
                }
                return ExitCode::FAILURE;
            }
        }
    } else {
        None
    };
    let policy_task = if bblink_task.is_some() {
        // When `--bblink-ipc` and `--policy-onnx`/`--policy-config` are both set,
        // `bblink_task` owns the single 50 Hz `PolicySupervisor` so there is no competing producer.
        None
    } else {
        match (&cfg.policy_onnx, &cfg.policy_config) {
            (Some(onnx_path), Some(config_path)) => {
                match start_trunk_policy(onnx_path, config_path, &handle) {
                    Ok(task) => Some(task),
                    Err(err) => {
                        eprintln!("bbnav trunk --policy-onnx error: {err}");
                        if let Some(dxl) = dxl_task
                            && let Err(stop_err) = dxl.stop_graceful().await
                        {
                            eprintln!("bbnav dxl-u2d2 rollback error: {stop_err}");
                        }
                        let _ = handle.shutdown().await;
                        if let Some(edge) = mavlink_edge {
                            edge.stop().await;
                        }
                        if let Some(live) = live {
                            let _ = live.stop().await;
                        }
                        return ExitCode::FAILURE;
                    }
                }
            }
            _ => None,
        }
    };
    let recorder_task = match (&cfg.mcap_out, recorder_rx) {
        (Some(path), Some(rx)) => {
            let file = match create_recording(path) {
                Ok(f) => BufWriter::new(f),
                Err(err) => {
                    eprintln!("bbnav trunk --mcap-out {} error: {err}", path.display());
                    if let Some(dxl) = dxl_task
                        && let Err(err) = dxl.stop_graceful().await
                    {
                        eprintln!("bbnav dxl-u2d2 error: {err}");
                    }
                    let _ = handle.shutdown().await;
                    if let Some(bblink) = bblink_task {
                        bblink.stop().await;
                    }
                    if let Some(policy) = policy_task {
                        policy.stop().await;
                    }
                    if let Some(edge) = mavlink_edge {
                        edge.stop().await;
                    }
                    if let Some(live) = live {
                        let _ = live.stop().await;
                    }
                    return ExitCode::FAILURE;
                }
            };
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
                    eprintln!("bbnav trunk --mcap-out {} error: {err}", path.display());
                    // This run created the file; remove it so the path can be retried.
                    let _ = std::fs::remove_file(path);
                    if let Some(dxl) = dxl_task
                        && let Err(err) = dxl.stop_graceful().await
                    {
                        eprintln!("bbnav dxl-u2d2 error: {err}");
                    }
                    let _ = handle.shutdown().await;
                    if let Some(bblink) = bblink_task {
                        bblink.stop().await;
                    }
                    if let Some(policy) = policy_task {
                        policy.stop().await;
                    }
                    if let Some(edge) = mavlink_edge {
                        edge.stop().await;
                    }
                    if let Some(live) = live {
                        let _ = live.stop().await;
                    }
                    return ExitCode::FAILURE;
                }
            };
            Some(spawn_mcap_recorder(rx, recorder, |err| {
                eprintln!("bbnav mcap recorder error: {err}; recording stopped, trunk continues");
            }))
        }
        _ => None,
    };

    let mut dxl_ok = true;
    let outcome =
        drive_trunk_until_exit_with_pre_shutdown(handle, cfg.duration_ms, stop, || async {
            if let Some(dxl) = dxl_task
                && let Err(err) = dxl.stop_graceful().await
            {
                eprintln!("bbnav dxl-u2d2 error: {err}");
                dxl_ok = false;
            }
        })
        .await;
    if let Some(bblink) = bblink_task {
        bblink.stop().await;
    }
    if let Some(policy) = policy_task {
        policy.stop().await;
    }
    if let Some(edge) = mavlink_edge {
        edge.stop().await;
    }
    let mut recording_ok = true;
    if let Some(thread) = recorder_task {
        match tokio::task::spawn_blocking(move || thread.join()).await {
            Ok(Ok(Ok((_, summary)))) => println!(
                "bbnav mcap: path={} messages={} dropped={}",
                cfg.mcap_out
                    .as_ref()
                    .map_or_else(String::new, |p| p.display().to_string()),
                summary.messages,
                summary.dropped
            ),
            // Already reported when it happened.
            Ok(Ok(Err(_))) => recording_ok = false,
            Ok(Err(_)) | Err(_) => {
                eprintln!("bbnav mcap recorder thread panicked");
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
    let domain_str = snap
        .mcu_domain
        .map_or_else(|| "none".to_string(), |d| format!("{d:?}"));
    let param_status_str = snap
        .mcu_param_status
        .map_or_else(|| "none".to_string(), |s| format!("{s:?}"));
    let power_str = format_power_summary(snap.power);
    println!(
        "bbnav trunk: port={} baud={} bench_hold={} state={:?} transport_closed={} clock_locked={} offset_us={} rtt_us={} rx_ok={} rx_telem={} rx_err={} rx_mismatch={} tx_pings={} tx_hellos={} tx_cmds={} mcu_domain={} mcu_param_status={} mcu_crc_err={} mcu_schema_err={} mcu_failsafes={} mcu_imu_avail={} mcu_imu_ok={} mcu_imu_age_us={} mcu_imu_faults={} {}",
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
        domain_str,
        param_status_str,
        snap.mcu_crc_error_count,
        snap.mcu_schema_mismatch_count,
        snap.mcu_failsafe_count,
        snap.mcu_imu_available,
        snap.mcu_imu_latest_ok,
        imu_age_str,
        snap.mcu_imu_fault_count,
        power_str,
    );
    if outcome.healthy && recording_ok && dxl_ok {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn format_power_summary(power: PowerTelemetry) -> String {
    let vbat = power
        .voltage_mv()
        .map_or_else(|| "none".to_string(), |v| v.to_string());
    let ibat = power
        .current_ma()
        .map_or_else(|| "none".to_string(), |c| c.to_string());
    format!(
        "power_avail={} vbat_mv={} ibat_ma={}",
        power.is_available(),
        vbat,
        ibat,
    )
}

fn run_sitl_cli(cfg: &SitlRunConfig) -> ExitCode {
    let runtime = match tokio::runtime::Builder::new_multi_thread()
        .enable_io()
        .enable_time()
        .build()
    {
        Ok(rt) => rt,
        Err(err) => {
            eprintln!("bbnav sitl runtime error: {err}");
            return ExitCode::FAILURE;
        }
    };
    runtime.block_on(async {
        let runner = match start_sitl(cfg).await {
            Ok(runner) => runner,
            Err(err) => {
                eprintln!("bbnav sitl start error: {err}");
                return ExitCode::FAILURE;
            }
        };
        println!(
            "bbnav sitl: mavlink_udp={} vehicles={:?} sysids={:?}",
            runner.local_addr(),
            cfg.vehicles,
            runner.sysids()
        );
        match cfg.duration_ms {
            Some(ms) => {
                tokio::select! {
                    () = tokio::time::sleep(std::time::Duration::from_millis(ms)) => {}
                    () = shutdown_signal() => {}
                }
            }
            None => shutdown_signal().await,
        }
        let report = runner.shutdown_with_report().await;
        if let Some(summary) = report.mcap {
            println!(
                "bbnav mcap: path={} messages={} dropped={}",
                cfg.mcap_out
                    .as_ref()
                    .map_or_else(String::new, |p| p.display().to_string()),
                summary.total.messages,
                summary.total.dropped
            );
        }
        if let Some(summary) = report.foxglove {
            println!(
                "bbnav foxglove: messages={} dropped={}",
                summary.total.messages, summary.total.dropped
            );
        }
        let mut failed = false;
        if let Some(err) = report.mcap_error {
            eprintln!("bbnav sitl mcap recording failed: {err}");
            failed = true;
        }
        if let Some(err) = report.foxglove_error {
            eprintln!("bbnav sitl foxglove live server failed: {err}");
            failed = true;
        }
        if failed {
            ExitCode::FAILURE
        } else {
            ExitCode::SUCCESS
        }
    })
}

fn run_hitl_soak_cli(cfg: &HitlSoakConfig) -> ExitCode {
    let runtime = match tokio::runtime::Builder::new_multi_thread()
        .enable_io()
        .enable_time()
        .build()
    {
        Ok(rt) => rt,
        Err(err) => {
            eprintln!("bbnav hitl-soak runtime error: {err}");
            return ExitCode::FAILURE;
        }
    };

    runtime.block_on(async move {
        let handle = match spawn_serial_trunk(cfg.trunk_config()) {
            Ok(h) => h,
            Err(err) => {
                eprintln!(
                    "bbnav hitl-soak open error ({} @ {} baud): {err}",
                    cfg.serial_port, cfg.baud_rate
                );
                return ExitCode::FAILURE;
            }
        };
        run_hitl_soak_session(cfg, handle, shutdown_signal()).await
    })
}

async fn run_hitl_soak_session<S>(
    cfg: &HitlSoakConfig,
    handle: CompanionTrunkHandle,
    stop: S,
) -> ExitCode
where
    S: std::future::Future<Output = ()>,
{
    let summary = run_hitl_soak(handle, cfg, stop, |line| println!("{line}")).await;
    println!("{}", format_hitl_soak_summary(cfg, &summary));
    if summary.passed() {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("fault-soak") => {
            let report = run_fault_campaign(0xB07B_071C_5EED_0001, 100_000);
            println!(
                "bbnav fault-soak [IN-PROCESS SIMULATION / NO UART]: ticks={} max_blackout_us={} max_deadman_us={} failsafes={} crc_errs={} schema_errs={} max_dt_us={} ok={}",
                report.ticks_executed,
                report.max_blackout_to_failsafe_us,
                report.max_stale_teleop_to_zero_us,
                report.failsafe_transitions,
                report.crc_error_count,
                report.schema_mismatch_count,
                report.max_loop_dt_us,
                report.invariants_hold()
            );
            if report.invariants_hold() {
                ExitCode::SUCCESS
            } else {
                ExitCode::FAILURE
            }
        }
        Some("soak") => {
            let cfg = match parse_soak_args(&args[1..]) {
                Ok(cfg) => cfg,
                Err(err) => {
                    eprintln!("bbnav soak argument error: {err}");
                    return ExitCode::from(2);
                }
            };
            let mut endpoint = SimulatedLink::new(420_000, 180);
            let mut summary = run_soak(&cfg, &mut endpoint);
            summary.envelope_violations += endpoint.envelope_violations();

            println!(
                "bbnav soak [IN-PROCESS SIMULATION / NO UART]: ticks={} clock_locked={} rtt_us={} offset_us={} rtt_rejects={} telemetry_frames={} failsafe_count={} crc_error_count={} max_loop_dt_us={} blackout_to_failsafe_us={} recovered={} passed={}",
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
        Some("hitl-soak") => match parse_hitl_soak_args(&args[1..]) {
            Ok(cfg) => run_hitl_soak_cli(&cfg),
            Err(err) => {
                eprintln!("bbnav hitl-soak argument error: {err}");
                ExitCode::from(2)
            }
        },
        Some("sitl") => match parse_sitl_args(&args[1..]) {
            Ok(cfg) => run_sitl_cli(&cfg),
            Err(err) => {
                eprintln!("bbnav sitl argument error: {err}");
                ExitCode::from(2)
            }
        },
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

    // spec: telemetry-mcap / Self-describing `.mcap` flight recorder channels
    #[test]
    fn failed_start_never_truncates_an_existing_recording_or_leaves_a_new_one() {
        let dir = std::env::temp_dir().join(format!("bbnav-mcap-start-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let existing = dir.join("earlier-flight.mcap");
        std::fs::write(&existing, b"earlier flight bytes").unwrap();
        let fresh = dir.join("new-flight.mcap");
        let _ = std::fs::remove_file(&fresh);

        for path in [&existing, &fresh] {
            let cfg = TrunkConfig {
                serial_port: "/dev/bbstack-nonexistent-serial-port-test".to_string(),
                duration_ms: Some(10),
                mcap_out: Some(path.clone()),
                tap_capacity: Some(16),
                ..TrunkConfig::default()
            };
            assert_eq!(run_trunk_cli(cfg), ExitCode::FAILURE);
        }
        assert_eq!(std::fs::read(&existing).unwrap(), b"earlier flight bytes");
        assert!(!fresh.exists(), "failed start left {}", fresh.display());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    fn duplex_trunk(cfg: &TrunkConfig) -> (CompanionTrunkHandle, tokio::io::DuplexStream) {
        let (comp, mcu) = tokio::io::duplex(8192);
        let (rx, tx) = tokio::io::split(comp);
        (
            bbnav::spawn_companion_trunk_io(rx, tx, cfg.clone()).unwrap(),
            mcu,
        )
    }

    // spec: telemetry-mcap / Self-describing `.mcap` flight recorder channels
    // spec: telemetry-mcap / Read-only Foxglove WebSocket live telemetry server
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn occupied_live_port_fails_before_recording_and_the_path_can_be_retried() {
        let dir = std::env::temp_dir().join(format!("bbnav-mcap-live-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("flight.mcap");
        let _ = std::fs::remove_file(&path);
        let occupied = std::net::TcpListener::bind("127.0.0.1:0").unwrap();

        let mut cfg = TrunkConfig {
            mcap_out: Some(path.clone()),
            foxglove_listen: Some(occupied.local_addr().unwrap()),
            tap_capacity: Some(64),
            duration_ms: Some(100),
            ..TrunkConfig::default()
        };
        let (handle, _mcu) = duplex_trunk(&cfg);
        assert_eq!(
            run_trunk_session(&cfg, handle, std::future::pending()).await,
            ExitCode::FAILURE
        );
        assert!(!path.exists(), "failed start left {}", path.display());

        // Retry at the same path once the listener problem is gone: the recording is finalized.
        cfg.foxglove_listen = Some("127.0.0.1:0".parse().unwrap());
        let (handle, _mcu) = duplex_trunk(&cfg);
        // No MCU answers, so the run is unhealthy and exits non-zero even though the recording
        // succeeded; the recording must still be complete.
        assert_eq!(
            run_trunk_session(&cfg, handle, std::future::pending()).await,
            ExitCode::FAILURE
        );
        let bytes = std::fs::read(&path).unwrap();
        assert!(bytes.starts_with(b"\x89MCAP0\r\n"));
        assert!(bytes.ends_with(b"\x89MCAP0\r\n"), "recording not finalized");

        // An existing recording at the path is refused, never truncated.
        let before = std::fs::read(&path).unwrap();
        cfg.foxglove_listen = None;
        let (handle, _mcu) = duplex_trunk(&cfg);
        assert_eq!(
            run_trunk_session(&cfg, handle, std::future::pending()).await,
            ExitCode::FAILURE
        );
        assert_eq!(std::fs::read(&path).unwrap(), before);
        drop(occupied);
        std::fs::remove_dir_all(&dir).unwrap();
    }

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

    // spec: mavlink-edge / Trunk MAVLink CLI validation and pre-EKF DirectBench inputs
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn occupied_mavlink_udp_port_fails_before_recording_and_path_can_be_retried() {
        let dir = std::env::temp_dir().join(format!("bbnav-mavlink-udp-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("flight.mcap");
        let _ = std::fs::remove_file(&path);
        let occupied = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let occupied_addr = occupied.local_addr().unwrap().to_string();

        let mut cfg = TrunkConfig {
            mcap_out: Some(path.clone()),
            mavlink_udp: Some(occupied_addr),
            tap_capacity: Some(64),
            duration_ms: Some(100),
            ..TrunkConfig::default()
        };
        let (handle, _mcu) = duplex_trunk(&cfg);
        assert_eq!(
            run_trunk_session(&cfg, handle, std::future::pending()).await,
            ExitCode::FAILURE
        );
        assert!(!path.exists(), "failed UDP bind left {}", path.display());

        // Retry with an available ephemeral port at the same path: recording succeeds and finalizes.
        cfg.mavlink_udp = Some("127.0.0.1:0".to_string());
        let (handle, _mcu) = duplex_trunk(&cfg);
        assert_eq!(
            run_trunk_session(&cfg, handle, std::future::pending()).await,
            ExitCode::FAILURE
        );
        let bytes = std::fs::read(&path).unwrap();
        assert!(bytes.starts_with(b"\x89MCAP0\r\n"));
        assert!(bytes.ends_with(b"\x89MCAP0\r\n"), "recording not finalized");

        drop(occupied);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    // spec: policy-runner / 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn invalid_policy_files_fail_before_recording_and_leave_no_partial_mcap() {
        let dir = std::env::temp_dir().join(format!("bbnav-policy-start-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("flight.mcap");
        let _ = std::fs::remove_file(&path);

        // 1. Missing model/config files fail before creating any `.mcap` file.
        let cfg = TrunkConfig {
            mcap_out: Some(path.clone()),
            policy_onnx: Some(dir.join("missing.onnx")),
            policy_config: Some(dir.join("missing.json")),
            foxglove_listen: Some("127.0.0.1:0".parse().unwrap()),
            tap_capacity: Some(64),
            duration_ms: Some(100),
            ..TrunkConfig::default()
        };
        let (handle, _mcu) = duplex_trunk(&cfg);
        let code = tokio::time::timeout(
            std::time::Duration::from_secs(2),
            run_trunk_session(&cfg, handle, std::future::pending()),
        )
        .await
        .expect("bad policy startup with live server must not hang");
        assert_eq!(code, ExitCode::FAILURE);
        assert!(
            !path.exists(),
            "failed policy start left {}",
            path.display()
        );

        // 2. Valid JSON config paired with a fixture whose declared ONNX signature mismatches
        //    (e.g. 3 active joints expecting [1, 18] vs fixture [1, 21]) fails before `.mcap` creation.
        let cfg_path = dir.join("mismatch_3dof.json");
        let mismatch_cfg = bbpolicy::PolicyConfig {
            active_mask: 0b0000_0000_0000_0111,
            q_default_rad: [0.0; bbwire::MAX_JOINTS],
            q_min_rad: [-1.0; bbwire::MAX_JOINTS],
            q_max_rad: [1.0; bbwire::MAX_JOINTS],
            action_scale: [0.25; bbwire::MAX_JOINTS],
            action_clip: 1.0,
            kp_scale: [1.0; bbwire::MAX_JOINTS],
            kd_scale: [0.5; bbwire::MAX_JOINTS],
        };
        std::fs::write(&cfg_path, serde_json::to_string(&mismatch_cfg).unwrap()).unwrap();
        let onnx_fixture = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("bbpolicy")
            .join("tests")
            .join("fixtures")
            .join("mlp_4dof.onnx");
        let cfg_mismatch = TrunkConfig {
            mcap_out: Some(path.clone()),
            policy_onnx: Some(onnx_fixture),
            policy_config: Some(cfg_path),
            foxglove_listen: Some("127.0.0.1:0".parse().unwrap()),
            tap_capacity: Some(64),
            duration_ms: Some(100),
            ..TrunkConfig::default()
        };
        let (handle, _mcu) = duplex_trunk(&cfg_mismatch);
        let code = tokio::time::timeout(
            std::time::Duration::from_secs(2),
            run_trunk_session(&cfg_mismatch, handle, std::future::pending()),
        )
        .await
        .expect("mismatched ONNX startup with live server must not hang");
        assert_eq!(code, ExitCode::FAILURE);
        assert!(
            !path.exists(),
            "mismatched ONNX start left {}",
            path.display()
        );

        // 3. Existing `.mcap` path with live Foxglove enabled also fails promptly without hanging.
        std::fs::write(&path, b"earlier recording").unwrap();
        let cfg_existing = TrunkConfig {
            mcap_out: Some(path.clone()),
            foxglove_listen: Some("127.0.0.1:0".parse().unwrap()),
            tap_capacity: Some(64),
            duration_ms: Some(100),
            ..TrunkConfig::default()
        };
        let (handle, _mcu) = duplex_trunk(&cfg_existing);
        let code = tokio::time::timeout(
            std::time::Duration::from_secs(2),
            run_trunk_session(&cfg_existing, handle, std::future::pending()),
        )
        .await
        .expect("existing mcap path with live server must not hang");
        assert_eq!(code, ExitCode::FAILURE);
        assert_eq!(std::fs::read(&path).unwrap(), b"earlier recording");

        std::fs::remove_dir_all(&dir).unwrap();
    }

    // spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
    #[test]
    fn hitl_soak_cli_fails_on_unopenable_serial_port_and_bad_args() {
        let cfg = HitlSoakConfig {
            serial_port: "/dev/bbstack-nonexistent-serial-port-hitl-test".to_string(),
            duration_ms: 5_000,
            blackout_interval_ms: 1_000,
            blackout_ms: 500,
            warmup_ms: 1_000,
            ..HitlSoakConfig::default()
        };
        assert_eq!(run_hitl_soak_cli(&cfg), ExitCode::FAILURE);

        for bad_args in [
            vec!["--baud".to_string(), "115200".to_string()],
            vec!["--duration-s".to_string(), "0".to_string()],
            vec!["--blackout-ms".to_string(), "299".to_string()],
            vec![
                "--duration-s".to_string(),
                "5".to_string(),
                "--blackout-interval-s".to_string(),
                "5".to_string(),
            ],
            vec!["--max-loop-dt-us".to_string(), "999".to_string()],
            vec!["--unknown-flag".to_string(), "1".to_string()],
            vec!["--mcap-out".to_string(), "/tmp/x.mcap".to_string()],
            vec!["--duration-s".to_string()],
        ] {
            assert!(
                parse_hitl_soak_args(&bad_args).is_err(),
                "expected argument error for {bad_args:?}"
            );
        }
    }

    // spec: fault-soak / Live serial-trunk HITL soak runner and bracketed failsafe deadline verification
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn hitl_soak_session_exits_failure_on_early_shutdown_signal() {
        let cfg = HitlSoakConfig {
            duration_ms: 5_000,
            blackout_interval_ms: 1_000,
            blackout_ms: 500,
            warmup_ms: 1_000,
            report_interval_ms: 0,
            ..HitlSoakConfig::default()
        };
        let (handle, _mcu) = duplex_trunk(&cfg.trunk_config());
        assert_eq!(
            run_hitl_soak_session(&cfg, handle, async {}).await,
            ExitCode::FAILURE
        );
    }

    // spec: wire-link / Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn invalid_bblink_ipc_startup_fails_before_recording_and_leaves_no_partial_mcap() {
        let dir = std::env::temp_dir().join(format!("bbnav-bblink-start-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("flight.mcap");
        let _ = std::fs::remove_file(&path);
        let key_path = dir.join("client.key");
        std::fs::write(&key_path, [0x22u8; 32]).unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&key_path, std::fs::Permissions::from_mode(0o600)).unwrap();
        }

        let cfg = TrunkConfig {
            mcap_out: Some(path.clone()),
            bblink_ipc: Some(dir.join("missing.sock")),
            bblink_client_key: Some(key_path),
            bblink_server_pubkey: Some("33".repeat(32)),
            foxglove_listen: Some("127.0.0.1:0".parse().unwrap()),
            tap_capacity: Some(64),
            duration_ms: Some(100),
            ..TrunkConfig::default()
        };
        let (handle, _mcu) = duplex_trunk(&cfg);
        let code = tokio::time::timeout(
            std::time::Duration::from_secs(2),
            run_trunk_session(&cfg, handle, std::future::pending()),
        )
        .await
        .expect("bad bblink-ipc startup with live server must not hang");
        assert_eq!(code, ExitCode::FAILURE);
        assert!(
            !path.exists(),
            "failed bblink-ipc start left {}",
            path.display()
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    // spec: sitl-runner / Opt-in multi-vehicle `.mcap` recording and read-only Foxglove live view on `bbnav sitl`
    #[test]
    fn run_sitl_cli_records_mcap_and_refuses_existing_file() {
        let dir = std::env::temp_dir().join(format!("bbnav-sitl-cli-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("sitl-run.mcap");
        let _ = std::fs::remove_file(&path);

        let cfg = SitlRunConfig {
            vehicles: vec![bbwire::VehicleDomain::Rover],
            mavlink_udp: "127.0.0.1:0".to_string(),
            duration_ms: Some(80),
            mcap_out: Some(path.clone()),
            foxglove_listen: Some("127.0.0.1:0".parse().unwrap()),
            ..SitlRunConfig::default()
        };
        assert_eq!(run_sitl_cli(&cfg), ExitCode::SUCCESS);
        let bytes = std::fs::read(&path).unwrap();
        assert!(bytes.starts_with(b"\x89MCAP0\r\n"));
        assert!(bytes.ends_with(b"\x89MCAP0\r\n"));

        // Re-running with the same path must fail without truncating the earlier recording.
        assert_eq!(run_sitl_cli(&cfg), ExitCode::FAILURE);
        assert_eq!(std::fs::read(&path).unwrap(), bytes);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    // spec: wire-link / Companion-side `ARK 12S PAB` (`INA238`) power telemetry on trunk health and SITL
    #[test]
    fn format_power_summary_derives_availability_and_nullable_mv_ma() {
        assert_eq!(
            format_power_summary(PowerTelemetry::Unavailable),
            "power_avail=false vbat_mv=none ibat_ma=none"
        );
        assert_eq!(
            format_power_summary(PowerTelemetry::Sample {
                voltage_mv: 11_100,
                current_ma: None,
            }),
            "power_avail=true vbat_mv=11100 ibat_ma=none"
        );
        assert_eq!(
            format_power_summary(PowerTelemetry::Sample {
                voltage_mv: 50_400,
                current_ma: Some(-12_500),
            }),
            "power_avail=true vbat_mv=50400 ibat_ma=-12500"
        );
        assert_eq!(
            format_power_summary(PowerTelemetry::Sample {
                voltage_mv: 75_000,
                current_ma: Some(100_000),
            }),
            "power_avail=true vbat_mv=75000 ibat_ma=100000"
        );
    }

    // spec: wire-link / Opt-in `bbnav trunk --dxl-serial` CLI validation, exclusivity, and companion-clock `JointTelemetry` observation
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn invalid_dxl_serial_fails_before_recording_and_leaves_no_partial_mcap() {
        let dir = std::env::temp_dir().join(format!("bbnav-dxl-start-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("flight.mcap");
        let _ = std::fs::remove_file(&path);

        let cfg = TrunkConfig {
            mcap_out: Some(path.clone()),
            dxl_serial: Some("/dev/bbstack-nonexistent-u2d2-test".to_string()),
            foxglove_listen: Some("127.0.0.1:0".parse().unwrap()),
            tap_capacity: Some(64),
            duration_ms: Some(100),
            ..TrunkConfig::default()
        };
        let (handle, _mcu) = duplex_trunk(&cfg);
        let code = tokio::time::timeout(
            std::time::Duration::from_secs(2),
            run_trunk_session(&cfg, handle, std::future::pending()),
        )
        .await
        .expect("bad --dxl-serial startup with live server must not hang");
        assert_eq!(code, ExitCode::FAILURE);
        assert!(
            !path.exists(),
            "failed --dxl-serial start left {}",
            path.display()
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    // spec: dxl-bus / Single-process Linux `U2D2` `100 Hz` `Biped` `JointBus` runner and FTDI `1 ms` latency (`crates/bbnav`)
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn run_trunk_session_surfaces_dxl_shutdown_disable_failure_as_cli_failure() {
        struct AlwaysFailWriter;
        impl tokio::io::AsyncWrite for AlwaysFailWriter {
            fn poll_write(
                self: std::pin::Pin<&mut Self>,
                _cx: &mut std::task::Context<'_>,
                _buf: &[u8],
            ) -> std::task::Poll<std::io::Result<usize>> {
                std::task::Poll::Ready(Err(std::io::Error::new(
                    std::io::ErrorKind::BrokenPipe,
                    "injected U2D2 disable write failure",
                )))
            }
            fn poll_flush(
                self: std::pin::Pin<&mut Self>,
                _cx: &mut std::task::Context<'_>,
            ) -> std::task::Poll<std::io::Result<()>> {
                std::task::Poll::Ready(Ok(()))
            }
            fn poll_shutdown(
                self: std::pin::Pin<&mut Self>,
                _cx: &mut std::task::Context<'_>,
            ) -> std::task::Poll<std::io::Result<()>> {
                std::task::Poll::Ready(Ok(()))
            }
        }

        let cfg = TrunkConfig {
            duration_ms: Some(40),
            ..TrunkConfig::default()
        };
        let (handle, mut mcu) = duplex_trunk(&cfg);
        let peer = tokio::spawn(async move {
            let mut ep: bbwire::McuTrunkEndpoint = bbwire::McuTrunkEndpoint::new();
            let mut rx = [0u8; 512];
            let mut tx = [0u8; bbwire::MAX_WIRE_FRAME_LEN];
            let hello = bbwire::McuFrame::Hello(bbwire::HelloFrame {
                wire_version: bbwire::WIRE_PROTOCOL_VERSION,
                schema_hash: bbwire::WIRE_SCHEMA_HASH,
                build_id: 1,
                session_nonce: ep.session_nonce(),
                last_arm_seq: None,
            });
            let _ = tokio::io::AsyncWriteExt::write_all(
                &mut mcu,
                bbwire::encode_mcu_frame(&hello, &mut tx).unwrap(),
            )
            .await;
            let start = std::time::Instant::now();
            while start.elapsed() < std::time::Duration::from_millis(500) {
                if let Ok(Ok(n)) = tokio::time::timeout(
                    std::time::Duration::from_millis(10),
                    tokio::io::AsyncReadExt::read(&mut mcu, &mut rx),
                )
                .await
                {
                    if n == 0 {
                        break;
                    }
                    let now_m = u64::try_from(start.elapsed().as_micros()).unwrap_or(0) + 10_000;
                    let _ = ep.ingest_rx_bytes(now_m, &rx[..n]);
                    while let Ok(Some(pb)) = ep.encode_next_pong(now_m, &mut tx) {
                        let _ = tokio::io::AsyncWriteExt::write_all(&mut mcu, pb).await;
                    }
                }
            }
        });
        let (dxl_host, _dxl_bus) = tokio::io::duplex(2048);
        let (dxl_rx, _unused_tx) = tokio::io::split(dxl_host);
        let dxl_task = bbnav::spawn_u2d2_jointbus_io(
            dxl_rx,
            AlwaysFailWriter,
            &handle,
            1,
            bbcore::LeggedSupervisorConfig::phonebot_biped_default(),
        );
        let code = tokio::time::timeout(
            std::time::Duration::from_secs(3),
            run_trunk_session_with_dxl(&cfg, handle, std::future::pending(), Some(dxl_task)),
        )
        .await
        .expect("shutdown with failing disable writer must terminate boundedly");
        peer.abort();
        assert_eq!(code, ExitCode::FAILURE);
    }
}
